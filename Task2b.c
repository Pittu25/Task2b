/* Task2b_forced_left_windows_compat_with_debugger.c
 *
 * - Original logic preserved.
 * - Added small debugger thread to view/set ALL_BLACK_THRESH at runtime.
 * - Minimal other changes.
 *
 * Paste this over Task2b.c
 */

#include <stdio.h>
#include <stdarg.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#if defined(_WIN32) || defined(_WIN64)
  #define _WINSOCK_DEPRECATED_NO_WARNINGS
  #include <winsock2.h>
  #include <ws2tcpip.h>
  #include <windows.h>
  /* Link with Ws2_32.lib when building on Windows */
  /* Provide gettimeofday shim for Windows */
  #include <time.h>
  struct timezone { int tz_minuteswest; int tz_dsttime; };
  static int gettimeofday(struct timeval* tp, struct timezone* tzp) {
      if (tp) {
          FILETIME ft;
          unsigned long long tmpres = 0;
          GetSystemTimeAsFileTime(&ft);
          tmpres |= ft.dwHighDateTime;
          tmpres <<= 32;
          tmpres |= ft.dwLowDateTime;
          /* Convert file time to unix epoch (100-ns intervals) */
          tmpres -= 116444736000000000ULL;
          tp->tv_sec = (long)(tmpres / 10000000ULL);
          tp->tv_usec = (long)((tmpres % 10000000ULL) / 10);
      }
      (void)tzp;
      return 0;
  }
#else
  #include <sys/time.h>
  #include <pthread.h>
  #include <unistd.h>
  #include <arpa/inet.h>
  #include <sys/socket.h>
#endif

/* include the coppeliasim client header the project expects */
#include "coppeliasim_client.h"

/* helpers */

static void msleep(unsigned int ms) {
#if defined(_WIN32) || defined(_WIN64)
    Sleep(ms);
#else
    usleep((useconds_t)ms * 1000U);
#endif
}

/* --------------------------------------------------
   GLOBALS & CONSTANTS
   -------------------------------------------------- */
SocketClient client;

typedef enum {
    LINE_FOLLOWING,
    BOX_APPROACHING,
    COLOR_IDENTIFYING,
    LINE_FOLLOWING_WITH_BOX,
    DROP_ZONE_DETECTED,
    BOX_DROPPING
} RobotState;

typedef enum {
    FOLLOW_WHITE_LINE,
    FOLLOW_BLACK_LINE
} LineMode;

RobotState current_state = LINE_FOLLOWING;
LineMode line_mode = FOLLOW_WHITE_LINE;

int detected_box_count = 0;
char held_box_color[16] = "none";
char last_detected_color[16] = "none";

/* Color smoothing window */
#define COLOR_SMOOTH_WINDOW 6
float color_buf_r[COLOR_SMOOTH_WINDOW];
float color_buf_g[COLOR_SMOOTH_WINDOW];
float color_buf_b[COLOR_SMOOTH_WINDOW];
int color_buf_idx = 0;
bool color_buf_filled = false;

/* PID values */
const float KP = 1.7f;
const float KI = 0.015f;
const float KD = 0.17f;
const float DERIV_ALPHA = 0.20f;
const float ERROR_DEADBAND = 0.02f;
#define IR_SMOOTH_WINDOW 5

const float BASE_SPEED = 1.5f;
const float INTEGRAL_MAX = 5.0f;

/* proximity/box thresholds */
const float PROXIMITY_APPROACH_THRESH = 0.20f;
const float PROXIMITY_STOP_THRESH = 0.13f;
const float BOX_CLEAR_THRESH = 0.60f;
const float COLOR_DETECT_THRESHOLD = 0.12f;

double last_box_detect_time = -10.0;
const double BOX_DETECT_COOLDOWN = 0.12;
const int REQUIRED_QUICK_SAMPLES = 2;

/* corner handling */
int last_peak_side = 0;
int alternation_count = 0;
double corner_mode_end = 0.0;
const double CORNER_MODE_DURATION = 0.80;
const int ALTERNATION_REQUIRED = 3;

const float CORNER_BASE_SPEED = 0.9f;
const float CORNER_KP = 0.55f;
const float CORNER_KD = 0.22f;
const float CORNER_DERIV_ALPHA = 0.35f;
const float CORNER_DEADBAND = 0.05f;

#define PROX_HISTORY_LEN 8
float prox_history[PROX_HISTORY_LEN];
int prox_hist_idx = 0;
bool prox_hist_filled = false;
bool box_in_front = false;

/* drop guards */
double drop_enable_time = 0.0;
const double DROP_ENABLE_DELAY = 1.0;
int drop_seen_counter = 0;
const int DROP_REQUIRED_SAMPLES = 3;
bool drop_armed = false;
int drop_arm_counter = 0;
const int DROP_ARM_REQUIRED = 3;
bool suppress_box_counting = false;

/* junction debounce */
bool in_junction = false;
double junction_cooldown_until = 0.0;
double last_junction_commit_time = 0.0;
const double JUNCTION_COOLDOWN = 1.50;
int junction_clear_counter = 0;
const int JUNCTION_CLEAR_REQUIRED = 4;
const float JUNCTION_CENTER_clear_THRESH = 0.28f;

/* ALL-BLACK debounce */
int all_black_count = 0;
const int ALL_BLACK_REQUIRED = 5; /* require 3 consecutive frames to avoid one-off glitches */
/* NOTE: changed to mutable global so debugger can update it at runtime */
float ALL_BLACK_THRESH = 0.90f; /* <-- debugger can change this now */

/* Last valid color */
double last_valid_color_time = 0.0;
char last_valid_color[16] = "none";
const double LAST_VALID_COLOR_MAX_AGE = 0.55;

/* Node suppression by time */
double last_node_time = 0.0;
const double NODE_MIN_INTERVAL = 2.50; /* seconds */

/* suppression log rate-limiter */
double last_suppress_log_time = 0.0;
const double SUPPRESS_LOG_INTERVAL = 0.25; /* seconds */

/* NEW: node-skip active flag */
bool node_skip_active = false;

/* smoothing buffer */
typedef struct { float buf[IR_SMOOTH_WINDOW]; int idx; bool filled; } SmoothBuf;
static void smoothbuf_init(SmoothBuf *b) { for (int i=0;i<IR_SMOOTH_WINDOW;i++) b->buf[i]=0.0f; b->idx=0;b->filled=false; }
static void smoothbuf_push(SmoothBuf *b, float v) { b->buf[b->idx++]=v; if (b->idx>=IR_SMOOTH_WINDOW){b->idx=0;b->filled=true;} }
static float smoothbuf_avg(SmoothBuf *b){ int n = b->filled?IR_SMOOTH_WINDOW:b->idx; if(n==0) return b->buf[0]; float s=0; for(int i=0;i<n;i++) s+=b->buf[i]; return s/(float)n; }

static inline float clampf(float v, float lo, float hi) { if (v<lo) return lo; if (v>hi) return hi; return v; }
double get_current_time() { struct timeval tv; gettimeofday(&tv,NULL); return tv.tv_sec + tv.tv_usec/1000000.0; }
long long ts_ms() { struct timeval tv; gettimeofday(&tv,NULL); return (long long)tv.tv_sec*1000LL + tv.tv_usec/1000LL; }

const char* identify_color(float r, float g, float b) {
    float max_val = fmax(r, fmax(g,b));
    if (max_val < COLOR_DETECT_THRESHOLD) return "none";
    if (r > g && r > b) return "red";
    if (g > r && g > b) return "green";
    if (b > r && b > g) return "blue";
    return "none";
}

static bool perform_inplace_turn(SocketClient* c, int direction, float rotate_speed, float center_detect_thresh, int timeout_ms) {
    if (direction != 1 && direction != -1) return false;
    set_motor(c, 0.0f, 0.0f);
    msleep(30);
    float ls = -rotate_speed * (float)direction;
    float rs = rotate_speed * (float)direction;
    set_motor(c, ls, rs);
    const int sample_step_ms = 25;
    const int samples_window = 6;
    float window[samples_window]; memset(window,0,sizeof(window));
    int widx=0, total_wait=0;
    bool found=false;
    while (c->running && total_wait < timeout_ms) {
        float center_raw = c->line_sensors[2];
        window[widx++] = center_raw; if (widx>=samples_window) widx=0;
        float sum=0; for(int i=0;i<samples_window;i++) sum+=window[i];
        float avg = sum/(float)samples_window;
        if (line_mode == FOLLOW_WHITE_LINE) { if (avg > center_detect_thresh) { found=true; break; } }
        else { if (avg < (1.0f - center_detect_thresh)) { found=true; break; } }
        msleep(sample_step_ms); total_wait += sample_step_ms;
    }
    set_motor(c,0.0f,0.0f); msleep(40);
    if (!found) {
        /* fallback small bump to clear */
        set_motor(c, ls, rs);
        msleep(220);
        set_motor(c, 0, 0);
        msleep(40);
    }
    /* small forward to settle */
    set_motor(c, 0.5f, 0.5f); msleep(120); set_motor(c,0,0); msleep(40);
    return found;
}

static void jlog(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt);
    long long ms = ts_ms();
    printf("[TS %lld] ", ms);
    vprintf(fmt, ap);
    printf("\n");
    va_end(ap);
}

static int is_node_detected(float ir[5]) {
    if (ir[0] > 0.75f && ir[1] > 0.75f && ir[2] > 0.75f && ir[3] > 0.75f && ir[4] > 0.75f) return 1;
    return 0;
}

/* helper to push color samples into rolling buffer and compute averages */
static void colorbuf_push(float r, float g, float b) {
    color_buf_r[color_buf_idx] = r;
    color_buf_g[color_buf_idx] = g;
    color_buf_b[color_buf_idx] = b;
    color_buf_idx = (color_buf_idx + 1) % COLOR_SMOOTH_WINDOW;
    if (color_buf_idx == 0) color_buf_filled = true;
}
static void colorbuf_avg(float *out_r, float *out_g, float *out_b) {
    int n = color_buf_filled ? COLOR_SMOOTH_WINDOW : color_buf_idx;
    if (n <= 0) { *out_r = color_buf_r[0]; *out_g = color_buf_g[0]; *out_b = color_buf_b[0]; return; }
    float sr=0, sg=0, sb=0;
    for (int i=0;i<n;i++) { sr += color_buf_r[i]; sg += color_buf_g[i]; sb += color_buf_b[i]; }
    *out_r = sr / (float)n; *out_g = sg / (float)n; *out_b = sb / (float)n;
}

/* ---------------------------
   Debugger thread (new)
   ---------------------------
   Adds a simple stdin-based debugger:
     Commands:
       help                 - show commands
       get_black            - print current ALL_BLACK_THRESH
       set_black <float>    - set ALL_BLACK_THRESH (e.g. "set_black 0.78")
       quit                 - exit program (calls client.running = false)
   This is purposely minimal so it won't change robot behavior other than allowing runtime tuning.
*/
#ifndef _WIN32
static void* debugger_thread(void* arg) {
    (void)arg;
    char line[256];
    jlog("[DBG] Black-thresh debugger started. Type 'help' for commands.");
    while (client.running && fgets(line, sizeof(line), stdin) != NULL) {
        /* strip newline */
        size_t L = strlen(line); if (L>0 && (line[L-1]=='\n' || line[L-1]=='\r')) line[L-1]=0;
        if (strncmp(line, "help", 4) == 0) {
            printf("Debugger commands:\n");
            printf("  help               - show this\n");
            printf("  get_black          - show current ALL_BLACK_THRESH\n");
            printf("  set_black <value>  - set ALL_BLACK_THRESH (0.0 - 1.0)\n");
            printf("  quit               - stop program\n");
        } else if (strncmp(line, "get_black", 9) == 0) {
            jlog("[DBG] ALL_BLACK_THRESH = %.3f", ALL_BLACK_THRESH);
        } else if (strncmp(line, "set_black", 9) == 0) {
            float v = 0.0f;
            if (sscanf(line + 9, "%f", &v) == 1) {
                if (v < 0.0f) v = 0.0f;
                if (v > 1.0f) v = 1.0f;
                ALL_BLACK_THRESH = v;
                jlog("[DBG] ALL_BLACK_THRESH changed -> %.3f", ALL_BLACK_THRESH);
            } else {
                printf("Usage: set_black <value>\n");
            }
        } else if (strncmp(line, "quit", 4) == 0) {
            jlog("[DBG] quit received; stopping main loop.");
            client.running = false;
            break;
        } else if (line[0] == 0) {
            /* ignore empty line */
        } else {
            printf("Unknown command. Type 'help' for commands.\n");
        }
    }
    jlog("[DBG] debugger thread exiting");
    return NULL;
}
#else
/* On Windows, simple debugger uses a blocking fgets as well (works in console) */
static DWORD WINAPI debugger_thread_win(LPVOID arg) {
    (void)arg;
    char line[256];
    jlog("[DBG] Black-thresh debugger started. Type 'help' for commands.");
    while (client.running && fgets(line, sizeof(line), stdin) != NULL) {
        size_t L = strlen(line); if (L>0 && (line[L-1]=='\n' || line[L-1]=='\r')) line[L-1]=0;
        if (strncmp(line, "help", 4) == 0) {
            printf("Debugger commands:\n");
            printf("  help               - show this\n");
            printf("  get_black          - show current ALL_BLACK_THRESH\n");
            printf("  set_black <value>  - set ALL_BLACK_THRESH (0.0 - 1.0)\n");
            printf("  quit               - stop program\n");
        } else if (strncmp(line, "get_black", 9) == 0) {
            jlog("[DBG] ALL_BLACK_THRESH = %.3f", ALL_BLACK_THRESH);
        } else if (strncmp(line, "set_black", 9) == 0) {
            float v = 0.0f;
            if (sscanf(line + 9, "%f", &v) == 1) {
                if (v < 0.0f) v = 0.0f;
                if (v > 1.0f) v = 1.0f;
                ALL_BLACK_THRESH = v;
                jlog("[DBG] ALL_BLACK_THRESH changed -> %.3f", ALL_BLACK_THRESH);
            } else {
                printf("Usage: set_black <value>\n");
            }
        } else if (strncmp(line, "quit", 4) == 0) {
            jlog("[DBG] quit received; stopping main loop.");
            client.running = false;
            break;
        } else if (line[0] == 0) {
            /* ignore empty line */
        } else {
            printf("Unknown command. Type 'help' for commands.\n");
        }
    }
    jlog("[DBG] debugger thread exiting");
    return 0;
}
#endif

void* control_loop(void* arg) {
    SocketClient* c = (SocketClient*)arg;

    float left_speed=0.0f, right_speed=0.0f;
    double error=0.0, correction=0.0, derivative_error=0.0;
    float deriv_filtered = 0.0f;

    SmoothBuf s1,s2,s3,s4,s5; smoothbuf_init(&s1); smoothbuf_init(&s2); smoothbuf_init(&s3); smoothbuf_init(&s4); smoothbuf_init(&s5);

    int loop_counter=0; int consecutive_quick_samples=0;

    for (int i=0;i<PROX_HISTORY_LEN;i++) prox_history[i]=1.0f;
    prox_hist_idx=0; prox_hist_filled=false;
    box_in_front=false; drop_enable_time=0.0; drop_seen_counter=0; drop_armed=false; drop_arm_counter=0; suppress_box_counting=false;
    last_valid_color_time=0.0; strcpy(last_valid_color,"none");
    all_black_count=0; last_node_time = 0.0; last_suppress_log_time = 0.0; node_skip_active = false;

    /* init color buffer */
    for (int i=0;i<COLOR_SMOOTH_WINDOW;i++) { color_buf_r[i]=color_buf_g[i]=color_buf_b[i]=0.0f; }
    color_buf_idx = 0; color_buf_filled = false;

    jlog("[CTRL] Control loop started (forced-left patch + debugger)");
    double last_time = get_current_time();

    while (c->running) {
        double now = get_current_time();
        double dt = now - last_time; if (dt <= 0) dt = 1e-6; last_time = now;

        float ir1r = c->line_sensors[0];
        float ir2r = c->line_sensors[1];
        float ir3r = c->line_sensors[2];
        float ir4r = c->line_sensors[3];
        float ir5r = c->line_sensors[4];
        float prox = c->proximity_distance;
        float R = c->color_r, G = c->color_g, B = c->color_b;

        /* push raw color reading into rolling average */
        colorbuf_push(R,G,B);
        float avgR, avgG, avgB; colorbuf_avg(&avgR,&avgG,&avgB);

        prox_history[prox_hist_idx++] = prox;
        if (prox_hist_idx >= PROX_HISTORY_LEN) { prox_hist_idx = 0; prox_hist_filled = true; }

        smoothbuf_push(&s1, ir1r); smoothbuf_push(&s2, ir2r); smoothbuf_push(&s3, ir3r); smoothbuf_push(&s4, ir4r); smoothbuf_push(&s5, ir5r);
        float ir1 = smoothbuf_avg(&s1);
        float ir2 = smoothbuf_avg(&s2);
        float ir3 = smoothbuf_avg(&s3);
        float ir4 = smoothbuf_avg(&s4);
        float ir5 = smoothbuf_avg(&s5);

        if (loop_counter % 12 == 0)
            printf("[DEBUG] prox=%.3f RGB=(%.3f,%.3f,%.3f) AVG_RGB=(%.3f,%.3f,%.3f) boxes=%d state=%d box_in_front=%d held=%s drop_armed=%d\n",
                   prox, R, G, B, avgR, avgG, avgB, detected_box_count, current_state, box_in_front?1:0, held_box_color, drop_armed?1:0);

        if (line_mode == FOLLOW_WHITE_LINE && ir1 > 0.72f && ir5 > 0.72f) line_mode = FOLLOW_BLACK_LINE;
        else if (line_mode == FOLLOW_BLACK_LINE && ir1 < 0.38f && ir5 < 0.38f) line_mode = FOLLOW_WHITE_LINE;

        int this_peak = 0;
        if (ir2 > 0.60f && ir2 - ir3 > 0.18f) this_peak = +1;
        else if (ir4 > 0.60f && ir4 - ir3 > 0.18f) this_peak = -1;
        if (this_peak != 0 && this_peak != last_peak_side) { alternation_count++; last_peak_side = this_peak; }
        else if (this_peak == 0) { if (alternation_count > 0 && (loop_counter % 4 == 0)) alternation_count--; }
        if (alternation_count >= ALTERNATION_REQUIRED) { corner_mode_end = now + CORNER_MODE_DURATION; alternation_count = 0; jlog("[ZIGZAG] entering CORNER_MODE for %.2fs", CORNER_MODE_DURATION); }
        bool corner_mode = (now < corner_mode_end);

        bool right_angle_right = (ir1 < 0.15f && ir2 < 0.25f && ir3 < 0.25f && ir4 > 0.65f && ir5 > 0.45f);
        bool right_angle_left  = (ir5 < 0.15f && ir4 < 0.25f && ir3 < 0.25f && ir2 > 0.65f && ir1 > 0.45f);
        bool t_junction = (ir1 > 0.78f && ir2 > 0.68f && ir3 < 0.26f && ir4 > 0.68f && ir5 > 0.78f);

        /* NEW: stricter all-black raw detector using runtime ALL_BLACK_THRESH */
        bool raw_all_black_node = (ir1 > ALL_BLACK_THRESH && ir2 > ALL_BLACK_THRESH && ir3 > ALL_BLACK_THRESH && ir4 > ALL_BLACK_THRESH && ir5 > ALL_BLACK_THRESH);
        if (raw_all_black_node) all_black_count++; else all_black_count = 0;
        bool all_black_node = (all_black_count >= ALL_BLACK_REQUIRED);

        /* If holding a box, skip ALL junction handling entirely */
        bool holding_box = (strcmp(held_box_color, "none") != 0);
        if (holding_box) {
            if (!node_skip_active) { jlog("[NODE-SKIP] Skipping all junction handling while holding box='%s'", held_box_color); node_skip_active = true; }
            in_junction = false;
            junction_clear_counter = 0;
        } else {
            if (node_skip_active) { node_skip_active = false; jlog("[NODE-SKIP-CLEAR] no longer holding a box; node handling re-enabled"); }
        }

        /* junction center-clear handling */
        if (in_junction) {
            bool center_is_clear = (ir3 > JUNCTION_CENTER_clear_THRESH);
            if (center_is_clear) {
                junction_clear_counter++;
                if (junction_clear_counter >= JUNCTION_CLEAR_REQUIRED) {
                    in_junction = false;
                    junction_clear_counter = 0;
                    junction_cooldown_until = now + 0.12;
                    jlog("[JUNC-CLEAR] center cleared for %d frames — leaving in_junction; extra cooldown 0.12s", JUNCTION_CLEAR_REQUIRED);
                }
            } else {
                junction_clear_counter = 0;
            }
        } else {
            junction_clear_counter = 0;
        }

        /* determine averaged color & effective color with fallback */
        const double now_time = now;
        const float AVG_SUM = avgR + avgG + avgB;
        const bool avg_glitch = (AVG_SUM < 0.001f);
        const char* avg_color = identify_color(avgR, avgG, avgB);
        const char* effective_color = "none";
        if (!avg_glitch) {
            effective_color = avg_color;
            if (strcmp(avg_color,"none") != 0) {
                strncpy(last_valid_color, avg_color, sizeof(last_valid_color)-1);
                last_valid_color[sizeof(last_valid_color)-1]='\0';
                last_valid_color_time = now_time;
            }
        } else {
            if ((now_time - last_valid_color_time) <= LAST_VALID_COLOR_MAX_AGE && strcmp(last_valid_color,"none") != 0) {
                effective_color = last_valid_color;
                jlog("[GLITCH] Using last valid color '%s' (age=%.2fs)", last_valid_color, now_time - last_valid_color_time);
            } else effective_color = "none";
        }

        /* If holding box -> DO NOT perform immediate right-angle or T or all-black logic. Skip to normal line-following. */
        if (!holding_box) {
            /* immediate right-angle handling */
            if (!in_junction && (current_state == LINE_FOLLOWING || current_state == LINE_FOLLOWING_WITH_BOX) && (right_angle_left || right_angle_right)) {
                jlog("[TURN DETECT] left=%d right=%d (immediate right-angle case)", right_angle_left?1:0, right_angle_right?1:0);
                set_motor(c, 0, 0); msleep(40);
                in_junction = true;
                junction_cooldown_until = now + JUNCTION_COOLDOWN;
                last_junction_commit_time = now;
                if (right_angle_right) perform_inplace_turn(c, -1, 1.2f, 0.30f, 1200);
                else perform_inplace_turn(c, +1, 1.2f, 0.30f, 1200);
                set_motor(c, 0.6f, 0.6f); msleep(120); set_motor(c,0,0); msleep(40);
                loop_counter++; msleep(20); continue;
            }

            /* IMMEDIATE ALL-BLACK NODE HANDLER: pause + force LEFT */
            if (!in_junction && all_black_node && now >= junction_cooldown_until && (current_state == LINE_FOLLOWING || current_state == LINE_FOLLOWING_WITH_BOX)) {
                if ((now - last_node_time) < NODE_MIN_INTERVAL) {
                    if ((now - last_suppress_log_time) >= SUPPRESS_LOG_INTERVAL) {
                        jlog("[NODE-SUPPRESS] Node detected but suppressed by NODE_MIN_INTERVAL (%.2fs left)", NODE_MIN_INTERVAL - (now - last_node_time));
                        last_suppress_log_time = now;
                    }
                } else {
                    jlog("[NODE-IMMEDIATE] All-black detected (debounced). Stopping instantly and pausing 1s to decide (AVG_RGB=(%.3f,%.3f,%.3f))", avgR, avgG, avgB);
                    set_motor(c, 0.0f, 0.0f);
                    msleep(1000); /* pause 1s */

                    int chosen_dir = 1; /* force LEFT */
                    char reason[128] = "forced:left";

                    jlog("[NODE-DECISION] Forcing LEFT at node (reason: %s)", reason);

                    in_junction = true;
                    junction_cooldown_until = now + JUNCTION_COOLDOWN;
                    last_junction_commit_time = now;
                    junction_clear_counter = 0;

                    set_motor(c, 0, 0); msleep(30);
                    bool center_found = perform_inplace_turn(c, chosen_dir, 1.4f, 0.30f, 1200);
                    if (center_found) jlog("[TURN-DBG] center detected — immediate node turn finished"); else jlog("[TURN-DBG] immediate node turn timeout/fallback used");

                    set_motor(c, 0.6f, 0.6f); msleep(120); set_motor(c, 0.0f, 0.0f); msleep(40);
                    last_node_time = now;
                    loop_counter++; msleep(20);
                    continue;
                }
            }

            /* T-junction handling (force LEFT regardless of color) */
            if (!in_junction && t_junction && now >= junction_cooldown_until && (current_state == LINE_FOLLOWING || current_state == LINE_FOLLOWING_WITH_BOX)) {
                jlog("[JUNC-DBG] IRs: [%.3f %.3f %.3f %.3f %.3f] prox=%.3f line_mode=%s corner_mode=%d altern=%d last_peak_side=%d AVG_RGB=(%.3f,%.3f,%.3f) effective_color=%s",
                     ir1, ir2, ir3, ir4, ir5, prox, (line_mode==FOLLOW_BLACK_LINE) ? "BLACK" : "WHITE", corner_mode?1:0, alternation_count, last_peak_side, avgR, avgG, avgB, effective_color);
                jlog("[JUNC-DECISION] T-JUNCTION detected. Forcing LEFT branch...");

                set_motor(&client, 0.0f, 0.0f);
                jlog("[JUNC] pausing 1 second before deciding turn (forced-left)");
                msleep(1000);

                int chosen_dir = 1; /* force LEFT */
                char reason[128] = "forced:left";
                jlog("[JUNC-DECISION] Forcing LEFT (reason=%s)", reason);

                in_junction = true;
                junction_cooldown_until = now + JUNCTION_COOLDOWN;
                last_junction_commit_time = now;
                junction_clear_counter = 0;
                jlog("[TURN-DBG] dir=%d starting turn. center_thresh=%.3f cooldown=%.2fs", chosen_dir, 0.28f, JUNCTION_COOLDOWN);

                set_motor(c, 0, 0); msleep(30);
                bool center_found = perform_inplace_turn(c, chosen_dir, 1.14f, 0.30f, 1200);
                if (center_found) jlog("[TURN-DBG] center detected — turn finished"); else jlog("[TURN-DBG] turn timeout/fallback used");

                set_motor(c, 0.6f, 0.6f); msleep(120); set_motor(c, 0.0f, 0.0f); msleep(40);
                loop_counter++; msleep(20);
                continue;
            }
        } /* end if not holding_box (junction logic) */

        /* state machine and rest of logic (unchanged) */
        switch (current_state) {
            case LINE_FOLLOWING:
            case LINE_FOLLOWING_WITH_BOX: {
                if (line_mode == FOLLOW_WHITE_LINE) error = (ir1 + ir2) - (ir4 + ir5);
                else error = ((1.0f - ir1) + (1.0f - ir2)) - ((1.0f - ir4) + (1.0f - ir5));

                float use_KP = KP, use_KI = KI, use_KD = KD, use_DERIV_ALPHA = DERIV_ALPHA, use_DEADBAND = ERROR_DEADBAND, use_base = BASE_SPEED;
                if (corner_mode) { use_KP = CORNER_KP; use_KD = CORNER_KD; use_DERIV_ALPHA = CORNER_DERIV_ALPHA; use_DEADBAND = CORNER_DEADBAND; use_base = CORNER_BASE_SPEED; }
                if (fabs(error) < use_DEADBAND) error = 0.0f;
                static double integral_error = 0.0, previous_error = 0.0;
                integral_error += error * dt;
                if (integral_error > INTEGRAL_MAX) integral_error = INTEGRAL_MAX;
                if (integral_error < -INTEGRAL_MAX) integral_error = -INTEGRAL_MAX;
                double derivative_error_local = (error - previous_error) / dt;
                previous_error = error;
                deriv_filtered = use_DERIV_ALPHA * derivative_error_local + (1.0f - use_DERIV_ALPHA) * deriv_filtered;
                correction = use_KP * error + use_KI * integral_error + use_KD * deriv_filtered;

                float abs_err = fabs(error), abs_der = fabs(deriv_filtered);
                float base = use_base;
                if (!corner_mode) {
                    if (abs_err > 0.9f || abs_der > 1.2f) base = 1.0f;
                    else if (abs_err > 0.5f || abs_der > 0.8f) base = 1.2f;
                } else {
                    if (abs_err > 1.0f || abs_der > 1.3f) base = CORNER_BASE_SPEED * 0.9f;
                }

                left_speed = clampf(base - correction, -3.0f, 3.0f);
                right_speed = clampf(base + correction, -3.0f, 3.0f);
                set_motor(c, left_speed, right_speed);

                if (box_in_front && prox > BOX_CLEAR_THRESH) { box_in_front = false; consecutive_quick_samples = 0; }

                if (!suppress_box_counting && !box_in_front && prox < PROXIMITY_APPROACH_THRESH && prox > 0.001f) {
                    if (now - last_box_detect_time > BOX_DETECT_COOLDOWN) {
                        const char* color = effective_color;
                        if (strcmp(color,"none") != 0) {
                            consecutive_quick_samples++;
                            if (consecutive_quick_samples >= REQUIRED_QUICK_SAMPLES) {
                                detected_box_count++;
                                strncpy(last_detected_color, color, sizeof(last_detected_color)-1);
                                last_detected_color[sizeof(last_detected_color)-1]='\0';
                                last_box_detect_time = now;
                                send_color(c,color);
                                jlog("[SAMPLE] Box #%d: %s (locked)", detected_box_count, color);
                                consecutive_quick_samples = 0;
                                box_in_front = true;
                                if (detected_box_count == 3) {
                                    set_motor(c, 0, 0); current_state = BOX_APPROACHING; jlog("[STATE] -> BOX_APPROACHING");
                                }
                            }
                        } else consecutive_quick_samples = 0;
                    }
                } else consecutive_quick_samples = 0;

                if (current_state == LINE_FOLLOWING_WITH_BOX) {
                    if (prox > BOX_CLEAR_THRESH) {
                        drop_arm_counter++;
                        if (drop_arm_counter >= DROP_ARM_REQUIRED) {
                            if (!drop_armed) { drop_armed = true; jlog("[DROP_ARM] Drop detection ARMED (area clear)"); }
                        }
                    } else {
                        drop_arm_counter = 0;
                        if (drop_armed) { drop_armed = false; jlog("[DROP_ARM] Drop detection DISARMED (near object)"); }
                    }

                    if (drop_armed && now >= drop_enable_time) {
                        const char* surf = effective_color;
                        if (strcmp(surf, held_box_color) == 0 && strcmp(held_box_color, "none") != 0) {
                            drop_seen_counter++;
                            if (drop_seen_counter >= DROP_REQUIRED_SAMPLES) {
                                set_motor(c, 0, 0);
                                current_state = DROP_ZONE_DETECTED;
                                jlog("[STATE] -> DROP_ZONE_DETECTED (%s) after %d samples", held_box_color, drop_seen_counter);
                                drop_seen_counter = 0;
                            }
                        } else drop_seen_counter = 0;
                    } else drop_seen_counter = 0;
                }

                break;
            }

            case BOX_APPROACHING: {
                static int lost_counter = 0, seen_counter = 0;
                int ph_n = prox_hist_filled ? PROX_HISTORY_LEN : prox_hist_idx;
                if (ph_n <= 0) ph_n = 1;
                float ph[PROX_HISTORY_LEN];
                int start = prox_hist_idx - ph_n; if (start < 0) start += PROX_HISTORY_LEN;
                for (int i=0;i<ph_n;i++) ph[i] = prox_history[(start + i) % PROX_HISTORY_LEN];
                for (int i=1;i<ph_n;i++) { float key = ph[i]; int j = i - 1; while (j >= 0 && ph[j] > key) { ph[j+1] = ph[j]; j--; } ph[j+1] = key; }
                float prox_median = ph[ph_n/2];
                const char* col_now = effective_color;
                bool color_sees_box = (strcmp(col_now, "none") != 0);
                float approach_relaxed_thresh = PROXIMITY_APPROACH_THRESH * 1.3f;
                if (prox_median < approach_relaxed_thresh && prox_median > 0.001f) { seen_counter++; lost_counter = 0; }
                else {
                    if (color_sees_box) { seen_counter++; lost_counter = 0; }
                    else lost_counter++;
                }

                if (prox_median > PROXIMITY_STOP_THRESH && prox_median < 0.30f) set_motor(c, 0.10f, 0.10f);

                if ((prox_median < PROXIMITY_STOP_THRESH && seen_counter >= 3) || (color_sees_box && prox_median < 0.20f && seen_counter >= 2)) {
                    set_motor(c, 0.06f, 0.06f); msleep(140); set_motor(c, 0.0f, 0.0f); msleep(160);
                    jlog("[APPROACH] Reached pickup distance (prox_median=%.3f, color=%s)", prox_median, col_now);
                    current_state = COLOR_IDENTIFYING; lost_counter = seen_counter = 0;
                    break;
                }

                if (lost_counter > 45) {
                    jlog("[ABORT] Lost box (median=%.3f, color=%s). Reverting.", prox_median, col_now);
                    if (detected_box_count > 0) detected_box_count--;
                    current_state = LINE_FOLLOWING;
                    set_motor(c, -0.6f, -0.6f); msleep(220);
                    set_motor(c, BASE_SPEED, BASE_SPEED); msleep(120);
                    lost_counter = seen_counter = 0; box_in_front = false;
                }

                break;
            }

            case COLOR_IDENTIFYING: {
                const char* col = identify_color(avgR, avgG, avgB);
                jlog("[COLOR_IDENTIFYING] avgRGB=(%.3f,%.3f,%.3f) -> %s", avgR, avgG, avgB, col);
                if (strcmp(col,"none") != 0) {
                    pick_box(c);
                    send_color(c, col);
                    strncpy(held_box_color, col, sizeof(held_box_color)-1);
                    held_box_color[sizeof(held_box_color)-1] = '\0';
                    current_state = LINE_FOLLOWING_WITH_BOX;
                    jlog("[PICKED] 3rd box (%s)", held_box_color);
                    drop_enable_time = get_current_time() + DROP_ENABLE_DELAY;
                    drop_seen_counter = 0;
                    suppress_box_counting = true;
                    drop_armed = false; drop_arm_counter = 0;
                    msleep(600);
                    set_motor(c, -BASE_SPEED, -BASE_SPEED); msleep(200); set_motor(c,0,0);
                    box_in_front = false;
                } else {
                    if (detected_box_count > 0) detected_box_count--;
                    current_state = LINE_FOLLOWING; box_in_front = false;
                }
                break;
            }

            case DROP_ZONE_DETECTED: {
                set_motor(c, 0, 0); msleep(200);
                current_state = BOX_DROPPING;
                break;
            }

            case BOX_DROPPING: {
                if (strcmp(held_box_color, "none") != 0) {
                    drop_box(c);
                    send_color(c, held_box_color);
                }
                strcpy(held_box_color, "none");
                current_state = LINE_FOLLOWING;
                set_motor(c, -BASE_SPEED, -BASE_SPEED); msleep(250); set_motor(c, 0, 0);
                drop_enable_time = 0.0; drop_seen_counter = 0; drop_armed = false; drop_arm_counter = 0;
                suppress_box_counting = false;
                break;
            }
        } /* end switch */

        loop_counter++;
        msleep(20);
    } /* end while */

    return NULL;
}

/* connection + main */
int connect_to_server(SocketClient* c, const char* ip, int port) {
#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2,2), &wsa) != 0) return 0;
#endif
    c->sock = socket(AF_INET, SOCK_STREAM, 0);
    if (c->sock < 0) return 0;
    struct sockaddr_in serv_addr = {0}; serv_addr.sin_family = AF_INET; serv_addr.sin_port = htons(port);
    inet_pton(AF_INET, ip, &serv_addr.sin_addr);
    if (connect(c->sock, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) < 0) return 0;
    c->running = true;
#ifndef _WIN32
    pthread_create(&c->recv_thread, NULL, receive_loop, c);
#else
    c->recv_thread = CreateThread(NULL,0,(LPTHREAD_START_ROUTINE)receive_loop,c,0,NULL);
#endif
    return 1;
}

int main() {
    if (!connect_to_server(&client, "127.0.0.1", 50002)) {
        printf("Connection failed.\n");
        return -1;
    }
    printf("[MAIN] Connected. Starting control thread.\n");

    /* Start the debugger thread so user can query/set the ALL_BLACK_THRESH at runtime.
       This is non-invasive: it only prints/updates the threshold and can request program stop. */
#ifndef _WIN32
    pthread_t dbg_thread;
    pthread_create(&dbg_thread, NULL, debugger_thread, NULL);
#else
    HANDLE dbg_thread = CreateThread(NULL,0,debugger_thread_win,NULL,0,NULL);
#endif

#ifndef _WIN32
    pthread_t control_thread;
    pthread_create(&control_thread, NULL, control_loop, &client);
    pthread_join(control_thread, NULL);
#else
    HANDLE control_thread = CreateThread(NULL,0,(LPTHREAD_START_ROUTINE)control_loop,&client,0,NULL);
    WaitForSingleObject(control_thread, INFINITE);
#endif

    /* ensure debugger thread exits */
#ifndef _WIN32
    client.running = false;
    pthread_join(dbg_thread, NULL);
#else
    client.running = false;
    WaitForSingleObject(dbg_thread, INFINITE);
#endif

    disconnect(&client);
#ifdef _WIN32
    WSACleanup();
#endif
    printf("[MAIN] Exit cleanly.\n");
    return 0;
}
