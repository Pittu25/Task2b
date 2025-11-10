/*
*
* ===================================================
* CropDrop Bot (CB) Theme [eYRC 2025-26]
* ===================================================
*
* This script is intended to be an Boilerplate for 
* Task 2a of CropDrop Bot (CB) Theme [eYRC 2025-26].
*
* Filename:		Task2a.c
* Created:		    19/08/2025
* Last Modified:	12/09/2025
* Author:		    Team members Name
* Team ID:		    [ CB_xxxx ]
* This software is made available on an "AS IS WHERE IS BASIS".
* Licensee/end user indemnifies and will keep e-Yantra indemnified from
* any and all claim(s) that emanate from the use of the Software or
* breach of the terms of this agreement.
* * e-Yantra - An MHRD project under National Mission on Education using ICT (NMEICT)
*
**********************************************

*/

// Platform-specific includes for Windows compatibility
#ifdef _WIN32
    #define WINVER 0x0600
    #define _WIN32_WINNT 0x0600
    #include <winsock2.h>
    #include <ws2tcpip.h>
#endif

#include "coppeliasim_client.h"  // Include our header
#include <sys/time.h>
#include <math.h>
#include <string.h>
#include <stdbool.h> // <<< ADDED FOR STATE MACHINE

// Global client instance for socket communication
SocketClient client;

// =================================================================
// ===           START: LOGIC MERGED FROM TASK 2B              ===
// =================================================================

// --- 1. State Machine Definition ---
typedef enum {
    LINE_FOLLOWING,         // Default state: following the line
    BOX_APPROACHING,        // Proximity sensor triggered, stopping
    COLOR_IDENTIFYING,      // Reading the box color
    LINE_FOLLOWING_WITH_BOX, // Following line while holding the 3rd box
    DROP_ZONE_DETECTED,     // Found the correct color drop zone
    BOX_DROPPING            // In the process of dropping the box
} RobotState;

// Defines which type of line we are following
typedef enum {
    FOLLOW_WHITE_LINE,  // White line on black background
    FOLLOW_BLACK_LINE   // Black line on white background
} LineMode;


// --- 2. Global State Variables ---
RobotState current_state = LINE_FOLLOWING;
LineMode   line_mode = FOLLOW_WHITE_LINE; // Start on white line
int        detected_box_count = 0;
char       held_box_color[10] = "none";

// --- PID State Variables ---
double integral_error = 0.0;
double previous_error = 0.0;
double last_time = 0.0;


// --- 3. Tuning Parameters (Constants) ---
const float BASE_SPEED = 1.5;           // SLOWED DOWN to reduce coasting

// *** NEW VALUES FROM USER ***
const float KP = 1.6;                   // Proportional gain
const float KI = 0.0;                   // Integral gain (DISABLED)
const float KD = 0.08;                  // Derivative gain

const float INTEGRAL_MAX = 5.0;         // Max integral value (Anti-windup)
const float PROXIMITY_THRESHOLD = 0.15; // "Trigger" distance for nudge
const float COLOR_DETECT_THRESHOLD = 0.15; // Min RGB value
const float LINE_WHITE_THRESH = 0.8;    // IR value considered "white"
const float LINE_BLACK_THRESH = 0.2;    // IR value considered "black"


/**
 * @brief Identifies a color based on RGB values.
 * * --- REVERTED TO SIMPLE, CORRECT LOGIC ---
 * @return "red", "green", "blue", or "none".
 */
const char* identify_color(float r, float g, float b) {
    // Check for a dominant color that is also above our detection threshold
    if (r > g && r > b && r > COLOR_DETECT_THRESHOLD) {
        return "red";
    }
    if (g > r && g > b && g > COLOR_DETECT_THRESHOLD) {
        return "green";
    }
    if (b > r && b > g && b > COLOR_DETECT_THRESHOLD) {
        return "blue";
    }
    return "none";
}

// =================================================================
// ===            END: LOGIC MERGED FROM TASK 2B               ===
// =================================================================


// ----------------------
// Forward declarations
// ----------------------
void* control_loop(void* arg);

/**
 * @brief Establishes connection to the CoppeliaSim server
 */
int connect_to_server(SocketClient* c, const char* ip, int port) {
#ifdef _WIN32
    // Initialize Winsock on Windows
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        printf("WSAStartup failed\n");
        return 0;
    }
#endif
    
    // Create TCP socket
    c->sock = socket(AF_INET, SOCK_STREAM, 0);
    if (c->sock < 0) {
        printf("Socket creation failed\n");
        return 0;
    }

    // Setup server address structure
    struct sockaddr_in serv_addr;
    memset(&serv_addr, 0, sizeof(serv_addr));
    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(port);
    inet_pton(AF_INET, ip, &serv_addr.sin_addr);

    // Attempt to connect to server
    if (connect(c->sock, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) < 0) {
        printf("Connection failed\n");
        CLOSESOCKET(c->sock);
#ifdef _WIN32
        WSACleanup();
#endif
        return 0;
    }

    c->running = true;

    // Start the receive thread to handle incoming sensor data
#ifdef _WIN32
    c->recv_thread = CreateThread(NULL, 0, (LPTHREAD_START_ROUTINE)receive_loop, c, 0, NULL);
#else
    pthread_create(&c->recv_thread, NULL, receive_loop, c);
#endif

    return 1;
}

/**
 * @brief Get current time in seconds
 */
double get_current_time() {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return tv.tv_sec + tv.tv_usec / 1000000.0;
}


/**
 * @brief Main control loop thread
 * * --- THIS IS THE ADVANCED CONTROL LOOP FROM TASK 2B ---
 * */
void* control_loop(void* arg) {
    SocketClient* c = (SocketClient*)arg;

    // Local variables for motor control
    float left_speed = 0.0;
    float right_speed = 0.0;
    double error = 0.0;
    double correction = 0.0;
    double derivative_error = 0.0;

    printf("Control loop started. Initial State: LINE_FOLLOWING (White Line)\n");

    // Initialize last_time for PID dt calculation
    last_time = get_current_time();

    int loop_counter = 0; // <<< COUNTER FOR SENSOR DEBUGGER

    while (c->running) {
        
        // ========================================
        // 0. PID TIME CALCULATION
        // ========================================
        double current_time = get_current_time();
        double dt = current_time - last_time;
        last_time = current_time;

        // ========================================
        // 1. SENSOR READINGS
        // ========================================
        float ir1 = c->line_sensors[0];  // left_corner
        float ir2 = c->line_sensors[1];  // left
        float ir3 = c->line_sensors[2];  // middle
        float ir4 = c->line_sensors[3];  // right
        float ir5 = c->line_sensors[4];  // right_corner
        float proximity = c->proximity_distance;
        float R = c->color_r;
        float G = c->color_g;
        float B = c->color_b;

        // ==========================================
        // ===      SENSOR DEBUGGER START       ===
        // ==========================================
        if (loop_counter % 10 == 0) // Print every 10 loops
        {
            printf("DEBUG | Proximity: %6.3f | RGB: (R:%.3f, G:%.3f, B:%.3f)\n", 
                   proximity, R, G, B);
        }
        // ==========================================
        // ===       SENSOR DEBUGGER END        ===
        // ==========================================

        // Continuously identify the color of the surface beneath the bot
        const char* detected_surface_color = identify_color(R, G, B);

        // ========================================
        // 2. LINE MODE SWITCHING
        // ========================================
        if (line_mode == FOLLOW_WHITE_LINE && ir1 > LINE_WHITE_THRESH && ir5 > LINE_WHITE_THRESH) {
            line_mode = FOLLOW_BLACK_LINE;
            printf("MODE SWITCH: Background is white, following BLACK line.\n");
        } else if (line_mode == FOLLOW_BLACK_LINE && ir1 < LINE_BLACK_THRESH && ir5 < LINE_BLACK_THRESH) {
            line_mode = FOLLOW_WHITE_LINE;
            printf("MODE SWITCH: Background is black, following WHITE line.\n");
        }

        // ========================================
        // 3. ROBOT STATE MACHINE
        // ========================================
        switch (current_state) {
            
            // --- STATE: DEFAULT LINE FOLLOWING ---
            case LINE_FOLLOWING:
            case LINE_FOLLOWING_WITH_BOX: 
            {
                // --- PID Controller Logic ---
                if (line_mode == FOLLOW_WHITE_LINE) {
                    error = (ir1 + ir2) - (ir4 + ir5);
                } else { // FOLLOW_BLACK_LINE
                    error = ((1.0 - ir1) + (1.0 - ir2)) - ((1.0 - ir4) + (1.0 - ir5));
                }

                // I-Term (Integral) with Anti-Windup
                integral_error += error * dt;
                if (integral_error > INTEGRAL_MAX) integral_error = INTEGRAL_MAX;
                if (integral_error < -INTEGRAL_MAX) integral_error = -INTEGRAL_MAX;

                // D-Term (Derivative)
                derivative_error = 0.0; // Reset for this loop
                if (dt > 0.001) { // Avoid division by zero
                    derivative_error = (error - previous_error) / dt;
                }

                // Total PID Correction
                correction = (KP * error) + (KI * integral_error) + (KD * derivative_error);
                                
                previous_error = error;
                left_speed = BASE_SPEED - (float)correction;
                right_speed = BASE_SPEED + (float)correction;
                set_motor(c, left_speed, right_speed);

                // --- State Transitions ---
                if (current_state == LINE_FOLLOWING && proximity < PROXIMITY_THRESHOLD && proximity > 0.01) {
                    set_motor(c, 0, 0); // Stop
                    current_state = BOX_APPROACHING;
                    integral_error = 0; previous_error = 0; // Reset PID
                    printf("STATE CHANGE: -> BOX_APPROACHING (PID reset)\n");
                }
                else if (current_state == LINE_FOLLOWING_WITH_BOX) {
                    if (strcmp(detected_surface_color, held_box_color) == 0) {
                        set_motor(c, 0, 0); // Stop
                        current_state = DROP_ZONE_DETECTED;
                        integral_error = 0; previous_error = 0; // Reset PID
                        printf("STATE CHANGE: -> DROP_ZONE_DETECTED (%s) (PID reset)\n", held_box_color);
                    }
                }
                break;
            }

            // --- STATE: STOPPED AT A BOX (WITH "NUDGE BACK") ---
            case BOX_APPROACHING:
                set_motor(c, 0, 0); // 1. Stop all forward motion
                SLEEP(250);         // 2. Wait for momentum to die down

                // --- "NUDGE BACK" LOGIC ---
                printf("Nudging back for pickup alignment...\n");
                // 3. Reverse slowly
                set_motor(c, -BASE_SPEED / 2, -BASE_SPEED / 2); 
                
                // 4. *** THIS IS YOUR LINE TO TUNE ***
                //    If RGB is (0,0,0), it backed up TOO FAR. -> DECREASE this value.
                //    If Pick fails, it's not perfect. -> TUNE this value slightly.
                SLEEP(300); // Reverse for 300ms
                
                set_motor(c, 0, 0); // 5. Stop completely
                SLEEP(250);         // 6. Settle for a stable color reading
                // --- END NUDGE LOGIC ---

                detected_box_count++;
                printf("Box %d detected. Identifying color...\n", detected_box_count);
                current_state = COLOR_IDENTIFYING;
                break;

            // --- STATE: READING BOX COLOR (WITH AVOIDANCE) ---
            case COLOR_IDENTIFYING:
            {
                printf("DEBUG (Reading Box): RGB values read: (R:%.3f, G:%.3f, B:%.3f)\n", R, G, B);
                const char* box_color = identify_color(R, G, B);
                printf("Box color identified: %s\n", box_color);

                if (strcmp(box_color, "none") != 0) {
                    send_color(c, box_color);
                }

                if (detected_box_count == 3) {
                    printf("This is the 3rd box. Picking up...\n");
                    pick_box(c);
                    strcpy(held_box_color, box_color);
                    current_state = LINE_FOLLOWING_WITH_BOX;
                    printf("STATE CHANGE: -> LINE_FOLLOWING_WITH_BOX (holding %s)\n", held_box_color);
                    SLEEP(1000); 
                    set_motor(c, -BASE_SPEED, -BASE_SPEED);
                    SLEEP(200);
                } else {
                    printf("Not the 3rd box. Performing avoidance maneuver...\n");
                    
                    set_motor(c, -BASE_SPEED, -BASE_SPEED);
                    SLEEP(300);
                    set_motor(c, BASE_SPEED, -BASE_SPEED);
                    SLEEP(400); 
                    set_motor(c, BASE_SPEED, BASE_SPEED);
                    SLEEP(800); 
                    set_motor(c, -BASE_SPEED, BASE_SPEED);
                    SLEEP(400); 
                    set_motor(c, BASE_SPEED, BASE_SPEED);
                    SLEEP(300);

                    printf("Avoidance complete. Resuming line following.\n");
                    current_state = LINE_FOLLOWING;
                    printf("STATE CHANGE: -> LINE_FOLLOWING\n");
                }
                break;
            }

            // --- STATE: STOPPED AT DROP ZONE ---
            case DROP_ZONE_DETECTED:
                set_motor(c, 0, 0);
                SLEEP(500); // Pause on the drop zone
                current_state = BOX_DROPPING;
                printf("STATE CHANGE: -> BOX_DROPPING\n");
                break;

            // --- STATE: DROPPING THE BOX ---
            case BOX_DROPPING:
                printf("Dropping %s box.\n", held_box_color);
                drop_box(c);
                SLEEP(1000); // Wait for drop animation

                strcpy(held_box_color, "none");
                current_state = LINE_FOLLOWING;
                printf("STATE CHANGE: -> LINE_FOLLOWING (Task complete)\n");
                
                set_motor(c, -BASE_SPEED, -BASE_SPEED);
                SLEEP(300);
                break;
        }

        loop_counter++; // <<< INCREMENT DEBUGGER COUNTER
        SLEEP(20);  // Loop delay (50Hz)
    }
    return NULL;
}

/**
 * @brief Main function - Entry point of the program
 */
int main() {
    // Attempt to connect to CoppeliaSim server
    if (!connect_to_server(&client, "127.0.0.1", 50002)) {
        printf("Failed to connect to CoppeliaSim server. Make sure:\n");
        printf("1. CoppeliaSim is running\n");
        printf("2. The simulation scene is loaded\n");
        printf(".D The ZMQ remote API is enabled on port 50002\n");
        return -1;
    }
    
    printf("Successfully connected to CoppeliaSim server!\n");
    printf("Starting control thread...\n");
    
    // Start the control thread for robot behavior
#ifdef _WIN32
    HANDLE control_thread = CreateThread(NULL, 0, (LPTHREAD_START_ROUTINE)control_loop, &client, 0, NULL);
#else
    pthread_t control_thread;
    pthread_create(&control_thread, NULL, control_loop, &client);
#endif

    // Main loop: Display sensor data continuously
    printf("Monitoring sensor data... (Press Ctrl+C to exit)\n");
    while (1) {
        SLEEP(100);  // Update display every 100ms
    }

    // Cleanup
    printf("Disconnecting...\n");
    disconnect(&client);
    return 0;
}