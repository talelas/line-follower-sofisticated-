/* Line Follower Robot - Core Implementation
 * Enhanced version with zone detection and adaptive control
 * Updated for STM32F103C8 with H-Bridge motor control
 */

#include "main.h"
#include <string.h>
#include <math.h>

#include "calibration.h"
#include "sensor_processing.h"
#include "motor_control.h"
#include "black_box_nav.h"

#define ENABLE_BRAIN_ZONE     0
#define ENABLE_CHECKERBOARD   0
#define ENABLE_ZIGZAG         0
#define ENABLE_CURVE_SECTION  0
#define ENABLE_HEXAGON        0

#if ENABLE_CHECKERBOARD
#include "checkerboard_zone.h"
#endif
#if ENABLE_ZIGZAG
#include "zigzag_zone.h"
#endif
#if ENABLE_HEXAGON
#include "hexagon_zone.h"
#endif
#if ENABLE_BRAIN_ZONE
#include "brain_zone.h"
#endif
#if ENABLE_CURVE_SECTION
#include "curved_section.h"
#endif

extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;

static inline float clampf(float value, float min_value, float max_value) {
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

#define HISTORY_SIZE     5    // For pattern detection
#define CONTROL_HZ     200.0f // Control loop frequency
#define DT           (1.0f/CONTROL_HZ)
#define CENTER_INDEX ((NUM_SENSORS-1)/2.0f)

/* Initial zone parameters */
#define BLACK_BOX_SPEED      0.4f    // 40% speed in black box
#define EDGE_THRESHOLD       0.2f    // Threshold for detecting white
#define CONFIDENCE_THRESHOLD 0.8f    // Required confidence for zone change
#define STABLE_COUNTS       10      // Number of stable readings needed

/* Zone definitions */
typedef enum {
    ZONE_START,    // Initial black box
    ZONE_STRAIGHT, // Simple line following
    ZONE_SINUOUS,  // Wavy/curved sections
    ZONE_HEXAGON,  // Hexagonal pattern
    ZONE_CHECKER,  // Checkerboard pattern
    ZONE_COLOR,    // Color-based zone
    ZONE_ZIGZAG,   // Final zigzag pattern
    ZONE_FINAL,    // End zone
    ZONE_LOST      // Recovery mode
} ZoneState;

// Per-zone PD is handled locally; no global ZoneParams table used anymore.

/* Zone-specific parameters */
    // Default steering clamp used by local PDs (no zone params)
    #define DEFAULT_MAX_STEER 0.8f

/* Global state */
volatile uint16_t adc_raw_volatile[NUM_SENSORS];  // Keep this
uint16_t adc_raw[NUM_SENSORS];  // Add this non-volatile copy
SensorProcessor sensor_proc;
ZoneState current_zone = ZONE_START;
CalibrationManager calibration_mgr;
bool is_calibrated = false;

#if ENABLE_BRAIN_ZONE
float last_error = 0.0f;
#endif

/* Initialize sensor processor on startup */
void init_system(void) {
    init_sensor_processor(&sensor_proc);
    init_calibration(&calibration_mgr);
    init_motor_control();  // Initialize motor control
}

/* Function prototypes */
void handle_recovery(void);

#include "curved_section.h"

/* Global state additions */
static BlackBoxState black_box_state;

#if ENABLE_CURVE_SECTION
static CurvedSectionState curve_state;
static CurveParams curve_params = DEFAULT_CURVE_PARAMS;
static bool curve_initialized = false;
#endif

#if ENABLE_CHECKERBOARD
static CheckerboardState checker_state;
static CheckerboardParams checker_params = CHECKERBOARD_DEFAULT;
#endif

#if ENABLE_ZIGZAG
static ZigzagState zigzag_state;
static ZigzagParams zigzag_params = ZIGZAG_DEFAULT;
static bool zigzag_initialized = false;
#endif

#if ENABLE_HEXAGON
static HexagonZoneState hexagon_state;
#endif

#if ENABLE_BRAIN_ZONE
static BrainZoneState brain_state;
static uint16_t brain_post_black_frames = 0; // counter for final-stop condition
#endif

// Local straight PD constants and state
#define STRAIGHT_KP           0.8f
#define STRAIGHT_KD           0.4f
#define STRAIGHT_BASE_SPEED   0.6f
#define STRAIGHT_TURN_SPEED   0.4f
#define STRAIGHT_CURVE_DTH    0.30f
static float straight_last_error = 0.0f;
static float straight_derivative = 0.0f;

/* Main function */
int main(void) {
    CubeMX_InitHardware();

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_raw_volatile, NUM_SENSORS) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }

    init_system();

#if ENABLE_CHECKERBOARD
    init_checkerboard(&checker_state);
#endif

#if ENABLE_ZIGZAG
    init_zigzag(&zigzag_state);
    zigzag_initialized = true;
#endif

#if ENABLE_HEXAGON
    HexagonZone_Init(&hexagon_state);
#endif

#if ENABLE_BRAIN_ZONE
    BrainZone_Init(&brain_state);
#endif

    while (1) {
        control_step();
        HAL_Delay(5); // 200Hz control loop
    }
}

/* Main control loop */
void control_step(void) {
    for (int i = 0; i < NUM_SENSORS; ++i) {
        adc_raw[i] = adc_raw_volatile[i];
    }

    // Always update sensor processing first
    float pos = 0.0f, str = 0.0f;
    (void)compute_line_position(adc_raw, &calibration_mgr.data, &sensor_proc, &pos, &str);

    // 1. Handle calibration if not complete
    if (!is_calibrated) {
        calibration_step(&calibration_mgr, adc_raw);
        
        // If calibration is complete, initialize normal operation
        if (calibration_mgr.data.calibration_complete) {
            is_calibrated = true;
            current_zone = ZONE_START;
            init_black_box_nav(&black_box_state);  // Initialize black box navigation
            return;
        }
        
        // During calibration, keep motors stopped
        stop_motors();
        return;
    }
    
    // 2. Handle black box navigation
    if (current_zone == ZONE_START) {
        float left_speed, right_speed;
        
        // Process black box navigation
        if (process_black_box(&black_box_state, adc_raw, &calibration_mgr.data, 
                            &left_speed, &right_speed)) {
            // Transition detected, initialize line following
            current_zone = ZONE_STRAIGHT;
        } else {
            // Still in black box, apply calculated speeds
            differential_drive(left_speed, right_speed);
            return;  // Skip normal control loop while in black box
        }
    }
    
    // 3. Handle straight line following
    if (current_zone == ZONE_STRAIGHT) {
        float left_speed, right_speed;

#if ENABLE_BRAIN_ZONE
        (void)BrainZone_ShouldActivate(&brain_state, &sensor_proc);
#endif

#if ENABLE_ZIGZAG
        {
            float zl, zr;
            process_zigzag(&zigzag_state, &zigzag_params, &sensor_proc, &zl, &zr);
            if (zigzag_state.active) {
                current_zone = ZONE_ZIGZAG;
                differential_drive(zl, zr);
                return;
            }
        }
#endif

#if ENABLE_CHECKERBOARD
        if (checkerboard_should_activate(&checker_state, &sensor_proc, &checker_params)) {
            current_zone = ZONE_CHECKER;
            float L, R;
            process_checkerboard(&checker_state, &checker_params, &sensor_proc, &L, &R);
            differential_drive(L, R);
            return;
        }
#endif

#if ENABLE_BRAIN_ZONE
        if (brain_state.active) {
            float wpos = 0.f, wstr = 0.f;
            if (BrainZone_ComputeWhitePosition(adc_raw, &calibration_mgr.data, &wpos, &wstr)) {
                float base_speed = STRAIGHT_BASE_SPEED * 0.8f;
                float error = wpos;
                float control = STRAIGHT_KP * error + STRAIGHT_KD * ((error - last_error) / DT);
                control = clampf(control, -DEFAULT_MAX_STEER, DEFAULT_MAX_STEER);
                left_speed = base_speed - control;
                right_speed = base_speed + control;
#if ENABLE_HEXAGON
                if (HexagonZone_Run(&hexagon_state, &sensor_proc)) {
                    right_speed += 0.10f;
                } else {
                    right_speed += 0.05f;
                }
#endif
                differential_drive(left_speed, right_speed);
                last_error = error;
                return;
            }
        }
#endif

#if ENABLE_HEXAGON
        if (HexagonZone_Run(&hexagon_state, &sensor_proc)) {
            left_speed = 0.35f;
            right_speed = 0.55f;
            differential_drive(left_speed, right_speed);
            return;
        }
#endif

        float error = sensor_proc.last_position;
        float d_raw = (error - straight_last_error) / DT;
        straight_derivative = 0.7f * straight_derivative + 0.3f * d_raw;
        float control = STRAIGHT_KP * error + STRAIGHT_KD * straight_derivative;
        control = clampf(control, -DEFAULT_MAX_STEER, DEFAULT_MAX_STEER);
        float base_speed = (fabsf(error) > 1.0f) ? STRAIGHT_TURN_SPEED : STRAIGHT_BASE_SPEED;
        left_speed = base_speed - control;
        right_speed = base_speed + control;
        straight_last_error = error;

#if ENABLE_CURVE_SECTION
        static uint8_t curve_detect_count = 0;
        if (fabsf(straight_derivative) > STRAIGHT_CURVE_DTH) {
            if (curve_detect_count < 255) curve_detect_count++;
        } else {
            curve_detect_count = 0;
        }

        if (curve_detect_count > 5) {
            current_zone = ZONE_SINUOUS;
            curve_detect_count = 0;
            if (!curve_initialized) {
                init_curved_section(&curve_state);
                curve_initialized = true;
            }
        }
#endif

        differential_drive(left_speed, right_speed);
        return;
    }
    
#if ENABLE_CURVE_SECTION
    // 4. Handle curved/sinuous sections
    if (current_zone == ZONE_SINUOUS) {
        float left_speed, right_speed;

        process_curved_section(&curve_state, &sensor_proc,
                             &curve_params, &left_speed, &right_speed);

        differential_drive(left_speed, right_speed);

        {
            static uint8_t curve_exit_count = 0;
            float severity = fabsf(curve_state.cumulative_derivative) / (float)CURVE_HISTORY_SIZE;
            if (severity < 0.15f && sensor_proc.last_strength > 0.35f) {
                if (curve_exit_count < 255) curve_exit_count++;
            } else {
                curve_exit_count = 0;
            }
            if (curve_exit_count > 6) {
                current_zone = ZONE_STRAIGHT;
                float e2 = sensor_proc.last_position;
                float d2 = (e2 - straight_last_error) / DT;
                straight_derivative = 0.7f * straight_derivative + 0.3f * d2;
                float u2 = STRAIGHT_KP * e2 + STRAIGHT_KD * straight_derivative;
                u2 = clampf(u2, -DEFAULT_MAX_STEER, DEFAULT_MAX_STEER);
                float bs2 = (fabsf(e2) > 1.0f) ? STRAIGHT_TURN_SPEED : STRAIGHT_BASE_SPEED;
                float l2 = bs2 - u2;
                float r2 = bs2 + u2;
                differential_drive(l2, r2);
                return;
            }
        }

        return;
    }
#endif

#if ENABLE_ZIGZAG
    // 5. Handle zigzag zone
    if (current_zone == ZONE_ZIGZAG) {
        float L, R;
        process_zigzag(&zigzag_state, &zigzag_params, &sensor_proc, &L, &R);
        if (!zigzag_state.active) {
            float e2 = sensor_proc.last_position;
            float d2 = (e2 - straight_last_error) / DT;
            straight_derivative = 0.7f * straight_derivative + 0.3f * d2;
            float u2 = STRAIGHT_KP * e2 + STRAIGHT_KD * straight_derivative;
            u2 = clampf(u2, -DEFAULT_MAX_STEER, DEFAULT_MAX_STEER);
            float bs2 = (fabsf(e2) > 1.0f) ? STRAIGHT_TURN_SPEED : STRAIGHT_BASE_SPEED;
            float l2 = bs2 - u2;
            float r2 = bs2 + u2;
            current_zone = ZONE_STRAIGHT;
            differential_drive(l2, r2);
            return;
        }
        differential_drive(L, R);
        return;
    }
#endif

#if ENABLE_CHECKERBOARD
    // 5. Handle checkerboard zone
    if (current_zone == ZONE_CHECKER) {
        if (checkerboard_should_exit(&checker_state, &sensor_proc, &checker_params)) {
            current_zone = ZONE_STRAIGHT;
            float e2 = sensor_proc.last_position;
            float d2 = (e2 - straight_last_error) / DT;
            straight_derivative = 0.7f * straight_derivative + 0.3f * d2;
            float u2 = STRAIGHT_KP * e2 + STRAIGHT_KD * straight_derivative;
            u2 = clampf(u2, -DEFAULT_MAX_STEER, DEFAULT_MAX_STEER);
            float bs2 = (fabsf(e2) > 1.0f) ? STRAIGHT_TURN_SPEED : STRAIGHT_BASE_SPEED;
            float l2 = bs2 - u2;
            float r2 = bs2 + u2;
            differential_drive(l2, r2);
            return;
        }
        float L, R;
        process_checkerboard(&checker_state, &checker_params, &sensor_proc, &L, &R);
        differential_drive(L, R);
        return;
    }
#endif

#if ENABLE_BRAIN_ZONE
    if (brain_state.active && BrainZone_ShouldExit(&brain_state, &sensor_proc)) {
        current_zone = ZONE_STRAIGHT;
        brain_post_black_frames = 0;
    }

    if (!brain_state.active && current_zone == ZONE_STRAIGHT) {
        if (BrainZone_IsUniformBlack(&sensor_proc)) {
            if (brain_post_black_frames < 0xFFFF) brain_post_black_frames++;
            if (brain_post_black_frames >= BRAIN_FINAL_BLACK_FRAMES) {
                stop_motors();
                return;
            }
        } else {
            brain_post_black_frames = 0;
        }
    }
#endif
    
    
    // All zones handle their own control above - no fallback needed
    
    // 5. Recovery if needed
    if (sensor_proc.last_strength < 0.2f) {
        handle_recovery();
    }
}

/* Recovery behavior */
void handle_recovery(void) {
    static int recovery_phase = 0;
    static int recovery_timer = 0;
    
    // Get signal strength from sensor processor
    float confidence = sensor_proc.last_strength;
    
    switch (recovery_phase) {
        case 0: // Initial search
            // Search in last known direction - use differential drive for left turn
            differential_drive(-0.2f, 0.2f);
            if (confidence > 0.3f) {
                recovery_phase = 0;
                return;
            }
            if (++recovery_timer > 100) {
                recovery_phase = 1;
                recovery_timer = 0;
            }
            break;
            
        case 1: // Wider search
            // Implement spiral search pattern
            float t = recovery_timer * 0.01f;
            float search_speed = 0.3f;
            differential_drive(
                search_speed * cosf(t),
                search_speed * sinf(t)
            );
            if (confidence > 0.3f) {
                recovery_phase = 0;
                return;
            }
            if (++recovery_timer > 200) {
                recovery_phase = 2;
            }
            break;
            
        case 2: // Give up
            stop_motors();
            break;
    }
}



/* Utility functions */
float normalize_sensor(uint16_t raw) {
    const uint16_t min_val = 100;
    const uint16_t max_val = 3000;
    float norm = (float)(raw - min_val) / (float)(max_val - min_val);
    return clampf(norm, 0.0f, 1.0f);
}

