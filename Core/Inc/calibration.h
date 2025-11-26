#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "stm32f1xx_hal.h"
#include <stdbool.h>

#define NUM_SENSORS 6
#define SAMPLES_PER_COLOR 1000  // 5 seconds * 200Hz (reduced for faster calibration)
#define WAIT_SAMPLES 400        // 2 seconds waiting time (reduced)
#define LED_PIN GPIO_PIN_13     // Built-in LED pin, adjust as needed
#define LED_PORT GPIOC          // LED GPIO port, adjust as needed

// Enhanced calibration constants for poor quality sensors
#define CAL_MIN_SEPARATION 50   // Minimum difference between white and black for valid calibration
#define CAL_STABILITY_WINDOW 10 // Number of samples to check for stability

typedef struct {
    // Per-sensor calibration values (similar to Arduino approach)
    uint16_t white_ref[NUM_SENSORS];    // Reference white value (mid of min/max)
    uint16_t black_ref[NUM_SENSORS];    // Reference black value (mid of min/max)
    
    // Keep min/max for validation and debugging
    uint16_t white_min[NUM_SENSORS];
    uint16_t white_max[NUM_SENSORS];
    uint16_t black_min[NUM_SENSORS]; 
    uint16_t black_max[NUM_SENSORS];
    
    // Per-sensor calibration quality flags
    bool sensor_valid[NUM_SENSORS];     // True if sensor has good white/black separation
    float sensor_range[NUM_SENSORS];    // Normalized range (0-1) for each sensor
    
    // Red calibration unused in current strategy, keep placeholders for struct stability  
    uint16_t red_min[NUM_SENSORS];
    uint16_t red_max[NUM_SENSORS];
    
    bool calibration_complete;
} CalibrationData;

typedef enum {
    CAL_WHITE_COLLECT,
    CAL_WHITE_WAIT,
    // Red phases unused; we jump directly to black after white wait
    CAL_BLACK_COLLECT,
    CAL_COMPLETE
} CalibrationState;

typedef struct {
    CalibrationState state;
    uint32_t sample_counter;
    CalibrationData data;
} CalibrationManager;

void init_calibration(CalibrationManager *cal);
void update_calibration_values(uint16_t *min_vals, uint16_t *max_vals, const uint16_t *current_values);
void finalize_calibration_phase(CalibrationData *cal);
void update_calibration_led(CalibrationState state);
void calibration_step(CalibrationManager *cal, const uint16_t *sensor_values);

#endif // CALIBRATION_H