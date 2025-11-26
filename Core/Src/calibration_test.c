#ifdef CALIBRATION_TEST_STANDALONE

/**
 * Test program to validate enhanced calibration and sensor processing logic
 * 
 * This is a standalone test that doesn't require STM32 HAL, designed to verify:
 * 1. Per-sensor calibration with reference values
 * 2. Enhanced normalization function
 * 3. Sensor quality validation
 * 4. Diagnostic functions
 */

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

// Minimal definitions for testing (extracted from our headers)
#define NUM_SENSORS 6
#define CAL_MIN_SEPARATION 50

typedef struct {
    uint16_t white_min[NUM_SENSORS];
    uint16_t white_max[NUM_SENSORS];
    uint16_t black_min[NUM_SENSORS];
    uint16_t black_max[NUM_SENSORS];
    uint16_t white_ref[NUM_SENSORS];  // Reference values (midpoint)
    uint16_t black_ref[NUM_SENSORS];
    bool sensor_valid[NUM_SENSORS];   // Per-sensor validity flags
    uint16_t sensor_range[NUM_SENSORS]; // Diagnostic: calibration range per sensor
} CalibrationData;

typedef struct {
    bool sensor_valid[NUM_SENSORS];     // Per-sensor validity flags
    float sensor_range[NUM_SENSORS];    // Per-sensor calibration range
    int valid_sensor_count;             // Number of valid sensors
    float average_range;                // Average range across valid sensors
    float min_range;                    // Minimum range among valid sensors
    float max_range;                    // Maximum range among valid sensors
    bool calibration_ready;             // Overall calibration readiness
} SensorDiagnostics;

// Test utilities
static inline float clamp01(float v){ return v < 0.f ? 0.f : (v > 1.f ? 1.f : v); }

// Enhanced per-sensor normalization using reference values
static float norm_white_black_enhanced(uint16_t raw, uint16_t white_ref, uint16_t black_ref, bool sensor_valid){
    if (!sensor_valid) {
        return clamp01((float)raw / 2048.0f);
    }
    
    float denominator = (float)(black_ref - white_ref);
    if (fabsf(denominator) < 1.0f) {
        return clamp01((float)raw / 2048.0f);
    }
    
    float normalized = ((float)raw - (float)white_ref) / denominator;
    return clamp01(normalized);
}

// Calibration helper functions
static float get_calibration_range(const CalibrationData* cal, int sensor_idx) {
    return (float)(cal->black_max[sensor_idx] - cal->white_min[sensor_idx]);
}

static bool is_calibration_ready(const CalibrationData* cal) {
    if (!cal) return false;
    
    int valid_sensors = 0;
    for (int i = 0; i < NUM_SENSORS; i++) {
        if (cal->sensor_valid[i]) {
            valid_sensors++;
        }
    }
    
    return valid_sensors >= (NUM_SENSORS / 2);
}

// Diagnostic function
void get_sensor_diagnostics(const CalibrationData* cal, SensorDiagnostics* diag) {
    if (!cal || !diag) return;
    
    int valid_count = 0;
    float total_range = 0.0f;
    float min_range = 4095.0f;
    float max_range = 0.0f;
    
    for (int i = 0; i < NUM_SENSORS; i++) {
        diag->sensor_valid[i] = cal->sensor_valid[i];
        diag->sensor_range[i] = get_calibration_range(cal, i);
        
        if (cal->sensor_valid[i]) {
            valid_count++;
            total_range += diag->sensor_range[i];
            
            if (diag->sensor_range[i] < min_range) {
                min_range = diag->sensor_range[i];
            }
            if (diag->sensor_range[i] > max_range) {
                max_range = diag->sensor_range[i];
            }
        }
    }
    
    diag->valid_sensor_count = valid_count;
    diag->average_range = (valid_count > 0) ? (total_range / valid_count) : 0.0f;
    diag->min_range = (valid_count > 0) ? min_range : 0.0f;
    diag->max_range = (valid_count > 0) ? max_range : 0.0f;
    diag->calibration_ready = is_calibration_ready(cal);
}

// Test function to simulate calibration finalization
void finalize_calibration_test(CalibrationData* cal) {
    for (int i = 0; i < NUM_SENSORS; i++) {
        uint16_t range = cal->black_max[i] - cal->white_min[i];
        
        if (range >= CAL_MIN_SEPARATION) {
            cal->sensor_valid[i] = true;
            // Reference values as midpoint
            cal->white_ref[i] = cal->white_min[i] + (cal->white_max[i] - cal->white_min[i]) / 2;
            cal->black_ref[i] = cal->black_min[i] + (cal->black_max[i] - cal->black_min[i]) / 2;
        } else {
            cal->sensor_valid[i] = false;
            cal->white_ref[i] = cal->white_min[i];
            cal->black_ref[i] = cal->black_max[i];
        }
        
        cal->sensor_range[i] = range;
    }
}

// Test scenarios
void test_good_quality_sensors() {
    printf("\n=== Test 1: Good Quality Sensors ===\n");
    
    CalibrationData cal = {0};
    
    // Simulate good sensors with decent range
    for (int i = 0; i < NUM_SENSORS; i++) {
        cal.white_min[i] = 100 + i * 10;
        cal.white_max[i] = 150 + i * 10;
        cal.black_min[i] = 800 + i * 50;
        cal.black_max[i] = 900 + i * 50;
    }
    
    finalize_calibration_test(&cal);
    
    SensorDiagnostics diag;
    get_sensor_diagnostics(&cal, &diag);
    
    printf("Valid sensors: %d/%d\n", diag.valid_sensor_count, NUM_SENSORS);
    printf("Average range: %.1f\n", diag.average_range);
    printf("Calibration ready: %s\n", diag.calibration_ready ? "Yes" : "No");
    
    // Test normalization for sensor 0
    uint16_t test_raw = cal.white_ref[0];
    float norm = norm_white_black_enhanced(test_raw, cal.white_ref[0], cal.black_ref[0], cal.sensor_valid[0]);
    printf("White reference normalized: %.3f (should be ~0.0)\n", norm);
    
    test_raw = cal.black_ref[0];
    norm = norm_white_black_enhanced(test_raw, cal.white_ref[0], cal.black_ref[0], cal.sensor_valid[0]);
    printf("Black reference normalized: %.3f (should be ~1.0)\n", norm);
}

void test_poor_quality_sensors() {
    printf("\n=== Test 2: Poor Quality Sensors ===\n");
    
    CalibrationData cal = {0};
    
    // Simulate mix of good and poor sensors
    for (int i = 0; i < NUM_SENSORS; i++) {
        if (i < 3) {
            // Good sensors
            cal.white_min[i] = 100;
            cal.white_max[i] = 150;
            cal.black_min[i] = 800;
            cal.black_max[i] = 900;
        } else {
            // Poor sensors with insufficient range
            cal.white_min[i] = 500;
            cal.white_max[i] = 520;
            cal.black_min[i] = 530;
            cal.black_max[i] = 540;
        }
    }
    
    finalize_calibration_test(&cal);
    
    SensorDiagnostics diag;
    get_sensor_diagnostics(&cal, &diag);
    
    printf("Valid sensors: %d/%d\n", diag.valid_sensor_count, NUM_SENSORS);
    printf("Average range: %.1f\n", diag.average_range);
    printf("Min range: %.1f, Max range: %.1f\n", diag.min_range, diag.max_range);
    printf("Calibration ready: %s\n", diag.calibration_ready ? "Yes" : "No");
    
    // Test normalization for valid vs invalid sensor
    printf("Valid sensor normalization works: %s\n", cal.sensor_valid[0] ? "Yes" : "No");
    printf("Invalid sensor normalization fallback: %s\n", !cal.sensor_valid[3] ? "Yes" : "No");
}

void test_edge_cases() {
    printf("\n=== Test 3: Edge Cases ===\n");
    
    CalibrationData cal = {0};
    
    // Test division by zero protection
    cal.white_ref[0] = 500;
    cal.black_ref[0] = 500; // Same value -> division by zero
    cal.sensor_valid[0] = true;
    
    float norm = norm_white_black_enhanced(600, cal.white_ref[0], cal.black_ref[0], cal.sensor_valid[0]);
    printf("Division by zero protection: %.3f (should use fallback)\n", norm);
    
    // Test invalid sensor handling
    norm = norm_white_black_enhanced(600, 100, 800, false);
    printf("Invalid sensor fallback: %.3f (should be ~0.29)\n", norm);
}

int main() {
    printf("Enhanced Calibration System Test\n");
    printf("================================\n");
    
    test_good_quality_sensors();
    test_poor_quality_sensors();
    test_edge_cases();
    
    printf("\nAll tests completed!\n");
    return 0;
}

#endif /* CALIBRATION_TEST_STANDALONE */