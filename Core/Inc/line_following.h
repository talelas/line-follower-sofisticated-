#ifndef LINE_FOLLOWING_H
#define LINE_FOLLOWING_H

#include <stdbool.h>
#include <math.h>
#include "sensor_processing.h"  // Use unified sensor processing

/* Line Following Parameters */
#define INITIAL_SPEED 0.4f        // 40% speed after black box
#define NORMAL_SPEED 0.6f         // 60% speed for straight lines
#define KP_STRAIGHT 0.8f          // Proportional gain for straight sections
#define KD_STRAIGHT 0.4f          // Derivative gain for straight sections
    uint32_t straightLineTime;    // Counts of control cycles spent in straight line
    uint32_t lastUpdateTime;      // Legacy; unused with fixed dt
#define SPEED_RAMP_RATE 0.01f     // Speed increase rate per control cycle

typedef struct {
    float currentSpeed;
    float lastError;
    float derivative;
    float integral;
    bool isStraightLine;
    uint32_t straightLineTime;    // Time spent in straight line
    uint32_t lastUpdateTime;      // For timing calculations
} LineFollowingState;

/* Initialize line following state */
static inline void init_line_following(LineFollowingState* state) {
    state->currentSpeed = INITIAL_SPEED;
    state->straightLineTime = 0;  // cycles
    state->lastUpdateTime = 0;    // unused
    state->integral = 0.0f;
    state->isStraightLine = true;
    state->straightLineTime = 0;
    state->lastUpdateTime = HAL_GetTick();
}

/* Compute weighted line position error using unified sensor processing */
static inline float compute_weighted_error(const SensorProcessor* proc) {
    // Use the unified position from sensor processing (already in [-1..1])
    return proc->last_position;
}

/* Process line following and return motor control values */
static inline void process_line_following(LineFollowingState* state, 
                          const SensorProcessor* proc,
                          float* left_speed,
                          float* right_speed) {
    // Compute current error using unified sensor processing
    float error = compute_weighted_error(proc);
    
    // Compute time delta
    uint32_t current_time = HAL_GetTick();
    float dt = (current_time - state->lastUpdateTime) / 1000.0f;
    state->lastUpdateTime = current_time;
    
    // Compute derivative (with smoothing) - KEPT YOUR SMOOTHING
    float current_derivative = (error - state->lastError) / dt;
    state->derivative = 0.7f * state->derivative + 0.3f * current_derivative;
    
    // Basic PD control
    float control_output = KP_STRAIGHT * error + KD_STRAIGHT * state->derivative;
    
    // Check if we're on a straight line - use signal strength for confidence
    bool is_straight = (fabsf(error) < LINE_THRESHOLD && 
                       fabsf(state->derivative) < CURVE_DETECTION_THRESHOLD &&
                       proc->last_strength > 0.3f);  // Add strength check
    
    // Update straight line timing and speed logic - KEPT YOUR SPEED LOGIC
    if (is_straight) {
        if (!state->isStraightLine) {
            state->straightLineTime = current_time;
        }
        state->isStraightLine = true;
        
        // Gradually increase speed if we've been straight for a while
        if (current_time - state->straightLineTime > 500) {  // 500ms of straight line
            state->currentSpeed = fminf(state->currentSpeed + SPEED_RAMP_RATE, NORMAL_SPEED);
        }
    } else {
        state->isStraightLine = false;
        state->currentSpeed = INITIAL_SPEED;  // Reduce speed for curves
    }
    
    // Apply control output to motor speeds
    *left_speed = state->currentSpeed - control_output;
    *right_speed = state->currentSpeed + control_output;
    
    // Constrain motor speeds
    *left_speed = fmaxf(0.0f, fminf(1.0f, *left_speed));
    *right_speed = fmaxf(0.0f, fminf(1.0f, *right_speed));
    
    // Store error for next iteration
    state->lastError = error;
}

/* Check if we're detecting a curve ahead */
static inline bool is_curve_detected(const LineFollowingState* state) {
    return fabs(state->derivative) > CURVE_DETECTION_THRESHOLD;
}

#endif // LINE_FOLLOWING_H