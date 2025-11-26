#include "sensor_processing.h"

static inline float clamp01(float v){ return v < 0.f ? 0.f : (v > 1.f ? 1.f : v); }

// Normalized sensor weights [-1..+1], left -> right (6 sensors)
const float SENSOR_WEIGHTS[NUM_SENSORS] = {
    -1.00f, -0.60f, -0.20f,
     0.20f,  0.60f,  1.00f
};

// Enhanced per-sensor normalization using reference values (like Arduino approach)  
static float norm_white_black_enhanced(uint16_t raw, uint16_t white_ref, uint16_t black_ref, bool sensor_valid){
    if (!sensor_valid) {
        // Fallback for invalid sensors: basic normalization
        return clamp01((float)raw / 2048.0f); // Mid-scale assumption
    }
    
    float denominator = (float)(black_ref - white_ref);
    if (fabsf(denominator) < 1.0f) {
        // Avoid division by zero - use fallback
        return clamp01((float)raw / 2048.0f);
    }
    
    // Normalize: white_ref -> 0, black_ref -> 1
    float normalized = ((float)raw - (float)white_ref) / denominator;
    return clamp01(normalized);
}

// Legacy function for compatibility - now calls enhanced version
static float norm_white_black(uint16_t raw, uint16_t wmin, uint16_t bmax){
    float den = (float)((bmax > wmin) ? (bmax - wmin) : 0);
    if (den <= 0.5f) {
        // Fallback: assume white span of ~1 to avoid div0
        den = 1.0f;
    }
    float x = ((float)raw - (float)wmin) / den;
    return clamp01(x);
}

// Calibration helper functions
static float get_calibration_range(const CalibrationData* cal, int sensor_idx) {
    return (float)(cal->black_max[sensor_idx] - cal->white_min[sensor_idx]);
}

// Check if calibration data is ready for use
static bool is_calibration_ready(const CalibrationData* cal) {
    if (!cal) return false;
    
    // Check if at least some sensors are valid
    int valid_sensors = 0;
    for (int i = 0; i < NUM_SENSORS; i++) {
        if (cal->sensor_valid[i]) {
            valid_sensors++;
        }
    }
    
    // Need at least half the sensors to be valid
    return valid_sensors >= (NUM_SENSORS / 2);
}

// Public helpers for color similarities
float sp_whiteness(uint16_t raw, const CalibrationData* cal, uint8_t index){
    if(!cal || index>=NUM_SENSORS) return 0.f;
    
    // Use enhanced normalization: closer to white_ref = higher whiteness
    float norm = norm_white_black_enhanced(raw, cal->white_ref[index], cal->black_ref[index], cal->sensor_valid[index]);
    
    // Invert: 0=black -> whiteness=0, 1=white -> whiteness=1 
    return 1.0f - norm;
}

float sp_blackness(uint16_t raw, const CalibrationData* cal, uint8_t index){
    if(!cal || index>=NUM_SENSORS) return 0.f;
    // blackness as similarity to black calibration bounds
    const float den = (float)((cal->black_max[index] > cal->black_min[index]) ? (cal->black_max[index]-cal->black_min[index]) : 1);
    float x = ((float)raw - (float)cal->black_min[index]) / den; // 0 near black_min, 1 near black_max
    x = clamp01(x);
    // Consider center of black band as best match; map to a tent function
    float d = fabsf(x - 0.5f) / 0.5f; // 0 at center, 1 at edges
    float sim = 1.0f - clamp01(d);
    return sim;
}

float sp_redness(uint16_t raw, const CalibrationData* cal, uint8_t index){
    if(!cal || index>=NUM_SENSORS) return 0.f;
    const float den = (float)((cal->red_max[index] > cal->red_min[index]) ? (cal->red_max[index]-cal->red_min[index]) : 1);
    float x = ((float)raw - (float)cal->red_min[index]) / den; // 0..1 across red band
    x = clamp01(x);
    float d = fabsf(x - 0.5f) / 0.5f;
    float sim = 1.0f - clamp01(d);
    return sim;
}

void init_sensor_processor(SensorProcessor* p){
    if(!p) return;
    for (int i=0;i<NUM_SENSORS;i++) { p->filtered[i]=0.f; p->instant[i]=0.f; }
    p->last_position=0.f; p->last_strength=0.f; p->red_detected=false;
}

bool compute_line_position(const uint16_t* raw,
                           const CalibrationData* cal,
                           SensorProcessor* p,
                           float* position,
                           float* strength){
    if(!raw || !cal || !p) return false;

    float total = 0.f, weighted = 0.f;

    for (int i=0;i<NUM_SENSORS;i++){
        // Use enhanced per-sensor normalization with reference values
        float intensity = norm_white_black_enhanced(raw[i], 
                                                   cal->white_ref[i], 
                                                   cal->black_ref[i], 
                                                   cal->sensor_valid[i]);
        
        p->instant[i] = intensity;
        
        // Adaptive EMA filter: faster update on large jumps to improve responsiveness (checker/zigzag)
        float prev = p->filtered[i];
        float diff = fabsf(intensity - prev);
        float alpha = (diff > FILTER_JUMP_THRESH) ? FILTER_ALPHA_FAST : FILTER_ALPHA_BASE;
        p->filtered[i] = alpha * prev + (1.f - alpha) * intensity;
        
        // Weight by sensor quality for more robust position calculation
        float sensor_weight = cal->sensor_valid[i] ? 1.0f : 0.5f; // Reduce weight of invalid sensors
        float weighted_intensity = p->filtered[i] * sensor_weight;
        
        total += weighted_intensity;
        weighted += weighted_intensity * SENSOR_WEIGHTS[i];
    }

    float strength_v = clamp01(total / (float)NUM_SENSORS);
    p->last_strength = strength_v;

    bool valid = (strength_v >= MIN_SIGNAL_STRENGTH);
    if (valid){
        float denom = total + 1e-6f; // avoid div0
        float pos = weighted / denom; // already in [-1..1] range
        // clamp for safety
        if(pos < -1.f) pos = -1.f; else if(pos > 1.f) pos = 1.f;
        p->last_position = pos;
        if(position) *position = pos;
    } else {
        if(position) *position = p->last_position; // keep last
    }

    if(strength) *strength = strength_v;

    // Disable red zone heuristic per updated strategy (red indistinguishable from white)
    p->red_detected = false;

    return valid;
}

bool sp_compute_position_white(const uint16_t* raw,
                               const CalibrationData* cal,
                               float* position,
                               float* strength){
    if(!raw || !cal) return false;
    float total=0.f, weighted=0.f;
    for(int i=0;i<NUM_SENSORS;i++){
        float w = sp_whiteness(raw[i], cal, (uint8_t)i);
        
        // Weight by sensor quality for more robust white line detection
        float sensor_weight = cal->sensor_valid[i] ? 1.0f : 0.3f;
        float weighted_w = w * sensor_weight;
        
        total += weighted_w;
        weighted += weighted_w * SENSOR_WEIGHTS[i];
    }
    float str = clamp01(total / (float)NUM_SENSORS);
    if(strength) *strength = str;
    if(total > 1e-4f){
        float pos = weighted / total;
        if(pos < -1.f) pos = -1.f; else if(pos > 1.f) pos = 1.f;
        if(position) *position = pos;
        return true;
    }
    if(position) *position = 0.f;
    return false;
}

bool sp_compute_position_red(const uint16_t* raw,
                             const CalibrationData* cal,
                             float* position,
                             float* strength){
    if(!raw || !cal) return false;
    float total=0.f, weighted=0.f, red_sum=0.f;
    for(int i=0;i<NUM_SENSORS;i++){
        float r = sp_redness(raw[i], cal, (uint8_t)i);
        red_sum += r;
        total += r;
        weighted += r * SENSOR_WEIGHTS[i];
    }
    float avg = red_sum / (float)NUM_SENSORS;
    if(strength) *strength = avg;
    if(total > 1e-4f){
        float pos = weighted / total;
        if(pos < -1.f) pos = -1.f; else if(pos > 1.f) pos = 1.f;
        if(position) *position = pos;
        return true;
    }
    if(position) *position = 0.f;
    return false;
}

// Diagnostic function to get sensor quality metrics
void sp_get_sensor_diagnostics(const CalibrationData* cal, SensorDiagnostics* diag) {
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
