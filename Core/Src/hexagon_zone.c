#include "hexagon_zone.h"
#include <stddef.h>
#include <math.h>

// Heuristic: intersection detected if multiple sensors are strong and position is near center
// Improved heuristic: intersection detected if sensor values are continuous, symmetric, and monotonic from center to edges
// Improved heuristic: intersection detected if pattern is present for multiple consecutive epochs
static bool detect_intersection(const SensorProcessor *sp) {
    static int intersection_count = 0;
    const int required_epochs = 4; // Require 4 consecutive detections
    int n = NUM_SENSORS;
    int mid = n / 2;
    int max_offset = (mid < (n - 1 - mid)) ? mid : (n - 1 - mid);
    bool symmetric = true;
    bool monotonic = true;
    float last_left = sp->filtered[mid];
    float last_right = sp->filtered[mid];
    for (int offset = 1; offset <= max_offset; ++offset) {
        float left = sp->filtered[mid - offset];
        float right = sp->filtered[mid + offset];
        if (fabsf(left - right) > 0.15f) symmetric = false;
        if (!((left <= last_left && right <= last_right) || (left >= last_left && right >= last_right))) monotonic = false;
        last_left = left;
        last_right = right;
    }
    bool center = (sp->last_position > -0.2f && sp->last_position < 0.2f);
    if (symmetric && monotonic && center) {
        intersection_count++;
        if (intersection_count >= required_epochs) {
            intersection_count = 0;
            return true;
        }
    } else {
        intersection_count = 0;
    }
    return false;
}

// Choose right path: bias steering or select rightmost strong sensor
static bool choose_right_path(const SensorProcessor *sp) {
    // Find the rightmost strong sensor
    for (int i = NUM_SENSORS - 1; i >= 0; --i) {
        if (sp->filtered[i] > 0.7f) {
            // Right path detected
            return true;
        }
    }
    return false;
}

void HexagonZone_Init(HexagonZoneState *state) {
    if (state) {
        state->active = false;
        state->right_chosen = false;
    }
}

bool HexagonZone_Run(HexagonZoneState *state, const SensorProcessor *sp) {
    if (!state || !sp) return false;
    if (detect_intersection(sp)) {
        state->active = true;
        state->right_chosen = choose_right_path(sp);
        return state->right_chosen;
    } else {
        state->active = false;
        state->right_chosen = false;
        return false;
    }
}
