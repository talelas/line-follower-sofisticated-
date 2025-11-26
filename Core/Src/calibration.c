#include "calibration.h"

void init_calibration(CalibrationManager *cal) {
    if (!cal) return;
    cal->state = CAL_WHITE_COLLECT;
    cal->sample_counter = 0;

    for (int i = 0; i < NUM_SENSORS; i++) {
        cal->data.white_min[i] = 0xFFFF;
        cal->data.white_max[i] = 0;
        cal->data.black_min[i] = 0xFFFF;
        cal->data.black_max[i] = 0;

        cal->data.white_ref[i] = 512;
        cal->data.black_ref[i] = 2048;

        cal->data.sensor_valid[i] = false;
        cal->data.sensor_range[i] = 0.0f;

        cal->data.red_min[i] = 0xFFFF;
        cal->data.red_max[i] = 0;
    }
    cal->data.calibration_complete = false;
}

void update_calibration_values(uint16_t *min_vals, uint16_t *max_vals, const uint16_t *current_values) {
    if (!min_vals || !max_vals || !current_values) return;
    for (int i = 0; i < NUM_SENSORS; i++) {
        if (current_values[i] < min_vals[i]) {
            min_vals[i] = current_values[i];
        }
        if (current_values[i] > max_vals[i]) {
            max_vals[i] = current_values[i];
        }
    }
}

void finalize_calibration_phase(CalibrationData *cal) {
    if (!cal) return;
    for (int i = 0; i < NUM_SENSORS; i++) {
        cal->white_ref[i] = (cal->white_min[i] + cal->white_max[i]) / 2;
        cal->black_ref[i] = (cal->black_min[i] + cal->black_max[i]) / 2;

        uint16_t white_range = cal->white_max[i] - cal->white_min[i];
        uint16_t black_range = cal->black_max[i] - cal->black_min[i];
        uint16_t separation = (cal->black_ref[i] > cal->white_ref[i]) ?
                              (cal->black_ref[i] - cal->white_ref[i]) :
                              (cal->white_ref[i] - cal->black_ref[i]);

        cal->sensor_valid[i] = (separation >= CAL_MIN_SEPARATION) &&
                               (white_range < separation / 2) &&
                               (black_range < separation / 2);

        cal->sensor_range[i] = (float)separation / 4095.0f;
    }
}

void update_calibration_led(CalibrationState state) {
    switch (state) {
        case CAL_WHITE_COLLECT:
            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
            break;

        case CAL_WHITE_WAIT:
            if ((HAL_GetTick() % 500) < 250) {
                HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
            } else {
                HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
            }
            break;

        case CAL_BLACK_COLLECT:
            if ((HAL_GetTick() % 2000) < 1000) {
                HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
            } else {
                HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
            }
            break;

        case CAL_COMPLETE:
        default:
            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
            break;
    }
}

void calibration_step(CalibrationManager *cal, const uint16_t *sensor_values) {
    if (!cal || !sensor_values) return;

    update_calibration_led(cal->state);

    switch (cal->state) {
        case CAL_WHITE_COLLECT:
            update_calibration_values(cal->data.white_min, cal->data.white_max, sensor_values);
            cal->sample_counter++;
            if (cal->sample_counter >= SAMPLES_PER_COLOR) {
                finalize_calibration_phase(&cal->data);
                cal->state = CAL_WHITE_WAIT;
                cal->sample_counter = 0;
            }
            break;

        case CAL_WHITE_WAIT:
            cal->sample_counter++;
            if (cal->sample_counter >= WAIT_SAMPLES) {
                for (int i = 0; i < NUM_SENSORS; i++) {
                    cal->data.black_min[i] = 0xFFFF;
                    cal->data.black_max[i] = 0;
                }
                cal->state = CAL_BLACK_COLLECT;
                cal->sample_counter = 0;
            }
            break;

        case CAL_BLACK_COLLECT:
            update_calibration_values(cal->data.black_min, cal->data.black_max, sensor_values);
            cal->sample_counter++;
            if (cal->sample_counter >= SAMPLES_PER_COLOR) {
                finalize_calibration_phase(&cal->data);
                cal->state = CAL_COMPLETE;
                cal->data.calibration_complete = true;
            }
            break;

        case CAL_COMPLETE:
        default:
            break;
    }
}
