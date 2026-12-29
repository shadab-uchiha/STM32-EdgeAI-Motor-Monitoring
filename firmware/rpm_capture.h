#ifndef RPM_CAPTURE_H
#define RPM_CAPTURE_H
#include <stdbool.h>
#include "motor_math.h"

typedef struct {
    uint32_t previous_capture;
    uint32_t rpm_periods[RPM_HISTORY];
    uint8_t rpm_index;
    uint8_t rpm_count;
    uint32_t last_pulse;
    uint32_t pulse_count;
    uint32_t raw_pulse_count;
    bool first_capture;
} rpm_capture_t;
void rpm_edge(volatile rpm_capture_t *state, uint32_t capture, uint32_t now);
#endif
