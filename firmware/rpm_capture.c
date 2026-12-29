#include "rpm_capture.h"
#include "app_config.h"

void rpm_edge(volatile rpm_capture_t *state, uint32_t capture, uint32_t now)
{
    state->raw_pulse_count++;

    if (state->first_capture || (now - state->last_pulse) >= RPM_TIMEOUT_MS) {
        state->first_capture = false;
        state->rpm_count = 0U;
        state->rpm_index = 0U;
    } else {
        uint32_t delta = capture - state->previous_capture; /* 32-bit unsigned wrap safe */
        if (delta < MIN_PULSE_PERIOD_US) {
            return;
        }
        state->rpm_periods[state->rpm_index] = delta;
        state->rpm_index = (uint8_t)((state->rpm_index + 1U) % RPM_HISTORY);
        if (state->rpm_count < RPM_HISTORY) {
            state->rpm_count++;
        }
    }

    state->previous_capture = capture;
    state->last_pulse = now;
    state->pulse_count++;
}
