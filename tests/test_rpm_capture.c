#include "rpm_capture.h"
#include <assert.h>

int main(void)
{
    rpm_capture_t state = {.first_capture = true};
    uint32_t capture = UINT32_MAX - 5000U;
    rpm_edge(&state, capture, 0);
    for (unsigned i = 1; i <= 5; ++i) {
        rpm_edge(&state, capture, 10*i);
        rpm_edge(&state, capture + 2389, 10*i); /* Synthetic equivalent of logged spike. */
        capture += 10000;
        rpm_edge(&state, capture, 10*i);
    }
    assert(state.raw_pulse_count == 16 && state.pulse_count == 6);
    assert(rpm_from_periods(state.rpm_periods, state.rpm_count, 1) == 6000);
    for (unsigned i = 0; i < 3; ++i) {
        capture += 12000;
        rpm_edge(&state, capture, 62+12*i);
    }
    assert(rpm_from_periods(state.rpm_periods, state.rpm_count, 1) == 5000);
    rpm_edge(&state, capture + 2100000U, 2186);
    assert(state.rpm_count == 0);
    return 0;
}
