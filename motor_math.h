#ifndef MOTOR_MATH_H
#define MOTOR_MATH_H

#include <stdint.h>

#define RPM_HISTORY 5U

/* Sort a small snapshot; never sort inside the capture interrupt. */
static inline uint32_t rpm_from_periods(const uint32_t *periods, uint8_t count,
                                        uint32_t pulses_per_rev)
{
    if (count < 3U || count > RPM_HISTORY || !pulses_per_rev) return 0;
    uint32_t sorted[RPM_HISTORY];
    for (uint8_t i = 0; i < count; i++) sorted[i] = periods[i];
    for (uint8_t i = 1; i < count; i++) {
        uint32_t value = sorted[i];
        uint8_t j = i;
        while (j > 0U && sorted[j - 1U] > value) {
            sorted[j] = sorted[j - 1U];
            j--;
        }
        sorted[j] = value;
    }
    uint32_t median = sorted[count / 2U];
    return median ? 60000000U / median / pulses_per_rev : 0U;
}

#endif

