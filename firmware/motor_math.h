#ifndef MOTOR_MATH_H
#define MOTOR_MATH_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define RPM_HISTORY                5U
#define ADXL345_FULL_RES_G_PER_LSB 0.0039f
#define STANDARD_GRAVITY_MS2       9.80665f

/* Compute median-filtered RPM from a snapshot of pulse periods (microseconds).
 * Never call sorting inside an interrupt service routine.
 * Returns 0 when inputs are invalid, fewer than 3 periods are available, or
 * the median period is zero. For even count (4), averages the middle two values.
 */
static inline uint32_t rpm_from_periods(const uint32_t *periods, uint8_t count,
                                        uint32_t pulses_per_rev)
{
    if (periods == NULL || count < 3U || count > RPM_HISTORY || pulses_per_rev == 0U) {
        return 0U;
    }

    uint32_t sorted[RPM_HISTORY];
    for (uint8_t i = 0U; i < count; i++) {
        sorted[i] = periods[i];
    }

    for (uint8_t i = 1U; i < count; i++) {
        uint32_t value = sorted[i];
        uint8_t j = i;
        while (j > 0U && sorted[j - 1U] > value) {
            sorted[j] = sorted[j - 1U];
            j--;
        }
        sorted[j] = value;
    }

    uint64_t median;
    if ((count & 1U) == 0U) {
        uint32_t lo = sorted[(count / 2U) - 1U];
        uint32_t hi = sorted[count / 2U];
        if (lo == 0U || hi == 0U) {
            return 0U;
        }
        median = ((uint64_t)lo + (uint64_t)hi) / 2ULL;
    } else {
        median = (uint64_t)sorted[count / 2U];
    }

    if (median == 0ULL) {
        return 0U;
    }

    uint64_t denom = median * (uint64_t)pulses_per_rev;
    if (denom == 0ULL) {
        return 0U;
    }

    return (uint32_t)((60000000ULL + (denom / 2ULL)) / denom);
}

/* Estimate effective sensor ODR (Hz) from captured sample count and elapsed ms.
 * Falls back to nominal_hz if inputs are invalid.
 */
static inline float motor_effective_sample_rate(uint16_t sample_count,
                                                uint32_t elapsed_ms,
                                                float nominal_hz)
{
    if (sample_count == 0U || elapsed_ms == 0U) {
        return nominal_hz;
    }
    return ((float)sample_count * 1000.0f) / (float)elapsed_ms;
}

static inline float motor_counts_to_g(float counts)
{
    return counts * ADXL345_FULL_RES_G_PER_LSB;
}

static inline float motor_counts_to_ms2(float counts)
{
    return motor_counts_to_g(counts) * STANDARD_GRAVITY_MS2;
}

/* Compute 3-axis vector AC RMS in raw counts (per-axis mean removed).
 * Uses single-precision float to match STM32L4 Cortex-M4F hardware FPU.
 */
static inline float motor_ac_rms_3axis(const int16_t *x, const int16_t *y,
                                       const int16_t *z, uint16_t count)
{
    if (x == NULL || y == NULL || z == NULL || count == 0U) {
        return 0.0f;
    }

    float mx = 0.0f;
    float my = 0.0f;
    float mz = 0.0f;

    for (uint16_t i = 0U; i < count; i++) {
        mx += (float)x[i];
        my += (float)y[i];
        mz += (float)z[i];
    }

    float inv_n = 1.0f / (float)count;
    mx *= inv_n;
    my *= inv_n;
    mz *= inv_n;

    float sum = 0.0f;
    for (uint16_t i = 0U; i < count; i++) {
        float dx = (float)x[i] - mx;
        float dy = (float)y[i] - my;
        float dz = (float)z[i] - mz;
        sum += dx * dx + dy * dy + dz * dz;
    }

    return sqrtf(sum * inv_n);
}

static inline float motor_fft_peak_hz(uint16_t peak_bin, uint16_t fft_len,
                                      float sample_rate_hz)
{
    if (fft_len == 0U || sample_rate_hz <= 0.0f) {
        return 0.0f;
    }
    return ((float)peak_bin * sample_rate_hz) / (float)fft_len;
}

#endif /* MOTOR_MATH_H */
