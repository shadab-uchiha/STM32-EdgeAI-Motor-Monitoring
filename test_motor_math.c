#include <assert.h>
#include <math.h>
#include <stddef.h>
#include "motor_math.h"

static int nearf(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static void test_rpm_from_periods(void)
{
    const uint32_t clean[]      = {10000U, 10000U, 10000U, 10000U, 10000U};
    const uint32_t glitch[]     = {10000U, 10100U,  2389U,  9900U, 10000U};
    const uint32_t burst[]      = {10000U,  2389U,  2400U,  2410U, 10000U};
    const uint32_t min3[]       = {10500U, 10000U,  9500U};
    const uint32_t even4[]      = {10000U, 10000U, 12000U, 12000U};
    const uint32_t even4_zero[] = {    0U,     0U, 10000U, 10000U};
    const uint32_t sparse[]     = {10000U, 10000U};
    const uint32_t six[]        = {10000U, 10000U, 10000U, 10000U, 10000U, 10000U};
    const uint32_t zeros[]      = {0U, 0U, 0U};
    const uint32_t fast[]       = {1000U, 1000U, 1000U};
    const uint32_t slow[]       = {1999999U, 1999999U, 1999999U};
    const uint32_t rounding[]   = {10001U, 10001U, 10001U};

    /* Normal, single-glitch rejection, and PPR scaling */
    assert(rpm_from_periods(clean, 5U, 1U) == 6000U);
    assert(rpm_from_periods(glitch, 5U, 1U) == 6000U);
    assert(rpm_from_periods(clean, 5U, 2U) == 3000U);

    /* Minimum odd window and even-window averaging */
    assert(rpm_from_periods(min3, 3U, 1U) == 6000U);
    assert(rpm_from_periods(even4, 4U, 1U) == 5455U); /* 60e6 / 11000 = 5454.55 */

    /* Known limitation: 3 glitches inside 5 samples defeat median-of-5 */
    assert(rpm_from_periods(burst, 5U, 1U) == 24896U);

    /* Rounding avoids double integer truncation (60e6 / 30003 = 1999.80 -> 2000) */
    assert(rpm_from_periods(rounding, 3U, 3U) == 2000U);

    /* Boundary and invalid input handling */
    assert(rpm_from_periods(NULL, 5U, 1U) == 0U);
    assert(rpm_from_periods(clean, 0U, 1U) == 0U);
    assert(rpm_from_periods(sparse, 2U, 1U) == 0U);
    assert(rpm_from_periods(six, 6U, 1U) == 0U);
    assert(rpm_from_periods(zeros, 3U, 1U) == 0U);
    assert(rpm_from_periods(even4_zero, 4U, 1U) == 0U);
    assert(rpm_from_periods(clean, 5U, 0U) == 0U);
    assert(rpm_from_periods(fast, 3U, 1U) == 60000U);
    assert(rpm_from_periods(slow, 3U, 1U) == 30U);
}

static void test_dsp_and_scaling_helpers(void)
{
    /* Effective ODR from bench log: 256 samples in 1254 ms -> 204.15 Hz */
    float odr = motor_effective_sample_rate(256U, 1254U, 200.0f);
    assert(nearf(odr, 204.147f, 0.01f));
    assert(nearf(motor_effective_sample_rate(256U, 0U, 200.0f), 200.0f, 1e-5f));
    assert(nearf(motor_effective_sample_rate(0U, 1254U, 200.0f), 200.0f, 1e-5f));

    /* FFT bin scaling fixes the ~2% offset seen at 5694 RPM (94.90 Hz) */
    float raw_hz  = motor_fft_peak_hz(119U, 256U, 200.0f);
    float corr_hz = motor_fft_peak_hz(119U, 256U, odr);
    assert(nearf(raw_hz, 92.97f, 0.01f));
    assert(nearf(corr_hz, 94.90f, 0.02f));
    assert(nearf(motor_fft_peak_hz(10U, 0U, 200.0f), 0.0f, 1e-5f));

    /* ADXL345 full-res conversion: 3.9 mg/LSB */
    assert(nearf(motor_counts_to_g(256.0f), 0.9984f, 0.001f));
    assert(nearf(motor_counts_to_g(601.04f), 2.344f, 0.005f));
    assert(nearf(motor_counts_to_ms2(256.0f), 9.791f, 0.01f));

    /* 3-axis AC RMS removes static gravity/DC offset */
    const int16_t dc_x[] = {-15, -15, -15, -15};
    const int16_t dc_y[] = {207, 207, 207, 207};
    const int16_t dc_z[] = {-131, -131, -131, -131};
    assert(nearf(motor_ac_rms_3axis(dc_x, dc_y, dc_z, 4U), 0.0f, 1e-5f));

    /* Square wave +/-100 on X, +/-200 on Y, 0 on Z -> sqrt(100^2 + 200^2) */
    const int16_t ac_x[] = { 100, -100,  100, -100};
    const int16_t ac_y[] = { 300, -100,  300, -100}; /* DC = +100, AC = +/-200 */
    const int16_t ac_z[] = { -50,  -50,  -50,  -50};
    assert(nearf(motor_ac_rms_3axis(ac_x, ac_y, ac_z, 4U), sqrtf(50000.0f), 0.01f));

    assert(nearf(motor_ac_rms_3axis(NULL, ac_y, ac_z, 4U), 0.0f, 1e-5f));
    assert(nearf(motor_ac_rms_3axis(ac_x, ac_y, ac_z, 0U), 0.0f, 1e-5f));
}

int main(void)
{
    test_rpm_from_periods();
    test_dsp_and_scaling_helpers();
    return 0;
}
