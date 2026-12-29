#include "arm_math.h"
#include "app_config.h"
#include "motor_math.h"
#include "vibration_dsp.h"
#include <string.h>

static float fft_input[SAMPLE_COUNT];
static float fft_output[SAMPLE_COUNT];
static float fft_power[SAMPLE_COUNT / 2U + 1U];

/* Periodic 256-point Hann window stored in Flash (.rodata) to save 1 KB SRAM.
 * Generated as 0.5 * (1 - cos(2 * pi * i / 256)). */
static const float hann_window[SAMPLE_COUNT] = {
    0.0000000f, 0.0001506f, 0.0006023f, 0.0013548f, 0.0024076f, 0.0037602f, 0.0054117f, 0.0073612f,
    0.0096074f, 0.0121489f, 0.0149844f, 0.0181120f, 0.0215298f, 0.0252359f, 0.0292280f, 0.0335036f,
    0.0380602f, 0.0428951f, 0.0480054f, 0.0533878f, 0.0590394f, 0.0649565f, 0.0711357f, 0.0775732f,
    0.0842652f, 0.0912076f, 0.0983962f, 0.1058268f, 0.1134948f, 0.1213956f, 0.1295244f, 0.1378765f,
    0.1464466f, 0.1552297f, 0.1642205f, 0.1734136f, 0.1828034f, 0.1923842f, 0.2021503f, 0.2120959f,
    0.2222149f, 0.2325012f, 0.2429486f, 0.2535509f, 0.2643016f, 0.2751943f, 0.2862225f, 0.2973793f,
    0.3086583f, 0.3200525f, 0.3315551f, 0.3431591f, 0.3548577f, 0.3666436f, 0.3785099f, 0.3904494f,
    0.4024548f, 0.4145191f, 0.4266348f, 0.4387947f, 0.4509914f, 0.4632177f, 0.4754662f, 0.4877294f,
    0.5000000f, 0.5122706f, 0.5245338f, 0.5367823f, 0.5490086f, 0.5612053f, 0.5733652f, 0.5854809f,
    0.5975452f, 0.6095506f, 0.6214901f, 0.6333564f, 0.6451423f, 0.6568409f, 0.6684449f, 0.6799475f,
    0.6913417f, 0.7026207f, 0.7137775f, 0.7248057f, 0.7356984f, 0.7464491f, 0.7570514f, 0.7674988f,
    0.7777851f, 0.7879041f, 0.7978497f, 0.8076158f, 0.8171966f, 0.8265864f, 0.8357795f, 0.8447703f,
    0.8535534f, 0.8621235f, 0.8704756f, 0.8786044f, 0.8865052f, 0.8941732f, 0.9016038f, 0.9087924f,
    0.9157348f, 0.9224268f, 0.9288643f, 0.9350435f, 0.9409606f, 0.9466122f, 0.9519946f, 0.9571049f,
    0.9619398f, 0.9664964f, 0.9707720f, 0.9747641f, 0.9784702f, 0.9818880f, 0.9850156f, 0.9878511f,
    0.9903926f, 0.9926388f, 0.9945883f, 0.9962398f, 0.9975924f, 0.9986452f, 0.9993977f, 0.9998494f,
    1.0000000f, 0.9998494f, 0.9993977f, 0.9986452f, 0.9975924f, 0.9962398f, 0.9945883f, 0.9926388f,
    0.9903926f, 0.9878511f, 0.9850156f, 0.9818880f, 0.9784702f, 0.9747641f, 0.9707720f, 0.9664964f,
    0.9619398f, 0.9571049f, 0.9519946f, 0.9466122f, 0.9409606f, 0.9350435f, 0.9288643f, 0.9224268f,
    0.9157348f, 0.9087924f, 0.9016038f, 0.8941732f, 0.8865052f, 0.8786044f, 0.8704756f, 0.8621235f,
    0.8535534f, 0.8447703f, 0.8357795f, 0.8265864f, 0.8171966f, 0.8076158f, 0.7978497f, 0.7879041f,
    0.7777851f, 0.7674988f, 0.7570514f, 0.7464491f, 0.7356984f, 0.7248057f, 0.7137775f, 0.7026207f,
    0.6913417f, 0.6799475f, 0.6684449f, 0.6568409f, 0.6451423f, 0.6333564f, 0.6214901f, 0.6095506f,
    0.5975452f, 0.5854809f, 0.5733652f, 0.5612053f, 0.5490086f, 0.5367823f, 0.5245338f, 0.5122706f,
    0.5000000f, 0.4877294f, 0.4754662f, 0.4632177f, 0.4509914f, 0.4387947f, 0.4266348f, 0.4145191f,
    0.4024548f, 0.3904494f, 0.3785099f, 0.3666436f, 0.3548577f, 0.3431591f, 0.3315551f, 0.3200525f,
    0.3086583f, 0.2973793f, 0.2862225f, 0.2751943f, 0.2643016f, 0.2535509f, 0.2429486f, 0.2325012f,
    0.2222149f, 0.2120959f, 0.2021503f, 0.1923842f, 0.1828034f, 0.1734136f, 0.1642205f, 0.1552297f,
    0.1464466f, 0.1378765f, 0.1295244f, 0.1213956f, 0.1134948f, 0.1058268f, 0.0983962f, 0.0912076f,
    0.0842652f, 0.0775732f, 0.0711357f, 0.0649565f, 0.0590394f, 0.0533878f, 0.0480054f, 0.0428951f,
    0.0380602f, 0.0335036f, 0.0292280f, 0.0252359f, 0.0215298f, 0.0181120f, 0.0149844f, 0.0121489f,
    0.0096074f, 0.0073612f, 0.0054117f, 0.0037602f, 0.0024076f, 0.0013548f, 0.0006023f, 0.0001506f
};

static arm_rfft_fast_instance_f32 fft_instance;
bool vibration_init(void)
{
    return arm_rfft_fast_init_f32(&fft_instance, SAMPLE_COUNT) == ARM_MATH_SUCCESS;
}

static void FFT_ProcessAxis(const int16_t *axis)
{
    float mean = 0.0f;
    for (uint16_t i = 0U; i < SAMPLE_COUNT; i++) {
        mean += (float)axis[i];
    }
    mean /= (float)SAMPLE_COUNT;

    for (uint16_t i = 0U; i < SAMPLE_COUNT; i++) {
        fft_input[i] = ((float)axis[i] - mean) * hann_window[i];
    }

    arm_rfft_fast_f32(&fft_instance, fft_input, fft_output, 0);

    /* One-sided PSD weighting: interior bins represent +/-f (2x), Nyquist once (1x). */
    for (uint16_t k = 1U; k < SAMPLE_COUNT / 2U; k++) {
        float real = fft_output[2U * k];
        float imag = fft_output[2U * k + 1U];
        fft_power[k] += 2.0f * (real * real + imag * imag);
    }
    /* CMSIS fast RFFT packs the real Nyquist component in fft_output[1]. */
    fft_power[SAMPLE_COUNT / 2U] += fft_output[1] * fft_output[1];
}

float vibration_peak(const int16_t *x, const int16_t *y, const int16_t *z, float sample_rate_hz)
{
    memset(fft_power, 0, sizeof(fft_power));
    FFT_ProcessAxis(x);
    FFT_ProcessAxis(y);
    FFT_ProcessAxis(z);

    uint16_t peak_bin = 1U;
    float max_power = fft_power[1];
    for (uint16_t k = 2U; k <= SAMPLE_COUNT / 2U; k++) {
        if (fft_power[k] > max_power) {
            max_power = fft_power[k];
            peak_bin = k;
        }
    }
    if (max_power <= 0.0f) return 0.0f;
    return motor_fft_peak_hz(peak_bin, SAMPLE_COUNT, sample_rate_hz);
}
