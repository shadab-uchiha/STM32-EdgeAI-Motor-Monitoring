/* Host-only DFT adapter for the packed CMSIS real-FFT interface. */
#ifdef __arm__
#error "Use CMSIS-DSP on the target"
#endif
#include <stdint.h>
#include <math.h>
typedef struct { uint16_t n; } arm_rfft_fast_instance_f32;
#define ARM_MATH_SUCCESS 0
static inline int arm_rfft_fast_init_f32(arm_rfft_fast_instance_f32 *fft, uint16_t n)
{
    fft->n = n;
    return 0;
}
static inline void arm_rfft_fast_f32(arm_rfft_fast_instance_f32 *fft,
                                     float *x, float *out, unsigned inverse)
{
    (void)inverse;
    for (unsigned k = 0; k <= fft->n / 2U; ++k) {
        double real = 0, imag = 0;
        for (unsigned i = 0; i < fft->n; ++i) {
            double phase = 6.283185307179586 * k * i / fft->n;
            real += x[i] * cos(phase);
            imag -= x[i] * sin(phase);
        }
        if (k == 0) out[0] = (float)real;
        else if (k == fft->n / 2U) out[1] = (float)real;
        else {
            out[2*k] = (float)real;
            out[2*k+1] = (float)imag;
        }
    }
}
