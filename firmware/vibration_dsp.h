#ifndef VIBRATION_DSP_H
#define VIBRATION_DSP_H
#include <stdbool.h>
#include <stdint.h>
bool vibration_init(void);
float vibration_peak(const int16_t *x, const int16_t *y, const int16_t *z, float sample_rate_hz);
#endif
