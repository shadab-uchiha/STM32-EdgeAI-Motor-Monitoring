#include "motor_math.h"
float measured_rms(const int16_t *x, const int16_t *y, const int16_t *z)
{
    return motor_ac_rms_3axis(x, y, z, 256);
}
