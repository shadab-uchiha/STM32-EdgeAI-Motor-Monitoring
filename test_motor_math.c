#include <assert.h>
#include "motor_math.h"

int main(void)
{
    const uint32_t clean[] = {10000, 10000, 10000, 10000, 10000};
    const uint32_t glitch[] = {10000, 10100, 2389, 9900, 10000};
    const uint32_t sparse[] = {10000, 10000};
    const uint32_t zero[] = {0, 0, 0};
    assert(rpm_from_periods(clean, 5, 1) == 6000);
    assert(rpm_from_periods(glitch, 5, 1) == 6000);
    assert(rpm_from_periods(clean, 5, 2) == 3000);
    assert(rpm_from_periods(sparse, 2, 1) == 0);
    assert(rpm_from_periods(zero, 3, 1) == 0);
    assert(rpm_from_periods(clean, 5, 0) == 0);
    return 0;
}

