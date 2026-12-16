/**
 * @file    drive_math.h
 * @brief   Integer helpers for the H-bridge motor driver.
 *
 * Pure C (static inline), no HAL or RTOS dependency: used by the Zephyr
 * driver in drivers/motor and unit-tested on the host (tests/test_drive_math.c).
 * Wheel speed lives in wheel_speed.c.
 */
#ifndef DRIVE_MATH_H
#define DRIVE_MATH_H

#include <stdint.h>

/**
 * PWM pulse width for a duty of @p duty / @p duty_max of @p period
 * (any unit, e.g. ns). @p duty is clamped to @p duty_max.
 */
static inline uint32_t pwm_pulse_from_duty(uint32_t period, uint32_t duty, uint32_t duty_max)
{
    if (duty_max == 0U) {
        return 0U;
    }
    if (duty > duty_max) {
        duty = duty_max;
    }
    return (uint32_t)(((uint64_t)period * duty) / duty_max);
}

#endif /* DRIVE_MATH_H */
