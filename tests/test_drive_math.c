/*
 * Unit tests for common/drive_math.h (H-bridge driver).
 */
#include <assert.h>
#include <stdio.h>

#include "abs_logic.h"
#include "drive_math.h"

static void test_pwm_pulse(void)
{
    const uint32_t period_ns = 65536000U;   /* ABS TIM3: 1 MHz tick, ARR 65535 */

    assert(pwm_pulse_from_duty(period_ns, 0U, ABS_PWM_MAX) == 0U);
    assert(pwm_pulse_from_duty(period_ns, ABS_PWM_MAX, ABS_PWM_MAX) == period_ns);
    assert(pwm_pulse_from_duty(period_ns, 70000U, ABS_PWM_MAX) == period_ns);   /* clamped */
    /* 30 % ABS braking duty -> expected compare count */
    uint32_t ccr = (ABS_BRAKE_DUTY_PCT * ABS_PWM_MAX) / 100U;
    uint32_t pulse = pwm_pulse_from_duty(period_ns, ccr, ABS_PWM_MAX);
    assert(pulse / 1000U == ccr || pulse / 1000U == ccr + 1U);
    assert(pwm_pulse_from_duty(period_ns, 1U, 0U) == 0U);

    /* Zephyr ABS: 20 kHz (50 us). 30 % -> 15 us, full scale -> whole period */
    assert(pwm_pulse_from_duty(50000U, ccr, ABS_PWM_MAX) == 14999U);
    assert(pwm_pulse_from_duty(50000U, ABS_PWM_MAX, ABS_PWM_MAX) == 50000U);
    printf("[PASS] test_pwm_pulse\n");
}

int main(void)
{
    test_pwm_pulse();
    printf("All drive math tests passed.\n");
    return 0;
}
