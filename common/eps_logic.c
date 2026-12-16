/**
 * @file    eps_logic.c
 * @brief   EPS node control logic without any hardware access.
 */
#include "eps_logic.h"

long eps_map(long x, long in_min, long in_max, long out_min, long out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

uint8_t eps_throttle_profile(uint32_t elapsed_ms)
{
    uint32_t t = elapsed_ms % EPS_PROFILE_PERIOD_MS;
    uint32_t val;

    if (t < 5000U) {
        return (uint8_t)((t * 100U) / 5000U);
    }
    if (t < 5500U) {
        return 40U;
    }
    if (t < 12000U) {
        val = 40U + ((t - 5500U) * 60U) / 6500U;
        return (uint8_t)(val > 100U ? 100U : val);
    }
    if (t < 12500U) {
        return 60U;
    }
    if (t < 20000U) {
        val = 60U + ((t - 12500U) * 40U) / 7500U;
        return (uint8_t)(val > 100U ? 100U : val);
    }
    if (t < 20500U) {
        return 80U;
    }
    if (t < 26000U) {
        val = 80U + ((t - 20500U) * 20U) / 5500U;
        return (uint8_t)(val > 100U ? 100U : val);
    }

    /* Last 4 s: hard braking into a corner, then low-throttle rumble */
    t -= 26000U;
    if (t < 400U) {
        return (uint8_t)(100U - (t * 80U) / 400U);
    }
    if (t < 800U) {
        return (uint8_t)(70U - ((t - 400U) * 55U) / 400U);
    }
    if (t < 1100U) {
        return (uint8_t)(40U - ((t - 800U) * 30U) / 300U);
    }
    return (t % 150U < 50U) ? 14U : ((t % 100U < 30U) ? 8U : 11U);
}

uint8_t eps_brake_percent(uint16_t adc)
{
    return (uint8_t)eps_map(adc, 0, EPS_ADC_MAX, 0, 100);
}

uint8_t eps_steering_byte(uint16_t adc)
{
    return (uint8_t)eps_map(adc, 0, EPS_ADC_MAX, 0, 255);
}

bool eps_activity_detect(const uint16_t now[2], uint16_t last[2])
{
    bool activity = false;

    for (int i = 0; i < 2; i++) {
        int diff = (int)now[i] - (int)last[i];
        if (diff > EPS_ADC_NOISE_THRESHOLD || diff < -EPS_ADC_NOISE_THRESHOLD) {
            activity = true;
            last[i] = now[i];
        }
    }
    return activity;
}

void eps_servo_init(eps_servo_t *s)
{
    s->smoothed_q8 = (uint32_t)((EPS_ADC_MAX + 1) / 2) << EPS_SERVO_FRAC_BITS;
    s->last_duty_us = EPS_SERVO_CENTER_US;
}

bool eps_servo_update(eps_servo_t *s, uint16_t steering_adc, uint32_t *duty_us)
{
    /* smoothed = 0.15 * adc + 0.85 * smoothed, in Q8 */
    int32_t gap = (int32_t)((uint32_t)steering_adc << EPS_SERVO_FRAC_BITS) - (int32_t)s->smoothed_q8;
    s->smoothed_q8 = (uint32_t)((int32_t)s->smoothed_q8 +
                                gap * (int32_t)EPS_SERVO_EMA_NUM / (int32_t)EPS_SERVO_EMA_DEN);

    uint32_t target = (uint32_t)eps_map((uint16_t)(s->smoothed_q8 >> EPS_SERVO_FRAC_BITS), 0, EPS_ADC_MAX,
                                        EPS_SERVO_MIN_US, EPS_SERVO_MAX_US);
    int32_t diff = (int32_t)target - (int32_t)s->last_duty_us;

    if (diff <= EPS_SERVO_DEADBAND_US && diff >= -EPS_SERVO_DEADBAND_US) {
        return false;
    }

    if (diff > EPS_SERVO_SLEW_US) {
        s->last_duty_us += EPS_SERVO_SLEW_US;
    } else if (diff < -EPS_SERVO_SLEW_US) {
        s->last_duty_us -= EPS_SERVO_SLEW_US;
    } else {
        s->last_duty_us = target;
    }
    *duty_us = s->last_duty_us;
    return true;
}
