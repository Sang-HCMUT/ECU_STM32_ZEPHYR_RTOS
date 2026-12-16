/**
 * @file    abs_logic.c
 * @brief   ABS node control logic without any hardware access.
 */
#include "abs_logic.h"

uint32_t abs_rpm_from_pulses(uint32_t pulses, uint32_t dt_ms)
{
    return (pulses * (60000U / ABS_ENCODER_PPR)) / dt_ms;
}

bool abs_eps_timed_out(uint32_t now_ms, uint32_t last_eps_rx_ms)
{
    return (last_eps_rx_ms == 0U) || (now_ms - last_eps_rx_ms > ABS_EPS_TIMEOUT_MS);
}

void abs_ctrl_step(abs_ctrl_t *st, const abs_ctrl_in_t *in, abs_ctrl_out_t *out)
{
    out->left_rev = 0U;
    out->right_rev = 0U;

    if (in->emergency || in->eps_timeout) {
        /* Fail-safe: all four H-bridge channels off */
        out->left_fwd = 0U;
        out->right_fwd = 0U;
        out->abs_active = 0U;
        st->duty_q8 = 0;
        return;
    }

    if (in->brake_pct > ABS_BRAKE_THRESHOLD_PCT) {
        /* ABS braking: release a locking wheel during the first half of each 100 ms cycle */
        uint32_t left = (ABS_BRAKE_DUTY_PCT * ABS_PWM_MAX) / 100U;
        uint32_t right = left;

        if ((in->now_ms % ABS_STUTTER_PERIOD_MS) < (ABS_STUTTER_PERIOD_MS / 2U)) {
            if (in->rpm_left < ABS_LOCK_RPM) {
                left = 0U;
            }
            if (in->rpm_right < ABS_LOCK_RPM) {
                right = 0U;
            }
        }
        out->left_fwd = left;
        out->right_fwd = right;
        out->abs_active = 1U;
        st->duty_q8 = 0;
        return;
    }

    /* Normal drive: soft-start ramp towards the throttle command */
    uint32_t target = (in->throttle_pct * ABS_PWM_MAX) / 100U;
    if (in->brake_pct > 0U) {
        target = 0U;
    }
    /* Fixed-point first-order ramp: the M3 has no FPU, and soft-float
     * add/mul/convert would cost ~1.5 KB of flash for this one line. */
    st->duty_q8 += (((int32_t)target << ABS_DUTY_FRAC_BITS) - st->duty_q8) / ABS_SOFTSTART_DIV;

    uint32_t duty = (uint32_t)(st->duty_q8 >> ABS_DUTY_FRAC_BITS);
    if (duty > ABS_PWM_MAX) {
        duty = ABS_PWM_MAX;
    }
    out->left_fwd = duty;
    out->right_fwd = duty;
    out->abs_active = 0U;
}
