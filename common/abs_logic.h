/**
 * @file    abs_logic.h
 * @brief   ABS node control logic without any hardware access.
 */
#ifndef ABS_LOGIC_H
#define ABS_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#define ABS_ENCODER_PPR          20U    /* encoder pulses per wheel revolution */
#define ABS_RPM_WINDOW_MS        50U    /* pulse counting window */
#define ABS_CTRL_PERIOD_MS       10U    /* motor control period */
#define ABS_EPS_TIMEOUT_MS       1200U  /* no valid 0x100 for longer -> fail-safe */
#define ABS_BRAKE_THRESHOLD_PCT  30U    /* brake above this -> ABS braking mode */
#define ABS_BRAKE_DUTY_PCT       30U    /* drive duty while ABS braking */
#define ABS_LOCK_RPM             100U   /* wheel below this counts as locking */
#define ABS_STUTTER_PERIOD_MS    100U   /* 10 Hz release/apply cycle */
#define ABS_PWM_MAX              65535U /* full-scale compare value */
#define ABS_SOFTSTART_DIV        50     /* first-order ramp: 1/50 of the gap per period */
#define ABS_DUTY_FRAC_BITS       8      /* duty kept in Q8 (no float on the Cortex-M3) */

/** Wheel RPM from @p pulses counted in @p dt_ms (dt_ms > 0). */
uint32_t abs_rpm_from_pulses(uint32_t pulses, uint32_t dt_ms);

/** True when no valid EPS frame was ever received or the last one is too old. */
bool abs_eps_timed_out(uint32_t now_ms, uint32_t last_eps_rx_ms);

/** Inputs of one control step. */
typedef struct {
    uint32_t now_ms;
    bool     emergency;     /* Airbag reported a crash */
    bool     eps_timeout;   /* see abs_eps_timed_out() */
    uint8_t  throttle_pct;
    uint8_t  brake_pct;
    uint32_t rpm_left;
    uint32_t rpm_right;
} abs_ctrl_in_t;

/** H-bridge compare values (0..ABS_PWM_MAX) and ABS status. */
typedef struct {
    uint32_t left_fwd;
    uint32_t left_rev;
    uint32_t right_fwd;
    uint32_t right_rev;
    uint8_t  abs_active;
} abs_ctrl_out_t;

/** Controller state (soft-start ramp). Zero-initialise before first use. */
typedef struct {
    int32_t duty_q8;   /* compare value << ABS_DUTY_FRAC_BITS */
} abs_ctrl_t;

void abs_ctrl_step(abs_ctrl_t *st, const abs_ctrl_in_t *in, abs_ctrl_out_t *out);

#endif /* ABS_LOGIC_H */
