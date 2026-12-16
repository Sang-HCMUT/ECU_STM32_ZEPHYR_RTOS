/*
 * Unit tests for the hardware-independent logic in common/.
 */
#include <assert.h>
#include <stdio.h>

#include "can_matrix.h"
#include "eps_logic.h"
#include "abs_logic.h"
#include "airbag_logic.h"
#include "fixed_rate.h"

static void test_can_matrix_encoding(void)
{
    uint8_t d[3];

    can_abs_encode(d, 0x1234U, 1U);
    assert(d[0] == 0x12U && d[1] == 0x34U && d[2] == 1U);
    assert(can_abs_decode_rpm(d) == 0x1234U);

    can_abs_encode(d, 70000U, 0U);           /* saturates instead of wrapping */
    assert(can_abs_decode_rpm(d) == 0xFFFFU);

    can_eps_encode(d, 40U, 100U, 255U);
    assert(d[0] == 40U && d[1] == 100U && d[2] == 255U);

    /* Airbag must win arbitration against both other nodes */
    assert(CAN_ID_AIRBAG < CAN_ID_EPS && CAN_ID_EPS < CAN_ID_ABS);
    printf("[PASS] test_can_matrix_encoding\n");
}

static void test_eps_profile_and_mapping(void)
{
    assert(eps_throttle_profile(0U) == 0U);
    assert(eps_throttle_profile(2500U) == 50U);
    assert(eps_throttle_profile(5200U) == 40U);
    assert(eps_throttle_profile(EPS_PROFILE_PERIOD_MS) == 0U);    /* repeats */
    for (uint32_t t = 0; t < EPS_PROFILE_PERIOD_MS; t += 7U) {
        assert(eps_throttle_profile(t) <= 100U);
    }

    assert(eps_brake_percent(0U) == 0U);
    assert(eps_brake_percent(4095U) == 100U);
    assert(eps_steering_byte(4095U) == 255U);
    printf("[PASS] test_eps_profile_and_mapping\n");
}

static void test_eps_servo_slew_and_deadband(void)
{
    eps_servo_t s;
    uint32_t duty = 0U;

    eps_servo_init(&s);
    /* Full lock request: the pulse width moves at most 30 us per update */
    assert(eps_servo_update(&s, 4095U, &duty));
    assert(duty == EPS_SERVO_CENTER_US + EPS_SERVO_SLEW_US);
    for (int i = 0; i < 200; i++) {
        uint32_t prev = duty;
        if (eps_servo_update(&s, 4095U, &duty)) {
            assert(duty - prev <= (uint32_t)EPS_SERVO_SLEW_US);
        }
    }
    assert(duty >= EPS_SERVO_MAX_US - EPS_SERVO_DEADBAND_US);

    /* Steady input inside the deadband: no further writes */
    assert(!eps_servo_update(&s, 4095U, &duty));

    uint16_t last[2] = { 1000U, 1000U };
    uint16_t now[2]  = { 1010U, 1000U };
    assert(!eps_activity_detect(now, last));    /* 10 counts = noise */
    now[1] = 1100U;
    assert(eps_activity_detect(now, last));
    assert(last[1] == 1100U && last[0] == 1000U);
    printf("[PASS] test_eps_servo_slew_and_deadband\n");
}

static void test_abs_logic(void)
{
    /* 20 pulses per revolution: 1 pulse in 50 ms = 60 RPM */
    assert(abs_rpm_from_pulses(1U, 50U) == 60U);
    assert(abs_rpm_from_pulses(10U, 50U) == 600U);

    assert(abs_eps_timed_out(500U, 0U));                    /* never received */
    assert(!abs_eps_timed_out(1300U, 100U));                /* 1200 ms: still valid */
    assert(abs_eps_timed_out(1301U, 100U));                 /* 1201 ms: fail-safe */

    abs_ctrl_t st = { 0 };
    abs_ctrl_out_t out;
    abs_ctrl_in_t in = { .now_ms = 0U, .throttle_pct = 100U };

    abs_ctrl_step(&st, &in, &out);                          /* soft start: small first step */
    assert(out.left_fwd > 0U && out.left_fwd < ABS_PWM_MAX / 10U);
    assert(out.left_fwd == out.right_fwd && out.left_rev == 0U && out.right_rev == 0U);

    in.emergency = true;                                    /* crash: everything off */
    abs_ctrl_step(&st, &in, &out);
    assert(out.left_fwd == 0U && out.right_fwd == 0U && st.duty_q8 == 0);

    in.emergency = false;                                   /* ABS braking, left wheel locking */
    in.brake_pct = 80U;
    in.rpm_left = 50U;
    in.rpm_right = 300U;
    in.now_ms = 1020U;                                      /* release half of the 100 ms cycle */
    abs_ctrl_step(&st, &in, &out);
    assert(out.abs_active == 1U && out.left_fwd == 0U && out.right_fwd > 0U);
    in.now_ms = 1070U;                                      /* apply half */
    abs_ctrl_step(&st, &in, &out);
    assert(out.left_fwd > 0U);
    printf("[PASS] test_abs_logic\n");
}

/* Fixed-point ramp / EMA against a float reference */
static uint32_t lcg_state = 12345U;
static uint32_t lcg(void)
{
    lcg_state = lcg_state * 1103515245U + 12345U;
    return lcg_state >> 8;
}

static void test_fixed_point_matches_float(void)
{
    /* ABS soft start: duty += (target - duty) * 0.02 */
    abs_ctrl_t st = { 0 };
    abs_ctrl_out_t out;
    abs_ctrl_in_t in = { 0 };
    float ref = 0.0f;
    int max_abs = 0;

    for (int i = 0; i < 20000; i++) {
        if (i % 400 == 0) {
            in.throttle_pct = (uint8_t)(lcg() % 101U);
        }
        in.now_ms = (uint32_t)i * 10U;
        abs_ctrl_step(&st, &in, &out);
        ref += ((float)((in.throttle_pct * ABS_PWM_MAX) / 100U) - ref) * 0.02f;
        int d = (int)out.left_fwd - (int)(uint32_t)ref;
        d = d < 0 ? -d : d;
        max_abs = d > max_abs ? d : max_abs;
    }
    /* 1 in 65535 is 0.0015 % of full scale */
    assert(max_abs <= 2);

    /* EPS servo EMA: smoothed = 0.15 * adc + 0.85 * smoothed */
    eps_servo_t s;
    float sm = 2048.0f;
    uint32_t duty;
    int max_eps = 0;
    uint16_t adc = 2048U;

    eps_servo_init(&s);
    for (int i = 0; i < 20000; i++) {
        if (i % 50 == 0) {
            adc = (uint16_t)(lcg() % 4096U);
        }
        (void)eps_servo_update(&s, adc, &duty);
        sm = (0.15f * adc) + (0.85f * sm);
        int d = (int)(s.smoothed_q8 >> EPS_SERVO_FRAC_BITS) - (int)(uint16_t)sm;
        d = d < 0 ? -d : d;
        max_eps = d > max_eps ? d : max_eps;
    }
    assert(max_eps <= 1);   /* 1 ADC count = 0.24 us of servo pulse */
    printf("[PASS] test_fixed_point_matches_float (ABS max %d counts, EPS max %d ADC counts)\n",
           max_abs, max_eps);
}

static void test_fixed_rate_next(void)
{
    int64_t next = 1000;

    assert(!fixed_rate_next(&next, 10U, 1003));   /* on time: 1010 */
    assert(next == 1010);
    assert(!fixed_rate_next(&next, 10U, 1019));   /* late inside the period: no drift */
    assert(next == 1020);
    assert(fixed_rate_next(&next, 10U, 1030));    /* deadline == now: overrun */
    assert(next == 1030);
    assert(fixed_rate_next(&next, 10U, 1500));    /* 47 steps missed: no burst */
    assert(next == 1500);
    assert(!fixed_rate_next(&next, 10U, 1501));   /* period kept from there */
    assert(next == 1510);
    printf("[PASS] test_fixed_rate_next\n");
}

static void test_airbag_threshold(void)
{
    const int16_t g = AIRBAG_ACCEL_LSB_PER_G;

    assert(!airbag_is_crash(g, 0, 0));                      /* 1 g at rest */
    assert(!airbag_is_crash(5 * g, 0, 0));                  /* exactly 5 g: not above */
    assert(airbag_is_crash(5 * g + 1, 0, 0));
    assert(airbag_is_crash(4 * g, 4 * g, 0));               /* 5.66 g spread over two axes */
    assert(!airbag_is_crash(3 * g, 3 * g, 2 * g));          /* 4.69 g */
    assert(airbag_is_crash(-32768, -32768, -32768));        /* no overflow at full scale */
    printf("[PASS] test_airbag_threshold\n");
}

int main(void)
{
    test_can_matrix_encoding();
    test_eps_profile_and_mapping();
    test_eps_servo_slew_and_deadband();
    test_abs_logic();
    test_airbag_threshold();
    test_fixed_point_matches_float();
    test_fixed_rate_next();
    printf("All common logic tests passed.\n");
    return 0;
}
