/*
 * Unit tests for common/airbag_state.c: crash latch, buzzer window, 0x010
 * schedule, MPU6050 recovery policy and the integer g formatting.
 */
#include <assert.h>
#include <string.h>
#include <stdio.h>

#include "airbag_state.h"
#include "can_matrix.h"

static void test_boot_heartbeat_and_safe_period(void)
{
    airbag_state_t s;
    airbag_step_t o;

    airbag_state_init(&s, 1000U);
    o = airbag_state_step(&s, false, 1000U);
    assert(o.send && o.payload == AIRBAG_STATE_SAFE);           /* at once on boot */
    assert(!airbag_state_step(&s, false, 1499U).send);
    o = airbag_state_step(&s, false, 1500U);
    assert(o.send && o.payload == AIRBAG_STATE_SAFE && !o.buzzer_on);
    printf("[PASS] test_boot_heartbeat_and_safe_period\n");
}

static void test_crash_latch_buzzer_and_rate(void)
{
    airbag_state_t s;
    airbag_step_t o;

    airbag_state_init(&s, 0U);
    (void)airbag_state_step(&s, false, 0U);
    (void)airbag_state_step(&s, false, 400U);

    /* Crash mid-period: frame goes out at once, not at the next 500 ms slot */
    o = airbag_state_step(&s, true, 415U);
    assert(o.crash_detected && o.send && o.payload == AIRBAG_STATE_CRASH && o.buzzer_on);

    /* Then every 100 ms, latched even when the acceleration is gone */
    o = airbag_state_step(&s, false, 500U);
    assert(!o.crash_detected && !o.send && o.payload == AIRBAG_STATE_CRASH);
    assert(airbag_state_step(&s, false, 515U).send);

    /* Buzzer for 5 s (boundary inclusive) */
    assert(airbag_state_step(&s, false, 415U + AIRBAG_BUZZER_MS).buzzer_on);
    o = airbag_state_step(&s, true, 416U + AIRBAG_BUZZER_MS);
    assert(!o.buzzer_on && !o.crash_detected);                 /* no re-trigger */
    assert(o.payload == AIRBAG_STATE_CRASH);
    printf("[PASS] test_crash_latch_buzzer_and_rate\n");
}

static void test_threshold_with_state(void)
{
    airbag_state_t s;

    airbag_state_init(&s, 0U);
    /* 4.0 g on one axis does not trigger, > 5 g does */
    assert(!airbag_state_step(&s, airbag_is_crash(4 * 4096, 0, 0), 10U).crash_detected);
    assert(airbag_state_step(&s, airbag_is_crash(6 * 4096, 0, 0), 25U).crash_detected);
    printf("[PASS] test_threshold_with_state\n");
}

static void test_mpu_recovery_policy(void)
{
    mpu_health_t h;

    /* Never initialised: retry every 500 ms */
    mpu_health_init(&h, false, 0U);
    assert(!mpu_health_recovery_due(&h, 499U));
    assert(mpu_health_recovery_due(&h, 500U));
    mpu_health_recovered(&h, false);
    assert(!mpu_health_recovery_due(&h, 999U));
    assert(mpu_health_recovery_due(&h, 1000U));
    mpu_health_recovered(&h, true);
    assert(h.recover_count == 2U && h.ready);

    /* Ready sensor: 9 failures are tolerated, the 10th triggers */
    for (int i = 0; i < 9; i++) {
        mpu_health_read_result(&h, false);
    }
    assert(!mpu_health_recovery_due(&h, 5000U));
    mpu_health_read_result(&h, true);               /* a good read resets the streak */
    for (int i = 0; i < 10; i++) {
        mpu_health_read_result(&h, false);
    }
    assert(h.err_count == 19U);
    assert(mpu_health_recovery_due(&h, 5000U));
    mpu_health_recovered(&h, true);
    assert(h.fail_streak == 0U && h.recover_count == 3U);

    for (int i = 0; i < 300; i++) {
        mpu_health_read_result(&h, false);          /* streak saturates */
    }
    assert(h.fail_streak == 255U);
    printf("[PASS] test_mpu_recovery_policy\n");
}

static void test_centi_g_matches_printf(void)
{
    char a[16], b[16];

    for (int32_t raw = -32768; raw <= 32767; raw += 7) {
        int32_t c = airbag_raw_to_centi_g((int16_t)raw);
        int32_t m = c < 0 ? -c : c;

        snprintf(a, sizeof(a), "%.2f", raw / 4096.0);
        snprintf(b, sizeof(b), "%s%d.%02d", c < 0 ? "-" : "", (int)(m / 100), (int)(m % 100));
        /* printf rounds half to even on exact ties; skip those (raw*100 % 4096 == 2048) */
        if (((raw * 100) % 4096 + 4096) % 4096 == 2048) {
            continue;
        }
        if (strcmp(a, "-0.00") == 0) {
            assert(strcmp(b, "0.00") == 0);  /* never prints a negative zero */
            continue;
        }
        assert(strcmp(a, b) == 0);
    }
    assert(airbag_raw_to_centi_g(-2048) == -50);    /* -0.50 g keeps its sign */
    assert(airbag_raw_to_centi_g(4096) == 100);
    printf("[PASS] test_centi_g_matches_printf\n");
}

int main(void)
{
    test_boot_heartbeat_and_safe_period();
    test_crash_latch_buzzer_and_rate();
    test_threshold_with_state();
    test_mpu_recovery_policy();
    test_centi_g_matches_printf();
    printf("All Airbag state tests passed.\n");
    return 0;
}
