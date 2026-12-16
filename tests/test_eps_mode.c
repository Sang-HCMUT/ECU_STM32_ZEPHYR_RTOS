/*
 * Unit tests for common/eps_mode.c: idle mode, Airbag emergency override,
 * 0x100 period and payload (used by the Zephyr EPS application).
 */
#include <assert.h>
#include <stdio.h>

#include "can_matrix.h"
#include "eps_mode.h"

static void test_idle_and_wake(void)
{
    eps_mode_t m;
    const uint16_t still[2] = { 2000U, 100U };
    uint16_t moved[2] = { 2000U, 100U };

    eps_mode_init(&m, 0U);
    /* First sample differs from the zero history: counts as activity */
    assert(eps_mode_update(&m, still, 10U) == EPS_MODE_NO_CHANGE);
    assert(eps_mode_servo_enabled(&m));
    assert(eps_mode_tx_period_ms(&m) == CAN_PERIOD_EPS_ACTIVE_MS);

    /* Noise below the threshold is not activity */
    moved[0] = (uint16_t)(2000U + EPS_ADC_NOISE_THRESHOLD);
    assert(eps_mode_update(&m, moved, 1000U) == EPS_MODE_NO_CHANGE);

    /* 3 s without activity: boundary is strictly greater */
    assert(eps_mode_update(&m, still, 10U + EPS_IDLE_TIMEOUT_MS) == EPS_MODE_NO_CHANGE);
    assert(eps_mode_update(&m, still, 11U + EPS_IDLE_TIMEOUT_MS) == EPS_MODE_ENTER_IDLE);
    assert(m.idle && !eps_mode_servo_enabled(&m));
    assert(eps_mode_tx_period_ms(&m) == CAN_PERIOD_EPS_IDLE_MS);
    assert(eps_mode_update(&m, still, 20000U) == EPS_MODE_NO_CHANGE);   /* reported once */

    /* Brake pedal moved: wake up */
    moved[0] = 2000U;
    moved[1] = 900U;
    assert(eps_mode_update(&m, moved, 21000U) == EPS_MODE_WAKE_UP);
    assert(eps_mode_servo_enabled(&m));
    printf("[PASS] test_idle_and_wake\n");
}

static void test_emergency_override(void)
{
    eps_mode_t m;
    const uint16_t adc[2] = { 4095U, 0U };
    uint8_t d[3];

    eps_mode_init(&m, 0U);
    eps_mode_frame(&m, adc, 2500U, d);
    assert(d[0] == eps_throttle_profile(2500U) && d[1] == 0U && d[2] == 255U);

    assert(eps_mode_set_emergency(&m, true, 3000U));
    assert(!eps_mode_set_emergency(&m, true, 3100U));      /* repeated crash frame */
    assert(!eps_mode_servo_enabled(&m));
    eps_mode_frame(&m, adc, 3200U, d);
    assert(d[0] == 0U && d[1] == 100U && d[2] == 255U);    /* steering still reported */

    /* Activity during an emergency does not wake an idle node */
    m.idle = true;
    const uint16_t moved[2] = { 0U, 4095U };
    assert(eps_mode_update(&m, moved, 4000U) == EPS_MODE_NO_CHANGE);
    assert(m.idle);
    m.idle = false;

    /* Recovery restarts the throttle profile from 0 */
    assert(eps_mode_set_emergency(&m, false, 10000U));
    assert(eps_mode_servo_enabled(&m));
    eps_mode_frame(&m, adc, 10000U, d);
    assert(d[0] == 0U && d[1] == 0U);
    eps_mode_frame(&m, adc, 12500U, d);
    assert(d[0] == eps_throttle_profile(2500U));
    printf("[PASS] test_emergency_override\n");
}

static void test_adc_average(void)
{
    const uint16_t one[2] = { 4095U, 7U };
    const uint16_t eight[16] = { 100, 0, 101, 4095, 102, 0, 103, 4095,
                                 104, 0, 105, 4095, 106, 0, 107, 4095 };
    uint16_t out[2];

    eps_adc_average(one, 1U, out);                  /* no oversampling: unchanged */
    assert(out[EPS_ADC_CH_STEERING] == 4095U && out[EPS_ADC_CH_BRAKE] == 7U);

    eps_adc_average(eight, 8U, out);                /* channels are not mixed */
    assert(out[EPS_ADC_CH_STEERING] == 104U);       /* 103.5 rounds up */
    assert(out[EPS_ADC_CH_BRAKE] == 2048U);         /* 2047.5 rounds up */

    /* Noise: +/-6 counts of alternating noise averages out completely */
    uint16_t noisy[32];
    for (int i = 0; i < 16; i++) {
        noisy[i * 2] = (uint16_t)(2000 + ((i & 1) ? 6 : -6));
        noisy[i * 2 + 1] = 3000U;
    }
    eps_adc_average(noisy, 16U, out);
    assert(out[EPS_ADC_CH_STEERING] == 2000U && out[EPS_ADC_CH_BRAKE] == 3000U);
    printf("[PASS] test_adc_average\n");
}

int main(void)
{
    test_idle_and_wake();
    test_emergency_override();
    test_adc_average();
    printf("All EPS mode tests passed.\n");
    return 0;
}
