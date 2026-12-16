/**
 * @file    airbag_state.c
 * @brief   See airbag_state.h.
 */
#include "airbag_state.h"

#include "can_matrix.h"

void airbag_state_init(airbag_state_t *s, uint32_t now_ms)
{
    s->crashed = false;
    s->crash_ms = 0U;
    s->last_tx_ms = now_ms;
    s->tx_due_now = true;
}

airbag_step_t airbag_state_step(airbag_state_t *s, bool crash_now, uint32_t now_ms)
{
    airbag_step_t out = { false, false, false, AIRBAG_STATE_SAFE };

    if (crash_now && !s->crashed) {
        s->crashed = true;
        s->crash_ms = now_ms;
        s->tx_due_now = true;          /* do not wait for the next period */
        out.crash_detected = true;
    }

    uint32_t period = CAN_PERIOD_AIRBAG_SAFE_MS;

    if (s->crashed) {
        out.payload = AIRBAG_STATE_CRASH;
        out.buzzer_on = (now_ms - s->crash_ms) <= AIRBAG_BUZZER_MS;
        period = CAN_PERIOD_AIRBAG_CRASH_MS;
    }

    if (s->tx_due_now || (now_ms - s->last_tx_ms >= period)) {
        s->tx_due_now = false;
        s->last_tx_ms = now_ms;
        out.send = true;
    }
    return out;
}

void mpu_health_init(mpu_health_t *h, bool ready, uint32_t now_ms)
{
    h->ready = ready;
    h->fail_streak = 0U;
    h->err_count = 0U;
    h->recover_count = 0U;
    h->last_recover_ms = now_ms;
}

void mpu_health_read_result(mpu_health_t *h, bool ok)
{
    if (ok) {
        h->fail_streak = 0U;
        return;
    }
    h->err_count++;
    if (h->fail_streak < 255U) {
        h->fail_streak++;
    }
}

bool mpu_health_recovery_due(mpu_health_t *h, uint32_t now_ms)
{
    if (h->ready && h->fail_streak < AIRBAG_I2C_FAIL_LIMIT) {
        return false;
    }
    if (now_ms - h->last_recover_ms < AIRBAG_MPU_RECOVER_PERIOD_MS) {
        return false;
    }
    h->last_recover_ms = now_ms;
    h->recover_count++;
    return true;
}

void mpu_health_recovered(mpu_health_t *h, bool ok)
{
    h->ready = ok;
    h->fail_streak = 0U;
}

int32_t airbag_raw_to_centi_g(int16_t raw)
{
    int32_t scaled = (int32_t)raw * 100;
    int32_t half = AIRBAG_ACCEL_LSB_PER_G / 2;

    /* C division truncates toward zero: add half with the sign of the value */
    return (scaled >= 0 ? scaled + half : scaled - half) / AIRBAG_ACCEL_LSB_PER_G;
}
