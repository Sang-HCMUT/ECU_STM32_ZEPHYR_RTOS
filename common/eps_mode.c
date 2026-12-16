/**
 * @file    eps_mode.c
 * @brief   See eps_mode.h.
 */
#include "eps_mode.h"

#include "can_matrix.h"

void eps_mode_init(eps_mode_t *m, uint32_t now_ms)
{
    m->idle = false;
    m->emergency = false;
    m->last_active_ms = now_ms;
    m->profile_start_ms = now_ms;
    m->last_adc[0] = 0U;
    m->last_adc[1] = 0U;
}

eps_mode_event_t eps_mode_update(eps_mode_t *m, const uint16_t adc[2], uint32_t now_ms)
{
    if (eps_activity_detect(adc, m->last_adc)) {
        m->last_active_ms = now_ms;
        /* Driver input wakes the node, except during an emergency */
        if (m->idle && !m->emergency) {
            m->idle = false;
            return EPS_MODE_WAKE_UP;
        }
        return EPS_MODE_NO_CHANGE;
    }

    if (!m->idle && (now_ms - m->last_active_ms > EPS_IDLE_TIMEOUT_MS)) {
        m->idle = true;
        return EPS_MODE_ENTER_IDLE;
    }
    return EPS_MODE_NO_CHANGE;
}

bool eps_mode_set_emergency(eps_mode_t *m, bool crash, uint32_t now_ms)
{
    if (crash == m->emergency) {
        return false;
    }
    m->emergency = crash;
    if (!crash) {
        m->profile_start_ms = now_ms;
    }
    return true;
}

bool eps_mode_servo_enabled(const eps_mode_t *m)
{
    return !m->idle && !m->emergency;
}

uint32_t eps_mode_tx_period_ms(const eps_mode_t *m)
{
    return m->idle ? CAN_PERIOD_EPS_IDLE_MS : CAN_PERIOD_EPS_ACTIVE_MS;
}

void eps_mode_frame(const eps_mode_t *m, const uint16_t adc[2], uint32_t now_ms,
                    uint8_t data[3])
{
    uint8_t throttle = eps_throttle_profile(now_ms - m->profile_start_ms);
    uint8_t brake = eps_brake_percent(adc[EPS_ADC_CH_BRAKE]);

    if (m->emergency) {
        throttle = 0U;
        brake = 100U;
    }
    can_eps_encode(data, throttle, brake, eps_steering_byte(adc[EPS_ADC_CH_STEERING]));
}

void eps_adc_average(const uint16_t *interleaved, uint32_t samplings, uint16_t out[2])
{
    for (uint32_t ch = 0U; ch < 2U; ch++) {
        uint32_t sum = 0U;

        for (uint32_t i = 0U; i < samplings; i++) {
            sum += interleaved[(i * 2U) + ch];
        }
        out[ch] = (uint16_t)((sum + (samplings / 2U)) / samplings);
    }
}
