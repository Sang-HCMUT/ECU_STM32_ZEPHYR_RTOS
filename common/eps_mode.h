/**
 * @file    eps_mode.h
 * @brief   EPS node operating mode: idle (power saving), Airbag emergency,
 *          and the content / period of the 0x100 frame.
 *
 * Pure C, no HAL or RTOS dependency, so the Zephyr application only does
 * I/O and the behaviour is unit-tested on the host (tests/test_eps_mode.c).
 */
#ifndef EPS_MODE_H
#define EPS_MODE_H

#include <stdbool.h>
#include <stdint.h>

#include "eps_logic.h"

#define EPS_ADC_CH_STEERING 0
#define EPS_ADC_CH_BRAKE    1

typedef struct {
    bool     idle;               /* no driver input for EPS_IDLE_TIMEOUT_MS */
    bool     emergency;          /* Airbag reported a crash */
    uint32_t last_active_ms;
    uint32_t profile_start_ms;   /* throttle profile restarts after a crash */
    uint16_t last_adc[2];        /* last accepted steering / brake samples */
} eps_mode_t;

typedef enum {
    EPS_MODE_NO_CHANGE = 0,
    EPS_MODE_ENTER_IDLE,         /* servo output must stop */
    EPS_MODE_WAKE_UP,            /* servo output may restart */
} eps_mode_event_t;

void eps_mode_init(eps_mode_t *m, uint32_t now_ms);

/** Feed one pair of ADC samples ([0] steering, [1] brake). */
eps_mode_event_t eps_mode_update(eps_mode_t *m, const uint16_t adc[2], uint32_t now_ms);

/**
 * Airbag 0x010 state. Returns true when the emergency state changed.
 * Leaving the emergency restarts the throttle profile at @p now_ms.
 */
bool eps_mode_set_emergency(eps_mode_t *m, bool crash, uint32_t now_ms);

/** Servo PWM must run (not idle, no emergency). */
bool eps_mode_servo_enabled(const eps_mode_t *m);

/** Period of the 0x100 frame: 50 ms active, 500 ms idle. */
uint32_t eps_mode_tx_period_ms(const eps_mode_t *m);

/** 0x100 payload: profile throttle, brake pedal, steering; 0 % / 100 % in an emergency. */
void eps_mode_frame(const eps_mode_t *m, const uint16_t adc[2], uint32_t now_ms,
                    uint8_t data[3]);

/**
 * Average @p samplings rounds of the two-channel sequence stored interleaved
 * as [steer0, brake0, steer1, brake1, ...] (what one ADC read with
 * extra samplings writes through DMA) into @p out, rounded to nearest.
 * @p samplings must be at least 1.
 */
void eps_adc_average(const uint16_t *interleaved, uint32_t samplings, uint16_t out[2]);

#endif /* EPS_MODE_H */
