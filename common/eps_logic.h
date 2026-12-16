/**
 * @file    eps_logic.h
 * @brief   EPS node control logic without any hardware access.
 */
#ifndef EPS_LOGIC_H
#define EPS_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#define EPS_ADC_MAX             4095
#define EPS_ADC_NOISE_THRESHOLD 20      /* counts: change needed to count as driver activity */
#define EPS_IDLE_TIMEOUT_MS     3000U   /* no activity for this long -> idle mode */
#define EPS_SERVO_PERIOD_MS     20U     /* servo update period */
#define EPS_SERVO_MIN_US        1000U
#define EPS_SERVO_MAX_US        2000U
#define EPS_SERVO_CENTER_US     1500U
#define EPS_SERVO_DEADBAND_US   5       /* ignore target changes up to this size */
#define EPS_SERVO_SLEW_US       30      /* max change per update */
#define EPS_PROFILE_PERIOD_MS   30000U  /* scripted throttle profile length */

/** Arduino-style linear map with integer arithmetic. */
long eps_map(long x, long in_min, long in_max, long out_min, long out_max);

/** Scripted throttle (%) at @p elapsed_ms since the profile (re)started. Repeats every 30 s. */
uint8_t eps_throttle_profile(uint32_t elapsed_ms);

/** Brake pedal percentage (0..100) from a 12-bit ADC sample. */
uint8_t eps_brake_percent(uint16_t adc);

/** Steering byte (0..255) for the 0x100 frame from a 12-bit ADC sample. */
uint8_t eps_steering_byte(uint16_t adc);

/**
 * Driver activity detection. Returns true when any channel moved by more than
 * EPS_ADC_NOISE_THRESHOLD since the last accepted value; accepted values are
 * stored in @p last.
 */
bool eps_activity_detect(const uint16_t now[2], uint16_t last[2]);

/** Servo smoothing state: EMA filter + deadband + slew-rate limit. */
typedef struct {
    uint32_t smoothed_q8;   /* EMA of the steering ADC, Q8 (no float on the M3) */
    uint32_t last_duty_us;
} eps_servo_t;

#define EPS_SERVO_EMA_NUM   15U    /* new sample weight 15 / 100 */
#define EPS_SERVO_EMA_DEN   100U
#define EPS_SERVO_FRAC_BITS 8U

void eps_servo_init(eps_servo_t *s);

/**
 * Feed one steering ADC sample. Returns true when the servo pulse width must
 * be updated, and then writes the new width (us) to @p duty_us.
 */
bool eps_servo_update(eps_servo_t *s, uint16_t steering_adc, uint32_t *duty_us);

#endif /* EPS_LOGIC_H */
