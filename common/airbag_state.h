/**
 * @file    airbag_state.h
 * @brief   Airbag node state: crash latch, buzzer, 0x010 frame schedule,
 *          MPU6050 health / recovery policy, and fixed-point g for logs.
 *
 * Pure C, no HAL or RTOS dependency, unit-tested on the host
 * (tests/test_airbag_state.c).
 */
#ifndef AIRBAG_STATE_H
#define AIRBAG_STATE_H

#include <stdbool.h>
#include <stdint.h>

#include "airbag_logic.h"

#define AIRBAG_I2C_FAIL_LIMIT        10U   /* consecutive read errors (150 ms at 15 ms, 50 ms at 5 ms) */
#define AIRBAG_MPU_RECOVER_PERIOD_MS 500U  /* at most one recovery every 500 ms */

/* ---- Crash latch, buzzer and 0x010 schedule ------------------------------ */

typedef struct {
    bool     crashed;        /* latched until reset */
    uint32_t crash_ms;
    uint32_t last_tx_ms;
    bool     tx_due_now;     /* boot heartbeat / first crash frame */
} airbag_state_t;

typedef struct {
    bool    crash_detected;  /* first sample over the threshold: log once */
    bool    buzzer_on;       /* for AIRBAG_BUZZER_MS after the crash */
    bool    send;            /* transmit 0x010 now */
    uint8_t payload;         /* AIRBAG_STATE_SAFE / AIRBAG_STATE_CRASH */
} airbag_step_t;

/** The first step sends a SAFE frame at once (unlocks EPS / ABS after a reset). */
void airbag_state_init(airbag_state_t *s, uint32_t now_ms);

/**
 * One sample. A crash latches, sends 0x010 = 1 at once and then every
 * CAN_PERIOD_AIRBAG_CRASH_MS; otherwise a SAFE heartbeat every
 * CAN_PERIOD_AIRBAG_SAFE_MS.
 */
airbag_step_t airbag_state_step(airbag_state_t *s, bool crash_now, uint32_t now_ms);

/* ---- MPU6050 health ------------------------------------------------------- */

typedef struct {
    bool     ready;          /* last init succeeded */
    uint8_t  fail_streak;    /* consecutive failed reads (saturates at 255) */
    uint32_t err_count;      /* total failed reads */
    uint32_t recover_count;  /* recoveries attempted at run time */
    uint32_t last_recover_ms;
} mpu_health_t;

void mpu_health_init(mpu_health_t *h, bool ready, uint32_t now_ms);

/** Record the result of one accelerometer read. */
void mpu_health_read_result(mpu_health_t *h, bool ok);

/**
 * True when a bus recovery + re-init must run now: the sensor is not ready
 * or AIRBAG_I2C_FAIL_LIMIT reads in a row failed, and the last attempt is
 * at least AIRBAG_MPU_RECOVER_PERIOD_MS old. Counts the attempt.
 */
bool mpu_health_recovery_due(mpu_health_t *h, uint32_t now_ms);

/** Result of the re-init that followed mpu_health_recovery_due(). */
void mpu_health_recovered(mpu_health_t *h, bool ok);

/* ---- Logging -------------------------------------------------------------- */

/**
 * Raw accelerometer count (+/-8 g, 4096 LSB/g) to hundredths of g, rounded
 * half away from zero like printf("%.2f"). Lets the log print "-0.50" with
 * integers only (no float formatting in the firmware).
 */
int32_t airbag_raw_to_centi_g(int16_t raw);

#endif /* AIRBAG_STATE_H */
