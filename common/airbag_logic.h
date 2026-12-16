/**
 * @file    airbag_logic.h
 * @brief   Airbag node crash detection without any hardware access.
 */
#ifndef AIRBAG_LOGIC_H
#define AIRBAG_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#define AIRBAG_ACCEL_LSB_PER_G   4096     /* MPU6050 at +/-8 g */
#define AIRBAG_CRASH_G           5        /* impact threshold */
#define AIRBAG_SAMPLE_PERIOD_MS  15U
#define AIRBAG_BUZZER_MS         5000U    /* buzzer on time after a crash */

/* (5 g * 4096 LSB/g)^2 = 419430400: compare squared magnitudes, no sqrt/float */
#define AIRBAG_CRASH_RAW_SQ_THRESHOLD \
    ((int64_t)AIRBAG_CRASH_G * AIRBAG_ACCEL_LSB_PER_G * AIRBAG_CRASH_G * AIRBAG_ACCEL_LSB_PER_G)

/** Squared magnitude of a raw 3-axis sample. */
int64_t airbag_raw_mag_sq(int16_t x, int16_t y, int16_t z);

/** True when the raw sample exceeds the crash threshold. */
bool airbag_is_crash(int16_t x, int16_t y, int16_t z);

#endif /* AIRBAG_LOGIC_H */
