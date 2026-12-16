/**
 * @file    can_matrix.h
 * @brief   CAN 2.0A matrix shared by the EPS, ABS and Airbag nodes
 *          (500 kbps, standard IDs).
 *
 * Pure C, no HAL or RTOS dependency: safe to include from firmware and
 * from host unit tests.
 */
#ifndef CAN_MATRIX_H
#define CAN_MATRIX_H

#include <stdint.h>

/* ---- Identifiers (lower ID = higher arbitration priority) -------------- */
#define CAN_ID_AIRBAG   0x010U  /* Airbag: crash flag / safe heartbeat */
#define CAN_ID_EPS      0x100U  /* EPS: throttle, brake, steering      */
#define CAN_ID_ABS      0x102U  /* ABS: average RPM, ABS active flag   */

/* ---- Data length codes -------------------------------------------------- */
#define CAN_DLC_AIRBAG  1U
#define CAN_DLC_EPS     3U
#define CAN_DLC_ABS     3U

/* ---- Transmit periods (ms) ---------------------------------------------- */
#define CAN_PERIOD_EPS_ACTIVE_MS    50U
#define CAN_PERIOD_EPS_IDLE_MS      500U
#define CAN_PERIOD_ABS_MS           50U
#define CAN_PERIOD_AIRBAG_SAFE_MS   500U
#define CAN_PERIOD_AIRBAG_CRASH_MS  100U

/* ---- 0x010 Airbag payload ----------------------------------------------- */
#define AIRBAG_STATE_SAFE   0U
#define AIRBAG_STATE_CRASH  1U

/* ---- 0x100 EPS payload: [0] throttle %, [1] brake %, [2] steering 0..255 */
static inline void can_eps_encode(uint8_t data[CAN_DLC_EPS],
                                  uint8_t throttle_pct, uint8_t brake_pct,
                                  uint8_t steering)
{
    data[0] = throttle_pct;
    data[1] = brake_pct;
    data[2] = steering;
}

/* ---- 0x102 ABS payload: [0..1] average RPM big-endian, [2] abs_active ---- */
static inline void can_abs_encode(uint8_t data[CAN_DLC_ABS],
                                  uint32_t rpm_avg, uint8_t abs_active)
{
    if (rpm_avg > 0xFFFFU) {
        rpm_avg = 0xFFFFU;   /* 16-bit field: saturate, never wrap */
    }
    data[0] = (uint8_t)((rpm_avg >> 8) & 0xFFU);
    data[1] = (uint8_t)(rpm_avg & 0xFFU);
    data[2] = abs_active;
}

static inline uint16_t can_abs_decode_rpm(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
}

#endif /* CAN_MATRIX_H */
