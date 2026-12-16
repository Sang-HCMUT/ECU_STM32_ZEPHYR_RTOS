/*
 * ECU CAN layer on top of the Zephyr CAN API, shared by the EPS, ABS and
 * Airbag applications.
 *
 * Usage:
 *   ecu_can_init(CAN_MODE_NORMAL);
 *   ecu_can_subscribe(CAN_ID_AIRBAG, CAN_DLC_AIRBAG, on_airbag, NULL);
 *   ecu_can_start();
 *   ecu_can_send(CAN_ID_EPS, data, CAN_DLC_EPS);
 *
 * Handlers run in the ecu_can RX thread (never in an ISR), one frame at a
 * time, so they may log, take mutexes and touch PWM / GPIO drivers.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ECU_CAN_H_
#define ECU_CAN_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/drivers/can.h>

#include "can_rx_table.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Counters and bus state, see ecu_can_get_stats(). */
struct ecu_can_stats {
	enum can_state state;   /**< current controller state */
	uint8_t tec;            /**< transmit error counter */
	uint8_t rec;            /**< receive error counter */
	uint32_t tx_ok;         /**< frames acknowledged on the bus */
	uint32_t tx_err;        /**< frames that completed with an error */
	uint32_t tx_dropped;    /**< frames not queued (no free mailbox, bus-off) */
	uint32_t rx_ok;         /**< frames delivered to a handler */
	uint32_t rx_dlc_err;    /**< frames dropped for a wrong DLC */
	uint32_t rx_unknown;    /**< frames with no subscriber */
	uint32_t bus_off;       /**< number of bus-off events */
};

/**
 * Take the controller (DT chosen zephyr,canbus) and set its mode.
 * @param mode CAN_MODE_NORMAL on the bus, CAN_MODE_LOOPBACK for self-tests.
 * @retval 0 on success, -ENODEV if the controller is not ready,
 *         -EALREADY if already initialised, or a CAN driver error.
 */
int ecu_can_init(can_mode_t mode);

/**
 * Receive @p id (11-bit) with exactly @p dlc bytes. Adds one exact-match
 * hardware filter. Only allowed between ecu_can_init() and ecu_can_start().
 * @retval 0 on success, -EINVAL bad ID/DLC/handler, -EEXIST duplicate,
 *         -ENOSPC table or hardware filters full, -EBUSY already started.
 */
int ecu_can_subscribe(uint32_t id, uint8_t dlc, can_rx_handler_t handler,
		      void *user_data);

/** Start the controller: the node joins the bus. */
int ecu_can_start(void);

/** Stop the controller (frames are no longer sent or received). */
int ecu_can_stop(void);

/**
 * Queue one standard data frame. Does not wait for the bus: completion is
 * counted in tx_ok / tx_err.
 * @retval 0 queued, -EINVAL bad ID/DLC, -ENETDOWN not started,
 *         -EAGAIN no free mailbox (counted in tx_dropped),
 *         -ENETUNREACH bus-off (counted in tx_dropped).
 */
int ecu_can_send(uint32_t id, const uint8_t *data, uint8_t dlc);

/**
 * True when @p id never delivered a valid frame or the last one is older
 * than @p timeout_ms. Safe to call from any thread.
 */
bool ecu_can_rx_timed_out(uint32_t id, uint32_t timeout_ms);

/** Snapshot of the counters plus the live state and TEC/REC. */
void ecu_can_get_stats(struct ecu_can_stats *stats);

#ifdef __cplusplus
}
#endif

#endif /* ECU_CAN_H_ */
