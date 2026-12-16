/*
 * ecu_can tests in CAN loopback mode: every frame sent is received by the
 * same controller, so the whole path (hardware filter -> msgq -> RX thread
 * -> DLC check -> handler, TX completion, timeouts) runs without a bus.
 *
 * Runs on the ecu_f103 board (bxCAN in loopback mode, no transceiver
 * needed); flash it with flash_uart.py --build-dir build/test_ecu_can.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <ecu/ecu_can.h>
#include "can_matrix.h"

#define RX_WAIT        K_MSEC(100)
#define ID_UNSUBSCRIBED 0x200U
#define ID_LATE         0x300U

struct rx_capture {
	struct k_sem sem;
	uint32_t id;
	uint8_t data[CAN_MAX_DLC];
	uint8_t dlc;
};

static struct rx_capture eps_rx;
static struct rx_capture airbag_rx;

static void capture(uint32_t id, const uint8_t *data, uint8_t dlc, void *user_data)
{
	struct rx_capture *c = user_data;

	c->id = id;
	c->dlc = dlc;
	memcpy(c->data, data, dlc);
	k_sem_give(&c->sem);
}

static void *suite_setup(void)
{
	k_sem_init(&eps_rx.sem, 0, 10);
	k_sem_init(&airbag_rx.sem, 0, 10);

	zassert_ok(ecu_can_init(CAN_MODE_LOOPBACK));
	zassert_equal(ecu_can_init(CAN_MODE_LOOPBACK), -EALREADY);

	zassert_ok(ecu_can_subscribe(CAN_ID_EPS, CAN_DLC_EPS, capture, &eps_rx));
	zassert_ok(ecu_can_subscribe(CAN_ID_AIRBAG, CAN_DLC_AIRBAG, capture, &airbag_rx));
	zassert_equal(ecu_can_subscribe(CAN_ID_EPS, CAN_DLC_EPS, capture, &eps_rx), -EEXIST);
	zassert_equal(ecu_can_subscribe(0x800U, 1U, capture, NULL), -EINVAL);
	zassert_equal(ecu_can_subscribe(0x101U, 9U, capture, NULL), -EINVAL);

	zassert_ok(ecu_can_start());
	return NULL;
}

static void before_each(void *fixture)
{
	ARG_UNUSED(fixture);
	k_sem_reset(&eps_rx.sem);
	k_sem_reset(&airbag_rx.sem);
}

ZTEST(ecu_can, test_subscribe_after_start_rejected)
{
	zassert_equal(ecu_can_subscribe(ID_LATE, 1U, capture, NULL), -EBUSY);
}

ZTEST(ecu_can, test_eps_frame_delivered)
{
	uint8_t tx[CAN_DLC_EPS];

	can_eps_encode(tx, 40U, 10U, 200U);
	zassert_ok(ecu_can_send(CAN_ID_EPS, tx, CAN_DLC_EPS));

	zassert_ok(k_sem_take(&eps_rx.sem, RX_WAIT), "EPS frame not delivered");
	zassert_equal(eps_rx.id, CAN_ID_EPS);
	zassert_equal(eps_rx.dlc, CAN_DLC_EPS);
	zassert_mem_equal(eps_rx.data, tx, CAN_DLC_EPS);
}

ZTEST(ecu_can, test_wrong_dlc_dropped)
{
	struct ecu_can_stats before, after;
	const uint8_t tx[2] = { 1U, 2U };

	ecu_can_get_stats(&before);
	zassert_ok(ecu_can_send(CAN_ID_EPS, tx, sizeof(tx)));

	zassert_equal(k_sem_take(&eps_rx.sem, RX_WAIT), -EAGAIN,
		      "frame with a wrong DLC reached the handler");
	ecu_can_get_stats(&after);
	zassert_equal(after.rx_dlc_err, before.rx_dlc_err + 1U);
	zassert_equal(after.rx_ok, before.rx_ok);
}

ZTEST(ecu_can, test_unsubscribed_id_filtered_in_hardware)
{
	struct ecu_can_stats before, after;
	const uint8_t tx[1] = { 0xAAU };

	ecu_can_get_stats(&before);
	zassert_ok(ecu_can_send(ID_UNSUBSCRIBED, tx, sizeof(tx)));
	k_msleep(50);
	ecu_can_get_stats(&after);

	/* Rejected by the acceptance filter: never reaches the RX thread */
	zassert_equal(after.rx_unknown, before.rx_unknown);
	zassert_equal(after.rx_ok, before.rx_ok);
	zassert_equal(after.tx_ok, before.tx_ok + 1U);
}

ZTEST(ecu_can, test_rx_timeout)
{
	const uint8_t crash[CAN_DLC_AIRBAG] = { AIRBAG_STATE_CRASH };
	const uint32_t timeout_ms = 50U;

	zassert_true(ecu_can_rx_timed_out(ID_UNSUBSCRIBED, timeout_ms));

	zassert_ok(ecu_can_send(CAN_ID_AIRBAG, crash, CAN_DLC_AIRBAG));
	zassert_ok(k_sem_take(&airbag_rx.sem, RX_WAIT));
	zassert_equal(airbag_rx.data[0], AIRBAG_STATE_CRASH);
	zassert_false(ecu_can_rx_timed_out(CAN_ID_AIRBAG, timeout_ms));

	k_msleep(timeout_ms + 10U);
	zassert_true(ecu_can_rx_timed_out(CAN_ID_AIRBAG, timeout_ms));
}

ZTEST(ecu_can, test_tx_stats_and_state)
{
	struct ecu_can_stats before, after;
	const uint8_t tx[CAN_DLC_AIRBAG] = { AIRBAG_STATE_SAFE };

	ecu_can_get_stats(&before);
	for (int i = 0; i < 3; i++) {
		zassert_ok(ecu_can_send(CAN_ID_AIRBAG, tx, CAN_DLC_AIRBAG));
		zassert_ok(k_sem_take(&airbag_rx.sem, RX_WAIT));
	}
	k_msleep(10); /* TX-done callbacks may run after the RX handler */
	ecu_can_get_stats(&after);

	zassert_equal(after.tx_ok, before.tx_ok + 3U);
	zassert_equal(after.tx_err, before.tx_err);
	zassert_equal(after.rx_ok, before.rx_ok + 3U);
	zassert_equal(after.state, CAN_STATE_ERROR_ACTIVE);
	zassert_equal(after.bus_off, 0U);
}

ZTEST(ecu_can, test_send_argument_checks)
{
	const uint8_t tx[1] = { 0U };

	zassert_equal(ecu_can_send(0x800U, tx, 1U), -EINVAL);
	zassert_equal(ecu_can_send(CAN_ID_EPS, tx, 9U), -EINVAL);
	zassert_equal(ecu_can_send(CAN_ID_EPS, NULL, 1U), -EINVAL);
}

ZTEST_SUITE(ecu_can, NULL, suite_setup, before_each, NULL, NULL);
