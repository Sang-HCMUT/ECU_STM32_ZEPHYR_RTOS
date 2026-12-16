/*
 * Board bring-up for ecu_f103: status LED, console on USART1 and a bxCAN
 * self-test in loopback mode, so the CAN controller, its clock and pinctrl
 * can be checked without a transceiver or a second node on the bus.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(bringup, LOG_LEVEL_INF);

#define SELFTEST_CAN_ID   0x7F0U
#define SELFTEST_TIMEOUT  K_MSEC(100)
#define LED_PERIOD_MS     500
#define STATUS_PERIOD_MS  5000

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

CAN_MSGQ_DEFINE(selftest_msgq, 2);

static const char *can_state_str(enum can_state state)
{
	switch (state) {
	case CAN_STATE_ERROR_ACTIVE:  return "error-active";
	case CAN_STATE_ERROR_WARNING: return "error-warning";
	case CAN_STATE_ERROR_PASSIVE: return "error-passive";
	case CAN_STATE_BUS_OFF:       return "bus-off";
	case CAN_STATE_STOPPED:       return "stopped";
	default:                      return "unknown";
	}
}

/* Send one frame in loopback mode and check it comes back through a filter. */
static int can_loopback_selftest(void)
{
	const struct can_filter filter = {
		.id = SELFTEST_CAN_ID,
		.mask = CAN_STD_ID_MASK,
		.flags = 0U,
	};
	const struct can_frame tx = {
		.id = SELFTEST_CAN_ID,
		.dlc = 2U,
		.data = { 0xA5U, 0x5AU },
	};
	struct can_frame rx;
	int filter_id;
	int err;

	err = can_set_mode(can_dev, CAN_MODE_LOOPBACK);
	if (err != 0) {
		LOG_ERR("can_set_mode(LOOPBACK) failed: %d", err);
		return err;
	}

	filter_id = can_add_rx_filter_msgq(can_dev, &selftest_msgq, &filter);
	if (filter_id < 0) {
		LOG_ERR("can_add_rx_filter_msgq failed: %d", filter_id);
		return filter_id;
	}

	err = can_start(can_dev);
	if (err != 0) {
		LOG_ERR("can_start failed: %d", err);
		goto out_filter;
	}

	err = can_send(can_dev, &tx, SELFTEST_TIMEOUT, NULL, NULL);
	if (err != 0) {
		LOG_ERR("can_send failed: %d", err);
		goto out_stop;
	}

	err = k_msgq_get(&selftest_msgq, &rx, SELFTEST_TIMEOUT);
	if (err != 0) {
		LOG_ERR("no loopback frame received: %d", err);
		goto out_stop;
	}

	if (rx.id != tx.id || rx.dlc != tx.dlc ||
	    rx.data[0] != tx.data[0] || rx.data[1] != tx.data[1]) {
		LOG_ERR("loopback frame mismatch (id 0x%03x dlc %u)", rx.id, rx.dlc);
		err = -EIO;
	}

out_stop:
	(void)can_stop(can_dev);
out_filter:
	can_remove_rx_filter(can_dev, filter_id);
	return err;
}

int main(void)
{
	enum can_state state;
	struct can_bus_err_cnt err_cnt;
	uint32_t core_clk;
	int64_t next_status = 0;
	int err;

	LOG_INF("ecu_f103 bring-up, %s", CONFIG_BOARD_TARGET);

	if (!gpio_is_ready_dt(&led) ||
	    gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE) != 0) {
		LOG_ERR("status LED not ready");
		return 0;
	}

	if (!device_is_ready(can_dev)) {
		LOG_ERR("%s not ready", can_dev->name);
		return 0;
	}

	(void)can_get_core_clock(can_dev, &core_clk);
	LOG_INF("%s core clock %u Hz", can_dev->name, core_clk);

	err = can_loopback_selftest();
	LOG_INF("CAN loopback self-test: %s", err == 0 ? "PASS" : "FAIL");

	/* Back to normal mode so the node can join the real bus. */
	err = can_set_mode(can_dev, CAN_MODE_NORMAL);
	if (err == 0) {
		err = can_start(can_dev);
	}
	if (err != 0) {
		LOG_ERR("could not start CAN in normal mode: %d", err);
	}

	while (true) {
		gpio_pin_toggle_dt(&led);

		if (k_uptime_get() >= next_status) {
			next_status = k_uptime_get() + STATUS_PERIOD_MS;
			if (can_get_state(can_dev, &state, &err_cnt) == 0) {
				LOG_INF("CAN %s TEC=%u REC=%u", can_state_str(state),
					err_cnt.tx_err_cnt, err_cnt.rx_err_cnt);
			}
		}

		k_msleep(LED_PERIOD_MS);
	}

	return 0;
}
