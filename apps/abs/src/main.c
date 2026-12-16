/*
 * ABS ECU (CAN ID 0x102) on Zephyr RTOS.
 *
 * Kernel objects:
 *
 *   ecu_can RX thread  0x100 EPS    -> throttle / brake, re-arms the EPS
 *                                      timeout (k_work_delayable)
 *                      0x010 Airbag -> emergency flag
 *   EPS timeout work   fires 1200 ms after the last valid 0x100 and cuts the
 *                      motors at once (no polling period added)
 *   control thread     every 10 ms: wheel encoders -> RPM (M/T method),
 *                      abs_ctrl_step() -> H-bridge drivers (20 kHz PWM),
 *                      task watchdog check-in;
 *                      every 50 ms: 0x102 frame;
 *                      every 500 ms: status log
 *
 * Control decisions come from common/abs_logic.c, unit-tested on the host.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/task_wdt/task_wdt.h>

#include <ecu/drivers/hbridge.h>
#include <ecu/ecu_can.h>

#include "abs_logic.h"
#include "can_matrix.h"
#include "fixed_rate.h"

LOG_MODULE_REGISTER(abs, CONFIG_ABS_LOG_LEVEL);

/* Tunables: apps/abs/Kconfig */
BUILD_ASSERT(CONFIG_ABS_LOG_PERIOD_MS % ABS_CTRL_PERIOD_MS == 0,
	     "ABS_LOG_PERIOD_MS must be a multiple of the control period");

static const struct device *const encoder_left = DEVICE_DT_GET(DT_NODELABEL(encoder_left));
static const struct device *const encoder_right = DEVICE_DT_GET(DT_NODELABEL(encoder_right));
static const struct device *const motor_left = DEVICE_DT_GET(DT_NODELABEL(motor_left));
static const struct device *const motor_right = DEVICE_DT_GET(DT_NODELABEL(motor_right));

/* Written by the CAN RX thread / timeout work, read by the control thread */
static atomic_t throttle_pct;
static atomic_t brake_pct;
static atomic_t emergency;
static atomic_t eps_lost = ATOMIC_INIT(1); /* no valid 0x100 yet */

static void motors_off(void)
{
	(void)hbridge_coast(motor_left);
	(void)hbridge_coast(motor_right);
}

/* ---- EPS 0x100 timeout --------------------------------------------------- */

static void eps_timeout_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (!atomic_set(&eps_lost, 1)) {
		motors_off();
		LOG_WRN("[FAILSAFE] no valid 0x100 for %u ms: motors off", ABS_EPS_TIMEOUT_MS);
	}
}

static K_WORK_DELAYABLE_DEFINE(eps_timeout_work, eps_timeout_handler);

/* ---- CAN handlers (ecu_can RX thread) ----------------------------------- */

static void on_eps(uint32_t id, const uint8_t *data, uint8_t dlc, void *user_data)
{
	ARG_UNUSED(id);
	ARG_UNUSED(dlc);
	ARG_UNUSED(user_data);

	atomic_set(&throttle_pct, data[0]);
	atomic_set(&brake_pct, data[1]);

	/* Only a frame with the right DLC gets here, so a malformed 0x100 never
	 * re-arms the timeout.
	 */
	(void)k_work_reschedule(&eps_timeout_work, K_MSEC(ABS_EPS_TIMEOUT_MS));
	if (atomic_set(&eps_lost, 0)) {
		LOG_INF("[RECOVERY] EPS 0x100 received: motor control enabled");
	}
}

static void on_airbag(uint32_t id, const uint8_t *data, uint8_t dlc, void *user_data)
{
	ARG_UNUSED(id);
	ARG_UNUSED(dlc);
	ARG_UNUSED(user_data);

	if (data[0] == AIRBAG_STATE_CRASH) {
		if (!atomic_set(&emergency, 1)) {
			motors_off(); /* act now, do not wait for the next control step */
			LOG_WRN("[EMERGENCY] Airbag crash: motor cut!");
		}
	} else if (data[0] == AIRBAG_STATE_SAFE) {
		if (atomic_set(&emergency, 0)) {
			LOG_INF("[RECOVERY] Airbag safe: resuming motor control.");
		}
	}
}

/* ---- Control thread ------------------------------------------------------ */

static uint32_t read_rpm(const struct device *encoder)
{
	struct sensor_value val;

	if (sensor_sample_fetch(encoder) != 0 ||
	    sensor_channel_get(encoder, SENSOR_CHAN_RPM, &val) != 0) {
		return 0U;
	}
	return (uint32_t)val.val1;
}

static void drive(const struct device *motor, uint32_t fwd, uint32_t rev)
{
	if (fwd > 0U) {
		(void)hbridge_drive(motor, HBRIDGE_FORWARD, (uint16_t)MIN(fwd, HBRIDGE_DUTY_MAX));
	} else if (rev > 0U) {
		(void)hbridge_drive(motor, HBRIDGE_REVERSE, (uint16_t)MIN(rev, HBRIDGE_DUTY_MAX));
	} else {
		(void)hbridge_coast(motor);
	}
}

static void control_thread(void *p1, void *p2, void *p3)
{
	abs_ctrl_t ctrl = { 0 };
	abs_ctrl_out_t out = { 0 };
	uint32_t rpm_left = 0U;
	uint32_t rpm_right = 0U;
	int64_t next = k_uptime_get();
	uint32_t ticks = 0U;
	uint32_t overruns = 0U;
	int wdt_channel;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	wdt_channel = task_wdt_add(CONFIG_ABS_WDT_TIMEOUT_MS, NULL, NULL);
	if (wdt_channel < 0) {
		LOG_ERR("task_wdt_add failed: %d", wdt_channel);
	}

	while (true) {
		uint32_t now = k_uptime_get_32();

		/* Every step: wheel speed from edge timestamps (M/T), so a locking
		 * wheel is seen within 10 ms + one pulse period instead of at the
		 * next 50 ms counting window.
		 */
		rpm_left = read_rpm(encoder_left);
		rpm_right = read_rpm(encoder_right);

		/* 50 ms: 0x102 frame */
		if (ticks % (ABS_RPM_WINDOW_MS / ABS_CTRL_PERIOD_MS) == 0U) {
			uint8_t tx[CAN_DLC_ABS];

			can_abs_encode(tx, (rpm_left + rpm_right) / 2U, out.abs_active);
			(void)ecu_can_send(CAN_ID_ABS, tx, CAN_DLC_ABS);
		}

		/* 10 ms: motor control */
		const abs_ctrl_in_t in = {
			.now_ms = now,
			.emergency = atomic_get(&emergency) != 0,
			.eps_timeout = atomic_get(&eps_lost) != 0,
			.throttle_pct = (uint8_t)atomic_get(&throttle_pct),
			.brake_pct = (uint8_t)atomic_get(&brake_pct),
			.rpm_left = rpm_left,
			.rpm_right = rpm_right,
		};

		abs_ctrl_step(&ctrl, &in, &out);

		/* A crash frame or the EPS timeout may have cut the motors since
		 * the inputs were sampled: never drive them again in that case.
		 */
		if (atomic_get(&emergency) != 0 || atomic_get(&eps_lost) != 0) {
			motors_off();
		} else {
			drive(motor_left, out.left_fwd, out.left_rev);
			drive(motor_right, out.right_fwd, out.right_rev);
		}

		/* 500 ms: status line */
		if (ticks % (CONFIG_ABS_LOG_PERIOD_MS / ABS_CTRL_PERIOD_MS) == 0U) {
			struct ecu_can_stats st;

			ecu_can_get_stats(&st);
			LOG_INF("RPM_L: %u | RPM_R: %u | Throttle: %u | Brake: %u | ABS: %u | "
				"Emergency: %u | EPS: %s | TEC=%u REC=%u | OVR=%u",
				rpm_left, rpm_right, in.throttle_pct, in.brake_pct, out.abs_active,
				in.emergency, in.eps_timeout ? "LOST" : "OK", st.tec, st.rec, overruns);
		}

		if (wdt_channel >= 0) {
			(void)task_wdt_feed(wdt_channel);
		}

		ticks++;
		/* fixed rate, no drift; an overrun drops the missed steps */
		overruns += fixed_rate_next(&next, ABS_CTRL_PERIOD_MS, k_uptime_get()) ? 1U : 0U;
		k_sleep(K_TIMEOUT_ABS_MS(next));
	}
}

K_THREAD_STACK_DEFINE(control_stack, CONFIG_ABS_CTRL_STACK_SIZE);
static struct k_thread control_data;

/* ---- Start-up ------------------------------------------------------------ */

static int check_ready(const struct device *const devs[], size_t n)
{
	for (size_t i = 0; i < n; i++) {
		if (!device_is_ready(devs[i])) {
			LOG_ERR("%s not ready", devs[i]->name);
			return -ENODEV;
		}
	}
	return 0;
}

int main(void)
{
	const struct device *const devs[] = {
		encoder_left, encoder_right, motor_left, motor_right,
	};
	const struct device *const hw_wdt = DEVICE_DT_GET_OR_NULL(DT_ALIAS(watchdog0));
	int err;

	LOG_INF("ABS ECU (0x%03x) on %s", CAN_ID_ABS, CONFIG_BOARD_TARGET);

	err = check_ready(devs, ARRAY_SIZE(devs));
	if (err != 0) {
		return 0; /* drivers keep the bridges released */
	}

	err = task_wdt_init(hw_wdt);
	if (err != 0) {
		LOG_ERR("task_wdt_init failed: %d", err);
	}

	err = ecu_can_init(CAN_MODE_NORMAL);
	if (err == 0) {
		err = ecu_can_subscribe(CAN_ID_EPS, CAN_DLC_EPS, on_eps, NULL);
	}
	if (err == 0) {
		err = ecu_can_subscribe(CAN_ID_AIRBAG, CAN_DLC_AIRBAG, on_airbag, NULL);
	}
	if (err == 0) {
		err = ecu_can_start();
	}
	if (err != 0) {
		LOG_ERR("CAN start-up failed: %d (motors stay off: no EPS frames)", err);
	}

	k_thread_create(&control_data, control_stack, K_THREAD_STACK_SIZEOF(control_stack),
			control_thread, NULL, NULL, NULL, CONFIG_ABS_CTRL_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&control_data, "abs_ctrl");

	return 0;
}
