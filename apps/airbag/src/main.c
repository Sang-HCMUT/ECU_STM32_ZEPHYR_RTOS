/*
 * Airbag ECU (CAN ID 0x010) on Zephyr RTOS.
 *
 * Behaviour:
 *   - MPU6050 (+/-8 g, 44 Hz on-chip low-pass) read every 5 ms over I2C2
 *     (CONFIG_AIRBAG_SAMPLE_PERIOD_MS)
 *   - crash when |a|^2 > (5 g)^2 in raw integer units (common/airbag_logic.c),
 *     latched until reset; buzzer for 5 s
 *   - 0x010: SAFE at boot and every 500 ms, CRASH every 100 ms (the first
 *     one is sent at once)
 *   - MPU6050 self-recovery: bus recovery + re-init when the sensor never
 *     initialised or after 10 failed reads, at most every 500 ms
 *   - CAN sniffer for 0x100 / 0x102 and a 200 ms telemetry line on USART1
 *     that tools/can_logger.py parses
 *
 * Decisions: common/airbag_state.c (host-tested). This file does I/O only.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/task_wdt/task_wdt.h>

#include <ecu/ecu_can.h>

#include "airbag_logic.h"
#include "airbag_state.h"
#include "can_matrix.h"
#include "fixed_rate.h"
#include "mpu6050.h"

LOG_MODULE_REGISTER(airbag, CONFIG_AIRBAG_LOG_LEVEL);

#define MPU_POWER_UP_MS     100
#define MPU_INIT_RETRIES    5
#define MPU_RETRY_DELAY_MS  20
/* Other tunables: apps/airbag/Kconfig */

static const struct pwm_dt_spec buzzer = PWM_DT_SPEC_GET_BY_NAME(DT_PATH(zephyr_user), buzzer);

/* Peer data, written by the ecu_can RX thread */
static atomic_t ext_throttle;
static atomic_t ext_brake;
static atomic_t ext_steering;
static atomic_t ext_rpm;
static atomic_t ext_abs_active;

static void on_eps(uint32_t id, const uint8_t *data, uint8_t dlc, void *user_data)
{
	ARG_UNUSED(id);
	ARG_UNUSED(dlc);
	ARG_UNUSED(user_data);

	atomic_set(&ext_throttle, data[0]);
	atomic_set(&ext_brake, data[1]);
	atomic_set(&ext_steering, data[2]);
}

static void on_abs(uint32_t id, const uint8_t *data, uint8_t dlc, void *user_data)
{
	ARG_UNUSED(id);
	ARG_UNUSED(dlc);
	ARG_UNUSED(user_data);

	atomic_set(&ext_rpm, can_abs_decode_rpm(data));
	atomic_set(&ext_abs_active, data[2]);
}

static void buzzer_set(bool on)
{
	(void)pwm_set_pulse_dt(&buzzer, on ? buzzer.period : 0U);
}

/* One axis as sign / whole / hundredths: "-0.50" with integers only and
 * without snprintf (picolibc's would add ~2 KB of flash).
 */
struct centi_g {
	const char *sign;
	unsigned int whole;
	unsigned int frac;
};

static struct centi_g to_centi_g(int16_t raw)
{
	int32_t c = airbag_raw_to_centi_g(raw);
	uint32_t m = (uint32_t)(c < 0 ? -c : c);

	return (struct centi_g){ c < 0 ? "-" : "", m / 100U, m % 100U };
}

static void log_telemetry(const int16_t a[3], bool crashed, const mpu_health_t *h,
			  uint32_t overruns)
{
	const struct centi_g x = to_centi_g(a[0]);
	const struct centi_g y = to_centi_g(a[1]);
	const struct centi_g z = to_centi_g(a[2]);
	struct ecu_can_stats st;

	ecu_can_get_stats(&st);

	/* Field layout parsed by tools/can_logger.py (TELEMETRY_RE). ST is the
	 * Zephyr enum can_state (0 = error-active); EPS / ABS flag stale data.
	 */
	LOG_INF("[Airbag] A=(%s%u.%02u,%s%u.%02u,%s%u.%02u)g | Ga=%u%% Phanh=%u%% Lai=%u "
		"RPM=%u ABS=%u Crash=%u | TEC=%u REC=%u ST=%u | MPU=%u I2CERR=%u "
		"| EPS=%s ABS_NODE=%s OVR=%u",
		x.sign, x.whole, x.frac, y.sign, y.whole, y.frac, z.sign, z.whole, z.frac,
		(unsigned int)atomic_get(&ext_throttle), (unsigned int)atomic_get(&ext_brake),
		(unsigned int)atomic_get(&ext_steering),
		(unsigned int)atomic_get(&ext_rpm), (unsigned int)atomic_get(&ext_abs_active),
		crashed ? 1U : 0U, st.tec, st.rec,
		(unsigned int)st.state, h->ready ? 1U : 0U, h->err_count,
		ecu_can_rx_timed_out(CAN_ID_EPS, CONFIG_AIRBAG_PEER_TIMEOUT_MS) ? "LOST" : "OK",
		ecu_can_rx_timed_out(CAN_ID_ABS, CONFIG_AIRBAG_PEER_TIMEOUT_MS) ? "LOST" : "OK",
		overruns);
}

static bool mpu_boot_init(void)
{
	k_msleep(MPU_POWER_UP_MS); /* MPU6050 needs ~100 ms after power-up */

	for (int attempt = 0; attempt < MPU_INIT_RETRIES; attempt++) {
		if (attempt > 0) {
			(void)mpu6050_bus_recover();
			k_msleep(MPU_RETRY_DELAY_MS);
		}
		if (mpu6050_init() == 0) {
			return true;
		}
	}
	return false;
}

static void control_thread(void *p1, void *p2, void *p3)
{
	airbag_state_t state;
	mpu_health_t health;
	int16_t accel[3] = { 0, 0, 0 };
	uint32_t last_log;
	uint32_t overruns = 0U;
	int64_t next;
	int wdt_channel;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	mpu_health_init(&health, mpu_boot_init(), k_uptime_get_32());
	LOG_INF("[BOOT] MPU6050 %s", health.ready ? "ready" : "NOT ready, retrying every 500 ms");

	airbag_state_init(&state, k_uptime_get_32());
	last_log = k_uptime_get_32();

	wdt_channel = task_wdt_add(CONFIG_AIRBAG_WDT_TIMEOUT_MS, NULL, NULL);
	if (wdt_channel < 0) {
		LOG_ERR("task_wdt_add failed: %d", wdt_channel);
	}

	next = k_uptime_get();
	while (true) {
		uint32_t now = k_uptime_get_32();

		/* A failed read keeps the last good sample, as before */
		mpu_health_read_result(&health, mpu6050_read_accel(accel) == 0);

		if (mpu_health_recovery_due(&health, now)) {
			(void)mpu6050_bus_recover();
			mpu_health_recovered(&health, mpu6050_init() == 0);
			LOG_WRN("[I2C] MPU6050 recovery #%u: %s", health.recover_count,
				health.ready ? "OK" : "FAILED");
		}

		airbag_step_t out = airbag_state_step(
			&state, airbag_is_crash(accel[0], accel[1], accel[2]), now);

		buzzer_set(out.buzzer_on);
		if (out.crash_detected) {
			LOG_WRN("[BUZZER] CRASH DETECTED! Locking system.");
		}
		if (out.send) {
			(void)ecu_can_send(CAN_ID_AIRBAG, &out.payload, CAN_DLC_AIRBAG);
		}

		if (now - last_log >= CONFIG_AIRBAG_LOG_PERIOD_MS) {
			last_log = now;
			log_telemetry(accel, state.crashed, &health, overruns);
		}

		if (wdt_channel >= 0) {
			(void)task_wdt_feed(wdt_channel);
		}

		/* I2C timeouts can overrun a 5 ms step: drop the missed steps */
		overruns += fixed_rate_next(&next, CONFIG_AIRBAG_SAMPLE_PERIOD_MS, k_uptime_get())
				    ? 1U : 0U;
		k_sleep(K_TIMEOUT_ABS_MS(next));
	}
}

K_THREAD_STACK_DEFINE(control_stack, CONFIG_AIRBAG_CTRL_STACK_SIZE);
static struct k_thread control_data;

int main(void)
{
	const struct device *const hw_wdt = DEVICE_DT_GET_OR_NULL(DT_ALIAS(watchdog0));
	int err;

	LOG_INF("Airbag ECU (0x%03x) on %s", CAN_ID_AIRBAG, CONFIG_BOARD_TARGET);

	if (pwm_is_ready_dt(&buzzer)) {
		buzzer_set(false);
	} else {
		LOG_ERR("buzzer PWM not ready");
	}

	/* CAN first: the boot SAFE frame unlocks EPS / ABS even if the
	 * MPU6050 is slow or missing.
	 */
	err = ecu_can_init(CAN_MODE_NORMAL);
	if (err == 0) {
		err = ecu_can_subscribe(CAN_ID_EPS, CAN_DLC_EPS, on_eps, NULL);
	}
	if (err == 0) {
		err = ecu_can_subscribe(CAN_ID_ABS, CAN_DLC_ABS, on_abs, NULL);
	}
	if (err == 0) {
		err = ecu_can_start();
	}
	if (err != 0) {
		LOG_ERR("CAN start-up failed: %d", err);
	}

	const uint8_t safe = AIRBAG_STATE_SAFE;
	(void)ecu_can_send(CAN_ID_AIRBAG, &safe, CAN_DLC_AIRBAG);

	/* The control thread adds its channel after the MPU6050 boot retries */
	err = task_wdt_init(hw_wdt);
	if (err != 0) {
		LOG_ERR("task_wdt_init failed: %d", err);
	}

	k_thread_create(&control_data, control_stack, K_THREAD_STACK_SIZEOF(control_stack),
			control_thread, NULL, NULL, NULL, CONFIG_AIRBAG_CTRL_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&control_data, "airbag_ctrl");

	return 0;
}
