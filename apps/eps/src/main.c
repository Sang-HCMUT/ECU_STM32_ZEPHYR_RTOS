/*
 * EPS ECU (CAN ID 0x100) on Zephyr RTOS.
 *
 * Behaviour:
 *   - steering + brake potentiometers on ADC1: one sequence, both channels,
 *     CONFIG_EPS_ADC_OVERSAMPLING rounds moved by DMA1 channel 1, averaged
 *   - steering servo on TIM3_CH1, EMA + deadband + slew limit, 20 ms update
 *   - 0x100 frame: scripted throttle profile, brake %, steering byte;
 *     50 ms active / 500 ms idle
 *   - idle after 3 s without driver input: servo output off
 *   - Airbag crash 0x010: servo off at once, throttle 0 % / brake 100 %;
 *     recovery restarts the throttle profile
 *
 * Mode decisions: common/eps_mode.c, servo filter: common/eps_logic.c, both
 * unit-tested on the host. This file only does I/O and scheduling.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/task_wdt/task_wdt.h>

#include <ecu/ecu_can.h>

#include "can_matrix.h"
#include "fixed_rate.h"
#include "eps_logic.h"
#include "eps_mode.h"

LOG_MODULE_REGISTER(eps, CONFIG_EPS_LOG_LEVEL);

#define EPS_STEP_MS        10U
/* Other tunables: apps/eps/Kconfig */

#define USER_NODE DT_PATH(zephyr_user)

static const struct adc_dt_spec adc_steering = ADC_DT_SPEC_GET_BY_NAME(USER_NODE, steering);
static const struct adc_dt_spec adc_brake = ADC_DT_SPEC_GET_BY_NAME(USER_NODE, brake);
static const struct pwm_dt_spec servo = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, servo);

/* Operating mode and servo output. Shared by the control thread and the
 * ecu_can RX thread (Airbag handler).
 */
static K_MUTEX_DEFINE(state_lock);
static eps_mode_t mode;
static eps_servo_t servo_filter;
static bool servo_running;

/* ---- Servo output (call with state_lock held) ---------------------------- */

static void servo_output(bool on)
{
	/* A 0 ns pulse keeps the pin low: the servo gets no pulses and stops
	 * holding (output off, not a centred servo).
	 */
	uint32_t pulse = on ? PWM_USEC(servo_filter.last_duty_us) : 0U;

	if (pwm_set_pulse_dt(&servo, pulse) == 0) {
		servo_running = on;
	}
}

/* ---- Airbag 0x010 (ecu_can RX thread) ------------------------------------ */

static void on_airbag(uint32_t id, const uint8_t *data, uint8_t dlc, void *user_data)
{
	bool crash;
	bool changed;

	ARG_UNUSED(id);
	ARG_UNUSED(dlc);
	ARG_UNUSED(user_data);

	if (data[0] != AIRBAG_STATE_CRASH && data[0] != AIRBAG_STATE_SAFE) {
		return;
	}
	crash = (data[0] == AIRBAG_STATE_CRASH);

	k_mutex_lock(&state_lock, K_FOREVER);
	changed = eps_mode_set_emergency(&mode, crash, k_uptime_get_32());
	if (changed && crash) {
		servo_output(false); /* act now; the control thread restarts it later */
	}
	k_mutex_unlock(&state_lock);

	if (changed) {
		if (crash) {
			LOG_WRN("[EMERGENCY] Airbag crash: disabling servo PWM");
		} else {
			LOG_INF("[RECOVERY] Airbag safe: resuming servo control");
		}
	}
}

/* ---- Control thread ------------------------------------------------------ */

static const struct adc_sequence_options adc_opts = {
	/* back-to-back rounds, the DMA moves each one into the next slots */
	.interval_us = 0U,
	.extra_samplings = CONFIG_EPS_ADC_OVERSAMPLING - 1,
};

static int adc_init(struct adc_sequence *seq, uint16_t *buf, size_t buf_size)
{
	int err;

	if (!adc_is_ready_dt(&adc_steering) || !adc_is_ready_dt(&adc_brake)) {
		return -ENODEV;
	}

	err = adc_channel_setup_dt(&adc_steering);
	if (err == 0) {
		err = adc_channel_setup_dt(&adc_brake);
	}
	if (err != 0) {
		return err;
	}

	/* One sequence for both channels. Samples are stored in increasing
	 * channel order: [0] = IN0 steering, [1] = IN2 brake.
	 */
	BUILD_ASSERT(DT_IO_CHANNELS_INPUT_BY_NAME(USER_NODE, steering) <
		     DT_IO_CHANNELS_INPUT_BY_NAME(USER_NODE, brake),
		     "buffer order assumes steering on the lower ADC channel");
	seq->buffer = buf;
	seq->buffer_size = buf_size;
	err = adc_sequence_init_dt(&adc_steering, seq);
	seq->channels |= BIT(adc_brake.channel_id);
	seq->options = &adc_opts;

	return err;
}

static void control_thread(void *p1, void *p2, void *p3)
{
	/* DMA target: [steer, brake] x CONFIG_EPS_ADC_OVERSAMPLING */
	static uint16_t adc_raw[2 * CONFIG_EPS_ADC_OVERSAMPLING];
	uint16_t adc_buf[2] = { (EPS_ADC_MAX + 1) / 2, 0U }; /* averaged */
	struct adc_sequence seq = { 0 };
	uint32_t last_tx = 0U;
	uint32_t last_log = 0U;
	uint32_t last_servo = 0U;
	uint32_t overruns = 0U;
	int64_t next = k_uptime_get();
	int wdt_channel;
	int err;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	err = adc_init(&seq, adc_raw, sizeof(adc_raw));
	if (err != 0) {
		LOG_ERR("ADC init failed: %d", err);
	}

	wdt_channel = task_wdt_add(CONFIG_EPS_WDT_TIMEOUT_MS, NULL, NULL);
	if (wdt_channel < 0) {
		LOG_ERR("task_wdt_add failed: %d", wdt_channel);
	}

	while (true) {
		uint32_t now = k_uptime_get_32();
		eps_mode_event_t evt;
		uint8_t tx[CAN_DLC_EPS];
		bool send;

		if (err == 0) {
			if (adc_read_dt(&adc_steering, &seq) == 0) {
				eps_adc_average(adc_raw, CONFIG_EPS_ADC_OVERSAMPLING, adc_buf);
			} else {
				LOG_WRN("ADC read failed, keeping last samples");
			}
		}

		k_mutex_lock(&state_lock, K_FOREVER);

		evt = eps_mode_update(&mode, adc_buf, now);

		/* Servo: follow the mode, then 20 ms position updates */
		if (eps_mode_servo_enabled(&mode) != servo_running) {
			servo_output(eps_mode_servo_enabled(&mode));
		}
		if (servo_running && now - last_servo >= EPS_SERVO_PERIOD_MS) {
			uint32_t duty_us;

			last_servo = now;
			if (eps_servo_update(&servo_filter, adc_buf[EPS_ADC_CH_STEERING], &duty_us)) {
				(void)pwm_set_pulse_dt(&servo, PWM_USEC(duty_us));
			}
		}

		/* 0x100 frame: 50 ms active, 500 ms idle */
		send = (now - last_tx >= eps_mode_tx_period_ms(&mode));
		if (send) {
			last_tx = now;
			eps_mode_frame(&mode, adc_buf, now, tx);
		}
		bool idle = mode.idle;

		k_mutex_unlock(&state_lock);

		if (evt == EPS_MODE_ENTER_IDLE) {
			LOG_INF("ENTER SLEEP MODE - Servo PWM Stopped");
		} else if (evt == EPS_MODE_WAKE_UP) {
			LOG_INF("WAKE UP - Exit Idle Mode");
		}

		if (send) {
			(void)ecu_can_send(CAN_ID_EPS, tx, CAN_DLC_EPS);

			if (!idle && now - last_log >= CONFIG_EPS_LOG_PERIOD_MS) {
				last_log = now;
				LOG_INF("[EPS] Steer=%u Throttle=%u%% Brake=%u%% CAN_Steer=%u OVR=%u",
					adc_buf[EPS_ADC_CH_STEERING], tx[0], tx[1], tx[2],
					overruns);
			}
		}

		if (wdt_channel >= 0) {
			(void)task_wdt_feed(wdt_channel);
		}

		overruns += fixed_rate_next(&next, EPS_STEP_MS, k_uptime_get()) ? 1U : 0U;
		k_sleep(K_TIMEOUT_ABS_MS(next));
	}
}

K_THREAD_STACK_DEFINE(control_stack, CONFIG_EPS_CTRL_STACK_SIZE);
static struct k_thread control_data;

/* ---- Start-up ------------------------------------------------------------ */

int main(void)
{
	const struct device *const hw_wdt = DEVICE_DT_GET_OR_NULL(DT_ALIAS(watchdog0));
	int err;

	LOG_INF("EPS ECU (0x%03x) on %s", CAN_ID_EPS, CONFIG_BOARD_TARGET);

	if (!pwm_is_ready_dt(&servo)) {
		LOG_ERR("servo PWM not ready");
		return 0;
	}

	eps_mode_init(&mode, k_uptime_get_32());
	eps_servo_init(&servo_filter);
	k_mutex_lock(&state_lock, K_FOREVER);
	servo_output(true); /* centre position */
	k_mutex_unlock(&state_lock);

	err = task_wdt_init(hw_wdt);
	if (err != 0) {
		LOG_ERR("task_wdt_init failed: %d", err);
	}

	err = ecu_can_init(CAN_MODE_NORMAL);
	if (err == 0) {
		err = ecu_can_subscribe(CAN_ID_AIRBAG, CAN_DLC_AIRBAG, on_airbag, NULL);
	}
	if (err == 0) {
		err = ecu_can_start();
	}
	if (err != 0) {
		LOG_ERR("CAN start-up failed: %d", err);
	}

	k_thread_create(&control_data, control_stack, K_THREAD_STACK_SIZEOF(control_stack),
			control_thread, NULL, NULL, NULL, CONFIG_EPS_CTRL_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&control_data, "eps_ctrl");

	return 0;
}
