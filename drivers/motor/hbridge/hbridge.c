/*
 * H-bridge DC motor driver (compatible "sang,hbridge-motor").
 *
 * The input that must go low is always written first, so the two bridge
 * inputs are never both driven while changing direction. Calls are
 * serialised per motor: a fail-safe "coast" from one thread cannot
 * interleave with a direction change from another.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sang_hbridge_motor

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <ecu/drivers/hbridge.h>
#include "drive_math.h"

LOG_MODULE_REGISTER(hbridge, CONFIG_HBRIDGE_LOG_LEVEL);

struct hbridge_config {
	struct pwm_dt_spec fwd;
	struct pwm_dt_spec rev;
};

struct hbridge_data {
	struct k_mutex lock;
};

static int set_duty(const struct pwm_dt_spec *spec, uint16_t duty)
{
	return pwm_set_pulse_dt(spec, pwm_pulse_from_duty(spec->period, duty, HBRIDGE_DUTY_MAX));
}

static int hbridge_set(const struct device *dev, enum hbridge_dir dir, uint16_t duty)
{
	const struct hbridge_config *cfg = dev->config;
	int err;

	switch (dir) {
	case HBRIDGE_COAST:
		err = set_duty(&cfg->fwd, 0U);
		if (err == 0) {
			err = set_duty(&cfg->rev, 0U);
		}
		break;
	case HBRIDGE_FORWARD:
		err = set_duty(&cfg->rev, 0U);
		if (err == 0) {
			err = set_duty(&cfg->fwd, duty);
		}
		break;
	case HBRIDGE_REVERSE:
		err = set_duty(&cfg->fwd, 0U);
		if (err == 0) {
			err = set_duty(&cfg->rev, duty);
		}
		break;
	case HBRIDGE_BRAKE:
		err = set_duty(&cfg->fwd, HBRIDGE_DUTY_MAX);
		if (err == 0) {
			err = set_duty(&cfg->rev, HBRIDGE_DUTY_MAX);
		}
		break;
	default:
		return -EINVAL;
	}

	if (err != 0) {
		LOG_ERR("%s: PWM error %d, coasting", dev->name, err);
		(void)set_duty(&cfg->fwd, 0U);
		(void)set_duty(&cfg->rev, 0U);
	}
	return err;
}

static int hbridge_drive_impl(const struct device *dev, enum hbridge_dir dir, uint16_t duty)
{
	struct hbridge_data *data = dev->data;
	int err;

	(void)k_mutex_lock(&data->lock, K_FOREVER);
	err = hbridge_set(dev, dir, duty);
	k_mutex_unlock(&data->lock);

	return err;
}

static const struct hbridge_driver_api hbridge_api = {
	.drive = hbridge_drive_impl,
};

static int hbridge_init(const struct device *dev)
{
	const struct hbridge_config *cfg = dev->config;
	struct hbridge_data *data = dev->data;

	k_mutex_init(&data->lock);

	if (!pwm_is_ready_dt(&cfg->fwd) || !pwm_is_ready_dt(&cfg->rev)) {
		LOG_ERR("%s: PWM not ready", dev->name);
		return -ENODEV;
	}

	/* Start released: a reset must never leave the motor driven. */
	return hbridge_set(dev, HBRIDGE_COAST, 0U);
}

#define HBRIDGE_DEFINE(inst)                                                            \
	BUILD_ASSERT(DT_INST_PROP_LEN(inst, pwms) == 2, "pwms needs forward and reverse"); \
	static struct hbridge_data hbridge_data_##inst;                                 \
	static const struct hbridge_config hbridge_config_##inst = {                    \
		.fwd = PWM_DT_SPEC_INST_GET_BY_NAME(inst, forward),                     \
		.rev = PWM_DT_SPEC_INST_GET_BY_NAME(inst, reverse),                     \
	};                                                                              \
	DEVICE_DT_INST_DEFINE(inst, hbridge_init, NULL, &hbridge_data_##inst,          \
			      &hbridge_config_##inst,                                   \
			      POST_KERNEL, CONFIG_HBRIDGE_INIT_PRIORITY, &hbridge_api);

DT_INST_FOREACH_STATUS_OKAY(HBRIDGE_DEFINE)
