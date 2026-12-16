/*
 * Wheel speed encoder (compatible "sang,wheel-encoder").
 *
 * The GPIO interrupt timestamps each edge with the cycle counter
 * (k_cycle_get_32(), 72 MHz on the STM32F103). sensor_sample_fetch() turns
 * the edges since the previous fetch and the time between their last edges
 * into RPM (M/T method, common/wheel_speed.c): full resolution at any fetch
 * period, a stopping wheel is seen after one missing pulse period, and
 * edges closer than min-edge-interval-us are dropped as chatter.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sang_wheel_encoder

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>

#include "wheel_speed.h"

LOG_MODULE_REGISTER(wheel_encoder, CONFIG_SENSOR_LOG_LEVEL);

struct wheel_encoder_config {
	struct gpio_dt_spec gpio;
	uint32_t ppr;
	uint32_t min_edge_us;
	uint32_t stall_ms;
};

struct wheel_encoder_data {
	struct gpio_callback cb;
	struct k_spinlock lock; /* edge ISR vs. fetch */
	wheel_speed_t ws;
	uint32_t rpm;
};

static void wheel_encoder_isr(const struct device *port, struct gpio_callback *cb,
			      gpio_port_pins_t pins)
{
	struct wheel_encoder_data *data = CONTAINER_OF(cb, struct wheel_encoder_data, cb);
	uint32_t now = k_cycle_get_32();
	k_spinlock_key_t key;

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	key = k_spin_lock(&data->lock);
	(void)wheel_speed_edge(&data->ws, now);
	k_spin_unlock(&data->lock, key);
}

static int wheel_encoder_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	struct wheel_encoder_data *data = dev->data;
	k_spinlock_key_t key;

	if (chan != SENSOR_CHAN_ALL && chan != SENSOR_CHAN_RPM) {
		return -ENOTSUP;
	}

	key = k_spin_lock(&data->lock);
	data->rpm = wheel_speed_read(&data->ws, k_cycle_get_32());
	k_spin_unlock(&data->lock, key);

	return 0;
}

static int wheel_encoder_channel_get(const struct device *dev, enum sensor_channel chan,
				     struct sensor_value *val)
{
	const struct wheel_encoder_data *data = dev->data;

	if (chan != SENSOR_CHAN_RPM) {
		return -ENOTSUP;
	}

	val->val1 = (int32_t)MIN(data->rpm, (uint32_t)INT32_MAX);
	val->val2 = 0;
	return 0;
}

static DEVICE_API(sensor, wheel_encoder_api) = {
	.sample_fetch = wheel_encoder_sample_fetch,
	.channel_get = wheel_encoder_channel_get,
};

static int wheel_encoder_init(const struct device *dev)
{
	const struct wheel_encoder_config *cfg = dev->config;
	struct wheel_encoder_data *data = dev->data;
	int err;

	if (!gpio_is_ready_dt(&cfg->gpio)) {
		LOG_ERR("%s: GPIO port not ready", dev->name);
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&cfg->gpio, GPIO_INPUT);
	if (err != 0) {
		return err;
	}

	gpio_init_callback(&data->cb, wheel_encoder_isr, BIT(cfg->gpio.pin));
	err = gpio_add_callback_dt(&cfg->gpio, &data->cb);
	if (err != 0) {
		return err;
	}

	wheel_speed_init(&data->ws, sys_clock_hw_cycles_per_sec(), cfg->ppr, cfg->min_edge_us,
			 cfg->stall_ms);

	return gpio_pin_interrupt_configure_dt(&cfg->gpio, GPIO_INT_EDGE_TO_ACTIVE);
}

#define WHEEL_ENCODER_DEFINE(inst)                                                      \
	BUILD_ASSERT(DT_INST_PROP(inst, pulses_per_revolution) > 0,                     \
		     "pulses-per-revolution must be > 0");                              \
	/* the 32-bit cycle counter wraps after ~59 s at 72 MHz */                     \
	BUILD_ASSERT(DT_INST_PROP(inst, stall_timeout_ms) <= 30000,                     \
		     "stall-timeout-ms must stay well below the cycle counter wrap");   \
	static struct wheel_encoder_data wheel_encoder_data_##inst;                     \
	static const struct wheel_encoder_config wheel_encoder_config_##inst = {        \
		.gpio = GPIO_DT_SPEC_INST_GET(inst, gpios),                             \
		.ppr = DT_INST_PROP(inst, pulses_per_revolution),                       \
		.min_edge_us = DT_INST_PROP(inst, min_edge_interval_us),                \
		.stall_ms = DT_INST_PROP(inst, stall_timeout_ms),                       \
	};                                                                              \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, wheel_encoder_init, NULL,                    \
				     &wheel_encoder_data_##inst,                        \
				     &wheel_encoder_config_##inst, POST_KERNEL,         \
				     CONFIG_SENSOR_INIT_PRIORITY, &wheel_encoder_api);

DT_INST_FOREACH_STATUS_OKAY(WHEEL_ENCODER_DEFINE)
