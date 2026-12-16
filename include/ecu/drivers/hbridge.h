/*
 * H-bridge DC motor driver API (compatible "sang,hbridge-motor").
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ECU_DRIVERS_HBRIDGE_H_
#define ECU_DRIVERS_HBRIDGE_H_

#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Full-scale duty: 65535 = 100 %. */
#define HBRIDGE_DUTY_MAX UINT16_MAX

enum hbridge_dir {
	HBRIDGE_COAST = 0, /**< both inputs low, motor free-wheels */
	HBRIDGE_FORWARD,
	HBRIDGE_REVERSE,
	HBRIDGE_BRAKE,     /**< both inputs high, motor shorted */
};

struct hbridge_driver_api {
	int (*drive)(const struct device *dev, enum hbridge_dir dir, uint16_t duty);
};

/**
 * Drive the motor.
 * @param dir  direction; HBRIDGE_COAST / HBRIDGE_BRAKE ignore @p duty
 * @param duty 0..HBRIDGE_DUTY_MAX
 * @retval 0 on success, -EINVAL for an unknown direction, or a PWM error
 *         (the bridge is left coasting on error).
 */
static inline int hbridge_drive(const struct device *dev, enum hbridge_dir dir, uint16_t duty)
{
	const struct hbridge_driver_api *api = dev->api;

	return api->drive(dev, dir, duty);
}

/** Release the motor (both inputs low). */
static inline int hbridge_coast(const struct device *dev)
{
	return hbridge_drive(dev, HBRIDGE_COAST, 0U);
}

#ifdef __cplusplus
}
#endif

#endif /* ECU_DRIVERS_HBRIDGE_H_ */
