/*
 * Minimal MPU6050 accelerometer access over I2C with run-time recovery.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef AIRBAG_MPU6050_H_
#define AIRBAG_MPU6050_H_

#include <stdint.h>

/** Wake the sensor, 1 kHz sample rate, +/-8 g (4096 LSB/g). 0 on success. */
int mpu6050_init(void);

/** Raw X/Y/Z acceleration. Leaves @p xyz untouched on error. */
int mpu6050_read_accel(int16_t xyz[3]);

/**
 * Free a stuck bus and reset the I2C controller:
 * 9 SCL pulses + STOP (i2c_recover_bus), then an RCC reset of I2C2 and a
 * new controller configuration (clears the STM32F1 stuck BUSY flag).
 */
int mpu6050_bus_recover(void);

#endif /* AIRBAG_MPU6050_H_ */
