/*
 * MPU6050 accelerometer over I2C (node "sang,mpu6050-accel").
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include "mpu6050.h"

LOG_MODULE_REGISTER(mpu6050, CONFIG_AIRBAG_LOG_LEVEL);

#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

#define WHO_AM_I_MPU6050  0x68
#define SMPLRT_DIV_1KHZ   0x00 /* 1 kHz / (1 + 0) with the DLPF on */
#define CLKSEL_PLL_GYRO_X 0x01 /* PLL on the X gyro: more stable than the 8 MHz RC */
#define ACCEL_FS_8G       0x10

static const struct i2c_dt_spec mpu = I2C_DT_SPEC_GET(DT_NODELABEL(mpu6050));
static const struct reset_dt_spec i2c_reset = RESET_DT_SPEC_GET(DT_PATH(zephyr_user));

int mpu6050_init(void)
{
	uint8_t id;
	int err;

	if (!i2c_is_ready_dt(&mpu)) {
		return -ENODEV;
	}

	err = i2c_reg_read_byte_dt(&mpu, REG_WHO_AM_I, &id);
	if (err != 0) {
		return err;
	}
	if (id != WHO_AM_I_MPU6050) {
		/* Clones such as the MPU6500 report 0x70: warn, keep going */
		LOG_WRN("WHO_AM_I mismatch (read 0x%02x, expected 0x%02x)", id, WHO_AM_I_MPU6050);
	}

	/* Wake up (it powers up in sleep mode and then reads 0 g on every
	 * axis) on the gyro PLL clock, as the datasheet recommends.
	 */
	err = i2c_reg_write_byte_dt(&mpu, REG_PWR_MGMT_1, CLKSEL_PLL_GYRO_X);
	/* Digital low-pass filter before the samples we read: without it the
	 * accelerometer has 260 Hz of bandwidth and a few-ms knock on the board
	 * can be caught by a single read and taken for a crash (aliasing).
	 */
	if (err == 0) {
		err = i2c_reg_write_byte_dt(&mpu, REG_CONFIG, CONFIG_AIRBAG_MPU_DLPF_CFG);
	}
	if (err == 0) {
		err = i2c_reg_write_byte_dt(&mpu, REG_SMPLRT_DIV, SMPLRT_DIV_1KHZ);
	}
	if (err == 0) {
		err = i2c_reg_write_byte_dt(&mpu, REG_ACCEL_CONFIG, ACCEL_FS_8G);
	}
	return err;
}

int mpu6050_read_accel(int16_t xyz[3])
{
	uint8_t buf[6];
	int err;

	err = i2c_burst_read_dt(&mpu, REG_ACCEL_XOUT_H, buf, sizeof(buf));
	if (err != 0) {
		return err;
	}

	xyz[0] = (int16_t)sys_get_be16(&buf[0]);
	xyz[1] = (int16_t)sys_get_be16(&buf[2]);
	xyz[2] = (int16_t)sys_get_be16(&buf[4]);
	return 0;
}

int mpu6050_bus_recover(void)
{
	int err;
	int ret;

	err = i2c_recover_bus(mpu.bus);
	if (err != 0) {
		LOG_WRN("i2c_recover_bus: %d", err);
	}

	/* The bit-bang recovery does not clear a BUSY flag stuck in the
	 * controller (STM32F1 errata): reset I2C2 and program it again.
	 */
	ret = reset_line_toggle_dt(&i2c_reset);
	if (ret == 0) {
		ret = i2c_configure(mpu.bus, I2C_MODE_CONTROLLER |
					     I2C_SPEED_SET(I2C_SPEED_FAST));
	}
	if (ret != 0) {
		LOG_ERR("I2C2 reset / reconfigure failed: %d", ret);
		return ret;
	}
	return err;
}
