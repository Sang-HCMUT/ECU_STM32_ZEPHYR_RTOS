/*
 * Driver tests for the project's out-of-tree drivers, on software devices:
 *   - sang,wheel-encoder fed by gpio_emul_input_set() edges
 *   - sang,hbridge-motor recorded by the FFF fake PWM (zephyr,fake-pwm)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/pwm/pwm_fake.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/fff.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <ecu/drivers/hbridge.h>

DEFINE_FFF_GLOBALS;

static const struct device *const gpio = DEVICE_DT_GET(DT_NODELABEL(gpio_emul));
static const struct device *const encoder = DEVICE_DT_GET(DT_NODELABEL(encoder));
static const struct device *const motor = DEVICE_DT_GET(DT_NODELABEL(motor));

#define ENC_PIN       0
#define PERIOD_CYC    3600U /* 50 us at 72 MHz */
#define CH_FWD        0U
#define CH_REV        1U

/* Edges are placed on an absolute cycle-counter schedule (edge_at()), so the
 * work done between two edges (extra chatter edges, fetches) does not stretch
 * the period. k_msleep() would not do: it rounds to the kernel tick (10 ms on
 * qemu_cortex_m3), so k_msleep(10) can last 20 ms.
 */
#define EDGE_GAP_US   10000 /* 300 RPM at 20 PPR */

/* ---- wheel encoder ------------------------------------------------------- */

static void edge(void)
{
	zassert_ok(gpio_emul_input_set(gpio, ENC_PIN, 1));
	zassert_ok(gpio_emul_input_set(gpio, ENC_PIN, 0));
}

/* Busy-wait until the cycle counter reaches t (wrap-safe), then make an edge */
static void edge_at(uint32_t t)
{
	while ((int32_t)(k_cycle_get_32() - t) < 0) {
	}
	edge();
}

static uint32_t gap_cyc(uint32_t us)
{
	return k_us_to_cyc_ceil32(us);
}

static uint32_t rpm(void)
{
	struct sensor_value v;

	zassert_ok(sensor_sample_fetch(encoder));
	zassert_ok(sensor_channel_get(encoder, SENSOR_CHAN_RPM, &v));
	return (uint32_t)v.val1;
}

static void encoder_reset(void)
{
	/* idle longer than stall-timeout-ms: the driver forgets the last edge */
	k_msleep(1100);
	(void)rpm();
	zassert_equal(rpm(), 0U);
}

ZTEST(ecu_drivers, test_encoder_ready_and_channels)
{
	struct sensor_value v;

	zassert_true(device_is_ready(encoder));
	zassert_equal(sensor_sample_fetch_chan(encoder, SENSOR_CHAN_ACCEL_X), -ENOTSUP);
	zassert_equal(sensor_channel_get(encoder, SENSOR_CHAN_ACCEL_X, &v), -ENOTSUP);
}

ZTEST(ecu_drivers, test_encoder_speed_from_edges)
{
	encoder_reset();

	/* One edge every 10 ms at 20 PPR = 300 RPM. The first fetch after a
	 * stop only takes the reference edge.
	 */
	uint32_t t = k_cycle_get_32();

	edge_at(t);
	(void)rpm();
	for (int i = 0; i < 10; i++) {
		t += gap_cyc(EDGE_GAP_US);
		edge_at(t);
	}
	uint32_t r = rpm();

	zassert_within(r, 300U, 3U, "rpm %u", r);
}

ZTEST(ecu_drivers, test_encoder_glitches_rejected)
{
	encoder_reset();

	uint32_t t = k_cycle_get_32();

	edge_at(t);
	(void)rpm();
	for (int i = 0; i < 5; i++) {
		t += gap_cyc(EDGE_GAP_US);
		edge_at(t);
		edge(); /* chatter right after the real edge: dropped (< 1 ms) */
		edge();
	}
	uint32_t r = rpm();

	/* counting all 15 edges would read about 900 RPM */
	zassert_within(r, 300U, 3U, "rpm %u", r);
}

ZTEST(ecu_drivers, test_encoder_stop_decays_then_zero)
{
	encoder_reset();

	uint32_t t = k_cycle_get_32();

	edge_at(t);
	(void)rpm();
	for (int i = 0; i < 5; i++) {
		t += gap_cyc(EDGE_GAP_US);
		edge_at(t);
	}
	uint32_t r = rpm();

	zassert_within(r, 300U, 3U, "rpm %u", r);

	/* wheel locks: below the 100 RPM ABS threshold once a 30 ms pulse is missing */
	while ((int32_t)(k_cycle_get_32() - (t + gap_cyc(31000))) < 0) {
	}
	r = rpm();
	zassert_true(r < 100U, "rpm %u", r);

	k_msleep(1100);
	zassert_equal(rpm(), 0U);
}

/* ---- H-bridge ------------------------------------------------------------ */

static void pwm_reset(void)
{
	RESET_FAKE(fake_pwm_set_cycles);
}

static void expect_call(unsigned int idx, uint32_t channel, uint32_t pulse)
{
	zassert_equal(fake_pwm_set_cycles_fake.arg1_history[idx], channel,
		      "call %u: channel %u", idx, fake_pwm_set_cycles_fake.arg1_history[idx]);
	zassert_equal(fake_pwm_set_cycles_fake.arg2_history[idx], PERIOD_CYC);
	zassert_equal(fake_pwm_set_cycles_fake.arg3_history[idx], pulse,
		      "call %u: pulse %u", idx, fake_pwm_set_cycles_fake.arg3_history[idx]);
}

ZTEST(ecu_drivers, test_hbridge_forward_reverse_low_side_first)
{
	zassert_true(device_is_ready(motor));
	pwm_reset();

	/* 50 % forward: reverse input released before forward is driven */
	zassert_ok(hbridge_drive(motor, HBRIDGE_FORWARD, 32768U));
	zassert_equal(fake_pwm_set_cycles_fake.call_count, 2);
	expect_call(0, CH_REV, 0U);
	expect_call(1, CH_FWD, 1800U);

	/* direction change: forward released first */
	zassert_ok(hbridge_drive(motor, HBRIDGE_REVERSE, HBRIDGE_DUTY_MAX));
	expect_call(2, CH_FWD, 0U);
	expect_call(3, CH_REV, PERIOD_CYC);
}

ZTEST(ecu_drivers, test_hbridge_coast_and_brake)
{
	pwm_reset();

	zassert_ok(hbridge_coast(motor));
	expect_call(0, CH_FWD, 0U);
	expect_call(1, CH_REV, 0U);

	zassert_ok(hbridge_drive(motor, HBRIDGE_BRAKE, 0U));
	expect_call(2, CH_FWD, PERIOD_CYC);
	expect_call(3, CH_REV, PERIOD_CYC);

	zassert_equal(hbridge_drive(motor, (enum hbridge_dir)7, 0U), -EINVAL);
	zassert_equal(fake_pwm_set_cycles_fake.call_count, 4);
}

static int fail_on_forward(const struct device *dev, uint32_t channel, uint32_t period,
			   uint32_t pulse, pwm_flags_t flags)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(period);
	ARG_UNUSED(pulse);
	ARG_UNUSED(flags);

	return (channel == CH_FWD && pulse != 0U) ? -EIO : 0;
}

ZTEST(ecu_drivers, test_hbridge_pwm_error_coasts)
{
	pwm_reset();
	fake_pwm_set_cycles_fake.custom_fake = fail_on_forward;

	zassert_equal(hbridge_drive(motor, HBRIDGE_FORWARD, 1000U), -EIO);

	/* rev 0, fwd (fails), then both released */
	zassert_equal(fake_pwm_set_cycles_fake.call_count, 4);
	expect_call(2, CH_FWD, 0U);
	expect_call(3, CH_REV, 0U);
}

static void *setup(void)
{
	zassert_true(device_is_ready(gpio));
	return NULL;
}

static void before(void *f)
{
	ARG_UNUSED(f);
	pwm_reset();
}

ZTEST_SUITE(ecu_drivers, NULL, setup, before, NULL, NULL);
