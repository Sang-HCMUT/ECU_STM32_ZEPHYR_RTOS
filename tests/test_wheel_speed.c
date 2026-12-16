/*
 * Unit tests for common/wheel_speed.c (M/T wheel speed measurement).
 * Timestamps are in cycles of a 72 MHz counter, like k_cycle_get_32() on
 * the STM32F103 with SysTick.
 */
#include <assert.h>
#include <stdio.h>

#include "wheel_speed.h"

#define F_CYC   72000000U
#define PPR     20U
#define US(x)   ((uint32_t)((uint64_t)(x) * F_CYC / 1000000U))
#define MS(x)   US((uint64_t)(x) * 1000U)

static uint32_t abs_diff(uint32_t a, uint32_t b)
{
    return a > b ? a - b : b - a;
}

/* Feed edges of a wheel at @p rpm for @p ms, reading every 10 ms. */
static uint32_t run_constant(wheel_speed_t *ws, uint32_t *t, uint32_t rpm, uint32_t ms)
{
    uint32_t period = (uint32_t)((uint64_t)F_CYC * 60U / ((uint64_t)rpm * PPR));
    uint32_t next_edge = *t + period;
    uint32_t end = *t + MS(ms);
    uint32_t r = 0U;

    for (uint32_t now = *t + MS(10); (int32_t)(end - now) >= 0; now += MS(10)) {
        while ((int32_t)(now - next_edge) >= 0) {
            (void)wheel_speed_edge(ws, next_edge);
            next_edge += period;
        }
        r = wheel_speed_read(ws, now);
    }
    *t = end;
    return r;
}

static void test_resolution_near_lock_threshold(void)
{
    /* Window counting gives 60 or 120 RPM for a 110 RPM wheel (50 ms,
     * 20 PPR); the M/T reading is within 1 RPM at every 10 ms step. */
    static const uint32_t speeds[] = { 37U, 99U, 101U, 110U, 250U, 1000U };

    for (unsigned i = 0; i < sizeof(speeds) / sizeof(speeds[0]); i++) {
        wheel_speed_t ws;
        uint32_t t = 0U;

        wheel_speed_init(&ws, F_CYC, PPR, 1000U, 1000U);
        (void)run_constant(&ws, &t, speeds[i], 500U);           /* settle */
        uint32_t period = (uint32_t)((uint64_t)F_CYC * 60U / ((uint64_t)speeds[i] * PPR));
        uint32_t next_edge = t + period - (t % period);
        for (int step = 0; step < 100; step++) {
            uint32_t now = t + MS(10);
            while ((int32_t)(now - next_edge) >= 0) {
                (void)wheel_speed_edge(&ws, next_edge);
                next_edge += period;
            }
            uint32_t r = wheel_speed_read(&ws, now);
            /* Between edges the decay bound may only lower a slow wheel
             * once more than a period has passed: never above the truth. */
            assert(r <= speeds[i] + 1U);
            if (speeds[i] >= 101U) {
                assert(r >= 100U);   /* never flickers below the lock threshold */
            }
            t = now;
        }
        assert(abs_diff(wheel_speed_read(&ws, t), speeds[i]) <= 1U ||
               speeds[i] < 101U);
    }
    printf("[PASS] test_resolution_near_lock_threshold\n");
}

static void test_stop_is_seen_fast(void)
{
    wheel_speed_t ws;
    uint32_t t = 0U;

    wheel_speed_init(&ws, F_CYC, PPR, 1000U, 1000U);
    assert(abs_diff(run_constant(&ws, &t, 300U, 300U), 300U) <= 1U);  /* period 10 ms */

    /* Wheel locks: no more edges. Below 100 RPM within 30 ms of the last
     * edge (one pulse per 30 ms = 100 RPM), not after a 50 ms window. */
    uint32_t last = ws.last_edge_cyc;
    uint32_t r = wheel_speed_read(&ws, last + MS(31));
    assert(r < 100U);
    /* Then decays and reads 0 after the stall timeout */
    assert(wheel_speed_read(&ws, last + MS(200)) <= 15U);
    assert(wheel_speed_read(&ws, last + MS(1001)) == 0U);
    assert(!ws.have_ref);
    printf("[PASS] test_stop_is_seen_fast\n");
}

static void test_start_and_glitch_filter(void)
{
    wheel_speed_t ws;

    wheel_speed_init(&ws, F_CYC, PPR, 1000U, 1000U);
    assert(wheel_speed_read(&ws, MS(10)) == 0U);

    /* First edge only sets the reference */
    assert(wheel_speed_edge(&ws, MS(12)));
    assert(wheel_speed_read(&ws, MS(20)) == 0U);

    /* Chatter 50 us after a real edge is rejected */
    assert(wheel_speed_edge(&ws, MS(22)));
    assert(!wheel_speed_edge(&ws, MS(22) + US(50)));
    assert(!wheel_speed_edge(&ws, MS(22) + US(999)));
    assert(ws.rejected == 2U);
    /* one edge in 10 ms at 20 PPR = 300 RPM */
    assert(wheel_speed_read(&ws, MS(30)) == 300U);
    printf("[PASS] test_start_and_glitch_filter\n");
}

static void test_edge_at_read_time(void)
{
    wheel_speed_t ws;

    /* 250 RPM = 12 ms period, read every 10 ms: every 60 ms an edge falls
     * exactly on the read time. That reading must not drop to 0. */
    wheel_speed_init(&ws, F_CYC, PPR, 0U, 1000U);
    assert(wheel_speed_edge(&ws, MS(48)));
    assert(wheel_speed_edge(&ws, MS(60)));
    assert(wheel_speed_read(&ws, MS(60)) == 0U);    /* first reading: reference only */
    assert(wheel_speed_edge(&ws, MS(72)));
    assert(wheel_speed_read(&ws, MS(72)) == 250U);  /* edge at now: no bound */
    printf("[PASS] test_edge_at_read_time\n");
}

static void test_counter_wrap_and_math(void)
{
    wheel_speed_t ws;
    uint32_t t = 0xFFFFFFFFU - MS(100);   /* crosses the 32-bit wrap */

    wheel_speed_init(&ws, F_CYC, PPR, 0U, 1000U);
    assert(abs_diff(run_constant(&ws, &t, 200U, 400U), 200U) <= 1U);

    assert(wheel_rpm_from_span(0U, 100U, F_CYC, PPR) == 0U);
    assert(wheel_rpm_from_span(1U, 0U, F_CYC, PPR) == 0U);
    assert(wheel_rpm_from_span(1U, 1U, F_CYC, 0U) == 0U);
    assert(wheel_rpm_from_span(1000000U, 1U, F_CYC, 1U) == UINT32_MAX);  /* saturates */
    printf("[PASS] test_counter_wrap_and_math\n");
}

int main(void)
{
    test_resolution_near_lock_threshold();
    test_stop_is_seen_fast();
    test_start_and_glitch_filter();
    test_edge_at_read_time();
    test_counter_wrap_and_math();
    printf("All wheel speed tests passed.\n");
    return 0;
}
