/**
 * @file    fixed_rate.h
 * @brief   Next deadline of a fixed-rate loop, without catch-up bursts.
 *
 * A loop that sleeps until `next += period` keeps its rate without drift.
 * But if one step overruns (e.g. a few I2C timeouts in a row), `next`
 * falls behind real time and the loop then runs back to back until it has
 * caught up, which bursts the periodic CAN frames. When the deadline is
 * already past, drop the missed steps and restart the schedule from now.
 *
 * Pure C, host-tested (tests/test_common.c).
 */
#ifndef FIXED_RATE_H
#define FIXED_RATE_H

#include <stdbool.h>
#include <stdint.h>

/**
 * Advance @p *next by @p period_ms. If the new deadline is not after
 * @p now_ms, set it to @p now_ms (run the next step at once, then keep the
 * period from there) and return true (an overrun).
 */
static inline bool fixed_rate_next(int64_t *next, uint32_t period_ms, int64_t now_ms)
{
    *next += period_ms;
    if (*next <= now_ms) {
        *next = now_ms;
        return true;
    }
    return false;
}

#endif /* FIXED_RATE_H */
