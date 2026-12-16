/**
 * @file    wheel_speed.h
 * @brief   Wheel speed from encoder edge timestamps (M/T method).
 *
 * Counting pulses in a fixed window quantises the speed: with 20 pulses
 * per revolution and a 50 ms window one pulse is 60 RPM, right next to the
 * 100 RPM ABS lock threshold. Here every accepted edge carries a timestamp
 * from a free-running cycle counter, and the speed is
 *
 *     edges since the previous reading / time between their last edges
 *
 * which has the resolution of the counter at any speed and any reading
 * period. When no edge arrives, the time since the last edge bounds the
 * speed from above, so a wheel that stops reads as slowing down at once
 * instead of after a full counting window.
 *
 * Edges closer than min_edge_cyc to the previous accepted edge are
 * rejected (opto-interrupter chatter, motor PWM coupling).
 *
 * Pure C, no HAL or RTOS dependency. The caller serialises wheel_speed_edge()
 * (interrupt) and wheel_speed_read() (thread), e.g. with a spinlock.
 */
#ifndef WHEEL_SPEED_H
#define WHEEL_SPEED_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* configuration */
    uint32_t cyc_per_sec;    /* counter frequency */
    uint32_t ppr;            /* pulses per revolution */
    uint32_t min_edge_cyc;   /* glitch filter, 0 = off */
    uint32_t stall_cyc;      /* no edge for longer: 0 RPM (keep below the counter wrap) */

    /* written by wheel_speed_edge() */
    uint32_t edges;          /* accepted edges since the last read */
    uint32_t last_edge_cyc;
    bool     have_edge;      /* last_edge_cyc is valid */
    uint32_t rejected;       /* glitches dropped (diagnostics) */

    /* written by wheel_speed_read() */
    uint32_t ref_cyc;        /* last edge used by the previous reading */
    bool     have_ref;
    uint32_t rpm;
} wheel_speed_t;

void wheel_speed_init(wheel_speed_t *ws, uint32_t cyc_per_sec, uint32_t ppr,
                      uint32_t min_edge_us, uint32_t stall_ms);

/** One encoder edge at @p now_cyc. Returns false if it was rejected as a glitch. */
bool wheel_speed_edge(wheel_speed_t *ws, uint32_t now_cyc);

/** Speed in RPM at @p now_cyc; consumes the edges counted since the last call. */
uint32_t wheel_speed_read(wheel_speed_t *ws, uint32_t now_cyc);

/** RPM for @p edges over @p span_cyc (0 if either is 0); saturates to UINT32_MAX. */
uint32_t wheel_rpm_from_span(uint32_t edges, uint32_t span_cyc, uint32_t cyc_per_sec,
                             uint32_t ppr);

#endif /* WHEEL_SPEED_H */
