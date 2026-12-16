/**
 * @file    wheel_speed.c
 * @brief   See wheel_speed.h.
 */
#include "wheel_speed.h"

uint32_t wheel_rpm_from_span(uint32_t edges, uint32_t span_cyc, uint32_t cyc_per_sec,
                             uint32_t ppr)
{
    if (edges == 0U || span_cyc == 0U || ppr == 0U) {
        return 0U;
    }
    /* edges * f * 60 < 2^32 * 2^32 * 64 only for absurd inputs; 64-bit is
     * exact for edges < 2^26 at 72 MHz. */
    uint64_t rpm = ((uint64_t)edges * cyc_per_sec * 60U) / ((uint64_t)span_cyc * ppr);

    return rpm > UINT32_MAX ? UINT32_MAX : (uint32_t)rpm;
}

void wheel_speed_init(wheel_speed_t *ws, uint32_t cyc_per_sec, uint32_t ppr,
                      uint32_t min_edge_us, uint32_t stall_ms)
{
    ws->cyc_per_sec = cyc_per_sec;
    ws->ppr = ppr;
    ws->min_edge_cyc = (uint32_t)(((uint64_t)min_edge_us * cyc_per_sec) / 1000000U);
    ws->stall_cyc = (uint32_t)(((uint64_t)stall_ms * cyc_per_sec) / 1000U);
    ws->edges = 0U;
    ws->last_edge_cyc = 0U;
    ws->have_edge = false;
    ws->rejected = 0U;
    ws->ref_cyc = 0U;
    ws->have_ref = false;
    ws->rpm = 0U;
}

bool wheel_speed_edge(wheel_speed_t *ws, uint32_t now_cyc)
{
    if (ws->have_edge && ws->min_edge_cyc != 0U &&
        (now_cyc - ws->last_edge_cyc) < ws->min_edge_cyc) {
        ws->rejected++;
        return false;
    }
    ws->edges++;
    ws->last_edge_cyc = now_cyc;
    ws->have_edge = true;
    return true;
}

uint32_t wheel_speed_read(wheel_speed_t *ws, uint32_t now_cyc)
{
    if (ws->edges > 0U) {
        /* The first edge after a stop only sets the reference: one edge
         * alone carries no period. */
        ws->rpm = ws->have_ref
                ? wheel_rpm_from_span(ws->edges, ws->last_edge_cyc - ws->ref_cyc,
                                      ws->cyc_per_sec, ws->ppr)
                : 0U;
        ws->ref_cyc = ws->last_edge_cyc;
        ws->have_ref = true;
        ws->edges = 0U;
    }

    if (ws->have_ref) {
        uint32_t since = now_cyc - ws->ref_cyc;

        if (since > ws->stall_cyc) {
            /* Stopped: also restart before the 32-bit counter wraps */
            ws->rpm = 0U;
            ws->have_ref = false;
            ws->have_edge = false;
        } else if (since > 0U) {
            /* No edge for `since`: the wheel cannot be faster than one
             * pulse per `since` (an edge right at `now` bounds nothing). */
            uint32_t bound = wheel_rpm_from_span(1U, since, ws->cyc_per_sec, ws->ppr);

            if (bound < ws->rpm) {
                ws->rpm = bound;
            }
        }
    }
    return ws->rpm;
}
