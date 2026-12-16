/*
 * Closed-loop mock of the ABS wheel speed path: a simulated wheel produces
 * encoder edges (20 PPR) and both measurement methods feed the
 * "rpm < ABS_LOCK_RPM" decision of abs_ctrl_step():
 *
 *   window : pulses counted over 50 ms (abs_rpm_from_pulses)
 *   M/T    : edge timestamps read every 10 ms (Zephyr wheel encoder driver)
 *
 * It measures how long after the wheel really drops below the threshold
 * each method reports it, and how often the decision flips for a wheel
 * turning steadily just above the threshold.
 */
#include <assert.h>
#include <stdio.h>

#include "abs_logic.h"
#include "wheel_speed.h"

#define F_CYC     72000000ULL
#define SIM_US    100U      /* simulation step */

typedef struct {
    double rpm;             /* true speed */
    double angle_pulses;    /* fractional pulses travelled */
} wheel_t;

typedef struct {
    /* window method */
    uint32_t window_pulses;
    uint32_t window_rpm;
    /* M/T method */
    wheel_speed_t ws;
    uint32_t mt_rpm;
} meters_t;

/* Runs a speed profile, returns detection delays (ms) after the true speed
 * first drops below the threshold, and decision flips. */
typedef double (*profile_fn)(uint32_t t_us);

static void simulate(profile_fn profile, uint32_t duration_ms, int *window_delay_ms,
                     int *mt_delay_ms, unsigned *window_flips, unsigned *mt_flips)
{
    wheel_t w = { 0.0, 0.0 };
    meters_t m = { 0 };
    int true_below_ms = -1;
    bool win_locked_prev = true, mt_locked_prev = true;
    bool first = true;

    wheel_speed_init(&m.ws, (uint32_t)F_CYC, ABS_ENCODER_PPR, 1000U, 1000U);
    *window_delay_ms = -1;
    *mt_delay_ms = -1;
    *window_flips = 0U;
    *mt_flips = 0U;

    for (uint32_t t = 0U; t <= duration_ms * 1000U; t += SIM_US) {
        uint32_t cyc = (uint32_t)((uint64_t)t * F_CYC / 1000000U);

        w.rpm = profile(t);
        w.angle_pulses += w.rpm * ABS_ENCODER_PPR / 60.0 * SIM_US / 1e6;
        while (w.angle_pulses >= 1.0) {
            w.angle_pulses -= 1.0;
            m.window_pulses++;
            (void)wheel_speed_edge(&m.ws, cyc);
        }

        if (t % 1000U != 0U) {
            continue;
        }
        uint32_t ms = t / 1000U;

        if (ms % ABS_RPM_WINDOW_MS == 0U && ms > 0U) {
            m.window_rpm = abs_rpm_from_pulses(m.window_pulses, ABS_RPM_WINDOW_MS);
            m.window_pulses = 0U;
        }
        if (ms % ABS_CTRL_PERIOD_MS == 0U) {
            m.mt_rpm = wheel_speed_read(&m.ws, cyc);

            /* control step: the decision abs_ctrl_step() takes */
            bool win_locked = m.window_rpm < ABS_LOCK_RPM;
            bool mt_locked = m.mt_rpm < ABS_LOCK_RPM;

            if (ms >= 200U) {   /* after start-up */
                if (!first) {
                    *window_flips += (win_locked != win_locked_prev);
                    *mt_flips += (mt_locked != mt_locked_prev);
                }
                first = false;
            }
            win_locked_prev = win_locked;
            mt_locked_prev = mt_locked;

            if (true_below_ms >= 0) {
                if (*window_delay_ms < 0 && win_locked) {
                    *window_delay_ms = (int)ms - true_below_ms;
                }
                if (*mt_delay_ms < 0 && mt_locked) {
                    *mt_delay_ms = (int)ms - true_below_ms;
                }
            }
        }
        if (true_below_ms < 0 && ms >= 200U && w.rpm < ABS_LOCK_RPM) {
            true_below_ms = (int)ms;
        }
    }
}

/* 300 RPM, then a hard brake to a locked wheel within 100 ms */
static double profile_lock(uint32_t t_us)
{
    double t = t_us / 1e6;

    if (t < 0.5) {
        return 300.0;
    }
    double r = 300.0 - (t - 0.5) * 3000.0;
    return r > 0.0 ? r : 0.0;
}

/* Steady 110 RPM: just above the lock threshold, never locked */
static double profile_110(uint32_t t_us)
{
    (void)t_us;
    return 110.0;
}

int main(void)
{
    int win_delay, mt_delay;
    unsigned win_flips, mt_flips;

    simulate(profile_lock, 1000U, &win_delay, &mt_delay, &win_flips, &mt_flips);
    printf("[SIM] lock: detected %d ms (window 50 ms) vs %d ms (M/T 10 ms) after the wheel "
           "fell below %u RPM\n", win_delay, mt_delay, ABS_LOCK_RPM);
    assert(mt_delay >= 0 && win_delay >= 0);
    assert(mt_delay <= 40);          /* <= one control step + one pulse period at 100 RPM */
    assert(mt_delay < win_delay);

    simulate(profile_110, 3000U, &win_delay, &mt_delay, &win_flips, &mt_flips);
    printf("[SIM] steady 110 RPM over 2.8 s: lock decision flipped %u times (window) vs %u (M/T)\n",
           win_flips, mt_flips);
    assert(mt_flips == 0U);          /* never a false release at 110 RPM */
    assert(win_flips > 0U);          /* the window method alternates 60 / 120 RPM */

    printf("[PASS] test_abs_sim\n");
    return 0;
}
