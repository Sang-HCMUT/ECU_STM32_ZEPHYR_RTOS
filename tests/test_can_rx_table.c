/*
 * Unit tests for common/can_rx_table.c: subscription rules, DLC filtering,
 * dispatch and RX timeouts (used by the Zephyr CAN layer).
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "can_matrix.h"
#include "can_rx_table.h"

static uint32_t last_id;
static uint8_t  last_data[8];
static int      calls;

static void handler(uint32_t id, const uint8_t *data, uint8_t dlc, void *user_data)
{
    last_id = id;
    memcpy(last_data, data, dlc);
    calls++;
    if (user_data != NULL) {
        (*(int *)user_data)++;
    }
}

static void test_add_rules(void)
{
    can_rx_table_t t;

    can_rx_table_init(&t);
    assert(can_rx_table_add(&t, CAN_ID_EPS, CAN_DLC_EPS, handler, NULL) == 0);
    assert(can_rx_table_add(&t, CAN_ID_AIRBAG, CAN_DLC_AIRBAG, handler, NULL) == 1);
    assert(can_rx_table_add(&t, CAN_ID_EPS, CAN_DLC_EPS, handler, NULL) == -2);  /* duplicate */
    assert(can_rx_table_add(&t, 0x800U, 1U, handler, NULL) == -1);               /* not 11-bit */
    assert(can_rx_table_add(&t, 0x200U, 9U, handler, NULL) == -1);               /* DLC > 8 */
    assert(can_rx_table_add(&t, 0x200U, 1U, NULL, NULL) == -1);                  /* no handler */

    for (uint32_t id = 0x300U; t.count < CAN_RX_TABLE_MAX; id++) {
        assert(can_rx_table_add(&t, id, 1U, handler, NULL) >= 0);
    }
    assert(can_rx_table_add(&t, 0x400U, 1U, handler, NULL) == -3);              /* full */
    printf("[PASS] test_add_rules\n");
}

static void test_dispatch_and_dlc(void)
{
    can_rx_table_t t;
    int user_count = 0;
    const uint8_t eps[3] = { 40U, 10U, 128U };
    const uint8_t bad[2] = { 1U, 2U };

    can_rx_table_init(&t);
    calls = 0;
    assert(can_rx_table_add(&t, CAN_ID_EPS, CAN_DLC_EPS, handler, &user_count) == 0);

    assert(can_rx_table_dispatch(&t, CAN_ID_EPS, eps, 3U, 100U) == CAN_RX_ACCEPTED);
    assert(calls == 1 && user_count == 1 && last_id == CAN_ID_EPS);
    assert(memcmp(last_data, eps, 3U) == 0);

    /* Wrong DLC: rejected, handler not called, counted */
    assert(can_rx_table_dispatch(&t, CAN_ID_EPS, bad, 2U, 200U) == CAN_RX_BAD_DLC);
    assert(calls == 1);
    assert(can_rx_table_find(&t, CAN_ID_EPS)->dlc_errors == 1U);
    assert(can_rx_table_find(&t, CAN_ID_EPS)->last_rx_ms == 100U);  /* not refreshed */

    /* Unknown ID */
    assert(can_rx_table_dispatch(&t, CAN_ID_ABS, eps, 3U, 300U) == CAN_RX_UNKNOWN_ID);
    assert(t.unknown_id == 1U && calls == 1);
    assert(can_rx_table_find(&t, CAN_ID_EPS)->rx_count == 1U);
    printf("[PASS] test_dispatch_and_dlc\n");
}

static void test_timeouts(void)
{
    can_rx_table_t t;
    const uint8_t eps[3] = { 0U, 0U, 0U };
    const uint32_t to = 1200U;

    can_rx_table_init(&t);
    assert(can_rx_table_add(&t, CAN_ID_EPS, CAN_DLC_EPS, handler, NULL) == 0);

    assert(can_rx_table_timed_out(&t, CAN_ID_EPS, 0U, to));       /* never received */
    assert(can_rx_table_timed_out(&t, CAN_ID_ABS, 0U, to));       /* not subscribed */

    /* A frame at t = 0 ms is valid: tick 0 must not mean "never" */
    assert(can_rx_table_dispatch(&t, CAN_ID_EPS, eps, 3U, 0U) == CAN_RX_ACCEPTED);
    assert(!can_rx_table_timed_out(&t, CAN_ID_EPS, 1200U, to));   /* boundary: still valid */
    assert(can_rx_table_timed_out(&t, CAN_ID_EPS, 1201U, to));

    /* Tick counter wrap-around */
    assert(can_rx_table_dispatch(&t, CAN_ID_EPS, eps, 3U, 0xFFFFFF00U) == CAN_RX_ACCEPTED);
    assert(!can_rx_table_timed_out(&t, CAN_ID_EPS, 0x00000100U, to));
    assert(can_rx_table_timed_out(&t, CAN_ID_EPS, 0xFFFFFF00U + to + 1U, to));
    printf("[PASS] test_timeouts\n");
}

int main(void)
{
    test_add_rules();
    test_dispatch_and_dlc();
    test_timeouts();
    printf("All CAN RX table tests passed.\n");
    return 0;
}
