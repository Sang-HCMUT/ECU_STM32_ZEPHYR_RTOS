/**
 * @file    can_rx_table.c
 * @brief   See can_rx_table.h.
 */
#include "can_rx_table.h"

#include <stddef.h>
#include <string.h>

static can_rx_entry_t *find_entry(const can_rx_table_t *t, uint32_t id)
{
    for (uint8_t i = 0U; i < t->count; i++) {
        if (t->entries[i].id == id) {
            return (can_rx_entry_t *)&t->entries[i];
        }
    }
    return NULL;
}

void can_rx_table_init(can_rx_table_t *t)
{
    memset(t, 0, sizeof(*t));
}

int can_rx_table_add(can_rx_table_t *t, uint32_t id, uint8_t dlc,
                     can_rx_handler_t handler, void *user_data)
{
    if (id > CAN_RX_STD_ID_MAX || dlc > CAN_RX_DLC_MAX || handler == NULL) {
        return -1;
    }
    if (find_entry(t, id) != NULL) {
        return -2;
    }
    if (t->count >= CAN_RX_TABLE_MAX) {
        return -3;
    }

    can_rx_entry_t *e = &t->entries[t->count];

    memset(e, 0, sizeof(*e));
    e->id = id;
    e->dlc = dlc;
    e->handler = handler;
    e->user_data = user_data;

    return (int)t->count++;
}

can_rx_result_t can_rx_table_dispatch(can_rx_table_t *t, uint32_t id,
                                      const uint8_t *data, uint8_t dlc,
                                      uint32_t now_ms)
{
    can_rx_entry_t *e = find_entry(t, id);

    if (e == NULL) {
        t->unknown_id++;
        return CAN_RX_UNKNOWN_ID;
    }
    if (dlc != e->dlc) {
        /* A malformed frame must not refresh the RX timeout. */
        e->dlc_errors++;
        return CAN_RX_BAD_DLC;
    }

    e->rx_count++;
    e->last_rx_ms = now_ms;
    e->seen = true;
    e->handler(id, data, dlc, e->user_data);

    return CAN_RX_ACCEPTED;
}

const can_rx_entry_t *can_rx_table_find(const can_rx_table_t *t, uint32_t id)
{
    return find_entry(t, id);
}

bool can_rx_table_timed_out(const can_rx_table_t *t, uint32_t id,
                            uint32_t now_ms, uint32_t timeout_ms)
{
    const can_rx_entry_t *e = find_entry(t, id);

    if (e == NULL || !e->seen) {
        return true;
    }
    return (now_ms - e->last_rx_ms) > timeout_ms;
}
