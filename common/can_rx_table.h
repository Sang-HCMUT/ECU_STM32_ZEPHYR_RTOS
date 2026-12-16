/**
 * @file    can_rx_table.h
 * @brief   Table of subscribed CAN IDs: DLC check, dispatch and RX timeouts.
 *
 * Pure C, no HAL or RTOS dependency. The Zephyr CAN layer (lib/ecu_can)
 * feeds every received frame through can_rx_table_dispatch() from a single
 * thread; the same code is unit-tested on the host.
 */
#ifndef CAN_RX_TABLE_H
#define CAN_RX_TABLE_H

#include <stdbool.h>
#include <stdint.h>

#ifndef CAN_RX_TABLE_MAX
#define CAN_RX_TABLE_MAX  8U
#endif

#define CAN_RX_STD_ID_MAX 0x7FFU
#define CAN_RX_DLC_MAX    8U

/** Called for a frame whose ID is subscribed and whose DLC matches. */
typedef void (*can_rx_handler_t)(uint32_t id, const uint8_t *data, uint8_t dlc,
                                 void *user_data);

typedef struct {
    uint32_t         id;
    uint8_t          dlc;         /* expected DLC; other lengths are rejected */
    can_rx_handler_t handler;
    void            *user_data;
    uint32_t         rx_count;    /* accepted frames */
    uint32_t         dlc_errors;  /* frames dropped for a wrong DLC */
    uint32_t         last_rx_ms;  /* time of the last accepted frame */
    bool             seen;        /* at least one frame accepted */
} can_rx_entry_t;

typedef struct {
    can_rx_entry_t entries[CAN_RX_TABLE_MAX];
    uint8_t        count;
    uint32_t       unknown_id;    /* frames with an ID nobody subscribed to */
} can_rx_table_t;

typedef enum {
    CAN_RX_ACCEPTED = 0,
    CAN_RX_UNKNOWN_ID,
    CAN_RX_BAD_DLC,
} can_rx_result_t;

void can_rx_table_init(can_rx_table_t *t);

/**
 * Subscribe to a standard ID.
 * @return entry index (>= 0); -1 for an invalid ID/DLC or a NULL handler,
 *         -2 if the ID is already subscribed, -3 if the table is full.
 */
int can_rx_table_add(can_rx_table_t *t, uint32_t id, uint8_t dlc,
                     can_rx_handler_t handler, void *user_data);

/** Check one received frame and call the subscriber's handler if it is valid. */
can_rx_result_t can_rx_table_dispatch(can_rx_table_t *t, uint32_t id,
                                      const uint8_t *data, uint8_t dlc,
                                      uint32_t now_ms);

/** Entry for @p id, or NULL. */
const can_rx_entry_t *can_rx_table_find(const can_rx_table_t *t, uint32_t id);

/**
 * True when @p id never delivered a valid frame, or the last one is older than
 * @p timeout_ms (strictly greater, same rule as abs_eps_timed_out()).
 * Unknown IDs count as timed out.
 */
bool can_rx_table_timed_out(const can_rx_table_t *t, uint32_t id,
                            uint32_t now_ms, uint32_t timeout_ms);

#endif /* CAN_RX_TABLE_H */
