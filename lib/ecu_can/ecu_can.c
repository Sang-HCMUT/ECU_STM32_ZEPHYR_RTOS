/*
 * ECU CAN layer, see include/ecu/ecu_can.h.
 *
 * Frame path:
 *   bxCAN FIFO0 IRQ -> driver filter match -> k_msgq (ISR context, no copy
 *   into application state) -> ecu_can RX thread -> can_rx_table_dispatch()
 *   (DLC check, timeout bookkeeping) -> subscriber handler.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include <ecu/ecu_can.h>

LOG_MODULE_REGISTER(ecu_can, CONFIG_ECU_CAN_LOG_LEVEL);

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

CAN_MSGQ_DEFINE(ecu_can_rx_msgq, CONFIG_ECU_CAN_RX_QUEUE_LEN);

/* Subscriptions. Written before ecu_can_start(), then only by the RX thread;
 * table_lock also serialises readers (k_mutex is recursive, so a handler may
 * call ecu_can_rx_timed_out()).
 */
static can_rx_table_t rx_table;
static K_MUTEX_DEFINE(table_lock);

static struct can_state_change_callback state_cb;

static bool initialised;
static bool started;

static atomic_t tx_ok;
static atomic_t tx_err;
static atomic_t tx_dropped;
static atomic_t bus_off;

static void tx_done(const struct device *dev, int error, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	/* ISR context */
	if (error == 0) {
		atomic_inc(&tx_ok);
	} else {
		atomic_inc(&tx_err);
	}
}

static void state_changed(const struct device *dev, struct can_state_change_callback *cb,
			  enum can_state state, struct can_bus_err_cnt err_cnt)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);

	/* ISR context. Bus-off recovery is automatic (bxCAN ABOM) unless
	 * CONFIG_CAN_MANUAL_RECOVERY_MODE is enabled.
	 */
	if (state == CAN_STATE_BUS_OFF) {
		atomic_inc(&bus_off);
		LOG_WRN("bus-off (TEC=%u REC=%u)", err_cnt.tx_err_cnt, err_cnt.rx_err_cnt);
	} else if (state == CAN_STATE_ERROR_PASSIVE) {
		LOG_WRN("error-passive (TEC=%u REC=%u)", err_cnt.tx_err_cnt, err_cnt.rx_err_cnt);
	} else {
		LOG_DBG("state %d (TEC=%u REC=%u)", state, err_cnt.tx_err_cnt,
			err_cnt.rx_err_cnt);
	}
}

static void rx_thread(void *p1, void *p2, void *p3)
{
	struct can_frame frame;
	can_rx_result_t res;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		(void)k_msgq_get(&ecu_can_rx_msgq, &frame, K_FOREVER);

		if ((frame.flags & (CAN_FRAME_IDE | CAN_FRAME_RTR)) != 0U) {
			continue; /* the CAN matrix only uses standard data frames */
		}

		k_mutex_lock(&table_lock, K_FOREVER);
		res = can_rx_table_dispatch(&rx_table, frame.id, frame.data,
					    can_dlc_to_bytes(frame.dlc), k_uptime_get_32());
		k_mutex_unlock(&table_lock);

		if (res == CAN_RX_BAD_DLC) {
			LOG_WRN("0x%03x dropped: DLC %u", frame.id, frame.dlc);
		}
	}
}

K_THREAD_DEFINE(ecu_can_rx, CONFIG_ECU_CAN_RX_STACK_SIZE, rx_thread, NULL, NULL, NULL,
		CONFIG_ECU_CAN_RX_THREAD_PRIO, 0, 0);

int ecu_can_init(can_mode_t mode)
{
	int err;

	if (initialised) {
		return -EALREADY;
	}
	if (!device_is_ready(can_dev)) {
		LOG_ERR("%s not ready", can_dev->name);
		return -ENODEV;
	}

	err = can_set_mode(can_dev, mode);
	if (err != 0) {
		LOG_ERR("can_set_mode(0x%x) failed: %d", mode, err);
		return err;
	}

	can_init_state_change_callback(&state_cb, state_changed);
	err = can_add_state_change_callback(can_dev, &state_cb);
	if (err != 0) {
		LOG_ERR("state callback not added: %d", err);
		return err;
	}

	can_rx_table_init(&rx_table);
	initialised = true;

	return 0;
}

int ecu_can_subscribe(uint32_t id, uint8_t dlc, can_rx_handler_t handler, void *user_data)
{
	const struct can_filter filter = {
		.id = id,
		.mask = CAN_STD_ID_MASK, /* exact match on the 11-bit ID */
		.flags = 0U,
	};
	int idx;
	int filter_id;

	if (!initialised) {
		return -ENODEV;
	}
	if (started) {
		return -EBUSY;
	}

	if (id > CAN_STD_ID_MASK) {
		return -EINVAL; /* before touching the hardware filters */
	}

	/* Hardware filter first; rolled back if the table rejects the entry. */
	filter_id = can_add_rx_filter_msgq(can_dev, &ecu_can_rx_msgq, &filter);
	if (filter_id < 0) {
		LOG_ERR("no hardware filter for 0x%03x: %d", id, filter_id);
		return filter_id;
	}

	k_mutex_lock(&table_lock, K_FOREVER);
	idx = can_rx_table_add(&rx_table, id, dlc, handler, user_data);
	k_mutex_unlock(&table_lock);

	if (idx < 0) {
		can_remove_rx_filter(can_dev, filter_id);
		return idx == -2 ? -EEXIST : (idx == -3 ? -ENOSPC : -EINVAL);
	}

	LOG_DBG("subscribed 0x%03x dlc %u (filter %d)", id, dlc, filter_id);
	return 0;
}

int ecu_can_start(void)
{
	int err;

	if (!initialised) {
		return -ENODEV;
	}

	err = can_start(can_dev);
	if (err == 0 || err == -EALREADY) {
		started = true;
		return 0;
	}

	LOG_ERR("can_start failed: %d", err);
	return err;
}

int ecu_can_stop(void)
{
	int err;

	if (!initialised) {
		return -ENODEV;
	}

	err = can_stop(can_dev);
	if (err == 0 || err == -EALREADY) {
		started = false;
		return 0;
	}
	return err;
}

int ecu_can_send(uint32_t id, const uint8_t *data, uint8_t dlc)
{
	struct can_frame frame = {
		.id = id,
		.dlc = dlc,
		.flags = 0U,
	};
	int err;

	if (id > CAN_STD_ID_MASK || dlc > CAN_MAX_DLC || (dlc > 0U && data == NULL)) {
		return -EINVAL;
	}
	if (!started) {
		return -ENETDOWN;
	}

	memcpy(frame.data, data, dlc);

	/* With a callback can_send() only waits for a free mailbox. */
	err = can_send(can_dev, &frame, K_MSEC(CONFIG_ECU_CAN_TX_TIMEOUT_MS), tx_done, NULL);
	if (err == -EAGAIN || err == -ENETUNREACH) {
		atomic_inc(&tx_dropped);
	} else if (err != 0) {
		LOG_ERR("can_send(0x%03x) failed: %d", id, err);
	}

	return err;
}

bool ecu_can_rx_timed_out(uint32_t id, uint32_t timeout_ms)
{
	bool timed_out;

	k_mutex_lock(&table_lock, K_FOREVER);
	timed_out = can_rx_table_timed_out(&rx_table, id, k_uptime_get_32(), timeout_ms);
	k_mutex_unlock(&table_lock);

	return timed_out;
}

void ecu_can_get_stats(struct ecu_can_stats *stats)
{
	struct can_bus_err_cnt err_cnt = { 0 };

	memset(stats, 0, sizeof(*stats));
	stats->state = CAN_STATE_STOPPED;

	if (initialised && can_get_state(can_dev, &stats->state, &err_cnt) == 0) {
		stats->tec = err_cnt.tx_err_cnt;
		stats->rec = err_cnt.rx_err_cnt;
	}

	stats->tx_ok = (uint32_t)atomic_get(&tx_ok);
	stats->tx_err = (uint32_t)atomic_get(&tx_err);
	stats->tx_dropped = (uint32_t)atomic_get(&tx_dropped);
	stats->bus_off = (uint32_t)atomic_get(&bus_off);

	k_mutex_lock(&table_lock, K_FOREVER);
	for (uint8_t i = 0U; i < rx_table.count; i++) {
		stats->rx_ok += rx_table.entries[i].rx_count;
		stats->rx_dlc_err += rx_table.entries[i].dlc_errors;
	}
	stats->rx_unknown = rx_table.unknown_id;
	k_mutex_unlock(&table_lock);
}
