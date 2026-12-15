/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>
#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include "ble_codec.h"
#include "ble_svc.h"
#include "motor.h"
#include "storage.h"

LOG_MODULE_REGISTER(ble_svc, LOG_LEVEL_INF);

#define MCS_UUID(id)                                                                       \
	BT_UUID_INIT_128(BT_UUID_128_ENCODE(BLE_MCS_UUID_W32(id), BLE_MCS_UUID_W1,          \
					    BLE_MCS_UUID_W2, BLE_MCS_UUID_W3,               \
					    BLE_MCS_UUID_W48))

static const struct bt_uuid_128 uuid_svc = MCS_UUID(BLE_MCS_ID_SERVICE);
static const struct bt_uuid_128 uuid_telem = MCS_UUID(BLE_MCS_ID_TELEMETRY);
static const struct bt_uuid_128 uuid_ctl = MCS_UUID(BLE_MCS_ID_CONTROL);
static const struct bt_uuid_128 uuid_node = MCS_UUID(BLE_MCS_ID_NODE_ID);
static const struct bt_uuid_128 uuid_imax = MCS_UUID(BLE_MCS_ID_I_MAX);
static const struct bt_uuid_128 uuid_bw = MCS_UUID(BLE_MCS_ID_SPEED_BW);
static const struct bt_uuid_128 uuid_b = MCS_UUID(BLE_MCS_ID_SP_WEIGHT);
static const struct bt_uuid_128 uuid_stream = MCS_UUID(BLE_MCS_ID_STREAM);

/* Application ATT error codes (0x80-0x9F). */
#define ATT_ERR_UNKNOWN_OPCODE 0x80
#define ATT_ERR_CMD_REJECTED 0x81

/* Writes that change behaviour: authenticated (MITM) and LE Secure
 * Connections, i.e. Security Mode 1 Level 4. A write on a weaker link is
 * answered with Insufficient Authentication (0x05).
 */
#define PERM_WRITE_SECURE (BT_GATT_PERM_WRITE_AUTHEN | BT_GATT_PERM_WRITE_LESC)

#define TELEM_MAX_INFLIGHT 4
#define STREAM_INFLIGHT 8
#define STREAM_MAX_LEN (CONFIG_BT_L2CAP_TX_MTU - 3)

static struct ble_svc_stats stats;
static K_MUTEX_DEFINE(conn_lock);
static struct bt_conn *cur_conn;

static atomic_t telem_notify;
static atomic_t stream_notify;
static atomic_t telem_inflight;
static atomic_t telem_period_ms = ATOMIC_INIT(CONFIG_MOTOR_BLE_TELEM_PERIOD_MS);
/* A speed command from the control point is in effect: coast if the link drops. */
static atomic_t ble_drive;
static K_SEM_DEFINE(stream_slots, STREAM_INFLIGHT, STREAM_INFLIGHT);
static K_SEM_DEFINE(stream_go, 0, 1);

static K_MUTEX_DEFINE(telem_lock);
static uint8_t telem_last[BLE_TELEM_SIZE];

static const struct bt_gatt_attr *telem_attr;
static const struct bt_gatt_attr *stream_attr;

#if defined(CONFIG_SOC_SERIES_BSIM_NRFXX)
/* Simulated time [us], the clock every device of a BabbleSim simulation
 * shares, so the tester can compute latencies. Defined on the simulator
 * runner side (app_ble/src/sim_time_runner.c), outside the Zephyr image,
 * hence the default visibility.
 */
extern uint64_t mcf_sim_time_us(void) __attribute__((visibility("default")));

static uint32_t sample_time_us(void)
{
	return (uint32_t)mcf_sim_time_us();
}
#else
static uint32_t sample_time_us(void)
{
	return (uint32_t)k_ticks_to_us_floor64(k_uptime_ticks());
}
#endif

static struct bt_conn *conn_get(void)
{
	struct bt_conn *c = NULL;

	k_mutex_lock(&conn_lock, K_FOREVER);
	if (cur_conn != NULL) {
		c = bt_conn_ref(cur_conn);
	}
	k_mutex_unlock(&conn_lock);
	return c;
}

/* ---- parameters ---- */

static void params_to_ble(const struct motor_params *p, struct ble_param_values *v)
{
	*v = (struct ble_param_values){
		.node_id = p->node_id,
		.i_max = p->i_max,
		.speed_bw_hz = p->speed_bw_hz,
		.speed_sp_weight = p->speed_sp_weight,
	};
}

static ssize_t read_param(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
			  uint16_t len, uint16_t offset)
{
	const enum ble_param id = (enum ble_param)(uintptr_t)attr->user_data;
	struct motor_params p;
	struct ble_param_values v;
	uint8_t out[2];

	storage_params_get(&p);
	params_to_ble(&p, &v);
	const size_t n = ble_param_encode(id, &v, out);

	return bt_gatt_attr_read(conn, attr, buf, len, offset, out, n);
}

static const char *const param_names[] = {"node_id", "i_max", "speed_bw", "sp_weight"};

static ssize_t write_param(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			   const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(flags);
	const enum ble_param id = (enum ble_param)(uintptr_t)attr->user_data;
	struct motor_params p;
	struct ble_param_values v;
	int ret;

	storage_params_get(&p);
	params_to_ble(&p, &v);
	ret = ble_param_decode(id, buf, len, offset, &v);
	if (ret == BLE_CODEC_ERR_OFFSET) {
		stats.param_rejects++;
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
	}
	if (ret != BLE_CODEC_OK) {
		stats.param_rejects++;
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}
	p.node_id = v.node_id;
	p.i_max = v.i_max;
	p.speed_bw_hz = v.speed_bw_hz;
	p.speed_sp_weight = v.speed_sp_weight;
	/* the same range check and the same save path as "motor param set" */
	if (!storage_params_valid(&p)) {
		stats.param_rejects++;
		LOG_WRN("param %s: out of range", param_names[id]);
		return BT_GATT_ERR(BT_ATT_ERR_OUT_OF_RANGE);
	}
	ret = storage_params_save(&p);
	if (ret != 0) {
		LOG_ERR("param %s: save failed %d", param_names[id], ret);
		return BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
	}
	stats.param_writes++;
	LOG_INF("param %s saved (applied at the next reset)", param_names[id]);
	return len;
}

/* ---- control point ---- */

static ssize_t write_ctl(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf,
			 uint16_t len, uint16_t offset, uint8_t flags)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	ARG_UNUSED(flags);
	struct ble_ctl_cmd cmd;
	enum mc_cmd_result r = MC_CMD_OK;

	if (offset != 0U) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
	}
	const int ret = ble_ctl_decode(buf, len, &cmd);

	switch (ret) {
	case BLE_CODEC_OK:
		break;
	case BLE_CODEC_ERR_OPCODE:
		stats.ctl_rejects++;
		return BT_GATT_ERR(ATT_ERR_UNKNOWN_OPCODE);
	case BLE_CODEC_ERR_RANGE:
		stats.ctl_rejects++;
		return BT_GATT_ERR(BT_ATT_ERR_OUT_OF_RANGE);
	default:
		stats.ctl_rejects++;
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}

	switch (cmd.op) {
	case BLE_CTL_SET_SPEED:
		r = motor_command(MC_MODE_SPEED, (float)cmd.arg / 10.0f, false);
		if (r == MC_CMD_OK) {
			atomic_set(&ble_drive, 1);
		}
		break;
	case BLE_CTL_STOP:
		r = motor_command(MC_MODE_DISABLED, 0.0f, false);
		if (r == MC_CMD_OK) {
			atomic_set(&ble_drive, 0);
		}
		break;
	case BLE_CTL_CLEAR_FAULTS:
		(void)motor_clear_faults();
		break;
	case BLE_CTL_TELEM_PERIOD:
		atomic_set(&telem_period_ms, cmd.arg);
		break;
	}
	if (r == MC_CMD_ERR_RANGE) {
		stats.ctl_rejects++;
		return BT_GATT_ERR(BT_ATT_ERR_OUT_OF_RANGE);
	}
	if (r != MC_CMD_OK) {
		stats.ctl_rejects++;
		return BT_GATT_ERR(ATT_ERR_CMD_REJECTED);
	}
	stats.ctl_writes++;
	LOG_INF("control op 0x%02x arg %d", cmd.op, (int)cmd.arg);
	return len;
}

/* ---- telemetry ---- */

static ssize_t read_telem(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
			  uint16_t len, uint16_t offset)
{
	uint8_t v[BLE_TELEM_SIZE];

	k_mutex_lock(&telem_lock, K_FOREVER);
	memcpy(v, telem_last, sizeof(v));
	k_mutex_unlock(&telem_lock);
	return bt_gatt_attr_read(conn, attr, buf, len, offset, v, sizeof(v));
}

static void telem_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	atomic_set(&telem_notify, value == BT_GATT_CCC_NOTIFY);
	LOG_INF("telemetry notifications %s", value == BT_GATT_CCC_NOTIFY ? "on" : "off");
}

static void stream_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	const bool on = (value == BT_GATT_CCC_NOTIFY);

	atomic_set(&stream_notify, on);
	if (on) {
		k_sem_give(&stream_go);
	}
	LOG_INF("stream notifications %s", on ? "on" : "off");
}

#define PARAM_CHRC(_uuid, _id, _name)                                                      \
	BT_GATT_CHARACTERISTIC(&(_uuid).uuid, BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE,         \
			       BT_GATT_PERM_READ | PERM_WRITE_SECURE, read_param, write_param,  \
			       (void *)(uintptr_t)(_id)),                                       \
		BT_GATT_CUD(_name, BT_GATT_PERM_READ)

BT_GATT_SERVICE_DEFINE(mcs_svc,
	BT_GATT_PRIMARY_SERVICE(&uuid_svc),
	BT_GATT_CHARACTERISTIC(&uuid_telem.uuid, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ, read_telem, NULL, NULL),
	BT_GATT_CCC(telem_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CUD("Telemetry", BT_GATT_PERM_READ),
	BT_GATT_CHARACTERISTIC(&uuid_ctl.uuid, BT_GATT_CHRC_WRITE, PERM_WRITE_SECURE, NULL,
			       write_ctl, NULL),
	BT_GATT_CUD("Control point", BT_GATT_PERM_READ),
	PARAM_CHRC(uuid_node, BLE_PARAM_NODE_ID, "CAN node id"),
	PARAM_CHRC(uuid_imax, BLE_PARAM_I_MAX, "Current limit [mA]"),
	PARAM_CHRC(uuid_bw, BLE_PARAM_SPEED_BW, "Speed bandwidth [0.01 Hz]"),
	PARAM_CHRC(uuid_b, BLE_PARAM_SP_WEIGHT, "Setpoint weight [0.001]"),
	BT_GATT_CHARACTERISTIC(&uuid_stream.uuid, BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE, NULL,
			       NULL, NULL),
	BT_GATT_CCC(stream_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CUD("Throughput test stream", BT_GATT_PERM_READ),
);

#define TEMP_NODE DT_NODELABEL(temp)
#if DT_NODE_HAS_STATUS_OKAY(TEMP_NODE) && defined(CONFIG_SENSOR)
static const struct device *const temp_dev = DEVICE_DT_GET(TEMP_NODE);

static int16_t read_temp_cdeg(void)
{
	struct sensor_value v;

	if (!device_is_ready(temp_dev) || sensor_sample_fetch(temp_dev) != 0 ||
	    sensor_channel_get(temp_dev, SENSOR_CHAN_DIE_TEMP, &v) != 0) {
		return BLE_TEMP_UNKNOWN;
	}
	return ble_sat16((float)sensor_value_to_double(&v) * 100.0f);
}
#else
static int16_t read_temp_cdeg(void)
{
	return BLE_TEMP_UNKNOWN;
}
#endif

/* Release one in-flight slot; never below zero (the count is reset on
 * disconnect while a notification may still be completing).
 */
static void telem_inflight_put(void)
{
	atomic_val_t v;

	do {
		v = atomic_get(&telem_inflight);
		if (v <= 0) {
			return;
		}
	} while (!atomic_cas(&telem_inflight, v, v - 1));
}

static void telem_sent(struct bt_conn *conn, void *user_data)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(user_data);
	telem_inflight_put();
}

#define TELEM_STACK 2048
K_THREAD_STACK_DEFINE(telem_stack, TELEM_STACK);
static struct k_thread telem_thread;

/* Fixed-rate producer. A sample is never delayed waiting for a buffer:
 * when TELEM_MAX_INFLIGHT notifications are still queued (link slower
 * than the sample rate, or retransmissions) the sample is counted in
 * "dropped" and the next one carries the newer data.
 */
static void telem_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	uint16_t seq = 0U;
	uint16_t dropped = 0U;
	int16_t temp = BLE_TEMP_UNKNOWN;
	int64_t next = k_uptime_ticks();
	int64_t next_temp = 0;

	while (true) {
		next += k_ms_to_ticks_ceil64((uint32_t)atomic_get(&telem_period_ms));
		k_sleep(K_TIMEOUT_ABS_TICKS(next));

		if (k_uptime_ticks() >= next_temp) {
			temp = read_temp_cdeg();
			next_temp = k_uptime_ticks() + k_ms_to_ticks_ceil64(1000);
		}

		struct mc_ctrl_status s;

		motor_get_status(&s);
		const struct ble_telem t = {
			.seq = seq++,
			.t_us = sample_time_us(),
			.speed_drpm = ble_sat16(s.speed_rpm * 10.0f),
			.current_ma = ble_sat16(s.i_hat * 1000.0f),
			.vm_mv = ble_satu16(s.vm * 1000.0f),
			.temp_cdeg = temp,
			.faults = (uint8_t)s.faults,
			.mode = (uint8_t)s.mode,
			.state = (uint8_t)s.state,
			.dropped = dropped,
		};
		uint8_t v[BLE_TELEM_SIZE];

		ble_telem_encode(&t, v);
		k_mutex_lock(&telem_lock, K_FOREVER);
		memcpy(telem_last, v, sizeof(v));
		k_mutex_unlock(&telem_lock);

		if (!atomic_get(&telem_notify)) {
			continue;
		}
		struct bt_conn *conn = conn_get();

		if (conn == NULL) {
			continue;
		}
		if (atomic_get(&telem_inflight) >= TELEM_MAX_INFLIGHT) {
			stats.telem_dropped++;
			dropped++;
		} else {
			struct bt_gatt_notify_params np = {
				.attr = telem_attr,
				.data = v,
				.len = sizeof(v),
				.func = telem_sent,
			};

			atomic_inc(&telem_inflight);
			if (bt_gatt_notify_cb(conn, &np) == 0) {
				stats.telem_sent++;
			} else {
				telem_inflight_put();
				stats.telem_dropped++;
				dropped++;
			}
		}
		bt_conn_unref(conn);
	}
}

/* ---- throughput test stream ---- */

static void stream_sent(struct bt_conn *conn, void *user_data)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(user_data);
	k_sem_give(&stream_slots);
}

#define STREAM_STACK 2048
K_THREAD_STACK_DEFINE(stream_stack, STREAM_STACK);
static struct k_thread stream_thread;

/* Back-to-back notifications of ATT_MTU - 3 bytes while subscribed, at
 * most STREAM_INFLIGHT queued at a time. Test pattern, not motor data:
 * it measures what the link carries.
 */
static void stream_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	static uint8_t buf[STREAM_MAX_LEN];
	uint32_t seq = 0U;

	while (true) {
		k_sem_take(&stream_go, K_FOREVER);
		while (atomic_get(&stream_notify)) {
			struct bt_conn *conn = conn_get();

			if (conn == NULL) {
				break;
			}
			if (k_sem_take(&stream_slots, K_MSEC(100)) != 0) {
				bt_conn_unref(conn);
				continue;
			}
			const uint16_t mtu = bt_gatt_get_mtu(conn);
			const size_t len = MIN((size_t)(mtu - 3U), sizeof(buf));
			struct bt_gatt_notify_params np = {
				.attr = stream_attr,
				.data = buf,
				.len = (uint16_t)len,
				.func = stream_sent,
			};

			ble_stream_fill(seq, buf, len);
			if (bt_gatt_notify_cb(conn, &np) == 0) {
				seq++;
				stats.stream_pdus++;
			} else {
				k_sem_give(&stream_slots);
				k_sleep(K_MSEC(1));
			}
			bt_conn_unref(conn);
		}
	}
}

/* ---- connection, security, advertising ---- */

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA_BYTES(BT_DATA_UUID128_ALL,
		      BT_UUID_128_ENCODE(BLE_MCS_UUID_W32(BLE_MCS_ID_SERVICE), BLE_MCS_UUID_W1,
					 BLE_MCS_UUID_W2, BLE_MCS_UUID_W3, BLE_MCS_UUID_W48)),
};

static const struct bt_data sd[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static void adv_work_fn(struct k_work *w)
{
	ARG_UNUSED(w);
	const int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), sd,
					 ARRAY_SIZE(sd));

	if (err != 0 && err != -EALREADY) {
		LOG_ERR("advertising start failed: %d", err);
	} else {
		LOG_INF("advertising");
	}
}

static K_WORK_DEFINE(adv_work, adv_work_fn);

static void connected(struct bt_conn *conn, uint8_t err)
{
	struct bt_conn_info info;

	if (err != 0U) {
		LOG_WRN("connection failed: 0x%02x", err);
		return;
	}
	(void)bt_conn_get_info(conn, &info);
	k_mutex_lock(&conn_lock, K_FOREVER);
	if (cur_conn == NULL) {
		cur_conn = bt_conn_ref(conn);
	}
	k_mutex_unlock(&conn_lock);
	stats.connections++;
	LOG_INF("connected: interval %u us, latency %u, timeout %u ms", info.le.interval_us,
		info.le.latency, info.le.timeout * 10U);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	k_mutex_lock(&conn_lock, K_FOREVER);
	if (cur_conn == conn) {
		bt_conn_unref(cur_conn);
		cur_conn = NULL;
	}
	k_mutex_unlock(&conn_lock);
	stats.disconnections++;
	/* No command timeout runs for BLE (control-point writes are not
	 * periodic), so a speed command must not outlive the link: coast
	 * when the central disconnects or the supervision timeout expires.
	 */
	if (atomic_cas(&ble_drive, 1, 0)) {
		(void)motor_command(MC_MODE_DISABLED, 0.0f, false);
		LOG_WRN("link lost with a BLE speed command active: motor coasts");
	}
	atomic_set(&telem_inflight, 0);
	/* queued stream PDUs are dropped without their callback */
	k_sem_reset(&stream_slots);
	for (int i = 0; i < STREAM_INFLIGHT; i++) {
		k_sem_give(&stream_slots);
	}
	LOG_INF("disconnected: reason 0x%02x; telem sent %u dropped %u, stream %u, "
		"param writes %u rejected %u, control %u rejected %u",
		reason, stats.telem_sent, stats.telem_dropped, stats.stream_pdus,
		stats.param_writes, stats.param_rejects, stats.ctl_writes, stats.ctl_rejects);
}

static void recycled(void)
{
	k_work_submit(&adv_work);
}

static void security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
	struct bt_conn_info info;

	(void)bt_conn_get_info(conn, &info);
	if (err != BT_SECURITY_ERR_SUCCESS) {
		LOG_WRN("security failed: level %d err %d", level, err);
		return;
	}
	LOG_INF("security level %d (%s)", level,
		(info.security.flags & BT_SECURITY_FLAG_SC) ? "LE Secure Connections" : "legacy");
}

static void le_param_updated(struct bt_conn *conn, uint16_t interval, uint16_t latency,
			     uint16_t timeout)
{
	ARG_UNUSED(conn);
	LOG_INF("conn params: interval %u x 1.25 ms, latency %u, timeout %u ms", interval,
		latency, timeout * 10U);
}

static void le_phy_updated(struct bt_conn *conn, struct bt_conn_le_phy_info *p)
{
	ARG_UNUSED(conn);
	LOG_INF("PHY tx %u rx %u", p->tx_phy, p->rx_phy);
}

/* The central decides whether long LL packets are used. Once it has
 * raised its receive length above our transmit length, raise ours too, so
 * notifications (the bulk of the traffic) use long packets as well.
 */
static void dle_work_fn(struct k_work *w)
{
	ARG_UNUSED(w);
	struct bt_conn *conn = conn_get();

	if (conn != NULL) {
		const int err = bt_conn_le_data_len_update(conn, BT_LE_DATA_LEN_PARAM_MAX);

		if (err != 0) {
			LOG_WRN("data length update: %d", err);
		}
		bt_conn_unref(conn);
	}
}

static K_WORK_DEFINE(dle_work, dle_work_fn);

static void le_data_len_updated(struct bt_conn *conn, struct bt_conn_le_data_len_info *d)
{
	ARG_UNUSED(conn);
	LOG_INF("data length tx %u B / %u us, rx %u B / %u us", d->tx_max_len, d->tx_max_time,
		d->rx_max_len, d->rx_max_time);
	if (d->rx_max_len > d->tx_max_len) {
		k_work_submit(&dle_work);
	}
}

BT_CONN_CB_DEFINE(conn_cb) = {
	.connected = connected,
	.disconnected = disconnected,
	.recycled = recycled,
	.security_changed = security_changed,
	.le_param_updated = le_param_updated,
	.le_phy_updated = le_phy_updated,
	.le_data_len_updated = le_data_len_updated,
};

/* Display-only IO capability with an application passkey: the passkey
 * is fixed per unit (printed on its label) because the controller has no
 * display. LE Secure Connections passkey entry then gives an
 * authenticated link (Level 4). A fixed passkey can be recovered by an
 * eavesdropper who records one pairing; see docs/ble.md.
 */
static void auth_passkey_display(struct bt_conn *conn, unsigned int passkey)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(passkey);
	LOG_INF("pairing: passkey requested from the central");
}

static uint32_t auth_app_passkey(struct bt_conn *conn)
{
	ARG_UNUSED(conn);
	return CONFIG_MOTOR_BLE_PASSKEY;
}

static void auth_cancel(struct bt_conn *conn)
{
	ARG_UNUSED(conn);
	LOG_WRN("pairing cancelled");
}

static const struct bt_conn_auth_cb auth_cb = {
	.passkey_display = auth_passkey_display,
	.app_passkey = auth_app_passkey,
	.cancel = auth_cancel,
};

static void pairing_complete(struct bt_conn *conn, bool bonded)
{
	ARG_UNUSED(conn);
	LOG_INF("pairing complete, bonded %d", bonded);
}

static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason)
{
	ARG_UNUSED(conn);
	LOG_WRN("pairing failed: %d", reason);
}

static struct bt_conn_auth_info_cb auth_info_cb = {
	.pairing_complete = pairing_complete,
	.pairing_failed = pairing_failed,
};

int ble_svc_enable(void)
{
	int err = bt_enable(NULL);

	if (err != 0) {
		LOG_ERR("bt_enable: %d", err);
		return err;
	}
	err = bt_conn_auth_cb_register(&auth_cb);
	if (err == 0) {
		err = bt_conn_auth_info_cb_register(&auth_info_cb);
	}
	telem_attr = bt_gatt_find_by_uuid(mcs_svc.attrs, mcs_svc.attr_count, &uuid_telem.uuid);
	stream_attr = bt_gatt_find_by_uuid(mcs_svc.attrs, mcs_svc.attr_count, &uuid_stream.uuid);
	return err;
}

int ble_svc_start(void)
{
	k_thread_create(&telem_thread, telem_stack, K_THREAD_STACK_SIZEOF(telem_stack), telem_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(5), K_FP_REGS, K_NO_WAIT);
	k_thread_name_set(&telem_thread, "ble_telem");
	k_thread_create(&stream_thread, stream_stack, K_THREAD_STACK_SIZEOF(stream_stack),
			stream_fn, NULL, NULL, NULL, K_PRIO_PREEMPT(8), 0, K_NO_WAIT);
	k_thread_name_set(&stream_thread, "ble_stream");
	k_work_submit(&adv_work);
	printk("BLE: advertising as \"%s\", telemetry every %d ms\n", CONFIG_BT_DEVICE_NAME,
	       (int)atomic_get(&telem_period_ms));
	return 0;
}

void ble_svc_get_stats(struct ble_svc_stats *st)
{
	*st = stats;
}
