/*
 * BabbleSim tester: a BLE central on nrf52_bsim that exercises the motor
 * controller's Motor Service (app/src/ble_svc.c) over the simulated radio.
 *
 * One executable, one test per -testid; options as key=value after
 * -argstest. Every measured value is printed on a "RESULT test=<id> ..."
 * line (tools/ble_report.py collects them into results/ble/), every
 * expectation on a "CHECK" line.
 *
 * Times come from the simulated clock shared by all devices in the
 * simulation (mcf_sim_time_us()), so a telemetry latency is the
 * receive time here minus the sample time stamped by the firmware.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>

#include "babblekit/testcase.h"
#include "bstests.h"
#include "ble_codec.h"

extern uint64_t mcf_sim_time_us(void) __attribute__((visibility("default")));
#define NOW() mcf_sim_time_us()

/* microseconds as "ms.mmm" */
#define MS_FMT "%u.%03u"
#define MS_ARG(us) (unsigned int)((us) / 1000U), (unsigned int)((us) % 1000U)

static const char *test_name = "?";
#define RESULT(fmt, ...) printk("RESULT test=%s " fmt "\n", test_name, ##__VA_ARGS__)

static int checks;
static int failures;

#define CHECK(name, cond, fmt, ...)                                                        \
	do {                                                                               \
		const bool ok_ = (cond);                                                   \
		checks++;                                                                  \
		if (!ok_) {                                                                \
			failures++;                                                        \
		}                                                                          \
		printk("CHECK test=%s %s %s " fmt "\n", test_name, ok_ ? "PASS" : "FAIL",  \
		       name, ##__VA_ARGS__);                                               \
	} while (0)

/* ---- options ---- */

static struct {
	uint16_t ci;        /* connection interval [1.25 ms] */
	uint16_t timeout;   /* supervision timeout [10 ms] */
	int phy;            /* 1 or 2 (Mbit/s) */
	int dle;            /* request 251-byte LL payloads */
	int mtu;            /* 23: no exchange; else exchange (tester MTU 247) */
	int dur_ms;
	int period_ms;      /* telemetry period to set, 0: firmware default */
	uint32_t passkey;
	char round;
	int iters;
	uint32_t loss_ms;
	uint32_t restore_ms;
	int strict;         /* telemetry: no sample may be missing */
	int print;          /* telemetry: one TLM line per notification */
	char att[8];        /* label only: channel attenuation of the run [dB] */
	int survive;        /* linkloss: outage shorter than the timeout */
} arg = {
	.ci = 12,
	.timeout = 100,
	.phy = 1,
	.dle = 0,
	.mtu = 23,
	.dur_ms = 5000,
	.period_ms = 0,
	.passkey = 246810,
	.round = 'a',
	.iters = 6,
	.strict = 1,
};

static void parse_args(int argc, char *argv[])
{
	for (int i = 0; i < argc; i++) {
		char *eq = strchr(argv[i], '=');

		if (eq == NULL) {
			continue;
		}
		*eq = '\0';
		const char *k = argv[i];
		const char *v = eq + 1;
		const long n = strtol(v, NULL, 0);

		if (!strcmp(k, "ci")) {
			arg.ci = (uint16_t)n;
		} else if (!strcmp(k, "timeout")) {
			arg.timeout = (uint16_t)n;
		} else if (!strcmp(k, "phy")) {
			arg.phy = (int)n;
		} else if (!strcmp(k, "dle")) {
			arg.dle = (int)n;
		} else if (!strcmp(k, "mtu")) {
			arg.mtu = (int)n;
		} else if (!strcmp(k, "dur")) {
			arg.dur_ms = (int)n;
		} else if (!strcmp(k, "period")) {
			arg.period_ms = (int)n;
		} else if (!strcmp(k, "passkey")) {
			arg.passkey = (uint32_t)n;
		} else if (!strcmp(k, "round")) {
			arg.round = v[0];
		} else if (!strcmp(k, "iters")) {
			arg.iters = (int)n;
		} else if (!strcmp(k, "loss")) {
			arg.loss_ms = (uint32_t)n;
		} else if (!strcmp(k, "restore")) {
			arg.restore_ms = (uint32_t)n;
		} else if (!strcmp(k, "strict")) {
			arg.strict = (int)n;
		} else if (!strcmp(k, "print")) {
			arg.print = (int)n;
		} else if (!strcmp(k, "att")) {
			strncpy(arg.att, v, sizeof(arg.att) - 1U);
		} else if (!strcmp(k, "survive")) {
			arg.survive = (int)n;
		} else {
			TEST_FAIL("unknown option %s", k);
		}
	}
}

/* ---- connection state ---- */

static struct bt_conn *conn;
static K_SEM_DEFINE(sem_conn, 0, 1);
static K_SEM_DEFINE(sem_disc, 0, 1);
static K_SEM_DEFINE(sem_sec, 0, 1);
static K_SEM_DEFINE(sem_op, 0, 1);
static K_SEM_DEFINE(sem_phy, 0, 1);
static K_SEM_DEFINE(sem_dle, 0, 1);
static K_SEM_DEFINE(sem_notif, 0, 1);

static volatile uint8_t conn_err;
static volatile uint8_t disc_reason;
static volatile int sec_err;
static volatile bt_security_t sec_level;
static volatile int op_err;
static volatile int passkey_requests;
static volatile bool pairing_bonded;
static uint64_t t_scan;
static uint64_t t_connected;
static uint64_t t_disconnected;
static uint64_t t_sec;
static uint64_t t_op_done;

static const struct bt_uuid_128 mcs_uuid = BT_UUID_INIT_128(BT_UUID_128_ENCODE(
	BLE_MCS_UUID_W32(BLE_MCS_ID_SERVICE), BLE_MCS_UUID_W1, BLE_MCS_UUID_W2,
	BLE_MCS_UUID_W3, BLE_MCS_UUID_W48));

#define MCS_UUID(id)                                                                       \
	BT_UUID_INIT_128(BT_UUID_128_ENCODE(BLE_MCS_UUID_W32(id), BLE_MCS_UUID_W1,          \
					    BLE_MCS_UUID_W2, BLE_MCS_UUID_W3,               \
					    BLE_MCS_UUID_W48))

enum chr_idx { C_TELEM, C_CTL, C_NODE, C_IMAX, C_BW, C_B, C_STREAM, C_COUNT };

static const struct bt_uuid_128 chr_uuids[C_COUNT] = {
	MCS_UUID(BLE_MCS_ID_TELEMETRY), MCS_UUID(BLE_MCS_ID_CONTROL),
	MCS_UUID(BLE_MCS_ID_NODE_ID),   MCS_UUID(BLE_MCS_ID_I_MAX),
	MCS_UUID(BLE_MCS_ID_SPEED_BW),  MCS_UUID(BLE_MCS_ID_SP_WEIGHT),
	MCS_UUID(BLE_MCS_ID_STREAM),
};

static struct {
	uint16_t val;
	uint16_t ccc;
} chr[C_COUNT];

static const enum chr_idx param_chr[BLE_PARAM_COUNT] = {C_NODE, C_IMAX, C_BW, C_B};

static void connected(struct bt_conn *c, uint8_t err)
{
	conn_err = err;
	if (err != 0U) {
		if (conn != NULL) {
			bt_conn_unref(conn);
			conn = NULL;
		}
	} else {
		t_connected = NOW();
	}
	k_sem_give(&sem_conn);
}

static void disconnected(struct bt_conn *c, uint8_t reason)
{
	disc_reason = reason;
	t_disconnected = NOW();
	if (conn == c) {
		bt_conn_unref(conn);
		conn = NULL;
	}
	k_sem_give(&sem_disc);
}

static void security_changed(struct bt_conn *c, bt_security_t level, enum bt_security_err err)
{
	sec_level = level;
	sec_err = (int)err;
	t_sec = NOW();
	k_sem_give(&sem_sec);
}

static void le_phy_updated(struct bt_conn *c, struct bt_conn_le_phy_info *p)
{
	printk("PHY tx %u rx %u\n", p->tx_phy, p->rx_phy);
	k_sem_give(&sem_phy);
}

static void le_data_len_updated(struct bt_conn *c, struct bt_conn_le_data_len_info *d)
{
	printk("data length tx %u B rx %u B\n", d->tx_max_len, d->rx_max_len);
	k_sem_give(&sem_dle);
}

BT_CONN_CB_DEFINE(conn_cb) = {
	.connected = connected,
	.disconnected = disconnected,
	.security_changed = security_changed,
	.le_phy_updated = le_phy_updated,
	.le_data_len_updated = le_data_len_updated,
};

static uint32_t passkey_to_enter;

static void auth_passkey_entry(struct bt_conn *c)
{
	passkey_requests++;
	(void)bt_conn_auth_passkey_entry(c, passkey_to_enter);
}

static void auth_cancel(struct bt_conn *c)
{
	printk("pairing cancelled\n");
}

static const struct bt_conn_auth_cb auth_keyboard = {
	.passkey_entry = auth_passkey_entry,
	.cancel = auth_cancel,
};

static void pairing_complete(struct bt_conn *c, bool bonded)
{
	pairing_bonded = bonded;
}

static void pairing_failed(struct bt_conn *c, enum bt_security_err reason)
{
	printk("pairing failed: %d\n", reason);
}

static struct bt_conn_auth_info_cb auth_info = {
	.pairing_complete = pairing_complete,
	.pairing_failed = pairing_failed,
};

/* Keyboard-only (passkey entry) or no input/output (Just Works). */
static void use_keyboard(bool keyboard, uint32_t passkey)
{
	(void)bt_conn_auth_cb_register(NULL);
	passkey_to_enter = passkey;
	if (keyboard) {
		TEST_ASSERT(bt_conn_auth_cb_register(&auth_keyboard) == 0, "auth cb");
	}
}

static void ble_setup(void)
{
	TEST_ASSERT(bt_enable(NULL) == 0, "bt_enable");
	(void)settings_load();
	TEST_ASSERT(bt_conn_auth_info_cb_register(&auth_info) == 0, "auth info cb");
	use_keyboard(true, arg.passkey);
}

/* ---- scan and connect ---- */

static bool parse_ad(struct bt_data *data, void *user_data)
{
	bool *found = user_data;

	if (data->type == BT_DATA_UUID128_ALL && data->data_len >= 16U &&
	    memcmp(data->data, mcs_uuid.val, 16) == 0) {
		*found = true;
		return false;
	}
	return true;
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
			 struct net_buf_simple *ad)
{
	bool found = false;

	if (conn != NULL || type != BT_GAP_ADV_TYPE_ADV_IND) {
		return;
	}
	bt_data_parse(ad, parse_ad, &found);
	if (!found || bt_le_scan_stop() != 0) {
		return;
	}
	const int err = bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN,
					  BT_LE_CONN_PARAM(arg.ci, arg.ci, 0, arg.timeout), &conn);

	if (err != 0) {
		TEST_FAIL("bt_conn_le_create: %d", err);
	}
}

/* Continuous passive scan (window = interval = 60 ms) until the
 * peripheral is found, then connect. Retries a failed establishment.
 */
static int establish_retries;

static int connect_peripheral(uint32_t timeout_ms)
{
	const uint64_t deadline = NOW() + (uint64_t)timeout_ms * 1000U;
	struct bt_le_scan_param sp =
		BT_LE_SCAN_PARAM_INIT(BT_LE_SCAN_TYPE_PASSIVE, BT_LE_SCAN_OPT_NONE, 0x60, 0x60);

	t_scan = NOW();
	while (NOW() < deadline) {
		k_sem_reset(&sem_conn);
		const int err = bt_le_scan_start(&sp, device_found);

		if (err != 0 && err != -EALREADY) {
			return err;
		}
		if (k_sem_take(&sem_conn, K_MSEC((deadline - NOW()) / 1000U + 1U)) != 0) {
			(void)bt_le_scan_stop();
			return -ETIMEDOUT;
		}
		if (conn_err == 0U) {
			/* the link counts once it has survived its first 6
			 * intervals (otherwise: 0x3E, failed to establish)
			 */
			k_sem_reset(&sem_disc);
			if (k_sem_take(&sem_disc, K_MSEC(arg.ci * 10U + 10U)) != 0) {
				return 0;
			}
			printk("link dropped after connect 0x%02x, scanning again\n", disc_reason);
			establish_retries++;
			continue;
		}
		establish_retries++;
		printk("connection failed 0x%02x, scanning again\n", conn_err);
	}
	return -ETIMEDOUT;
}

static void disconnect_wait(void)
{
	if (conn == NULL) {
		return;
	}
	k_sem_reset(&sem_disc);
	(void)bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
	TEST_ASSERT(k_sem_take(&sem_disc, K_SECONDS(10)) == 0, "disconnect timeout");
}

static int set_security(bt_security_t level)
{
	k_sem_reset(&sem_sec);
	const uint64_t t0 = NOW();
	int err = bt_conn_set_security(conn, level);

	if (err != 0) {
		return err;
	}
	if (k_sem_take(&sem_sec, K_SECONDS(20)) != 0) {
		return -ETIMEDOUT;
	}
	t_sec -= t0; /* now a duration */
	return sec_err;
}

/* ---- GATT helpers ---- */

static uint16_t svc_start;
static uint16_t svc_end;
static int n_services;
static int n_mcs_chrc;
static struct bt_gatt_discover_params dp;

static uint8_t discover_cb(struct bt_conn *c, const struct bt_gatt_attr *attr,
			   struct bt_gatt_discover_params *p)
{
	if (attr == NULL) {
		op_err = 0;
		k_sem_give(&sem_op);
		return BT_GATT_ITER_STOP;
	}
	switch (p->type) {
	case BT_GATT_DISCOVER_PRIMARY: {
		const struct bt_gatt_service_val *sv = attr->user_data;

		n_services++;
		if (bt_uuid_cmp(sv->uuid, &mcs_uuid.uuid) == 0) {
			svc_start = attr->handle;
			svc_end = sv->end_handle;
		}
		break;
	}
	case BT_GATT_DISCOVER_CHARACTERISTIC: {
		const struct bt_gatt_chrc *ch = attr->user_data;

		n_mcs_chrc++;
		for (int i = 0; i < C_COUNT; i++) {
			if (bt_uuid_cmp(ch->uuid, &chr_uuids[i].uuid) == 0) {
				chr[i].val = ch->value_handle;
			}
		}
		break;
	}
	case BT_GATT_DISCOVER_DESCRIPTOR:
		if (bt_uuid_cmp(attr->uuid, BT_UUID_GATT_CCC) == 0) {
			int best = -1;

			for (int i = 0; i < C_COUNT; i++) {
				if (chr[i].val < attr->handle &&
				    (best < 0 || chr[i].val > chr[best].val)) {
					best = i;
				}
			}
			if (best >= 0) {
				chr[best].ccc = attr->handle;
			}
		}
		break;
	default:
		break;
	}
	return BT_GATT_ITER_CONTINUE;
}

static int discover_step(uint8_t type, uint16_t start, uint16_t end)
{
	dp = (struct bt_gatt_discover_params){
		.func = discover_cb,
		.start_handle = start,
		.end_handle = end,
		.type = type,
	};
	k_sem_reset(&sem_op);
	const int err = bt_gatt_discover(conn, &dp);

	if (err != 0) {
		return err;
	}
	return k_sem_take(&sem_op, K_SECONDS(30)) == 0 ? 0 : -ETIMEDOUT;
}

/* All primary services, then the Motor Service's characteristics and
 * descriptors. Returns the elapsed simulated time.
 */
static uint64_t discover_all(void)
{
	const uint64_t t0 = NOW();

	n_services = 0;
	n_mcs_chrc = 0;
	memset(chr, 0, sizeof(chr));
	svc_start = svc_end = 0U;
	TEST_ASSERT(discover_step(BT_GATT_DISCOVER_PRIMARY, 1, 0xffff) == 0, "primary");
	TEST_ASSERT(svc_start != 0U, "Motor Service not found");
	TEST_ASSERT(discover_step(BT_GATT_DISCOVER_CHARACTERISTIC, svc_start + 1, svc_end) == 0,
		    "chrc");
	TEST_ASSERT(discover_step(BT_GATT_DISCOVER_DESCRIPTOR, svc_start + 1, svc_end) == 0,
		    "desc");
	for (int i = 0; i < C_COUNT; i++) {
		TEST_ASSERT(chr[i].val != 0U, "characteristic %d missing", i);
	}
	TEST_ASSERT(chr[C_TELEM].ccc != 0U && chr[C_STREAM].ccc != 0U, "CCC missing");
	return NOW() - t0;
}

static uint8_t rd_buf[64];
static uint16_t rd_len;
static struct bt_gatt_read_params rp;

static uint8_t read_cb(struct bt_conn *c, uint8_t err, struct bt_gatt_read_params *p,
		       const void *data, uint16_t length)
{
	if (err != 0U || data == NULL) {
		op_err = err;
		k_sem_give(&sem_op);
		return BT_GATT_ITER_STOP;
	}
	const uint16_t n = MIN(length, (uint16_t)(sizeof(rd_buf) - 1U - rd_len));

	memcpy(&rd_buf[rd_len], data, n);
	rd_len += n;
	rd_buf[rd_len] = 0U;
	if (p->handle_count == 0U) {
		/* read by UUID: the first matching value is enough */
		op_err = 0;
		k_sem_give(&sem_op);
		return BT_GATT_ITER_STOP;
	}
	return BT_GATT_ITER_CONTINUE;
}

static int gatt_read(uint16_t handle)
{
	rp = (struct bt_gatt_read_params){
		.func = read_cb,
		.handle_count = 1,
		.single = {.handle = handle, .offset = 0},
	};
	rd_len = 0U;
	k_sem_reset(&sem_op);
	const int err = bt_gatt_read(conn, &rp);

	if (err != 0) {
		return err;
	}
	if (k_sem_take(&sem_op, K_SECONDS(35)) != 0) {
		return -ETIMEDOUT;
	}
	return op_err;
}

static int gatt_read_uuid(const struct bt_uuid *uuid)
{
	rp = (struct bt_gatt_read_params){
		.func = read_cb,
		.handle_count = 0,
		.by_uuid = {.uuid = uuid, .start_handle = 1, .end_handle = 0xffff},
	};
	rd_len = 0U;
	k_sem_reset(&sem_op);
	const int err = bt_gatt_read(conn, &rp);

	if (err != 0) {
		return err;
	}
	if (k_sem_take(&sem_op, K_SECONDS(35)) != 0) {
		return -ETIMEDOUT;
	}
	return op_err;
}

static struct bt_gatt_write_params wp;
static volatile bool write_done;

static void write_cb(struct bt_conn *c, uint8_t err, struct bt_gatt_write_params *p)
{
	op_err = err;
	t_op_done = NOW();
	write_done = true;
	k_sem_give(&sem_op);
}

static int gatt_write_start(uint16_t handle, const void *data, uint16_t len)
{
	wp = (struct bt_gatt_write_params){
		.func = write_cb,
		.handle = handle,
		.offset = 0,
		.data = data,
		.length = len,
	};
	write_done = false;
	k_sem_reset(&sem_op);
	return bt_gatt_write(conn, &wp);
}

/* Write with response; returns the ATT error (0 = success) or a negative
 * errno, and the request-to-response time in *lat_us.
 */
static int gatt_write(uint16_t handle, const void *data, uint16_t len, uint64_t *lat_us)
{
	const uint64_t t0 = NOW();
	const int err = gatt_write_start(handle, data, len);

	if (err != 0) {
		return err;
	}
	if (k_sem_take(&sem_op, K_SECONDS(35)) != 0) {
		return -ETIMEDOUT;
	}
	if (lat_us != NULL) {
		*lat_us = t_op_done - t0;
	}
	return op_err;
}

static int read_param(enum ble_param id, uint32_t *out)
{
	const int err = gatt_read(chr[param_chr[id]].val);

	if (err != 0) {
		return err;
	}
	*out = (rd_len == 1U) ? rd_buf[0] : sys_get_le16(rd_buf);
	return 0;
}

static int write_param(enum ble_param id, uint32_t v, uint64_t *lat_us)
{
	uint8_t b[2];

	sys_put_le16((uint16_t)v, b);
	return gatt_write(chr[param_chr[id]].val, b, (uint16_t)ble_param_size(id), lat_us);
}

static int ctl_write(const uint8_t *b, uint16_t len)
{
	return gatt_write(chr[C_CTL].val, b, len, NULL);
}

static int ctl_speed(int16_t drpm)
{
	uint8_t b[3] = {BLE_CTL_SET_SPEED};

	sys_put_le16((uint16_t)drpm, &b[1]);
	return ctl_write(b, sizeof(b));
}

static int ctl_period(uint16_t ms)
{
	uint8_t b[3] = {BLE_CTL_TELEM_PERIOD};

	sys_put_le16(ms, &b[1]);
	return ctl_write(b, sizeof(b));
}

static void sub_cb(struct bt_conn *c, uint8_t err, struct bt_gatt_subscribe_params *p)
{
	op_err = err;
	k_sem_give(&sem_op);
}

static void mtu_cb(struct bt_conn *c, uint8_t err, struct bt_gatt_exchange_params *p)
{
	op_err = err;
	k_sem_give(&sem_op);
}

static int subscribe(struct bt_gatt_subscribe_params *sp, enum chr_idx i,
		     bt_gatt_notify_func_t f)
{
	sp->notify = f;
	sp->subscribe = sub_cb;
	sp->value_handle = chr[i].val;
	sp->ccc_handle = chr[i].ccc;
	sp->value = BT_GATT_CCC_NOTIFY;
	k_sem_reset(&sem_op);
	const int err = bt_gatt_subscribe(conn, sp);

	if (err == -EALREADY) {
		return 0;
	}
	if (err != 0) {
		return err;
	}
	return k_sem_take(&sem_op, K_SECONDS(35)) == 0 ? op_err : -ETIMEDOUT;
}

static int unsubscribe(struct bt_gatt_subscribe_params *sp)
{
	k_sem_reset(&sem_op);
	const int err = bt_gatt_unsubscribe(conn, sp);

	if (err != 0) {
		return err;
	}
	return k_sem_take(&sem_op, K_SECONDS(35)) == 0 ? op_err : -ETIMEDOUT;
}

/* ---- telemetry statistics ---- */

/* telemetry "mode" values (enum mc_mode, lib/motorctl canproto.h) */
#define TLM_MODE_DISABLED 0U
#define TLM_MODE_SPEED 1U

#define MAX_LAT 16384
static uint32_t lat[MAX_LAT];

static struct {
	uint32_t n;
	uint32_t n_lat;
	bool have;
	uint16_t first;
	uint16_t last;
	uint32_t missing;      /* samples skipped in the sequence */
	uint16_t dropped_first;
	uint16_t dropped_last;
	uint32_t bad;
	uint64_t t_first;
	uint64_t t_last;
	struct ble_telem last_t;
	volatile bool signal; /* give sem_notif on the next one */
} tlm;

static struct bt_gatt_subscribe_params sub_telem;
static struct bt_gatt_subscribe_params sub_stream;

static void tlm_reset(void)
{
	memset((void *)&tlm, 0, sizeof(tlm));
}

static uint8_t telem_notify(struct bt_conn *c, struct bt_gatt_subscribe_params *p,
			    const void *data, uint16_t length)
{
	struct ble_telem t;

	if (data == NULL) {
		return BT_GATT_ITER_STOP;
	}
	if (ble_telem_decode(data, length, &t) != BLE_CODEC_OK) {
		tlm.bad++;
		return BT_GATT_ITER_CONTINUE;
	}
	const uint64_t now = NOW();

	if (tlm.have) {
		const uint16_t d = (uint16_t)(t.seq - tlm.last);

		if (d != 1U) {
			tlm.missing += (uint16_t)(d - 1U);
		}
	} else {
		tlm.have = true;
		tlm.first = t.seq;
		tlm.t_first = now;
		tlm.dropped_first = t.dropped;
	}
	tlm.last = t.seq;
	tlm.t_last = now;
	tlm.dropped_last = t.dropped;
	tlm.last_t = t;
	tlm.n++;
	if (tlm.n_lat < MAX_LAT) {
		lat[tlm.n_lat++] = (uint32_t)now - t.t_us;
	}
	if (arg.print) {
		printk("TLM t_us=%u seq=%u speed_drpm=%d current_ma=%d vm_mv=%u temp_cdeg=%d "
		       "faults=%u mode=%u lat_us=%u\n",
		       (uint32_t)now, t.seq, t.speed_drpm, t.current_ma, t.vm_mv, t.temp_cdeg,
		       t.faults, t.mode, (uint32_t)now - t.t_us);
	}
	if (tlm.signal) {
		tlm.signal = false;
		k_sem_give(&sem_notif);
	}
	return BT_GATT_ITER_CONTINUE;
}

static int cmp_u32(const void *a, const void *b)
{
	const uint32_t x = *(const uint32_t *)a;
	const uint32_t y = *(const uint32_t *)b;

	return (x > y) - (x < y);
}

static void print_latency(void)
{
	uint64_t sum = 0U;

	if (tlm.n_lat == 0U) {
		RESULT("latency_samples=0");
		return;
	}
	qsort(lat, tlm.n_lat, sizeof(lat[0]), cmp_u32);
	for (uint32_t i = 0; i < tlm.n_lat; i++) {
		sum += lat[i];
	}
	const uint32_t p50 = lat[tlm.n_lat / 2U];
	const uint32_t p99 = lat[MIN(tlm.n_lat - 1U, (tlm.n_lat * 99U) / 100U)];

	RESULT("latency_samples=%u latency_min_ms=" MS_FMT " latency_mean_ms=" MS_FMT
	       " latency_p50_ms=" MS_FMT " latency_p99_ms=" MS_FMT " latency_max_ms=" MS_FMT,
	       tlm.n_lat, MS_ARG(lat[0]), MS_ARG((uint32_t)(sum / tlm.n_lat)), MS_ARG(p50),
	       MS_ARG(p99), MS_ARG(lat[tlm.n_lat - 1U]));
}

/* ---- stream statistics ---- */

static struct {
	uint32_t pdus;
	uint64_t bytes;
	bool have;
	uint32_t last_seq;
	uint32_t missing;
	uint32_t bad;
	uint16_t len;
} st;

static uint8_t stream_notify(struct bt_conn *c, struct bt_gatt_subscribe_params *p,
			     const void *data, uint16_t length)
{
	if (data == NULL) {
		return BT_GATT_ITER_STOP;
	}
	const int64_t seq = ble_stream_check(data, length);

	if (seq < 0) {
		st.bad++;
		return BT_GATT_ITER_CONTINUE;
	}
	if (st.have && (uint32_t)seq != st.last_seq + 1U) {
		st.missing += (uint32_t)seq - st.last_seq - 1U;
	}
	st.have = true;
	st.last_seq = (uint32_t)seq;
	st.pdus++;
	st.bytes += length;
	st.len = length;
	return BT_GATT_ITER_CONTINUE;
}

/* ---- common sequences ---- */

static void wait_until_ms(uint32_t ms)
{
	const uint64_t t = (uint64_t)ms * 1000U;

	while (NOW() < t) {
		k_sleep(K_MSEC(1));
	}
}

static void connect_or_fail(void)
{
	const int err = connect_peripheral(20000);

	TEST_ASSERT(err == 0, "connect: %d", err);
}

static void pair_l4_or_fail(void)
{
	passkey_requests = 0;
	use_keyboard(true, arg.passkey);
	const int err = set_security(BT_SECURITY_L4);

	TEST_ASSERT(err == 0 && sec_level == BT_SECURITY_L4, "pairing: err %d level %d", err,
		    sec_level);
}

static void conn_info_result(void)
{
	struct bt_conn_info info;

	(void)bt_conn_get_info(conn, &info);
	RESULT("interval_us=%u latency=%u supervision_timeout_ms=%u att_mtu=%u tx_phy=%u "
	       "rx_phy=%u tx_max_len=%u rx_max_len=%u",
	       info.le.interval_us, info.le.latency, info.le.timeout * 10U, bt_gatt_get_mtu(conn),
	       info.le.phy->tx_phy, info.le.phy->rx_phy, info.le.data_len->tx_max_len,
	       info.le.data_len->rx_max_len);
}

static void finish(void)
{
	RESULT("checks=%d failed=%d", checks, failures);
	if (failures != 0) {
		TEST_FAIL("%d of %d checks failed", failures, checks);
	}
	TEST_PASS_AND_EXIT("%d checks", checks);
}

/* ---- tests ---- */

static void test_connect_pair(void)
{
	test_name = "connect_pair";
	ble_setup();
	wait_until_ms(1000);

	connect_or_fail();
	RESULT("connect_ms=" MS_FMT, MS_ARG(t_connected - t_scan));
	conn_info_result();

	const uint64_t t_disc = discover_all();

	RESULT("discovery_ms=" MS_FMT " services=%d mcs_characteristics=%d mcs_handles=%u",
	       MS_ARG(t_disc), n_services, n_mcs_chrc, svc_end - svc_start + 1U);
	CHECK("discover_motor_service", n_mcs_chrc == C_COUNT, "chars=%d", n_mcs_chrc);

	int e = gatt_read_uuid(BT_UUID_DIS_MANUFACTURER_NAME);

	CHECK("dis_manufacturer", e == 0 && strcmp((char *)rd_buf, "polagoni-m") == 0,
	      "value=\"%s\"", rd_buf);
	e = gatt_read_uuid(BT_UUID_DIS_MODEL_NUMBER);
	CHECK("dis_model", e == 0 && rd_len > 0U, "value=\"%s\"", rd_buf);
	e = gatt_read_uuid(BT_UUID_DIS_FIRMWARE_REVISION);
	CHECK("dis_fw_rev", e == 0 && strcmp((char *)rd_buf, "0.1.0") == 0, "value=\"%s\"",
	      rd_buf);

	/* reads are open before pairing */
	struct ble_telem t = {0};
	const int rerr = gatt_read(chr[C_TELEM].val);
	const int derr = ble_telem_decode(rd_buf, rd_len, &t);

	CHECK("read_telemetry_unpaired", rerr == 0 && derr == BLE_CODEC_OK,
	      "err=%d len=%u state=%u vm_mv=%u temp_cdeg=%d", rerr, rd_len, t.state, t.vm_mv,
	      t.temp_cdeg);

	passkey_requests = 0;
	const int err = set_security(BT_SECURITY_L4);
	struct bt_conn_info info;

	(void)bt_conn_get_info(conn, &info);
	CHECK("pair_lesc_passkey", err == 0 && sec_level == BT_SECURITY_L4, "err=%d level=%d",
	      err, sec_level);
	CHECK("lesc_flag", (info.security.flags & BT_SECURITY_FLAG_SC) != 0U, "flags=0x%x",
	      info.security.flags);
	CHECK("passkey_entered_once", passkey_requests == 1, "requests=%d", passkey_requests);
	CHECK("bonded", pairing_bonded, "bonded=%d", pairing_bonded);
	RESULT("pairing_ms=" MS_FMT " security_level=%d lesc=%d enc_key_size=%u bonded=%d",
	       MS_ARG(t_sec), sec_level, (info.security.flags & BT_SECURITY_FLAG_SC) != 0U,
	       info.security.enc_key_size, pairing_bonded);
	finish();
}

struct param_case {
	const char *name;
	enum ble_param id;
	uint32_t value;
	int expect; /* ATT error */
};

static void test_params(void)
{
	static const uint32_t defaults[BLE_PARAM_COUNT] = {1, 1500, 1000, 500};
	static const uint32_t target[BLE_PARAM_COUNT] = {5, 1200, 800, 600};
	static const char *const pname[BLE_PARAM_COUNT] = {"node_id", "i_max_ma",
							     "speed_bw_chz", "sp_weight_milli"};
	static const struct param_case cases[] = {
		{"i_max_min_100", BLE_PARAM_I_MAX, 100, 0},
		{"i_max_max_1500", BLE_PARAM_I_MAX, 1500, 0},
		{"i_max_99", BLE_PARAM_I_MAX, 99, BT_ATT_ERR_OUT_OF_RANGE},
		{"i_max_1501", BLE_PARAM_I_MAX, 1501, BT_ATT_ERR_OUT_OF_RANGE},
		{"i_max_0", BLE_PARAM_I_MAX, 0, BT_ATT_ERR_OUT_OF_RANGE},
		{"i_max_65535", BLE_PARAM_I_MAX, 65535, BT_ATT_ERR_OUT_OF_RANGE},
		{"speed_bw_min_200", BLE_PARAM_SPEED_BW, 200, 0},
		{"speed_bw_max_1500", BLE_PARAM_SPEED_BW, 1500, 0},
		{"speed_bw_199", BLE_PARAM_SPEED_BW, 199, BT_ATT_ERR_OUT_OF_RANGE},
		{"speed_bw_1501", BLE_PARAM_SPEED_BW, 1501, BT_ATT_ERR_OUT_OF_RANGE},
		{"sp_weight_min_0", BLE_PARAM_SP_WEIGHT, 0, 0},
		{"sp_weight_max_1000", BLE_PARAM_SP_WEIGHT, 1000, 0},
		{"sp_weight_1001", BLE_PARAM_SP_WEIGHT, 1001, BT_ATT_ERR_OUT_OF_RANGE},
		{"node_min_1", BLE_PARAM_NODE_ID, 1, 0},
		{"node_max_127", BLE_PARAM_NODE_ID, 127, 0},
		{"node_0", BLE_PARAM_NODE_ID, 0, BT_ATT_ERR_OUT_OF_RANGE},
		{"node_128", BLE_PARAM_NODE_ID, 128, BT_ATT_ERR_OUT_OF_RANGE},
		{"node_255", BLE_PARAM_NODE_ID, 255, BT_ATT_ERR_OUT_OF_RANGE},
	};
	uint32_t v;
	uint64_t lat_us = 0U;
	uint64_t lat_sum = 0U;
	uint64_t lat_max = 0U;
	int n_lat = 0;

	test_name = "params";
	ble_setup();
	wait_until_ms(1000);
	connect_or_fail();
	(void)discover_all();
	pair_l4_or_fail();

	for (int i = 0; i < BLE_PARAM_COUNT; i++) {
		const int err = read_param(i, &v);

		CHECK("read_default", err == 0 && v == defaults[i], "%s=%u err=%d", pname[i], v,
		      err);
	}
	for (int i = 0; i < BLE_PARAM_COUNT; i++) {
		const int err = write_param(i, target[i], &lat_us);

		CHECK("write_valid", err == 0, "%s=%u err=0x%02x write_ms=" MS_FMT, pname[i],
		      target[i], err, MS_ARG(lat_us));
		if (err == 0) {
			lat_sum += lat_us;
			lat_max = MAX(lat_max, lat_us);
			n_lat++;
		}
	}
	for (int i = 0; i < BLE_PARAM_COUNT; i++) {
		const int err = read_param(i, &v);

		CHECK("read_back", err == 0 && v == target[i], "%s=%u expected=%u", pname[i], v,
		      target[i]);
	}

	/* boundaries and rejections; the stored value must not change on a reject */
	for (size_t k = 0; k < ARRAY_SIZE(cases); k++) {
		const struct param_case *pc = &cases[k];
		uint32_t before = 0U;

		(void)read_param(pc->id, &before);
		const int err = write_param(pc->id, pc->value, &lat_us);
		const int rerr = read_param(pc->id, &v);
		const uint32_t want = (pc->expect == 0) ? pc->value : before;

		CHECK(pc->name, err == pc->expect && rerr == 0 && v == want,
		      "att_err=0x%02x expected=0x%02x stored=%u", err, pc->expect, v);
		if (err == 0) {
			lat_sum += lat_us;
			lat_max = MAX(lat_max, lat_us);
			n_lat++;
		}
	}

	/* wrong lengths */
	{
		const uint8_t three[3] = {0xb0, 0x04, 0x00};
		const uint8_t two[2] = {5, 0};
		int err = gatt_write(chr[C_IMAX].val, three, 1, NULL);

		CHECK("i_max_len_1", err == BT_ATT_ERR_INVALID_ATTRIBUTE_LEN, "att_err=0x%02x",
		      err);
		err = gatt_write(chr[C_IMAX].val, three, 3, NULL);
		CHECK("i_max_len_3", err == BT_ATT_ERR_INVALID_ATTRIBUTE_LEN, "att_err=0x%02x",
		      err);
		err = gatt_write(chr[C_NODE].val, two, 2, NULL);
		CHECK("node_len_2", err == BT_ATT_ERR_INVALID_ATTRIBUTE_LEN, "att_err=0x%02x",
		      err);
	}

	/* control point */
	{
		const uint8_t unknown[1] = {0x7f};
		const uint8_t speed_short[2] = {BLE_CTL_SET_SPEED, 0};
		const uint8_t stop[1] = {BLE_CTL_STOP};
		int err;

		err = ctl_write(unknown, 1);
		CHECK("ctl_unknown_opcode", err == 0x80, "att_err=0x%02x", err);
		err = ctl_speed(2500);
		CHECK("ctl_speed_250rpm_rejected", err == BT_ATT_ERR_OUT_OF_RANGE,
		      "att_err=0x%02x", err);
		err = ctl_write(speed_short, 2);
		CHECK("ctl_speed_short", err == BT_ATT_ERR_INVALID_ATTRIBUTE_LEN,
		      "att_err=0x%02x", err);
		err = ctl_period(5);
		CHECK("ctl_period_5ms_rejected", err == BT_ATT_ERR_OUT_OF_RANGE, "att_err=0x%02x",
		      err);
		err = ctl_period(2000);
		CHECK("ctl_period_2000ms_rejected", err == BT_ATT_ERR_OUT_OF_RANGE,
		      "att_err=0x%02x", err);
		err = ctl_period(20);
		CHECK("ctl_period_20ms", err == 0, "att_err=0x%02x", err);
		err = ctl_speed(600);
		CHECK("ctl_speed_60rpm", err == 0, "att_err=0x%02x", err);
		err = ctl_write(stop, 1);
		CHECK("ctl_stop", err == 0, "att_err=0x%02x", err);
	}

	RESULT("param_writes=%d write_rsp_mean_ms=" MS_FMT " write_rsp_max_ms=" MS_FMT, n_lat,
	       MS_ARG(n_lat ? lat_sum / (uint64_t)n_lat : 0U), MS_ARG(lat_max));
	conn_info_result();
	finish();
}

/* Two simulations with the same flash files: round a pairs (bond) and
 * writes; round b reconnects after the "reset", re-encrypts with the
 * stored keys and reads the values back.
 */
static void test_persist(void)
{
	static const uint32_t val[BLE_PARAM_COUNT] = {9, 1100, 650, 400};
	uint32_t v = 0U;

	test_name = arg.round == 'a' ? "persist_a" : "persist_b";
	ble_setup();
	wait_until_ms(1000);
	connect_or_fail();
	(void)discover_all();

	if (arg.round == 'a') {
		pair_l4_or_fail();
		CHECK("bonded", pairing_bonded, "");
		for (int i = 0; i < BLE_PARAM_COUNT; i++) {
			const int err = write_param(i, val[i], NULL);

			CHECK("write", err == 0, "param=%d value=%u err=0x%02x", i, val[i], err);
		}
		disconnect_wait();
	} else {
		passkey_requests = 0;
		const int err = set_security(BT_SECURITY_L4);

		CHECK("reencrypt_with_bond", err == 0 && sec_level == BT_SECURITY_L4,
		      "err=%d level=%d", err, sec_level);
		CHECK("no_passkey_needed", passkey_requests == 0, "requests=%d",
		      passkey_requests);
		RESULT("reencrypt_ms=" MS_FMT, MS_ARG(t_sec));
		for (int i = 0; i < BLE_PARAM_COUNT; i++) {
			const int rerr = read_param(i, &v);

			CHECK("value_after_reset", rerr == 0 && v == val[i],
			      "param=%d value=%u expected=%u", i, v, val[i]);
		}
		/* authenticated writes still accepted with the restored keys */
		const int werr = write_param(BLE_PARAM_I_MAX, 1000, NULL);

		CHECK("write_after_reset", werr == 0, "att_err=0x%02x", werr);
	}
	finish();
}

static void test_unauth(void)
{
	uint32_t v = 0U;
	int err;

	test_name = "unauth";
	ble_setup();
	wait_until_ms(1000);
	connect_or_fail();
	(void)discover_all();

	/* 1: no security at all */
	err = write_param(BLE_PARAM_I_MAX, 1200, NULL);
	CHECK("plain_param_write_rejected", err == BT_ATT_ERR_AUTHENTICATION, "att_err=0x%02x",
	      err);
	err = ctl_speed(600);
	CHECK("plain_control_write_rejected", err == BT_ATT_ERR_AUTHENTICATION,
	      "att_err=0x%02x", err);
	err = read_param(BLE_PARAM_I_MAX, &v);
	CHECK("plain_read_allowed", err == 0 && v == 1500, "att_err=0x%02x value=%u", err, v);
	tlm_reset();
	tlm.signal = true;
	k_sem_reset(&sem_notif);
	err = subscribe(&sub_telem, C_TELEM, telem_notify);
	const int nerr = k_sem_take(&sem_notif, K_SECONDS(2));

	CHECK("plain_subscribe_allowed", err == 0 && nerr == 0, "err=%d", err);
	(void)unsubscribe(&sub_telem);

	/* 2: Just Works (encrypted, not authenticated), no bonding */
	bt_set_bondable(false);
	use_keyboard(false, 0);
	err = set_security(BT_SECURITY_L2);
	CHECK("just_works_pairing", err == 0 && sec_level == BT_SECURITY_L2, "err=%d level=%d",
	      err, sec_level);
	err = write_param(BLE_PARAM_I_MAX, 1200, NULL);
	CHECK("just_works_param_write_rejected", err == BT_ATT_ERR_AUTHENTICATION,
	      "att_err=0x%02x", err);
	err = ctl_speed(600);
	CHECK("just_works_control_write_rejected", err == BT_ATT_ERR_AUTHENTICATION,
	      "att_err=0x%02x", err);
	disconnect_wait();

	/* 3: passkey entry with a wrong passkey */
	connect_or_fail();
	use_keyboard(true, (arg.passkey + 1U) % 1000000U);
	err = set_security(BT_SECURITY_L4);
	CHECK("wrong_passkey_pairing_fails", err != 0, "security_err=%d", err);
	RESULT("wrong_passkey_security_err=%d", err);
	if (conn != NULL) {
		err = write_param(BLE_PARAM_I_MAX, 1200, NULL);
		CHECK("wrong_passkey_param_write_rejected", err == BT_ATT_ERR_AUTHENTICATION,
		      "att_err=0x%02x", err);
		disconnect_wait();
	}

	/* 4: the right passkey opens the gate */
	connect_or_fail();
	bt_set_bondable(true);
	pair_l4_or_fail();
	err = write_param(BLE_PARAM_I_MAX, 1200, NULL);
	CHECK("authenticated_param_write_accepted", err == 0, "att_err=0x%02x", err);
	err = read_param(BLE_PARAM_I_MAX, &v);
	CHECK("authenticated_value_stored", err == 0 && v == 1200, "value=%u", v);
	finish();
}

static void test_telemetry(void)
{
	test_name = "telemetry";
	ble_setup();
	wait_until_ms(1000);
	connect_or_fail();
	(void)discover_all();
	pair_l4_or_fail();
	if (arg.period_ms != 0) {
		const int err = ctl_period((uint16_t)arg.period_ms);

		CHECK("set_period", err == 0, "period_ms=%d", arg.period_ms);
	}
	const int period = arg.period_ms ? arg.period_ms : 20;

	tlm_reset();
	const int serr = subscribe(&sub_telem, C_TELEM, telem_notify);

	CHECK("subscribe", serr == 0, "err=%d", serr);
	k_sleep(K_MSEC(200));
	tlm_reset();

	const uint64_t t_cmd = NOW();
	const int cerr = ctl_speed(1200);

	CHECK("speed_command_120rpm", cerr == 0, "att_err=0x%02x", cerr);
	const uint64_t t0 = NOW();
	uint64_t t_90 = 0U;

	while (NOW() - t0 < (uint64_t)arg.dur_ms * 1000U) {
		k_sleep(K_MSEC(10));
		if (t_90 == 0U && tlm.have && tlm.last_t.speed_drpm >= 1080) {
			t_90 = tlm.t_last;
		}
		if (conn == NULL) {
			break;
		}
	}
	CHECK("link_held", conn != NULL, "disconnect reason 0x%02x", disc_reason);
	const uint32_t n = tlm.n;
	const uint64_t window = tlm.t_last - tlm.t_first;
	const uint32_t produced = (uint16_t)(tlm.last - tlm.first) + 1U;
	const uint32_t dropped = (uint16_t)(tlm.dropped_last - tlm.dropped_first);
	/* rate in mHz over the receive window */
	const uint32_t rate_mhz =
		window ? (uint32_t)((uint64_t)(n - 1U) * 1000000000ULL / window) : 0U;

	if (conn != NULL) {
		const uint8_t stop[1] = {BLE_CTL_STOP};

		conn_info_result();
		(void)unsubscribe(&sub_telem);
		(void)ctl_write(stop, 1);
	}
	RESULT("period_ms=%d att_db=%s duration_ms=%d received=%u produced=%u missing=%u "
	       "dropped_at_source=%u bad=%u rate_hz=%u.%03u establish_retries=%d",
	       period, arg.att[0] ? arg.att : "-", arg.dur_ms, n, produced, tlm.missing, dropped, tlm.bad,
	       rate_mhz / 1000U, rate_mhz % 1000U, establish_retries);
	print_latency();
	RESULT("speed_final_drpm=%d current_final_ma=%d vm_mv=%u temp_cdeg=%d faults=%u "
	       "t90_after_command_ms=" MS_FMT,
	       tlm.last_t.speed_drpm, tlm.last_t.current_ma, tlm.last_t.vm_mv,
	       tlm.last_t.temp_cdeg, tlm.last_t.faults, MS_ARG(t_90 ? t_90 - t_cmd : 0U));

	CHECK("notifications_received", n > 0U, "n=%u", n);
	CHECK("no_corrupt_pdu", tlm.bad == 0U, "bad=%u", tlm.bad);
	/* every sequence gap is a sample the firmware counted as not sent:
	 * nothing is lost on the link itself
	 */
	CHECK("gaps_accounted_for", tlm.missing == dropped, "missing=%u dropped=%u", tlm.missing,
	      dropped);
	if (arg.strict) {
		CHECK("no_missing_samples", tlm.missing == 0U, "missing=%u", tlm.missing);
		CHECK("speed_reached_120rpm", t_90 != 0U, "");
	}
	finish();
}

static void test_throughput(void)
{
	int err;

	test_name = "throughput";
	ble_setup();
	wait_until_ms(1000);
	connect_or_fail();
	if (arg.mtu > 23) {
		static struct bt_gatt_exchange_params xp;

		xp.func = mtu_cb;
		k_sem_reset(&sem_op);
		err = bt_gatt_exchange_mtu(conn, &xp);
		const int w = (err == 0) ? k_sem_take(&sem_op, K_SECONDS(5)) : err;

		CHECK("mtu_exchange", err == 0 && w == 0 && op_err == 0, "err=%d", err);
	}
	if (arg.dle) {
		k_sem_reset(&sem_dle);
		err = bt_conn_le_data_len_update(conn, BT_LE_DATA_LEN_PARAM_MAX);
		const int w = (err == 0) ? k_sem_take(&sem_dle, K_SECONDS(5)) : err;

		CHECK("data_length_update", err == 0 && w == 0, "err=%d", err);
	}
	if (arg.phy == 2) {
		k_sem_reset(&sem_phy);
		err = bt_conn_le_phy_update(conn, BT_CONN_LE_PHY_PARAM_2M);
		const int w = (err == 0) ? k_sem_take(&sem_phy, K_SECONDS(5)) : err;

		CHECK("phy_2m", err == 0 && w == 0, "err=%d", err);
	}
	(void)discover_all();
	conn_info_result();

	memset(&st, 0, sizeof(st));
	err = subscribe(&sub_stream, C_STREAM, stream_notify);
	CHECK("subscribe_stream", err == 0, "err=%d", err);
	k_sleep(K_MSEC(1000)); /* warm-up */
	const uint32_t p0 = st.pdus;
	const uint64_t b0 = st.bytes;
	const uint64_t t0 = NOW();

	k_sleep(K_MSEC(arg.dur_ms));
	const uint32_t p1 = st.pdus;
	const uint64_t b1 = st.bytes;
	const uint64_t t1 = NOW();

	(void)unsubscribe(&sub_stream);
	const uint64_t dt = t1 - t0;
	const uint64_t bps = (b1 - b0) * 8U * 1000000U / dt;
	const uint32_t pdu_rate_mhz = (uint32_t)((uint64_t)(p1 - p0) * 1000000000ULL / dt);

	RESULT("phy=%d dle=%d mtu_req=%d ci_units=%u payload_bytes=%u window_ms=" MS_FMT
	       " pdus=%u bytes=%u throughput_bps=%u notifications_per_s=%u.%03u missing=%u "
	       "bad=%u",
	       arg.phy, arg.dle, arg.mtu, arg.ci, st.len, MS_ARG(dt), p1 - p0,
	       (uint32_t)(b1 - b0), (uint32_t)bps, pdu_rate_mhz / 1000U, pdu_rate_mhz % 1000U,
	       st.missing, st.bad);
	CHECK("stream_data", p1 > p0, "pdus=%u", p1 - p0);
	CHECK("stream_in_order", st.missing == 0U, "missing=%u", st.missing);
	CHECK("stream_pattern", st.bad == 0U, "bad=%u", st.bad);
	finish();
}

/* The channel model cuts the link at loss_ms and restores it at
 * restore_ms (the test script writes the attenuation file).
 */
/* Outage shorter than the supervision timeout: the link must hold and
 * notifications resume after restore_ms; samples produced meanwhile are
 * either delivered late or counted as dropped by the firmware.
 */
static void linkloss_survive(void)
{
	k_sem_reset(&sem_disc);
	wait_until_ms(arg.restore_ms - 1U);
	const uint64_t restore_us = (uint64_t)arg.restore_ms * 1000U;
	const uint64_t t_before = tlm.t_last;

	tlm.signal = true;
	k_sem_reset(&sem_notif);
	const int nerr = k_sem_take(&sem_notif, K_SECONDS(5));
	const uint64_t t_resume = tlm.t_last;

	k_sleep(K_MSEC(1000));
	const uint32_t produced = (uint16_t)(tlm.last - tlm.first) + 1U;
	const uint32_t dropped = (uint16_t)(tlm.dropped_last - tlm.dropped_first);

	CHECK("link_held", conn != NULL, "reason=0x%02x", disc_reason);
	CHECK("notifications_resumed", nerr == 0 && t_resume > restore_us, "");
	CHECK("gaps_accounted_for", tlm.missing == dropped, "missing=%u dropped=%u",
	      tlm.missing, dropped);
	/* the link was never lost, so the BLE speed command stays in effect */
	CHECK("speed_command_kept", tlm.last_t.mode == TLM_MODE_SPEED, "mode=%u",
	      tlm.last_t.mode);
	RESULT("supervision_timeout_ms=%u loss_at_ms=%u restore_at_ms=%u "
	       "last_notification_before_ms=" MS_FMT " notifications_after_restore_ms=" MS_FMT
	       " notification_gap_ms=" MS_FMT " received=%u produced=%u missing=%u "
	       "dropped_at_source=%u",
	       arg.timeout * 10U, arg.loss_ms, arg.restore_ms, MS_ARG(t_before),
	       MS_ARG(t_resume - restore_us), MS_ARG(t_resume - t_before), tlm.n, produced,
	       tlm.missing, dropped);
	finish();
}

static void test_linkloss(void)
{
	test_name = "linkloss";
	ble_setup();
	wait_until_ms(1000);
	connect_or_fail();
	(void)discover_all();
	pair_l4_or_fail();
	tlm_reset();
	const int serr0 = subscribe(&sub_telem, C_TELEM, telem_notify);

	CHECK("subscribe", serr0 == 0, "err=%d", serr0);
	const int cerr0 = ctl_speed(600);

	CHECK("speed_command_60rpm", cerr0 == 0, "att_err=0x%02x", cerr0);

	if (arg.survive) {
		linkloss_survive();
		return;
	}
	k_sem_reset(&sem_disc);
	const int derr = k_sem_take(&sem_disc, K_MSEC(arg.restore_ms + 10000U));
	const uint64_t loss_us = (uint64_t)arg.loss_ms * 1000U;
	const uint64_t restore_us = (uint64_t)arg.restore_ms * 1000U;

	CHECK("link_lost", derr == 0, "");
	CHECK("supervision_timeout_reason", disc_reason == BT_HCI_ERR_CONN_TIMEOUT,
	      "reason=0x%02x", disc_reason);
	const uint64_t t_last_rx = tlm.t_last;

	RESULT("supervision_timeout_ms=%u loss_at_ms=%u last_notification_ms=" MS_FMT
	       " disconnect_ms=" MS_FMT " detect_after_loss_ms=" MS_FMT,
	       arg.timeout * 10U, arg.loss_ms, MS_ARG(t_last_rx), MS_ARG(t_disconnected),
	       MS_ARG(t_disconnected - loss_us));

	/* scan straight away; the peripheral is unreachable until restore_ms */
	const int cerr = connect_peripheral(arg.restore_ms + 20000U);

	CHECK("reconnected", cerr == 0, "err=%d", cerr);
	TEST_ASSERT(cerr == 0, "no reconnection");
	const uint64_t t_reconn = t_connected;

	passkey_requests = 0;
	tlm.signal = true;
	k_sem_reset(&sem_notif);
	const int serr = set_security(BT_SECURITY_L4);

	CHECK("reencrypted_with_bond", serr == 0 && passkey_requests == 0, "err=%d requests=%d",
	      serr, passkey_requests);
	const int nerr = k_sem_take(&sem_notif, K_SECONDS(5));

	CHECK("notifications_resumed", nerr == 0, "");
	const uint64_t t_resume = tlm.t_last;

	/* the firmware coasted when the supervision timeout dropped the link */
	CHECK("coast_after_link_loss", nerr == 0 && tlm.last_t.mode == TLM_MODE_DISABLED,
	      "mode=%u", tlm.last_t.mode);

	RESULT("restore_at_ms=%u reconnect_after_restore_ms=" MS_FMT " reencrypt_ms=" MS_FMT
	       " notifications_after_restore_ms=" MS_FMT " notification_gap_ms=" MS_FMT,
	       arg.restore_ms, MS_ARG(t_reconn - restore_us), MS_ARG(t_sec),
	       MS_ARG(t_resume - restore_us), MS_ARG(t_resume - t_last_rx));
	finish();
}

/* Disconnect while a parameter write is in flight; after reconnecting
 * the stored value must be either the old or the new one, and a write
 * that was acknowledged must have been applied.
 */
static void test_write_disc(void)
{
	static const uint32_t delay_us[] = {0, 2000, 5000, 10000, 20000, 40000};
	uint32_t prev = 0U;
	uint32_t v = 0U;

	test_name = "write_disc";
	ble_setup();
	wait_until_ms(1000);
	connect_or_fail();
	(void)discover_all();
	pair_l4_or_fail();
	TEST_ASSERT(read_param(BLE_PARAM_I_MAX, &prev) == 0, "read");

	int applied = 0;
	const int iters = MIN(arg.iters, (int)ARRAY_SIZE(delay_us));

	for (int k = 0; k < iters; k++) {
		const uint32_t nv = 1000U + 50U * (uint32_t)(k + 1);
		uint8_t b[2];

		sys_put_le16((uint16_t)nv, b);
		const uint64_t t0 = NOW();

		TEST_ASSERT(gatt_write_start(chr[C_IMAX].val, b, 2) == 0, "write start");
		if (delay_us[k] != 0U) {
			k_sleep(K_USEC(delay_us[k]));
		}
		const bool acked_before = write_done && op_err == 0;

		disconnect_wait();
		const bool acked = acked_before || (write_done && op_err == 0);

		connect_or_fail();
		const int serr = set_security(BT_SECURITY_L4);

		TEST_ASSERT(serr == 0, "re-encrypt %d", serr);
		const int rerr = read_param(BLE_PARAM_I_MAX, &v);
		const bool consistent = rerr == 0 && (v == prev || v == nv);

		CHECK("old_or_new", consistent, "iter=%d delay_us=%u stored=%u old=%u new=%u", k,
		      delay_us[k], v, prev, nv);
		if (acked) {
			CHECK("acked_write_applied", v == nv, "iter=%d", k);
		}
		RESULT("iter=%d disconnect_after_us=%u write_acked=%d outcome=%s cycle_ms=" MS_FMT,
		       k, delay_us[k], acked, v == nv ? "applied" : "not_applied",
		       MS_ARG(NOW() - t0));
		applied += (v == nv);
		prev = v;
	}
	RESULT("iterations=%d applied=%d", iters, applied);
	finish();
}

static void args_cb(int argc, char *argv[])
{
	parse_args(argc, argv);
}

static const struct bst_test_instance tests[] = {
	{.test_id = "connect_pair", .test_descr = "connection, discovery, DIS, LESC pairing",
	 .test_args_f = args_cb, .test_main_f = test_connect_pair},
	{.test_id = "params", .test_descr = "parameter round trip, range and length checks",
	 .test_args_f = args_cb, .test_main_f = test_params},
	{.test_id = "persist", .test_descr = "parameters and bond across a reset (round=a|b)",
	 .test_args_f = args_cb, .test_main_f = test_persist},
	{.test_id = "unauth", .test_descr = "writes rejected without an authenticated link",
	 .test_args_f = args_cb, .test_main_f = test_unauth},
	{.test_id = "telemetry", .test_descr = "notification rate, latency, gaps",
	 .test_args_f = args_cb, .test_main_f = test_telemetry},
	{.test_id = "throughput", .test_descr = "stream throughput for PHY/DLE/MTU/interval",
	 .test_args_f = args_cb, .test_main_f = test_throughput},
	{.test_id = "linkloss", .test_descr = "supervision timeout and reconnect",
	 .test_args_f = args_cb, .test_main_f = test_linkloss},
	{.test_id = "write_disc", .test_descr = "disconnect during a parameter write",
	 .test_args_f = args_cb, .test_main_f = test_write_disc},
	BSTEST_END_MARKER,
};

static struct bst_test_list *install(struct bst_test_list *t)
{
	return bst_add_tests(t, tests);
}

bst_test_install_t test_installers[] = {install, NULL};

int main(void)
{
	bst_main();
	return 0;
}
