/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

#include "evlog_fa.h"
#include "motor.h"
#include "storage.h"

LOG_MODULE_REGISTER(storage, LOG_LEVEL_INF);

#define EVLOG_AREA PARTITION_ID(evlog_partition)

#define MONITOR_STACK 2048
#define MONITOR_PERIOD_MS 10

K_THREAD_STACK_DEFINE(monitor_stack, MONITOR_STACK);
static struct k_thread monitor_thread;

static K_MUTEX_DEFINE(lock);
static struct evlog_fa fa_ctx;
static struct evlog ev_log;
static bool log_ok;

static struct motor_params params;
static bool params_from_flash;
static enum storage_params_src params_src;
static int settings_err;

/* ---- parameters ---- */

/* On-flash blob: version and size first, so a layout change is detected
 * and the defaults are used instead of misreading old data. NVS checks
 * its own entry headers but not the data (CONFIG_NVS_DATA_CRC is off), so
 * the blob carries a CRC-32 (IEEE) over all bytes before it: a bit error
 * that leaves a value inside its range is still caught.
 */
struct params_blob {
	uint16_t version;
	uint16_t size;
	uint8_t node_id;
	uint8_t reserved[3];
	float i_max;
	float speed_bw_hz;
	float speed_sp_weight;
	uint32_t crc;
} __packed;

BUILD_ASSERT(sizeof(struct params_blob) == STORAGE_PARAMS_BLOB_SIZE);

static uint32_t blob_crc(const struct params_blob *b)
{
	return crc32_ieee((const uint8_t *)b, offsetof(struct params_blob, crc));
}

void storage_params_default(struct motor_params *p)
{
	struct mc_ctrl_cfg cfg;

	mc_ctrl_default_cfg(&cfg);
	p->node_id = CONFIG_MOTOR_NODE_ID;
	p->i_max = cfg.i_max;
	p->speed_bw_hz = cfg.speed_bw_hz;
	p->speed_sp_weight = cfg.speed_sp_weight;
}

bool storage_params_valid(const struct motor_params *p)
{
	return p->node_id >= 1U && p->node_id <= 127U && isfinite(p->i_max) &&
	       p->i_max >= 0.1f && p->i_max <= 1.5f && isfinite(p->speed_bw_hz) &&
	       p->speed_bw_hz >= 2.0f && p->speed_bw_hz <= 15.0f &&
	       isfinite(p->speed_sp_weight) && p->speed_sp_weight >= 0.0f &&
	       p->speed_sp_weight <= 1.0f;
}

void storage_params_apply(const struct motor_params *p, struct mc_ctrl_cfg *cfg)
{
	cfg->i_max = p->i_max;
	cfg->speed_bw_hz = p->speed_bw_hz;
	cfg->speed_sp_weight = p->speed_sp_weight;
}

static enum storage_params_src params_decode(size_t len, settings_read_cb read_cb,
					    void *cb_arg, struct motor_params *p)
{
	struct params_blob b;

	if (len != sizeof(b) || read_cb(cb_arg, &b, sizeof(b)) != (ssize_t)sizeof(b)) {
		LOG_WRN("stored params: wrong size %zu", len);
		return STORAGE_PARAMS_BAD_SIZE;
	}
	if (b.version != MOTOR_PARAMS_VERSION || b.size != sizeof(b)) {
		LOG_WRN("stored params: version %u not supported", b.version);
		return STORAGE_PARAMS_BAD_VERSION;
	}
	if (b.crc != blob_crc(&b)) {
		LOG_WRN("stored params: CRC mismatch");
		return STORAGE_PARAMS_BAD_CRC;
	}
	*p = (struct motor_params){
		.node_id = b.node_id,
		.i_max = b.i_max,
		.speed_bw_hz = b.speed_bw_hz,
		.speed_sp_weight = b.speed_sp_weight,
	};
	if (!storage_params_valid(p)) {
		LOG_WRN("stored params out of range, using defaults");
		return STORAGE_PARAMS_OUT_OF_RANGE;
	}
	return STORAGE_PARAMS_LOADED;
}

static int params_set(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg)
{
	struct motor_params p;

	if (strcmp(key, "params") != 0) {
		return -ENOENT;
	}
	const enum storage_params_src src = params_decode(len, read_cb, cb_arg, &p);

	k_mutex_lock(&lock, K_FOREVER);
	params_src = src;
	if (src == STORAGE_PARAMS_LOADED) {
		params = p;
		params_from_flash = true;
	}
	k_mutex_unlock(&lock);
	return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(motor, "motor", NULL, params_set, NULL, NULL);

void storage_params_get(struct motor_params *p)
{
	k_mutex_lock(&lock, K_FOREVER);
	*p = params;
	k_mutex_unlock(&lock);
}

int storage_params_save(const struct motor_params *p)
{
	int ret;

	if (!storage_params_valid(p)) {
		return -EINVAL;
	}
	struct params_blob b = {
		.version = MOTOR_PARAMS_VERSION,
		.size = sizeof(struct params_blob),
		.node_id = p->node_id,
		.i_max = p->i_max,
		.speed_bw_hz = p->speed_bw_hz,
		.speed_sp_weight = p->speed_sp_weight,
	};

	b.crc = blob_crc(&b);

	/* Held across the flash write so that two concurrent savers cannot
	 * leave the RAM copy different from what was stored last.
	 */
	k_mutex_lock(&lock, K_FOREVER);
	ret = settings_save_one("motor/params", &b, sizeof(b));
	if (ret == 0) {
		params = *p;
		params_from_flash = true;
		params_src = STORAGE_PARAMS_LOADED;
	}
	k_mutex_unlock(&lock);
	if (ret != 0) {
		return ret;
	}
	(void)storage_log_event(STORAGE_EVT_PARAMS_SAVED, NULL);
	return 0;
}

/* ---- event log ---- */

static int16_t sat16(float v)
{
	if (!(v == v)) { /* NaN */
		return 0;
	}
	v = roundf(v);
	return (int16_t)(v > 32767.0f ? 32767.0f : (v < -32768.0f ? -32768.0f : v));
}

static void evt_encode(const struct storage_evt *e, uint8_t *b)
{
	sys_put_le32(e->uptime_ms, &b[0]);
	sys_put_le32(e->faults, &b[4]);
	sys_put_le16((uint16_t)e->speed_drpm, &b[8]);
	sys_put_le16((uint16_t)e->current_ma, &b[10]);
	sys_put_le16(e->vm_mv, &b[12]);
	b[14] = e->mode;
	b[15] = e->state;
}

void storage_evt_decode(const uint8_t *b, struct storage_evt *e)
{
	e->uptime_ms = sys_get_le32(&b[0]);
	e->faults = sys_get_le32(&b[4]);
	e->speed_drpm = (int16_t)sys_get_le16(&b[8]);
	e->current_ma = (int16_t)sys_get_le16(&b[10]);
	e->vm_mv = sys_get_le16(&b[12]);
	e->mode = b[14];
	e->state = b[15];
}

const char *storage_evt_name(uint8_t type)
{
	switch (type) {
	case STORAGE_EVT_BOOT:
		return "boot";
	case STORAGE_EVT_FAULT:
		return "fault";
	case STORAGE_EVT_FAULT_CLEAR:
		return "fault-clear";
	case STORAGE_EVT_PARAMS_SAVED:
		return "params-saved";
	case STORAGE_EVT_PARAMS_DEFAULT:
		return "params-default";
	default:
		return "?";
	}
}

const char *storage_params_src_name(enum storage_params_src src)
{
	static const char *const names[] = {
		[STORAGE_PARAMS_NONE] = "nothing stored",
		[STORAGE_PARAMS_LOADED] = "loaded",
		[STORAGE_PARAMS_BAD_SIZE] = "stored blob has the wrong size",
		[STORAGE_PARAMS_BAD_VERSION] = "stored blob has an unknown version",
		[STORAGE_PARAMS_BAD_CRC] = "stored blob failed its CRC",
		[STORAGE_PARAMS_OUT_OF_RANGE] = "stored values out of range",
	};

	return (unsigned int)src < ARRAY_SIZE(names) ? names[src] : "?";
}

int storage_log_event(enum storage_evt_type type, const struct mc_ctrl_status *s)
{
	struct storage_evt e = {.uptime_ms = k_uptime_get_32()};
	uint8_t b[STORAGE_EVT_SIZE];
	int64_t ret;

	if (s != NULL) {
		e.faults = s->faults;
		e.speed_drpm = sat16(s->speed_rpm * 10.0f);
		e.current_ma = sat16(s->i_hat * 1000.0f);
		/* a NaN would make the float-to-integer conversion undefined */
		e.vm_mv = isfinite(s->vm) ? (uint16_t)CLAMP(s->vm * 1000.0f, 0.0f, 65535.0f) : 0U;
		e.mode = (uint8_t)s->mode;
		e.state = (uint8_t)s->state;
	}
	evt_encode(&e, b);

	k_mutex_lock(&lock, K_FOREVER);
	ret = log_ok ? evlog_append(&ev_log, (uint8_t)type, b, sizeof(b)) : -ENODEV;
	k_mutex_unlock(&lock);
	if (ret < 0) {
		LOG_ERR("event log append failed: %d", (int)ret);
		return (int)ret;
	}
	return 0;
}

int storage_log_walk(evlog_walk_cb cb, void *arg)
{
	int ret;

	k_mutex_lock(&lock, K_FOREVER);
	ret = log_ok ? evlog_walk(&ev_log, cb, arg) : -ENODEV;
	k_mutex_unlock(&lock);
	return ret;
}

int storage_log_clear(void)
{
	int ret;

	k_mutex_lock(&lock, K_FOREVER);
	ret = log_ok ? evlog_format(&ev_log) : -ENODEV;
	k_mutex_unlock(&lock);
	return ret;
}

void storage_get_info(struct storage_info *info)
{
	memset(info, 0, sizeof(*info));
	k_mutex_lock(&lock, K_FOREVER);
	info->params_from_flash = params_from_flash;
	info->params_src = params_src;
	info->settings_err = settings_err;
	info->log_ok = log_ok;
	if (log_ok) {
		info->sectors = ev_log.fl->sector_count;
		info->sector_size = ev_log.fl->sector_size;
		info->stats = ev_log.stats;
		evlog_erase_count_range(&ev_log, &info->erase_min, &info->erase_max);
		const int n = evlog_walk(&ev_log, NULL, NULL);

		info->records = n > 0 ? (uint32_t)n : 0U;
		/* the walk's reads are bookkeeping, not part of the stats shown */
		ev_log.stats.read_bytes = info->stats.read_bytes;
	}
	k_mutex_unlock(&lock);
}

/* Faults latch until cleared, so polling at 100 Hz does not miss a trip. */
static void monitor_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	uint32_t prev = 0U;

	while (true) {
		struct mc_ctrl_status s;

		k_sleep(K_MSEC(MONITOR_PERIOD_MS));
		motor_get_status(&s);
		if ((s.faults & ~prev) != 0U) {
			(void)storage_log_event(STORAGE_EVT_FAULT, &s);
		} else if (prev != 0U && s.faults == 0U) {
			(void)storage_log_event(STORAGE_EVT_FAULT_CLEAR, &s);
		}
		prev = s.faults;
	}
}

void storage_monitor_start(void)
{
	k_thread_create(&monitor_thread, monitor_stack, K_THREAD_STACK_SIZEOF(monitor_stack),
			monitor_fn, NULL, NULL, NULL, K_PRIO_PREEMPT(10), K_FP_REGS, K_NO_WAIT);
	k_thread_name_set(&monitor_thread, "storage");
}

int storage_init(void)
{
	int ret;

	k_mutex_lock(&lock, K_FOREVER);
	storage_params_default(&params);
	params_from_flash = false;
	params_src = STORAGE_PARAMS_NONE;
	k_mutex_unlock(&lock);

	/* A partition that holds no valid NVS (e.g. data left by another
	 * application) is erased by NVS itself (CONFIG_NVS_INIT_BAD_MEMORY_REGION).
	 * Any other failure leaves the defaults in use; the error is kept for
	 * "motor storage" and saving reports it.
	 */
	ret = settings_subsys_init();
	if (ret != 0) {
		LOG_ERR("settings init: %d", ret);
	} else {
		ret = settings_load();
		if (ret != 0) {
			LOG_ERR("settings load: %d", ret);
		}
	}
	settings_err = ret;

	int lret = evlog_fa_init(&fa_ctx, EVLOG_AREA);

	if (lret == 0) {
		lret = evlog_mount(&ev_log, &fa_ctx.fl);
	}
	log_ok = (lret == 0);
	if (!log_ok) {
		LOG_ERR("event log mount: %d", lret);
	}

	(void)storage_log_event(STORAGE_EVT_BOOT, NULL);
	if (!params_from_flash) {
		(void)storage_log_event(STORAGE_EVT_PARAMS_DEFAULT, NULL);
	}
	return (ret != 0) ? ret : lret;
}
