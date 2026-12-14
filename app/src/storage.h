/*
 * Persistent storage:
 *  - parameters: a versioned, range-checked blob in the Zephyr settings
 *    subsystem (NVS backend) on the zephyr,settings-partition;
 *  - event log: lib/evlog on the evlog_partition. A low-priority monitor
 *    thread records boot, fault-trip and fault-clear events with a snapshot
 *    of the controller state. Flash is never touched from the control
 *    threads.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_STORAGE_H_
#define APP_STORAGE_H_

#include <stdbool.h>
#include <stdint.h>

#include "evlog/evlog.h"
#include "motorctl/ctrl.h"

#define MOTOR_PARAMS_VERSION 1U
/** On-flash size of the parameter blob (version, size, values, CRC-32). */
#define STORAGE_PARAMS_BLOB_SIZE 24U

/** What the boot-time load found in the settings store. */
enum storage_params_src {
	STORAGE_PARAMS_NONE = 0,     /**< nothing stored: defaults */
	STORAGE_PARAMS_LOADED,       /**< valid blob loaded */
	STORAGE_PARAMS_BAD_SIZE,     /**< rejected, defaults used */
	STORAGE_PARAMS_BAD_VERSION,  /**< rejected, defaults used */
	STORAGE_PARAMS_BAD_CRC,      /**< rejected, defaults used */
	STORAGE_PARAMS_OUT_OF_RANGE, /**< rejected, defaults used */
};

/** Persisted parameters (applied at boot). */
struct motor_params {
	uint8_t node_id;        /**< CAN node id, 1..127 */
	float i_max;            /**< current limit [A], 0.1..1.5 */
	float speed_bw_hz;      /**< speed-loop crossover [Hz], 2..15 */
	float speed_sp_weight;  /**< 2-DOF setpoint weight b, 0..1 */
};

enum storage_evt_type {
	STORAGE_EVT_BOOT = 1,
	STORAGE_EVT_FAULT = 2,          /**< new fault bits latched */
	STORAGE_EVT_FAULT_CLEAR = 3,    /**< all faults cleared */
	STORAGE_EVT_PARAMS_SAVED = 4,
	STORAGE_EVT_PARAMS_DEFAULT = 5, /**< stored params missing/invalid, defaults used */
};

/** Event payload, 16 bytes little-endian on flash. */
struct storage_evt {
	uint32_t uptime_ms;
	uint32_t faults;
	int16_t speed_drpm;  /**< 0.1 rpm */
	int16_t current_ma;
	uint16_t vm_mv;
	uint8_t mode;
	uint8_t state;
};

#define STORAGE_EVT_SIZE 16U

struct storage_info {
	bool params_from_flash;
	enum storage_params_src params_src;
	bool log_ok;            /**< event log mounted */
	int settings_err;       /**< settings init/load result at boot (0 = ok) */
	uint16_t sectors;
	uint32_t sector_size;
	uint32_t records;       /**< valid records in the log */
	uint32_t erase_min;
	uint32_t erase_max;
	struct evlog_stats stats;
};

/** Mount the settings backend and the event log, load the parameters.
 *  Call before motor_init().
 */
int storage_init(void);

/** Current parameters (defaults if nothing valid was stored). */
void storage_params_get(struct motor_params *p);

/** Copy the parameters into a controller configuration. */
void storage_params_apply(const struct motor_params *p, struct mc_ctrl_cfg *cfg);

/** Validate @p p, store it, log STORAGE_EVT_PARAMS_SAVED. */
int storage_params_save(const struct motor_params *p);

/** Defaults derived from mc_ctrl_default_cfg() and CONFIG_MOTOR_NODE_ID. */
void storage_params_default(struct motor_params *p);

/** Range check. */
bool storage_params_valid(const struct motor_params *p);

/** Append an event with a snapshot of @p s (NULL: zero snapshot). */
int storage_log_event(enum storage_evt_type type, const struct mc_ctrl_status *s);

/** Start the thread that logs fault edges (call after motor_init()). */
void storage_monitor_start(void);

/** Visit the logged events, oldest first. */
int storage_log_walk(evlog_walk_cb cb, void *arg);

int storage_log_clear(void);

void storage_get_info(struct storage_info *info);

void storage_evt_decode(const uint8_t *buf, struct storage_evt *e);

const char *storage_evt_name(uint8_t type);

const char *storage_params_src_name(enum storage_params_src src);

#endif /* APP_STORAGE_H_ */
