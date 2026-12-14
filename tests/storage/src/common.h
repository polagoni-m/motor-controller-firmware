/*
 * Shared helpers for the storage tests.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef STORAGE_TEST_COMMON_H_
#define STORAGE_TEST_COMMON_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/storage/flash_map.h>

#include "evlog/evlog.h"
#include "evlog_fa.h"
#include "flash_fault.h"

#define EVLOG_ID PARTITION_ID(evlog_partition)
#define EVLOG_OFF PARTITION_OFFSET(evlog_partition)
#define EVLOG_SIZE PARTITION_SIZE(evlog_partition)

extern struct evlog_fa t_fa;
extern struct evlog t_log;

/** Payload length as a function of the record sequence number. */
enum t_len_mode { T_LEN_FIXED16, T_LEN_VAR, T_LEN_MAX };
extern enum t_len_mode t_len_mode;

uint16_t t_len(uint32_t seq);
void t_payload(uint32_t seq, uint8_t *buf, uint16_t len);

/** Power on, erase the partition, mount. */
void t_fresh(void);

/** "Reboot": forget all RAM state and mount again. */
int t_remount(void);

/** Append the record the generator defines for the next sequence number. */
int64_t t_append(void);

struct t_walk_res {
	uint32_t n;
	int64_t first;
	int64_t last;
	bool content_ok;      /**< every payload matches the generator */
	bool increasing;      /**< sequence numbers strictly increasing */
	uint32_t tail_run;    /**< length of the contiguous run ending at last */
};

int t_walk(struct t_walk_res *r);

#endif
