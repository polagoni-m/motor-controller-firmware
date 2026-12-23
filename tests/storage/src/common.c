/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>

#include <zephyr/ztest.h>

#include "common.h"

struct evlog_fa t_fa;
struct evlog t_log;
enum t_len_mode t_len_mode = T_LEN_FIXED16;

uint16_t t_len(uint32_t seq)
{
	switch (t_len_mode) {
	case T_LEN_VAR:
		return (uint16_t)((seq * 7U) % (EVLOG_MAX_PAYLOAD + 1U));
	case T_LEN_MAX:
		return EVLOG_MAX_PAYLOAD;
	default:
		return 16U;
	}
}

void t_payload(uint32_t seq, uint8_t *buf, uint16_t len)
{
	for (uint16_t i = 0; i < len; i++) {
		buf[i] = (uint8_t)(seq * 31U + i * 7U + (seq >> 8));
	}
}

int t_remount(void)
{
	int ret = evlog_fa_init(&t_fa, EVLOG_ID);

	if (ret != 0) {
		return ret;
	}
	return evlog_mount(&t_log, &t_fa.fl);
}

void t_fresh(void)
{
	const struct flash_area *fa;

	ff_power_on();
	zassert_ok(flash_area_open(EVLOG_ID, &fa));
	zassert_ok(flash_area_erase(fa, 0, EVLOG_SIZE));
	zassert_ok(t_remount());
}

int64_t t_append(void)
{
	uint8_t buf[EVLOG_MAX_PAYLOAD];
	const uint32_t seq = t_log.next_seq;
	const uint16_t len = t_len(seq);

	t_payload(seq, buf, len);
	return evlog_append(&t_log, (uint8_t)(seq & 0x7FU), buf, len);
}

static int walk_cb(const struct evlog_record *rec, void *arg)
{
	struct t_walk_res *r = arg;
	uint8_t exp[EVLOG_MAX_PAYLOAD];
	const uint16_t len = t_len(rec->seq);

	t_payload(rec->seq, exp, len);
	if (rec->len != len || memcmp(rec->data, exp, len) != 0 ||
	    rec->type != (uint8_t)(rec->seq & 0x7FU)) {
		r->content_ok = false;
	}
	if (r->n == 0U) {
		r->first = rec->seq;
		r->tail_run = 1U;
	} else {
		if ((int64_t)rec->seq <= r->last) {
			r->increasing = false;
		}
		r->tail_run = ((int64_t)rec->seq == r->last + 1) ? r->tail_run + 1U : 1U;
	}
	r->last = rec->seq;
	r->n++;
	return 0;
}

int t_walk(struct t_walk_res *r)
{
	*r = (struct t_walk_res){.first = -1, .last = -1, .content_ok = true, .increasing = true};
	return evlog_walk(&t_log, walk_cb, r);
}
