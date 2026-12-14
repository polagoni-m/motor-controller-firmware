/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>

#include <zephyr/drivers/flash.h>
#include <zephyr/storage/flash_map.h>

#include "evlog_fa.h"

static int fa_read(void *ctx, uint32_t off, void *buf, size_t len)
{
	const struct evlog_fa *c = ctx;

	return flash_area_read(c->fa, (off_t)off, buf, len);
}

static int fa_prog(void *ctx, uint32_t off, const void *buf, size_t len)
{
	const struct evlog_fa *c = ctx;

	return flash_area_write(c->fa, (off_t)off, buf, len);
}

static int fa_erase(void *ctx, uint32_t off, size_t len)
{
	const struct evlog_fa *c = ctx;

	return flash_area_erase(c->fa, (off_t)off, len);
}

int evlog_fa_init(struct evlog_fa *ctx, uint8_t area_id)
{
	/* 512 B: static rather than on the caller's stack (main() calls this
	 * with a 2 KiB stack). Only used during init, from one thread.
	 */
	static struct flash_sector sectors[EVLOG_MAX_SECTORS];
	uint32_t cnt = EVLOG_MAX_SECTORS;
	int ret;

	ret = flash_area_open(area_id, &ctx->fa);
	if (ret != 0) {
		return ret;
	}
	/* the log treats 0xFF as blank */
	const struct flash_parameters *fp = flash_get_parameters(flash_area_get_device(ctx->fa));

	if (fp == NULL || fp->erase_value != EVLOG_ERASED) {
		return -ENOTSUP;
	}
	ret = flash_area_get_sectors(area_id, &cnt, sectors);
	if (ret != 0) {
		return ret;
	}
	for (uint32_t i = 1; i < cnt; i++) {
		if (sectors[i].fs_size != sectors[0].fs_size) {
			return -EINVAL;
		}
	}
	ctx->fl = (struct evlog_flash){
		.read = fa_read,
		.prog = fa_prog,
		.erase = fa_erase,
		.ctx = ctx,
		.sector_size = (uint32_t)sectors[0].fs_size,
		.sector_count = (uint16_t)cnt,
		.write_block = (uint16_t)flash_area_align(ctx->fa),
	};
	return 0;
}
