/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>
#include <string.h>

#include <zephyr/drivers/flash.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>

#include "uds_flash.h"

LOG_MODULE_REGISTER(uds_flash, LOG_LEVEL_INF);

#define SLOT2_ID PARTITION_ID(slot1_partition)
#define WBS_MAX 32U

static const struct flash_area *fa;
static uint32_t erase_block;
static uint32_t wbs;          /* write-block size */
static uint32_t committed;    /* bytes written to flash (multiple of wbs) */
static uint8_t tail[WBS_MAX]; /* bytes after 'committed' not yet written */
static uint32_t tail_len;

int uds_flash_init(struct uds_cfg *cfg)
{
	struct flash_pages_info info;
	int ret = flash_area_open(SLOT2_ID, &fa);

	if (ret != 0) {
		LOG_ERR("flash_area_open(slot 2): %d", ret);
		return ret;
	}
	ret = flash_get_page_info_by_offs(flash_area_get_device(fa), fa->fa_off, &info);
	if (ret != 0) {
		return ret;
	}
	erase_block = (uint32_t)info.size;
	wbs = flash_area_align(fa);
	if (wbs == 0U || wbs > WBS_MAX) {
		return -ENOTSUP;
	}
	cfg->slot_addr = (uint32_t)fa->fa_off;
	cfg->slot_size = (uint32_t)fa->fa_size;
	cfg->erase_block = erase_block;
	return 0;
}

int uds_flash_erase_block(void *ctx, uint32_t block)
{
	ARG_UNUSED(ctx);
	const uint32_t off = block * erase_block;

	if (fa == NULL || off >= fa->fa_size) {
		return -EINVAL;
	}
	if (block == 0U) {
		committed = 0U;
		tail_len = 0U;
	}
	int ret = flash_area_erase(fa, off, MIN(erase_block, fa->fa_size - off));

#if CONFIG_MOTOR_UDS_ERASE_DELAY_MS > 0
	/* The flash simulator erases instantly; model a page-erase time so the
	 * server's response-pending path is exercised as on a real part. The
	 * figure is per 4 KiB, so the modelled slot erase time does not depend
	 * on the simulated page size (2 KiB with app/boards/native_sim.overlay,
	 * 4 KiB in the ISO-TP test).
	 */
	k_msleep(MAX(1U, CONFIG_MOTOR_UDS_ERASE_DELAY_MS * erase_block / 4096U));
#endif
	return ret;
}

int uds_flash_write(void *ctx, uint32_t offset, const uint8_t *data, size_t len)
{
	ARG_UNUSED(ctx);
	if (fa == NULL || offset != committed + tail_len || offset + len > fa->fa_size) {
		return -EINVAL;
	}
	while (len > 0U) {
		if (tail_len > 0U || len < wbs) {
			const size_t n = MIN(wbs - tail_len, len);

			memcpy(&tail[tail_len], data, n);
			tail_len += n;
			data += n;
			len -= n;
			if (tail_len == wbs) {
				int ret = flash_area_write(fa, committed, tail, wbs);

				if (ret != 0) {
					return ret;
				}
				committed += wbs;
				tail_len = 0U;
			}
		} else {
			const size_t n = len - (len % wbs);
			int ret = flash_area_write(fa, committed, data, n);

			if (ret != 0) {
				return ret;
			}
			committed += n;
			data += n;
			len -= n;
		}
	}
	return 0;
}

int uds_flash_write_done(void *ctx)
{
	ARG_UNUSED(ctx);
	if (fa == NULL) {
		return -EINVAL;
	}
	if (tail_len > 0U) {
		/* pad the last write block with the erased value */
		memset(&tail[tail_len], flash_area_erased_val(fa), wbs - tail_len);
		int ret = flash_area_write(fa, committed, tail, wbs);

		if (ret != 0) {
			return ret;
		}
		committed += wbs;
		tail_len = 0U;
	}
	return 0;
}

int uds_flash_read(void *ctx, uint32_t offset, uint8_t *data, size_t len)
{
	ARG_UNUSED(ctx);
	if (fa == NULL) {
		return -EINVAL;
	}
	return flash_area_read(fa, offset, data, len);
}
