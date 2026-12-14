/*
 * Binds the portable event log (lib/evlog) to a Zephyr flash-map
 * partition: the flash simulator on native_sim, the STM32G4 internal flash
 * on the NUCLEO-G474RE.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_EVLOG_FA_H_
#define APP_EVLOG_FA_H_

#include <stdint.h>
#include <zephyr/storage/flash_map.h>

#include "evlog/evlog.h"

struct evlog_fa {
	const struct flash_area *fa;
	struct evlog_flash fl;
};

/**
 * Open flash-map partition @p area_id and fill @p ctx->fl with its geometry
 * (uniform erase blocks required, at most EVLOG_MAX_SECTORS of them, erased
 * value 0xFF). Not reentrant.
 */
int evlog_fa_init(struct evlog_fa *ctx, uint8_t area_id);

#endif /* APP_EVLOG_FA_H_ */
