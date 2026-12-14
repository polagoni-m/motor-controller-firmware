/*
 * Flash backend of the UDS download: the second image slot
 * (devicetree partition slot1_partition, "image-1") through the Zephyr
 * flash map. On native_sim this is the flash simulator.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_UDS_FLASH_H_
#define APP_UDS_FLASH_H_

#include <stddef.h>
#include <stdint.h>

#include "uds/uds_server.h"

/** Open slot 2 and fill slot_addr / slot_size / erase_block in cfg. */
int uds_flash_init(struct uds_cfg *cfg);

int uds_flash_erase_block(void *ctx, uint32_t block);
/** Sequential writes from offset 0; a tail that is not a multiple of the
 *  write-block size is buffered until the next write or write_done. */
int uds_flash_write(void *ctx, uint32_t offset, const uint8_t *data, size_t len);
int uds_flash_write_done(void *ctx);
int uds_flash_read(void *ctx, uint32_t offset, uint8_t *data, size_t len);

#endif /* APP_UDS_FLASH_H_ */
