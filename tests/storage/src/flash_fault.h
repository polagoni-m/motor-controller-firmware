/*
 * Power-cut injection at the flash driver (Zephyr flash simulator
 * callbacks) plus independent per-page erase and program counters.
 *
 * A "power cut" during a program lets the first n bytes through, optionally
 * leaves byte n partially programmed (some of its 0 bits still 1), and then
 * fails every further program and erase until ff_power_on(). A cut during an
 * erase sets only part of the page to 0xFF.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef FLASH_FAULT_H_
#define FLASH_FAULT_H_

#include <stdbool.h>
#include <stdint.h>

void ff_init(void);

/** Power on, disarm, keep the counters. */
void ff_power_on(void);

/** Cut power after @p n more programmed bytes. */
void ff_arm_program_cut(uint32_t n, bool partial_byte);

/** Cut power during erase number @p k (0 = the next one); the page is
 *  erased only in [from, to) (bytes within the page).
 */
void ff_arm_erase_cut(uint32_t k, uint32_t from, uint32_t to);

bool ff_is_off(void);

/** Erases of the flash page that contains flash offset @p off. */
uint32_t ff_page_erases(uint32_t off);

uint32_t ff_bytes_programmed(void);

/** Bytes programmed into the flash page that contains offset @p off. */
uint32_t ff_page_bytes_programmed(uint32_t off);

/** Simulated flash memory (offsets are flash-device offsets). */
uint8_t *ff_mem(void);

uint32_t ff_rand(void);
void ff_srand(uint32_t seed);

#endif /* FLASH_FAULT_H_ */
