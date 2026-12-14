/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/flash/flash_simulator.h>
#include <zephyr/kernel.h>

#include "flash_fault.h"
#include "motor.h"

#define PAGE 2048U
#define MAX_PAGES 1024U

static const struct device *const flash_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_flash_controller));

static uint8_t *mem;
static size_t mem_size;
static uint32_t page_erases[MAX_PAGES];
static uint32_t page_prog_bytes[MAX_PAGES];
static uint32_t prog_bytes;

static bool off_state;
static bool prog_armed;
static uint32_t prog_left;
static bool prog_partial;
static bool erase_armed;
static uint32_t erase_left;
static uint32_t erase_from;
static uint32_t erase_to;

static uint32_t rng = 0x12345678U;

uint32_t ff_rand(void)
{
	/* xorshift32 */
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return rng;
}

void ff_srand(uint32_t seed)
{
	rng = seed != 0U ? seed : 1U;
}

static int write_byte(const struct device *dev, off_t off, uint8_t data)
{
	ARG_UNUSED(dev);

	if (off_state) {
		return -EIO;
	}
	if (prog_armed) {
		if (prog_left == 0U) {
			off_state = true;
			prog_armed = false;
			if (!prog_partial || data == 0xFFU) {
				return -EIO;
			}
			/* partially programmed: some of the 0 bits stay 1 */
			uint8_t keep_one = (uint8_t)(~data & (ff_rand() | 0x01U));

			while ((keep_one & (uint8_t)~data) == 0U) {
				keep_one = (uint8_t)~data;
			}
			prog_bytes++;
			page_prog_bytes[(uint32_t)off / PAGE]++;
			return (uint8_t)(data | keep_one);
		}
		prog_left--;
	}
	prog_bytes++;
	page_prog_bytes[(uint32_t)off / PAGE]++;
	return data;
}

static int erase_unit(const struct device *dev, off_t unit_off)
{
	ARG_UNUSED(dev);

	if (off_state) {
		return -EIO;
	}
	page_erases[(uint32_t)unit_off / PAGE]++;
	if (erase_armed) {
		if (erase_left == 0U) {
			erase_armed = false;
			off_state = true;
			memset(mem + unit_off + erase_from, 0xFF, erase_to - erase_from);
			return -EIO;
		}
		erase_left--;
	}
	memset(mem + unit_off, 0xFF, PAGE);
	return 0;
}

static const struct flash_simulator_cb cbs = {
	.write_byte = write_byte,
	.erase_unit = erase_unit,
};

void ff_init(void)
{
	mem = flash_simulator_get_memory(flash_dev, &mem_size);
	__ASSERT_NO_MSG(mem != NULL && mem_size <= (size_t)MAX_PAGES * PAGE);
	flash_simulator_set_callbacks(flash_dev, &cbs);
}

void ff_power_on(void)
{
	off_state = false;
	prog_armed = false;
	erase_armed = false;
}

void ff_arm_program_cut(uint32_t n, bool partial_byte)
{
	prog_armed = true;
	prog_left = n;
	prog_partial = partial_byte;
}

void ff_arm_erase_cut(uint32_t k, uint32_t from, uint32_t to)
{
	erase_armed = true;
	erase_left = k;
	erase_from = from;
	erase_to = to;
}

bool ff_is_off(void)
{
	return off_state;
}

uint32_t ff_page_erases(uint32_t off)
{
	return page_erases[off / PAGE];
}

uint32_t ff_page_bytes_programmed(uint32_t off)
{
	return page_prog_bytes[off / PAGE];
}

uint32_t ff_bytes_programmed(void)
{
	return prog_bytes;
}

uint8_t *ff_mem(void)
{
	return mem;
}

/* storage.c's monitor thread polls the controller; tests drive it here. */
struct mc_ctrl_status ff_fake_status;

void motor_get_status(struct mc_ctrl_status *s)
{
	*s = ff_fake_status;
}
