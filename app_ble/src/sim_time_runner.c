/*
 * Built into the native simulator runner (not the Zephyr image): exposes
 * the simulated time, which all devices of a BabbleSim simulation share,
 * so telemetry timestamps and the tester's receive times use one clock.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <stdint.h>

#include "nsi_hw_scheduler.h"

uint64_t mcf_sim_time_us(void)
{
	return nsi_hws_get_time();
}
