/*
 * Fault manager: detects faults, latches them, and decides when they may
 * be cleared. The caller applies the safe state (bridge in coast, loops
 * reset, mode disabled) whenever any fault is latched.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef MOTORCTL_FAULT_H_
#define MOTORCTL_FAULT_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Fault bits (also sent on CAN, keep stable). */
enum mc_fault_bit {
	MC_FAULT_OVERCURRENT = 1U << 0,
	MC_FAULT_STALL = 1U << 1,
	MC_FAULT_UNDERVOLTAGE = 1U << 2,
	MC_FAULT_OVERVOLTAGE = 1U << 3,
	MC_FAULT_CMD_TIMEOUT = 1U << 4,
	MC_FAULT_SENSOR = 1U << 5, /**< current-sense offset calibration failed */
};

struct mc_fault_cfg {
	float oc_limit_a;        /**< |armature current| trip level [A] */
	uint16_t oc_samples;     /**< consecutive samples above the limit */
	float stall_current_a;   /**< |current| above this ... */
	float stall_speed;       /**< ... while |speed| below this [rad/s motor] ... */
	uint32_t stall_time_us;  /**< ... for this long -> stall */
	float uv_v;              /**< under-voltage trip [V] */
	float ov_v;              /**< over-voltage trip [V] */
	float volt_hyst_v;       /**< clear only when back inside by this margin */
	uint32_t volt_time_us;   /**< persistence before trip */
	uint32_t cmd_timeout_us; /**< max gap between remote commands */
};

struct mc_fault_in {
	uint32_t now_us;
	float i_arm;        /**< armature current (estimate) [A] */
	float vm;           /**< supply voltage [V] */
	float omega;        /**< motor speed [rad/s] */
	bool driving;       /**< bridge is actively driven */
	bool timeout_armed; /**< a remote command source is in control */
};

struct mc_fault_mgr {
	struct mc_fault_cfg cfg;
	uint32_t latched;
	uint16_t oc_count;
	bool stall_timing;
	uint32_t stall_since;
	bool uv_timing;
	uint32_t uv_since;
	bool ov_timing;
	uint32_t ov_since;
	uint32_t last_cmd_us;
	uint32_t trip_count;
};

void mc_fault_init(struct mc_fault_mgr *fm, const struct mc_fault_cfg *cfg);

/** Record a valid remote command (feeds the command watchdog). */
void mc_fault_cmd_received(struct mc_fault_mgr *fm, uint32_t now_us);

/** Latch faults detected elsewhere (e.g. MC_FAULT_SENSOR). */
void mc_fault_set(struct mc_fault_mgr *fm, uint32_t bits);

/**
 * Evaluate all monitors for one control period.
 * @return latched fault bits (0 = healthy)
 */
uint32_t mc_fault_update(struct mc_fault_mgr *fm, const struct mc_fault_in *in);

/**
 * Try to clear latched faults. A fault whose condition is still present
 * (e.g. supply still out of range) stays latched.
 * @return fault bits still latched afterwards
 */
uint32_t mc_fault_clear(struct mc_fault_mgr *fm, const struct mc_fault_in *in);

static inline uint32_t mc_fault_active(const struct mc_fault_mgr *fm)
{
	return fm->latched;
}

/** Short name of the lowest set fault bit, for logs. */
const char *mc_fault_name(uint32_t bits);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTL_FAULT_H_ */
