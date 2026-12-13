/*
 * Signed duty command -> DRV8871 IN1/IN2 PWM duties.
 *
 * DRV8871 control truth table (datasheet "PWM Control" table):
 *
 *   IN1  IN2  OUT1  OUT2  function
 *    0    0    Z     Z    coast (outputs Hi-Z, current decays through diodes)
 *    0    1    L     H    reverse
 *    1    0    H     L    forward
 *    1    1    L     L    brake (low-side slow decay)
 *
 * PWM variants:
 *   forward, fast decay : IN1 = PWM,  IN2 = 0   (off-time = coast)
 *   forward, slow decay : IN1 = 1,    IN2 = PWM (off-time = brake)
 *   reverse, fast decay : IN1 = 0,    IN2 = PWM
 *   reverse, slow decay : IN1 = PWM,  IN2 = 1
 *
 * Slow decay is the default: the off-time shorts the winding through the
 * low-side FETs, so the average terminal voltage is d * VM in both
 * directions of current flow (continuous conduction). That keeps the
 * plant seen by the current loop linear. Fast decay returns energy to the
 * supply every PWM period and enters discontinuous conduction at light
 * load, which makes voltage vs duty load-dependent.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef MOTORCTL_DRV8871_H_
#define MOTORCTL_DRV8871_H_

#ifdef __cplusplus
extern "C" {
#endif

enum mc_bridge_mode {
	MC_BRIDGE_COAST = 0, /**< both inputs low: outputs Hi-Z */
	MC_BRIDGE_BRAKE,     /**< both inputs high: low-side short */
	MC_BRIDGE_DRIVE,     /**< PWM according to the signed duty */
};

enum mc_decay {
	MC_DECAY_SLOW = 0,
	MC_DECAY_FAST,
};

/** Duty of each input, 0.0 (always low) .. 1.0 (always high). */
struct mc_bridge_out {
	float in1;
	float in2;
};

/**
 * Map a signed duty command to IN1/IN2 duties.
 *
 * @param mode   coast / brake / drive
 * @param duty   signed duty in [-1, 1]; +1 is full forward (clamped)
 * @param decay  decay mode used while driving
 * @param out    resulting IN1/IN2 duties
 */
void mc_drv8871_map(enum mc_bridge_mode mode, float duty, enum mc_decay decay,
		    struct mc_bridge_out *out);

/**
 * Average terminal voltage (OUT1 - OUT2) for given input duties in
 * continuous conduction, assuming edge-aligned PWM where both inputs
 * start high at the beginning of a period. Time in the coast state is
 * not counted (its voltage depends on the current), so the function is
 * exact for slow decay and for full on/brake.
 *
 * @return average voltage as a fraction of VM, in [-1, 1]
 */
float mc_drv8871_avg_voltage_frac(const struct mc_bridge_out *out);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTL_DRV8871_H_ */
