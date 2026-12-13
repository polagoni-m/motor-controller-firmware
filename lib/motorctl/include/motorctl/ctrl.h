/*
 * Cascaded speed / current controller for a brushed DC motor.
 *
 * Portable C11: no RTOS calls. The RTOS application calls
 *   mc_ctrl_fast_step()  at the current-loop rate (default 10 kHz)
 *   mc_ctrl_speed_step() at the speed-loop rate  (default 1 kHz)
 * and serialises access from other contexts.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef MOTORCTL_CTRL_H_
#define MOTORCTL_CTRL_H_

#include <stdbool.h>
#include <stdint.h>

#include "motorctl/canproto.h"
#include "motorctl/drv8871.h"
#include "motorctl/encoder.h"
#include "motorctl/fault.h"
#include "motorctl/iobserver.h"
#include "motorctl/isense.h"
#include "motorctl/pi.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Nominal motor model used for gain design and the current observer. */
struct mc_motor_params {
	float r;          /**< armature resistance [Ohm] */
	float l;          /**< armature inductance [H] */
	float ke;         /**< back-EMF constant [V s/rad], motor shaft */
	float kt;         /**< torque constant [N m/A], motor shaft */
	float j;          /**< inertia at the motor shaft [kg m^2] */
	float b;          /**< viscous friction at the motor shaft [N m s/rad] */
	float gear_ratio; /**< motor rev per output rev */
};

struct mc_ctrl_cfg {
	struct mc_motor_params motor;
	float ts;             /**< current-loop period [s] */
	uint16_t speed_div;   /**< speed loop runs every speed_div fast steps */
	float current_bw_hz;  /**< current-loop design crossover */
	float speed_bw_hz;    /**< speed-loop design crossover */
	float speed_zero_ratio; /**< speed PI zero = ratio * crossover */
	float speed_sp_weight; /**< speed PI setpoint weight b (2-DOF) */
	float i_max;          /**< current reference limit [A] */
	float duty_max;       /**< |duty| limit */
	enum mc_decay decay;
	enum mc_aw_mode aw;   /**< anti-windup for both loops */
	bool emf_feedforward; /**< add Ke*w to the current-loop output */
	struct mc_enc_cfg enc;
	struct mc_isense_cfg isense;
	struct mc_vsense_cfg vsense;
	float vm_filter_tau;  /**< VM measurement filter [s] */
	struct mc_iobs_cfg iobs;
	struct mc_fault_cfg fault;
	struct mc_can_limits limits;
};

/** Gains as designed from the bandwidth targets (see mc_ctrl_design). */
struct mc_gains {
	float kp_i, ki_i; /**< current PI [V/A], [V/(A s)] */
	float kp_w, ki_w; /**< speed PI [A/(rad/s)], [A/rad] */
};

struct mc_ctrl_in {
	uint32_t now_us;
	uint16_t isense_raw;
	uint16_t vm_raw;
};

struct mc_ctrl_status {
	enum mc_mode mode;
	enum mc_node_state state;
	uint32_t faults;
	bool remote;
	float setpoint;    /**< in mode units (rpm, A, duty) */
	float speed_rpm;   /**< estimated output speed */
	float omega;       /**< estimated motor speed [rad/s] */
	float i_ref;       /**< current reference [A] */
	float i_hat;       /**< armature current estimate [A] */
	float i_bus;       /**< measured supply current [A] */
	float vm;          /**< filtered supply voltage [V] */
	float duty;        /**< signed duty applied */
	float position_rev; /**< output position [rev] */
	uint32_t ticks;
	uint32_t trip_count;
};

struct mc_ctrl {
	struct mc_ctrl_cfg cfg;
	struct mc_gains gains;
	struct mc_pi pi_i;
	struct mc_pi pi_w;
	struct mc_enc enc;
	struct mc_isense isense;
	struct mc_iobs iobs;
	struct mc_fault_mgr fm;

	enum mc_mode mode;
	enum mc_node_state state;
	bool remote;
	float setpoint;
	float w_ref;
	float i_ref;
	float i_hat;
	float i_bus;
	float vm;
	float vm_alpha;
	bool vm_init;
	float duty;
	bool coast;
	uint32_t now_us;
	uint32_t ticks;
};

/** Defaults for the dc-motor-driver board + a 12 V 25D-class gearmotor. */
void mc_ctrl_default_cfg(struct mc_ctrl_cfg *cfg);

/** Compute PI gains from the motor model and bandwidth targets. */
void mc_ctrl_design(const struct mc_ctrl_cfg *cfg, struct mc_gains *g);

/** Initialise; starts in MC_STATE_INIT (current-sense offset calibration). */
void mc_ctrl_init(struct mc_ctrl *c, const struct mc_ctrl_cfg *cfg);

/** Override the designed gains (tests / tuning). Resets both loops. */
void mc_ctrl_set_gains(struct mc_ctrl *c, const struct mc_gains *g);

/** Current-loop rate step: sample -> estimate -> protect -> control. */
void mc_ctrl_fast_step(struct mc_ctrl *c, const struct mc_ctrl_in *in, struct mc_bridge_out *out);

/** Speed-loop rate step with the raw encoder counter. */
void mc_ctrl_speed_step(struct mc_ctrl *c, uint32_t enc_raw);

/** True when this fast-step index should be followed by a speed step. */
static inline bool mc_ctrl_speed_due(const struct mc_ctrl *c)
{
	return (c->ticks % c->cfg.speed_div) == 0U;
}

enum mc_cmd_result {
	MC_CMD_OK = 0,
	MC_CMD_ERR_FAULT = -1,  /**< faults latched: only DISABLED allowed */
	MC_CMD_ERR_RANGE = -2,
	MC_CMD_ERR_STATE = -3,  /**< still calibrating */
	MC_CMD_ERR_MODE = -4,
};

/**
 * Set mode and setpoint.
 * @param remote true for a networked source: arms the command watchdog
 */
enum mc_cmd_result mc_ctrl_command(struct mc_ctrl *c, enum mc_mode mode, float setpoint,
				   bool remote);

/** Try to clear latched faults. @return faults still latched. */
uint32_t mc_ctrl_clear_faults(struct mc_ctrl *c);

void mc_ctrl_get_status(const struct mc_ctrl *c, struct mc_ctrl_status *s);

const char *mc_mode_name(enum mc_mode mode);
const char *mc_state_name(enum mc_node_state st);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTL_CTRL_H_ */
