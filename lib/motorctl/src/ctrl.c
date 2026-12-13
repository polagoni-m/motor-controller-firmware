/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include "motorctl/ctrl.h"

#define TWO_PI_F 6.28318530718f

void mc_ctrl_default_cfg(struct mc_ctrl_cfg *cfg)
{
	/* Nominal (assumed, not measured) model of a 12 V, 25 mm, ~47:1
	 * gearmotor with a 48 CPR motor-shaft encoder. Derivation in
	 * docs/design.md.
	 */
	cfg->motor = (struct mc_motor_params){
		.r = 2.67f, /* winding 2.1 + DRV8871 HS+LS Rds(on) 0.57 */
		.l = 1.5e-3f,
		.ke = 0.0112f,
		.kt = 0.0112f,
		.j = 1.5e-6f,
		.b = 1.2e-6f,
		.gear_ratio = 47.0f,
	};
	cfg->ts = 1.0e-4f;
	cfg->speed_div = 10U;
	cfg->current_bw_hz = 400.0f;
	cfg->speed_bw_hz = 10.0f;
	cfg->speed_zero_ratio = 0.25f;
	cfg->speed_sp_weight = 0.5f;
	cfg->i_max = 1.5f;
	cfg->duty_max = 0.95f;
	cfg->decay = MC_DECAY_SLOW;
	cfg->aw = MC_AW_BACKCALC;
	cfg->emf_feedforward = true;

	cfg->enc = (struct mc_enc_cfg){
		.cpr = 48,
		.gear_ratio = 47.0f,
		.counter_modulus = 65520U, /* STM32 QDEC ARR for 16-bit timer and 48 CPR */
		.ts = 1.0e-3f,
		.window = 10U,
	};
	cfg->isense = (struct mc_isense_cfg){
		.adc = {.vref = 3.3f, .full_scale = 4095U},
		.volts_per_amp = 1.0f,
		.cal_samples = 256U,
		.max_offset_v = 0.1f,
	};
	cfg->vsense = (struct mc_vsense_cfg){
		.adc = {.vref = 3.3f, .full_scale = 4095U},
		.r_top = 100.0e3f,
		.r_bottom = 22.0e3f,
	};
	cfg->vm_filter_tau = 2.0e-3f;
	cfg->iobs = (struct mc_iobs_cfg){
		.r = cfg->motor.r,
		.l = cfg->motor.l,
		.ke = cfg->motor.ke,
		.ts = cfg->ts,
		.tau_f = 1.0e-4f, /* 1 kOhm * 100 nF */
		.gain = 0.2f,
		.gain_dist = 0.05f,
		.duty_min = 0.08f,
		.ibus_min = 0.03f,
	};
	cfg->fault = (struct mc_fault_cfg){
		.oc_limit_a = 1.8f, /* below the DRV8871 I_TRIP of ~2.1 A */
		.oc_samples = 5U,
		.stall_current_a = 1.0f,
		.stall_speed = 3.0f * 47.0f * TWO_PI_F / 60.0f, /* 3 rpm at the output */
		.stall_time_us = 500000U,
		.uv_v = 9.0f,
		.ov_v = 15.0f,
		.volt_hyst_v = 0.5f,
		.volt_time_us = 5000U,
		.cmd_timeout_us = 200000U,
	};
	cfg->limits = (struct mc_can_limits){
		.max_speed_rpm = 200.0f,
		.max_current_a = cfg->i_max,
		.max_duty = cfg->duty_max,
	};
}

void mc_ctrl_design(const struct mc_ctrl_cfg *cfg, struct mc_gains *g)
{
	const struct mc_motor_params *m = &cfg->motor;
	const float wci = TWO_PI_F * cfg->current_bw_hz;
	const float wcs = TWO_PI_F * cfg->speed_bw_hz;

	/* Current loop: PI zero cancels the R/L pole, so the open loop is
	 * wci/s and the closed loop is first order with bandwidth wci
	 * (back-EMF removed by feed-forward).
	 */
	g->kp_i = m->l * wci;
	g->ki_i = m->r * wci;

	/* Speed loop: treat the current loop as unity (wci >> wcs), plant
	 * Kt/(J s). |C(jw)P(jw)| ~ 1 at wcs gives kp = J wcs / Kt; PI zero
	 * placed a factor below crossover to limit its phase cost.
	 */
	g->kp_w = m->j * wcs / m->kt;
	g->ki_w = g->kp_w * cfg->speed_zero_ratio * wcs;
}

static void configure_loops(struct mc_ctrl *c)
{
	const struct mc_ctrl_cfg *cfg = &c->cfg;
	const struct mc_pi_cfg pi_i = {
		.kp = c->gains.kp_i,
		.ki = c->gains.ki_i,
		.ts = cfg->ts,
		.out_min = -cfg->duty_max * 12.0f,
		.out_max = cfg->duty_max * 12.0f,
		.k_aw = 0.0f,
		.aw = cfg->aw,
		.b_sp = 1.0f,
	};
	const struct mc_pi_cfg pi_w = {
		.kp = c->gains.kp_w,
		.ki = c->gains.ki_w,
		.ts = cfg->ts * (float)cfg->speed_div,
		.out_min = -cfg->i_max,
		.out_max = cfg->i_max,
		.k_aw = 0.0f,
		.aw = cfg->aw,
		.b_sp = cfg->speed_sp_weight,
	};

	mc_pi_init(&c->pi_i, &pi_i);
	mc_pi_init(&c->pi_w, &pi_w);
}

void mc_ctrl_init(struct mc_ctrl *c, const struct mc_ctrl_cfg *cfg)
{
	c->cfg = *cfg;
	mc_ctrl_design(cfg, &c->gains);
	configure_loops(c);
	mc_enc_init(&c->enc, &cfg->enc);
	mc_isense_init(&c->isense, &cfg->isense);
	mc_isense_cal_begin(&c->isense);
	mc_iobs_init(&c->iobs, &cfg->iobs);
	mc_fault_init(&c->fm, &cfg->fault);

	c->mode = MC_MODE_DISABLED;
	c->state = MC_STATE_INIT;
	c->remote = false;
	c->setpoint = 0.0f;
	c->w_ref = 0.0f;
	c->i_ref = 0.0f;
	c->i_hat = 0.0f;
	c->i_bus = 0.0f;
	c->vm = 0.0f;
	c->vm_alpha = 1.0f - expf(-cfg->ts / cfg->vm_filter_tau);
	c->vm_init = false;
	c->duty = 0.0f;
	c->coast = true;
	c->now_us = 0U;
	c->ticks = 0U;
}

void mc_ctrl_set_gains(struct mc_ctrl *c, const struct mc_gains *g)
{
	c->gains = *g;
	configure_loops(c);
}

static void reset_loops(struct mc_ctrl *c)
{
	mc_pi_reset(&c->pi_i, 0.0f);
	mc_pi_reset(&c->pi_w, 0.0f);
	c->i_ref = 0.0f;
}

static void enter_safe_state(struct mc_ctrl *c)
{
	c->mode = MC_MODE_DISABLED;
	c->remote = false;
	c->setpoint = 0.0f;
	c->w_ref = 0.0f;
	reset_loops(c);
}

static float clampf(float x, float lim)
{
	return (x > lim) ? lim : ((x < -lim) ? -lim : x);
}

void mc_ctrl_fast_step(struct mc_ctrl *c, const struct mc_ctrl_in *in, struct mc_bridge_out *out)
{
	const struct mc_ctrl_cfg *cfg = &c->cfg;
	const float omega = mc_enc_motor_rad_s(&c->enc);

	c->now_us = in->now_us;

	/* 1. Measurements. */
	const float vm_raw = mc_vsense_volts(&cfg->vsense, in->vm_raw);

	if (!c->vm_init) {
		c->vm = vm_raw;
		c->vm_init = true;
	} else {
		c->vm += c->vm_alpha * (vm_raw - c->vm);
	}

	if (c->state == MC_STATE_INIT) {
		/* Offset calibration with the bridge in coast (zero current). */
		const enum mc_cal_status st = mc_isense_cal_add(&c->isense, in->isense_raw);

		if (st == MC_CAL_DONE) {
			c->state = MC_STATE_READY;
		} else if (st == MC_CAL_FAIL) {
			mc_fault_set(&c->fm, MC_FAULT_SENSOR);
			c->state = MC_STATE_FAULT;
		}
		c->duty = 0.0f;
		c->coast = true;
		mc_drv8871_map(MC_BRIDGE_COAST, 0.0f, cfg->decay, out);
		c->ticks++;
		return;
	}

	c->i_bus = mc_isense_amps(&c->isense, in->isense_raw);

	/* 2. Armature current estimate using what was applied last period. */
	c->i_hat = mc_iobs_update(&c->iobs, c->duty * c->vm, c->duty, omega, c->i_bus, c->coast);

	/* 3. Protection. */
	const struct mc_fault_in fin = {
		.now_us = in->now_us,
		.i_arm = c->i_hat,
		.vm = c->vm,
		.omega = omega,
		.driving = (c->mode != MC_MODE_DISABLED && c->mode != MC_MODE_BRAKE),
		.timeout_armed = c->remote && c->mode != MC_MODE_DISABLED,
	};

	if (mc_fault_update(&c->fm, &fin) != 0U) {
		if (c->state != MC_STATE_FAULT) {
			enter_safe_state(c);
			c->state = MC_STATE_FAULT;
		}
	}

	/* 4. Control. */
	enum mc_bridge_mode bmode = MC_BRIDGE_DRIVE;
	float duty = 0.0f;
	const float vm_safe = (c->vm > 1.0f) ? c->vm : 1.0f;

	switch (c->mode) {
	case MC_MODE_VOLTAGE:
		duty = clampf(c->setpoint, cfg->duty_max);
		break;
	case MC_MODE_CURRENT:
	case MC_MODE_SPEED: {
		if (c->mode == MC_MODE_CURRENT) {
			c->i_ref = clampf(c->setpoint, cfg->i_max);
		}
		const float vlim = cfg->duty_max * vm_safe;
		const float ff = cfg->emf_feedforward ? cfg->motor.ke * omega : 0.0f;

		mc_pi_set_limits(&c->pi_i, -vlim, vlim);
		const float v = mc_pi_step(&c->pi_i, c->i_ref, c->i_hat, ff);

		duty = v / vm_safe;
		break;
	}
	case MC_MODE_BRAKE:
		bmode = MC_BRIDGE_BRAKE;
		break;
	case MC_MODE_DISABLED:
	default:
		bmode = MC_BRIDGE_COAST;
		break;
	}

	mc_drv8871_map(bmode, duty, cfg->decay, out);
	c->coast = (bmode == MC_BRIDGE_COAST);
	c->duty = (bmode == MC_BRIDGE_DRIVE) ? duty : 0.0f;
	c->ticks++;
}

void mc_ctrl_speed_step(struct mc_ctrl *c, uint32_t enc_raw)
{
	mc_enc_update(&c->enc, enc_raw);

	if (c->mode == MC_MODE_SPEED) {
		c->i_ref = mc_pi_step(&c->pi_w, c->w_ref, mc_enc_motor_rad_s(&c->enc), 0.0f);
	}
}

enum mc_cmd_result mc_ctrl_command(struct mc_ctrl *c, enum mc_mode mode, float setpoint,
				   bool remote)
{
	const struct mc_ctrl_cfg *cfg = &c->cfg;

	if ((int)mode < 0 || mode >= MC_MODE_COUNT) {
		return MC_CMD_ERR_MODE;
	}
	if (setpoint != setpoint) {
		return MC_CMD_ERR_RANGE;
	}
	if (mode == MC_MODE_DISABLED) {
		enter_safe_state(c);
		if (c->state == MC_STATE_RUNNING) {
			c->state = MC_STATE_READY;
		}
		return MC_CMD_OK;
	}
	if (c->state == MC_STATE_INIT) {
		return MC_CMD_ERR_STATE;
	}
	if (c->state == MC_STATE_FAULT || mc_fault_active(&c->fm) != 0U) {
		return MC_CMD_ERR_FAULT;
	}

	switch (mode) {
	case MC_MODE_SPEED:
		if (fabsf(setpoint) > cfg->limits.max_speed_rpm) {
			return MC_CMD_ERR_RANGE;
		}
		break;
	case MC_MODE_CURRENT:
		if (fabsf(setpoint) > cfg->i_max) {
			return MC_CMD_ERR_RANGE;
		}
		break;
	case MC_MODE_VOLTAGE:
		if (fabsf(setpoint) > cfg->duty_max) {
			return MC_CMD_ERR_RANGE;
		}
		break;
	default:
		break;
	}

	if (mode != c->mode) {
		reset_loops(c);
	}
	if (remote) {
		mc_fault_cmd_received(&c->fm, c->now_us);
	}
	c->mode = mode;
	c->remote = remote;
	c->setpoint = setpoint;
	c->w_ref = (mode == MC_MODE_SPEED)
			   ? mc_rpm_out_to_rad_s_motor(setpoint, cfg->motor.gear_ratio)
			   : 0.0f;
	c->state = MC_STATE_RUNNING;
	return MC_CMD_OK;
}

uint32_t mc_ctrl_clear_faults(struct mc_ctrl *c)
{
	const struct mc_fault_in fin = {
		.now_us = c->now_us,
		.i_arm = c->i_hat,
		.vm = c->vm,
		.omega = mc_enc_motor_rad_s(&c->enc),
		.driving = false,
		.timeout_armed = false,
	};
	const uint32_t left = mc_fault_clear(&c->fm, &fin);

	if (left == 0U && c->state == MC_STATE_FAULT) {
		c->state = MC_STATE_READY;
	}
	return left;
}

void mc_ctrl_get_status(const struct mc_ctrl *c, struct mc_ctrl_status *s)
{
	s->mode = c->mode;
	s->state = c->state;
	s->faults = mc_fault_active(&c->fm);
	s->remote = c->remote;
	s->setpoint = c->setpoint;
	s->omega = mc_enc_motor_rad_s(&c->enc);
	s->speed_rpm = mc_enc_output_rpm(&c->enc);
	s->i_ref = c->i_ref;
	s->i_hat = c->i_hat;
	s->i_bus = c->i_bus;
	s->vm = c->vm;
	s->duty = c->duty;
	s->position_rev = mc_enc_output_rev(&c->enc);
	s->ticks = c->ticks;
	s->trip_count = c->fm.trip_count;
}

const char *mc_mode_name(enum mc_mode mode)
{
	static const char *const names[] = {"disabled", "speed", "current", "voltage", "brake"};

	return ((unsigned int)mode < MC_MODE_COUNT) ? names[mode] : "?";
}

const char *mc_state_name(enum mc_node_state st)
{
	static const char *const names[] = {"init", "ready", "running", "fault"};

	return ((unsigned int)st <= MC_STATE_FAULT) ? names[st] : "?";
}
