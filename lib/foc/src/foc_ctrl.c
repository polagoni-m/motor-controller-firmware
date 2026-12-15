/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include "foc/foc_ctrl.h"

void foc_default_cfg(struct foc_cfg *cfg)
{
	memset(cfg, 0, sizeof(*cfg));

	/* Generic small 4-pole inner-rotor PMSM on an 18 V (5S Li-ion) bus;
	 * typical datasheet-style values, see docs/foc.md. Must match the
	 * plant defaults in sim/plant/src/pmsm.c (the plant is the "real"
	 * motor; these are the firmware's nominal model).
	 */
	cfg->motor.rs = 0.035f;
	cfg->motor.ld = 45e-6f;
	cfg->motor.lq = 55e-6f;
	cfg->motor.lambda = 3.2e-3f;
	cfg->motor.pp = 2.0f;
	cfg->motor.j = 1.2e-5f;
	cfg->motor.b = 8e-6f;

	cfg->ts = 50e-6f;
	cfg->speed_div = 10U;

	cfg->current_bw_hz = 1000.0f;
	cfg->decouple = true;
	cfg->m_max = 0.96f;
	cfg->delay_comp = 1.5f;
	cfg->i_max = 40.0f;

	cfg->speed_bw_hz = 40.0f;
	cfg->speed_zero_ratio = 4.0f;
	cfg->speed_b = 0.6f;
	cfg->speed_k_aw = 400.0f;
	cfg->speed_slew_rpm_s = 0.0f;
	cfg->speed_max_rpm = 16000.0f;

	/* 12-bit ADC, 3.3 V, 33 mV/A around mid-scale (+-50 A); VDC / 11 */
	cfg->i_lsb_a = 3.3f / 4096.0f / 0.033f;
	cfg->adc_mid = 2048U;
	cfg->vdc_lsb_v = 3.3f / 4096.0f * 11.0f;
	cfg->calib_samples = 1000U;
	cfg->enc_cpr = 4096U;
	cfg->enc_pll_hz = 250.0f;

	cfg->align_current = 10.0f;
	cfg->align_time_s = 0.3f;
	cfg->align_damping = 0.3f;

	cfg->obs.emf_lpf_hz = 1500.0f;
	cfg->obs.pll_hz = 100.0f;
	cfg->obs.min_speed = foc_rpm_to_rad_s(1000.0f) * 2.0f;
	cfg->obs.lock_err = 0.15f;
	cfg->obs.lock_count = 200U;
	cfg->deadtime_frac = 0.01f; /* 500 ns at 20 kHz */
	cfg->hybrid_up_rpm = 2000.0f;
	cfg->hybrid_down_rpm = 1500.0f;

	cfg->if_current = 12.0f;
	cfg->if_accel_rpm_s = 3000.0f;
	cfg->if_handover_rpm = 1500.0f;
	cfg->if_fail_rpm = 3000.0f;
	cfg->handover_id_ramp_s = 0.02f;
	cfg->handover_slew_rpm_s = 10000.0f;

	cfg->deadtime_comp = true;
	cfg->i_trip = 45.0f;
	cfg->vdc_min = 12.0f;
	cfg->vdc_max = 22.0f;
	cfg->enc_fallback = true;
	cfg->enc_frozen_s = 0.002f;
	cfg->enc_frozen_counts = 16.0f;
	cfg->enc_stuck_s = 0.010f;
	cfg->enc_stuck_i = 20.0f;
	cfg->enc_mismatch_rad = 0.6f;
	cfg->enc_mismatch_s = 0.005f;
	cfg->stall_time_s = 0.1f;
	cfg->stall_rpm = 100.0f;

	cfg->src = FOC_SRC_ENCODER;
}

void foc_design(const struct foc_cfg *cfg, struct foc_gains *g)
{
	const struct foc_motor *m = &cfg->motor;
	const float wc = FOC_TWO_PI * cfg->current_bw_hz;
	const float kt = 1.5f * m->pp * m->lambda;
	const float ww = FOC_TWO_PI * cfg->speed_bw_hz;

	/* PI zero at Rs/L cancels the electrical pole: the open loop becomes
	 * wc / s and the closed loop first order with bandwidth wc.
	 */
	g->kp_d = wc * m->ld;
	g->ki_d = wc * m->rs;
	g->kp_q = wc * m->lq;
	g->ki_q = wc * m->rs;
	/* Speed: plant Kt / (J s) with the current loop taken as unity;
	 * crossover ww, PI zero ww / ratio.
	 */
	g->kp_w = ww * m->j / kt;
	g->ki_w = g->kp_w * ww / cfg->speed_zero_ratio;
}

static float clampf(float x, float lo, float hi)
{
	return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static float softsign(float x, float band)
{
	return clampf(x / band, -1.0f, 1.0f);
}

static uint32_t samples(const struct foc_ctrl *c, float t)
{
	return (uint32_t)(t / c->cfg.ts + 0.5f);
}

static void reset_loops(struct foc_ctrl *c)
{
	mc_pi_reset(&c->pi_d, 0.0f);
	mc_pi_reset(&c->pi_q, 0.0f);
	mc_pi_reset(&c->pi_w, 0.0f);
	c->id_ref = 0.0f;
	c->iq_ref = 0.0f;
	c->id_ramp_step = 0.0f;
	c->handover_ramp = false;
	c->v_dq.d = 0.0f;
	c->v_dq.q = 0.0f;
	c->stall_n = 0U;
	c->stuck_n = 0U;
}

static void set_state(struct foc_ctrl *c, enum foc_state st)
{
	c->state = st;
	c->st_n = 0U;
}

static void trip(struct foc_ctrl *c, uint8_t fault)
{
	c->faults |= fault;
	c->mode = FOC_MODE_DISABLED;
	c->used = FOC_USED_NONE;
	set_state(c, FOC_ST_FAULT);
	reset_loops(c);
}

void foc_ctrl_init(struct foc_ctrl *c, const struct foc_cfg *cfg)
{
	memset(c, 0, sizeof(*c));
	c->cfg = *cfg;
	foc_design(cfg, &c->g);

	const struct mc_pi_cfg pd = {
		.kp = c->g.kp_d, .ki = c->g.ki_d, .ts = cfg->ts,
		.out_min = -1.0f, .out_max = 1.0f, .aw = MC_AW_BACKCALC,
	};
	const struct mc_pi_cfg pq = {
		.kp = c->g.kp_q, .ki = c->g.ki_q, .ts = cfg->ts,
		.out_min = -1.0f, .out_max = 1.0f, .aw = MC_AW_BACKCALC,
	};
	const struct mc_pi_cfg pw = {
		.kp = c->g.kp_w, .ki = c->g.ki_w, .ts = cfg->ts * (float)cfg->speed_div,
		.out_min = -cfg->i_max, .out_max = cfg->i_max, .aw = MC_AW_BACKCALC,
		.b_sp = cfg->speed_b, .k_aw = cfg->speed_k_aw,
	};

	mc_pi_init(&c->pi_d, &pd);
	mc_pi_init(&c->pi_q, &pq);
	mc_pi_init(&c->pi_w, &pw);

	struct foc_obs_cfg oc = cfg->obs;

	oc.rs = cfg->motor.rs;
	oc.ld = cfg->motor.ld;
	oc.lq = cfg->motor.lq;
	oc.lambda = cfg->motor.lambda;
	oc.ts = cfg->ts;
	foc_obs_init(&c->obs, &oc);
	foc_pll_init(&c->enc_pll, FOC_TWO_PI * cfg->enc_pll_hz, cfg->ts);

	c->mode = FOC_MODE_DISABLED;
	c->state = FOC_ST_INIT;
	c->dir = 1;
	c->vdc = 0.0f;
}

/* ---- sensing -------------------------------------------------------- */

static void sense(struct foc_ctrl *c, const struct foc_in *in)
{
	const struct foc_cfg *cf = &c->cfg;

	if (c->state == FOC_ST_INIT) {
		c->cal_sum_a += in->ia_raw;
		c->cal_sum_b += in->ib_raw;
		c->cal_n++;
		if (c->cal_n >= cf->calib_samples) {
			c->off_a = (float)c->cal_sum_a / (float)c->cal_n;
			c->off_b = (float)c->cal_sum_b / (float)c->cal_n;
			set_state(c, FOC_ST_READY);
		}
	}
	const float off_a = (c->state == FOC_ST_INIT) ? (float)cf->adc_mid : c->off_a;
	const float off_b = (c->state == FOC_ST_INIT) ? (float)cf->adc_mid : c->off_b;

	/* a code at either rail means the current is beyond the sensed range */
	c->adc_rail = (in->ia_raw <= 1U || in->ia_raw >= 4094U || in->ib_raw <= 1U ||
		       in->ib_raw >= 4094U);
	c->ia = ((float)in->ia_raw - off_a) * cf->i_lsb_a;
	c->ib = ((float)in->ib_raw - off_b) * cf->i_lsb_a;
	c->ic = -c->ia - c->ib;
	c->i_ab = foc_clarke2(c->ia, c->ib);

	const float v = (float)in->vdc_raw * cf->vdc_lsb_v;

	/* about 0.5 ms time constant */
	c->vdc = (c->vdc <= 0.0f) ? v : c->vdc + 0.1f * (v - c->vdc);
}

static void encoder(struct foc_ctrl *c, uint32_t raw)
{
	const int32_t cpr = (int32_t)c->cfg.enc_cpr;
	const uint16_t r16 = (uint16_t)raw;

	if (!c->enc_init) {
		c->enc_last = r16;
		c->enc_pos = (int32_t)(r16 % (uint16_t)cpr);
		c->enc_init = true;
	}
	const int16_t d = (int16_t)(uint16_t)(r16 - c->enc_last);

	c->enc_last = r16;
	c->enc_pos = (c->enc_pos + d) % cpr;
	if (c->enc_pos < 0) {
		c->enc_pos += cpr;
	}
	c->enc_still = (d == 0) ? c->enc_still + 1U : 0U;

	int32_t rel = (c->enc_pos - c->enc_off) % cpr;

	if (rel < 0) {
		rel += cpr;
	}
	c->theta_enc = foc_wrap_2pi(c->cfg.motor.pp * FOC_TWO_PI * (float)rel / (float)cpr);
	foc_pll_step(&c->enc_pll, c->theta_enc);
}

/* Voltage that acted over the period which ended at this sample: the
 * duties commanded two samples ago, less the dead-time error, which
 * opposes the phase current.
 */
static struct foc_ab applied_voltage(const struct foc_ctrl *c, const struct foc_ab *i_mid)
{
	const struct foc_abc im = foc_inv_clarke(*i_mid);
	const float *d = c->duty_hist[1];
	const float k = c->cfg.deadtime_frac;
	const float va = (d[0] - k * softsign(im.a, 0.5f)) * c->vdc;
	const float vb = (d[1] - k * softsign(im.b, 0.5f)) * c->vdc;
	const float vc = (d[2] - k * softsign(im.c, 0.5f)) * c->vdc;

	return foc_clarke3(va, vb, vc);
}

static bool protect(struct foc_ctrl *c)
{
	const struct foc_cfg *cf = &c->cfg;

	if (c->state == FOC_ST_INIT) {
		return false;
	}
	if (fabsf(c->ia) > cf->i_trip || fabsf(c->ib) > cf->i_trip || fabsf(c->ic) > cf->i_trip ||
	    c->adc_rail) {
		trip(c, FOC_FAULT_OC);
		return true;
	}
	if (c->vdc > cf->vdc_max) {
		trip(c, FOC_FAULT_OV);
		return true;
	}
	if (c->vdc < cf->vdc_min) {
		trip(c, FOC_FAULT_UV);
		return true;
	}
	return false;
}

/* ---- angle selection and supervision --------------------------------- */

static bool active(const struct foc_ctrl *c)
{
	return c->state == FOC_ST_ALIGN || c->state == FOC_ST_STARTUP ||
	       c->state == FOC_ST_RUN;
}

/* Sensorless start-up begins with a pre-alignment: a voltage vector on
 * the start angle. Under voltage control the back-EMF of a swinging rotor
 * drives a braking current, which damps the swing (under current control
 * it would not be damped).
 */
static bool prealign(const struct foc_ctrl *c)
{
	return c->state == FOC_ST_STARTUP && c->st_n < samples(c, c->cfg.align_time_s);
}

static void start_handover(struct foc_ctrl *c)
{
	const float delta = foc_wrap_pi(c->theta_if - c->obs.theta);
	const float s = sinf(delta);
	const float co = cosf(delta);
	/* the same current / voltage vectors seen from the observer frame */
	const float id_new = c->id_ref * co - c->iq_ref * s;
	const float iq_new = c->id_ref * s + c->iq_ref * co;
	const float vi_d = c->pi_d.integ * co - c->pi_q.integ * s;
	const float vi_q = c->pi_d.integ * s + c->pi_q.integ * co;

	c->pi_d.integ = vi_d;
	c->pi_q.integ = vi_q;
	c->id_ref = id_new;
	c->id_ramp_step = -id_new / (float)samples(c, c->cfg.handover_id_ramp_s);
	mc_pi_reset(&c->pi_w, iq_new);
	c->iq_ref = iq_new;
	c->rpm_ramp = foc_rad_s_to_rpm(c->obs.omega / c->cfg.motor.pp);
	c->handover_ramp = true;
	c->used = FOC_USED_OBSERVER;
	set_state(c, FOC_ST_RUN);
}

static void supervise_encoder(struct foc_ctrl *c)
{
	const struct foc_cfg *cf = &c->cfg;

	if (c->state != FOC_ST_RUN || cf->src == FOC_SRC_SENSORLESS || c->enc_lost ||
	    c->mode == FOC_MODE_VOLTAGE) {
		c->mismatch_n = 0U;
		return;
	}
	const bool ov = foc_obs_valid(&c->obs);
	bool lost = false;

	/* a frozen encoder is caught by the counts it should have produced at
	 * the observer's speed (fast at high speed), or by the time limit
	 */
	if (c->enc_still == 0U || !ov) {
		c->enc_missed = 0.0f;
	} else {
		c->enc_missed += fabsf(c->obs.omega) / cf->motor.pp * (float)cf->enc_cpr /
				 FOC_TWO_PI * cf->ts;
	}
	if (ov && (c->enc_still >= samples(c, cf->enc_frozen_s) ||
		   c->enc_missed >= cf->enc_frozen_counts)) {
		lost = true;
	}
	if (ov && fabsf(foc_wrap_pi(c->theta_enc - c->obs.theta)) > cf->enc_mismatch_rad) {
		c->mismatch_n++;
	} else {
		c->mismatch_n = 0U;
	}
	if (c->mismatch_n >= samples(c, cf->enc_mismatch_s)) {
		lost = true;
	}
	if (!lost) {
		return;
	}
	if (cf->enc_fallback && ov) {
		c->enc_lost = true;
		c->warnings |= FOC_WARN_ENC_FALLBACK;
		c->used = FOC_USED_OBSERVER;
	} else {
		trip(c, FOC_FAULT_ENC);
	}
}

static void select_angle(struct foc_ctrl *c)
{
	const struct foc_cfg *cf = &c->cfg;
	const float pp = cf->motor.pp;

	switch (c->state) {
	case FOC_ST_ALIGN:
		c->used = FOC_USED_FORCED;
		c->theta = (c->st_n < samples(c, 0.4f * cf->align_time_s)) ? (0.5f * FOC_PI) : 0.0f;
		c->omega_e = 0.0f;
		break;
	case FOC_ST_STARTUP: {
		const float acc = foc_rpm_to_rad_s(cf->if_accel_rpm_s) * pp;

		if (!prealign(c)) {
			c->omega_if += (float)c->dir * acc * cf->ts;
			c->theta_if = foc_wrap_2pi(c->theta_if + c->omega_if * cf->ts);
		}
		c->used = FOC_USED_FORCED;
		c->theta = c->theta_if;
		c->omega_e = 0.0f; /* no back-EMF feed-forward in the wrong frame */
		break;
	}
	case FOC_ST_RUN:
		if (c->mode == FOC_MODE_VOLTAGE) {
			c->used = c->enc_cal ? FOC_USED_ENCODER : FOC_USED_FORCED;
		} else if (cf->src == FOC_SRC_SENSORLESS || c->enc_lost) {
			c->used = FOC_USED_OBSERVER;
		} else if (cf->src == FOC_SRC_HYBRID) {
			const float rpm_obs = fabsf(foc_rad_s_to_rpm(c->obs.omega / pp));

			if (c->used != FOC_USED_OBSERVER && foc_obs_valid(&c->obs) &&
			    rpm_obs >= cf->hybrid_up_rpm) {
				c->used = FOC_USED_OBSERVER;
			} else if (c->used == FOC_USED_OBSERVER &&
				   (rpm_obs < cf->hybrid_down_rpm || !foc_obs_valid(&c->obs))) {
				c->used = FOC_USED_ENCODER;
			} else if (c->used != FOC_USED_OBSERVER) {
				c->used = FOC_USED_ENCODER;
			}
		} else {
			c->used = FOC_USED_ENCODER;
		}
		if (c->used == FOC_USED_OBSERVER) {
			c->theta = c->obs.theta;
			c->omega_e = c->obs.omega;
		} else if (c->used == FOC_USED_ENCODER) {
			c->theta = c->theta_enc;
			c->omega_e = c->enc_pll.integ;
		} else {
			c->theta = 0.0f;
			c->omega_e = 0.0f;
		}
		break;
	default:
		c->used = FOC_USED_NONE;
		c->theta = c->theta_enc;
		c->omega_e = 0.0f;
		break;
	}
}

static void sequence(struct foc_ctrl *c)
{
	const struct foc_cfg *cf = &c->cfg;
	const float pp = cf->motor.pp;

	if (c->state == FOC_ST_ALIGN && c->st_n >= samples(c, cf->align_time_s)) {
		/* rotor d-axis now at electrical angle 0 */
		c->enc_off = c->enc_pos;
		c->enc_cal = true;
		foc_pll_reset(&c->enc_pll, 0.0f, c->enc_pll.integ);
		foc_obs_reset(&c->obs, 0.0f, 0.0f);
		reset_loops(c);
		c->rpm_ramp = 0.0f;
		c->used = FOC_USED_ENCODER;
		set_state(c, FOC_ST_RUN);
	} else if (c->state == FOC_ST_STARTUP) {
		const float w_if = fabsf(c->omega_if);
		const float w_ho = foc_rpm_to_rad_s(cf->if_handover_rpm) * pp;

		if (!prealign(c) && w_if >= w_ho && foc_obs_valid(&c->obs) &&
		    fabsf(c->obs.omega - c->omega_if) < 0.25f * w_if) {
			start_handover(c);
		} else if (w_if > foc_rpm_to_rad_s(cf->if_fail_rpm) * pp) {
			trip(c, FOC_FAULT_STARTUP);
		}
	} else if (c->state == FOC_ST_RUN && c->used == FOC_USED_OBSERVER &&
		   !foc_obs_valid(&c->obs)) {
		/* running on the observer and it lost lock (or speed fell
		 * below its range): 20 ms grace, then stop
		 */
		if (c->st_n > samples(c, 0.02f)) {
			trip(c, FOC_FAULT_OBS);
		}
	} else if (c->state == FOC_ST_RUN && c->used == FOC_USED_OBSERVER) {
		c->st_n = 0U; /* reuse st_n as the observer-invalid timer */
	}
}

/* ---- control ----------------------------------------------------------- */

static void refs(struct foc_ctrl *c)
{
	const struct foc_cfg *cf = &c->cfg;

	switch (c->state) {
	case FOC_ST_ALIGN: {
		const float ramp = clampf((float)c->st_n /
					  (0.2f * cf->align_time_s / cf->ts), 0.0f, 1.0f);

		c->id_ref = ramp * cf->align_current;
		/* active damping of the rotor swing with the encoder speed */
		c->iq_ref = clampf(-cf->align_damping * c->enc_pll.integ / cf->motor.pp,
				   -cf->align_current, cf->align_current);
		break;
	}
	case FOC_ST_STARTUP:
		/* current on the d-axis of the I-f frame: the rotor, aligned
		 * to it by the pre-alignment, follows with a small lag
		 */
		c->id_ref = cf->if_current;
		c->iq_ref = 0.0f;
		break;
	case FOC_ST_RUN:
		if (c->mode == FOC_MODE_CURRENT) {
			c->id_ref = c->sp_a;
			c->iq_ref = c->sp_b;
		} else if (c->mode == FOC_MODE_SPEED && c->id_ramp_step != 0.0f) {
			/* after the sensorless handover */
			c->id_ref += c->id_ramp_step;
			if ((c->id_ramp_step > 0.0f && c->id_ref >= 0.0f) ||
			    (c->id_ramp_step < 0.0f && c->id_ref <= 0.0f)) {
				c->id_ref = 0.0f;
				c->id_ramp_step = 0.0f;
			}
		} else if (c->mode == FOC_MODE_SPEED) {
			c->id_ref = 0.0f;
		}
		break;
	default:
		break;
	}
}

static void current_loop(struct foc_ctrl *c, struct foc_out *out)
{
	const struct foc_cfg *cf = &c->cfg;
	const struct foc_motor *m = &cf->motor;
	const float s = sinf(c->theta);
	const float co = cosf(c->theta);

	c->i_dq = foc_park(c->i_ab, s, co);

	const float vmax = cf->m_max * c->vdc * FOC_INV_SQRT3;
	bool vlim;

	if (c->mode == FOC_MODE_VOLTAGE && c->state == FOC_ST_RUN) {
		c->v_dq.d = c->sp_a;
		c->v_dq.q = c->sp_b;
		vlim = foc_circle_limit_dpri(&c->v_dq, vmax);
	} else if (prealign(c)) {
		const float ramp = clampf((float)c->st_n /
					  (0.3f * cf->align_time_s / cf->ts), 0.0f, 1.0f);

		c->v_dq.d = ramp * m->rs * cf->if_current;
		c->v_dq.q = 0.0f;
		vlim = false;
		/* bumpless start of the current loop afterwards */
		mc_pi_reset(&c->pi_d, c->v_dq.d);
		mc_pi_reset(&c->pi_q, 0.0f);
	} else {
		const float w = cf->decouple ? c->omega_e : 0.0f;
		const float ff_d = cf->decouple ? -w * m->lq * c->i_dq.q : 0.0f;
		const float ff_q = cf->decouple ? w * (m->ld * c->i_dq.d + m->lambda) : 0.0f;

		mc_pi_set_limits(&c->pi_d, -vmax, vmax);
		c->v_dq.d = mc_pi_step(&c->pi_d, c->id_ref, c->i_dq.d, ff_d);

		const float qmax = sqrtf(fmaxf(0.0f, vmax * vmax - c->v_dq.d * c->v_dq.d));

		mc_pi_set_limits(&c->pi_q, -qmax, qmax);
		c->v_dq.q = mc_pi_step(&c->pi_q, c->iq_ref, c->i_dq.q, ff_q);
		vlim = c->pi_d.saturated || c->pi_q.saturated;
	}
	if (vlim) {
		c->vlim_count++;
	}

	/* the vector is applied from the next PWM period on: advance the
	 * angle to the middle of that period
	 */
	const float w_adv = (c->state == FOC_ST_STARTUP) ? c->omega_if : c->omega_e;
	const float th_out = c->theta + cf->delay_comp * w_adv * cf->ts;
	const struct foc_ab v_ab = foc_inv_park(c->v_dq, sinf(th_out), cosf(th_out));
	struct foc_svm_out svm;

	(void)foc_svpwm(v_ab, c->vdc, &svm);
	if (svm.clipped) {
		c->ovm_count++;
	}
	c->m = svm.m;
	if (cf->deadtime_comp) {
		/* add back the average dead-time loss, in the direction of
		 * each phase current
		 */
		const float k = cf->deadtime_frac;

		svm.da = clampf(svm.da + k * softsign(c->ia, 0.5f), 0.0f, 1.0f);
		svm.db = clampf(svm.db + k * softsign(c->ib, 0.5f), 0.0f, 1.0f);
		svm.dc = clampf(svm.dc + k * softsign(c->ic, 0.5f), 0.0f, 1.0f);
	}
	out->da = svm.da;
	out->db = svm.db;
	out->dc = svm.dc;
	out->enable = true;
}

void foc_ctrl_fast_step(struct foc_ctrl *c, const struct foc_in *in, struct foc_out *out)
{
	c->ticks++;
	c->st_n++;

	const struct foc_ab i_prev = c->i_prev_ab;

	sense(c, in);
	encoder(c, in->enc_raw);
	(void)protect(c);

	/* observer: needs the voltage of a period with the outputs on */
	if (c->en_hist[1] && c->en_hist[0]) {
		const struct foc_ab i_mid = {0.5f * (c->i_ab.alpha + i_prev.alpha),
					     0.5f * (c->i_ab.beta + i_prev.beta)};

		foc_obs_set_dir(&c->obs, c->dir);
		foc_obs_step(&c->obs, applied_voltage(c, &i_mid), c->i_ab);
	} else if (!c->en_hist[0]) {
		foc_obs_reset(&c->obs, c->enc_cal ? c->theta_enc : 0.0f, 0.0f);
	}
	c->i_prev_ab = c->i_ab;

	supervise_encoder(c);
	select_angle(c);
	sequence(c);

	if (active(c) && c->mode != FOC_MODE_DISABLED) {
		refs(c);
		current_loop(c, out);
	} else {
		out->da = out->db = out->dc = 0.5f;
		out->enable = false;
		c->m = 0.0f;
	}

	/* duty history for the observer's applied voltage */
	for (int k = 0; k < 3; k++) {
		c->duty_hist[1][k] = c->duty_hist[0][k];
	}
	c->en_hist[1] = c->en_hist[0];
	c->duty_hist[0][0] = out->da;
	c->duty_hist[0][1] = out->db;
	c->duty_hist[0][2] = out->dc;
	c->en_hist[0] = out->enable;
	c->out = *out;
}

void foc_ctrl_speed_step(struct foc_ctrl *c)
{
	const struct foc_cfg *cf = &c->cfg;
	const float pp = cf->motor.pp;

	if (c->state != FOC_ST_RUN || c->mode != FOC_MODE_SPEED) {
		c->stall_n = 0U;
		c->stuck_n = 0U;
		return;
	}
	const float w_e = (c->used == FOC_USED_OBSERVER) ? c->obs.omega : c->enc_pll.integ;
	const float w_m = w_e / pp;
	const float tw = cf->ts * (float)cf->speed_div;

	/* reference slew */
	const float target = c->sp_a;
	const float slew = c->handover_ramp ? cf->handover_slew_rpm_s : cf->speed_slew_rpm_s;

	if (slew > 0.0f) {
		const float step = slew * tw;

		c->rpm_ramp += clampf(target - c->rpm_ramp, -step, step);
	} else {
		c->rpm_ramp = target;
	}
	if (c->handover_ramp && c->rpm_ramp == target) {
		c->handover_ramp = false;
	}

	const float ilim = sqrtf(fmaxf(0.0f, cf->i_max * cf->i_max - c->id_ref * c->id_ref));

	mc_pi_set_limits(&c->pi_w, -ilim, ilim);
	c->iq_ref = mc_pi_step(&c->pi_w, foc_rpm_to_rad_s(c->rpm_ramp), w_m, 0.0f);

	/* stall: current at the limit and no rotation */
	if (fabsf(c->iq_ref) >= 0.95f * ilim &&
	    fabsf(foc_rad_s_to_rpm(w_m)) < cf->stall_rpm) {
		c->stall_n++;
	} else {
		c->stall_n = 0U;
	}
	/* below the observer range a frozen encoder makes the speed loop push
	 * torque current into a stationary angle and the rotor swings about
	 * it. 20 A (0.19 N m) accelerates the unloaded rotor at 16000 rad/s^2,
	 * about 5 counts in 1 ms and 520 in 10 ms, so no count for 10 ms at
	 * that current means a lost encoder or a jammed rotor: stop either
	 * way, without waiting for the stall time.
	 */
	if (c->used == FOC_USED_ENCODER && fabsf(c->iq_ref) >= cf->enc_stuck_i) {
		if (c->stuck_n == 0U || c->enc_pos != c->stuck_pos) {
			c->stuck_pos = c->enc_pos;
			c->stuck_n = 0U;
		}
		c->stuck_n++;
		if ((float)(c->stuck_n - 1U) * tw >= cf->enc_stuck_s) {
			trip(c, FOC_FAULT_ENC);
			return;
		}
	} else {
		c->stuck_n = 0U;
	}
	if ((float)c->stall_n * tw >= cf->stall_time_s) {
		const bool frozen = (float)c->enc_still * cf->ts >= cf->stall_time_s;

		trip(c, (frozen && c->used == FOC_USED_ENCODER) ? FOC_FAULT_ENC : FOC_FAULT_STALL);
	}
}

enum foc_cmd_result foc_ctrl_command(struct foc_ctrl *c, enum foc_mode mode, float a, float b)
{
	const struct foc_cfg *cf = &c->cfg;

	if (mode == FOC_MODE_DISABLED) {
		c->mode = FOC_MODE_DISABLED;
		if (c->state != FOC_ST_FAULT && c->state != FOC_ST_INIT) {
			set_state(c, FOC_ST_READY);
		}
		reset_loops(c);
		c->used = FOC_USED_NONE;
		return FOC_CMD_OK;
	}
	if (c->faults != 0U || c->state == FOC_ST_FAULT) {
		return FOC_CMD_ERR_FAULT;
	}
	if (c->state == FOC_ST_INIT) {
		return FOC_CMD_ERR_STATE;
	}
	switch (mode) {
	case FOC_MODE_SPEED:
		if (fabsf(a) > cf->speed_max_rpm) {
			return FOC_CMD_ERR_RANGE;
		}
		break;
	case FOC_MODE_CURRENT:
		if (sqrtf(a * a + b * b) > cf->i_max) {
			return FOC_CMD_ERR_RANGE;
		}
		if (cf->src == FOC_SRC_SENSORLESS) {
			return FOC_CMD_ERR_STATE;
		}
		break;
	case FOC_MODE_VOLTAGE:
		if (sqrtf(a * a + b * b) > c->vdc * FOC_INV_SQRT3) {
			return FOC_CMD_ERR_RANGE;
		}
		break;
	default:
		return FOC_CMD_ERR_RANGE;
	}

	const enum foc_mode prev = c->mode;

	c->sp_a = a;
	c->sp_b = b;
	c->mode = mode;

	if (c->state == FOC_ST_READY) {
		reset_loops(c);
		c->rpm_ramp = 0.0f;
		if (mode == FOC_MODE_VOLTAGE) {
			set_state(c, FOC_ST_RUN);
		} else if (cf->src == FOC_SRC_SENSORLESS) {
			if (a == 0.0f) {
				c->mode = FOC_MODE_DISABLED;
				return FOC_CMD_OK;
			}
			c->dir = (a < 0.0f) ? -1 : 1;
			c->theta_if = 0.0f;
			c->omega_if = 0.0f;
			set_state(c, FOC_ST_STARTUP);
		} else if (!c->enc_cal) {
			set_state(c, FOC_ST_ALIGN);
		} else {
			c->used = FOC_USED_ENCODER;
			set_state(c, FOC_ST_RUN);
		}
	} else if (c->state == FOC_ST_RUN && prev != mode) {
		/* bumpless switch between current and speed control */
		if (mode == FOC_MODE_SPEED) {
			mc_pi_reset(&c->pi_w, c->iq_ref);
			c->rpm_ramp = foc_rad_s_to_rpm(c->omega_e / cf->motor.pp);
		}
	}
	if (mode == FOC_MODE_SPEED && a != 0.0f && c->state != FOC_ST_STARTUP) {
		c->dir = (a < 0.0f) ? -1 : 1;
	}
	return FOC_CMD_OK;
}

uint8_t foc_ctrl_clear_faults(struct foc_ctrl *c)
{
	if (c->state == FOC_ST_FAULT) {
		c->faults = 0U;
		c->warnings = 0U;
		c->enc_lost = false;
		set_state(c, FOC_ST_READY);
	}
	return c->faults;
}

int foc_ctrl_set_source(struct foc_ctrl *c, enum foc_angle_src src)
{
	if (active(c)) {
		return -1;
	}
	c->cfg.src = src;
	return 0;
}

void foc_ctrl_get_status(const struct foc_ctrl *c, struct foc_status *s)
{
	const float pp = c->cfg.motor.pp;
	const float w_e = (c->used == FOC_USED_OBSERVER) ? c->obs.omega : c->enc_pll.integ;

	s->mode = c->mode;
	s->state = c->state;
	s->src = c->cfg.src;
	s->used = c->used;
	s->faults = c->faults;
	s->warnings = c->warnings;
	s->rpm_ref = (c->mode == FOC_MODE_SPEED) ? c->rpm_ramp : 0.0f;
	s->rpm = foc_rad_s_to_rpm(w_e / pp);
	s->id_ref = c->id_ref;
	s->iq_ref = c->iq_ref;
	s->id = c->i_dq.d;
	s->iq = c->i_dq.q;
	s->vd = c->v_dq.d;
	s->vq = c->v_dq.q;
	s->vdc = c->vdc;
	s->m = c->m;
	s->theta = c->theta;
	s->theta_enc = c->theta_enc;
	s->theta_obs = c->obs.theta;
	s->obs_err_enc = foc_wrap_pi(c->obs.theta - c->theta_enc);
	s->rpm_enc = foc_rad_s_to_rpm(c->enc_pll.integ / pp);
	s->rpm_obs = foc_rad_s_to_rpm(c->obs.omega / pp);
	s->obs_locked = c->obs.locked;
	s->enc_calibrated = c->enc_cal;
	s->ia = c->ia;
	s->ib = c->ib;
	s->ic = c->ic;
	s->ticks = c->ticks;
	s->ovm_count = c->ovm_count;
	s->vlim_count = c->vlim_count;
}

const char *foc_state_name(enum foc_state st)
{
	static const char *const n[] = {"init", "ready", "align", "startup", "run", "fault"};

	return ((unsigned int)st < 6U) ? n[st] : "?";
}

const char *foc_used_name(enum foc_angle_used u)
{
	static const char *const n[] = {"none", "forced", "encoder", "observer"};

	return ((unsigned int)u < 4U) ? n[u] : "?";
}
