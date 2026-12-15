/*
 * PMSM plant model checks against closed-form results.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include <zephyr/ztest.h>

#include "plant/pmsm.h"

#define TWO_PI_D 6.283185307179586

static void ideal_params(struct pmsm_params *p)
{
	pmsm_default_params(p);
	p->t_dead = 0.0;   /* no dead-time error */
	p->r_bat = 0.0;    /* stiff bus */
	p->adc_noise_lsb = 0.0;
	p->off_err_a = 0.0;
	p->off_err_b = 0.0;
}

static void run(struct pmsm *m, double t)
{
	const int n = (int)(t / m->p.t_pwm + 0.5);

	for (int k = 0; k < n; k++) {
		pmsm_advance_period(m);
	}
	pmsm_sample(m);
}

/* duties that apply the phase-voltage vector (alpha, beta) */
static void set_vab(struct pmsm *m, double va, double vb)
{
	const double a = va, b = -0.5 * va + 0.8660254037844386 * vb,
		     c = -0.5 * va - 0.8660254037844386 * vb;
	const double vdc = m->p.vbat;

	pmsm_set_duty(m, 0.5 + a / vdc, 0.5 + b / vdc, 0.5 + c / vdc, true);
}

ZTEST(pmsm_plant, test_locked_rotor_dc_current_and_torque)
{
	struct pmsm_params p;
	struct pmsm m;

	ideal_params(&p);
	p.theta_m0 = 0.0; /* d-axis on phase a */
	pmsm_init(&m, &p);
	pmsm_set_locked(&m, true);
	/* 0.35 V on the q-axis (beta at theta_e = 0): iq = V / Rs = 10 A */
	set_vab(&m, 0.0, 0.35);
	run(&m, 0.02); /* >> Lq / Rs = 1.6 ms */
	zassert_within(m.id, 0.0, 0.01, "id %g", m.id);
	zassert_within(m.iq, 10.0, 0.01, "iq %g", m.iq);
	/* Te = 1.5 pp lambda iq */
	zassert_within(m.te, 1.5 * 2.0 * 3.2e-3 * 10.0, 1e-4);
	/* sensed: 33 mV/A around mid-scale, 12 bit / 3.3 V; ia = -iq sin 0 = 0,
	 * ib = iq cos(30 deg)
	 */
	double i[3];

	pmsm_phase_currents(&m, i);
	zassert_within(i[1], 10.0 * 0.8660254, 0.01);
	zassert_within((double)m.adc_ib, 2048.0 + i[1] * 0.033 / 3.3 * 4096.0, 0.6);
}

ZTEST(pmsm_plant, test_electrical_time_constant)
{
	struct pmsm_params p;
	struct pmsm m;

	ideal_params(&p);
	p.theta_m0 = 0.0;
	pmsm_init(&m, &p);
	pmsm_set_locked(&m, true);
	set_vab(&m, 0.35, 0.0); /* d-axis step */
	pmsm_advance_period(&m);  /* shadow stage: applied from the next period */
	const double tau = p.ld / p.rs;
	const int n = (int)(tau / p.t_pwm + 0.5);

	for (int k = 0; k < n; k++) {
		pmsm_advance_period(&m);
	}
	/* one time constant after the voltage was applied: 63.2 % */
	const double t_applied = (double)n * p.t_pwm;

	zassert_within(m.id, 10.0 * (1.0 - exp(-t_applied / tau)), 0.05, "id %g", m.id);
}

ZTEST(pmsm_plant, test_open_circuit_coast_down)
{
	struct pmsm_params p;
	struct pmsm m;

	ideal_params(&p);
	pmsm_init(&m, &p);
	m.wm = 1000.0;
	/* gates off, open phases: only B decelerates the rotor */
	run(&m, 0.1);
	zassert_within(m.wm, 1000.0 * exp(-p.b / p.j * 0.1), 0.05, "w %g", m.wm);
	zassert_true(m.open);
	zassert_within(m.id, 0.0, 1e-12);
}

ZTEST(pmsm_plant, test_back_emf_balance_at_no_load_speed)
{
	struct pmsm_params p;
	struct pmsm m;

	ideal_params(&p);
	p.b = 0.0;
	p.theta_m0 = 0.0;
	pmsm_init(&m, &p);
	const double we = 1000.0; /* rad/s electrical */

	m.wm = we / p.pp;
	/* apply exactly the back-EMF (q-axis, rotating): currents stay zero */
	for (int k = 0; k < 400; k++) {
		const double th = p.pp * m.thm + 1.5 * we * p.t_pwm;
		const double vq = we * p.lambda;

		set_vab(&m, -vq * sin(th), vq * cos(th));
		pmsm_advance_period(&m);
	}
	zassert_within(m.iq, 0.0, 0.5, "iq %g", m.iq);
	zassert_within(m.wm * p.pp, we, 5.0);
}

ZTEST(pmsm_plant, test_encoder_counts_and_freeze)
{
	struct pmsm_params p;
	struct pmsm m;

	ideal_params(&p);
	p.theta_m0 = p.enc_offset + TWO_PI_D * 100.5 / 4096.0;
	pmsm_init(&m, &p);
	zassert_equal(m.enc_raw, 100);
	pmsm_set_encoder_frozen(&m, true);
	m.thm += 1.0;
	pmsm_sample(&m);
	zassert_equal(m.enc_raw, 100);
	pmsm_set_encoder_frozen(&m, false);
	pmsm_sample(&m);
	zassert_equal(m.enc_raw, (uint16_t)floor(100.5 + 1.0 * 4096.0 / TWO_PI_D));
}

ZTEST_SUITE(pmsm_plant, NULL, NULL, NULL, NULL, NULL);
