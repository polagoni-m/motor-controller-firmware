/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <zephyr/ztest.h>

#include "motorctl/iobserver.h"

static const struct mc_iobs_cfg ocfg = {
	.r = 2.67f, .l = 1.5e-3f, .ke = 0.0112f, .ts = 1e-4f, .tau_f = 1e-4f,
	.gain = 0.2f, .gain_dist = 0.05f, .duty_min = 0.08f, .ibus_min = 0.03f,
};

/* Reference electrical model + sensor (independent of the observer). */
struct ref {
	double r, i, y;
};

static void ref_step(struct ref *m, double v, double d, double w)
{
	const double a = exp(-m->r * 1e-4 / 1.5e-3);

	m->i = a * m->i + (1.0 - a) * (v - 0.0112 * w) / m->r;
	const double ib = fmax(0.0, d * m->i);
	const double af = exp(-1.0);

	m->y = af * m->y + (1.0 - af) * ib;
}

static float run(struct mc_iobs *o, struct ref *m, float d, float w, int n)
{
	const float vm = 12.0f;
	float est = 0.0f;

	for (int k = 0; k < n; k++) {
		ref_step(m, d * vm, d, w);
		est = mc_iobs_update(o, d * vm, d, w, (float)m->y, false);
	}
	return est;
}

ZTEST(iobserver, test_matched_model_converges)
{
	struct mc_iobs o;
	struct ref m = {.r = 2.67};

	mc_iobs_init(&o, &ocfg);
	const float est = run(&o, &m, 0.5f, 0.0f, 2000);

	zassert_within(est, (float)m.i, 0.01f * (float)m.i, "est %f true %f", (double)est, m.i);
	zassert_true(o.corrected);
}

ZTEST(iobserver, test_resistance_mismatch_corrected_by_measurement)
{
	struct mc_iobs o;
	struct ref m = {.r = 3.2}; /* 20 % hotter winding than the nominal model */

	mc_iobs_init(&o, &ocfg);
	const float est = run(&o, &m, 0.5f, 100.0f, 5000);
	const float model_only = (6.0f - 0.0112f * 100.0f) / 2.67f;

	zassert_true(fabsf(model_only - (float)m.i) > 0.15f * (float)m.i, "mismatch is large");
	zassert_within(est, (float)m.i, 0.02f * (float)m.i, "est %f true %f", (double)est, m.i);
}

ZTEST(iobserver, test_regeneration_uses_model)
{
	struct mc_iobs o;
	struct ref m = {.r = 2.67};

	mc_iobs_init(&o, &ocfg);
	/* v = 2.4 V, back-EMF 4.48 V: current flows back into the supply, the
	 * unidirectional sensor reads zero, the observer relies on the model.
	 */
	const float est = run(&o, &m, 0.2f, 400.0f, 2000);

	zassert_true(m.i < -0.7, "reference regenerates");
	zassert_within(m.y, 0.0, 1e-9);
	zassert_within(est, (float)m.i, 0.05f * fabsf((float)m.i));
	zassert_false(o.corrected);
}

ZTEST(iobserver, test_coast_forces_zero)
{
	struct mc_iobs o;
	struct ref m = {.r = 2.67};

	mc_iobs_init(&o, &ocfg);
	(void)run(&o, &m, 0.5f, 0.0f, 500);
	zassert_true(o.i_hat > 1.0f);
	const float est = mc_iobs_update(&o, 0.0f, 0.0f, 0.0f, 0.5f, true);

	zassert_within(est, 0.0f, 1e-9f);
}

ZTEST(iobserver, test_low_duty_ignores_measurement)
{
	struct mc_iobs o;

	mc_iobs_init(&o, &ocfg);
	/* d below duty_min: a bogus bus reading must not be used */
	for (int k = 0; k < 2000; k++) {
		(void)mc_iobs_update(&o, 0.05f * 12.0f, 0.05f, 0.0f, 1.0f, false);
	}
	zassert_false(o.corrected);
	zassert_within(o.i_hat, 0.6f / 2.67f, 1e-3f);
}

ZTEST_SUITE(iobserver, NULL, NULL, NULL, NULL, NULL);
