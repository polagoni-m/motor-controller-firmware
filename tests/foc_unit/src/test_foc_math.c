/*
 * Transforms, SVPWM, voltage limit, angle wrapping and PLL.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include <zephyr/ztest.h>

#include "foc/foc_math.h"

#define DEG (FOC_PI / 180.0f)
#define VDC 18.0f

static struct foc_ab polar(float mag, float deg)
{
	struct foc_ab v = {mag * cosf(deg * DEG), mag * sinf(deg * DEG)};

	return v;
}

ZTEST(foc_math, test_clarke_balanced_set)
{
	for (int k = 0; k < 360; k += 7) {
		const float th = (float)k * DEG;
		const float ia = 5.0f * cosf(th);
		const float ib = 5.0f * cosf(th - 2.0f * FOC_PI / 3.0f);
		const float ic = 5.0f * cosf(th + 2.0f * FOC_PI / 3.0f);
		const struct foc_ab x2 = foc_clarke2(ia, ib);
		const struct foc_ab x3 = foc_clarke3(ia, ib, ic);

		/* amplitude invariant: |i_ab| = phase amplitude, angle = th */
		zassert_within(x2.alpha, 5.0f * cosf(th), 1e-4f);
		zassert_within(x2.beta, 5.0f * sinf(th), 1e-4f);
		zassert_within(x3.alpha, x2.alpha, 1e-4f);
		zassert_within(x3.beta, x2.beta, 1e-4f);
	}
}

ZTEST(foc_math, test_clarke3_drops_zero_sequence)
{
	const struct foc_ab a = foc_clarke3(1.0f, -0.3f, -0.7f);
	const struct foc_ab b = foc_clarke3(1.0f + 2.5f, -0.3f + 2.5f, -0.7f + 2.5f);

	zassert_within(a.alpha, b.alpha, 1e-5f);
	zassert_within(a.beta, b.beta, 1e-5f);
}

ZTEST(foc_math, test_park_known_vectors)
{
	/* alpha axis seen from a rotor at 90 deg: on its -q axis */
	struct foc_dq d = foc_park((struct foc_ab){1.0f, 0.0f}, 1.0f, 0.0f);

	zassert_within(d.d, 0.0f, 1e-6f);
	zassert_within(d.q, -1.0f, 1e-6f);
	/* beta axis from a rotor at 90 deg: on its d axis */
	d = foc_park((struct foc_ab){0.0f, 1.0f}, 1.0f, 0.0f);
	zassert_within(d.d, 1.0f, 1e-6f);
	zassert_within(d.q, 0.0f, 1e-6f);
}

ZTEST(foc_math, test_park_inverse_round_trip)
{
	for (int k = -720; k <= 720; k += 13) {
		const float th = (float)k * DEG;
		const float s = sinf(th), c = cosf(th);
		const struct foc_dq in = {3.0f, -7.0f};
		const struct foc_dq out = foc_park(foc_inv_park(in, s, c), s, c);

		zassert_within(out.d, in.d, 1e-4f);
		zassert_within(out.q, in.q, 1e-4f);
	}
	/* inverse Clarke then Clarke */
	const struct foc_ab ab = {2.0f, -1.5f};
	const struct foc_abc p = foc_inv_clarke(ab);
	const struct foc_ab back = foc_clarke3(p.a, p.b, p.c);

	zassert_within(p.a + p.b + p.c, 0.0f, 1e-5f);
	zassert_within(back.alpha, ab.alpha, 1e-5f);
	zassert_within(back.beta, ab.beta, 1e-5f);
}

ZTEST(foc_math, test_wrap)
{
	zassert_within(foc_wrap_pi(3.0f * FOC_PI), -FOC_PI, 1e-5f);
	zassert_within(foc_wrap_pi(-0.5f), -0.5f, 1e-6f);
	zassert_within(foc_wrap_pi(7.0f), 7.0f - FOC_TWO_PI, 1e-5f);
	zassert_within(foc_wrap_2pi(-0.25f), FOC_TWO_PI - 0.25f, 1e-5f);
	zassert_within(foc_wrap_2pi(13.0f), 13.0f - 2.0f * FOC_TWO_PI, 1e-5f);
	zassert_true(foc_wrap_2pi(FOC_TWO_PI) < FOC_TWO_PI);
}

ZTEST(foc_math, test_svpwm_zero_vector_centres_duties)
{
	struct foc_svm_out o;

	zassert_equal(foc_svpwm((struct foc_ab){0.0f, 0.0f}, VDC, &o), 0);
	zassert_within(o.da, 0.5f, 1e-6f);
	zassert_within(o.db, 0.5f, 1e-6f);
	zassert_within(o.dc, 0.5f, 1e-6f);
	zassert_false(o.clipped);
	/* no bus voltage: refuse and centre */
	zassert_equal(foc_svpwm((struct foc_ab){1.0f, 0.0f}, 0.0f, &o), -1);
	zassert_within(o.da, 0.5f, 1e-6f);
}

ZTEST(foc_math, test_svpwm_known_vector)
{
	struct foc_svm_out o;
	/* |v| = vdc / sqrt3 on the phase-a axis: va = vdc/sqrt3,
	 * vb = vc = -vdc/(2 sqrt3); offset -(max+min)/2 = -vdc/(4 sqrt3);
	 * da = 0.5 + 3/(4 sqrt3) = 0.9330, db = dc = 0.5 - 3/(4 sqrt3) = 0.0670
	 */
	(void)foc_svpwm(polar(VDC * FOC_INV_SQRT3, 0.0f), VDC, &o);
	zassert_within(o.da, 0.5f + 0.75f * FOC_INV_SQRT3, 1e-5f);
	zassert_within(o.db, 0.5f - 0.75f * FOC_INV_SQRT3, 1e-5f);
	zassert_within(o.dc, o.db, 1e-6f);
	zassert_equal(o.sector, 1);
	zassert_within(o.m, 1.0f, 1e-5f);
}

ZTEST(foc_math, test_svpwm_sector_centres_and_boundaries)
{
	for (int k = 0; k < 6; k++) {
		const float centre = 30.0f + 60.0f * (float)k;
		const float start = 60.0f * (float)k;
		struct foc_svm_out o;

		zassert_equal(foc_sector(polar(5.0f, centre)), k + 1, "centre of %d", k + 1);
		zassert_equal(foc_sector(polar(5.0f, start + 0.5f)), k + 1, "after %g", (double)start);
		zassert_equal(foc_sector(polar(5.0f, start - 0.5f)), (k == 0) ? 6 : k,
			      "before %g", (double)start);
		/* on a boundary two phases are equal and the duties are
		 * continuous across it
		 */
		struct foc_svm_out lo, hi;

		(void)foc_svpwm(polar(8.0f, start), VDC, &o);
		(void)foc_svpwm(polar(8.0f, start - 0.01f), VDC, &lo);
		(void)foc_svpwm(polar(8.0f, start + 0.01f), VDC, &hi);
		const float d[3] = {o.da, o.db, o.dc};
		const bool two_equal = fabsf(d[0] - d[1]) < 1e-4f || fabsf(d[1] - d[2]) < 1e-4f ||
				       fabsf(d[0] - d[2]) < 1e-4f;

		zassert_true(two_equal, "boundary %g", (double)start);
		zassert_within(lo.da, hi.da, 2e-3f);
		zassert_within(lo.db, hi.db, 2e-3f);
		zassert_within(lo.dc, hi.dc, 2e-3f);
	}
	/* exact axes */
	zassert_equal(foc_sector((struct foc_ab){1.0f, 0.0f}), 1);
	zassert_equal(foc_sector((struct foc_ab){0.0f, 1.0f}), 2);
	zassert_equal(foc_sector((struct foc_ab){-1.0f, 0.0f}), 4);
	zassert_equal(foc_sector((struct foc_ab){0.0f, -1.0f}), 5);
}

/* Reconstruct the applied phase voltages from the duties. */
static struct foc_ab applied(const struct foc_svm_out *o)
{
	const float m = (o->da + o->db + o->dc) / 3.0f;

	return foc_clarke3((o->da - m) * VDC, (o->db - m) * VDC, (o->dc - m) * VDC);
}

ZTEST(foc_math, test_svpwm_linear_range_is_vdc_over_sqrt3)
{
	float span_max = 0.0f;

	/* every angle at the linear limit: reproduced exactly, inside [0, 1] */
	for (int k = 0; k < 3600; k++) {
		const float deg = (float)k * 0.1f;
		const struct foc_ab v = polar(VDC * FOC_INV_SQRT3 * 0.99999f, deg);
		struct foc_svm_out o;

		(void)foc_svpwm(v, VDC, &o);
		zassert_false(o.clipped, "clipped at %g deg", (double)deg);
		zassert_true(o.da >= 0.0f && o.da <= 1.0f && o.db >= 0.0f && o.db <= 1.0f &&
			     o.dc >= 0.0f && o.dc <= 1.0f);
		const struct foc_ab a = applied(&o);

		zassert_within(a.alpha, v.alpha, 2e-3f);
		zassert_within(a.beta, v.beta, 2e-3f);
		span_max = fmaxf(span_max, fmaxf(o.da, fmaxf(o.db, o.dc)) -
					   fminf(o.da, fminf(o.db, o.dc)));
	}
	/* the circle touches the hexagon edge (duty span 1) at 30 deg */
	zassert_within(span_max, 1.0f, 1e-3f);
	/* just outside the circle at an edge centre: clipped */
	struct foc_svm_out o;

	(void)foc_svpwm(polar(1.01f * VDC * FOC_INV_SQRT3, 30.0f), VDC, &o);
	zassert_true(o.clipped);
	/* sine-triangle PWM would be limited to vdc / 2: SVPWM gives 2/sqrt3
	 * = 15.5 % more fundamental voltage
	 */
	zassert_within((VDC * FOC_INV_SQRT3) / (0.5f * VDC), 1.1547f, 1e-4f);
}

ZTEST(foc_math, test_svpwm_overmodulation)
{
	struct foc_svm_out o;

	/* between circle and hexagon vertex (radius 2/3 vdc at 0 deg):
	 * still realisable, not clipped, m > 1
	 */
	(void)foc_svpwm(polar(1.1f * VDC * FOC_INV_SQRT3, 0.0f), VDC, &o);
	zassert_false(o.clipped);
	zassert_within(o.m, 1.1f, 1e-4f);
	/* beyond the hexagon: scaled onto its edge with the angle kept */
	for (int k = 0; k < 360; k += 11) {
		const float deg = (float)k + 0.3f;
		const struct foc_ab v = polar(1.5f * VDC * FOC_INV_SQRT3, deg);

		(void)foc_svpwm(v, VDC, &o);
		zassert_true(o.clipped);
		const struct foc_ab a = applied(&o);
		const float span = fmaxf(o.da, fmaxf(o.db, o.dc)) - fminf(o.da, fminf(o.db, o.dc));

		zassert_within(span, 1.0f, 1e-4f, "on the hexagon");
		zassert_within(foc_wrap_pi(atan2f(a.beta, a.alpha) - deg * DEG), 0.0f, 1e-3f);
	}
	/* vertex: six-step */
	(void)foc_svpwm(polar(2.0f * VDC, 0.0f), VDC, &o);
	zassert_within(o.da, 1.0f, 1e-5f);
	zassert_within(o.db, 0.0f, 1e-5f);
	zassert_within(o.dc, 0.0f, 1e-5f);
}

ZTEST(foc_math, test_circle_limit_d_priority)
{
	struct foc_dq v = {3.0f, 10.0f};

	zassert_true(foc_circle_limit_dpri(&v, 5.0f));
	zassert_within(v.d, 3.0f, 1e-6f);
	zassert_within(v.q, 4.0f, 1e-5f);
	v = (struct foc_dq){-6.0f, -1.0f};
	zassert_true(foc_circle_limit_dpri(&v, 5.0f));
	zassert_within(v.d, -5.0f, 1e-6f);
	zassert_within(v.q, 0.0f, 1e-6f);
	v = (struct foc_dq){1.0f, 2.0f};
	zassert_false(foc_circle_limit_dpri(&v, 5.0f));
}

ZTEST(foc_math, test_pll_tracks_ramp)
{
	struct foc_pll p;
	const float ts = 50e-6f, w = 800.0f;
	float th = 0.3f;

	foc_pll_init(&p, FOC_TWO_PI * 100.0f, ts);
	for (int k = 0; k < 4000; k++) { /* 0.2 s */
		th = foc_wrap_2pi(th + w * ts);
		foc_pll_step(&p, th);
	}
	/* type-2 loop: no steady-state error on a constant-speed ramp; the
	 * PLL state is the prediction for the next sample
	 */
	zassert_within(foc_wrap_pi(p.theta - foc_wrap_2pi(th + w * ts)), 0.0f, 1e-3f);
	zassert_within(p.integ, w, 0.5f);
}

ZTEST_SUITE(foc_math, NULL, NULL, NULL, NULL, NULL);
