/*
 * Sensorless observer on synthetic PMSM signals (no plant, no noise):
 * steady-state voltages from the dq model at a known angle.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include <zephyr/ztest.h>

#include "foc/foc_observer.h"

#define RS 0.035f
#define LD 45e-6f
#define LQ 55e-6f
#define LAMBDA 3.2e-3f
#define TS 50e-6f

static void obs_cfg(struct foc_obs_cfg *c)
{
	*c = (struct foc_obs_cfg){
		.rs = RS, .ld = LD, .lq = LQ, .lambda = LAMBDA, .ts = TS,
		.emf_lpf_hz = 1500.0f, .pll_hz = 100.0f, .min_speed = 200.0f,
		.lock_err = 0.15f, .lock_count = 200U,
	};
}

/*
 * Run the observer for t seconds against a rotor at electrical speed w
 * with constant id/iq; returns the final angle error [rad].
 */
static float run(struct foc_obs *o, float w, float id, float iq, float t, float th0)
{
	/* steady state: vd = Rs id - w Lq iq, vq = Rs iq + w Ld id + w lambda */
	const double vd = (double)(RS * id - w * LQ * iq);
	const double vq = (double)(RS * iq + w * LD * id + w * LAMBDA);
	const double wd = (double)w;
	double th = (double)th0;
	const int n = (int)(t / TS);

	for (int k = 0; k < n; k++) {
		/* voltage averaged over the period [th, th + w TS]: the
		 * rotating vector's mean, scaled by sinc and at mid-angle
		 */
		const double half = 0.5 * wd * (double)TS;
		const double mid = th + half;
		const double g = (fabs(half) > 1e-9) ? sin(half) / half : 1.0;
		const struct foc_ab v = {
			(float)(g * (vd * cos(mid) - vq * sin(mid))),
			(float)(g * (vd * sin(mid) + vq * cos(mid))),
		};

		th += wd * (double)TS;
		const struct foc_ab i = {(float)((double)id * cos(th) - (double)iq * sin(th)),
					 (float)((double)id * sin(th) + (double)iq * cos(th))};

		foc_obs_step(o, v, i);
	}
	return foc_wrap_pi(o->theta - (float)fmod(th, 2.0 * 3.14159265358979));
}

ZTEST(foc_observer, test_converges_from_wrong_angle)
{
	struct foc_obs_cfg cfg;
	struct foc_obs o;

	obs_cfg(&cfg);
	foc_obs_init(&o, &cfg);
	/* 6000 rpm, 2 pole pairs: 1257 rad/s electrical; start 60 deg off */
	foc_obs_reset(&o, 0.0f, 1000.0f);
	const float err = run(&o, 1256.6f, 0.0f, 10.0f, 0.1f, 1.047f);

	TC_PRINT("angle error after 0.1 s: %.3f deg\n", (double)(err * 57.29578f));
	zassert_within(err, 0.0f, 0.5f * FOC_PI / 180.0f);
	zassert_within(o.omega, 1256.6f, 2.0f);
	zassert_true(o.locked);
	zassert_true(foc_obs_valid(&o));
}

ZTEST(foc_observer, test_salient_with_negative_id)
{
	struct foc_obs_cfg cfg;
	struct foc_obs o;

	obs_cfg(&cfg);
	foc_obs_init(&o, &cfg);
	foc_obs_reset(&o, 0.0f, 2500.0f);
	/* the extended EMF includes (Ld - Lq) id: angle unbiased */
	const float err = run(&o, 2513.3f, -8.0f, 20.0f, 0.1f, 0.0f);

	zassert_within(err, 0.0f, 0.5f * FOC_PI / 180.0f, "err %g", (double)err);
}

ZTEST(foc_observer, test_reverse_rotation)
{
	struct foc_obs_cfg cfg;
	struct foc_obs o;

	obs_cfg(&cfg);
	foc_obs_init(&o, &cfg);
	foc_obs_set_dir(&o, -1);
	foc_obs_reset(&o, 0.5f, -1000.0f);
	const float err = run(&o, -1256.6f, 0.0f, -10.0f, 0.1f, 0.0f);

	zassert_within(err, 0.0f, 0.5f * FOC_PI / 180.0f, "err %g", (double)err);
	zassert_within(o.omega, -1256.6f, 2.0f);
	zassert_true(foc_obs_valid(&o));
}

ZTEST(foc_observer, test_invalid_below_min_speed)
{
	struct foc_obs_cfg cfg;
	struct foc_obs o;

	obs_cfg(&cfg);
	foc_obs_init(&o, &cfg);
	(void)run(&o, 100.0f, 0.0f, 5.0f, 0.1f, 0.0f); /* below 200 rad/s */
	zassert_false(foc_obs_valid(&o));
}

ZTEST_SUITE(foc_observer, NULL, NULL, NULL, NULL, NULL);
