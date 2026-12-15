/*
 * Reference-frame transforms, space-vector PWM and a phase-locked loop for
 * field-oriented control. Portable C11, single precision (the Cortex-M4F
 * FPU executes float add/mul in one cycle and has no double-precision
 * unit, so every literal carries an f suffix).
 *
 * Conventions
 *   - Clarke is amplitude-invariant: a balanced set with phase amplitude A
 *     gives |(alpha, beta)| = A.
 *   - Park: d = alpha cos(th) + beta sin(th), q = -alpha sin(th) + beta cos(th)
 *     with th the electrical angle of the rotor d-axis (magnet north)
 *     measured from the phase-a axis.
 *   - Duties are high-side on-time fractions in [0, 1]; the pole voltage of
 *     a leg is duty * vdc, measured from the negative DC rail.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef FOC_MATH_H_
#define FOC_MATH_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FOC_PI 3.14159265f
#define FOC_TWO_PI 6.28318531f
#define FOC_SQRT3 1.73205081f
#define FOC_INV_SQRT3 0.57735027f
#define FOC_SQRT3_2 0.86602540f

struct foc_ab {
	float alpha;
	float beta;
};

struct foc_dq {
	float d;
	float q;
};

struct foc_abc {
	float a;
	float b;
	float c;
};

/** Clarke from two phase currents, assuming ia + ib + ic = 0. */
static inline struct foc_ab foc_clarke2(float ia, float ib)
{
	struct foc_ab o = {ia, (ia + 2.0f * ib) * FOC_INV_SQRT3};

	return o;
}

/** Clarke from three phase quantities (the zero-sequence part is dropped). */
static inline struct foc_ab foc_clarke3(float a, float b, float c)
{
	struct foc_ab o = {(2.0f * a - b - c) * (1.0f / 3.0f), (b - c) * FOC_INV_SQRT3};

	return o;
}

static inline struct foc_dq foc_park(struct foc_ab x, float s, float c)
{
	struct foc_dq o = {x.alpha * c + x.beta * s, -x.alpha * s + x.beta * c};

	return o;
}

static inline struct foc_ab foc_inv_park(struct foc_dq x, float s, float c)
{
	struct foc_ab o = {x.d * c - x.q * s, x.d * s + x.q * c};

	return o;
}

static inline struct foc_abc foc_inv_clarke(struct foc_ab x)
{
	struct foc_abc o = {
		x.alpha,
		-0.5f * x.alpha + FOC_SQRT3_2 * x.beta,
		-0.5f * x.alpha - FOC_SQRT3_2 * x.beta,
	};

	return o;
}

/** Wrap an angle to [-pi, pi). */
float foc_wrap_pi(float x);

/** Wrap an angle to [0, 2 pi). */
float foc_wrap_2pi(float x);

struct foc_svm_out {
	float da, db, dc;  /**< leg duties [0, 1] */
	uint8_t sector;    /**< 1..6, 60 deg sectors starting at the phase-a axis */
	bool clipped;      /**< request was outside the hexagon and was scaled */
	float m;           /**< |v| / (vdc / sqrt 3); 1.0 = linear-range limit */
};

/**
 * Space-vector PWM by min-max (common-mode) injection.
 *
 * The phase references from the inverse Clarke get the offset
 * -(max + min) / 2, which centres the three duties and is equivalent to
 * the sector-based seven-segment pattern with equal zero vectors. The
 * linear range is the inscribed circle |v| <= vdc / sqrt(3). A request
 * outside the hexagon (max - min > vdc) is scaled back onto the hexagon
 * edge along its own direction (minimum phase error overmodulation) and
 * reported in @c clipped.
 *
 * @return 0, or -1 if vdc <= 0 (duties set to 0.5)
 */
int foc_svpwm(struct foc_ab v, float vdc, struct foc_svm_out *o);

/** Sector (1..6) of a voltage vector; sector k spans [(k-1)*60, k*60) deg. */
uint8_t foc_sector(struct foc_ab v);

/**
 * Limit a dq voltage to a circle of radius vmax, d-axis first: vd is
 * clamped to +-vmax and vq to +-sqrt(vmax^2 - vd^2).
 * @return true if the vector was limited
 */
bool foc_circle_limit_dpri(struct foc_dq *v, float vmax);

/** Second-order type-2 phase-locked loop on an angle. */
struct foc_pll {
	float kp, ki, ts;
	float theta; /**< [0, 2 pi) */
	float omega; /**< rad/s */
	float integ;
};

/** Critically damped design (zeta = 1) for natural frequency wn [rad/s]. */
void foc_pll_init(struct foc_pll *p, float wn, float ts);
void foc_pll_reset(struct foc_pll *p, float theta, float omega);
/** Advance with angle error err = wrap(theta_meas - theta_pll). */
void foc_pll_step_err(struct foc_pll *p, float err);
/** Advance with a measured angle. */
static inline void foc_pll_step(struct foc_pll *p, float theta_meas)
{
	foc_pll_step_err(p, foc_wrap_pi(theta_meas - p->theta));
}

#ifdef __cplusplus
}
#endif

#endif /* FOC_MATH_H_ */
