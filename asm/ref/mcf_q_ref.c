/*
 * Portable C11 reference versions of the Thumb-2 kernels in src/ (*.S files).
 *
 * These define the arithmetic: every intermediate width, rounding step and
 * saturation point here is mirrored instruction for instruction in the
 * assembly, which is why the two are compared bit for bit. Signed right
 * shifts are arithmetic (GCC and Clang on all supported targets).
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <stddef.h>

#include "mcf_q.h"

/* The assembly addresses struct mcf_pi_q with these fixed offsets. */
_Static_assert(offsetof(struct mcf_pi_q, kp_q16) == 0, "MCF_PI_OFF_KP");
_Static_assert(offsetof(struct mcf_pi_q, kits_q16) == 4, "MCF_PI_OFF_KITS");
_Static_assert(offsetof(struct mcf_pi_q, kawts_q16) == 8, "MCF_PI_OFF_KAWTS");
_Static_assert(offsetof(struct mcf_pi_q, b_q14) == 12, "MCF_PI_OFF_B");
_Static_assert(offsetof(struct mcf_pi_q, out_min) == 16, "MCF_PI_OFF_MIN");
_Static_assert(offsetof(struct mcf_pi_q, out_max) == 20, "MCF_PI_OFF_MAX");
_Static_assert(offsetof(struct mcf_pi_q, integ) == 24, "MCF_PI_OFF_INTEG");
_Static_assert(offsetof(struct mcf_pi_q, out) == 28, "MCF_PI_OFF_OUT");
_Static_assert(offsetof(struct mcf_pi_q, saturated) == 30, "MCF_PI_OFF_SAT");
_Static_assert(sizeof(mcf_ab_q15) == 4 && sizeof(mcf_sc_q15) == 4 && sizeof(mcf_dq_q15) == 4,
	       "packed Q15 pairs must fit one register");

#define Q15_INV_SQRT3 18919 /* round(32768 / sqrt(3)) = round(18918.6) */
#define Q15_SQRT3_2 28378   /* round(32768 * sqrt(3) / 2) = round(28377.6) */
#define Q15_HALF_LSB 16384  /* 2^14: round to nearest before >> 15 */

static int16_t sat16(int32_t x)
{
	return (int16_t)((x > INT16_MAX) ? INT16_MAX : ((x < INT16_MIN) ? INT16_MIN : x));
}

static int32_t sat32(int64_t x)
{
	return (int32_t)((x > INT32_MAX) ? INT32_MAX : ((x < INT32_MIN) ? INT32_MIN : x));
}

/* QADD: saturating 32-bit add */
static int32_t qadd(int32_t a, int32_t b)
{
	return sat32((int64_t)a + b);
}

/* (2^14 + acc) >> 15, saturated to Q15. acc is a sum of two Q15 x Q15
 * products (Q30); it can reach 2^31 (both products (-1)(-1)), so the sum
 * is formed in 64 bits, the same as the SMLALD accumulator.
 */
static int16_t round_q30_to_q15(int64_t acc)
{
	return sat16((int32_t)((acc + Q15_HALF_LSB) >> 15));
}

mcf_ab_q15 mcf_clarke_q15_ref(int16_t ia, int16_t ib)
{
	/* alpha = ia, beta = (ia + 2 ib) / sqrt(3) (amplitude-invariant,
	 * ia + ib + ic = 0). |ia + 2 ib| <= 98304, times 18919 < 2^31.
	 */
	const int32_t t = (int32_t)ia + 2 * (int32_t)ib;
	mcf_ab_q15 o = {ia, sat16((t * Q15_INV_SQRT3 + Q15_HALF_LSB) >> 15)};

	return o;
}

mcf_dq_q15 mcf_park_q15_ref(mcf_ab_q15 ab, mcf_sc_q15 sc)
{
	/* d = alpha cos + beta sin, q = -alpha sin + beta cos */
	const int64_t d = (int64_t)ab.alpha * sc.cos + (int64_t)ab.beta * sc.sin;
	const int64_t q = (int64_t)sc.cos * ab.beta - (int64_t)sc.sin * ab.alpha;
	mcf_dq_q15 o = {round_q30_to_q15(d), round_q30_to_q15(q)};

	return o;
}

mcf_ab_q15 mcf_inv_park_q15_ref(mcf_dq_q15 dq, mcf_sc_q15 sc)
{
	/* alpha = d cos - q sin, beta = d sin + q cos */
	const int64_t a = (int64_t)dq.d * sc.cos - (int64_t)dq.q * sc.sin;
	const int64_t b = (int64_t)dq.d * sc.sin + (int64_t)dq.q * sc.cos;
	mcf_ab_q15 o = {round_q30_to_q15(a), round_q30_to_q15(b)};

	return o;
}

void mcf_svpwm_q15_ref(mcf_dq_q15 dq, mcf_sc_q15 sc, struct mcf_duty_q15 *out)
{
	const mcf_ab_q15 ab = mcf_inv_park_q15_ref(dq, sc);

	/* inverse Clarke in Q30, rounded to Q15 (not saturated: |vb|, |vc|
	 * stay below 1.37 in Q15 units and fit an int32)
	 */
	const int32_t t = (int32_t)ab.beta * Q15_SQRT3_2;      /* sqrt3/2 beta, Q30 */
	const int32_t h = (int32_t)ab.alpha * 16384;           /* alpha / 2, Q30 */
	const int32_t va = ab.alpha;
	const int32_t vb = (t - h + Q15_HALF_LSB) >> 15;
	const int32_t vc = (-t - h + Q15_HALF_LSB) >> 15;

	/* min-max (common-mode) injection centres the three duties */
	int32_t vmax = (va > vb) ? va : vb;
	int32_t vmin = (va > vb) ? vb : va;

	if (vc > vmax) {
		vmax = vc;
	}
	if (vc < vmin) {
		vmin = vc;
	}
	const int32_t base = Q15_HALF_LSB - ((vmax + vmin) >> 1); /* 0.5 + v0 */
	const int32_t d[3] = {va + base, vb + base, vc + base};
	uint16_t r[3];

	for (int i = 0; i < 3; i++) { /* USAT #15: clamp to [0, 32767] */
		r[i] = (uint16_t)((d[i] < 0) ? 0 : ((d[i] > 32767) ? 32767 : d[i]));
	}
	out->a = r[0];
	out->b = r[1];
	out->c = r[2];
}

void mcf_pi_init(struct mcf_pi_q *pi, int32_t kp_q16, int32_t kits_q16, int32_t kawts_q16,
		 int32_t b_q14, int16_t out_min_q15, int16_t out_max_q15)
{
	pi->kp_q16 = kp_q16;
	pi->kits_q16 = kits_q16;
	/* same default as mc_pi_init: k_aw = ki / kp (tracking time = Ti) */
	if (kawts_q16 <= 0 && kp_q16 > 0) {
		kawts_q16 = (int32_t)(((int64_t)kits_q16 << 16) / kp_q16);
	}
	pi->kawts_q16 = kawts_q16;
	/* b < 4.0 keeps b_q14 * ref inside int32 (see mcf_q.h) */
	pi->b_q14 = (b_q14 <= 0) ? 16384 : ((b_q14 > 65535) ? 65535 : b_q14);
	pi->out_min = (int32_t)out_min_q15 * 65536;
	pi->out_max = (int32_t)out_max_q15 * 65536;
	pi->integ = 0;
	pi->out = 0;
	pi->saturated = 0U;
	pi->pad = 0U;
}

int16_t mcf_pi_step_q15_ref(struct mcf_pi_q *pi, int16_t ref, int16_t meas, int16_t ff)
{
	const int32_t e = (int32_t)ref - meas;                         /* Q15, 17 bits */
	const int32_t pe = ((pi->b_q14 * (int32_t)ref) >> 14) - meas;  /* b ref - meas */
	const int32_t p = sat32((int64_t)pe * pi->kp_q16);              /* Q15 x Q16 = Q31 */
	const int32_t v = qadd(qadd(p, pi->integ), (int32_t)ff * 65536); /* unclamped */
	int32_t u = (v > pi->out_max) ? pi->out_max : v;

	u = (u < pi->out_min) ? pi->out_min : u;
	pi->saturated = (uint8_t)(u != v);

	/* back-calculation: I += ki ts e + k_aw ts (u - v), in a 64-bit
	 * accumulator (SMLAL), saturated once at the end
	 */
	const int32_t du = sat32((int64_t)u - v) >> 16; /* Q15 */
	const int64_t acc = (int64_t)pi->integ + (int64_t)e * pi->kits_q16 +
			    (int64_t)du * pi->kawts_q16;

	pi->integ = sat32(acc);
	pi->out = (int16_t)(u >> 16);
	return pi->out;
}
