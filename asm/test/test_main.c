/*
 * Assembly-vs-C test image for an emulated Cortex-M4 (QEMU mps2-an386).
 *
 * For each kernel the hand-written Thumb-2 routine and the C reference
 * get the same inputs (edge-case grids, uniformly random full-range
 * values and realistic unit-circle angles) and the outputs must be
 * bit-identical. Every assembly call goes through mcf_aapcs_call(), which
 * also checks that r4-r11 and sp are preserved.
 *
 * A second check compares the fixed-point PI against the single-precision
 * mc_pi_step() from lib/motorctl with a stated tolerance (the arithmetic
 * differs, so bit-exactness is not expected there).
 *
 * Output goes through semihosting; main() returns the number of failures
 * and the start-up code turns that into the emulator exit status.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mcf_q.h"
#include "motorctl/pi.h"

void mcf_sh_write0(const char *s);
void *memset(void *dst, int c, size_t n); /* test/libc_min.c, no libc headers needed */
uint32_t mcf_aapcs_call(const void *fn, const uint32_t args[4], uint32_t *ret);

/* Start-up checks: Reset_Handler must have copied .data and zeroed .bss.
 * (The RNG seed alone would not catch a missing .data copy: a zero seed
 * still gives identical asm and C inputs.)
 */
static volatile uint32_t data_sentinel = 0xC0FFEE11U;
static volatile uint32_t bss_sentinel;

/* ---------------------------------------------------------------- output */

static char line[160];
static unsigned line_n;

static void put_s(const char *s)
{
	while (*s != '\0' && line_n < sizeof(line) - 2U) {
		line[line_n++] = *s++;
	}
}

static void put_i(int32_t v)
{
	char buf[12];
	unsigned n = 0U;
	uint32_t u = (v < 0) ? (uint32_t)(-(int64_t)v) : (uint32_t)v;

	do {
		buf[n++] = (char)('0' + (u % 10U));
		u /= 10U;
	} while (u != 0U);
	if (v < 0) {
		buf[n++] = '-';
	}
	while (n > 0U && line_n < sizeof(line) - 2U) {
		line[line_n++] = buf[--n];
	}
}

static void put_x(uint32_t v)
{
	static const char hex[] = "0123456789abcdef";

	put_s("0x");
	for (int i = 28; i >= 0; i -= 4) {
		line[line_n++] = hex[(v >> i) & 0xFU];
	}
}

static void flush(void)
{
	line[line_n++] = '\n';
	line[line_n] = '\0';
	mcf_sh_write0(line);
	line_n = 0U;
}

/* ------------------------------------------------------------ test infra */

static uint32_t rng = 0x2545F491U;

static uint32_t xorshift32(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return rng;
}

static int16_t rand_q15(void)
{
	return (int16_t)(xorshift32() & 0xFFFFU);
}

static int32_t rand_range(int32_t lo, int32_t hi)
{
	return lo + (int32_t)(xorshift32() % (uint32_t)(hi - lo + 1));
}

static uint32_t aapcs_calls, aapcs_violations;
static uint32_t total_vectors, total_mismatch, float_over_tol, float_rail;

static uint32_t call_asm(const void *fn, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3)
{
	const uint32_t args[4] = {a0, a1, a2, a3};
	uint32_t ret = 0U;

	aapcs_calls++;
	if (mcf_aapcs_call(fn, args, &ret) != 0U) {
		aapcs_violations++;
	}
	return ret;
}

static uint32_t pack(int16_t lo, int16_t hi)
{
	return (uint32_t)(uint16_t)lo | ((uint32_t)(uint16_t)hi << 16);
}

static uint32_t ab_u(mcf_ab_q15 x)
{
	return pack(x.alpha, x.beta);
}

static uint32_t dq_u(mcf_dq_q15 x)
{
	return pack(x.d, x.q);
}

static mcf_ab_q15 u_ab(uint32_t u)
{
	mcf_ab_q15 x = {(int16_t)(u & 0xFFFFU), (int16_t)(u >> 16)};

	return x;
}

static mcf_dq_q15 u_dq(uint32_t u)
{
	mcf_dq_q15 x = {(int16_t)(u & 0xFFFFU), (int16_t)(u >> 16)};

	return x;
}

static mcf_sc_q15 u_sc(uint32_t u)
{
	mcf_sc_q15 x = {(int16_t)(u & 0xFFFFU), (int16_t)(u >> 16)};

	return x;
}

/* edge values: both rails, +-1 LSB around zero and the rails, half scale */
static const int16_t edge[] = {
	INT16_MIN, INT16_MIN + 1, -18919, -16384, -2, -1, 0, 1,
	2, 16383, 16384, 18919, 23170, INT16_MAX - 1, INT16_MAX, -23170,
};
#define N_EDGE (sizeof(edge) / sizeof(edge[0]))

/* Unit-circle (cos, sin) in Q15 for test angles; a short polynomial is
 * plenty for generating inputs (no libm in this image).
 */
static uint32_t unit_sc(uint32_t k, uint32_t n)
{
	const float pi = 3.14159265f;
	float th = 2.0f * pi * (float)k / (float)n; /* [0, 2 pi) */
	float sgn_c = 1.0f, sgn_s = 1.0f;

	if (th > pi) { /* sin(th) = -sin(th - pi), cos likewise */
		th -= pi;
		sgn_c = -1.0f;
		sgn_s = -1.0f;
	}
	if (th > 0.5f * pi) { /* reflect into [0, pi/2] */
		th = pi - th;
		sgn_c = -sgn_c;
	}
	const float x2 = th * th;
	const float s = th * (1.0f - x2 / 6.0f * (1.0f - x2 / 20.0f * (1.0f - x2 / 42.0f *
			(1.0f - x2 / 72.0f))));
	const float c = 1.0f - x2 / 2.0f * (1.0f - x2 / 12.0f * (1.0f - x2 / 30.0f *
			(1.0f - x2 / 56.0f * (1.0f - x2 / 90.0f))));
	const int32_t ci = (int32_t)(sgn_c * c * 32767.0f);
	const int32_t si = (int32_t)(sgn_s * s * 32767.0f);

	return pack((int16_t)ci, (int16_t)si);
}

static void report(const char *name, uint32_t n, uint32_t bad, const char *extra, uint32_t extra_n)
{
	put_s(name);
	put_s(": vectors=");
	put_i((int32_t)n);
	put_s(" mismatches=");
	put_i((int32_t)bad);
	if (extra != NULL) {
		put_s(" ");
		put_s(extra);
		put_s("=");
		put_i((int32_t)extra_n);
	}
	flush();
	total_vectors += n;
	total_mismatch += bad;
}

static void first_mismatch(const char *name, uint32_t in0, uint32_t in1, uint32_t got,
			   uint32_t want)
{
	put_s("  first mismatch in ");
	put_s(name);
	put_s(": in ");
	put_x(in0);
	put_s(" ");
	put_x(in1);
	put_s(" asm ");
	put_x(got);
	put_s(" ref ");
	put_x(want);
	flush();
}

/* ---------------------------------------------------------------- Clarke */

static void test_clarke(void)
{
	uint32_t n = 0U, bad = 0U, sat = 0U;

	for (unsigned k = 0U; k < N_EDGE * N_EDGE + 30000U; k++) {
		const int16_t ia = (k < N_EDGE * N_EDGE) ? edge[k % N_EDGE] : rand_q15();
		const int16_t ib = (k < N_EDGE * N_EDGE) ? edge[k / N_EDGE] : rand_q15();
		const uint32_t got = call_asm((const void *)mcf_clarke_q15, (uint32_t)(int32_t)ia,
					      (uint32_t)(int32_t)ib, 0U, 0U);
		uint32_t want = ab_u(mcf_clarke_q15_ref(ia, ib));

#ifdef MCF_INJECT_MISMATCH
		/* harness self-test: one corrupted reference value must fail the run */
		want ^= (k == 1000U) ? 1U : 0U;
#endif

		n++;
		if (got != want) {
			if (bad++ == 0U) {
				first_mismatch("clarke", pack(ia, 0), pack(ib, 0), got, want);
			}
		}
		const int16_t beta = (int16_t)(want >> 16);

		sat += (beta == INT16_MAX || beta == INT16_MIN) ? 1U : 0U;
	}
	report("clarke", n, bad, "saturated_beta", sat);
}

/* ------------------------------------------------------- Park, inverse Park */

typedef uint32_t (*ref2_fn)(uint32_t a, uint32_t b);

static uint32_t park_ref_u(uint32_t a, uint32_t b)
{
	return dq_u(mcf_park_q15_ref(u_ab(a), u_sc(b)));
}

static uint32_t ipark_ref_u(uint32_t a, uint32_t b)
{
	return ab_u(mcf_inv_park_q15_ref(u_dq(a), u_sc(b)));
}

static uint32_t svpwm_asm_u(uint32_t a, uint32_t b, struct mcf_duty_q15 *o)
{
	return call_asm((const void *)mcf_svpwm_q15, a, b, (uint32_t)(uintptr_t)o, 0U);
}

/* Inputs for the two-register kernels: edge grid x edge angles, random
 * full-range pairs, then unit-circle angles with random magnitudes.
 */
static void input_pair(unsigned k, uint32_t *a, uint32_t *b, int32_t mag_max)
{
	const unsigned n_grid = N_EDGE * N_EDGE * N_EDGE;

	if (k < n_grid) {
		*a = pack(edge[k % N_EDGE], edge[(k / N_EDGE) % N_EDGE]);
		const int16_t e = edge[k / (N_EDGE * N_EDGE)];

		/* angle: unit vectors, the INT16_MIN corners and mixed edges */
		switch (k % 4U) {
		case 0U:
			*b = pack(e, e);
			break;
		case 1U:
			*b = pack(e, (int16_t)-e);
			break;
		case 2U:
			*b = unit_sc(k / 4U, 64U);
			break;
		default:
			*b = pack(INT16_MIN, e);
			break;
		}
	} else if (k < n_grid + 30000U) {
		*a = xorshift32();
		*b = xorshift32();
	} else {
		/* realistic: |input| up to mag_max, angle on the unit circle */
		*a = pack((int16_t)rand_range(-mag_max, mag_max),
			  (int16_t)rand_range(-mag_max, mag_max));
		*b = unit_sc(xorshift32() % 4096U, 4096U);
	}
}

static void test_rot(const char *name, const void *asm_fn, ref2_fn ref)
{
	uint32_t n = 0U, bad = 0U, sat = 0U;
	const unsigned total = N_EDGE * N_EDGE * N_EDGE + 30000U + 10000U;

	for (unsigned k = 0U; k < total; k++) {
		uint32_t a, b;

		input_pair(k, &a, &b, 32767);
		const uint32_t got = call_asm(asm_fn, a, b, 0U, 0U);
		const uint32_t want = ref(a, b);

		n++;
		if (got != want && bad++ == 0U) {
			first_mismatch(name, a, b, got, want);
		}
		const int16_t lo = (int16_t)(want & 0xFFFFU), hi = (int16_t)(want >> 16);

		sat += (lo == INT16_MAX || lo == INT16_MIN || hi == INT16_MAX || hi == INT16_MIN)
			       ? 1U : 0U;
	}
	report(name, n, bad, "outputs_at_rail", sat);
}

/* ----------------------------------------------------------------- SVPWM */

static void test_svpwm(void)
{
	uint32_t n = 0U, bad = 0U, clipped = 0U;
	const unsigned total = N_EDGE * N_EDGE * N_EDGE + 30000U + 10000U;

	for (unsigned k = 0U; k < total; k++) {
		uint32_t a, b;
		struct mcf_duty_q15 got, want;

		/* realistic block: |d|, |q| <= 13377 keeps |v| inside 1/sqrt3 */
		input_pair(k, &a, &b, 13377);
		memset(&got, 0x5A, sizeof(got));
		(void)svpwm_asm_u(a, b, &got);
		mcf_svpwm_q15_ref(u_dq(a), u_sc(b), &want);
		n++;
		if ((got.a != want.a || got.b != want.b || got.c != want.c) && bad++ == 0U) {
			first_mismatch("svpwm", a, b, pack((int16_t)got.a, (int16_t)got.b),
				       pack((int16_t)want.a, (int16_t)want.b));
		}
		clipped += (want.a == 0U || want.a == 32767U || want.b == 0U ||
			    want.b == 32767U || want.c == 0U || want.c == 32767U) ? 1U : 0U;
	}
	report("svpwm", n, bad, "duty_at_0_or_full", clipped);
}

/* -------------------------------------------------------------------- PI */

static bool pi_same(const struct mcf_pi_q *a, const struct mcf_pi_q *b)
{
	return a->integ == b->integ && a->out == b->out && a->saturated == b->saturated;
}

static void random_pi(struct mcf_pi_q *pi, unsigned traj)
{
	const int32_t kp = rand_range(0, 16 * 65536);    /* 0 .. 16 */
	const int32_t kits = rand_range(0, 65536);       /* 0 .. 1 per step */
	const int32_t kawts = (traj % 3U == 0U) ? 0 : rand_range(1, 2 * 65536);
	const int32_t b = rand_range(0, 16384);
	int16_t lo = rand_q15(), hi = rand_q15();

	if (traj % 5U == 0U) { /* full-scale limits */
		lo = INT16_MIN;
		hi = INT16_MAX;
	}
	if (lo > hi) {
		const int16_t t = lo;

		lo = hi;
		hi = t;
	}
	mcf_pi_init(pi, kp, kits, kawts, b, lo, hi);
}

static void test_pi(void)
{
	uint32_t n = 0U, bad = 0U, sat_steps = 0U, integ_rail = 0U;
	const unsigned trajs = 400U, steps = 200U;

	for (unsigned t = 0U; t < trajs; t++) {
		struct mcf_pi_q pa, pr;

		random_pi(&pr, t);
		pa = pr;
		int16_t ref = rand_q15(), meas = rand_q15(), ff = 0;

		for (unsigned s = 0U; s < steps; s++) {
			switch (t % 4U) {
			case 0U: /* windup: error pinned at a rail for half the run, then reversed */
				ref = (s < steps / 2U) ? INT16_MAX : INT16_MIN;
				meas = (s < steps / 2U) ? INT16_MIN : INT16_MAX;
				break;
			case 1U: /* setpoint steps, measurement random walk */
				if (s % 50U == 0U) {
					ref = rand_q15();
				}
				meas = (int16_t)(meas + rand_range(-512, 512));
				break;
			case 2U: /* zero crossings around 0 with small errors */
				ref = (int16_t)rand_range(-3, 3);
				meas = (int16_t)rand_range(-3, 3);
				ff = (int16_t)rand_range(-2, 2);
				break;
			default: /* everything random, feed-forward too */
				ref = rand_q15();
				meas = rand_q15();
				ff = rand_q15();
				break;
			}
			const int16_t ua = (int16_t)call_asm((const void *)mcf_pi_step_q15,
							     (uint32_t)(uintptr_t)&pa,
							     (uint32_t)(int32_t)ref,
							     (uint32_t)(int32_t)meas,
							     (uint32_t)(int32_t)ff);
			const int16_t ur = mcf_pi_step_q15_ref(&pr, ref, meas, ff);

			n++;
			if ((ua != ur || !pi_same(&pa, &pr)) && bad++ == 0U) {
				first_mismatch("pi", pack(ref, meas), (uint32_t)t,
					       (uint32_t)pa.integ, (uint32_t)pr.integ);
			}
			sat_steps += pr.saturated;
			integ_rail += (pr.integ == INT32_MAX || pr.integ == INT32_MIN) ? 1U : 0U;
		}
	}
	report("pi_step", n, bad, "saturated_steps", sat_steps);
	put_s("  pi_step: steps with the integrator at the Q31 rail=");
	put_i((int32_t)integ_rail);
	flush();
}

/*
 * Fixed-point PI vs the float mc_pi_step() it ports. Gains are chosen so
 * that both sides use exactly the same values (kp = kp_q16 / 2^16 and so
 * on are exact in float, ts = 1). The outputs differ by rounding only:
 * the fixed version truncates b*ref and (u - v) to Q15, the float version
 * rounds every operation to 24 bits. Gains and limits are chosen so that
 * |P + I + ff| stays below 1.0: the Q31 saturation of the fixed version
 * (which the float version does not have) never engages, and the run
 * counts the steps where it would have (expected 0).
 */
#define PI_FLOAT_TOL_LSB 2

static void test_pi_vs_float(void)
{
	uint32_t n = 0U, bad = 0U, rail = 0U;
	int32_t worst = 0;
	const unsigned trajs = 200U, steps = 200U;

	for (unsigned t = 0U; t < trajs; t++) {
		const int32_t kp = rand_range(1, 16384);      /* 0 .. 0.25 */
		const int32_t kits = rand_range(1, 3277);     /* 0 .. 0.05 per step */
		const int32_t kawts = rand_range(1, 32768);   /* 0 .. 0.5 per step */
		const int32_t b = rand_range(8192, 16384);    /* 0.5 .. 1 */
		const int16_t lim = (int16_t)rand_range(4096, 13107); /* 0.125 .. 0.4 */
		struct mcf_pi_q pq;
		struct mc_pi pf;
		const struct mc_pi_cfg cfg = {
			.kp = (float)kp / 65536.0f,
			.ki = (float)kits / 65536.0f,
			.ts = 1.0f,
			.out_min = -(float)lim / 32768.0f,
			.out_max = (float)lim / 32768.0f,
			.k_aw = (float)kawts / 65536.0f,
			.aw = MC_AW_BACKCALC,
			.b_sp = (float)b / 16384.0f,
		};

		mcf_pi_init(&pq, kp, kits, kawts, b, (int16_t)-lim, lim);
		mc_pi_init(&pf, &cfg);
		int16_t ref = 0, meas = 0;

		for (unsigned s = 0U; s < steps; s++) {
			if (s % 40U == 0U) {
				ref = (int16_t)rand_range(-lim, lim);
			}
			meas = (int16_t)(meas + ((int32_t)pq.out - meas) / 8 + rand_range(-64, 64));
			const int16_t uq = (int16_t)call_asm((const void *)mcf_pi_step_q15,
							     (uint32_t)(uintptr_t)&pq,
							     (uint32_t)(int32_t)ref,
							     (uint32_t)(int32_t)meas, 0U);
			const float uf = mc_pi_step(&pf, (float)ref / 32768.0f,
						    (float)meas / 32768.0f, 0.0f);
			if (pq.integ == INT32_MAX || pq.integ == INT32_MIN ||
			    pf.integ >= 1.0f || pf.integ <= -1.0f) {
				rail++;
			}
			const int32_t uf_q15 = (int32_t)(uf * 32768.0f + ((uf < 0.0f) ? -0.5f : 0.5f));
			int32_t diff = (int32_t)uq - uf_q15;

			diff = (diff < 0) ? -diff : diff;
			worst = (diff > worst) ? diff : worst;
			n++;
			bad += (diff > PI_FLOAT_TOL_LSB) ? 1U : 0U;
		}
	}
	put_s("pi_vs_float: steps=");
	put_i((int32_t)n);
	put_s(" max_abs_diff_lsb=");
	put_i(worst);
	put_s(" tolerance_lsb=");
	put_i(PI_FLOAT_TOL_LSB);
	put_s(" over_tolerance=");
	put_i((int32_t)bad);
	put_s(" integrator_at_rail=");
	put_i((int32_t)rail);
	flush();
	float_over_tol += bad;
	float_rail += rail; /* the comparison is only valid if this stays 0 */
}

/* ------------------------------------------------------------------ main */

int main(void)
{
	put_s("mcf asm-vs-C tests, Cortex-M4 (ARMv7E-M) image");
	flush();
	if (data_sentinel != 0xC0FFEE11U || bss_sentinel != 0U || rng != 0x2545F491U) {
		put_s("startup: .data/.bss not initialised by Reset_Handler");
		flush();
		put_s("RESULT: FAIL");
		flush();
		return 1;
	}
	put_s("startup: .data copied, .bss zeroed");
	flush();

	test_clarke();
	test_rot("park", (const void *)mcf_park_q15, park_ref_u);
	test_rot("inv_park", (const void *)mcf_inv_park_q15, ipark_ref_u);
	test_svpwm();
	test_pi();
	test_pi_vs_float();

	put_s("aapcs_probe: calls=");
	put_i((int32_t)aapcs_calls);
	put_s(" violations=");
	put_i((int32_t)aapcs_violations);
	flush();
	put_s("TOTAL asm-vs-C vectors=");
	put_i((int32_t)total_vectors);
	put_s(" mismatches=");
	put_i((int32_t)total_mismatch);
	flush();

	const uint32_t fails = total_mismatch + aapcs_violations + float_over_tol + float_rail;

	put_s((fails == 0U) ? "RESULT: PASS" : "RESULT: FAIL");
	flush();
	return (int)fails;
}
