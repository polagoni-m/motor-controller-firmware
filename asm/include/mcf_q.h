/*
 * Fixed-point (Q15 / Q31) motor-control kernels: Clarke, Park, an
 * anti-windup PI step and inverse Park + space-vector PWM.
 *
 * Every kernel exists twice:
 *   mcf_NAME      hand-written Thumb-2 assembly (src/, ARMv7E-M)
 *   mcf_NAME_ref  portable C11 reference (ref/mcf_q_ref.c)
 * and the test image checks that both give bit-identical results.
 *
 * Q formats
 *   Q15: int16_t, value = x / 32768, range [-1, 1 - 2^-15]
 *   Q31: int32_t, value = x / 2^31,  range [-1, 1 - 2^-31]
 *   Q16 gain: int32_t, value = x / 65536 (gains above 1.0 are allowed)
 *   Q14 weight: int32_t, value = x / 16384 (1.0 = 16384 is representable)
 *
 * Rounding: Clarke, Park and inverse Park round to nearest (add 2^14
 * before the >> 15). The PI step truncates (arithmetic shift right, i.e.
 * toward minus infinity), see docs/ASM_NOTES.md.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef MCF_Q_H_
#define MCF_Q_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Two Q15 values packed in one 32-bit word. A 4-byte composite is passed
 * and returned in a single core register under the AAPCS, so these types
 * travel in r0 / r1 without touching memory. The first member is in bits
 * [15:0] (little-endian), which is the bottom half that the dual 16-bit
 * DSP instructions (SMLALD, SMLSLDX, PKHBT) operate on.
 */
typedef struct {
	int16_t alpha; /* bits [15:0]  */
	int16_t beta;  /* bits [31:16] */
} mcf_ab_q15;

typedef struct {
	int16_t d;
	int16_t q;
} mcf_dq_q15;

/* Rotor angle as a (cos, sin) pair in Q15. cos(0) = 1.0 is not
 * representable in Q15, a table or CORDIC would supply 32767.
 */
typedef struct {
	int16_t cos; /* bits [15:0]  */
	int16_t sin; /* bits [31:16] */
} mcf_sc_q15;

/*
 * Fixed-point PI controller with output clamp, setpoint weighting and
 * back-calculation anti-windup. Fixed-point port of mc_pi_step()
 * (lib/motorctl/src/pi.c, MC_AW_BACKCALC):
 *
 *   e = ref - meas
 *   v = kp * (b * ref - meas) + I + ff
 *   u = clamp(v, out_min, out_max)
 *   I = I + ki*ts * e + k_aw*ts * (u - v)
 *
 * The layout is fixed: the assembly loads it with fixed offsets
 * (see the MCF_PI_OFF_* checks in ref/mcf_q_ref.c).
 */
struct mcf_pi_q {
	int32_t kp_q16;    /*  0: proportional gain, Q16            */
	int32_t kits_q16;  /*  4: ki * ts, Q16 (Q15 error -> Q31 I)  */
	int32_t kawts_q16; /*  8: k_aw * ts, Q16                     */
	int32_t b_q14;     /* 12: setpoint weight, Q14 (1.0 = 16384), 0 <= b < 4.0 */
	int32_t out_min;   /* 16: lower output limit, Q31 (= Q15 << 16) */
	int32_t out_max;   /* 20: upper output limit, Q31            */
	int32_t integ;     /* 24: integrator, Q31                    */
	int16_t out;       /* 28: last saturated output, Q15         */
	uint8_t saturated; /* 30: 1 if the last output was clamped   */
	uint8_t pad;       /* 31 */
};

/* Configure from Q15 limits and the gains; resets the integrator.
 * b_q14 <= 0 selects b = 1.0 (as mc_pi_init). b is limited to below 4.0
 * (b_q14 <= 65535): then |b_q14 * ref| < 2^16 * 2^15 = 2^31, so the 32-bit
 * MUL in the assembly and the int32 product in C cannot overflow.
 */
void mcf_pi_init(struct mcf_pi_q *pi, int32_t kp_q16, int32_t kits_q16, int32_t kawts_q16,
		 int32_t b_q14, int16_t out_min_q15, int16_t out_max_q15);

/* Duties for the three legs, Q15 on-time fractions in [0, 32767]. */
struct mcf_duty_q15 {
	uint16_t a, b, c;
};

/* ---- hand-written Thumb-2 assembly ---- */
mcf_ab_q15 mcf_clarke_q15(int16_t ia, int16_t ib);
mcf_dq_q15 mcf_park_q15(mcf_ab_q15 ab, mcf_sc_q15 sc);
mcf_ab_q15 mcf_inv_park_q15(mcf_dq_q15 dq, mcf_sc_q15 sc);
int16_t mcf_pi_step_q15(struct mcf_pi_q *pi, int16_t ref, int16_t meas, int16_t ff);
void mcf_svpwm_q15(mcf_dq_q15 dq, mcf_sc_q15 sc, struct mcf_duty_q15 *out);

/* ---- C reference ---- */
mcf_ab_q15 mcf_clarke_q15_ref(int16_t ia, int16_t ib);
mcf_dq_q15 mcf_park_q15_ref(mcf_ab_q15 ab, mcf_sc_q15 sc);
mcf_ab_q15 mcf_inv_park_q15_ref(mcf_dq_q15 dq, mcf_sc_q15 sc);
int16_t mcf_pi_step_q15_ref(struct mcf_pi_q *pi, int16_t ref, int16_t meas, int16_t ff);
void mcf_svpwm_q15_ref(mcf_dq_q15 dq, mcf_sc_q15 sc, struct mcf_duty_q15 *out);

#ifdef __cplusplus
}
#endif

#endif /* MCF_Q_H_ */
