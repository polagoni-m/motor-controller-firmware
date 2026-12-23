/*
 * Fixed-point PI step with output clamp, setpoint weighting and
 * back-calculation anti-windup, hand-written Thumb-2 (ARMv7E-M).
 * C reference: mcf_pi_step_q15_ref() in ref/mcf_q_ref.c; it is a
 * fixed-point port of mc_pi_step() (lib/motorctl/src/pi.c, MC_AW_BACKCALC).
 *
 *   e = ref - meas                                  Q15 (17-bit range)
 *   P = sat32((b * ref >> 14) - meas) * kp)         Q15 x Q16 = Q31
 *   v = QADD(QADD(P, I), ff << 16)                  Q31, saturating
 *   u = clamp(v, out_min, out_max)                  Q31
 *   I = sat32(I + e * ki_ts + ((u - v) >> 16) * kaw_ts)   64-bit sum
 *   return u >> 16                                  Q15
 *
 * The routine is branch-free: every decision is an IT block, so the
 * instruction count (and the static cycle estimate) is the same on every
 * call, saturated or not.
 *
 * AAPCS: r0 = struct mcf_pi_q *, r1 = ref, r2 = meas, r3 = ff (int16_t,
 * sign-extended by the caller); result in r0 (sign-extended int16_t).
 * Seven state words are needed at once, so r4-r10 are saved; pushing
 * lr with them gives an even register count (8-byte stack alignment) and
 * lets the pop return directly.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
	.syntax unified
	.cpu cortex-m4
	.thumb
	.text

	@ struct mcf_pi_q offsets (checked by _Static_assert in mcf_q_ref.c)
	.equ PI_INTEG, 24
	.equ PI_OUT, 28
	.equ PI_SAT, 30

	.global mcf_pi_step_q15
	.type mcf_pi_step_q15, %function
	.p2align 2
mcf_pi_step_q15:
	push	{r4-r10, lr}
	@ r4 = kp, r5 = ki_ts, r6 = kaw_ts, r7 = b, r8 = out_min,
	@ r9 = out_max, r10 = I   (one LDM instead of seven LDRs)
	ldm	r0, {r4-r10}

	sub	r12, r1, r2			@ r12 = e = ref - meas
	mul	r7, r7, r1			@ r7  = b * ref          (Q14 x Q15)
	rsb	r2, r2, r7, asr #14		@ r2  = (b ref >> 14) - meas

	@ proportional term, 64-bit product saturated to 32 bits
	smull	r1, r4, r2, r4			@ r4:r1 = pe * kp        (Q31 in 64 bits)
	cmp	r4, r1, asr #31			@ fits in 32 bits iff hi == sign(lo)
	itt	ne
	mvnne	r1, #0x80000000			@ overflow: r1 = 0x7fffffff ...
	eorne	r1, r1, r4, asr #31		@ ... or 0x80000000 if the product < 0

	@ unclamped output, saturating adds (QADD clips at +-1.0 in Q31)
	qadd	r1, r1, r10			@ r1 = P + I
	lsls	r3, r3, #16			@ r3 = ff in Q31
	qadd	r1, r1, r3			@ r1 = v = P + I + ff

	@ output clamp u = max(min(v, out_max), out_min)
	cmp	r1, r9
	ite	gt
	movgt	r2, r9
	movle	r2, r1				@ r2 = min(v, out_max)
	cmp	r2, r8
	it	lt
	movlt	r2, r8				@ r2 = u

	@ saturated flag = (u != v)
	subs	r4, r2, r1			@ zero iff u == v
	it	ne
	movne	r4, #1				@ r4 = 0 or 1

	@ back-calculation term (u - v) in Q15
	qsub	r3, r2, r1			@ r3 = u - v, saturating   (Q31)
	asrs	r3, r3, #16			@ r3 = (u - v) >> 16       (Q15)

	@ integrator: 64-bit accumulator r1:r10 starts at sign-extended I
	asrs	r1, r10, #31			@ r1:r10 = I
	smlal	r10, r1, r12, r5		@ += e * ki_ts
	smlal	r10, r1, r3, r6			@ += (u - v) * kaw_ts
	cmp	r1, r10, asr #31		@ saturate the 64-bit sum to 32 bits
	itt	ne
	mvnne	r10, #0x80000000
	eorne	r10, r10, r1, asr #31

	@ write back and return u >> 16 (u is inside the Q15 limits, so the
	@ arithmetic shift already gives a sign-extended int16_t)
	asrs	r2, r2, #16
	str	r10, [r0, #PI_INTEG]
	strh	r2, [r0, #PI_OUT]
	strb	r4, [r0, #PI_SAT]
	mov	r0, r2
	pop	{r4-r10, pc}
	.size mcf_pi_step_q15, . - mcf_pi_step_q15
