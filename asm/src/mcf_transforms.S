/*
 * Clarke, Park and inverse Park transforms in Q15, hand-written Thumb-2
 * for ARMv7E-M (Cortex-M4 / M4F, Cortex-M7). C reference: ref/mcf_q_ref.c.
 *
 * Calling convention (AAPCS):
 *   - arguments in r0-r3, result in r0
 *   - r0-r3, r12 and the flags are caller-saved (scratch); r4-r11 must be
 *     preserved; lr holds the return address
 *   - a 4-byte composite (mcf_ab_q15, mcf_dq_q15, mcf_sc_q15) is passed and
 *     returned in one register, first member in bits [15:0]
 *   - int16_t arguments arrive sign-extended to 32 bits (the caller does it)
 * All three routines are leaves that use only r0-r3 and r12, so they push
 * nothing and return with bx lr.
 *
 * Rounding: products are Q15 x Q15 = Q30; 2^14 is added before the
 * shift by 15 (round half up), then SSAT #16 clamps to [-32768, 32767].
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
	.syntax unified
	.cpu cortex-m4
	.thumb
	.text

	.equ Q15_INV_SQRT3, 18919	@ round(2^15 / sqrt(3))
	.equ HALF_LSB, 0x4000		@ 2^14, rounding constant for >> 15

/*
 * mcf_ab_q15 mcf_clarke_q15(int16_t ia, int16_t ib)
 *
 *   alpha = ia
 *   beta  = (ia + 2 ib) / sqrt(3)      (assumes ia + ib + ic = 0)
 *
 * in:  r0 = ia (Q15, sign-extended), r1 = ib (Q15, sign-extended)
 * out: r0 = beta << 16 | alpha
 * |ia + 2 ib| <= 98304 and 98304 * 18919 + 2^14 < 2^31, so a 32-bit MLA
 * cannot overflow; only the final shift needs saturation.
 */
	.global mcf_clarke_q15
	.type mcf_clarke_q15, %function
	.p2align 2
mcf_clarke_q15:
	add	r1, r0, r1, lsl #1		@ r1 = ia + 2 ib (barrel shifter, free)
	movw	r2, #Q15_INV_SQRT3		@ r2 = 1/sqrt(3) in Q15
	mov	r3, #HALF_LSB			@ r3 = rounding constant
	mla	r1, r1, r2, r3			@ r1 = (ia + 2 ib) * K + 2^14  (Q30)
	ssat	r1, #16, r1, asr #15		@ r1 = sat16(r1 >> 15) = beta
	pkhbt	r0, r0, r1, lsl #16		@ r0[15:0] = alpha, r0[31:16] = beta
	bx	lr
	.size mcf_clarke_q15, . - mcf_clarke_q15

/*
 * mcf_dq_q15 mcf_park_q15(mcf_ab_q15 ab, mcf_sc_q15 sc)
 *
 *   d =  alpha cos + beta sin
 *   q = -alpha sin + beta cos
 *
 * in:  r0 = beta:alpha, r1 = sin:cos (packed Q15 pairs)
 * out: r0 = q:d
 * The dual 16-bit multiply-accumulate instructions do both products of
 * each output in one instruction. They accumulate into a 64-bit register
 * pair, so the (-1)(-1) + (-1)(-1) = 2.0 corner cannot wrap; the
 * accumulator is pre-loaded with 2^14 to round.
 */
	.global mcf_park_q15
	.type mcf_park_q15, %function
	.p2align 2
mcf_park_q15:
	mov	r2, #HALF_LSB			@ r3:r2 = 64-bit accumulator = 2^14
	movs	r3, #0
	smlald	r2, r3, r0, r1			@ += alpha*cos + beta*sin       (d, Q30)
	lsrs	r2, r2, #15			@ r2 = low word of (r3:r2) >> 15 ...
	orr	r2, r2, r3, lsl #17		@ ... plus the bits from the high word
	ssat	r2, #16, r2			@ r2 = d (Q15)

	mov	r3, #HALF_LSB			@ r12:r3 = new accumulator = 2^14
	mov	r12, #0
	smlsldx	r3, r12, r1, r0			@ += cos*beta - sin*alpha       (q, Q30)
	lsrs	r3, r3, #15
	orr	r3, r3, r12, lsl #17
	ssat	r3, #16, r3			@ r3 = q (Q15)

	pkhbt	r0, r2, r3, lsl #16		@ r0 = q:d
	bx	lr
	.size mcf_park_q15, . - mcf_park_q15

/*
 * mcf_ab_q15 mcf_inv_park_q15(mcf_dq_q15 dq, mcf_sc_q15 sc)
 *
 *   alpha = d cos - q sin
 *   beta  = d sin + q cos
 *
 * in:  r0 = q:d, r1 = sin:cos
 * out: r0 = beta:alpha
 */
	.global mcf_inv_park_q15
	.type mcf_inv_park_q15, %function
	.p2align 2
mcf_inv_park_q15:
	mov	r2, #HALF_LSB
	movs	r3, #0
	smlsld	r2, r3, r0, r1			@ += d*cos - q*sin              (alpha)
	lsrs	r2, r2, #15
	orr	r2, r2, r3, lsl #17
	ssat	r2, #16, r2

	mov	r3, #HALF_LSB
	mov	r12, #0
	smlaldx	r3, r12, r0, r1			@ += d*sin + q*cos              (beta)
	lsrs	r3, r3, #15
	orr	r3, r3, r12, lsl #17
	ssat	r3, #16, r3

	pkhbt	r0, r2, r3, lsl #16		@ r0 = beta:alpha
	bx	lr
	.size mcf_inv_park_q15, . - mcf_inv_park_q15
