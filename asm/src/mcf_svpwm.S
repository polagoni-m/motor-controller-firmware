/*
 * Inverse Park + space-vector PWM duties in Q15, hand-written Thumb-2
 * (ARMv7E-M). C reference: mcf_svpwm_q15_ref() in ref/mcf_q_ref.c.
 *
 *   (alpha, beta) = inverse Park of (d, q) at angle (cos, sin)
 *   va = alpha
 *   vb = -alpha/2 + sqrt3/2 beta
 *   vc = -alpha/2 - sqrt3/2 beta
 *   v0 = -(max(va, vb, vc) + min(va, vb, vc)) / 2   (min-max injection)
 *   duty_x = usat15(0.5 + vx + v0)
 *
 * Voltages are in units of the DC bus (Q15 1.0 = vdc), so the linear range
 * is |v| <= 1/sqrt(3) = 18919 and a duty of 32767 is "always on". This is
 * the same min-max (common-mode) injection as foc_svpwm() on the foc
 * branch; outside the hexagon the duties are clipped per leg by USAT
 * instead of being scaled back onto the hexagon edge.
 *
 * AAPCS: r0 = q:d, r1 = sin:cos, r2 = struct mcf_duty_q15 *out; no
 * result. r4-r7 are callee-saved and pushed (four registers, so the
 * stack stays 8-byte aligned); the routine is a leaf and keeps lr.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
	.syntax unified
	.cpu cortex-m4
	.thumb
	.text

	.equ HALF_LSB, 0x4000		@ 2^14: rounding constant / duty 0.5
	.equ Q15_SQRT3_2, 28378		@ round(2^15 * sqrt(3) / 2)

	.global mcf_svpwm_q15
	.type mcf_svpwm_q15, %function
	.p2align 2
mcf_svpwm_q15:
	push	{r4-r7}

	@ inverse Park (same sequence as mcf_inv_park_q15, inlined)
	mov	r4, #HALF_LSB
	movs	r5, #0
	smlsld	r4, r5, r0, r1			@ r5:r4 = 2^14 + d cos - q sin
	lsrs	r4, r4, #15
	orr	r4, r4, r5, lsl #17
	ssat	r4, #16, r4			@ r4 = alpha = va

	mov	r5, #HALF_LSB
	movs	r6, #0
	smlaldx	r5, r6, r0, r1			@ r6:r5 = 2^14 + d sin + q cos
	lsrs	r5, r5, #15
	orr	r5, r5, r6, lsl #17
	ssat	r5, #16, r5			@ r5 = beta

	@ inverse Clarke in Q30 (no overflow: |t| + |h| < 2^31)
	movw	r6, #Q15_SQRT3_2
	mul	r6, r5, r6			@ r6 = t = sqrt3/2 beta      (Q30)
	lsls	r7, r4, #14			@ r7 = h = alpha / 2         (Q30)
	rsb	r7, r7, #HALF_LSB		@ r7 = 2^14 - h
	add	r0, r7, r6
	asrs	r0, r0, #15			@ r0 = vb = (t - h + 2^14) >> 15
	sub	r1, r7, r6
	asrs	r1, r1, #15			@ r1 = vc = (-t - h + 2^14) >> 15

	@ max and min of (va, vb, vc) without branches
	cmp	r4, r0
	itete	gt
	movgt	r6, r4				@ r6 = max(va, vb)
	movle	r6, r0
	movgt	r7, r0				@ r7 = min(va, vb)
	movle	r7, r4
	cmp	r1, r6
	it	gt
	movgt	r6, r1				@ r6 = vmax
	cmp	r1, r7
	it	lt
	movlt	r7, r1				@ r7 = vmin

	@ common offset 0.5 + v0 = 2^14 - ((vmax + vmin) >> 1)
	add	r6, r6, r7
	asrs	r6, r6, #1
	rsb	r6, r6, #HALF_LSB

	@ duties, each clamped to [0, 2^15 - 1] by USAT
	add	r4, r4, r6
	usat	r4, #15, r4
	add	r0, r0, r6
	usat	r0, #15, r0
	add	r1, r1, r6
	usat	r1, #15, r1
	strh	r4, [r2, #0]
	strh	r0, [r2, #2]
	strh	r1, [r2, #4]

	pop	{r4-r7}
	bx	lr
	.size mcf_svpwm_q15, . - mcf_svpwm_q15
