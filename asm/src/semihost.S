/*
 * Test support in Thumb-2: Arm semihosting calls and an AAPCS
 * register-preservation probe.
 *
 * Semihosting: on M-profile the request is BKPT 0xAB with the operation
 * number in r0 and the argument in r1; the debugger or emulator
 * (QEMU with -semihosting-config enable=on) services it and returns in r0.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
	.syntax unified
	.cpu cortex-m4
	.thumb
	.text

	.equ SYS_WRITE0, 0x04		@ write a NUL-terminated string
	.equ SYS_EXIT, 0x18		@ end the session
	.equ ADP_Stopped_ApplicationExit, 0x20026	@ emulator exit status 0
	.equ ADP_Stopped_RunTimeErrorUnknown, 0x20023	@ emulator exit status 1

/* void mcf_sh_write0(const char *s)   r0 = s */
	.global mcf_sh_write0
	.type mcf_sh_write0, %function
	.p2align 2
mcf_sh_write0:
	mov	r1, r0				@ r1 = argument (string address)
	movs	r0, #SYS_WRITE0
	bkpt	0xab
	bx	lr
	.size mcf_sh_write0, . - mcf_sh_write0

/* void mcf_sh_exit(int pass)   r0 = 1 -> exit status 0, 0 -> status 1 */
	.global mcf_sh_exit
	.type mcf_sh_exit, %function
	.p2align 2
mcf_sh_exit:
	cmp	r0, #0
	ite	ne
	ldrne	r1, =ADP_Stopped_ApplicationExit
	ldreq	r1, =ADP_Stopped_RunTimeErrorUnknown
	movs	r0, #SYS_EXIT
	bkpt	0xab
1:	b	1b
	.size mcf_sh_exit, . - mcf_sh_exit

/*
 * uint32_t mcf_aapcs_call(void *fn, const uint32_t args[4], uint32_t *ret)
 *
 * Calls fn(args[0..3]) with recognisable values in every callee-saved
 * register (r4-r11), stores fn's r0 in *ret and returns 0 if r4-r11 and
 * sp came back unchanged (non-zero otherwise). This checks the AAPCS
 * obligations of the hand-written routines directly, which a value
 * comparison alone would not catch.
 */
	.global mcf_aapcs_call
	.type mcf_aapcs_call, %function
	.p2align 2
mcf_aapcs_call:
	push	{r2, r4-r11, lr}		@ 10 words: keeps 8-byte alignment
	mov	r12, r0				@ r12 = fn
	ldr	r0, =probe_sp
	mov	r2, sp
	str	r2, [r0]			@ remember sp
	ldm	r1, {r0-r3}			@ the four arguments
	ldr	r4, =0x4a4a0004
	ldr	r5, =0x5a5a0005
	ldr	r6, =0x6a6a0006
	ldr	r7, =0x7a7a0007
	ldr	r8, =0x8a8a0008
	ldr	r9, =0x9a9a0009
	ldr	r10, =0xaaaa000a
	ldr	r11, =0xbaba000b
	blx	r12
	@ r0 = fn result; r1-r3, r12 are free now
	ldr	r1, =0x4a4a0004
	eor	r3, r4, r1
	ldr	r1, =0x5a5a0005
	eor	r1, r5, r1
	orr	r3, r3, r1
	ldr	r1, =0x6a6a0006
	eor	r1, r6, r1
	orr	r3, r3, r1
	ldr	r1, =0x7a7a0007
	eor	r1, r7, r1
	orr	r3, r3, r1
	ldr	r1, =0x8a8a0008
	eor	r1, r8, r1
	orr	r3, r3, r1
	ldr	r1, =0x9a9a0009
	eor	r1, r9, r1
	orr	r3, r3, r1
	ldr	r1, =0xaaaa000a
	eor	r1, r10, r1
	orr	r3, r3, r1
	ldr	r1, =0xbaba000b
	eor	r1, r11, r1
	orr	r3, r3, r1
	ldr	r1, =probe_sp
	ldr	r1, [r1]
	mov	r2, sp
	eor	r1, r1, r2
	orr	r3, r3, r1			@ r3 = 0 iff everything was preserved
	ldr	r2, [sp]			@ saved ret pointer
	str	r0, [r2]
	mov	r0, r3
	pop	{r2, r4-r11, pc}
	.size mcf_aapcs_call, . - mcf_aapcs_call

	.bss
	.p2align 2
probe_sp:
	.space	4
