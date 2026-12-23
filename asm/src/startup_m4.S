/*
 * Minimal bare-metal start-up for a Cortex-M4F (ARMv7E-M), hand-written
 * Thumb-2. Used by the test image that runs on an emulated Cortex-M4
 * (QEMU mps2-an386); the same sequence applies to any Cortex-M4F part,
 * only the linker script (memory map) and the vector count change.
 *
 *   - vector table: initial MSP, Reset_Handler, the ARMv7-M system
 *     exceptions; every handler defaults to Default_Handler (weak, so C
 *     code can override any of them)
 *   - Reset_Handler: copy .data from its load address, zero .bss, enable
 *     the FPU (CPACR CP10/CP11 full access), call main(), report the
 *     result through semihosting and stop
 *   - Default_Handler: an unexpected exception or fault prints a message
 *     and ends the run as a failure, so a test cannot hang silently
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
	.syntax unified
	.cpu cortex-m4
	.fpu fpv4-sp-d16
	.thumb

	.equ CPACR, 0xE000ED88		@ Coprocessor Access Control Register
	.equ CPACR_CP10_CP11, (0xF << 20)	@ CP10 + CP11 = full access

/* ---- vector table (placed at 0x0 by the linker script) ---- */
	.section .isr_vector, "a", %progbits
	.p2align 2
	.global __isr_vector
__isr_vector:
	.word	_estack			@  0: initial main stack pointer
	.word	Reset_Handler		@  1: reset (bit 0 set: Thumb state)
	.word	NMI_Handler		@  2
	.word	HardFault_Handler	@  3
	.word	MemManage_Handler	@  4
	.word	BusFault_Handler	@  5
	.word	UsageFault_Handler	@  6
	.word	0, 0, 0, 0		@  7-10: reserved
	.word	SVC_Handler		@ 11
	.word	DebugMon_Handler	@ 12
	.word	0			@ 13: reserved
	.word	PendSV_Handler		@ 14
	.word	SysTick_Handler		@ 15
	.size __isr_vector, . - __isr_vector

	.text

/* ---- Reset_Handler ---- */
	.global Reset_Handler
	.type Reset_Handler, %function
	.p2align 2
Reset_Handler:
	@ The core has already loaded MSP from word 0 of the vector table.

	@ copy initialised data: [_sdata, _edata) <- _sidata (load address)
	ldr	r0, =_sidata
	ldr	r1, =_sdata
	ldr	r2, =_edata
1:	cmp	r1, r2
	bhs	2f
	ldr	r3, [r0], #4			@ post-indexed: load, then r0 += 4
	str	r3, [r1], #4
	b	1b

	@ zero .bss: [_sbss, _ebss)
2:	ldr	r1, =_sbss
	ldr	r2, =_ebss
	movs	r3, #0
3:	cmp	r1, r2
	bhs	4f
	str	r3, [r1], #4
	b	3b

	@ enable the FPU before any floating-point instruction runs
	@ (read-modify-write so other CPACR bits are kept)
4:	ldr	r0, =CPACR
	ldr	r1, [r0]
	orr	r1, r1, #CPACR_CP10_CP11
	str	r1, [r0]
	dsb					@ let the write complete ...
	isb					@ ... and refetch with the FPU enabled

	bl	main				@ r0 = number of failures
	cmp	r0, #0
	ite	eq
	moveq	r0, #1				@ pass
	movne	r0, #0				@ fail
	bl	mcf_sh_exit			@ does not return
5:	b	5b
	.size Reset_Handler, . - Reset_Handler

/* ---- Default_Handler ---- */
	.global Default_Handler
	.type Default_Handler, %function
	.p2align 2
Default_Handler:
	ldr	r0, =fault_msg
	bl	mcf_sh_write0
	movs	r0, #0				@ fail
	bl	mcf_sh_exit
6:	b	6b
	.size Default_Handler, . - Default_Handler

	@ every system handler is a weak alias of Default_Handler
	.macro weak_default name
	.weak \name
	.thumb_set \name, Default_Handler
	.endm
	weak_default NMI_Handler
	weak_default HardFault_Handler
	weak_default MemManage_Handler
	weak_default BusFault_Handler
	weak_default UsageFault_Handler
	weak_default SVC_Handler
	weak_default DebugMon_Handler
	weak_default PendSV_Handler
	weak_default SysTick_Handler

	.section .rodata
fault_msg:
	.asciz	"FAIL: unexpected exception (Default_Handler)\n"
