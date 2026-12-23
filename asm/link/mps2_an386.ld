/*
 * Linker script for the test image on QEMU's mps2-an386 (Cortex-M4):
 * code and read-only data in SSRAM1 at 0x00000000 (the vector table must
 * be at 0x0 after reset), data, bss and stack in SSRAM2 at 0x20000000.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
ENTRY(Reset_Handler)

MEMORY
{
	CODE (rx)  : ORIGIN = 0x00000000, LENGTH = 1M
	RAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 256K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);	/* full-descending stack, 8-byte aligned */

SECTIONS
{
	.isr_vector : {
		KEEP(*(.isr_vector))
	} > CODE

	.text : {
		*(.text .text.*)
		*(.rodata .rodata.*)
		. = ALIGN(4);
	} > CODE

	.ARM.exidx : {
		*(.ARM.exidx* .gnu.linkonce.armexidx.*)
	} > CODE

	_sidata = LOADADDR(.data);

	.data : {
		. = ALIGN(4);
		_sdata = .;
		*(.data .data.*)
		. = ALIGN(4);
		_edata = .;
	} > RAM AT > CODE

	.bss (NOLOAD) : {
		. = ALIGN(4);
		_sbss = .;
		*(.bss .bss.* COMMON)
		. = ALIGN(4);
		_ebss = .;
	} > RAM
}
