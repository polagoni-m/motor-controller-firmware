# Thumb-2 assembly kernels: build the asm-vs-C test image and run it on an
# emulated Cortex-M4 (QEMU mps2-an386, semihosting).
#
#   make            build build/mcf_asm_test.elf
#   make test       run it under QEMU; exit status 0 only if every check passes
#   make report     code size / instruction count / static cycle table
#   make selftest   check that the harness itself fails on an injected mismatch
#
# CROSS and QEMU can point at any arm-none-eabi toolchain and qemu-system-arm
# (the CI uses the Ubuntu 24.04 packages).
#
# Copyright (c) 2026 polagoni-m
# SPDX-License-Identifier: MIT

CROSS ?= arm-none-eabi-
QEMU ?= qemu-system-arm
PYTHON ?= python3
CC := $(CROSS)gcc
OBJDUMP := $(CROSS)objdump
NM := $(CROSS)nm
SIZE := $(CROSS)size

B := build
ARCH := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
WARN := -Wall -Wextra -Werror -Wdouble-promotion -Wshadow
CFLAGS := $(ARCH) -std=c11 -O2 -g -ffreestanding -fno-tree-loop-distribute-patterns -ffunction-sections $(WARN) \
	-Iinclude -I../lib/motorctl/include $(EXTRA_CFLAGS)
ASFLAGS := $(ARCH) -g -Wa,--fatal-warnings
LDFLAGS := $(ARCH) -nostartfiles -nostdlib -T link/mps2_an386.ld -Wl,--gc-sections \
	-Wl,-Map,$(B)/mcf_asm_test.map

ASM_SRC := src/startup_m4.S src/semihost.S src/mcf_transforms.S src/mcf_pi.S src/mcf_svpwm.S
C_SRC := ref/mcf_q_ref.c test/test_main.c test/libc_min.c ../lib/motorctl/src/pi.c
OBJS := $(patsubst %.S,$(B)/%.o,$(notdir $(ASM_SRC))) $(patsubst %.c,$(B)/%.o,$(notdir $(C_SRC)))

vpath %.S src
vpath %.c ref test ../lib/motorctl/src

ELF := $(B)/mcf_asm_test.elf
QEMU_FLAGS := -M mps2-an386 -cpu cortex-m4 -nographic -monitor none -serial none \
	-semihosting-config enable=on,target=native

.PHONY: all test report selftest clean
all: $(ELF)

$(B):
	mkdir -p $@

$(B)/%.o: %.S | $(B)
	$(CC) $(ASFLAGS) -c $< -o $@

$(B)/%.o: %.c | $(B)
	$(CC) $(CFLAGS) -c $< -o $@

$(ELF): $(OBJS) link/mps2_an386.ld
	$(CC) $(LDFLAGS) $(OBJS) -lgcc -o $@
	$(SIZE) $@

test: $(ELF)
	timeout 300 $(QEMU) $(QEMU_FLAGS) -kernel $(ELF)

# One reference value corrupted on purpose: the run must exit non-zero.
selftest:
	@if $(MAKE) -s B=$(B)/inject EXTRA_CFLAGS=-DMCF_INJECT_MISMATCH test; then \
		echo "selftest: injected mismatch was NOT detected"; exit 1; \
	else echo "selftest: injected mismatch detected, run failed as expected"; fi

# The C reference compiled on its own at -O2 and -Os, for the size table.
$(B)/ref_O2.o: ref/mcf_q_ref.c | $(B)
	$(CC) $(ARCH) -std=c11 -O2 -ffreestanding -Iinclude -c $< -o $@
$(B)/ref_Os.o: ref/mcf_q_ref.c | $(B)
	$(CC) $(ARCH) -std=c11 -Os -ffreestanding -Iinclude -c $< -o $@

report: $(B)/mcf_transforms.o $(B)/mcf_pi.o $(B)/mcf_svpwm.o $(B)/ref_O2.o $(B)/ref_Os.o
	$(PYTHON) tools/asm_report.py --objdump $(OBJDUMP) --build $(B)

clean:
	rm -rf $(B)
