# Thumb-2 assembly kernels: design notes

Hand-written ARMv7E-M (Cortex-M4F) assembly for the fixed-point inner loop
of field-oriented control, in GNU `as` unified syntax, each routine checked
bit for bit against a C reference on an emulated Cortex-M4 (QEMU
`mps2-an386`).

| Result | Value | Source |
|---|---|---|
| asm-vs-C vectors | 242,544 | [`results/asm/qemu_test_output.txt`](../results/asm/qemu_test_output.txt) |
| mismatches | 0 (bit-exact on every routine) | same |
| AAPCS probe (r4-r11 and sp preserved) | 282,544 calls, 0 violations | same |
| fixed-point PI vs float `mc_pi_step()` | 40,000 steps, max difference 1 LSB (tolerance 2 LSB) | same |
| code size, asm vs C `-O2` (five routines) | 366 B vs 1,078 B | [`results/asm/size_and_cycles.md`](../results/asm/size_and_cycles.md) |
| static cycle estimate, PI step | 60-67 cycles (Cortex-M4 timing table, not measured) | same |

## Files

| Path | Contents |
|---|---|
| `asm/src/startup_m4.S` | vector table, `Reset_Handler`, `Default_Handler` |
| `asm/src/mcf_transforms.S` | `mcf_clarke_q15`, `mcf_park_q15`, `mcf_inv_park_q15` |
| `asm/src/mcf_pi.S` | `mcf_pi_step_q15` |
| `asm/src/mcf_svpwm.S` | `mcf_svpwm_q15` (inverse Park + SVPWM duties) |
| `asm/src/semihost.S` | semihosting write/exit, `mcf_aapcs_call` register probe |
| `asm/ref/mcf_q_ref.c` | C reference for every routine, `mcf_pi_init` |
| `asm/include/mcf_q.h` | types, Q formats, prototypes |
| `asm/test/test_main.c` | test image: vectors, comparisons, report |
| `asm/link/mps2_an386.ld` | memory map of the QEMU machine |
| `asm/tools/asm_report.py` | size / instruction count / static cycle table |

## Calling convention (AAPCS)

| Registers | Role | Who saves |
|---|---|---|
| r0-r3 | arguments 1-4, r0 also the result | caller (scratch for the callee) |
| r12 (ip) | intra-procedure scratch | caller |
| r4-r11 | variables | callee: must restore before returning |
| r13 (sp) | full-descending stack, 8-byte aligned at public interfaces | callee keeps it balanced |
| r14 (lr) | return address | callee saves it only if it makes a call |
| s0-s15 / s16-s31 | FP scratch / FP callee-saved (hard-float ABI) | not used by these kernels |

Points the routines rely on:

- **4-byte composites travel in one register.** `mcf_ab_q15`, `mcf_dq_q15`
  and `mcf_sc_q15` are two `int16_t` each. The AAPCS passes a composite of
  up to 4 bytes in a core register and returns it in r0, first member in
  bits [15:0] (little-endian). That is exactly the operand layout of the
  ARMv7E-M dual 16-bit instructions, so Park receives `beta:alpha` in r0
  and `sin:cos` in r1 and never touches memory.
- **Narrow arguments arrive extended.** The caller sign-extends `int16_t`
  arguments to 32 bits, so `ia`, `ref` etc. can be used directly in 32-bit
  arithmetic. Results are returned extended as well (`asrs r2, r2, #16`
  in the PI already yields a sign-extended `int16_t`).
- **Leaves avoid the stack where they can.** Clarke, Park and inverse Park
  use only r0-r3 and r12 and return with `bx lr`. The PI needs seven state
  words live at once, so it pushes r4-r10 together with lr (eight
  registers: the stack stays 8-byte aligned and `pop {..., pc}` returns).
  SVPWM pushes r4-r7 (four registers, aligned) and returns with `bx lr`.
- **Checked, not assumed.** Every assembly call in the test image goes
  through `mcf_aapcs_call`, which loads marker values into r4-r11, records
  sp, calls the routine and compares afterwards.

## Q formats and overflow bounds

| Signal | Format | Notes |
|---|---|---|
| phase currents, alpha/beta, d/q, voltages | Q15 `int16_t` | 1.0 = full scale (voltages: 1.0 = Vdc) |
| sin, cos | Q15 | cos(0) = 32767, 1.0 is not representable |
| products | Q30 in 32 bits, or in a 64-bit pair when two are summed | |
| PI integrator, output, limits | Q31 `int32_t` | output returned as Q15 = Q31 >> 16 |
| `kp`, `ki*ts`, `k_aw*ts` | Q16 `int32_t` | gains above 1.0 allowed |
| setpoint weight b | Q14 | so b = 1.0 (16384) is representable |

- **Clarke:** `beta = (ia + 2 ib) / sqrt(3)`. `|ia + 2 ib| <= 98,304` and
  `98,304 * 18,919 + 2^14 < 2^31`, so a single 32-bit `MLA` cannot
  overflow; only the result can leave Q15 (for currents that are not a
  balanced set) and `SSAT #16` clips it.
- **Park / inverse Park:** each output is the sum of two Q15 x Q15
  products. `(-1)(-1) + (-1)(-1) = 2.0` is `2^31` in Q30, one more than
  `INT32_MAX`. A 32-bit `SMUAD` would wrap there (it only sets the sticky
  Q flag), so the 64-bit forms `SMLALD` / `SMLSLDX` are used: same single
  cycle on the M4, no wrap. The test grid includes the `INT16_MIN` corners.
- **SVPWM inverse Clarke:** `|sqrt3/2 * beta| + |alpha / 2|` in Q30 is at
  most `(0.866 + 0.5) * 2^30 < 2^31`, so 32-bit `MUL` and shifts suffice.
- **PI:** the error `ref - meas` needs 17 bits. `pe * kp` can exceed 32
  bits for large gains, so it is formed by `SMULL` and saturated to 32
  bits. The integrator update sums two 49-bit products and the old
  integrator in a 64-bit `SMLAL` accumulator and saturates once.

## Rounding

- Transforms round to nearest (half up): the accumulator is preloaded with
  `2^14`, then shifted right by 15. In the dual-MAC routines the constant
  goes into the 64-bit accumulator before `SMLALD`, so rounding costs no
  extra instruction.
- The 64-bit accumulator is shifted by 15 with `lsrs lo, lo, #15` +
  `orr lo, lo, hi, lsl #17`, which is exact because the result fits in 32
  bits (`|sum| <= 2^31 + 2^14`).
- The PI truncates (arithmetic shift right, toward minus infinity) in
  `b * ref >> 14`, `(u - v) >> 16` and the Q31-to-Q15 output.

The C reference does the same operations in the same order with the same
widths, which is why the comparison is bit-exact with no tolerance.

## Saturation instructions

| Instruction | Used for | Behaviour |
|---|---|---|
| `SSAT Rd, #16, Rn, asr #15` | Q30 -> Q15 with clip | clamps to [-32768, 32767]; the optional shift is applied first, free |
| `USAT Rd, #15, Rn` | duty clamp | clamps to [0, 32767] |
| `QADD`, `QSUB` | PI sums `P + I + ff`, `u - v` | 32-bit saturating add / subtract |
| `SMULL` / `SMLAL` + `cmp hi, lo, asr #31` + `mvnne`/`eorne` | 64 -> 32-bit saturation | the value fits iff the high word equals the sign of the low word; otherwise `0x7fffffff ^ (hi >> 31)` |

All of them set the sticky Q flag in APSR when they clip. The kernels do
not read it; the outputs (`saturated` in the PI state, rails in the test
statistics) report clipping explicitly instead.

## Register allocation

**`mcf_clarke_q15`** (7 instructions, no stack)

| Reg | Contents |
|---|---|
| r0 | ia -> result `beta:alpha` |
| r1 | ib -> `ia + 2 ib` -> `* K + 2^14` -> beta |
| r2 | `K = 18919` (1/sqrt3, Q15) |
| r3 | `2^14` |

**`mcf_park_q15` / `mcf_inv_park_q15`** (14 instructions each, no stack)

| Reg | Contents |
|---|---|
| r0 | `beta:alpha` (inverse: `q:d`) -> result |
| r1 | `sin:cos` |
| r3:r2 | 64-bit accumulator for d (inverse: alpha), then d |
| r12:r3 | 64-bit accumulator for q (inverse: beta), then q |

**`mcf_pi_step_q15`** (38 instructions, push r4-r10, lr)

| Reg | Contents |
|---|---|
| r0 | `struct mcf_pi_q *` |
| r1 | ref -> `pe*kp` low word -> P -> v |
| r2 | meas -> pe -> u -> u >> 16 (result) |
| r3 | ff -> ff << 16 -> `u - v` -> `(u - v) >> 16` |
| r4 | kp -> `pe*kp` high word -> saturated flag |
| r5, r6 | `ki*ts`, `k_aw*ts` |
| r7 | b -> `b * ref` |
| r8, r9 | out_min, out_max |
| r10 | I (low word of the 64-bit integrator accumulator) |
| r1 (late) | high word of the integrator accumulator |
| r12 | e = ref - meas |

**`mcf_svpwm_q15`** (47 instructions, push r4-r7)

| Reg | Contents |
|---|---|
| r0 | `q:d` -> vb -> duty b |
| r1 | `sin:cos` -> vc -> duty c |
| r2 | output pointer |
| r4 | alpha accumulator -> va -> duty a |
| r5, r6 | beta accumulator; then t = `sqrt3/2 beta`, vmax, `0.5 + v0` |
| r7 | `2^14 - alpha/2`, then vmin |

## Branch-free control flow

The PI and SVPWM contain no branches: clamps, min/max, the saturated flag
and the 64-bit saturation are `IT` blocks (`ite gt` / `itete gt` / `itt
ne`). On the Cortex-M4 a skipped conditional instruction still takes one
cycle, so every call executes the same instruction sequence. That makes
the cycle count data-independent (useful in a fixed-rate current loop) and
lets a single static count describe every call.

## Start-up code

1. The core loads MSP from word 0 and the PC from word 1 of the vector
   table (bit 0 of the handler addresses is set by `.thumb_func`/`%function`
   so the core stays in Thumb state).
2. `Reset_Handler` copies `.data` from its load address (`_sidata`, in the
   code region) to RAM, word by word with post-indexed `ldr`/`str`, and
   zeroes `.bss`.
3. It sets CPACR bits 20-23 (CP10 and CP11 full access) with a
   read-modify-write, then `DSB` and `ISB`, so the first floating-point
   instruction after it (the float PI comparison in the test) does not
   take a UsageFault.
4. It calls `main` and turns the returned failure count into the
   semihosting exit status.
5. All other exceptions are weak aliases of `Default_Handler`, which prints
   a message and exits with a failure, so a fault cannot hang CI.

## Relation to the C code in this repo

- The PI is a fixed-point port of `mc_pi_step()` (`lib/motorctl/src/pi.c`)
  in its back-calculation mode, which the `foc` branch uses for its d/q
  current loops: setpoint weighting `kp (b ref - meas)`, feed-forward
  before the clamp, output clamp, `I += ki ts e + k_aw ts (u - v)`, same
  default `k_aw = ki / kp`. Difference: the fixed version saturates at
  +-1.0 in Q31 (the float version is unbounded). The test drives the two
  side by side with identical gains (40,000 steps, gains kept where the
  Q31 rails never engage) and finds at most 1 LSB difference; the 2 LSB
  tolerance covers the truncations listed under Rounding plus the float
  rounding of 24-bit mantissas.
- The SVPWM uses the same min-max injection as `foc_svpwm()` on the `foc`
  branch. Outside the hexagon it clips each leg with `USAT` instead of
  scaling the vector back onto the hexagon edge.
- The `foc` branch runs FOC in single-precision float (the M4F FPU makes
  that the simpler choice for that code); these kernels show the
  fixed-point form used on cores without an FPU, or where a fixed,
  data-independent cycle count is wanted.

## Static cycle estimate and code size

From [`results/asm/size_and_cycles.md`](../results/asm/size_and_cycles.md):

| Routine | asm instr | asm bytes | asm static cycles | C -O2 instr | C -O2 bytes | C -Os bytes |
|---|---|---|---|---|---|---|
| Clarke | 7 | 26 | 9-11 | 23 | 68 | 68 |
| Park | 14 | 48 | 15-17 | 46 | 136 | 132 |
| inverse Park | 14 | 48 | 15-17 | 46 | 136 | 132 |
| PI step | 38 | 116 | 60-67 | 138 | 444 | 266 |
| inverse Park + SVPWM | 47 | 128 | 54-61 | 59 | 294 | 298 |

How the cycle column is made: each instruction is costed from the
Cortex-M4 instruction timing table (single-cycle data processing,
saturation, `MUL` and the long and dual multiplies `SMULL`/`SMLAL`/`SMLALD`;
2 for `MLA`/`MLS`; 2
for a single load/store, 1 when pipelined behind another; `1 + N` for
`LDM`/`PUSH`; `1 + N + P` for `POP {..., pc}`; `1 + P` for `BX LR`, P = 1
to 3 cycles of pipeline refill; `IT` 0 or 1 depending on folding). The
range is best to worst over P, IT folding and load/store pipelining.
Assumptions: zero wait states for code and data (on an STM32G4 at
170 MHz, flash needs wait states and the ART accelerator hides most of
them, so a real figure would differ), no interrupts, caller's `BL` not
counted. **These are static estimates, not measurements.** QEMU is not
cycle-accurate (its DWT cycle counter does not model the pipeline), so no
cycle figure here comes from the emulator.

Source of the per-instruction costs: Arm Cortex-M4 Processor Technical
Reference Manual (Arm DDI 0439B for r0p0, reissued as document 100166 for
r0p1), section 3.3.1 "Cortex-M4 instructions", Table 3-1 "Cortex-M4
instruction set summary". `MLA`/`MLS` are costed at 2 cycles, the
conservative value; only Clarke uses `MLA`, so it is the only routine
whose estimate depends on that choice (9-11 cycles; 8-10 if `MLA` were
single-cycle).

The C instruction counts are static counts of the function body; the C
code has branches, so its executed count depends on the data and is not
directly comparable with the branch-free assembly.

## Limitations

- Run on an emulated Cortex-M4 (QEMU) only; the routines have not been
  run on an STM32 part.
- sin/cos come from the caller; no table or CORDIC is included.
- The PI state update is not atomic: callers that share it with an ISR
  must serialise access, as with the C version.
- The CI builds with the Ubuntu 24.04 `gcc-arm-none-eabi` package; the
  committed size table was produced with Arm GNU Toolchain 14.2.Rel1, so
  the C columns can differ slightly between the two compilers (the
  assembly bytes cannot).
