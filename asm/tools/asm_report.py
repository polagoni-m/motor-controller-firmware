#!/usr/bin/env python3
"""Code size, instruction count and static cycle estimate for the Thumb-2
kernels, and code size / instruction count of the C reference at -O2 / -Os.

Everything here is read from the object files with objdump; nothing is
executed or timed.

Static cycle estimate (hand-written routines only, all are branch-free so
one path covers every call). Per-instruction costs follow the Cortex-M4
instruction timing table: Arm Cortex-M4 Processor Technical Reference
Manual (Arm DDI 0439B r0p0, reissued as document 100166 r0p1), section
3.3.1 "Cortex-M4 instructions", Table 3-1 "Cortex-M4 instruction set
summary". MLA and MLS are costed at 2 cycles (the conservative value):

  data processing, shifts, MOV/MOVW, CMP, SSAT/USAT, PKHBT, QADD/QSUB    1
  MUL, SMULL, UMULL, SMLAL, UMLAL, SMLALD(X), SMLSLD(X)                  1
  MLA, MLS                                                               2
  LDR / STR / STRH / STRB                                                2
    (best case: neighbouring loads/stores pipeline, later ones cost 1)
  LDM / PUSH: 1 + N registers; POP: 1 + N (+ P when PC is popped)
  BX LR: 1 + P, where P (pipeline refill) is 1 to 3
  IT: 1 (best case: 0 when folded onto a preceding 16-bit instruction)
  an IT-conditional instruction whose condition fails still costs 1

Assumptions: zero-wait-state memory for code and data, no interrupts,
no bus contention, the caller's BL (1 + P) is not counted.
"""
import argparse
import re
import subprocess
import sys

ASM_FUNCS = ["mcf_clarke_q15", "mcf_park_q15", "mcf_inv_park_q15",
             "mcf_pi_step_q15", "mcf_svpwm_q15"]
ASM_OBJS = ["mcf_transforms.o", "mcf_pi.o", "mcf_svpwm.o"]

ONE_CYCLE = {
    "add", "adds", "sub", "subs", "rsb", "rsbs", "mov", "movs", "movw", "movt",
    "mvn", "mvns", "orr", "orrs", "eor", "eors", "and", "ands", "lsl", "lsls",
    "lsr", "lsrs", "asr", "asrs", "cmp", "cmn", "mul", "muls", "smull",
    "smlal", "smlald", "smlaldx", "smlsld", "smlsldx", "ssat", "usat", "pkhbt",
    "qadd", "qsub", "nop",
}
TWO_CYCLE = {"mla", "mls"}
LOAD_STORE = {"ldr", "str", "strh", "strb", "ldrh", "ldrb", "ldrsh"}
CONDS = ("eq", "ne", "cs", "cc", "hs", "lo", "mi", "pl", "vs", "vc", "hi", "ls",
         "ge", "lt", "gt", "le", "al")

LINE = re.compile(r"^\s*[0-9a-f]+:\s+((?:[0-9a-f]{4,8}\s)+)\s*(\S+)\s*(.*)$")
FUNC = re.compile(r"^[0-9a-f]+ <([^>]+)>:$")


def sym_sizes(objdump, path):
    """{function: size} from the symbol table (excludes alignment padding)."""
    out = subprocess.run([objdump, "-t", path], check=True, capture_output=True,
                         text=True).stdout
    sizes = {}
    for ln in out.splitlines():
        f = ln.split()
        if len(f) >= 6 and "F" in f[2:4]:
            sizes[f[-1]] = int(f[-2], 16)
    return sizes


def disasm(objdump, path):
    """{function: [(n_bytes, mnemonic, operands), ...]} from objdump -d,
    cut at the symbol size so alignment padding is not counted."""
    out = subprocess.run([objdump, "-d", path],
                         check=True, capture_output=True, text=True).stdout
    sizes = sym_sizes(objdump, path)
    funcs, cur, used = {}, None, 0
    for ln in out.splitlines():
        m = FUNC.match(ln.strip())
        if m:
            cur, used = m.group(1), 0
            funcs[cur] = []
            continue
        m = LINE.match(ln)
        if m and cur is not None and used < sizes.get(cur, 1 << 30):
            enc = m.group(1).split()
            nbytes = sum(len(e) // 2 for e in enc)
            funcs[cur].append((nbytes, m.group(2), m.group(3)))
            used += nbytes
    return funcs


def base(mn, ops=""):
    mn = mn.split(".")[0]
    if mn in ("stmdb", "ldmia", "ldm"):  # push.w / pop.w are shown as stmdb / ldmia sp!
        if ops.startswith("sp!"):
            return "push" if mn == "stmdb" else "pop"
        return "ldm"
    if mn in ONE_CYCLE or mn in TWO_CYCLE or mn in LOAD_STORE or mn in ("push", "pop", "ldm", "ldmia", "bx", "bl"):
        return mn
    if mn.startswith("it"):
        return "it"
    for c in CONDS:
        if mn.endswith(c) and mn[:-2] in ONE_CYCLE | LOAD_STORE:
            return mn[:-2]
    return mn


def nregs(ops):
    regs = ops[ops.find("{") + 1:ops.find("}")]
    n = 0
    for part in regs.split(","):
        part = part.strip()
        if "-" in part:
            a, b = (int(x.strip()[1:]) for x in part.split("-"))
            n += b - a + 1
        elif part:
            n += 1
    return n, "pc" in regs


def cycles(insns):
    """(best, worst) static cycle estimate of a straight-line routine."""
    best = worst = 0
    prev_16bit = False
    prev_ls = False
    for nbytes, mn, ops in insns:
        if mn.startswith(".word"):
            continue
        b = base(mn, ops)
        if b == "it":
            best += 0 if prev_16bit else 1
            worst += 1
        elif b in ONE_CYCLE:
            best += 1
            worst += 1
        elif b in TWO_CYCLE:
            best += 2
            worst += 2
        elif b in LOAD_STORE:
            best += 1 if prev_ls else 2
            worst += 2
        elif b in ("push", "ldm"):
            n, _ = nregs(ops)
            best += 1 + n
            worst += 1 + n
        elif b == "pop":
            n, pc = nregs(ops)
            best += 1 + n + (1 if pc else 0)
            worst += 1 + n + (3 if pc else 0)
        elif b == "bx":
            best += 2
            worst += 4
        else:
            raise SystemExit(f"no timing entry for '{mn}'")
        prev_16bit = nbytes == 2
        prev_ls = b in LOAD_STORE
    return best, worst


def stats(funcs, name, include_callees=True):
    """instructions, bytes (code + literal pool), bytes incl. local callees."""
    insns = funcs[name]
    n = sum(1 for _, mn, _ in insns if not mn.startswith(".word"))
    size = sum(nb for nb, _, _ in insns)
    total, seen, todo = size, {name}, [name]
    while include_callees and todo:
        for _, mn, ops in funcs[todo.pop()]:
            if mn.split(".")[0] == "bl":
                m = re.search(r"<([^>+]+)>", ops)
                if m and m.group(1) in funcs and m.group(1) not in seen:
                    seen.add(m.group(1))
                    todo.append(m.group(1))
                    total += sum(nb for nb, _, _ in funcs[m.group(1)])
    return n, size, total


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    ap.add_argument("--build", default="build")
    a = ap.parse_args()

    asm = {}
    for o in ASM_OBJS:
        asm.update(disasm(a.objdump, f"{a.build}/{o}"))
    o2 = disasm(a.objdump, f"{a.build}/ref_O2.o")
    os_ = disasm(a.objdump, f"{a.build}/ref_Os.o")

    print("| Routine | asm instr | asm bytes | asm static cycles (best-worst) "
          "| C -O2 instr | C -O2 bytes | C -Os instr | C -Os bytes |")
    print("|---|---|---|---|---|---|---|---|")
    tot = [0] * 6
    for f in ASM_FUNCS:
        n, size, _ = stats(asm, f, include_callees=False)
        best, worst = cycles(asm[f])
        n2, _, b2 = stats(o2, f + "_ref")
        ns, _, bs = stats(os_, f + "_ref")
        for i, v in enumerate((n, size, n2, b2, ns, bs)):
            tot[i] += v
        print(f"| `{f}` | {n} | {size} | {best}-{worst} | {n2} | {b2} | {ns} | {bs} |")
    print(f"| **total** | **{tot[0]}** | **{tot[1]}** | | **{tot[2]}** | **{tot[3]}** "
          f"| **{tot[4]}** | **{tot[5]}** |")
    print()
    print("C bytes include literal pools and any local helper the function calls "
          "(e.g. an out-of-line saturate at -Os); C instruction counts are static "
          "counts of the function body, not executed counts. Static cycles are "
          "estimates from the Cortex-M4 timing table (zero wait states, caller's "
          "BL not counted, P = 1 for best and 3 for worst), not measurements.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
