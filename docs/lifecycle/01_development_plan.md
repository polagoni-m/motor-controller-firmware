# 1. Software development plan

> **Disclaimer.** Documentation exercise on a hobby/portfolio firmware:
> lifecycle documentation structured after IEC 62304 / ISO 14971. The
> firmware is not a medical device and has only run in simulation (Zephyr
> native_sim). The surgical-robot joint actuator is an imagined context. No
> text of either standard is reproduced; clause numbers are for orientation.
> See [README.md](README.md).

Rough clause map: IEC 62304 5.1 (planning), 8 (configuration management),
9 (problem resolution).

## 1.1 Scope

| | |
|---|---|
| Software system | motor-controller-firmware (SS-MCF): Zephyr application for cascaded current/speed control of a 12 V brushed DC gearmotor through a DRV8871 H-bridge, with CAN command/telemetry, fault manager, UDS diagnostics and download, parameter store, event log and a J1939 node |
| Baseline | branch `j1939` at `ec2f302`; this package lives on branch `lifecycle-docs` and changes no firmware source |
| Imagined use | one joint actuator of an imagined surgical-robot arm, see [02_safety_classification.md](02_safety_classification.md) |
| Safety class used for planning | C (rationale in [02_safety_classification.md](02_safety_classification.md)) |
| Team | one developer (author, reviewer and tester are the same person, see 1.8) |

## 1.2 Lifecycle model

An incremental model: each feature (control loops, fault manager, CAN, UDS,
storage, J1939) was added as a branch that went through the same steps, and
the branch history shows the increments (`main`, then `uds-can` and
`nvs-evlog` merged into `uds-can-nvs`, then `j1939`). For each increment:

| Step | Activity in this repository | Output |
|---|---|---|
| Requirements | Behaviour written down in the README, `docs/design.md`, `docs/j1939.md`; in this package as SRS IDs | [03_requirements.md](03_requirements.md), `trace/requirements.yaml` |
| Architecture | Portable libraries without RTOS calls (`lib/*`), a thin Zephyr layer (`app/`), a board backend selected at build time | [04_architecture.md](04_architecture.md) |
| Detailed design | Header comments of each unit, design notes with the derivations | `lib/*/include/**`, `docs/design.md` |
| Unit implementation and verification | C11 units with a Ztest suite each; review of the diff before merge | `tests/unit`, `tests/uds`, `tests/j1939`, `tests/storage` |
| Integration and integration testing | The real threads on `native_sim` against a plant model (SIL), ISO-TP through the loopback CAN controller, storage on the flash simulator | `tests/sil`, `tests/uds_isotp`, `tests/storage` |
| System testing | Console test of the start-up sequence; the companion station repository runs the firmware on a virtual CAN bus and judges UDS and J1939 behaviour | `app/sample.yaml`, `results/uds/` |
| Release | Tagged commit, twister record, generated trace, checklist | [09_release_checklist.md](09_release_checklist.md) |

Risk management (chapter 5) runs alongside every step: a change that touches
a unit named by a risk control has to keep that control's tests passing, and
`tools/lifecycle/trace.py` refuses a risk reduction that credits an untested
control.

## 1.3 Deliverables

| Deliverable | Where | Produced by |
|---|---|---|
| Source code | `lib/`, `app/`, `sim/` (test support) | developer |
| Firmware images | `build/nucleo_g474re/zephyr/zephyr.{elf,bin}` (CI artifact) | `west build` |
| Unit, integration and SIL tests | `tests/` | developer |
| Test record | `results/lifecycle/twister_cases.json`, `results/lifecycle/twister_summary.md`, `results/lifecycle/dbc_pytest_output.txt` | twister, pytest |
| Coverage | `results/coverage/summary.md` (line and branch; MC/DC is not measured) | `tools/coverage.sh` |
| Lifecycle documents 1 to 9 | `docs/lifecycle/` | developer; tables and trace generated |
| Trace data | `docs/lifecycle/trace/*.yaml` | developer |
| Trace report and summary numbers | `docs/lifecycle/07_traceability.md`, `results/lifecycle/trace_summary.json` | `tools/lifecycle/trace.py --write` |

## 1.4 Standards, methods and conventions

- C11 for the portable libraries, no RTOS calls in `lib/`; Zephyr coding
  style (tabs) for C.
- Every library unit is built and tested on the host (`native_sim`) by
  Ztest, so the same object code paths run in SIL and on the MCU.
- Numbers in documents come from generated files under `results/` (the
  README and `docs/design.md` follow the same rule).
- Test identifiers are the ones twister reports (`scenario.suite.case`),
  so the trace can be checked mechanically.
- Common defect classes the code guards against (rough map: IEC 62304
  5.1.12): integer wrap of time stamps (wrap-safe subtraction, tested by
  `motorctl.unit.fault.timer_wraparound`), NaN set-points
  (`motorctl.unit.ctrl.command_validation`, `drv8871.clamp_and_nan`),
  buffer bounds on every received frame and UDS request (format-error
  tests), torn flash writes (power-cut injection).

## 1.5 Configuration management

| Item | How it is identified and controlled |
|---|---|
| Source, tests, documents, trace data | git; one repository, every change is a commit with author and committer `polagoni-m` |
| Branches | one branch per increment; `lifecycle-docs` for this package |
| Releases | an annotated tag on a commit whose twister record and trace are committed (see the checklist) |
| Zephyr and its modules (SOUP) | pinned by commit in `west.yml` (Zephyr `1b0463223f6d`, modules from that revision's manifest, allow-listed) |
| Toolchain (SOUP) | Zephyr SDK 1.0.1 (arm-zephyr-eabi GCC 14.3.0) for the MCU, host GCC 13.3.0 for native_sim; recorded in [06_soup.md](06_soup.md) |
| Python tools | `tests/dbc/requirements.txt` (cantools, pytest); PyYAML for the trace tool; versions of the recorded run in [06_soup.md](06_soup.md) |
| Build configuration | `app/prj.conf`, `app/boards/*.conf` / `*.overlay`, `app/Kconfig.motor`, all in git |
| CI | `.github/workflows/ci.yml`, runner pinned to `ubuntu-24.04`, the Zephyr setup action pinned by commit hash |

Change control: a change is a commit (or a branch of commits) with a message
that says what changed and why. CI runs on every push (build, twister,
DBC check, coverage, SIL metric comparison, trace check); a release is
only cut from a commit whose CI run passed (see the checklist). A change
that touches a unit named in `trace/architecture.yaml` is checked against the
requirements and risk controls that name that unit (the trace report lists
them per requirement).

## 1.6 Problem resolution process

Problems (bugs found by tests, by review, by the station repository, or
limitations found while writing documents) are handled like this:

1. **Record** the problem as a PR-NNN entry in [08_anomalies.md](08_anomalies.md)
   (description, where found, affected items, status).
2. **Investigate**: reproduce it with a test where possible; decide whether
   it affects a risk control (then the hazard in chapter 5 is reviewed).
3. **Classify**: safety-relevant or not; fix now, defer, or accept with a
   rationale.
4. **Fix** through normal change control: the fix comes with a regression
   test, and the test name is linked from the requirement it protects.
5. **Verify**: the regression test passes in the recorded run, and the trace
   check passes.
6. **Close** the PR entry with the commit and the test name; trends (for
   example, several defects in one unit) are noted in the anomaly list.

Examples already in the history: the BAM gap timing (`caa17b1`, then
`258b1a6` / `4586ef0`, with `test_bam_gap_from_end_of_slow_send`,
`test_bam_gap_at_sub_ms_resolution`, `test_t3_at_sub_ms_resolution`), the
settings partition with foreign data, the missing data CRC in the
parameter blob, and the failed event-log format (each with a regression
test, listed in the README). They are recorded as closed problem reports in
[08_anomalies.md](08_anomalies.md).

## 1.7 Tools

| Tool | Version in the recorded run | Use | Effect of a tool fault |
|---|---|---|---|
| Zephyr SDK, arm-zephyr-eabi GCC | SDK 1.0.1, GCC 14.3.0 | MCU build | wrong code on the MCU; mitigated only by tests that run on native_sim with a different compiler (host GCC), never by on-target tests (none exist) |
| Host GCC (`-m32` for native_sim) | 13.3.0 (Ubuntu 24.04) | native_sim build of all tests | a host-compiler defect could hide or create a test result |
| CMake / Ninja / dtc | 3.28.3 / 1.11.1 / 1.7.0 | build system, devicetree | build differences; caught by the build failing or by tests |
| west | 1.5.0 | workspace, build and twister front end | - |
| twister (Zephyr) | from the pinned Zephyr revision | test runner, `twister.json` record | a wrong record would mislead the trace; mitigated by the trace tool cross-checking against the test sources |
| Python | 3.12.3 | twister, tools, pytest | - |
| pytest | 9.2.0 | DBC check, trace-tool tests | - |
| cantools | 45.3.1 | independent decoder for the DBC check | a shared misunderstanding of the DBC would pass both sides |
| PyYAML | 6.0.4 | trace data | - |
| lcov / gcov | 2.0 / GCC 13.3.0 | line and branch coverage | coverage numbers only, no MC/DC |
| tools/lifecycle/trace.py | this repository | checks the trace, generates tables | tested by `tests/lifecycle/test_trace.py` |

None of these tools is qualified; a real project would need a tool
validation argument for at least the compiler, the test runner and the trace
tool.

## 1.8 Known deviations of this exercise

- One person writes, reviews and tests; there is no independent review.
- Requirements were written after the code (derived from existing
  behaviour), not before it.
- No hardware: all verification is on `native_sim`, the flash simulator,
  the loopback CAN controller or a virtual CAN bus.
- No system-level requirements or system risk analysis exist for the
  imagined robot; chapter 2 states the assumptions instead.
- No maintenance plan beyond chapter 1.6 and the SOUP review in chapter 6
  (rough map: IEC 62304 clause 6).
