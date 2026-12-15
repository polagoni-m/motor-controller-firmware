# 6. SOUP list

> **Disclaimer.** Documentation exercise on a hobby/portfolio firmware:
> lifecycle documentation structured after IEC 62304 / ISO 14971. The
> firmware is not a medical device and has only run in simulation (Zephyr
> native_sim). The surgical-robot joint actuator is an imagined context. No
> text of either standard is reproduced; clause numbers are for orientation.
> See [README.md](README.md).

Rough clause map: IEC 62304 5.3.3 (functional and performance requirements
of SOUP), 5.3.4 (hardware and software SOUP needs), 7.1.2 / 7.1.3 (SOUP as a
cause of hazardous situations, review of published anomaly lists), 8.1.2
(SOUP identification).

SOUP here means software in the firmware image (or used to build and test
it) that this project did not write and has no lifecycle record for. Each
entry gives a unique version, what it is used for, where its anomaly list
is published, what was checked, and the risk it carries. Versions are the
ones of the recorded run ([results/lifecycle/twister_summary.md](../../results/lifecycle/twister_summary.md)),
read from the workspace on 2026-12-15.

## 6.1 SOUP in the firmware image

### SOUP-01 Zephyr RTOS

| Field | Value |
|---|---|
| Maintainer | Zephyr Project |
| Version | commit `1b0463223f6dba7e7ad7ceffb3bc8070219b794e` (`v4.5.0-7787-g1b0463223f6`, a commit on `main`, **not a release**), pinned in `west.yml` |
| Parts used | kernel (threads, k_timer, spinlocks, semaphores, message queues), CAN API and drivers (loopback, native Linux SocketCAN on native_sim, STM32 FDCAN), ISO-TP, flash API, flash map, flash simulator (tests), NVS, settings, shell, logging, ADC / PWM / counter / QDEC drivers (NUCLEO), Arm MPU and hardware stack protection (NUCLEO), twister (test runner) |
| Parts not used | networking, Bluetooth, USB, user mode (`CONFIG_USERSPACE` off), file systems, crypto |
| Requirements on it | [04_architecture.md](04_architecture.md) 4.6 |
| How it is verified here | every native_sim test runs on top of it; the STM32 drivers are only compiled |

Anomaly sources (read 2026-12-15):

- Zephyr vulnerability list: <https://docs.zephyrproject.org/latest/security/vulnerabilities.html>
- Zephyr security advisories on GitHub: <https://github.com/zephyrproject-rtos/zephyr/security/advisories>
- Zephyr issue tracker, bugs: <https://github.com/zephyrproject-rtos/zephyr/issues?q=label%3Abug>
- Release notes "known issues": **not available** for this pin, because it
  is a `main` commit between releases. That is itself a reason to move to a
  tagged release (PR-012).

Evaluation of published anomalies:

| Anomaly | Subsystem | Applies? | How checked |
|---|---|---|---|
| CVE-2026-12634: settings NVS backend writes a terminating zero at an index taken from the stored entry length, which can exceed the stack buffer (from the vulnerability list) | settings, NVS backend: **used** | Not in the pinned revision | Advisory GHSA-q7c8-m2qg-385c (affected >= 2.0.0 < 4.3.2 and >= 4.4.0 < 4.5.0) names fix commit `e79a0db70fc9` on `main`; `git merge-base --is-ancestor` confirms it is an ancestor of the pin, and `subsys/settings/src/settings_nvs.c` at the pin checks the returned length against the buffer size before terminating, at all three places the advisory names |
| CVE-2026-5071: SocketCAN send path checks the caller's buffer length with an assertion only | networking SocketCAN (`zcan_sendto_ctx`) | No | Networking is not enabled; the firmware uses the Zephyr CAN API directly. (The native_sim CAN driver talks to a *host* SocketCAN interface; that is a different code path.) |
| Other entries of the list (networking, TLS, DNS, Bluetooth, USB, user mode, ...) | not enabled | No | Filtered by subsystem against the built `.config`, **not** read one by one. A real project would record a decision per entry. |
| NVS checks its entry headers but not the data unless `CONFIG_NVS_DATA_CRC` is set (documented behaviour, noted in `app/src/storage.c`) | NVS: used | Yes, by design of NVS | Mitigated by the CRC-32 inside the parameter blob (RC-09, SRS-STO-001) |
| `settings_subsys_init()` mounts once per process (observed while writing the storage tests) | settings: used | Yes, test-only effect | The parameter tests mount a second NVS instance to check what a reset would find (README) |
| One 256 KiB download with ISO-TP block size 0 lost a frame on vcan (observed, [results/uds/throughput.md](../../results/uds/throughput.md)) | ISO-TP receive with BS 0 | Not root-caused | The default BS is 8, with which every download passed; recorded as PR-014 |

Risk: **high**. Every risk control runs on Zephyr's scheduler, timers and
drivers, and the STM32 drivers have never run. Mitigations: the pin, the
native_sim test suite against the same kernel, and the plan to move to a
tagged release with its known-issue list.

### SOUP-02 picolibc

| Field | Value |
|---|---|
| Maintainer | picolibc project |
| Version | Zephyr module commit `01254932e` (`git describe`: `1.8.9-492-g01254932e`) |
| Used for | C library of the **NUCLEO build only** (`CONFIG_PICOLIBC=y`): string and math functions |
| Anomaly sources | <https://github.com/picolibc/picolibc/issues>, release notes in the picolibc repository |
| Evaluation | No entry was reviewed one by one. Key finding: native_sim links the **host** C library (`CONFIG_NATIVE_LIBC=y` in the built `.config`), so **no executed test uses picolibc** (PR-010). |
| Risk | medium: few functions are used, but none is tested in the configuration that would ship |

### SOUP-03 hal_stm32

| Field | Value |
|---|---|
| Maintainer | STMicroelectronics (STM32Cube HAL / LL), packaged by the Zephyr Project |
| Version | Zephyr module commit `3b74963c` |
| Used for | low-level register access under the Zephyr STM32 drivers (TIM1 PWM, ADC1, TIM3 QDEC, TIM6, FDCAN1, LPUART1) |
| Anomaly sources | <https://github.com/zephyrproject-rtos/hal_stm32/issues>; ST's device errata sheet for the STM32G474 (silicon errata, which the HAL works around in places) |
| Evaluation | Not reviewed; the backend has never run on the board |
| Risk | high in a real product (drives the PWM directly), **unassessed** here (PR-005) |

### SOUP-04 CMSIS / CMSIS 6

| Field | Value |
|---|---|
| Maintainer | Arm |
| Version | `cmsis` module commit `512cc7e`, `cmsis_6` module commit `1c1840af` |
| Used for | Cortex-M core register definitions and intrinsics (NUCLEO build) |
| Anomaly sources | <https://github.com/ARM-software/CMSIS_6/issues> |
| Evaluation | Not reviewed |
| Risk | low: header-only definitions; any error would show as a build or start-up failure |

Note on the workspace: the local Zephyr workspace also has `mbedtls` and
`segger` checked out. They are not in this repository's `west.yml`
allow-list and no enabled Kconfig option builds them into the image.

## 6.2 Build and test tools treated like SOUP

They are not in the image, but a fault in them can hide a defect, so they
are listed with versions.

| Tool | Version (recorded run) | Purpose | Anomaly source | Risk / note |
|---|---|---|---|---|
| Zephyr SDK, `arm-zephyr-eabi-gcc` | SDK 1.0.1, GCC 14.3.0 | MCU build | <https://github.com/zephyrproject-rtos/sdk-ng/issues>, GCC Bugzilla <https://gcc.gnu.org/bugzilla/> | high: the MCU code is never executed by a test, so a miscompilation would go unnoticed |
| Host GCC (`-m32`) | 13.3.0 (Ubuntu 13.3.0-6ubuntu2~24.04.2) | native_sim build of every test | Ubuntu Launchpad, GCC Bugzilla | medium: tests run code compiled by a different compiler than the MCU image |
| gcc-multilib headers | Ubuntu 24.04 package | 32-bit native_sim | - | On the recording host the `/usr/include/asm` link that gcc-multilib normally provides was missing; the run used a `C_INCLUDE_PATH` shim in a scratch directory instead of changing the system (noted in the run record) |
| CMake | 3.28.3 | build system | <https://gitlab.kitware.com/cmake/cmake/-/issues> | low |
| Ninja | 1.11.1 | build | <https://github.com/ninja-build/ninja/issues> | low |
| dtc | 1.7.0 | devicetree compiler | - | low; partition addresses come from it |
| west | 1.5.0 | workspace and build front end | <https://github.com/zephyrproject-rtos/west/issues> | low |
| twister | part of SOUP-01 | test runner and record (`twister.json`) | Zephyr issue tracker | medium: the trace relies on its record; the trace tool cross-checks the record against the test sources |
| Python | 3.12.3 | twister, tools | <https://github.com/python/cpython/issues> | low |
| pytest | 9.2.0 | DBC check, trace-tool tests | <https://github.com/pytest-dev/pytest/issues> | low |
| cantools | 45.3.1 | independent DBC encoder/decoder for the DBC check | <https://github.com/cantools/cantools/issues> | low |
| PyYAML | 6.0.4 | trace data | <https://github.com/yaml/pyyaml/issues> | low |
| junitparser | 5.0.3 | used by twister | - | low |
| lcov / gcov | lcov 2.0-1 / GCC 13.3.0 | line and branch coverage | <https://github.com/linux-test-project/lcov/issues> | low; numbers only, MC/DC not measured |
| matplotlib / numpy | 3.11.2 / 2.5.5 | SIL plots and metrics (`tools/analyze_sil.py`) | project issue trackers | low; CI compares the metrics with the committed ones |

## 6.3 How this list is kept current

- A change of `west.yml`, the SDK or a Python requirement is a change under
  configuration management ([01_development_plan.md](01_development_plan.md) 1.5)
  and updates this file in the same commit.
- Before a release, the anomaly sources above are read again and new
  entries for enabled subsystems are added to the evaluation table
  ([09_release_checklist.md](09_release_checklist.md)).
