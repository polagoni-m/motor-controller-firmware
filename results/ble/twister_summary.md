# Twister runs (ble branch)

Run on the working tree that became commits `7aa32df`..`92f99c5` plus the
BabbleSim tester, before the results commit. native_sim suites are built with
the project's west workspace only (no extra modules); the nrf52_bsim builds
add hal_nordic, nrf_hw_models and tf-psa-crypto (`scripts/ble_deps.sh`).
The nrf52_bsim entries are build-only in twister; they are run by
`tests/bsim/ble/run_all.sh` (see [summary.md](summary.md)).

## native_sim + NUCLEO-G474RE (build only)

Zephyr v4.5.0-7787-g1b0463223f6d, toolchain zephyr/gnu, run 2026-12-15T13:56:20+00:00 on Linux.

| Test suite | Platform | Status | Test cases passed | Footprint |
|---|---|---|---|---|
| `motorctl.app.native_sim` | native_sim/native | passed | 1 / 1 |  |
| `motorctl.ble_codec` | native_sim/native | passed | 7 / 7 |  |
| `motorctl.j1939` | native_sim/native | passed | 25 / 25 |  |
| `motorctl.sil` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.storage` | native_sim/native | passed | 31 / 31 |  |
| `motorctl.uds.isotp` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.uds.server` | native_sim/native | passed | 49 / 49 |  |
| `motorctl.unit` | native_sim/native | passed | 56 / 56 |  |
| `motorctl.app.nucleo_g474re` | nucleo_g474re/stm32g474xx | not run | 0 / 1 | 141,384 B flash, 49,936 B RAM |

Test cases by status: 1 not run, 193 passed ("not run" = built only, no hardware attached).

## nrf52_bsim (build only)

Zephyr v4.5.0-7787-g1b0463223f6d, toolchain zephyr/gnu, run 2026-12-15T14:06:58+00:00 on Linux.

| Test suite | Platform | Status | Test cases passed | Footprint |
|---|---|---|---|---|
| `motorctl.ble.app` | nrf52_bsim/native | not run | 0 / 1 |  |
| `motorctl.ble.tester` | nrf52_bsim/native | not run | 0 / 1 |  |

Test cases by status: 2 not run ("not run" = built only, executed by run_all.sh, not by twister).
