# Twister run

Firmware: merge commit `2bd7dc6` (branch `uds-can-nvs`); re-run on the
committed tree with the same counts and footprint.

Zephyr v4.5.0-7787-g1b0463223f6d, toolchain zephyr/gnu, run 2026-12-14T08:01:08+00:00 on Linux.

| Test suite | Platform | Status | Test cases passed | Footprint |
|---|---|---|---|---|
| `motorctl.app.native_sim` | native_sim/native | passed | 1 / 1 |  |
| `motorctl.sil` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.storage` | native_sim/native | passed | 30 / 30 |  |
| `motorctl.uds.isotp` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.uds.server` | native_sim/native | passed | 49 / 49 |  |
| `motorctl.unit` | native_sim/native | passed | 56 / 56 |  |
| `motorctl.app.nucleo_g474re` | nucleo_g474re/stm32g474xx | not run | 0 / 1 | 135,380 B flash, 46,096 B RAM |

Test cases by status: 1 not run, 160 passed ("not run" = built only, no hardware attached).
