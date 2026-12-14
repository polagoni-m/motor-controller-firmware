# Twister run

Firmware: branch `uds-can-nvs` at merge `04460c8` (nvs-evlog `4ae9ebc`
merged in), measured on its tree before the commit that records these
results (that commit changes documentation, results and one overlay comment).

Zephyr v4.5.0-7787-g1b0463223f6d, toolchain zephyr/gnu, run 2026-12-14T08:26:30+00:00 on Linux.

| Test suite | Platform | Status | Test cases passed | Footprint |
|---|---|---|---|---|
| `motorctl.app.native_sim` | native_sim/native | passed | 1 / 1 |  |
| `motorctl.sil` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.storage` | native_sim/native | passed | 31 / 31 |  |
| `motorctl.uds.isotp` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.uds.server` | native_sim/native | passed | 49 / 49 |  |
| `motorctl.unit` | native_sim/native | passed | 56 / 56 |  |
| `motorctl.app.nucleo_g474re` | nucleo_g474re/stm32g474xx | not run | 0 / 1 | 135,380 B flash, 46,096 B RAM |

Test cases by status: 1 not run, 161 passed ("not run" = built only, no hardware attached).
