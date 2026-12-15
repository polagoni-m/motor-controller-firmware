# Twister run (j1939 branch)

Firmware: branch `j1939` at `4586ef0` (J1939 library, tests and app node
on top of `uds-can-nvs` `5634a05`, with the rounded-up transport clock, the
Cannot Claim answer and the timing record), measured on that tree before
the commit that records these results. The NUCLEO-G474RE row is a build
only (no board attached); its footprint is from `west build -b
nucleo_g474re app` of the same tree. Compare with 135,380 B flash /
46,096 B RAM for `uds-can-nvs` in [../tests/footprint.md](../tests/footprint.md).

Zephyr v4.5.0-7787-g1b0463223f6d, native_sim built with the host gcc,
run 2026-12-15 on Linux (WSL2).

| Test suite | Platform | Status | Test cases passed | Footprint |
|---|---|---|---|---|
| `motorctl.app.native_sim` | native_sim/native | passed | 1 / 1 |  |
| `motorctl.j1939` | native_sim/native | passed | 25 / 25 |  |
| `motorctl.sil` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.storage` | native_sim/native | passed | 31 / 31 |  |
| `motorctl.uds.isotp` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.uds.server` | native_sim/native | passed | 49 / 49 |  |
| `motorctl.unit` | native_sim/native | passed | 56 / 56 |  |
| `motorctl.app.nucleo_g474re` | nucleo_g474re/stm32g474xx | not run | 0 / 1 | 141,384 B flash, 49,936 B RAM |

Test cases by status: 1 not run, 186 passed ("not run" = built only, no hardware attached).

Earlier record (at `caa17b1`, before the clock fix): 184 passed, 23 / 23
J1939 cases, 140,780 B flash / 49,936 B RAM.
