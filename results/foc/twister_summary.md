# Twister run (foc branch)

Firmware: branch `foc` at `3904271` (FOC library, PMSM plant, FOC app build,
FOC unit and SIL suites on top of `j1939` `ec2f302`), measured on that tree
before the commit that records these results. The NUCLEO-G474RE rows are
build only (no board attached). The FOC NUCLEO build is
`west build -b nucleo_g474re app -- -DFILE_SUFFIX=foc`: 101,172 B flash and
19,405 B RAM (data 732 B + bss 18,673 B from `arm-zephyr-eabi-size`; the
linker summary prints "19 KB", which the table script does not parse).
The brushed-DC NUCLEO build is unchanged from `j1939` (141,384 B flash,
49,936 B RAM).

Command: `west twister -T app -T tests -p native_sim -p nucleo_g474re -O build/twister-out`.

Zephyr v4.5.0-7787-g1b0463223f6d, toolchain zephyr/gnu, run 2026-12-15T19:10:58+00:00 on Linux.

| Test suite | Platform | Status | Test cases passed | Footprint |
|---|---|---|---|---|
| `motorctl.app.foc.native_sim` | native_sim/native | passed | 1 / 1 |  |
| `motorctl.app.native_sim` | native_sim/native | passed | 1 / 1 |  |
| `motorctl.foc.sil` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.foc.unit` | native_sim/native | passed | 29 / 29 |  |
| `motorctl.j1939` | native_sim/native | passed | 25 / 25 |  |
| `motorctl.sil` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.storage` | native_sim/native | passed | 31 / 31 |  |
| `motorctl.uds.isotp` | native_sim/native | passed | 12 / 12 |  |
| `motorctl.uds.server` | native_sim/native | passed | 49 / 49 |  |
| `motorctl.unit` | native_sim/native | passed | 56 / 56 |  |
| `motorctl.app.foc.nucleo_g474re` | nucleo_g474re/stm32g474xx | not run | 0 / 1 |  |
| `motorctl.app.nucleo_g474re` | nucleo_g474re/stm32g474xx | not run | 0 / 1 | 141,384 B flash, 49,936 B RAM |

Test cases by status: 2 not run, 228 passed ("not run" = built only, no hardware attached).
