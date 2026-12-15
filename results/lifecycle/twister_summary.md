# Twister run (lifecycle-docs branch)

Recorded for the lifecycle documentation package (docs/lifecycle/), which
links its requirements and risk controls to these test cases. Tree: branch
`lifecycle-docs` at `b90297c` (firmware sources identical to `j1939`
`ec2f302`; the branch adds documents, the trace tool and a CI step). Fresh
output directory, `west twister -T app -T tests -p native_sim -p
nucleo_g474re`, Ubuntu 24.04 in WSL2, Zephyr SDK 1.0.1, host GCC 13.3.0.
The NUCLEO row is a build only (no board attached). On this host the
`/usr/include/asm` link normally installed by gcc-multilib was missing; the
32-bit native_sim builds used a `C_INCLUDE_PATH` pointing at a scratch
directory with that one link, instead of a change to the system.

Per-case record: [twister_cases.json](twister_cases.json). DBC check of the
same tree: [dbc_pytest_output.txt](dbc_pytest_output.txt). Trace-tool
tests: [lifecycle_pytest_output.txt](lifecycle_pytest_output.txt).

Zephyr v4.5.0-7787-g1b0463223f6d, toolchain zephyr/gnu, run 2026-12-15T13:33:22+00:00 on Linux.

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
