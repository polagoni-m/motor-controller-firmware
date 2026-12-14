# NUCLEO-G474RE build footprint by branch

`west build -p always -b nucleo_g474re app` (linker memory report), all
four rebuilt on 2026-12-14 on Ubuntu 24.04 in WSL2, Zephyr
v4.5.0-7787-g1b0463223f6d, Zephyr SDK 1.0.1. Build only: nothing was
flashed or run on a board.

| Branch | Commit | Flash | RAM |
|---|---|---|---|
| main | `2da67fc` | 102,944 B | 25,088 B |
| uds-can (UDS only) | `c4e54a3` | 120,996 B | 42,256 B |
| nvs-evlog (storage only) | `4ae9ebc` | 119,696 B | 28,928 B |
| uds-can-nvs (both) | `04460c8` | 135,380 B | 46,096 B |

| Difference | Flash | RAM |
|---|---|---|
| nvs-evlog vs main (storage alone) | +16,752 B | +3,840 B |
| uds-can-nvs vs uds-can (storage on top of UDS) | +14,384 B | +3,840 B |

The uds-can-nvs row is also in [twister_summary.md](twister_summary.md).
