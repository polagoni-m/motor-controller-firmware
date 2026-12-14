# UDS after the storage merge: spot check (native_sim, vcan)

Run 2026-12-14 on Ubuntu 24.04 in WSL2, with a local copy of
hil-test-framework (`firmware/build_dut.sh`, `uds_tests/`,
`tools/run_uds_bench.py`) on a separate vcan interface. Firmware built
from branch `uds-can-nvs` at `c21eaf4` (the firmware sources are the same
in the later commits of this branch). For comparison, the UDS-only
firmware (`uds-can`, `c4e54a3`) was built and timed in the same session.
Everything here is Zephyr `native_sim` on a virtual CAN interface; vcan has
no bit timing.

## UDS sequence

`python -m pytest uds_tests --serial MC-UDS-0001 --noise-seed 1`

| | Before the merge ([sequence_summary.json](sequence_summary.json)) | After the merge |
|---|---|---|
| Steps | 14 of 14 passed | 14 of 14 passed |
| Judged values | 108 of 108 passed | 108 of 108 passed |
| Run time | 45.3 s | 52.6 s |
| S3 session timeout (firmware clock) | 5.02 s | 5.03 s |
| Security-access lockout (firmware clock) | 10.01 s | 10.01 s |

## Download timing

`tools/run_uds_bench.py --reps 3` with `--quick` (64 KiB, BS 8) and
`--only-bs 32`. Median of 3 downloads, RequestDownload to the
RequestTransferExit response, host wall clock; "DUT" is the same span on
the firmware's simulated clock. CRC check passed in every download.

| Image | BS / STmin | Committed pre-merge run ([throughput.md](throughput.md)) | Pre-merge firmware, this session | Merged firmware, run 1 | Merged firmware, run 2 |
|---|---|---|---|---|---|
| 64 KiB | 8 / 0 ms | 1.777 s (DUT 1.220 s) | 2.071 s (DUT 1.240 s) | 2.012 s (DUT 1.220 s) | 2.165 s (DUT 1.290 s) |
| 64 KiB | 32 / 0 ms | 0.497 s (DUT 0.330 s) | 0.899 s (DUT 0.520 s) | 0.592 s (DUT 0.340 s) | 0.740 s (DUT 0.520 s) |
| 256 KiB | 32 / 0 ms | 1.898 s (DUT 1.310 s) | 3.190 s (DUT 3.090 s) | 2.211 s (DUT 1.310 s) | 3.075 s (DUT 1.930 s) |

The host was running other jobs during this session, and the pre-merge
firmware timed in the same session was as slow as or slower than the
merged firmware. Read this as: no slowdown that can be attributed to the
merge, at this resolution. The absolute figures in `throughput.md` were not
reproduced here and depend on host load. The STmin 1 ms / 5 ms rows and
BS 0 were not re-run.
