# Where these files come from

They are copies of the UDS results of
[hil-test-framework](https://github.com/polagoni-m/hil-test-framework)
(`results/uds/`), produced by its `tools/uds_evaluate.sh` on 2026-12-14
(Ubuntu 24.04 in WSL2):

- the station built this firmware with `firmware/build_dut.sh` from its
  submodule at commit `77ae5d5` (UDS server, ISO-TP transport and slot-2
  flash backend as in this repository at that commit; of the later
  commits, `1043a51` changes the server: an ECUReset no longer clears a
  running security-access lockout, a path the sequence does not
  exercise; the others add a SocketCAN overlay (the station uses its own)
  or change tests, tools, documentation and results),
- ran it on Zephyr `native_sim` with the CAN controller on a host virtual
  CAN interface (vcan),
- and drove it with a python-can + can-isotp + udsoncan tester.

| File | Content |
|---|---|
| `sequence_summary.json` | result of the UDS diagnostic sequence: steps, measurements, response codes exercised |
| `sequence_measurements.csv` | every judged value of that run with its limit and verdict |
| `throughput.md` / `.json` / `.csv` / `.png` | download time and throughput into slot 2 for 64 KiB / 256 KiB images and several ISO-TP block size / STmin settings (3 downloads each) |

The HTML report, the UDS request/response trace and the firmware console
of the sequence run are in hil-test-framework `results/uds/sequence/`.
vcan has no bit timing: throughput on vcan is a software-path figure, not a
500 kbit/s bus figure (the tables give the computed bus time alongside).

These files were produced before the persistent-parameter and event-log
code was merged (branch `uds-can-nvs`). That merge gives the native_sim
flash simulator the STM32G4's 2 KiB pages (it had 4 KiB) and scales the
modelled erase delay so that it stays 20 ms per 4 KiB; the files above were
not regenerated after it. A spot check on the merged firmware (UDS sequence,
three download configurations) is in
[post_merge_check.md](post_merge_check.md).
