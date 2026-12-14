# Persistent parameters and flash event log: test and footprint results

Firmware commit: `5aef9b7` (branch `nvs-evlog`); twister counts and
`ztest_output.txt` re-run at `bd0f837`, which adds one storage test case and
no firmware change. Run 2026-12-14 on Ubuntu 24.04 in WSL2, Zephyr v4.5.0-7787-g1b0463223f6d, Zephyr SDK 1.0.1.

Everything on this page comes from `native_sim` (the Zephyr flash simulator
standing in for the STM32G474 flash) or from the NUCLEO-G474RE build. Nothing
here was run on a board, and no power was cut on real flash.

## Twister

`west twister -T app -T tests -p native_sim -p nucleo_g474re`

| Test suite | Platform | Result |
|---|---|---|
| `motorctl.unit` | native_sim | 56 / 56 passed |
| `motorctl.sil` | native_sim | 12 / 12 passed |
| `motorctl.app.native_sim` | native_sim | 1 / 1 passed (console check includes the `storage:` boot line) |
| `motorctl.storage` | native_sim | 31 / 31 passed |
| `motorctl.app.nucleo_g474re` | nucleo_g474re | built, not run (no board attached) |

100 of 100 executed test cases passed; main has 69 (56 + 12 + 1), the
storage suite adds 31.

`motorctl.storage` (raw output: [`ztest_output.txt`](ztest_output.txt)):

| Ztest suite | Cases | What it covers |
|---|---|---|
| `evlog` | 17 | CRC-32 check value, geometry from devicetree, format of a blank partition, variable-length round trip, bad arguments, remount, wrap-around retention, bit flips in payload / CRC / record header / sector header, dirty free space (blank check), format, failed format, random and all-zero partition content, round-robin wear |
| `power_loss` | 4 | power cut at every byte of a record program (33 cut points, with and without a half-programmed last byte), at every byte of a sector-header program (25 cut points), during a sector erase (5 partial-erase patterns), and 400 random iterations (378 cuts, 43 of them armed during an erase); after each cut the log is remounted and every acknowledged record must still be readable |
| `params` | 9 | settings partition full of random bytes (recovered), save + reload, range checks, CRC on the stored blob (one bit flipped in flash), out-of-range stored values, unknown version, truncated blob, fault-edge monitor, flash cost of 200 saves, a second NVS instance mounted after the saves (as after a reset) finds the last blob and writes nothing |
| `metrics` | 1 | flash cost of the event log (below) |

The power cuts are injected through the flash simulator's write/erase
callbacks (`tests/storage/src/flash_fault.c`): a model of a cut, not a cut
on real NOR flash.

## Flash cost (native_sim flash simulator, STM32G4 geometry)

The simulated flash uses the STM32G474 page size (2 KiB erase blocks) and
program unit (8 bytes). Counts are taken at the flash driver.

| Quantity | Value |
|---|---|
| Event log partition | 16 sectors x 2048 B (native_sim; 32 sectors on the NUCLEO) |
| On-flash size of one event (16 B payload + 8 B header + 4 B CRC, 8 B aligned) | 32 B |
| Events per sector | 63 |
| Ring capacity | 1008 events |
| Bytes programmed for 10,080 events (10 ring passes) | 326,376 B (32 B per event + 24 B header per opened sector) |
| Sector erases for 10,080 events | 159 (one per 63 events) |
| Events still readable after the 10 passes | 1008 |
| Erase count per sector after 10 passes (min / max) | 10 / 10 |
| Bytes read by mount on a full log | 2,156 B |
| Bytes read by a full walk | 28,728 B |
| Settings partition | 3 pages x 2048 B |
| Bytes programmed in the settings partition by 200 parameter saves | 6,480 B (32.4 B per save: 24 B blob + NVS entry header) |
| Settings page erases for 200 saves (NVS garbage collection) | 3 |

No timings are reported: the flash simulator has no program or erase
latency and simulated time does not advance while code runs on native_sim,
so a save or an append takes 0 ms there. Erase and program times on the
STM32G474 were not measured.

## Footprint, NUCLEO-G474RE build (linker memory report)

| Build | Flash | RAM |
|---|---|---|
| main `2da67fc` (rebuilt in this run) | 102,944 B | 25,088 B |
| nvs-evlog `5aef9b7` | 119,696 B | 28,928 B |
| Difference (settings, NVS, flash map, STM32 flash driver, evlog, shell commands) | +16,752 B | +3,840 B |

(main's README quotes 102,932 B flash from an earlier build of main; the
row above is main rebuilt the same way as nvs-evlog in this run.)
