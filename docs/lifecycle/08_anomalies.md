# 8. Problem reports and known anomalies

> **Disclaimer.** Documentation exercise on a hobby/portfolio firmware:
> lifecycle documentation structured after IEC 62304 / ISO 14971. The
> firmware is not a medical device and has only run in simulation (Zephyr
> native_sim). The surgical-robot joint actuator is an imagined context. No
> text of either standard is reproduced; clause numbers are for orientation.
> See [README.md](README.md).

Rough clause map: IEC 62304 5.8.2 / 5.8.3 (known residual anomalies at
release), 9 (problem resolution).

Process: [01_development_plan.md](01_development_plan.md) 1.6. Each entry
says where it was found, which items, requirements or hazards it touches,
whether it is safety-relevant, and its status.

## 8.1 Open

| ID | Problem | Found by | Affects | Safety-relevant | Decision |
|---|---|---|---|---|---|
| PR-001 | The safe state is coast: after any trip the joint has no holding torque, so a loaded joint can back-drive | design review (README "Coast as the safe state") | SU-CTRL, HAZ-05, RC-07 | yes | Open. Coast is right for this hobby bridge (braking at speed exceeds I_TRIP), but a real joint needs a spring-applied brake controlled outside this software |
| PR-002 | No hardware or task watchdog: if the control threads hang, the PWM keeps its last duty and no protection runs | writing this package (no `WATCHDOG` / `TASK_WDT` option in the built `.config`) | SI-APP, SI-HAL, HAZ-11 | yes | Open. Next step: IWDG kicked only from the control thread after a full control period, plus a task watchdog for the other threads |
| PR-003 | The UDS seed/key is a fixed XOR / rotate / add of the seed; anyone with the source can compute the key. The attempt counter is in RAM, so a power cycle on the NUCLEO clears a lockout | design (README "Security access is a demonstration") | SU-UDS-SERVER, RC-10, HAZ-09 | yes | Open. Needs asymmetric challenge-response with keys in protected storage and a persistent attempt counter |
| PR-004 | The programming-session motion inhibit covers only the CAN command path. Shell commands (`motor set ...`) still start the motor during a programming session, and the CAN inhibit itself has no test | writing this package (`uds_app_motion_inhibited()` is called only in `can_if.c`) | SU-APP-SHELL, SU-APP-CANIF, SRS-UDS-014, RC-12, HAZ-10 | yes | Open. Call the inhibit inside `motor_command()` so every source is covered, and add a SIL test |
| PR-005 | The NUCLEO-G474RE backend has never run: PWM, ADC timing, QDEC, TIM6 tick and FDCAN are unverified; hal_stm32 and the STM32 drivers are unassessed | README "Limitations" | SI-HAL, SOUP-03, SRS-SYS-002 | yes | Open. Hardware bring-up plan in the README "Next steps" |
| PR-006 | No independent over-speed monitor: speed is limited only by setpoint validation and the controller | writing this package | SU-FAULT, HAZ-04 | yes | Open. Add an over-speed trip on the encoder estimate, ideally also in an independent monitor |
| PR-007 | The power-cut model is simple (byte-order cuts, contiguous partial erases). A torn 64-bit double-word on the STM32G4 can raise an ECC double-error NMI when read; no handler exists | README "Limitations" | SU-EVLOG, SRS-STO-006 | yes (fault history) | Open. Power-cycle tests on hardware and an NMI handler that marks the record bad |
| PR-008 | Erase/program times on the STM32 and their effect on the control loop were never measured; the rule "no flash work on control threads" is not checked by any test | README "Limitations"; writing this package | SU-APP-MOTOR, SU-APP-STORAGE, SRS-STO-008, RC-16, HAZ-13 | yes | Open. Measure on hardware with `CONFIG_MOTOR_LOOP_STATS`; add a static call-graph check |
| PR-009 | When the stored parameters are rejected the firmware runs on defaults and logs a `params-default` event, but the host is not told over CAN, UDS or J1939 | writing this package (no DID or status bit for it) | SU-APP-STORAGE, RC-09 | minor | Open. Add a DID and a heartbeat flag |
| PR-010 | picolibc is used only in the NUCLEO build; native_sim links the host C library, so no executed test uses the C library that would ship | writing this package (built `.config`) | SOUP-02 | yes | Open. Run the unit suites on an emulated Cortex-M target (e.g. `qemu_cortex_m3`) with picolibc |
| PR-011 | Coverage numbers leave out the application threads, CAN interface, HAL, shell and `uds_app.c`; the SIL suite is not instrumented; MC/DC is not measured | README "Coverage" | SI-APP, SI-HAL | yes | Open. Instrument the SIL build; MC/DC needs a dedicated tool |
| PR-012 | Zephyr is pinned to a `main` commit, not a release, so there is no release-level known-issue list to review | writing this package | SOUP-01 | yes | Open. Move to a tagged release (or an LTS) |
| PR-013 | The current sense is checked only at start-up (offset). A sensor that fails later (stuck, open) is not detected; the observer then follows the model and the over-current trip works on an estimate | design review of `iobserver.c` / `ctrl.c` | SU-IOBSERVER, SU-ISENSE, HAZ-07 | yes | Open. Add a runtime plausibility check (measured vs. model residual) |
| PR-014 | One 256 KiB download with ISO-TP block size 0 lost a frame on vcan (consecutive-frame timeout); not root-caused | station run ([results/uds/throughput.md](../../results/uds/throughput.md)) | SU-APP-UDS, SOUP-01 | no (download rejected, nothing written as valid) | Open. Default BS 8 passed every run |
| PR-015 | Requirements with no test in this repository: SRS-UDS-014, SRS-STO-008, SRS-J19-006; several more only partly covered (list in [07_traceability.md](07_traceability.md)) | trace tool | see the trace report | partly | Open. Each gap names the missing test |
| PR-016 | ECUReset on native_sim resets the application in place and restores compiled defaults, not stored parameters (differs from the NUCLEO, which reboots) | README "UDS and storage" | SU-APP-UDS | no | Accepted for simulation |

## 8.2 Closed (from the project history)

Each was found by a test, by the station repository or by review, fixed
with a regression test, and is kept here as a record.

| ID | Problem | Fixed in | Regression test |
|---|---|---|---|
| PR-101 | A settings partition holding data of another application made every parameter save fail (-EDEADLK) | `523aa28` | `motorctl.storage.params.a_garbage_settings_partition_is_recovered` |
| PR-102 | A single bit error in a stored parameter that stayed within range was loaded as valid (no data CRC) | `63fc1da` | `motorctl.storage.params.d1_stored_bit_error_is_caught_by_crc` |
| PR-103 | An event-log format whose erase failed part-way left the RAM state on an erased sector, so a later append reported success for a record lost at reset | `54bbdb6` | `motorctl.storage.evlog.failed_format_does_not_lose_later_appends` |
| PR-104 | An ECUReset after the third wrong key skipped the security-access delay | `1043a51` | `motorctl.uds.server.uds.security_lockout_survives_reset`, `motorctl.uds.isotp.uds_isotp.ecu_reset_keeps_security_lockout` |
| PR-105 | BAM packets were timed from the poll time, so a packet delayed in the transmit slot left less than 50 ms before the next | `caa17b1` | `motorctl.j1939.j1939_tp.bam_gap_from_end_of_slow_send` |
| PR-106 | BAM gap and T3 counted on the truncated millisecond uptime: 15 of 150 gaps between 49.49 and 50 ms in an instrumented build | `258b1a6`, `4586ef0` | `motorctl.j1939.j1939_tp.bam_gap_at_sub_ms_resolution`, `motorctl.j1939.j1939_tp.t3_at_sub_ms_resolution` |
| PR-107 | On a QDEC read error the STM32 backend did not hold the last encoder count | `414e31b` | none (backend not executable in tests; see PR-005) |

## 8.3 Trends

- Four of the seven closed problems are in storage and timing code that
  depends on how flash or time behaves at the edges, and all four were
  found by tests that inject faults (power cuts, partial erases, slow
  sends). Fault injection pays off where the hardware cannot be observed.
- Most open safety-relevant problems (PR-001, PR-002, PR-005, PR-006,
  PR-010, PR-013) need hardware or an independent channel; they cannot be
  closed in simulation.
