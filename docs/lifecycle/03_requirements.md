# 3. Software requirements specification

> **Disclaimer.** Documentation exercise on a hobby/portfolio firmware:
> lifecycle documentation structured after IEC 62304 / ISO 14971. The
> firmware is not a medical device and has only run in simulation (Zephyr
> native_sim). The surgical-robot joint actuator is an imagined context. No
> text of either standard is reproduced; clause numbers are for orientation.
> See [README.md](README.md).

Rough clause map: IEC 62304 5.2 (software requirements analysis).

## 3.1 How these requirements were written

The requirements were **derived from the behaviour the firmware already
has** (code, design notes, existing tests), not written before the code. That
is the reverse of the normal order, and it is stated here so that nobody
reads the trace as evidence of a requirements-first process. What the
derivation does give is a check of the other direction: for every behaviour
the firmware relies on for safety, is there a test? Where the answer is no,
the requirement says so (`coverage: none` or `partial`, with a note).

Rules:

- One requirement per behaviour that a test can check, written with "shall".
- IDs are `SRS-<area>-NNN` and are never reused. Areas: SYS system, CTL
  control, PRT protection, CAN CAN protocol, UDS diagnostics and download,
  STO storage, J19 J1939.
- Numbers in a requirement (limits, times) are the values in the code
  (`mc_ctrl_default_cfg()`, `uds_server` defaults, Kconfig defaults).
- "Safety: yes" marks a requirement that implements or supports a risk
  control in [05_risk_management.md](05_risk_management.md).
- Performance figures that come from a test run (rise time, overshoot,
  download time) are not requirements; they are results, in
  `results/metrics.md` and `results/uds/`.

The source of truth is [trace/requirements.yaml](trace/requirements.yaml).
The tables below are generated from it by `tools/lifecycle/trace.py --write`;
the coverage column comes from the recorded test run.

## 3.2 Interfaces (summary)

| Interface | Defined in |
|---|---|
| CAN command, telemetry, heartbeat (11-bit, 500 kbit/s) | README "CAN protocol", `dbc/motor_controller.dbc`, `lib/motorctl/include/motorctl/canproto.h` |
| UDS over ISO-TP (0x7E0 / 0x7E8) | README "UDS diagnostics and firmware download", `lib/uds/include/uds/uds_server.h` |
| J1939 (29-bit, SA 0x80) | `docs/j1939.md` |
| Shell (`motor ...`) on the console UART | README "Build, run, test" |
| Board: PWM, ADC, encoder, tick | `app/src/hal.h`, `app/boards/nucleo_g474re.overlay` |
| Flash partitions: slot 2, settings, event log | `app/boards/*.overlay` |

## 3.3 Requirements

<!-- BEGIN GENERATED: requirements -->
### System (SRS-SYS)

| ID | Title | Requirement | Safety | Items | Coverage |
|---|---|---|---|---|---|
| SRS-SYS-001 | Start-up sequence | At start-up the firmware shall print its version banner, the storage status, the result of the current-sense offset calibration with the measured supply voltage, the CAN identifiers, the UDS identifiers and a ready line, in that order. | no | SU-APP-MAIN, SU-APP-STORAGE, SU-CTRL | full (1/1 passed) |
| SRS-SYS-002 | Target build | The firmware shall build for the NUCLEO-G474RE board from the same sources as the native_sim build, with only the board backend replaced. | no | SU-HAL-STM32 | partial (0/1 passed) |

### Control (SRS-CTL)

| ID | Title | Requirement | Safety | Items | Coverage |
|---|---|---|---|---|---|
| SRS-CTL-001 | Loop rates | The current loop shall run once per 10 kHz control tick and the speed loop once every 10th tick, in cooperative threads that do not preempt each other, and a control period shall not start before the previous one has finished. | yes | SU-APP-MOTOR, SU-CTRL | partial (1/1 passed) |
| SRS-CTL-002 | Current-loop design | The current-loop PI shall place its zero on the R/L pole of the nominal motor model for a 400 Hz bandwidth, with back-EMF feed-forward, and the speed-loop PI shall be designed for a 10 Hz crossover with its zero a factor 4 below it. | no | SU-CTRL, SU-PI | full (3/3 passed) |
| SRS-CTL-003 | Speed loop with setpoint weighting and anti-windup | The speed loop shall use a two-degree-of-freedom PI (setpoint weight b = 0.5 on the proportional path) with back-calculation anti-windup, and shall reach the commanded speed without steady-state error. | no | SU-PI, SU-CTRL | full (11/11 passed) |
| SRS-CTL-004 | Current and voltage limits | The speed loop shall limit the current reference to plus or minus 1.5 A and the current loop shall limit its output voltage to plus or minus 0.95 times the measured supply voltage. | yes | SU-CTRL, SU-PI | full (2/2 passed) |
| SRS-CTL-005 | Bridge mapping | The bridge mapping shall implement the DRV8871 input truth table for drive (slow decay by default), brake and coast, clamp the duty to plus or minus 1, and map a duty that is not a number to coast. | yes | SU-DRV8871 | full (6/6 passed) |
| SRS-CTL-006 | Command validation | A motion command shall be refused if its mode is unknown, its setpoint is not a number or outside the mode's range (200 rpm, 1.5 A, duty 0.95), the controller has not finished its start-up calibration, or a fault is latched. A disable command shall always be accepted. | yes | SU-CTRL | partial (2/2 passed) |
| SRS-CTL-007 | Armature current observer | The firmware shall estimate the armature current from the electrical model, correct the estimate with the bus-current measurement only when the duty magnitude is at least 0.08 and the bus current above 30 mA, run on the model alone during regeneration, and force the estimate to zero in coast. | yes | SU-IOBSERVER | full (5/5 passed) |
| SRS-CTL-008 | Speed estimate | The firmware shall estimate the motor speed from the quadrature counter over a 10-sample window, handle counter wrap-around in both directions, and convert to output-shaft rpm with the gear ratio. | yes | SU-ENCODER | full (5/5 passed) |
| SRS-CTL-009 | Measurement scaling | The firmware shall convert ADC counts to the current-sense voltage with the stored offset removed (1 V/A) and to the supply voltage through the 100k/22k divider. | yes | SU-ISENSE | full (3/3 passed) |

### Protection (SRS-PRT)

| ID | Title | Requirement | Safety | Items | Coverage |
|---|---|---|---|---|---|
| SRS-PRT-001 | Over-current trip | The fault manager shall latch OVERCURRENT when the absolute estimated armature current exceeds 1.8 A for 5 consecutive control samples. | yes | SU-FAULT, SU-CTRL | full (3/3 passed) |
| SRS-PRT-002 | Stall detection | The fault manager shall latch STALL when, while the bridge is driven, the absolute current exceeds 1.0 A and the output speed stays below 3 rpm for 500 ms. | yes | SU-FAULT | full (2/2 passed) |
| SRS-PRT-003 | Under-voltage trip | The fault manager shall latch UNDERVOLTAGE when the filtered supply voltage stays below 9.0 V for 5 ms; shorter dips shall be ignored. | yes | SU-FAULT, SU-ISENSE | full (3/3 passed) |
| SRS-PRT-004 | Over-voltage trip | The fault manager shall latch OVERVOLTAGE when the filtered supply voltage stays above 15.0 V for 5 ms. | yes | SU-FAULT, SU-ISENSE | partial (1/1 passed) |
| SRS-PRT-005 | Remote command watchdog | While a remote (CAN) command source is in control and the mode is not disabled, the fault manager shall latch CMD_TIMEOUT when no new valid command has arrived for 200 ms. Local (shell) commands shall not arm the watchdog. | yes | SU-FAULT, SU-CTRL, SU-APP-CANIF | full (4/4 passed) |
| SRS-PRT-006 | Stale command frames | A CAN command whose rolling counter equals the previous one shall be ignored, counted, and shall not feed the command watchdog. | yes | SU-APP-CANIF | full (1/1 passed) |
| SRS-PRT-007 | Timer wrap-around | All persistence and watchdog timers shall work across a wrap-around of the 32-bit microsecond time base. | yes | SU-FAULT | full (1/1 passed) |
| SRS-PRT-008 | Safe state | When any fault is latched the controller shall disable the mode, reset both loop integrators and the current reference, put the bridge in coast (both inputs low) and report state FAULT. | yes | SU-CTRL, SU-DRV8871 | full (4/4 passed) |
| SRS-PRT-009 | Fault latching and clearing | Faults shall stay latched until an explicit clear request. A clear shall leave a supply fault latched until the voltage is back inside the window by 0.5 V, an over-current fault latched while the current is still above the limit, and a sensor fault latched until a new calibration succeeds. | yes | SU-FAULT, SU-CTRL | partial (4/4 passed) |
| SRS-PRT-010 | Current-sense plausibility at start-up | At start-up, with the bridge in coast, the firmware shall average the current-sense offset and latch SENSOR if it exceeds 100 mV; the controller shall stay out of READY until a calibration succeeds. | yes | SU-ISENSE, SU-CTRL, SU-FAULT | full (4/4 passed) |
| SRS-PRT-011 | Fault events recorded | Each new latched fault bit and each fault clear shall be written to the event log with a snapshot of speed, current, supply voltage, mode and state. | yes | SU-APP-STORAGE, SU-EVLOG | full (1/1 passed) |

### CAN protocol (SRS-CAN)

| ID | Title | Requirement | Safety | Items | Coverage |
|---|---|---|---|---|---|
| SRS-CAN-001 | Command frame integrity | A CAN command frame shall be accepted only with this node's identifier, DLC 8, a correct CRC-8/SAE-J1850 over bytes 0 to 6, zero reserved bits, a known mode and a setpoint inside the mode's range; every rejected frame shall be counted. | yes | SU-CANPROTO, SU-APP-CANIF | full (5/5 passed) |
| SRS-CAN-002 | Frame layout matches the DBC | The packing of CMD, TELEM and HEARTBEAT shall match dbc/motor_controller.dbc (identifiers, DLC, signal positions and scalings) in both directions. | no | SU-CANPROTO | full (9/9 passed) |
| SRS-CAN-003 | Telemetry | The node shall send TELEM at 100 Hz with output speed, estimated armature current, supply voltage, mode and latched fault bits. | yes | SU-APP-CANIF, SU-CANPROTO | full (2/2 passed) |
| SRS-CAN-004 | Heartbeat | The node shall send HEARTBEAT at 10 Hz with node state, fault bits, uptime, accepted-command count and a rolling counter. | yes | SU-APP-CANIF, SU-CANPROTO | partial (1/1 passed) |

### UDS diagnostics and download (SRS-UDS)

| ID | Title | Requirement | Safety | Items | Coverage |
|---|---|---|---|---|---|
| SRS-UDS-001 | Diagnostic sessions | The UDS server shall support the default, programming and extended sessions; the programming session shall be entered only from the extended session and only while the application reports the motor idle. | yes | SU-UDS-SERVER, SU-APP-UDS | full (4/4 passed) |
| SRS-UDS-002 | Session timeout | A non-default session shall fall back to the default session after 5 s without a request (S3); TesterPresent shall keep it alive; there is no S3 in the default session or while a long job runs. | no | SU-UDS-SERVER | full (5/5 passed) |
| SRS-UDS-003 | Security access | SecurityAccess level 1 shall be available only in the programming and extended sessions; a seed shall be non-zero and valid for one key attempt; a key without a seed shall be refused. | yes | SU-UDS-SERVER | full (8/8 passed) |
| SRS-UDS-004 | Security access lockout | After three invalid keys the server shall answer 0x36 and refuse further seed requests with 0x37 for 10 s; the failed-key count and a running lockout shall survive an ECUReset. | yes | SU-UDS-SERVER | full (4/4 passed) |
| SRS-UDS-005 | Relock on session change | Any session change, including an S3 timeout, shall lock security access again and abort an open download. | yes | SU-UDS-SERVER | full (2/2 passed) |
| SRS-UDS-006 | Download preconditions | Erase of slot 2 and RequestDownload shall be accepted only in the programming session with security unlocked, and RequestDownload only for the slot-2 start address with the supported format identifiers. | yes | SU-UDS-SERVER, SU-APP-UDS | full (4/4 passed) |
| SRS-UDS-007 | Verified download | RequestTransferExit shall read slot 2 back, compute its CRC-32 and compare it with the CRC-32 sent by the tester; on a mismatch it shall answer 0x72 and mark the slot invalid. The running image shall never be written. | yes | SU-UDS-SERVER, SU-APP-UDS | full (6/6 passed) |
| SRS-UDS-008 | Transfer sequencing | TransferData shall check the block sequence counter (with wrap from 0xFF to 0x00), acknowledge a repeated last block without writing it again, and refuse blocks longer than the announced maximum. | yes | SU-UDS-SERVER | full (3/3 passed) |
| SRS-UDS-009 | Long jobs | A long job (erase, read-back check) shall answer 0x78 before its first step and again every P2*/2, and any other request during the job shall get 0x21. | no | SU-UDS-SERVER, SU-APP-UDS | full (4/4 passed) |
| SRS-UDS-010 | Calibration write limits | WriteDataByIdentifier 0x0200 (speed-loop current limit) shall need a non-default session and unlocked security, accept only 200 to 1500 mA, and change the value in RAM only. | yes | SU-UDS-SERVER, SU-APP-UDS | partial (2/2 passed) |
| SRS-UDS-011 | Read data by identifier | ReadDataByIdentifier shall return up to 8 DIDs per request, skip unknown DIDs, and answer 0x31 when none is known and 0x14 when the response would not fit. | no | SU-UDS-SERVER | full (4/4 passed) |
| SRS-UDS-012 | Malformed and unsupported requests | An unsupported service shall get 0x11 and a malformed request 0x13; the server shall count requests and negative responses. | no | SU-UDS-SERVER | full (4/4 passed) |
| SRS-UDS-013 | ISO-TP transport | UDS shall run over ISO-TP with requests on 0x7E0 and responses on 0x7E8, frames padded with 0xCC, server flow control BS 8 / STmin 0 by default; a message with a wrong sequence number or a missing consecutive frame shall be dropped. | no | SU-APP-UDS | full (9/9 passed) |
| SRS-UDS-014 | No motion in the programming session | Entering the programming session shall disable the motor, and while that session is active the CAN command handler shall refuse motion commands and count them as refused. | yes | SU-APP-UDS, SU-APP-CANIF | none |
| SRS-UDS-015 | ECU reset | ECUReset hard and soft shall be answered before the reset; on native_sim the application state is reset in place (motor disabled, default configuration, faults cleared, server re-initialised). | no | SU-UDS-SERVER, SU-APP-UDS | partial (2/2 passed) |
| SRS-UDS-016 | Self-test routine | RoutineControl 0x0201 (self-test) shall be available in the extended session only and report its result through requestRoutineResults. | no | SU-UDS-SERVER | full (2/2 passed) |

### Storage (SRS-STO)

| ID | Title | Requirement | Safety | Items | Coverage |
|---|---|---|---|---|---|
| SRS-STO-001 | Parameter blob integrity | Stored parameters shall carry a layout version, their size and a CRC-32; at boot a blob with a wrong size, an unknown version or a bad CRC shall be ignored, the defaults used and a params-default event logged. | yes | SU-APP-STORAGE | full (2/2 passed) |
| SRS-STO-002 | Parameter ranges | A parameter outside its range shall be refused when set, and a stored blob with any value outside its range shall be ignored at boot. | yes | SU-APP-STORAGE, SU-APP-SHELL | partial (2/2 passed) |
| SRS-STO-003 | Parameters persist and apply at reset | A saved parameter set shall be found after a reset, and new values shall take effect only at the next reset, never in the running loop. | yes | SU-APP-STORAGE | full (3/3 passed) |
| SRS-STO-004 | Foreign settings data | A settings partition that holds no valid NVS shall be erased and started empty instead of failing later saves. | no | SU-APP-STORAGE | full (1/1 passed) |
| SRS-STO-005 | Event-log record integrity | Every event-log record and sector header shall carry a CRC-32; records or headers that fail it shall be skipped, and a torn head record shall close its sector. | yes | SU-EVLOG | full (7/7 passed) |
| SRS-STO-006 | Power-loss tolerance | A power cut at any point of a record program, a sector-header program or a sector erase shall not make any previously acknowledged record unreadable after the next mount. | yes | SU-EVLOG | partial (5/5 passed) |
| SRS-STO-007 | Ring behaviour and wear | The event log shall format a blank or unreadable partition, keep the newest records when it wraps, recover its position after a remount and spread erases evenly over its sectors. | no | SU-EVLOG, SU-APP-STORAGE | full (10/10 passed) |
| SRS-STO-008 | No flash work on the control threads | The current and speed control threads shall never call flash, NVS, settings or event-log functions; flash work shall run only in main() at boot, the shell thread, the fault-monitor thread and the UDS thread. | yes | SU-APP-MOTOR, SU-APP-STORAGE | none |

### J1939 (SRS-J19)

| ID | Title | Requirement | Safety | Items | Coverage |
|---|---|---|---|---|---|
| SRS-J19-001 | Faults as DM1 trouble codes | Each latched fault bit shall map to a DM1 trouble code (SPN, FMI) and lamp as listed in docs/j1939.md, with occurrence counts and the previously active list kept for DM2. | yes | SU-J1939-DIAG | full (7/7 passed) |
| SRS-J19-002 | BAM timing | A BAM transfer shall keep at least 50 ms between packets, measured from when the previous packet left the controller, on a millisecond clock rounded up. | no | SU-J1939-TP | full (5/5 passed) |
| SRS-J19-003 | Connection-mode transfer | The RTS/CTS sender shall honour CTS windows, retransmit on request, handle hold and receiver abort, time out on T3/T4, and ignore frames from other nodes or with a bad sequence. | no | SU-J1939-TP | full (8/8 passed) |
| SRS-J19-004 | DM11 clears faults through the normal clear path | A DM11 request shall clear latched faults through the same clear rules as the shell and CAN clear (SRS-PRT-009); DM3 shall clear the previously active list. | yes | SU-APP-J1939, SU-J1939-DIAG | partial (1/1 passed) |
| SRS-J19-005 | Address claim | The node shall claim source address 0x80 with its NAME, defend it against a lower-priority claimant, and answer Cannot Claim when it has lost its address. | no | SU-APP-J1939, SU-J1939-TP | partial (4/4 passed) |
| SRS-J19-006 | Request handling | An unsupported destination-specific request shall be answered with a NACK, and an incoming RTS shall be refused with Connection Abort reason 2. | no | SU-APP-J1939 | none |
<!-- END GENERATED: requirements -->

## 3.4 What is deliberately not a requirement here

- Behaviour on hardware (PWM timing, ADC sampling instant, encoder filter):
  never observed, so it is not written down as if it were known.
- Cyber-security beyond the demonstration seed/key: there is no threat
  model; PR-003 in [08_anomalies.md](08_anomalies.md) records that the
  seed/key is not real access control.
- Functions the imagined arm controller would own (kinematics, collision
  checks, user interface).
