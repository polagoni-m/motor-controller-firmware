# 5. Risk management file

> **Disclaimer.** Documentation exercise on a hobby/portfolio firmware:
> lifecycle documentation structured after IEC 62304 / ISO 14971. The
> firmware is not a medical device and has only run in simulation (Zephyr
> native_sim). The surgical-robot joint actuator is an imagined context. No
> text of either standard is reproduced; clause numbers are for orientation.
> See [README.md](README.md).

Rough clause map: ISO 14971 clauses 4 (process, plan, file), 5 (risk
analysis), 6 (risk evaluation), 7 (risk control), 8 (overall residual risk),
9 (review); IEC 62304 clause 7 (software risk management).

## 5.1 Plan for this exercise

| Item | Choice |
|---|---|
| Scope | The software system SS-MCF in the imagined joint actuator of [02_safety_classification.md](02_safety_classification.md); hardware, mechanics and the arm controller only as far as they change a software hazard |
| Life-cycle phases covered | use (motion), set-up (parameters), service (UDS download and calibration write), fault handling |
| Method | Top-down from harms to the software's part in them, then bottom-up from each fault the firmware already detects. One table per hazard: hazard, sequence of events, hazardous situation, harm |
| Risk acceptability | The scales and matrix in 5.3, defined for this exercise only |
| Verification of controls | Each risk control names requirements; each requirement names tests; the trace tool checks that every test exists and passed in the recorded run |
| Responsibility | One person (author); no independent review (a known deviation, see [01_development_plan.md](01_development_plan.md) 1.8) |
| Production and post-production information | None exists. The problem list in [08_anomalies.md](08_anomalies.md) stands in for it |

## 5.2 Terms as used here (own wording)

- **Hazard**: something that can cause harm, e.g. a joint that moves when it
  should not.
- **Sequence of events**: how the system gets from normal use to the hazard;
  for software, the fault or input that starts it.
- **Hazardous situation**: a person exposed to the hazard, e.g. the moving
  instrument is near tissue.
- **Harm**: the injury that can follow.
- **Risk**: severity of the harm combined with the probability that the
  hazardous situation leads to it.
- **Risk control**: a measure that lowers either part. Preference order:
  safe design first, protective measures next, information for safety last
  (the `type` column below follows that order).
- **Residual risk**: what is left after the controls.

**Probability of software failure.** A software defect is either present
or not; its probability of being triggered cannot be estimated with any
confidence. The usual approach for software, used here, is to assume the
software failure *happens* and to estimate the probability of the rest of
the sequence: that the hazardous situation arises and leads to harm. The
"P before" column therefore assumes the software cause is present and no
software control acts; the "P after" column assumes the credited controls
act as their tests show. A control earns credit only if at least one of its
tests exists and passed; `tools/lifecycle/trace.py` refuses a lower
probability that credits an untested control.

## 5.3 Severity and probability scales, risk matrix

These are the project's own scales for the exercise.

<!-- BEGIN GENERATED: scales -->
| Severity | Name | Meaning |
|---|---|---|
| S1 | Negligible | inconvenience or temporary discomfort |
| S2 | Minor | injury that needs no medical intervention |
| S3 | Serious | injury that needs medical intervention |
| S4 | Critical | permanent impairment or life-threatening injury |
| S5 | Catastrophic | death |

| Probability | Name | Meaning |
|---|---|---|
| P1 | Improbable | not expected over the life of the imagined fleet |
| P2 | Remote | could happen a few times over the life of the fleet |
| P3 | Occasional | could happen once in the life of one unit |
| P4 | Probable | expected several times in the life of one unit |
| P5 | Frequent | expected in normal use |

| Severity \ Probability | P1 | P2 | P3 | P4 | P5 |
|---|---|---|---|---|---|
| S1 | A | A | A | A | R |
| S2 | A | A | A | R | R |
| S3 | A | A | R | R | U |
| S4 | A | R | R | U | U |
| S5 | R | R | U | U | U |

A = acceptable, R = reduce further and accept only after a benefit-risk review, U = unacceptable.
<!-- END GENERATED: scales -->

## 5.4 Hazards, hazardous situations and harms

Generated from [trace/risk.yaml](trace/risk.yaml). S = severity,
P = probability, Region from the matrix above.

<!-- BEGIN GENERATED: hazards -->
| ID | Hazard | Sequence of events | Hazardous situation | Harm | S | P before | Region | Controls | P after | Residual |
|---|---|---|---|---|---|---|---|---|---|---|
| HAZ-01 | Joint keeps moving after the commanding host stops | The host crashes, the bus is cut or the host sends the same frame over and over while the joint runs in speed mode. | The joint keeps moving at the last setpoint with an instrument near tissue. | Laceration or puncture of tissue. | S4 | P4 | U | RC-05, RC-07, RC-15 | P2 | R |
| HAZ-02 | Motion from a corrupted or malformed command | A bit error, a wrong DLC or a host bug delivers a frame with a different mode or setpoint than intended. | The joint moves in a direction or at a speed nobody commanded. | Tissue injury from unintended instrument motion. | S4 | P3 | R | RC-06, RC-02 | P2 | R |
| HAZ-03 | Excessive joint torque | A control fault, a wrong current estimate or a joint pressed against tissue or a fixed obstacle makes the motor current rise. | The instrument presses on tissue with more force than intended. | Crush or tearing injury. | S4 | P4 | U | RC-01, RC-02, RC-03, RC-17 | P2 | R |
| HAZ-04 | Excessive joint speed | A setpoint error or a speed-estimate fault drives the joint faster than the procedure needs; there is no independent over-speed monitor. | The instrument moves too fast for the surgeon to react. | Tissue injury from unintended instrument motion. | S4 | P3 | R | RC-02, RC-06 | P2 | R |
| HAZ-05 | Loss of holding torque after a fault trip | Any fault puts the bridge in coast; a joint loaded by gravity or by the tissue back-drives. | The arm sags or the instrument drifts while inside the patient. | Tissue injury from uncontrolled instrument drift. | S4 | P4 | U | RC-18 | P4 | U |
| HAZ-06 | Supply voltage out of range | A supply fault or a regenerating load drives VM below 9 V or above 15 V. | Control and sensing work outside their design range. | Unintended motion or force, as for HAZ-03 and HAZ-04. | S3 | P3 | R | RC-04, RC-07 | P2 | A |
| HAZ-07 | Wrong current measurement | A sense-amplifier offset or fault makes the current reading (and the estimate built on it) wrong, so the current loop and the over-current trip work on bad data. | More torque than intended without a trip. | Crush or tearing injury. | S4 | P3 | R | RC-08, RC-01 | P2 | R |
| HAZ-08 | Corrupted stored parameters | A flash bit error, a torn write or data from another application changes the stored current limit, bandwidth or setpoint weight. | The joint runs with a higher current limit or an unstable loop. | Crush or tearing injury, or unintended oscillation. | S4 | P3 | R | RC-09 | P1 | A |
| HAZ-09 | Unauthorised diagnostic change | Someone on the bus raises the current limit or downloads an image without authorisation, or a download is corrupted in transfer. | The joint runs with wrong limits or, once a bootloader exists, wrong code. | Any of the harms above. | S4 | P4 | U | RC-10, RC-11, RC-13 | P3 | R |
| HAZ-10 | Motion during reprogramming | A motion command arrives (CAN or shell) while a download erases or writes flash. | The joint moves while the operator expects it to be idle. | Tissue injury from unintended instrument motion. | S4 | P3 | R | RC-12 | P3 | R |
| HAZ-11 | Control task hangs without detection | A software defect or stack overflow stops the control threads while the PWM keeps its last duty; there is no hardware watchdog. | The bridge keeps driving with no control or protection active. | Unintended motion or force. | S4 | P4 | U | RC-18 | P4 | U |
| HAZ-12 | Fault not reported or not recorded | A trip is not visible to the host, or the event log loses the record after a power cut. | The operator restarts without knowing the cause; later analysis is not possible. | Delayed procedure; repeat of the original fault. | S2 | P3 | A | RC-15, RC-14 | P2 | A |
| HAZ-13 | Flash work delays the control loop | A page erase or a parameter save stalls the CPU or the flash bus while the control threads need to run. | Control and protection run late during a save or a download. | Unintended motion or force. | S3 | P3 | R | RC-16 | P3 | R |
<!-- END GENERATED: hazards -->

## 5.5 Risk controls implemented in the firmware

Each control lists the requirements that implement it; the tests and their
results come from the recorded run. The full requirement -> test chain is
in [07_traceability.md](07_traceability.md).

<!-- BEGIN GENERATED: controls -->
| ID | Control | Type | Hazards | Requirements | Tests passed | Verification |
|---|---|---|---|---|---|---|
| RC-01 | Software over-current trip: Latch OVERCURRENT at 1.8 A for 5 samples and enter the safe state. | protective | HAZ-03, HAZ-07 | SRS-PRT-001, SRS-PRT-008, SRS-CTL-007 | 11 / 11 | verified |
| RC-02 | Current, voltage and setpoint limits: Current reference limited to 1.5 A, output voltage to 0.95 VM, setpoints range-checked, non-numbers rejected, duty clamped. | design | HAZ-02, HAZ-03, HAZ-04 | SRS-CTL-004, SRS-CTL-005, SRS-CTL-006 | 10 / 10 | partial |
| RC-03 | Stall detection: Latch STALL after 500 ms of high current without motion while driving. | protective | HAZ-03 | SRS-PRT-002, SRS-CTL-008 | 7 / 7 | verified |
| RC-04 | Supply window monitor: Latch UNDERVOLTAGE / OVERVOLTAGE after 5 ms outside 9.0 to 15.0 V. | protective | HAZ-06 | SRS-PRT-003, SRS-PRT-004, SRS-CTL-009 | 6 / 6 | partial |
| RC-05 | Remote command watchdog: Latch CMD_TIMEOUT 200 ms after the last valid remote command; a repeated rolling counter does not feed the watchdog; wrap-safe timers. | protective | HAZ-01 | SRS-PRT-005, SRS-PRT-006, SRS-PRT-007 | 6 / 6 | verified |
| RC-06 | Command frame integrity checks: CRC-8, DLC, reserved bits, mode and range checks on every command frame; rejected frames counted. | protective | HAZ-02, HAZ-04 | SRS-CAN-001, SRS-CAN-002 | 14 / 14 | verified |
| RC-07 | Safe state with latched faults: On any fault: mode disabled, loops reset, bridge in coast; faults stay latched and a clear is refused while the cause persists. | protective | HAZ-01, HAZ-06 | SRS-PRT-008, SRS-PRT-009 | 7 / 7 | partial |
| RC-08 | Current-sense plausibility at start-up: Offset above 100 mV latches SENSOR; no READY state without calibration. | protective | HAZ-07 | SRS-PRT-010, SRS-CTL-009 | 7 / 7 | verified |
| RC-09 | Parameter integrity and range checks: Version, size, CRC-32 and range checks on the stored parameter blob; defaults on any failure; values applied only at reset. | protective | HAZ-08 | SRS-STO-001, SRS-STO-002, SRS-STO-003, SRS-STO-004 | 8 / 8 | partial |
| RC-10 | Security access with attempt limit and lockout: Seed/key needed for writes and download; 3 wrong keys give a 10 s lockout that survives ECUReset; a session change relocks. The seed/key is a demonstration, not cryptographic (PR-003). | protective | HAZ-09 | SRS-UDS-003, SRS-UDS-004, SRS-UDS-005 | 14 / 14 | verified |
| RC-11 | Verified download into a separate slot: Downloads go to slot 2 only; the running image is never written; the slot is read back and its CRC-32 compared before it is marked valid. | design | HAZ-09 | SRS-UDS-006, SRS-UDS-007, SRS-UDS-008 | 13 / 13 | verified |
| RC-12 | Motion inhibit during programming: Programming session only with the motor idle; entering it disables the motor; CAN motion commands refused while it is active. | protective | HAZ-10 | SRS-UDS-001, SRS-UDS-014 | 4 / 4 | partial |
| RC-13 | Calibration write limits: Current-limit write needs unlocked security and stays within 200 to 1500 mA, RAM only. | protective | HAZ-09 | SRS-UDS-010 | 2 / 2 | partial |
| RC-14 | Event-log integrity: CRC-32 per record and sector header, power-loss tolerant append, fault trips and clears recorded with a snapshot. | protective | HAZ-12 | SRS-STO-005, SRS-STO-006, SRS-PRT-011 | 13 / 13 | partial |
| RC-15 | Fault reporting to the host: Fault bits in TELEM (100 Hz) and HEARTBEAT (10 Hz), DM1 trouble codes with lamps. | protective | HAZ-01, HAZ-12 | SRS-CAN-003, SRS-CAN-004, SRS-J19-001, SRS-J19-004 | 11 / 11 | partial |
| RC-16 | No flash work on the control threads: Flash, NVS and event-log work runs only outside the control threads. | design | HAZ-13 | SRS-STO-008 | 0 / 0 | unverified |
| RC-17 | Driver current regulation (hardware, outside this software): The DRV8871 limits the bridge current at about 2.1 A on its own. Only the plant model of this behaviour is tested; the chip itself was never tested in this project. | external | HAZ-03 | - | 1 / 1 | model only |
| RC-18 | Information for safety: The README limitations and this package state that the firmware has not run on hardware, that coast is the safe state (no holding torque), that there is no hardware watchdog and that the seed/key is a demonstration. | information | HAZ-05, HAZ-11 | - | 0 / 0 | by review |
<!-- END GENERATED: controls -->

### Where each control lives in the code

| Control | Code | What a reviewer should look at |
|---|---|---|
| RC-01 over-current | `lib/motorctl/src/fault.c` (`mc_fault_update`), `ctrl.c` (`enter_safe_state`) | consecutive-sample counter, reset on a good sample; the trip uses the *estimated* armature current (observer), so RC-08 and the observer requirements back it |
| RC-02 limits | `ctrl.c` (`configure_loops`, `mc_ctrl_command`), `drv8871.c` | `out_min/out_max` of both PIs; NaN check on the setpoint; NaN duty maps to coast |
| RC-03 stall | `fault.c` | only while driving; persistence timer |
| RC-04 supply window | `fault.c`, `ctrl.c` (VM filter) | persistence 5 ms, hysteresis 0.5 V on clear |
| RC-05 command watchdog | `fault.c`, `ctrl.c` (`timeout_armed`), `app/src/can_if.c` (rolling counter) | armed only for remote commands; repeated counter does not feed it |
| RC-06 frame checks | `lib/motorctl/src/canproto.c` | CRC-8, DLC, reserved bits, mode, range |
| RC-07 safe state | `ctrl.c` (`enter_safe_state`), `fault.c` (`mc_fault_clear`) | coast, loops reset, clear refused while the cause persists |
| RC-08 sensor plausibility | `isense.c` (calibration), `ctrl.c` (INIT state) | offset limit 100 mV, no READY without calibration |
| RC-09 parameter integrity | `app/src/storage.c` | version, size, CRC-32, range; defaults on failure |
| RC-10 security access | `lib/uds/src/uds_server.c` (`lockout_update`, reset path) | 3 attempts, 10 s, survives ECUReset; key function is a demonstration |
| RC-11 verified download | `uds_server.c` (transfer exit), `app/src/uds_flash.c` | read-back CRC-32, slot 2 only |
| RC-12 motion inhibit | `app/src/uds_app.c` (`session_changed`, `uds_app_motion_inhibited`), `can_if.c` | the shell path is not inhibited (PR-004) |
| RC-13 calibration write | `uds_server.c`, `uds_app.c` | 200 to 1500 mA, RAM only |
| RC-14 event-log integrity | `lib/evlog/src/evlog.c`, `storage.c` (monitor) | CRC per record, sector header after erase, torn head closes the sector |
| RC-15 fault reporting | `can_if.c` (TX thread), `lib/j1939/src/j1939_diag.c`, `app/src/j1939_if.c` | fault bits in every TELEM / HEARTBEAT; DM1 on change and every second |
| RC-16 no flash on control threads | `app/src/motor.c`, `storage.c` | no storage call reachable from the control threads |
| RC-17 driver current regulation | hardware (DRV8871, R_ILIM on the board) | only modelled in `sim/plant` |
| RC-18 information | README "Limitations", this package | |

### Risks introduced by the controls themselves

(rough map: ISO 14971 7.5)

| Control | New risk | Treatment |
|---|---|---|
| RC-07 safe state = coast | No holding torque after any trip: a loaded joint can back-drive (HAZ-05) | Not solvable in this software with this hardware; needs a brake at system level. Recorded as residual risk and as PR-001 |
| RC-05 command watchdog | A host that is slow but alive (late frames) stops the joint mid-move | Accepted for the exercise: stopping is preferred to moving on stale commands, but see HAZ-05 |
| RC-01 / RC-03 trips | Nuisance trips during legitimate high-load moves | Thresholds (1.8 A, 500 ms) come from the nominal model only (assumed, not measured); a real design would set them from bench data |
| RC-10 lockout | A service technician who mistypes three times waits 10 s | Accepted |
| RC-09 defaults on a bad blob | A joint silently runs with default parameters after a flash error | The boot log and `motor storage` show the reason and a `params-default` event is logged; the host is not told over CAN (PR-009) |

## 5.6 Verification of the risk controls

Every software control except RC-16 has at least one test in this
repository; RC-16 has none and is marked *unverified*, and several others
are only *partial* because one of their requirements is only partly covered
or not at all. The generated table in 5.5 shows how many of each control's
tests passed in the recorded run, and [07_traceability.md](07_traceability.md)
lists them by name. The measured outcomes of the closed-loop checks are in `results/`:

| Control | Closed-loop evidence (from SIL logs) |
|---|---|
| RC-01 over-current | [results/sil/overcurrent.csv](../../results/sil/overcurrent.csv), summary in [results/metrics.md](../../results/metrics.md) |
| RC-03 stall | [results/sil/stall.csv](../../results/sil/stall.csv), [results/metrics.md](../../results/metrics.md) |
| RC-04 under-voltage | [results/sil/undervoltage.csv](../../results/sil/undervoltage.csv), [results/metrics.md](../../results/metrics.md) |
| RC-05 command watchdog | [results/sil/can_timeout.csv](../../results/sil/can_timeout.csv), [results/metrics.md](../../results/metrics.md) |
| RC-09 parameters, RC-14 event log | [results/storage/summary.md](../../results/storage/summary.md) |
| RC-10, RC-11 (through a real ISO-TP tester on a virtual bus) | [results/uds/sequence_summary.json](../../results/uds/sequence_summary.json) (copied from the station repository; see its SOURCE.md for the firmware commit it ran) |

What the verification does **not** cover:

- Hardware. All results come from `native_sim`, the flash simulator, the
  loopback CAN controller or a virtual CAN bus.
- Timing on the MCU. `native_sim` stops simulated time while code runs.
- The controls whose requirements have no test (RC-12 in part, RC-16), see
  the gap list in [07_traceability.md](07_traceability.md).

## 5.7 Residual risk

Per hazard, the generated table in 5.4 gives the region after the credited
controls. In words:

- **Reduced to "acceptable" (A)**: HAZ-06 (supply out of range, S3),
  HAZ-08 (corrupted parameters: CRC, version and range checks are tested
  and the fallback is the compiled defaults) and HAZ-12 (fault not
  reported, S2).
- **Still "reduce further" (R)**: most motion hazards. The software controls
  are in place and pass their tests in simulation, but none was ever shown
  to work on hardware, and there is no independent channel. In a real
  project these would need hardware verification and system-level controls
  before any benefit-risk argument.
- **Still "unacceptable" (U)**: HAZ-05 (no holding torque after a trip) and
  HAZ-11 (control task can hang with no hardware watchdog). Neither has a software control in this firmware; both
  are recorded as problem reports (PR-001, PR-002).

## 5.8 Overall residual risk and benefit-risk

(rough map: ISO 14971 7.4 and 8)

An overall residual-risk judgement weighs the remaining risks together
against the benefit of using the device. Here there is no device, no
intended clinical use and therefore **no benefit** to weigh. The honest
conclusion of the exercise is: **the overall residual risk would not be
acceptable for any real use**, mainly because of HAZ-05, HAZ-11, the
demonstration-grade security access, and the absence of any hardware
verification. What the exercise does show is the method: which controls
exist, how each is verified, and exactly where the gaps are.

## 5.9 Review of this file

| Check | State |
|---|---|
| Every hazard has at least one control or a problem report | yes (the trace tool lists hazards without software controls; HAZ-05 and HAZ-11 point at PR-001 / PR-002) |
| Every software control traces to tests that exist and passed | checked by `tools/lifecycle/trace.py`; exceptions listed as gaps |
| Risks introduced by controls considered | 5.5 |
| Residual risk evaluated | 5.7, 5.8 |
| Reviewed by someone other than the author | **no** |
