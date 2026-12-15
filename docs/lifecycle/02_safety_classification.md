# 2. Software safety classification

> **Disclaimer.** Documentation exercise on a hobby/portfolio firmware:
> lifecycle documentation structured after IEC 62304 / ISO 14971. The
> firmware is not a medical device and has only run in simulation (Zephyr
> native_sim). The surgical-robot joint actuator is an imagined context. No
> text of either standard is reproduced; clause numbers are for orientation.
> See [README.md](README.md).

Rough clause map: IEC 62304 4.3 (software safety classification), 5.3.5
(segregation), 7.1 (software contributing to hazardous situations).

## 2.1 Assumed context (imagined, stated explicitly)

The classification needs a system to sit in. None of the following exists;
it is assumed so that the exercise has something concrete to reason about.

| Assumption | Value used here |
|---|---|
| System | A table-mounted surgical-robot arm that holds and positions an instrument; each joint is driven by its own actuator module |
| This software's role | Firmware of one joint actuator module: current and speed control of the joint motor, protection, and reporting to the arm controller over CAN |
| Commanding host | An arm controller that sends speed or current setpoints at 10 Hz or faster and watches telemetry and heartbeat |
| Users | Surgical staff through the arm controller; service staff through the UDS diagnostic port |
| Patient exposure | The instrument on the arm is close to, or inside, the patient during use |
| What the firmware does *not* do | Kinematics, collision checking, the user interface and the decision to move; those are the arm controller's job |
| Hardware risk controls assumed outside this software | DRV8871 internal current regulation (exists on the companion board); a joint brake and an independent safety monitor on the arm (do **not** exist; assumed only to show where they would sit) |

The motor, gearbox and board of this project are hobby parts (12 V brushed
gearmotor, DRV8871, NUCLEO-G474RE). Nobody would build a surgical joint from
them. The point is the reasoning, not the hardware.

## 2.2 Classification

The rough idea of the classification (rough map: IEC 62304 4.3): ask what
the worst harm is that a failure of the software could contribute to,
*after* taking credit only for risk controls that are outside the software
and actually in place.

| Question | Answer for SS-MCF in the assumed context |
|---|---|
| Can a failure of this software contribute to a hazardous situation? | Yes. The software decides the bridge duty every 100 us. A wrong duty, a missed fault trip or a command accepted when it should not be can make the joint move or push when nobody wants it to (HAZ-01 to HAZ-04, HAZ-07 to HAZ-11 in [05_risk_management.md](05_risk_management.md)). |
| What is the worst credible harm? | Serious injury: an instrument moving or pressing into tissue (severity S4 on this project's scale). Death (S5) is not credited for a single joint, but a real analysis would have to justify that. |
| Which controls outside the software reduce it? | The DRV8871 current regulation caps the bridge current at about 2.1 A in hardware. It limits torque, but not motion: a joint can still move at the wrong speed with a normal current. The brake and the independent monitor are assumed, not present, so no credit is taken for them. |
| Does that external control make serious injury unlikely enough to ignore? | No. Unintended motion (HAZ-01, HAZ-02, HAZ-04, HAZ-10) needs no excess current. |
| **Software safety class** | **C** (the software can contribute to a hazardous situation that can lead to serious injury, and no external control in place removes that path). |

### Rationale in one paragraph

Every motion of the joint passes through this firmware, and the firmware
also holds most of the protection (over-current, stall, supply window,
command watchdog). The only protection outside it, the driver's current
regulation, limits force but cannot stop motion. So a software failure can
lead directly to unintended motion of an instrument near tissue. With no
independent hardware channel to catch that, the software gets the most
demanding class.

### What would be needed to argue a lower class

| Change | Effect on the argument |
|---|---|
| An independent safety monitor (separate MCU or logic) that watches joint speed and position and removes bridge power on its own | Unintended motion would be caught outside this software; class B could then be argued for the parts that remain |
| A spring-applied joint brake that engages on loss of power or on a fault | Removes HAZ-05 (sagging joint after coast) from this software |
| A hardware watchdog that removes bridge power when the control thread stops kicking it | Removes the uncontrolled-output path of HAZ-11 |

None of these exists in this project. A real design would add at least the
first and the third.

## 2.3 Classification of software items

The IEC 62304 approach allows a software item to carry a lower class than
the system only if it is shown to be segregated from the items whose
failure matters (rough map: 4.3, 5.3.5). [04_architecture.md](04_architecture.md)
explains why that cannot be shown here: everything runs in one address
space without memory protection between threads. A defect in the UDS server
or the shell could, in principle, overwrite the controller's state.

| Item | Class used | Why |
|---|---|---|
| SI-MOTORCTL (control, protection, CAN packing) | C | Implements the motion path and most risk controls |
| SI-APP (threads, CAN interface, storage glue, UDS transport, J1939 node) | C | Same address space as SI-MOTORCTL; CAN interface and UDS glue implement risk controls (stale frames, motion inhibit) |
| SI-HAL (board backend) | C | Writes the PWM compare registers directly |
| SI-UDS (UDS server) | C | Not segregated; implements security access and download checks |
| SI-EVLOG (event log) | C | Not segregated, even though its own failure only loses records (HAZ-12, S2) |
| SI-J1939 | C | Not segregated; reports faults |
| SOUP-01 to SOUP-04 | C (inherit the class of the system) | They run in the same address space |
| TS-PLANT (plant model) | not classified | Test support, not part of the firmware image |

Treating everything as class C is the honest result of "no segregation"; it
is also the conservative one.
