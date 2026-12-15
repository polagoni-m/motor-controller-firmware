# 4. Software architecture: items, units and segregation

> **Disclaimer.** Documentation exercise on a hobby/portfolio firmware:
> lifecycle documentation structured after IEC 62304 / ISO 14971. The
> firmware is not a medical device and has only run in simulation (Zephyr
> native_sim). The surgical-robot joint actuator is an imagined context. No
> text of either standard is reproduced; clause numbers are for orientation.
> See [README.md](README.md).

Rough clause map: IEC 62304 5.3 (architectural design), 5.4 (detailed
design), 5.3.3 / 5.3.4 (SOUP requirements), 5.3.5 (segregation).

## 4.1 Decomposition

The software system SS-MCF is split into items, and items into units. A
**unit** here is a C source file (with its header) that has its own Ztest
suite or is exercised as one piece by an integration suite. The source of
truth is [trace/architecture.yaml](trace/architecture.yaml); every path in it
is checked to exist.

```mermaid
flowchart TB
  subgraph SS["SS-MCF motor-controller-firmware"]
    subgraph MC["SI-MOTORCTL (portable C11)"]
      CTRL[SU-CTRL] --- PI[SU-PI]
      CTRL --- FLT[SU-FAULT]
      CTRL --- OBS[SU-IOBSERVER]
      CTRL --- ISN[SU-ISENSE]
      CTRL --- ENC[SU-ENCODER]
      CTRL --- DRV[SU-DRV8871]
      CANP[SU-CANPROTO]
    end
    subgraph U["SI-UDS"]
      UDS[SU-UDS-SERVER]
    end
    subgraph E["SI-EVLOG"]
      EVL[SU-EVLOG]
    end
    subgraph J["SI-J1939"]
      JTP[SU-J1939-TP] --- JDG[SU-J1939-DIAG]
    end
    subgraph APP["SI-APP (Zephyr)"]
      MAIN[SU-APP-MAIN]
      MOT[SU-APP-MOTOR]
      CANIF[SU-APP-CANIF]
      SH[SU-APP-SHELL]
      STO[SU-APP-STORAGE]
      UAPP[SU-APP-UDS]
      JAPP[SU-APP-J1939]
    end
    subgraph HAL["SI-HAL"]
      HSIM[SU-HAL-SIM]
      HSTM[SU-HAL-STM32]
    end
  end
  SOUP["SOUP-01 Zephyr, SOUP-02 picolibc,<br/>SOUP-03 hal_stm32, SOUP-04 CMSIS"]
  MOT --> CTRL
  MOT --> HAL
  CANIF --> CANP
  CANIF --> MOT
  SH --> MOT
  SH --> STO
  STO --> EVL
  UAPP --> UDS
  UAPP --> MOT
  JAPP --> JTP
  JAPP --> MOT
  APP --> SOUP
  HAL --> SOUP
  HSIM -.test support.-> PLANT[TS-PLANT plant model]
```

## 4.2 Runtime structure

| Thread / context | Priority | Unit | Work | Touches flash |
|---|---|---|---|---|
| Tick ISR (k_timer on native_sim, TIM6 on the STM32) | interrupt | SU-APP-MOTOR, SU-HAL-* | wakes the control thread every 100 us; on native_sim also advances the plant by one period | no |
| ctrl thread | cooperative, `CONFIG_MOTOR_CTRL_THREAD_PRIO` | SU-APP-MOTOR -> SU-CTRL | ADC samples, observer, fault manager, current PI, PWM write | no |
| speed thread | cooperative, one level below ctrl | SU-APP-MOTOR -> SU-CTRL | encoder, speed PI every 10th tick | no |
| CAN RX | preemptible 4 | SU-APP-CANIF | decode, validate, stale-counter check, motion inhibit, command API | no |
| CAN TX | preemptible 6 | SU-APP-CANIF | TELEM 100 Hz, HEARTBEAT 10 Hz | no |
| UDS | preemptible 7 | SU-APP-UDS -> SU-UDS-SERVER | ISO-TP, UDS state machine, slot-2 erase / write / read-back | yes (slot 2) |
| J1939 | preemptible 7 | SU-APP-J1939 -> SI-J1939 | address claim, requests, DM1, BAM / RTS-CTS sender | no |
| Fault monitor | preemptible 10 | SU-APP-STORAGE -> SU-EVLOG | polls latched faults every 10 ms, writes fault events | yes (event log) |
| Shell | Zephyr shell thread | SU-APP-SHELL | `motor ...` commands, parameter save, log clear | yes (settings, event log) |
| main | boot only | SU-APP-MAIN | storage init, boot event, start of the other threads | yes (at boot) |

The portable controller is called under a spinlock; ADC reads (which may
block) happen before the lock is taken. The two control threads are
cooperative, so they never preempt each other, and every other thread is
preemptible and of lower priority.

## 4.3 Interfaces between items

| From | To | Interface | Notes |
|---|---|---|---|
| SU-APP-MOTOR | SU-CTRL | `mc_ctrl_fast_step()`, `mc_ctrl_speed_step()`, `mc_ctrl_command()`, `mc_ctrl_clear_faults()` | plain C, no RTOS types |
| SU-APP-CANIF, SU-APP-SHELL, SU-APP-UDS, SU-APP-J1939 | SU-APP-MOTOR | `motor_command()`, `motor_clear_faults()`, `motor_get_status()` | the only way to command motion |
| SU-APP-CANIF | SU-CANPROTO | `mc_can_decode_cmd()`, `mc_can_encode_telem()`, ... | returns an error code for every rejected frame |
| SU-APP-UDS | SU-UDS-SERVER | callback table (`uds_ops`): DIDs, routines, erase / write / read of slot 2, session change | the server has no Zephyr dependency |
| SU-APP-STORAGE | SU-EVLOG | `evlog_*()` on a flash-area binding (`evlog_fa.c`) | |
| SU-APP-J1939 | SI-J1939 | codec, transport sender, DTC map | |
| SI-APP, SI-HAL | SOUP-01 | Zephyr kernel, CAN, ISO-TP, flash map, NVS, settings, shell, logging, ADC / PWM / counter drivers | see [06_soup.md](06_soup.md) |

## 4.4 Items and units (generated)

<!-- BEGIN GENERATED: items -->
| ID | Kind | Parent | Name | Paths | Requirements |
|---|---|---|---|---|---|
| SI-MOTORCTL | item | SS-MCF | Motor-control library (portable C11, no RTOS calls) | `lib/motorctl` | - |
| SU-CTRL | unit | SI-MOTORCTL | Cascaded controller, state machine, command validation, safe state | `lib/motorctl/src/ctrl.c`<br>`lib/motorctl/include/motorctl/ctrl.h` | SRS-SYS-001, SRS-CTL-001, SRS-CTL-002, SRS-CTL-003, SRS-CTL-004, SRS-CTL-006, SRS-PRT-001, SRS-PRT-005, SRS-PRT-008, SRS-PRT-009, SRS-PRT-010 |
| SU-PI | unit | SI-MOTORCTL | PI with setpoint weighting and anti-windup | `lib/motorctl/src/pi.c`<br>`lib/motorctl/include/motorctl/pi.h` | SRS-CTL-002, SRS-CTL-003, SRS-CTL-004 |
| SU-FAULT | unit | SI-MOTORCTL | Fault manager (detect, latch, clear rules) | `lib/motorctl/src/fault.c`<br>`lib/motorctl/include/motorctl/fault.h` | SRS-PRT-001, SRS-PRT-002, SRS-PRT-003, SRS-PRT-004, SRS-PRT-005, SRS-PRT-007, SRS-PRT-009, SRS-PRT-010 |
| SU-IOBSERVER | unit | SI-MOTORCTL | Armature current observer | `lib/motorctl/src/iobserver.c`<br>`lib/motorctl/include/motorctl/iobserver.h` | SRS-CTL-007 |
| SU-ISENSE | unit | SI-MOTORCTL | Current / voltage sense scaling and offset calibration | `lib/motorctl/src/isense.c`<br>`lib/motorctl/include/motorctl/isense.h` | SRS-CTL-009, SRS-PRT-003, SRS-PRT-004, SRS-PRT-010 |
| SU-ENCODER | unit | SI-MOTORCTL | Encoder speed and position estimate | `lib/motorctl/src/encoder.c`<br>`lib/motorctl/include/motorctl/encoder.h` | SRS-CTL-008 |
| SU-DRV8871 | unit | SI-MOTORCTL | H-bridge input mapping (DRV8871 truth table) | `lib/motorctl/src/drv8871.c`<br>`lib/motorctl/include/motorctl/drv8871.h` | SRS-CTL-005, SRS-PRT-008 |
| SU-CANPROTO | unit | SI-MOTORCTL | CAN frame packing, CRC-8 and validation | `lib/motorctl/src/canproto.c`<br>`lib/motorctl/include/motorctl/canproto.h` | SRS-CAN-001, SRS-CAN-002, SRS-CAN-003, SRS-CAN-004 |
| SI-UDS | item | SS-MCF | UDS server library (portable C11, callback interface) | `lib/uds` | - |
| SU-UDS-SERVER | unit | SI-UDS | UDS session, security, DID, routine and download state machine | `lib/uds/src/uds_server.c`<br>`lib/uds/include/uds/uds_server.h` | SRS-UDS-001, SRS-UDS-002, SRS-UDS-003, SRS-UDS-004, SRS-UDS-005, SRS-UDS-006, SRS-UDS-007, SRS-UDS-008, SRS-UDS-009, SRS-UDS-010, SRS-UDS-011, SRS-UDS-012, SRS-UDS-015, SRS-UDS-016 |
| SI-EVLOG | item | SS-MCF | Flash event-log library (portable C11) | `lib/evlog` | - |
| SU-EVLOG | unit | SI-EVLOG | Log-structured ring with CRC-32 records and sector headers | `lib/evlog/src/evlog.c`<br>`lib/evlog/include/evlog/evlog.h` | SRS-PRT-011, SRS-STO-005, SRS-STO-006, SRS-STO-007 |
| SI-J1939 | item | SS-MCF | J1939 library (portable C11) | `lib/j1939` | - |
| SU-J1939-TP | unit | SI-J1939 | Identifier codec, NAME, BAM and RTS/CTS sender | `lib/j1939/src/j1939.c`<br>`lib/j1939/include/j1939/j1939.h` | SRS-J19-002, SRS-J19-003, SRS-J19-005 |
| SU-J1939-DIAG | unit | SI-J1939 | Fault-to-DTC map, DM1/DM2 state, DM3 clear | `lib/j1939/src/j1939_diag.c`<br>`lib/j1939/include/j1939/j1939_diag.h` | SRS-J19-001, SRS-J19-004 |
| SI-APP | item | SS-MCF | Zephyr application (threads, drivers, glue) | `app/src` | - |
| SU-APP-MAIN | unit | SI-APP | Start-up sequence | `app/src/main.c`<br>`app/src/fw_version.h` | SRS-SYS-001 |
| SU-APP-MOTOR | unit | SI-APP | Control tick, current and speed threads, locking, loop statistics | `app/src/motor.c`<br>`app/src/motor.h` | SRS-CTL-001, SRS-STO-008 |
| SU-APP-CANIF | unit | SI-APP | CAN receive / transmit threads, stale-counter check, motion inhibit | `app/src/can_if.c`<br>`app/src/can_if.h` | SRS-PRT-005, SRS-PRT-006, SRS-CAN-001, SRS-CAN-003, SRS-CAN-004, SRS-UDS-014 |
| SU-APP-SHELL | unit | SI-APP | Shell commands (motor ...) | `app/src/shell_cmds.c` | SRS-STO-002 |
| SU-APP-STORAGE | unit | SI-APP | Parameter store, fault-monitor thread, event-log flash binding | `app/src/storage.c`<br>`app/src/storage.h`<br>`app/src/evlog_fa.c`<br>`app/src/evlog_fa.h` | SRS-SYS-001, SRS-PRT-011, SRS-STO-001, SRS-STO-002, SRS-STO-003, SRS-STO-004, SRS-STO-007, SRS-STO-008 |
| SU-APP-UDS | unit | SI-APP | ISO-TP transport, application DIDs / routines, slot-2 flash backend | `app/src/uds_if.c`<br>`app/src/uds_if.h`<br>`app/src/uds_app.c`<br>`app/src/uds_app.h`<br>`app/src/uds_flash.c`<br>`app/src/uds_flash.h` | SRS-UDS-001, SRS-UDS-006, SRS-UDS-007, SRS-UDS-009, SRS-UDS-010, SRS-UDS-013, SRS-UDS-014, SRS-UDS-015 |
| SU-APP-J1939 | unit | SI-APP | J1939 node (address claim, requests, DM1 timing, DM11) | `app/src/j1939_if.c`<br>`app/src/j1939_if.h` | SRS-J19-004, SRS-J19-005, SRS-J19-006 |
| SI-HAL | item | SS-MCF | Board backend (selected at build time) | `app/src/hal.h` | - |
| SU-HAL-SIM | unit | SI-HAL | native_sim backend (plant model, simulated ADC / encoder / PWM) | `app/src/hal_sim.c`<br>`app/src/hal_sim.h` | - |
| SU-HAL-STM32 | unit | SI-HAL | NUCLEO-G474RE backend (TIM1 PWM, ADC1, TIM3 QDEC, TIM6 tick) | `app/src/hal_stm32.c`<br>`app/boards/nucleo_g474re.overlay` | SRS-SYS-002 |
| TS-PLANT | test-support | SS-MCF | DC motor, bridge and sense-chain model (SIL only) | `sim/plant` | - |
| SOUP-01 | soup | SS-MCF | Zephyr RTOS (kernel, drivers, CAN, ISO-TP, flash map, NVS, settings, shell, logging) | outside the repository | - |
| SOUP-02 | soup | SS-MCF | picolibc (C library) | outside the repository | - |
| SOUP-03 | soup | SS-MCF | hal_stm32 (STM32Cube HAL / LL as packaged for Zephyr) | outside the repository | - |
| SOUP-04 | soup | SS-MCF | CMSIS and CMSIS 6 (Arm core headers) | outside the repository | - |
<!-- END GENERATED: items -->

## 4.5 Segregation

What the architecture separates, and how strong each separation is:

| Separation | Mechanism | Strength |
|---|---|---|
| Portable libraries vs. RTOS | `lib/*` has no Zephyr calls; built and tested on the host | Compile-time only. It makes the units testable; it is not a runtime barrier. |
| Control threads vs. communication threads | Cooperative priority for the two control threads, preemptible lower priority for the rest; spinlock around the controller state | Scheduling only. A lower-priority thread cannot delay the control threads by running, but it can corrupt their data through a stray pointer. |
| Control threads vs. flash | Flash, NVS and event-log work never runs on the control threads (SRS-STO-008) | Design rule, checked by reading the code. Not tested (PR-008). On the STM32 a flash erase can stall the CPU if code runs from the same bank; the partitions sit in bank 2, but erase and program times and their effect on the loop were never measured. |
| Running image vs. download | Downloads go to slot 2 (`slot1_partition`) only; the running image is never written (SRS-UDS-007) | Enforced by the flash-area binding in `uds_flash.c`; tested on the flash simulator. |
| Motion vs. programming session | Entering the programming session disables the motor; CAN motion commands are refused while it is active (SRS-UDS-014) | Partial: the shell path is not inhibited (PR-004) and the CAN path has no test. |
| Memory protection | The NUCLEO build has the Arm MPU and hardware stack protection enabled (`CONFIG_ARM_MPU=y`, `CONFIG_HW_STACK_PROTECTION=y` in the built `.config`) | Catches a thread overflowing its own stack. There is **no** user-mode isolation (`CONFIG_USERSPACE` is off): every thread can read and write every other thread's data. |

**Conclusion.** None of the separations above is strong enough to argue
that a failure in one item cannot affect another. That is why every item
takes the system's class C in [02_safety_classification.md](02_safety_classification.md).
Making the UDS, J1939 and shell items user-mode threads with their own
memory domains, and giving the motor API a checked system-call boundary,
would be the first step towards an argument for segregation.

## 4.6 Requirements on SOUP

What the architecture needs from the SOUP (rough map: IEC 62304 5.3.3,
5.3.4); the SOUP list in [06_soup.md](06_soup.md) records versions and
anomalies.

| SOUP | Needed function | Needed performance / resources | Checked by |
|---|---|---|---|
| Zephyr kernel | cooperative and preemptive threads, k_timer / counter tick, spinlocks, semaphores | tick ISR to control thread wake-up well inside 100 us on the MCU | native_sim only (`no_control_overruns`); MCU timing not measured |
| Zephyr CAN + ISO-TP | send / receive with filters; ISO-TP segmentation and flow control | 4095-byte requests (40 x 128 B receive buffers) | `tests/uds_isotp` on the loopback controller |
| Zephyr flash map, NVS, settings | partition access, NVS key-value store | 2 KiB pages, 8-byte program unit | `tests/storage` on the flash simulator |
| Zephyr shell, logging | console commands, log output | none critical | console test |
| picolibc | string and math functions (`memcpy`, `fabsf`, `expf`, ...) | | **not exercised by any executed test**: native_sim links the host C library (`CONFIG_NATIVE_LIBC=y`); picolibc is only in the NUCLEO build (PR-010) |
| hal_stm32, CMSIS | register definitions and low-level drivers for TIM, ADC, FDCAN | | build only |
