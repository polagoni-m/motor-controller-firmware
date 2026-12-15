# motor-controller-firmware

[![CI](https://github.com/polagoni-m/motor-controller-firmware/actions/workflows/ci.yml/badge.svg)](https://github.com/polagoni-m/motor-controller-firmware/actions/workflows/ci.yml)

Zephyr RTOS firmware for cascaded current/speed control of a 12 V brushed DC
gearmotor through a DRV8871 H-bridge, with a CAN command/telemetry protocol, a
fault manager, a UDS (ISO 14229) diagnostic server over ISO-TP
(ISO 15765-2) with firmware download into a second image slot, persistent
parameters and a power-loss-tolerant flash event log, a SAE J1939 node
(address claim, requests, DM1/DM2 from the fault manager, BAM and RTS/CTS),
a Bluetooth LE GATT service for telemetry and parameters (LE Secure
Connections for writes; simulated with BabbleSim, no radio hardware), and a
software-in-the-loop (SIL) test harness that runs the real firmware threads
against a motor model on `native_sim`.

![SIL speed step](results/speed_step.gif)

*0 -> 120 rpm speed step in SIL (native_sim + plant model). Top: output-shaft
speed; bottom: armature current, limited to 1.5 A by the speed loop. All
plots in this README are simulation results.*

It is the firmware for the companion board
[dc-motor-driver](https://github.com/polagoni-m/dc-motor-driver) (DRV8871,
INA180A1 high-side current sense at 1.0 V/A, I_TRIP ~ 2.1 A) and targets an
ST NUCLEO-G474RE.

> **Status:** the NUCLEO-G474RE build compiles in CI but **has not been run on
> hardware yet**. All closed-loop results below come from simulation with
> nominal (assumed, not measured) motor parameters.

## Architecture

```mermaid
flowchart LR
  subgraph lib["lib/motorctl (portable C11, no RTOS)"]
    ADC[isense / vsense<br/>scaling + offset cal] --> OBS[armature current<br/>observer]
    ENC[encoder speed<br/>estimate] --> SPI[speed PI<br/>2-DOF + anti-windup]
    SPI -->|i_ref| CPI[current PI<br/>+ back-EMF FF]
    OBS --> CPI
    CPI -->|duty| MAP[DRV8871<br/>IN1/IN2 map]
    OBS --> FLT[fault manager]
    FLT -->|safe state| MAP
    CAN[CAN encode/decode]
  end
  subgraph uds["lib/uds (portable C11, no RTOS)"]
    UDS[UDS server<br/>sessions, security,<br/>DIDs, routines, download]
  end
  subgraph app["app/ (Zephyr)"]
    TICK[10 kHz tick ISR] --> CT[ctrl thread<br/>current loop]
    CT -->|every 10th tick| ST[speed thread]
    RX[CAN RX thread] --> CMD[command API]
    SH[shell: motor ...] --> CMD
    TX[telemetry thread<br/>100 Hz + heartbeat]
    ISOTP[UDS thread<br/>Zephyr ISO-TP 0x7E0/0x7E8] --> UDS
    UDS --> SLOT[slot 2<br/>flash_area]
  end
  subgraph hal["board backend"]
    SIM[native_sim:<br/>plant model + CAN loopback]
    STM[nucleo_g474re:<br/>TIM1 PWM, ADC1, TIM3 QDEC,<br/>TIM6 tick, FDCAN1, LPUART1]
  end
  CT --- lib
  ST --- lib
  app --- hal
```

| Path | Contents |
|---|---|
| `lib/motorctl/` | PI with anti-windup and setpoint weighting, DRV8871 mapping, ADC scaling, current observer, encoder speed estimate, fault manager, CAN protocol, cascaded controller (`ctrl.c`) |
| `sim/plant/` | DC motor + bridge + sense-chain model (RK4, 5 us step) |
| `app/` | Zephyr application: threads, CAN interface, shell, `hal_sim.c`, `hal_stm32.c`, `boards/nucleo_g474re.overlay` |
| `lib/evlog/` | Log-structured event log for NOR flash (portable C11, CRC-32 per record, round-robin sectors) |
| `tests/unit/` | Ztest suites for the library and the plant (56 test cases) |
| `tests/storage/` | Event log, power-cut injection, parameter store on the native_sim flash simulator (31 test cases) |
| `tests/sil/` | Closed-loop SIL scenarios on native_sim (12 test cases) |
| `lib/uds/` | UDS server state machine: sessions, S3, security access, DIDs, routines, download with CRC-32 check, NRCs (no RTOS calls) |
| `app/src/uds_*.c` | ISO-TP transport (Zephyr ISO-TP subsystem), DIDs and routines of this application, slot-2 flash backend |
| `tests/uds/` | Ztest suite for the UDS server (49 test cases) |
| `tests/uds_isotp/` | UDS through Zephyr ISO-TP on the loopback CAN controller: framing, flow control, download into the flash simulator (12 test cases) |
| `dbc/motor_controller.dbc` | The CAN protocol and the UDS IDs as a DBC file; `tests/dbc/` checks it against the firmware's packing with cantools |
| `tools/` | `run_sil.sh`, `analyze_sil.py` (metrics, plots), `design.py` (gains, margins), `compare_metrics.py` |
| `results/` | Logs (`sil/*.csv`, `raw/sil_stdout.txt`), `metrics.md`, `metrics.json`, plots; `coverage/`, `tests/`, `uds/` |
| `docs/design.md` | Plant parameters, decay mode, current sensing, loop design, timing, protection |
| `app/src/ble_*.c` | BLE Motor Service (`ble_svc.c`) and its byte layout (`ble_codec.c`, no Zephyr dependency) |
| `app_ble/` | nrf52_bsim build of the firmware with BLE (reuses `app/src`; no CAN) |
| `tests/ble_codec/` | Ztest suite for the BLE byte layout and its ranges (7 test cases) |
| `tests/bsim/ble/` | BabbleSim tester (Zephyr central on nrf52_bsim) and `run_all.sh` (30 simulations) |
| `scripts/ble_deps.sh`, `tools/ble_report.py` | Fetch/build the BLE modules and BabbleSim; logs -> `results/ble/` |
| `docs/ble.md` | Motor Service, security, link settings, BabbleSim scenarios |

## Build, run, test

Requirements: a Zephyr workspace with the Zephyr SDK (ARM toolchain), and on
Linux `gcc-multilib` for 32-bit `native_sim`. The repo is a west T2 manifest
pinned to the Zephyr revision it was tested with (`west.yml`):

```bash
mkdir ws && cd ws
git clone https://github.com/polagoni-m/motor-controller-firmware
west init -l motor-controller-firmware && west update --narrow -o=--depth=1
pip install -r zephyr/scripts/requirements.txt matplotlib numpy
west sdk install -t arm-zephyr-eabi   # if the Zephyr SDK is not installed yet
cd motor-controller-firmware
```

(It also builds as a freestanding application against an existing workspace:
set `ZEPHYR_BASE`, see `scripts/env.sh`.)

```bash
# Firmware for the NUCLEO-G474RE (build only; flash with `west flash`)
west build -b nucleo_g474re app -d build/nucleo

# All tests: unit + SIL + app console test on native_sim, nucleo build-only
west twister -T app -T tests -p native_sim -p nucleo_g474re -O build/twister-out

# SIL scenarios -> results/ (CSV logs, metrics.md, plots, GIF)
tools/run_sil.sh

# Run the firmware interactively on native_sim (shell on stdin/stdout)
west build -b native_sim app -d build/sim
build/sim/zephyr/zephyr.exe -uart_stdinout
```

Shell commands (same on the NUCLEO over the ST-LINK virtual COM port):

```
motor set speed <rpm>     output-shaft speed, |rpm| <= 200
motor set current <A>     armature current, |A| <= 1.5
motor set duty <d>        open-loop duty for bring-up, |d| <= 0.95
motor stop                coast
motor brake               short the winding
motor status              state, mode, speed, currents, VM, faults, loop stats
motor fault clear
motor can                 CAN statistics
motor uds                 UDS session, security, slot-2 state, counters
motor param show          stored parameters (node id, current limit, speed bandwidth, b)
motor param set <node|imax|bw|b> <value>   range-checked, saved, applied at the next reset
motor storage             parameter store and event log status
motor log [n]             last n stored events (default 20)
motor log clear
```

```bash
# DBC check against the firmware's frame packing (host gcc + cantools)
pip install -r tests/dbc/requirements.txt
python -m pytest tests/dbc -v

# Line/branch coverage of the native_sim Ztest suites -> results/coverage/
tools/coverage.sh                     # needs lcov >= 2.0

# UDS server on a host vcan interface (talk to it with any ISO-TP tester,
# e.g. python-can + can-isotp + udsoncan, request 0x7E0, response 0x7E8)
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
west build -b native_sim app -d build/uds -- -DCONFIG_MOTOR_CAN_LOOPBACK=n \
  -DEXTRA_DTC_OVERLAY_FILE=socketcan.overlay
build/uds/zephyr/zephyr.exe -uart_stdinout -flash_in_ram -can-if=vcan0 \
  -uds_serial=SN0001 -uds_bs=8 -uds_stmin=0
```

The station repository
[hil-test-framework](https://github.com/polagoni-m/hil-test-framework)
builds the firmware exactly this way (`firmware/build_dut.sh`) and runs the
UDS sequence and the download timing below against it.

Last local run (Ubuntu 24.04 in WSL2, Zephyr v4.5.0-7787-g1b0463223f6, SDK 1.0.1):
with nvs-evlog `4ae9ebc` merged in, twister reported **161 of 161 test cases passed** (56 unit, 12 SIL, 1 app
console test, 49 UDS server, 12 UDS over ISO-TP, 31 storage; all on
native_sim) and the `nucleo_g474re` configuration built (135,380 B flash,
46,096 B RAM): [results/tests/twister_summary.md](results/tests/twister_summary.md).
The DBC check passed 9 of 9 tests
([results/tests/dbc_pytest_output.txt](results/tests/dbc_pytest_output.txt)).
Storage details: [results/storage/summary.md](results/storage/summary.md).

## Results (SIL, native_sim)

Source: [`results/metrics.md`](results/metrics.md), generated from
[`results/raw/sil_stdout.txt`](results/raw/sil_stdout.txt) and the per-scenario
logs in [`results/sil/`](results/sil). CI re-runs the scenarios and fails if
any metric drifts from the committed values.

**Speed step 0 -> 120 rpm** (output shaft, current limit 1.5 A, 12 V):

| Controller | Rise 10-90 % | Overshoot | Settling (2 %) | Steady-state error | Current-loop tracking RMS |
|---|---|---|---|---|---|
| PI, no anti-windup (baseline) | 47 ms | 47.3 % | 220 ms | 0.01 % | 110 mA |
| PI + back-calculation anti-windup | 47 ms | 14.9 % | 168 ms | -0.01 % | 43 mA |
| **2-DOF PI (b = 0.5) + back-calculation (default)** | **57 ms** | **0.3 %** | **124 ms** | **0.00 %** | **30 mA** |

![anti-windup baselines](results/plots/antiwindup_baselines.png)

**Design vs simulation** (design model: ideal loops without delays,
quantisation or friction; see `tools/design.py`):

| Response | Metric | Design | SIL |
|---|---|---|---|
| Current step 0 -> 0.8 A, locked rotor | rise 10-90 % | 0.90 ms | 0.70 ms |
| | overshoot | 0.0 % | 1.8 % |
| Speed step 100 -> 110 rpm | rise 10-90 % | 72 ms | 57 ms |
| | overshoot | 0.0 % | 1.7 % |
| Current loop | crossover / phase margin with delays | 389 Hz / 62 deg | |
| Speed loop | crossover / phase margin with delays | 10.1 Hz / 55 deg | |

![design vs simulation](results/plots/design_vs_sim.png)

**Disturbance rejection and protection:**

| Scenario | Result |
|---|---|
| Load step 4.0 mN m at the motor shaft while at 120 rpm | speed dip 6.4 %, back within 2 % after 87 ms |
| Steady-state current tracking (0.8 A, locked rotor) | 0.8 mA RMS error |
| Over-current: open-loop duty 0.6 into a locked rotor | trip 1.1 ms after the command, peak 2.13 A (simulated DRV8871 I_TRIP), current zero 0.3 ms later |
| Stall: 60 rpm command, locked rotor | trip 502 ms after the command (500 ms threshold) |
| Under-voltage 12 V -> 8 V | trip 8 ms after the drop |
| CAN host stops sending | watchdog trip 201 ms after the last frame (200 ms limit), motor coasts to 0 rpm |
| CAN telemetry | 60 TELEM frames in 0.6 s at 100 Hz |

![faults](results/plots/faults.png)

More plots: [`speed_step.png`](results/plots/speed_step.png),
[`load_step.png`](results/plots/load_step.png).

## CAN protocol

Classic CAN 2.0A, 11-bit IDs, 500 kbit/s (the SN65HVD230 transceiver is rated
to 1 Mbit/s), little-endian, node ID `CONFIG_MOTOR_NODE_ID` (default 1). The
ID layout borrows CANopen's "function code + node ID" idea; it is not CANopen.

| Message | ID | DLC | Direction | Rate | Signal | Start bit | Len | Type | Scale | Unit | Range |
|---|---|---|---|---|---|---|---|---|---|---|---|
| CMD | 0x200 + node | 8 | host -> node | >= 10 Hz while active | mode | 0 | 8 | uint | 1 | 0 disabled, 1 speed, 2 current, 3 duty, 4 brake | 0..4 |
| | | | | | flags | 8 | 8 | uint | 1 | bit0 clear faults, others 0 | |
| | | | | | setpoint | 16 | 16 | int | 0.1 rpm / 1 mA / 0.0001 duty | by mode | +-200 rpm, +-1.5 A, +-0.95 |
| | | | | | reserved | 32 | 16 | uint | | must be 0 | |
| | | | | | counter | 48 | 8 | uint | 1 | rolling, must change every frame | |
| | | | | | crc | 56 | 8 | uint | | CRC-8/SAE-J1850 of bytes 0..6 | |
| TELEM | 0x180 + node | 8 | node -> host | 100 Hz | speed | 0 | 16 | int | 0.1 | rpm (output) | |
| | | | | | current | 16 | 16 | int | 0.001 | A (estimated armature) | |
| | | | | | vm | 32 | 16 | uint | 0.001 | V | 0..65.535 |
| | | | | | mode | 48 | 8 | uint | 1 | | |
| | | | | | faults | 56 | 8 | uint | 1 | bit0 OC, 1 stall, 2 UV, 3 OV, 4 timeout, 5 sensor | |
| HEARTBEAT | 0x700 + node | 8 | node -> host | 10 Hz | state | 0 | 8 | uint | 1 | 0 init, 1 ready, 2 running, 3 fault | |
| | | | | | faults | 8 | 8 | uint | 1 | as TELEM | |
| | | | | | uptime | 16 | 32 | uint | 1 | ms | |
| | | | | | cmd_count | 48 | 8 | uint | 1 | accepted commands mod 256 | |
| | | | | | counter | 56 | 8 | uint | 1 | rolling | |

Frames with a bad CRC, wrong DLC, non-zero reserved bits, unknown mode or an
out-of-range setpoint are rejected and counted. A remote command arms a
200 ms watchdog; a repeated rolling counter does not feed it.

## UDS diagnostics and firmware download

A UDS (ISO 14229-1) server over ISO-TP (ISO 15765-2), normal 11-bit
addressing: requests on **0x7E0**, responses on **0x7E8**, frames padded to
8 bytes with 0xCC. The transport is Zephyr's ISO-TP subsystem (`isotp_bind`
/ `isotp_recv_net` / `isotp_send`) on the firmware's CAN controller: the
loopback controller in the Ztest suites, a host SocketCAN interface (vcan)
when the station drives it, FDCAN1 on the NUCLEO build. The server itself
(`lib/uds`) is plain C with a callback interface, unit-tested without
Zephyr's scheduler. Server flow control: BS 8, STmin 0 by default
(`CONFIG_MOTOR_UDS_ISOTP_BS` / `_STMIN`, or `-uds_bs` / `-uds_stmin` on
native_sim); a request may be up to 4095 bytes.

| SID | Service | Supported | Session | Security | NRCs it can return |
|---|---|---|---|---|---|
| 0x10 | DiagnosticSessionControl | 01 default, 02 programming, 03 extended; SPRMIB | all; 02 only from 03 and with the motor idle | - | 0x12, 0x13, 0x22 |
| 0x11 | ECUReset | 01 hard, 03 soft; SPRMIB | all | - | 0x12, 0x13 |
| 0x22 | ReadDataByIdentifier | up to 8 DIDs per request (table below) | all | - | 0x13, 0x14, 0x31 |
| 0x27 | SecurityAccess | 01 requestSeed, 02 sendKey (level 1) | 02, 03 | - | 0x7F, 0x12, 0x13, 0x24, 0x35, 0x36, 0x37 |
| 0x2E | WriteDataByIdentifier | 0x0200 current limit (RAM only) | 02, 03 | unlocked | 0x7F, 0x13, 0x22, 0x31, 0x33 |
| 0x31 | RoutineControl | 0xFF00 erase slot 2 (start), 0x0201 self-test (start, results) | FF00: 02; 0201: 03 | FF00: unlocked | 0x7F, 0x12, 0x13, 0x22, 0x24, 0x31, 0x33, 0x72, 0x78 |
| 0x34 | RequestDownload | DFI 0x00, ALFID 0x44, address = slot 2 start | 02 | unlocked | 0x7F, 0x13, 0x22, 0x31, 0x33, 0x70 |
| 0x36 | TransferData | up to 4000 data bytes per block, repeated block acknowledged | 02 | (download open) | 0x7F, 0x13, 0x24, 0x71, 0x72, 0x73 |
| 0x37 | RequestTransferExit | 4-byte CRC-32 of the image; read back and compared | 02 | (download open) | 0x7F, 0x13, 0x24, 0x72, 0x78 |
| 0x3E | TesterPresent | 00; SPRMIB | all | - | 0x12, 0x13 |
| any other | | | | | 0x11; any request while an erase/verify job runs: 0x21 |

| DID | Data | Format |
|---|---|---|
| 0xF186 | active session | u8 |
| 0xF18C | serial number | ASCII (`CONFIG_MOTOR_UDS_SERIAL`, or `-uds_serial` on native_sim) |
| 0xF195 | firmware version | ASCII |
| 0xF1A0 | slot 2: state (0 unknown, 1 erased, 2 downloading, 3 valid, 4 invalid), length, CRC-32 | u8, u32, u32 |
| 0x0100 | motor speed (output shaft) | i16, 0.1 rpm |
| 0x0101 | bus voltage VM | u16, 1 mV |
| 0x0102 | bus current | i16, 1 mA |
| 0x0103 | latched fault bits, trip count | u8, u16 |
| 0x0200 | speed-loop current limit (read/write, 200-1500 mA) | u16, 1 mA |

Timing and behaviour: P2 50 ms and P2* 5000 ms (announced in the 0x50
response); S3 5 s in the non-default sessions; a long job (erase, the
read-back CRC check) answers 0x78 before its first step and every P2*/2,
and any request during the job gets 0x21. A session change locks security
access, aborts an open download and, in the programming session, disables
the motor and makes the CAN command handler refuse motion commands.

**Security access is a demonstration seed/key, not cryptographic.** The
key is a fixed XOR / rotate / add of the 32-bit seed
(`uds_security_key()` in `lib/uds`), so anyone with this source can compute
it. The seed comes from a xorshift generator seeded by the cycle counter.
Three wrong keys give 0x36 and a 10 s lockout (0x37 until it expires).
An ECUReset does not end the lockout on native_sim, where the reset is
carried out in place; on the NUCLEO build `sys_reboot()` clears it with
the rest of RAM (there is no non-volatile attempt counter).
Real access control would use an asymmetric challenge-response with keys
held in protected storage.

**Download flow** (A/B style: the running image is never touched):
extended session, programming session, SecurityAccess, RoutineControl
0xFF00 (erase slot 2, 0x78 while it runs), RequestDownload, TransferData
blocks with a rolling block sequence counter, RequestTransferExit with the
CRC-32 of the image. The server reads the slot back, computes the CRC-32
and answers 0x77 + CRC on a match, or 0x72 and marks the slot invalid on a
mismatch. Slot 2 is the `slot1_partition` flash area: on native_sim the flash
simulator at 0x00075000, 420 KiB, with a modelled erase time of 20 ms per
4 KiB (the simulated flash has the STM32G4's 2 KiB pages, see below, so
that is 10 ms per page); on the NUCLEO 0x00045000, 166 KiB (the board
default of 230 KiB is shrunk to make room for the event log; 228 KiB is the
board's slot0). There is no bootloader in this repository: nothing swaps to or boots
the downloaded image (see Limitations).

### Results (native_sim, vcan)

From [results/uds/](results/uds/) (copied from the station repository's
run, see [SOURCE.md](results/uds/SOURCE.md)). They were measured on the
UDS firmware before the storage code was merged in. After the merge only a
spot check was run (sequence 14 of 14 steps and 108 of 108 values passed;
download timing within host-load noise of the pre-merge firmware run in
the same session), see
[post_merge_check.md](results/uds/post_merge_check.md). The figures below
are the pre-merge ones:

- **UDS sequence: PASS, 14 of 14 steps, 108 of 108 judged values**, 45.3 s
  ([sequence_summary.json](results/uds/sequence_summary.json),
  [sequence_measurements.csv](results/uds/sequence_measurements.csv)). It
  exercises every service above and the response codes 0x11, 0x12, 0x13,
  0x21, 0x22, 0x24, 0x31, 0x33, 0x35, 0x36, 0x37, 0x70, 0x71, 0x72, 0x73,
  0x78 and 0x7F; S3 measured 5.02 s and the security lockout 10.01 s on the
  firmware clock; a corrupted 64 KiB image (one flipped bit) is rejected
  with 0x72.
- **Download into slot 2** (median of 3, RequestDownload to the
  RequestTransferExit response including the CRC read-back, host wall
  clock on vcan; [throughput.md](results/uds/throughput.md)):

| Image | ISO-TP BS / STmin (server) | Time | Throughput |
|---|---|---|---|
| 64 KiB | 8 / 0 ms (default) | 1.777 s | 36.0 KiB/s |
| 256 KiB | 8 / 0 ms (default) | 6.601 s | 38.8 KiB/s |
| 64 KiB | 32 / 0 ms | 0.497 s | 128.8 KiB/s |
| 256 KiB | 32 / 0 ms | 1.898 s | 134.9 KiB/s |
| 64 KiB | 0 / 0 ms | 0.180 s | 355.0 KiB/s |
| 256 KiB | 0 / 0 ms | 0.700 s (2 of 3 passed) | 365.6 KiB/s |
| 64 KiB | 8 / 1 ms | 11.271 s | 5.7 KiB/s |
| 256 KiB | 8 / 1 ms | 45.233 s | 5.7 KiB/s |
| 64 KiB | 8 / 5 ms | 50.082 s | 1.3 KiB/s |

vcan has no bit timing, so these are software-path numbers (python-can,
can-isotp, Zephyr ISO-TP, flash simulator), not bus numbers: a 500 kbit/s
bus alone would need 2.35 s for the 64 KiB transfer at BS 8 (computed from
the 10,575 frames, 111 bit per frame without stuff bits). With BS 0 the
server cannot pace the sender, and one 256 KiB download lost a frame: the
TransferData request got no response and the firmware counted one ISO-TP
receive error (a consecutive-frame timeout). The BS 8 and BS 32 downloads
all passed. STmin dominates as soon as it is non-zero.

![download throughput](results/uds/throughput.png)

### DBC

[dbc/motor_controller.dbc](dbc/motor_controller.dbc) describes CMD
(0x201, with `Mode` as multiplexer for the three setpoint scalings), TELEM
(0x181), HEARTBEAT (0x701, fault bits as separate signals), the UDS request
/ response IDs (0x7E0 / 0x7E8) and value tables, for node 1 at 500 kbit/s.
[tests/dbc/test_dbc.py](tests/dbc/test_dbc.py) compiles the firmware's
`canproto.c` on the host and, for 500 random plus corner-case frames per
message, decodes C-encoded frames with cantools (values must match, re-encoded
bytes must be identical) and decodes cantools-encoded frames in C. It also
checks IDs, DLCs and scalings against `canproto.h` and the UDS IDs against
`app/Kconfig.motor`. 9 of 9 tests pass.

### Coverage

`tools/coverage.sh` builds the four Ztest images on native_sim with
`CONFIG_COVERAGE` and collects gcov data with lcov
([results/coverage/summary.md](results/coverage/summary.md)); CI uploads the
same report as an artifact.

| Component | Lines | Branches |
|---|---|---|
| `lib/uds` (UDS server) | 98.7 % | 93.9 % |
| `lib/motorctl` (control, protection, CAN packing) | 92.6 % | 84.2 % |
| `app/src/uds_if.c`, `uds_flash.c` (ISO-TP transport, flash backend) | 89.7 % | 59.0 % |
| `lib/evlog` (flash event log) | 94.6 % | 83.5 % |
| `app/src/storage.c`, `evlog_fa.c` (parameter store, event monitor, flash-map binding) | 85.2 % / 85.7 % | 52.4 % / 58.3 % |
| all measured files | 93.6 % | 80.6 % |

**MC/DC is not measured.** gcov branch coverage counts the outcomes of each
compiled branch, not whether every condition independently changes a
decision's outcome; MC/DC (DO-178C level A, ISO 26262 ASIL D unit testing)
would need a tool such as a qualified coverage analyzer. Not in the
numbers: the application threads, CAN interface, HAL and shell
(`main.c`, `motor.c`, `can_if.c`, `hal_sim.c`, `hal_stm32.c`,
`shell_cmds.c`), `uds_app.c` (the ISO-TP suite uses a stub for the DIDs
and routines) and the plant model; the summary lists them. The SIL suite,
which runs the threads, is not instrumented. The low branch figure of
`uds_if.c`, `uds_flash.c`, `storage.c` and `evlog_fa.c` is mostly error
paths of Zephyr API calls (flash, settings and ISO-TP failures) that the
tests do not inject.

## Persistent parameters and event log

**Parameters** (`app/src/storage.c`): node id, current limit, speed-loop
bandwidth and setpoint weight are stored with the Zephyr settings subsystem on
an NVS backend in the `zephyr,settings-partition` (3 x 2 KiB pages). The
stored value is a 24-byte blob: layout version, size, the values and a CRC-32
(NVS checks its entry headers but not the data). At boot a blob with the
wrong size, an unknown version, a bad CRC or a value outside its range is
ignored and the defaults are used; the reason is shown by `motor storage` and
a `params-default` event is logged. A settings partition that holds no valid
NVS (data left by another application) is erased and started empty
(`CONFIG_NVS_INIT_BAD_MEMORY_REGION`) instead of failing every later save.
New values take effect at the next reset; the running control loop is never
reconfigured from flash.

**Event log** (`lib/evlog`, partition `evlog_partition`): boot, fault trip
(with a snapshot of speed, current, VM, mode and state), fault clear and
parameter events. A low-priority thread polls the latched fault bits every
10 ms and writes the fault events; the other flash work (boot events,
parameter saves, `motor log clear`) runs in `main()` at boot or in the shell
thread, and the UDS thread erases and writes slot 2 during a download. The
control threads never touch flash. The log
is a ring of 2 KiB sectors written strictly in address order, each record
programmed once (8 B header, payload, CRC-32, padded to the 8-byte program
unit), so it never re-programs a double-word, which the STM32G4's flash ECC
forbids. A sector header (sequence number, erase count, CRC) is written only
after its erase completed. Mount finds the newest sector by sequence number,
skips records whose CRC fails, and closes a head sector whose last record
header is torn, so the next append starts in a fresh sector.

On native_sim the flash simulator gets the STM32G474 geometry (2 KiB pages,
8-byte program unit) in `app/boards/native_sim.overlay`; on the NUCLEO both
partitions are in flash bank 2 (`app/boards/nucleo_g474re.overlay`).

| native_sim measurement ([`results/storage/summary.md`](results/storage/summary.md)) | Value |
|---|---|
| Storage test cases (event log, power-cut injection, parameters) | 31 / 31 passed |
| Injected power cuts, each followed by a remount and a check that every acknowledged record is readable | 33 cut points in a record program (each with and without a half-programmed byte), 25 in a sector-header program, 5 partial erases, 378 random |
| Event size on flash (16 B payload) / events per 2 KiB sector | 32 B / 63 |
| 10,080 events (10 ring passes): bytes programmed, sector erases | 326,376 B, 159 |
| Erase count spread over the 16 sectors after 10 passes | 10..10 |
| 200 parameter saves: bytes programmed, page erases (settings partition) | 6,480 B, 3 |
| NUCLEO build footprint, storage alone (`nvs-evlog` vs main) | +16,752 B flash, +3,840 B RAM |
| NUCLEO build footprint, this branch vs UDS only (`uds-can`, 120,996 B / 42,256 B) | +14,384 B flash, +3,840 B RAM ([footprint.md](results/tests/footprint.md)) |

**UDS and storage.** The UDS calibration write (0x2E, DID 0x0200) changes
the running current limit in RAM only; it is not stored with the
parameters (persisting it would put an NVS write, possibly with a page
erase, inside the 50 ms P2 window, which needs the response-pending path
and a test first). On the NUCLEO an ECUReset reboots and loads the stored
parameters; on native_sim the reset is done in place and restores the
compiled defaults, not the stored parameters. The security-access attempt
counter is not stored either.

Bugs found by the tests while finishing this feature: a settings partition
with foreign data made every parameter save fail (-EDEADLK); a single bit
error in a stored parameter that stayed within range was loaded as valid (no
data CRC); and an event-log format whose erase failed part-way left the RAM
state pointing at an erased sector, so the next append reported success for
a record that was gone after a reset. Each has a regression test.

## SAE J1939 node

Branch `j1939` adds a J1939 node on the same CAN controller (29-bit
identifiers beside the 11-bit protocol and UDS). Design, PGN and scaling
tables: [docs/j1939.md](docs/j1939.md).

* `lib/j1939`: identifier encode/decode (PDU1/PDU2), DTC and lamp packing
  for DM1/DM2, NAME packing, and a BAM / RTS-CTS transport sender with
  retransmission on CTS, hold, receiver abort and T3/T4 timeouts. No Zephyr
  dependency.
* `app/src/j1939_if.c`: claims SA 0x80, answers requests (Address Claimed,
  DM1, DM2, software and component identification, motor status PGN 65296),
  DM11 clears the latched faults and DM3 the previously active DTCs,
  unsupported destination-specific requests get a NACK. DM1 goes out every
  second and on a change, by BAM when more than one DTC is active; the motor
  status every 100 ms. `motor j1939` shows counters and a timing record on
  the firmware clock (status period, BAM gaps, last T3), which the HIL
  sequence judges directly.

| Fault | SPN | FMI | Lamp |
|---|---|---|---|
| over-current | 520192 (proprietary) | 6 | red stop |
| stall | 520193 (proprietary) | 7 | amber |
| under-voltage / over-voltage | 168 battery potential | 1 / 0 | amber |
| command timeout | 520194 (proprietary) | 9 | amber |
| current-sense fault | 520195 (proprietary) | 13 | amber |

The firmware only sends multi-packet messages; it refuses an incoming RTS
(Connection Abort, reason 2), because nothing it accepts is longer than
8 bytes. BAM packets are sent synchronously and the next one is timed
from when the previous one left the controller: the HIL sequence found
that timing them from the poll time let a packet delayed in the shared
transmit slot leave less than the 50 ms gap before the next one (fixed in
`caa17b1`; `test_bam_gap_from_end_of_slow_send` covers it). An independent
check with an instrumented build then found 15 of 150 gaps still between
49.49 and 50 ms: the reference time was the truncated millisecond uptime.
Since `258b1a6` / `4586ef0` the sender counts the gap and T3/T4 from the
uptime rounded up (`test_bam_gap_at_sub_ms_resolution`,
`test_t3_at_sub_ms_resolution`); the same build then measured 50.50 ms as
the smallest of 150 gaps. A node that lost its address now also answers a
request for Address Claimed with Cannot Claim.
The full receive side, loss and abort injection and the simulated
vehicle ECUs are in the Python station (hil-test-framework, branch `j1939`),
which runs this firmware on native_sim on a vcan bus and judges its J1939
behaviour against written requirements.

| j1939 branch, native_sim ([`results/j1939/`](results/j1939/twister_summary.md)) | Value |
|---|---|
| J1939 Ztest cases (`motorctl.j1939`: codec, transport sender, DTC map) | 25 / 25 passed |
| All twister test cases (unit, UDS, ISO-TP, storage, SIL, app, J1939) | 186 / 186 passed |
| NUCLEO build footprint (build only) | 141,384 B flash, 49,936 B RAM (uds-can-nvs: 135,380 B / 46,096 B) |
| DBC check ([dbc_pytest_output.txt](results/j1939/dbc_pytest_output.txt)) | 9 passed |

## Bluetooth LE (simulated with BabbleSim)

Branch `ble` adds a GATT service to the firmware: a telemetry
characteristic (notify; speed, current, VM, die temperature, faults, mode,
state, sequence and dropped-sample count, 50 Hz by default), four parameter
characteristics (node id, current limit, speed bandwidth, setpoint weight)
and a control point (speed, stop, clear faults, telemetry period), plus the
Device Information Service. Details: [docs/ble.md](docs/ble.md).

* Parameter writes go through `storage_params_valid()` (the same range check
  as `motor param set`) and `storage_params_save()` inside the write
  handler: a write response means the value is in flash; out-of-range
  values get ATT error 0xFF and are not stored.
* **Security Mode 1 Level 4** for every write: LE Secure Connections,
  Passkey Entry (the unit is DisplayOnly with a fixed passkey, the central
  types it), 128-bit key, bonded. Reads and notifications are open. A plain
  link, a Just Works pairing (Level 2) and a failed passkey all get 0x05
  Insufficient Authentication. The fixed passkey is a known weakness (see
  docs/ble.md).
* `app_ble/` builds the firmware for `nrf52_bsim` (Nordic nRF52833 hardware
  models with Zephyr's BLE controller). It reuses `main.c`, the controller,
  the plant model and the storage code from `app/src`; CAN, UDS, J1939 and
  the shell are left out because the board has no CAN controller.
* A second Zephyr image on nrf52_bsim is the tester (central). Both run
  against the BabbleSim 2.4 GHz phy: an ideal channel, a multi-attenuation
  channel with an outage, or bit errors from SNR. Not run on a radio or an
  nRF board, and not checked against BLE qualification.

Results ([results/ble/summary.md](results/ble/summary.md), generated by
`tools/ble_report.py` from `tests/bsim/ble/run_all.sh`):

| BLE, simulated with BabbleSim | Value |
|---|---|
| Simulations / tester checks | 30 / 30 passed, 239 / 239 checks passed |
| Scan start to connected; discovery; LESC passkey pairing + bonding | 68.593 ms; 771.657 ms; 1353.498 ms (Level 4, 16-byte key) |
| Parameter write with flash save (mean / max) | 30.411 / 30.549 ms; values and bond survive a reset, re-encryption 59.928 ms |
| Rejected writes | out of range 0xFF, wrong length 0x0D, without Level 4 0x05 (`params`, `unauth`: 41 + 11 checks) |
| Telemetry 50 Hz at 15 ms interval (1M PHY, MTU 23) | 49.95 Hz, 500 received, 0 missing; latency mean / p99 / max 7.93 / 15.34 / 15.46 ms |
| Telemetry 100 Hz at 15 ms / 50 ms interval | 99.99 / 100.27 Hz, 0 missing; latency p99 15.32 / 47.80 ms |
| Throughput 1M PHY, 27 B LL, MTU 23, 15 ms | 224.0 kbit/s (1399.8 notifications/s) |
| Throughput 1M PHY, 251 B LL, MTU 247, 15 ms | 703.1 kbit/s |
| Throughput 2M PHY, 251 B LL, MTU 247, 15 ms / 30 ms | 1301.2 / 1366.4 kbit/s |
| Link loss 3 s, supervision timeout 1 s | disconnect 0x08 after 995.213 ms, motor coasted (BLE speed command dropped with the link); reconnected 49.214 ms after restore, re-encrypted with the bond in 51.584 ms, first notification 186.166 ms after restore |
| Link loss 3 s, timeout 4 s | link held, speed command kept; 138 samples dropped at source, all accounted for |
| Link loss 6 s, timeout 4 s | disconnect after 3995.213 ms; reconnected 75.246 ms after restore |
| Bit errors (BLE_simple modem) 98 / 99 / 99.5 dB | PER at tester 22.45 / 56.51 / 74.68 %; samples missing 0 / 0 / 115 (all counted as dropped at source); latency p99 30.98 / 138.22 / 620.17 ms |
| Disconnect 0-40 ms after a write request | 6 / 6 stored value is the new one; response seen only at 40 ms |
| Twister ([results/ble/twister_summary.md](results/ble/twister_summary.md)) | 193 / 193 test cases passed (186 before + 7 `ble_codec`), NUCLEO build unchanged at 141,384 B flash / 49,936 B RAM; app_ble and tester build for nrf52_bsim |

![Telemetry over BLE](results/ble/telemetry_speed.png)

```bash
scripts/ble_deps.sh ~/ble-deps                 # once, about 470 MB
source <(scripts/ble_deps.sh --env ~/ble-deps)
west build -b nrf52_bsim app_ble -d build/ble_app -- -DZEPHYR_EXTRA_MODULES="$ZEPHYR_EXTRA_MODULES"
west build -b nrf52_bsim tests/bsim/ble/tester -d build/ble_tester -- -DZEPHYR_EXTRA_MODULES="$ZEPHYR_EXTRA_MODULES"
tests/bsim/ble/run_all.sh && tools/ble_report.py
```

The BabbleSim runs are local only: CI's west manifest fetches only the
STM32 modules, and adding the Nordic modules and a BabbleSim build to every
CI run was not worth it before the scripts are stable. The `ble_codec`
suite is under `tests/`, so the existing CI twister command
(`-T tests -p native_sim`) includes it; CI itself is unchanged.

On nrf52_bsim the kernel tick is 32768 Hz, so the 100 us control timer
runs every 122 us while the plant advances 100 us: motor dynamics there run
at about 0.82 of simulated time (BLE timing is unaffected). CPU time is not
modelled (code runs in zero simulated time).

## NUCLEO-G474RE pin mapping

| Signal | Pin | Arduino | Peripheral |
|---|---|---|---|
| IN1 / IN2 (DRV8871) | PA8 / PA9 | D7 / D8 | TIM1 CH1 / CH2, 20 kHz edge-aligned PWM |
| ISENSE (INA180 via RC) | PA0 | A0 | ADC1_IN1 |
| VM sense (100k/22k divider) | PA1 | A1 | ADC1_IN2 |
| Encoder A / B | PB4 / PB5 | D5 / D4 | TIM3 encoder mode (x4, input filter) |
| CAN RX / TX (to SN65HVD230) | PA11 / PA12 | | FDCAN1, 500 kbit/s |
| Shell / console | PA2 / PA3 | | LPUART1 (ST-LINK VCP), 115200 |

The VM divider is not on dc-motor-driver rev A; it has to be added (or wired
on a breadboard) for the supply-voltage monitoring to work.

## Design decisions and trade-offs

Details and derivations are in [`docs/design.md`](docs/design.md).

- **Portable core, thin board layer.** All control, estimation, protection
  and protocol code is plain C11 with no RTOS calls, so it is unit-tested
  directly and the same source runs in SIL and on the MCU. The Zephyr
  part is threads, locking and drivers.
- **Slow-decay PWM.** IN1 = 1, IN2 = PWM(1 - d) forward (and mirrored for
  reverse) gives an average voltage of d * VM for both current directions,
  which keeps the current-loop plant linear. Fast decay is implemented and
  unit-tested but not used.
- **Current observer instead of a raw reading.** The companion board senses
  *supply* current with a unidirectional amplifier, which reads about
  max(0, d * i) and nothing during regeneration. The firmware estimates the
  armature current with the electrical model and corrects it with the bus
  measurement when that is informative. A direct armature-current sensor on
  the next board revision would remove this dependency on the model.
- **Bandwidths.** Current loop 400 Hz (PI zero cancels R/L, back-EMF
  feed-forward), speed loop 10 Hz; ratio 40. The speed loop is limited by the
  48 CPR encoder: one count per 10 ms window is 2.7 rpm, and the 10-sample
  window adds 5 ms of delay.
- **2-DOF PI and back-calculation.** Large steps saturate the current
  reference; back-calculation cut overshoot from 47 % to 15 %, and setpoint
  weighting (b = 0.5) to 0.3 % without slowing disturbance rejection.
- **Coast as the safe state.** Braking at speed would draw ~4.3 A through the
  bridge, above I_TRIP, and pump energy into VM during an over-voltage event.
- **Current loop in a cooperative thread, not an ISR.** The tick ISR only
  wakes the thread, which keeps the code on portable Zephyr APIs (blocking
  `adc_read`). A hardware-tuned version would trigger the ADC from TIM1 and run
  the loop in the ADC interrupt.
- **Deterministic SIL.** On native_sim the tick ISR advances the plant by
  exactly one period, the ADC noise has a fixed seed, and simulated time runs
  as fast as the host allows. Two local runs produced identical logs, and CI
  re-runs the scenarios and compares the metrics with the committed ones.
- **CAN on native_sim** uses Zephyr's loopback CAN controller: the SIL test
  acts as the host on the same controller and exchanges real frames with the
  firmware's RX filter and telemetry thread through the Zephyr CAN API.

## Limitations

- **Not run on hardware.** The NUCLEO-G474RE backend (PWM, ADC, QDEC, TIM6
  tick, FDCAN) compiles in CI but has never been flashed or tested. Pin
  mapping, ADC timing and the encoder setup are unverified.
- **Plant parameters are nominal assumptions**, not measured or taken from a
  datasheet. Real gearmotors add backlash, cogging, gearbox friction that
  varies with load and temperature, and winding resistance that rises when
  hot.
- **native_sim timing is not MCU timing.** Simulated time stops while code
  runs, so the SIL says nothing about execution time, jitter or overruns on
  the STM32. The NUCLEO build records loop-period jitter and execution time
  (`motor status`) for when hardware is available.
- The plant model averages the PWM (no switching ripple), and the bridge
  model is exact only for slow decay, full on, brake and full coast.
- The SIL uses Zephyr's loopback CAN controller, so bus timing, arbitration,
  error frames and bit timing on FDCAN1 are not exercised. The UDS tests
  use the loopback controller or vcan, which has no bit timing either.
- **UDS scope.** No bootloader: the download writes and verifies slot 2 but
  nothing swaps to or boots that image (MCUboot with a swap or
  direct-XIP mode would be the next step). ECUReset on native_sim resets the
  application state in place (disable, default configuration, clear faults,
  re-initialise the server) instead of restarting the process; the NUCLEO
  build calls `sys_reboot()`. The calibration write is RAM only. Only
  physical addressing (no functional 0x7DF), one security level, no
  ReadDTCInformation / ClearDiagnosticInformation, no CAN FD. The seed/key
  is a demonstration (see above). The 20 ms per 4 KiB erase time on
  native_sim is an assumed figure.
- **Storage is tested on the flash simulator only.** The power cuts are
  injected in software at the simulator's write/erase callbacks; nothing was
  power-cycled on real flash, and erase/program times (and their effect on
  the control loop) were not measured. On the STM32G4 a double-word whose
  program was cut can raise an ECC double-error NMI when read; the log
  would read such a record at mount, and no NMI handler for that case
  exists yet. The NUCLEO layout assumes the factory dual-bank option
  (DBANK = 1, 2 KiB pages).
- Power cuts during a parameter save rely on NVS's own recovery; the tests
  cover corrupted and foreign settings data but do not cut power inside an
  NVS write. The
  parameter tests "reboot" with `storage_init()`, which reloads through the
  NVS instance already mounted (`settings_subsys_init()` mounts once per
  process); one test mounts a second NVS instance on the partition after
  200 saves to check what a reset would find.
- **The power-cut model is simple.** A cut stops programming at a byte
  boundary in address order (optionally leaving one half-programmed byte)
  or leaves a page erased only over a contiguous range, and the result
  reads back the same every time. Marginal cells that read differently on
  each read, a torn 64-bit double-word with a bad ECC code, and a re-program
  over a half-programmed cell that reads 0xFF are not modelled.
- **BLE is simulated only.** BabbleSim models the nRF52 radio and the
  channel; nothing was sent over the air, no nRF board was used, and the
  design was not checked against BLE qualification. The packet-loss runs
  use a simple SNR-based bit-error model. The passkey is fixed per build,
  privacy (resolvable private addresses) is off, and there is no
  allow-list of bonded centrals. A speed command over BLE has no 200 ms
  command timeout as on CAN; the motor coasts when the link drops, i.e.
  only after the supervision timeout the central chose (1-4 s here).
- No Renode test: Renode 1.17.1 ships STM32F0/F1/F4/F7/G0/H7/L0/L1/L5/WBA
  platforms but no STM32G4 platform, and an approximate one was not written.
  Emulation is limited to native_sim.

## Next steps

1. Hardware bring-up on the NUCLEO-G474RE with a DRV8871 breakout (or the
   dc-motor-driver board) and a 25D-class encoder gearmotor: verify PWM and
   encoder with a logic analyzer, calibrate ISENSE against a DMM, measure loop
   timing.
2. Identify R, L, Ke, J and friction from bench data and re-run the SIL with
   measured parameters; compare SIL and bench step responses.
3. Move the current loop to a TIM1-triggered ADC interrupt.
4. Board rev B: bidirectional armature-current sensing and the VM divider.
5. MCUboot as bootloader so that a verified slot-2 image is swapped in (with
   image signing instead of the plain CRC), plus DTC services (0x19 / 0x14).
6. On hardware: power-cycle the board during event-log appends and
   parameter saves, measure page-erase time, and handle flash ECC errors
   (NMI) when reading a torn record.
7. Position loop on top of the speed loop. (Field-oriented control is out of
   scope: this is a brushed DC motor.)

## License

MIT, see [LICENSE](LICENSE).
