# motor-controller-firmware

[![CI](https://github.com/polagoni-m/motor-controller-firmware/actions/workflows/ci.yml/badge.svg)](https://github.com/polagoni-m/motor-controller-firmware/actions/workflows/ci.yml)

Zephyr RTOS firmware for cascaded current/speed control of a 12 V brushed DC
gearmotor through a DRV8871 H-bridge, with a CAN command/telemetry protocol, a
fault manager, persistent parameters and a power-loss-tolerant flash event
log, and a software-in-the-loop (SIL) test harness that runs the
real firmware threads against a motor model on `native_sim`.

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
  subgraph app["app/ (Zephyr)"]
    TICK[10 kHz tick ISR] --> CT[ctrl thread<br/>current loop]
    CT -->|every 10th tick| ST[speed thread]
    RX[CAN RX thread] --> CMD[command API]
    SH[shell: motor ...] --> CMD
    TX[telemetry thread<br/>100 Hz + heartbeat]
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
| `tools/` | `run_sil.sh`, `analyze_sil.py` (metrics, plots), `design.py` (gains, margins), `compare_metrics.py` |
| `results/` | Logs (`sil/*.csv`, `raw/sil_stdout.txt`), `metrics.md`, `metrics.json`, plots |
| `docs/design.md` | Plant parameters, decay mode, current sensing, loop design, timing, protection |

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
motor param show          stored parameters (node id, current limit, speed bandwidth, b)
motor param set <node|imax|bw|b> <value>   range-checked, saved, applied at the next reset
motor storage             parameter store and event log status
motor log [n]             last n stored events (default 20)
motor log clear
```

Last local run (Ubuntu 24.04 in WSL2, Zephyr v4.5.0-7787-g1b0463223f6, SDK 1.0.1):
twister reported **100 of 100 test cases passed** (56 unit, 12 SIL, 31 storage,
1 app console test on native_sim) and the `nucleo_g474re` configuration built
(119,696 B flash, 28,928 B RAM). Details:
[`results/storage/summary.md`](results/storage/summary.md).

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
thread. The control threads never touch flash. The log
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
| NUCLEO build footprint vs main | +16,752 B flash, +3,840 B RAM |

Bugs found by the tests while finishing this feature: a settings partition
with foreign data made every parameter save fail (-EDEADLK); a single bit
error in a stored parameter that stayed within range was loaded as valid (no
data CRC); and an event-log format whose erase failed part-way left the RAM
state pointing at an erased sector, so the next append reported success for
a record that was gone after a reset. Each has a regression test.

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
  `adc_read`). A production version would trigger the ADC from TIM1 and run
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
  error frames and bit timing on FDCAN1 are not exercised.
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
5. On hardware: power-cycle the board during event-log appends and
   parameter saves, measure page-erase time, and handle flash ECC errors
   (NMI) when reading a torn record.
6. Position loop on top of the speed loop. (Field-oriented control is out of
   scope: this is a brushed DC motor.)

## License

MIT, see [LICENSE](LICENSE).
