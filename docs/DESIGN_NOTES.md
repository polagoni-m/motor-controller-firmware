# Design notes

These notes summarise the firmware structure, the formulas the code implements, the main design choices and
where each headline number comes from. The derivations, plant parameter table, timing diagram and protection
table are in [`docs/design.md`](design.md); the CAN message layout and pin mapping are in the
[README](../README.md).

## What it does

Zephyr RTOS firmware for cascaded current and speed control of a 12 V brushed DC gearmotor through a DRV8871
H-bridge, with a CAN command/telemetry protocol, a shell, and a latched fault manager. The control, estimation,
protection and protocol code is a portable C11 library; a thin board layer connects it either to a simulated
motor on Zephyr's `native_sim` or to STM32G474 peripherals on the NUCLEO-G474RE. All closed-loop results come from
software-in-the-loop (SIL) runs on `native_sim`, where the firmware threads drive an RK4 motor, bridge and
sense-chain model with nominal, assumed parameters. The `nucleo_g474re` target is compiled (102,944 B flash,
25,088 B RAM) but has not been flashed or run on the board, so pin mapping, ADC timing and encoder setup are
unverified.

## How it works

```mermaid
flowchart LR
    subgraph app["app/ (Zephyr threads)"]
        TICK[10 kHz tick] --> CT[ctrl thread<br/>current loop]
        CT -- every 10th tick --> ST[speed thread]
        RX[CAN RX thread] --> CMD[command API]
        SH[shell] --> CMD
        TX[telemetry thread<br/>100 Hz + heartbeat]
    end
    subgraph lib["lib/motorctl (portable C11)"]
        IS[isense.c] --> OBS[iobserver.c]
        ENC[encoder.c] --> SPI[pi.c<br/>speed PI]
        SPI -- i_ref --> CPI[pi.c<br/>current PI + back-EMF FF]
        OBS --> CPI
        OBS --> FLT[fault.c]
        CPI -- duty --> MAP[drv8871.c]
        FLT -- coast --> MAP
        CAN[canproto.c]
        CTRL[ctrl.c ties these together]
    end
    subgraph hal["board backend"]
        SIM[hal_sim.c + sim/plant<br/>native_sim]
        STM[hal_stm32.c<br/>nucleo_g474re, build only]
    end
    CT --- CTRL
    ST --- CTRL
    RX --- CAN
    app --- hal
    SIM --> LOG[tests/sil -> results/raw/sil_stdout.txt]
    LOG --> AN[tools/analyze_sil.py] --> RES[results/metrics.md, metrics.json,<br/>results/sil/*.csv, plots]
```

Stages:

1. **Portable core.** [`lib/motorctl/src/ctrl.c`](../lib/motorctl/src/ctrl.c) computes the gains, runs the fast
   step (observer, faults, current PI, duty) and the slow step (encoder speed, speed PI). It calls
   [`pi.c`](../lib/motorctl/src/pi.c), [`iobserver.c`](../lib/motorctl/src/iobserver.c),
   [`isense.c`](../lib/motorctl/src/isense.c), [`encoder.c`](../lib/motorctl/src/encoder.c),
   [`fault.c`](../lib/motorctl/src/fault.c) and [`drv8871.c`](../lib/motorctl/src/drv8871.c);
   [`canproto.c`](../lib/motorctl/src/canproto.c) encodes and validates frames. None of it calls the RTOS.
2. **Application.** [`app/src/motor.c`](../app/src/motor.c) runs the cooperative control threads under a
   spinlock; [`app/src/can_if.c`](../app/src/can_if.c) handles CAN RX, the command watchdog and telemetry;
   [`app/src/shell_cmds.c`](../app/src/shell_cmds.c) adds the `motor ...` shell commands.
3. **Board layer.** [`app/src/hal_sim.c`](../app/src/hal_sim.c) advances the plant in
   [`sim/plant/src/dc_motor.c`](../sim/plant/src/dc_motor.c) by exactly one tick per ISR and uses Zephyr's
   loopback CAN controller. [`app/src/hal_stm32.c`](../app/src/hal_stm32.c) and
   [`nucleo_g474re.overlay`](../app/boards/nucleo_g474re.overlay) map TIM1 PWM, ADC1, TIM3 QDEC, TIM6 and FDCAN1.
4. **Tests.** [`tests/unit/`](../tests/unit/) holds 56 Ztest cases for the library and plant;
   [`tests/sil/`](../tests/sil/) holds 12 closed-loop scenarios on `native_sim`; the app adds 1 console test.
5. **Analysis.** [`tools/run_sil.sh`](../tools/run_sil.sh) runs the SIL build and
   [`tools/analyze_sil.py`](../tools/analyze_sil.py) extracts the metrics, CSVs and plots.
   [`tools/design.py`](../tools/design.py) computes the design-model margins and step responses;
   [`tools/compare_metrics.py`](../tools/compare_metrics.py) lets CI fail when a re-run drifts from the committed
   metrics.

## Key equations

**Plant** ([`sim/plant/src/dc_motor.c`](../sim/plant/src/dc_motor.c), `deriv`, integrated with classic RK4 at a
5 µs sub-step):

$$L\frac{di}{dt} = v - (R + R_{ds})\,i - K_e\omega, \qquad J\frac{d\omega}{dt} = K_t i - b\omega - T_c\tanh(\omega/\omega_s) - T_{load}$$

$R$ winding resistance, $R_{ds}$ bridge on-resistance, $K_e = K_t$ motor constant, $J$ inertia, $b$ viscous and
$T_c$ Coulomb friction (tanh-smoothed with $\omega_s$), $T_{load}$ load torque.

**Loop gains** ([`lib/motorctl/src/ctrl.c`](../lib/motorctl/src/ctrl.c), gain computation). The current PI zero
cancels the $R/L$ pole; the speed loop treats the current loop as unity:

$$k_{p,i} = L\,\omega_{ci}, \quad k_{i,i} = R\,\omega_{ci}; \qquad k_{p,\omega} = \frac{J\,\omega_{cs}}{K_t}, \quad k_{i,\omega} = k_{p,\omega}\cdot r_z\cdot\omega_{cs}$$

with $\omega_{ci} = 2\pi\cdot 400$ Hz, $\omega_{cs} = 2\pi\cdot 10$ Hz and $r_z = 0.25$ (PI zero a factor 4 below
crossover, `speed_zero_ratio`). The current-loop output is a terminal voltage with back-EMF feed-forward
$K_e\hat\omega$, divided by the filtered bus voltage to give the duty, so supply changes do not change the loop gain.

**2-DOF PI with back-calculation** ([`lib/motorctl/src/pi.c`](../lib/motorctl/src/pi.c), `mc_pi_step`):

$$v = k_p(b\,r - y) + x_I + u_{ff}, \qquad u = \mathrm{sat}(v), \qquad x_I \leftarrow x_I + T_s\big(k_i(r - y) + k_{aw}(u - v)\big)$$

$b$ setpoint weight (0.5 in the speed loop), $x_I$ integrator state, $k_{aw} = k_i/k_p$ by default
(`mc_pi_init`). The integrator is deliberately not clamped to the output range.

**Armature-current observer** ([`lib/motorctl/src/iobserver.c`](../lib/motorctl/src/iobserver.c),
`mc_iobs_update`). Exact zero-order-hold step of the electrical model, then a bus-current output model:

$$\hat i_{k+1} = a_e\hat i_k + (1 - a_e)\frac{v - K_e\omega - \hat v_d}{R}, \quad a_e = e^{-RT_s/L}; \qquad \hat y_{k+1} = a_f\hat y_k + (1 - a_f)\max(0, d\,\hat i), \quad a_f = e^{-T_s/\tau_f}$$

When $|d| \ge 0.08$ and the bus current is informative, the innovation $e = i_{bus} - \hat y$ corrects
$\hat y \mathrel{+}= g\,e$, $\hat i \mathrel{+}= g\,e/d$ and the lumped voltage error $\hat v_d \mathrel{-}= g_d\,e/d$.

**Encoder speed** ([`lib/motorctl/src/encoder.c`](../lib/motorctl/src/encoder.c)), a moving window over the last
$n$ speed-loop samples:

$$\hat\omega = \frac{\Delta\text{count}}{\text{CPR}}\cdot\frac{2\pi}{n\,T_s}$$

**Frame check** ([`lib/motorctl/src/canproto.c`](../lib/motorctl/src/canproto.c), `mc_crc8_j1850`): CRC-8/SAE-J1850,
polynomial 0x1D, initial value 0xFF, final XOR 0xFF, over bytes 0-6.

## Design choices

- **Portable C11 core over RTOS-coupled control code**, so the same source is unit-tested directly, runs in SIL
  and compiles for the STM32; the Zephyr part is only threads, locking and drivers.
- **Slow-decay PWM over fast decay**, because the average terminal voltage is then $d\cdot V_M$ for either current
  direction and the current-loop plant stays linear down to zero current. Fast decay is implemented and
  unit-tested but not used.
- **An armature-current observer over the raw ADC reading**, because the companion board senses supply current
  with a unidirectional amplifier, which reads about $\max(0, d\,i)$ and nothing during regeneration.
- **2-DOF PI plus back-calculation over plain PI**, because large speed steps saturate the 1.5 A current
  reference: back-calculation cut overshoot from 47.3 % to 14.9 %, and setpoint weighting to 0.3 %.
- **Coast as the safe state, not brake**, because shorting the winding at speed would draw about 4.3 A, above the
  DRV8871 I_TRIP, and braking during over-voltage would push more energy into VM.
- **Current loop in a cooperative thread woken by the tick, not in an ISR**, to stay on portable Zephyr APIs
  (blocking `adc_read`). Triggering the ADC from TIM1 and running the loop in the ADC interrupt is listed as a
  next step.
- **Deterministic SIL over free-running simulation**: the tick ISR advances the plant by exactly one period and the
  ADC noise has a fixed seed, so CI can re-run the scenarios and compare metrics with the committed values.
- **Speed bandwidth of 10 Hz**, set by the 48 CPR encoder: one count per 10 ms window is 2.7 rpm at the output, so
  the estimate averages 10 samples, which adds 5 ms of delay.

## Limits and assumptions

- All closed-loop numbers are from `native_sim`. The NUCLEO-G474RE build compiles (twister marks it build-only) but
  has never been flashed; nothing in this repository was measured on a motor.
- Plant parameters are nominal assumptions for a 25 mm, 47:1 gearmotor class, not measured or taken from a
  datasheet. No backlash, cogging, temperature-dependent resistance or load-dependent gearbox friction.
- `native_sim` time stops while code runs, so the SIL says nothing about execution time, jitter or overruns on the
  MCU. The NUCLEO build enables loop statistics for when it is run on the board.
- The plant averages the PWM (no switching ripple); the bridge model is exact only for slow decay, full on, brake
  and full coast.
- CAN uses Zephyr's loopback controller, so bus timing, arbitration, error frames and FDCAN bit timing are not
  exercised.
- No Renode test: Renode 1.17.1 has no STM32G4 platform.
- The design model in `tools/design.py` has no delays, quantisation or friction, so its step responses differ from
  the SIL (e.g. 0.90 ms vs 0.70 ms current rise).

## Where the numbers come from

| Headline result | Producer | Output file |
|---|---|---|
| 69 of 69 test cases passed (56 unit, 12 SIL, 1 app console, `native_sim`) | `west twister` | [`results/firmware/twister_summary.txt`](../results/firmware/twister_summary.txt), [`twister.json`](../results/firmware/twister.json) |
| `nucleo_g474re` build: 102,944 B flash, 25,088 B RAM | `west build -b nucleo_g474re` | [`results/firmware/nucleo_g474re_build.txt`](../results/firmware/nucleo_g474re_build.txt) |
| Speed step 0 to 120 rpm: overshoot 47.3 / 14.9 / 0.3 %, settling 220 / 168 / 124 ms | `tests/sil` + `tools/analyze_sil.py` | [`results/metrics.md`](../results/metrics.md), [`results/metrics.json`](../results/metrics.json) |
| Current loop 389 Hz / 62 deg, speed loop 10.1 Hz / 55 deg (with delays) | `tools/design.py` | [`results/metrics.md`](../results/metrics.md) |
| Design vs SIL rise times (0.90 / 0.70 ms current, 72 / 57 ms speed) | `tools/design.py`, `tools/analyze_sil.py` | [`results/metrics.md`](../results/metrics.md) |
| Load step: 6.4 % dip, back within 2 % after 87 ms | `tests/sil` | [`results/sil/load_step.csv`](../results/sil/load_step.csv), `metrics.md` |
| Over-current trip 1.1 ms, peak 2.13 A | `tests/sil` | [`results/sil/overcurrent.csv`](../results/sil/overcurrent.csv), `metrics.md` |
| Stall trip 502 ms; under-voltage trip 8 ms | `tests/sil` | [`results/sil/stall.csv`](../results/sil/stall.csv), [`results/sil/undervoltage.csv`](../results/sil/undervoltage.csv) |
| CAN watchdog trip 201 ms; 60 TELEM frames in 0.6 s | `tests/sil` | [`results/sil/can_timeout.csv`](../results/sil/can_timeout.csv), `metrics.md` |
| Raw SIL console output | `tools/run_sil.sh` | [`results/raw/sil_stdout.txt`](../results/raw/sil_stdout.txt) |

CI ([`.github/workflows/ci.yml`](../.github/workflows/ci.yml)) runs twister on `native_sim` plus the
`nucleo_g474re` build, re-runs the SIL scenarios and compares the new `metrics.json` with the committed one.
