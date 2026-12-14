# Design notes

Numbers in this file are either design inputs (stated as such) or come from
`results/metrics.md` / `results/metrics.json`, which `tools/run_sil.sh`
regenerates.

## 1. Plant model (nominal, assumed)

The target motor class is a 12 V, 25 mm brushed gearmotor with a ~47:1
gearbox and a 48 CPR quadrature encoder on the motor shaft (for example the
Pololu 25D HP family). **None of the parameters below were measured, and
they are not copied from a datasheet.** They were chosen to be mutually
consistent and plausible for that class:

| Parameter | Value | How it was chosen |
|---|---|---|
| Winding resistance R | 2.1 Ohm | assumes ~5.6 A stall current at 12 V |
| DRV8871 HS + LS Rds(on) | 0.57 Ohm | in series while driving (dc-motor-driver README) |
| Inductance L | 1.5 mH | typical for this size; electrical time constant L/R = 0.56 ms |
| Ke = Kt | 0.0112 V s/rad = N m/A | ~1020 rad/s (~208 rpm at the output) no-load at 12 V |
| Inertia J (motor side, incl. reflected load) | 1.5e-6 kg m^2 | mechanical time constant J R / (Kt Ke) ~ 32 ms |
| Viscous friction b | 1.2e-6 N m s/rad | with Coulomb friction, ~0.2 A no-load current |
| Coulomb friction | 1.0 mN m (tanh-smoothed) | |
| Gear ratio | 47 | |
| Encoder | 48 counts/rev (x4) on the motor shaft | |

The SIL plant (`sim/plant/`) integrates

    L di/dt = v - (R + Rds) i - Ke w
    J dw/dt = Kt i - b w - Tc tanh(w / 5 rad/s) - T_load

with classic RK4 at a 5 us sub-step (about 1/100 of L/R). It also models:

- **PWM-averaged bridge** with the DRV8871 truth table, slow-decay brake
  phases, and diode freewheeling in coast (current decays to zero and stays
  there). Switching ripple is not simulated.
- **DRV8871 current regulation**: above I_TRIP = 2.13 A the drive phase is
  replaced by brake, as the chip does with R_ILIM = 30.1 kOhm.
- **PWM update latency** of 50 us between a duty write and its effect
  (compare-register preload plus compute time).
- **Sense chain as on the dc-motor-driver board**: supply-side shunt,
  unidirectional 1 V/A amplifier with a 12 mV output offset, 1.6 kHz RC
  filter, 12-bit ADC with 1 LSB RMS Gaussian noise (fixed seed, so runs are
  repeatable); VM through a 100k/22k divider; encoder counted by a timer
  that wraps at 65520 (the STM32 QDEC auto-reload for 48 CPR).

The controller's nominal model uses R = 2.67 Ohm (winding + bridge) and
ignores Coulomb friction, so controller and plant are not identical.

## 2. Bridge drive: slow decay

`lib/motorctl/src/drv8871.c` maps a signed duty d to IN1/IN2:

| Command | IN1 | IN2 | Off-time state |
|---|---|---|---|
| forward, slow decay (default) | 1 | PWM (1 - d) | brake (both low-side FETs on) |
| reverse, slow decay (default) | PWM (1 - abs(d)) | 1 | brake |
| forward, fast decay | PWM d | 0 | coast (Hi-Z, diodes) |
| reverse, fast decay | 0 | PWM abs(d) | coast |
| brake | 1 | 1 | |
| coast | 0 | 0 | |

Slow decay is used because the average terminal voltage is then d * VM for
either current direction, so the current loop sees a linear plant down to
zero current and braking torque is available without a separate mode.
Fast decay sends the current back into the supply every period and enters
discontinuous conduction at light load, which makes voltage vs duty
load-dependent. Both inputs run on TIM1 so their edges stay aligned.

## 3. Current sensing on a supply-side shunt

The dc-motor-driver board puts the 50 mOhm shunt in the VM supply line and
uses a unidirectional INA180. With slow-decay PWM the shunt carries the
armature current only during the drive phase (fraction |d| of the period);
during the brake phase it circulates through the low-side FETs. After the
RC filter the ADC therefore reads about `max(0, d * i)`:

- scaled by the duty (ill-conditioned at small d),
- sign lost,
- zero whenever the motor regenerates (current flowing back into VM).

So the measured value is not the armature current a current loop needs.
`lib/motorctl/src/iobserver.c` estimates it with the electrical model
(exact ZOH discretisation) and corrects the estimate with the bus
measurement whenever that carries information (|d| >= 0.08 and bus current
above 30 mA). The RC filter is part of the observer's output model, and an
integral term estimates a lumped voltage error (resistance or Ke mismatch)
so the estimate has no bias while the measurement is usable. During
regeneration the observer runs open loop on the model.

In SIL the observer error RMS was 12 mA over the 0 -> 120 rpm step (see
`results/metrics.md`). A unit test checks a 20 % resistance mismatch is
corrected to within 2 %. **A next board revision should sense the armature
current directly** (bidirectional amplifier across a shunt in one motor
lead, e.g. INA240, which tolerates the PWM common-mode swing).

## 4. Loop design

Rates: current loop 10 kHz (Ts = 100 us), speed loop 1 kHz, PWM 20 kHz.

**Current loop.** With back-EMF feed-forward (Ke times the estimated speed)
the plant is 1/(L s + R). A PI whose zero cancels the R/L pole,

    kp_i = L wci = 3.77 V/A,   ki_i = R wci = 6710 V/(A s),   wci = 2 pi 400 Hz

gives the open loop wci / s and a first-order closed loop with a 400 Hz
bandwidth. 400 Hz is a compromise with the delays the ideal design ignores:
PWM latency + ZOH (100 us) and the 1.6 kHz RC sense filter. Including them
the phase margin is 62 deg at 389 Hz (`tools/design.py`). The output is the
terminal voltage, divided by the measured VM to get the duty, so supply
variations do not change the loop gain.

**Speed loop.** The current loop is ~40x faster, so it is treated as unity.
Plant Kt / (J s + b) at the motor shaft:

    kp_w = J wcs / Kt = 8.4 mA/(rad/s),   ki_w = kp_w * 0.25 * wcs,   wcs = 2 pi 10 Hz

The PI zero sits a factor 4 below crossover. The main delay is the speed
estimate: with 48 counts per motor revolution, one count in a 10 ms window
corresponds to 2.7 rpm at the output, so the estimate has to average over 10
speed-loop samples, which adds 5 ms of delay. With the window, ZOH and the closed current loop
the phase margin is 55 deg at 10.1 Hz.

**Two-degree-of-freedom PI.** The proportional path acts on b * r - y with
b = 0.5 while the integrator acts on r - y. This removes most of the
overshoot that the PI zero causes for reference steps without changing the
response to load disturbances.

**Anti-windup.** Back-calculation with tracking gain ki/kp in both loops.
The speed loop saturates at the 1.5 A current reference limit for most of a
large step, so windup matters there. The integrator is not clamped to the
output range: with b < 1 (or with feed-forward) its steady-state value can
legitimately lie outside it. Clamping it would leave a steady-state error
whenever b < 1 and the required integrator value exceeds the output limit;
the unit test `pi.test_steady_state_with_weighting_and_saturation_limits`
covers that case (the integrator settles at 2.7 with an output limit of 1.0).

Design vs. SIL (from `results/metrics.md`):

| Response | Metric | Design model | SIL |
|---|---|---|---|
| Current step 0 -> 0.8 A | rise 10-90 % | 0.90 ms | 0.70 ms |
| | overshoot | 0.0 % | 1.8 % |
| Speed step 100 -> 110 rpm | rise 10-90 % | 72 ms | 57 ms |
| | overshoot | 0.0 % | 1.7 % |

The SIL responses are faster with a little overshoot. The design model has
no delays, so it overestimates phase margin, and delays push a loop towards
a faster, less damped response. The speed response also shows steps of
2.7 rpm (one encoder count per window).

## 5. Timing architecture

```
 tick ISR (10 kHz)          ctrl thread (coop prio 1)          speed thread (coop prio 2)
 k_timer / TIM6 update ---> sample ADC (ISENSE, VM)
                            lock; fast step:                     every 10th tick:
                              observer -> faults -> current PI   read encoder
                            unlock; write PWM duties     -----> lock; encoder speed + speed PI; unlock
```

- Both control threads are cooperative, so they never preempt each other;
  shell, CAN and telemetry threads are preemptible and lower priority.
- The portable controller (`mc_ctrl_*`) is called under a spinlock; ADC
  reads (which can block) happen before taking it.
- On native_sim the tick ISR also advances the plant by exactly one period
  and latches the "hardware" samples, so simulated time and control time
  stay locked together regardless of host speed. **native_sim timing says
  nothing about MCU timing**; `CONFIG_MOTOR_LOOP_STATS` (enabled for the
  NUCLEO build) records period jitter and execution time with the DWT
  cycle counter for when the firmware runs on hardware.
- On the STM32 the tick is the TIM6 update interrupt (counter API). A
  hardware-tuned version would trigger the ADC from TIM1 and run the current loop
  in the ADC interrupt; this version stays on portable Zephyr driver APIs.

## 6. Protection

| Fault | Condition | Action |
|---|---|---|
| OVERCURRENT | abs(estimated armature current) > 1.8 A for 5 samples (0.5 ms) | latch, coast |
| STALL | driving, abs(current) > 1.0 A, speed < 3 rpm (output) for 500 ms | latch, coast |
| UNDERVOLTAGE | filtered VM < 9.0 V for 5 ms | latch, coast |
| OVERVOLTAGE | filtered VM > 15.0 V for 5 ms | latch, coast |
| CMD_TIMEOUT | CAN in control and no new command for 200 ms | latch, coast |
| SENSOR | current-sense offset > 100 mV at start-up calibration | latch until recalibrated |

The safe state is **coast** (both inputs low, outputs Hi-Z), not brake:
shorting the winding at full speed would draw Ke w / R ~ 4.3 A, above the
DRV8871 I_TRIP, and braking during an over-voltage event would push more
energy into VM. Faults stay latched until `motor fault clear` (or the CAN
clear flag), and supply faults only clear once VM is back inside the window
by 0.5 V. The software over-current limit (1.8 A) sits below the 2.13 A
hardware I_TRIP, so for slow over-loads the firmware trips first and the
DRV8871 regulation is the backstop. For a fast rise it is the other way
round: in the locked-rotor over-current scenario (duty 0.6) the current
crosses 1.8 A and reaches I_TRIP within about 0.2 ms, before the
5-sample persistence check completes, so the DRV8871 regulation holds the
current at 2.13 A for about 0.2 ms until the firmware trip
(`results/sil/overcurrent.csv`).

The command watchdog only arms for remote (CAN) commands. A CAN frame whose
rolling counter equals the previous one is ignored, so a host that is stuck
re-sending the same frame does not keep the motor running.
