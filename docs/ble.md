# Bluetooth LE: Motor Service, security, BabbleSim tests

Everything on this page was simulated with BabbleSim: the firmware and a
tester run as Zephyr images on the `nrf52_bsim` board (Nordic nRF52833
hardware models, Zephyr's own BLE controller and host) and talk through the
BabbleSim 2.4 GHz phy. No radio, no nRF board and no BLE qualification are
involved. Measured numbers are in [results/ble/summary.md](../results/ble/summary.md).

## Build split

| Build | Board | What it contains |
|---|---|---|
| `app/` | `native_sim`, `nucleo_g474re` | the full firmware: controller threads, CAN, UDS/ISO-TP, J1939, storage, shell (unchanged; BLE is off because these boards have no BLE controller) |
| `app_ble/` | `nrf52_bsim` | the same `main.c`, `motor.c`, `hal_sim.c` (plant model), `storage.c`/`evlog_fa.c`, plus `ble_codec.c` and `ble_svc.c` |
| `tests/bsim/ble/tester/` | `nrf52_bsim` | BLE central that runs the test scenarios (one `-testid` each) |
| `tests/ble_codec/` | `native_sim` | Ztest suite for the byte layout and its agreement with the stored ranges |

`app_ble` is a separate application directory rather than a board overlay
of `app/` because `nrf52_bsim` has no CAN controller: CAN, UDS and J1939
(`MOTOR_CAN` and everything that depends on it) drop out, and with them the
shell commands that use them. The modules that matter for BLE are reused
from `app/src` without copies: the parameter store and its range check
(`storage.c`), the controller wrapper (`motor.c`) and the plant backend
(`hal_sim.c`, now allowed on `SOC_SERIES_BSIM_NRF52X`). `main.c` calls
`ble_svc_enable()` before the settings load (so the same load restores the
bonds) and `ble_svc_start()` at the end; both are compiled only with
`CONFIG_MOTOR_BLE`.

Time base on `nrf52_bsim`: the kernel tick is 32768 Hz (RTC), so the
100 us control timer fires every 4 ticks = 122.07 us while the plant still
advances 100 us per tick. The controller and plant stay consistent with
each other (motor dynamics run at 100/122 of the simulated time), but the
motor response times seen over BLE are not comparable with the native_sim
SIL results. Code also runs in zero simulated time on bsim, so CPU load of
the control loop does not compete with the BLE stack here.

## Motor Service

128-bit UUIDs `4d43xxxx-7a2f-4e8b-9c1d-6d6f746f7201`, all fields little-endian
(`app/src/ble_codec.h`).

| Characteristic | xxxx | Properties | Security | Value |
|---|---|---|---|---|
| Telemetry | 0001 | read, notify | open | 19 B: seq u16, sample time u32 [us], speed i16 [0.1 rpm], current i16 [mA], VM u16 [mV], die temperature i16 [0.01 degC], faults u8, mode u8, state u8, dropped u16 |
| Control point | 0002 | write | Level 4 | `01` + i16 speed [0.1 rpm]; `02` stop (coast); `03` clear faults; `04` + u16 telemetry period [ms] (10..1000) |
| CAN node id | 0010 | read, write | read open, write Level 4 | u8, 1..127 |
| Current limit | 0011 | read, write | read open, write Level 4 | u16 [mA], 100..1500 |
| Speed bandwidth | 0012 | read, write | read open, write Level 4 | u16 [0.01 Hz], 200..1500 |
| Setpoint weight | 0013 | read, write | read open, write Level 4 | u16 [0.001], 0..1000 |
| Throughput stream | 0020 | notify | open | u32 sequence + test pattern, ATT_MTU - 3 bytes per notification while subscribed |

Each characteristic has a Characteristic User Description. The Device
Information Service carries manufacturer, model and firmware revision.
A Battery Service was left out: the controller runs from a 12 V bus, not
a battery.

Parameter writes decode the field into a copy of the stored parameters, run
`storage_params_valid()` (the check behind `motor param set`) and save with
`storage_params_save()` (settings + NVS, CRC-protected blob) inside the
write handler, so a write response means the value is in flash. As with the
shell, stored values are applied at the next reset.

ATT errors returned: `0x05` Insufficient Authentication (write on a link
below Level 4), `0x0D` Invalid Attribute Value Length, `0x07` Invalid
Offset, `0xFF` Out of Range (value outside the stored range, speed beyond the controller's
`max_speed_rpm`, telemetry period outside 10..1000 ms), `0x80` unknown control
opcode, `0x81` command rejected by the controller (faults latched or not
calibrated), `0x0E` flash save failed.

Telemetry is a fixed-rate producer (20 ms by default). A sample is never
delayed waiting for a buffer: if four notifications are still queued the
sample is counted in `dropped` and skipped, so the tester can tell link
loss (sequence gap not covered by `dropped`) from back-pressure.
On bsim the sample time stamp is the simulation clock (a runner-side helper,
`app_ble/src/sim_time_runner.c`), which the tester shares, so latency is
measured end to end; on other targets it is the kernel uptime.

## Security

- **Security Mode 1 Level 4** (authenticated LE Secure Connections pairing,
  128-bit key) for every write that changes behaviour: the parameter
  characteristics and the control point (`BT_GATT_PERM_WRITE_AUTHEN |
  BT_GATT_PERM_WRITE_LESC`). Reads and notifications are open (Level 1).
- IO capability DisplayOnly with an application passkey
  (`CONFIG_MOTOR_BLE_PASSKEY`, `app_passkey` callback): the unit has no
  display, so the six-digit passkey is meant to be printed on its label;
  the central enters it (Passkey Entry, which gives MITM protection under
  LE Secure Connections).
- Bonding with `CONFIG_BT_SETTINGS`: keys live in the same NVS partition as
  the parameters, so a bonded central re-encrypts after a reset without the
  passkey.
- A Just Works pairing (encrypted, unauthenticated, Level 2) does not open
  the writes; neither does a failed passkey pairing.

Limits of this scheme, stated plainly: a static passkey can be recovered by
someone who records one pairing (the passkey bits are revealed one by one
in the confirm/random exchange), after which they could pair themselves; a
product would generate a random passkey per unit at production or use
out-of-band pairing (NFC). There is no allow-list of bonded centrals, no
application-level authorization beyond the link security level, privacy
(RPA) is off, and nothing here was checked against BLE qualification
requirements. A speed command over the control point is not periodic, so
the controller's command timeout (armed for CAN commands, which repeat
every 100 ms) is not used for it (`remote = false`). Instead the firmware
coasts the motor when the link drops while a BLE speed command is in
effect: on a disconnect by the central, or when the supervision timeout
expires (1-4 s in the tests, set by the central). The `linkloss_*`
simulations check this. A lost link is therefore only detected after the
supervision timeout, not after 200 ms as on CAN.

## Link settings

| Setting | Firmware (peripheral) | Tester (central) |
|---|---|---|
| Connection interval, latency, supervision timeout | follows the central; announces 15-30 ms, 0, 4 s (PPCP); no automatic update request | per test: 7.5 / 15 / 30 / 50 ms, latency 0, timeout 1 s (4 s in one link-loss run) |
| PHY | follows the central | 1M; 2M when the throughput test asks |
| LL data length | 27 B; raised to 251 B once the central raises its receive length | 27 B; 251 B when the throughput test asks |
| ATT MTU | 247 offered | 23 (no exchange) or 247 |
| Advertising | connectable, 30-60 ms (`BT_LE_ADV_CONN_FAST_1`), Motor Service UUID in the advertising data, name in the scan response | continuous passive scan, 60 ms window / 60 ms interval |
| ACL TX buffers | 10 | - |

## Test scenarios

`tests/bsim/ble/run_all.sh` (one simulation each; every scenario fails on
any failed check):

| Scenario | Channel | What is checked |
|---|---|---|
| `connect_pair` | ideal | connect, discover 4 services / 7 Motor Service characteristics, DIS strings, open telemetry read, LESC passkey pairing to Level 4 with bonding |
| `params` | ideal | defaults, write/read round trip of all four parameters, boundaries accepted, out-of-range values rejected with `0xFF` and not stored, wrong lengths `0x0D`, control-point errors |
| `unauth` | ideal | writes rejected with `0x05` without security, after Just Works (Level 2) and after a wrong passkey; accepted after passkey pairing |
| `persist_a`, `persist_b` | ideal | two simulations sharing both devices' flash images: values and bond survive the reset; re-encryption without the passkey |
| `telemetry_*` | ideal | rate, sequence continuity, latency at 7.5/15/30/50 ms intervals and 20/10 ms periods; 120 rpm speed command over the control point |
| `throughput_*` | ideal | stream throughput for PHY x data length x MTU x interval |
| `write_disc` | ideal | disconnect 0-40 ms after sending a write request; stored value is old or new, an acknowledged write is stored |
| `linkloss_*` | multiatt, 60 dB -> 150 dB -> 60 dB | 3 s outage with 1 s supervision timeout and 6 s outage with 4 s timeout: timeout (reason 0x08), re-advertising, reconnect, re-encryption with the bond, notifications resume, the motor was coasted on the disconnect (a 60 rpm BLE speed command was active); 3 s outage with 4 s timeout: link held, speed command kept, notifications resume, every missing sample counted as dropped by the firmware |
| `loss_att*` | multiatt + BLE_simple modem, 60-99.5 dB | telemetry under bit errors; packet error rate from the phy dumps; every sequence gap must be covered by the firmware's `dropped` count |

The connection setup retries when a new link drops within its first
intervals (0x3E, failed to establish); the loss table reports the attempts.
Link-layer encryption is real AES-CCM in the radio model (BabbleSim's
`libCryptov1`, found through `LD_LIBRARY_PATH` set by `_common.sh`).

"Ideal" is the phy's default (NtNcable channel, Magic modem: no bit
errors). The loss runs use the BLE_simple modem, which derives bit errors
from the SNR; that is a simple statistical model, not a radio measurement.

## Reading the results

- **Disconnect during a write:** in every iteration, including a
  disconnect requested 0 ms after the write, the new value was stored; only
  the 40 ms case saw the write response. The write request had already been
  handed to the link layer and reached the peripheral before the
  termination did, and the peripheral saves before it answers. The central cannot tell
  an applied write from a lost one without reading back, which is what a
  client has to do after any disconnect with a write outstanding.
- **Packet error rate per receiver:** the firmware's receiver mostly sees
  the tester's empty link-layer PDUs, the tester's receiver sees the
  notification PDUs, which are longer, so at the same bit error rate more
  of them fail. Link-layer retransmission hides these errors until the
  retries no longer fit in the connection events: up to 99 dB no sample was
  lost and only the latency grew (at 99 dB the connection took 9 attempts
  to establish); at 99.5 dB the firmware had to drop
  samples (all of them counted, none lost silently).
- **Throughput:** with 27-byte LL payloads and a 23-byte MTU, every
  notification carries 20 bytes, and the interval barely matters (the
  connection event is extended for as long as there is data). The data
  length extension and the 2M PHY are what raise the rate.

## Running it

```bash
scripts/ble_deps.sh ~/ble-deps            # once: Nordic HAL, nRF HW models, TF-PSA-Crypto, BabbleSim
source <(scripts/ble_deps.sh --env ~/ble-deps)
west build -b nrf52_bsim app_ble -d build/ble_app -- -DZEPHYR_EXTRA_MODULES="$ZEPHYR_EXTRA_MODULES"
west build -b nrf52_bsim tests/bsim/ble/tester -d build/ble_tester -- -DZEPHYR_EXTRA_MODULES="$ZEPHYR_EXTRA_MODULES"
tests/bsim/ble/run_all.sh                 # logs in build/ble_logs
python3 tools/ble_report.py               # -> results/ble/
west twister -T tests/ble_codec -p native_sim
```

Requires `gcc-multilib` (32-bit host builds). Not run in CI: the workflow's
west manifest only fetches the STM32 modules, and the BLE build adds about
470 MB of modules plus a BabbleSim build; it is local only for now.
