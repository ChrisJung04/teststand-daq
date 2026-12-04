# Ground station

Python ground station for the test stand. It reads telemetry from the sensor node over the
ST-Link serial port, checks every packet for corruption and gaps, logs to SQLite, shows live
plots, and runs YAML test sequences with automatic and manual abort.

## Setup (Windows)

```
cd C:\dev\teststand-daq\ground_station
py -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

## Run

```
python -m groundstation                       # auto-detects the Nucleo's COM port
python -m groundstation --port COM5           # or name the port
python -m groundstation --inject-drop 0.05    # drop 5% of packets on purpose
python -m groundstation --inject-corrupt 0.05 # corrupt 5% of packets on purpose
python -m groundstation --simulate            # software sensor node, no hardware
pytest                                        # automated tests
```

Keyboard: Space = abort. In `--simulate`, V injects a vibration spike.

Data is written to `data/teststand.db`. Test sequences live in `sequences/`.

## Data path

serial port -> SerialBridge -> FaultInjector -> UDP 127.0.0.1:47001 -> Receiver -> dashboard / test runner / database logger

## Packet (28 bytes, 250 Hz, 115200 baud)

| Bytes | Field |
|---|---|
| 0-1 | sync 0xA5 0x5A |
| 2-3 | sequence number (uint16 LE) |
| 4-7 | board time in ms (uint32 LE) |
| 8-21 | MPU-6050 registers 0x3B-0x48: accel XYZ, temp, gyro XYZ (int16 BE) |
| 22-23 | fan RPM (uint16 LE) |
| 24 | status: bit0 fan powered, bit1 heartbeat ok, bit2 sensor error, bit3 failsafe tripped |
| 25 | fan PWM duty % |
| 26-27 | CRC16-CCITT over bytes 0-25 (LE) |

## Commands to the sensor node

`H` heartbeat (sent every 100 ms; the node cuts the fan after 500 ms without a command),
`P1`/`P0` fan power, `D<0-100>` PWM duty, `A` abort.

## Sequence file

```yaml
name: throttle_demo
calibrate_s: 2            # fan off, gyro bias and accel baseline measured first
limits:
  vibration_g: 0.4        # |accel magnitude - baseline|
  gyro_dps: 20            # bias-corrected rotation rate magnitude
  temp_c: 60
  rpm_min: 500            # optional: fan not responding (checked 4 s into a powered step)
  rpm_max: 3500           # optional: tach reading above what the fan can physically do
steps:
  - {name: low_power, fan: on, duty: 30, hold_s: 8}
  - {name: spin_down, fan: off, hold_s: 5}
```

A limit must be exceeded for 3 samples in a row (12 ms) before it aborts, so a single noisy
reading can't stop a test.
