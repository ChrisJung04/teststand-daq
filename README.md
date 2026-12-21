# Test Stand Data Acquisition and Control System

A small-scale version of an engine test stand. An STM32 sensor node samples an IMU on the
test article at 250 Hz and streams CRC-checked telemetry to a Python ground station, which
logs every sample to SQLite, shows live plots, and runs scripted test sequences with
automatic and manual abort. A PC fan stands in for the engine.

Built as my senior capstone project (CSCI 4996A, University of Mississippi, Fall 2026).

## System overview

```mermaid
flowchart LR
    IMU[MPU-6050 IMU] -- I2C 400 kHz --> MCU[STM32F446RE sensor node]
    MCU -- PWM 25 kHz --> FAN[Fan / test article]
    MCU -- gate --> FET[MOSFET kill switch] --> FAN
    FAN -- tach --> MCU
    MCU -- UART 115200, 28-byte packets --> GS[Python ground station]
    GS -- H / P / D / A commands --> MCU
    GS --> DB[(SQLite)]
    GS --> UI[Live dashboard]
```

- **Sensor node** (`firmware/sensor_node`): reads accel, gyro and temperature in one 14-byte
  burst, builds a packet with a sequence number, board time, fan RPM, status bits and a
  CRC16-CCITT, and sends it every 4 ms. Controls the fan through its PWM input and cuts power
  through a MOSFET on abort.
- **Ground station** (`ground_station`): validates every packet, counts lost and corrupt
  packets, stores runs in a normalized SQLite schema, plots live data, and runs YAML test
  sequences against redline limits.

## Safety logic

- **Automatic abort:** a limit (vibration, rotation rate, temperature, fan RPM) must be
  exceeded for 3 samples in a row before the run aborts, so one noisy reading can't stop a test.
- **Manual abort:** Space in the dashboard, at any time.
- **Loss-of-link failsafe:** the ground station sends a heartbeat every 100 ms. If the node
  hears nothing for 500 ms while the fan is powered, it shuts the fan down on its own.
- **Go/no-go:** a test can't start without live telemetry from the board.

## Hardware

| Part | Use |
|---|---|
| NUCLEO-F446RE | Sensor node MCU |
| GY-521 (MPU-6050) | 3-axis accel and gyro, mounted on the fan frame |
| ARCTIC P12 Pro (4-pin PWM) | Test article |
| IRLB8721 MOSFET + 1N5819 diode | Fan power kill switch |
| 12 V supply | Fan power |

| Signal | Pin |
|---|---|
| I2C1 SCL / SDA | PB8 / PB9 |
| Fan PWM (TIM2_CH3, open-drain) | PB10 |
| MOSFET gate | PA9 |
| Fan tach (TIM3 external clock) | PA6 |
| UART to PC (ST-Link virtual COM) | PA2 / PA3 |

## Running it

Firmware: open `firmware/sensor_node` in STM32CubeIDE, build, and flash the Nucleo.

Ground station: see [`ground_station/README.md`](ground_station/README.md) for setup, the full
packet layout, the command set and the sequence file format. Quick start:

```
cd ground_station
python -m venv .venv
.venv\Scripts\activate          # Windows; use source .venv/bin/activate elsewhere
pip install -r requirements.txt
python -m groundstation --simulate   # runs without hardware
pytest                               # 30 automated tests
```

`--inject-drop` and `--inject-corrupt` deliberately drop or corrupt a share of packets to
test the link-health checks.
