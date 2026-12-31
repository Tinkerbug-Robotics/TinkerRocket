# TinkerRocket

An open source hardware and software full featured flight computer with out of the box functionality and room to tinker. The flight computer, base station, and companion iOS or Android app provide out of the box dual deploy and GNSS tracking with plenty of extra bells and whistles to support all your rocketry needs.

| | |
|---|---|
| **High-Rate Logging** | Full sensor suite data logging, with the IMU at app-settable rates up to 7,680 Hz. |
| **Remote Power Switch** | Use the built-in wireless switch to keep the flight computer, which fires the pyro channels, switched off while you install the computer and close up the rocket. Power it up on the pad using the phone app over Bluetooth. |
| **Four Pyro Channels** | Continuity monitoring and app configurable triggers on every channel. On the Tinker-Mantis they are fully isolated (low and high switched); the Beetle's four outputs share a common return. |
| **Camera Control** (Tinker-Mantis) | Control a RunCam Split 4 or 'naked' GoPro, start or stop recording from the flight line before take off. Monitor current usage in the app to ensure everything is recording before you launch. |
| **Active Control** (Tinker-Mantis) | One to four servos for roll control or flight stabilization. |
| **Modular Radio** (Tinker-Mantis) | Swappable daughter board for the LoRa radio, shipping with a 22 dBm 900 MHz radio supporting flights up to 30,000 ft. Swap it out for an even higher power radio that communicates over UART. The Beetle and Tinker-Base carry the same 22 dBm 900 MHz LoRa radio on board. |
| **Modular GNSS** (Tinker-Mantis) | Swappable GNSS daughter board. Start with the u-blox SAM-M10Q module with 18 Hz updates and multiple constellation support. Swap for another GNSS module to meet specific flight requirements. |
| **Dual-Band GNSS** (Beetle) | A SkyTraq PX100 L1 + L5 receiver on the board, with a stacked patch antenna. The flight computer navigates on the receiver's raw measurements, which arrive at 10 Hz per satellite. |
| **Voice Callouts** | Altitude, apogee, max speed and descent rate spoken aloud during the flight. The callouts follow the base station, so they carry on after the rocket is out of Bluetooth range. |

<!-- TODO: add a hero photo, then restore this:
![TinkerRocket](docs/images/rocket_hero.jpg) -->

## Products

| Product | What it is | Board files | Firmware |
|---|---|---|---|
| **Tinker-Mantis** | The full-size flight computer: ESP32-P4 flight computer and ESP32-S3 out computer on one board, with a swappable [LoRa daughterboard](hardware/lora-daughterboard/) and [GNSS carrier](hardware/gnss-sam10m8-18mm-hv/) | [`hardware/tinker-mantis/`](hardware/tinker-mantis/) | `flight_computer` + `out_computer` (V9/V10), `radio_board` on the LoRa daughterboard |
| **Beetle** | A reduced-capability flight computer: two ESP32-S3s, LoRa and GNSS on board | [`hardware/tinker-beetle/`](hardware/tinker-beetle/) | `flight_computer` + `out_computer` (M2) |
| **Tinker-Base** | The ground station for both, with its LoRa radio on board | [`hardware/tinker-base/`](hardware/tinker-base/) | `base_station` |

Firmware for each is released together on `fw-v*` tags; which build belongs to
which product is in
[`tinkerrocket-idf/projects/README.md`](tinkerrocket-idf/projects/README.md).
Boards that are no longer offered are kept, separately, under
[`hardware/legacy/`](hardware/legacy/); their firmware maps stay in the
projects, under each project's `main/board/legacy/`.

## Overview

The system comprises three physical cooperating components:

| Component | Hardware | Role |
|-----------|----------|------|
| **Rocket Computer** — Tinker-Mantis or Beetle<br/>([Flight Computer](docs/architecture/flight-computer.md) & [Out Computer](docs/architecture/out-computer.md)) | ESP32-P4 & ESP32-S3 (Beetle: two ESP32-S3s) | Power switch, flight control, sensor fusion, data logging, LoRa transmitter, BLE ground link |
| **[Base Station](docs/architecture/base-station.md)** — Tinker-Base | ESP32-S3 | LoRa receiver, BLE ground link, LoRa data logging |
| **[iOS App](docs/architecture/ios-app.md)** and Android app | iPhone · [App Store](https://apps.apple.com/app/id6782041169); Android in [`TinkerRocketAndroid/`](TinkerRocketAndroid/) | Real-time flight data dashboard, flight and LoRa data storage, rocket and downlink configuration. Store and dev editions: [docs/app-editions.md](docs/app-editions.md) |

On the Tinker-Mantis, the onboard computer has both the ESP32-P4 main processor with two cores running at 400 MHz for sensor intake, flight processing, and controls. An ESP32-S3 serves as the BlueTooth Low Energy (BLE) radio as well as high speed data logger and LoRa radio control. To support flight stabilization and control functions, the onboard flight computer runs a 15-state Extended Kalman Filter fusing IMU, barometer, magnetometer, and GNSS data at 500 Hz. Optional roll control or flight stabilization commands 1-4 fin-tab servos through cascaded PID controllers with velocity-based gain scheduling. There are four fully programmable pyro channels. There is also an interface to power and control an on board camera, with RunCam Split4 and GoPro support currently implemented.

The Beetle splits the same work across two ESP32-S3s. Its out computer runs Bluetooth, the LoRa radio and the flight log; its flight computer runs the IMU, barometer and magnetometer, the four pyro channels, and a navigation filter on the raw measurements of its on-board SkyTraq PX100 L1 + L5 receiver. It has no servo outputs, camera port or expansion connector.

On plugging in a battery only the out computer (an ESP32-S3) powers up. On the Tinker-Mantis it draws only 1 milli-amp and can stay in this configuration for days on a typical battery, allowing you to close up the rocket without the need for a physical switch at the pad for many uses. Pyro charges are controlled by the flight computer (the ESP32-P4 on the Mantis, the second ESP32-S3 on the Beetle), which remains un-powered on boot of the out computer, providing a level of safety beyond what a single processor switch can provide. Physical switches and/or shunts for air starts and pyro charges are still possible and prudent in many scenarios, so follow all safety regulations and best practices. Power up the main processor using the app before leaving the pad over the BlueTooth connection and control powering up the camera remotely from the base station over LoRa to maximize battery life and reduce camera run time. Control data recording remotely from the base station over LoRa as well, or allow flight data recording to start at launch and end at landing automatically.

The base station fits easily in your hand or pocket and can run for hours on a single rechargeable 18650 cell, which charges over USB-C. The base station relays data sent over LoRa from the flight computer to a nearby phone, giving the user a realtime view of telemetry data prior to launch, as well as telemetry and tracking data post launch, and it logs every packet it receives to its own flash. Use your phone's speakers to call out altitude, apogee, max speed, and descent rate during the flight and to locate the rocket via an arrow that points towards the rocket and/or a map view of where the rocket landed.

Finally, manage the flight data intuitively by uploading from the flight computer to your phone and then sharing that data using email, text, AirDrop, or anything else your phone can share to.

## Data Analysis

**[Analyze a flight in your browser →](https://flights.tinkerbugrobotics.com/)**

Drop a flight log in and get a report back: the trajectory in 3D on satellite
imagery, then altitude, velocity and acceleration, roll control, how apogee was
detected and by which sensor, stability, deployment and descent rates, the radio
link, and a panel that will plot any of the ~84 logged channels against time or
against each other.

The analysis runs on your machine: the log is uploaded only if you sign in and
save the flight to your TinkerRocket account, or publish it. The page runs this repository's own
`flight_report` Python package in the browser through
[Pyodide](https://pyodide.org) — the same code the CLI runs, so a report
generated on the site and one generated locally are the same report. There is a
sample flight on the page if you want to see the output before you fly.

For the command line, and for what each section is measuring:
**[Data_Analysis/](Data_Analysis/)** and
**[Data_Analysis/webtool/](Data_Analysis/webtool/README.md)**.

```bash
python3 -m Data_Analysis.flight_report run path/to/flight_20260705_174532.bin
```

## Architecture

```mermaid
flowchart TB
    subgraph SENSORS["Sensors"]
        direction LR
        S1["IMU<br/>1 / 2 / 4 kHz"]
        S2["Barometer<br/>500 Hz"]
        S3["Magnetometer<br/>100 Hz"]
        S4["GNSS<br/>18 Hz"]
    end

    subgraph ROCKET["Rocket Computer"]
        direction LR
        subgraph FC["<b>Flight Computer</b> — ESP32-P4"]
            direction TB
            EKF["Sensor Fusion · 15-State EKF<br/>500 Hz"]
            CTRL["Flight Control<br/>1 kHz"]
            EKF --> CTRL
        end
        OUT["1–4 Fin Servos<br/>4 Pyro Channels<br/>Camera Control"]
        subgraph OC["<b>Out Computer</b> — ESP32-S3"]
            direction TB
            LOG["Flight Log to Flash Memory"]
            RAD["LoRa TX · BLE GATT"]
        end
        CTRL --> OUT
        FC <==>|"I2S Telemetry &rarr;<br/>&larr; I2C Commands"| OC
    end

    subgraph BS["<b>Base Station</b> — ESP32-S3"]
        direction TB
        RX["LoRa RX"]
        BSLOG["CSV Log to Flash"]
        RX --> BSLOG
    end

    APP["<b>iOS App</b><br/>Dashboard · Logs · Config"]

    SENSORS --> FC
    RAD -->|"LoRa 915 MHz · 2 Hz"| RX
    RAD -->|"BLE · Pad"| APP
    RX -->|"BLE · Flight"| APP
```

The diagram shows the Tinker-Mantis. On the Beetle the flight computer is an
ESP32-S3, the magnetometer runs at 200 Hz and the GNSS raw measurements at 10 Hz per satellite, and there are no servo or
camera outputs.

## Documentation

This README covers what the system is and how to build it. For how each part actually
works — task model, data paths, state machines, and the decisions that aren't visible
from reading the code — see **[docs/architecture/](docs/architecture/README.md)**:

| Page | Covers |
|------|--------|
| [Flight Computer](docs/architecture/flight-computer.md) | ESP32-P4 — two-core task model, the 1 kHz loop, flight states, estimation gates, roll vs flight stabilization, pyro |
| [Out Computer](docs/architecture/out-computer.md) | ESP32-S3 — the two power states, telemetry ingest, flight log, radios, BLE dispatch |
| [Base Station](docs/architecture/base-station.md) | ESP32-S3 — link recovery, the multi-rocket tracker, host-tested policy headers |
| [iOS App](docs/architecture/ios-app.md) | SwiftUI — fleet/roster model, transport, settings sync, offline maps |
| [Protocols](docs/architecture/protocols.md) | the four links, why each is shaped that way, and how to add to the wire safely |

Each page ends with a **Gotchas** section carrying the details that have cost bench time.

Two references are generated from source and re-checked in CI, so they cannot drift:

- **[Protocol reference](docs/architecture/generated/protocol-reference.md)** — message
  types, struct sizes, both BLE command spaces, flags, LoRa constants
- **[Section maps](docs/architecture/generated/)** — a navigable index of each firmware's
  `main.cpp` (they are 5,000–7,500 lines each), plus a module map for the iOS app

## Hardware

### Sensors

**Tinker-Mantis (V10)**

| Sensor | Type | Interface | Rate | Range |
|--------|------|-----------|------|-------|
| **ISM6HG256** | 6-axis IMU | SPI @ 10 MHz | 960 / 1920 / 3840 / 7680 Hz | Low-g: +/-16g, High-g: +/-256g, Gyro: +/-4000 dps |
| **BMP581** | Barometer | SPI | 500 Hz | 300-1250 hPa |
| **QMC5883P** | Magnetometer | I2C | 100 Hz | +/-8 Gauss |
| **u-blox M10** | GNSS | UART 115200 | 18 Hz | GPS/GLONASS/Galileo/BeiDou |
| **INA230** | Power monitor | I2C | 10 Hz | Voltage, current, SOC |

The V9 carries a BMP585 barometer and an IIS2MDC magnetometer (I2C, 100 Hz, +/-50 Gauss)
in those slots; the same drivers read either part.

**Beetle (V2)**

| Sensor | Type | Interface | Rate | Range |
|--------|------|-----------|------|-------|
| **ISM6HG256** | 6-axis IMU | SPI, read from its FIFO | 960 / 1920 / 3840 / 7680 Hz | Low-g: +/-16g, High-g: +/-256g, Gyro: +/-4000 dps |
| **BMP581** | Barometer | SPI | 500 Hz | 300-1250 hPa |
| **MMC5983MA** | Magnetometer | SPI | 200 Hz | +/-8 Gauss |
| **SkyTraq PX100** | GNSS, L1 + L5 | UART | 10 Hz per satellite, raw measurements | Patch antenna on the board |
| **INA230** | Power monitor | I2C (out computer) | as on the Mantis | Voltage, current |

**IMU logging rate is settable from the app** — "4k Dynamic" (the default: 3840 Hz from
the pad through boost and coast, then 960 Hz once the recovery deploys), "8k Dynamic"
(the same with 7680 Hz), or a fixed 1k, 2k, 4k or 8k, which land on the sensor's own
output rates of 960, 1920, 3840 and 7680 Hz. The 8k rates need a board whose flight
computer reads the IMU from its FIFO: the Beetle, and the Tinker-Mantis V9 and V10
(7680 Hz has been benched on a V9, not yet on a V10). The app offers them only where
the rocket reports it can fly them.

### Radios

| Radio | Protocol | Frequency | Data Rate | Purpose |
|-------|----------|-----------|-----------|---------|
| **LLCC68** | LoRa | 915 MHz | 2 Hz | Rocket-to-ground telemetry |
| **NimBLE** | BLE 5.0 | 2.4 GHz | ~10 Hz | Ground-to-app telemetry |

### Control

The servo outputs, camera control and expansion connector are on the Tinker-Mantis. The
Beetle has the four pyro channels only, on a 5-position push-in terminal block (four
outputs and a common return).

- **12 GPIO pins** from the ESP32-P4 flight computer exposed. Library included for roll
  control using 1-4 servos (e.g. fin tabs). Configuration support for active flight
  stabilization using a proportional navigation law and multiple guide points — guide
  overhead, guide to a reverse drift-cast point, or guide to an offset
- **4x pyro channels** with continuity monitoring and configurable triggers
- **RunCam Split 4 and GoPro Hero 10 Black** support via UART/GPIO control

> **Export control.** The proportional-navigation library is subject to US ITAR
> regulations and is available to US persons. Everything else — including roll control —
> is unrestricted, and you can supply your own flight stabilization library based on public-domain
> flight stabilization concepts in its place. [Flight Stabilization (optional)](#flight-stabilization-optional) covers what that means for building.

One of the twelve GPIO channels is ADC-capable. None of them are servo-dedicated — they
can drive servos, carry communication, or read external sensors — so the four used for fin
tabs are a choice rather than a fixed allocation.

#### Expansion connector

All twelve channels come out on one 16-pin Molex 878321620. Odd pins are on one row, even
pins on the other, with pin 1 at the keyed end:

| | | | | | | | | |
|---|---|---|---|---|---|---|---|---|
| **odd** | `1`<br/>RTN | `3`<br/>**EXP_01** | `5`<br/>**EXP_03** | `7`<br/>EXP_05 | `9`<br/>EXP_12 | `11`<br/>EXP_10 | `13`<br/>EXP_08 | `15`<br/>VBATT |
| **even** | `2`<br/>RTN | `4`<br/>**EXP_02** | `6`<br/>**EXP_04** | `8`<br/>EXP_06 | `10`<br/>EXP_11 | `12`<br/>EXP_09 | `14`<br/>EXP_07 | `16`<br/>VBATT |

**Servos 1-4 default to pins 3, 4, 5 and 6** — nets `EXP_01`–`EXP_04`. With the return on
pins 1-2 and VBATT on 15-16, a three-wire servo lead reaches signal, power and ground
without leaving the connector.

Two things that will catch you out:

- **The numbering reverses at pin 9.** Pins 3-8 run `EXP_01`→`EXP_06` ascending; pins 9-14
  run `EXP_12`→`EXP_07` descending. Pin 9 is `EXP_12`, not `EXP_07`.
- **Pins 1-2 are a switched return, not a ground.** They go through a MOSFET whose source
  is on GND, so the firmware can cut the servo return — that is what the on-pad relax
  behaviour uses. Do not use these as a chassis ground.

Each net maps to a fixed ESP32-P4 GPIO:

| Net | GPIO | | Net | GPIO | | Net | GPIO |
|---|---|---|---|---|---|---|---|
| `EXP_01` | 45 | | `EXP_05` | 39 | | `EXP_09` | 38 |
| `EXP_02` | 44 | | `EXP_06` | 40 | | `EXP_10` | 37 |
| `EXP_03` | 43 | | `EXP_07` | 29 | | `EXP_11` | 34 |
| `EXP_04` | 54 | | `EXP_08` | 28 | | `EXP_12` | 33 |

#### Which mapping is set where

| Mapping | Set in | Changeable from the app |
|---|---|---|
| servo → GPIO pin | flight-computer board header, compile time | **No** |
| servo → fin azimuth and reversal | `FinConfigData`, BLE command 66 | Yes |
| PWM rate, pulse limits, per-servo bias, fin travel | `ServoConfigData` | Yes |

So which connector pin drives which servo is fixed when the firmware is built; where that
servo points, and how far it moves, are set live from the app.

## Flight Data

Data starts as **binary** on the rocket and stays that way until something needs to read
it. This allows high throughput data logging and efficient use of storage space. The flight 
computer packs each sensor reading into a framed record and streams it to the out 
computer, which buffers it before writing it to NAND flash. Framing is the same
everywhere — a start-of-frame marker, a type byte, a length, the payload, and a CRC — so a
truncated or corrupted record is detected rather than silently believed.

### Getting it off the rocket

| Step | What happens |
|------|--------------|
| **Download to Phone** | The app pulls the `.bin` over BLE, in chunks, straight from the rocket's flash |
| **Convert** | It is expanded to CSV on the phone — one row per IMU update, slower sensors forward-filled so every row is complete |
| **View** | Charts, 3D trajectory, and flight events, rendered from the CSV in the app |
| **Share** | The CSV goes out by email, AirDrop, or anything else iOS can share to |

The base station writes its own CSV as it receives LoRa telemetry. That one is a separate,
lower-rate record — useful for receiver specific data and a quick look analysis before your
rocket is recovered. Binary is not necessary here since data is at 2 Hz.

### Flight reports

[`Data_Analysis/flight_report/`](Data_Analysis/flight_report/) turns a `.bin` into a
self-contained **HTML report**. It reads the binary directly and runs 21 analysis
modules over it — launch detection, kinematics, apogee and pyro timing, sensor noise,
timestamp gaps, GNSS staleness, LoRa link quality, roll PID, flight stabilization — then renders the
plots and findings into one page.

Four real flights are committed in [`examples/flights/`](examples/flights/) so this runs
out of the box:

```bash
python -m Data_Analysis.flight_report run examples/flights/flight_20260705_174532.bin
python -m Data_Analysis.flight_report run examples/flights      # all four
```

Point it at a directory and it processes every flight it finds. A report lands next to its
`.bin` unless `--out` says otherwise, and a matching `.csv` or `.json` sidecar is picked up
automatically when present.

It takes a flight file (`.trflight`) wherever it takes a `.bin`: the one file the apps share a
flight as, with the rocket's log, its summary and the base station's log of the flight in it.

Both subcommands take a path. Omit it and they scan a default local flight archive
(`~/Documents/Hobbies/ModelRockets/TestFlights`), which finds nothing on a fresh clone — so
pass the path explicitly.

The suite is covered by `flight-report-tests.yml` in CI, so a change to the analysis code
has to still produce a report from a real flight log.

## Repository Structure

```
TinkerRocket/
├── hardware/                   # KiCad sources, one folder per board
│   ├── tinker-mantis/          # Tinker-Mantis
│   ├── tinker-beetle/          # Beetle
│   ├── tinker-base/            # Tinker-Base
│   ├── lora-daughterboard/     # Tinker-Mantis LoRa radio
│   ├── gnss-sam10m8-18mm-hv/   # Tinker-Mantis GNSS carrier
│   └── legacy/                 # Boards no longer offered, kept whole
│
├── gnss/                       # GNSS receiver development (private git submodule)
│
├── tinkerrocket-idf/           # ESP-IDF firmware
│   ├── projects/               # Product-to-build map: projects/README.md
│   │   ├── flight_computer/    # Flight computer (Tinker-Mantis, Beetle)
│   │   ├── out_computer/       # Out computer (Tinker-Mantis, Beetle)
│   │   ├── base_station/       # Base station (Tinker-Base)
│   │   ├── radio_board/        # LoRa daughterboard
│   │   └── bench/              # Hardware bring-up tools, never released
│   └── components/             # First-party + vendored ESP-IDF components
│       ├── TR_GpsInsEKF/       # 15-state GPS/INS Extended Kalman Filter
│       ├── TR_GNSSRaw/         # Broadcast ephemeris, satellite positions, GNSS atmosphere, raw measurements
│       ├── TR_RawGnssEKF/      # Tightly coupled GNSS/INS filter on each satellite's pseudorange and Doppler
│       ├── TR_RawGnssShadow/   # Runs that filter beside the flight filter on core 0, logged only
│       ├── TR_PID/             # PID controller (derivative-on-measurement)
│       ├── TR_ControlMixer/    # 4-fin cruciform mixing + gain scheduling
│       ├── TR_FlightStabilization/      # Proportional navigation (git submodule)
│       ├── TR_Coordinates/     # ECEF/LLA/ENU coordinate transforms
│       ├── TR_KinematicChecks/ # Launch/apogee/landing event detection
│       ├── TR_Sensor_Data_Converter/ # Raw sensor -> SI unit conversion
│       ├── TR_RocketComputerTypes/ # Shared packed data structures
│       ├── TR_Compat/          # Arduino-API shims backed by ESP-IDF
│       ├── CRC/                # CRC16 for frame integrity
│       └── ...                 # Sensor drivers, I2S, BLE, LoRa, etc.
│
├── tests_cpp/                  # GoogleTest host-side unit tests
│   └── host_shim/              # Arduino.h/compat.h shim for non-IDF builds
│
├── TinkerRocketApp/            # iOS companion app (SwiftUI)
│
├── tinkerrocket-sim/           # 6-DOF flight simulation (Python + C++)
│   ├── src/tinkerrocket_sim/   # Physics, sensors, control, visualization
│   ├── cpp/                    # pybind11 bindings for EKF, PID, mixer, flight stabilization
│   └── tests/                  # Pytest regression suite
│
├── examples/flights/           # Four real flight logs, for the report tooling
├── tests/integration/          # Binary log replay integration tests
├── preflight/                  # Pre-flight go/no-go checklist
│
├── docs/
│   ├── architecture/           # Per-codebase architecture pages (+ generated maps)
│   └── plans/                  # Design plans written before the work
│
├── Data_Analysis/              # Flight-log analysis and plotting scripts
├── tools/                      # Wire-code guards, doc generators, bench utilities
│
└── .github/workflows/          # CI (see below)
```

## Building

### Prerequisites

- [ESP-IDF v6.0](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/get-started/) for firmware — every project needs v6; CI builds on `espressif/idf:v6.0.1`
- Xcode 16+ for iOS app
- Python 3.10+ for simulation
- CMake 3.16+ for host-side tests

### Flight Stabilization (optional)

The flight stabilization library lives in a separate private submodule at [`tinkerrocket-idf/components/TR_FlightStabilization`](https://github.com/Tinkerbug-Robotics/TR_FlightStabilization). **It is separate because it is subject to US ITAR regulations and is available to US persons** — that restriction is the reason for the split, not a preference about openness.

Everything else — roll control, EKF, sensor collection, telemetry, logging, LoRa, BLE, iOS integration, ground-test modes — builds and runs **without** it, and none of it is export-restricted. Public contributors can clone, build, flash, and contribute to any non-flight-stabilization feature with a standard, non-recursive clone. If you need flight stabilization and cannot access this module, supply your own based on public-domain flight stabilization concepts: [`TR_FlightStabilization_Stub`](tinkerrocket-idf/components/TR_FlightStabilization_Stub/TR_FlightStabilization.h) is the interface to implement — the firmware already builds and flies against it.

When the submodule is not initialized:
- Firmware compiles against a header-only no-op stub (`TR_FlightStabilization_Stub`). At boot the flight computer logs `Flight stabilization: NOT COMPILED IN`. All `flight_stabilization.*` call sites still exist, but each method returns zero / false.
- `tests_cpp`: the `test_flight_stabilization` target is skipped at CMake configure time.
- `tinkerrocket-sim`: the `_flight_stabilization` pybind11 extension is skipped at `pip install -e` time; `tests/test_flight_stabilization.py` is skipped via `pytest.importorskip`.

Contributors with access can opt in:
```bash
git submodule update --init tinkerrocket-idf/components/TR_FlightStabilization
```

### GNSS receiver development (optional)

Our own GNSS receiver work (the receiver, its development board, the receiver test rig and the filters that run on raw GNSS measurements) lives in a separate private submodule at `gnss/` ([TinkerRocket-GNSS](https://github.com/Tinkerbug-Robotics/TinkerRocket-GNSS)). It is kept private as a precaution, because detailed GNSS receiver design may be export-controlled.

Nothing in the public tree builds or tests against it: the flight computers fly on the bought GNSS modules above, and every build, test and tool here runs without the submodule. Contributors with access can opt in (`--checkout` is needed, because the submodule is marked `update = none`):
```bash
git submodule update --init --checkout gnss
```

### Firmware (ESP-IDF)

```bash
# Flight Computer
cd tinkerrocket-idf/projects/flight_computer
idf.py build
idf.py flash

# Out Computer
cd tinkerrocket-idf/projects/out_computer
idf.py build
idf.py flash

# Base Station
cd tinkerrocket-idf/projects/base_station
idf.py build
idf.py flash
```

### iOS App

Most people want the [App Store build](https://apps.apple.com/app/id6782041169) rather than a local one. To work on the app,
open `TinkerRocketApp/TinkerRocketApp.xcodeproj` in Xcode and build for your device.

### Simulation

```bash
cd tinkerrocket-sim
pip install -e ".[dev]"
python -m tinkerrocket_sim.simulation.closed_loop_sim
```

### Cloning with Submodules

The flight stabilization library is a private submodule. Clone with:

```bash
git clone --recurse-submodules https://github.com/Tinkerbug-Robotics/TinkerRocket.git
```

## Testing

### C++ Unit Tests (GoogleTest)

Roughly 660 tests across 35 suites, covering the safety-critical flight libraries and
the pure-logic policies extracted from firmware so they can run without hardware:

```bash
cmake -S tests_cpp -B tests_cpp/build -DCMAKE_BUILD_TYPE=Debug
cmake --build tests_cpp/build -j$(nproc)
ctest --test-dir tests_cpp/build --output-on-failure
```

| Area | Suites |
|------|--------|
| Estimation and control | `test_ekf`, `test_pid`, `test_control_mixer`, `test_flight_stabilization`, `test_coordinates`, `test_orientation`, `test_geomag` |
| Flight events | `test_kinematic_checks`, `test_burnout_detector`, `test_pass_hold`, `test_baro_gate_policy` |
| Wire contract | `test_rocket_computer_types`, `test_lora_roundtrip`, `test_crc16_compat`, `test_uart_link_codec`, `test_ble_chunk_size` |
| Storage and logging | `test_tr_flightlog_core`, `test_tr_flightlog_wire_format`, `test_nand_bitmap_store`, `test_mram_dirty_policy`, `test_bad_block_scan_policy` |
| Base-station policies | `test_bs_*` — battery SoC, uplink queue/window/policy, log policy, download policy |
| Sensors and sim | `test_sensor_data_converter`, `test_sim_sensor_model`, `test_sim_pad_align`, `test_mag_calibrator` |

Suite-level counts are deliberately not listed here — they change with every PR. `ctest`
is the authority.

### Simulation Tests (pytest)

Around 125 tests validating that the pybind11 bindings match the flight code:

```bash
cd tinkerrocket-sim
python -m pytest tests/ -v
```

### Integration Tests

Replay binary flight logs to validate sensor rates, CRC integrity, and timestamps:

```bash
python -m pytest tests/integration/ -v
```

Place `.bin` bench test files in `tests/test_data/` -- tests auto-skip when no data is present.

### Pre-Flight Checklist

```bash
python preflight/run_preflight.py tests/test_data/bench_static_60s.bin
```

Validates sensor rates, frame integrity, timestamp health, and data completeness with a clear GO/NO-GO result.

### CI/CD

Fifteen GitHub Actions workflows run automatically, each path-filtered to what it covers:

| Workflow | What it does |
|----------|--------------|
| **cpp-tests.yml** | GoogleTest suites — on changes to `tinkerrocket-idf/components/`, `tinkerrocket-idf/projects/`, `tests_cpp/`, or `tests/integration/`. `projects/` is on the list because three suites include policy headers straight out of `projects/*/main` |
| **firmware-build.yml** | Full ESP-IDF build of `flight_computer`, `out_computer`, `base_station`, `radio_board` and `pyro_channel_test` — 24 jobs, since the board-flagged projects build once per revision, grouped by line: the product builds (Tinker-Mantis V9 and V10, the V9's [mosaic-only raw-GNSS navigation image](docs/builds/v9-mosaic-rawnav.md), Beetle `M2`, Tinker-Base V4 and V5 (its V1 and V2), LoRa), the legacy ones (V5/V7/V8 and the V8's auto and mosaic-only images, base station V2 and V3) and the bench tool under `projects/bench/` (Docker: `espressif/idf:v6.0.1`). Each job then fails if its build changed a file git sees, or if its image is stamped `-dirty` |
| **sim-tests.yml** | pytest for `tinkerrocket-sim/` and the component sources it binds to |
| **unit-tests.yml** | pytest for `tests/unit/` and `tests/test_roll_profile_semantics.py` — the Python ports of firmware logic (apogee detector, landing detector, mag-scale auto-select) and the base-station binary log reader, whose field offsets are asserted against the C structs in `RocketComputerTypes.h` |
| **ios-tests.yml** | XCTest for `TinkerRocketApp/` — on pull requests, and on pushes to `main` only. Mac runners are capped at five jobs at a time, so a PR commit runs the suite once, not once for the push and again for the PR, and a newer commit on a PR cancels its predecessor's run. After the tests, `tools/check_ios_deinit_guard.py` fails on every class in the built app that can be released but has no `nonisolated deinit {}`, and names it: on iOS 26.2 a hosted test that releases one aborts the whole test process, and the log does not say which class it was |
| **android-tests.yml** | Pure-JVM JUnit for `TinkerRocketAndroid/` (protocol/session/maps modules) against the same golden-vector corpus the C++ and iOS suites consume, then `tools/check_android_tests_ran.py`: every `@Test` the sources declare must appear in the JUnit XML, per module — JUnit 5 silently skips a Kotlin test whose expression body returns non-Unit, and the suite stays green. Last, `tools/check_android_api_level.py`: no module's compiled classes may call a Java or Android API above minSdk, checked against the SDK's `api-versions.xml`. The `kotlin("jvm")` modules compile against JDK 21 and lint's NewApi check skips them, which is how a call that needs API 33 crashed Android 12 (#1612) |
| **firmware-release.yml** | Product firmware and a manifest on `fw-v*` tag push — the five product-line images (the Tinker-Mantis V9 pair, the Tinker-Base V1's and V2's, and the LoRa daughterboard; the Tinker-Mantis V10 and the Beetle V3 are built but not released until each passes bring-up), named for their product. Reads each image's own `esp_app_desc_t` to build the manifest rather than trusting the build matrix, refuses a `flight_computer` image built on the flight stabilization stub, and fails unless all five are present. Manual dry run available, which stops before publishing (#773) |
| **firmware-release-legacy.yml** | The same, for boards no longer offered, on `fw-legacy-v*` tag push — V7/V8 rocket computers, base stations V2 and V3. Neither app offers these (both look for `fw-v` tags only); they are for flashing by hand. Published with `--latest=false` |
| **android-release.yml** | Signed release APK on `android-v*` tag push — JVM suite, then `assembleDevRelease` (the dev edition, see `docs/app-editions.md`) signed from repo secrets, with an `apksigner` gate that fails if the APK came out debug-signed (see `docs/android-release-signing.md`) |
| **flight-report-tests.yml** | Flight-report tooling — the Python suite, plus a Node job for the Explore panel, whose choice of what to draw is made in JavaScript and so is tested there |
| **pages.yml** | Publishes the browser-based analysis tool to GitHub Pages on pushes to `main`. Builds `Data_Analysis/webtool/payload/` rather than shipping it — it is gitignored, and a committed copy would drift from the source the browser actually runs |
| **wire-codes.yml** | Fails on duplicate BLE command numbers — the dispatch is a first-match chain, so a duplicate silently makes the later handler dead code |
| **hardware.yml** | Every symbol the schematic marks `on_board` must have a footprint in the layout, and every footprint's `(path …)` must lead back to a symbol with its reference — on changes to `hardware/`. `kicad-cli pcb drc --schematic-parity` sees neither, because it looks footprints up by reference. #833 got as far as a fab-ready V10 whose flight-battery positive terminal reached nothing but a floating pour; on 2026-09-28 three tinker-base footprints with broken paths passed DRC, and the next Update PCB replaced them with fresh copies off the board edge, every track to them left dangling |
| **ci-gate.yml** | The one check branch protection requires on `main`. Not path-filtered: on every PR it waits for whichever other checks the head commit triggered and fails if any failed, so auto-merge waits for all of CI. Requiring the real checks instead would strand any PR that does not trigger one of them. Re-running a failed check does not re-run the gate; re-run it too |
| **docs.yml** | Fails if a generated section map or the protocol reference disagrees with its source, or if the prose contradicts it — broken links, a stale ESP-IDF version, a missing workflow, a wrong struct size. Like `ci-gate.yml` it has **no path filter**: it runs on every push and PR, because docs drift as a side effect of changes anywhere |

## Communication Protocols

### Binary Frame Format

All inter-board and logged data uses a consistent framing protocol:

```
[0xAA 0x55 0xAA 0x55] [Type] [Length] [Payload] [CRC16_MSB] [CRC16_LSB]
   (start of frame)     (1)     (1)   (0-MAX)      (1)         (1)
```

CRC-16 polynomial: 0x8001, initial: 0x0000.

### Message Types

The main sensor frames, with the rate each is produced at:

| Type | Name | Size | Rate |
|------|------|------|------|
| 0xA1 | GNSS | 42 B | 18 Hz |
| 0x90 | GNSS per-satellite (C/N0, elevation, azimuth, used; 10 + 6·n on the wire) | 202 B | 18 Hz |
| 0xA2 | ISM6HG256 (IMU) | 22 B | 3840 Hz, then 960 Hz after deployment (default "4k Dynamic") |
| 0xA3 | BMP585 (Baro) | 12 B | 500 Hz |
| 0xA5 | NonSensor (EKF) | 52 B | 500 Hz |
| 0xA6 | Power | 14 B | 100 Hz |
| 0xD1 | IIS2MDC (Mag) | 10 B | 100 Hz |
| 0xF1 | LoRa Telemetry (fast) | 55 B | 1.67 Hz |
| 0xF1 | LoRa Telemetry (slow) | 27 B | 0.33 Hz, and twice at once after a pyro channel fires |
| 0xF9 | LoRa Uplink RX | 13 B | per uplink decode |
| 0x94 | Pyro fault-current trip | 13 B | two per trip (trip + release) |
| 0x70 | Supply status (PG_RAIL, VBUCK_OK, hold-up cap, the run before a reset) | 42 B | 1 Hz, and on a supply line change |

`0xA4` (MMC5983MA, 16 B) is the magnetometer frame from an earlier sensor, still on the
wire so older logs decode.

**All 89 message types, both BLE command spaces, and every struct's wire size are in the
[generated protocol reference](docs/architecture/generated/protocol-reference.md)** —
extracted from source and CI-checked, so it cannot go stale the way a hand-kept table
does.

### I2S Telemetry Pipeline

The flight computer streams sensor data to the out computer via I2S DMA at an 88,200 Hz sample rate (352.8 KB/s bandwidth), IMU samples ten to a frame. Frames are zero-copy from ISR callbacks into a ring buffer (MRAM on V8, PSRAM on V9/V10 and the mini), then flushed to NAND flash.

## iOS App

<!-- TODO: add an app screenshot, then restore this:
![iOS App](docs/images/ios_app.jpg) -->

**[Download TinkerRocket App on the App Store](https://apps.apple.com/app/id6782041169)** — free, iOS 16 or later, iPhone
(an iPad runs it in iPhone mode). You do not need to build it to fly; the sources here are for contributing, or
for running a version ahead of the store release.

The app is a SwiftUI companion providing:

- Real-time telemetry dashboard (attitude, altitude, velocity, GPS, battery)
- 3D flight trajectory visualization
- Binary flight log download and CSV export
- Servo and pyro channel testing
- Flight configuration upload (PID gains, roll profiles, flight stabilization params)
- Ballistic drift prediction (DriftCast)
- Audio/haptic flight event announcements

Connects via BLE directly to the Out Computer (on-pad) or through the Base Station (in-flight via LoRa relay).

## Multi-Device Support

The system supports connecting to multiple flight computers and base stations simultaneously, with collision avoidance for multiple users operating at the same field.

### Device Identity

Every unit has a persistent identity stored in NVS flash:

| Field | Size | Purpose |
|-------|------|---------|
| `unit_id` | 4 bytes | Hardware fingerprint (last 4 bytes of efuse MAC), immutable |
| `unit_name` | 1-20 chars | User-settable nickname (e.g. "Atlas", "PadAlpha") |
| `network_id` | 1 byte | LoRa network namespace (0-255), isolates different users |
| `rocket_id` | 1 byte | Unique ID per rocket within a network (1-254) |

Out of the box a unit names itself from its hardware ID — `TR-R-<hex>` for rockets, `TR-B-<hex>` for base stations. Once renamed, **a device advertises its user-set name verbatim**, with no prefix; the app therefore discovers devices by service UUID and never by name. The app configures identity on first connect via BLE commands 40/41/42.

### Network Isolation

Multiple users at the same field are isolated via three layers:

1. **Network ID** -- each user picks a network name on first app launch, hashed to a 1-byte ID. Devices only process packets matching their network.
2. **LoRa syncword** -- configurable via the app's LoRa settings. Different syncwords prevent radio-level decoding of other users' packets.
3. **Rocket ID** (**Board ID** in the apps) -- within a network, each flight computer has a unique ID (1-254) so the base station can track and route to individual rockets.

### LoRa Frame Format

Telemetry packets (rocket to base station) open with routing and sequencing fields:

```
[network_id:1][rocket_id:1][next_channel_idx:1][seq:2][telemetry payload:60] = 65 bytes
```

`next_channel_idx` tells the base station which channel to hop to after this packet
(`0xFF` = stay put), so the two ends stay together while frequency hopping.

Uplink commands (base station to rocket) are addressed, and carry the same hop field:

```
[0xCA][network_id:1][target_rocket_id:1][next_channel_idx:1][cmd:1][len:1][payload:0-33]
```

Target rocket ID `0xFF` is broadcast (e.g., time sync). The rocket filters incoming uplinks and ignores packets for other networks or rocket IDs. An oversized payload is rejected outright rather than truncated — a truncated command would go out malformed with a consistent-looking length and no error surfaced.

### Base Station Multi-Rocket Tracker

The base station maintains a tracker array of up to 4 rockets. Each slot stores the last-known telemetry, RSSI/SNR, GPS position, and unit name. Rockets announce their name via a LoRa beacon (`0xBE` sync byte) every 2 seconds while in READY or PRELAUNCH state. The tracker auto-evicts the oldest slot when all 4 are full.

Telemetry relayed to the iOS app via BLE includes `rid` (rocket ID) and `run` (rocket unit name) fields so the app can demultiplex multiple rockets arriving through a single base station.

### iOS App Architecture

The app uses a fleet-based architecture for multi-device management:

```
BLEFleet (owns CBCentralManager, scanning, connection routing)
  ├── devices: [BLEDevice]          -- directly connected via BLE
  │   ├── BLEDevice (rocket)        -- telemetry, config, files, commands
  │   └── BLEDevice (base station)  -- relays telemetry from remote rockets
  │       └── remoteRockets: [RemoteRocket]  -- rockets seen via LoRa relay
  └── activeDeviceID                -- which device is selected

RocketRoster (rebuilt on demand from the live objects above)
  └── [RocketSubject]               -- one logical rocket, merged across every
                                       link that reaches it (direct BLE and/or
                                       one or more relaying base stations)
```

- **BLEFleet** manages the shared `CBCentralManager`, scan/discovery, and connection routing
- **BLEDevice** holds per-peripheral state (telemetry, config, file downloads, RSSI) and implements `CBPeripheralDelegate`
- **RemoteRocket** holds telemetry forwarded by a base station
- **RocketRoster** answers the question the operator actually has — *what rockets can I reach right now* — by merging links into one `RocketSubject` per rocket. It holds references, not copies, so views observe the leaf objects for per-frame updates

Rocket identity is the pair `(networkID, rocketID)`: rocket IDs are unique only within a network, so two base-station/rocket pairs on different networks may legitimately reuse one.

When multiple devices are connected, the dashboard shows a horizontal chip bar for switching between them. Remote rockets appear as orange chips with an antenna icon.

Full detail in the [iOS App architecture page](docs/architecture/ios-app.md).

### First-Launch Onboarding

On first app launch, the user picks a network name (e.g. "My Backyard", "Skyhawks Club"). This is hashed to a `network_id` and pushed to every device on first connect. When connecting to a new device (unknown `unit_id`), a setup sheet lets the user name the board, set its Board ID and pick the rocket it flies in.

### Command Relay

Commands can be sent to a rocket either directly over BLE or relayed through a base station using BLE command 50:

```
Command 50: [target_rocket_id:1][inner_command:1][inner_payload:0-18]
```

The base station unpacks this and queues a LoRa uplink addressed to the target rocket. This enables controlling rockets that are out of BLE range but within LoRa range of the base station.

## Simulation

The `tinkerrocket-sim` package provides a full 6-DOF closed-loop flight simulation:

- RK4 physics integration at 10 kHz
- Sensor noise models (IMU bias/noise, baro spikes, GPS dropout)
- Multi-rate scheduling matching flight hardware rates
- pybind11 bindings to the same C++ EKF, PID, mixer, and flight stabilization code used in flight
- Interactive 3D trajectory visualization (Plotly)
- OpenRocket `.ork` file import

```bash
cd tinkerrocket-sim
python scripts/run_closed_loop.py --config config/sim_config.yaml
```

## License

Copyright (c) 2026 Tinkerbug Robotics.

**Software in this repository is licensed under the [GNU General Public License
v3.0 or later](LICENSE)** — firmware, the iOS app, the simulator, and the tooling.
You may use, study, modify and redistribute it, and anything you distribute that
builds on it must be released under the same terms with source available.

**Hardware design files under [`hardware/`](hardware/) are licensed under the
[CERN Open Hardware Licence v2 — Strongly Reciprocal](hardware/LICENSE)**
(`CERN-OHL-S-2.0`). If you make or distribute a product based on these designs, or
publish a modified version of them, you must make the complete design sources
available under the same licence.

CERN-OHL-S is to hardware roughly what the GPL is to software, which is why the two
sit together here. They are separate licences covering separate files: the software
licence does not reach the board files, and the hardware licence does not reach the
firmware.

Three exceptions to the above:

| | |
|---|---|
| **Vendored components** | Third-party code under `tinkerrocket-idf/components/` keeps its own license — RadioLib is MIT, `spi_nand_flash` is Apache-2.0. Both permit inclusion in a GPL-3.0 work; their own terms continue to govern those files. See the `LICENSE` / `license.txt` in each. |
| **`TR_FlightStabilization`** | The flight stabilization library is a separate private submodule and is **not** covered by this license. Everything else builds and runs without it (see [Flight stabilization](#flight-stabilization-optional)), so the public tree is complete and buildable on its own. |
| **`gnss/`** | The GNSS receiver development work is a separate private submodule and is **not** covered by this license. Nothing in the public tree depends on it (see [GNSS receiver development](#gnss-receiver-development-optional)). |

Contributions are welcome — see [CONTRIBUTING.md](CONTRIBUTING.md) for how to get set
up and what to watch out for. Contributors are asked to agree to the [CLA](CLA.md) once.

TinkerRocket controls pyrotechnic devices. As set out in sections 15 and 16 of the
GPL, it comes with **no warranty of any kind** — you are responsible for the safe
construction, testing, and operation of anything you build from it, and for
complying with the launch regulations that apply to you.
