# Firmware projects

Which project runs on which board, and which of them are released. The board
names are the product names from 2026-09-24 — see
[`hardware/README.md`](../../hardware/README.md#product-line).

## Product line

Published on `fw-v*` tags by
[`firmware-release.yml`](../../.github/workflows/firmware-release.yml); both apps
find, verify and flash these.

| Product | Project | Build | Chip | Release image |
|---|---|---|---|---|
| **Tinker-Mantis** V9 | [`flight_computer`](flight_computer/) | `idf.py -B build_v9 -DTR_BOARD_V9=1 build` | ESP32-P4 | `tinker-mantis-flight_computer-V9.bin` |
| | [`out_computer`](out_computer/) | `idf.py -B build_v9 -DTR_BOARD_V9=1 build` | ESP32-S3 | `tinker-mantis-out_computer-V9.bin` |
| **Tinker-Mantis** V10 | [`flight_computer`](flight_computer/) | `idf.py -B build_v10 -DTR_BOARD_V10=1 build` | ESP32-P4 | not released until a V10 passes bring-up (#1593) |
| | [`out_computer`](out_computer/) | `idf.py -B build_v10 -DTR_BOARD_V10=1 build` | ESP32-S3 | not released until a V10 passes bring-up |
| **Tinker-Beetle** V3 | [`flight_computer`](flight_computer/) | `idf.py -B build_m2 -DTR_BOARD_M2=1 build` | ESP32-S3 | not released until a V3 passes bring-up |
| | [`out_computer`](out_computer/) | `idf.py -B build_m2 -DTR_BOARD_M2=1 build` | ESP32-S3 | not released until a V3 passes bring-up |
| **Tinker-Base** V2 | [`base_station`](base_station/) | `idf.py -B build_v5 -DTR_BS_BOARD=5 build` | ESP32-S3 | `tinker-base-base_station-V5.bin` |
| **Tinker-Base** V1 | [`base_station`](base_station/) | `idf.py -B build_v4 -DTR_BS_BOARD=4 build` | ESP32-S3 | `tinker-base-base_station-V4.bin` |
| LoRa daughterboard (Tinker-Mantis) | [`radio_board`](radio_board/) | `idf.py build` | ESP32-S3 | `lora-daughterboard-radio_board.bin` |

**The Tinker-Mantis V9's and V10's flight computer build is the one image** (since
2026-12-11): it finds the u-blox SAM-M10Q, the Septentrio mosaic-G5, the SkyTraq PX1105R or
PX100, or the gnss-sdr-dev board on J1 at boot, and flies the raw-GNSS filter on each but the
u-blox (`flight_computer/CMakeLists.txt`). `-DTR_GNSS_AUTO_RAW=0` builds the older auto image,
which flies GpsInsEKF on every receiver and never looks for the PX1105R.

**The Tinker-Base V1's map is `main/board/board_v4.h`** (`-DTR_BS_BOARD=4`, stamped
`-v4`): the on-board E220 radio over SPI — the direct path the V1/V2 boards
already take, on the same GPIOs the `lora-daughterboard` uses — no I²C bus, no
fuel gauge, no pack charger, and the cell read on V3's divider. **The V2's is
`main/board/board_v5.h`** (`-DTR_BS_BOARD=5`, stamped `-v5`): the same radio pins,
an INA230 on the cell over I²C, a 16 MB log flash, and a 4 MB boot flash in the
ESP32-S3's package. The two images are not interchangeable: V1's declares 16 MB
of boot flash.

Both have run on hardware, V1 since 2026-11-12 and V2 since 2026-12-24. The V in
the image's file name is the board code (`-DTR_BS_BOARD`), not the Tinker-Base's
own revision. Until 2026-12-24 the release workflow filled the Tinker-Base slot
with the full base station's V3 image, which does not run on a Tinker-Base; that
image is a legacy one now (below).

**What each base station is offered.** Both apps read the board from the version
the base station reports (`-v4`), and list only the image for that board. The
base station checks again: it refuses an image stamped for another board
(`TR_OTA_Receiver`).

| Base station | From an `fw-v*` release, in the app | Otherwise |
|---|---|---|
| Tinker-Base V2 (`-v5`) | `tinker-base-base_station-V5.bin` | |
| Tinker-Base V1 (`-v4`) | `tinker-base-base_station-V4.bin` | |
| Full base station (`-v3`) | nothing; the app says where its image is | `legacy-base_station-V3.bin`, with the app's file picker or over USB |
| V2 base station (`-v2`) | nothing, as above | `legacy-base_station-V2.bin`, the same way |
| Any base station whose firmware is from before 2026-09-10 (no board in its version) | nothing; the app says it cannot tell which image fits | its board's image, chosen by hand. That firmware does not check the image, so pick the right one |

App versions from before 2026-12-24 list every base-station image, the matching
one first. The base station still refuses the others, unless its firmware is from
before 2026-09-10.

## Why the project names did not change

The folders and CMake `project()` names are the ones the boards already run.
Both apps read `project_name` out of an image's header and refuse to flash one
that is not the unit's own (`EspImage.kt` / `EspImage.swift`), and the release
catalog filters on it — so renaming `flight_computer` would make every board in
the field refuse its next update. The product name lives in the release asset
name, the board code (`V9`, `M2`, `-DTR_BS_BOARD=4`) selects the pin map, and a
single project serves more than one product: `flight_computer` and
`out_computer` build both the Tinker-Mantis and the Tinker-Beetle.

## Legacy

Firmware for boards that are no longer offered. CI still builds all of it on
every push (`firmware-build.yml`, the `legacy` jobs) so it does not rot, and
[`firmware-release-legacy.yml`](../../.github/workflows/firmware-release-legacy.yml)
publishes it on `fw-legacy-v*` tags. The apps never offer those; flash an image
with the app's file picker or over USB.

| Board | Where | Build |
|---|---|---|
| Rocket computer V8 | `flight_computer`, `out_computer` — `main/board/legacy/board_v8.h` | `-B build_v8 -DTR_BOARD_V8=1` |
| Rocket computer V7 | `flight_computer`, `out_computer` — `main/board/legacy/board_v7.h` | `-B build_v7 -DTR_BOARD_V7=1` |
| Rocket computer V5 (archived "TinkerRocket Full V5") | `flight_computer`, `out_computer` — `main/board/legacy/board_v5.h`; bring-up in [docs/plans/v5-board-bring-up.md](../../docs/plans/v5-board-bring-up.md) | `-B build_v5 -DTR_BOARD_V5=1` |
| Base station V1/V2 | `base_station` — `main/board/legacy/board_v{1,2}.h` | `-DTR_BS_BOARD=1`, or no flag for V2 |
| Base station V3, the full base station (PCB V5/V6) | `base_station` — `main/board/board_v3.h` | `-B build_v3 -DTR_BS_BOARD=3` |

The Tinker-Beetle V1 (rev1, its LC86G and QMC5883P) and the single-MCU mini
firmware before it were retired on 2026-11-25 and have no build any more; the
Tinker-Beetle V3 (`-DTR_BOARD_M2=1`) carries the board forward. No V2 was built.

The legacy pin maps stay inside the projects they belong to because those
projects are the product firmware too: a V8 build is the same code as a
Tinker-Mantis build with a different map, and forking the code to separate them
would split every future fix in two.

## Bench tools

[`bench/`](bench/) — `pyro_channel_test`, `mag_rate_test`, `power_test`,
`max17205_test`, `gpio_wire_rx`/`gpio_wire_tx` and `i2s_rx_test`/`i2s_tx_test`. Hardware
bring-up utilities, never released. `pyro_channel_test` drives squib FETs by
hand; CI builds it for every rocket-computer map so none of them rots.
`gpio_wire_rx`/`gpio_wire_tx` and `i2s_rx_test`/`i2s_tx_test` still require the
`arduino` component the firmware has since dropped, so they do not configure
today; `power_test` and `max17205_test` build. `mag_rate_test` measures the
Tinker-Beetle's magnetometer rate from RAM, without replacing the flight image.
