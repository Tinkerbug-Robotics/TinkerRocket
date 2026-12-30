# mag_rate_test

Bench load for the Tinker-Beetle flight computer (ESP32-S3FH4R2, `board_m2.h`): how many samples a second
its MMC5983MA really makes at each bandwidth and rate setting, and how many of them the flight image's
polling catches. **Bench only, not for flight.**

It runs from RAM. Nothing is written to flash, and a power cycle brings the flight image back. Load it
only with the script below: `idf.py flash` would overwrite the flight image.

## Build

```bash
idf.py -B build_m2 build
```

## Run

1. Take any igniters off `J2`.
2. Set `S1` to `F` and connect USB-C.
3. Turn the flight computer's supply on from the app (Power On).
4. Lay the board flat, away from steel and magnets, and leave it still.
5. Load it and capture one round (about 100 s), with ESP-IDF's Python:

   ```bash
   python run_mag_rate_test.py --mac <the flight computer's MAC> --out mag_run1.txt
   ```

6. Turn the supply off and on from the app. The flight image starts again.

The script finds the port by the USB serial number, which is the chip's MAC, so it never opens another board.
`--read mag_run1.txt` prints the table again without a board.

## What it measures

Each setting is brought up in the flight image's order (`SensorCollector::begin()`), then measured three ways:

| Column | How | What it tells |
|---|---|---|
| Chip Hz | status polled without a pause, each sample read and cleared | every sample the chip makes |
| Flight poll Hz, Caught % | polled every 2 ms or more, half a nominal period apart, as the flight image does | samples lost to slow polling |
| Done bit up / down | status polled without a pause, never cleared | whether the chip clears a finished sample by itself |

Noise is each axis's standard deviation over 4 s after a 60 Hz tone (mains pickup) and a slope are taken out.
The mean field should agree between settings; if it does, a change of bandwidth leaves the calibration alone.

## Result, Beetle V3, 2026-12-30

All at the 200 Hz rate setting. The flight image had bandwidth 200 at the time.

| Bandwidth | Automatic set/reset | Chip | Flight poll catches | Noise x / y / z |
|---|---|---|---|---|
| 200 | on | 105.1 Hz | 99.9 % | 0.49 / 0.76 / 2.15 mG |
| **400** | **on** | **209.9 Hz** | **100 %** | **0.70 / 0.93 / 2.80 mG** |
| 200 | off | 209.9 Hz | 100 % | 0.99 / 1.06 / 3.15 mG |
| 400 | off | 210.0 Hz | 100 % | 0.81 / 1.17 / 3.27 mG |
| 800 | on | 210.0 Hz | 100 % | 0.86 / 1.29 / 3.24 mG |

- Bandwidth 200 with the automatic set/reset on halves the rate. The flight image takes 400 since.
- The done bit stayed up until it was cleared, so slow polling loses nothing at these rates.
- Between bandwidth 200 and 400 the mean field moved by 0.2 mG at most: a calibration taken at one holds at the other.
- Leave the automatic set/reset on. Without it the signs flip (y went from -1185 to +1144 mG) and an offset of 17 to 42 mG
  appears.
- The board left USB during the last setting (800 / 1000, set/reset off), most likely because `S1` was moved, so that one has
  no result.
