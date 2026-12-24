# Tinker-Beetle V3: first power-up

Written 2026-12-22 for the first V3 (tag `tinker-beetle-v3.0.0`, ordered 2026-12-11). No V3 has
been powered yet. The pins, parts and expected log lines below come from the V3 netlist and the
firmware, not from a board. No V2 board exists, and the V1 is retired.

Record results on [#2138](https://github.com/Tinkerbug-Robotics/TinkerRocket/issues/2138), the first V3's
checklist. Write down the measured value, not only pass or fail.

If the board does not appear on USB, go to [If USB does not appear](#if-usb-does-not-appear).

## The order, and why

| Step | What | Why here |
|---|---|---|
| 1 | Unpowered checks | a short is found before it burns |
| 2 | Out computer over USB | it is the only processor with power at first |
| 3 | Raise the switched rail | only the out computer can do it |
| 4 | GNSS receiver image | the receiver has to have the project's image |
| 5 | Flight computer over USB | it exists on USB only while the rail is up |
| 6 | Provision the board | the out computer must know which board it is on |
| 7 | Power from the pack input | the first use of the eFuse and the pack monitor |
| 8 | Calibrate | on the finished board, on battery |

Steps 2 to 6 run on USB power, with no battery.

## Before you start

- **Connect no igniters until the pyro checks in step 9.** Put no motor near the board.
- Fit the LoRa antenna, or a 50 Ω load, on `J8`. The radio transmits up to 22 dBm.
- Use a USB-C data cable.
- Have a multimeter, a bench supply with a current limit, and a phone with the app.
- Set up ESP-IDF 6.0 in the terminal you build in: `. ~/esp/esp-idf-v6.0/export.sh`.

**`S1` chooses which processor the USB-C port reaches.** It is on the back.

| `S1` | USB goes to | `U1` pin 4 |
|---|---|---|
| `O` | out computer (`U15`) | about 3.3 V |
| `F` | flight computer (`U32`) | 0 V |

The letters have not been checked on a V3. Step 2 checks them.

**Three things to know about the switched rail (`V_MCU_SWTCH`).**

- It feeds the flight computer, the GNSS receiver, the sensors, the radio and the log memory.
- It starts off. **Power On** in the app raises it. `D8` (green) is lit whenever the board has power,
  and `D6` (green) only while this rail is up.
- Restarting the out computer can drop it, and opening or closing the out computer's USB port can restart
  the out computer. It normally raises the rail again by itself. If `D6` stays dark, tap **Power On**.

## 1. Unpowered checks

1. Inspect the parts inside the shield frame for lifted ends, before the cover goes on.
2. Measure each point in the table. None may be a short.
3. Check that `J2` sits flat.

| Measure | Between |
|---|---|
| Supplies | GND and each of USB VBUS, `V_BUCK` (`L6` pad 2), `+3V3` (`U47` pins 9/10), `V_MCU_SWTCH` (`U30` pins 1/2) |
| Pack input | GND and `VBAT_CON` (`C9`) |
| Hold-up converter | GND and both ends of `L11` (`SCAP_SW`, `V_SCAP`) |
| Fire switches `U6`, `U7`, `U8`, `U10` | the drain pad and pins 1-3; the drain pad and pin 4 |
| Arm switch `U9` | the drain pad and pin 4; the drain pad and pins 1-3, which read about 2.2 kΩ (`R73`) |
| Igniter terminals `J2` | each pin and its neighbor; each pin and `V_MCU_SWTCH` |

`U8` is the one to be careful with: its gate track runs under the part, 0.22 mm from the drain pad.

## 2. Out computer over USB

1. Move `S1` to `O`.
2. Plug the USB-C cable into the laptop. Connect no battery.
3. Check that `D8` lights.
4. Measure the supplies:

   | Where | Expect |
   |---|---|
   | `V_BUCK`, `L6` pad 2 | 3.47 V (3.39 to 3.56 V) |
   | `+3V3`, `U47` pins 9/10 | the same, less a small drop |
   | `U1` pin 4 | about 3.3 V. If it reads 0 V, the `O` and `F` letters are swapped: note it, and use the other position from here on |

5. Find the port. A blank processor drops off USB and comes back about every 2.5 s. That is normal.

   ```bash
   ls /dev/cu.usbmodem*
   ```
6. Build the out computer.

   ```bash
   cd tinkerrocket-idf/projects/out_computer && idf.py -B build_m3 -DTR_BOARD_M2=1 build
   ```
7. Flash it.

   ```bash
   idf.py -B build_m3 -p PORT flash
   ```
8. Capture a boot log, from the top of the repository.

   ```bash
   python3 tools/bench_capture_boot.py PORT 30 oc_boot.txt
   ```
9. Check every line in this table.

| Line in the log | It shows |
|---|---|
| `SPI Mode       : QIO` | the new bootloader is on the board (#1617) |
| `arm consent (OC_ARM_EN, GPIO11) driven LOW at boot` | the out computer holds the arm off (#1168) |
| `[BOARD] pin map: M3 (Tinker-Beetle V3)` | the right image. **Stop if it says M2**: that image cuts fire pulses short on this board |
| `#773: out computer board = unprovisioned` | right for now. Step 6 changes it |
| `[HOLDUP] V_SCAP sense on GPIO8 (x2.0 divider): charged at 2.20 V` | the hold-up capacitor is watched (#1166) |
| `INA230 OK (continuous while the rail is on, CVRF-checked)` | the pack monitor answers |
| `OutComputer ready (PWR_PIN OFF, waiting for power-on command).` | it started, and the rail is off |

There must be no `32k crystal failed at boot`.

`-DTR_BOARD_M2=1` is the only Beetle build since 2026-12-22. An older checkout builds a V2 image from the same
flag, so the `pin map` line is the proof.

## 3. Raise the switched rail

1. Leave `S1` at `O`, and open the log.

   ```bash
   idf.py -B build_m3 -p PORT monitor
   ```
2. Connect the app to the board. A new board is named `TR-R-` and four characters.
3. Tap **Power On**.
4. Check that `D6` lights and that `V_MCU_SWTCH` is close to `+3V3`.
5. Check the log:
   - `Power rail: ON`
   - `In-package PSRAM per eFuse: 2 MB`
   - `LoRa radio initialized`
   - no `LoRa init failed`
6. Close the log.
7. Move `S1` to `F`.
8. Check that `D6` is still lit. If not, tap **Power On**.
9. Check that a USB serial port appears. It is the flight computer.
10. Read its MAC address, and check that it differs from the out computer's.

    ```bash
    python -m esptool --chip esp32s3 -p PORT read-mac
    ```

## 4. GNSS receiver image

The receiver has to be flashed with the project's image, by the project's private tool. Follow that tool's
own instructions, which include how to verify the result. Do it before step 5.

Do not turn the power off until the tool says that it has finished.

## 5. Flight computer over USB

1. Leave `S1` at `F` and the rail up.
2. Build the flight computer. The V3 takes the plain M2 image.

   ```bash
   cd tinkerrocket-idf/projects/flight_computer && idf.py -B build_m2 -DTR_BOARD_M2=1 build
   ```
3. Flash it.

   ```bash
   idf.py -B build_m2 -p PORT flash
   ```
   If the tool cannot connect: tap **Power Off**, hold `SW2`, tap **Power On**, release `SW2`, and repeat.
4. From the same folder, undo the change the build makes to a tracked file.

   ```bash
   git checkout -- dependencies.lock
   ```
5. In the app, tap **Power Off**, wait 5 s, and tap **Power On**.
6. Capture a boot log, from the top of the repository.

   ```bash
   python3 tools/bench_capture_boot.py PORT 40 fc_boot.txt
   ```
7. Check every line in this table.

| Line in the log | It shows |
|---|---|
| `[BOARD] pin map: M2 (Tinker-Beetle V2)` | right on a V3: the flight computer has one image for both |
| `[BOARD] pyro: ARM=44 FIRE=38/35/34/33 CONT=10/11/12/42` | the pyro pins |
| `[PYRO] Pins initialized (safe, 4 channels, single ARM)` | all outputs are off |
| `BMP585 OK. chip_id = 0x..` | the barometer answers |
| `MMC5983MA found and initialized` | the magnetometer answers |
| `ISM6HG256 found and initialized` | the IMU answers |
| `Axis signs (a part on the back): ISM6 -1 +1 -1, MMC5983MA -1 +1 +1` | the signs for parts on the back |
| `PX1105R set up (#1): 921600 baud`, ending `0 refused, 0 readbacks off` | the receiver took the setup. `found set up, left alone` in place of `set up` is as good: only the flight computer restarted |
| `GNSS found and initialized` | the receiver is in use |
| `Servo control disabled: no servo pins on this board` | right for this board (#1479) |
| `#773: board not provisioned` | expected. Nothing writes a revision to the flight computer |

There must be no `GPIO number error` and no `Flight stabilization: NOT COMPILED IN`. The second one means that the
flight stabilization submodule was not checked out when the image was built.

After 40 s, also note the `[RAWGNSS] memory` lines. They are the first real numbers for
part 2 of [#2138](https://github.com/Tinkerbug-Robotics/TinkerRocket/issues/2138), and for
[#1966](https://github.com/Tinkerbug-Robotics/TinkerRocket/issues/1966), item 7.

If you ever built this folder before the board had its own 4 MB settings, delete `build_m2/sdkconfig` and
build again.

## 6. Provision the board

1. Close the app's connection. The board may refuse a second one.
2. Open a new terminal at the top of the repository. The ESP-IDF terminal lacks `bleak`, the Python package
   this script needs. If the new one lacks it too, run `python3 -m pip install bleak`.
3. Tell the out computer that it is an M3. Replace `TR-R` with the board's full name if others are near.

   ```bash
   python3 tools/bench_ble_cmd.py --name TR-R --cmd 74 --payload 004d33
   ```
4. Move `S1` to `O`, capture the boot log again (step 2.8), and look for `#773: out computer board = M3`.

A board that already has a revision refuses the command. Put `01` in place of the leading `00` to overwrite
it, but only if the stored one is wrong.

The flight computer has no such command, so it stays unprovisioned.

## 7. Power from the pack input

Unplug USB. Connect no igniters. Use a bench supply on `J3`, pin 2 (`+`) and pin 1 (`-`), with its limit at
0.3 A. Check the polarity with a meter first.

| Do | Expect |
|---|---|
| 1. Set 4.2 V | the board stays dark and draws under 1 mA |
| 2. Raise the voltage slowly | it turns on between 6.7 and 7.2 V |
| 3. Set 8.4 V | a normal start. The app's battery voltage agrees with the meter |
| 4. Raise it to 9.5 V | the app shows 9.5 V and "Battery voltage too high", with the rail off and on, and refuses a fire test. Arm consent (`OC_ARM_EN`, out computer GPIO11) stays low |
| 5. Go back to 8.4 V | the line goes away |
| 6. Raise the voltage slowly | it turns off between 10.1 and 11.0 V, once the hold-up capacitor is empty |
| 7. Go back to 8.4 V, turn the supply off, and time how long `D8` stays lit | several seconds, on the hold-up capacitor |
| 8. Connect a real 2S pack on its normal leads | the same start. Capture the peak on `VBAT_CON` at `C9` with a scope |

More supply tests, up to a 12.6 V step, are in item 29 of
[`design-review-2026-12-01.md`](design-review-2026-12-01.md).

With USB alone the app can show a pack voltage that is not there. Judge the pack monitor on this step only.

## 8. Calibrate

Do this on the finished board, in its airframe if you can, on battery. In the app, open **Settings**, then
**General**, then **Calibration**.

1. Open **Gyro** and run the calibration with the board still.
2. Open **Accelerometer** and run the calibration. It asks for six positions.
3. Open **Magnetometer** and run the calibration, away from steel and from USB cables.
4. Check the axes. This is the first board with these sensors on the back, so the signs come from drawings.
   - Nose up: the app shows the rocket pointing up.
   - Lay it down and point it north, then east: the heading follows.
   - Roll it clockwise, seen from the tail: the roll goes the right way.
5. Take it outside and check that it gets a GNSS fix.

## 9. Open checks before the first flight

Tick a check when it passes. A failure gets its own issue.

### Power and hold-up

The hold-up capacitor (`C130`) is 2 F here. The V1 had 5 F, so the times in #1211 do not apply. The V3's are
calculated.

- [ ] **Charge curve** (#1166, #1211 item 78). Start with it empty and the rail off. The out computer's
  `[HOLDUP] +N s V_SCAP=` lines climb about 50 mV/s, say `(charged)` near 45 s, and level off near 2.5 V.
  Record the real numbers in [`holdup-tps61094-rework.md`](holdup-tps61094-rework.md).
- [ ] **Slow charge warning** (item 78). With 4.7 Ω, 2 W or more, across `C130`, the log says `NOT CHARGING`
  after 180 s. The app shows one quiet line, and it clears after the resistor comes off.
- [ ] **Missing capacitor** (#1494, item 79). Before `C130` is fitted, the log says `NOT FITTED` within about
  five readings.
- [ ] **Which processor drops first** (#1276, item 50). Pull the pack and let the capacitor run out. The flight
  computer must not reset before the out computer: both are set to 2.44 V.
- [ ] **Hold-up under load.** Pull the pack while the receiver tracks and the radio transmits. Scope `+3V3`,
  `VDD_TCXO` (`C55`) and both VDD_SPI rails (`C162`, `C163`). Log the receiver's signal levels.

### Starting and restarting

- [ ] **Cold boot** (item 74). Connect the pack: the rail stays off until **Power On**. Repeat after a power-off
  from the app.
- [ ] **Automatic restart after a power cut in flight** (item 75). Use a simulated flight. The log says
  `#1176: FC rail raised from the FLIGHT TOKEN`, and the next power cycle stays off.
- [ ] **The same restart brings up the radio and the log memory** (item 77). The flight log opens, and the LoRa
  link comes up.
- [ ] **Ground pressure after that restart** (#1150, item 83). The two `#1150:` lines appear in order, and the
  reference equals the flight computer's `ground_p=` from before the cut.
- [ ] **Restart with the blue LED lit** (item 76). `D11` is on GPIO45, which also sets the flash voltage at
  reset. Reset the flight computer while it is lit: it must come back.
- [ ] **The rail hold survives a flight computer reset** (item 51). In a simulated flight, scope `FC_EN_HOLD`
  (GPIO17) and `POWER_SWITCH` (`U30` pin 5) through a restart, a panic, a watchdog reset and a brownout. If the
  hold drops, reopen #1275.
- [ ] **Flight computer crystal, cold.** At −20 °C or lower, power-cycle 50 times.

### Pyro, with resistors only

- [ ] **Arm lines through power-on** (#1168, item 80). Scope `OC_ARM_EN` (out computer GPIO11): it stays low from
  the start. `FC_ARM` (flight computer GPIO44) may show a short weak high before the firmware starts. Record how
  long.
- [ ] **Hardware arm trip and its latch.** `INA_ALERT` (`R150`) rests at 3.3 V, and pulling it low turns `U9` off.
  Follow item 30 of [`design-review-2026-12-01.md`](design-review-2026-12-01.md) for the method, the loads and
  the limits.
- [ ] **A real fire pulse** (#1511, item 81). Fire one channel from the app into 1.0 Ω, then 0.8 Ω, 25 W parts. An
  LED proves nothing: it lights through `R73` with the arm off. The scope must show one unbroken 200 ms pulse.
- [ ] **Each terminal fires its own channel.** On `J2`, pin 5 is channel 1, pin 4 channel 2, pin 3 channel 3, pin 2
  channel 4, and pin 1 the common return.

### Radio and GNSS

- [ ] **The rocket hears the base station.** Send a command over LoRa and see the rocket act on it. No Beetle has
  done this. Scope `L_RXEN` (out computer GPIO42): high between transmissions, low during one. If it never rises,
  the out computer image is too old to drive it.
- [ ] **Out computer clock.** Measure the 40 MHz offset from a transmitted tone. Above +10 ppm, change `C20` and `C22`
  to 15 pF.
- [ ] **Bluetooth antenna match.** Tune `L1` and `C12` on a VNA.
- [ ] **GNSS signal levels**, open sky, per band: LoRa off, at 12 dBm and at 22 dBm; USB in and out.
- [ ] **GNSS antenna match.** Measure `AE1` at the `C157`/`C158` pads. Then fit the shield cover.
- [ ] **Flight computer load and memory with the receiver running**: part 2 of #2138, which also answers #1966, items
  7 to 9.

### Logging and updates

- [ ] **Power off while logging.** The flight is listed, and complete, on the next boot. The log and the radio are
  on the rail this drops, so the out computer closes the log first: scope `FC_EN_OC`, which falls only after the
  log says `power-off: storage quiesced`.
- [ ] **An update over Bluetooth with a phone connected** (#1617, item 91), on both processors.

These #1211 items are covered by the log checks above: 85 (no camera port), 86 (no servos), 87 (board name),
88 (memory lines) and 89 (radio starts on the shared bus).

## If USB does not appear

The first V1 board never appeared on USB. A second one, built with the right solder paste, did at once. The cause
was assembly, not the design, and the V3 has the same USB circuit.

If the laptop shows nothing at all, the fault is between the plug and ground: the connector's signal pins, `R41` or
`R47`, the cable, or a plug that is not fully in. No firmware or switch position can cause it.

If only the flight computer is missing, check that `D6` is lit. It has no power until step 3.

### Unpowered, nothing plugged in

| # | Measure | Expect | If wrong |
|---|---|---|---|
| 1 | Connector contact CC1 (A5) to GND, and CC2 (B5) to GND | 5.11 kΩ each | go to 2 |
| 2 | The connector side of `R41`, and of `R47`, to GND | 5.11 kΩ each | the resistor is missing or lifted |
| 3 | `R41` to `J6` pad A5, and `R47` to pad B5 | under 1 Ω | the connector's signal pins are not soldered: the likeliest fault |
| 4 | The four shell pads, and pads A1/B12 and B1/A12, to GND | under 1 Ω | the connector's ground is open |
| 5 | `J6` D+ to `U1` pin 1, and D- to pin 2 | under 1 Ω | as 3 |
| 6 | `U1` pin 10 to `U15` GPIO20 through `R38`, and pin 9 to GPIO19 through `R39` | about 27 Ω | open at `U1` or the resistor |
| 7 | `U1` pin 8 to `U32` GPIO20 through `R112`, and pin 7 to GPIO19 through `R113` | about 27 Ω | as 6, for the flight computer |

If 1 reads right, try another cable, another port and a slimmer plug. The connector sits 0.47 mm behind the board
edge, so a thick plug can stop too early.

### Powered from a USB-A to USB-C cable

This cable gives power even when 1 is wrong, so it tests the rest of the board.

| # | Measure | Expect |
|---|---|---|
| 8 | `J6` VBUS | about 5 V |
| 9 | `U21` pin 1 or 8 | a little less |
| 10 | `V_BUCK`, `L6` pad 2 | 3.47 V |
| 11 | `+3V3`, `U47` pins 9/10 | the same, less a small drop. If 10 is right and this is not, suspect `U47` |
| 12 | `U1` pin 12 | about 3.3 V |
| 13 | `U1` pin 11 | high |
| 14 | The out computer's reset pin and GPIO0 | high, unless `SW3` is held |

If all of these are right and there is still no port, inspect the two processors' pins for bridges.

The V1's full fault search, with its paste inspection and assembly notes, is in this file's history
([before 2026-12-22](https://github.com/Tinkerbug-Robotics/TinkerRocket/blob/6751c246/hardware/tinker-beetle/first-article-bringup.md)).
