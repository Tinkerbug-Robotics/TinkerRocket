# LoRa transmit current limit: finding, supply check and bench plan

**Written 2026-12-28, part of #2157. NOT RUN YET.** Host tests and the image builds are all the fix has. No board has
been flashed with it, and the transmit power has not been measured before or after.

## The finding

The LLCC68 has an over-current limit on its transmitter (register `0x08E7`, 2.5 mA a step). RadioLib's `begin()` sets it
to 60 mA, and `setOutputPower()` saves it and writes it back, so the 140 mA the chip picks for itself never holds.
Nothing in this repository set another value. `tests_cpp/test_lora_tx_current_limit.cpp` runs the real driver and the
real RadioLib against a model of the chip. Without the fix, 60 mA is in force after `begin()`, after a second `begin()`
(the radio board's recovery), after `reconfigure()` at every power from -9 to 22 dBm, after a rolled-back one, after a
scan, and on every one of 60 frames of a hopping session. With it, 140 mA is, everywhere.

At 22 dBm the chip needs **118 mA** (Semtech LLCC68 data sheet rev 1.1, Tables 3-6 and 4-4, 868/915 MHz); at 20 dBm
84 to 102 mA. So settings from about 17 dBm up can fall short, and lower ones do not.

By how much is **not known**. The data sheet's curve of current against power puts 60 mA at roughly 7 to 8 dBm with the
amplifier set up for 22 dBm. A RadioLib user reports about 16 dBm from a 20 dBm setting with this limit. So 22 dBm may
have been no stronger than 12 dBm. That is what the bench has to say.

The fix is one call in `TR_LoRa_Comms::begin()`: `setCurrentLimit(140 mA)`. The boot line prints what the chip reads
back: `LoRa radio initialized: N dBm, transmit current limit 140.0 mA`. Firmware from before it prints no limit.

## Which image carries the radio

| Board | Image to flash |
|---|---|
| Tinker-Beetle | `out_computer` |
| Tinker-Base V1, V2 | `base_station` |
| Rocket computer V8, V9, V10 (Tinker-Mantis), base station V3 | `radio_board`, on the **LoRa daughterboard**, over its own USB-C |

On a V9 or V10 a new out-computer image alone changes nothing.

## Supply

**All of this is calculated**, from the boards' own documents and the parts' data sheets. Nothing here is measured.

The radio draws about 58 mA more at 3.3 V than under the old limit, only while it sends. A rocket's fast frame is about
102 ms long and goes out twice a second, so the average is about 12 mA.

| Board | Radio's supply | With the extra current | Hold-up |
|---|---|---|---|
| Tinker-Beetle | TPS62152 (1 A), through the hold-up bypass and U30 | The power budget already counts the radio at 110 to 130 mA: about 300 mA typical, 605 mA worst. The radio's pin falls about 13 mV more, to about 3.4 V (3.3 V at the worst load) | About 5 % shorter: 8.6 to 8.1 s at 190 mA, 5.4 to 5.2 s at 300 mA |
| Tinker-Base V2 | TPS62152 (1 A) | 250 to 300 mA peaks become about 360 mA at most. Near an empty cell the rail falls about 11 mV more | None |
| V9, V10, base station V3 | The daughterboard's own TPS62913 (3 A), from the pack | About 0.2 A in all | Not affected: the radio is not on the V10's supercap rail |

Two limits to know: the chip needs 3.3 V for the full 22 dBm, so on the Beetle's 3.0 V hold-up rail it sends less than
that; and 118 mA is the chip's figure, not one read from the module's own manual, which could not be opened.

## Bench plan

One question: does 22 dBm now reach the receiver about 10 dB stronger than 12 dBm, and does the battery current rise to
match?

### Rig

- **Transmitter:** a Tinker-Beetle V3 on its flight battery. No charges, no igniters. **Receiver:** a Tinker-Base V2.
  The same two boards, antennas and positions for every leg. The base station keeps one image throughout.
- **Attenuator (better):** both antenna ports into 80 to 100 dB in all, rated 1 W, with coax, and the boards a few
  metres apart, so that little goes round it. Never cable the boards
  together without it: the receiver's absolute maximum is +10 dBm.
- **Or on the air:** antennas on, 30 m or more apart, line of sight, both at least 1 m up and not moved. Leave the pair
  **hopping**. One fixed channel is limited to -4 dBm in the United States.
- Never send with an antenna port open. Aim for -60 to -90 dBm at the receiver.
- A phone on the rocket, for the dashboard and Start Logging. The Mac on the base station, over Bluetooth, for the
  power, and its USB console captured to a file. Both boards have a fix, so that they hop.

### Power, without a new image

Sent to the base station, which passes it to the rocket. It lasts until the next power-on.

```bash
python3 tools/bench_ble_cmd.py --name "BASE STATION NAME" --cmd 18 --payload 0c
```

```bash
python3 tools/bench_ble_cmd.py --name "BASE STATION NAME" --cmd 18 --payload 16
```

The first is 12 dBm, the second 22 dBm. Go on once the rocket's console says `UPLINK Hopping power: N dBm`.

### Steps

1. **PAUSE: the user agrees to the rig, and says go.**
2. **Before.** The rocket on firmware from before this fix; write its commit down. Start Logging. Then 12, 22, 12, 22 dBm,
   two minutes each. Stop, and save the rocket's log, the base station's log and the console.
3. **PAUSE: the user sets the board up for flashing and says go.** Read the port again first. Flash the application only.
   **Never a full flash erase**: the calibrations and settings are in there. Keep the old image to go back to.
4. Check the boot line: `transmit current limit 140.0 mA`. If it is not there, it is the wrong image: stop.
5. **After.** The same as step 2, nothing moved, the battery about as full.
6. On the last 22 dBm leg, compare the satellites' signal strength with the 12 dBm leg. If a scope is at hand, look at the
   radio's supply pin during a frame: 3.3 V or more.
7. Optional: the same on a V9, flashing the daughterboard.

### What to read

- **RSSI:** the median per leg from the base station's log (0.1 dB; the console rounds to 1 dB). Leave out
  frames on the start channel: they go out at the lower one-channel power. Use the difference between the 22 and
  12 dBm legs of one image. It does not depend on the distance or on how a connector was seated.
- **Battery current:** in the rocket's log, the median during a frame less the median between frames.

| | 22 dBm less 12 dBm, RSSI | Pack current rise at 12 dBm | Pack current rise at 22 dBm |
|---|---|---|---|
| Before, expected | -5 to +4 dB | about 20 mA | 25 to 31 mA |
| After, expected | +8 to +12 dB | the same as before | 50 to 57 mA |

The current figures are calculated for a 2S pack at about 8 V.

### What it means

- **Confirmed and fixed:** the 22 dBm step grows by 4 dB or more from before to after, the current rises with it, and the
  12 dBm legs stay within 1.5 dB.
- **The current rises, the RSSI does not:** the limit is fixed and something after the chip is not: the antenna, its
  match, or a receiver that is too close.
- **The current does not rise:** another limit. Check the boot line, then the supply pin.
- **Before already shows +8 dB or more:** the shortfall was not real on this board. The fix does no harm, but say so in
  #2157.
- **Satellites lost, a reset, or the supply pin under 3.2 V at 22 dBm after the fix:** do not fly it at 22 dBm. 12 dBm is
  the way back without a new image, picked again after each power-on.
