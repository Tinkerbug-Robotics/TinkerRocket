# Fin layout and command mapping

The current model uses the "+" cruciform layout.  Fins are indexed in servo
order; azimuth is measured from the top slot, looking from the rear.

| Servo/fin | Azimuth | Position | pitch mix | yaw mix | roll mix |
|---:|---:|---|---:|---:|---:|
| 0 | 0° | top | 0 | −1 | +1 |
| 1 | 90° | right | +1 | 0 | +1 |
| 2 | 180° | bottom | 0 | +1 | +1 |
| 3 | 270° | left | −1 | 0 | +1 |

This is the same matrix as the flight controller's `TR_ControlMixer` with
`FIN_REVERSE_MASK = 0` and `FIN_ROLL_REVERSE_MASK = 0`.

Commands for the current model:

- pitch +2° → fin 1 **+2°**, fin 3 **−2°** (differential);
- yaw +2° → fin 0 **−2°**, fin 2 **+2°** (differential);
- roll +2° → all four fins **+2°** (common mode).

## Fixed-fin test, vertical launch, 2° pair command at T+0.5 s

No roll controller was active.

| Command | Result at T+1.5 s |
|---|---|
| pitch +2° differential | pitch rate +1.23°/s, tilt 1.19°, roll rate 0 |
| yaw +2° differential | yaw rate +2.37°/s, tilt 2.30°, roll rate 0 |
| roll +2° common | roll rate +133.5°/s, no pitch/yaw rate |

The Euler roll value in the vertical yaw test is not meaningful (gimbal lock);
the roll **rate** is the physical check and is zero.  Pitch/yaw commands do not
induce roll rate.  Pitch and yaw rates have the commanded sign.

"Same physical direction" on the right/left pair (both +2°) is a roll command,
not a pitch command.  The pitch command is differential, as above.

## Caveat

The flight logs' `FinStatus` stream was empty for the 7/5 and G74 files, so the
actual NVS fin azimuths and reverse masks could not be read from the flight data.
The profile carries no reverse masks.  The test supports the "+" layout and
zero reverse masks; if the physical servo/linkage direction differs, the
corresponding `FIN_REVERSE_MASK` / `FIN_ROLL_REVERSE_MASK` must be set to match.
