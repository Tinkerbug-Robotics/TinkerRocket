# 3 in Guidance Testbed: how to learn the rocket well enough to control it

**Date:** 2026-12-31, with all the CFD since 2027-01-02<br>
**Rocket:** 3 in Blue Tube Guidance Testbed, first on the H242 (about 80 m/s, 2.6 kg), then on the J350 (about 205 m/s, 2.9 kg)<br>
**Status:** a plan and a simulator model. The CFD is in, at 80 and 200 m/s: one tab at 0 to 20°, the whole rocket tilted, and both together.
**Nothing is weighed, measured on the bench or flown.**

## The short answer

1. **The tabs are 1.7 to 1.9 times stronger than first estimated:** 0.66 N per degree at 80 m/s for small movements, 0.62 at 10°, 0.59 at 15° and 0.72
   at 20° in the CFD. A tab makes only about 30 % of that force itself. Most of the rest is on the fin ahead of it.
2. **Do not fly today's law at its gain of 4, on either motor.** If the tabs are another 1.5 times stronger and the servos are quick, the H242
   shakes at 156°/s and reaches 230 m instead of 350, and the J350 shakes at 348°/s and reaches 610 m instead of 1,380. The gains below replace the ones chosen
   before the CFD, which were also too strong for the J350.
3. **Wind is still the main limit, but there is more room.** At 15° the tabs hold the rocket 3.8° off the airflow, a side wind of about 5.3 m/s
   at 80 m/s. At 20° it is about 5.7° (8 m/s). In a 4 m/s wind the simulated rocket stays within about 6 m of the pad axis, and in the 8 m/s wind
   of Dec 6 within 10 m. That is with 20° on the H242; limited to 15° it drifts 16 m in that wind.
4. **One set of gains flies both motors**, now that the tilt hold falls with speed like the command gain. Servo lag up to 75 ms is acceptable
   with it, on both motors. 100 ms is thin.
5. **Fly the J350 with the tabs limited to 15°.** At its top speed 20° takes more than the servo's listed stall torque, 15° takes 63 % of it
   (see "Hinge torque on the J350").
6. **Near 200 m/s the tabs are weaker than speed squared says,** because the air breaks away from them: 53 to 71 % of it from 10° up, and all of it at 5°.
   The same gains still fly the J350. It drifts more, and it does not shake.
7. **The measurements to get next** are the servo's lag and play and the mass and balance point, all on the bench. The H242 flight then checks them,
   and the J350 waits for that check.

## What the CFD gave at 80 m/s

Fine mesh, moments about the nose tip, straight case taken off. One tab moved:

| Tab | Hinge gap in the mesh | Side force | Per degree | Acts at, from the nose | Extra drag | Twist | Hinge torque |
|---|---|---|---|---|---|---|---|
| 5° | open | 3.30 N | 0.66 N | 1.315 m | 0.19 N | 0.20 N m | 0.08 kg cm |
| 10° | open | 6.16 N | 0.62 N | 1.311 m | 0.54 N | 0.37 N m | 0.23 kg cm |
| 15° | open | 8.84 N | 0.59 N | 1.310 m | 1.15 N | 0.52 N m | 0.50 kg cm |
| 20° | open | 14.33 N | 0.72 N | 1.311 m | 2.16 N | - | 0.73 kg cm |
| 15° | sealed on purpose | 11.36 N | 0.76 N | 1.309 m | 1.07 N | - | 0.36 kg cm |
| 20° | closed along the hinge by the mesh | 14.68 N | 0.73 N | 1.309 m | 2.09 N | 0.87 N m | 0.70 kg cm |

- **Not a straight line:** the first three steps of 5° add 3.3, 2.9 and 2.7 N, the last one 5.5 N. The model follows this curve. A 15° case with finer
  cells in the gap gave 9.05 N, so the jump after 15° is not a fault of the coarser mesh.
- **Between 15 and 20° the force climbs by 1.10 N per degree,** 1.7 times the slope of small movements. A rocket that holds its tabs there against the wind
  feels that slope. The gains are checked for it (see "How close is it to swinging").
- **The hinge gap matters most at 15°:** sealing it adds 28 % there, and only 2 % at 20°. Build the gap as drawn.
- **With the rocket tilted against its tabs** the force changes: +4 % at 10° of tab and 5° of tilt, -5 % at 20° and 5°, and -17 % at 20° and 10°
  (that run was 690 of 900 steps done). The model leaves this out. It makes the largest wind the tabs can hold a little smaller.

The whole rocket:

| Case | Result | First estimate | The model now |
|---|---|---|---|
| 5° angle of attack | 34.2 N at 1.143 m | 32.2 N at 1.144 m | 34.2 N at 1.143 m |
| 10° angle of attack | 69.2 N at 1.128 m | - | 71.7 N at 1.124 m |
| 5° at 200 m/s | 223.6 N at 1.153 m | - | 213.8 N at 1.143 m |
| Straight, drag | 9.04 N, coefficient 0.452 | 0.40 | 0.40, because the GTV Blue flew with 0.58 of its CFD drag |

- **Body lift:** the middle of the tube, away from nose and fins, makes 1.30 N per metre at 5°. That is a factor of 0.54, where 0.7 was assumed.
- **The model holds at 10°:** its pull back into the airflow is 2 % too strong there. At 200 m/s the CFD's is about 7 % stronger than the model's.
- **Damping:** the force along the length gives 0.9 to 1.0 times the textbook value the model uses, so that stays.

## What the CFD gave at 200 m/s

Hinge gap open, straight case taken off. "Share" is against the force at 80 m/s times speed squared (x6.25):

| Tab | Side force | Share | Hinge torque | Share |
|---|---|---|---|---|
| 5° | 19.9 N | 96 % | 0.57 kg cm | 110 % |
| 10° | 20.4 N | 53 % | 1.36 kg cm | 94 % |
| 15° | 35.4 N | 64 % | 2.66 kg cm | 86 % |
| 20° | 63.8 N | 71 % | 4.65 kg cm | 102 % |

- **Why:** from somewhere between 5 and 10° the air breaks away from the low-pressure side of the tab. From 5 to 10° the force hardly grows at all.
- **It sets in late:** at 140 m/s a tab at 10° still has 93 % of its force. The model takes 18 % of the loss at 140 m/s and all of it at 200 m/s, at every angle.
- **It is not the solver:** the same solver at 80 m/s gives 5.85 N at 10°, against 6.27 N with the first one. A run that follows the flow in time at 200 m/s
  gives 22.1 N, against 21.6 N (straight case not taken off). Another turbulence model or mesh was not tried, so the size of the loss is less certain than
  the forces at 80 m/s.
- **A tilted rocket loses less:** with the rocket 5° off the airflow, a tab at 10° working against the tilt keeps 79 %. The model uses the straight rocket,
  which is the careful side for drift.
- **What it does to the J350's drift,** with the 15° limit:

| Flight | No loss (speed squared) | Loss as on a tilted rocket | **Loss as computed** | Half as much again |
|---|---|---|---|---|
| 4 m/s of wind | 5.6 m | 5.8 m | **6.0 m** | 6.2 m |
| 8 m/s, the wind of Dec 6 | 8.7 m | 9.2 m | **10 m** | 11 m |
| 8 m/s, tabs x0.8 and thrust line 3.5 mm off | 17 m | 20 m | **24 m** | 28 m |

## What matters, from simulated flights

Each row changes one number to its low and its high value, flies the whole flight, and reads the largest distance from the pad axis
while steering. Wind is 3.5 to 4.3 m/s above 10 m, except in the wind rows. One flight per value.
The H242 flies with a tab limit of 20° and the J350 with 15°.

| What was changed | From / to | H242: offset, m (4.4 with today's numbers) | J350: offset, m (6.0 with today's numbers) |
|---|---|---|---|
| Wind | half / twice | 3.8 / 7.8 | 4.8 / 10.0 |
| Tab force | x0.8 / x1.5 | 5.7 / 3.1 | 9.1 / 2.8 |
| Thrust line off the balance point | 0 / 3.5 mm | 3.6 / 5.0 | 3.9 / 8.2 |
| Centre of pressure | 15 mm forward / 17 mm aft | 4.0 / 4.9 | 5.2 / 7.2 |
| Mass | -5 % / +5 % | 4.1 / 4.9 | 5.9 / 6.1 |
| Body lift | 0.1 / 0.9 | 4.8 / 4.2 | 6.4 / 5.7 |
| Fin force | -6 % / +5 % | 4.3 / 4.5 | 5.7 / 6.3 |
| Tab force lost near 200 m/s | x0.45 / x1.5 | 4.4 / 4.4 | 5.8 / 6.2 |
| Servo lag | 25 / 110 ms | 4.3 / 4.5 | 5.9 / 6.2 |
| Balance point | 20 mm forward / aft | 4.6 / 4.3 | 6.3 / 5.7 |
| Inertia | -12 % / +12 % | 4.4 / 4.4 | 6.0 / 6.0 |
| Drag | -32 % / +17 % | 4.4 / 4.4 | 6.2 / 5.9 |
| Pitch damping | x1 / x2.3 | 4.4 / 4.5 | 6.0 / 6.2 |
| Hinge play | 0 / 2° | 4.4 / 4.5 | 6.4 / 5.7 |
| Tab force at 20° | 11.8 / 14.7 N | 4.4 / 4.4 | 6.0 / 6.0 |
| Fins tilted one way 0.5° | no / yes | 4.4 / 4.4 | 6.0 / 6.0 |
| Tab limit | 15 / 20° | 5.1 / 4.4 | 6.0 / 5.1 |
| Three at once | wind twice, tabs x0.8, thrust line 3.5 mm off | 17.1 | 23.7 |
| Tabs held straight, no steering | | 63.7 | 203.0 |

Balance point and inertia look harmless here, but they still have to be measured. They decide how the flight data is read: on Dec 6,
15 mm of doubt in the distance from balance point to centre of pressure moved the fitted tab force by about 14 %.

## Every quantity: value, doubt and best source

"Importance" combines the table above with the swing check further down.

| Quantity | Today | Range | Best source | Then checked by | Importance |
|---|---|---|---|---|---|
| Tab force, each tab, at 80 m/s | 0.66 N per degree for small movements (CFD), 0.59 at 15° | 0.53-0.99 | H242 flight | - | **High** |
| Tab force at 20°, 80 m/s | 14.3 N (CFD) | 11.8-14.7 | H242 flight | - | Medium |
| Tab force on a tilted rocket, 80 m/s | taken as the same | +4 to -17 % (CFD) | H242 flight | - | Medium |
| Tab force lost at 200 m/s | 4 % at 5°, 47 % at 10°, 36 % at 15° (CFD) | 0.45 to 1.5 times that | J350 flight | - | Medium for the J350 |
| Where the tab force acts | 1.311 m from the nose tip (CFD) | 1.300-1.340 | H242 flight | - | Low |
| Force from angle of attack | 18.6 per radian, body lift apart (CFD) | 17.5-19.6 | H242 flight | - | Medium |
| Centre of pressure | 1.165 m from the nose tip, body lift apart (CFD) | 1.150-1.182 | H242 flight | - | **High** |
| Body lift (grows with angle squared) | 0.54 (CFD) | 0.1-0.9 | H242 flight | - | Low |
| Pitch damping | 1.0 x textbook | 1.0-2.3 | H242 flight with tab pulses | GTV Blue gave 2.3-2.4 | Low for drift, medium for swing |
| Drag coefficient | 0.40 | 0.27-0.47 | H242 coast | CFD | Low |
| Mass, H242 launch / burnout | 2.55 / 2.43 kg | ±5 % | kitchen or luggage scale | - | Medium |
| Mass, J350 launch / burnout | 2.93 / 2.57 kg | ±5 % | scale | - | Medium |
| Balance point, H242 launch / burnout | 0.795 / 0.770 m | ±20 mm | balance test | - | High for reading the flight |
| Balance point, J350 launch / burnout | 0.843 / 0.789 m | ±20 mm | balance test | - | High for reading the flight |
| Inertia in pitch, H242 launch / burnout | 0.52 / 0.49 kg m² | ±12 % | swing test | - | High for reading the flight |
| Inertia in pitch, J350 launch / burnout | 0.57 / 0.50 kg m² | ±12 % | swing test | - | High for reading the flight |
| Inertia in roll | 0.0045 kg m² | 0.0035-0.006 | swing test | H242 flight | Low |
| Servo lag, command to tab | 75 ms (65 lag + 10 delay) | 25-110 ms | bench | H242 flight | Low on the H242, **high on the J350** |
| Servo speed | 460°/s unloaded | 300-460 | bench, under load | - | Low |
| Servo stall torque | 4.6 kg cm at 7.4 V | 4.0-4.6 | shop listing of the Corona DS-239HV | bench, at the flight voltage | **High on the J350** |
| Hinge torque, 15° | 0.50 kg cm at 80 m/s, 2.66 at 200 m/s (CFD) | ±20 % | bench, with the load on | - | Low on the H242, medium on the J350 |
| Hinge play | 0.5° | 0-2° | bench | - | Low up to 2° |
| Hinge gap | open, as drawn | sealed gives x1.28 the force at 15°, x1.02 at 20° (CFD) | measure the built gap with feeler gauges | - | **High**: the gap you build must match the CFD |
| Thrust line off the balance point | 2 mm | 0-3.5 | bench check of the motor tube, then H242 flight | GTV Blue: 1.7 and 2.9 mm | Medium |
| Roll per degree of tab | tab force at 60 mm radius (CFD) | 50-75 mm | H242 flight | - | Low |
| Gyro and accelerometer bias | not checked for this board | - | 5 minutes at rest before the flight | pad data | Low |
| Sensor and computer delay | a few ms | - | flight-computer log | - | Low next to the servo |

**The real tabs could be stronger still.** Refitted with the CFD's force at angle of attack, the Dec 6 flight asks for 0.76-0.81 N per degree on the
GTV Blue. The CFD gives 0.82-0.84 there with the hinge gap closed and 0.55-0.60 with it open. The 3 in number is from the open gap, so x1.4
would not surprise me, and the range goes to x1.5. The caveats are one flight and estimated masses.

## Bench tests you can do at home

Record every reading, not only the average. Total time is about one afternoon plus the servo jig.

### 1. Weigh and balance (30 minutes)

You need a scale good to 5 g, a round rod or broom handle, and a tape measure.

1. Build the rocket ready to fly: battery, parachute, wadding, camera, tracker.
2. Do not use a live motor. Load the casing with sand or metal so its mass and its own balance point match the loaded motor.
3. Weigh it. Balance it across the rod and mark the tube. Measure from the nose tip to the mark, three times.
4. Repeat with the empty casing (burnout).
5. Do both motors.

**Good enough:** mass ±25 g, balance point ±3 mm.

### 2. Inertia by a swing test (1 hour)

You need two equal strings about 1.5 m long and a stopwatch.

1. Hang the rocket level from both strings, 0.8 m apart, each 0.4 m from the balance point. The strings must hang parallel.
2. Turn the nose about 10° sideways, so the rocket twists about its middle, and let go. It must not swing like a playground swing.
3. Time 20 full twists. Do it three times. Expect about 2.8 s per twist.
4. Compute, with mass m in kg, string spacing d and length L in metres, and T the time of one twist in seconds:

       inertia = m x 9.81 x d² x T² / (158 x L)          (158 = 16 pi²)

5. For roll, hang the rocket nose up from two strings on opposite sides of the tube, 80 mm apart, and do the same. Expect about 2.6 s.

**Good enough:** T within 1 %, which is 2 % on the inertia. Do it in the launch and the burnout state.

### 3. Servo lag (the one that needs a small jig)

The delay between command and tab cannot be read from the app, because Bluetooth adds its own delay. Use a small Arduino instead.

1. Mount the servo and one tab as in the rocket, on the flight battery voltage. Glue a 100 mm straw to the tab as a pointer over a
   paper protractor.
2. Program the Arduino to send the servo pulses at 333 Hz, as the flight computer does, and to switch an LED on in the same instant
   it changes the angle.
3. Film the LED and the pointer together at 240 frames per second. One frame is 4 ms.
4. Steps, ten of each: 0 to 5°, 0 to 15°, -15 to +15°.
5. Then slow waves of ±5° at 1, 2.5 and 6.5 Hz. The last two are the rocket's own swing on the H242 and the J350.
6. Repeat with a load on a thread 30 mm behind the hinge line: 170 g is about 15° at 80 m/s, and 1 kg is about 15° at 200 m/s.

Read from the film: time until the tab starts to move (delay), time until it has done 63 % of a step (delay plus lag), the
fastest speed, and how far the tab trails the command in the waves.

**Good enough:** ±5 ms. **Pass:** 75 ms or less from command to 63 %, with the load on.

### 4. Play, stiffness and zero (30 minutes)

1. Servo on, command 0°. Push the trailing edge each way with a finger, lightly. Measure the free movement: 0.9 mm at the
   trailing edge is 1°.
2. Hang 170 g, then 1 kg, on the thread. Record how many degrees the tab gives way.
3. In the app's servo test, command -20, -10, 0, +10 and +20° on each tab and measure the real angle with a printed template.
4. Measure the hinge gap at -20, 0 and +20° with feeler gauges.
5. **Before anything is glued,** move each tab by hand through the full 20° both ways and feel for rubbing. The drawn gap at 20° is only 0.12-0.14 mm, about
   as fine as a print can hold. A tab that rubs loads the servo and feels like play.

**Good enough:** angles ±0.5°. **Pass:** play under 2°, less than 2° of give under the load, zero within 0.5°.

### 5. Motor tube straightness (15 minutes)

Slide a straight 500 mm dowel or tube into the motor mount. Roll the rocket on two V-blocks and measure how much the far end of the dowel
wobbles. The tilt of the thrust line is half the total wobble over the length. **0.2° is already about 2 mm at the balance point.**

### 6. Directions (15 minutes, before every flight)

With the fin ground test on, tilt the nose toward each side and twist the rocket. Write down which way each tab moves and compare with
the expected table. A reversed tab is the one mistake no gain survives.

**Not worth doing at home:** measuring tab force on a car. At 27 m/s a tab at 15° makes about 100 g of force, in disturbed
air. The CFD and the flight are both better.

## The H242 flight

**Purpose:** learn tab force, stability and damping, and check the servo. Holding position is secondary.

**Conditions:** wind 4 m/s (9 mph) or less at 10 m height, little gusting, and the same rail and tab limit as in the simulation.

**Log:**

- The flight computer's 500 Hz identification record. It has speed, angles, turn rates and the command to every tab. Leave the motion
  sensor's rate at 3840 Hz or lower, because above that this record is skipped.
- Fin status and servo current. The real tab angle is **not** measured, so a small camera looking at one tab is worth
  its 20 g if there is room.
- Wind at the pad every 10 s from 5 minutes before launch, and the drift under the parachute.
- Weigh the rocket again after landing, with the empty casing.

### Are small deliberate tab movements worth it?

**Yes.** The flight computer can do them (off until set). I flew 60 made-up H242 flights in one plane, with random gusts and sensor noise, and
fitted each one the way the Dec 6 flight was fitted:

| Tab pulses in the coast | Doubt in tab force | Centre of pressure | Damping | Servo lag | Extra drift |
|---|---|---|---|---|---|
| Before the flight | 21 % | 17 mm | 48 % | 15 ms | |
| None | 13 % | 13 mm | 55 % | 14 ms | 0 |
| One pair of 8° | 6 % | 9 mm | 13 % | 8 ms | 0.1 m |
| **Three pairs of 4°** | **6 %** | **9 mm** | **17 %** | **9 ms** | **0.1 m** |
| Three pairs of 8° | 4 % | 8 mm | 9 % | 6 ms | 0.1 m |
| Three pairs of 12° | 3 % | 7 mm | 6 % | 5 ms | 0.1 m |

- **What to fly:** +4° for 0.25 s, then -4° for 0.25 s, starting 2.9, 3.9 and 4.9 s after launch, at about 62, 51 and 40 m/s. With the stronger tabs
  this teaches as much as the 8° planned before the CFD. The flight computer does each pair on pitch first and then on yaw.
- **Skip the pulse** if the tilt is above 20° or the speed is below 30 m/s.
- The flight without pulses is still useful, but it only cuts the doubt in tab force from 21 to 13 %, and it says nothing about damping or
  servo lag.
- Real flights will do worse than this table, because the real rocket will not match the model's form exactly.

### Reading the flight afterwards

Do it in this order, so each step rests on something already known:

1. **Drag and thrust** from the accelerometer along the body, in boost and coast.
2. **Roll:** strength and damping, with the existing `id_roll_fit.py`.
3. **Pitch and yaw together:** fly the logged tab commands through the model, and adjust it until attitude, turn rate and sideways
   speed agree. This is what `fit_gtv_blue_20261206.py` does for the GTV Blue; it needs a copy for this rocket. Hold mass, balance
   point, inertia and servo lag at the measured values. Hold the force and centre of pressure at angle of attack to the CFD. Let tab force,
   damping, thrust offset and wind move.
4. **Check the wind** the fit asks for against the parachute drift. If they differ by more than 1.5 m/s, do not trust the tab force.
5. **Let the centre of pressure move ±10 mm** and see how far the tab force follows. That is its real doubt.
6. **Put the results** in `vehicle_estimate.json`, with the new, smaller ranges, and rerun the margin and sensitivity scripts.

## Control law and gains

The proposed law is the simulator's new law from the GTV Blue work, with one change: the command gain and the tilt hold fall at high speed.
One set of numbers serves both motors, and would serve others in this airframe:

| Part | What it does | Gain | App field |
|---|---|---|---|
| Command gain | tab per wanted sideways acceleration | 2.5° per m/s² | Accel→Fin |
| Speed where it starts to fall | above it, the command gain and the tilt hold fall with speed squared | 79 m/s (so the command gain is 0.4 at 200 m/s) | Gain Falls Above |
| Rate damping | tab against the turn rate, falling with speed squared | 34° per rad/s at 35 m/s | Rate Damping |
| Tilt hold, motor burning only | tab against the lean | 34° per rad (0.6° per degree) | Boost Tilt Hold |
| Tab limit | | 15°. 20° is fine for an H242 flight (see "Hinge torque on the J350") | Max Fin |

What counts is gain times tab force, so stronger tabs need smaller gains. **If the flight changes the tab force by more than a quarter, work them
out again.** They are in one place, `PROPOSED` in `testbed_3in.py`, and a test compares them with the calculation below.

### Where the gains come from

The numbers of the app's **Airframe** page (on each rocket's page), from CFD, the bench and the motor's data sheet. The app works out the gains
and checks them. On the computer, the same calculation is `python3 scripts/airframe_gains.py --testbed-3in` (or any airframe file; `--template`
prints an empty one). For this rocket:

| Airframe page | Value | From |
|---|---|---|
| CFD speed | 80 m/s | CFD |
| One tab: angle, side force, acts at | 5°, 3.304 N, 1311 mm | CFD `gap_A5_V80`, straight case taken off |
| Whole rocket: tilt, side force, acts at | 5°, 34.2 N, 1143 mm | CFD `tilt5_A0_V80`, straight case taken off |
| Body diameter, nose cone length | 80.6 mm, 212 mm | drawing |
| Servo lag | 75 ms | estimate, **bench test** |
| Hinge torque, at tab angle, stall torque | 0.498 kg cm, 15°, 4.6 kg cm | CFD `gap_A15_V80`, shop listing |
| H242: mass, balance, inertia at launch / burnout | 2551 / 2434 g, 795 / 770 mm, 0.521 / 0.488 kg m² | OpenRocket, **to be weighed** |
| H242: average thrust, top speed | 153 N, 80 m/s | motor data, simulator |
| J350: mass, balance, inertia at launch / burnout | 2933 / 2572 g, 843 / 789 mm, 0.568 / 0.504 kg m² | OpenRocket, **to be weighed** |
| J350: average thrust, top speed | 395 N, 208 m/s | motor data, simulator |

The rules behind them, the same for every airframe (`control/airframe_gains.py`):

- **Command gain 2.5**, falling above the speed where the tabs give 60 % of the sideways acceleration asked for.
- **Rate damping** that slows a turn at 9.6 per second. **Tilt hold** worth 17 % of the rocket's own pull into the airflow.
- **Check:** every speed of every motor, tabs 20 % weaker to 50 % stronger, and balance point and centre of pressure half a body diameter closer
  or further apart. The reserve must be at least x2, and a swing must keep three quarters of the bare rocket's own damping ratio.
- **If a motor fails,** all three gains come down together, to a quarter at the least. If that fails too, the app gives no gains.
- **Max Fin** takes at most 80 % of the servo's stall torque at the top speed, and never more than the angle the torque was entered for. The page holds
  one torque for all motors, so the fastest one sets it: 15° here. For an H242 flight alone, set 20° by hand, and set it back before the J350.

**CFD runs a new airframe needs,** all at one speed: one tab at 5, 10 and 15° and at Max Fin, the rocket tilted 5 and 10°, and tilted 5° with a tab
at 15°. The app takes the 5° runs and the hinge torque at Max Fin; the others show whether the forces stay in proportion. Above about 150 m/s, repeat
one tab at 5 and 10° and at Max Fin and the 5° tilt at the top speed. Here the air broke away from the tab there, and it lost up to half of the force that
speed squared gives. Up to 140 m/s speed squared was right to 7 %, and for the hinge torque to about 15 % at every speed.

### How close is it to swinging, and how much servo lag is allowed?

Every rocket swings about its balance point like a weathervane: 2.7 times a second on the H242 at 78 m/s, and 6.7 times a second on the J350 at
200 m/s. A control law can calm that swing or feed it. The table gives two numbers, each the worst of all speeds and of six versions of the
rocket (tabs x0.8 to x1.5, balance point and centre of pressure moved):

- **Damping ratio:** how fast the swing dies. 0.1 means it halves in about one swing. The bare rocket has 0.12-0.13. Below zero, it grows.
- **Reserve:** how many times stronger the tabs could be before the swing grows. I would want at least x2.

| Servo lag, total | H242, proposed | H242, today's law, gain 4 | J350, proposed | J350, gains from before the CFD | J350, today's law, gain 4 |
|---|---|---|---|---|---|
| 20 ms | 0.25, x8 or more | grows | 0.15, x8 or more | 0.14, x8 or more | grows |
| 50 ms | 0.17, x8 or more | grows | 0.11, x7.2 | 0.09, x6.8 | grows |
| **75 ms** (today's estimate) | **0.11, x3.7** | grows | **0.10, x5.1** | 0.04, x1.4 | grows |
| 100 ms | 0.08, x2.5 | grows | 0.09, x4.0 | grows | grows |
| 150 ms | 0.05, x1.7 | grows | 0.08, x2.4 | grows | grows |

- **The H242's numbers are lower than in the first version of this plan** (0.16 and x7.2 at 75 ms). That one left out the last moment of the burn,
  the hardest one: top speed, the lightest rocket, and the tilt hold still on.
- **Acceptable lag:** 75 ms on both motors, measured under load. 100 ms is thin on both. Aim for 50 ms.
- **"Grows" is the worst version, not always the one expected.** With the CFD's own tab force and a 75 ms servo, today's law still flies in the
  simulator, with tabs busy and turn rates two to three times higher (12 to 16°/s on average). On the J350 the calculation already says that the swing
  grows there, so that flight is luck, not margin.
- **What growing looks like,** with tabs x1.5 and a quick 25 ms servo:

| Flight | Average turn rate | Largest lean | Altitude |
|---|---|---|---|
| H242, today's law, gain 4 | 156°/s | 29° | 229 m |
| H242, proposed | 5°/s | 12° | 352 m |
| J350, today's law, gain 4 | 348°/s | 45° | 609 m |
| J350, proposed | 7°/s | 9° | 1,380 m |

(In 4 m/s of wind. With tabs x1.5 and the 75 ms servo expected, the proposed law gives 5°/s and 12° on the H242, 7°/s and 9° on the J350. Today's law
gives 36°/s and 23°/s.)

- **The tab force does not grow evenly with the angle,** so the table above, which takes the same factor at every angle, is not the whole story. The
  proposed law on each stretch of the CFD's curves:

| Stretch | Slope, against small movements | H242, 75 ms | J350, 75 ms |
|---|---|---|---|
| 5 to 10° at 200 m/s | x0.02 | 0.13, x8 or more | 0.12, x8 or more |
| 0 to 5° at 80 m/s | x1.00 | 0.13, x5.4 | 0.11, x7.5 |
| 15 to 20° at 200 m/s | x1.37 | 0.12, x4.0 | 0.10, x5.5 |
| 15 to 20° at 80 m/s | x1.66 | 0.11, x3.3 | 0.09, x4.5 |
| twice the slope of small movements | x2.00 | 0.10, x2.7 | 0.09, x3.8 |

  The steepest stretch is fine on both motors, with room for a steeper one. On the flat one the tabs add no damping and the rocket keeps its own, so
  it does not shake, but it drifts.
- **The fixed command gain is the problem, not servo lag by itself.** With the fixed gain a quicker servo can even make it worse.
- **Falling from 35 m/s instead of 80 is too weak.** The H242 then drifts 15 m instead of 4, and the J350 52 m instead of 6.
- **Vibration:** the rate damping passes gyro shake on to the servos. On the Dec 6 record (200 samples a second) it would be about
  0.4° of tab. The raw log and this rocket's own vibration are not checked.

### Hinge torque on the J350

Torque grows faster than the tab angle, and with speed squared. The CFD at 200 m/s, brought to the J350's top speed, against the servo's listed stall
torque:

| Tab | At 200 m/s (CFD) | At 208 m/s | Share of 4.6 kg cm (7.4 V) | Share of 4.0 kg cm (6.0 V) |
|---|---|---|---|---|
| 5° | 0.57 kg cm | 0.6 kg cm | 13 % | 15 % |
| 10° | 1.36 kg cm | 1.5 kg cm | 32 % | 37 % |
| **15°** | 2.66 kg cm | 2.9 kg cm | **63 %** | **72 %** |
| 17° | between two cases | 3.7 kg cm | 81 % | 93 % |
| 20° | 4.65 kg cm | 5.0 kg cm | 109 % | 126 % |

**So fly the J350 with Max Fin at 15°.** The servo cannot hold 20° there. The lower limit adds 1 m of drift in 4 m/s of wind, and 5 m (18 to 24 m) in
the hardest case of the table.

The proposed law asks for much less: at most 12° above 150 m/s, in the hardest case flown.

| J350 flight | Largest hinge torque |
|---|---|
| Proposed law, 4 m/s wind | 0.7 kg cm |
| Proposed law, Dec 6 wind | 0.8 kg cm |
| Proposed law, Dec 6 wind, tabs x0.8 and thrust line 3.5 mm off | 1.1 kg cm |
| Today's law, gain 4, 4 m/s wind | 1.9 kg cm |
| Today's law, gain 4, tabs x1.5, quick servo, shaking | 2.6 kg cm, or more if a stronger tab also loads its hinge more |

**The H242 can use 20°.** At 80 m/s that takes 0.73 kg cm, 16 % of stall. In the wind of Dec 6 it cuts the drift from 16 to 8 m; in 4 m/s of wind it hardly
matters (5 and 4 m).

## What has to be true before each flight

### Before the H242

- [x] CFD at 80 m/s for 0 to 20° of tab and for 5 and 10° angle of attack, in `vehicle_estimate.json`.
- [ ] Tab force between 0.53 and 0.99 N per degree for small movements. Outside that, choose the gains again.
- [ ] The new law set in the flight computer with the gains above, worked out again in the app from the measured numbers. **Not today's law at gain 4.**
- [ ] Mass, balance point and inertia measured in both states.
- [ ] Servo lag 75 ms or less under load (100 ms at the most), play under 2°, all four zeros within 0.5°.
- [ ] Built hinge gap the same as the one in the CFD, and no tab rubbing up to 20°.
- [ ] `margins_3in_testbed.py` with the measured numbers: damping ratio at least 0.10 and reserve at least x2.
- [ ] Tab directions checked with the fin ground test, on the day.
- [ ] Wind 4 m/s or less.
- [ ] The flight computer's output compared with the simulator's on the same recorded input.

### Before the J350

- [ ] The H242 flight fitted, with tab force known to about ±15 % and the fitted wind agreeing with the parachute drift.
- [x] CFD at 200 m/s finished: tab force, hinge torque, and centre of pressure at angle of attack.
- [ ] Max Fin at 15°. Largest hinge torque in the simulated flights under half the servo's stall torque (it is 1.1 kg cm, a quarter).
- [ ] The servo holds 2.9 kg cm on the bench, at the voltage it gets in the rocket.
- [ ] Servo lag measured with that torque on, 75 ms or less.
- [ ] Command gain that falls with speed in the flight computer, and already flown on the H242. **Do not fly the J350 on the fixed gain of 4.**
- [ ] Margins with the fitted model: damping ratio at least 0.10 and reserve at least x2 at every speed.
- [ ] Mass, balance point and inertia measured with the J350 dummy motor.
- [ ] Wind 4 m/s or less for the first one. In the 8 m/s wind of Dec 6 the simulated rocket stays within 10 m and leans up to 22°.

## What the flight computer needs

**Written on 2026-12-31** ([pull request 2234](https://github.com/Tinkerbug-Robotics/TinkerRocket/pull/2234)), with every new setting at zero, which is exactly
today's law. It has not run on a board. The CFD and bench results only set the numbers: `docs/architecture/flight-computer.md` has the settings. The
steering library (`TR_FlightStabilization`) did not change. What was needed:

| Change in the flight computer | Needed for | Size |
|---|---|---|
| Command gain and tilt hold fall with speed squared above a set speed | J350, and one set of gains for every motor | one line where each gain is used |
| Rate damping | both, for the reserve | a few lines; turn rates and speed are already there |
| Tilt hold while the motor burns | mostly the H242 | a few lines; attitude and the burnout flag are already there |
| Four new settings: that speed, rate damping, tilt hold, and pulse size (0 = off) | all of it | the largest part: stored settings with range checks, the settings message through both computers, the app, and the log |
| Log the gain really used, not the setting | reading the flight | one line in the 500 Hz record |
| Fin ground test runs the new terms too | direction check | today it checks lean only, so a wrong sign on the turn rate would not show |
| Tab pulses in the coast, off by default | H242, optional | a small timer with the tilt and speed limits from above |

The simulator's `control/rate_tilt.py` is the reference for the signs. A test on the computer should give both the same recorded input and compare the
outputs.

**Settings that already exist and have to be right:** station-keeping law selected (the factory default is the other one), tab limit 15° (the default; 20° is fine on the H242), command gain (Accel→Fin) 2.5 (default 4), and
tilt limits above the default 15 and 20°. The simulated rocket leans 6 to 12° in 4 m/s of wind, and up to 22° in 8 m/s. Steering switches off for
the rest of the flight once the limit is passed. The simulations used 45°.

### With the new settings left at zero

Only the fixed command gain would change, in the app. Simulated in 4 m/s of wind (in brackets: 8 m/s), reserve at 75 ms of servo lag and at 20 ms:

| Flight | Drift | Reserve, 75 ms | Reserve, 20 ms |
|---|---|---|---|
| H242, proposed law | 4 m (8) | x3.7 | x8 or more |
| H242, today's law, gain 4 | 3 m | **grows** | **grows** |
| H242, today's law, gain 1.5 | 10 m (14) | x2.1 | x1.5 |
| H242, today's law, gain 1 | 16 m (26) | x3.2 | x2.3 |
| J350, proposed law | 6 m (10) | x5.1 | x8 or more |
| J350, today's law, gain 1 | 7 m (10) | x2.0 | x1.2 |
| J350, today's law, gain 0.5 | 15 m (30) | x3.9 | x2.3 |

So settings alone can still fly the H242 at a gain of 1, for about four times the drift. Gain 3, which this plan allowed before the CFD, is too much.

## What each CFD result changed

| Case | Number | What it did |
|---|---|---|
| `gap_A0_V80`, `comp_A0_V200` | zero-tab forces, drag | taken off all the others. Drag at 200 m/s is 4 % above speed squared |
| `gap_A5`, `A10`, `A15_V80` | tab force and where it acts, hinge torque, roll per tab | the force was above the first range, so the gains came down |
| `open_A20_V80` | force at 20° | 14.3 N instead of the 11.1 N taken before. `gap_A20_V80`, with the hinge line closed by its mesh, gives 14.7 |
| `open_A15_V80` | force at 15° with finer cells in the gap | 2 % higher, so the curve stays |
| `closed_A15_V80` | force with the gap sealed | +28 %, inside the range the gains are checked for |
| `tilt5_A0`, `tilt10_A0_V80` | force at angle of attack, centre of pressure | set at 5°, and right to 4 % at 10° |
| `tilt5_A10`, `tilt5_A20`, `tilt10_A20_V80` | tab force on a tilted rocket | +4, -5 and -17 %. Left out of the model |
| `comp_A5` to `A20_V200`, `comp_A10_V140` | tab force and hinge torque on the J350 | the model's tab force now changes with speed; 15° tab limit |
| `comp_A10_V80`, `cta3_A10_V200` | is the loss at 200 m/s the solver? | no |
| `ctilt5_A0`, `ctilt5_A10_V200` | tilted rocket at 200 m/s | 7 % more pull into the airflow; the tab loses 21 % instead of 47 |

Still to come from the Linux computer, and not needed for the gains: the last 210 steps of `tilt10_A20_V80` and the cases at 25°.

## Two ways to get more wind resistance

These are your design choices, not part of this plan. Rough sums from before the CFD. It shows that about half of a tab's force sits on the fin
ahead of it, so smaller fins also cost tab force, and the first gain below is smaller than it says:

- **Smaller fins, same tabs.** 25 % less fin area would let the tabs hold about 1.4 times the angle, and the rocket would still be about 4.4 calibers
  stable. 40 % less would give about 1.9 times and 3.9 calibers. This counts only the change in fin lift.
- **Larger tabs.** Force and hinge torque both grow. Fine on the H242, but it makes the J350 servo problem worse.

Weight in the tail helps little: 200 g at the fins gives only about a tenth more.

## What I could not settle

- **Tab force.** The CFD curve is one method on one mesh. Open-gap CFD and the Dec 6 flight differ by about 1.3-1.4 times on the GTV Blue, and I do not know why. The 3 in CFD alone will not
  settle it; the H242 flight should.
- **How much tab force is lost near 200 m/s.** The CFD says about half at 10°, but the way air breaks away is what this kind of CFD is worst at. Between
  80 and 200 m/s only 10° at 140 m/s was computed. The J350 flight is the real test.
- **Where between 15 and 20° the force climbs.** 1.10 N per degree is the average; part of it could be steeper. The gains have room up to about 1.3.
- **The rest of Mach 0.6.** The CFD has the rocket's own pull into the airflow 7 % stronger and the drag 4 % higher at 200 m/s. The model ignores both.
- **The voltage the servos will get.** The servo is the Corona DS-239HV. It is listed at 4.6 kg cm on 7.4 V but 4.0 on 6.0 V, so at 6.0 V
  15° of tab on the J350 takes 72 % of stall instead of 63.
- **Servo lag.** 75 ms is a guess from the listed speed. It could be as low as 25.
- **The camera's mass.** The CFD shape has a camera on the nose, but the OpenRocket file does not, so these masses leave it out. Every 10 g near the nose
  moves the balance point about 3 mm forward. Weighing and balancing the finished rocket settles it.
- **Damping.** The GTV Blue fit gives 2.3-2.4 times the textbook value in every version. The CFD's force along this rocket agrees with the textbook. I used 1.0 here to be careful.
- **Each simulated flight ran once**, with one set of sensor noise. Differences under about 1 m mean nothing.
- **The pulse study** is one plane with a simplified controller, not the full simulator.

## Files

| File | What it is |
|---|---|
| [vehicle_estimate.json](../../../tinkerrocket-sim/scenarios/testbed_3in/vehicle_estimate.json) | every number, its range and what replaces it |
| [testbed_3in.py](../../../tinkerrocket-sim/src/tinkerrocket_sim/simulation/testbed_3in.py) | the simulator model |
| [margins_3in_testbed.py](../../../tinkerrocket-sim/scripts/margins_3in_testbed.py) | how close each law is to swinging, by servo lag |
| [sensitivity_3in_testbed.py](../../../tinkerrocket-sim/scripts/sensitivity_3in_testbed.py) | flies every number low and high |
| [pulse_study_3in_testbed.py](../../../tinkerrocket-sim/scripts/pulse_study_3in_testbed.py) | what one flight can teach, with and without pulses |
| [scenario README](../../../tinkerrocket-sim/scenarios/testbed_3in/README.md) | the commands |

The servo figures are from the [HobbyKing listing of the Corona DS-239HV](https://hobbyking.com/corona-ds-239hv-digital-slim-wing-servo-metal-gear-4-6kg-0-13sec-22g.html).
