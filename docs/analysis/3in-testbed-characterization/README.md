# 3 in Guidance Testbed: how to learn the rocket well enough to control it

**Date:** 2026-12-31<br>
**Rocket:** 3 in Blue Tube Guidance Testbed, first on the H242 (about 80 m/s, 2.6 kg), then on the J350 (about 205 m/s, 2.9 kg)<br>
**Status:** a plan and a first simulator model built from **estimates**. The finished rocket has not been weighed or flown, and
no full CFD run of it has finished. No flight-computer code was changed.

## The short answer

1. **Tab strength against wind is the main limit, and gains cannot fix it.** With today's numbers, the tabs at their full 20°
   can hold the rocket about 3° off the airflow (range 2.4 to 4.7°). The GTV Blue could hold 8 to 10°. At 80 m/s, 3° is a side
   wind of about 4 m/s. The reason is that the rocket is very stable, about 5 calibers, for the size of its tabs.
2. **Fly the H242 in light wind.** In a 4 m/s wind the simulated rocket stays within about 8 m of the pad axis. In the 8 m/s
   wind of Dec 6 it drifts 18 to 31 m with every set of gains I tried.
3. **The J350 needs a changed control law, or at least a much lower gain.** Today's law uses the same 4° of tab per m/s² at every speed. If the
   tabs turn out 1.5 times stronger than estimated and the servos are quick, that law shakes the rocket violently at 200 m/s.
4. **Servo lag up to 75 ms is acceptable** with the changed law, on both motors. 100 ms is the most I would fly on the J350.
5. **The three measurements to get first** are the tab force (CFD), the servo's lag and play (bench), and the mass and balance point
   (bench). The H242 flight then checks them, and the J350 waits for that check.

## What matters, from simulated flights

Each row changes one number to its low and its high value, flies the whole flight, and reads the largest distance from the pad axis
while steering. Wind is 3.5 to 4.3 m/s above 10 m, except in the wind rows. One flight per value.

| What was changed | From / to | H242: offset, m (8.2 with the estimate) | J350: offset, m (8.2 with the estimate) |
|---|---|---|---|
| Wind | half / twice | 5.5 / 26.7 | 6.6 / 12.8 |
| Tab force | x0.8 / x1.5 | 15.2 / 3.5 | 11.7 / 4.0 |
| Thrust line off the balance point | 0 / 3.5 mm | 4.8 / 13.5 | 5.4 / 10.9 |
| Centre of pressure | 25 mm forward / aft | 6.1 / 12.4 | 6.6 / 10.5 |
| Mass | -5 % / +5 % | 6.9 / 10.1 | 8.1 / 8.4 |
| Body lift | none / textbook | 10.7 / 7.3 | 9.1 / 7.8 |
| Fin force | -10 % / +10 % | 7.1 / 9.4 | 7.6 / 8.8 |
| Servo lag | 25 / 110 ms | 7.6 / 9.0 | 8.1 / 8.4 |
| Balance point | 20 mm forward / aft | 8.8 / 7.7 | 8.6 / 7.9 |
| Inertia | -12 % / +12 % | 8.6 / 8.0 | 8.3 / 8.2 |
| Drag | -32 % / +18 % | 8.4 / 8.1 | 8.5 / 8.1 |
| Pitch damping | x1 / x2.3 | 8.2 / 8.2 | 8.2 / 8.4 |
| Hinge play | 0 / 2° | 8.2 / 8.2 | 8.4 / 8.0 |
| Fins tilted one way 0.5° | no / yes | 8.2 / 8.2 | 8.2 / 8.3 |
| Tab limit | 15° instead of 20° | 17.0 | 10.3 |
| Tabs held straight, no steering | | 63.4 | 203.0 |

Balance point and inertia look harmless here, but they still have to be measured. They decide how the flight data is read: on Dec 6,
15 mm of doubt in the distance from balance point to centre of pressure moved the fitted tab force by about 14 %.

## Every quantity: value, doubt and best source

"Importance" combines the table above with the swing check further down.

| Quantity | Today | Range | Best source | Then checked by | Importance |
|---|---|---|---|---|---|
| Tab force, each tab, at 80 m/s | 0.34 N per degree | 0.27-0.51 | CFD `gap_A10/A15/A20_V80` | H242 flight | **High** |
| Does force keep growing to 20°, and at angle of attack? | assumed yes | open | CFD `gap_A20_V80`, `tilt5_A10_V80`, extra case `tilt5_A20_V80` | H242 flight | **High** |
| Tab force at 200 m/s | grows with speed squared | open | CFD compressible cases at 200 m/s | J350 flight | **High for the J350** |
| Where the tab force acts | 1.314 m from the nose tip | 1.300-1.330 | same CFD cases | - | Low |
| Force from angle of attack | 17.2 per radian | 15.5-19 | CFD `tilt5_A0_V80` | H242 flight | Medium |
| Centre of pressure | 1.175 m from the nose tip | 1.150-1.200 | CFD `tilt5_A0_V80` | H242 flight | **High** |
| Body lift (grows with angle squared) | 0.7 | 0-1.1 | CFD: 10° against 5° angle of attack | - | Medium |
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
| Hinge torque, 15° at 80 m/s | 0.47 kg cm | 0.3-0.7 | CFD, tab force at the servo arm | - | Low on the H242, **high on the J350** |
| Hinge play | 0.5° | 0-2° | bench | - | Low up to 2° |
| Hinge gap | open, as drawn | closed gives about 1.4 x the force on the GTV Blue | CFD, extra case `closed_A15_V80` | measure the built gap with feeler gauges | **High**: the gap you build must match the CFD |
| Thrust line off the balance point | 2 mm | 0-3.5 | bench check of the motor tube, then H242 flight | GTV Blue: 1.7 and 2.9 mm | Medium |
| Roll per degree of tab | tab force at 70 mm radius | 55-85 mm | CFD: twisting moment in `gap_A*_V80` | H242 flight | Low |
| Gyro and accelerometer bias | not checked for this board | - | 5 minutes at rest before the flight | pad data | Low |
| Sensor and computer delay | a few ms | - | flight-computer log | - | Low next to the servo |

**The Dec 6 flight points to the upper half of the tab-force range.** Refitted with the CFD's force at angle of attack, it asks
for 0.76-0.81 N per degree on the GTV Blue. The CFD gives 0.82-0.84 with the hinge gap closed and 0.55-0.60 with it open. The estimate
above is scaled from the open-gap CFD, so x1.4 would not surprise me. The caveats are one flight and estimated masses.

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
6. Repeat with a load on a thread 30 mm behind the hinge line: 160 g is about 15° at 80 m/s, and 1 kg is about 15° at 200 m/s.

Read from the film: time until the tab starts to move (delay), time until it has done 63 % of a step (delay plus lag), the
fastest speed, and how far the tab trails the command in the waves.

**Good enough:** ±5 ms. **Pass:** 75 ms or less from command to 63 %, with the load on.

### 4. Play, stiffness and zero (30 minutes)

1. Servo on, command 0°. Push the trailing edge each way with a finger, lightly. Measure the free movement: 0.9 mm at the
   trailing edge is 1°.
2. Hang 160 g, then 1 kg, on the thread. Record how many degrees the tab gives way.
3. In the app's servo test, command -20, -10, 0, +10 and +20° on each tab and measure the real angle with a printed template.
4. Measure the hinge gap at -20, 0 and +20° with feeler gauges.

**Good enough:** angles ±0.5°. **Pass:** play under 2°, less than 2° of give under the load, zero within 0.5°.

### 5. Motor tube straightness (15 minutes)

Slide a straight 500 mm dowel or tube into the motor mount. Roll the rocket on two V-blocks and measure how much the far end of the dowel
wobbles. The tilt of the thrust line is half the total wobble over the length. **0.2° is already about 2 mm at the balance point.**

### 6. Directions (15 minutes, before every flight)

With the fin ground test on, tilt the nose toward each side and twist the rocket. Write down which way each tab moves and compare with
the expected table. A reversed tab is the one mistake no gain survives.

**Not worth doing at home:** measuring tab force on a car. At 27 m/s a tab at 15° makes about 60 g of force, in disturbed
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

**Yes, if you accept a small flight-computer change.** I saw no such function in the code I read. I flew 60 made-up H242 flights in
one plane, with random gusts and sensor noise, and fitted each one the way the Dec 6 flight was fitted:

| Tab pulses in the coast | Doubt in tab force | Centre of pressure | Damping | Servo lag | Extra drift |
|---|---|---|---|---|---|
| Before the flight | 21 % | 17 mm | 48 % | 15 ms | |
| None | 13 % | 13 mm | 47 % | 15 ms | 0 |
| One pair of 8° | 7 % | 10 mm | 19 % | 10 ms | 0.1 m |
| **Three pairs of 8°** | **6 %** | **9 mm** | **14 %** | **8 ms** | **0.2 m** |
| Three pairs of 12° | 5 % | 8 mm | 10 % | 7 ms | 0.2 m |

- **What to fly:** +8° for 0.25 s, then -8° for 0.25 s, starting 2.9, 3.9 and 4.9 s after launch, at about 62, 51 and 40 m/s. Steering
  pauses for that half second and then takes over again. In the real rocket, do each pair on pitch first and then on yaw.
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

The proposed law is the simulator's new law from the GTV Blue work, with one change: the command gain falls at high speed.

| Part | What it does | H242 | J350 |
|---|---|---|---|
| Command gain | tab per wanted sideways acceleration | 4° per m/s² | 4° per m/s² up to 80 m/s, then falling with speed squared (0.64 at 200 m/s) |
| Rate damping | tab against the turn rate, falling with speed squared | 45° per rad/s at 35 m/s | the same |
| Tilt hold, motor burning only | tab against the lean | 60° per rad (1° per degree) | 15° per rad (0.26° per degree) |
| Tab limit | | 20° | 20° at low speed; lower at high speed if the CFD hinge torque says so |

The rate damping is 4.5 times what was proposed for the GTV Blue. This rocket's tabs turn it about five times less per degree.

### How close is it to swinging, and how much servo lag is allowed?

Every rocket swings about its balance point like a weathervane: 2.6 times a second on the H242 at 78 m/s, and 6.5 times a second on the J350 at
200 m/s. A control law can calm that swing or feed it. The table gives two numbers, each the worst of all speeds and of six versions of the
rocket (tabs x0.8 to x1.5, balance point and centre of pressure moved):

- **Damping ratio:** how fast the swing dies. 0.1 means it halves in about one swing. The bare rocket has 0.12-0.13. Below zero, it grows.
- **Reserve:** how many times stronger the tabs could be before the swing grows. I would want at least x2.

| Servo lag, total | H242, proposed | H242, today's flown law | J350, proposed | J350, today's flown law |
|---|---|---|---|---|
| 20 ms | 0.23, x8 or more | 0.01, x1.1 | 0.15, x8 or more | grows |
| 50 ms | 0.19, x8 or more | 0.04, x1.3 | 0.12, x5.2 | grows |
| **75 ms** (today's estimate) | **0.15, x5.4** | 0.09, x1.5 | **0.11, x2.3** | grows |
| 100 ms | 0.12, x3.7 | 0.10, x1.6 | 0.11, x1.6 | grows |
| 150 ms | 0.09, x2.5 | not run | 0.10, x1.3 | not run |

- **Acceptable lag:** 75 ms on both motors, measured under load. 100 ms is still fine on the H242 but thin on the J350. Aim for 50 ms.
- **"Grows" is the worst version, not the estimate.** With the estimated tabs and a 75 ms servo, today's law flies the J350 without trouble in the
  simulator, and even holds closer to the pad axis (4 m against 8). With tabs x1.5 and a quick 25 ms servo it shakes: 152°/s average turn
  rate, tabs hitting their limit, and 955 m of altitude. The proposed law on that same rocket gives 6°/s and 1,368 m.
- **The fixed command gain is the J350's problem, not servo lag by itself.** With the fixed gain a quicker servo can even make it worse.
- **Falling from 35 m/s instead of 80 is too weak.** The H242 then drifts 18 m instead of 8, and the J350 61 m instead of 8.
- **Vibration:** the higher rate damping passes gyro shake on to the servos. On the Dec 6 record (200 samples a second) it would be about
  0.5° of tab. The raw log and this rocket's own vibration are not checked.

### Hinge torque on the J350

Torque grows with speed squared. Scaled from the GTV Blue CFD, 15° at 200 m/s needs about 2.9 kg cm and 20° about 4.4, and the
servo is listed at 4.6 when stalled. In the simulated flights the tabs are never that far over at top speed:

| J350 flight | Largest hinge torque |
|---|---|
| Proposed law, 4 m/s wind | 1.5 kg cm |
| Proposed law, Dec 6 wind | 2.2 kg cm |
| Today's fixed command gain, 4 m/s wind | 3.1 kg cm |

So a command gain that falls with speed also halves the load on the servo. The compressible runs at 200 m/s give the real number. Keep the largest
torque under half the stall value (2.3 kg cm); if it is higher, let the tab limit fall with speed.

## What has to be true before each flight

### Before the H242

- [ ] CFD at 80 m/s finished for 0, 10, 15 and 20° of tab and for 5° angle of attack, and the numbers put in `vehicle_estimate.json`.
- [ ] Tab force between 0.27 and 0.51 N per degree. Outside that, choose the gains again.
- [ ] Mass, balance point and inertia measured in both states.
- [ ] Servo lag 75 ms or less under load (100 ms at the most), play under 2°, all four zeros within 0.5°.
- [ ] Built hinge gap the same as the one in the CFD.
- [ ] `margins_3in_testbed.py` with the measured numbers: damping ratio at least 0.10 and reserve at least x2.
- [ ] Tab directions checked with the fin ground test, on the day.
- [ ] Wind 4 m/s or less.
- [ ] If the new law is in the flight computer: its output compared with the simulator's on the same recorded input.

The H242 can also fly today's law. In the simulator it drifts about the same 8 m, but the tabs sit at their limit 56 % of the time and
the reserve is only x1.5, below the x2 asked for above. A command gain of 3 instead of 4 gives x2.0 at 75 ms of servo lag, for about 1 m more drift.

### Before the J350

- [ ] The H242 flight fitted, with tab force known to about ±15 % and the fitted wind agreeing with the parachute drift.
- [ ] CFD at 200 m/s finished: tab force, hinge torque, and centre of pressure at angle of attack.
- [ ] Largest hinge torque under half the servo's stall torque.
- [ ] Servo lag measured with that torque on, 75 ms or less.
- [ ] Command gain that falls with speed in the flight computer, and already flown on the H242. **Do not fly the J350 on the fixed gain of 4.**
  The fallback without new code is a fixed gain of about 1, with a lower tab limit (see "Without any new code" below).
- [ ] Margins with the fitted model: damping ratio at least 0.10 and reserve at least x2 at every speed.
- [ ] Mass, balance point and inertia measured with the J350 dummy motor.
- [ ] Wind 4 m/s or less for the first one. In the 8 m/s wind of Dec 6 the simulated rocket stays within 13 m but leans 25°.

## What the flight computer needs

The proposed law is new code, not only new numbers. The code does not depend on the CFD, so it can be written now with its new settings at zero, which
is exactly today's law. The CFD and bench results then only set the numbers. The steering library (`TR_FlightStabilization`) does not change.

| Change in the flight computer | Needed for | Size |
|---|---|---|
| Command gain falls with speed squared above a set speed | J350 | one line where the gain is used |
| Rate damping | both, for the reserve | a few lines; turn rates and speed are already there |
| Tilt hold while the motor burns | mostly the H242 | a few lines; attitude and the burnout flag are already there |
| Four new settings: that speed, rate damping, tilt hold, and pulse size (0 = off) | all of it | the largest part: stored settings with range checks, the settings message through both computers, the app, and the log |
| Log the gain really used, not the setting | reading the flight | one line in the 500 Hz record |
| Fin ground test runs the new terms too | direction check | today it checks lean only, so a wrong sign on the turn rate would not show |
| Tab pulses in the coast, off by default | H242, optional | a small timer with the tilt and speed limits from above |

The simulator's `control/rate_tilt.py` is the reference for the signs. A test on the computer should give both the same recorded input and compare the
outputs.

**Settings that already exist and have to be right:** station-keeping law selected (the factory default is the other one), tab limit 20° (default 15), and
tilt limits above the default 15 and 20°. The simulated rocket leans 10 to 14° in 4 m/s of wind, and up to 27° in 8 m/s. Steering switches off for
the rest of the flight once the limit is passed. The simulations used 45°.

### Without any new code

Only the fixed command gain would change, in the app. Simulated in 4 m/s of wind, reserve at 75 ms of servo lag:

| Flight | Drift | Reserve | Largest hinge torque |
|---|---|---|---|
| H242, proposed law | 8 m | x5.4 | 0.5 kg cm |
| H242, today's law, gain 4 | 8 m | x1.5 | 0.6 kg cm |
| H242, today's law, gain 3 | 10 m | x2.0 | 0.6 kg cm |
| J350, proposed law | 8 m (13 m in 8 m/s of wind) | x2.3 | 1.5 kg cm |
| J350, today's law, gain 1 | 11 m (21 m in 8 m/s of wind) | x3.6 | 2.9 kg cm |

So the H242 can fly on settings alone. The J350 can too as far as swinging goes, but it drifts more and its estimated hinge torque is over half
the servo's stall, so its tab limit would have to come down. With a quick 20 ms servo the H242 at gain 3 keeps only x1.4.

## Which CFD result changes what

| Case | Number it replaces | If it comes out different |
|---|---|---|
| `gap_A0_V80` | zero-tab forces, drag | subtract from all the others |
| `gap_A10`, `A15`, `A20_V80` | tab force and where it acts, hinge torque, roll per tab | force above 0.51 N per degree: lower the gains. Below 0.27: only fly in 2-3 m/s of wind, or change the fins |
| `tilt5_A0_V80` | force at angle of attack, centre of pressure | sets how many degrees the tabs can hold |
| `tilt5_A10_V80` | tab force while the rocket is tilted | the simulator assumes it does not change |
| Compressible cases at 200 m/s | tab force and hinge torque on the J350 | set the tab limit and the gains above 80 m/s |

**Extra cases, planned on 2026-12-31:**

| Computer | Cases | When the results can be read |
|---|---|---|
| Linux | `tilt5_A20_V80`, `tilt10_A0_V80`, `closed_A15_V80`, `tilt10_A20_V80` | start about 19:00 on Dec 31; anything finishing after 3:30 on Jan 1 can only be read from about Jan 4 |
| Mac | `comp_A10_V80`, `ctilt5_A0_V200`, `ctilt5_A10_V200` | on hold until started by hand on Jan 1 |

`tilt5_A20_V80` matters most, because it tests directly how far the tabs can hold the rocket off the airflow. If the four Linux cases can be
ordered, run it first, so it has the best chance of finishing before Jan 1 at 3:30.

## Two ways to get more wind resistance

These are your design choices, not part of this plan. Rough sums from the estimated model:

- **Smaller fins, same tabs.** 25 % less fin area would let the tabs hold about 1.4 times the angle, and the rocket would still be about 4.4 calibers
  stable. 40 % less would give about 1.9 times and 3.9 calibers. This counts only the change in fin lift.
- **Larger tabs.** Force and hinge torque both grow. Fine on the H242, but it makes the J350 servo problem worse.

Weight in the tail helps little: 200 g at the fins gives only about a tenth more.

## What I could not settle

- **Tab force.** Open-gap CFD and the Dec 6 flight differ by about 1.3-1.4 times on the GTV Blue, and I do not know why. The 3 in CFD alone will not
  settle it; the H242 flight should.
- **Whether tab force keeps growing to 20°**, and at angle of attack. The model assumes a straight line.
- **Anything about Mach 0.6.** Simple theory says fin lift rises only about 5 %. The model ignores it.
- **The voltage the servos will get.** The servo is the Corona DS-239HV. It is listed at 4.6 kg cm on 7.4 V but 4.0 on 6.0 V, so at 6.0 V the half-of-stall
  limit for the J350 drops from 2.3 to 2.0 kg cm.
- **Servo lag.** 75 ms is a guess from the listed speed. It could be as low as 25.
- **The camera's mass.** The CFD shape has a camera on the nose, but the OpenRocket file does not, so these masses leave it out. Every 10 g near the nose
  moves the balance point about 3 mm forward. Weighing and balancing the finished rocket settles it.
- **Damping.** The GTV Blue fit gives 2.3-2.4 times the textbook value in every version. I used 1.0 here to be careful.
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
