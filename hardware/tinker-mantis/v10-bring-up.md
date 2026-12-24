# Tinker-Mantis V10 — first-article bring-up

The checklist for the first V10 board (tag `tinker-mantis-v10.0.0`, ordered), written before
one arrives (#1593). The firmware is
`-DTR_BOARD_V10=1` for both processors (`flight_computer/main/board/board_v10.h`,
`out_computer/main/board/board_v10.h`). Record results in #1593, and correct this file and
the board headers wherever the board disagrees with them.

**No squibs, e-matches or motors on the board until step 5 is signed off.** Use LEDs with a
series resistor, or 1–2 Ω power resistors, as dummy loads on J2.

## What is new on V10, and why it matters here

- **The arm needs both processors.** `FC_ARM` (P4 GPIO33) → R132 → Q12, and `OC_ARM_EN`
  (S3 GPIO14) → Q14, in series. Together they pull Q13, which drives U9's gate from
  `VBAT_CON`. With U9 open the squib return reaches ground only through R73 (2.2 k), so an
  LED on a channel lights without the channel firing. That is the design working, not a
  dead igniter.
- **A V9 image cannot arm a V10.** It drives GPIO16 (unconnected) and has no consent pin.
  Check the boot log before anything else.
- **New out-computer inputs:** `PG_RAIL` (GPIO17), `INA_ALERT` (GPIO18), `VBUCK_OK` (GPIO34).
- **New parts behind unchanged pins:** BMP581 (not BMP585), QMC5883P magnetometer (not
  IIS2MDC), and WSD20L50DN33 P-FETs as the pyro switches. The #1554 smart switches
  (TPS2HC16-Q1 since 2026-11-22, first the TPS1HC08-Q1) are V11's.

## 1. Before power

- [ ] U6/U7/U8/U10 are WSD20L50DN33 P-FETs, as ordered. The #1553 trip stays at 30 A for
      them (#1595).
- [ ] Ohm out the arm chain against the schematic: R132 100 Ω, R139 1 k, R21 100 Ω, R22
      100 k (U9 gate to GND), R73 2.2 k (`PYRO_GND` to GND), R78–R81 5.11 k (each `PYROn_FIRE`
      to GND).
- [ ] `PYRO_GND` (J2.5) to GND reads about 2.2 k (R73), not a short.

## 2. Rails, both processors held in reset or unflashed

- [ ] `VBAT_CON`, `VBATT` (after U19), `V_BUCK` about 3.47 V (TPS62152 with DEF high), `+3V3`.
- [ ] `V_MCU_SWTCH` is OFF until the out computer raises `P4_EN_S3`.
- [ ] `V_SCAP` charges to its termination. The flight computer reads it and the out
      computer traces it as `[HOLDUP] … V_SCAP=…` (#1409); measure it as well.
- [ ] `PG_RAIL` high (R59), `INA_ALERT` high (R142), `VBUCK_OK` about 0.91 × `V_BUCK` ≈ 3.15 V.
- [ ] Read both boot NOR parts (`esptool flash-id`) and fill in the V10 row of
      `docs/board-versioning.md` (it says "unmeasured").

## 3. Flash and boot log

Flash over USB: `idf.py -B build_v10 -DTR_BOARD_V10=1 flash` in each project. Releases ship
no V10 image until this checklist passes.

- [ ] Flight computer:
  - `[BOARD] pin map: V10`
  - `[BOARD] pyro: ARM=33 FIRE=6/11/9/13 CONT=7/10/12/14`
  - `QMC5883P found and initialized`, and `QMC5883P CTRL1=… CTRL2=… (RNG=2)`. RNG must read 2
    (±8 G); #1590 saw a scale that looked like ±30 G on the Beetle.
  - The BMP581 and ISM6HG256 come up (`found and initialized`).
- [ ] Out computer:
  - `[BOARD] pin map: V10`
  - `arm consent (OC_ARM_EN, GPIO14) driven LOW at boot`
  - `[SUPPLY] PG_RAIL (GPIO17) HIGH at boot` and `[SUPPLY] VBUCK_OK (GPIO34) HIGH at boot`
  - The INA230 answers, with no `INA_ALERT (GPIO18) ISR not installed` line.
- [ ] Provision the board as V10 (the out computer stores it):
      `python3 tools/bench_ble_cmd.py --name <unit> --cmd 74 --payload 00563130`

## 4. Scope check: the bring-up requirement

With no loads on J2, probe all of these at once if the channels allow, or in groups that
always include `FC_ARM`, `OC_ARM_EN` and U9's gate:

| Signal | Where |
|---|---|
| `PYRO1_FIRE` … `PYRO4_FIRE` | P4 GPIO6/11/9/13, or across R78/R79/R80/R81 |
| `PYRO1_EXT` … `PYRO4_EXT` | J2.1–J2.4 |
| `FC_ARM` | either end of R132 |
| `OC_ARM_EN` | Q14 base (S3 GPIO14) |
| U9 gate | the R21/R22 node |
| `PYRO_GND` | J2.5 |

Designators are not in channel order: channel 1 is Q5/U8, 2 is Q3/U6, 3 is Q4/U7, 4 is Q6/U10.
Probe by net, not by counting designators.

Trigger on a rising edge of each, and confirm every one stays low through:

- [ ] cold power-on (pack connected), then the out computer raising `P4_EN_S3`;
- [ ] an out-computer reset (button or `esptool`);
- [ ] a flight-computer reset and its whole boot, through `initPyroPins()`;
- [ ] a flight-computer reboot after an OTA;
- [ ] a power-off from the app, and the rail dropping.

Datasheet basis to confirm, not assume: P4 GPIO33 is input-enabled with no pull at reset and
is not a strap; S3 GPIO14 has no pull at reset; Q12 and Q14 each have a built-in 47 k
base-emitter resistor; R78–R81 hold the FIRE nets down. FC_ARM was never part of an earlier
scope check: on V9 that pad was EXP_12.

## 5. Arm chain, with dummy loads

- [ ] Continuity: each channel reads continuous with a load on its J2 pin and open without.
      Swap the load around all four.
- [ ] Fire test from the app on each channel in turn:
  - `OC_ARM_EN` rises first and stays up about 2 s;
  - `FC_ARM` pulses about 210 ms (10 ms settle plus the 200 ms pulse);
  - the right channel's FIRE pin pulses 200 ms, inside the arm window;
  - U9's gate rises to about `VBAT_CON`, and the load on THAT channel's J2 pin conducts.
- [ ] Between tests, `PYRO_GND` to GND is back to R73 (U9 open).
- [ ] Each fire test logs `fault-current trip ARMED: … (… INA_ALERT edge + 1 ms shunt poll)`
      and then `stood down`, with no `FAULT-CURRENT TRIP` line for a normal dummy-load fire.
      V10 is the first board to run the INA_ALERT interrupt path (#1553): the Beetle leaves
      ALERT unconnected. Check that `INA_ALERT` stays high through a normal pulse on the
      scope.
- [ ] A normal fire never trips, on the firmware that will fly. Since #1900 the out computer
      also trips on sustained current: 18 A for 2 polls, or 11 A for 5 (1 ms polls). A 1 Ω
      load at 8.4 V draws 8.4 A. The board drew 1.3 A median around the 11-21 fires, so
      together that is about 9.7 A against the 11 A tier. Fire a 1 Ω load at 8.4 V, and an
      e-match if one is to hand, on each channel. No `FAULT-CURRENT TRIP` line.
- [ ] Simulated flight: ARM and FIRE stay low throughout (the flight computer dry-fires a
      sim), and `OC_ARM_EN` stays low.

### The fault-current trip (#1553), before the first live charge

Use a 0.5-1 Ω power resistor at one channel's J2 pin, never a dead short. The #1554/#1588
short tests are for V11's switches.

- [ ] **The trip on the flying image.** A 0.5 Ω load at 8.4 V draws about 17 A. With the
      board's draw that is over the 11 A tier and near the 18 A one, so it trips within a few
      milliseconds (5 polls at the most). The 30 A instant limit is out of reach on the bench,
      so this exercises the shunt poll, not `INA_ALERT`. Fire a test into the load. Expect
      `FAULT-CURRENT TRIP #1: pack at … A … OC_ARM_EN dropped by the shunt poll (sustained
      current)`, then `fault-current trip #1 released after … ms`, about 250 ms later.
- [ ] **How fast the `INA_ALERT` path drops consent.** This needs a bench image. In
      `out_computer/main/pyro_fault_trip_policy.h`, set `kTripThresholdA` to 5. Then delete
      the three static_asserts that pin it at 30 A, or it does not compile: "30 A at 800
      counts/A", "the threshold must clear kMaxConcurrentChannels firing together" and "the
      tiers sit under the instant limit". Never flash that image to a board that will fly.
      With a 1 Ω load at 8.4 V, fire a test. Scope:
      - the load current (a current probe, or the voltage across the load);
      - `INA_ALERT` (S3 GPIO18);
      - `OC_ARM_EN` (S3 GPIO14);
      - U9's gate.

      Measure from the current's onset to U9 off. The aim is about 1 ms: one or two 140 µs
      conversions, the interrupt, then U9's gate discharging through R22 (100 k, 0.2-0.5 ms in
      its linear region). The console should say `dropped by the INA_ALERT edge`. Record the
      time with the bring-up results (#1593).
- [ ] **Consent comes back after a trip.** In either test above, `OC_ARM_EN` drops at the
      trip and rises again about 250 ms later (the hold-off), while the fire test's window
      (about 2 s) is still open. The next fire test, on another channel with a 1 Ω load,
      fires normally. In flight that re-arm is what lets a later channel, such as the main,
      fire after a shorted one. The host tests cover that sequence
      (`test_pyro_fault_trip_policy`). This step shows the pin doing it.

## 6. Supply status inputs

- [ ] Drop the bench supply below the eFuse UVLO (6.34 V falling): `[SUPPLY] … PG_RAIL fell`
      on the console. It rises again on recovery.
- [ ] Remove the pack with the board running: `VBUCK_OK fell — buck gone: running on the
      hold-up cap`. Note how long the board then stays up.
- [ ] The `[SUPPLY] PG_RAIL=… VBUCK_OK=… falls=…` stats line matches what happened.
- [ ] With a log open through the steps above, the flight report's Vehicle Health shows a
      Supply line naming each fall (`SUPPLY_STATUS_MSG`, #1409).
- [ ] Remove the pack and let the hold-up run down until the out computer resets, then
      restore it. If the reset was the brownout detector, the boot says
      `[SUPPLY] run before this boot: … ended by a brownout reset; PG_RAIL 1 fall(s), the
      last … ms before its end`. After a full drain it is a power-on and says `no record`.
      Note which one the board does: it decides whether a brownout in flight is attributable.

## 7. Sensors and frames

- [ ] Magnetometer: lying flat at rest, the field dips about 65° DOWN in the board frame
      (#1590). The 180° rotation is inferred, not measured.
- [ ] |B| near the local field (about 50 µT), not about 13 µT (the suspected scale error).
- [ ] IMU at 7,680 Hz: the `[IMU FIFO]` and `[GAP DIAG]` counters show no drops (#1485).
- [ ] Barometer: plausible pressure, and `BMP585_INT` firing.

## 8. OTA

- [ ] A `-v10` image OTAs to both processors.
- [ ] A `-v9` image is refused with `image_identity_mismatch` and nothing is flashed.

## 9. Close out

- [ ] Results on #1593; board headers and this file corrected where the board disagreed.
- [ ] The V10 row of `docs/board-versioning.md` measured.
- [ ] Only then: add the V10 pair to `firmware-release.yml` (the matrix, the image count and
      the notes table).

## 10. Bench checks carried over from #1211

These came from #1211, the firmware bench-validation backlog, closed on 2026-12-02. Each is a fix that merged on host tests, replay and reasoning alone, and has not yet been checked on hardware. Most were written for the V9 bench; the V10 runs the same firmware, so they run here. The full procedure for each is in #1211 under the item number given. None of these blocks a flight on its own, but each is owed the first time its setup is on the bench.

- [ ] **#1111 — IIS2MDC poll gate** (PR #1208, open). #1211 item 1.
- [ ] **#1112 — FC dispatch only on the poll pass** (PR #1207, open). #1211 item 2.
- [ ] **#1104 — a sim that ends still INFLIGHT is a Stop, and the dry-fire gate is latched** (PR #1197). #1211 item 3.
- [ ] **#1105 — one-shot commands refused and retired across an FC reboot** (PR #1198). #1211 item 4.
- [ ] **#1106 — self-OTA refused while INFLIGHT** (PR #1199). #1211 item 5.
- [ ] **#1116 — the FC times its own way out of OTA image mode** (PR #1210, merged as 2886aea). #1211 item 6.
- [ ] **#880 — an FC-relay OTA that loses its phone must not strand the I2S link** (PR #880, merged; moved here from #847 on 2026-09-12 when that checklist closed — it was its last open item). #1211 item 7.
- [ ] **#1107 — the EKF is fed the last accepted GNSS fix, never a zeroed placeholder** (PR #1201). #1211 item 8.
- [ ] **#1102 / #1108 — launch detection with a blocked static port or a dead IMU** (PR #1202). #1211 item 9.
- [ ] **#1115 — roll-profile waypoints range-checked, both degree wraps total** (PR #1213). #1211 item 10.
- [ ] **#1175 — roll control and flight stabilization gated on airspeed as well as time** (PR #1175). #1211 item 11.
- [ ] **#1191 — the EKF and the roll controller get the mean of the drained IMU samples** (PR #1214). #1211 item 12.
- [ ] **#1215 — a token boot the FC declined now shows a cue** (merged ee5c10cd; #1176 decision 4, from #1188). #1211 item 13.
- [ ] **#1190 — the EKF holds its attitude through a saturated gyro or accelerometer axis** (PR #1217, merged 0d46a9f; the raw-GNSS filter's images too since #1626 N9). #1211 item 14.
- [ ] **#1162 — the cmd-8 power-off and self-OTA refusals hold through a silent FC** (PR #1222). #1211 item 15.
- [ ] **#909 — V9 camera control: RunCam UART and the GoPro shutter through the new 1 k series resistors** (split out of #847; the FC camera path shipped in `bd7ddf1` and PR #801, both bench-proven on V8, which has no R30/R32 and switches the camera's ground instead of its V+). #1211 item 16.
- [ ] **PR #1468: every path that cuts the camera's power closes the GoPro file first, and the finalize wait goes from 10 s to 15 s** (merged `2aef6f81` on 2026-09-22). #1211 item 17.
- [ ] **#1126 / #1127 — the flight index gets stricter about failure; prove the happy path did not get stricter too** (PR #1226). #1211 item 18.
- [ ] **#1124 — a queued BLE command dies with the connection that sent it** (PR #1227, merged). #1211 item 19.
- [ ] **#1132 — a dead flight logger no longer takes the radio and the FC link with it** (PR #1229, merged). #1211 item 20.
- [ ] **#1117 — a dropped pyro config frame is retried, not discarded** (PR #1230, merged). #1211 item 21.
- [ ] **#1112 / #1117 follow-up — orientation, IMU rate and six more config handlers retry a dropped frame instead of losing the setting** (PR #1473, merged 18ccf045). #1211 item 22.
- [ ] **#1472 — the app shows and adopts the camera type the FLIGHT computer will drive, not the OC's cached copy** (PR #1474, merged `703776ea`). #1211 item 23.
- [ ] **A servo config no longer resets the PWM timers mid-pulse, and a non-default saved timing no longer moves the fins from setup_fc** (PR #1475, merged `dba4f112`). #1211 item 24.
- [ ] **#1118 — a mag-cal session can no longer inhibit launch detection forever** (PR #1233, merged). #1211 item 25.
- [ ] **#1153 item 3 — a sim cannot start under a mag cal, and a sim reset ends the session** (PR #1386, merged cc5cc635). #1211 item 26.
- [ ] **#1125 — an OTA image built for another board is refused, and a correct one still installs** (PR #1234, merged). #1211 item 27.
- [ ] **#1148 items 1 + 2 — the end-of-flight latch and the NAND ECC gate** (PR #1236, merged). #1211 item 28.
- [ ] **#1235 — storage verdict on the flight region, PSRAM-ring fallback on the scorecard, LANDED lockout through an FC reset, ring_peak a real peak** (PR #1379). #1211 item 29.
- [ ] **#1130 / #1159 / #1161 — three commands that must be refused in context** (PR #1238, merged). #1211 item 30.
- [ ] **#1121 / #1123 — an OTA must not survive a launch, and must not validate itself blind** (PR #1239, merged). #1211 item 31.
- [ ] **#1158 — the servo-control enable survives an OC reset** (PR #1241, merged). #1211 item 32.
- [ ] **#917 — a launch during a phone-IO pause is now audible** (PR #1243, merged). #1211 item 33.
- [ ] **#1037 / #1078 — the iOS app stops stranding the rocket and stops showing stale pyro config** (PR #1244, merged; iOS). #1211 item 34.
- [ ] **#1147 items 8/9 + #1137 item 6 — BLE INFLIGHT refusals and the roll-control EKF gate** (PRs #1245, #1246, merged). #1211 item 35.
- [ ] **#1137 items 7/8 — the landing debounce is a real dwell, and a stale IMU neither casts nor vetoes the landing vote** (PR #1250, merged). #1211 item 36.
- [ ] **#1137 items 10/12 — the go/no-go scorecard tells the truth about a wedged sensor** (PR #1251, merged). #1211 item 37.
- [ ] **#1137 item 2 — a degenerate fin calibration can no longer freeze the fins** (PR #1252, merged). #1211 item 38.
- [ ] **#1147 items 5/7 — cmd 17 is refused in flight, and a mid-flight reboot comes back on the session channel** (PR #1253, merged). #1211 item 39.
- [ ] **#1137 item 13 — flight stabilization telemetry at 250 Hz** (PR #1254). #1211 item 40.
- [ ] **#1137 items 1/9 — a landed rocket stays audible and visible, and keeps its rail on stale evidence** (PR #1255, merged). #1211 item 41.
- [ ] **#1147 items 1/2/3 — LoRa radio ownership and a retried hop retune** (PR #1256, merged). #1211 item 42.
- [ ] **#1137 item 4 + #1147 items 4/6 — command epoch, beacon length, LoRa stats** (PRs #1257, #1258). #1211 item 43.
- [ ] **#574 — a dead-IMU flight lands on the barometer instead of the 600 s timeout** (PR #1259, merged). #1211 item 44.
- [ ] **#1141 — four servo-layer fixes** (PR #1260, merged). #1211 item 45.
- [ ] **#1138 items 1-4 — mag calibration** (PR #1261, merged). #1211 item 46.
- [ ] **#1134 / #1120 item 1 / #1139 item 1 — the FC↔OC I2C link** (PR #1264, merged). #1211 item 47.
- [ ] **#1135 / PR #1283 — the GNSS heading aids stop once past apogee**. #1211 item 52.
- [ ] **#1160 / #1155-2 / #1144-1 — over-MTU BLE notifications are refused, not truncated; oversized log frames are streamed in pieces**. #1211 item 53.
- [ ] **#1155 — OC data integrity: the channel-set push reaches the rocket, telemetry samples cannot tear, an aborted OTA relay leaves nothing queued** (PR #1290). #1211 item 54.
- [ ] **#669 — camera record-start inrush, on battery**. #1211 item 55.
- [ ] **#773 — the OC's provisioned board revision survives a reboot** (PR #1465). #1211 item 56.
- [ ] **How fast can the OC actually absorb a relayed OTA? (#811)**. #1211 item 57.
- [ ] **#665 — CHIP_PU through a rail cycle (P4 domain)**. #1211 item 58.
- [ ] **#1150 — an OC that joins a flight in progress takes its pad reference from the FC's snapshot, not from the first baro frame at altitude** (PR #1390, merged). #1211 item 59.
- [ ] **#1485 — 8k IMU logging, on the merged images** (PRs #1490, #1491 and #1493, merged as 1e691b8e, fd1b4203 and 84752769). #1211 item 60.
- [ ] **#1492 — the OC runs at 240 MHz with the rail up, the INA230 converts continuously, and the camera/servo rail currents are sampled at 10 Hz** (PR #1492, merged as 724cd382). #1211 item 61.
- [ ] **PR #1504 — the firmware sim's gyro counts decode at the chip's sensitivity** (merged `24236674`). #1211 item 62.
- [ ] **The V9 cut at T+0.3 s, and a shake-rig cut** (§7 gate 2; the basic token boot with both outcomes, the ~30 s still-bench refutation and the power-cycle that stays off are the #1215 item above). #1211 item 92.
- [ ] **The ask window on V9/V10**. #1211 item 93.
- [ ] **Ground evidence the corpus cannot give** (gate zero's gap, plan §6). #1211 item 94.
- [ ] **Deployment-channel witness test, both energising paths** (§7 gate 3). #1211 item 95.
- [ ] **Escape hatch, BLE cmd 69** (step 6; never exercised). #1211 item 96.
- [ ] **Interlock thresholds**. #1211 item 97.
- [ ] **#1153 item 2 — a restored flight comes back past apogee, not climbing** (PR #1386, merged cc5cc635). #1211 item 98.
- [ ] **#409 — the LoRa daughterboard modem driven by a test host, and heard by a base station** (PR #421, with the board-derived config, the bench host and the on-chip self-test in 8f73e281). #1211 item 99.
- [ ] **#1136 item 3 — does the OTP poll actually reach layer 4?** (PR #1373, merged). #1211 item 100.
- [ ] **#718 — the P4 pad hold survives the FC's own reset** (#848 / PR #859, merged 46cff706; moved here from #718 on 2026-09-12 when it closed). #1211 item 101.
- [ ] **#718 — the deliberate release actually drops the rail** (PR #859). #1211 item 102.
