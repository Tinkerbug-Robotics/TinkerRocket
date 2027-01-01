# Flight Computer

The Flight Computer (FC) is the part of the rocket that decides things. It reads the
sensors, estimates where the vehicle is and how it is pointed, runs the control law
that drives the fin servos, decides when the rocket has launched and when it has
reached apogee, and fires the pyro channels. Everything it produces — telemetry,
events, log frames — is handed to the [Out Computer](out-computer.md) to store and
transmit.

> **New here?** Read [Overview](README.md) first for how the three boards fit
> together, and the [Out Computer](out-computer.md) page for the other half of the
> rocket-side story.

---

## Why it is its own processor

The FC exists so that nothing on the flight path ever has to wait. It runs no radio,
touches no flash, and serves no file transfers — all of that lives on the Out Computer
behind a link the FC can ignore. What is left is a loop that reads sensors, updates a
filter, and writes servo commands, at a rate that must not vary.

That constraint shows up everywhere in this file. It is why the sensor drivers get
their own core, why the I2C link to the Out Computer is *polled by the FC* rather than
interrupt-driven, and why that poll is skipped entirely in flight.

## At a glance

| | |
|---|---|
| **Chip** | ESP32-P4, dual core |
| **Entry point** | [`app_main`](../../tinkerrocket-idf/projects/flight_computer/main/main.cpp) → `setup_fc()`, then a `flight` task spinning `loop_fc()` |
| **Source** | one file, [`projects/flight_computer/main/main.cpp`](../../tinkerrocket-idf/projects/flight_computer/main/main.cpp) (~7,350 lines) |
| **Navigation** | [section map](generated/flight-computer-map.md) — 28 sections, 12 of them inside `loop_fc` |
| **Flight loop** | 1000 Hz |
| **Estimator** | One of two, by build and receiver (see [Estimation](#estimation)): GpsInsEKF, a 15-state error-state EKF at 500 Hz (loop rate ÷ `EKF_DECIMATION`), on a u-blox's fix; or the raw-GNSS filter, its own task on core 0 stepping at 100 Hz, on a raw receiver's measurements |
| **Sensors** | IMU 960/1920/3840/7680 Hz (app-settable; default "4k Dynamic", 3840 Hz to deployment then 960; 7680 only where the board reads the IMU from its FIFO), barometer 500 Hz, magnetometer 100 Hz (V8 IIS2MDC; 200 Hz on older MMC5983MA boards), GNSS 18 Hz |
| **Outputs** | 1–4 fin servos, 4 pyro channels, camera control, status LED |
| **Talks to the OC** | I2S out (telemetry, master TX) + I2C out (command poll, master) |

## Two cores and their tasks

This is the FC's defining structure, and it is the opposite arrangement from the Out
Computer. Sensor acquisition gets its own core so that nothing the flight loop does can
starve it.

```mermaid
flowchart LR
    subgraph C0["Core 0 — sensor core"]
        direction TB
        IMU["Poll IMU Data<br/>prio 5, 8 KB"]
        GNSS["Poll GNSS Data<br/>prio 4, 4-8 KB"]
        MAG["Poll Mag Data<br/>prio 4, 4 KB"]
        SEND["I2S Sender<br/>prio 3, 4 KB"]
        RAW["Raw GNSS (raw images)<br/>prio 2"]
        MEAS["GNSS meas (raw images)<br/>prio 1"]
    end
    subgraph C1["Core 1 — flight core"]
        direction TB
        FLIGHT["flight — loop_fc()<br/>prio MAX-1, 16 KB"]
        OTA["FC OTA RX<br/>prio 3, 4 KB"]
    end
    IMU -->|"queue"| FLIGHT
    GNSS -->|"queue"| FLIGHT
    MAG -->|"queue"| FLIGHT
    FLIGHT -->|"queue"| SEND
```

The flight task runs at `configMAX_PRIORITIES - 1` — the highest priority in the
system — and is subscribed to the task watchdog. Its 16 KB stack is not arbitrary: the
EKF's `timeUpdate()` and `measUpdate()` allocate roughly 7.5 KB of temporary 15×15
matrices on the stack per call.

That stack is one block of internal RAM, and `setup_fc()` leaves little of it, so
`app_main` creates the flight task before any other task of its own (the rescue task
replaces it). A bench image once created its benchmark task first and the flight task
never started (Beetle, 2026-10-26). `tinkerrocket-idf/tools/check_flight_task_first.py`
now fails the Docs workflow on that order. If the flight task still cannot be created,
`app_main` reports boot step `FCB_NO_FLIGHT_LOOP` (65) every 500 ms, and the apps say the
flight computer is not running instead of "Flight computer ready". A bench image built with
`-DTR_TEST_NO_FLIGHT_LOOP=1` starves the flight task on purpose to show it.

**The raw images' two tasks sit below the I2S sender (#1798).** Where the raw-GNSS filter
flies (the V8, V9 and V10 board's raw images, the Beetle V2), its own task ("Raw
GNSS") and its epoch builder ("GNSS meas") run on core 0 too, the builder below the filter
so that it runs only while the filter sleeps. The builder was at priority 0, the idle
task's level. With time slicing on and the idle task never yielding (IDF v6.0), the two
alternated every tick, so by #1798's model of the scheduler the builder had about half of
the time the core had left, and its `build_us` read about twice its CPU time. It is now one level above idle, and every task
above it moved up one level with it, so each keeps its order and its company: the I2S
sender alone at its level above the filter, V_SCAP beside the filter, the GNSS and
magnetometer polls together under the IMU. The levels are in one header,
`TR_Sensor_Collector/sensor_core_prio.h`. One relation did change: the main task, which
finishes `setup_fc()` on core 0 at priority 1, used to time-slice with the filter and now
sits below it, beside the builder, from the filter's start to the end of setup (a restored
flight's recovery included). The new layout's effect on `build_us`, the epoch age at close,
I2S drops and a recovery boot's setup time has not been measured, on either the P4 or an S3.

On the Beetle V3 the filter and the builder run from internal RAM (`raw_gnss_iram.lf`),
the placement measured on the Beetle V1's S3. That placement kept the cheaper epoch build
(`RawMeasBuilderLite`) in flash, since the V1's profile never ran it; the V3 flies the
PX1105R image's profile, which builds lite ten times a second. The cheaper build is now
in internal RAM with the rest of the builder, and the RTCM ephemeris decoder, which the
PX100 never feeds, is back in flash (#1796): 3.3 KB more internal RAM in all, which the
first board's boot-time memory line has to show room for. The EKF has the same mismatch,
partly left for now: the V3's profile shares an epoch's geometry among its updates and it
always flies its antenna's offset, and the EKF's code for both stays in flash. The two epoch
units' forms it does not use (7 KB) are in flash too, and the magnetometer calibration's
19 KB of samples are in PSRAM, because the filter's start needs the internal RAM; CI fails an
M2 image that leaves less than `min_internal_free` (`tools/check_internal_ram.py`). How much
core 0 any of this costs on the S3 is not measured: no Beetle V3 has been built. Its epochs
are held to 12 rows, the L1 band's first and the L5 band's where those leave room, because the
S3 is estimated to take about twice the P4's time over a row
(`ReceiverProfileApply.h` `applyBeetlePx100FlightProfile`). That profile also has a
rule the V9's and V10 board's PX1105R image does not: the L1 band's Dopplers alone decide
whether an epoch's are averaged in pairs. It also corrects each Doppler for the troposphere's
delay shrinking as the rocket climbs. The gnss-sdr-dev image does this too; the V9's and V10
board's PX1105R image does not. On the Beetle V3, the V9 and the V10 with this receiver, an
L5-band cell the receiver flags as slipped gives no Doppler and no code that epoch (`applyPx1105rFlightProfile`).

The IMU task reads the chip's FIFO where the board header turns that on
(`ISM6_FIFO_CAPTURE`: the Tinker-Beetle and V9/V10; #1485), a burst at a time on the FIFO-threshold
interrupt, and times each sample from the burst's sample count (`imu_sample_clock.h`);
elsewhere it reads one sample per data-ready edge. A rate change (the step to 960 Hz at
deployment under a dynamic setting, a new flight, a settings change) first publishes
what the FIFO holds, at the old rate's timing, and only then reprograms the chip: the
reprogramming empties the FIFO, which cost up to about 2 ms of samples at the deployment
step (#1728). A sample produced during the rate writes is still lost. The magnetometer has its own task
since #1485: its I2C read inside the IMU task was holding the IMU off for milliseconds
at a time.

The queues between the poll tasks and the flight loop are what make this work. They are
also what a past bug ate through: when a blocking I2C poll stalled `loop_fc()`, samples
piled up and were silently dropped, with nothing in the telemetry to say so. The IMU
queue is now deep enough to ride out a stall, and an overflow raises `NSF2_FC_IMU_DROP`
in the telemetry flags so the drop is visible rather than inferred (#474).

**A u-blox that goes silent is set up again (#1787).** The u-blox driver sets the
SAM-M10Q up once, in `begin()`: 460800 baud, UBX-only output, auto NAV-PVT and NAV-SAT.
Its carrier leaves V_BCKP open, so a blip of the receiver's supply with the FC up (a
pack bounce the supercap rides, a J1 contact) would bring it back at its factory rate
with NMEA only. Nothing set it up again, so the FC would fly the rest of the flight with
no GNSS. That was traced in the code; the blip itself has not been seen on a bench. The
PX1105R and mosaic links already go back to probing after a silence. The u-blox driver
now does the same from the GNSS poll task: after 3 s with no NAV-PVT
(`ublox_link_watch.h`) it relinks. It probes, on the pins that worked, the rate `begin()`
found the receiver at, then 38400 and 9600, then 460800. Then it standardizes the rate to
460800 and sends `begin()`'s configuration again, with no OTP check, factory default or
reset. It re-rates the UART driver `begin()` installed rather than reinstalling it. A relink
blocks the poll task, which serves only GNSS: about 1.9 s for each rate that does not
answer, up to about 13 s in all, and the GNSS poll's timing counters record it. One that
finds nothing tries again 5 s later. The receiver still cold-starts after the blip, so the
blip still costs GNSS until its next fix; the relink is what lets that fix arrive. A
receiver `begin()` never found at boot is not looked for again.

## What one loop pass does

`loop_fc()` is half the file. It runs freely at whatever rate the hardware allows, but
the flight logic inside is gated to `FLIGHT_LOOP_UPDATE_RATE` (1000 Hz).

1. **Drain the sensors.** *All* pending IMU samples are pulled each pass — at the
   default 3840 Hz boost rate, about four samples per pass — and every one is forwarded
   to the I2S log, ten to a frame, so the recorded rate follows the sensor's own output
   rate rather than the loop rate. Only the freshest sample feeds the EKF and control
   path.
2. **Publish magnetometer calibration status**, if a calibration is running.
3. **Compute pressure altitude.** The ground reference tracks continuously through the
   pre-flight states, and only slowly once in `PRELAUNCH` (#1732) — see Gotchas.
4. **Update the EKF** (every other pass, so 500 Hz; on the raw images, take the raw-GNSS
   filter's latest state instead, see [Estimation](#estimation)).
5. **Poll the Out Computer over I2C** for a pending command — skipped in flight.
6. **Dispatch that command** — roughly 60 handlers, the largest block in the file. It
   runs only on a pass that polled: it is the tail of the poll transaction, so between
   polls, and for the whole of a real flight, it is a no-op.
7. **Run kinematic checks**: launch, apogee, and landing detection with per-sensor health
   feeding an adaptive quorum.
8. **Run the state machine**, including pyro servicing and the control law.
9. **Pack and send telemetry** (`NonSensorData` at 500 Hz).
10. **Service LED and camera** timers, then periodic diagnostics.

## Flight states

```mermaid
stateDiagram-v2
    [*] --> INITIALIZATION
    INITIALIZATION --> READY: >1 s uptime<br/>IMU + baro alive
    READY --> PRELAUNCH: OC ready<br/>GNSS ≥4 sats, >3 s stable
    READY --> INFLIGHT: launch detected<br/><i>degraded — gates unmet</i>
    PRELAUNCH --> INFLIGHT: launch detected
    INFLIGHT --> LANDED: descent + settled
    LANDED --> [*]: terminal until reboot
    READY --> MAG_CALIBRATION: app command
    PRELAUNCH --> MAG_CALIBRATION: app command
    MAG_CALIBRATION --> READY: accept / abort / session timeout
    MAG_CALIBRATION --> INFLIGHT: baro launch failsafe
```

`READY → PRELAUNCH` is the gate that says the vehicle is genuinely ready to fly: the
Out Computer is answering, and GNSS has held a fix with at least four satellites for
three seconds. Entering `PRELAUNCH` slows the barometric ground reference to a follower
of the pad's pressure (see below) and reads pyro continuity once, on every board but V5 on
top of the pad reader's once-a-second reads (see Pyro).

The `READY → INFLIGHT` edge is the honest one. If launch is detected without those gates
met — no GNSS lock, Out Computer not answering — the FC does not refuse to fly. It
promotes straight to `INFLIGHT` through the same entry path in a degraded mode: flight stabilization
off, reference-position freeze skipped, ground pressure taken from whatever the pad gave
it. A rocket that has left the pad is in flight whether or not the software approves.

`MAG_CALIBRATION` is entered from `READY` or `PRELAUNCH` — `PRELAUNCH` is the automatic
outdoor ground state (4 sats + 3 s, no operator action), so refusing it would refuse mag
cal in the field essentially always. `INFLIGHT` and `LANDED` are refused. Every exit lands
in `READY`, so the pad gates are re-run from scratch afterwards.

While in the state, `kinematicChecks()` is skipped so the operator's tumble cannot latch
`launch_flag` (#216). That is a safety property while the operator is present and a hazard
if the session is never ended, because launch detection and pyro servicing are both off —
so the state has two exits that do not depend on the app (#1118): a session timeout, and a
launch failsafe that watches barometric altitude rather than `launch_flag`, since the
detector is off. A hand tumble cannot produce tens of metres of sustained climb; a lit
motor produces it in well under a second.

`LANDED` is terminal. It sets `post_flight_lockout`, which is re-asserted at the top of
the state machine on every pass, so no command and no re-triggered launch detect can
start a second flight without a reboot (#317). The simulator's Stop command is the one
deliberate re-arm, and it counts only when a sim flight was started this boot; a Stop
that reaches a real flight's `LANDED` is ignored (#1113).

**A sim's reset takes back the FIRED marks its dry fires left (#2157).** A sim steps its
channels through to Done with the FIRE pin held low, and safing keeps Done so that `LANDED`
can say what deployed (#382). The marks used to outlive the Stop, so on the pad a live
charge read as fired until the next launch or a restart. Each channel now records whether
its Done came from a dry fire, and the sim's reset (a Stop, the give-up, or the next Start)
clears those and no others (`sim_flight::resetClearsFired`): a mark from a ground test
stays, and a flown-out sim keeps its marks in `LANDED` until the Stop.

**A sim given up after launch ends the OC's log of it (#1780).** When a sim's landing
hold gives up (90 s with the FC not in `LANDED`, #971), the FC treats it as a Stop and
drops to `READY` (#1104). The OC opened the sim's log on the FC's launch flag. It ends a
log on END_FLIGHT, which the FC sends from `LANDED`, on a user Stop, which the OC acts on
itself, and on its own log stop or power-off. The give-up is none of these, so the log
stayed open, the pad wait was written into the sim's flight, and the next real flight was
appended to it. If the open range then ran into the next stored flight, the real flight's
pages were dropped. Now the FC sends END_FLIGHT
for a sim given up after launch, retried until it is queued
(`sim_flight::endsOcLog`, `serviceOcLogEnd`). What is still owed is dropped at the next
launch, whose log it must not end. A sim given up before launch is left alone: the OC
holds only the flight it prepared at `PRELAUNCH`, which the next real flight uses.

**A sim's reset opens the pad average a sim's launch froze (#1783).** The raw-GNSS
filter's pad survey measures each satellite against the pad average, the receiver's
fixes until launch (`pad_average.h`), and the FC freezes the average at every launch, a
sim's included. The sim reset never opened it again, so after a sim that reached its
launch the average stayed frozen on the fixes from before the sim until a pad
calibration or a reboot. A rocket carried from the prep table to the rail after a sim
was surveyed against the prep table: within about 27 m the survey's corrections pulled
the raw filter's position there, and further away it corrected nothing. Now the freeze
records whose launch it was, and the sim reset acts on it:
- a sim's freeze is opened again with its fixes kept. The average never takes a sim's
  fixes, so it goes on as it would have with no sim;
- a real flight's is restarted, as a reboot would, since a sim Start in `LANDED`
  re-arms the FC for another flight. A flight restored after an in-flight reboot is
  frozen as at its launch, so it is restarted too;
- a rig replay's is restarted as well: its average is the replayed scene's pad, and a
  replay starts only at boot.

**The pad average fills on every raw receiver (#1790).** It holds ellipsoidal heights,
so it drops a fix whose receiver gives no geoid separation. The PX1105R and the GNSS
board give heights on the ellipsoid already, but their drivers said they had no
separation. So in every image that navigates on them (the Beetle V2's; the V10 board's
one image, PX1105R image and GNSS-board image; the V9's PX1105R image) the average never
filled: the pad survey never ran, and the app's pad card showed no pad average.
`gnss_geoid_policy.h` now gives the separation by receiver: the mosaic-G5's own once it
has reported it, a known 0 for the PX1105R and the GNSS board, and none for the u-blox.
The two drivers and the one image's auto driver give it through that rule, and the
collector passes it on in every build with one of them.

**The pad survey holds across the GPS week turn (#1789).** The survey uses a
satellite's correction once it has 30 s of residuals behind it. That span was measured
by subtracting raw times of week, which wrap from 604800 to 0 at the week turn (00:00 GPS
Sunday: late Saturday afternoon on the US West Coast, evening in the East). A satellite
tracked across the turn read a span of about -604800 s and was unusable for the rest of
its pass, so the survey corrected nothing until satellites relocked. The span now uses
the survey's wrap-safe difference, as its relock test and averaging step already did. The
GNSS board keeps the old week for at least 6 s after the turn, until it decodes the new one.
That used to leave its epochs untimed for 16-22 s, and every satellite in the survey started
over when they resumed (about 50 s). The FC now carries the week across the turn
(`sdr_rtcm::WeekCarry`, #1722): its driver for the clock line and the fix's date, the epoch
assembler and the replay tool all do so. Its epochs stay timed through the turn in the host
test of the driver's path; the survey's cost there has not been re-measured.

**A satellite's health follows its latest ephemeris (#1791).** The raw filter's
ephemeris store keeps each satellite's two latest issues, and the receivers re-send them:
the GNSS board every 30 s, the PX1105R/PX100 as its subframes complete, and the mosaic-G5
at each resend the FC asks for (on the pad, at PRELAUNCH, at launch and after landing). A
copy of a held issue, the same IODE and toe, was dropped as a repeat. But a satellite's
health can change within an issue (Galileo's E1-B status travels in word type 5, apart from
the IODnav), so a satellite flagged that way was fused until its next issue, about 10
minutes for Galileo, and one cleared stayed refused as long. Now a copy's health and
accuracy replace the held ones; the first copy's orbit, clock and group delay are kept (a
Galileo F/NAV copy repeats the I/NAV issue with its own clock, and the mosaic's decoder
refuses it, `SbfNav.h`). And a later issue held for a satellite is the one it broadcasts
now: flagged, it refuses the satellite though the issue before it is still the nearest. A
GPS issue is broadcast about 2 hours before its toe, so that flag used to wait up to an
hour. On the GNSS board a Galileo health change within an issue does not reach the FC yet:
the board re-sends an issue only when its IODnav or toe changes, which is for its own
firmware. The mosaic-G5, by its reference guide, drops the measurements of a signal it
knows is unhealthy, so there the fix's use is the reverse, a satellite cleared within its
issue.

**The raw filter's height above the pad follows its ionosphere.** Where the raw-GNSS
filter navigates, the pad datum is the filter's own position, averaged for 2 minutes from
when it is GNSS-aided and then frozen until launch, and the filter's height above the pad
(`imu_pos`'s up: telemetry's `u_pos`, the log, flight stabilization, and the apogee velocity vote's
15 m floor) is the filter's height less it. The filter's height moves when its ionosphere
changes: its source (none, the broadcast set, the pad survey's corrections), or its model
chosen anew under the same source. The datum did not follow, so that height carried the
change; when the change fell inside the datum's 2 minutes, the share of the average before
it did. Now a change on the pad that holds for 5 s starts a height datum of the filter's
own for that one height, and 60 s after the change it starts over once more, from a filter
that has followed it (`pad_datum_iono_policy.h`; the raw filter counts each choice of its
ionosphere on every built epoch, and the boot's first choice is not a change). It takes
only the fixes the pad datum would, with the filter still. The 60 s is an assumption read
from the code, not measured. The pad datum itself, its fix count and every height taken
from the receiver's own fix (the GNSS backstop's AGL, the GNSS ascent gate's) are as they
were: the receiver's fix does not move with the raw filter's ionosphere, and a restarted
datum could rest on a filter re-seeded on the pad. East and north, the reboot snapshot and
a degraded start keep the pad datum too.

**The RTCM path checks an ephemeris's week too (#1792).** The raw filter's ephemeris store
places a satellite by second of week alone, so a copy a whole number of weeks old (a
receiver's stored copy, sent at its start) is taken as today's, and can keep being selected
over today's copy until the satellite's next issue. The drivers' path (`addEphemeris`: the
mosaic-G5, the PX1105R/PX100) has refused a toe more than 4 h from the receiver's time since
#1645; the RTCM path (`onEphemeris`: the GNSS board) filed it. Now both take the same check
(`eph_week_check.h`). RTCM's week is taken as the week of transmission. A GPS set is sent up
to 2 h before its toe, so one sent late on Saturday for a toe early on Sunday carries the
week before; a Galileo or BeiDou set is sent after its toe, so one with a toe late on
Saturday, sent after the turn, carries the week after. The check allows each. What that lets
through is hours around the week turn: a GPS copy exactly a week old with a toe in the
week's first 2 h, and, by any rule that takes RTCM's week as given, a Galileo or BeiDou copy
sent just after a turn with a toe in the hour before it, a week later. A copy filed before
any epoch named the week, or under another week, is checked at the first epoch that names
it, before that epoch places a satellite by it, and goes if it is a day or more off. Whether
the GNSS board ever sends a stored copy weeks old, and which week its RTCM carries, is not
measured.

`MAG_CALIBRATION` is a bench-only state entered by app command and refused in
`INFLIGHT`/`LANDED`. While in it, kinematic checks are skipped, EKF init is inhibited, and
pyro servicing cannot run — the user is physically tumbling the rocket, and every automatic
path that could misread that has to be closed. Test-class commands are refused in it too,
and since #1153 that includes the simulator's Start: it used to reset the flight state to
`READY` underneath the session, which left the magnetometer's hard-iron offsets zeroed
(sampling runs on raw values) for the rest of the boot. A sim reset that does reach a live
session — a Stop, or the sim's own give-up — now ends it and restores the persisted
offsets, as a reboot would.

The session calibrates whichever magnetometer the board runs. With the I2C slot's chip
(IIS2MDC, or the QMC5883P behind it), the offset goes into that chip. With an MMC5983MA
(the Tinker-Beetle V2, or a V7 whose slot probe found nothing), the chip has no offset
register, so the converter subtracts the offset in software. The calibrator, the NVS
record and the apps see the MMC's counts restated at the IIS2MDC's 0.15 µT
(`TR_MagCalibrator/mag_cal_mmc.h`), so a saved calibration round-trips through a rocket
profile the same way on every board.

## Estimation

**Each image flies one navigation filter of two (#1626 K9).** Which one depends on the
build and, on the one image, on the receiver this boot finds:
- **The raw-GNSS filter** (`RawGnssShadow` running `RawGnssEKF`) fuses the IMU, the
  barometer, the magnetometer and the receiver's raw measurements: pseudoranges,
  Dopplers and, where configured, carrier phase. It flies on:
  - the mosaic-G5 image (V8, V9);
  - the V10 board's GNSS-board image;
  - the PX1105R image (V9, V10);
  - the Beetle with its PX100;
  - the one image (`-DTR_GNSS_AUTO_RAW=1`; the V9's and V10's default build since
    2026-12-11, so `-DTR_BOARD_V9=1` or `-DTR_BOARD_V10=1` alone builds it), when this
    boot's receiver gives measurements
    (`raw_nav_auto.h`, `rawNavChoice`: the one found, or with none found the one
    remembered).
  It runs in its own task ("Raw GNSS") on core 0 and steps at 100 Hz. Its epoch builder
  ("GNSS meas") runs one level below it, and each epoch's work is cut into slices so that
  neither holds the core (see the task note above). GpsInsEKF does not run there.
  With the PX1105R or the PX100 it also keeps one satellite whose Doppler stays wrong from
  holding every other satellite's out after a boost, and from moving the filter to its
  velocity (`stuck_sat_guard`, set in `applyPx1105rFlightSafeguards`). And from the apogee
  call on, a satellite it has refused for 3 s is let back in only where the other satellites
  do not say that this one is wrong (`rr_let_in_vote_s`, set there too); before the call, and
  always with any other receiver, it is let back in regardless. With any other receiver the
  filter flies without either.
- **GpsInsEKF**, described below, fuses the receiver's own fix. It flies wherever the
  receiver gives no measurements: the u-blox, and the one image when it finds a u-blox,
  or finds nothing and remembers nothing it could fly the raw filter on.

The flight logic reads the navigation filter the same way in both cases, through `ekf`.
On the raw images that is `RawNavAdapter` (`raw_nav_adapter.h`). It answers GpsInsEKF's
methods from the state the raw filter publishes, carried forward through each IMU tick
since then (#1626 K2). It reads healthy only while the filter runs and that state is
fresh (N4). On the one image `ekf` holds both filters and hands each call to the one this
boot chose. On the raw images step 4 of the loop pass (above) takes the raw filter's
latest state rather than stepping a filter itself. The raw filter's task posts its own
records to the flight log through the same I2S queue as the loop (see "Every record takes
one entry of the I2S queue" below).

GpsInsEKF, a 15-state error-state EKF, fuses IMU, barometer, magnetometer, and GNSS. The IMU feed is
converted from the sensor library's FLU convention (X forward, Y left, Z up) to the
filter's FRD (X forward, Y right, Z down) on the way in.

**Either filter can start without GNSS, and the telemetry says why.** With no usable fix,
the filter starts from the IMU and the barometer at a pad-relative 0 N 0 E, with GNSS held
out and flight stabilization off (`nav_start_policy.h`): at once for a receiver that failed its
bring-up, and since #1762 also for one that answers, 2 minutes after boot in `READY` or at
once in `PRELAUNCH`. A usable fix that comes later on the pad starts it over. The health
word's `SH_GNSS_ABSENT` is `SH_BAD` for every such start, because the apps in use read no
other value of it. Which start it was travels beside it as one of four codes
(`FCS_NO_GNSS_WHY_*`, `nav_start::noGnssWhy`): 0 none, or not known; 1 the receiver does not
answer (it failed its bring-up, or has sent nothing for 30 s); 2 it answers with no usable
fix; 3 it was left out of this boot, or this image only logs it. The code goes to the Out
Computer in `FC_STATUS_MSG` v7, over LoRa in bits 4-5 of the slow frame's status byte, and
to the apps in bits 11-12 of the Bluetooth key `fs`. Bit 10 of `fs` is never sent: both
apps keep their own past-apogee latch there. The code has no key of its own because a frame
without a fix can be 2 bytes short of trimming. Bits 13 and 14 say that the board switched
itself on ([protocols.md](protocols.md)).

These gates are worth knowing:

- **The GNSS vertical is held out of the filter from launch until it qualifies**
  (`GnssAscentGate.h`). The receiver runs its own navigation filter, and under boost that
  filter lags or collapses in the vertical while still flagging its fixes valid. On the
  historical flights every boost put the vertical velocity 5–25 m/s behind the IMU, most
  left the altitude 10–50 m low through the coast, and three low-satellite, high-g flights
  reported a frozen or reversed climb and altitudes 70–380 m off, at 1–2 m reported
  accuracy. So from launch the filter's vertical flies on IMU and barometer; GNSS altitude
  and vertical velocity are admitted, once, after burnout, when the altitude has agreed
  with the barometer for a second — within 15 m or 10 % of the height, whichever is
  larger (the 10 % is the barometer's own ISA error on a hot or cold day), after removing
  the GNSS-minus-baro offset learned on the pad. **Horizontal GNSS keeps flowing**: the
  corruption measured is vertical, and with the IMU alone the horizontal velocity drifted
  a median 14 m/s by admission. When the barometer cannot vouch — stale, outside
  25–125 kPa, or in the transonic lockout — the filter does not fuse it either, and GNSS
  is judged against the filter's own IMU-carried altitude instead. Where the raw-GNSS
  filter navigates, its altitude is no check on the receiver it fuses, so GNSS is judged
  against the IMU's own height (`InertialVertical`: the accelerometer rotated by the gyro
  from the pad, with no GNSS, barometer or filter in it; #1707). With the barometer dead
  and that height failed too, nothing is left to judge GNSS by, and it is admitted at
  once, as above the barometer's 25 kPa floor: held out, it would leave the apogee vote
  no voter. A barometer that stays
  flat after burnout while GNSS climbs is judged stuck (a sealed port): it stops being
  fused and GNSS is admitted at once. Once judged stuck it also has **no apogee vote** for
  the rest of the flight (#1764): its flat reading never passes, and with the IMU's voters
  out it held the vote at one of two. Until admission GNSS also has **no apogee vote**.
  Nor do GNSS or the pitch test before there is **evidence of flight** (#2157): the
  barometer above 15 m for a quarter second, or the IMU's own estimate above 15 m and
  climbing faster than 10 m/s. Neither test asks for any height of its own, so a launch
  call on the ground followed by a nose-down hold and a lowering was a quorum; the
  velocity test and the barometer's have always asked for 15 m.
  The state rides the flight snapshot (`gnss_admission`), so the log shows when and why
  the GNSS vertical came back.
- **GNSS acceptance** requires a 3D fix, a minimum satellite count, a horizontal-accuracy
  bound, and a genuinely new fix timestamp. Initialization applies tighter accuracy plus
  a low-velocity check, since the filter's init assumes a stationary pad.
- **Accelerometer attitude correction is disabled during powered flight and coast**
  (`use_ahrs_acc`), because specific force is nowhere near 1 g and gravity is not
  recoverable from it. It comes back on under the chute: the vehicles spin and swing
  through thousands of degrees on the way down, and the gyro alone ends a real descent
  with a median 38° of tilt error against 5° with the correction on.
- **The pad's levelling sets the tilt, never the sideways accelerometer bias.** At rest,
  gravity gives the two only as a sum, and a rocket rocking on its rail throws the IMU
  sideways in step with the twist, which the filter used to book as some of each. It left
  the pad 0.15 to 1.75° off its accelerometer's own mean on its eight flights of 2026-10-24
  to 12-06, with a false bias to match. Now the correction moves the bias along the
  vertical only, GNSS on the pad does the same, and the bias starts at 0.05 m/s² instead
  of 0.981. Those pads replayed for a minute end within 0.01°. In flight GNSS moves the
  whole bias, as before. The cost is that an accelerometer that is off sideways tilts the
  pad attitude by its offset over g (0.03 m/s² is 0.18°), which nothing at rest can show.
  The raw-GNSS filter does the same (`level_bias_hold`, #2062).
- **A saturated IMU is not measuring rotation** (#1190). When a raw sample since the last
  update had a gyro or high-g accelerometer axis at its rail, the filter holds its attitude
  (velocity and position carry on) until 50 ms after the last such sample: a vibration
  burst rails only some of its samples, and the ones between are as wrong. The apogee
  vote's own IMU estimate (`InertialVertical`, the accelerometer and gyro voters) holds the
  same way. Held over the railed samples alone, Monarch's (2026-12-13) took a burst's
  -200 to -800 dps mean: its pitch went from 74° to 21° in 0.3 s, its two voters tripped
  2.7 and 1.65 s before the top, and as two voters of four they carried the call over the
  barometer and GNSS, which both still read a climb. Since
  they share that one attitude they now count as **one voter, the IMU**, passing when
  either does: it needs the barometer or GNSS to agree, and calls alone only as the last
  sensor left, on the accelerometer's 15 m/s descent. The price is the slower partner:
  replayed on the 50 archived logs, calls came 0.24-0.53 s after the top where GNSS voted
  (the pair alone called at -0.1 to +0.26 s), and about 1 s after it where the
  barometer's 5 m drop decided.
- **Under the chute the filter switches to canopy mode** (#1580). Past apogee, once the
  low-passed specific force says drag holds the vehicle up — no deployment signal
  needed, which a motor-ejection drogue never gives the computer — velocity and position
  follow GNSS and the barometer instead of the accelerometer: the velocity is propagated
  at constant velocity with 2 m/s² of process noise. The specific force there is mostly
  swing, read through an attitude that is itself degrees off, while the vehicle's real
  acceleration averages to zero. On the real 2026-08-29 Rolly Polly V flight this took
  the velocity error under the chute from 4.2 to 1.3 m/s RMS, and across 3 s GNSS gaps on
  eleven real descents the median drift from 11.6 to 6.5 m. The attitude becomes a
  separate problem: the accelerometer correction waits for canopy mode (between apogee
  and the opening the specific force is free fall or the opening shock), and once there
  it can no longer move position or velocity, nor can GNSS move the attitude.
- **The heading comes from a calibrated magnetometer on the pad** (#1578). Gravity fixes
  the pad attitude's tilt, which is seeded exactly; nothing on the pad fixes the rotation
  about the vertical except the magnetometer. So that rotation is seeded from
  `PAD_HEADING_DEG` with a 30° uncertainty (it used to be declared known to 0.06°, and
  the logged heading was then 149° and 89° off on two flights), and the magnetometer
  sets it. Its heading measurement is formed without Euler angles, so it works on a
  vertical rail: the old e-compass skipped every sample within 2° of vertical. The
  magnetometer is fused before launch, under the chute and after landing, but not in the
  ascent: on the one flight with a usable (offline-calibrated) magnetometer, the
  heading set on the pad held through the climb on the gyro, while fusing it in flight
  lost it after the nose burst (#1586 revisits this). All of this needs a calibrated
  magnetometer — an uncalibrated one fails the magnitude check and is not fused at all.
- **The magnitude check is against the model's field at the pad datum, or none (#1788).**
  A degraded start before any usable fix (no receiver, one that failed its bring-up, or
  none usable in time) has no pad datum. Its zeros put the model at 0 N 0 E, 31.8 µT with
  −30.2° of dip, and a calibrated magnetometer at a mid-latitude site (46–58 µT, a dip of
  60–67°) failed every sample. It was never fused for the session, and the pad card's
  Mag went amber. The start now hands both filters no reference when there is no pad
  datum (`mag_reference_policy.h`), and the zeros also clear one an earlier start set (a
  sim's site). With no reference both filters keep the legacy 15–80 µT window (the raw
  filter's seed then carries no size or dip), and both take a heading only from a
  magnetometer whose stored hard-iron calibration is applied (or a sim's field), as the
  raw filter always has (#1590). The window alone would pass most of an uncalibrated
  magnetometer's attitudes. The pad card's Mag is amber when the filter's verdict is
  cal-suspect: off the model's size with a reference, no calibration without one. The
  declination with no pad datum is the configured one, 0 by default, so that heading is
  magnetic, off by the site's declination (about 12° at 35° N 118° W).

Once the landing detector has called it, the rocket itself becomes a measurement. The
filter fuses a **zero-velocity update** at 10 Hz for as long as the landed verdict holds
(#1418), because a landing can leave it holding a velocity that nothing will ever remove:
with no GNSS fix there is no velocity measurement, and a still airframe gives the
prediction no acceleration to subtract either. On Eagle Claw (2026-08-29) the last fix
came 4.2 s before the flag and the horizontal velocity then sat frozen at 10 m/s, walking
the logged position 20.9 m off the rocket in the two seconds the log had left. The update
is deliberately soft — its sigma is the detector's own 1 m/s definition of stationary, at
two sigma — so a fix, which carries about five times the information per second, still
wins if the verdict is wrong. It corrects position and velocity only: a velocity
measurement cannot tell an attitude error from an accelerometer bias, and allowed to
choose between them the filter picks wrongly. Attitude stays the accelerometer's job.

Baro has its own hazards. Above roughly Mach 0.76 the static port reading is unusable, so
a lockout suppresses barometric apogee voting between 260 m/s (on) and 240 m/s (off).
Well below that, the airflow over the static port already biases the pressure in
proportion to dynamic pressure (#1579): fitted over boost and early coast, 45–100 m of
altitude error at burnout on three of five airframes, low on one and high on the others,
smooth enough to pass the spike gate. So the filter fuses the barometer with a noise that
grows with dynamic pressure — σ² = (2 m)² + (0.0075 m/Pa · q)², q from the filter's own
speed and altitude, the slope being the five airframes' mean coefficient. At burnout speed
that is ~45 m; on the pad and under a main it is the 2 m it always was. Over the ascent this
took the replayed altitude error from 34, 25, 19, 4 and 5 m RMS to 3, 6, 5, 1 and 5 m,
and 38 to 6 m on the simulated flight with a modelled port. While the GNSS vertical is
held out (above), a horizontal fix no longer reaches the vertical through the covariance
either — once the barometer stopped masking it, that leak alone ran the Rolly Polly V
replay's ascent altitude 12 m RMS off.

**A filter restarted in flight keeps the barometer's offset (#1795).** On the raw-GNSS
images a navigation filter that stops in flight (a state gone non-finite, an IMU hole over
5 s, the IMU clock running back a second or more) is restarted from its last good state
through the restore path. The restart cleared the barometer's offset learned on the pad, so
the first sample after it took the offset afresh against the filter's height at that
instant. At speed the static port is off by its dynamic-pressure error (above), the new
offset took that error in, and it stayed frozen to landing: for a port that reads low, by
the issue's estimate, a restart at 150 m/s near 1,000 m leaves the height about 90 m high.
The 30 s barometer hold-out also ran again from the restart. Now a restart keeps the offset
the filter already has this boot (learned on the pad, or taken at a reboot's restore) and,
once frozen, the hold-out's time since launch (`RawGnssShadow::start`). In a host test that
restarts the filter at 151 m/s about 1,400 m up, with no satellites and the barometer
reading low by the port model, the height at the top of the coast matches the truth to
0.1 m, where the old code ends 74 m high: the port's error at the restart. A filter with no
offset yet still takes one at its first sample, as a reboot's restore does; the reboot's
start height is rebased on the barometer first when one vouches for it in time
(`raw_nav_policy.h`, `RestoreHold`).

**After a frame change on the pad the filter starts again at once (#1784).** A re-snap
of the board-to-rocket frame on AUTO, or an orientation set from the app, clears the
navigation filter so it starts again in the new frame. It started only on the next fix
that passed gate 3 (under 2 m/s), and the estimator runs in PRELAUNCH too. So a re-snap
from the last still window just before ignition could fly the rocket with no navigation
filter: no raw filter feed, no barometer fusion, no transonic lockout, flight stabilization off. On
the raw-filter images a start on the pad reached the raw filter only through its next
seed, at most once a second, so a launch before it flew the raw filter in the old frame.
Now the filter starts from the held fix (`frame_restart_policy.h`) as soon as that fix
passed gate 3 and is under 0.5 s old, the start's gyro ring has refilled in the new frame
(about 20 ms), and the rocket is at rest on the pad, within 2 s of the change; otherwise
on the next slow fix, as before. While the ring refills no start of any kind runs, so a
fix on the change's own pass, or a degraded start then, no longer starts the filter from
the old frame's gravity. A second change while a restart pends marks it again. Every
start sends the raw filter its seed on the next tick.

**On the Beetle V2 the PX100's 1PPS takes the receiver's delay off its epochs (#1771).**
The PX1105R driver places each raw epoch on the FC's clock by when its 0xE5 frame's first
byte arrived (`GnssTimeSync`, the arrival line). That line sits late by the receiver's own
delay from an epoch to its output, which was never measured: every epoch was fused that
much late, about 3 m/s of velocity error per 30 ms at 10 g in the boost. The Beetle V2
wires the PX100's 1PPS to GPIO47. Each rising edge is taken to mark a whole GPS second
once the receiver has a fix. That is SkyTraq's description, assumed, not measured on this
board. So the line, read at the edge, says how far behind GPS time it sits. The driver
takes the median of the last eight edges (`Px1105rPps.h`) and sets the line's latency to
it as the line moves. Every epoch and fix is then placed on its instant, to within the
line's wander between its one-second refits (0.1 ms in the host test's simulated wire),
and every `GNSS_CLOCK_MSG` logs the delay as `latency_s`. Edges with no fix, before the
line is valid, or more than 0.1 s behind their second are refused. A run of edges that
does not agree within 2 ms is never taken up. Once taken up, the delay is kept if the
pulses stop. A pulse at a steady offset from the GPS second inside that window would be
taken as part of the delay, and nothing on board tells it apart: a scope on the pulse
against the UART, once on a Beetle V2, settles it. The receiver profile's
`epoch_latency_s` stays 0, or the filter would take it off twice. The V9's and V10's
PX1105R carrier has no 1PPS on the FC, so its epochs stay late by the delay. A Beetle
V2's log gives the PX100's, which the carrier's may share (assumed: the same receiver,
but the delay also holds whatever it sends before the 0xE5, which the message set and
rate decide).

## Control

Two mutually exclusive modes, chosen in the app.

**Roll control** nulls roll rate with a PID driving the fin tabs through the control
mixer. It starts once **two** activation gates have both opened: a configurable
`roll_delay` after launch, and a configurable `roll_min_speed` the vehicle must reach.

The speed gate exists because fin authority scales with the square of airspeed while the
delay only tracks the clock, and the time to reach a useful speed changes with motor,
mass and rail exit. A loop that engages at rail speed commands deflection the fins cannot
deliver, winds up, and then departs when authority arrives. The 54 mm roll-control flight
of 2026-08-29 flew with `roll_delay` at zero: it engaged at 7 m/s, held the fin command
at its ±20° limit for a third of the first half second, and reached 904 °/s of roll at
T+0.50 s as authority came in around 40–55 m/s. `roll_min_speed` defaults to 0, which
disables it and preserves the delay-only behaviour.

The speed gate is a **latch**: once satisfied it stays open for the flight, so control
does not drop out and re-engage as the vehicle slows through apogee. It reads the EKF
speed, so it cannot open before the filter initialises. If it never opens the fins stay
neutral for the whole flight — burnout, apogee and every pyro channel are detected
outside the servo branch, so recovery is unaffected. That is the safe failure, and the
firmware logs a warning once if the gate is still shut five seconds after launch.

**The roll PID's gains and limits are checked, and a non-finite fin command is neutral
(#1727).** The app's PID config (kp, ki, kd and the command limits) went into both roll
PIDs and NVS unchecked, from the config frame and again at every boot. Limits entered the
wrong way round (min above max) held a fixed deflection on all four fins, and a NaN passed
every clamp to the servo, where the float-to-int cast, as the 11-24 review's compile for
the P4 reads, puts every servo on its minimum pulse (not run on a board). Both showed only in INFLIGHT, or in the ground roll test. Now a config with a
non-finite value, a negative gain, or limits that are not min < 0 < max within 90° is
refused whole, with the previous gains kept (`PidConfigGate.h`, which the OC's cache
asks too). The boot also loads each roll and flight stabilization tuning value through the bounds
its config frame uses (`roll_tuning_bounds.h`), and `setServoAngles` drives a
non-finite angle as 0°, the calibrated fin-zero, whatever its source.

**Flight stabilization** adds a proportional-navigation law on top. It is gated on the *same* two
activation gates, which is the subtle part: flight stabilization begins after **launch**, not after
burnout. To keep flight stabilization out of the boost phase, set `roll_delay` to approximately the
motor burn time.

Flight stabilization additionally requires a healthy EKF, sufficient airspeed, and a tilt within
limits. The tilt check is a **latch** — once tripped, flight stabilization is off for the remainder
of the flight and the vehicle reverts to roll-only. Before the activation gates open, and
whenever the EKF is unhealthy, the control path falls back to a pure gyro rate-null that
needs no state estimate at all.

**Four additions to the guided fin command, each off at 0.** The law turns the wanted
sideways acceleration into pitch and yaw fin angles with one fixed gain, `accel_to_fin`
(degrees of fin per m/s²). The same fin angle pushes harder with the square of the speed,
so a gain that suits 80 m/s is several times too strong at 200 m/s, and nothing in the law
opposes a turn rate. The additions come after that gain, in both laws
(`rate_tilt_policy.h`, host-tested against the simulator's code), set from the app with
command 65:

| Setting | NVS | What it does |
|---|---|---|
| Gain Falls Above (m/s) | `gfs` | above this speed at sea level air density, `accel_to_fin` and Boost Tilt Hold fall with dynamic pressure; below it, they are unchanged |
| Rate Damping (° per rad/s) | `grd` | fin against the pitch and yaw rate; given at 35 m/s and scaled by dynamic pressure, at most 4 times as much (below about 18 m/s) |
| Boost Tilt Hold (° per rad) | `gbt` | fin against the lean from vertical, only until burnout; falls above the speed in the first row |
| Fin Pulses (°) | `gpl` | short measuring movements in the coast, below |

All three gains then follow the fin's force over speed, so one set of them suits an airframe on any
motor. The app works the set out from the airframe's CFD and bench numbers, and checks it for
swinging (*Airframe numbers* in `docs/plans/rockets-and-devices.md`).

With all four at 0 the fin command is bit for bit the one the law gave without them. A
setting out of range, or a value that is not finite, adds nothing. The turn rate is the
navigation filter's (the gyro less its bias, none during a shock's hold), from whichever
filter flies: `RawNavAdapter` answers for the raw-GNSS filter as `GpsInsEKF` does.

The pulses (`tab_pulse_policy.h`) are for measuring how strongly the fins turn a new
airframe. Six pairs, pitch and yaw in turn, run from 2.9 s to 5.9 s after launch, each
+size for 0.25 s then −size for 0.25 s. A pulse replaces the steering of its own axis; the
other axis and the roll go on. They run only after burnout, between 30 and 70 m/s and
within 20° of vertical, and a pair that loses one of those stops and is not finished.

The fin ground test runs the same rate damping and tilt hold, as at 35 m/s with the motor
burning, so a wrong sign shows in the hand. It runs no pulses. The 500 Hz log record
(`FlightStabilizationIdData`) carries the gain each pass flew, not the setting, and marks
the passes with a pulse; the launch config snapshot carries the four settings. An app from
before them leaves them as they are (`FlightStabilizationRateTiltData::present`). An out
computer from before them relays a shorter frame, which the flight computer refuses and
logs, so both computers are updated together.

**When flight stabilization comes back, its step starts over (#1786).** Flight stabilization drops out for any
pass that does not take the guided branch, such as an unhealthy EKF (on the raw images, a
filter that stopped, or one restarting in flight) or a stale IMU. In a sim, or a restored
flight's command window, servo control can also be turned off from the app; a real flight
does not poll for commands. The flight stabilization law's step was the time since the last guided pass,
and the guided branch's roll PID took its own from the time since its last call, so the
first guided pass after a drop-out stepped by the whole outage. The roll PID's I term took
Ki × error × outage at once and kept it: about 3° of roll fin after a 3 s stale IMU with
the airframe rolling at 100 °/s. After a sim earlier in the power cycle, the flight stabilization law's
first step of a flight was the whole pad wait. Now both take one step
(`guided_clock_policy.h`), and on the first guided pass after any pass without flight stabilization it
is the loop's period, 1 ms. `flight_stabilization_active`, which every such pass clears, is what says
so. On that pass the roll PID's derivative starts over from the rate at the return, and its
I term, the fin trim, is kept. A pass with servo control off resets the roll-only
controller, as a stale IMU does, and turning flight stabilization off from the app resets it as the
handback from flight stabilization does (#568), so neither steps it by a gap either.

**AUTO keeps a board's axis on a rail up to 20°, and flight stabilization refuses the exact frame
(#1785).** On AUTO (the default) the FC re-derives the board-to-rocket rotation from pad
gravity and latches it at launch. Pad "up" within 5° of rocket +X keeps the frame; within
the snap tolerance of a board axis it snaps to that axis; further, it takes the exact
rotation for an off-axis mount; an exact frame gives way to the axis as soon as pad "up"
is within the snap tolerance of it. Gravity cannot tell an off-axis mount from a tilted rail,
and with the snap at 15° a correctly mounted board on a 15-20° rail was taken for an
off-axis mount: rocket +X pointed straight up on the pad, the rail angle off the
airframe, and the tilt latch read low by that angle. The snap is now 20°, the steepest
rail these rockets fly and the high-power codes' limit (`orient_auto_policy.h`); a board
mounted 15-20° off an axis now snaps to the axis instead, that far off the airframe. A
steeper rail, or a mount further off an axis, still gives the exact rotation, and flight stabilization
does not steer in it: launch latches the frame's trust beside the heading's, and its
reason is the same `GF_NO_HEADING` bit (the flight report says which it can be). Roll
control still runs in it. No manual code describes an off-axis mount (the 24 are
axis-aligned), so a board meant to fly flight stabilization has to be mounted along an axis.

**The pad calibration runs by itself in PRELAUNCH.** The gyro/accel window (the gyro's
zero-rate offset, and the high-g accelerometer's bias against the low-g: the app's "Gyro
Calibration") used to open only on the app's tap. In PRELAUNCH the FC now opens it once
the pad orientation estimator's still windows have come three in a row (about 6 s) with pad
"up" within 20° of rocket +X and within 2° of the run's first (`auto_pad_cal_policy.h`).
No operator holds the rocket still for that window, so it is cancelled as soon as the run
breaks: a late or tilted window, a frame change, a ground test, leaving PRELAUNCH. One
calibration a boot, the app's counting too; a window that did not commit is tried again
after 30 s, five times at most. It commits as the app's does (the same NVS keys, the same
status to the app). `config::AUTO_PAD_CAL` turns it off. Not in a sim, a replay or a
ground test.

**A calibration that commits tells the filters.** Its new gyro offsets make every sample
read lower by the change, under filters that are running. Left to learn that, GpsInsEKF
still had two-thirds of a one-count step (0.14°/s) in its rate 30 s later, and the raw
filter had turned 2.7° in 60 s on a still bench (replays, 2026-12). So `gyroOffsetHandOff`
(main.cpp), for the app's tap and the automatic run alike, has each take the change off
its gyro bias, and the rate it works with does not step: `GpsInsEKF::shiftGyroBias` at
once; the raw-GNSS filter on core 0 through `ShadowLink::gyro_shift`, at the first tick of
the new offsets (`RawGnssShadow::gyroOffsets`: its filter's bias, the pad's kept bias and
the heading fit's), with `RawNavAdapter::shiftGyroBias` covering the states it published
before that tick. Every seed carries the offsets its bias is in terms of, so a filter
started from an older seed takes the change and one started from a newer seed does not
take it twice. The covariances stand.

**A phone's saved copy never replaces the board's own calibration (#2157).** The apps used to
push the sensor cal they have saved for a board at every connect (BLE 62). Since `T09-S3` they
read first (BLE 63), take what the board has as their copy, and send theirs only to a board that
answers that it has none ([Boards and Rockets](../plans/rockets-and-devices.md)); an older app
still pushes, so the FC has the rule as well. The FC used to store and
apply it whatever it held. A phone saves a calibration only when one is run or accepted in the
app, so its copy misses the one the board makes by itself in PRELAUNCH: a reconnect at the
rail put the old offsets back, with no second window that boot, and without telling the
filters. Now the FC takes the gyro offsets only when it has none stored, and the high-g bias
likewise (`sensor_cal::takesSavedCopy`), as after an erase. A copy only ever came from the
board, so it is never newer. Gyro offsets that are taken go through `gyroOffsetHandOff`, but
not in a sim, whose samples take no offset. Either way the FC answers with what it uses. To
replace a bad calibration, run the app's Gyro Calibration again.

The magnetometer's hard-iron calibration comes the same way (BLE 55, read with 61), and the same
rule holds: taken only when the board has none in the format this image reads. The board never runs
that one by itself, so the older copy there is a second phone's: it used to replace, at
connect, the one the board got from the first. To replace a bad one, run the mag cal again.

## Pyro

Four independent channels, each with a configurable trigger mode and value, continuity
sensing, and an arm/fire pair. They are serviced only from the `INFLIGHT` state, and
`pyroSafeAll()` runs on landing.

The initialization sequence is deliberately hand-rolled — see Gotchas. This is the one
part of the FC that can do something irreversible to a person standing nearby.

**A ground test that may be old is refused.** The continuity test and the test fire come with
the Out Computer's answers to the 250 ms poll. An answer stays staged while this computer
hangs or the bus fails, so the first one after a pause can hold a test fire from before it. The
Out Computer takes an old test back, unless its own loop is busy, with a download for one. So
this computer checks as well: when its good answers paused for more than 2 s, it refuses both
tests in the answer that ends the pause and in the next three (`PyroTestAgePolicy::AnswerWatch`,
`[I2C RX] pyro test … REFUSED` on its console). Three is what the Out Computer's I2C driver
has room for when reads time out. A refused command counts as seen, so that the Out Computer's
repeats do not run it either. After a boot the first four answers are treated the same way.

### Pad continuity, once a second (#1716)

`servicePadContinuity()` reads the four continuity pins once a second in `READY`,
`PRELAUNCH` and `LANDED` (`pad_cont_policy.h`). A reading replaces the reported one only after
two reads in a row agree on it, so a change shows within 1 to 2 s and one spike on a pin cannot
flip a channel. Before this, outside a fire the FC read the pins only at the `READY → PRELAUNCH`
edge and on the app's continuity command (35), and reported that one reading for the whole pad wait:
a lead pulled out on the rail kept showing continuity, and an e-match connected after the
GNSS fix showed open until someone asked for a reading. Both one-shot reads still land at
once, and the reader carries on from what they found.

- It runs at loop level, so it reads during ground and servo tests too.
- It is a bare pin read with the arm down: on every board but V5 the divider runs from the
  FC's own supply (#264). V5 reads continuity only with the arm up, so it keeps the
  `PRELAUNCH` read and command 35 and has no reader. The apps send 35 only when a channel's
  test screen opens and after its fire: the Test Continuity button is gone (2026-12-28).
- It does not read while the arm is up or a channel is Queued, settling or firing (a channel
  mid-pulse reads open either way). In flight the `ArmSettle` read refreshes a channel as it
  fires.
- **A fired channel does not stop it (#2157).** A ground test leaves its channel Done until the
  next launch or a restart, and a simulated flight leaves every channel it stepped through
  Done until its Stop. One Done channel used to stop the reads of all four, so a lead pulled
  out after a ground test kept showing continuity. Now the fired channel reads open once its e-match has
  burned, and closed when a new one goes in. An enabled channel that was test-fired therefore
  turns the pad verdict to "Do not fly" until it has a new e-match. A test fire ends by
  clearing the reads counted so far: one from before the pulse never pairs with one after it.
- **It reads after landing too (#2157),** so a charge that did not fire can be told from one
  that is gone. The post-flight lockout (#317) holds the arm down, and a bare read never raises
  it. Closed after a fire is not proof that the charge is live: a burned e-match can short.
  After a normal flight the enabled channels whose e-matches burned open read red in the apps'
  Sensor Health, where they used to keep the reading from the flight.
- Each time it starts it gives the four pads back to plain GPIO input, as command 35
  does before its read, and it logs each change (`[PYRO] Pad CONT chN: continuity -> open`).
- On USB power alone every channel still reads as continuity: that comes from the hardware.

### Triggers that cannot fire (#1775)

An enabled channel's trigger must pass one check (`PyroConfigGate.h`, shared with the
Out Computer): mode 0 or 1, a finite value, a delay of 0 to 120 s after apogee, or an
altitude of at least 30 m above the pad on descent. The 120 s is a policy bound: a
deployment by time is a drogue or its backup, and a main is set by altitude. Each of the values it refuses leaves the
channel unable to fire when it is needed. A mode other than 0 or 1 matches neither trigger
branch. A NaN value never passes a comparison. An altitude at or below 0 m fires at
touchdown on a trusted barometer, or never if the landing site is higher than the pad. A
delay longer than the descent never fires, because the triggers are serviced only in
`INFLIGHT`. A disabled channel is not checked: nothing reads its trigger.

- **A config frame that fails is refused whole.** The FC keeps the config it holds, logs the
  failing channel and rule, and marks its config report to be re-sent, as an accepted
  frame's is. The Out Computer refuses the same frame before relaying it (command 34) and
  re-sends the pyro readback, so the app's tiles show what the rocket holds. Neither app
  sends one.
- **A stored record that fails is held as stored.** This can happen with a record saved before
  the check, or a corrupted one. Dropping it would disable all four channels, whose health
  bits then read NA and leave the pad card green. Held, the failing channel's `SH_PYRO`
  bit reads BAD whatever its continuity, until a config that passes is sent. The
  measured-continuity bits still report the e-match.

### Who fires when: deployments in turn, an air start together (2026-12-02)

The Out Computer cuts arm consent on 30 A, and on sustained current: 18 A for 2 ms or
11 A for 5 ms (`pyro_fault_trip_policy.h`). On the Beetle V3 the U9 latch also cuts a short
that pulls U9 out of full enhancement. Two e-matches firing together, plus the board,
usually draw 11 A or more, so the FC fires its channels in groups, one group at a time
(`pyro_sequence_policy.h`):

- **A deployment channel (time after apogee, altitude on descent) fires alone.** A drogue
  and its backup set to the same trigger fire 470 ms apart (10 ms settle, 200 ms pulse,
  260 ms gap), so a short on the first cannot take the second, and the second finds consent
  back up after a trip on the first.
- **Air start and staging channels (time after launch, time after burnout) set to the same
  trigger fire together.** An air start is never staggered: igniters lit at different
  times give asymmetric thrust. The FC starts the group's settle on one pass and raises
  every FIRE on one pass. The snapshot it sends as the group starts (#1760) tells the Out
  Computer, which stands its sustained tiers down for that pulse (400 ms at most, once per
  channel per flight). The 30 A limit stays, and so does the V3's latch.

Limits that follow, for whoever sets up a flight:

- **Two igniters at once at most.** That is two channels on one trigger with one igniter
  each, or one channel with two igniters in parallel. Two J-Tek e-matches at 8.4 V draw
  about 11-14 A, about 19 A at the low end of their resistance spread, plus up to 5.5 A of
  board (the pair modeled, the board measured on the V10's 11-21 flight). A third igniter
  can reach the 30 A limit. The firmware cannot count igniters. It does not refuse three
  channels on one trigger (it fires them together); the Out Computer's console notes it.
- **Air-start groups at least 0.47 s apart.** Two groups (an opposing pair after another,
  say) set closer than that still fire each pair together, but the later pair fires
  0.47 s after the earlier one, not at its set time. The Out Computer's console notes a
  config that does this. Channels count as one group only when their triggers are met on
  the same pass: set them to the same mode and the same delay.
- **Two igniters on one deployment channel are at risk.** A deployment pulse keeps the
  tiers, and a pair draws 11 A or more. Use one e-match per deployment channel.
- **A ground fire test keeps the tiers.** Testing a channel with two igniters can trip the
  11 A rule and lose the pulse. Test each igniter on its own channel.
- **Beetle V3: a pair on a soft pack can trip the latch** (modeled: a pack over about
  0.3 Ω sags VBAT_CON to about 4 V, pulling U9 out of full enhancement). The V10's pack
  measured 0.19 Ω. Open: a hardware decision for the V3 latch before the V3 is ordered.

None of this has fired on a board yet: it is host-tested
(`test_pyro_sequence_policy`, `test_pyro_fault_trip_policy`), and the currents are the
review's model except where marked measured.

### The energy store is NOT inert on USB-only power

Accepted as-built on V9, 2026-09-09 (#669). Do not connect e-matches during a
USB-only bench session.

The charge path is battery-only by design — R20 hangs on VBATT, which only the
pack reaches. But with V_CAP at 0 V and the logic domain powered, which USB
does power, each of the four continuity pull-ups (R8/R10/R12/R18, 49.9 kΩ to
the 3.3 V rail) forward-biases its own fire-FET body diode into the V_CAP bank.
That is roughly 210 µA total, charging the 10 mF bank with a time constant near
125 s toward about **2.5–2.7 V** — some **30–35 mJ**, deliverable at about
**2.4 A** into a 1 Ω match, which is above typical e-match all-fire current.

So on a USB bench session only the control-side faults stand between that store
and ignition. The energy side is not the guard it is often assumed to be.

Two circuit fixes were considered for a future spin and both were declined for
now: re-referencing the continuity pull-ups to V_CAP (kills the path, no flight
cost) and a 2.2–4.7 kΩ bleed across V_CAP (costs 2–4 mA continuously from the
pack in flight). The accepted position is that this is documented and worked
around procedurally. If the pull-up reference is ever revisited for another
reason, moving it to V_CAP closes this for free.

## Camera start

A RunCam start runs from the main loop (`serviceCameraStart()`), never inline: power on,
wait at least `RUNCAM_BOOT_MIN_MS` (2 s), then poll GET_DEVICE_INFO until the camera
answers or `RUNCAM_BOOT_MAX_MS` (8 s) after power-on, and send START_RECORDING (twice more
150 ms apart). The probe never waits on the camera: a request goes out on one pass and later
passes read what has arrived with a zero timeout (`runcam_probe_policy.h`). On the pad a
silent window power-cycles a dark or unmonitored camera (up to two retries, 3 s off each)
before the blind START; a camera whose rail the Out Computer sees drawing running current
records blind and keeps its power.

**In flight (#1720)** the same probe runs: a camera that answers starts at once, and a silent
one gets the blind START at its boot deadline. A silent window in flight never power-cycles,
and a retry whose off-time ends in flight powers the camera back on and waits for its boot.
Until #1720 a launch dropped the probe (#568, from when a probe could block the loop 60 ms)
and sent START_RECORDING at once, 0 to 2 s into a boot that can take 8 s, and then ended the
sequence. A camera started less than about 8 s before liftoff, or mid-retry, recorded nothing
unless it was set to record on power-up. Worst case now: a launch at the start of a retry's
off-time starts recording about 11 s after liftoff.

## Talking to the Out Computer

Two links, opposite directions, different roles.

**I2S carries telemetry out.** The FC is master TX, streaming packed sensor frames
continuously. A sender task on core 0 owns the write so the flight loop never blocks on
it. During an OTA the link flips: the FC becomes slave RX and receives a firmware image
through the same pins. The Out Computer's finish or abort command ends that session — or,
if neither ever arrives (a dropped command, an Out Computer reboot mid-transfer), the FC
ends it itself: no accepted image byte for 30 s once the Out Computer has released the
clock, and a new begin supersedes a session that is still open (#1116). Left open, the
flipped link means no telemetry out, the navigation filter paused and the flight loop
throttled, with no way back short of a battery pull.

**Every record takes one entry of the I2S queue, and the log says what it lost (#1800,
#1801).** The flight loop and the raw-GNSS filter task post every log record to a
512-entry queue without waiting, and the sender drains it at the link's rate. A record
that finds the queue full is dropped. Those drops, the records the sender failed to
write, and the frames a GNSS driver lost before the loop took them were counted only on
the console, so a hole in a log read as a sensor stall. Now `FcStatusData` v3 carries four
counts since the FC's boot, 5 times a second: the records the queue refused, the records
the sender failed to write, the GNSS frames the driver lost, and which of the refused
records were the raw filter's. `plot_flight_data_mini.py` prints where they step (an FC
reboot, its time going back, starts them over). The likeliest way to fill the queue was the GNSS receiver's log ring drained at
once after the boot or a stall, a burst the link's average rates never showed: with
the GNSS board on the V10 board, about 520 of the 512 entries by the link-budget test's
model, with the IMU sent as a partial batch every loop pass. So the loop now takes a
GNSS log frame only while fewer than 64 records wait in the queue
(`gnss_log_drain_policy.h`): the backlog waits in the ring instead, and the same model
peaks at 53-56 % of the queue for every receiver. A ring that overflows behind a long
stall is the driver's count. In steady flight the queue holds a handful of records and
nothing changes. The model is the test's, not a measurement.

**I2C carries commands in.** The FC is master and polls the Out Computer every 250 ms,
reading a combined `[status][optional config]` response of exactly 96 bytes. The protocol
is pipelined — read the previous query's response, then send the next query — so the Out
Computer gets a full poll interval to prepare each answer.

That poll is **skipped entirely during `INFLIGHT`**, with one exception: a simulated
flight keeps polling so a stop command can land mid-run. In a real flight, no app or
ground command reaches the FC at all.

**No poll starts while launch is being confirmed (#1730).** The poll and the command it
carries run on the flight loop, ahead of launch detection in the same pass. A pass
usually costs a few ms, but a config command whose cached bytes miss falls back to two
I2C reads with 100 ms timeouts, and its handler then writes NVS: about 0.3 s at worst
(from the code's timeouts; not measured). A pass like that at ignition delays the pass
that confirms launch by as much, and past 133 ms at 3,840 Hz it overflows the IMU queue,
which drops the oldest samples. So while a launch detector is part way through its run
(`TR_KinematicChecks::launchCounting()`: a push the accelerometer is counting speed
over, which begins on the first sample above 2 g, or the baro-only climb count) the loop
starts no poll (`oc_poll_hold.h`). On the 2026-05-17 boost that hold runs from ignition
to the latch, about 150 ms; the longest over the 50 logged boosts is 435 ms (#2157). A
hold that reaches 1 s with no launch polls again, so a counter that sticks never cuts the app off on the pad, and a
held command costs nothing because the Out Computer repeats a command for a number of
polls. A slow pass that started just before ignition is not helped. Any command pass
that holds the loop more than 10 ms is logged on the console with its command, which is
how the bench measures what a command pass really costs.

---

## Gotchas

Things that have cost real bench time.

**Never use `gpio_reset_pin()` on a pyro output.** It briefly enables the internal
~50 kΩ pull-up as part of its disable configuration. The gate drivers are pre-biased
NPNs with a 2.2 kΩ base resistor and 47 kΩ base-emitter pull-down, so that pull-up biases
the base above V<sub>BE</sub> for the microseconds between reset and the subsequent
pull-up-disable — long enough to momentarily turn on the ARM and FIRE MOSFETs and twitch
the squib rail at boot. `safePyroOutputInit()` exists for exactly this: it pre-loads the
output register to 0, detaches any peripheral signal, selects plain GPIO on the IO MUX,
and only then enables drive, so the pad goes from high-Z straight to driving low.

**The barometric ground reference only follows slowly in `PRELAUNCH`, and it has to.**
Through `INITIALIZATION` and `READY` it is re-seeded from every steady sample. If it kept
doing that, the pressure ratio would stay near 1.0, computed altitude would stay near
zero, and the launch detector's barometer-only path (its last resort with a dead IMU,
#1108) could never see the boost. With a working IMU launch is called on the speed the
accelerometer counts, 10 m/s gained in one push, and the barometer is not consulted
(#2157). But
frozen at `PRELAUNCH` entry, as it used to be, an hour on the pad flew the weather's
drift as an altitude error: 1.5 hPa is about 12 m on the main's height (#1732). So in
`PRELAUNCH` it is a first-order follower with a 60 s time constant
(`GroundRefFreeze::trackedDatum`): within a pascal or two of the weather, within half a
metre three minutes after a carry to the pad, and still during a launch's first half
second. In every pre-flight state `GroundRefFreeze` also holds it while the pressure
moves faster than handling can move it, so the boost never drags the reference up with
it (#1108). Before `PRELAUNCH` the hold rolls the reference back to the pre-motion
pressure; in `PRELAUNCH` the follower's value already is the pad's, and it keeps it.

**A sensor that does not come up at boot is left out, not waited on.** Setup runs
before the flight loop and before an in-flight reboot's restore, so a bring-up that waits
forever costs the whole flight. `SensorCollector::begin()` bounds every one: the barometer
for 5 s, the GNSS receiver at its deadline (#557), the magnetometer for about 2 s (#1773),
and the IMU for about 2 s (#1713). On a flight in progress the magnetometer gets one try and
the IMU 100 ms. A part that does not answer, or will not configure, is turned off, and the
boot sets `FCB_DEG_SENSORS` with a log line that names it. With no IMU the flight loop still
runs. Launch falls to the barometer-only detector, and apogee and the deployments to the
barometer's and GNSS's paths. Staging and air starts lock out (attitude lost), the fins stay
off, and no navigation filter runs, since each steps on IMU samples. The IMU's driver
clears its enable flags in `begin()`, which turns the outputs off, so a retried bring-up
turns them on again.

**A barometer that goes quiet in flight is restarted.** The sensor task reads the BMP585
only on its data-ready pulse, so a chip that stops pulsing would never be read again.
Monarch (BARC 2026-12-13) lost its barometer this way. The apogee charge's pressure, past
the part's 125 kPa range, and its heat reached the sensor, and 2.2 s later the pulses
stopped for the rest of the flight. The same chip read normally on the bench five days
later. Now 50 ms with no frame sends it a soft reset (`baro_restart_policy.h`). Settling
takes 5 ms; a later pass then runs the boot's own init and configuration
(`configureBmp585_()`), so the IMU is never held up. The restart repeats every 0.5 s
while the chip stays silent. A chip that comes back on the first try is converting again
long before the flight loop's 0.5 s staleness gate would notice. The filters take it back
as they would any late sample: the spike gate scales with the time since the last one.
`FC_STATUS_MSG` v6 logs the restarts, those the chip answered, and the chip ID the last one
read back (`FcStatus.baro_*`). The barometer frames after a restart show whether it
converts again. A part that never came up at boot is left out, as above.

**Do not clear `out_pending_command` when you dispatch it.** The Out Computer repeats
each command across several polls for I2C reliability, and that field mirrors what the OC
is currently reporting. Clearing it at dispatch makes the reset fire between polls and
every repeat re-executes the command. The dedup key is `last_processed_cmd`, and it
resets only when the OC actually reports 0.

**A config retry means the next poll, not the next loop pass.** A config handler that
finds no config frame in the read clears the dedup key so that the OC's next delivery —
which re-stages the frame — gets another attempt. That only works because the dispatch
block runs solely on the pass that polled. `out_pending_command` is written by nothing but
the poll, so a dispatch that ran on every pass re-fired about a millisecond later against
the same stale bytes and spent ~38 ms per pass inside `readConfigFrame()` — a ~26 Hz
flight loop for the rest of the OC's repeat window, and for the rest of the flight once a
real `INFLIGHT` stopped the poll (#1112). Each served command also gets a retry budget of
three; after that the key keeps the command until the OC reports 0, so a frame the OC
dropped, or an OC that stopped answering, cannot be re-read forever.

**A handler that reads a config frame must retry a miss.** The retry is not automatic:
each handler's `else` has to call `cfgRetryOnNextPoll()`. Leave it out and the key keeps
the command after the first delivery, the OC's two remaining repeats are skipped as
duplicates, and the setting is lost for good. Where the app reads the value back from the
OC's cache (IMU rate, roll control), nothing even shows the loss. #1117 added the call to
the pyro handler and described pyro as the last one missing it. It was not: orientation,
IMU rate and camera type had no `else` at all, and both calibration applies, roll control,
flight stabilization config, flight stabilization point and fin layout had an `else` that only logged.
`tinkerrocket-idf/tools/check_config_retry.py` now fails the Docs workflow on the shape.
It lists the few commands that deliberately do not retry (the OTA begin and the two pyro
ground tests, which are not settings and whose failure the operator sees) and any gap
still being fixed.

**A setting changed on the pad can stop both cores for an NVS erase (#1799).** Most of the
FC's config commands (servo, PID, pyro, flight stabilization, orientation, IMU rate and others), the
calibration applies and the pad calibration write NVS as they land, and they all run in
`PRELAUNCH`, the automatic outdoor ground state where settings get changed. NVS skips a
value that has not changed, so an app's resync of the same settings writes nothing. A
changed value that fills the current page makes NVS reclaim a page and erase a 4 KB
sector: the partition is five pages of 126 entries, and a used board keeps one free. No
flight image sets `CONFIG_SPI_FLASH_AUTO_SUSPEND`, so for the whole erase IDF turns the
flash cache off on both cores. The flight task, which issues the write, waits, and core 0
spins with its non-IRAM interrupts masked, so the IMU task cannot drain the ISM6HG256's
FIFO. That FIFO holds 511 words: about 44 ms at 3,840 Hz and 22 ms at 7,680 Hz. An erase
longer than that loses the oldest samples, counted as `ovr` on the `[IMU FIFO]` console
line. A sector erase takes about 45 ms, and up to 400 ms, by the W25Q128JV's datasheet;
a V5 OC's flash measured 59-65 ms (#1659). On the pad that is a short gap in still data.
If ignition fell inside the erase, launch would be detected late by up to the erase time,
and the start of the boost would be missing from the IMU log and the filters (#1730 is the
flight task's own share of a config pass). That takes a changed setting landing on an
erase at ignition, and an erase follows a few percent of changed settings, so the writes
stay as they are. Deferring them to `READY` or `LANDED` would lose every change made on
the pad to a reboot before then, a power cycle or an in-flight restore among them: nothing
re-sends the FC's settings after it reboots. Change settings before the countdown, not
during it. Each board's erase time, and so how much IMU data it costs, is not measured;
the bench check is the `ovr` counter across a forced NVS page reclaim.

**Attitude drifts on the pad and that is not a bug.** Sitting vertical puts the vehicle
at an Euler-angle singularity, so roll and yaw trade off against each other freely while
the quaternion stays perfectly steady. Read the quaternion, not the Euler triple, when
judging pad attitude.

**A test mode active at launch is force-cleared.** Ground test, servo test, and servo
replay all live in an `else` chain ahead of the state machine, so a test left running
would suppress `PRELAUNCH → INFLIGHT` and pyro servicing for an entire flight — no
drogue, no main, ballistic return. Launch detection now clears any active test as a
failsafe (#363). A bench false positive merely drops you back into `READY`, which is safe.

**A restored flight can come back with burnout unset, and the apogee vote waits for
burnout.** When the Out Computer boots from a power loss with no RAM copy of the
snapshot and no NAND frame (#1717), it serves the flight token's frame. That frame is
copied once, on the `PRELAUNCH → INFLIGHT` edge, so it says launch, no burnout, no apogee.
The live burnout detector (`BurnoutDetector.h`) needs 50 ms of negative axial specific
force. Drag in the coast gives it, and so does a section hanging nose-down under the
drogue. A section hanging from its forward end reads about +1 g on that axis for the whole
descent. Then neither the apogee vote nor, with a healthy IMU, the barometer backstop
(#1706) ever ran, and the main never fired. Since #1776, `RestoredBurnout.h` latches
burnout on such a restore once both of these hold:
- the recovery arm gate is Open;
- this boot's own sensors show the vehicle past thrust, with the specific force at or
  under 2 g for 250 ms and either a barometric descent of 5 m/s held 3 s or free fall
  held 2 s.

2 g alone does not rule out thrust: a long-burn or low-thrust motor can read 1-2 g late in
its burn. The 3 s descent hold, three times the gate's own 1 s arm, is what keeps a
static-port step near Mach 1 from reading as a descent under a burning motor (#1706).
Under the drogue it costs about 2 s. The vote and the backstop then run as they do after
a live burnout, with the backstop's 1 s settle. An altitude-on-descent main fires at its
altitude, or at once if the call comes below it. A time-after-apogee channel counts from
this boot's apogee call, so it fires that much late.

The latch's own evidence is also what closes the ground case. A stale restore on a bench
can open the gate: its boost arm is marginal against a swing, and its spin arm against an
airframe turned by hand. But no handling gives 15 m of continuous drop or 20 m of free
fall. A restore that also lost the IMU never latches, because the backstop then calls
apogee without burnout (#556). This restore lists every pyro channel as unfired, so a
drogue that fired before the reset fires again once apogee is called. A section hanging
nose-down already did so before #1776. The fix for that is a restore that carries the
real channel state (#1717).

**A restored flight's clock counts this boot from its start.** The snapshot keeps the
flight's times as elapsed from launch, and the restore puts them back on `time_ms()`, which
reads 0 at this boot's start whatever the reset was. Until #1777 the restore rebased them
on its own moment instead, so this boot's setup before the restore dropped out of the
flight's clock. That setup is the receiver's bring-up and the asks to the OC: by the
issue's estimate a second or two on the V10 board with a raw receiver's hint, and up to
tens of seconds where the receiver comes up first. A time-after-apogee channel still owed
at the reset then fired that much late. `restore_clock_policy.h` now counts from the
boot's start. The clock misses only the snapshot's age at the reset, the reset, and the
start before the timer runs, so it runs late by those and is never early. The age is under
the 100 ms snapshot period while the flight loop runs, but seconds when the task watchdog
resets a hung loop. The restore logs the setup it counted. The launch time lands below 0
and wraps as an unsigned, so read it, and the apogee and burnout times, only as a
difference from now. `tests/unit/test_restore_clock_wiring.py` checks every reader in
`main.cpp`. On a restored flight the LANDED power-hold release counts an OC answer only
from the restore (`pwr_hold::answerFromMs`), since every answer of this boot's setup would
otherwise read as from after launch.

**The EKF is handed the last accepted GNSS fix, unchanged, on every tick.** The filter
fuses each fix's timestamp once and skips a repeat, so which fixes have been consumed is
tracked in one place: the filter. The loop used to keep its own consumed markers and,
once they said seen, pass an all-zero position and velocity under the marker's
timestamp. Whenever the two disagreed the filter fused a lat=0/lon=0/vel=0 fix: first on
decimation-off ticks (#367), then on ticks where a frozen IMU timestamp skips the whole
EKF update before its GNSS block (#1107). The feed lives in `EkfGnssFeed.h` in the EKF
component. Never hand the filter a placeholder: a real fix, or
the previous one again.

**`sdkconfig` is generated and untracked, and it overrides `sdkconfig.defaults`.** Same
trap as the other firmwares: editing the defaults file does nothing while a stale
`sdkconfig` sits beside it, and a symbol that no longer exists fails silently. Delete
`sdkconfig` and rebuild when a config change appears to have no effect.

---

## Where to look next

- [Section map](generated/flight-computer-map.md) — every region of `main.cpp` with line
  ranges and links, regenerated from the source banners
- [Out Computer](out-computer.md) — where this board's telemetry goes
- [Base Station](base-station.md) — where it goes after that
- [iOS App](ios-app.md) — where the settings this board flies come from
- Components: `TR_Sensor_Collector`, `TR_GpsInsEKF`, `TR_KinematicChecks`, `TR_PID`,
  `TR_ControlMixer`, `TR_FlightStabilization`, `TR_ServoControl_ledc_mult`, `TR_Orientation`
- [Protocols](protocols.md) — the I2S and I2C links this board drives
- Shared wire contract: [`RocketComputerTypes.h`](../../tinkerrocket-idf/components/TR_RocketComputerTypes/RocketComputerTypes.h)
- Host tests for the flight-critical math live in [`tests_cpp/`](../../tests_cpp/)
