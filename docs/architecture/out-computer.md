# Out Computer

The Out Computer (OC) is the rocket's radio, recorder, and power switch. It is the
board that is always awake — it holds the battery rail closed, talks to your phone
over Bluetooth, streams telemetry to the ground over LoRa, and writes the flight log
to NAND flash. It does no flight math of its own.

> **New here?** Read [Overview](README.md) first for how the three boards fit
> together. This page assumes you know the OC exists and want to know how it works.

---

## Why the split

The rocket carries two processors. The [Flight Computer](flight-computer.md) (FC) is an
ESP32-P4 running the sensor loop, the EKF, and the control laws; the Out Computer is an
ESP32-S3 running everything that touches the outside world.

The division exists because those two jobs have incompatible timing. Flight math wants
a loop that never blocks — a 200 ms stall in the EKF is a lost flight. Storage and
radio work is *made* of blocking: a NAND page erase, a LoRa transmit, a BLE file
transfer. Putting them on one core means the slow work stalls the fast work. So the FC
gets a processor where nothing blocks, and the OC absorbs everything that does.

That is also why the OC owns the power rail. The FC and all the sensors sit behind a
switch the OC controls, which means the pack can be plugged in hours before launch
while drawing only the OC's idle current, and the flight stack is powered up from your
phone at the pad.

## At a glance

| | |
|---|---|
| **Chip** | ESP32-S3, dual core |
| **Entry point** | [`app_main`](../../tinkerrocket-idf/projects/out_computer/main/main.cpp) → `setup_oc()`, then an `oc_loop` task spinning `loop_oc()` |
| **Source** | one file, [`projects/out_computer/main/main.cpp`](../../tinkerrocket-idf/projects/out_computer/main/main.cpp) (~7,500 lines) |
| **Navigation** | [section map](generated/out-computer-map.md) — line ranges for all 29 regions |
| **Talks to the FC** | I2S (telemetry in, 88.2 kHz DMA) + I2C (commands out, 1.2 MHz) |
| **Talks to the ground** | LoRa 915 MHz at 2 Hz |
| **Talks to your phone** | BLE GATT, 52 commands |
| **Stores** | staging ring → NAND flash, via `TR_LogToFlash` and `TR_FlightLog`. The ring is **MRAM on V8**, **512 KB of in-package PSRAM on V9/V10 and the mini** (#822/#842), 64 KB of internal RAM if neither answers |

## Two power states

The OC has one branch at the top of its main loop, and it is the most important
structure on the board: **is the FC rail on or off?**

```mermaid
stateDiagram-v2
    [*] --> Idle: cold boot (setup_oc)
    Idle: <b>Rail OFF</b><br/>BLE only, 80 MHz + DFS<br/>INA230 averaging, 1 Hz<br/>~1 mA on the idle link
    Active: <b>Rail ON</b><br/>full clock, no light sleep<br/>ingest + log + LoRa + BLE
    Idle --> Active: BLE cmd 8 (toggle)
    Active --> Idle: BLE cmd 8 → esp_restart()
    note right of Active
        initPeripherals() runs here:
        NAND, log ring, LoRa, I2C, I2S.
        Blocks the loop for seconds.
    end note
```

In the **idle** state only BLE is running. Peripheral init is deferred entirely —
NAND, the log ring, LoRa and I2S are not even initialized — so the board sits at roughly a
milliamp and a pack lasts weeks on the pad. The app can still connect and read
config in this state — but not list, download or delete flights: the flight-log
surface is brought up by `initPeripherals()`, which runs only when the rail comes
on, so a rail-off file list answers `[]` and a download is refused with `EOF|ABORT`
(both logged since #1145). Power the rail on first.

In the **active** state the rail is closed, the FC boots, and the OC starts doing all
four of its jobs at once.

In both states the OC logs one `BLE: [STATUS]` line a minute. It says whether a central is
connected, or which advertising phase is running: fast (152.5 ms) for 30 s after boot or a
disconnect, then slow (1000 ms). It also carries the connect, disconnect and advertising-start
counts. When nobody is connected and nothing is advertising, it warns `NOT ADVERTISING` and
says why: the last start failed, a host reset stopped it, or the fast phase ended and the slow
phase never started. A board that can't be found over BLE can then be diagnosed from the
console as it stands, without the reset that would clear the cause (`BleAdvStatus.h`).

The transition off is worth noting: **powering down is a reboot, not a teardown.**
`esp_restart()` is called deliberately rather than unwinding each peripheral, because
surgical teardown left residual state that broke the next power-on (a held I2S APB
lock, an I2C bus that could not be re-acquired, a dedup filter that then rejected every
frame). A restart reaches the same idle state as a cold boot, with every driver freshly
initialized. See the *BLE command dispatch* section of the [map](generated/out-computer-map.md).

**A power-off closes the flight log, and the board decides when.** On the Mantis the NAND
is on the always-on 3.3 V, so the rail drops first: the FC stops sending, and the time the
log takes to close is discharge time for its rail. On the Beetle the NAND and the radio are
on the rail the power-off drops, so the log closes first, for up to 10 s with the FC still
running and arm consent already taken back. The board header says which
(`NAND_ON_SWITCHED_RAIL`), and `power_off_policy.h` turns that into the order and the pads
driven low once the rail is down.

## Execution model

Three FreeRTOS tasks, **all pinned to core 1**. Core 0 is left to the Bluetooth
controller.

| Task | Priority | Stack | When it runs |
|---|---|---|---|
| `oc_loop` | 5 | 12 KB | always — the `loop_oc()` body |
| `I2S Parse` | 6 | 6 KB | woken by the I2S DMA callback |
| `OTA Feed` | 6 | 4 KB | only while relaying a firmware image to the FC |

The parser outranks the main loop, so incoming telemetry preempts everything else on
core 1. That is the right priority order, and it is also why anything slow inside
`loop_oc()` is a problem: it cannot starve the parser, but it *can* starve LoRa
transmits, BLE service, and the FC's I2C polls. The loop is wrapped in
`LOOP_STALL_INSTR` macros that log any call exceeding 100 ms, which is how the
periodic-stall bug in #90 was tracked down.

## How data moves

```mermaid
flowchart TB
    FC["<b>Flight Computer</b><br/>sensors, EKF, control"]

    subgraph OC["Out Computer"]
        direction TB
        CB["i2sRecvCallback (ISR)<br/>pushes bytes, notifies"]
        RING["rx_ring — 64 KB"]
        PARSE["I2S Parse task<br/>parseRxStream → processFrame"]
        CACHE["latest_* sample cache"]
        LOG["TR_LogToFlash<br/>staging ring → NAND<br/>PSRAM on V9/V10, MRAM on V8"]
        CMDQ["FC command queue<br/>FIFO, served one per poll"]
    end

    PHONE["<b>iOS app</b>"]
    GROUND["<b>Base Station</b>"]

    FC -->|"I2S DMA, 88.2 kHz"| CB --> RING --> PARSE
    PARSE --> CACHE
    PARSE --> LOG
    CACHE -->|"LoRa 915 MHz, 2 Hz"| GROUND
    CACHE -->|"BLE notify"| PHONE
    PHONE -->|"BLE cmd"| CMDQ
    GROUND -->|"LoRa uplink"| CMDQ
    CMDQ -->|"I2C, FC polls"| FC
    LOG -->|"BLE file download"| PHONE
```

### Telemetry in

The FC streams packed sensor frames over I2S as a continuous byte stream. On the OC
side an ISR-context DMA callback pushes those bytes into a 64 KB ring and notifies the
parser task; the parser pulls complete frames out, CRC-checks them, and dispatches on
message type. An IMU batch (`ISM6_BATCH_MSG`, up to ten samples) is unpacked here into
ordinary one-sample frames, so everything downstream — and the log — sees one record
per sample. Frames that survive land in two places — a cache of the latest sample per
type (which feeds LoRa and BLE) and, when logging is active, the flash logger.

Two behaviors in this path are easy to misread as bugs:

- **The DMA callback drops data on purpose.** While the phone is being served — a file
  download, a listing, a delete — `i2s_ingest_paused` keeps the callback from touching
  the ring. FC sensor data during a phone transfer is uninteresting while the rocket is
  on the ground, and parsing it would compete with BLE and flash for core 1. The one
  thing still read is the FC's state (#2157 E5, `phone_io_launch_watch.h`): the callback
  copies the `NonSensorData` frames out of the buffers it drops, and three `INFLIGHT`
  frames in a row end the transfer. `finishPhoneIO()` then resumes ingest and gives arm
  consent. Without that, a launch during a download would get no `OC_ARM_EN` until the
  file was sent, and no charge would fire on a Beetle or a V10. See `i2sRecvCallback`.
- **The ring drops NEWEST, not oldest (#383).** `rxPush` refuses the incoming byte when
  the ring is full and never touches `rx_tail`: the parser advances `rx_tail` with a
  non-atomic read-modify-write, and the bulk-resync in `parseRxStream` reads the ring
  span directly on the strength of "only the parser moves the tail". An ISR that
  overwrote the tail would race both. So a burst costs the newest bytes, not the oldest;
  the DMA buffer is still consumed rather than discarded whole. Overflow is counted
  (`rx_ring_overflow_drops`, surfaced as `ring_drops`) and means NEWEST bytes lost.
  This paragraph and the comment at the DMA-callback site said the opposite until
  #1156 item 4.
- **The pressure altitude has a reference the OC must be told about (#1150).** The OC
  derives `pressure_alt` from its own copy of the BMP stream against a ground reference
  it tracks itself, from every baro frame that arrives while the FC is not INFLIGHT. That
  state is a cache which reads INITIALIZATION until the first NonSensor frame lands, so
  an OC that reset in flight (#825/#1176) and re-joined the stream used to take its "pad"
  reference from whichever baro frame beat the first NonSensor frame — at altitude — and
  reported ~0 m, then negative, for the rest of the flight. The reference is now tracked
  only while the FC's state is known and not INFLIGHT, and an OC that finds itself
  INFLIGHT with no reference adopts the FC's own from the `SNAPSHOT_MSG` frame it already
  caches for reboot recovery, together with the FC's running maxima, once; a nominal
  flight keeps the reference it tracked itself. Both rules live in
  `ground_baseline_policy.h` (host-tested).
- **The field's maxima leave out the motor and the charges (Monarch 2026-12-13).** The
  LoRa and BLE `max_alt` and `max_speed`, and the reference under `pressure_alt`, are what
  the dashboard shows and the app speaks at apogee, so they have to be right before any
  log is downloaded. On Monarch they read 1,059 m and 1,288 m/s for a 1,126 m, 215 m/s
  flight. The tracked reference was the newest pad sample, and that was the motor
  lighting: the bay's pressure started falling 90 ms before launch detection, so the
  reference sat 287 m above the pad. The maximum was the plain maximum of every sample,
  ejection pulse included. The speed maximum paused only while a per-detector apogee flag
  was up, and those let go on the descent. `live_maxima_policy.h` (host-tested) applies
  the flight report's rules as the frames arrive:
  - the reference is the median of 0.25 s block means that ended 0.5-2.5 s ago;
  - each 50 ms bin of altitude counts as its median, once it is 0.6 s old and outside
    -0.3 s..+1.25 s of every charge (the FC's deployment edge, or a pyro fired edge less
    its 200 ms pulse);
  - the speed maximum stops at the FC's master apogee flag.

  Everything runs on the FC's `time_us`, so a link backlog cannot move a window.

### Commands out

The OC never pushes to the FC — the FC polls it over I2C, and the OC answers with a
combined `[status frame][optional config frame]` response of exactly
`FC_COMBINED_READ_SIZE` (96) bytes. Commands therefore queue rather than send.

The queue is FIFO with three deliberate quirks, all of them scar tissue from #366:
commands snapshot their config payload at enqueue time (so a later push cannot clobber
an in-flight one), a repeated command id replaces the queued payload in place rather
than flooding the queue (self-applying settings sliders stay bounded), and pyro test
commands jump to the front so a manual test keeps its immediacy instead of waiting
behind a settings sync. The two halves of an on/off setting (roll control, the gain
schedule, flight stabilization and the camera) count as one command there (#1708): a tap takes the
queued tap of that setting out, whichever half it was, and goes to the tail, so the FC
gets the last choice after everything queued before it (a flight stabilization config carries an
enable byte too). Keyed on the id alone, the 11-18 review's host model of this queue
showed taps off, on, off with the rail off leaving the FC on, saved to its NVS, while
the readback said off (not run on a board). The start and stop of a sequence (the sim,
the ground test, a servo test) stay apart, and a camera start is refused while a
power-off or OTA reboot waits for the camera to close its file, or it would replace
their stop. One idle poll is served between commands so the FC's dedup
filter sees a reset edge between back-to-back identical ids. A fourth quirk is from
#1116: the two commands that end an FC OTA image session (finish, abort) have two slots
held in reserve, because they are the FC's only way out of its flipped, slave-RX image
mode and a queue full of a settings sync used to drop them. (The FC also times such a
session out on its own now, so a drop is no longer permanent — but still a failed update.)

With the rail off the queue simply holds, and drains in order once the FC boots. The
apps do not count on that for a setting: a pulled battery empties the queue. They send
one only while the FC runs, and go on owing it to the board until the FC has had the time
to take it ([Rockets and devices](../plans/rockets-and-devices.md#when-a-board-connects-activerocketsyncer)).

Two configs are checked here before they are queued, so a bad one never reaches the
FC's NVS: the roll profile (#1115, `RollProfileGate.h`) and the pyro channel config
(#1775, `PyroConfigGate.h`, command 34). So is the roll PID config (#1727,
`PidConfigGate.h`, command 13): one the FC would refuse is neither relayed nor cached,
the app is sent the readback again, and a stored cache the FC would refuse is not
loaded at boot. The cache starts from the FC's compiled gains, which the FC flies with
none stored. A pyro config with an enabled channel that
cannot fire when needed is refused whole. Neither the OC's cache nor its NVS takes it,
and the pyro readback is re-sent, so the app's tiles show what the rocket holds. The FC
checks it again on its own apply path (see the flight computer doc's Pyro section).

The queue also outlives the FC itself, which is right for a sync and wrong for a
one-shot. The serving slot advances only on polls the OC receives, so an FC reset inside
a command's three-poll repeat window freezes the slot on that command, and the rebooted
FC would read it back as new — for a test fire, a second pulse with no operator action
(#1105). Commands that fire, arm or move something (`cmdIsOneShotActuating`) are
therefore retired from the slot and the queue as soon as the FC's boot-progress frames
report a new session; a config keeps its place. The FC refuses such a command
independently: a one-shot is executed only on a 0 → cmd edge observed since its own
boot, and the idle poll between commands guarantees every command issued to a live
session has one.

A pyro test also goes without a boot, once it is old (`retireLateCommands`, on every loop
pass and before every serve). The queue moves only on FC polls, so a test fire used to wait
there while the FC hung and go out at the first poll afterwards. Past 2 s, or 5 s for a
continuity test, it is dropped and the app is told. One that is already staged for the next
poll is taken back at the same age (`takeBackLateCommand`): the answer sits in this board's
memory until a read starts, so another without a command takes its place. The app is not told
then, because the FC may have read it. The limits at every stop on the way are in
[Protocols](protocols.md#device--app--ble-gatt).

The other one-shots, a servo test or replay, a ground test and a simulation start, go once
they have stood still here for 2 s: no answer was staged for a poll in that time, because the
FC is off or hung, or because this board's loop went off to stream a file
(`start_command_age_policy.h`). Their age alone does not count. Every command takes a second
to serve, so a servo test opened right after connecting waits up to 15 s behind the app's
settings with nothing wrong, and 20 s behind a full queue. An age limit would have to let that
pass, and a start could then still run 25 s late after a short download. Settings, stops and
the simulation's config stay in the queue. The app is told of a dropped start as of a late one
from the Bluetooth ring ([BLE](#ble)), but not once it was staged: the FC may have run it.

The config readback's roll control and gain schedule ("sen", "gs") are the FC's own once
nothing the OC sent for them is still on its way (#1708), and "sensrc" / "gssrc" say
which copy it is ("fc" or "oc"). They used to be the OC's copy of the last command 14 /
22 it relayed, so an FC that never got one, or applied a different one, read as the
operator's choice, and both apps took it into the rocket's settings on connect. The FC's
config report now ends with a byte carrying both as it flies them; it is still version
6, told apart by its length (214 bytes), so an OC from before it, which reads the first
213, still takes the rest of the report from an FC flashed on its own. (Behind that byte
the report now carries the rate and tilt terms, 222 bytes in all, by the same rule; they
go to the app in `config_tilt`.) A command the OC
sends for either is settled once none for that setting is queued, being served, or
still on its way to the FC (it reads each response one poll late), and a report
arrives: confirmed if the report holds its value, given up if not (the FC refused it,
as a board with no servo pins does, never got it, or a later command undid it). Until
then, and with the rail off or no report carrying the byte, the OC's copy answers
(`roll_readback_policy.h`, after the antenna offset's rule). The apps take only "fc" into
the rocket's settings. Nothing is sent back to an FC that has lost its setting: its default is
what it will fly, and the readback shows it, with a log line naming the difference.

## The flight log

Logging is a session with an explicit lifecycle: `prepareLogFile()` →
`flightlogBeginFlight()` → `startLogging()`, and the mirror on the way out. It starts
either manually (BLE cmd 23) or automatically when the `NSF_LAUNCH` flag appears in the
FC's NonSensor frames.

Frames go through a RAM staging buffer into a ring, and a flush task drains the ring
into NAND in 4080-byte pages. The ring is the shock absorber between a 22 kHz ingest
stream and a storage medium that occasionally stops to erase a block — it absorbs the
write burst without the erase latency of flash.

**Where that ring lives is per board, and the fallbacks are not equivalent.** V8 uses
the MRAM part. **V9/V10 and the Tinker-Beetle have no MRAM at all** — the S3's in-package
PSRAM is its designated replacement, so `TR_LogToFlash` allocates a **512 KB** ring
there (`config::PSRAM_RING_SIZE`, gated on the board header's `RING_IN_PSRAM` with
`MRAM_CS = -1`). If neither answers, it falls back to **64 KB of internal RAM**
(`config::RAM_RING_SIZE`) and says so loudly on the boot log rather than degrading
silently — that fallback costs NAND-stall headroom, and on V8 it also means in-flight
reboot recovery is unavailable for the session, since that path reads the MRAM. The
line to read at boot is `Allocated <N> byte PSRAM ring` / `... RAM ring`. Measured on
the V9 first article: `ring_peak=0` across 140 samples with the FC streaming at
3840 Hz, so 512 KB is nowhere near a constraint.

**Once the vehicle reports `LANDED`, no new flight log can be opened until the OC
reboots.** Post-flight ground handling can re-trip the FC's launch detect, and without
the lockout that opens a junk session full of ground data that only closes at power-off
(#317). The gate covers both automatic session opens: the `PRELAUNCH` pre-create and
the `NSF_LAUNCH` auto-start. Only a demonstrable simulator re-arm clears it — a frame
that is not `LANDED` and carries `NSF_SIM_ACTIVE` (a sim started), or the end of a `LANDED`
that was itself a sim flight (since #1766 a flown-out sim's held `LANDED` carries the flag
until its Stop). The
FC leaving `LANDED` on its own is not enough: its `post_flight_lockout` is plain RAM, so
an FC-only reset walks it back to `PRELAUNCH` with the OC still up, and the OC holds the
lockout through that (#1235). `LANDED` itself counts only once ten frames in a row say it
(#1729): one pad frame that a link error the CRC missed turned into `LANDED` would otherwise
latch the lockout, and the launch that followed would go unlogged.

**A request to end the log ends only a flight that logged (#1782).** The `PRELAUNCH`
pre-create opens the next flight's session and erases its pre-allocation, but nothing is
logged until launch. A sim Stop on the pad (BLE or LoRa cmd 7), or an END_FLIGHT that
reached the prepared flight, used to finalize it anyway. The entry took the byte count of
the last session closed since boot, an earlier sim's for one, over erased blocks: a phantom
flight that downloads as `0xFF`, that boot recovery never frees, and that auto-evict keeps
while it takes real flights. On a real pad the launch then prepared its flight at liftoff.
Now both sim Stops, END_FLIGHT and the storage quiesce of a power-off or an OTA reboot go
through `flightlogEndIfLogged()`, which ends the log only if the flight logged: the logger is
logging, or the flight has pages written (`flight_log_end_policy.h`). A prepared flight with
neither stays open, and the next launch logs into it.

**The landed lockout and arm consent believe `NSF_SIM_ACTIVE` only once ten frames in a
row carry it (#1774, `sim_flag_run.h`).** Arm consent, on the Beetle and the V10 board
(`arm_consent_policy.h`), holds `OC_ARM_EN` low through a sim's flight. The link's CRC-16
misses some 2-bit errors on a NonSensorData frame (#1729), one of which sets the flag.
Latched on one frame in a real flight, it would hold consent low until `LANDED` and lose
every later deployment. A sim carries the flag from its Start on the pad, at least 5 s
before its launch, so ten frames (20 ms) cost a sim almost nothing. In two cases consent
is up for nine frames while the FC dry-fires: an OC that joins a sim's flight in progress,
and a sim whose flag a missed link error cleared in the last nine frames before launch.
Each frame counts once: `processFrame`'s time filter drops the old frames the link sends
again (#69, #468), and `Watch::fresh` does the same for the frames read during a phone
transfer, which reach arm consent's latch by `servicePhoneIoTap` instead (#2157 E5).
The OC's other readers of the flag (the stray-Stop gate, the blind-window check,
telemetry) still act on one frame, and none of them changes consent or a deployment.

**A pack over 9 V blocks the Beetle's fire tests (`pack_overvoltage_policy.h`).** The board takes a
2S pack only, and a 3S fits the same connector. Three readings in a row over 9.0 V mark the
battery bad, so the apps say "Do not fly" and a direct link shows the measured voltage. Both
fire-test commands are then refused, and a fire test already staged loses `OC_ARM_EN`, until
three in a row under 8.8 V. A flight is never refused (owner, 2026-12-22): a launched rocket
fires its channels whatever the pack reads, so a current monitor that goes wrong in the boost
costs nothing. Above about 12 V that puts pyro parts past their ratings. Other boards still
treat a reading over 9 V as a failed one.

**The pack is judged by its type (`BatteryType.h`, BLE command 88, #2157).** The OC measures the
pack, so it keeps the setting in its own NVS and the FC is not told. 0 is a LiPo or Li-ion pack,
the default: green from 7.2 V, red under 7.0 V. 1 is LiFePO4: green from 6.5 V, red under 6.4 V,
and amber over 7.4 V, which no such pack reaches at rest. A LiFePO4 pack rests at about 6.6 V for
most of its charge, so it has no percentage: `"btp"` goes out in place of `"soc"`, and the charge
field on the radio and in the log takes a value no percentage uses (-100). A board whose pack
switch needs more than 6.5 V to turn on (`PACK_ON_V` in the board header: the Beetle V3, every
Mantis) calls a LiFePO4 pack bad at any voltage, `"btp":2` and -101. The limits and the apps'
texts are in `tests_cpp/fixtures/app_behavior/battery_types.json`, which the firmware and both
apps are tested against. The setting comes back as `"bty"` in the `config_region` frame, -1 on a
board nobody has set.

**A forgotten LiPo is saved by switching the board off (`pack_sleep_policy.h`, #2157).** Only on a
board whose own pack switch opens under 6.3 V (`PACK_OFF_V`), too low for a LiPo: the Beetle V4,
which has no board header here yet. On every board that has one the code compiles to nothing. With
the rail off, no phone, no USB host, no update and no flight left open, a LiPo that reads under
6.4 V for a minute puts the OC into deep sleep with nothing set to wake it. The battery (and USB)
has to come off and back on. It then stays awake for ten minutes at least and sends `"slp":1` in
that time, so the app can say why the board was gone. An FC left on is not covered: it takes the
pack down to the switch.

**After a reset of the OC in flight, the FC's snapshot comes back from RTC memory or the
cut-off flight's NAND tail (#1717).** A booting FC asks the OC for its flight snapshot
(`GET_FLIGHT_SNAPSHOT`), and the OC serves its RAM cache: the FC's newest frame, which
survives an FC-only reset. When the OC resets too, the cache is gone. A boot resuming a
flight (the #825 rail restore or the #1176 token) seeds it again, before the I2C slave
answers, from the first of these stores that has a frame:
- **The RTC copy** (`snapshot_rtc_copy.h`). The parser task copies every cache write
  into RTC memory, with a CRC and the RTC counter as its stamp. It survives a panic, a
  watchdog, a restart and the OC's brownout-detector reset, but not a power-on, and a
  sag deep enough to reset the chip counts as one. It is the newest frame the OC held,
  normally including the one the FC sends as a pyro channel starts (#1760; the FC holds
  the pulse until that frame has left its I2S ring). The FC then treats that channel as
  spent instead of firing it again. Setup seeds from it, under the cache's serve TTL
  measured by the RTC counter, and retires it on every other boot. Being the newest, it
  has the last word: an intact copy that is not servable (the FC's `LANDED` clear, or
  past the TTL) declines the NAND stores below too.
- **The cut-off flight's tail on NAND** (`TR_FlightLog::newestOrphanTail`,
  `snapshot_reseed_policy.h`). The deferred scan indexes that flight, but only after
  reading every page of it, minutes for a long flight. So #846's re-seed never found it,
  and the FC got the token's launch-edge frame or nothing. The quick path uses the
  page-0 reads `begin()` has just made, reads the last block from the top and the last
  64 KB, and seeds from the highest-elapsed snapshot there. It declines when the
  stream's final word is the FC's `LANDED` clear, or when any page of the window could
  not be read. A seed also goes into the RTC copy. The scan's task starts after it, and
  the boot log times the search.
- **A flight an earlier boot's scan indexed** (#846, unchanged), only when no cut-off
  flight is newer.
- **The flight token's launch-edge frame** (#1176), the last resort.

An NVS once-marker records the last cut-off flight the OC served, declined or retired,
by its id, first block and last page, so it can never answer a fault reset weeks later.
One slot is enough: only the newest cut-off flight is ever served. The marker is written
once the FC has been served, on a decline, and without seeding on a cold boot. The #846
indexed path honors it too, by the id and the entry's block range.

**After landing, the FC's `LANDED` clear retires the cache, and END_FLIGHT backs it up
(#1779).** Left alone, the cache would keep the flight's last in-flight frame and serve it
to an FC that resets in the next 30 min, which would then restore `INFLIGHT` on the
ground. So the FC's LANDED case sends a snapshot marked `LANDED` in its place. It goes
into the I2S queue with no wait, and the queue can be full at LANDED entry (#141); before
#1779 it was sent once. Now the FC tries it every 20 ms until it is queued, queues
END_FLIGHT only behind it, and then sends it again every second for as long as it stays
in LANDED (`landed_sends_policy.h`). Neither frame is acknowledged, so the repeat is what
reaches an OC that missed both, from a receive overrun or a reset of its own across the
landing. Until the next repeat, END_FLIGHT covers a clear lost on the link. The FC sends
END_FLIGHT only at a flight's end, behind a clear: from LANDED, and when a sim it launched
gives up, behind the clear its reset sends once (#1780). So END_FLIGHT arriving while the cache still reads `INFLIGHT` marks that
frame `LANDED` in place, in the cache and in the RTC copy
(`snapshot_end_flight_policy.h`). The cache is then not servable, and the RTC copy keeps
its last word. Only the state byte changes, so the marked frame no longer passes its
CRCs; it is never sent, since every serve path needs an `INFLIGHT` frame. A clear that
did arrive is left as it is. The V7/V8 MRAM slot is not marked; the next repeated clear
writes it.

**A sim that ends without `LANDED` retires the flight token (#1781).** A sim's launch
writes the #1176 token `INFLIGHT`, as a real launch does, and that write is kept for the
#1215 bench check, which cuts the pack during a sim. A sim stopped from the app, or given
up by the 90 s landing hold, drops the FC straight to `READY`, so the `LANDED` clear never
ran. On a bench with no fix the FC did not get back to `PRELAUNCH` either, whose `ARMED`
write replaces the token, so a pack pulled then made the next connect power the FC on by
itself. Now the OC remembers a sim's `INFLIGHT` phase by the arm-consent latch and clears
the token at the FC's next `READY`, once the launch-edge write on the flush task is
neither staged nor running (`sim_token_retire_policy.h`). An FC reset during a sim waits
for that `READY`; a bench build that restores the sim flies on with its token. A real
flight's token is left as it was.

**Every launch writes the flight token, not only one from `PRELAUNCH` (#1714).** W2, the
write that sets the #1176 token `INFLIGHT`, used to run on the FC's `PRELAUNCH` ->
`INFLIGHT` edge alone. The FC also launches from `READY` (#382: fewer than 4 satellites, or
the OC not ready), from `INITIALIZATION` (a barometer dead at power-up) and from
`MAG_CALIBRATION`. After those the token still read `ARMED` or none, so an OC reset that
read as a power-on (the S3 reports a chip brownout as one) found nothing to restore, and
the OC booted idle for the rest of the flight: no log, no telemetry, and on a board with an
arm-consent pin no consent for an FC flying on under its own hold. The write sets the
restore count to zero, so a restored flight, which also reaches `INFLIGHT` without
`PRELAUNCH`, must not get it. Now `PRELAUNCH`, `READY` and `MAG_CALIBRATION` -> `INFLIGHT`
always write, since a restored FC never reports those first. `INITIALIZATION` ->
`INFLIGHT`, which is also how a restore looks (and the first `INFLIGHT` frame after the
OC's own reset), writes only over a token that is not `INFLIGHT` already: the flush task
reads it first (`token_launch_edge_policy.h`). On a boot the token itself powered it writes
nothing, because the split-brain guard may have retired that token before a slow FC came
back `INFLIGHT`, and a fresh one would refill the budget. A launch that skipped `PRELAUNCH` had no
#1659 page turn, so its write can still pay a sector erase. An OC reset between the launch
and the write, tens of milliseconds, still finds no `INFLIGHT` token.

**Every log the rocket prepares has a flight ID, and it is the one the radio sends (#2210).**
`TR_FlightLog` takes it in `prepareFlightLocked`, after any old flights were removed for room, from
the index's save count (`radioFlightIdFor(index_.sequence() + 1)`), and stores it in the flight's
index entry when the flight is finalized (`FlightIndexEntry.radio_flight_id`, two bytes that were
spare). Until then it is in RAM only. So nothing is written to the chip for it, and the #1176 flight
token is not involved. `buildLoRaPayload` puts `radioFlightId()` into every SLOW frame, and
`flightlogBuildFileListJson` lists it. A flight the recovery scan puts back is listed with none, and
so is one written from the MRAM ring after a dirty start (`clearRadioFlightId`): none of those bytes
went out under the number their prepare took. What the number is for, and what a reader may and may
not conclude from it, is in [Protocols](protocols.md).

**A NAND that fails to mount at power-on is retried, on the ground only (#1228).**
`initPeripherals()` brings the radio and the FC link up around a dead logger (#1132),
so the storage row goes red instead of the whole downlink going dark — and the loop
then re-enters just the logging half, three times over the next ~100 s. The retry is
deferred, not spent, while the rocket is `INFLIGHT` (it re-enters NAND bring-up, which
stalls the loop for seconds), after `LANDED` (the lockout above would refuse the
recovered logger a session anyway) and during an FC OTA relay. A chip still dead after
three tries stays dead until the next power cycle, which retries from scratch. The
schedule is `logger_retry_policy.h`; the storage row goes green again the moment a
retry succeeds.

## Radios

### LoRa

Downlink runs at `LORA_TX_RATE_HZ` (2 Hz) — a packed telemetry payload with a
two-byte `[network_id][rocket_id]` routing header. Between transmits the radio sits in
receive mode for uplink commands from the base station, which are addressed and
filtered by network and rocket id. While in `READY` or `PRELAUNCH` the OC also emits a
name beacon so the base station can label it in the tracker. The beacon carries the
board's hardware ID behind the name, so the base station can tell the apps which board is
on a rocket id (see [Base Station](base-station.md), "Receiving").

Five of six frames are FAST ones, the sixth is SLOW and says, among other things, which charges
fired and which flight this is (the flight ID, `flightlog.radioFlightId()`, #2210). After a firing the next two frames are SLOW ones, whatever their turn
(`fired_first_policy.h`, #2157), and never more than two in a row, so that the position keeps every
third frame while several channels fire. What that byte means is in [Protocols](protocols.md).

Most of the LoRa code is not the happy path — it is recovery. Two mechanisms handle the
case where the two ends disagree about what channel they are on:

- **Rendezvous** (#71): after 15 s of silence the rocket starts hopping briefly to a
  factory rendezvous channel on a duty cycle (10 s on, 20 s back), giving the base
  station's scan a guaranteed meeting point even when the saved frequencies differ by
  more than the scan range. Suppressed in flight. An uplink heard during a visit, other
  than a cmd 10, means the base station itself is on rendezvous (it restarted, and every
  power-on starts there), so the rocket makes rendezvous its session channel instead of
  going back (`rocketAdoptRendezvousOnUplink`); a cmd 10 still names its own channel. On a
  saved IREC channel there are no visits (`rocketStaysOnKeptChannel`): see below.
- **Hop fallback** (#40/#41): the equivalent for the frequency-hopping mode.

While hopping on a base station's transmit grid, a transmit pass that comes more than
100 ms after its grid point (a loop stall) skips that point instead of sending
(`lora_slot_follow::lateSkip`). The base station listens on a hopping rocket's channel
only in a window around each grid point, so a frame that late is cut off anyway. On the
hop bench of 2026-12-11 the flight log's pre-create at `PRELAUNCH` held the LoRa service
405 ms, and the first start-of-hopping frame, sent that late, gave the base station a
phase off the rocket's grid. On one channel a late frame still goes out.

**Listening turns.** At the slowest hopping settings the rocket's frame uses up the airtime
its channel may carry, so the base station had no room for a command. Outside `INFLIGHT`
the rocket there sends two frames, then keeps silent for one turn and listens on that turn's
channel (`loraHopNeedsListenTurns`, `loraHopListenTurnAfter` in `LoraHopSchedule.h`;
`lora_slot_follow::skipTurn`). So the ground sees about 1.3 frames a second on the pad and
after landing, and 2 in flight as at every other setting. The frame that is left out keeps
its sequence number, and the hop position counts time, so nothing else moves. Once in 100
frames the turn is left out, which keeps every channel in equal use. A rocket that launches
sends in the listening turn it had announced. At SF10/BW250 the radios use LoRa's low
data rate mode, because they drift while they cool in the silent turn and warm up after it
(`LoraLowDataRate.h`).

The frame before a listening turn names the channel of the next frame, two turns on, so the
base station hears every frame even when its channel list differs from the rocket's. An
older base station would misread that. So the rocket takes listening turns only if the base
station that put it on its radio setting said that it knows them (`LORA_SESSION_BASE_LISTENS`,
a flags byte behind the 11 bytes of cmd 10; older rockets ignore it). That is enough,
because a rocket starts every power-on on the rendezvous preset and leaves it by cmd 10
only. In return the slow frame's status byte says that the rocket takes them (bit 6). A second
base station with older firmware that follows the same rocket has no say in this and can lose
frames while the rocket is on the ground.

The Beetle's on-board radio receives only while its receive enable (`L_RXEN`, GPIO42) is
high. The board header names the pin and the radio driver switches it, high in receive and
low otherwise. Every other board leaves it at −1: the pin is on the LoRa daughterboard, or
on V5 and V7 has never been driven.

**"LoRa off" mutes the transmitter, not the radio.** A per-rocket setting (BLE
cmd 68, uplink cmd 68, NVS `lora/txdis`, readback key `ltxd`) stops every
transmit the OC makes — telemetry, name beacon, and the hop schedule, which is
forced off so a silent rocket cannot walk away from the channel the base
station is calling on. The *receiver* stays up: uplink service and the
rendezvous cycle are RX-only and keep running, which is what lets a muted
rocket be un-muted over the air instead of only from BLE range. Muting is
refused while `INFLIGHT` (`loraTxMuteChangeAllowed` in the shared header) —
un-muting never is. Both apps show it as a switch plus one advisory line under
the state banner, because a muted rocket is indistinguishable from a healthy
one over BLE right up until it flies and nothing follows it.

**Frequency is locked for the duration of a flight.** On `INFLIGHT` the lock latches,
uplink retune commands are ignored, and rendezvous is suppressed — momentary silence in
flight is usually an SNR dip, and leaving the operating frequency mid-flight to chase it
would be much worse. The transition rule itself is a pure function
(`computeFreqLockForFlight`) shared with the base station so both ends follow identical,
unit-tested rules.

**A restore boot comes back on the session channel (#1147, #1718).** Every boot starts
on the factory rendezvous preset, except a boot that resumes a flight: the #825 rail
restore (an OC panic, watchdog or software reset with the FC rail on) or the #1176
flight token. That boot resumes the channel the base station last set with cmd 10, kept
in RTC memory (`lora_session_rtc`), because the lock re-latches on the first `INFLIGHT`
frame and then refuses the cmd 10 that would move the rocket back. A normal boot wipes
the record, so a restore only ever resumes a channel set since the last normal boot.

**In IREC the assigned channel survives power-off (2026-12-28).** The rocket saves it (NVS
`lregion`, key `kept`) on the first uplink it hears on the channel, not on a rendezvous
visit and not in flight, starts on it from then on and stops the rendezvous visits. Until
that uplink it keeps visiting, which is how a base station that rolled back finds it. Rules:
`LoraKeptChannel.h`; the base station's side is in [Base Station](base-station.md).

### BLE

The OC runs a GATT server and dispatches 52 commands from a flat `if (ble_cmd == N)`
chain in `loop_oc`.
The chain is roughly grouped: file operations and camera control work with the rail
off; simulator, config, pyro, servo, and identity commands need it on.

The loop takes one command per pass out of a 16-place ring (`BleCommandRing.h`), which the
Bluetooth task fills at any time. It takes none while it streams a file, recovers a log or
deletes one, so a command sent meanwhile runs when that is over. Each entry carries its
arrival time (`getCommandAgeMs()`), and a command that fires, moves or starts something is
refused when it is older than 2 s: a pyro test (`PyroTestAgePolicy.h`), a servo test or replay,
a ground test, and a simulation with its config (`start_command_age_policy.h`). The same goes
for the ones that a Base Station relays. Every other command still runs late.

- A stop is never refused for its age.
- After a refused simulation config or start, no simulation starts until a new config has
  come. A start alone would fly the config of the simulation before.
- A healthy loop takes a command within milliseconds, so the servo test's sliders, which send
  one at every step, never meet the limit.
- The app hears of a refusal ([Protocols](protocols.md#device--app--ble-gatt)): of a pyro test
  at once, of the others when the ring is empty. So a ring full of late slider steps gives one
  message, and a start gives none when its stop or a newer start was behind it in the ring: the
  app would take the message for the test that is running. For a command that came over LoRa
  there is only a line on the console.

The authoritative list is the dispatch chain itself. A few worth knowing:

| Cmd | Effect | Rail |
|---|---|---|
| 1 | Toggle camera recording | off ok |
| 2 | File list (paginated, 5/page) — answers `[]` with the rail off (log not initialised; logged, #1145). An entry of a flight with a flight ID ends in `"fid"` (#2210) | on |
| 3 | Delete file — refused while `INFLIGHT`; refused with the rail off (log not initialised) | on |
| 5, 6 | Simulation config, simulation start. Refused, and the app told: waited more than 2 s, and a start whose config did. Refused with a line on the console: `INFLIGHT` | on |
| 7, 16, 25 | Stop the simulation, the ground test, the servo test. Never refused for their age | on |
| 8 | Set the FC power rail (payload byte 1/0; a bare cmd 8 is the legacy **toggle**). An OFF is refused while `INFLIGHT`, and since #1162 the refusal holds through a *silent* FC until the FC's own 10-minute flight timeout could have elapsed since the OC first saw `INFLIGHT` (`inflight_refusal_policy.h`) — the 3 s telemetry-freshness term that used to be the escape hatch opened the gate during an FC reboot | either |
| 9 | Phone time sync (for log filenames) | off ok |
| 15, 24 | Ground test start, servo test angles. Refused, and the app told: waited more than 2 s | on |
| 23 | Toggle logging | on |
| 35, 36 | Pyro continuity test, pyro test fire. Refused, with the reason to the app ([Protocols](protocols.md#device--app--ble-gatt)): waited more than 2 s, `INFLIGHT`, rail off, and for a fire a pack above 2S voltage | on |
| 40–42 | Set unit name / network id / rocket id | either |
| 68 | "LoRa off" — mute/un-mute every LoRa transmit; refused mid-`INFLIGHT` | either |
| 70–72 | OTA begin / finish / abort, handled inside `TR_BLE_To_APP` before the chain — the OC's own image (target 0) or relayed to the FC (target 1); either is refused while `INFLIGHT` (#1106) or while the pyro arm line is up (`pyro_armed`, `ota_veto_policy.h`, #2157), under the same silent-FC hold as cmd 8 | off ok (self); on (FC relay) |
| 89–92 | The owner's code: proof, set owner, remove owner, set radio mark, handled inside `TR_BLE_To_APP` before the chain ([Protocols](protocols.md#device--app--ble-gatt)). Setting or removing is refused under the same hold as 70 | either |

Connection parameters are policy, not default: the OC explicitly requests a slow
interval (200 ms, latency 4) while the rail is off and a fast one (30 ms) for
transfers, and it disables the BLE library's own auto-negotiation so the two cannot
race. The idle link is worth roughly 1 mA against 7 mA for the fast link, so the policy
is most of the standby power story.

**An FC-only reboot on the ground reads as a fresh boot.** The OC keeps the last
`NonSensorData` state through an FC reset, because the snapshot it hands the booting FC,
the in-flight refusals, LoRa and the landed lockout all need the rocket's phase. The
direct BLE link no longer shows that state while the FC reports boot steps: a ground
state is published as `INITIALIZATION` and the data status as `SYNCING`, which is what
the first boot after power-on shows. `INFLIGHT` and `LANDED` are kept, and LoRa still
carries the stored state (`fc_reboot_display_policy.h`).

---

## Gotchas

Things that have cost real bench time.

**`sdkconfig` is generated and untracked, and it overrides `sdkconfig.defaults`.**
Editing the defaults file changes nothing if a stale `sdkconfig` is sitting next to it.
A symbol that no longer exists fails silently rather than erroring. When a config change
appears to have no effect, delete `sdkconfig` and rebuild.

**Duplicate `ble_cmd ==` values fail silently.** The dispatch is a first-match if/else
chain, so assigning a number twice turns the second handler into dead code with no
compiler error, no link error, and no test failure — exactly what shipped in #132 and
#148. [`tools/check_ble_command_ids.py`](../../tools/check_ble_command_ids.py) makes it
a CI failure. Note it only sees merged code; two branches can still assign the same
number independently and collide at merge.

**Command 8 is a toggle, not "power on".** Sending it twice puts you back where you
started, and the second one reboots the board. Bench scripts that assume it is
idempotent will fight you.

**Power-on blocks the loop for seconds.** `initPeripherals()` runs inline in the
command handler: NAND, the log ring, LoRa, I2C, I2S, plus log recovery. There is no telemetry
and no BLE responsiveness while it runs. That latency is the reason the app shows a
spinner rather than appearing to hang.

**A restore boot hears the FC before it starts the radio (#1715).** After an OC reset in
flight, arm consent (`OC_ARM_EN`, in series with the FC's arm) stays low until `loop_oc` has
parsed an `INFLIGHT` frame, and a charge the FC fires before then is spent into an open arm
stage. The LoRa modem's probe alone held `loop_oc` for up to 2.5 s of that. So on a restore
boot `initPeripherals()` starts the I2S parser without the radio, and `loop_oc` brings the
radio up once the FC has been heard (or after 3 s), servicing consent first
(`restore_radio_defer_policy.h`). A restore boot also skips setup's 500 ms boot delay and the
32 kHz crystal retry, which can hold setup for up to 2 s on the warm reset where #541 saw the
crystal fail. Only a cold boot enters light sleep, the one thing the crystal is for. Consent
still waits for the FC's own word. The boot log's "#1715: restore boot -- FC heard at N ms"
line is where a bench restore reads the window that is left: the chip's boot, the BLE start,
and the NAND logger's bring-up ahead of the I2S parser. Until that first frame, a restore boot also refuses the BLE power-off and the
self-OTA (#1723): the OC knows a flight may be in progress before it knows the phase.

**A download with the rail off used to leave the link fast.** The slow-parameter
request only fires on the connect edge, so an idle-time download would switch to the
fast link and stay there — 7 mA instead of 1 mA until the app disconnected. The fix
mirrors the connect-edge policy after every transfer; if you add a new transfer path,
it needs the same treatment (#524).

**The I2C slave is initialized late, on purpose.** It waits for `dma_cb_count > 50` —
proof the FC is alive and clocking I2S — before joining the bus. Bringing it up earlier
raced FC boot.

**The OC reads the FC's receiver from the FC's own table (#1797).** The FC names its
receiver in its identity push, and the OC turns that name back into a receiver type
(`gnssTypeFromName`) to report it to the apps as `fc_gnss` and to set the IMU limit it
reports as `irmax` (`imuRateMaxForGnss`). Both come from `RocketComputerTypes.h`, and the
PX1105R's entries there were compiled only into the images that drive one and, later, the
Beetle V2's OC. So the V10 board's OC read the one image's PX1105R carrier as no receiver
and offered the apps 8k IMU rates the FC flies at 3840 Hz. Every image now has every
receiver's name and limit, and `test_imu_rate_board_parity` builds that header once as the
FC does and once as the OC does, for each board, and compares the two. If you add a
receiver, give it a name and a limit there for every build, not behind a driver define.

**`fc_identity` says whether each image has confirmed itself.** `"oc_ok"` is this
image's own state: 0 from a PENDING_VERIFY boot until `maybeMarkOtaValid` succeeds.
`"fc_ok"` relays the fourth field of the FC's identity push (`decodeOtaState`), and is
absent when the FC does not send one. When the FC reports ready_to_boot for a relayed
image, the OC sets `"fc_ok"` back to 0 before the new image has said anything. A
same-build flash is verified before the FC restarts (#1337), and without that reset the
old image's 1 would be the app's latest word. The apps wait for each new image's 1
after an update (docs/plans/rocket-firmware-bundle.md, Phase 3). The message is re-sent
whenever either changes.

**Identity NVS migrates; LoRa NVS wipes.** The two namespaces version separately and
deliberately behave differently. Wiping identity is what caused the #133-era regression
where the base station came back with a different network id and the filter silently
dropped everything. If you add a schema version bump, be sure which side you are on.

---

## Where to look next

- [Section map](generated/out-computer-map.md) — every region of `main.cpp` with line
  ranges and links, regenerated from the source banners
- [`tools/check_ble_command_ids.py`](../../tools/check_ble_command_ids.py) — the
  wire-code guard, and a readable account of why the command space needs one
- Components this board leans on: `TR_LogToFlash`, `TR_FlightLog`, `TR_I2S_Stream`,
  `TR_I2C_Interface`, `TR_BLE_To_APP`, `TR_RadioLink`
- [Protocols](protocols.md) — frame formats, message types, and the command spaces
- Shared wire contract: [`RocketComputerTypes.h`](../../tinkerrocket-idf/components/TR_RocketComputerTypes/RocketComputerTypes.h)

- [Flight Computer](flight-computer.md) — what produces the telemetry this board ingests
- [Base Station](base-station.md) — the other end of the LoRa link
- [iOS App](ios-app.md) — the BLE peer on the other side of the phone link

The protocol reference is not written yet — see [the index](README.md) for status.
