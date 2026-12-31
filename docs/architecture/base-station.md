# Base Station

The Base Station is the ground half of the link. It sits on the field with an antenna,
listens for LoRa telemetry from up to three rockets at once, logs every packet to a CSV
on flash, relays what it hears to your phone over Bluetooth, and sends commands back up
to the rocket. It is the only board in the system that is not on the vehicle, and the
only one you can walk over to and pick up mid-flight.

> **New here?** Read [Overview](README.md) first for how the three boards fit together.
> The [Out Computer](out-computer.md) page covers the other end of the LoRa link.

---

## What makes this board different

The two rocket-side boards have deadlines. This one has a much harder problem: **the
other end can disappear.**

A rocket can drift off frequency, reboot with stale settings, fly out of range, sit
silent through a scrubbed launch, or come back on a different channel than it left on.
None of that is an error the Base Station can return — it just gets silence, and has to
decide what silence means and what to do about it. A large fraction of this file is that
decision-making: silence recovery, rendezvous, heartbeats, channel scans, auto-acquire,
transactional reconfiguration, and several independent resync mechanisms that each catch
a different way the two ends can drift apart.

The second difference is that a lot of that logic has been **pulled out of the firmware
entirely** so it can be tested without hardware.

## At a glance

| | |
|---|---|
| **Chip** | ESP32-S3, dual core |
| **Entry point** | [`app_main`](../../tinkerrocket-idf/projects/base_station/main/main.cpp) → `setup_bs()`, then a `bs_loop` task spinning `loop_bs()` |
| **Source** | [`projects/base_station/main/main.cpp`](../../tinkerrocket-idf/projects/base_station/main/main.cpp) (~5,200 lines) + seven policy headers |
| **Navigation** | [section map](generated/base-station-map.md) — 22 sections, 6 inside `loop_bs` |
| **Execution** | one task, `bs_loop`, priority 5, 8 KB stack, core 1 |
| **Listens** | LoRa 915 MHz, up to 3 rockets tracked simultaneously, one per transmit slot |
| **Stores** | CSV per flight — on SPIFFS (9.94 MB of the 16 MB boot NOR) on the current board; the earlier boards mount an external NAND as FAT |
| **Talks to your phone** | BLE GATT, 20 commands |
| **Board** | **Tinker-Base** — V1 is built as `TR_BS_BOARD=4` and V2 as `TR_BS_BOARD=5`; both have run on hardware. The full base station they forked from (V6 hardware) is `TR_BS_BOARD=3`; earlier revisions still build (1, 2) |

## The policy headers

Ten pure-logic headers sit next to `main.cpp`, each extracted so a host-side GoogleTest
can drive it without a radio, an SD card, or a BLE stack:

| Header | What it decides | Tests |
|---|---|---|
| [`bs_battery_soc.h`](../../tinkerrocket-idf/projects/base_station/main/bs_battery_soc.h) | voltage-based state of charge | 21 |
| [`bs_cell_current.h`](../../tinkerrocket-idf/projects/base_station/main/bs_cell_current.h) | the Tinker-Base V2's INA230 into cell volts and charge-positive mA | 5 |
| [`bs_pack_sense_policy.h`](../../tinkerrocket-idf/projects/base_station/main/bs_pack_sense_policy.h) | the flight-pack dividers into pack and per-cell voltages | 8 |
| [`bs_uplink_txwin.h`](../../tinkerrocket-idf/projects/base_station/main/bs_uplink_txwin.h) | when a transmit window is open | 19 |
| [`bs_uplink_queue.h`](../../tinkerrocket-idf/projects/base_station/main/bs_uplink_queue.h) | uplink command FIFO, and the owner's mark behind each command | 25 |
| [`bs_pyro_relay.h`](../../tinkerrocket-idf/projects/base_station/main/bs_pyro_relay.h) | a relayed pyro test's place in that queue, and when it is too old | 21 |
| [`bs_start_relay.h`](../../tinkerrocket-idf/projects/base_station/main/bs_start_relay.h) | what a relayed servo test or simulation, or its stop, takes out of that queue, and when it is too late | 23 |
| [`bs_log_policy.h`](../../tinkerrocket-idf/projects/base_station/main/bs_log_policy.h) | when to open, roll, and close a log | 12 |
| [`bs_download_policy.h`](../../tinkerrocket-idf/projects/base_station/main/bs_download_policy.h) | BLE download chunking | 11 |
| [`bs_uplink_policy.h`](../../tinkerrocket-idf/projects/base_station/main/bs_uplink_policy.h) | whether an uplink may transmit now | 6 |

That is 147 tests over logic that would otherwise only be exercisable by standing in a
field. Anything in these headers must stay free of ESP-IDF and FreeRTOS dependencies —
`RocketComputerTypes.h` is allowed because it is pure types and host-compiles, which is
also how the rocket-side and ground-side rules are kept from drifting apart (both ends
call the same `computeFreqLockForFlight`).

**If you are adding logic to this board, this is the pattern to follow.** A predicate or
a state transition belongs in a header with a test; only the code that touches hardware
belongs in `main.cpp`.

## One loop, in order

A single task. Everything below runs on every pass, in this order, and the order matters
in several places.

```mermaid
flowchart TB
    A["Service LoRa TX,<br/>honour pending hop retune"]
    B["Read a packet?"]
    C["Beacon → name the rocket<br/>Telemetry → filter, track, log, notify"]
    D["Log timeouts + periodic flush"]
    E["Battery read,<br/>standalone BLE update"]
    F["BLE command dispatch<br/>(20 commands)"]
    G["Scan completion"]
    H["serviceUplink → serviceLoRaTransaction<br/>→ serviceRecovery → resync services<br/>→ serviceAutoAcquire → heartbeat"]
    A --> B --> C --> D --> E --> F --> G --> H --> A
```

The service chain at the end is sequenced deliberately: the transaction service runs
after the uplink service so it can observe the uplink queue draining, and silence
recovery runs after the transaction service so a freshly committed reconfiguration is
not immediately treated as a fault.

`serviceUplink` first drops a pyro test it has held for more than 3 s (`dropOldPyroTests`,
`PyroTestAgePolicy.h`). The queue stands still during a scan, while a hopping rocket is not
listening and once the region's hourly airtime is used up, and a relayed test fire must not
go out after that. The limit runs up to the last of its transmissions, and the app is told
when none went out.

A pyro test must not lose its 3 s to other commands' repeats either. `buildUplinkPacket` puts
it ahead of the logging commands (23) and heartbeats right in front of it, whose repeats go on
afterwards, and continuity tests of several channels take turns after each transmission
(`bs_pyro_relay.h`). Nothing else changes places: a command that moves the radio has to finish
first, or the test goes out where the rocket no longer listens. Simulated with the real gate
rules, no layout refuses a fire at the end of its countdown, the continuity test after it, or a
continuity test on its own. With a Base V3 and three hopping rockets in slots there is air for
about three transmissions in 3 s, so of four channels tapped at once some are refused there.

A relayed servo test (24, its stop 25) or simulation (config 5, start 6, stop 7) must not go out
late either, nor lose its stop (`bs_start_relay.h`). Newer servo angles take out the ones that
still wait for the same rocket. Both apps send them at every half degree, and each command goes
out 8 times, so without that the fins followed a quick drag for up to 14 s and stopped short of
the slider. A newer simulation takes out the older one, and a stop takes out what it stops. Stops
have eight places of their own in the queue, so a full one turns none away, and no stop is ever
too old.

A servo test or a simulation is dropped (`dropLateStarts`) after 2 s in the Bluetooth ring, or
after 3 s in a queue that cannot move: a scan, the region's airtime, or a radio that fails to
send. Its age alone says nothing. With nothing wrong, the last repeat of a start goes out up to
5 s after it came on one channel, 8 s with a hopping rocket, and 24 s with three of them in slots
on a Base V3, while a scan holds the queue for only 9 s. So waiting for a gap between the rockets'
frames does not count (`uplink_moved_ms`). After 2 minutes a start is dropped in any case. A
simulation whose config did not go out in full does not start: it would fly the config of the one
before. The app hears of none of this, there is only a line on the console. The times are
simulated with the real gate rules at SF8/BW250.

## Receiving

An incoming packet is one of two shapes, and telling them apart is not as simple as it
looks.

**Name beacons** are `[0xBE][network_id][rocket_id][unit_name…]` — how a rocket
announces itself so the tracker can show a name rather than a number. **Telemetry** is a
fixed-size frame whose first byte is the network id.

Since 2026-12-25 the beacon also says which board is sending it:
`[0xBE][network_id][rocket_id][unit_name][0x00][0x55][hardware ID, 4 bytes][NUL pad]`, at most
32 bytes (`loraBeaconBuild` and `loraBeaconParse` in `RocketComputerTypes.h`). The hardware
ID is the last four bytes of the out computer's MAC, the same value the apps key My Devices
by (`unit_id`). It sits behind a NUL because every Base Station build since the tracker was added
copies the bytes after the header and reads them as a C string: an older Base Station sees
the name it always did. A beacon without an ID has at most three bytes after its first NUL
(the length pad), so it is never read as carrying an ID. If the ID does not fit it is left
out, never the name. The pad that keeps a beacon off the telemetry lengths goes last.

A telemetry frame from network id 190 would have `0xBE` as its first byte and parse as a
beacon, shadowing all telemetry from that network. So a frame is telemetry, not a beacon, when its
header's version, its type and its length agree (`loraTelemetryLenOk`, #384): 55 bytes for a FAST
frame, 22, 23, 24 or 27 for a SLOW one of version 5 to 8. A rocket pads its beacon off all of
those lengths, by at most three bytes. One from before the 27-byte frame can still send a 27-byte
beacon (an 18-character name with its ID), which its version byte tells apart.

Packets are then filtered by network id — that is the layer that keeps two users at the
same field from seeing each other's rockets — and an SNR floor rejects noise-floor
decodes before they are counted as proof of life.

## The tracker

Up to **three rockets** are tracked at once, one per transmit slot, each slot holding
last-known telemetry, RSSI/SNR, position, and unit name. A fourth live rocket is turned away
whole (no CSV row, no BLE forward, no focus) and counted in `lora_tracker_full_drops`; it
takes a slot only once a followed rocket has been silent for `TRACKER_REPLACE_QUIET_MS`
(1 min) and is not in flight (`bs_log_policy::replaceableIndex`). A full tracker used to
evict its oldest entry, so one rocket too many made the followed rockets evict each other
at packet rate. One rocket is *focused*: the app's dashboard shows it,
and the focus is sticky rather than following whichever packet arrived last.

The Base Station also keeps each rocket's last beaconed name in NVS, per network ID and
rocket ID (`bs_name_cache.h`). It shows that name as soon as the rocket is heard after a
restart. A hopping rocket sends no beacons (#150), so on the hop bench of 2026-12-11 a
restarted Base Station showed "Rocket 1" and "Rocket 7" until the rockets left their hop
schedule. A remembered name never counts as a beacon for the duplicate-ID check, and the
next beacon replaces it. NVS is written only when a beacon brings a name the table does
not hold.

Each slot also holds which **board** is on that rocket id (`bs_board_id.h`), and the Base
Station relays it to the app with every frame of that rocket as `"rui"`, in Tier 1 after
`"rid"` and `"dup"`. It is one of three things. The eight hex digits of the hardware ID:
a beacon with an ID was heard on this contact, and nothing since says the board changed. An
empty string: no beacon yet since the slot was taken (a remembered name brings no ID), or
the rocket's frame counter started over since the last one (`loraClassifySeqGap`), which
is a board that restarted or another switched on in its place. No key at all: the last
beacon carried no ID (board firmware from before 2026-12-25). The apps find the board in
My Devices by it and fall back to the rocket id and the name only when the key is absent
(docs/plans/rockets-and-devices.md, "The board the base station names"). The ID comes from
beacons only, so a rocket first heard in flight or while it hops stays at the empty string
until it beacons again.

The duplicate-ID check compares beacons by the same identity: the hardware ID when the
beacon carries one, else the name. Two boards with one name on one rocket id are flagged
where their names never differed, and a board that is renamed is still one board.

The transmit-slot controller moves a rocket only once its rocket ID looks like one rocket
(`bs_dup_detect::identitySettled`). On the ground that takes two agreeing beacons. In
flight a clean sequence stream is enough. A hopping rocket needs a full window of 16 frames
(8 s) with no backward step. Without that last rule, a Base Station restarted under
hopping rockets never set its slot grid again and corrected no drift. A rocket ID that was
settled stays settled through one backward step, which is what a restart is, so the
controller moves a restarted rocket without waiting for its beacons.

A rocket that restarts comes back free-running, and about four times in ten its frames
overlap another rocket's in time. One radio hears one of the two a period, so the two take
the periods in turn (`bs_hop_follow::chooseRx`: the one heard longer ago gets the period)
until the controller has timed and moved the newcomer. A rocket that goes quiet in such a
pair yields after two periods. A rocket in flight takes no turns with one on the ground: it
keeps every period, and the rocket on the ground waits for the flight to end. On the 2026-12-12 bench, before this rule, the Base Station
heard no V9 frame for 33 s after the V10 restarted 22 ms behind it, and then no V10 frame
for 33 s once the V10 hopped.

A rocket that is on its slot is moved only when two windows of four fresh frames in a
row read off target (`bs_tx_slots`, logged as `slot check`). One frame that goes out more
than half a period late reads as early, and the earliest frame sets the window. At a hop
start the flight log's pre-create can hold the first start frame that long: on the
2026-12-11 bench it moved the V10 236 ms off its slot for 21 s.

While a hopping rocket is lost, one period in four goes to search turns for it, at a cost
of one frame to each rocket in step (`bs_hop_follow::kLostTurnMs`). A rocket in flight
keeps its frames: while any rocket is in flight, no turn searches for a rocket that went
missing on the ground. The turns' 60 s leave out the flight's own time, so that search
resumes after the flight.

Each slot also keeps the rocket's **flight ID** (#2210), the number a SLOW frame of version 8
carries so that this log and the rocket's own can be put together. The slot's copy is cleared when
the rocket's frame counter starts over, until the next SLOW frame. The phone gets it as `"fid"` on
some frames only (`bsRelayFlightId`): the one relayed for a SLOW frame, and every third 2 s repeat.
What the number means is in [Protocols](protocols.md).

Logging is decoupled from focus. You can watch one rocket while recording another, which
matters when several people are flying on one ground station.

## Staying in contact

This is the part worth understanding, because it is most of the file. Seven independent
mechanisms, each catching a different failure:

- **Heartbeat** — every 10 s, a quiet uplink telling the rocket "we hear you". Without it
  the rocket cannot distinguish a healthy idle link from a dead one. In hop mode no uplink
  goes to a rocket while it may still be sending its start-of-hopping frames
  (`bs_hop_follow::inStartFrames`): it listens on the session channel then, not on the hop
  channel an uplink would go to, and the Base Station needs those frames to learn the
  rocket's grid. On the hop bench of 2026-12-11 a first start frame came 405 ms late, and
  the uplinks that followed it took the radio off the frames that would have corrected it.
- **Listening turns** — at the slowest hopping settings (SF10/BW250, SF9/BW125, SF11/BW500,
  and SF9/BW250 in Taiwan and Hong Kong) a rocket's own frame uses up the airtime a channel
  may carry, so no uplink ever fitted beside it: no command, and no heartbeat. On the ground
  the rocket now leaves out one frame in three and listens on that turn's channel instead
  ([Out Computer](out-computer.md)). `bs_hop_follow::listenTurnNow` finds the turn from the
  sequence number of the frame just heard, `hopUplinkPlan` sends in it, and the follow
  counts it as no miss. A command goes out about every 1.5 s, twice in a turn when it is
  short; in flight none does. After a frame it did not hear, the Base Station leaves the
  next listening turn unused, because the rocket may have launched; and also where the
  frame shows that the two channel lists differ, because it cannot say then on which
  channel the rocket listens. In Taiwan and Hong Kong one command goes per turn, and with
  only 10 of the 13 channels in use none fits (`listenBudgetMs`). A rocket without the
  feature is sent nothing at these settings, as before. What waits for the landing and
  would be refused in flight is dropped wherever it waits in the queue
  (`bs_start_relay::firstToDropInFlight`), so that no camera or logging command and no
  simulation starts at touchdown. On the bench on 2026-12-29 the frames of a rocket that
  takes listening turns came in damaged at SF10/BW250, 11 to 43 % of them, and none in
  flight. Nearly all were the first frame after a listening turn: on the pad 78 % of those
  when the Base Station had sent in the turn, 16 % when it had not, and 2 of 225 second
  frames. The cause is heat: the radios drift off frequency as they cool in a pause and warm
  up in the next transmission. A second bench the same day, at 22 dBm on both ends, had
  109 of 639 frames damaged, the further off frequency the more often, and at 10 dBm 0 of
  322. So at SF10/BW250 the radios now use LoRa's low data rate mode, which puts up with that
  drift (`LoraLowDataRate.h`): the same bench with it had 0 of 642 damaged at 22 dBm, and the
  drift was no smaller. Every board needs it, a LoRa daughterboard too: with an older one the two ends do not hear each other at that setting,
  and nothing says why. SF9/BW125 and SF11/BW500 stay without it, because the longer frame
  would end hopping at the first and leave no pause for a heartbeat on one channel at the
  second; the same damage is likely there, but not measured. No app can choose these
  settings.
- **Silence recovery** — after 10 s of hearing nothing from any rocket, a two-phase hunt.
  Phase A tunes to the factory rendezvous channel and listens for 30 s. Phase B sweeps
  ±2 MHz around the NVS frequency in 21 steps of 200 kHz, dwelling one beacon cycle each.
  Both are suppressed while the **flight frequency lock** holds — see below. In Fixed
  Channel only Phase A runs, and only while the session channel is not the rendezvous
  preset (a channel picked after a scan): that is where a rocket that restarted, or was
  switched on later, comes up (`bsSilenceRecoveryAllowed` in the shared header). On the
  rendezvous preset itself recovery stays off, as it always has. A noise scan pauses
  recovery until it ends. In hop mode recovery also waits while a hopping rocket heard
  within the last two minutes is still being searched for (`bs_hop_follow::kLostHoldMs`):
  the hop follow's search needs the hop channels and the session channel, and on the hop
  bench of 2026-12-11 recovery took the radio 3 s after the lost rocket's last frame and
  its rendezvous visits came during the scan. On a saved IREC channel the rocket does not
  come to the rendezvous, so Phase A is a 10 s look with 30 s at home before each
  (`bsRecoveryMayStart` in `LoraKeptChannel.h`).
- **Transactional reconfigure** — changing frequency is a two-sided commit. The Base
  Station does not simply retune and hope; it confirms the rocket followed, and rolls
  back to the old frequency if not.
- **Flight frequency lock** — latched when any tracked rocket reports INFLIGHT, and
  released on that rocket's READY or LANDED. While it holds, the Base Station will not
  move its radio. It is an *aggregate* across tracked rockets and it decays with
  silence, on two different clocks: silence recovery and fixed-channel heartbeats come
  back 5 minutes after the last packet, but a cmd-10 reconfigure — the only thing that
  physically retunes the radio — stays refused for 20 minutes, long enough to cover any
  plausible descent. Both windows clear themselves; neither needs a power cycle.
- **Coordinated noise scan** — a multi-pass RSSI scan that produces a channel skip mask,
  which is then pushed to the rocket so both ends hop over the same bad channels.
- **Boot scan** — the same five-pass scan, once per power-on, over the region's hop band
  (`bs_boot_scan.h`, `serviceBootScan`): about 8.5 s for 902-928 MHz. It runs only
  after a power-on (an update or a software, USB or reset-pin restart keeps the saved
  list), never after an unexpected restart (a panic, a watchdog, a brownout: the base
  station may be mid-flight), only before any rocket is heard, and only in the hopping
  link mode in a region that hops; it waits for the region and for the radio. A base
  station restarted under hopping rockets hears them 40-60 s later (hop bench of
  2026-12-11), so "a rocket is heard" cannot stop the scan then, and the scan would take
  most of the first 10 s, when parking on the hop order's first channel finds about one
  rocket in four. The console and both apps
  say the base station is scanning and carries on after the scan, with the seconds left
  (telemetry key `bscn`). The base station keeps the list in NVS, and the first frame it
  hears from each rocket on the ground (INITIALIZATION, READY, MAG_CALIBRATION, not
  hopping) after its list changed sends that rocket the list, so both hop over the same
  channels from the hop start.
- **A scan asked for from the app** is refused while a rocket is in flight, by the same lock
  that refuses a channel change (`freqLockedForRetune`, up to 20 minutes after a rocket fell
  silent in flight): it would take the radio off the flight channel for its whole length. The app
  gets `[0xD6][60][2]` ([Protocols](protocols.md)). An update of the base station is refused by
  the same lock (`inflight_refused`), because it ends in a restart, and so is a change of its owner.
  Both apps keep Start Scan and the base station's Flash off by the same rule, as far as they can
  see it (`HeardFlight`: a heard rocket whose last state is in flight, for 20 minutes), and put
  the base station's own refusal in a sentence.
- **Auto-acquire** — one shot per power cycle: wait to hear a rocket, then converge on it.
- **Resync services** — `serviceMaskDriftRepush`, `serviceHopModeResync`, and
  `serviceHopDisableDrain` each re-push a setting when received frames show the rocket
  did not actually adopt it. The mask-drift re-push sends the channel set the Base
  Station hops on: its own mask, or every channel active when it has none, so a rocket
  that kept a mask from another Base Station drops it (before 2026-12-11 a Base Station
  with no mask pushed nothing, and such a rocket hopped an order of its own).

The common design idea: **evidence, not assumption.** The Base Station does not trust
that a pushed setting was applied. It watches the frames coming back and re-pushes when
they disagree.

## Logging

Each flight becomes a timestamped CSV. On the current board (`TR_BS_BOARD=3`) that lives
on the SPIFFS partition of the 16 MB boot NOR — 9.94 MB, and there is no other flash on
the board, so SPIFFS there is the design and not a demotion. The earlier boards mount an
external SPI NAND as FAT and fall back to a small internal SPIFFS when it fails, which
`bs_storage_policy` reports as a demotion. The Tinker-Base V2 (`TR_BS_BOARD=5`) does the
same with a 16 MB SPI NOR (U23, a GD25Q128E on SPI3): `esp_flash` drives the chip, the
whole of it is registered as one external partition, and FAT mounts on it through wear
levelling at `/extflash`, the NAND's mount point, with the NAND's bounded retry. Its
fallback is the 1.94 MB SPIFFS in the 4 MB in-package flash. A log opens on
first packet and closes on one of three conditions: an explicit stop, an in-flight safety
timeout, or five minutes of silence. Writes are flushed periodically rather than per
packet, since `fflush()` only pushes stdio buffers down to the driver.

The clock comes from the phone over BLE, so filenames carry a real date instead of a
GNSS sentinel. A log opened before that sync gets renamed once the time arrives.

## Power

The current board (`TR_BS_BOARD=3`) has **no fuel gauge**. Its own cell is a single 18650
on a BQ21040 linear charger, read through a 1 M / 1 M divider on GPIO1 (`Volt_Read`, ADC1,
12 dB) and turned into a state of charge by the voltage curve in `bs_battery_soc.h` — so
`bsoc` on the app is always an estimate there, and the boot log says so. Every failure on
that path reports NaN, never a guess: the esp-idf calibration curve is per-attenuation,
and a read through the wrong handle is silently mis-scaled, which is why each divider
carries its own calibration handle.

The same board carries an MP2672 charger for an external 2S **flight pack** on J4, and
reads that pack on two more dividers (#714): `PosADC` (GPIO8, 1 M / 180 k, 6 dB) for the
whole pack and `MidADC` (GPIO9, 100 k / 100 k, 12 dB) for cell 1. `bs_pack_sense_policy.h`
turns the two into pack and per-cell voltages — under 5 V is an open jack, and the
charger's `BATTFLOAT` flag vetoes the reading while it is regulating onto an empty jack —
which reach the app as `pvol` / `pc1` / `pc2` and are drawn as one line under the Base Stn
battery row, with the cell difference called out once it passes 0.1 V. A pack that arrives
at the field imbalanced is visible before it flies.

The Tinker-Base V2 (flag 5) adds an INA230 at 0x40 across a 20 mΩ high-side shunt
between the cell's + terminal and VCC, so it reads the cell's net current: charge from
the BQ21040 one way, the base station's draw the other. `bs_cell_current.h` turns its
registers into the cell's own voltage (bus + shunt drop) and a current in the base
station's convention, **positive when charging**, the same as the gauges'. The SoC is
still the voltage curve's. Its cell divider (R44, R46, C30) came off on 2026-12-02, so the
INA230 is the only source: if it does not answer, or has not finished its first 2.25 s
averaging window, the voltage, SoC and current are NaN. A board with a divider still
falls back to it (`BATT_VSENSE_GPIO >= 0`).

The superseded boards (flags 1, 2) carry a gauge — MAX17205G, BQ27Z746 or MAX17303, probed
at runtime — and `maintainBatteryFets()` keeps the BQ27Z746's protection FETs enabled: it
ships with `FET_EN=0` and reverts to it on reset, so a fresh gauge presents as a dead
battery that only works on USB. It re-enables only when there is no active safety fault,
never overriding a real protection event, and separately flags the "commanded on but not
conducting" case, which is a gate-drive or assembly fault rather than a firmware one.

---

## Gotchas

Things that have cost real bench time.

**LoRa RF settings are read from NVS at boot and then deliberately thrown away.** Every
power cycle forces the hardcoded factory rendezvous frequency, spreading factor,
bandwidth, coding rate, and TX power, so the two ends always meet on a known channel no
matter what either side has stored (#136). Commits still write through to NVS during a
session for BLE readback — but those values **do not drive boot configuration**. If you
are wondering why your saved frequency did not survive a reboot: it was not supposed to.
The one exception since #150 is `hopdis` (fixed vs. hopping), which is user-selected and
does honour NVS. Its default is hopping since 2026-12-10 (Fixed Channel before); a board
stored on Fixed Channel moves to hopping once, keyed by `hopdef`
(`LORA_HOP_DEFAULT_VERSION`), and a Fixed choice made after that sticks. That move is not
a schema bump, so the channel set and the "LoRa off" mute survive it. A region without hop
bands stays on a fixed channel whatever `hopdis` says, and the readbacks (`lhd` and the
region-limit keys) report the link mode in force, so such a board reads as Fixed Channel.
So a channel picked after a scan lasts until either end restarts: a rocket that restarts
alone is found on rendezvous by silence recovery and moved back to
the session channel; a Base Station that restarts alone stays on rendezvous, and the
rocket, hearing it there on a rendezvous visit, stays too (see the out computer's
rendezvous section).

**IREC is the exception (2026-12-28).** The event assigns one channel and nothing may be
sent on another one afterwards, so in that region both ends save the channel (NVS
`lregion`, key `kept`; rules in `LoraKeptChannel.h`) and start on it. The Base Station
saves on the commit of a cmd 10; the rocket on the first uplink it hears on the new channel
after that, because it cannot tell a commit from a rollback. Picking another region or
Automatic forgets it. A replacement Base Station, with nothing saved, does not find a
rocket that has a channel saved: pick that channel in the app, or set the rocket to
Automatic and back to IREC. The readback key is `lrk` (MHz; absent: none saved).

**Identity NVS migrates; LoRa NVS wipes.** The two namespaces version separately and on
purpose. Wiping identity is what caused the #133-era regression: the Base Station came
back with `nid=0` while the rocket kept `nid=180`, and the network-id filter silently
dropped every packet — a total link failure with no error anywhere.

**A beacon and a telemetry frame can look identical on the first byte.** See Receiving
above. If you add a packet type, disambiguate on something stronger than a sync byte.

**Duplicate `ble_cmd ==` values fail silently.** Same first-match dispatch as the Out
Computer, same consequence: the second handler becomes dead code with no error.
[`tools/check_ble_command_ids.py`](../../tools/check_ble_command_ids.py) guards it in CI.
Note the two command spaces are independent — cmd 50 means "mag-cal start" to the Out
Computer and "relay to rocket" here, and that overlap is correct.

**A decoded packet is not proof of life.** `last_packet_ms` is deliberately not bumped at
the point where a packet merely passes the SNR floor and has the right shape. Doing so
suppressed silence recovery and, worse, satisfied a command's "the rocket is alive"
predicate on what was really just noise (#384).

**A cached freshness-gated value only decays if something recomputes it.** The flight
frequency lock is an aggregate that ignores rockets silent longer than the freshness
window — but until #835 it was assigned from the telemetry RX path alone, so when the
packets stopped the last `true` froze and the window was unreachable. One lost rocket
wedged cmd-10, silence recovery and heartbeats until the Base Station was power-cycled.
`loop_bs` now re-evaluates it every pass, outside the `logging_active` gate, and the
latch expires stale reads on its own so deleting that call degrades to a bounded window
rather than back to forever. Look for a cache whose only writer is an event handler.

**Releasing an in-flight guard is not automatically safe.** Making the lock expire had to
be split across two windows precisely because one consumer moves the radio. The cmd-10
relay is a *broadcast* and its transaction commits — and writes NVS — on any
netid-matching packet, so a second rocket on the pad can answer on the new channel and
strand an airborne one on the old for the rest of its descent. Before shortening any
guard, check what the guard was incidentally protecting.

**The build flag does not match the board number on the silkscreen.** The full
base station's hardware is **V6** (the `.kicad_pcb` title block; V6 was the
fixed-output TPS63021 change), and it is built as **`TR_BS_BOARD=3`** — the two
numbering schemes diverged and have not been reconciled. The Tinker-Base, whose
silkscreen reads V1, continues the flag sequence as **`TR_BS_BOARD=4`**:

| Flag | Board | Map |
|---|---|---|
| 1 | the original PCB | `main/board/legacy/board_v1.h` |
| 2 (default) | the V2 PCB, which predates the repo's hardware import | `main/board/legacy/board_v2.h` |
| 3 | full base station, PCB V5/V6 (`hardware/legacy/base-station`) | `main/board/board_v3.h` |
| 4 | Tinker-Base, silkscreen V1 (tag `tinker-base-v1.0.0`) | `main/board/board_v4.h` |
| 5 | Tinker-Base, silkscreen V2 (`hardware/tinker-base`) | `main/board/board_v5.h` |

Build the full base station with:

```bash
idf.py -B build_v3 -DTR_BS_BOARD=3 build
```

and the Tinker-Base V1 with `-B build_v4 -DTR_BS_BOARD=4`. Its map has run on
hardware since 2026-11-12; it drives the on-board E220 over SPI (the direct path
below), has no I²C bus, and reads its cell on V3's divider.

The Tinker-Base V2 builds with `-B build_v5 -DTR_BS_BOARD=5`, and first ran on
hardware on 2026-12-24 ([results](../../hardware/tinker-base/README.md#status)).
Its ESP32-S3FH4R2 boots from the 4 MB in its package, so the
build takes `sdkconfig.defaults.flash4mb` and `partitions_4mb.csv` (two 1 MB app
slots, 1.94 MB spiffs). It adds an I²C bus (SDA GPIO12, SCL GPIO10) whose only
device is an INA230 on the cell (see *Power*), and a 16 MB NOR log flash on
GPIO4–7, where it logs (see *Logging*).

A plain `build/` directory defaults to `TR_BS_BOARD=2`, a superseded board. Flashing
that onto a V6 **boots without a radio**: with `USE_UART_RADIO_MODEM=false` the direct-SPI
branch calls `lora_direct_backend.begin()`, and an absent LLCC68 on floating SPI pins is
exactly what makes RadioLib's `begin()` fail. It logs `LoRa init FAILED — continuing
radio-less`, every `[STATS]` period adds `RADIO DOWN`, and nothing is received or sent.
BLE comes up, so the app can see the unit and its `-v2` version string; the wrong image
still refuses an OTA stamped for another board (`TR_OTA_Receiver` checks the suffix), so
recovering from it is a USB flash of the right build.

Until 2026-09-24 that failure stopped the boot in a `while (true)` loop before BLE init,
exactly as a genuinely broken on-board radio did; neither does now. A unit running the
right image with a radio that will not start stays reachable for an OTA of its own
board's image, log download and diagnosis. (Before #837 item 15
this paragraph claimed the opposite failure — "a working boot with the wrong pin map, no
error" — which is not what happens either: the error is always logged.)

**A new image confirms itself only with a phone connected (#2157).** On a board with an owner that
means a phone that has given the owner's code. Until then a restart brings the old image back. A
rocket's packet used to be enough, which would have kept an image that lets no phone in.

**A base station with an owner puts that owner's mark behind every command (#2157).** One queue
and one `send` carry them all, its own channel moves and heartbeats too, so `Queue::push` is the
only place that adds it ([Protocols](protocols.md#oc--base-station--lora)). The four bytes cost
about 5 ms at SF8/250 kHz. Short commands still fit between the frames of three rockets in slots. A
channel move (21 bytes, 56 ms) no longer does by 1 ms, so it takes up to 2.0 s instead of 1.4 s and
costs about six of their frames. Each rocket still hears at least 4 of its 8 repeats, and the base
station keeps the new channel only once every rocket is heard there. These are calculated
(`BsUplinkMark` in `test_bs_uplink_txwin.cpp`), not measured.

**Switching it off and on lets a new owner in for two minutes**, for when the owner's code is lost
([Protocols](protocols.md#device--app--ble-gatt)). Only a power-on start does that: not a crash, an
update or a watchdog.

**`sdkconfig` is generated and untracked, and it overrides `sdkconfig.defaults`.** Same
trap as the other firmwares: editing the defaults file does nothing while a stale
`sdkconfig` sits beside it, and a symbol that no longer exists fails silently. Because
builds here are per-board, each build dir carries its own — delete it and rebuild when a
config change appears to have no effect.

---

## Where to look next

- [Section map](generated/base-station-map.md) — every region of `main.cpp` with line
  ranges and links, regenerated from the source banners
- [Out Computer](out-computer.md) — the other end of the LoRa link
- [Flight Computer](flight-computer.md) — what produces the telemetry that arrives here
- [iOS App](ios-app.md) — the BLE peer this board serves
- Policy tests: [`tests_cpp/`](../../tests_cpp/) — `test_bs_*.cpp`, 83 tests
- Components: `TR_RadioLink`, `TR_LoRa_Comms`, `TR_BLE_To_APP`, `TR_MAX17205G`,
  `TR_MAX17303`, `TR_MP2672`, `TR_BQ27Z746`
- [Protocols](protocols.md) — LoRa framing and the BLE command spaces
- Shared wire contract: [`RocketComputerTypes.h`](../../tinkerrocket-idf/components/TR_RocketComputerTypes/RocketComputerTypes.h)
