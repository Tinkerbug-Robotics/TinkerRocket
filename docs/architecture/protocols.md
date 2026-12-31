# Protocols

Four boards talk to each other over four different links, and every one of them
carries a hand-assigned number somewhere. This page explains what the links are and
why they are shaped the way they are. The numbers themselves live in the
**[generated protocol reference](generated/protocol-reference.md)**, which is extracted
from source and re-checked in CI.

> **New here?** Read [Overview](README.md) first. Each board's page covers its own end
> of these links: [Flight Computer](flight-computer.md), [Out Computer](out-computer.md),
> [Base Station](base-station.md), [iOS App](ios-app.md).

---

## Why the tables are generated

Wire numbers are the worst thing to document by hand. A command number copied into a
table and later reassigned in firmware does not look stale — it looks authoritative, and
it is wrong. Someone then debugs the wrong thing for an afternoon.

This project has already paid for that class of mistake. In #132 and #148, BLE commands
56, 57 and 58 were each assigned to two features. The dispatch is a flat first-match
`if (ble_cmd == N)` chain, so the second handler in each pair became dead code with no
compiler error, no link error, and no failing test. It shipped.

So the numbers are not written down here. They are extracted:

| Table | Extracted from |
|---|---|
| Frame format | the `SOF` constants in `TR_I2C_Interface.h` |
| FC ↔ OC message types | the CI-enforced registry in `tests_cpp/`, resolved against the header |
| Struct wire sizes | `static_assert(sizeof(X) == N)` — compiler-enforced |
| BLE command spaces | the `ble_cmd ==` dispatch chains in both firmwares |
| Flags, health bits, LoRa | named constants in `RocketComputerTypes.h` |

```bash
python3 tools/gen_protocol_reference.py
```

CI runs it with `--check` and fails if the committed reference disagrees with the
sources, so the tables cannot silently rot. The generator also reports what it *cannot*
document — commands and message codes with no comment in source — rather than leaving a
blank column that looks like an absence of meaning.

## The four links

```mermaid
flowchart LR
    FC["<b>Flight Computer</b>"]
    OC["<b>Out Computer</b>"]
    BASE["<b>Base Station</b>"]
    APP["<b>iOS App</b>"]

    FC -->|"I2S — telemetry, 88.2 kHz"| OC
    OC -->|"I2C — command poll, 1.2 MHz"| FC
    OC <-->|"LoRa 915 MHz, 2 Hz"| BASE
    OC <-->|"BLE GATT"| APP
    BASE <-->|"BLE GATT"| APP
```

Each link is shaped by a different constraint.

### FC ↔ OC — two links, on purpose

**I2S carries telemetry from the FC to the OC** as a continuous byte stream at 88.2 kHz
(352.8 KB/s; the rate is `I2S_LINK_SAMPLE_RATE_HZ`, shared by both ends). It is
one-directional and unacknowledged, because the FC must never block waiting for
storage. Frames are self-delimiting: the receiver resynchronizes on the start-of-frame
pattern and drops anything that fails CRC. IMU samples travel ten to a frame
(`ISM6_BATCH_MSG`, #1485); the OC unpacks them into one record per sample before it
logs, so the flight log's format does not change. Update the OC before the FC: an OC
set for 88.2 kHz still reads an older FC at 44.1 kHz, but an older OC cannot read the
new rate or the batch frames.

**I2C carries commands the other way** — and the FC is the master. The OC never
initiates. It queues commands and answers when polled, with a combined
`[status][optional config]` response of exactly 96 bytes.

That looks backwards until you consider what the alternative costs. If the OC could
interrupt the FC, then a phone command, a LoRa uplink, or a BLE file transfer could all
land in the middle of an EKF update. Polling puts the flight loop in control of when it
is willing to be interrupted — and in flight, the answer is *never*: the poll is skipped
entirely for the duration.

During a firmware update the I2S link **reverses**: the OC becomes master TX and pumps
the image to the FC as slave RX. That is the only time data flows FC-ward over I2S, and
the handover has to be sequenced carefully so both ends never drive the clock at once.

### OC ↔ Base Station — LoRa

2 Hz downlink, 915 MHz. Every telemetry packet carries a two-byte
`[network_id][rocket_id]` routing header. Uplink commands are addressed to a specific
rocket, or broadcast.

Three layers keep two users at the same field apart: the **network ID** (a hashed name,
filtered at both ends), the **LoRa syncword** (prevents radio-level decode), and the
**rocket ID** (unique within a network). Rocket identity is therefore the *pair* — rocket
IDs alone are not unique across networks, which is why every app-side cache keys on
`(networkID, rocketID)`.

**A command by radio carries its owner's mark (#2157).** Two base stations can still share a
network ID. So a base station with an owner (see *Device ↔ App* below) puts four bytes behind every
command: `[0xCA][network][rocket][next channel][command][length][payload][mark 4]`. The mark is the
first four bytes of HMAC-SHA256(key, `radio`). The length counts the payload only.

- A rocket with a mark takes only commands that carry it. It drops any other before it counts as
  heard, with a reason of its own in the flight log (`LORA_UL_OWNER_DROP`). To that rocket, a base
  station without the mark is not there: on the ground it goes looking for one at the meeting
  point, 10 s out of every 30.
- A rocket without a mark takes every command on its network. Bytes behind the payload were always
  ignored, so an older rocket takes a marked command too.
- A rocket with a mark ignores a base station whose firmware is too old to send one. The app has to
  say so.
- The mark goes with the network, not with the rocket's owner. A phone that moves a rocket to
  another network also gives it that network's mark (command 92).
- It is the same four bytes every time. It stops accidents, not somebody who records and repeats it.
- Telemetry and the name beacon carry no mark.

The rules are in `LoraUplinkMark.h`, the sending half in `bs_uplink_queue.h`. An uplink packet is at
most 44 bytes, of which 33 are payload.

**The downlink is two frames, and only one of them grew at version 8 (#2157).** Five FAST frames
(55 bytes: position, attitude, health) go to one SLOW frame (27 bytes: battery, maxima, rail
currents, region, charges, flight ID). Byte 5 holds the version in its high half and the frame type
in its low half. A rocket on version 8 stamps its SLOW frames 8 and its FAST frames 7. A base
station drops every frame of a version it does not know, so one from before version 8 loses the
battery, the maxima and the region of such a rocket, and keeps its position, altitude and state. A
base station on version 8 reads 5, 6, 7 and 8, so it is updated first.

Version 8 had a 25-byte SLOW frame for two days (#2175: the charges, no flight ID), on bench boards
and in no release. #2210 added the flight ID to version 8 itself and made no version 9. So nothing
reads a 25-byte SLOW frame: a board that still sends or expects one is flashed again, rockets and
base stations together. The SLOW frame's lengths are 22, 23, 24 and 27 bytes for versions 5 to 8
(`loraIsTelemetryLen`), and 25 and 26 are no telemetry.

**Which charges fired rides in the last byte of the SLOW frame (#2157).** The rules are in
`LoraPyroReport.h`.

| Bit | Meaning |
|---|---|
| 0 to 3 | CH1 to CH4 fired: the flight computer sent the pulse. It does not say that the charge burned |
| 4 | the flight computer's word is current. Without it, bits 0 to 3 are 0 and say nothing |
| 5 | a pyro fault trip since the out computer started (not which channel, nor the current) |
| 6, 7 | spare, 0 |

- After a firing the next two frames are SLOW ones, out of turn, so the ground knows in about 1 s
  instead of up to 3 s (`fired_first_policy.h`). A receiver takes the frame type from byte 5, never
  from the sequence number.
- The base station hands a rocket's last report to the phone as `"pr"`: the same byte, plus 256 when
  the frame that brought it said `LANDED`. Without the key there is no report: the rocket runs
  older firmware, or nothing was heard since its launch or restart. A 0 is a report and is sent. An
  app must never show "not fired" because the key is missing, because bit 4 is 0, or because a
  report from before the landing does not name the channel.
- The newest report always wins, also one that takes a FIRED back. A link that goes quiet keeps the
  last one. A launch or a restart ends it, because it then speaks of another flight's charges.
- Both apps show it on the pyro tiles and card, in the rocket's row and, for a fault trip, among the
  reasons not to fly (`RadioPyroReport`, cases in `pyro_card.json` and `pinned_rows.json`). The base
  station prints every change on its console (`pyro report 0x...`).

**The flight ID rides in the last two bytes of the SLOW frame (#2210).** One flight leaves two logs:
the rocket's own, and the base station's log of what it heard. The flight ID is the same number in
both, so that an app or the analysis page can put the two together without the flier doing it. It is
a number from 1 to 65535, low byte first. 0 means none.

- **Where the number comes from.** The rocket's flight index counts every time it is saved to the
  chip: a flight stored, deleted or renamed, a flight put back after a power loss, an old flight
  removed for room. A flight's ID is one more than that count at the moment its log is prepared
  (`tr_flightlog::radioFlightIdFor`). The chip keeps the count, so nothing new is written for it.
  The numbers go up, but not by one, and a number comes round again only after 65535 saves.
- **When the rocket sends it.** From the moment it prepares a log (at `PRELAUNCH`, at a launch
  without one, or when logging is started by hand) until it prepares the next. So it also goes out
  after the landing, and 0 goes out after a restart until a log is prepared.
- **Where it is kept.** In the frames themselves, which both logs hold: the rocket logs each frame
  it sends (`0xF1`), the base station each frame it hears. And in the flight's entry of the rocket's
  file list, as `"fid"` after `"size"` (command 2). An entry without an ID has no key, and is the
  same bytes as before. An entry with one can be 12 bytes longer (68 in all, against 56), so fewer
  fit on a page (at an MTU of 185, 2 instead of 3). Both apps ask a rocket for the number of
  68-byte entries that fit their link, and a base station, whose list has no IDs, for the number of
  56-byte ones (`FileListPaging`, `FilePageNavigator`). A page counts as full, with another one
  after it, at the smaller of what was asked and 5, or at the longest page the board has served if
  that is longer. Before #2210 both apps counted on 5 whatever they had asked for, so on a link
  that carries fewer than five entries (an MTU under 289) only the first page could be reached.
  Shared cases: `tests_cpp/fixtures/app_behavior/file_list_paging.json`.
- **To the phone** the base station sends it as `"fid"`, at the head of Tier 2, on the frame it
  relays for a SLOW frame (one in six) and on every third of its 2 s repeats. A relayed frame is
  already cut short at an MTU of 512, so a key at the end would never arrive. At an MTU of 185
  Tier 1 itself is cut and no `"fid"` is sent: such a phone reads it from the base station's log.
  The rocket never sends the key on a direct link, where the file list has it.
- **It is a hint, not proof.** Two boards can have the same number, and a number can repeat. A
  reader checks it against which board sent it (`"rui"`, the unit ID) and against what the two logs
  say: the times, the launch, the highest altitude.
- **A flight put back after a power loss** is listed with no ID, because the ID is not written to
  the chip before the flight is stored. Its log still holds the ID in its own `0xF1` frames. When
  the rocket restores a flight in the air it logs to a second file, whose ID is the same or the next
  one, depending on whether the index was saved in between. The base station's log holds every ID
  the rocket sent, so both files are found from it.
- A base station forgets a rocket's ID when the rocket's frame counter starts over, until the next
  SLOW frame brings one.
- **What the apps do with it.** They keep it with a downloaded flight (from the file list, in the
  summary's `source.flight_id`), with each flight heard in a base station's log (`flight_ids`, from
  the rows), and with a saved landing (from `"fid"`). It is one of the things that decide whether a
  base station's log is of a flight, and never the only one: see "One flight, both logs" in
  [ios-app.md](ios-app.md).
- **What the analysis does with it.** `bs_log.py` has it as `flight_id` on every row, and the
  report reads the rocket's own from the frames in its log. A base station log lying beside a
  flight is that flight's where it has frames of this rocket with this flight's ID, and not where
  its frames of this rocket all carry others; only the rows with this flight's ID are charted, so
  one log of a day's flights serves each of them. With no ID on either side it goes by the highest
  altitude heard, as before (`flight_report/radio_logs.py`).

**One flight file (`.trflight`, #2210).** The apps share a rocket's flight as one file, and the
analysis page and `flight_report` take it wherever they take a `.bin`. It is a zip with no
compression, as `.trfw` is, holding `manifest.json`, the rocket's log, its summary where there is
one, and the logs of the base stations that heard the flight, in that order. The tables (CSV) are
left out, since they are made from the logs. Named `.zip`, it opens on any computer.

```json
{
  "format": "tinkerrocket.flight",
  "version": 1,
  "made_by": "TinkerRocket iOS 1.0 (d7017c0)",
  "flight": {
    "log": "flight_20261230_101500__a1cae150.bin",
    "summary": "flight_20261230_101500__a1cae150.json",
    "rocket": "Rolly Polly",
    "network_id": 7,
    "rocket_id": 2,
    "flight_id": 41
  },
  "base_logs": [
    {"log": "lora_20261230_101000.bin", "basis": "frames"}
  ]
}
```

- What the app does not know is `null`. `basis` is how the app came to put the log on the flight:
  `frames`, `id`, `times` or `hand` (`FlightPairing.Basis`). The report takes the manifest's logs
  at its word and says the reason beside the log's name.
- **The same flight makes the same bytes** on either phone and in the reference
  (`flight_report/flight_file.py`): the manifest is written one way, and every entry is dated
  1980-01-01. So the file a flier gets back from the page is the one they gave it. Shared cases,
  with the files themselves: `tests_cpp/fixtures/app_behavior/flight_file.json`, written by
  `flight_file/make_fixtures.py`.
- A reader takes any `version` whose keys it knows, since later versions only add. A change that
  an older reader must not read gets another `format`.
- A file name in it is a plain one: ASCII, no folder, not hidden, not `manifest.json`. The
  report's reader also takes a flight file that somebody zipped again with compression; the
  page's own small reader (`webtool/flightfile.js`), which says what was dropped before the
  analysis runs, leaves such a file to it.

**Where the rocket last had a fix** (#2157) comes from the base station's memory: `"fla"` and
`"flo"` in degrees and `"fag"`, its age in seconds. They are sent only on a relayed frame whose own
packet has no usable position (four satellites or more, as in the apps), so never beside a good
`"lat"` and `"lon"`. The keys are their own because an app takes `"lat"`/`"lon"` for where the
rocket is now. The rule is in `bs_last_fix.h`. Both apps put it in their fix cache, and nowhere else
(`LastValidRocketFix.keptByBaseStation`, 2026-12-29): the map's pin and plate, the distance and the
bearing. It replaces a fix the phone heard itself only when it is more than 2 s newer, because
`"fag"` is rounded down to a whole second. The saved landings and the landing prediction do not use
it.

Name beacons use a distinct `0xBE` sync byte. Telemetry from network 190 would start with
the same byte, so beacons are additionally disambiguated by length — see the
[Base Station](base-station.md) page.

### Device ↔ App — BLE GATT

One service, four characteristics: telemetry, command, file ops, file transfer.
Telemetry and config both arrive as JSON on the telemetry characteristic, distinguished
by a `type` field, with heavily abbreviated keys because the frame is budgeted against
the negotiated MTU. File transfer is binary chunks with a 7-byte header.

**The two BLE command spaces are independent.** The app talks to either an Out Computer
or a Base Station, never both on one connection, so the same number means different
things: 50 is mag-cal start to the Out Computer and relay-to-rocket to the Base Station.
That overlap is correct and deliberate. Uniqueness is enforced *within* each device's
dispatch, not across them.

**A board with an owner answers only a phone that has the owner's code (#2157).** This is
there to stop accidents, a tap on somebody else's board at a shared field, and not somebody who
sets out to take a board over. The design is in [the plan](../plans/2157-owner-code.md), the rules
in `OwnerGate.h`, the exact bytes in `tests_cpp/fixtures/ble_wire_format/owner_code_v1.json`. Both
boards get it from `TR_BLE_To_APP`. A board without an owner behaves as it did before: every phone
gets in. In the apps it is `BLEFleetOwner.swift` and `FleetOwner.kt`, with the rules they share in
`tests_cpp/fixtures/app_behavior/owner_code.json`.

- **The key.** The phone makes 16 bytes from the eight-character code: PBKDF2-HMAC-SHA256 over
  the code in upper case without its dash, salt `TinkerRocket owner code 1`, 200,000 rounds. The
  board stores the key (NVS `owner`), never the code.
- **The hello.** When the app subscribes to file ops, the board sends 20 bytes there:
  `[0xD7][version 1][flags][take-back seconds][random number 16]`. Flags: 1 = has an owner,
  2 = this phone is in, 4 = an owner was stored but cannot be read, 8 = the radio mark is not this
  owner's own. The seconds are what is left to take the board back, 0 = not now. An app that does
  not know the marker drops it as a file list it cannot read.
- **The proof.** On a board with an owner the app answers with command 89 and 16 bytes: the
  first half of HMAC-SHA256(key, `proof` + random number). The random number is new at every
  connection.
- **Until then** the board sends nothing but the hello, ignores every other write on both
  characteristics, and counts the phone as not connected (`isConnected()`). A wrong proof, or none
  within 10 s, ends the link.

| Command | Payload | What it does | Taken |
|---|---|---|---|
| 89 | proof, 16 bytes | Lets this phone in. Without a payload: send the hello again | always |
| 90 | key, 16 bytes | Names the owner, or replaces the key, and sets the radio mark to that owner's own | with no owner, after the proof, or while the board can be taken back |
| 91 | – | Removes the owner and the mark | with no owner, or after the proof |
| 92 | mark, 4 bytes | The radio mark of the network the rocket is on. Four zeros: that network has no owner, so take every command | after the proof, on a rocket with an owner |

The board answers each with a new hello, and that is the only answer: an app reads the flags to see
whether a change took. It sends one change at a time and waits for that hello; a second one before
it is refused. A change is written to flash and read back first, and the out computer
refuses one while the rocket may be in flight, like an update. A record that is damaged, or a hash
that cannot be computed, opens the board and never shuts it.

**A lost code: reconnect the battery.** For two minutes after that, and only with the flight
computer off, a board takes command 90 from any phone and lets it in (`OwnerTakeBack.h`). Nothing
else opens before. Only the key and the mark are replaced: settings, calibration, name and flight
logs stay. The window closes when the flight computer is turned on, with the new owner, or after the
two minutes. What opens it:

| Board | Sign of a reconnected battery |
|---|---|
| Tinker Base | A power-on start |
| Beetle that was on | A power-on start. Without a battery the capacitor lasts seconds, and that start leaves the flight computer off |
| Beetle that was off | Two battery readings in a row under 5.5 V, one a second, then one above. The capacitor can keep the out computer awake for minutes, so there may be no start to see (`battery_return_policy.h`) |

**The broadcast says which boards have an owner.** It carries a manufacturer field:
`[company 0xFFFF][version << 4 | flags][label 2]`. Flags: 1 = has an owner, 2 = can be taken back
now. The label is the first two bytes of
HMAC-SHA256(key, `scan`), so a phone can mark its own boards before it connects. An app must not
*filter* by the field, because older firmware has none. `0xFFFF` is the Bluetooth SIG's number for
tests: a released product needs its own.

**A refused pyro test comes back with its reason.** When a board refuses a continuity test
(35) or a test fire (36), it sends four bytes on file ops:
`[0xCE][command][channel][reason]`. The reasons are append-only
(`TR_BLE_To_APP::sendPyroTestRefusal`), and an app that does not know one shows its number.

| Reason | Why nothing was armed or fired | Sent by |
|---|---|---|
| 1 | the Flight Computer's rail is off | Out Computer |
| 2 | the rocket is `INFLIGHT` | Out Computer; Base Station for a frequency scan (below) |
| 3 | the pack is above a 2S pack's voltage (test fire only) | Out Computer |
| 4 | the command waited too long to still be run | Out Computer, Base Station |

**The app hears of a simulation, a ground test or a servo test that was not started.** The Out
Computer sends three bytes on file ops: `[0xD6][start][reason]`
(`TR_BLE_To_APP::sendStartRefusal`). The start is the command that begins the test: 6, 15 or 24,
and 6 for a refused simulation config (5), too. The reasons are the list above, and the Out
Computer sends only 4. The apps show a banner from the tap on, so on this message they take SIM MODE or GROUND
TEST away and say "Simulation not started — the command waited too long". An app that does not
know the start ignores the message.

The Base Station answers a frequency scan (60) it refuses in the same way: `[0xD6][60][2]`, a
rocket is in flight (#2157). Both apps read it: the scan page stops waiting and says that the
base station did not start the scan (`ScanStart.refused`). They also keep Start Scan off while a
rocket the base station hears is in flight (`HeardFlight`), so the frame answers only what the app
could not see, such as a rocket that restarted in flight.

**The app hears that the board switched itself on, and can end the flight it took up again
(#2157).** When a flight never ended cleanly, the Out Computer raises the Flight Computer's rail
at the next battery connect (#1176). Two bits of the Bluetooth key `fs` say so, on a direct link
only:

| Bit of `fs` | Meaning | Until |
|---|---|---|
| 13 (0x2000) | the board switched the Flight Computer on by itself, from the flight token | Power Off, or the Out Computer's next restart |
| 14 (0x4000) | a restored flight is in progress: `INFLIGHT` with `NSF2_REBOOT_RECOVERY` in a fresh frame | the flight ends |

Command 69 ends a restored flight and no other. It is taken over Bluetooth only, and the Flight
Computer decides: it refuses unless it has lain still for 5 s and has seen no sign of a flight
(`RecoveryArmGate::overrideAllowed`). The answers come on file ops as `[0xCF][69][result]`
(`TR_BLE_To_APP::sendRecoveryEndResult`): first whether it was passed on, then, within 5 s, what
came of it.

| Result | Meaning |
|---|---|
| 0 | passed on to the Flight Computer; 3 or 4 follows |
| 1 | not passed on: no fresh frame from the Flight Computer |
| 2 | not passed on: no restored flight is in progress |
| 3 | the Flight Computer ended the flight (`LANDED`) |
| 4 | not ended within 5 s: it refused, or the command did not reach it |

**A pyro test is never run late.** Commands 35 and 36 mean "now", but every stop on their way
can hold one back. The worst was a file download: the Out Computer's loop takes no command
until the last byte is out, so on the bench a command sent into one ran 188 s later, 33 ms
after the file ended (#1145, a config command). For a test fire that is long after the
countdown, perhaps with somebody at the rocket. So each stop refuses one that it has had for
too long (`PyroTestAgePolicy.h`), and nothing keeps it for later:

| Where it waits | What holds it there | Limit | What the app gets |
|---|---|---|---|
| the Bluetooth ring of either board | the loop: a download, a log recovery, a delete | 2 s | reason 4 |
| the Out Computer's queue for the Flight Computer | no poll comes | 2 s for a fire, 5 s for a continuity test, which may wait behind three others | reason 4, unless it was already staged for the Flight Computer, which may have run it |
| the answer staged for the next poll | the Flight Computer itself hung | the same as in the queue: the Out Computer takes the answer back | nothing: the Flight Computer may have read it |
| the same, with the Out Computer's loop busy as well | nobody takes it back | the Flight Computer refuses it when the answers paused for more than 2 s | nothing: the refusal is on the Flight Computer's console |
| the rocket's LoRa inbox | the Out Computer's loop | 2 s since it was last seen empty | nothing: the uplink has no way back |
| the Base Station's uplink queue | a scan, a hopping rocket that is not listening, the region's hourly airtime | 3 s, up to the last transmission | reason 4, unless a transmission went out |

The limits add up when two stops hold the same command. A test fire runs at most about 2 s
after it reached the rocket, and 5 s after it reached a Base Station, while the apps still wait
for the charge. Only a Flight Computer that hangs while the Out Computer is busy adds up to 2 s
more.

In the Base Station's queue a pyro test goes ahead of a log command and of a heartbeat. Every
relayed command goes out 8 times, a hopping rocket takes about two a second, and the apps send
the log command 5 s before a fire and again right before the continuity test that follows it.
In plain order that test was always too old by its turn. Continuity tests of several channels
take turns (`bs_pyro_relay.h`).

The clock starts when a board *receives* the command. What a phone's own Bluetooth stack
holds back is not in it. The Android app therefore drops a pyro command whose turn at the
link comes more than 2 s late. iOS has no way to withdraw a write.

The Out Computer also refuses a servo test (24), a ground test (15) and a simulation (5, 6)
that waited more than 2 s for its loop, and sends the app a 0xD6
([Out Computer](out-computer.md#ble)). The Base Station drops a servo test or a simulation that
waited more than 2 s for its loop, or more than 3 s in an uplink queue that stands still (2 minutes
in one that moves), and sends the app nothing ([Base Station](base-station.md#one-loop-in-order)).
Neither board refuses a stop (7, 16, 25) for its age.

## Adding to the wire

The rule that matters: **the firmware dispatch is the authority, and it is a
first-match chain.**

1. Pick an unused number *in that device's space*. Check the
   [generated reference](generated/protocol-reference.md), not your memory.
2. Add the branch, and **put a comment on it** — that comment becomes the description
   in the generated table, and its absence is reported.
3. For a new FC ↔ OC message type, add it to the registry in
   `tests_cpp/test_rocket_computer_types.cpp` and bump the count. The uniqueness check
   is only as strong as the list it walks; a code missing from the registry is
   unprotected, and the generator flags it.
4. If it carries a struct, add a `static_assert` on its size. That turns a wire-format
   change into a build failure instead of a corrupted log.
5. Regenerate and commit:

```bash
python3 tools/gen_protocol_reference.py
```

### The guards, and what each one misses

| Guard | Catches | Blind to |
|---|---|---|
| [`check_ble_command_ids.py`](../../tools/check_ble_command_ids.py) | duplicate BLE commands within a device | codes on unmerged branches |
| `MessageTypeCodes_AllUnique` gtest | duplicate FC ↔ OC message codes | anything absent from its registry |
| `static_assert(sizeof(...))` | struct size drift | field *reordering* at the same size |
| `gen_protocol_reference.py --check` | documentation drift | nothing about correctness |

The gap worth naming: **none of these see across branches.** Two feature branches can
each assign the same free command number, both pass CI independently, and collide only
once both are merged — at which point the second handler is dead and nothing says so.
If two people are adding commands at once, reserve the numbers before writing the code.

---

## Where to look next

- **[Generated protocol reference](generated/protocol-reference.md)** — every table
- [`RocketComputerTypes.h`](../../tinkerrocket-idf/components/TR_RocketComputerTypes/RocketComputerTypes.h)
  — the shared wire contract, and the only file all four codebases agree on
- [`tools/check_ble_command_ids.py`](../../tools/check_ble_command_ids.py) — the
  duplicate guard, and a readable account of why it exists
- [`tests_cpp/test_rocket_computer_types.cpp`](../../tests_cpp/test_rocket_computer_types.cpp)
  — the message-type registry and the struct-size assertions
