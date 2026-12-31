# Owner code: who may command a board

**Status:** decided 2026-12-28. The firmware (pull requests 1 and 2) is in main. Both apps (3 and 4) are written, in one
pull request. All of it has tests, and nothing was tried on a board; the guides (5) are not written. The plan was written against main at `bf99f46df`, from the code only: no phone, simulator or board was used. Part of issue 2157 (the "Who may command a board" decision). Words follow [the glossary](../glossary.md).

A board that has an owner code answers only to phones and base stations with the same code. The aim is to stop
**accidents** at a shared field: a tap on the wrong row, or a base station that happens to share a network ID. It is not
meant to stop somebody who sets out to take a board over.

## Decisions

Owner, 2026-12-28:

1. **One owner code** for all of an owner's boards, the Tinker Base too. The app makes it at first setup.
2. **Easy to share:** a scan, a message, or eight typed characters. The other phone picks "Just Today" (the default) or
   "Always". Making a new code takes access back.
3. **No code, no connection.** Not even to look, and that includes Power Off.
4. **Code lost for good:** reconnect the battery (on a Tinker Base, switch it off and on), then take the board back in the
   app. Refused while the flight computer is on.
5. **Radio:** a rocket ignores commands that do not carry its owner's mark, four bytes made from the code.
6. **First setup** makes the code without a question. A line on the page says so, and "Show Owner Code" there shows it,
   with "Print" and "Share". "Remove Owner" is there for anyone who does not want it.
7. **Boards that are already set up:** the app asks once, "Protect your boards with an owner code?", and then gives each
   board the code at its next connection. Never without asking: that could shut out a second phone the owner already uses.
8. **A phone the code was shared with** can do everything except make a new code, remove the owner or share the code on.
   The apps enforce this, not the board.

**Nothing about it opens by itself** (user, 2026-12-30: no pop-ups). What nobody tapped for is a line with its buttons on
the front page and at the top of the dashboard: the question of 7, the new code of 6, a code that could not be saved or
was damaged, and a board that turned the phone away ("Enter Code", "Not Now"). The page that a tap opens is over the
others as before: a board in the scan list that needs a code, "Protect", "Make It Mine".

Turned down: Bluetooth pairing with a passkey, look only without the code, a button on the board for a lost code, and a
signature with a counter on radio commands (it stops deliberate copying, which is not the aim).

## Rules the build has to keep

- **Nothing in flight depends on the code.** The check sits where commands come in, on the out computer and the base
  station. The flight computer is never told about it.
- **A board without a code works as it does today**, with old apps and the bench tools too.
- **A fault opens the board, it never shuts it.** A stored code that fails its checksum counts as no code, and the app says so.
- **The code never leaves the two ends.** Not in a flight log, a config readback, a config export or the console.
- **The scan list marks boards, it never hides them.** Finding boards stays on the service UUID alone.
- **Never "lock" on screen.** LOCKED is the pyro state after landing.

## How it works

### The code

- Eight characters from an alphabet without look-alikes (no I, L, O, U), shown as `K7QF-2MRX`: 40 bits.
- The phone turns the code into a 16-byte **key** with PBKDF2-HMAC-SHA256 (fixed salt, 200,000 rounds), once per
  code. The slow step matters: boards broadcast a value made from the key, and 40 bits alone could be searched quickly.
- A board stores the key, never the code. So a board cannot show a lost code.
- Two values come from the key, by HMAC with different labels: a 2-byte **scan label** for Bluetooth and the 4-byte
  **radio mark**. They differ, so listening to Bluetooth does not give away the radio mark.

### Before connecting

The Bluetooth broadcast uses 21 of its 31 bytes (`TR_BLE_To_APP::startAdvertising`). A manufacturer field takes 7 more:

| Bytes | Content |
|---|---|
| 2 | Company number (see *To check first*) |
| 1 | Version, and flags: has an owner; can be taken back now |
| 2 | Scan label |

| The scan sees | The app shows |
|---|---|
| No field | Older firmware: as today |
| Field, no owner | As today, and offers the code after connecting |
| A label the phone has a code for | Under "Yours", or "Shared by …" |
| Any other label | "Needs a code"; a tap asks for one and does not connect |

### Connecting

1. The phone subscribes, as today. The board first sends a **hello**: marker, version, flags, seconds left to take it back,
   and a fresh 16-byte random number. That is 20 bytes, which fits before the phones agree on a larger size.
2. On a board with an owner, the app answers with a **proof**: 16 bytes of HMAC over that number.
3. Right: the link carries on as today. Wrong, or nothing within 10 s: the board drops the link.

Until the proof is right the board sends nothing but the hello, and ignores every write but the proof and, in the window
below, a new owner. Three places cover it, all in `TR_BLE_To_APP`:

- **Writes:** `gatt_svc_access_cb`, for the command and the file-transfer characteristic (updates come in on both).
- **Sends:** `notify_data` and the file-transfer notify. No other call sends to a phone.
- **`isConnected()`** answers true only after the proof, so neither main loop starts its connect work for a stranger. The
  Bluetooth housekeeping inside the component keeps using the raw link state.

That last point also protects updates. The out computer confirms new firmware only once a phone is connected
(`maybeMarkOtaValid`), so an image whose proof is broken is never confirmed and the old one comes back at the next start.
A base station also confirms as soon as it forwards a rocket's packet, with or without a phone
(`base_station/main/main.cpp`). Pull request 1 makes that wait for a phone too.

### New commands

Numbers 89 to 92 and marker `0xD7` are free at `e90daf034`. The component handles these commands itself, like the update
commands 70 to 72, so they join `BLE_TO_APP_CMDS` in `tools/check_ble_command_ids.py`. That check does not read the
component, and does not cover markers: look for a duplicate by hand before use.

| Command | Payload | Accepted |
|---|---|---|
| 89 Proof | 16 bytes | On a board with an owner |
| 90 Set owner | Key, 16 bytes | No owner yet; or after the proof; or in the take-back window |
| 91 Remove owner | – | After the proof |
| 92 Set radio mark | 4 bytes; four zeros for a network whose Tinker Base has no owner | After the proof, on a flight computer board that has an owner |

The board answers each with a new hello, which carries its state. Command 90 crosses the air unencrypted, once per board.
That is accepted: it takes somebody recording at that moment, which is not an accident.

### Taking a board back

The board offers this for two minutes after its battery was reconnected, and only while the flight computer is off.

- **Tinker Base:** a power-on start opens the window. The firmware already reads the reason for each start.
- **Beetle, rocket was on:** the board runs down in seconds. A power-on start leaves the flight computer off, so the
  window opens.
- **Beetle, rocket was off:** the backup capacitor can keep the out computer awake for minutes, so there is no new start to
  see. Instead, two readings in a row without a battery, then one with it, open the window. The out computer already reads
  the battery once a second while the flight computer is off.

The window closes on Power On, on a new owner, or after two minutes. It opens at every battery connection, so an accident
still has to get past "I Lost My Code…" and "Make It Mine". Only the key and the radio mark are replaced: settings,
calibration, name and flight logs stay.

### Radio

- **Base station:** every command leaves through one queue and one `send`. The queue adds the mark after the payload.
  `bs_uplink_queue::kMaxPacket` and `LORA_UPLINK_MAX_PACKET` go from 40 to 44 together, so the longest payload stays 33 bytes.
- **Rocket with a mark:** a command without it is dropped where a wrong network ID is dropped today, before it counts as
  heard, with a log reason of its own. That covers commands to all rockets too, such as channel moves.
- **Rocket without a mark:** as today.
- **Older rocket, newer base station:** works. The rocket reads only the length the header states, so it ignores the extra bytes.
- **Newer rocket with a mark, older base station:** the rocket ignores it. The app has to say "Update the Tinker Base".
- **Telemetry and the name beacon do not change**, so range and update rate stay the same.

**The mark goes with the network.** A rocket obeys the base station whose network it is on. The app sends command 92
together with the network ID, with the mark of that network's owner. This makes a friend's rocket on your Tinker Base work
without a list on either board: it needs one Bluetooth connection to join your network anyway, and it gets your mark then.
Setting a new owner resets the mark to that owner's.

Calculated time on air for a test fire (7 bytes, then 11):

| Setting | Today | With the mark |
|---|---|---|
| SF8, 250 kHz | 40 ms | 45 ms |
| SF10, 250 kHz | 140 ms | 161 ms |
| SF10, 125 kHz | 281 ms | 322 ms |
| SF12, 125 kHz | 1122 ms | 1286 ms |

### In the apps

- **Storage:** codes are kept apart from My Devices, because a phone can hold several (its own and shared ones).
  - iPhone: the Keychain, set to sync, so a new phone has the code when iCloud Keychain is on.
  - Android: ordinary app storage, which the system backup covers. Not storage encrypted with a key held in the phone: that
    key does not move to a new phone, and the code would be lost exactly when it is needed.
- **Settings, "Share Access":** the QR code, the code in text, "Send as a Message…", a page to print for the flight box,
  "New Code…" and "Remove Owner".
- **A message** carries the code in text. A link that opens the app needs two small files on the website. If one is used,
  the code goes after a `#`, so it is never sent to the web server.
- **"Just Today"** ends at midnight on that phone. The board does not know about it.
- **A new code** goes to each board at its next connection. The app keeps the old one until every board has the new one, and
  lists the boards that still wait.
- **"These Are My Boards"**, a third choice when a code is entered (added while building): whoever has only the printed
  page and a new phone is the owner again, and can share the code and make a new one.
- **"Remove Owner" is for all boards.** A single board that is sold goes to its buyer with "Make It Mine".
- **A base station's rocket list** marks a rocket that is not in My Devices (`T10-S1`). The beacon does not say who owns it.

## Order of work

`T10-S1` and `T10-S2` come first. They need no firmware, and boards without a code will always need them.

| # | Pull request | Size | Done when |
|---|---|---|---|
| 1 | Firmware: hello, proof, set and remove owner, broadcast field. One shared component, so both boards get it | L | Host tests cover the rules. A board without a code behaves as before with today's apps |
| 2 | Firmware: radio mark and the take-back window | M | Host tests cover the mark, the queue length and the battery cases. Both board images build |
| – | ~~Bench session 1, with a script instead of an app~~ One bench session after the apps, with them | | Checks 1 to 12 below |
| 3 | iPhone app | L | Checks 7 to 12 |
| 4 | Android app, same rules and words | L | Checks 7 to 12 |
| 5 | Guides: first setup, sharing, the flight-box card, a lost code, a dead phone | S | Read against the finished apps |

- 1 and 2 can land early: nothing changes until an app sets a code.
- 3 and 4 wait until the dashboard branch is in main. Both touch the scan list, first setup and Settings.
- The rules go in pure headers with host tests, like the other policies in `tests_cpp`. `docs/architecture/protocols.md`
  gets the contract in the first pull request.
- Release the Tinker Base image together with the Beetle pair, never after it.

## To check first

These could change the design, so they come before pull request 1 or during it.

1. ~~What the out computer reads as battery voltage on USB alone.~~ Settled in pull request 2 from the Beetle's board file:
   the sensor (`U23`) sits on the battery's own wire, ahead of the pack switch (`U19`), and USB joins behind it. So
   without a battery it reads next to nothing, with USB or without. Bench check 4 confirms it.
2. **How long a Beetle stays awake on its capacitor with the rocket off.** Calculated at 10 to 23 minutes from a guessed
   current, not measured. The design does not depend on the number, only on the voltage reading.
3. **The company number.** `0xFFFF` is reserved for tests and should not ship. A product needs its own from the Bluetooth SIG.
4. ~~Channel hopping.~~ Settled in pull request 2 (`BsUplinkMark` in `test_bs_uplink_txwin.cpp`, calculated). At SF8/250 kHz
   a pyro test to one of three hopping rockets still gets its repeats out in time. At SF10 the mark changes nothing: the gap
   beside a hopping rocket is 125 ms, and a pyro test needs 140 ms already without it. The one thing that got worse is a
   channel move to three rockets in fixed slots: up to 2.0 s instead of 1.4 s, and each rocket hears at least 4 of the 8 repeats.
5. ~~HMAC in the firmware's crypto build.~~ Settled in pull request 1: `OwnerGate.h` makes it from two SHA-256 runs, the
   function that updates already use, so nothing in the crypto build changes.

## Bench checks

No charges fitted, except where a test load is named.

1. A board without a code: today's apps, an update and a file download work as before.
2. A board with a code, an older app: dropped after about 10 s, no command taken, and the owner can connect right after.
3. A wrong code: dropped, with nothing sent but the hello.
4. Take-back with the rocket off, with it on, on USB, and on a Tinker Base. Refused with the flight computer on. Read the
   battery voltage while the battery is out, and time how long it has to be out.
5. Two base stations on one network ID: only the owner's can change the rocket's channel or run a pyro test (test load).
6. Restart the out computer with the flight computer on, and update both ways between old and new firmware.
7. First setup, then a second phone by scan, by message and by typing.
8. "Just Today" over midnight, and a new code with one board switched off.
9. A new phone from a backup, on both systems.
10. The phone dead and the rocket ARMED: Power Off from another phone with the typed code. Time it.
11. A friend's rocket on your Tinker Base, and back on its own.
12. A code on the rocket and an older Tinker Base: the app says to update it.

## What this does not solve

- **`GAP-B3`:** a second phone that has the code can still send an older waiting pyro edit.
- **The rest of `T10-P2`:** two networks can still share an ID and see each other's rockets.
- **The decision on a relayed pyro test to a board that is not in My Devices.** Boards without a code still need it.
- **Signed firmware updates.** An update will need the code like any other command. Signing is a separate question.
