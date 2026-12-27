# App bench checks

App fixes that merged without a check on a phone and a board. Run each the next time its setup (two rockets, a base station, a dead network, a fresh install) is at hand.

The first ten came from #1211, the firmware bench-validation backlog, closed on 2026-12-02. The full procedure for each is in #1211 under the item number given.

- [ ] **Fleet focus survives a bounce, and heals a dead pin** (#1040 #1052 #1042). #1211 item 63.
- [ ] **The predictor no longer freezes the link** (#1044 #1051 #1056). #1211 item 64.
- [ ] **Sim banner, Ground Test, and the flight delete** (#1061 #1084 #1080). #1211 item 65.
- [ ] **A failed OTA says why** (#1063). #1211 item 66.
- [ ] **Offline region matches what was fetched** (#1045). #1211 item 67.
- [ ] **Provisioning** (#1057). #1211 item 68.
- [ ] **Map** (#1068). #1211 item 69.
- [ ] **iOS background survival**. #1211 item 70.
- [ ] **Checkpoint B on the Galaxy A15 5G** (#624). #1211 item 71.
- [ ] **Shadow-phone field outing** (#624). #1211 item 72.

Later ones, with their own steps:

- [ ] **Boards and rockets**: what a board is sent when it is put in a rocket, the update from an older build, a pulled battery, an erased flight computer. Nine steps, no live charge. [`rockets-and-devices.md`, Bench checks](rockets-and-devices.md#bench-checks-none-run-yet).
- [ ] **A pyro test never runs late**: refused by the rocket after a file download, and FIRE grey in the app during one. The same run checks that a servo test, a ground test and a simulation are refused then, too, and that the app says so. By hand after that: through the base station, a channel with nothing plugged in is never called "charge fired". No live charge. [`pyro_test_never_late.txt`](../../tests/bench/pyro_test_never_late.txt).
- [ ] **A servo test through a base station follows the slider**. Drag a slider quickly to 10°: the fins end at 10°, and closing the page ends the test within a second or two. Then start a frequency scan, move a slider once right away and wait: the fins do not move, also not after the scan, and the base station's console says `cmd=24 ... dropped: it waited too long`. The app does not say so. Do the same with Launch Simulation: no simulated flight starts. No live charge. [Base Station](../architecture/base-station.md#one-loop-in-order).
- [ ] **No copies of saved flights stay in the iPhone's temporary folder**. On an iPhone that has downloaded flights with an older build, list the app's `tmp` and `Documents` before the update and a minute after its first start: copies of saved flights are gone from `tmp`, files that match no saved one are still there, and `Documents` is as before. Then share a flight by AirDrop, by Mail and by Save to Files, and each time all its files arrive whole. No board needed. [iOS App](../architecture/ios-app.md#flight-logs).
- [ ] **A rocket with no drogue, and the board's axes under IMU Mounting** (2026-12-27). Seen in the iOS simulator only. On an iPhone and a Pixel: on a rocket's page turn Drogue off, and Recovery shows Apogee, Drogue and one Descent Rate; Drift Prediction and Reverse Drift Cast ask for that one rate; Drogue back on brings the two rates and Main Deploy back with their old values. With a board connected, Rocket Settings, IMU Mounting, Manual shows the board's axes picture above Nose axis (the dev app: for a Beetle only).
- [ ] **The LoRa Region list, and the limits of the region in use** (2026-12-27). Seen in the iOS simulator only, never on Android. With a board connected and sending, open Settings, LoRa Region. On an iPhone, Region opens a page: scroll to Thailand, wait five seconds, and the list has not moved; pick a region, the row shows it, then pick Automatic again. On a Pixel the Region dropdown scrolls to Thailand and stays there. On both, the rows under "In use" are that region's limits (in the United States: Band 902–928 MHz, Bandwidth up to 500 kHz, Power on one channel up to -4 dBm and hopping up to 30 dBm), and no row says which fix or phone set the region.

## Three rockets, one base station, on Android (#1676)

#1676 closed on 2026-12-23 with its nine pieces merged (#1969, #1970, #1971, #1972, #1973) and this run still owed. Each piece has unit tests, and most were shown on a Pixel 8 in demo mode. None has been checked against real boards.

Setup: one base station and two or three rockets on one network, with Board IDs 1, 2 and 3, and a Pixel and an iPhone running the apps from the same commit of main. No e-matches or charges on any pyro channel. The phones take turns on the base station. iOS holds a board's link in the background, so force-quit the iOS app before each Android turn. Do each step on the Pixel, then on the iPhone, and compare. `three-rocket-bench.md` covers the firmware side of the same setup.

- [ ] **Item 1: a rocket that flew keeps the screen.** Needs a real flight, because a simulated one does not count as flown in either app. The base station follows a rocket that flies, lands and goes quiet while another sits on the pad. Past the 15 s heal the screen stays on the flown rocket, lost with its last fix. Follow on the pad rocket still moves it. A bench shows only the other half: a followed rocket that never flew and goes quiet hands the screen to one still on the air (the first check above).
- [ ] **Item 2: setup suggests a free radio ID.** Connect a rocket board the phone has not set up, whose own ID another board on the network holds or another rocket on the air transmits under. The setup dialog opens on the lowest free ID. An ID typed over a taken one shows "Another board on this network uses ID N".
- [ ] **Item 3: "Same Board ID as …" in My Devices.** Put two set-up boards on one radio ID. Each row names the other in red. IDs 1 and 4, which only ask for the same transmit slot, get no badge. Put the IDs back afterward.
- [ ] **Item 4: a map pin per rocket.** Needs a fix on each rocket, so a view of the sky. The Map tab shows one named pin for each rocket on the dashboard, the followed one red. Follow on another rocket moves the red pin, and hiding a rocket removes its pin. Android labels every pin; iOS names a pin when it is tapped.
- [ ] **Item 5: what a relayed board runs.** After a rocket has been on Bluetooth once with the phone, its relayed section header reads like "Current Rocket: Atlas" and "Board V9 · fw ab12cd34". A rocket the phone has never had on Bluetooth shows neither line. With boards on different commits, one orange "Firmware differs — …" line sits under the base-station strip.
- [ ] **Item 6: a relayed board's pyro cards show its own settings.** Over Bluetooth, give one rocket trigger settings the others do not have. Followed through the base station, its pyro tiles show those settings. Follow another rocket and the tiles show that one's. A rocket never on Bluetooth with the phone reads "Trigger unknown", with the line that says to connect to it over Bluetooth once.
- [ ] **Item 7: the Transmit Slots switch.** In base-station Settings on a fixed channel at SF8 (hopping is the default), the switch sits under Link Mode. Off: the rockets log `[SLOT] release`. On again: they lock within about 10 s. The switch holds its position after the base station's readback.
- [ ] **Item 8: one CSV per rocket.** Download a base-station log that holds two or more rockets. Saved Flights lists a "… · Rocket N" row for each under the log. Deleting one rocket's row keeps the log, and deleting the log takes its rockets' CSVs. The Pixel's CSVs match the iPhone's byte for byte.
- [ ] **Item 9: "+ Add" in the units bar.** With the base station connected, Add opens Add Device with the base station ticked. Picking a rocket connects it beside the base station, and the dashboard stays on the board it was showing.

## A relayed board is found by its hardware ID (2026-12-25)

The name beacon carries the board's hardware ID, the base station relays it as `"rui"`, and both apps find the board in My Devices by it (`rockets-and-devices.md`, "The board the base station names"). The beacon builder and reader, the base station's three states, the frame packer and both apps' lookups have unit tests, and both firmware images compile. Nothing has been flashed or checked on a board or a phone.

Setup: one base station and two flight computers with this firmware, and a Pixel and an iPhone running the apps from the same commit. Set both boards up with Skip, so both are "TinkerRocket" on network 0, Board ID 1, and put each in a rocket of its own with at least one auto step on its checklist. Console on the base station for the first two steps. Do the app steps on each phone, the other app force-quit.

- [ ] **The beacon names the board.** One board on. The base station logs `[RX] Beacon: rid=1 is board <8 hex digits>`, and the digits are the Hardware ID on that board's page in My Devices. The name in `[RX] Beacon: rid=1 name=…` is the one it showed before this firmware.
- [ ] **An older base station still reads the name.** The same board beside a base station flashed from main before this change: the name is shown as before, and the app works by Board ID and name.
- [ ] **Two boards with one name, one at a time.** Connect the phone to the base station. With the first board on, the header says "Current Rocket:" and its rocket, the "Preflight n/m" line opens that rocket's checklist and its auto steps tick. Switch it off and the second on: within a few seconds both are the second rocket's, and for the seconds between the slot reads "The base station hasn't said yet which of your boards with board ID 1 this is…". No tick lands on the rocket that is off.
- [ ] **Both on.** Within a few seconds the base station logs the duplicate flag for Board ID 1, and both checklists read "Auto steps are paused over the base station: two boards may be using board ID 1…". Before this the pair was flagged only by sequence gaps, since the names never differed.
- [ ] **A board the phone does not have.** Forget one board in My Devices on one phone and leave the other board off. With the forgotten board on the air, the slot under the base station reads "The base station is hearing a board with board ID 1 that is not in My Devices, so no checklist is read…", and the other rocket's checklist shows the same sentence in its header.
- [ ] **A board renumbered from the other phone.** From the second phone, give one board Board ID 4 over Bluetooth. On the first phone, through the base station and without connecting to that board, follow Board ID 4: the "Current Rocket" line and the checklist are still that board's rocket's.
- [ ] **A slot-locked board still beacons.** Fixed channel at SF8 with Transmit Slots on: after a restart of the base station the `is board` line appears again within a few seconds (the beacon is 6 bytes longer and must still end inside the board's slot).

## A checklist for each board in a rocket (2026-12-25)

Each board has its own list, and the dashboard shows a line for every board it hears (`rockets-and-devices.md`, "A list per board"). The rules and the screens have tests in both apps. Nothing has been checked on a board or a phone.

Setup: one base station and two flight computers on its network with different Board IDs, both in one rocket in My Devices, with at least "Logging active" and one hand step on each list. Use an iPhone and a Pixel that had the app from before this change, with a checklist on that rocket. Do the steps on each phone, the other app force-quit.

- [ ] **Today's list is handed over.** Open the new app with nothing connected. The rocket's page has a row for each board, both with the steps the rocket's list had, and the hand ticks are on both.
- [ ] **Both lines through the base station.** Connect the phone to the base station alone, both boards on. The card at the top of the dashboard has a line for each board. Start logging on one: only that board's line goes up, also while the base station follows the other one.
- [ ] **One board off.** Switch one board off. Within a few seconds its open list says that it is waiting for telemetry or not connected, its ticks stay, and the other list goes on ticking.
- [ ] **Continuity waits for the battery.** A direct link to a board on USB alone, one pyro channel enabled, nothing wired to it: "Pyro continuity good" reads "Needs the flight battery (7.0 V or more)" and has no tick. On the flight battery with a dummy load on the channel it ticks. Back on USB the tick stays.

## Pyro test-fire video on Android (#1673)

#1673 closed on 2026-12-23 with its camera work merged (#1968), its logging rule shipped earlier (#1674), and this run still owed. The clip's rules have unit tests in `PyroTestFireTest`. The screen was shown on a Pixel 8 in demo mode: camera access refused, a full run at 240 fps, SAFE in the countdown, and closing the screen while it recorded. No clip has been recorded of a real board firing a channel.

Setup: a Pixel running the Android app from main, propped so its back camera sees the load, and one rocket, powered on. The second step adds a base station on the rocket's network. Put a dummy load on the channel under test, never a live charge or an igniter. An LED with a series resistor, as in `v5-board-bring-up.md`, lights at the fire, which gives the clip something to show. A Beetle needs a 2S pack, because its out computer refuses fire tests above 9.0 V. Allow camera access when the screen asks for it.

- [ ] **Direct link.** Connect the Pixel to the rocket over Bluetooth. In Settings, tap Test Pyro Channel for the loaded channel. The camera's picture sits behind the screen, whose top bar reads like "Pyro CH 1", with a line like "Video: 240 fps slow motion" (a Pixel 8; a phone with no high-speed mode shows "Video: 30 fps" or its own best rate). Tap FIRE. At 5 on the countdown REC appears, with LOGGING beside it if the rocket was not logging already. REC stays through FIRE SENT and its 5 s count. The done screen says "Fire command sent" and "Video saved", with the file's name under it. The clip is in `Movies/TinkerRocket`, named `TinkerRocket_pyro_CH<N>_<time>.mp4`. It runs from five seconds before the fire to five after, plays back slowed on a Pixel 8, and shows the load at the fire. If the test started the rocket's logging, the rocket has stopped logging.
- [ ] **Stand-back over LoRa.** Disconnect from the rocket and connect the Pixel to the base station, with the rocket followed. Tap the loaded channel's pyro tile on the dashboard. The screen opens with "VIA LoRa" beside the channel. Tap FIRE. REC and LOGGING behave as on the direct link. After the 5 s count the done screen shows "Re-testing continuity…", then the verdict. A dummy load survives the fire, so a channel that read as present before it gets "CONTINUITY STILL PRESENT — charge may not have fired. Treat it as LIVE." "Video saved" names a second clip in `Movies/TinkerRocket`, and it shows the load at the fire.
