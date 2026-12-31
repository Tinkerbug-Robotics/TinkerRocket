# Glossary

One word and one exact meaning for each idea that reaches a flyer: on a screen
of either app, in the voice, or in a customer guide. Approved by the owner on
2026-12-28 as the glossary decision of the UX review (issue 2157).

**How to use it.** Look the idea up here before writing or changing a string.
If it is missing, add a line here first, in the same pull request. The
"Replaces" column lists the older words; many are still in the apps and the
guides, and are retired as their screens are reworked. This page is the target,
not a description of today's strings.

## The rule for the four safety words

ARMED, SAFE, FIRING and LOCKED name the board's pyro state and nothing else.
They are not used for radio hopping ("Hopping armed", now "Hopping not started"), for a button (the green
SAFE that stops a test countdown becomes STOP), or for settings that are greyed
out ("Locked while the rocket is flying"). Wherever the pyro state is shown,
exactly one of the five lines in the first table shows.

## 1. The board's pyro state

| Word | Exact meaning | Replaces | Where |
|---|---|---|---|
| SAFE | The flight computer is off, so no channel can fire. Said only while live Bluetooth data reports it off, never through a Tinker Base. The battery is still connected. | No word before; the row's "stored"; "Rocket is off" | Pyro card title, rocket row, Power Off result, guides |
| ARMED | The flight computer is on and not LOCKED: it fires its enabled channels by itself once it detects a flight, and a test can fire any channel. Starts at the Power On tap. | No word on the pad before; "arms the pyro channels" | Pyro card title, Power On and Power Off dialogs, guides |
| FIRING | A channel is getting its firing pulse now (about 0.2 s). | "Pyro Channels — ARMED"; "The pyro channels are armed. Disarm them first." | Pyro card, test screen |
| LOCKED | After landing the flight computer fires nothing until it is restarted. It says nothing about a charge that did not fire, so it always shows with the charge words. | "power-cycle to re-arm"; "makes every channel safe"; "post-flight"; "Pyro & Safing" | Pyro card title after landing, refusals, guides |
| NOT KNOWN — treat as armed | No fresh data says which of the four holds. | Blank; "NO DATA" | Wherever the state would show |

## 2. Channels and charges

| Word | Exact meaning | Replaces | Where |
|---|---|---|---|
| enabled | The channel has a trigger in the rocket's settings, so the flight computer fires it in flight. A test can fire a channel that is not enabled. | Disabled, off, "Pyro on / Pyro off" | Settings, tiles, checklist |
| CONT / OPEN / not read | The channel measures a closed circuit / no circuit / has no fresh reading. True only on the flight battery. | NO CONT, NOT TESTED, NO DATA (badge), "Continuity gone" | Tiles, row, checklist |
| FIRED / not fired | The flight computer sent that channel's pulse / the flight ended without it. FIRED is not proof the charge burned. | "did not fire" | Tiles, row |
| Sim | On the tile of a channel that a simulated flight "fired": the flight computer marks it and gives no pulse, so the charge is still live. | FIRED for it | Tiles, row |
| live, treat as live | A charge that can still go off. "Treat as live" when the app cannot tell. | LIVE | Row, pyro card, test results, guides |
| Not Reported | Through a base station: the rocket has not said whether it fired its channels, because its firmware is older or nothing was heard. It never means "not fired". | "Not Sent", which also stands for settings that did not go out | Tiles and row through a base station |
| charge; CH1 to CH4 | Whatever is wired to a pyro channel; "igniter" only for a motor. Channels are written CH1 to CH4. | e-match; Pyro 1, Ch 1, Pyro CH 1 | Everywhere |

## 3. Things

| Word | Exact meaning | Replaces | Where |
|---|---|---|---|
| rocket | The airframe and its settings. | "rocket" for the electronics | Everywhere |
| Beetle; board | The electronics in the rocket. Beetle is the product, "board" the plain noun. | device, unit, computer, "flight computer" for the whole unit | My Devices, guides |
| flight computer | The part of the board that Power On switches: sensors, flight logic and the pyro channels. GNSS and the radio come on with it. | "Rocket power"; "Power on the rocket"; "Power on the board"; FC | Power dialogs, verdict, settings, guides |
| out computer | The part that is on whenever a battery is connected. It runs Bluetooth, the radio and logging. | OC | Firmware update, guides |
| Power On / Power Off | The two buttons that switch the flight computer. Power On makes the board ARMED, Power Off makes it SAFE. | "Rocket power" card | Dashboard, guides |
| battery type: LiPo or Li-ion, LiFePO4 | What the pack is made of, set for the rocket. The board judges its voltage by it. "Pack" is the plain noun in a sentence. | (new) | Settings, verdict, guides |
| Tinker Base; base station | Product name in titles and guides; "base station" in sentences and speech. | Base Stn, Base | Everywhere |
| Tinker Rocket | The app. | TinkerRocket | Titles, guides |

## 4. Links and data

| Word | Exact meaning | Replaces | Where |
|---|---|---|---|
| Bluetooth | The phone's direct connection to a board or a base station. | BLE, Direct BLE, "directly" | Signal bar, row, sentences |
| radio | The long-range link between a rocket and a base station. "LoRa" only where a setting is named, and as the label of the bar on the Signal card and of the health dot (user, 2026-12-28), where there is room for one short word. | via LoRa, VIA LoRa, relay | Row, pyro card, guides |
| connected | This phone has a Bluetooth connection to it. | linked, "Direct" | My Devices, row |
| Lost 8 s / Looking… | The Bluetooth connection to a board dropped by itself, that long ago; the app is trying to connect again. The time is the connection's, the row's age is the data's. | disconnected, link lost, Reconnecting | Row |
| Rocket link lost / Rocket link back | Said by the voice only: no base station hears the rocket over the radio any more / one hears it again. Never of a Bluetooth connection. | (new) | Voice |
| hears | The base station is receiving that rocket's radio packets. | tracked; "follows up to three" | Row, guides |
| followed | The one rocket the base station's radio is pointed at. Commands go only to it. | Follow, Focus, focused, selected, "Current Rocket" in that sense | Row-tap question, pyro test, guides |
| meeting channel | The fixed radio channel where a rocket and a base station find each other before hopping starts. | factory channel | Settings, guides |
| now / 12 s old / lost | Data age: fresh / older / nothing for 60 s. | stale, cached, STALE DATA, Link lost; the row's age word "live" | Row, banners, guides |
| Held | The verdict is frozen because the data is old. On a checklist: the app saw the step good, and cannot look right now. | (kept) | Row, checklist |

## 5. Readiness and flight

| Word | Exact meaning | Replaces | Where |
|---|---|---|---|
| Readiness | The card with a dot for each sensor and subsystem, the checklist, and whether the board has the rocket's settings. A tap on a dot that is not green says why. Whether it can fly, and why not, is in the rocket's row. | Sensor Health | Dashboard |
| Ready to fly / Not ready / Do not fly | Every required check is good, on the pad / something is still coming, weak or up to the flier, starting and calibrating included / a charge may not fire or the flight computer cannot fly the rocket, and waiting will not fix it. After landing the verdict is "Do not fly" too, until a restart. | (kept) | Row |
| Nav | The flight computer's navigation filter: its running estimate of position, speed and attitude. "Navigation filter" in sentences. | EKF | Readiness dot, reasons, guides |
| ON PAD, BOOST, COAST, DESCENT, LANDED (and OFF, STARTING, CALIBRATING) | The phase words on screen. The firmware's READY, PRELAUNCH and INFLIGHT stay in code, logs and files. | PRELAUNCH banner, INFLIGHT, INITIALIZATION, "pad-ready", "READY or PRELAUNCH" | Dashboard, sentences, guides |
| AGL | Height above the pad by barometer, zeroed on the pad. Every height is AGL unless it says otherwise. | Unlabelled "Altitude", "above pad", "up" | Flight card, pyro triggers; guides say "above the pad (AGL)" at first use |
| Charge: OK / Low / Empty / Check Type | The Charge reading for a LiFePO4 pack, which has no percentage: 6.5 V or more / 6.4 to 6.5 V / under 6.4 V / over 7.4 V, so not a LiFePO4 pack. | (new) | Battery card |
| above you | The rocket's height relative to the phone (bearing card only). | Up / Down | Bearing card |
| restart | Power Off, then Power On. | power-cycle, reboot, "off and on" | Verdicts, refusals, guides |
| Preflight | One spelling. | Pre-flight | Checklist |
| GNSS | Satellite positioning, in the apps and the guides. See the exception below. | GPS | Labels, guides |

## 6. Who can connect

Never "lock" or "unlock" here: LOCKED is a pyro state.

| Word | Exact meaning | Replaces | Where |
|---|---|---|---|
| owner code | Eight letters and digits, like K7QF-2MRX. Each of an owner's boards, a Tinker Base too, answers only a phone that has it. One code for all of them. | (new) password, PIN, key | Share Access, guides |
| owner | Whoever's owner code a board has. A board without a code has no owner, and any phone can connect. | (new) | Share Access, sentences |
| Share Access | The page with the owner code to show, send and print, the boards that have it, and the codes this phone was given. | (new) | Settings, My Devices, guides |
| Needs a Code / Yours / Shared by Dana | In the scan list: this phone has no code for that board / it has the user's own / it has one that Dana shared. | (new) | Scan list |
| Just Today / Always / These Are My Boards | How a code that is entered is kept: until midnight / until it is removed / as the user's own, from another phone or the printed page. | (new) | Entering a code |
| New Code… | Makes another owner code. A board takes it at its next connection, and phones with the old one can then no longer connect to it. | (new) reset, revoke | Share Access |
| Remove Owner… | Takes the owner code off all the user's boards, each at its next connection. | (new) | Share Access |
| I Lost My Code… / Make It Mine | The way back without the code: for two minutes after its battery was reconnected, a board takes a new owner. | (new) factory reset | Entering a code, guides |

## One exception

The website's front page says "GPS" on purpose. GNSS is the correct term and
the guides use it, but many people know GNSS as GPS, so that page is
hand-picked for this one term. Leave it, and do not list it as a conflict.

## Rulings behind the words

The owner chose between options on six points. The losing options are listed
so they are not proposed again.

1. **ARMED starts at the Power On tap**, not when start-up finishes: the
   firmware's test-fire check does not refuse during start-up. Avoiding the
   word altogether was also turned down.
2. **SAFE is the pyro word and OFF stays the power word** ("Flight computer
   off, pyro SAFE"). OFF with no safety claim was turned down.
3. **LOCKED always shows after landing**, next to the charge words. Showing it
   only when every charge fired was turned down: the lock would have no name.
4. **"Flight computer" is what Power On switches.** "Rocket power" was turned
   down, so the whole unit is never called a flight computer ("New Flight
   Computer" in My Devices becomes "New Beetle").
5. **"Nav" on the Readiness dot**, not EKF. The GNSS page's "Navigation
   Filter" is a different filter and becomes "Raw-GNSS filter".
6. **The row's age word is "now"**, so that "live" is kept for charges.

## What SAFE and LOCKED can and cannot promise

These limits go in the guides, not on a tile. They were read from the code at
`a95f325da`; nothing here was tried on a board.

- On the pad the firing circuit is open. One switch shared by all four channels
  closes only for each pulse, and only while both processors agree
  (`tinkerrocket-idf/projects/out_computer/main/arm_consent_policy.h`). ARMED
  therefore means "will fire by itself when its trigger comes", never "the
  charges are energised".
- SAFE is what the out computer reports about the switch it commands. It is not
  a measurement of the supply.
- With the flight computer off the rocket's radio is silent, so through a
  Tinker Base "off" looks the same as out of range or a flat battery. Through a
  Tinker Base the app can know ARMED and LOCKED, never SAFE.
- Through a Tinker Base "FIRED" is the rocket's own report. "Not Fired" needs a
  report that the rocket sent after the landing; without one the app says that
  nobody can tell.
- A board accepts one phone at a time. While this phone is connected no other
  phone can tap Power On. Once it disconnects, any phone in range can.
- LOCKED starts when the flight computer calls LANDED: about 30 s after the
  rocket comes to rest when apogee was detected, otherwise at the 10 minute
  flight timeout, which can stretch to 30
  (`tinkerrocket-idf/projects/flight_computer/main/flight_timeout_policy.h`).
  Until then a rocket lying on the ground is still ARMED.
- A restart ends LOCKED and the board is ARMED again, with any charge that did
  not fire still wired in.
- FIRED is set when the flight computer has run the pulse. It does not prove
  that current reached the charge.
