# Tinker-Beetle

> **Tinker-Beetle** is the product name, from 2026-09-24, of the board this
> repo called `rocket-computer-mini`. The old name stays below wherever it is
> history: the fab tags (`rocket-computer-mini-v1.0.1`), and comparisons with
> `rocket-computer`, which is now the [Tinker-Mantis](../tinker-mantis/). The
> firmware builds it with `-DTR_BOARD_M2=1`; `M1` was the V1, whose build is
> retired.
>
> The current board is the **V3** (ordered 2026-12-11). Its first power-up:
> [`first-article-bringup.md`](first-article-bringup.md). The design files here are the
> **V4**, in work since 2026-12-26 (*Status* below).

A reduced-capability flight computer. The design starts from a copy of
[`rocket-computer/`](../tinker-mantis/) (since renamed `tinker-mantis/`) as it
stood at the fork point, and
diverges from there by **removing** capability rather than adding it.

## This is a fork, not a variant

There is **no ongoing relationship** between the two boards. `rocket-computer-mini`
is not a derived revision, a build option, or a stripped configuration of
`rocket-computer` — nothing is shared, nothing tracks upstream, and a change to
one is never expected to propagate to the other. The starting geometry and
schematic were simply a convenient place to begin.

Treat anything inherited as a first draft to be justified on its own terms, not
as a decision already made.

## Two processors again — an Out Computer and a Flight Computer

The board arrived from the fork carrying `rocket-computer`'s ESP32-P4 and
ESP32-S3. The P4 was removed entirely, leaving the S3 alone for a while; a
**second ESP32-S3RH2 has since been added back** as the flight computer, and the
two-processor split is once more the one `rocket-computer` uses — with an S3 on
both ends instead of an S3 and a P4.

| | at fork | S3 alone | second S3 (2026-08-22) | V1 as fabbed / main (2026-09-12) |
|---|---|---|---|---|
| Parts | 255 | 156 | 196 | **229** |
| Nets | 234 | 139 | 200 | **238** |
| Sheets | 5 | 4 | 5 | **5** |

*Parts and nets are netlist component and net counts; the 229 includes the four
fiducials and four mounting holes, so 221 parts are fitted. The "S3 alone" column
supersedes an earlier 190/191 in this table, which was measured before the
expansion header, camera, servo and piezo came out; the last column is the board
after the arm and hold-up reworks, the 2026-09-03 pin swap and the V1 fab gate.*

### Who owns what

| | Out Computer `U15` | Flight Computer `U32` |
|---|---|---|
| Sheet | [`esp32s3_mcu.kicad_sch`](esp32s3_mcu.kicad_sch) | [`fc_esp32s3.kicad_sch`](fc_esp32s3.kicad_sch) |
| Rail | `+3V3` — always on | `V_MCU_SWTCH` — **starts off** |
| Radio | 2.4 GHz chip antenna `U14` (Molex 47948-0001), 900 MHz LoRa `U16` | none |
| Memory | NAND `U11`; 4 MB flash + 2 MB PSRAM in the MCU package | 4 MB flash + 2 MB PSRAM in the MCU package |
| Sensors | pack monitor only, on `SEN_SC*` (`+3V3`) | IMU, baro, GNSS **and magnetometer** |
| Pyro | arm consent (`OC_ARM_EN`) | all four channels and the arm request (`FC_ARM`) |
| USB | `OC_D±` | `FC_D±` |

The flight computer is a copy of the out-computer sheet with the chip antenna,
its matching network and the NAND removed; everything else — the MCU, the 40 MHz
crystal, the boot button, the strapping network and the
full decoupling set — is duplicated. Its parts occupy a deliberate `C110`/`R110`
block so the sheet is identifiable at a glance in the BOM.

**V2 moves both boot flashes into the processor package.** `U15` and `U32` are
ESP32-S3FH4R2: V1's die, QFN-56 and pinout, with 4 MB of quad flash and the same
2 MB of quad PSRAM inside. The W25Q128JVYIQ boot flashes (`U13`, `U33`) and their
100 nF caps (`C26`, `C115`) are gone. Pads 30–35 (SPIHD, SPIWP, SPICS0, SPICLK,
SPIQ, SPID) now run to the in-package flash and carry no-connect flags; pad 28
(SPICS1, GPIO26) is still the PSRAM select. VDD_SPI stays at 3.3 V (GPIO45 low at
reset) on `C27`/`C116`. The PSRAM is why the cheaper ESP32-S3FN8 (8 MB flash, no
PSRAM) was not used: the flight computer's raw-GNSS filter keeps about 219 KB in
it with about 38 KB of internal RAM left, and the out computer's log ring is
512 KB there. Firmware: the M1 partition tables end at 6.1–6.3 MB, so a V2 build
needs a 4 MB table (two OTA slots of about 1.9 MB; the images are 0.78 and
0.85 MB) and a 4 MB flash declaration, written once over USB.

**V2 drops the flight computer's 32.768 kHz crystal** (`Y3` and its load caps
`C110`/`C111`). The flight-computer firmware never selects it: neither
`sdkconfig.defaults` nor the `m1` overlay sets `CONFIG_RTC_CLK_SRC_EXT_CRYS`, so
the RTC runs on the internal RC, which is fine for a processor that never light
sleeps. `XTAL_32K_P`/`XTAL_32K_N` (GPIO15/16) are bare pads now. If FC light sleep
is ever wanted, the crystal comes back first. The out computer keeps its crystal
(`Y1`), which clocks its RTC and the BLE low-power clock.

**V2 goes back to the Molex 47948-0001 BLE antenna** (`U14`, `0479480001`),
the part the V9 rocket computer used, in place of V1's Abracon AANI-CH-0070. It
is an on-ground antenna (Molex: "Ground Clearance: None needed"), so the AANI's
all-layer keep-out is gone and the ground pours run under it. It sits on the
right edge where the AANI was, its body 0.45 mm from the edge, with fixing pad 3
and feed pad 4 on the edge side and the feed toward the radio, as on the V9.
Fixing pads 1-3 are left unconnected. The match is Molex's L network on the
existing pi footprints: `L1` 4.3 nH (`LQW15AN4N3C00D`, the V9's part) to ground,
and `C12` still DNP as the antenna-side tuning slot. The series position that was
`C7` (5.1 pF) held `R148`, a 0 Ω link, until 2026-12-01; now the feed track runs
straight from `U14` to the via that takes `LNA_IN` to `U15`, with `L1` on that via.
Molex's reference is a 100 x 40 mm two-layer
board with the antenna at a corner, so check the match with a VNA on the first
article.

**V2 replaces the LC86G with the PX100 receiver and its own L1/L5 front end**
(2026-11-16), on a new sheet, [`gnss.kicad_sch`](gnss.kicad_sch) ("GNSS"). `U5` is
now SkyTraq's PX100-5C-01A, and the RF page of the PX100 carrier
([`../gnss-px100-18mm-hv/`](../gnss-px100-18mm-hv/), V2) comes across nearly
whole: a Taoglas GVLB258.A passive stacked patch (`AE1`, 25 x 25 x 8.12 mm, wider
than the 22.55 mm board) -> ESD clamp `D5` -> `C7` (the series part of a pi match;
its shunt positions `C157` at the patch pin and `C158` on the diplexer side were
added 2026-11-20 and stay unfitted until the patch is tuned on this board) -> the
Bourns FDP2009N122157H4 diplexer (`FL1`) -> one LNA per band (`U12` AT2659S on L1; `U13` on L5, since
2026-11-20 a Zhongkewei ATR2652S on the same SOT-23-6 footprint with pin 5, its enable, on `V_LNA`,
behind a 915 MHz trap, `L14` + `C159` to ground with `C160` across, for the board's own LoRa
transmitter, which the diplexer's low-band port passes) -> the band SAWs (`FL2` B39162B9621P810; `FL3` AFII-SW-0074-Q from V4, ABSTS5A2-210M011M on the V3) -> SkyTraq's L-matches ->
the PX100, with its 26 MHz TCXO (`Y3`), 32.768 kHz crystal (`Y5`), DC/DC parts
and decoupling, under a two-piece shield: the Leader Tech SMS-202-F frame (`SH1`), reflowed with the back, and its
snap-on SMS-202-C cover (`SH2`), fitted by hand once AE1's pin is soldered and the front end tuned; it comes off for
rework. Until 2026-12-02 the pair was Laird's BMI-S-202-F and -C on the same land. Leader Tech's costs about 35% less
per board at reel quantities (DigiKey, 700-1,400 boards), and its drawing gives the frame's window, which Laird's does not.
Left off from the carrier: its supply (LDO, header, ferrites; the receiver runs
from `V_MCU_SWTCH`, as the LC86G did), the antenna-bias network and jumper (the
patch is passive, so ANT_BIAS, pin 9, is open), the active-antenna bypass
resistors, its PPS LED (`R66`/`D7` stay on `PPS`), and every test pad. `TP1` (RSTN)
and `TP2` (BOOT_SEL) were kept at first; the V3 has neither, and carries `SW4`
(`PX` on the silk) from BOOT_SEL to ground instead.
The V3 carries `J9` (2026-11-20), three pogo landing pads 2.54 mm apart for GND, the PX100's TXD and its RXD,
so a USB-UART bridge can reach the receiver with the shield on. It also carries `R149` (1 k, 2026-11-21) between
the flight computer (`U32` GPIO40) and RXD, so a bridge on pad 3 wins with the flight computer running.
The V4 has neither (2026-12-26; the owner does not need the direct link to the PX100). `GNSS_RX` runs from `U32`
straight to PX100 pin 18 and the pull-up `R20` again, and the sheet-local net `RXD1` is gone.
The LC86G's 100 nF and 10 nF (`C38`, `C39`) went with it; `C37` (22 uF) stays
as the rail's bulk. `GNSS_RX`, `GNSS_TX`, `PPS` and their flight-computer pins
are unchanged. The unwired PX1105R (`U12`) and GVLB208.A (`AE1`) placeholders
are gone too, and their designators now name the new parts. On the board the
59 new footprints are parked right of the outline for placement; the old
GNSS_RX/GNSS_TX vias and track ends where the LC86G sat are left for the
reroute. An `RF` net class (0.18 mm on a 0.20 mm gap: 50 ohm coplanar over In1,
scaled from the carrier's 0.16 mm; confirm in JLC's calculator) covers the RF
nets, with the carrier's 0.15 mm fan-out allowance inside `U5`'s courtyard
([`tinker-beetle.kicad_dru`](tinker-beetle.kicad_dru)). Taoglas tunes the
GVLB258.A on a 70 x 70 mm ground plane, so check it on the rig. The PX100 talks
SkyTraq binary, like the PX1105R, and the M2 flight computer image drives it. Not yet updated
for the swap: the receiver's current in `power-budget.md`, which is still the LC86G's.

**C130 now stands upright** (2026-11-25, owner call; production review item 4). The can stands
on its own two holes, 2.0 mm over the parts round them, in a printed TPU support staked with RTV
to the board and the can. It no longer lies on the shield, so the shield cover comes off with C130
fitted. The footprint, its holes and its courtyard are unchanged; only the board's C130 3D model
now shows the can standing in its support. Print file, fit check and fitting steps:
[`c130-support/`](c130-support/README.md). The paragraph below is the 2026-11-16 history.

**V2 takes the Tinker-Mantis's supercap, still lying down** (2026-11-16, owner
call). `C130` is now the CDA (Zhifengwei) CXHP2R7205R-TW, 2.0 F, 2.7 V, 8 x 12 mm
(up to 9 x 13.5) on a 3.5 mm pitch, in place of V1's Eaton HV1020-2R7505-R
(5 F, 10 x 20 mm). The Mantis stands it; here it lies on its side, on the new
footprint `Supercap_Radial_D8.0mm_L12.0mm_P3.50mm_Horizontal` (leg-only
courtyard, like the 10 mm one, but with the lead bend mirrored: the can lies on
the +X side of the pads). On the board it points up the board as V1's did,
with its + leg (`V_SCAP`) on the right, nearer `U47`; turning the 10 mm
footprint round would have put + on the left. As placed it lies over the GNSS
shield (`SH1`), which is also on the back. The charge settings are the Mantis's
already (`R135` 6.65 k, `R136` 22.1 k, a 22 k part since 2026-11-30), so only the hold time changes: about
8.5 s at 190 mA and 5 s at 300 mA, against 21 s and 13.6 s, and it charges in
about 50 s instead of two minutes. The cell's 280 mOhm DC resistance (the HV1020
is about 40) trims the high-current end.

### The flight computer starts off, and holds itself on

This is `rocket-computer`'s arrangement, reproduced part for part, except that
V2 builds the OR from two `BAT54XV2T1G` Schottkys (`D12`, `D9`) instead of the
dual `BAV170M`. The BAV170M is out of stock at LCSC and discontinued at DigiKey,
and the BAT54XV2T1G is already on the board as the pyro continuity clamp:

```
FC_EN_OC  (OC GPIO48) ──>|─┐  D12
                          ├── POWER_SWITCH ──> U30 EN/UVLO ──> V_MCU_SWTCH
FC_EN_HOLD (FC GPIO17) ─>|─┘  D9      │  │
                   BAT54XV2T1G x2     │  └── C105 10 uF   (rides out a drop-out)
                                      └───── R84 100 k    (holds the rail off)
```

At power-on `R84` holds `U30` off, so `V_MCU_SWTCH` — and with it the flight
computer, the sensors, the GNSS receiver, the radio and the NAND — is dead. The
out computer boots on the always-on `+3V3` rail and raises `FC_EN_OC` to start
the flight computer, which then asserts `FC_EN_HOLD` to hold its own rail up.
**An out-computer reboot in flight can no longer power the flight computer
down**, which is the whole point of the diode-OR.

### The hold has to survive the flight computer's own crash

`rocket-computer` closed #825/#848 in firmware (PR #859): the flight computer
drives its hold pin HIGH **and calls `gpio_hold_en`**, so the pad stays latched
through the FC's own panic/WDT/SW resets. That is what makes the latch a real
in-flight guarantee rather than a race against the `R84`/`C105` decay — without
it, an FC crash mid-flight drops the rail and takes all four pyro channels with
it, ballistic.

**That mechanism ports to this board, and the pin was chosen for it.** On the
ESP32-S3 `gpio_hold_en()` only reaches the RTC-domain latch for RTC-capable
pads; ESP-IDF dispatches to `rtc_gpio_hold_en()` when `rtc_gpio_is_valid_gpio()`
passes, and falls back to the digital hold — which is **deep-sleep only** —
otherwise. The S3 has `SOC_RTCIO_PIN_COUNT = 22`, covering **GPIO0–GPIO21**, and
`RTCIO_GPIO17_CHANNEL` exists. So `FC_EN_HOLD` on GPIO17 latches exactly the way
`P4_EN_HOLD` does on the P4's GPIO5.

> **Constraint for whoever writes the flight-computer board header: the hold pin
> must stay inside GPIO0–GPIO21.** Move it to GPIO26 or above and
> `gpio_hold_en()` silently degrades to a deep-sleep-only hold — the call still
> returns `ESP_OK`, the latch still looks asserted, and it evaporates on the
> first panic reset. That reintroduces #825 with no error to notice it by.

The decay window: `R84` 100 k and `C105` 10 µF give roughly **1.0 s**, not the
1.4 s this section used to state. With `tau` = 100 k x 10 µF = 1.0 s, a node
starting at 3.3 V less a `BAT54XV2T1G` drop (~0.19 V at the 28 µA `R84` pulls;
0.22 V typ at 0.1 mA) and `U30`'s `V_ENF` of 1.13 V, the window is
`1.0 s x ln(3.1 / 1.13)` = 1.0 s. With V1's `BAV170M` (~0.4 V drop) it was
`ln(2.9 / 1.13)` = 0.94 s. The old figure reproduces only as
`ln(3.3 / 0.8)` — dropping the diode drop *and* using a 0.8 V threshold. `C105`
is an 0402 6.3 V X5R biased at ~3 V, where a ~50% DC-bias loss is typical, so
the window in practice is nearer **0.5 s**. The Schottkys' reverse leakage
(0.3 µA typ, 2 µA max at 25 V, more when hot) drains the node alongside `R84`'s
28 µA. That shortens the window a little when hot, and only this ground-side
window, which is not load-bearing in flight (below).

Note the decay is on the *enable* node, not on `V_MCU_SWTCH` — `U30` is a load
switch, so its output stays at full rail until the enable crosses the threshold
and then collapses. The flight computer is fully powered for the whole window,
with no brownout race on the way down.

**The window is not load-bearing in flight.** Once `pwrHoldAssert()` has run,
`GPIO17` drives the enable through `D9` itself and nothing is decaying; an out-
computer reset is covered with zero gap, which is the whole point of #825. The
window only applies on the ground, before launch detect, where the out computer
alone drives the enable — and there a dropped rail is the *designed* behaviour,
because a flight computer that cannot be powered off on the pad is an operator
trap. #1270 weighed growing `C105` and closed without a part change for exactly
this reason.

One difference from `rocket-computer`, and it favours this board: there the
radio has its own switch, so a flight-computer hold does not keep it alive.
Here the radio and the GNSS receiver both ride `V_MCU_SWTCH`, so a held rail
keeps telemetry *and* position up — which is what the downed-rocket tracker mode
behind that firmware actually wants.

`FC_EN_HOLD` sits on **GPIO17, not GPIO3**. GPIO3 is where `POWER_SWITCH` lived
on the single-MCU board and is where a copy of that sheet would have left it —
but GPIO3 is a strapping pin, and inserting `D9` puts a diode between it and
`R84`, so it would have booted floating. GPIO17 is unconditionally free. The
move also decouples the latch from boot configuration: `gpio_hold_en` on GPIO3
would have held a *strapping* pin HIGH through every in-flight reset. The same
problem in reverse is why `R34` (100 k) pulls `ESP_I2S_SD` down on the out
computer: that net is GPIO3 *there*, driven by a flight computer that is
unpowered while the out computer boots.

**The flight computer's GPIO3 did not stay bare, and this file said it had
until 2026-08-30.** The supercap hold-up rework landed `VBUCK_OK` on it, through
the `R137` 49.9 k / `R138` 180 k divider off `V_BUCK` (100 k / 360 k until 2026-11-30, the same
0.783 ratio from a stocked 180 k reel; `R138` was 1 M until #1000
lowered it to put the node inside ADC range; GPIO3 is `ADC1_CH2` and `C152`
100 nF sits across the tap). That keeps the property the
move was made for — the pad has a defined level at reset, set by a passive
divider rather than by a driven pin — so the strapping argument still holds;
it is simply no longer true that nothing is connected there. See the correction
section in [`pin-budget.md`](pin-budget.md).

Note the consequence of the mini's rail split, which differs from
`rocket-computer`: here the LoRa radio and the NAND sit on `V_MCU_SWTCH` rather
than on a switch of their own, so "flight computer off" also means "no telemetry
and no logging". `rocket-computer` gives the radio its own switch (`U29`) and
can therefore transmit on the pad with the flight computer asleep. That is a
deliberate choice for this board, not an oversight — see *Open items*.

### Arming needs both processors

The pyro return switch `U9` is closed from pack voltage by `Q13`, through
`R139` and `R21` onto the `ARM_GATE` node, with `R22` bleeding the gate in about
0.2 ms whenever the drive stops. `Q13`'s base is pulled down only through two
digital transistors in series: `Q12`, driven by the flight computer's `FC_ARM`
(GPIO44) through `R132`, and `Q14`, driven by the out computer's `OC_ARM_EN`
(GPIO11). **Both pins have to be driven high to arm.** A processor that is off,
in reset, or leaving its pin high-impedance holds its transistor off through the
transistor's built-in base-emitter resistor, so neither MCU can arm the board
alone and a dead MCU disarms it.

The out computer's term is the fail-safe, and it is there for a reason: GPIO44
is the flight computer's U0RXD and carries a weak pull-up at and after reset, so
the flight-computer term on its own is *not* a safe idle. The firmware contract
that goes with the circuit (the out computer's `arm_consent_policy.h`): the out
computer drives `OC_ARM_EN` low at boot and raises it for exactly two reasons.
The first is while it is serving a test-fire command to the flight computer,
until 2 s after the last delivery. The second is while a real, not simulated,
flight is in progress. The flight hold ends as soon as the flight computer
reports anything other than `INFLIGHT`. It deliberately does **not** end when the
flight computer goes quiet: it holds through a silent flight computer for up to
10 minutes after the out computer first saw the flight, because dropping it
would turn a link dropout or a flight-computer reboot near apogee into a lost
deployment (owner decision, 2026-09-24). An out-computer reset drops it until
the flight computer's frames reach the new session, and that is deliberate:
nothing fires through a boot (owner decision, 2026-09-25). A flight-computer
reset in flight keeps consent but cannot fire through that boot either, because
the four fire pins have no pull at reset and each driver's built-in 47 kΩ holds
its channel off. The flight computer keeps its own task watchdog for everything
else.

Until 2026-09-24 nothing raised `OC_ARM_EN`, so no channel could fire. An LED on
a channel still lights during a test fire, through `R73`'s 2.2 kΩ continuity
path at about 2 mA, so an LED cannot tell an armed channel from an unarmed one.
Test with a real load and check that `PYRO_GND` (J2 pin 5) sits near 0 V during
the pulse.

**Nothing limits the fire current; the out computer trips on it (#1553).** The
channels fire straight from the pack, so a shorted e-match or harness draws
roughly 60–115 A through `Q11`, `R72` and the channel FET. While consent is up
the out computer polls the INA230 shunt every millisecond, and at 30 A it drops
`OC_ARM_EN` for 250 ms, long enough for the shorted channel's pulse to end. It
then gives consent back so the main can still fire. This board's INA230 `ALERT`
pin (U23 pin 3) is not connected, so the poll is the only path; the next
revision routes it, and adds a fuse per channel (#1554). Three or more channels
firing at once can reach 30 A legitimately, so stagger triggers that would
coincide; the app warns when a config can do that.

**2026-12-02: a desaturation latch on `U9` (`R151`).** The 2026-12-01 review
(item 1 of [`design-review-2026-12-01.md`](design-review-2026-12-01.md)) found that
most shorts never reach the 30 A trip. `U9`'s gate is fed from `VBAT_CON`, so in a
short its drive sags with the pack. `U9` then limits the current itself at about
11–30 A, taking 19–82 W for the whole 200 ms pulse against about 23 W rated
(modeled). `R151` (22 k, the same part as `R136`) runs from `PYRO_GND`, which is
`U9`'s drain, into `Q16`'s input. That is the transistor that already pulls `U9`'s
gate low on an INA230 `ALERT` trip.
- Once `U9`'s drain-source voltage passes about 0.9 V (0.65 V hot, 1.0 V cold),
  `Q16` turns `U9` off. Modeled, a hard short is cut in about 6–17 µs.
- `PYRO_GND` then rises toward the pack through the fault and holds `Q16` on until
  every fire line is low. The latch releases 40–55 µs after.
- In a good fire `U9` stays fully on at tens of millivolts, so the latch never
  trips.

It is half the fix: partial shorts that leave `U9` fully on (about 17–30 A) still
need the out computer's current rule (item 21 of the review). That rule and the
flight computer's firing order are in the firmware since #1900 (2026-12-03):
- Deployment channels fire one at a time, 0.47 s apart.
- An air start's channels fire together, never staggered. The out computer's
  sustained-current rule stands down for that pulse; the 30 A trip and the latch
  stay.
- At most two igniters fire at once.

Still open when the V3 was ordered (2026-12-11): in the model, two igniters fired together on a pack
softer than about 0.3 Ω sag `VBAT_CON` enough to trip the latch, and that fire is
lost. Neither the latch nor the rules have been bench-tested; item 30 of the review
is the check. A non-flight V10 has the same stage and can take `R151` as a bodge
first.

**2026-09-02: the window watchdog is gone.** The 2026-08-28 rework had a
supervisor on the flight computer's `CHIP_PU` that reset it whenever GPIO8
stopped toggling. It was removed from the schematic and the board (`U46`,
`R133`, `C139` and their copper) as complexity the consent stage makes
unnecessary — liveness is a firmware check on the out computer now, and a
hardware reset line on `CHIP_PU` also blocked flashing the flight computer over
USB. `FC_CHIP_PU` is back to its reset RC only, and GPIO8 is a spare pad. The
same change replaced the pack-node veto diode `D16` with `Q14`, which is what
took the pack voltage off the out computer's GPIO11. `Q14` is placed beside `Q12`/`Q13` on the
front face and routed; the V1 fab carries the consent stage.

### The link between them

Six wires, the same net names and the same protocols as `rocket-computer`:

| Net | OC pin | FC pin | Role |
|---|---|---|---|
| `ESP_I2S_BCLK` | GPIO40 | GPIO21 | I2S bit clock |
| `ESP_I2S_WS` | GPIO39 | GPIO18 | I2S word select |
| `ESP_I2S_SD` | GPIO3 | GPIO13 | I2S data, FC → OC |
| `ESP_I2S_FSYNC` | GPIO34 | GPIO14 | frame sync — a plain GPIO, not an I2S signal |
| `ESP_SCL` | GPIO6 | GPIO37 | I2C clock |
| `ESP_SDA` | GPIO5 | GPIO36 | I2C data |

**The flight computer's I2C pins moved on 2026-09-03.** This table said FC
`GPIO33` / `GPIO35` until 2026-09-04; the pin swap that freed the sensor SPI
bus put `ESP_SCL` on FC `GPIO37` (pad 42) and `ESP_SDA` on FC `GPIO36`
(pad 41). **`GPIO33` and `GPIO35` are `PYRO4_FIRE` and `PYRO2_FIRE` now**, so a
header written from the old table would have run the inter-processor I2C
clock straight into two pyro gates. The out-computer column never changed.

**The four I2S nets were called `ESP_SCLK` / `ESP_CS` / `ESP_SDO` / `ESP_SDI`
until 2026-08-30**, on this board and on `rocket-computer`. Those names read as
SPI and the link has never been SPI; boards fabbed before that date carry the
old labels, and the GPIO numbers are the same either way. `ESP_I2S_FSYNC` is the
odd one of the four — the peripheral does not drive it, the master pulses it
around each `writeFrame()` and the slave reads it to resync.

`R115`/`R116` (5.11 k to `V_MCU_SWTCH`) pull the I2C pair up, matching
`rocket-computer`'s `R55`/`R58` — tied to the switched rail rather than `+3V3`
on purpose, so they are not two more paths feeding a dead rail. `R34` (100 k)
pulls `ESP_I2S_SD` down; see above.

**The magnetometer belongs to the flight computer, and getting there took two
tries.** It is a flight sensor, so it should always have sat with the IMU, the
barometer and the GNSS — which is exactly where `rocket-computer` puts its
`IIS2MDCTR`, on the flight computer's own I2C with the pull-ups on the same
rail as the part. The mini instead shared it onto the out computer's
power-monitor bus, a single-MCU decision (`pin-budget.md`: *"shares the
power-monitor I²C bus — no new pins"*) that nothing revisited when the board
grew a second processor.

That left it stranded in two ways at once. Electrically, `R67`/`R69` pulled up
to `+3V3` while `U3`'s supply sat behind `U30`, whose QOD actively discharges
the rail — so in pad standby those pull-ups drove its I2C pads against a
grounded supply, above abs-max, clamping the bus below VIL and making the
INA230 unreadable. That was the whole of the board's battery telemetry, since
nothing else reaches `VBAT`. And in firmware, every magnetometer driver in the
tree is built into the flight computer, which could not reach a part on the
other processor's bus — so the board had no heading source at all.

Both are gone now: `U3` moved to `MAG_SCL`/`MAG_SDA` on the flight computer —
GPIO2/GPIO1 since the 2026-09-03 pin swap; they sat on GPIO37/GPIO36 until then,
which is where the `ESP_SCL`/`ESP_SDA` link pair lives now — with `R117`/`R118`
(5.11 k) pulled up to `V_MCU_SWTCH`, the same rail as the part and its master. `SEN_SCL`/`SEN_SDA` is a pure pack-monitor
bus on `+3V3`, the same shape as `rocket-computer`'s `PWR_SCL`/`PWR_SDA`. No
passive pull-up crosses the rail boundary any more; every remaining crossing is
an actively driven signal.

**V2:** `U3` is an MMC5983MA (the QMC5883P went out of stock) and sits on the
flight computer's sensor SPI bus (`SENS_SCLK`/`SENS_SDI`/`SENS_SDO`) with the
IMU and baro, on its own chip select `MAG_CS` (GPIO1). `R118` is now its 10 k
chip-select pull-up on `V_MCU_SWTCH`, like `R4`/`R5`; `R117` is gone and GPIO2 is
free. The firmware's `TR_MMC5983MA` driver is SPI already; the M1 board target
still expects the QMC5883P on I2C and has not been changed.

The part exposes no DRDY on this land — every pad but SCL/SDA/VDD/GND and the `C1`
reservoir pin is NC — so the magnetometer is poll-only. That is the part, not an omission.

**Firmware constraint.** All six of these cross the `+3V3` / `V_MCU_SWTCH`
boundary — and they are not the only out-computer signals that do. The radio
control lines (`L_CS`, `L_RST`, `L_RXEN`, `L_BUSY`, `L_DI01`) and the memory bus
the NAND shares with the radio (`M_SCK`, `M_MOSI`, `M_MISO`, `M_FLASH_CS`) land
on parts powered from `V_MCU_SWTCH` too: **fifteen crossings** in all (netlist,
2026-09-12; this paragraph said six until then). The out computer must park
every one of them Hi-Z whenever `V_MCU_SWTCH` is down, or it injects through
the dead parts' ESD diodes into the rail. This exact failure already bit
`rocket-computer` — the FC-relay OTA contention, where `i2s_del_channel()` left
BCLK/WS/DOUT driven.

**The out computer's six GPIO numbers are identical to `rocket-computer`'s**, so
`projects/out_computer` ports across with a board header and nothing else. The
flight computer matches on I2S BCLK (GPIO21) and WS (GPIO18) but **not** on the
data pair: `rocket-computer`'s P4 uses GPIO19/20, which on an S3 are the USB
D−/D+ pads and are spent on `FC_D±` here. `I2S_DOUT_PIN` and `I2S_FSYNC_PIN`
become 13 and 14 in the flight-computer board header.

### Either processor can be flashed over the one USB port

`U1`, an FSUSB63UMX 2:1 high-speed mux on the root sheet, sits between the USB-C
connector and the two processors; `S1` (JS202011JCQN) selects which one the host
sees. Both parts, and the `R1`/`R2`/`R3`/`C1` around them, are copied from
`rocket-computer`'s `U1`/`S1`. Without it the flight computer would be
reachable only through an OTA relay, which cannot recover a bricked board.

### What the P4 took with it, and where it landed

Removing the P4 orphaned **34 named signals**. All of them are now either
re-homed on the flight computer or deliberately gone:

| Was orphaned | Now |
|---|---|
| IMU / baro SPI + interrupts, GNSS UART | flight computer, same GPIO as the single-MCU map |
| all four `PYRO*_FIRE` / `PYRO*_CONT` | flight computer, same GPIO as the single-MCU map |
| `PYRO_ARM` | flight computer as `FC_ARM` (GPIO44), and it no longer arms alone — see *Arming needs both processors* |
| the six `ESP_*` link lines | live again, both ends populated |
| `P4_EN_HOLD` | `FC_EN_HOLD`, into `D9` |
| all twelve `EXP_01`–`EXP_12` | removed |
| camera UART, `PIEZZO`, `SERVO_ACT` | removed |

Because the moved signals kept their GPIO numbers, the sensor, GNSS and pyro
halves of `pin-budget.md`'s assignment carry over unchanged — they simply belong
to `U32` now rather than `U15`. The out computer keeps the radio, the memory
bus, the power-monitor I2C and USB, and gains twelve spare pads.

## Design docs

- [`first-article-bringup.md`](first-article-bringup.md) — the V3's first power-up, step
  by step, with the checks open before a flight and what to do if USB does not appear.
- [`power-budget.md`](power-budget.md) — the 3V3 rail: the inherited buck, the
  hold-up converter that now sits between it and the rail, the loads on both
  sides of the switch, and what charging the supercap adds. Concludes the
  inherited buck stays, and explains why the ground station's buck-boost must
  not be copied here.
- [`arm-watchdog-rework.md`](arm-watchdog-rework.md) — the 2026-08-28
  supervised-arm design **as proposed**. The window watchdog it specifies was
  removed on 2026-09-02 and the veto diode became `Q14`; read it for the
  reasoning that retired the charge pump, not for the current circuit, which is
  described under *Arming needs both processors* above.
- [`pin-budget.md`](pin-budget.md) — whether the single processor can carry the
  board alone. 23 signals into 27 usable pads, with a proposed assignment that
  keeps the serial console and spends JTAG. **Written against the single-MCU
  board**; the pin *assignments* still hold, but they are now split across two
  processors — see *The split* at the end of that document.

Both budgets were written for the single-processor board and carry dated
sections that bring them to the two-processor one: `pin-budget.md` in *The
split* (re-verified against the netlist 2026-09-12), `power-budget.md` in its
2026-09-12 rewrite of the rail, the loads and the scenarios.

## What was and wasn't carried over

Copied and rewritten for the new project name: the root schematic, the five
sub-sheets (`in_sensors`, `power`, `central_processing_p4`, `esp32s3_outputs`,
`external_connections`), the PCB, the project file, the library tables, and
`bom.csv`. Of those, `central_processing_p4` has since been deleted,
`esp32s3_outputs` renamed to `esp32s3_mcu`, and `external_connections` renamed to
`pyro` — the sheet now carries only the four pyro channels, the expansion header,
camera, servo and piezo having been removed. A fifth sheet,
[`fc_esp32s3.kicad_sch`](fc_esp32s3.kicad_sch), was added later: it is a copy of
`esp32s3_mcu` carrying the second ESP32-S3RH2, so the sheet count is back to
five — but the sheet it replaces is not the one that was deleted.

Deliberately **not** copied — `rocket-computer`'s seven design documents. All of
them are records of *that* board, and each would be actively misleading here:

- **The reviews** — `prefab-review-2026-07-30.md`, `prefab-review-2026-08-05.md`
  and `schematic-review.md`. Carrying them would have asserted this board had
  been reviewed before it was. It has its own review now — tracker
  [#993](https://github.com/Tinkerbug-Robotics/TinkerRocket/issues/993)
  (2026-09-01, findings #994–#1032) and the 2026-09-04 fab gate — and the
  parent's reviews are still the parent's.
- **`WORKLIST.md`** — the closing record of the V9 pre-fab review, written
  against V9's live files. Its board state, its closed items, and its bench list
  describe a board this one will not be.
- **`FABRICATION-NOTES.md`** — **rewritten for this board (2026-09-03).** It now
  carries the mini's own geometry (22.55 × 69.62 mm, 8 layer, 1.630 mm on
  JLCPCB `JLC08161H-2116`) and its own parts. It began as a copy keyed to V9's
  22.35 × 75.00 mm, 6 layer, 1.546 mm stack; the on-board `User.Drawings` text
  was still the V9 block verbatim until the same date. Stale fab notes are the
  kind of error that reaches a fab house — re-read this file against the board
  file after any stackup or part change.
- **`power-eco.md`** and **`high-side-switch-design.md`** — design rationale for
  the V9 power architecture. These remain the best reading on *why* the
  inherited power tree looks the way it does; read them in
  [`../tinker-mantis/`](../tinker-mantis/) rather than in a copy here that
  would drift.

## Inherited state — read before editing

The fork is faithful: at the fork commit the exported netlist, ERC report and
DRC report are identical to `rocket-computer`'s apart from the project name and
timestamps (255 components, 234 nets). That also means the **inherited
violations came along with it** — 1012 ERC at `--severity-all` and 26 DRC, plus
11 schematic-parity items, 0 unconnected. None were introduced by the copy, and
none have been fixed here.

### Where the numbers stand now

Re-measured on main `80e1860d` (2026-09-12) with `kicad-cli` at
`--severity-all`, DRC with `--schematic-parity`. The board file on main is the
fabbed board: copper and placement identical to the
`rocket-computer-mini-v1.0.1` tag; only 3D-model references and `U5` pad 12's
paste apertures (window-paned 2026-09-12, #960) touched since.

| | at fork | after the rev change | after P4 removal | after the second S3 | **V1.0.1 / main** |
|---|---|---|---|---|---|
| ERC (`--severity-all`) | 1012 | 1012 | 823 → 610 | 739 | **737** (10 errors) |
| DRC (`--severity-all`) | 26 | 28 | 88 | not re-run | **23** (2 errors) |
| Schematic parity | 11 | 11 | 8 | not re-run | **0** |
| Unconnected | 0 | 0 | 0 | not re-run | **0** |

*The columns before the last are the record of the fork and of the
schematic-only period, kept as history; every board-side number in them
predates the layout. The per-category breakdown of the 2026-08-22 ERC delta
that used to follow this table is in this file's git history.* What the live
numbers are:

- **ERC 737.** The 10 errors are the out computer's ten bare spare pads (see
  *Status* below). The warnings are 704 `endpoint_off_grid` — the power sheet's
  half-grid offset — 22 `pin_to_pin` and 1 `lib_symbol_mismatch`, down from 56
  and 25 before the 2026-09-12 hygiene pass
  ([#1030](https://github.com/Tinkerbug-Robotics/TinkerRocket/issues/1030)): the
  pyro P-FETs and the NAND now carry symbols named for the fitted parts with
  typed pins, eighteen cached copies that differed from the shared library only
  by a footprint nickname or a datasheet line were refreshed, and every sheet
  carries a title block — all with the netlist unchanged. The one mismatch left
  is `U30`: its cached copy is a differently drawn variant of the load-switch
  symbol (`TPS22810DRVR_1`, other pin positions), so replacing it means
  re-wiring the symbol in the editor.
- **DRC 23.** The 2 errors are courtyard overlaps between the fiducials `FID2` /
  `FID3` and the connectors `J6` / `J2` they sit beside — accepted; a fiducial
  inside a connector's courtyard costs nothing. The 21 warnings are silk over
  copper or too near the edge (`C130`'s outline over four pads, `J8` and `J2` at
  the board edge), three silk overlaps, six `lib_footprint_mismatch` against the
  shared library (`U5`'s is pad 12's window-paned paste, a board-copy-only
  change from 2026-09-12) and one `lib_footprint_issues` on the logo. No `track_dangling`
  or `via_dangling` remain: the P4-era stubs this section used to list were
  cleared in the layout pass, and `U32`, `U33`, `U1`, `S1` and `D9` — once
  schematic-only — are placed and routed.

Three stale items were listed here; **all three are now resolved** (2026-09-03):

- **`C12`'s footprint disagreement is gone** — with it the whole part. The
  2200 µF pyro energy store no longer exists anywhere in the design; the
  refdes `C12` has been reused for the BLE antenna's DNP series-match position.
- **`bom.csv` is current** — 70 rows, 221 designators, reconciling against the
  netlist exactly (the eight unmatched refs are `FID1-4`/`H1-4`, excluded by
  design). It is no longer V9's 255-part bill.
- **The on-board fabrication note has been rewritten** against this board. It
  names the board `TINKERROCKET ROCKET COMPUTER MINI` at its own
  22.55 × 69.62 mm, and justifies ENIG by the parts that are actually fitted —
  the 0.5 mm-pitch WLCSPs (`U13`, `U33`), the 0.4 mm QFN-56s (`U15`, `U32`),
  the 0.4 mm X2QFN (`U21`) and the 0.4 mm 12-lead (`U1`). The dead `QFN-104
  (U17)` citation is gone.

### The revision

**2026-12-26: V4 in work.** The title blocks now read `V4`, so the back silkscreen
(`Beetle\n${REVISION}`) says V4 for the next order. The V3 stays at its tag.

**2026-12-11: V3 ordered**, as `tinker-beetle-v3.0.0` (*Status* below). It is the only Beetle since the V1:
no V2 board exists (owner, 2026-12-22).

**2026-11-25: V2 ordered.** V2 went to JLCPCB (bare boards and stencils) as
`tinker-beetle-v2.0.0` on d24524e8 (#1815), plotted from that tag; the package README is kept
with the local plot in `gerbers/tinker-beetle-v2.0.0/`. The title blocks now read `V3`, so the
back silkscreen (`Beetle\n${REVISION}`) says V3 for the next order. The V1 text below is history.

**2026-11-27: V3 drops four BOM lines** (91 part numbers to 87; still 281 parts). Only values and
part numbers changed: every footprint, pad and net is the same, so the layout needed nothing.

- `R61` 33.2 k to 49.9 k, `R62` 5.11 k to 49.9 k, `R63` 5.11 k to 100 k. Once PR1 and CP2 are both
  above VREF (1.01-1.1 V), `U21` (TPS2121) just compares them, so only the two ratios matter:
  CP2 = VBATT x 0.333 (was 0.249) and PR1 = VBUS x 0.667 (was 0.5). USB still gives way to the
  battery below VBUS = 0.499 x VBATT (was 0.498), 4.19 V on a full 2S pack. The USB divider draws
  33 uA instead of 0.49 mA. PR1 now reaches its 6 V absolute maximum at VBUS = 9.0 V instead of
  12 V; the USB-C port is a 5 V sink that never asks for more.
- `D7` and `D11` blue XL-1005UBC to green XL-1005UGC, an InGaN emerald die (3.0 V at 25 mA, the
  blue is 3.3 V at 20 mA), so `D11` on the GPIO45 strap keeps a high forward voltage. All five
  LEDs are green now.
- `R25` 10 ohm to 22 ohm, the LNA feed: about 0.2 V across it at the LNAs' 9 mA, so `V_LNA` is
  2.7-2.85 V on supercap hold-up. The AT2659S is rated 1.4-3.6 V and the ATR2652S 1.5-3.6 V.
- `C63` 470 pF to 100 pF, the U12 input DC block, now on the `C64`/`C69`/`C70`/`C72` line. Both
  caps are past self-resonance at 1575 MHz, where their reactances differ by under 1 ohm against
  `L12`'s 74 ohm, inside its 2 % tolerance. This is the one point where the L1 path departs from
  the AT2659S data sheet and from the PX100 carrier.

**2026-11-30: LED colors and LED resistors** (owner). `D7` (PPS) is white XL-1005UWC, `D10` (`IND_1`)
red NCD0402R1, the red LED the Mantis and LoRa use, and `D11` (`IND_2`) blue XL-1005UBC; `D6` and `D8`
stay green. `D10` and `D11` follow the firmware's names: GPIO48 (`RED_LED_PIN`) is the steady power
light and GPIO45 (`BLUE_LED_PIN`) the blinking heartbeat, so the heartbeat is blue on the V2 and the
V3 alike (the V2's `D10` is green). All five series resistors (`R65`, `R66`, `R68`, `R70`, `R71`) go
from 10 k to 5.11 k, the
board's other common value, which about doubles each LED's current: roughly 0.15 mA for the InGaN
colors and 0.3 mA for the red from 3.3 V (estimates from typical forward voltages, not measured).
The 11-27 note above was wrong about `D11`: its color does not matter for the GPIO45 strap. GPIO45
drives the anode through `R71` and the cathode goes to GND, so the LED can only pull the pin down.

**2026-11-30: three values moved to reels on hand** (owner). `R137` / `R138`, the `VBUCK_OK` divider,
go from 100 k / 360 k to 49.9 k / 180 k: the same 0.783 ratio, so the flight computer's readings do
not change. All eight 22 ohm parts become 27 ohm: `R38`/`R39` and `R112`/`R113` (the USB data-line
series resistors), `R25` (the LNA feed, now about 0.24 V across it), `R3` (the USB switch's supply
filter), `R21` (the trip transistor's collector into the arming FET's gate) and `R132` (`Q12`'s base,
which already has 2.2 k inside). `C160`, the 915 MHz trap's L5-side capacitor, is 5 pF instead of
5.1 pF: at 1176 MHz the trap still looks like about 450 ohm to the L5 path (330 ohm with 5.1 pF).
`R45` and `R85` (7.15 k and 13.7 k in the eFuse's undervoltage/overvoltage divider) are standard
1 % parts, RC0402FR-077K15L and RC0402FR-0713K7L, in place of the 0.1 % RT0402BRD parts; `R44` in
the same divider was already 1 %. With all three at 1 % the worst case puts the cutoffs at
6.85-7.07 V and 10.4-10.8 V, against about 7.0 V and 10.6 V nominal. `R136`, the TPS61094's
charge-current code resistor, is 22 k (1 %) in place of 22.1 k: the chip picks one of 16 fixed codes,
and 22 k sits 0.45 % from the 22.1 k (100 mA) code while the codes either side are 27-30 % away.
`C56`, the 0 ohm link between the TCXO (`Y3`) and the PX100's TCXO_I, is gone (2026-12-01): the TCXO
drives TCXO_I directly, as in SkyTraq's reference and on the PX100 carriers, which boot and track that
way. There is no longer a spot for a DC-cut capacitor there.
`R148`, the 0 ohm series link in the BLE antenna match, is gone too (2026-12-01). On the bottom copper the
feed now runs 1.7 mm from `U14`'s feed pad to the `LNA_IN` via, where `L1` connects, instead of
6.8 mm around through `R148`. `C12`'s unfitted pad stays on a 2.8 mm branch off the feed: an open
stub that small is about 0.3 pF to ground at 2.44 GHz (estimated, not measured), and it is still the
antenna-side tuning slot. There is no longer a series slot in the BLE match: the Molex antenna has
worked well on earlier boards (the V9 flew it), and the Beetle's BLE link only needs short range.
Check on the first article that USB enumerates and flashes on both processors.

**2026-12-02: the out computer's 32 kHz crystal is the 12.5 pF part again.** `Y1` goes from Abracon's
ABS07-32.768KHZ-9-T (9 pF load) to the ABS07-32.768KHZ-T (12.5 pF load), the part `Y5` (the PX100's
RTC crystal) already uses, and its load caps `C19`/`C21` go from 12 pF to 22 pF (Samsung
CL05C220JB5NNNC). This is the pairing the Tinker-Base and the Mantis use on their out computers, and
the one this board had until the V2 work of 2026-10-30: two 22 pF in series is 11 pF, and the pins
and this layout's traces add about 2-3 pF (the 2026-09-21 review's estimate), against the crystal's
12.5 pF. Same footprint and land, so only part fields changed. The Beetle keeps the same number of
part lines (the 22 pF joins, the 9 pF crystal leaves), the crystal costs about $0.23 less, and the
Beetle and the Tinker-Base now share the crystal and the cap. Check on the first article that the
out computer's boot log shows no 32 kHz crystal fallback warning.

**How the revision reaches the board.** The title block carries it (`(rev "V3")` today)
and the back silkscreen renders `Beetle\n${REVISION}` from it, so it comes from one
place and cannot drift from the documentation. The rest of this section is the V1's
history, when the text read `TR-Mini` and `V1`.

`V1` is this board's own first revision. It is deliberately two characters, to
match the `V10` / `V6` / `V4` convention on the other boards in this repo — a
`rev1`-style string was tried during the fork and was wider, which grew the
silkscreen block until it collided with `R1`. That is history now: the text sits
on `B.Silkscreen` at (81.19, 119.37) and `R1` is 21 mm away at (76.81, 140.71),
so neither the `silk_overlap` nor the `silk_over_copper` warning that the longer
string caused still exists.

The title block arrived from the fork reading `(rev "V9")` — the revision of a
*different* design's fab release. `V1` has since gone out under its own tags:
`rocket-computer-mini-v1.0.0` (2026-09-05, merged to main by PR #1172) and
`rocket-computer-mini-v1.0.1` the same day, after JLCPCB's engineering query
moved the vias out of the WLCSP ball pads. The GitHub releases carry the gerber
and assembly zips, plotted from the tagged commit by `tools/plot_gerbers.sh`,
which refuses a dirty tree and checks the title-block revision against the tag.
`gerbers/` is gitignored except its `.gitkeep`: whatever it holds locally is a
working plot, never the release — the stale 2026-08-31 archive that used to sit
there is gone.

## Status

**2026-12-27: V4 in work; `FL3` and `J8` are placed and routed, and the layout is not finished.** The L5 SAW `FL3` changes from the Abracon
ABSTS5A2-210M011M (1.1 × 0.9 mm, 0.20 × 0.25 mm lands) to the Abracon AFII-SW-0074-Q
(1.4 × 1.1 × 0.6 mm), on the new footprint `FIL_SAW-5_1.4x1.1mm_Abracon`, drawn to the land pattern
of the data sheet revised 07-01-25: 0.425 × 0.325 mm lands for pins 1, 3 and 4, 0.25 × 0.525 mm
for pins 2 and 5. Same pins and nets (1 in, 4 out, 2/3/5 ground), 50 ohm with no matching.

- On the first V3 the L5 path was about 20 dB down. When `FL3` came off, some of its lands were
  bare: they had never wetted, the likely cause. The new lands print at an area ratio of 0.85 or
  better through a 0.10 mm foil (the old ones: 0.56).
- Data sheet figures, new part against old: passband 1166.23-1186.67 MHz against 1164-1189 MHz;
  loss 1.4 dB typical and 2.2 dB maximum against 1.8 and 2.4 dB; -40 to +105 °C against
  -20 to +85 °C. Its rejection at the LoRa band is lower: 30 dB minimum (45 dB typical) over
  100-1080 MHz, against 51 dB minimum over 849-980 MHz. The diplexer and the 915 MHz trap ahead of
  `U13` are unchanged.
- **`FL3` is placed and routed** (owner, 2026-12-27): on the back at (73.84, 136.29), with no
  unconnected item left. ERC and schematic parity are unchanged.
- **The PX100 pogo pads are gone** (2026-12-26). `J9`, `R149` and the "G", "T", "R" silk beside the pads
  came off. `GNSS_RX` is one net from `U32` to the PX100 again, over three short F.Cu tracks where
  `R149` sat. The netlist loses `J9`, `R149` and the net `RXD1` and nothing else (288 parts, 247 nets);
  the change adds no DRC item. The ground via inside the old pad 1 stays as a stitching via.
- **`J8` is a right-angle through-hole SMA jack** (2026-12-26): Shenzhen Yiwei SMA.F.RA.TH.PCB
  (AliExpress item 2251832748605113), in place of the edge-launch CON-SMA-EDGE-S. It has a new symbol
  (`Custom:SMA-RA-TH-PCB`, same pins 1 and G1-G4), a new footprint (`SMA_Yiwei_SMA-RA-TH-PCB_Horizontal`)
  and a new 3D model, all drawn from the maker's drawing (rev A, 2024-01-02): four 0.9 mm square legs
  on a 5.1 mm square with the 0.9 mm center pin in the middle, a 6.0 x 6.0 x 9.5 mm body, the jack's
  axis 6.5 mm above the board and its end about 11.5 mm from the center pin. The holes are 1.5 mm in
  2.2 mm pads for the legs and 1.2 mm in a 2.0 mm pad for the pin. The drawing gives no hole sizes:
  check the first parts against the footprint before an order. The nearest board edge is 3.95 mm in
  front of the center pin: that leaves the front leg pads 0.3 mm from the edge, which is the Tinker
  Base's rule (the Beetle's 0.2 mm rule allows 3.85 mm). The footprint does not draw that edge.
  The board may also run further out under the barrel, which clears it by 3.4 mm. The same drawing covers
  SMA.M.RA.TH.PCB, which has a pin in place of the socket; the listing calls the two "Female" and
  "Male", and the board needs "Female".
- **`J8` is placed and routed, and the board grew for it** (owner, 2026-12-27). It did not drop
  into the old place: the legs need about 7.6 mm of board behind the edge, and the edge-launch part
  used about 3.8 mm. The top edge moved out 2.8 mm (y = 101.84 to 99.04) and the sides and the bottom
  by about 0.1 mm, so the outline is 27.08 x 73.22 mm (V3: 26.83 x 70.35 mm). `J8` sits on the back at
  (83.85, 103.62), its center pin 4.58 mm behind the top edge. The corner holes `H1` and `H3` moved up
  2.74 mm to y = 101.42; they stay in line with `H2` and `H4` at x = 72.78 and 94.81. The drawing
  shows no standoff under the metal body, so a B.Cu track under it has only solder mask between.
- **The layout is not finished.** DRC (`--severity-all --schematic-parity`) on the 2026-12-27 save
  reports 40 items, with 0 unconnected and 0 parity issues. Open in the area being re-routed: 4 shorts
  (the `M_MISO` track on In5.Cu against a GND via at (72.74, 131.21), and `/GNSS/V_LNA` against
  `Net-(U21-IN1)` on In2.Cu near (75.6, 130.0-131.6), where two tracks also cross), 1 clearance of
  0.092 mm, 3 `V_MCU_SWTCH` vias joined on one layer only, 2 pairs of GND and `V_MCU_SWTCH` vias with
  their holes too close near (74.6, 154.3-155.6), and `U12`'s courtyard over those of `C159` and
  `L12`. The board has 806 vias (V3: 794). ERC is unchanged at 722 warnings.
- **2026-12-28: five changes agreed in #2157 are in the schematic and on the board.**
  - `R45` goes from 7.15 k to 10 k, so the V4 also takes a 2S LiFePO4 pack. Calculated, not measured: `U19`
    turns on at 6.26 V and off at 5.74 V (V3: 6.96 and 6.38 V). The same divider moves the overvoltage
    cutoff to 10.84 V, on again at 9.93 V (V3: 10.59 and 9.70 V).
  - `CR4` goes from SMF10A to SMF12A on the same footprint, so a full 3S pack (12.6 V) plugged in by mistake
    no longer makes it conduct. It clamps at 19.9 V instead of 17 V.
  - `R152` and `R153` are new: 10 k from GPIO0 to `+3V3` at `U15` and to `V_MCU_SWTCH` at `U32`. The parts
    list is 290 parts.
    `R152` sits beside `U15`'s pin. There is no room beside `U32`, so `R153` is at the `SW2` end of that net.
  - `U6`, `U7`, `U8` and `U10` paste the drain pad through four windows, about 59 % of the drain metal, and have
    a pin-1 dot. The footprint is shared with the Mantis.
  - `L11` has its maker's recommended 4.10 mm pads (V3: 3.4 mm; also shared with the Mantis). `V_SCAP` runs
    straight to `C142`, so its two vias and its In2 track beside `L11` are gone.
  - The design check has no new items, and one of the three single-layer `V_MCU_SWTCH` vias above now feeds
    `R153`. The routing errors listed above are still open. ERC is 725 warnings: the three new ones are
    off-grid pins at `R152` and `R153`.
  - Check on the first V4: the surge at the battery connector when a full 2S pack is plugged in, and that
    `CR4` stays cool on 12.6 V from a current-limited supply.
  - Also check that neither computer resets when USB is unplugged on a nearly flat pack. Charge the hold-up
    capacitor, set a supply on `J3` just above `U19`'s cutoff (`VBATT` still on), then unplug USB. The
    calculated margin is only 0.06 V ([`power-budget.md`](power-budget.md)).
- **`U9` has its own footprint.** The V3 puts this AON7534 on the pads of the 3.3 mm firing
  FETs, where its source and gate leads overlap by about 0.15 mm of their 0.40 mm. The V4 uses AOS's
  recommended land (PO-00047 version I), with windowed drain paste and a pin-1 mark. The `PYRO_GND` track and
  `U9`'s gate via moved to clear it.
- Not done: the fab notes and block A on the board's Dwgs.User still describe the V3, with `J9`,
  the edge-launch `J8` and the old outline in them. Re-measure them once the layout is finished; the
  0.08 mm foil (block B1) was set by the old `FL3` lands alone.

**2026-12-22: no V3 has been powered yet.** The first one follows
[`first-article-bringup.md`](first-article-bringup.md), which also lists the checks open before a flight.

**2026-12-11: V3 ordered, as `tinker-beetle-v3.0.0`.** The board file is the owner's 2026-12-11 save:
main's V3 plus one GND via at (72.7, 125.75). Its fills equal a kicad-cli refill; DRC has 0 errors
(the seven J2 lever-band courtyard overlaps are excluded again, re-keyed for V3 and commented in the
`.kicad_pro`), 0 unconnected and 0 parity issues. `FABRICATION-NOTES.md` and the board's Dwgs.User copy
of block A were re-measured for V3 the same day. The 2026-12-01 review's layout items 5, 6, 8, 10, 11
and 13 were not taken up before the order; the fab notes' *Still open* list carries the ones the
assembler or first article must know about.

**2026-11-25: V2 ordered** (*The revision* above). No V2 board exists. The V1 text below is history.

**Fabricated.** `V1` went out as `rocket-computer-mini-v1.0.1` on 2026-09-05,
after its own review
([#993](https://github.com/Tinkerbug-Robotics/TinkerRocket/issues/993),
2026-09-01) and the 2026-09-04 fab gate recorded in
[`FABRICATION-NOTES.md`](FABRICATION-NOTES.md). The board file on main is that
board: copper and placement identical to the tag; only 3D-model references and
`U5` pad 12's paste apertures (#960) touched since (checked 2026-09-12).

Board file, verified 2026-09-12 on main `80e1860d`:

- **22.55 × 69.62 mm, 8 layers, 1.630 mm stack**; the stackup and the fab
  parameters are in `FABRICATION-NOTES.md`.
- **230 footprints** — the 229 netlist components (221 fitted; `FID1–4` and
  `H1–4` are not) plus the logo — **2,296 track segments, 598 vias, 26 zones**;
  0 unconnected, 0 schematic-parity items. The netlist exports **229
  components, 238 nets**, no duplicate references and no single-node nets. (The
  214/205 this paragraph gave on 2026-08-30 was the pre-layout schematic.)
- **DRC 23 at `--severity-all`**: 2 courtyard-overlap errors (`FID2` inside
  `J6`'s courtyard, `FID3` inside `J2`'s — accepted) and 21 warnings, itemised
  under *Where the numbers stand now*.
- **The net names match the schematic** (`VBUCK_OK`, `FC_ARM`, `OC_ARM_EN` and
  the TPS61094 nets are all on the board). Until the 2026-08-30 re-sync the
  board file lagged the schematic by two reworks — 9 schematic nets had no PCB
  counterpart and 3 PCB nets no longer existed — and `kicad-cli pcb drc
  --schematic-parity` did not flag it, because it reconciles footprints rather
  than stale net strings. Take pin maps from a `kicad-cli sch export netlist`,
  never from the board file; an audit run against the stale copy produced three
  wrong findings before the netlist corrected them.

**ERC (2026-09-11, `--severity-all`): 10 errors, and every one of them is a
spare pad on the out computer** (GPIO9/12/34/39–45), left unflagged on purpose
— see *Open items* below. The other 23 of the floor this sheet used to carry
were noise and are gone, with the netlist byte-identical before and after: the
QMC5883P and BMP581 grounds are power inputs (they were typed as power outputs,
which is what made every ground pin argue with every other), `TPS259631DDAR`
and `AONR21321` are in the shared library instead of living only in this
sheet's cache, seven PWR_FLAGs mark the nets fed through an inductor, a resistor
or a connector (`GND`, `VBAT_CON`, `V_BUCK`, VBUS, `U1` VCC, both VDD3P3 nets),
and the pins both reviews cleared as unused carry no-connect flags (the
octal-SPI pads on both processors, the GNSS module's reset, external-antenna
and antenna-detect pads, the IMU's second interrupt, the radio's DIO3, the
INA230's ALERT, the USB-C sideband pair). The pin-type conventions are the
ones recorded in
[`../tinker-mantis/v10-power-parity-2026-09-11.md`](../tinker-mantis/v10-power-parity-2026-09-11.md)
§6.6; this board shares those symbols. Left as drawn: 704 off-grid endpoint
warnings — most of the power sheet sits on a half-grid offset. The #1030 items
went on 2026-09-12 with the netlist unchanged: the borrowed P-FET and NAND
symbols replaced, the stale cached copies refreshed, a title block on every
sheet. `ARM_GATE` is a sheet-local label by design, so its net is
`/Pyro/ARM_GATE` — the name the docs use is the label, the path is KiCad's.

**Firmware is the two-processor pair, and CI builds it.** The V3 runs
[`projects/out_computer`](../../tinkerrocket-idf/projects/out_computer/) and
[`projects/flight_computer`](../../tinkerrocket-idf/projects/flight_computer/)
with `-DTR_BOARD_M2=1` — a `board_m2.h` in each — and `firmware-build.yml`
builds both as board `M2`. The fabbed V1 ran the same projects with
`-DTR_BOARD_M1=1` (a `board_m1.h` in each, netlist-verified on 2026-09-04)
until the V1 was retired from the firmware on 2026-11-25; the single-MCU
`rocket_computer_mini` project, for a shape that was never fabbed (#1188), was
removed at the same time.

The next spin's checklist is the *Still open* list in `FABRICATION-NOTES.md`;
the bench items the review collected are on #993 and
[#1211](https://github.com/Tinkerbug-Robotics/TinkerRocket/issues/1211).

### Mounting holes (V2 and V3)

The board is **26.83 × 70.35 mm** (Edge.Cuts centerline, 1 mm corner
radii). Its four M2 holes (2.2 mm plated, with
3.8 mm DIN 965 pads front and back) form a rectangle **22.03 mm across and
48.77 mm down** (48.79 on the left, 48.76 on the right; squared 2026-11-25):

| Hole | x (mm) | y (mm) |
|---|---|---|
| `H1` | 72.78 | 104.16 |
| `H3` | 94.81 | 104.16 |
| `H2` | 72.78 | 152.95 |
| `H4` | 94.81 | 152.92 |

The pads are deliberately on no net. Anything on the board that shorts to a
screw or a ring then touches nothing, where a grounded ring would short it to
`GND`. V1's reflow carrier, sleds and nose-cone plate (V1 was 22.55 × 69.62 mm)
do not fit it.

### Open items

Each of these is a decision left open rather than an oversight:

- ~~**The radio and the NAND are behind the flight computer's rail.**~~
  **Decided 2026-08-22: this is intended.** `rocket-computer` puts the LoRa
  radio on its own switch off `VBATT` (`U29`, enabled by `LoRa_ACT`) so the out
  computer can hold the pad awake and transmitting while the flight computer
  sleeps. This board deliberately does not: one switch carries the flight
  computer, the sensors, the GNSS receiver, the radio and the NAND together, and
  a dark radio while the flight computer is off is acceptable here. Do not add a
  second `TPS22810` to "fix" it.
- **The 3V3 budget has a second MCU on it that was never in the original
  reasoning.** `power-budget.md` now lists the flight computer, but the
  worst-credible total is a sum that predates it. The buck is a 1 A class part
  and the added load is real.
- **No 1 M bleeder on `FC_D+`.** `rocket-computer` carries `R77` for this on
  `CEN_D+`; it was not copied, on the grounds that the out computer has never
  had one either. Symmetry, not a defect — but it is an asymmetry with the
  reference design.
- **The out computer keeps twelve spare pads and the flight computer four.**
  The flight computer's are GPIO2, GPIO15, GPIO16 and GPIO43 on V2. GPIO47
  carries `PPS`, and GPIO48 has carried `IND_1` since 2026-11-22, when pad 49
  (GPIO43) turned out to have no via site in the layout (`pin-budget.md`, *V2
  moves `IND_1`*). Since the 2026-11-21 layout pin move the
  out computer's are GPIO1, 2, 4, 7, 9, 10, 12, 13, 14 and GPIO43–45, all left
  bare rather than no-connect-flagged, so ERC reports each one — flagging them
  would assert they are permanently unused, which is not the intent. (The first
  nine cannot be reached in this layout: the hold-up charger sits on the back
  under them.) The flight computer's four spares carry no-connect flags. On the
  out computer GPIO47/GPIO48 carry `L_CS` and `FC_EN_OC`.
- **Both processors' spare `GPIO26`** is the quad-PSRAM chip select on this part
  and remains unusable on each — see `pin-budget.md`.
- **Fifteen out-computer signals cross into the switched rail** — the six link
  lines, the five radio control lines and the four memory-bus lines. Firmware
  must park them Hi-Z while `V_MCU_SWTCH` is down; the hardware does not enforce
  it. See *The link between them*.
