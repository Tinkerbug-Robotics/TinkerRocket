# PX1105R GNSS carrier (gnss-px1105r-18mm-hv) — design review, 2026-10-21

**Board:** V1 as built, tag `gnss-px1105r-18mm-hv-v1.0.0` (52a0cf90). The in-work V2 (210b91dc) changes only the
title-block revision, so everything below applies to both.

**Why a second review:** the first unit went on the Goblin's V9 on 2026-10-21. The receiver answers, takes its whole
setup and streams its navigation state (0xDF) at 20 Hz. Outdoors, though, it tracks no satellite on any band, so it sends
no raw measurements (0xE5). Every channel reads 0 dB-Hz,
the interference detector says "unknown" and the receiver never gets the time. The 3.3 V regulator (U2) runs above 60 °C.
Both rails read correctly, and the antenna pin shows continuity from the bump on top of the patch to its joint.

**What I used:**
- the bench logs and the two close-ups (IMG_5883, IMG_5884);
- the schematic and board at the tag: kicad-cli netlist and BOM, pcbnew pad and track dumps;
- SkyTraq PX1105R DS rev 2 (2024-12-27);
- Infineon BGA855N6 DS rev 2.2 (2024-06-06) and AN596 rev 1.3 (2021-08-27);
- Taoglas GVLB208.A SPE-25-8-318-B;
- the October 12 review ([design-review-2026-10-12.md](design-review-2026-10-12.md)) for the Qualcomm B8389 SAW, whose
  datasheet I could not download today.

---

## A correction first

Earlier today I said the BGA855N6 LNAs can't pass L1, and I proposed BGA525N6s with 11 nH input inductors and 0 Ω
output links. **That was wrong, and I have not made the change.**

- The BGA855N6 datasheet covers 1164–1300 MHz, but Infineon's AN596 retunes the same part for 1559–1610 MHz as well.
  This board copies AN596's Option B exactly:
  - a 9.1 nH LQW15 input inductor (L3, L7) and a 2.4 nH output inductor (L4, L8);
  - 1 nF DC blocks (C22, C24) and 1 nF bypasses (C23, C25);
  - a 1.8 V supply.
  The BOM line says so too: "L5 part retuned to L1/L5 per Infineon AN596".
- AN596 measures Option B at 15.7 dB gain and 0.70 dB noise figure at 1575 MHz, and 17.6 dB at 1176 MHz. A BGA525N6
  gives about 17 dB and 0.85 dB at L1, so it is a sideways move.
- The receiver sees nothing on L5 either, and L5 is inside the BGA855N6's own datasheet band.

The swap would cost two LNAs, four inductors and fine rework, and it would not fix this fault.

---

## Verdict

**I found no design fault that explains zero satellites.** What I checked against the datasheets today:
- **Receiver.**
  - The PX1105R pin map and footprint match: the footprint is the datasheet's top view turned 180°, not mirrored.
  - RF_IN is on pin 11, and C26 blocks the receiver's 3.3 V antenna bias.
  - VCC_RF (pin 14) is an output ("Output voltage RF section"), so leaving it open is right.
  - The module has an L1/L5 SAW diplexer but no LNA: "Active antenna is required to use with PX1105R". The two LNAs
    stand in for that antenna. They give about 28 dB at L1 and 33 dB at L5, inside SkyTraq's "gain up to 40dB".
- **LNAs.** The pin map and footprint match (the datasheet top view turned 180°). PON and VCC are on +1V8, and C22/C24
  keep DC off AI.
- **The chain.** I followed it net by net from the feed to pin 11, and every RF track lands where the schematic says. The
  SAWs have pad 1 in, pad 4 out and 2, 3, 5 to GND, as their datasheet's pinout (per the October 12 review) asks.
- **Photos.** Every front-end part is fitted and of the right kind: eight inductors, the capacitors, D6, two SAWs, two
  LNAs, and C19 left empty.
  - Both SAWs sit the same way round, with their marking ring toward pad 1. I could not check that ring against
    Qualcomm's marking drawing.
  - U3 carries the BGA855N6's "6" type code, and as far as the photo resolves, its pin-1 cross is at the footprint's
    pin-1 corner. U4's marking is too blurred to read.

**So the fault is most likely in this unit's build or handling.** In order of likelihood:
1. **The antenna feed.** The pin was soldered by hand after reflow. Two failures fit:
   - the joint bridges the pin to ground;
   - the heat cracked the pin's own joint at the top of the patch (Taoglas asks for 360–380 °C for 3–4 s).

   A check from the bump on top to the joint below passes in both cases. The joint in IMG_5884 is large and lumpy,
   with flux and loose solder balls around it.
2. **A hidden joint under U3, U4, FL4 or FL5.** Their pads are 0.25–0.375 mm and entirely under the body. An open
   input or output, or a bridge to the next pad, can't be seen.
3. **A damaged part.** The SAWs are rated only 250 V HBM, and the receiver is MSL 4.

Two causes are less likely:
- the cascade oscillating: each stage is unconditionally stable on Infineon's board, but see V2 item 2;
- my setup commands: the rig's tools sent the same commands to the TinkerNav's PX1105R, and it tracked the RF rig's sky.
  The FC has never sent this exact sequence to a receiver that then tracked, though, so step 1 checks it.

Section 1 tells these apart, mostly with a meter.

**The other bench observations are not faults.**
- **The regulator heat** is what the circuit should do. U2 dissipates (VIN − 3.3 V) × about 126 mA. While the receiver
  acquires (with no satellites it never stops), that is 0.52–0.64 W at 7.4–8.4 V. A case at 60–65 °C puts its junction
  near 70–75 °C (my estimate), well inside its 125 °C rating. The parts that matter in a hot bay are the receiver and the patch, both
  rated to 85 °C (section 2, item 5).
- **No 1PPS on J3** was the October 12 decision S1. It now has a cost on the V9 (section 2, item 3).

---

## 1. Finding the fault

Steps 1–8 need no rework. Do them in order; the first one that fails usually names the fault.

![Probe points A–G on the front end](design-review-2026-10-21-probe-points.jpg)

| # | Test | How | Healthy | If not |
|---|---|---|---|---|
| 1 | Factory-state sky check | Power the carrier alone: 7–8.4 V on J3.3, return on J3.4. Listen on J3.2 with a 3.3 V USB-serial at 115200, its ground on a mounting hole. A power cycle always leaves the receiver in its factory state, because V_BCKP is tied to VCC. Patch side up, outdoors, 2–3 minutes. (I can build a V9 image that does the same: it powers the carrier, sends it nothing and prints its GSV lines.) | GSV lines name satellites with SNRs of 30–45 | Every SNR field empty: the hardware is at fault; go on. SNRs present: the hardware works and the fault is in my setup sequence, so send me the log |
| 2 | Carrier current | The same supply, ammeter in series with J3.3 | About 125 mA: the receiver acquiring (115 mA) plus two LNAs (about 5 mA each) | Well below 120 mA: suspect the LNAs draw nothing. Above 150 mA: a short or an oscillation |
| 3 | Feed isolation | Unpowered. A to any mounting hole | Open (megohms): the pin only touches the patch element | Near 0 Ω: the feed is shorted. Reflow and clean the joint, and look at the patch's underside around the pin |
| 4 | Feed track | Unpowered. A to B | About 0 Ω | Open: the joint or the track to C20 is open |
| 5 | Pin to patch | Unpowered. The bump on top of the patch to its silver top face a few millimeters away | About 0 Ω | Open: the pin's joint at the top has cracked, and the patch needs replacing |
| 6 | LNA inputs | Powered. C, then D, to ground | The same on both, about 0.7–0.9 V (the input's internal bias; its absolute maximum is 0.9 V) | 0 V: that LNA is unpowered or dead, or its input is shorted. About 1.8 V: its input is bridged to its supply |
| 7 | Receiver input | Powered. E, then F, to ground | E about 3.3 V (the receiver's antenna bias, PX-DS p6); F about 0 V | E near 0 V: RF_IN is shorted or the bias is off. F near 3.3 V: C26 is shorted |
| 8 | Oscillation sniff | Powered. The HackRF, or the PortaPack's spectrum view, with a small loop over U3 and U4, 1 MHz–6 GHz; carrier on, then off (October 12, M19 row 3) | Nothing that comes and goes with the carrier's power | A line that does: the cascade oscillates. Note its frequency |
| 9 | Receiver alone (one part lifted) | Lift C26. Pigtail center to E; shield to a scraped spot on the ground pour beside C26, or to C25's ground end. Plug in a known-good 3.3 V active GNSS antenna (RF_IN powers it). Outdoors | Satellites: the receiver is fine, and the fault is between the patch and C26 | None: the receiver (U1) is at fault |

If step 9 clears the receiver and steps 3–8 pass, the fault is inside the front end: a hidden joint, or a damaged SAW or
LNA. At that point either:
- inject the RF rig's sky at C19 and compare with a bare PX1105R (October 12, M19 row 8), or
- send the board for an X-ray.

Three cheap comparisons help along the way:
- **Interference status.** Send the same interference query (0x64/0x07) to the TinkerNav's PX1105R on the rig. That
  shows whether "unknown" is normal for a healthy receiver.
- **A second carrier.** If another V1 carrier was assembled, run step 1 on it. A fault on both points at the design or the
  assembly; a fault on one points at handling.
- **The Space Bug V2.** It carries the same front end. If one is built, step 1 on it says whether this front end works
  at all.

---

## 2. Fixes that keep the V1 boards

1. **Repair what section 1 finds.**
   - **Shorted or cracked feed:** reflow the joint at Taoglas's 360–380 °C for 3–4 s, clean it and repeat steps 3–5.
     A cracked top joint means a new patch.
   - **LNA or SAW:** replace it with hot air (BGA855N6E6327XTSA1, B39162B8389P810).
   - **Receiver:** U1 is castellated and comes off with an iron.
2. **Pull J1 pin 5 up in the PX1105R image (firmware only).**
   - On the V9, J1.5 goes straight to P4 GPIO2, and the PX1105R image never touches that pin (`board_v9.h`). So the
     receiver's RXD2 hangs, through R9, on an undriven pin.
   - SkyTraq wants RXD2 "driven HIGH" when idle.
   - GPIO2's internal pull-up fixes that. It is safe with every carrier: a weak pull-up can't fight a SAM carrier's or a
     mosaic's PPS output.
3. **Epoch timing without PPS.** The image dates each epoch by when its 0xE5 arrives. The receiver's own delay to that
   message is not calibrated yet (0 in `px1105rProfile()`). In boost, every bit of that delay becomes velocity error:
   30 ms at 10 g is about 3 m/s. There are two ways to deal with it on V1:
   - **No rework.** Once the board tracks, scope the PPS LED (R1's lower pad) against J3.2. The time from a PPS edge to
     the first byte of that second's 0xE5 goes into `epoch_latency_s`. Measure at a few satellite counts: the firmware
     smooths jitter, but it can't remove a fixed offset.
   - **Rework, if V1 boards will fly.**
     1. Lift R9's left end (its RXD2 pad, the one toward U1).
     2. Run a thin wire from R1's lower pad (the PPS side) to that lifted end.

     J3.5 then carries 1PPS through R9's 1 kΩ, as on the SAM carrier, and the V9 already reads PPS on that pin for the
     mosaic. The PX1105R driver would take over the mosaic's PPS path, which I can port. RXD2 isn't used in flight.
4. **For flight: bond the patch and stake J3** (October 12, K3 and K5).
   - The 16 g patch hangs on its tape and the feed joint, and the flight logs show 118–146 g shocks.
   - Add a fillet of flexible adhesive along its edges, and stake J3.
   - Clean off the flux and loose solder balls around the feed joint first.
5. **Heat.**
   - No circuit change on a V1 board lowers it: an LDO's loss is set by its input voltage and its current.
   - At room temperature it is inside every rating.
   - For flight, leave U2's side open to the bay air or give it a thermal pad to a metal part. Measure in a closed bay
     before a hot-day flight (October 12, M19 row 10).
   - The only electrical fix is a lower input voltage from the host, and the V9 feeds J1.3 from the battery.
6. **Patch tuning, once S11 can be measured.**
   - The GVLB208.A is specified on a 70 × 70 mm ground plane and sits on 22 × 30 mm. For other ground planes, Taoglas
     suggests a pi match or custom tuning.
   - C19 (the empty shunt pads at the feed) and C20 (the series 33 pF) already make a two-part match.
   - A NanoVNA, through a pigtail on C19 with C20 lifted (October 12, M11), gives the values.
7. **The next assembly of spare V1 boards (BOM only).**
   - U2's MP field still says ADP7142ARDZ, the adjustable part, which would regulate at 1.2 V here. Make it
     ADP7142ARDZ-3.3 (October 12, D2).
   - Change R7 and R9 to 4.7 kΩ. That cuts the back-feed from a host UART into an unpowered carrier from about 2.7 mA
     to 0.6 mA, and their time constant stays under a tenth of a bit at 921600 baud (October 12, S2).
   - Keep R8, on the receiver's TXD, at 1 kΩ.

---

## 3. V2 changes, only if you order again

1. **1PPS on J3.5** through R9 (1 kΩ) as on the SAM carrier, with RXD2 as an unfitted option. The V9 already reads PPS
   on J1.5 for the mosaic, and the filter's boost velocity depends on epoch timing. This reverses the 2026-10-08 choice of
   RXD2 to match the Mantis, so it is your call.
2. **The LNA bypasses at the VCC pins.**
   - C23 and C25 sit at the PON pins. U3's VCC reaches C23 through two vias and about 2 mm of In2. U4's VCC reaches C25
     through about 3 mm of 0.1 mm track.
   - Either path is roughly 2–3 nH, or 20–30 Ω at L1. VCC is the pin that feeds the output stage through an internal
     inductor, and AN596 puts its 1 nF right at it.
   - Put a 1 nF at each VCC pin.
3. **Test access.** An unfitted U.FL on the receiver side of C26, for an external active antenna or for injecting into
   RF_IN. Add +3V3, +1V8 and GND pads. C19 stays as the feed tap.
4. **A pi match at the feed:** one more shunt position after C20, for tuning the patch on this ground plane.
5. **Heat, keeping the LDO.**
   - Move U2 out from under the patch and away from U1.
   - Give its pad more copper, and put vias as close as the no-via-in-pad rule allows.
   - Optionally add a 2010 resistor position in VIN, 0 Ω by default. 18 Ω on 2S takes about 0.3 W off U2 at 126 mA. It
     drops 2.3 V, so size it for the lowest pack voltage you fly.
6. **An optional V_BCKP backup**, left unfitted: a small supercap charged from VCC through a resistor and diode. A short
   power cut then gives a hot start in seconds instead of a cold start of about 30 s.
7. **R7 and R9 at 4.7 kΩ** in the schematic, and an RXD2 pull-up option if RXD2 stays on a pin.

---

## 4. What is still open from October 12

| Oct 12 | Finding | Now |
|---|---|---|
| S1 | J3.5 is RXD2, so the host gets no PPS | Open. It now costs epoch timing on the V9 (section 2 item 3, V2 item 1) |
| K1, M5 | The hand-made feed joint | The first suspect (section 1, steps 3–5) |
| M1 | Patch on 13.5 % of its ground plane | Can't be measured until the board tracks; then section 2 item 6 |
| M2 | Self-heating | Measured: U2 above 60 °C at room temperature. Section 2 item 5, V2 item 5 |
| L4 | LNA bypasses at PON, not VCC | Still on V1. V2 item 2 |
| S2 | 1 kΩ back-feed into an unpowered carrier | Section 2 item 7, V2 item 7 |
| D2 | U2's MP field names the adjustable part | Still in the schematic. Section 2 item 7 |
| F1 | No V_BCKP backup | V2 item 6 |
| K3, K5 | Patch and J3 retention | Section 2 item 4 |
| M3, M4, M6, M7 | Interference and overdrive | After the fault is found (October 12, M19 rows 7 and 11) |
| D4, D5 | No committed bom.csv; cables.md | Open |
| L1 | U1 pin-1 marking | Closed: U1 answers on its UART, so it sits the right way |
| F4 | No SkyTraq configuration spec | Closed: the V9 PX1105R image and `docs/plans/v9-px1105r-bench.md` |
