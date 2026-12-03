# Beetle V3 — pre-order review, 2026-12-01

This reviews the Beetle V3 as it stands on origin/main (c8248c2b). The board files there are identical
to 1015aa5f. It is the board planned for the next order, after the PX100 trials on the other boards. V2
was tagged but never built or ordered, so this is the first order since V1.

What changed since the V2 tag (tinker-beetle-v2.0.0, d24524e8):
- 36692196: the V3 rev bump.
- 748c6912: stand-ins TG2016SMN (Y3), ABSTS5A2 (FL3) and the Yageo AC resistor.
- a61c4248 (#1830):
  - P-FET pyro switches with the INA230 ALERT hardware trip (Q15/Q16 onto U9's gate);
  - BOM consolidation, LED colors, 27 R, R137/R138;
  - the owner's reroute.
- c667d5cf: C160 5 pF, R45/R85 1 %, R136 22 k, C56 removed.
- ab7bfa6a: R148 removed.
- 1015aa5f: L11 is now the XRIM404020S2R2MGCA.

Open PR #1892 (24 nH and 2 nH inductors) is not on main and was not reviewed.

The review covers:
- the physical board, parts and layout;
- how closely each circuit follows its maker's reference design;
- the firmware pin map and pyro behavior;
- the docs and sourcing.

Owner decisions were not raised again. Tracker items marked Done were re-checked only for regressions.
Nothing in the project changed except this file.

**Update, 2026-12-02.** Item 1 is decided: the desaturation latch. `R151` is drawn on the Pyro sheet
and placed on the board, in the same change that adds this file. Item 21 now lists the firmware rules
the latch needs, and item 30 a check of the latch on every board. The rest of this review is still the
c8248c2b snapshot.

**Update, 2026-12-03.** The item-21 firmware rules are in main (#1900, b630fc52), changed by the
owner's rule that an air start is never staggered. See item 21.

## How it was checked

**Source data.** Pin maps came from `kicad-cli` netlist exports of origin/main. Geometry came from the
board through `pcbnew`. ERC and DRC were run with `--severity-all`, DRC both as saved and after a refill.
Firmware was read at origin/main.

**Reviewers.** Eight reviewers each took one area:
- pyro;
- power;
- GNSS and RF;
- processors, sensors and radios;
- layout for manufacture;
- layout, electrical;
- the V2-to-V3 change audit;
- BOM and sourcing.

**Checks.**
- Two independent checkers then tried to refute every finding. One re-measured the files; the other
  judged the consequence and severity against the data sheets.
- A completeness critic found five areas nobody had covered. Each got its own reviewer, and those
  findings went through the same two checkers.
- 123 findings came back. The checkers refuted one and corrected numbers on many. Where two areas
  raised the same thing, I merged them here and kept the checkers' corrected figures.
- I re-checked the facts the main decision rests on in the netlist and the firmware myself:
  - U9's gate drive;
  - CR4's position upstream of the shunt;
  - `TR_BEETLE_V3` defaulting to 0;
  - the missing LoRa RXEN;
  - the tiny-segment counts.

**Measured and assumed.**
- No bench test was run. Every short-circuit figure below comes from time-step models built on
  digitized data-sheet curves. Three of those models were written independently, and they agree.
- The pack, lead and connector resistances are assumed ranges (30-250 mΩ outside the board), with one
  exception: the Mantis V10's 11-21 flight log gives about 0.19 Ω of source resistance. I got that from
  the VBAT_CON voltage against current over 7844 samples.
- Thermal figures are on the data-sheet basis (case held at 25 °C) unless stated. A real board is
  worse.

## State of the files

| Check | Result |
|---|---|
| Parts | 278 fitted parts on 88 part numbers; bom.csv matches the netlist exactly. C12 is DNP. |
| ERC | 0 errors. 722 warnings (703 on V2); the 19 new ones are off-grid endpoints on Q3-Q6 and U6-U10 |
| DRC | 0 unconnected, 0 schematic-parity |
| DRC, open items | 7 courtyard overlaps at J2 (exclusions stale, item 9), 7 silk overlaps, 7 silk over copper, 2 silk at the J8 edge, 2 text heights, 10 library-copy mismatches, 1 logo library nickname |
| Fills | Current: gerbers plot the same with and without `--check-zones` |

- **Board:** 26.83 x 70.35 mm, 8 layers, the same 1.630 mm stack as the built V1.0.1 and Mantis V10.
- **Vias:** 792, all 0.4/0.3 mm.
- **Tracks:** 1942 track segments; 20 zones.
- **Pin map:** no S3 pad moved between V2 and V3, so the flight computer needs no V3 target.
- **Local checkout:** the main checkout is stale (HEAD 92383bd0). Its `tinker-beetle.kicad_pro` differs
  from origin/main: its DRC exclusion list is empty. Re-read origin/main before editing.

---

## Decide before ordering

### 1. A short on any pyro channel can destroy the shared arm FET U9, and most shorts never reach the 30 A trip

**What is there.**
- Every channel's return runs through U9 (AON7534), the low-side arm FET.
- U9's gate is driven from VBAT_CON: Q13 (DTA123J, emitter on VBAT_CON), then R139 2.2 k and R21 27 R,
  with R22 100 k to GND. So U9's gate-source voltage is 0.978 x (VBAT_CON − 0.1 V).
- The hardware trip is the INA230 ALERT: SOL at 30 A pulls U9's gate low through Q15/Q16. The out
  computer's 1 ms poll is the second path.

**What happens in a short.**
- VBAT_CON sags, so U9's gate sags with it. U9's threshold is 1.4-2.2 V. At 3.0 V of gate it carries
  only about 10 A (AON7534 Fig 1/2).
- U9 therefore leaves its ohmic region and limits the current itself, at a gate voltage of about
  2.8-3.7 V. That is below the point where its 25 °C and 125 °C curves cross, so current rises as the
  die heats.
- The P-FETs (threshold −0.5 to −1.0 V) stay ohmic. U9 is always the part that goes linear.

Operating points at 8.4 V from one checker's model (AON7534 Fig 1/2, AONR21321 Fig 5, In2 16.0 mΩ,
R72 2 mΩ). The source resistance is everything off the board: pack, leads and J3.

| Source resistance | Short current | U9 | Trip? |
|---|---|---|---|
| 30 mΩ | 61-70 A | 2.7-3.4 V across it, 188-203 W | yes, after 0.35-0.46 ms |
| 60 mΩ | 42-50 A | 131-143 W | yes |
| 100 mΩ | 30-35 A | | borderline at 8.4 V; no at 7.6 V |
| 150 mΩ | 23-26 A | 69-78 W for 200 ms | no |
| 200-250 mΩ | 15-21 A | 45-63 W for 200 ms | no |

**What the whole-path models found.** These are time-step models of the pack, Q11, R72, the In2 strip,
the bulk caps, CR4, the INA230 timing, the 1 ms poll and U19.
- 76-82 of 108 modeled hard shorts never trip. They settle at about 11-30 A for the whole 200 ms pulse,
  with U9 at 19-82 W.
- U9 takes 4.4-16 J, and its junction reaches 146-472 °C. AON7534 Fig 10 allows about 23 W at 0.2 s.
- The V10 flight's measured 0.19 Ω puts that pack in the no-trip band: about 17-19 A and 45-52 W in
  U9.
- Stiff packs do trip, but U9 is linear at 43-60 A and 100-200 W during the 0.35-0.46 ms before the
  first trip. Fig 10 allows about 100-115 W at 0.4 ms. The transparent ALERT then repeats that one to
  seven times (item 18).
- Q11 also sees 6-24 W for 200 ms in the untripped band, against about 9.2 W at 0.2 s (AONR21321
  Fig 14).
- A drogue e-match that welds shut mid-pulse behaves the same way. Nothing trips unless the pack is
  stiff, and U9 takes 3.5-14 J.

**Consequence.** U9 is shared by all four channels.
- If U9 fails short, the main can still fire, but the arm interlock is gone. Nothing can detect that:
  PYRO_GND reaches no processor, and continuity reads the same through R73.
- If U9 fails open, every later channel is lost, the main included.
- If Q11 fails open, the board runs on hold-up for a few seconds and then goes dark.
- A good channel fired alongside a hard short gets only 0.3-1.1 A, against the J-Tek no-fire of 0.30 A
  and all-fire of 0.75 A.

**Why this is raised now.**
- The owner accepted "60-115 A for 0.1-1 ms, then a trip". With this gate drive that premise does not
  hold: on realistic 2S packs through a JST PH, most shorts never trip.
- This is not a V3 regression. The Mantis V10 has the identical stage (only R139 1 k and R21/R132 100 R
  differ), and the V10 fire-test boxes are unticked. But returning to P-FETs on V3 is what brings the
  stage to the Beetle, so it needs a decision before the order.

**Why firmware alone does not fix it.**
- Keeping U9 at or below 150 °C needs a cut within about 0.28 ms. The poll runs every 1 ms.
- Lower current thresholds start cutting legitimate fires of 0.4-0.6 Ω igniters on stiff packs.
- A bus under-voltage alert through the same Q15/Q16 path has 0.3 V of margin or less between a
  self-biased short and a legitimate soft-pack fire, and in some cases none.

**Decision, 2026-12-02: the desaturation latch.** The owner chose it on 12-02, and `R151` is drawn
and placed. It only works together with the firmware rules in item 21, which are in main since #1900
(2026-12-03). Every figure in this section is modeled unless it says measured. The designs, models and checks
behind it were a separate design pass on 12-02: each fix was designed, then re-modeled independently,
attacked for failure cases and checked for fit and sourcing.

**What was added.**
- One part: `R151`, 22 k 1 % 0402 (Yageo RC0402FR-0722KL, LCSC C82868). It is R136's part, so that
  BOM line goes from 1 to 2 and costs about $0.0015 more a board. The inventory has none of the 22 k
  part; its 95 are the old 22.1 k (RC0402FR-0722K1L). Buy the 22 k for R136 and R151 together.
- It runs from PYRO_GND (U9's drain) to Net-(Q15-C), which is Q16's input. The reviewers' first sketch
  also had a diode and a 1-4.7 nF blanking cap. The design pass found neither is needed: none of 240
  transient legitimate fires latched without the cap, and Q16's input stays inside its rating
  (below).
- Schematic: on the Pyro sheet, under the Q15-Q16 junction, with its own PYRO_GND label and a sheet
  note.
- Board: top side at (92.50, 165.35), rotated 180°, between U9 and J2 pin 1.
  - A 0.2 mm F.Cu stub runs to the 1.2 mm U9-J2 PYRO_GND track.
  - A 0.1 mm track runs to one new 0.4/0.3 via at (93.55, 165.89), then on B.Cu to Q16 pin 1.
- Measured on the board files:
  - DRC: 36 before and 36 after, the same items, 0 unconnected, 0 schematic-parity.
  - ERC: 722 warnings and 0 errors, as before.
  - The netlist changes only by R151's two pins.
  - The via takes 0.29 mm² out of the In2 VBAT_CON strip and 0.34 mm² each out of In3 and In4.
    No zone splits into more islands.

**How it behaves.**
- Threshold, taken as U9's drain-source voltage:

  | Temperature | Typical | Part spread |
  |---|---|---|
  | −20 °C | 1.03 V | 0.80-1.43 V |
  | 25 °C | 0.88 V | 0.65-1.22 V |
  | 85 °C | 0.65 V | 0.47-0.95 V |

  The low edges come from the DTC123J data sheet. The high edges assume Vbe +50 mV and half the beta.
- A hard short is cut in about 6-17 µs, or 9 µs on the V10's measured 0.19 Ω pack. U9 takes 0.2-0.6 mJ
  in the first 60 µs, against 2.9-6.8 mJ as built.
- PYRO_GND then rises toward the pack through the fault and holds Q16 on. The latch holds until every
  fire line is low, and releases 39-54 µs after. It also holds a 30 A ALERT trip, which removes the
  retrips in item 18.
- Q16's input stays at 2.2 V or less with 13 V on PYRO_GND, against a 12 V rating, so nothing
  back-feeds Q15 or +3V3. R151 dissipates about 5.6 mW at 13 V.
- With U9 on and four e-matches connected, PYRO_GND idles at 0.51 V. On a hot, low-threshold part that
  pulls U9's gate down by 0.5-0.8 V, but U9 still turns fully on.
- Shorts that U9 carries ohmically never desaturate it, so the latch does not see them. That is about
  17-30 A, for example a 0.2 Ω fault. The out-computer rule in item 21 cuts those.

**With the latch and the item-21 rules together** (756 shorts, 648 welded e-matches and a mistaken 3S
pack; worst figures are from an 85 °C start):
- U9 reaches 63 °C typical and at most 119 °C. As built, even with the rule, it reaches 233-293 °C.
- Q11 stays at or below 143 °C, and the P-FET at or below 107 °C.
- Without the out-computer rule, Q11 reaches 200-250 °C in up to 177 of 756 shorts. The latch is only
  half the fix.

**Lost fires it causes** (the Beetle case: 1.5 A armed board draw, assumed):
- A single 1-2 Ω e-match never lost a fire, at any corner.
- Fires are lost in these cases:
  - two e-matches in parallel on one channel, or two channels fired together, on packs softer than
    about 0.3 Ω;
  - 0.4-0.5 Ω igniters on 0.3-0.35 Ω packs;
  - a single 0.8 Ω e-match on a 0.6 Ω pack when hot.
- The 11 A x 5 tier cuts a parallel pair at 4.57 ms, before J-Tek's 10 ms minimum pulse, so the
  manual has to forbid parallel e-matches.

**Risks.**
- A tombstoned R151 removes the protection without any sign. A bridged one defeats the 30 A ALERT trip.
  Item 30 now checks both on every board.
- Q11's margin comes from one model only.
- After a cut, VBAT_CON overshoots to about 12.3 V, against the P-FET's ±12 V gate rating. See item 4
  and item 30's gate scope.
- While the latch holds, R73 (2.2 k 0402) dissipates 32 mW on 2S and 72 mW on a mistaken 3S, against
  62.5 mW. That is a 200 ms overload, probably fine; check R73's pulse rating, and include it in the
  IR check.
- None of this is bench-tested yet.

**The options not taken.**
- **An N-FET whose on-resistance is specified at 2.5 V of gate.**
  - Parts rated that way have a ±12 V gate, so the gate had to move from VBAT_CON to +3V3. That means
    the WSD3070DN33, Q13's emitter on +3V3, R139 1 k and R22 10 k.
  - Alone it fails. U9 stays cool, but 504-534 of 756 shorts never trip, so the faulted P-FET reaches
    360-548 °C and Q11 about 271 °C.
  - A much larger out-computer package makes it pass from a 25 °C start. From 85 °C it still fails:
    the P-FET reaches 164-182 °C and Q11 163-178 °C. That package's 7 A x 30 tier also cuts motor
    igniters.
  - It cannot be combined with the latch, because U9 then never desaturates.
- **Going back to the TPS2HC16-Q1 switches.** These cost about $10 a board more. This is the V2
  circuit.
- **The held-gate fix (BAT54 + 22 µF at Q13) on its own.** It is not safe: it keeps U9 ohmic but moves
  37-103 W into the faulted channel's P-FET and 13-48 W into Q11.

**Bench test before the order.** Use a V10 that is not a flight board: it has the same stage. Bodge
`R151` (22 k) from PYRO_GND to Q16's input, and fit a sacrificial U9.
- Supply: a 2S pack of the flight type through a 25 A fuse and a kill switch, plus 20-40 mΩ in series
  to stand in for the PH contacts. Measure Voc and the source resistance from a 1 Ω, 10 ms step.
- Loads on one J2 channel, through 15 cm or less of twisted 18 AWG: 1.0, 0.33, 0.22 and 0.10 Ω (50 W),
  then a copper link.
- Scope U9's drain-source voltage, U9's gate, Q16's input, VBAT_CON, INA_ALERT and a fired P-FET's
  gate.
- Results that confirm the latch:
  - On the hard loads, U9's drain-source voltage passes about 0.9 V and its gate falls within about
    20 µs.
  - PYRO_GND then stays near the pack until the fire line drops, and U9 comes back on about 40-55 µs
    after.
  - On the 1.0 Ω load, one clean 200 ms pulse, with no latch.
- Results that confirm the original finding, before the bodge: U9 above 1 V drain-source at under 30 A,
  with no ALERT.

The same exposure is on the flying V10s, so the item-21 out-computer rule should go into
`TR_BOARD_V10` too. The Mantis has the same stage, so its next revision should get the same latch
resistor. It is not drawn there yet.

### 2. Caliper a BMI-S-202-F frame before buying shields (tracker item 4)

- **What the catalog says.** Laird does draw this frame: the standard-shields catalog, printed p.8. Its
  lip is 1.00 mm TYP from the outer edge. With SH1 at (79.43, 130.105), the AE1 back pin pad (Ø2.2 at
  83.72, 124.29) clears the window edge by 0.335 mm at the top and 1.86 mm at the side.
- **The pin is safe either way.** The 0.8 mm pin itself stays in the window unless the lip reaches
  2.035 mm from the outer edge.
- **What nobody had noted:**
  - A cross-brace with a 6 mm center disc splits the opening into four windows. AE1's pad is in the
    upper-right one.
  - L14, C159, C160 and C69 sit in the upper-left window, with pads only 0.065-0.075 mm inside its
    edge. Rework of the 915 MHz trap under a fitted frame will be tight.
- **To do:**
  - Caliper the lip and the brace on a carrier V2 frame. If the window clears the pad by 0.2 mm or
    more, keep the two-piece plan.
  - If it does not, drop SH1 from the placement file and fit it by hand after the pin.
  - Record the result in fab notes block B5.
- **Not an order blocker.** No copper depends on it. But it is a five-minute check, and the frames are
  in hand.

### 3. Buy before ordering

- **TPS61094DSSR: one short.** On hand is 1 against 2 for two boards. U47 is in the power path: VIN is
  V_BUCK and VOUT is +3V3, and it bypasses input to output. A board without it does not power up. LCSC
  C3034939 has 9,589 in stock.
- **MMC5983MA:**
  - LCSC and JLC have no stock, and the inventory has no count.
  - Count what is on hand. If it is fewer than 2, buy at DigiKey or Mouser.
  - Put the distributor number in U3's fields.
- **C160 5 pF GRM1555C1H5R0CA01D:**
  - Sold out at LCSC. There is no inventory line and none on hand.
  - Use GJM1555C1H5R0BB01D (LCSC C161328), or buy the GRM at DigiKey.
  - Don't fall back to the 5.1 pF part on hand unless the trap is retuned (item 15).
- **GNSS parts shared with the PX100 carrier V3s:** ABSTS5A2, BMI-S-202-F/-C and X1G0054410304.
  - The 2 of each counted were bought on 11-27 for the two carrier V3s.
  - Earlier shields and TCXOs were never added to On hand, so the physical stock may be higher.
  - Count them, or add 1-2 of each.
- **SMF12A for CR4** (item 4). This needs a new inventory line.
- **Four planned reel buys LCSC can't fill:** 4 pF, 33 pF, 7.15 k and 27 R.
  - Change the planned source, or swap to in-stock equivalents. The ±2 % GRM1555C1H330GA01D is already
    on hand for 33 pF.
  - Log the 27 R reel in the inventory.
- **Prices:** refresh the priced BOM for U11 and U2 before quoting.

---

## Cheap fixes worth making before ordering

### Power and pyro

**4. Change CR4 from SMF10A to SMF12A (same land).**
- **The problem.** The SMF10A's breakdown is 11.1-12.3 V, so it conducts continuously on any full 3S
  pack (12.6 V), and on a 12 V bench supply. A J3 that takes any JST PH pack makes that a foreseeable
  mistake on a store product. The board looks dead (U19's OVLO keeps it off) while CR4 heats:
  - a nominal part (11.7 V) settles at 106-142 °C and 0.25-0.88 W;
  - parts in the lower half of the tolerance band, or any part on a 3S LiHV pack, pass the 150 °C
    junction limit.
- **What a short would do.** CR4 sits upstream of the shunt (J3, Q11, VBAT_Terminal, then CR4), so the
  INA230 trip never sees its current. Its feed is a 0.2 mm F.Cu track, 1.86 mm long. A hard short would
  most likely burn that track open beside J3 (about 20 A in 10 ms).
- **The fix.**
  - The SMF12A breaks down at 13.3-14.7 V and clamps at 19.9 V at 10 A, still under U19's 21 V and the
    P-FETs' −20 V. It does not conduct at 12.6 V above about −38 °C.
  - LCSC C123800 (MDD), 38,840 in stock, $0.03.
- **Trade-off.**
  - The worst modeled 2S hot-plug peak rises from 16.9 to 18.3 V.
  - In the stiffest, longest-lead corner of a hard short cut by the trip (0.05 Ω, 1 µH), the
    overshoot rises from 22.4 to 25.8 V. Both values are above U19's 21 V there.
  - With 0.12 Ω or more of source, or 0.5 µH or less, both parts keep it to 17 V or less.
  - The SMF11A is a middle option: about 1 V lower clamp, and only low-tolerance parts conduct at
    12.6 V (59-71 °C). Its LCSC stock was not checked.
- **Also update:** CR4's MPN, Dist_PN, Description and Notes; bom.csv row 18; the inventory; and the
  tracker's O3 line.
- The LoRa, PX100 and SDR boards fit the same SMF10A as a supply clamp. Check their input ranges the
  same way.

**5. Pyro FET footprint: window the drain paste and add a pin-1 mark (U6-U10 and U9).**
- **Paste.** The "TSON Advance_TOS" footprint pastes the whole 2.5 x 2.5 mm drain pad.
  - Against the WSD20L50DN33 drawing (Rev 3.0, p.7), the pasted copper reaches 0.49 mm past the drain
    metal and ends 0.28 mm from the source and gate leads.
  - That is 6.25 mm² of paste against 4.24 mm² of drain metal, under a leadless part.
  - A drain-source bridge puts that channel's output at VBAT_CON. It is safe while unarmed (3.4-3.8 mA
    through R73), but continuity reads open and the channel fires the moment U9 arms.
  - A bridge on U9 arms the board for good, and nothing can detect it.
  - Give pad 5 a paste aperture over the drain metal only, for example x −0.40 to 1.53, windowed to
    50-70 %. This is a footprint-only change.
- **History.** The same footprint and paste were on the built Beetle V1 and the Mantis V10 with no
  recorded bridge. No per-channel fire tests are recorded either. The AON7534 data sheet has no package
  drawing, so U9's part of this is unverified.
- **Pin 1.** There is no pin-1 mark on U6-U10 or U9. The F.Fab chamfer marks the pin-5 corner, which is
  wrong. Copy the Mantis V10's 0.2 mm dot, and add U6-U10 to fab note B12.
- **U8's gate track** runs under the package, 0.218 mm from the drain pad and 0.160 mm from the source
  pads. A hidden gate-drain bridge fires channel 1 on arming. While the area is open, route Net-(Q5-C)
  the way U6/U7/U10 are done: a via at the gate pad, then B.Cu. If it stays, meter it at first article.

**6. L11 (XRIM) terminals overhang copper.**
- The pads are 3.4 mm wide against the XRIM's recommended 4.10 mm. The land length and the gap match.
- The terminals overhang by 0.35 mm, onto a V_SCAP via and the B.Cu GND pour.
- Add a B.Cu keep-out under the 4.10 mm terminal outline plus 0.1 mm. Move the V_SCAP via about 0.3 mm
  in +y, then refill.
- If it stays, measure SCAP_SW and V_SCAP to GND after reflow at first article.

**7. U19's UVLO filter is shorter than a fire (optional).**
- C94 gives U19's UVLO about 0.1-0.18 s of deglitch. A sustained fault sag of 10 A or more trips U19's
  EN within 22-192 ms.
- U19 recovers 0.05-0.55 s after the pulse only if the pack rests at 7.4 V or more. Below that the
  board runs on hold-up and then goes dark.
- The item-21 rule bounds fault sags to about 5 ms, and item 24's resting-pack floor covers tired
  packs. Together they make a C94 change optional.
- If C94 is changed anyway, 22-47 µF covers the sags but delays plug-in turn-on to 0.5-2 s.

### GNSS

**8. Y3 (TG2016SMN stand-in) prints full TG2520 paste.**
- The paste is about 1.8x Epson's TG2016 land, under a part with four small terminals.
- Draw custom B.Paste apertures of about 0.5 x 0.65 mm at the inner corner of each pad: x 0.65-1.15 and
  y 0.20-0.85 from center, mirrored per pad. That is about 72 % of Epson's TG2016 land, inside the
  2520 pads.
- Add a JLC order remark that the 2016 part on the 2520 land is intended.
- The PX100 carrier V3 does the same ("centred on the 2520 lands"). If those carriers solder well, an
  X-ray or tilt check at first article is enough.

### Layout clean-up

**9. Re-add the J2 DRC exclusions.**
- All nine exclusions on origin/main are stale. Three name deleted parts (R145-R147), and six point at
  V2 positions. Seven courtyard errors are active.
- R15 is new to the lever band. Confirm it sits only under the lever tips, about 10 mm up, like
  R16/R17/R23.
- Then re-add the seven with the O7 comment, and delete the dead ones.
- The main checkout's `.kicad_pro` has an empty exclusion list. Make the change on a branch from
  origin/main.

**10. Routing rule.**
- Three segments are effectively zero length:
  - M_MISO on In5 at (85.48-85.73, 143.70);
  - V_SCAP on B.Cu at (93.09, 146.14).
- 86 segments are under 0.05 mm; V2 had 56.
- There are two new acute 45° joins.
- Other spots:
  - the TCXO_I jog left by C56's removal;
  - snap stubs on FL3-OUT.
- Net-(Q3-C) has 7 segments at 0.09 mm, against 0.10 mm in fab note A6 (JLC allows 0.09). Widening
  needs a nudge near R79. Otherwise change A6.
- Run Cleanup Tracks and Vias on a copy, diff it, re-route the two joins, refill, and rerun DRC.

**11. Hidden labels and silk.**
- SH1's reference shows on B.Silk over U3's pads. 98 F.Fab and 106 B.Fab `${REFERENCE}` texts are
  visible; they were there on V2 too. Hide or delete them, or drop the Fab layers from the plot.
- D11's polarity dot sits on H2's ring and gets clipped.
- J2 legend:
  - 'CMN' overlaps Q15's outline;
  - the pin-1 triangle sits on R81's pad;
  - the '2' is off-center;
  - the '4' needs 0.05 mm clear of its pad.
- An orphan '+', and C130's old horizontal outline (it stands upright now).
- The X/Y text is below the minimum height, and the logo has a library nickname error.
- Replace the vertical 'Batt' at J3 with '2S'. It is shorter, so it needs no new space.

**12. GPIO0 pull-ups (owner's call).**
- Neither S3 has an external pull-up on GPIO0. The strap relies on the internal weak pull-up across a
  17-20 mm net with three vias.
- Add 10 k (RC0402FR-0710KL, already on the BOM) at each pin: the out computer's to +3V3, the flight
  computer's to V_MCU_SWTCH.
- The checkers split on this between a cheap fix and a note. The 09-21 review raised it too (item 46).

**13. Optional.**
- **BLE stub.** Removing R148 left a 2.76 mm open stub to DNP C12, about 0.34 pF on the 4.3 nH match.
  Delete the dead branch, or move C12's pad to the junction at (93.65, 148.0).
- **In2 VBAT_CON neck.**
  - y 158.7 is still 2.06 mm. Moving the GND vias at (92.96, 158.76) and (92.96, 159.62) out of the
    strip gives about 2.6 mm.
  - y 137.87 is 2.24 mm; nudging the OSEL_SET via at (93.70, 138.02) widens it.
  - The old y 139.1 spot is now about 2.56 mm.
  - The item-21 rule removes most of the heating case either way.
- **INA_ALERT** runs on In2 0.23 mm from the edge for 16 mm. Pull it 0.1-0.2 mm in if In2 is touched.
- **Second GND via.** C144/R126 (the V_SCAP_ADC filter) hang on one GND via through a 0.3-0.4 mm neck.
  Add a second via if it fits.
- **H2 hardware.** D10 and D11 moved about 0.6 mm closer to H2. Use a small-head screw or a round
  standoff there.

### After the carrier measurement

**14. Confirm the carrier V3 trial covers the Beetle's values.**
- The carrier V3 PCB was ordered 11-26. Record its JLC Product Detail (JLC06161H-3313, ENIG, filled and
  capped vias), the stencil and paste, and the as-fitted parts.
- Y1 (TG2016SMN) and FL7 (ABSTS5A2) are already the stand-ins on main. Fit the Beetle values on one
  carrier, and keep the other on the tag values for comparison:
  - C61 100 pF;
  - C80 5 pF;
  - R23 27 R.
- Emulate the Beetle's shared rail in hold-up on a carrier:
  - Back-drive TP5, stepping 3.40 to 2.95 V while tracking, with a 130 mA load pulsed at 2 Hz.
  - Log C/N0, lock and clock drift.
  - In hold-up the Beetle's PX100 runs at or below its 2.97 V minimum.

**15. Set the 915 MHz trap values from that measurement.**
- L14 10 nH, C159 3 pF and C160 5 pF were sized with a lumped model. Board parasitics pull the notch
  below 915 MHz and the pole below L5. The parasitics are assumed ranges, not vendor data.
- Measure S21 through the carrier's J1 over 850-1300 MHz, with the trap fitted and bypassed.
- If it looks like the middle case, use L14 9.1 nH (LQW15AN9N1G00D) and C160 4.0 pF ±0.1 pF
  (GJM1555C1H4R0BB01D). Both are already on the BOM as L13 and C15.
- This is a value change only.

---

## Before the first flight (firmware)

**16. Make V3 the only Beetle out-computer build.**
- The default `-DTR_BOARD_M2=1` build is the V2 image: `TR_BEETLE_V3` defaults to 0 in config.h:56-57.
- On a V3 the V2 image puts CNVR on ALERT, which cuts every 200 ms fire pulse into windows of 0-0.31 ms.
  Whether a charge fires then depends on the igniter.
- Since V2 was never built:
  - Set `INA_ALERT_DRIVES_ARM_TRIP = true` with no `#if`.
  - Have `TR_BOARD_M2` stamp `-m3` and log "M3 (Tinker-Beetle V3)".
  - Rewrite the V2 comments in board_m2.h.
- **OTA check.** It compares the incoming image with the running image, not with the board. So a V3
  running `-m2` accepts more `-m2` and refuses the `-m3` fix. Take the expected suffix from the
  provisioned revision, and change Android's check the same way.
- **Provisioning.** Make "cmd 74 M3" a required bring-up step. Have the out computer refuse to arm, and
  flag a mismatch over BLE and LoRa, when the provisioned revision and the image disagree.
- **Build docs.** Every build instruction still gives `-DTR_BOARD_M2=1` with no V3 flag. Update them.

**17. LoRa receive enable.**
- The out computer never sets `rxen_pin`, so the E220's RF switch has no receive path selected.
  Receive runs through the switch's isolation.
- Add `lora_cfg.rxen_pin = config::LORA_RXEN_PIN;` before `lora_direct_backend.begin()`. The V9/V10
  headers need −1.
- Put the radio in standby before FC_EN_OC drops V_MCU_SWTCH, so RXEN is not left high into an
  unpowered E220.
- On the bench, scope GPIO42: high in receive, low in transmit and standby.

**18. Latch the ALERT trip.**
- LEN is 0 today (transparent). On purpose, so the 100 Hz Mask/Enable read cannot clear a trip.
- But that means a trip releases U9 at the next clean conversion, so a short chops at about 50 % duty
  until the 1 ms poll catches it: about 1.5-4 ms with a healthy out computer, unbounded if the poll
  stalls.
- In the guard word, for V3:
  - Set LEN.
  - Have the 1 ms poll read AFF and drop consent.
  - Stop the 100 Hz Mask/Enable read while consent is up.
  - Clear the latch only after `kHoldOffMs`.
- Also suppress Configuration writes while a trip holds. Per SBOS601B 7.3.3, a Configuration write
  clears the latch too, and `readINA230Power` writes Configuration whenever CVRF reads clear.
- Optional: run shunt-only mode 5, which caps the first-alert latency at about 280 µs.
- Add a unit test for the latch-and-clear sequence.

**19. Catch an INA230 reset.**
- A power-on reset during the guard silently disables the hardware trip.
- While guarding, read the Alert Limit register every 10 ms or so; 0 means a reset. Rewrite it and log
  it. Don't use a Mask/Enable read for this once item 18 is in.

**20. Tracker F1 (38 A).**
- F1 assumed the TPS2HC16's per-channel limit. With P-FETs, raising the trip gains nothing, and it
  widens item 1's untripped band.
- Close F1 for V3 with the trip at 30 A, or make the threshold per board. If it is raised anyway,
  kMaxConcurrentChannels and its asserts change too: three channels at 33.8 A fit under 38 A.
- Rewrite the pyro_fault_trip_policy.h header. Its premise is wrong for this gate drive: "73-130 mΩ
  loop, 60-115 A, a hard short always trips".

**21. Time-current rule.**
- Partial shorts of 0.1-0.6 Ω run the whole 200 ms at 7.5-29 A with U9 ohmic. No hardware option in
  item 1 sees them, and Q11 and the P-FET go out of rating.
- In the existing 1 ms poll, drop consent when the shunt reads 18 A or more on 2 consecutive polls, or
  11 A or more on 5 (absolute current, 2026-12-02 design pass). The 11 A x 5 tier alone leaves Q11 at
  153-156 °C from an 85 °C start; an I²t integrator sized to Q11 is the alternative. The model shows
  no cut within 3 ms of a legitimate single fire.
- Confirm the window with real e-match burn-open times on the bench. The flight log only bounds them to
  under about 10 ms.
- Keep the rule for `TR_BOARD_V10` too.
- **With the desaturation latch (item 1), the flight computer needs two rules as well:**
  - Fire one channel at a time, with at least 260 ms between pulses. A latched channel blocks any
    channel that overlaps it, so two channels with the same trigger fire about 460 ms apart. Today every
    channel whose trigger is met on the same pass fires together. Check this against the staging and
    air-start modes (PR #1881); I have not.
  - **2026-12-03, as built in #1900.** The owner's rule: an air start is never staggered. Deployment
    channels fire one at a time, 470 ms apart. Ascent channels whose triggers are met on the same pass
    fire together, and the out computer's 18 A and 11 A tiers stand down for that pulse; the 30 A trip
    and the latch stay. At most two igniters at once. Still open: such a pair on a pack softer than
    about 0.3 Ω can trip the latch (see "Lost fires it causes" under item 1).
  - Raise the arm before any fire line, and drop it only after the last one is low.
- Optional: log a latch event. A connected channel that is not firing reads open while armed and firing
  only if U9 is off. The firing channel's own continuity cannot show it, because its P-FET holds it high
  in every fire. On the V3 no processor sees ALERT.

**22. Pack-voltage check before arming.**
- `POWER_BUS_V_MAX` discards bus readings over 9.0 V. Above about 12 V a fired channel puts the
  P-FET's gate beyond ±12 V and Q13's input beyond −12 V.
- Keep readings above 9 V as valid, report them as an overvoltage state ("pack over 9 V, 2S only"),
  and refuse to raise OC_ARM_EN above 9.0 V.
- Report it over BLE as soon as the INA230 is readable, including on hold-up. A 3S pack passes 12.6 V
  for about 40-150 ms before the OVLO trips.

**23. Hold-up load shedding (tracker F3).**
- U18 has about 0.13 A of headroom at the worst 3.3 V load.
- VBUCK_OK reaches the flight computer, but no firmware reads it, and the out computer that drives LoRa
  has no VBUCK_OK input.
- Have the flight computer read it and send an "on hold-up" flag. The out computer then blocks LoRa TX
  and WiFi, and keeps the two transmitters mutually exclusive.

**24. Resting-pack floor.**
- Refuse to arm when the resting pack is under 7.4 V. Below that, a fire sag can latch U19 off (item 7).

**25. USB-OTG download.**
- USB-OTG download boot drives MTCK, MTDO and GPIO38 on both chips. Every USB flash fights the PX100's
  TX line and back-drives the flight computer's I2S pins.
- The pyro line it touches (FC GPIO38) is driven low, the non-firing level.
- Burn EFUSE_DIS_USB_OTG_DOWNLOAD_MODE on both chips at the first flash. USB-Serial-JTAG download still
  works. The burn is one-way, so make it a written production step.

**26. Trip-test image.**
- The shipped image cannot lower the trip for a bench proof, and the V3's hardware trip is invisible to
  firmware.
- Add a bench-only `-triptest` image (`-DTR_TEST_PYRO_TRIP=1`, following the `-cfgdrop` pattern). One
  BLE-only command, for the next fire test only, sets:
  - an ALERT limit override of 1-29 A;
  - a poll threshold override;
  - an optional INA230 reset delay.
- It refuses while in flight, with the rail off, or after landing.

**27. Smaller items.**
- **F4.** Every sensor driver uses SPI mode 0. Add the one-line reason (MMC5983MA). Optionally set the
  IMU's I2C/I3C disable bit.
- **F5 is done:** TR_BMP585.cpp:302 accepts the BMP581. Tick it.
- **Stale comments.** Update the flight computer's header comments to the V3 parts. Mark the out
  computer's "ALERT not connected" line as V2-only.

---

## Docs and BOM (one pass)

- **FABRICATION-NOTES.md and Dwgs.User block A are still V2.**
  - Retitle them V3, and say V2 was tagged but never ordered.
  - The via count is 792.
  - Remove the TPS2HC16 references: A3's "VBB pads", and B1's exposed-pad table. Each P-FET now has a
    6.25 mm² pad in one 100 % aperture, until item 5.
  - Add U6-U10 to B1 and B12.
  - A4's longest RF net is 9.9 mm.
  - Correct the lip text at lines 153-155, 241-244 and 257-258 (item 2).
  - State green mask in A8: U1's 0.10 mm webs are exactly JLC's green minimum.
  - Add a panel line to block B: "Rails on the two long sides only, mouse-bite tabs, no V-cut, no tab
    on the bottom edge or within 5 mm of C9/C10/C11." C11 sits 0.21 mm from the bottom edge, C9
    0.28 mm, C13 0.35 mm and C10 0.43 mm, each with the VBAT_CON pad outermost.
  - Add R10 next to J2.5 to the J2 hand-solder caution, with a continuity check between PYRO1_EXT and
    PYRO2_EXT.
- **plot_gerbers.sh on origin/main:**
  - It writes one mixed PTH/NPTH drill file. Add `--excellon-separate-th`.
  - It plots 31 layers. Restrict them to copper, mask, paste, silk and Edge.Cuts.
  - Add `--check-zones`.
  - A local fix exists but is uncommitted.
- **README:**
  - Rewrite the pyro section:
    - ALERT drives the Q15/Q16 trip;
    - there is no per-channel fuse;
    - PYRO_GND is J2 pin 1;
    - give the short-current figures from item 1.
  - Change "V2 ordered" to "tagged, never ordered or built".
  - TA2471A becomes ABSTS5A2, and the one-piece BMI-S-102 becomes the two-piece shield.
  - Add the input range: J3 takes a 2S pack, 6.4-8.7 V (LiHV 2S fine). A 1S pack won't start the board.
    Never connect 3S, 4S or a 12 V supply.
  - Add a V3 revision entry.
- **Schematic fields and notes:**
  - Q3-Q6 and Q12-Q16: the descriptions should read 2.2 k/47 k, EMT3 (SOT-416).
  - Put the Winsok and AOS data-sheet URLs in the Datasheet fields.
  - C2/C4 say "at U3" but sit at the barometer, U4. C151 says "at U4" but sits 13.7 mm from it.
    - This is a field error only. The MMC5983MA's VDD and CAP are tied inside the part, and C6 (22 µF)
      is 1.4 mm from CAP.
    - U4 already has C3, C150 and C5 close by.
  - Power-sheet hold-up note:
    - the divider is 49.9 k/180 k;
    - EN/MODE comes from the D13/D14 OR;
    - give F8's hold-up times, not 8.5 s at 190 mA or 5 s at 300 mA;
    - the charge draw on the V_BUCK side is 85 mA or less.
  - CR4's notes (item 4).
- **power-budget.md:**
  - The CP2 node is 2.80/2.13 V.
  - Use the hold-up times above.
  - The L5/C43 input-filter margin is smaller than stated; it still passes. Scope it at first article.
- **Other files:**
  - The `.kicad_dru` comment should read "B.Cu over In6 (GND)".
  - Retitle first-article-bringup.md as V1 history.
  - Mark arm-watchdog-rework.md's bench items "not fitted on V3".
- **Temperature statement** (tracker and website). The tracker says the 40 MHz crystal is the only part
  not rated to −40 °C. That is wrong:
  - FL2 (L1 SAW) is specified only to −10 °C, though rated to operate at −40 °C.
  - FL3 (L5 SAW) is rated −20 °C.
  - The −30 °C parts: Y2/Y4, the red D10, the green D6/D8 and J6 (USB).
  - J3 is rated −25 °C.
  - If −40 °C is a real requirement:
    - price ECS-400-10-37B2-CKN-TR;
    - use −40 °C green and red LEDs (Xinglight's UWC/UBC family is −40).
  - Otherwise state the cold limit as measured on the first board.
- **Inventory column H** still describes V2 (281 parts).
  - Bring back WSD20L50DN33 (13) and RC0402FR-07180KL (345) from the Retired tab.
  - Add lines for 27 R, 22 k, 1 % 13.7 k, 1 % 7.15 k, the 5 pF C0G and XL-1005UWC.
  - Zero the dropped lines.
  - Correct the quantities: for example, DTC123JETL is 7 per board, not 2.
  - The live sheet already follows open PR #1892 for four inductor lines.
- **Distributor fields.**
  - Fill Dist/Dist_PN from LCSC.
  - Set S1's maker to C&K, L4/L10 to LQW15AN2N2C10D and J8's maker to RF Solutions.
  - Use one name each for TI and Yageo.
- **Tracker:**
  - Replace the V2 fault-fire test (0.5-0.7 Ω while another channel fires 0.8 Ω, 200 ms) with item
    30's ladder. It is unsafe on V3, and the shipped firmware can't run it.
  - The BLE line should read L1 and C12.
  - Note the SMF12A's clamp trade-off on the O3 line.

---

## First-article checks (a V3 plan is needed)

There is no V3 first-article plan: first-article-bringup.md is V1. I suggest a
`first-article-v3.md` with the following.

**28. Before power.**
- Meter drain-source and drain-gate on U6-U10 and U9, including U8 pin 4 to its drain pad and pins
  1-3.
- Ask JLC for X-ray or AOI on U6-U10 and Y3.
- Measure L11's SCAP_SW and V_SCAP to GND.
- Meter each J2 pin to V_MCU_SWTCH and to its neighbor. Check that J2 seats flat.

**29. Image and supply.**
- Confirm the boot log reads "M3 (Tinker-Beetle V3)" with `-m3`, then provision with cmd 74 M3.
- Bench supply on J3 with a 0.3 A limit, no USB, no e-matches:

  | Supply | Expected |
  |---|---|
  | 4.2 V | dark, under 1 mA |
  | ramping up | U19 on at 6.73-7.19 V |
  | 8.7 V | normal start |
  | ramping up | off at 10.14-10.95 V |
  | step to 12.6 V | about 0.1 s pulse, then dark, CR4 cold |

- Hot-plug a real 2S pack on its normal leads, and capture the VBAT_CON peak at C9.

**30. Pyro, with resistor loads only.**
- INA_ALERT idles high (3.3 V through R150). Pulling it low must turn U9 off. This also catches a
  bridged R151: U9 then holds Q15's collector at about 0 V, and U9 stays on. Keep the pull short,
  because in that case Q15 sinks up to its 100 mA limit into U9.
- Check the latch on every board (suggested, not yet tried). With the arm down and no fire line on, feed
  J2 pin 1 from the pack voltage through 100 Ω (2 W). Then raise the arm. That needs a way to arm
  without firing, such as the item-26 test image.
  - A good board stays latched: PYRO_GND holds near the pack voltage, about 8 V on a full 2S.
  - If PYRO_GND falls to about 0 V, U9 has turned on, so R151 is open or missing. U9 then carries about
    80 mA.
  - Why these values (hand calculation): R151 gives Q16 about 290 µA of base drive. Holding U9's gate
    down against Q13 takes about 3.8 mA of collector current. A weaker source fails on a good board:
    2 V through 1 kΩ gives only about 16 µA.
- Fire-test into 1.0 Ω, then 0.8 Ω, on one channel, 10 A or less.
  - Use 25 W aluminum-housed loads, measured 4-wire.
  - Scope U9's gate or PYRO_GND: it should be one continuous 200 ms pulse, not bursts.
- Do a deliberate tired-pack run to see U19's behavior.
- Do shorts and partial shorts only on a sacrificial board, after item 1.
- Use the IR camera on:
  - y 158.7 (from the front) and y 137.9;
  - Q11, R72, U9, R73 and the fired FET.
- Scope the fired P-FET's gate after a fast cut. If VBAT_CON overshoot puts it past 12 V, add a 12 V
  clamp or a series R on Q16's collector.

**31. Hold-up.**
- Pull the pack while the receiver tracks and LoRa transmits, under a logging load that uses PSRAM
  heavily.
- Scope:
  - VDD_TCXO at C55. The PX100's 3.0 V TCXO regulator is in dropout, and the TG2016's floor is 2.66 V.
  - VDD_SPI at C162/C163.
  - +3V3 at both chips.
- Log C/N0, cycle slips, clock drift, cache, PSRAM and brownout events until the hold-up ends.

**32. GNSS.**
- Log C/N0 per band and constellation on open sky beside a carrier:
  - with LoRa off, at 12 dBm and at 22 dBm;
  - with USB connected and unplugged;
  - with both ESP32s active.
- Watch B1I: an ESP32 crystal harmonic lands in it. If B1I is low, firmware can drop it.
- Measure AE1's S11 through the C157/C158 pads. Taoglas tunes the patch on a 70 x 70 mm ground plane,
  and this board is 27 mm wide.

**33. Clocks and power.**
- Cold-start the flight computer's crystal: soak at −20 °C or lower and power-cycle 50 times.
- Check the out computer's 40 MHz offset from a TX tone. If it is above +10 ppm, step C20/C22 to 15 pF.
- Scope U18's AVIN on a 0.1-to-0.8 A step on +3V3 with the pack at 6.5 V. If it rings, add an R-C
  damper.
- Check the magnetometer calibration on the finished board, on battery.

---

## Notes (no action needed for the order)

- **Y3 drive.** It drives TCXO_I directly over 12.2 mm, with no DC-cut capacitor or refit pad since
  C56 went. The carrier runs the same way. Scope TCXO_I at U5.4 at first article.
- **Continuity checks.**
  - They can't see a U9 short failure, because PYRO_GND is not sensed.
  - On USB power only, the readings are ambiguous. In the app, treat "open" on a connected match as a
    fault.
- **J3 current.** J3 (JST PH, rated 2 A) carries all fire current. This is the owner's choice; include
  J3 in the bench short test.
- **Supercap peaks.** C130's hold-up discharge reaches its listed peak-current figure. Record this in
  the hold-up note so it isn't mistaken for an oversight.
- **Coupling.** The new pyro-line coupling on In2 and INA_ALERT's parallel runs can only add falling
  edges, and those disarm. They are benign.
- **Clock harmonics.** These were computed by frequency only. They are covered by the item-32 test.

## Checked and fine

- **The V2-to-V3 change audit.** Every added, removed or renamed part and net traces to a commit.
  - Removed parts left no orphaned copper.
  - The board's fields match the schematic's (0 mismatches).
  - FL3's land and pinout are identical to the TA2471A's, and R61's stand-in uses the same land.
- **Pyro, normal fire at 9.6 A:**
  - P-FET gate at −7.3 to −8.3 V, about 1.0-1.4 W for 200 ms;
  - U9 at 6.4-8.1 V of gate, ohmic at 8.5 mΩ;
  - the drivers saturate hard;
  - Q13's input stays inside −12 V.
- **Pyro, other checks:**
  - ALERT polarity and power-on state: Q15 is off at reset.
  - EMT3 pinout.
  - The fire pins have no pull and are held off by R78-R81 plus the internal 47 k.
  - The fire path is via-free.
  - A stuck driver or shorted P-FET while unarmed passes 3.4-3.8 mA through R73.
- **V3 firmware target.**
  - `TR_BEETLE_V3` writes SOL only and never puts CNVR on the pin.
  - The trip policy constants match their asserts.
- **Power:**
  - U19 thresholds: UVLO 6.955/6.376 V, OVLO 10.585/9.703 V, current limit 0.914 A.
  - Q11's reverse blocking.
  - U21's switchover ratios.
  - U18's straps.
  - U47's codes: OSEL 3.0 V, VCHG 2.5 V, ICHG 100 mA with R136 22 k.
  - U47's EN/MODE OR.
  - L11's inductance and saturation (8.5 A against about 3.4 A peak).
  - U30's soft start.
  - The VBUCK_OK divider (2.71 V, inside ATTEN3).
  - Every 8.4 V capacitor is rated 16 V.
- **GNSS:**
  - The PX100 hookup matches SkyTraq's reference.
  - R25 27 R leaves V_LNA 2.63-2.80 V in hold-up.
  - Y3's pin map on the 2520 land.
  - FL1 and FL3 pinouts.
  - The RF lines are about 54 Ω closed-form (the 11-24 field solver gave about 50 Ω).
  - Gaps to the B.Cu GND are at least 0.200 mm.
  - Stitching: the longest unstitched run is 3.55 mm, about λ/30.
  - AE1's keep-outs are now 1.5 mm on every inner layer.
  - The L13 fix is intact: U13-RFIN is 1.73 mm.
  - The LoRa feed and its fence are unchanged.
- **Processors:**
  - Pin maps match pin-budget.md and both firmware headers.
  - Straps, CHIP_PU RC, VDD_SPI caps, exposed-pad vias (9 and 8), USB switching, and the ADC power-up
    rule.
  - The NAND and LoRa control pins.
  - The antenna offset {28, 3, 8} mm is still valid.
- **Layout for manufacture:**
  - The stack, the 0.05 mm via ring and the 0.15 mm via-to-copper minimum are the same as on the built
    Mantis V10.
  - Hole and NPTH clearances; the outline; copper to edge of at least 0.200 mm.
  - Fiducials; mounting-hole spacing; rev V3 on every sheet and the silk.
  - The paste area ratio is at least 0.75 on the front.
  - Front parts hold in the second bake.
  - Tombstone ratios are the same as V2.
- **Layout, electrical:**
  - No fill islands.
  - In1 and In6 are each one piece.
  - The per-channel In2 resistance improved on every channel. The whole strip is 19.84 mΩ (V2:
    20.62 mΩ).
  - Battery entry and decoupling are unchanged except the new pyro bulk caps.
- **BOM:**
  - All 23 LCSC codes resolve to the stated MPN.
  - Value text matches every MPN.
  - Every pF capacitor is C0G.
  - The LED colors match their parts.
  - Y1's 12 pF load suits its 9 pF crystal.

## Corrections to earlier figures

- **TCXO supply (11-24 review, lines 369-370).** It said "the TCXO itself runs to 1.7 V". That is the
  family range. The fitted MCGNNM part is rated 2.66-3.465 V, so the PX100 regulator's dropout in
  hold-up does matter (item 31).
- **Shield lip (fab notes, 11-24 review).** They say "Laird does not draw the lip" and give 0.135 mm.
  The catalog draws a 1.00 mm lip from the outer edge, which gives 0.335 mm (item 2).
- **Short-current premise.** "60-115 A for 0.1-1 ms, then a trip", and the trip-policy header's
  "73-130 mΩ loop", don't hold with this gate drive (item 1).
- **Tracker F1** (38 A) assumed TPS2HC16 current limits (item 20).
- **Tracker fault-fire test** is unsafe on V3 (item 30).
- **The −40 °C statement** (Docs section).
- **A first-pass reading of AON7534 Fig 9 was wrong.** At 3 V the 100 µs line is about 75 A and the
  1 ms line about 26 A, not 42 A and 17 A. These are constant-power lines that agree with Fig 10. The
  corrected figures are used above.
- **The In2 neck at y 139.1** is now about 2.56 mm, measured as the filled-polygon width across the
  current path. One reviewer measured 2.9 mm or more by a coarser method.
- **The one refuted finding.** One reviewer said the PCB title block has no title or date. Both
  checkers refuted it.
