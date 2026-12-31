# Tinker-Base (base station) — fabrication and assembly notes

> **These notes are for the V2 order (tag `tinker-base-v2.0.0`), re-measured on the as-ordered
> board on 2026-12-11.** They replace the V1 notes (tag `tinker-base-v1.0.0`, f85acb89), which
> stay in git history at the tag. V2 drops V1's WLCSP boot flash for an in-package-flash
> ESP32-S3FH4R2, adds the SOP-8 log flash `U23`, the INA230 `U24` and its shunt `R62`, the
> all-SMT GCT USB-C `J2`, the fixed 3.3 V TPS62152 `U9`, the open-frame MYOUNG holder `BT2` and
> the Molex chip antenna `U15` with a top-layer-only void. No via sits in any pad on V2.
>
> **The board in work is V3** (2026-12-26): `J8` is the right-angle through-hole SMA jack
> SMA.F.RA.TH.PCB (footprint `SMA_Yiwei_SMA-RA-TH-PCB_Horizontal`), placed at the top edge on
> 2026-12-27. The board grew 2.0 mm at that edge, to 30.27 x 92.50 mm, and the radio `U16` and the
> cell protection parts changed places, so the board size and the via count below (now 294) are
> the V2's. Every line below that names `J8` describes the V2's edge-launch connector: the surface
> finish note, the hand-work note and the bottom-paste note. Rewrite them, and re-check every number
> here, before a V3 order. V3 also drops the 32 kHz crystal `Y1` and its load caps `C2` and `C4`
> (2026-12-27), so the minimum-track line that names the 32 kHz crystal describes the V2.
>
> Standing rule: **never send this file to a fab house or an assembler with a `<TBD>` in it,**
> and after any layout change re-check every number here against the board.

**Paste the block below into the fab's order notes verbatim.**

It exists because none of it can travel in the design files. Surface finish, via treatment, the deliberate antenna void
and the assembly steps are absent from the gerbers, the `.gbrjob`, the Excellon drill file, IPC-2581 and ODB++. Written
text is the only channel to the fab. Stencil thickness, the area-ratio floor and the paste-coverage convention are
repo-wide and live in [`hardware/SOLDER-PASTE-CONVENTION.md`](../SOLDER-PASTE-CONVENTION.md) (#959, #906).

---

```
TINKERROCKET TINKER-BASE (BASE STATION) V2 - FABRICATION NOTES
BOARD 30.3 x 90.5 mm, 4 LAYER, 1.6 mm NOMINAL.

1. STACKUP: JLCPCB JLC04161H-7628, 1 oz OUTER / 0.5 oz INNER. BUILD TO
   THIS TEMPLATE; THE RF TRACE WIDTHS ARE DRAWN FOR IT.

2. SURFACE FINISH: ENIG. REQUIRED FOR THE 0.4 mm PITCH QFN-56 (U3), THE
   0.5 mm PITCH QFN-16s (U9, U24), THE USB-C RECEPTACLE (J2) AND THE
   EDGE-LAUNCH SMA (J8).

3. VIAS: 302, ALL 0.45 mm PAD ON 0.30 mm DRILL, THROUGH, TENTED BOTH
   SIDES. NO VIA IS IN ANY SMD LAND, U3'S THERMAL PAD INCLUDED, AND NO
   VIA RING TOUCHES AN SMD LAND'S MASK OPENING.

4. RF TRACES: 0.36 mm ON F.Cu WITH A 0.15 mm GAP TO THE GROUND POUR,
   OVER In1.Cu GROUND, DRAWN FOR 50 OHM ON THIS STACKUP. DO NOT ADJUST
   WIDTHS.
   *** THE 2.4 GHz CHIP ANTENNA U15 AT THE LEFT EDGE HAS A DELIBERATE
   COPPER-FREE WINDOW ON F.Cu ONLY, 4.0 x 3.7 mm, RUNNING OUT TO THE
   BOARD EDGE. DO NOT FILL IT. In1, In2 AND B.Cu ARE SOLID UNDER IT
   BY DESIGN. ***

5. SOLDER MASK: THE DAMS BETWEEN U3'S 0.4 mm PITCH PINS ARE 0.07 mm.
   U24 (0.5 mm PITCH QFN-16) HAS 0.08 mm BETWEEN PINS, 0.07 mm FROM ITS
   PINS TO ITS EXPOSED PAD AND 0.03 mm AT ITS CORNERS. IF THESE CANNOT
   BE HELD, GANG THE OPENINGS RATHER THAN SHRINKING THE PADS.

6. MINIMUM ANNULAR RING: VIAS 0.075 mm (0.45 / 0.30); COMPONENT HOLES
   0.275 mm (S1). BT2'S TWO TABS ARE PLATED SLOTS, 1.6 x 2.6 mm IN
   2.8 x 3.6 mm PADS (RING 0.50 mm).

7. MINIMUM TRACK AND SPACING: 0.10 mm.

ASSEMBLY - STENCIL
STENCIL FOIL 0.08 mm (3 mil), FLAT - NO STEP. TOP STENCIL ONLY.
LASER CUT, ELECTROPOLISHED AND NANO-COATED.
TIGHTEST APERTURE: U24 EXPOSED-PAD CORNER PANES, 0.28 mm CHAMFERED
SQUARES, AREA RATIO 0.83 AT 0.08 mm (0.66 AT 0.10 mm, ON THE IPC-7525
FLOOR OF 0.66).

ASSEMBLY - PLACEMENT
- FIDUCIALS FID1-FID3, TOP SIDE.
- U9 MUST BE TPS62152RGTR, LCSC C2070611. DO NOT SUBSTITUTE TPS62150,
  TPS62151 OR TPS62153: SAME FOOTPRINT, WRONG OUTPUT.
- U9 (TPS62152) AND U24 (INA230) ARE THE SAME 3 x 3 mm QFN-16 PACKAGE.
  CHECK THE MARKING ON BOTH.
- C5 IS DO-NOT-FIT.

ASSEMBLY - THROUGH-HOLE AND HAND WORK
- J8 (EDGE SMA): FIT AFTER REFLOW, FLANGE AGAINST THE BOARD EDGE, CENTRE
  PIN AND BOTH GROUND LEGS SOLDERED.
- S1 (PANEL PUSHBUTTON), D6 AND D9 (3 mm LEDs): TOP SIDE, THROUGH-HOLE.
- S1'S TWO LOCATING POSTS PROTRUDE ABOUT 1.2 mm BELOW THE BOARD, UNDER
  THE CELL: THE HOLDER IS AN OPEN FRAME. TRIM THEM FLUSH, AND CUT THE
  LEADS OF S1, D6 AND D9 SHORT, BEFORE FITTING BT2.
- BT2 (18650 HOLDER, MYOUNG BH-18650-A6AJ012): BOTTOM SIDE. ITS TWO
  SNAP POSTS COME THROUGH TO THE TOP SIDE - DO NOT TRIM THEM. ITS KEY
  PEG FITS ONE WAY ONLY: + (PAD P) AT THE USB-CONNECTOR END, - (PAD N)
  AT THE ANTENNA-CONNECTOR END. SOLDER BOTH TABS ON THE TOP SIDE, NO
  SOLDER BRIDGE: PAD P IS 0.44 mm FROM R15, 0.72 mm FROM R14 AND
  1.02 mm FROM J2'S PADS; PAD N IS 0.39 mm FROM U16'S PAD 7. SOLDER
  THE + TAB WITH THE IRON OFF R62 (1.07 mm AWAY, TIED TO PAD P BY A
  WIDE TRACK) AND OFF R15.
```

---

## Why each item is here

**1 — stackup.** Both RF lines are 0.36 mm grounded coplanar waveguide over a 0.2104 mm 7628 prepreg. That width is only
50 Ω (45–50 Ω with copper thickness) on this exact stack, so a different template changes the match. The stackup block
in the board file is unchanged from V1.

**2 — finish.** The finish reaches the `.gbrjob` only as a string that is easy to miss. HASL's coplanarity is wrong for
the 0.4 mm QFN-56 and the two 0.5 mm QFN-16s.

**3 — vias.** No via sits in any pad on this board (owner's rule). `U3`'s exposed pad reaches In1 through 22 GND vias in
the pour ring around it, 0.3–0.7 mm from its edge, instead of V1's nine in-pad vias. Measured 2026-12-11: no via ring
overlaps any SMD pad copper or mask opening, custom `F.Mask` polygons included; the closest ring is 0.030 mm (the GND via
at (57.34, 183.33) beside `U24`'s pins) and the closest hole 0.105 mm.

**4 — the antenna window.** Molex's 47948-0001 application note (PS-479480001 §9.3) wants no copper on the antenna's own
layer and lets the planes below stay. The void is the rule area (47.45, 147.77)–(51.454, 151.48), open to the board edge
at x 47.4. Inside it on F.Cu are only `U15`'s four pads, the feed track and the half-rings of the x 51.4 fence vias.
In1 (GND), In2 (+3V3) and B.Cu (GND) are solid under it. A CAM operator who sees a void in the top pour may fill it.

**5 — mask dams.** The ESP32-S3 footprint's pin openings leave 0.07 mm between neighbours, under the usual 0.10 mm
minimum; the Tinker-Beetle was built with the same footprint and a ganged opening. `U24`'s INA230 footprint (the one the
Beetle uses) leaves 0.081 mm between pins, 0.067 mm from pins to the exposed-pad openings (16 places) and 0.029 mm at the
four corner pin pairs. `U9` (0.104 mm), `J2` (0.10 mm) and `U22` (0.125 mm) need nothing.

**6, 7 — minimums.** Declared up front so the order doesn't sit in DFM review. The minimum track (0.100 mm) is on
`CHIP_PU`, the 32 kHz crystal, `C3`, `ISET` and `U24`'s sense taps; the minimum spacing (0.100 mm) is in several places.

**Stencil.** `U24`'s exposed-pad corner panes set the foil: 0.0692 mm² chamfered squares, perimeter 1.043 mm, AR 0.83 at
80 µm and 0.663 at 100 µm. Next come `U3`'s 0.65 × 0.22 mm pins (AR 1.03 at 80 µm, 0.82 at 100 µm), `U24`'s
0.80 × 0.23 mm pins (1.12 / 0.89) and `U9`'s 0.86 × 0.26 mm pins (1.28 / 1.02). `U15`'s pads are 0.86 mm squares (AR
2.70 at 80 µm). Exposed-pad paste coverage: `U3` 55 %, `U9` 57 %, `U22` 87 %, `U24` 40 %; those windows are paste
polygons or paste-only pads, so plot from the board. Every other aperture matches its pad 1:1. The only bottom-side
paste apertures are `J8`'s two ground pads, and `J8` is hand-fitted, so no bottom stencil is needed.

**Assembly.**
- **`U9`:** a TPS62150/1/3 fits the same land and regulates to the wrong voltage. A V1 board ran its 3.3 V rail at
  6.4 V, probably from a substituted part.
- **`BT2`:** both tabs are soldered on the top side, among SMD parts. A bridge from pad P to `R15` pad 1 puts the cell on
  the USB host's CC2 pin; a bridge from pad N to `U16` pad 7 shorts B− to P− and bypasses the protection FETs. `R62`'s B+
  pad is on the same net and tied to pad P by a 0.8 mm track, so the tab's heat will reflow it.
- **`S1`, `D6`, `D9`:** their posts and leads land inside the open-frame holder's 20.7 mm outline, under the cell. DRC is
  silent because `npth_inside_courtyard` is ignored on this board.
- **Snap posts:** the one at (71.1, 121.53) is 0.41 mm from `U16`'s pads 13 and 14. At first article, check that its
  barb clears those joints.

See [`README.md`](README.md) *Status* for the V2 changes and
[`design-review-2026-09-28.md`](design-review-2026-09-28.md) for the V1 evidence that still applies.
