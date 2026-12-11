# Servo adapter — fabrication and assembly notes

> **These notes are for the V2 order (tag `servo-adapter-v2.1.0`), measured on the as-ordered board on
> 2026-12-11.** V2 is the board #1476 left: four 22 µF 0805s, the 330 µF polymer tantalum `C5` and
> 330 Ω series resistors `R1`–`R4` on the four servo signals. Before ordering, the owner then fixed it:
> - `R13` and `D1` moved 0.285 mm off `C5`.
> - The top-edge GND via moved in from the edge.
> - `J1`'s "G" labels moved.
> - The board-name text, which overlapped `J1`'s pads, came off.
>
> `servo-adapter-v2.0.0` tags the board before those fixes. It was never fabricated; don't order it.
>
> Copper changed after `servo-adapter-v1.0.0` (5e3a4268, 1210 capacitors, no `C5`, no `R1`–`R4`), so this
> is a new major. The title block reads V2. The silkscreen carries no board name or revision.
>
> V1 never had a fab package in the repo; don't reuse the July 2026 V1 gerbers from outside it.
>
> Standing rule: **never send this file to a fab house or an assembler with a `<TBD>` in it,** and after
> any layout change re-check every number here against the board.

**Paste the block below into the fab's order notes verbatim.**

It exists because none of it can travel in the design files: surface finish, via treatment and inner copper
weight are absent from the gerbers, the Excellon drill file, IPC-2581 and ODB++, and the board file declares
no finish at all (`copper_finish "None"`). Stencil thickness, the area-ratio floor and the paste-coverage
convention are repo-wide and live in
[`hardware/SOLDER-PASTE-CONVENTION.md`](../../SOLDER-PASTE-CONVENTION.md) (#959, #906).

---

```
TINKERROCKET SERVO ADAPTER V2 - FABRICATION NOTES
BOARD 24.35 x 16.39 mm, 4 LAYER, 1.6 mm NOMINAL.

1. STACKUP: ANY JLCPCB STANDARD 1.6 mm 4-LAYER TEMPLATE,
   1 oz OUTER / 0.5 oz INNER. NOT IMPEDANCE-CONTROLLED - NO TRACE
   ON THIS BOARD DEPENDS ON THE STACK. In1.Cu, In2.Cu AND B.Cu ARE
   SOLID GROUND. F.Cu CARRIES THE SUPPLY POUR AND ALL SIGNALS.

2. SURFACE FINISH: LEAD-FREE HASL. THE FINEST SMD PARTS ARE 0402;
   THERE ARE NO FINE-PITCH OR LEADLESS ICs.

3. VIAS: 14, ALL GROUND, 0.80 mm PAD ON 0.50 mm DRILL, TENTED BOTH
   SIDES - THE MASK ARTWORK HAS NO VIA OPENINGS. NO VIA IS INSIDE
   AN SMD LAND.

4. HOLES, ALL PLATED: J1 6 x 1.40 mm (2.40 mm PADS), J2 AND J3
   12 x 1.10 mm (1.65 mm PADS), VIAS 14 x 0.50 mm.
   NO NON-PLATED HOLES, NO SLOTS, NO CASTELLATIONS.

5. MINIMUM ANNULAR RING: VIAS 0.15 mm (0.80 / 0.50); J2, J3
   0.275 mm (1.65 / 1.10); J1 0.50 mm (2.40 / 1.40).

6. MINIMUM TRACK 0.40 mm. MINIMUM SPACING 0.20 mm (A SIGNAL TRACK
   TO A GROUND VIA BY J3); POURS 0.25 mm. MINIMUM SMD PAD GAP
   0.32 mm. HOLE TO HOLE 0.69 mm MINIMUM, MEASURED HOLE EDGE TO
   HOLE EDGE.

7. COPPER TO BOARD EDGE: 0.50 mm MINIMUM (POURS); PADS 0.525 mm,
   VIAS 0.57 mm. ROUTED OUTLINE.

8. SOLDER MASK: MINIMUM DAM 0.32 mm (R13 TO D1, BOTH ENDS).
   SMD AND J1 OPENINGS ARE 1:1 WITH COPPER; J2/J3 OPENINGS ARE
   0.10 mm LARGER ALL ROUND.

ASSEMBLY - STENCIL
STENCIL FOIL 0.10 mm (4 mil), FLAT - NO STEP. TOP STENCIL ONLY.
LASER CUT, ELECTROPOLISHED AND NANO-COATED.
TIGHTEST APERTURE: R1-R4 AND R13 (0402) 0.54 x 0.64 mm,
AREA RATIO 1.55 AT 0.10 mm. NO BOTTOM PASTE.

ASSEMBLY - PARTS
- C5 IS A POLYMER TANTALUM. ITS BAND (+) GOES ON PAD 1, THE END
  WITH THE SILK BAR, FACING C4. REVERSED, IT FAILS SHORT ACROSS
  THE SERVO SUPPLY.
- D1: CATHODE (PAD 1, SILK DOT) TOWARD C5.
- J1, J2, J3: THROUGH-HOLE, HAND-SOLDERED AFTER REFLOW. NO PASTE.
```

---

## Why each item is here

**1 — stackup.** The board file declares a generic 0.1 / 1.24 / 0.1 mm FR4 stack with 1 oz on all four layers. Nothing
depends on it: there is no RF line and no impedance requirement, and the inner layers are ground planes only, so JLC's
standard 0.5 oz inner copper is enough. The `.gbrjob` still says 1 oz inner; the order form governs.

**2 — finish.** The board file declares none. Nothing here needs ENIG: the parts are 0402s, 0805s, one E-case tantalum
and three through-hole headers. ENIG is also acceptable if it costs nothing.

**3 — vias.** The artwork tents every via (front and back `tenting` set, no mask opening at any via), and none sits in a
land. JLC tents 4-layer vias by default; this line makes it explicit.

**4–8 — minimums.** Measured on the as-ordered board on 2026-12-11 (pcbnew, the kicad-cli drill files and a DRC rerun
at a wide clearance for the actual values). The owner's fix moved the GND via that sat 0.49 mm from the top edge to
(90.95, 70.63), so nothing breaks the board's 0.5 mm edge rule any more. The nearest copper is now the pours at 0.50 mm,
`R13` pad 2 at 0.525 mm and a via at 0.57 mm. Mask openings are 1:1 with the SMD pads, so the minimum dam is the minimum
pad gap.

**Stencil.** The repo default, 100 µm. The tightest apertures are the five 0402 resistors' 0.54 × 0.64 mm rounded
rectangles (0.135 mm corner radius): AR 1.55 at 100 µm (1.46 as a sharp rectangle). Nothing here needs a foil thinner
than 222 µm (sharp rectangle; 235 µm for the actual aperture), so 100 µm is the fleet default, not a board constraint:
it keeps the board from being built to a foil chosen for another one by accident, which is the failure #959 opens
with. `F.Paste` has 22 apertures (`C1`–`C5`, `D1`, `R1`–`R4`, `R13`), all 1:1 with their pads; `B.Paste` has none.

**Parts.** V1 had no polarised part. `C5` makes a reversed supply destructive: a reversed polymer tantalum fails short.
`C5` runs at 6.4–8.4 V, 53 % of its 16 V rating. `D1` reversed only stays dark.

**Tight spots.** `D1` pad 1 (GND) to `R13` pad 1 (LiPoPos) is 0.32 mm, with a mask dam. Inspect it after reflow: a
bridge there shorts the servo supply. `C5` pad 2 to `R13` pad 1 was 0.297 mm before the owner's fix; it is now
0.58 mm.

**`J1` and the parts beside it.** `J1`'s footprint names the TE 826576-6 (3.96 mm unshrouded pin strip). Its housing,
6.4 × 23.1 mm on standoff feet (TE drawing C-826576), covers x 73.05–96.15, y 73.45–79.85 on this board. `C5` and
`R1`–`R4` sit inside that outline, so a TE header cannot be seated on the top side over them: fit wires soldered into
`J1`'s 1.40 mm holes, or a header from the back. The 826576 is unkeyed, so a plug can go on
rotated 180°, which reverses the supply across `C5`. DRC reports these as courtyard overlaps: `J1` against `C1`–`C5`
and `R1`–`R4`, 9 in all. `C1`–`C4` are only inside the courtyard, not under the housing.
