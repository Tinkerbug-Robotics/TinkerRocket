# Board versioning

Semver's fields don't map onto a PCB by themselves, so this defines what each one
means physically. The question every field is trying to answer is: **do I need to
order new boards, or just different parts?**

## What the fields mean

| field | meaning | do I need new bare boards? |
|---|---|---|
| **major** | copper changed — layout, netlist, footprints, stackup | **yes** |
| **minor** | BOM only — component values or MPNs, identical gerbers | no |
| **patch** | documentation, silkscreen text, metadata, field tidy-ups | no |

Worked examples from the LoRa V3 pre-fab review:

- adding C14 and C18 → **major**, new copper
- 18 pF → 12 pF crystal caps, capacitor MPNs, the C97 revert → **minor**, same board, different reel
- correcting a review document or a `Datasheet` field → **patch**

A board that has never been fabricated stays at `major.0.0` while it is being
worked on; roll major only when a *previously fabricated* revision is superseded.

## Where the version lives

**Git tags are authoritative.** A version committed to a file describes a commit
that cannot include it — the hash changes when you commit. Tags avoid that.

```
tinker-mantis-v<semver>                      v10.0.0 ordered; V11 in work. Earlier: rocket-computer-v9.0.0
tinker-beetle-v<semver>                      v3.0.0 ordered 2026-12-11; V4 in work. Earlier: v2.0.0 (d24524e8, #1815, 2026-11-25), rocket-computer-mini-v1.0.1
tinker-base-v<semver>                        v2.0.0 ordered 2026-12-11; V3 in work. Earlier: v1.0.0 (f85acb89, #1546, ordered 2026-09-29)
lora-daughterboard-v<semver>                 v4.0.0 ordered (4a7904c3) and built; V5 in work. Earlier: v3.0.0
gnss-sam10m8-18mm-hv-v3.0.0
gnss-px1105r-18mm-hv-v1.0.0                  the PX1105R version of the SAM-M10Q carrier; V1 (4-layer, 1.2 mm) released 2026-10-12, not yet fabricated
gnss-px100-18mm-hv-v3.0.0                    the PX100 version of the carrier; V3 (6-layer, the Tinker-Beetle V2 GNSS section) released 2026-11-25; V4 in work. Earlier: v1.0.0 (4-layer SMA-fed prototype, ordered 2026-10-23); V2 ordered 2026-11-03, never tagged
base-station-v5.0.0                          hardware/legacy/
gnss-px1105r-18mm-highpower-ext-ant-v2.0.0   hardware/legacy/; the Space Bug; V3 laid out, not yet tagged
servo-adapter-v2.1.0                         hardware/legacy/; ordered 2026-12-11. Earlier: v2.0.0 (c60166ee, never fabricated), v1.0.0 (5e3a4268)
gnss-sdr-dev-v0.0.0                          the GNSS SDR development board; now in the private gnss/ submodule
```

Per-board prefixes because the boards revise independently. The format matches
the existing `android-vX.Y.Z` convention: lightweight tags, `<board>-v<semver>`,
where `<board>` is the folder name.

**The product-line boards were renamed on 2026-09-24** — `rocket-computer` to
`tinker-mantis`, `rocket-computer-mini` to `tinker-beetle`, `base-station-mini`
to `tinker-base`. Tags are never renamed: a revision fabricated before that day
keeps its tag under the old name, and at that tag the board is in the old
folder (`git show rocket-computer-v9.0.0:hardware/rocket-computer/bom.csv`).
The next fabrication of each gets the new prefix, continuing the same version
numbers: the Tinker-Mantis V10 is `tinker-mantis-v10.0.0`, and the Beetle's next
is `tinker-beetle-v2.0.0`. `tools/plot_gerbers.sh` searches both prefixes, so
provenance is unbroken across the rename.

**The silkscreen carries the marketing version only** — `V3`, not a git hash.
There is no room on a 22 × 27.5 mm board, and the fab does not need it there.
That string is single-sourced through the PCB title block:

```
(title_block (rev "V3"))          <- the one place it is written
(gr_text "LoRa ${REVISION}")      <- silkscreen references it
```

KiCad resolves `${REVISION}` at plot time, including from `kicad-cli`, so the
artwork is unchanged — verified by identical stroke counts across all five boards
before and after the switch.

**Full provenance goes in the gerber package, not on the board.**
`tools/plot_gerbers.sh` writes a `README.txt` beside the gerbers carrying
`git describe --tags --always --dirty`, so every plotted set says exactly which
commit produced it, and says `-dirty` if the tree had uncommitted changes.

## Releasing a board

1. Clear DRC (`--severity-error --schematic-parity`) and
   `tools/check_board_parity.py`, which CI also runs on every change to
   `hardware/`. DRC parity looks footprints up by reference, so it cannot see
   the two things the script checks: a board symbol with no footprint at all
   (#833), and a footprint whose `(path …)` does not lead back to its symbol,
   which the next Update PCB replaces with a fresh copy off the board edge
   (tinker-base, 2026-09-28).
2. Bump `(rev "...")` in the PCB title block if the marketing version changed.
3. Commit, then tag: `git tag <board>-v<major>.<minor>.<patch>`
4. `tools/plot_gerbers.sh <board>` — refuses on a dirty tree unless `--allow-dirty`,
   and warns if the title-block rev disagrees with the tag.

## Boot NOR size per revision

The one board fact that firmware must get right per revision, because getting
it wrong in one direction is not a warning but an unbootable board.

`CONFIG_ESPTOOLPY_FLASHSIZE` goes into the image header the ROM reads before
the second-stage bootloader runs. Declaring **less** than is fitted is benign —
the board boots, logs `Detected size(16384k) larger than the size in the binary
image header(8192k)`, and the top of the part is unreachable. Declaring
**more** is fatal, in the bootloader, before `app_main` and before any of our
logging exists:

```
E spi_flash: Detected size(8192k) smaller than the size in the binary image
             header(16384k). Probe failed.
E esp_core_dump_flash: Core dump flash config is corrupted!
```

A continuous boot loop on hardware that is perfectly good, with no firmware log
to explain it. No runtime assertion can catch this, because nothing of ours
runs.

**The fleet is mixed and the split has a date.** The 2026-08-09 fab close-out
moved every board from a Winbond `W25Q64JVXGIQ` (8 MB, DFN) to a
`W25Q128JVSIQ`, then `GD25Q128ESIG` from 2026-08-15 (both 16 MB, SOIC-8).
Boards fabbed before that day carry the small part. Stated by the board owner
2026-08-24 as the general rule: **the latest revision of each board is 16 MB,
every earlier one is 8 MB.**

| board | revision | boot NOR | fitted | evidence |
|---|---|---|---|---|
| rocket-computer (legacy) | V7 | U13 / U16 `W25Q64` | 8 MB | **measured** 2026-08-24, `esptool flash-id` `ef 7017` on both MCUs (FC `30:ed:a0:e3:64:9c`, OC `e0:72:a1:ca:e1:50`) |
| rocket-computer (legacy) | V8 | `W25Q64` | 8 MB | predates the swap; confirmed by the board owner 2026-08-24 ("latest version only is 16 MB, others are 8"). No V8 artwork was ever committed, so there is no BOM to check it against |
| tinker-mantis (was rocket-computer) | V9 (tag `rocket-computer-v9.0.0`) | U13 / U16 `W25Q128JVSIQ` | 16 MB | tag BOM. **Measured** at the first V9's bring-up, 2026-08-22: its out computer (`9c:13:9e:28:ab:5c`) reads `ef:4018` (Winbond, 16 MB), and a V9 FC logged `Detected size(16384k)` against an 8 MB header. (The row used to name `GD25Q128ESIG`, which reached the BOM on 2026-08-15, after this fab.) |
| tinker-mantis | V10 (tag `tinker-mantis-v10.0.0`, ordered) | U13 / U16 `W25Q128JVYIQ` | 16 MB | tag BOM; the 24-ball WLCSP since 2026-09-13 (#1452), after `GD25Q128ESIG` from 2026-08-15. Ordered, not yet built. **Unmeasured** |
| tinker-mantis | V11 (in work) | out computer: none, `U15` is an `ESP32-S3FH4R2`; flight computer: U16 `W25Q128JVYIQ` | OC 4 MB in the package; FC 16 MB | BOM (#1684). The out computer has a build of its own, `-DTR_BOARD_V10=1 -DTR_MANTIS_V11=1` (#1595), which declares 4 MB with `partitions_4mb.csv` (`sdkconfig.defaults.flash4mb`, as the Tinker-Beetle V3's out computer does) and stamps `-v11`. The V10 out computer image declares 8 MB, the fatal direction, and its `-v10` keeps the OTA receiver from putting it on a V11. The flight computer runs the V10 image. **Unmeasured** |
| base-station (legacy) | V1, V2 | `W25Q64` | 8 MB | BOM history + confirmed by the board owner 2026-08-24 ("latest version only is 16 MB, others are 8") |
| base-station (legacy) | V3 (PCB V5/V6) | U1 `GD25Q128ESIG` | 16 MB | BOM |
| lora-daughterboard | as-built V3 | U22 `W25Q64JVXGIQ` | 8 MB | the board the firmware was written against; **measured** on two articles — `E0:72:A1:CA:F6:7C` and `E0:72:A1:CA:F6:48`, both GigaDevice `c8:6517` |
| lora-daughterboard | V3 (tag `lora-daughterboard-v3.0.0`) | U22 `W25Q128JVSIQ` | 16 MB | U22 at the tag. **Measured** on `E0:72:A1:CA:F6:40`, a board from this fab: `flash-id` read `ef:4018` (Winbond, 16 MB) on 2026-08-23, and on 2026-08-27 it flashed and booted `radio up, listening at 915.0 MHz SF8`. (The row used to name `GD25Q128ESIG`, a BOM-only change on 2026-08-15, after this fab. It also used to say "first article is unflashable, so untested"; that article is one dead board, not the revision.) |
| lora-daughterboard | V4 (tag `lora-daughterboard-v4.0.0`, ordered) | U22 `W25Q128JVYIQ` | 16 MB | tag BOM; the Beetle/Mantis 24-ball WLCSP part. **Measured** on the first V4 board (`9C:13:9E:28:9E:7C`) on 2026-11-14: `esptool flash-id` reads `EF 4018` (Winbond, 16 MB), and `radio_board` boots with the radio listening at 915.0 MHz SF8 |
| lora-daughterboard | V5 (in work) | none: `U28` is an `ESP32-S3FH4R2` | 4 MB in the package | #1684. `radio_board` declares 4 MB with PSRAM off, so its image fits. No V5 board has been built. **Unmeasured** |
| tinker-beetle (was rocket-computer-mini) | V1 (tag `rocket-computer-mini-v1.0.1`) | U13 / U33 `W25Q128JVYIQ` | 16 MB | BOM, the 24-ball WLCSP. **Measured** 2026-09-23 on the second board's out computer (`9C:13:9E:28:9E:88`): `esptool flash-id` reads JEDEC `EF 4018` (Winbond, 16 MB). The flight computer's `U33` has not been read. (The row used to name `GD25Q128ESIG` on `U13` alone and say no hardware existed.) |
| tinker-beetle | V2 (tag `tinker-beetle-v2.0.0`) and V3 (tag `tinker-beetle-v3.0.0`, ordered 2026-12-11) | none: `U15` and `U32` are `ESP32-S3FH4R2`s | 4 MB in the package, each | BOM (#1684). Both processors have a build that fits: `-DTR_BOARD_M2=1` declares 4 MB with a `partitions_4mb.csv` of its own in `out_computer` and in `flight_computer`. **Unmeasured** |
| tinker-base (was base-station-mini) | V1 (tag `tinker-base-v1.0.0`) | U1 `W25Q128JVYIQ` | 16 MB | BOM; the Beetle/Mantis WLCSP part since 2026-09-27 (was `GD25Q128ESIG`). **Measured** on the second V1 board (`9C:13:9E:28:9E:80`) on 2026-11-12: `esptool flash-id` reads `EF 4018` (Winbond, 16 MB) |
| tinker-base | V2 (tag `tinker-base-v2.0.0`, ordered 2026-12-11) | none: `U3` is an `ESP32-S3FH4R2` (`U23` is a 16 MB log NOR, not boot flash) | 4 MB in the package | BOM; `-DTR_BS_BOARD=5`, `partitions_4mb.csv`. **Measured** on the first V2 board (`44:7B:30:D6:F5:10`) on 2026-12-24: `esptool flash-id` reads `46 4016` (XMC, 4 MB), and `U23` reads `C8 4018` (GigaDevice, 16 MB) |

**How firmware handles it — changed 2026-09-09 (#916).** Each project now
declares the smallest standard flash size that fits **its own partition table**,
not the size of the part fitted to the board. Sizing to the table means an image
is safe on any board carrying at least that much flash, which is the direction
that matters: over-declaring boot-loops a board before `app_main`, where nothing
at runtime can catch it, while under-declaring is harmless and merely leaves the
top of the part unaddressable.

That removed the per-revision fork entirely for `flight_computer` and
`out_computer`. Both share ONE `partitions.csv` across V7/V8/V9/V10 (and did
across the Beetle V1, now retired) — ending at 6.06 MB and 6.14 MB — so the
16 MB overlays were buying nothing at all, while being exactly the thing that
has gone wrong twice: the V7 boot loop below, and the Beetle V1's two
processors declaring different sizes for one board.

One board is the exception, because its parts are smaller than the shared
tables: the Tinker-Beetle V3 (`-DTR_BOARD_M2=1`), whose two `ESP32-S3FH4R2`s
each boot from 4 MB in the package. Each project's M2 build takes its own
`sdkconfig.defaults.flash4mb`: a 4 MB declaration and a `partitions_4mb.csv`
with the same partitions and the two app slots cut down. The out computer's
slots go from 3 MB to 1.875 MB (the image is 0.83 MB) and its table ends at
3.89 MB; the flight computer's go to 1.94 MB (the image, with the PX100's
raw-GNSS filter, is 0.85 MB) and its table ends at 3.94 MB. The rule is
unchanged, the smallest size that fits the build's own table, and the check
below covers both builds and the pair.

`base_station` keeps its overlay, because `partitions_v3.csv` genuinely needs
16 MB. The rule is "size to the table", not "always 8 MB".

`tinkerrocket-idf/tools/check_flash_declarations.py` enforces this in the Docs
job on every PR: it fails on a declaration that does not cover its table, on one
with headroom above it, and on two processors of one board disagreeing. If a
table grows past its size, the check fails and the fix is to raise that
project's declaration — that is the workflow, not a bypass.

The overlay mechanism itself still exists for other settings — it is the same
one `out_computer` uses for V9 PSRAM:

| project | base | overlay |
|---|---|---|
| `flight_computer` | 8 MB | `sdkconfig.defaults.v9` (`-DTR_BOARD_V9=1`, and V10) — comments only since #916; the flash size stays the base 8 MB. M2 takes its ESP32-S3 overlay, `sdkconfig.defaults.m2` (the Beetle V1's `sdkconfig.defaults.m1` until the V1 was retired), and then `sdkconfig.defaults.flash4mb` → 4 MB + `partitions_4mb.csv` |
| `out_computer` | 8 MB | `sdkconfig.defaults.v9` (`-DTR_BOARD_V9=1`, V10 and M2) — PSRAM only since #916; the flash size stays the base 8 MB. M2 adds `sdkconfig.defaults.flash4mb` → 4 MB + `partitions_4mb.csv` |
| `base_station` | 8 MB + `partitions.csv` | `sdkconfig.defaults.v3` → 16 MB + `partitions_v3.csv` (`-DTR_BS_BOARD=3`, and `=4` for the Tinker-Base); `sdkconfig.defaults.flash4mb` → 4 MB + `partitions_4mb.csv` (`-DTR_BS_BOARD=5`, the Tinker-Base V2's in-package flash) |
| `radio_board` | 4 MB | none — table ends at 3.13 MB, and 4 MB is safe on both the 8 MB as-built and the 16 MB artwork |

The base value is deliberately the safe one, so a forgotten or unsupported flag
costs a big board the top of its part rather than costing a small board its
ability to boot. The Tinker-Beetle V3 is the first board the base is NOT safe
for, so its builds are guarded instead: each project's `main.cpp` refuses to
compile an M2 image that does not declare 4 MB, which is what a build dir
configured before the overlay existed would produce.

`base_station` is the only project where flash size and partition layout are
coupled: V3 has no external NAND (`board_v3.h`, `HAS_EXT_NAND = false`), so
spiffs is its only log store and #835 item 1 grew it to 9.94 MB — a table that
does not fit in 8 MB at all. `gen_esp32part.py` refuses a table larger than the
declared flash, which is the check that fires if those two ever drift apart.

**Before flashing an unfamiliar board**, read the part and compare it to what
the build declares:

```
python tinkerrocket-idf/tools/check_flash_size.py     --port /dev/cu.usbmodem101     --build-dir tinkerrocket-idf/projects/flight_computer/build_v7
```

It reads the JEDEC id off the chip and the flash-size nibble out of the
`bootloader.bin` that would be flashed, and exits non-zero only for the fatal
direction.

**The trap that hid this for two days.** IDF does not re-apply
`sdkconfig.defaults` to an `sdkconfig` that already exists, and `idf.py
fullclean` does not delete one kept at the project root. A wrong default is
therefore invisible on any machine that has built before, and appears only in a
fresh build dir — a clean clone, CI, or the first time someone removes `build/`.
Every project now keeps its generated `sdkconfig` inside the build dir
(`set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")`) so that a changed default
takes effect where someone would look for it. Any root `projects/*/sdkconfig`
left over from before is now ignored and can be deleted.

## Current state

**2026-12-26 — Tinker-Base V3 in work; the Beetle V4 and the Base V3 take a through-hole SMA.**
`J8` on both boards changes from the edge-launch CON-SMA-EDGE-S to the right-angle through-hole
SMA.F.RA.TH.PCB, on the new library footprint `SMA_Yiwei_SMA-RA-TH-PCB_Horizontal`. That is a copper
change to the ordered Base V2, so its title blocks and silkscreen now read V3; the next Base order is
tagged `tinker-base-v3.0.0`. The Beetle V4 also loses the PX100 pogo pads `J9` and `R149`. On the
Base `J8` is parked off the board until the owner places it: DRC reports its 5 unconnected items
and 1 dangling track (33 items), with 0 parity issues.

**2026-12-27 — the Tinker-Base V3 drops its 32 kHz crystal.** `Y1` (ABS07-32.768KHZ-T) and its
22 pF load caps `C2` and `C4` are off the schematic and the board: the base station firmware runs the
RTC on the internal RC oscillator and never used them. `U3`'s pins 21 and 22 are open. The Base's DRC
is now 28 items (five silkscreen overlaps went with the parts), with 0 parity issues.

**2026-12-28 — the Tinker-Base V3's `J8` is on the back, with soldering room round its legs.** The
jack moved to the back for the case, so its legs are soldered on the front. The radio `U16` moved down
4.0 mm, and `L5`, `Q1`–`Q3` and the `U14` group moved away too: the nearest part is now 2.7 mm from a
leg's pad (it was 0.5 mm). The antenna line is 12.2 mm (it was 8.2 mm), and the owner re-routed the
radio's lines on B.Cu. The outline and the mounting holes did not change. DRC has 0 errors, 0
unconnected items and 0 parity issues, and the same 20 warnings (`hardware/tinker-base/README.md`,
*Status*).

**2026-12-27 — the Beetle V4 has `FL3` and `J8` placed; its layout is not finished.** The owner's
save places and routes both parts. The top edge moved out 2.8 mm for the through-hole jack, so the
outline is 27.08 × 73.22 mm (V3: 26.83 × 70.35 mm), and the corner holes `H1` and `H3` moved up with
it. DRC reports 40 items with 0 unconnected and 0 parity issues; 4 of them are shorts in the area
being re-routed (`hardware/tinker-beetle/README.md`, *Status*). Clear them before a V4 order.

**2026-12-27 — the Tinker-Base V3 has `J8` placed and its radio moved to the left.** The top edge
moved up 2.0 mm for the through-hole jack, so the outline is 30.27 × 92.50 mm (V2: 30.27 × 90.50 mm);
the mounting holes are now a true rectangle, 24.56 × 87.02 mm (`H1` and `H3` moved up 2.02 mm into
the corners, `H2` down 0.4 mm). The radio `U16` sits left of the jack with an 8.2 mm antenna line, and
the cell protection parts (`Q1`–`Q3`, `U14`) took its old place on the right. DRC has
0 errors, 0 unconnected items and 0 parity issues; its 20 warnings were there before the re-layout
(`hardware/tinker-base/README.md`, *Status*).

**2026-12-11 — Tinker-Beetle V3, Tinker-Base V2 and servo-adapter V2 committed as ordered and
tagged.** The owner's 2026-12-11 saves of the Beetle and the Base are the boards ordered: main's V3
Beetle plus one GND via, and main's V2 Base with its last open connection routed (`Net-(Q1-G1)`).
The servo adapter is the board #1476 left (copper changed after `servo-adapter-v1.0.0`, so it is
V2); it gained a title block with rev `V2`. The tags `tinker-beetle-v3.0.0`, `tinker-base-v2.0.0` and
`servo-adapter-v2.0.0` are on the commit that brought them in (c60166ee, #1986).

The owner then fixed the servo adapter before ordering it, and it was ordered as `servo-adapter-v2.1.0`:
- `R13` and `D1` moved off `C5`.
- The 0.49 mm edge via moved in.
- `J1`'s labels moved.
- The board-name text came off.

As with the GNSS boards, `servo-adapter-v2.0.0` stays where it is, never fabricated. The minor bump
supersedes it, and the silkscreen major stays V2. The board now prints no name or revision. Each board's `FABRICATION-NOTES.md` was re-measured for the revision ordered,
the Base `bom.csv` was regenerated from its V2 schematic, and `tools/plot_gerbers.sh` now plots only
the fab layers and split PTH/NPTH drill files. The title blocks still read V3, V2 and V2: the first
copper change to any of these boards moves it to the next major before anything else.

**2026-12-22 — the Tinker-Beetle V3 is the only Beetle in the firmware.** No V2 board
exists (owner), so its out computer build is gone: `-DTR_BOARD_M2=1` now builds the V3 out
computer, which names itself `M3` and stamps `-m3`, and the `-DTR_BEETLE_V3=1` variant
flag is removed. A board running an older `-m2` out computer image takes its first `-m3`
one over USB, because the OTA receiver compares the whole suffix. The flight computer still
stamps `-m2`.

**2026-11-25 — Tinker-Beetle V1 retired from the firmware.** The owner
deprecated the Beetle V1 (rev1, tag `rocket-computer-mini-v1.0.1`): its
board target (the `M1` build, with its LC86G and QMC5883P drivers) and the
single-MCU mini project were removed, and the Tinker-Beetle V2 (`M2`) is the
Beetle's only build. The V1's tag, fabrication files and the history below are
kept; V1 images already in the field keep their `-m1` suffix and rev code.

**2026-11-21 — lora-daughterboard V4 tagged as ordered; the in-work LoRa moves to
V5.** The V4 was plotted on 2026-09-28 from 4a7904c3 (#1543) and ordered from
that package. Its README asked for `lora-daughterboard-v4.0.0` on that commit at
order time, and the tag was never made. It is made now, on 4a7904c3: the board
file there is byte-identical to the one plotted (md5 50b5a735), and the first V4
board came up on 2026-11-14. The board was worked on after the order, with copper
changes: #1684 (2026-10-30) put an ESP32-S3FH4R2 on `U28` and removed the boot
flash `U22` and its `C18`, but kept the title block at V4, so two different boards
claimed V4. A fabricated revision is superseded, so the in-work board moves to the
next major: the title block now reads V5, and the silkscreen follows through
`${REVISION}`. `FABRICATION-NOTES.md` still describes V4 in its order block;
revise it before V5 is ordered. `radio_board` needs no board flag: it already
fits 4 MB with PSRAM off.

**2026-10-10 — Tinker-Mantis V10 tagged as ordered; the in-work Mantis and Beetle
move to V11 and V2.** The Mantis V10 was plotted on 2026-09-30 from 86aa08de
(#1559) and ordered from that package. Its README asked for
`tinker-mantis-v10.0.0` on that commit at order time, and the tag was never made.
It is made now, on 86aa08de: the board file there is byte-identical to the one
plotted (md5 f74e6c2c), and no Mantis file changed on main between the order
and this entry. The Beetle that was ordered is V1.0.1, which already carries its
tag (`rocket-computer-mini-v1.0.1`, 091601cb).

Both boards have been worked on since, with copper changes: the Mantis pyro
switches (#1554), the stretched outline and the USB connector (#1568); the Beetle
since V1.0.1. A fabricated revision is superseded, so each moves to the next
major. The title blocks now read V11 and V2, and the silkscreens follow through
`${REVISION}`. Each board's `FABRICATION-NOTES.md` still describes the ordered
revision; revise it before the next order. The firmware maps follow the ordered
boards: `TR_BOARD_V10` and `TR_BOARD_M1`.

**2026-10-05 — gnss-sdr-dev moved to the private GNSS submodule.** The GNSS SDR
development board now lives in `gnss/` (see the README's GNSS section), which
carries its tags and fabrication record from here on. Its V0 was ordered on
2026-10-04 from 7029917e, which keeps the `gnss-sdr-dev-v0.0.0` tag here.

**2026-09-29 — gnss-px1105r-18mm-highpower-ext-ant V3, laid out, not yet
tagged.** The Space Bug redone on 6 layers (JLC06161H-3313) for cost, after V2
(8 layers) was ordered. Copper changed and V2 was fabricated, so this is a major
bump: the next fabrication is tagged `gnss-px1105r-18mm-highpower-ext-ant-v3.0.0`.
The title block, silkscreen and sheet title blocks already read V3.
On 2026-10-01 the parts were re-placed to match the Space Bug M8T and the board
was routed again; nothing has been fabricated since V2, so it stays V3.

**2026-09-29 — gnss-px1105r-18mm-highpower-ext-ant v2.0.0, ordered.** The
folder holds a new 8-layer board, the Space Bug: the same receiver with its own
processor and IMU. The v1.0.0 and v1.1.0 tags stay on the 4-layer carrier they
describe. It is V2 because the 4-layer V2 of 2026-08-15 (ee41b18c, the refill
and stackup changes) was never fabricated, so there was no fabricated revision
to supersede. Ordered from JLCPCB on 2026-09-29 with the package plotted from
7654e58c (#1547), which carries the tag; the tag's board file is the one that
was plotted. DRC at tagging (`--severity-all --schematic-parity`): 0 errors,
0 unconnected; 10 silkscreen and library warnings, and 8 parity warnings that
are MPN fields waiting for Update PCB. The stored zone fills are a kicad-cli
fixed point. Fabrication and assembly constraints that do not fit on the board
live in its `FABRICATION-NOTES.md`.

**2026-09-28 — lora-daughterboard V4, laid out, not yet tagged.** The boot
flash moved from the SOIC-8 to the Beetle/Mantis 24-ball WLCSP, and two pull
resistors were added. Copper changed and V3 was fabricated, so this is a major
bump. The next fabrication is tagged `lora-daughterboard-v4.0.0`. The title
block and silkscreen already read V4, which ends the mismatch with the v3.0.0
tag. DRC (`--severity-all --schematic-parity`): 0 unconnected, 0 parity. The 13
items left are the three waived courtyard overlaps from v3.0.0 plus silkscreen
and library warnings.

**2026-09-24 — product line.** The boards offered are `tinker-mantis`,
`tinker-beetle`, `tinker-base`, `lora-daughterboard` and `gnss-sam10m8-18mm-hv`;
`base-station`, `gnss-px1105r-18mm-highpower-ext-ant` and `servo-adapter` moved
to `hardware/legacy/`. No revision changed and nothing was re-tagged — the
entries below use the names each board had when it was tagged.

gnss-sam10m8-18mm-hv **v3.0.0**, 2026-09-02 — the carrier re-drawn around an
ADP7142ARDZ-3.3 linear regulator after the 2026-08-29 side-by-side, where the
V9 nosecone's buck carrier tracked 7–10 satellites against 26–27 on the old LDO
board under the same sky. Copper changed and V2 was fabricated, so it is a major
bump, and the silkscreen reads V3. The board also became 6-layer by decision
(JLC06161H-3313), with 0.4/0.3 mm filled-and-capped vias and via-in-pad. DRC at
tagging (`--severity-error --schematic-parity`): 0 errors, 0 unconnected,
0 parity. Gerbers plotted from the tag; no upload has been made yet, so no
release asset exists for it. Fabrication and assembly constraints that do not
fit on the board live in `hardware/gnss-sam10m8-18mm-hv/FABRICATION-NOTES.md`.

The set below is the previous state and still describes the other five boards.

Fab set 2026-08-09 — all six boards tagged as a set at 5e3a426. Four fab
packages were exported and uploaded that evening (base-station v5, lora
v3, rocket-computer v9, sam10m8 v2), each verified geometry-identical —
every copper/mask/paste/silk/edge layer, timestamps aside — to plots
from the tagged commit, so the tags are the record of what was sent. No
export existed for servo-adapter or px1105r. The as-uploaded zips ride
on the `hardware-fab-2026-08-09` GitHub release (fab output stays out of
the tree, per hardware/.gitignore); reference plots at the tags cover
the two boards without an upload. DRC below is
`--severity-error --schematic-parity` at tagging.

| board | version | DRC at tagging |
|---|---|---|
| base-station | v5.0.0 | 0 errors ✓ |
| lora-daughterboard | v3.0.0 | 3 courtyard overlaps (review-waived), 0 unconnected |
| rocket-computer | v9.0.0 | 3 courtyard overlaps (review-waived), 0 unconnected |
| servo-adapter | v1.0.0 | 4 courtyard overlaps (J1 vs C1/C3/C4, waived); silkscreen still has no `${REVISION}` |
| gnss-sam10m8-18mm-hv | v2.1.0 (superseded by v3.0.0) | 0 errors ✓ |
| gnss-px1105r-18mm-highpower-ext-ant | v1.1.0 | 6 errors — stale zone fills from 8f87aa0 shorted +3V3 to two GND vias and the GND pour to two RXD2 tracks in the *stored artwork*; design intent sound. Refilled and cleared to 0 in the commit after the tag; verify which artwork the fab actually received. |

The gnss v1.1.0 / v2.1.0 tags supersede v1.0.0 / v2.0.0, which were never
fabricated. Copper changed in the 8f87aa0 net merge — strictly a major
bump — but the silkscreen majors stay V1 / V2 because no prior revision
ever reached a fab; the tag majors follow the silkscreen on the physical
boards.
