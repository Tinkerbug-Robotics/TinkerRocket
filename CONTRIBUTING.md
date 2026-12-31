# Contributing to TinkerRocket

Contributions are welcome — firmware, the iOS app, the simulator, hardware, or docs.
This page covers what you need to know before your first pull request.

## Before your first PR: the CLA

TinkerRocket asks contributors to agree to a [Contributor License Agreement](CLA.md)
once. You keep the copyright in your work; you grant us a licence to use it, including
the right to relicense the project later.

To sign, comment on your first pull request with:

```
I have read the TinkerRocket CLA and I agree to it.
Signed-off-by: Your Name <your.email@example.com>
```

One signature covers everything you contribute afterwards. If you would rather not
sign, you are still very welcome to file issues, report flight anomalies, and discuss
designs — that is genuinely useful and needs no agreement.

## Getting set up

| What | You need |
|------|----------|
| Firmware | [ESP-IDF v6.0](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/get-started/) — **every** project needs v6; CI builds on `espressif/idf:v6.0.1` |
| iOS app | Xcode 16+ |
| Simulator | Python 3.10+ |
| Host tests | CMake 3.16+ |
| Hardware | KiCad 10.0.3 |

A plain, non-recursive clone is enough. The flight stabilization library is a
private submodule; everything else builds and runs without it, against a header-only
no-op stub. If you see `Flight stabilization: NOT COMPILED IN` at boot, that is
expected and not a problem.

## Making a change

Branch, commit, open a PR — the same for hardware as for firmware.

```bash
git switch -c my-change
# ... work ...
git commit
```

Write commit messages that explain **why**, not just what. The existing history is a
reasonable guide: most of the value in this repo's messages is the reasoning that would
otherwise be lost.

## What CI checks

The workflows you can run locally, each path-filtered to what it covers — except `docs.yml`,
which runs on everything. (The full set is larger; the README's CI table lists all of them.)

| Workflow | Runs on |
|----------|---------|
| `cpp-tests.yml` | changes to components, `tests_cpp/`, integration tests |
| `firmware-build.yml` | full ESP-IDF build of all five firmware projects, once per board revision |
| `sim-tests.yml` | the simulator and the sources it binds to |
| `unit-tests.yml` | `tests/unit/` — Python ports of firmware logic, plus the base-station log reader |
| `ios-tests.yml` | the iOS app, on PRs and on `main` (not on a push to another branch) |
| `flight-report-tests.yml` | flight-report tooling |
| `wire-codes.yml` | duplicate BLE command numbers |
| `ci-gate.yml` | **every PR** — waits for the checks that ran, fails if any failed; the one check `main` requires |
| `docs.yml` | **every push and PR** — generated docs and prose consistency |

Run the equivalents locally before pushing:

```bash
cmake -S tests_cpp -B tests_cpp/build -DCMAKE_BUILD_TYPE=Debug
cmake --build tests_cpp/build -j$(nproc)
ctest --test-dir tests_cpp/build --output-on-failure
```

```bash
python3 -m pytest tests/unit/ tests/test_roll_profile_semantics.py
```

```bash
python3 tools/check_docs.py
python3 tools/gen_section_index.py --check
python3 tools/gen_protocol_reference.py --check
```

## Things that will trip you up

These are real traps that have each cost someone a debugging session.

### Adding a BLE command or message type

The dispatch is a flat first-match `if (ble_cmd == N)` chain. Assign a number twice and
the **second handler becomes dead code** — no compiler error, no failing test. That
shipped once already.

1. Pick an unused number *in that device's space* — check the
   [protocol reference](docs/architecture/generated/protocol-reference.md), not memory.
   The Out Computer and Base Station spaces are independent and may overlap.
2. Put a comment on the branch. It becomes the description in the generated reference.
3. For a new FC↔OC message type, add it to the registry in
   `tests_cpp/test_rocket_computer_types.cpp` and bump the count — a code missing from
   that registry is one nothing checks for collisions.
4. If it carries a struct, add a `static_assert` on its size.
5. Regenerate: `python3 tools/gen_protocol_reference.py`

Note the gap no guard closes: **two branches can each take the same free number**, pass
CI independently, and collide only at merge. If someone else is adding commands at the
same time, agree on numbers first.

### Writing Kotlin tests

JUnit 5 does not run a `@Test` method whose return type is not void, and nothing tells
you. Kotlin gets there in one keyword: an expression-bodied test takes the type of its
last expression, and `assertIs<T>` and `assertNotNull` both return the value they
narrowed, so

```kotlin
@Test fun `a bad image is refused`() = runSync { ...; assertIs<FirmwareFetch.Corrupt>(got) }
```

is a method returning `FirmwareFetch.Corrupt` and never runs — the suite stays green with
one case fewer than the file declares. Write `(): Unit =` on every expression-bodied test.
CI counts: `android-tests.yml` fails if a module's `@Test` count differs from what its
JUnit XML reports (`python3 tools/check_android_tests_ran.py`, after `./gradlew test`).

### Editing documentation

Some docs are generated and must not be hand-edited — anything under
`docs/architecture/generated/`. Change the source, then re-run the generator. CI fails if
a committed file disagrees with its source.

Prose is checked too: links must resolve, the ESP-IDF version must match CI, the workflow
list must be complete, and struct sizes quoted in the README must match the header.

### Editing KiCad files

**Never let git three-way-merge a board file.** `.kicad_pcb` and `.kicad_sch` are text, so
git will merge them happily and produce a corrupt or subtly wrong board. See
[`hardware/README.md`](hardware/README.md), which covers this and three other
hardware-specific rules in detail.

### Building the flight computer

There is no default board revision, and the build fails without one:

```bash
idf.py -B build_v10 -DTR_BOARD_V10=1 build
```

`TR_BOARD_V10=1` is the Tinker-Mantis V10 as ordered (tag `tinker-mantis-v10.0.0`), and
`TR_BOARD_V9=1` is the V9 as fabbed (tag `rocket-computer-v9.0.0`). They are not interchangeable:
V10 moved the arm to P4 GPIO33 and made it a two-processor vote with the out computer, so
a V9 image cannot arm a V10, and a V10 image cannot arm a V9 (#1593). The V9's and V10's
flight computer build is the one image by default (since 2026-12-11): it finds the u-blox
SAM-M10Q, the Septentrio mosaic-G5, the SkyTraq PX1105R or PX100, or the gnss-sdr-dev board
on J1 at boot, and flies the raw-GNSS filter on each but the u-blox
(`projects/flight_computer/CMakeLists.txt`; `-DTR_GNSS_AUTO_RAW=0` builds the older auto
image, which flies GpsInsEKF on every receiver and never looks for the PX1105R). `TR_BOARD_M2=1` is the Tinker-Beetle V3, `hardware/tinker-beetle/`, whose flight
computer is an ESP32-S3 rather than a P4 — its overlay changes the chip target, so it needs
a build dir of its own (`-B build_m2`) and a lock file of its own,
`dependencies.lock.esp32s3`, so that its build does not rewrite the P4's `dependencies.lock`
(see [The `-dirty` stamp, and lock files](#the--dirty-stamp-and-lock-files)). Keep the two
lock files equal but for their `target:` line. The Tinker-Beetle V1 (rev1) is
retired and no V2 board exists, so neither has a build. `TR_BOARD_V8=1` and
`TR_BOARD_V7=1` are legacy boards (the V8 bench boards, whose PCB was never committed, and
the V7); their maps live in `main/board/legacy/`. So does `TR_BOARD_V5=1`, the archived
board V7 was respun from: four arm lines the firmware drives as one, and continuity that
reads only with the arm up.

The flag is mandatory here — and only here — because the failure mode is pyrotechnic and
silent. V8 and V9 disagree on the ARM pin (5 vs 16) and swap the FIRE pins of channels 2
and 3, while keeping all four continuity pins identical. A V9 board flashed with the V8
map boots clean, reports the correct channel armed and continuous, then fires the *other*
channel's connector — or, since ARM is never driven, fires nothing at all through a 1 kΩ
bleed that still lights a test LED. The boot log prints the map it was built with
(`[BOARD] pin map:` / `[BOARD] pyro:`); check it against the board before arming anything.

The out computer takes the same flag as its flight computer. With `-DTR_BOARD_V9=1` it
selects the same pins as V8; with `-DTR_BOARD_V10=1` it adds the arm consent output (S3
GPIO14) that the V10's flight computer cannot fire without. `-DTR_BOARD_M2=1` builds both
halves of the Tinker-Beetle V3; its out computer image is stamped `-m3`.

### Building the base station

`base_station` is the Tinker-Base's firmware. The build flag does not match the board
number on the silkscreen — see [base-station.md](docs/architecture/base-station.md) for the
flag-to-silkscreen mapping, which is the one place that tracks it. The Tinker-Base
(`hardware/tinker-base/`, silkscreen V1) is board **4**:

```bash
idf.py -B build_v4 -DTR_BS_BOARD=4 build
```

Its map, `board_v4.h`, is netlist-verified but has not run — no Tinker-Base exists yet.
The Tinker-Base V2 (silkscreen V2, what `hardware/tinker-base/` holds now) is board **5**,
with a 4 MB partition table for its in-package flash:

```bash
idf.py -B build_v5 -DTR_BS_BOARD=5 build
```

The full base station the Tinker-Base forked from (`hardware/legacy/base-station/`, silkscreen **V6**) is
board **3**, and its image fills the release's Tinker-Base slot until V4 is proven:

```bash
idf.py -B build_v3 -DTR_BS_BOARD=3 build
```

A plain `build/` defaults to board 2 — a superseded revision. Flashing it onto a V6
boots without a radio: it logs `LoRa init FAILED — continuing radio-less` and
`[STATS] RADIO DOWN`, and receives nothing. BLE still comes up, so the app can see the
unit and its `-v2` version — but that image refuses an OTA stamped for another board,
so the fix is a USB flash of the `-DTR_BS_BOARD=3` build.

### `sdkconfig` overrides `sdkconfig.defaults`

`sdkconfig` is generated and untracked, and it wins. Editing the defaults file does
nothing while a stale `sdkconfig` sits beside it, and a symbol that no longer exists fails
silently. When a config change appears to have no effect, delete `sdkconfig` and rebuild.

### The `-dirty` stamp, and lock files

Every image's version names the commit it was built from, with `-dirty` when a tracked file
under `tinkerrocket-idf/` differs from that commit. The flight computer writes the same
answer into every flight's settings as `fw_dirty`. Files elsewhere in the checkout, such as
board files, app sources or docs, do not count: none is compiled into an image. The stamp
is made when CMake configures, so reconfigure after committing.

A build must leave tracked files alone, or the next image built in that checkout is stamped
`-dirty`. ESP-IDF's component manager writes `dependencies.lock` at every configure, so:

- The released projects' lock files are tracked, and each names the target its builds use.
  The flight computer has two, `dependencies.lock` for the P4 boards and
  `dependencies.lock.esp32s3` for the Tinker-Beetle.
- The bench tools' lock files are not tracked (`tinkerrocket-idf/.gitignore`).
- `firmware-build.yml` fails a job whose build changed a tracked file, or whose image is
  stamped `-dirty`.

To change a dependency of the flight computer, run `idf.py update-dependencies` from a P4
build folder (for example `-B build_v9`). Never run it from `build_m2`: there it deletes
`dependencies.lock`, writes none back, and leaves the Tinker-Beetle's lock as it was. Then
write the Tinker-Beetle's lock from the P4's, build both, and commit both:

```bash
sed 's/^target: esp32p4$/target: esp32s3/' dependencies.lock > dependencies.lock.esp32s3
```

## Safety-critical areas

TinkerRocket fires pyrotechnic devices. Changes touching pyro, deployment, recovery, or
flight-state logic get more scrutiny and may be asked for bench evidence before merge.
That is not distrust — a mistake in those paths cannot be recovered in flight.

If you are changing one of these, say what you tested and how in the PR description.

## Understanding the system

Each codebase has an architecture page covering its task model, data paths, state
machines, and the decisions that are not visible from reading the code. Each ends with a
**Gotchas** section of things that have cost bench time.

- [Flight Computer](docs/architecture/flight-computer.md)
- [Out Computer](docs/architecture/out-computer.md)
- [Base Station](docs/architecture/base-station.md)
- [iOS App](docs/architecture/ios-app.md)
- [Protocols](docs/architecture/protocols.md)

Start with the [index](docs/architecture/README.md).

## Licensing

Software contributions are licensed under GPL-3.0-or-later, hardware contributions under
CERN-OHL-S v2. See [LICENSE](LICENSE), [hardware/LICENSE](hardware/LICENSE), and the
License section of the [README](README.md#license).
