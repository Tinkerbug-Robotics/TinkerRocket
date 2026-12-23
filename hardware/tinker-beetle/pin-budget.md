# Tinker-Beetle (rocket-computer-mini) — MCU pin budget

> **Superseded in premise, not in content.** This document asks whether *one*
> ESP32-S3 can carry the board. The board now has two — an out computer and a
> flight computer — so the question no longer binds. Every pin *classification*
> below still applies to both processors, and every assignment it argues for is
> still the assignment in the schematic; the signals simply live on two parts
> now. See **The split**, at the end, for which pad ended up on which processor.

**Purpose.** Establish whether the single MCU can carry the reduced board by
itself, now that the telemetry radio is on-board rather than on a daughterboard.

**Answer: yes, with two pads to spare.** It did not fit as first drawn — 33 pins
against 27 usable pads — but sharing the memory bus with the radio and dropping
signals firmware never used brings the demand to **25**, all of it now wired.
Two pads remain free, and the serial console survives.

**Status.** Counted from a netlist export of the working tree, including the
on-board radio. Pin *classification* (which pads are safe to use) is from part
family behaviour and should be checked against the datasheet before anything is
committed to layout.

---

## Supply — what the MCU actually has

57 pads: 30 already committed, 27 unconnected. Of the 30, fourteen are supply,
crystal, chip-enable and the exposed pad; the remaining sixteen are signals
already spoken for — boot button, USB pair, the power-monitor I²C, two
strapping pulls, the six-wire boot flash bus, and a second four-wire flash bus.

The 27 unconnected pads are **not** 27 usable GPIO:

| Class | Count | Pads | Cost of using them |
|---|---|---|---|
| Unconditionally free | **16** | GPIO1, 2, 4–14, 17, 18, 34 | none |
| Strapping | 2 | GPIO3, GPIO45 | boot-time level constrained; GPIO45 sets flash rail voltage |
| Console UART | 2 | GPIO43, GPIO44 | lose the serial console |
| JTAG | 4 | GPIO39–42 | lose hardware debug |
| Flash/PSRAM adjacent | 3 | GPIO26, 47, 48 | free **only** if the package has no in-package PSRAM |
| **Total** | **27** | | |

**Resolved against the datasheet (v2.2, Table 1-1).** The part is
**ESP32-S3RH2: 2 MB Quad SPI PSRAM, no in-package flash, VDD_SPI 3.3 V**, and it
is the replacement for the end-of-life ESP32-S3R2. That settles the group
individually rather than collectively:

- **GPIO26 (SPICS1) is the in-package PSRAM chip select and is NOT available.**
  The earlier "no PSRAM" reasoning only ruled out *octal*; this part has *quad*,
  which uses exactly this pin. It is now unused.
- **GPIO47 (SPICLK_P) and GPIO48 (SPICLK_N) are available.** They serve octal
  PSRAM only. Datasheet note 4 confirms they are GPIO47/GPIO48 and that their
  rail follows VDD_SPI — 3.3 V on this part, so they behave like ordinary GPIO
  here. **Mind the order: GPIO47 is SPICLK_P and GPIO48 is SPICLK_N** (ESP-IDF
  `io_mux_reg.h`: `IO_MUX_GPIO47_REG = PERIPHS_IO_MUX_SPICLK_P_U`). This
  document paired them the other way round until 2026-08-30 and both mini board
  headers copied the mistake — see the assignment tables below.
- **GPIO33–37 are available** for the same reason: SPIIO4–7 and SPIDQS are octal
  functions.
- **Pins 30–35 are shared deliberately.** The in-package PSRAM and the external
  boot flash sit on one bus: SPICS0 selects the flash, SPICS1 the PSRAM. Using
  those six for the external flash is the intended arrangement, not a conflict.
- **V2 is an ESP32-S3FH4R2** (same die, QFN-56 and pinout, 4 MB of quad flash
  added in the package). Pads 30–35 now run to the in-package flash and carry
  no-connect flags; nothing else may use them. GPIO26 stays the PSRAM select, and
  GPIO33–37/47/48 stay available for the reasons above.

**The realistic ceiling is 16.** A flight computer that cannot be debugged over
JTAG or watched over a serial console during bring-up is a poor trade for four
pins. Treat the 27 as a theoretical maximum, not a plan.

## Demand — what the board asks for

| Group | Signals | Pins |
|---|---|---|
| Inertial + baro | shared SPI (3), two chip selects, two interrupts | 7 |
| Magnetometer | **shares the power-monitor I²C bus** — no new pins | 0 |
| GNSS | **UART pair only** — no second RX, no branch enable | 2 |
| Telemetry radio | chip select, BUSY, RST, DIO1 — **bus shared with memory** | 4 |
| Pyro | four fire, four continuity, arm | 9 |
| Housekeeping | rail power-good, power switch sense | 2 |
| Peripheral power | single enable for receiver and radio | 1 |
| **Core total** | | **25** |
| Legacy radio connector | UART pair + branch enable, now redundant | 3 |
| **Still drawn, pending removal** | | **28** |

**The GNSS branch enable is gone with that decision.** Two pins buys the data
interface and nothing else, which means the receiver is permanently powered
whenever the rail is up and cannot be power-cycled to clear a wedged module.
That is a defensible trade — a receiver that needs a power-cycle mid-flight is
already having a bad day — but it is a capability decision riding along with a
pin count, and it should be a deliberate one. If only the *data* lines were
meant, the enable comes back and the core total returns to 28.

### The radio costs seven, and the firmware already knows how

The radio is SPI everywhere in this project — the daughterboard and the ground
station carry the same module, and neither uses a UART version of it. The
daughterboard's UART is its *host* interface, produced by that board's own
processor converting from the radio's SPI. **The bare module on this board is
the intent**, so the daughterboard is not an alternative to weigh; it is the
thing being designed out.

The cost is **seven pins, not nine.** Two of the nine drawn signals do not need
a processor pin:

- **DIO2 / transmit-enable** is a single net joining two pins of the module to
  each other. The radio drives its own transmit-enable from DIO2 once configured
  to do so — no processor involvement, and correctly drawn today.
- **Receive-enable** is connected to nothing but the module. It is floating, and
  no firmware pin exists for it.

Seven is not an estimate. The out-computer firmware still carries the direct-SPI
radio driver from the V7 topology, and it defines exactly seven pins: the four
SPI wires, BUSY, reset, and DIO1. The V8 map sets all seven to −1 with the note
that the radio moved to the UART daughterboard. **Putting the bare module back
on-board is a return to the V7 topology, and the driver for it was never
deleted** — this is a board change, not a firmware rewrite.

**Receive-enable is the one open item.** It is floating in the schematic and
absent from firmware. Either it is tied to a fixed level, or the module expects
it driven and something must drive it. Resolve it deliberately — a floating
receive-enable is the kind of thing that works on the bench and fails in the
field.

## Closing the gap

In rough order of cost to the design:

Three savings are already reflected in the 27 above and are decided: the
magnetometer moving onto the power-monitor I²C bus (**since reversed** — see
*The split*: it is a flight sensor and now has its own bus on the flight
computer), the radio's two non-pin
signals, and the GNSS reducing to its UART pair. What remains:

### Sharing an SPI bus beats adding an expander

The board runs three general-purpose SPI buses where it needs two. Putting the
radio on the memory bus frees three pins for **no new parts** — SPI is a bus, and
the two devices keep their own chip selects.

That is what was done. It also makes room for continuity to go straight onto
processor pins, so the I²C expander this document previously recommended is not
needed at all.

**Which pair to combine is a latency question, not a bandwidth one.** There is
enormous bandwidth margin either way; what matters is head-of-line blocking:

| Device | Traffic shape | Bus demand |
|---|---|---|
| Memory | page-sized bursts at 40 MHz — a single page blocks the bus for hundreds of µs | long transactions |
| Sensors | read per-sample on data-ready, not batched through a FIFO | high rate, latency-critical |
| Radio | one small packet twice a second | negligible |

So **memory + radio share, sensors stay alone.** Pairing the sensors with memory
would put the most latency-sensitive device behind the longest transactions, and
that delay lands directly as jitter on the sample timebase — which matters,
because those samples get integrated. The radio is three orders of magnitude
below either and does not care if a packet waits half a millisecond.

This does mean sensors and memory no longer share a host, which is how the V7
firmware had them. That costs nothing: this board has no firmware map yet, so
the host assignment is being written from scratch regardless.

Continuity is a digital read — firmware reads it as a GPIO level, and nothing on
this board needs an ADC channel, so the ADC2-versus-radio restriction does not
constrain the design at all.

| Configuration | Pins | Spare |
|---|---|---|
| As drawn, legacy connector removed | 27 | 0 |
| **Radio on the memory bus, continuity direct** | **25** | **2** |

**Caution on the pyro lines.** All eight pyro signals ended up on direct
processor pins, which is the right outcome. Had pin pressure forced an expander,
it should have carried *sensing* only — putting a shift register or expander
between the processor and a pyro gate adds a failure mode that can assert an
output without the processor commanding it, on the one path where latency and
determinism matter most.

**Why continuity avoids GPIO45.** The fourth channel sits on GPIO44, spending the
console's receive line, rather than on the spare GPIO45. GPIO45 is sampled at
reset to set the flash rail voltage, and a continuity input's level at boot
depends on whether an igniter happens to be connected — which is not something
the design controls. An armed channel could hold that pad high and stop the board
booting. GPIO43 carried the boot-ROM console until the 2026-09-03 swap put `IND_1` on it; see the correction below —
bring-up diagnostics even without console input.

## Special-function pins — verdict per group

The processor's pins carry secondary functions in three groups, and their safety
is not uniform. The distinction that matters is **octal** versus **quad**
flash/PSRAM, because the design's proof only covers one of them.

| Group | Pins | Secondary function | Verdict |
|---|---|---|---|
| Quad flash bus | GPIO27–32 | flash clock, data, hold, write-protect, CS0 | **In use as intended** — they carry the external boot flash (V1) or the in-package flash (V2, no-connect on the board). Not repurposed, no risk. |
| Octal PSRAM data | GPIO33–37 | SPIIO4–7, SPIDQS | **Proven safe.** The V7 board used GPIO34–38 for its memory bus on hardware that was built and flown — a part with octal PSRAM could not have done that. |
| Octal PSRAM clock | GPIO47, GPIO48 | SPICLK_P / SPICLK_N | **Safe by the same proof** — these serve octal PSRAM only, and this part has none. Not directly exercised on V7, so slightly weaker evidence. |
| **Quad PSRAM select** | **GPIO26** | **SPICS1** | **Confirmed unavailable** — datasheet Table 1-1 gives this part 2 MB quad PSRAM, whose chip select is this pin. **Left unused.** |
| JTAG | GPIO39–42 | debug | Safe as GPIO; cost is losing hardware debug. |
| Console | GPIO43, GPIO44 | UART0 | Safe as GPIO; cost is the serial console. **Both spent on the flight computer since 2026-09-03 (`IND_1` on GPIO43, `FC_ARM` on GPIO44), so the flight computer has no hardware console at all and debugs over USB or the GPIO matrix. On the out computer both pads are unconnected, so that processor keeps a full hardware console.** (`L_RXEN` is on out-computer GPIO10, pad 15 — this row said GPIO44 until 2026-09-04 and contradicted its own spare list below.) The "both left free" this row used to claim was never true of the flight computer. |
| Strapping | GPIO0, 3, 45, 46 | boot mode, JTAG select, flash rail voltage, ROM log | **GPIO3: see the correction below.** **GPIO45 left free** on both processors: it sets the flash rail voltage, and anything whose boot level the design does not control can stop the board booting. |

### Correction — GPIO3 no longer has the pulldown this document claimed

This document used to justify GPIO3 with one sentence: *"GPIO3 is safe here — it
drives a switch enable and its pulldown holds it low at reset."* Adding the
second processor invalidated it on both parts, and the reasoning is worth
recording because the failure was silent:

- On the **flight computer**, GPIO3 was still the switch enable — but `D9` now
  stands between the pin and `R84`, and a diode does not pass a pulldown. The
  very change that created the enable OR is what removed the pull.
- On the **out computer**, GPIO3 stopped being the enable altogether (that moved
  to GPIO7) and became `ESP_I2S_SD`, an *input* driven by the flight computer —
  which is unpowered while the out computer boots, so the net floated.

Both are now closed. `FC_EN_HOLD` moved to **GPIO17**, which is unconditionally
free; and `R34` (100 k) pulls `ESP_I2S_SD` down so the out computer's GPIO3 has
a defined level at reset.

**The flight computer's GPIO3 is not a bare pad, and this document said it was
until 2026-08-30.** The supercap hold-up rework put `VBUCK_OK` on it — the
`R137` 49.9 k / `R138` 180 k divider off `V_BUCK` (100 k / 360 k until 2026-11-30, the same
ratio), which the flight computer reads
(`R138` was drawn as 1 M and became 360 k under #1000 so the node lands inside
ADC range — GPIO3 is `ADC1_CH2`. The node sits at 2.71 V with the buck up and
2.39 V on cap energy, from a 39 kΩ source with `C152` 100 nF across it.)
to tell "buck present" from "riding the cap". That is a *better* state than bare,
not a worse one: the divider gives the strapping pad a defined level at reset
the same way `R34` does on the out computer, and it is a passive network rather
than a driven pin, so nothing fights it during ROM boot. Two things to keep true
if that divider is ever revalued: the level at reset must stay a clean logic 0
or 1 through the pad's own leakage, and nothing may drive GPIO3 high before the
flash rail is up.

The residual risk was low either way — GPIO3 selects the JTAG signal source and
is only sampled when `EFUSE_JTAG_SEL_ENABLE` is burned, so an unburned part
ignores it, and `rocket-computer` flies the same net on `GPIO3` with no pull at
all (labelled `ESP_SDO` on the fabbed V9 boards, `ESP_I2S_SD` from V10 on).
It is fixed because a floating input on a strapping pad is not something to
carry into a layout, not because it was going to stop a boot.

**Two signals were moved to reduce risk**, using pads freed by dropping the
power-good and peripheral-enable signals:

| Signal | From | To | Why |
|---|---|---|---|
| `BMP585_INT` | GPIO26 (SPICS1) | GPIO41 (JTAG) | removes the only quad-PSRAM exposure |
| `PYRO4_CONT` | GPIO44 (U0RXD) | GPIO42 (JTAG) | returns the full serial console |

After the move, **four pads were free — GPIO26, GPIO43, GPIO44, GPIO45** (GPIO43/44 have since been spent; see the correction below) — and the
two genuinely hazardous ones are among them. The cost is JTAG, which is now fully
spent. That is the right trade: a console works from first power-on with no
adapter, and the two risky pads are removed from the design rather than managed.

### Correction — the 2026-09-03 pin swap moved twelve flight-computer pads

To shorten routing, six pads on each side of the flight computer were exchanged. Every statement
above that names one of these pins is historical; the netlist is the authority.

| signal | was | now | pad |
|---|---|---|---|
| `PYRO1_FIRE` | GPIO4 | **GPIO38** | 43 |
| `PYRO2_FIRE` | GPIO5 | **GPIO35** | 40 |
| `PYRO3_FIRE` | GPIO6 | **GPIO34** | 39 |
| `PYRO4_FIRE` | GPIO7 | **GPIO33** | 38 |
| `ISM6HG256_CS` | GPIO38 | **GPIO4** | 9 |
| `SENS_SDI` | GPIO35 | **GPIO5** | 10 |
| `SENS_SCLK` | GPIO34 | **GPIO6** | 11 |
| `SENS_SDO` | GPIO33 | **GPIO7** | 12 |
| `ISM6HG256_INT1` | GPIO47 | **GPIO8** | 13 |
| `BMP585_CS` | GPIO48 | **GPIO9** | 14 |
| `IND_1` | GPIO9 → GPIO48 | **GPIO43** (U0TXD) | 49 |
| *(spare)* | — | GPIO47, GPIO48 | 37, 36 |

None of the twelve is a strapping pad, and per the S3 datasheet Table 2-1 none carries a reset pull,
so no FIRE line acquired a boot-time pull-up. Three of the four FIRE pins (GPIO33/34/35) now sit in the
VDD_SPI/VDD3P3_CPU domain and follow the GPIO45 strap; GPIO38 is VDD3P3_CPU only.

**Consequence for the console:** with `IND_1` on GPIO43 and `FC_ARM` on GPIO44, both UART0 IO_MUX pads
are spent. That is not "no console": the S3 routes any UART through the GPIO matrix, so one can be put on
GPIO47 or GPIO48 if ever wanted. Day to day the console is USB-Serial-JTAG on GPIO19/20 through the mux.
**Do not "correct" `IND_1` back to GPIO38 from an older copy of this file — GPIO38 is `PYRO1_FIRE`.**

## Assignment — as built (single-processor allocation, superseded)

> **Historical.** This table is the allocation from before the two-processor split and before the
> 2026-09-03 pin swap; it mixes signals that now live on different chips. The live per-MCU
> assignment is under *The split* below, and the netlist is the authority.

> **This section describes the SINGLE-MCU board and is superseded.** Everything
> from *The split* onward is the two-processor design that is actually drawn.
> Read the per-processor tables there for current pin assignments; the counts
> and free pads below are the pre-split numbers and no longer hold.

**This is wired in the schematic.** All 25 signals below are connected to the
processor by global label at the pin, and the netlist confirms every one reaches
it. Two pads remained free at the time: **GPIO43** and **GPIO45** (both spent since; see the correction below).

The radio's clock, data-in and data-out are absent from the table because they
are no longer dedicated — the radio shares the memory bus and keeps only its own
chip select. Those three freed pins went to continuity sensing.

Wired here, but **not yet wired at the far end**: `PERIPH_EN` reaches the
processor and nothing else. The peripheral switch it should drive does not exist
in a usable form yet — see *The switched rail problem* below.

The allocation is driven by three rules, in order:

1. **Pyro firing gets the safest pins available** — unrestricted GPIO only,
   never a strapping pin, never a pin the boot ROM drives. The console transmit
   pin is active during every boot; a pyro gate must never share that behaviour.
2. **High-rate buses stay on unrestricted pins** — the two SPI buses, so that no
   boot-time strapping or debug function can interfere with them.
3. **Passive inputs absorb the compromised pins** — interrupts, BUSY,
   power-good and switch sense tolerate the debug and flash-adjacent pads,
   because nothing bad happens if they float briefly during reset.

| Signal | Pin | Tier | Why here |
|---|---|---|---|
| PERIPH_EN | GPIO3 | strapping | enable idles low, which is what this pad wants at reset |
| PYRO1_FIRE | GPIO4 | free | safety-critical output |
| PYRO2_FIRE | GPIO5 | free | safety-critical output |
| PYRO3_FIRE | GPIO6 | free | safety-critical output |
| PYRO4_FIRE | GPIO7 | free | safety-critical output |
| PYRO_ARM | GPIO8 | free | safety-critical output |
| PYRO1_CONT | GPIO10 | free | continuity sense |
| PYRO2_CONT | GPIO11 | free | continuity sense |
| PYRO3_CONT | GPIO12 | free | continuity sense |
| L_CS | GPIO13 | free | radio chip select (bus shared with memory) |
| L_BUSY | GPIO14 | free | radio input |
| L_DIO1 | GPIO17 | free | radio interrupt |
| L_RST | GPIO18 | free | radio output |
| SENS_SCLK | GPIO34 | free | sensor bus |
| SENS_SDI | GPIO1 | free | sensor bus |
| SENS_SDO | GPIO2 | free | sensor bus |
| ISM6HG256_CS | GPIO9 | free | sensor select |
| *(spare)* | GPIO48 | flash-adjacent | free since the 2026-09-03 swap (pad 36, SPICLK_N) |
| *(spare)* | GPIO47 | flash-adjacent | free since the 2026-09-03 swap (pad 37, SPICLK_P) |
| BMP585_INT | GPIO26 | flash-adjacent | passive input |
| GNSS_TX | GPIO39 | JTAG | UART, tolerant |
| GNSS_RX | GPIO40 | JTAG | UART, tolerant |
| PG_RAIL | GPIO41 | JTAG | passive input |
| POWER_SWITCH | GPIO42 | JTAG | passive input |
| PYRO4_CONT | GPIO44 | console RX | continuity sense — see the note below |

### The switched rail problem

`PERIPH_EN` is meant to power the receiver and the radio from one pin. **No
switch on this board can currently do that.** Both existing load switches take
their input from the battery rail, not 3.3 V — they were switching power to
daughterboards that carried their own regulators:

| Switch | Input | Output goes to |
|---|---|---|
| `U27` | VBATT (6.4–8.4 V) | `FL1` → `J1`, the external GNSS connector |
| `U29` | VBATT (6.4–8.4 V) | `FL2` → `J5`, the external radio connector |

The bare modules are 3.3 V parts — the receiver is rated 2.55–3.6 V. **Connecting
either module to either switch output as currently wired would destroy it.**

The decided fix, not yet implemented: repoint one switch's input to +3V3 and
feed both modules from it, with `PERIPH_EN` as its enable; the other switch and
both legacy connectors come out. Until that is done the radio remains on
unswitched +3V3 and the receiver's supply pin is unconnected.

### Still unwired

Seven named nets still have a single endpoint, each for a known reason:

| Net | Why |
|---|---|
| `PERIPH_EN` | reaches the processor; awaits the switched rail above |
| `IIS2MDCTR_SCL` / `_SDA` | magnetometer moves onto the power-monitor I²C bus |
| `GNSS_RXD2` | dropped by decision — the receiver keeps its UART pair only |
| ~~`L_RXEN`~~ | **resolved** — now on GPIO44, matching the other two radio boards |
| `LoRa_RX` / `LoRa_TX` | legacy connector `J5`, redundant with the on-board radio |

The receiver's own pins — supply, ground, UART, reset — are also not yet wired.

**What this costs and keeps:**

- **JTAG is spent** — all four pads used.
- **The serial console was kept at the time** — GPIO43/44 were free (both spent 2026-09-03; the console is USB-Serial-JTAG, or any UART matrixed onto GPIO47/48). Of the two debug
  channels this is the one worth keeping: it works from first power-on with no
  adapter, and it is where the boot ROM and the bootloader talk.
- **Two strapping pads spare** — GPIO3 and GPIO45. GPIO45 sets the flash rail
  voltage and must read low at reset, so it suits an output that idles low, not
  an input with an unknown source.

**The risk to check first.** Three signals sit on flash-adjacent pads, which are
free only if the part carries no in-package PSRAM. If that assumption is wrong,
those three must move, and the only remaining homes are the two strapping pads
and the console pair — meaning the console gets spent after all. **Confirm the
package variant before this assignment is committed to layout**; it is the one
input that can invalidate the result.

## Firmware note

Two interrupts were carried in hardware that firmware never used — the
magnetometer's and the inertial sensor's second one. Both are already gone from
the working tree, which is why this budget shows two sensor interrupts rather
than four.

Related: the firmware's board map does not yet describe this board. It carries
V7 and V8 maps only, and defaults to V7. Any pin assignment taken from firmware
today describes hardware two revisions behind, and the reduction will invalidate
it again.

## Method

Pad-by-pad membership, net names and existing connections were read from a
`kicad-cli` netlist export of the working tree at the time of writing, with all
57 pads accounted for — none inferred, none omitted. Demand was counted from
nets that require a processor pin and currently have none, excluding supply
rails and connector-side nets.


## Power-up glitches — the safety check that matters

Datasheet Table 2-2 lists pins that glitch during power-up, before firmware
runs. For a board with four pyro channels this is the single most important
property of the assignment, and it holds:

| Pins | Glitch at power-up | What sits there |
|---|---|---|
| GPIO1–14, GPIO17 | **low-level**, ~60 µs | all four pyro fire lines, arm, three continuity, radio bus |
| GPIO18 | low **and high-level**, ~60 µs | radio reset (active-low) |
| GPIO19, GPIO20 | high-level / pull-down | USB pair, pre-existing |

**Every pyro output is on a low-glitch pin.** `PYRO1_FIRE`–`PYRO4_FIRE` (GPIO38/35/34/33 since the 2026-09-03 swap; GPIO4–7 before it)
and `PYRO_ARM` (GPIO8) sit in the GPIO1–14 group, which glitches *low* only —
they cannot be driven high by the chip before firmware takes control. That is
the property the design needs and it is satisfied by construction.

**GPIO18 is the one pin that glitches high**, and it carries the radio's
active-low reset. A high glitch releases reset early rather than asserting
anything, so it is harmless — but nothing that must not assert should ever be
moved onto GPIO18.

**GPIO45 defaults safe.** Table 2-1 gives it a weak pull-**down** at reset, so
VDD_SPI selects 3.3 V by default. That is precisely why it must stay free: an
external pull-up would select 1.8 V and the board would not boot.


## The radio's RF switch — matching the other boards

The E220 module's transmit/receive switch is split the way the vendor prescribes,
and both existing radio boards implement it identically:

| | `lora-daughterboard` | `tinker-base` | here |
|---|---|---|---|
| DIO2 → TXEN | shorted on-board | shorted on-board | shorted on-board |
| PYRO2_FIRE | GPIO35 | GPIO35 | **GPIO44** |
| DIO3 | floating | — | floating |

Only the **RX half** reaches a processor pin. The transmit half is driven by the
radio itself once DIO2 is configured as RF-switch control, which is why TXEN
needs no pin. An inverter is *not* the house pattern and would not match either
existing board.

DIO3 is left floating deliberately: the module carries its own passive 32 MHz
crystal, so the radio must never be configured for a DIO3-powered TCXO. Ours is
floating, matching the daughterboard.

**Firmware already supports this** — `TR_LoRa_Comms::Config` carries `rxen_pin`,
and `radio_board`, `base_station` and, since 2026-12-22, `out_computer` set it. The
out computer's map names the pin (`board_m2.h`, `LORA_RXEN_PIN` = GPIO42 on the V3);
until then nothing passed it to the driver and `R142` held receive off.

Worth knowing: the base-station firmware records this exact defect having bitten
before — *"was defined but never driven — RXEN floated in RX"*. A floating
receive-enable is a known failure on this hardware, not a theoretical one.


---

## The split

*Both tables below were re-verified row by row against a fresh netlist export on
2026-09-12 (main `80e1860d`): no drift.*

A second ESP32-S3RH2 was added as the flight computer. The signals this document
placed did not move pads — they moved *processors*. Everything the flight
computer owns kept the exact GPIO number assigned above, so the reasoning for
each choice (why `PYRO4_CONT` is on GPIO42 and not GPIO45, why `BMP585_INT`
left GPIO26) carries over verbatim.

### Flight computer `U32` — on `V_MCU_SWTCH`, starts off

| Signal | GPIO | Note |
|---|---|---|
| `SENS_SDI` / `SENS_SDO` / `SENS_SCLK` | 5, 7, 6 | moved here by the 2026-09-03 swap (were 35, 33, 34) |
| `ISM6HG256_CS` / `ISM6HG256_INT1` | 4, 8 | moved by the swap (were 38, 47) |
| `BMP585_CS` / `BMP585_INT` | 9, 41 | CS moved by the swap (was 48); INT unchanged |
| `GNSS_TX` / `GNSS_RX` | 39, 40 | unchanged. Net names are the module's: we receive on `GNSS_TX` |
| `PYRO1..4_FIRE` | 38, 35, 34, 33 | **moved by the swap** (were 4, 5, 6, 7). No reset pull on any of the four — S3 datasheet Table 2-1 |
| `PYRO1..4_CONT` | 10, 11, 12, 42 | unchanged |
| `FC_ARM` | 44 | the arm line (`U0RXD`, ROM boot pull-up — contained by the OC consent stage `Q14`); see [`arm-watchdog-rework.md`](arm-watchdog-rework.md). `PYRO_ARM` on GPIO8 and `WDT_PET` are gone |
| `ESP_I2S_SD` / `ESP_I2S_FSYNC` | 13, 14 | I2S data and frame sync to the OC |
| `ESP_I2S_WS` / `ESP_I2S_BCLK` | 18, 21 | I2S word select and bit clock |
| `ESP_SDA` / `ESP_SCL` | 36, 37 | I2C to the OC, 5.11 k to `V_MCU_SWTCH`. (An earlier revision of this table listed 33/35 — those are FIRE pins now) |
| `MAG_CS` | 1 | V2: the magnetometer (`U3`, now an MMC5983MA) is on the `SENS_*` SPI bus with the IMU and baro, on its own chip select; `R118` (10 k, like `R4`/`R5`) pulls it up to `V_MCU_SWTCH`. On V1.0.x GPIO1/2 were `MAG_SDA`/`MAG_SCL` (I2C to the QMC5883P, pull-ups `R117`/`R118`) — the magnetometer had moved off the OC's power-monitor bus onto ours, where the driver lives |
| `FC_EN_HOLD` | 17 | self-hold into `D9`. **Deliberately not GPIO3**, and **must stay in GPIO0–21** — the in-flight latch needs the RTC hold (`SOC_RTCIO_PIN_COUNT = 22`); above GPIO21 `gpio_hold_en` still returns `ESP_OK` but degrades to deep-sleep-only |
| `Net-(U32-GPIO19)` / `Net-(U32-GPIO20)` | 19, 20 | USB-Serial-JTAG, through the `U1` mux — the console and flashing path |
| `IND_1` / `IND_2` | 48 (V2), 45 | LED drives, driven high to light. `IND_1` → `R70` (5.11 k) → `D10` **red** (since 2026-11-30; the steady power light, the firmware's `RED_LED_PIN`): on V2 from GPIO48 (pad 36, since 2026-11-22; see *V2 moves `IND_1`* below), before that on `U0TXD`, GPIO43 (red on V1.0.x; weak reset pull-up, ~73 µA — dark, and the green die's higher knee keeps it darker still); `IND_2` → `R71` (5.11 k) → `D11` **blue** (the blinking heartbeat, the firmware's `BLUE_LED_PIN`; see README *The revision*) on the VDD_SPI strap. Any color is safe there: GPIO45 drives the anode through `R71` and the cathode goes to GND, so the LED can only pull the pin down. Only a pull-up on GPIO45 (an LED wired from a rail into the pin, for example) would select 1.8 V |
| `VBUCK_OK` | 3 | hold-up status, `R137`/`R138` divider off `V_BUCK`, read as ADC1_CH2 — see the GPIO3 correction above |


**Spare on the flight computer: GPIO47 and GPIO48** — the two flash-adjacent pads (37, 36) freed by the
2026-09-03 swap. Everything else is spent: GPIO3 carries `VBUCK_OK`, GPIO38 carries `PYRO1_FIRE`,
GPIO43 carries `IND_1` and GPIO44 carries `FC_ARM` — so both UART0 IO_MUX pads are gone. That is not
"no console": the S3 routes any UART through the GPIO matrix, and one can be put on GPIO47/48 if ever
wanted; day to day the console is USB-Serial-JTAG. GPIO45 is **not** free either (`IND_2`), GPIO46
carries the strapping network, and **GPIO26 stays unused** for the quad-PSRAM reason argued above.
*(This paragraph has been wrong twice: it claimed GPIO3/38/43/44 free until 2026-08-30, and
GPIO43 free until 2026-09-04.)* **On V2 it no longer holds:** GPIO47 carries `PPS` and GPIO48
carries `IND_1`, and GPIO43 is free again; the V2 notes below list what is spare.

**V2 adds GPIO15 and GPIO16** (pads 21, 22, `XTAL_32K_P`/`XTAL_32K_N`): the flight computer's
32.768 kHz crystal `Y3` and its caps `C110`/`C111` are gone, because the firmware never selected
it. Both pads carry no-connect flags in the schematic. They are RTC-capable (inside GPIO0–21), and
re-using either one gives up the option of fitting the crystal again for FC light sleep.

**V2 also frees GPIO2** (pad 7): the magnetometer moved from I2C to the sensor SPI bus, so its
clock pin went and `R117` with it; GPIO1 stayed as its chip select `MAG_CS`. GPIO2 carries a
no-connect flag, is RTC-capable and is not a strapping pin.

**V2 moves `IND_1` to GPIO48** (pad 36, `SPICLK_N`; schematic and layout 2026-11-22). In the V2
layout pad 49 (GPIO43) has no via site: pads 47–51 need five and the space around them holds four.
GPIO2 (pad 7) was tried first and is boxed in as well. Pad 36 is on the side of the chip facing
`R70`, so the route is 14.4 mm with three vias. GPIO48 resets as an input with no pull and is not
in the power-up glitch table (datasheet v2.2, Tables 2-1 and 2-2), so `D10` stays dark through
reset. It is not RTC-capable, which an LED does not need. It sits in the VDD_SPI domain, which is
3.3 V on this part. **GPIO43 (`U0TXD`, pad 49) is free again** and carries a no-connect flag: the
flight computer has a hardware UART0 TX pad back (RX, GPIO44, is still `FC_ARM`). V2's spare
flight-computer pads are now **GPIO2, GPIO15, GPIO16 and GPIO43**. A V2 flight-computer board header
must put `IND_1` on GPIO48; `board_m1.h` (rev1) keeps GPIO43.

### Out computer `U15` — on `+3V3`, always on

Keeps the radio (`L_CS`, `L_BUSY`, `L_DI01`, `L_RST`, `L_RXEN`), the shared
memory bus (`M_SCK`, `M_MOSI`, `M_MISO`, `M_FLASH_CS`), the power-monitor and
pack-monitor I2C (`SEN_SCL`, `SEN_SDA` — the magnetometer has moved off it),
its boot flash and USB. It gains the
six `ESP_*` link pins on GPIO1–6 and `FC_EN_OC` on GPIO7.

**Spare on the out computer: GPIO9, 12, 34, 39, 40, 41, 42, 43, 44, 45, 47, 48**
— twelve pads freed by the sensors, GNSS and pyro moving away.

**GPIO39–42 are among them, so the out computer has regained hardware JTAG.**
The single-MCU board spent all four on the GNSS pair, `BMP585_INT` and
`PYRO4_CONT`; those signals now belong to the flight computer, which spends its
own four. Nothing was designed to recover the out computer's JTAG — it is a side
effect of the split, and it is worth knowing before someone spends those pads
again.

### Correction — the 2026-11-21 layout pin move on the out computer (V2)

Routing V2 showed that seven out-computer signals could not leave their pads:
the hold-up charger (`U47`, `L6`, `L11` and their zones) sits on the back
directly under `U15`'s GPIO1–14 corner, so there is nowhere to drop a via. They
moved to pads on the other two sides of the package. Every statement above that
names one of these pins is historical; the netlist is the authority.

| signal | was | now | pad |
|---|---|---|---|
| `FC_EN_OC` | GPIO7 | **GPIO48** (SPICLK_N) | 36 |
| `L_CS` | GPIO13 | **GPIO47** (SPICLK_P) | 37 |
| `ESP_I2S_FSYNC` | GPIO4 | **GPIO34** | 39 |
| `ESP_I2S_WS` | GPIO1 | **GPIO39** (MTCK) | 44 |
| `ESP_I2S_BCLK` | GPIO2 | **GPIO40** (MTDO) | 45 |
| `L_BUSY` | GPIO14 | **GPIO41** (MTDI) | 47 |
| `L_RXEN` | GPIO10 | **GPIO42** (MTMS) | 48 |

Checked against the ESP32-S3 datasheet v2.2 (Tables 2-1, 2-2 and 3-1) on
2026-11-21, after the move. None of the seven new pads is a strapping pad and
none is in the power-up glitch table, so `FC_EN_OC` and `L_RXEN` still cannot
assert before firmware runs; the pads they left (GPIO7, GPIO10) are in that
table. GPIO47 and GPIO48 are input-enabled with no pull at and after reset;
GPIO34, 40, 41 and 42 are input-enabled after reset with no pull. GPIO43, 44
and 45 were left alone for the reasons already given.

**One of the seven does carry a reset pull: GPIO39 (MTCK).** The chip turns on
its weak pull-up (45 kΩ typical) after reset unless `EFUSE_DIS_PAD_JTAG` is
burnt, and it is not (Table 2-1, note 7). This section said until that check
that none of the seven had one. The pad carries `ESP_I2S_WS`, an input the
flight computer drives, so the cost is about 60 µA into the unpowered flight
computer's pad during pad standby, until firmware turns the pull off; the V2
out-computer header does that at boot. **Do not put `FC_EN_OC` or `L_RXEN` on
GPIO39 in a later move:** against their 100 k pull-downs (`R84`, `R142`) that
pull-up reads high, which starts the switched rail or asserts the receive
enable at every reset.

**Consequences.** The out computer's pad JTAG is spent again (GPIO39–42); the
link pins no longer equal `rocket-computer`'s numbers, so the out-computer board
header needs these seven constants (`ESP_I2S_SD`=3, `ESP_SDA`=5, `ESP_SCL`=6 are
unchanged); none of the new pads is an RTC pad. A V2 header with them
(`board_m2.h`, build flag `TR_BOARD_M2`) is on the local firmware branch
`oc/beetle-v2-pin-map` since 2026-11-21, not merged. **Spare on the out computer
now: GPIO1, 2, 4, 7, 9, 10, 12, 13, 14** — bare, and not reachable in this
layout — **and GPIO43, 44, 45.** The no-connect flags came off pads 36 and 37.

### Why these numbers

GPIO1–7 on the out computer are `rocket-computer`'s out-computer numbers exactly
(`ESP_I2S_WS`=1, `ESP_I2S_BCLK`=2, `ESP_I2S_SD`=3, `ESP_I2S_FSYNC`=4,
`ESP_SDA`=5, `ESP_SCL`=6, enable=7), so that firmware ports with a board header alone.

The flight computer matches on the two I2S clock lines but not the data pair.
`rocket-computer`'s P4 puts `ESP_I2S_SD`/`ESP_I2S_FSYNC` on GPIO19/20; on an S3 those
pads *are* USB D−/D+, and this board spends them on the USB mux. GPIO13/14 take
their place, which is a two-constant change in the flight-computer board header.

**The pressure this document was written about is gone.** Two processors offer
roughly 50 usable pads against a demand of 25 plus six link wires and two enable
lines. The interesting constraint is no longer count — it is which pads on an S3
can host USB and I2S at the same time, and the answer is that they cannot.
