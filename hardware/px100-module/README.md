# px100-module — PX100 Module (GNSS, IMU and processor)

The PX100 GNSS carrier ([`gnss-px100-18mm-hv/`](../gnss-px100-18mm-hv/)) with a processor and an IMU added beside the
receiver. The processor reads the PX100 and the IMU, helps close the PX100's Doppler loop with IMU aiding, and runs a
Kalman filter that fuses both into one GNSS/IMU state for the host. You flash it from a Mac over USB-C with no probe or
other special hardware. Started 2026-10-26 from the carrier's in-work V2, which already has the L5 input fix and C48 as
a 0 Ω link.

**State (2026-10-26):** the schematic is complete on three sheets.
- ERC finds no errors. Its 84 warnings are 74 off-grid endpoints (69 inherited, 5 from D8/D9 on the root sheet's
  off-grid power line) and 10 pin-to-pin notes. The pin-to-pin notes come from the ISM6HG256X and SP0503BAHT library
  symbols the Beetle and Mantis also use, whose pins are typed "Unspecified".
- The PCB is still the carrier's routed board, renamed. **Run Update PCB from Schematic next.**
  - It brings in 50 new footprints, renets 14 pads and updates 16 part fields.
  - Then place the new parts and grow the outline. The 28.3 × 30.8 mm carrier outline cannot hold the processor and
    USB-C.
- Nothing is committed.

## Sheets

| Sheet | Holds |
|---|---|
| root (`px100-module.kicad_sch`) | J3 and its series resistors, the ADP7142 3.3 V LDO with D8/D9 OR-ing VSYS and USB VBUS into it, the 1.8 V LDO for the LNAs (U5, LP5907SNX-1.8 in the 1 × 1 mm X2SON since 2026-10-26: LCSC C139378, thermal pad to GND, drawn with KiCad's TPS7A20xxxDQN symbol, which has the same pinout), the power LED, the mounting holes |
| `receiver.kicad_sch` ("RF chain and PX100") | the carrier's RF chain and the PX100 with its TCXO, RTC crystal, core regulator parts and decoupling, now drawn with the pins in numerical order |
| `processor.kicad_sch` ("Processor, IMU and USB-C") | RP2354A with its regulator, crystal, decoupling, BOOTSEL button and test pads; ISM6HG256X IMU; USB-C with ESD; the PX100 control lines |

## Processor: RP2354A

The RP2354A is an RP2350 (two 150 MHz Cortex-M33 cores, single-precision FPU, double-precision coprocessor, 520 KB SRAM,
12 PIO state machines) with 2 MB of flash in the package. I chose it over the ESP32-H2 first named for this board:
- **The H2 has no FPU.**
- **Mac flashing:** its USB boot loader is in ROM, so it flashes from a Mac with only a cable and can't be bricked.
- **Timing:** its PIO can timestamp PPS and the IMU's data-ready line to the clock cycle.
- **Current:** it draws little, which the 3.3 V LDO needs.

U6 uses `Custom:RP2354A_SplitPower`, KiCad's RP2354A with each power pin drawn on its own, so every decoupling and
regulator part is drawn on the pin it serves:
- **Top edge:** the +3V3 pins sit on one rail, each with its cap. R16 feeds VREG_AVDD, with C70 on that pin.
- **Bottom edge:** L17 runs from VREG_LX into the +1V1 rail, with C69 on VREG_FB and one cap on each DVDD pin.
- **IMU and USB-C:** C75/C76 sit on the IMU's VDD/VDDIO pins, with C77 on the IMU's +3V3, and C74 on J2's VBUS pins.

Its circuit follows Raspberry Pi's *Hardware design with RP2350* minimal design (RP2350A Minimal R4) part for part:

| Part | Value | Note |
|---|---|---|
| L17 | Abracon AOTA-B201610S3R3-101-T, 3.3 µH | the only inductor Raspberry Pi approves; polarity dot (pad 1) to +1V1, pad 2 to VREG_LX, as in their design. Footprint `Footprints:L_Abracon_AOTA-B201610` uses their lands (MIT licence) |
| C65, C69, C70 | 4.7 µF | VREG_VIN, the +1V1 output, VREG_AVDD |
| R16 | 33 Ω | VREG_AVDD RC filter with C70 |
| C57–C64, C66–C68 | 100 nF | one per IOVDD pin (1, 11, 20, 30, 38, 45), C63 at ADC_AVDD (44), C64 shared by pins 53/54, one per DVDD pin (6, 23, 39) |
| C71 | 10 µF | 3.3 V bulk at U6 |
| Y3, C72, C73, R17 | ABM8-272-T3 12 MHz, 15 pF, 15 pF, 1 kΩ | the crystal Raspberry Pi insists on, with their load caps and XOUT resistor for 3.3 V IOVDD |
| R20, R21 | 27 Ω | USB series termination at U6 |
| R22, SW1 | 1 kΩ, Würth 434133025816 | BOOTSEL strap on QSPI_SS, as in their design |

The QSPI data and clock pins stay open: the flash is inside the RP2354A.

**GPIO map**

| GPIO | Function | Net |
|---|---|---|
| 0 | UART0 TX → PX100 RXD1 (pin 18) | GNSS_RX |
| 1 | UART0 RX ← PX100 TXD1 (pin 19) | GNSS_TX |
| 2 | PPS from PX100 pin 31 (time it with PIO) | PPS |
| 3 | PX100 reset, through R24 1 kΩ into the PX100's 10 kΩ / 1 µF reset RC | PX100_RST_DRV → PX100_RSTN |
| 4 | UART1 TX → host, J3.2 through R8 | HOST_TX |
| 5 | UART1 RX ← host, J3.1 through R7 | HOST_RX |
| 6 | PX100 BOOT_SEL (low at reset = the PX100's ROM boot loader) | PX100_BOOT_SEL |
| 16–19 | SPI0 RX/CSn/SCK/TX to the IMU | IMU_SDO, IMU_CS, IMU_SCK, IMU_SDI |
| 20, 21 | IMU INT1, INT2 | IMU_INT1, IMU_INT2 |
| 25 | status LED D10 through R25 | LED_STAT |
| 7–15, 22–24, 26–29 | free (no-connect flags) | — |

J3.5 still carries the PX100's PPS straight to the host through R9, so the host keeps its own time reference.

**Flashing from a Mac.**
- A blank RP2354A, or one reset with BOOTSEL (SW1) held, enumerates as a USB drive. Drag a UF2 onto it, or use
  `picotool load`.
- Firmware built with the Pico SDK's USB stdio returns to the boot loader on `picotool reboot -u -f`, so the button is
  only a fallback.
- RUN (TP5) can be shorted to ground to reset the chip.
- With GPIO3/GPIO6 on the PX100's RSTN/BOOT_SEL and its UART on GPIO0/1, firmware that bridges USB to the PX100's UART
  lets the same Mac reflash the PX100 through its ROM loader with the existing SkyTraq tools.

## IMU: ISM6HG256X

U7 is the Beetle's and Mantis's IMU, wired the same way:
- 4-wire SPI with a 10 kΩ pull-up on CS (R23);
- SDX/SCX tied low, the aux pins open;
- 100 nF on VDD and VDDIO (C75, C76) and 10 µF bulk (C77).

Both interrupts reach the processor. The register map and driver logic carry over from the flight computers; the I/O
layer moves to the Pico SDK.

## Power

U2 (ADP7142, 3.3 V, 200 mA) now feeds the PX100 (120 mA), the RP2354A (roughly 20–40 mA), the IMU, the LNAs (about
10 mA through U5) and the LEDs, about 175 mA in all. Two Schottky diodes (NSR0320MW2T1G) feed it:
- **D8** from VSYS (J3.3, after the common-mode choke FL1);
- **D9** from USB VBUS.

So the module runs from either source, and neither back-feeds the other. Each diode drops about 0.3 V.

U2 dissipates (VIN − 0.3 V − 3.3 V) × 0.175 A. That is about 0.25 W from USB and about 0.8 W from an 8 V VSYS. The
carrier's 126 mA already ran U2 above 60 °C, so measure it before relying on the board from VSYS.

## Changes to the PX100 side (2026-10-26 review)

- **Symbol:** U1 uses the new `Custom:PX100-5C-01A_Numbered` symbol.
  - Pins 1–20 run down the left side and 21–40 down the right; the exposed pad (41) is at the bottom.
  - The carrier keeps the original `PX100-5C-01A` symbol.
  - U1 and every capacitor kept their UUIDs, so the copied PCB stays linked.
- **VDD_RF:** one 1 µF per pin, as in SkyTraq's reference. C51 (pin 35), C52 (pin 2) and C54 (pin 39) join C50 (pin 1),
  C49 (pin 34) and C53 (pin 38).
- **VDD11:** C41 (2.2 µF) is drawn at pin 16 and C40 (1 µF) at pin 23, as in the reference. **On the board, put C41 at
  pin 16:** the carrier fed pin 16 through In2 and two vias with no capacitor near it.
- **PX100 control:** the processor drives RSTN and BOOT_SEL. They became the global nets PX100_RSTN and PX100_BOOT_SEL,
  with test pads TP2 and TP1.
- **Y1 pin 1:** left open, so any of the three Epson TCXOs fits, the TG-5006CG-12H included. Its GND symbol moved to
  pin 2.
- **Kept from the carrier's V2:**
  - L13 is not fitted and C37 is 1.3 pF, so the L5 input has no DC path to ground.
  - C48 is a 0 Ω link, so the TCXO drives TCXO_I directly.
- **BOM:** the V1 builds' in-stock substitutions are now the BOM itself.
  - CL05A105KO5NNNC replaces the backordered 25 V 1 µF.
  - RC0402FR-0710KL replaces the 10 kΩ 0402WGF1002TCE.
  - GRM1555C1H330GA01D replaces the 33 pF.
  - DLW21SN670SQ2L replaces FL1.
- **Not changed:** V_BACK stays on +3V3, so every power-up is a cold start.

## Layout to do (after Update PCB)

1. **Outline.** Grow the board for U6, J2, U7, Y3, SW1 and about 40 passives. Keep the PX100's RF section and shield
   frame as routed.
2. **Core regulator.** Copy Raspberry Pi's minimal-design layout for C65, C69, C70, R16 and L17, with L17's dot toward
   +1V1. Return VREG_PGND (pin 47) straight to its own ground pins, as their guide describes.
3. **Placement and USB.**
   - Each 100 nF sits at its pin, and Y3 with C72/C73/R17 sits close to XIN/XOUT.
   - USB_D+/D− run as a 90 Ω pair over solid ground; size it for the JLC04161H-3313 prepreg in KiCad's calculator.
   - R20/R21 sit next to U6, and CR1 next to J2.
4. **U6's exposed pad** is its main ground. The board's vias are already filled and capped, so vias in that pad are
   fine.
5. **IMU.** Place U7 away from U2's heat and the shield frame. Silk its axes; its orientation will matter to the filter.
6. **Nets that change on the copied copper:**
   - Y1 pad 1 loses its GND net, so remove the ground at that pad.
   - The VSYS track from FL1 pin 2 to C3 must break for D8.
   - R7/R8 move to HOST_RX/HOST_TX.
7. **PX100 core regulator.** Put C41 at pin 16. Pull D7 and L16 in tight to pins 21/22: on the carrier, D7 sat 5.2 mm of
   track from pin 21.
8. **Labels.** Hide the new footprints' silk and fab labels after Update PCB, as on the carrier.

## Bring-up

1. **USB power alone:** +3V3, then +1V1 at about 1.1 V. The RP2354A should enumerate as a USB drive on the Mac.
2. **PX100 rails:** VDD_RF and VDD11 at 1.1 V, VDD_TCXO 3.0 V, V_CORE about 1.3 V. Check 26 MHz at pin 4. If the
   PX100 stays silent, refit C48 as 1 nF.
3. **UART bridge:** load a USB-to-UART bridge image and check that the PX100 answers at 115200 through GPIO0/1.
   Exercise RSTN and BOOT_SEL from GPIO3/GPIO6.
4. **LNA inputs:** with no RF connected, meter DC on pins 37 and 40, as for the carrier, and record it.
5. **IMU:** read U7's WHO_AM_I over SPI0, then check INT1/INT2.
6. **RF:** sky through a passive antenna on J1, or the HackRF rig into J1. Split the chain at C26 if nothing tracks
   (carrier README, *Bring-up*).

## Sourcing (checked 2026-10-26)

- **LCSC stocks:**
  - RP2354A (C41378174), ABM8-272-T3 (C20625731), USB4110-GF-A (C5143397), SP0503BAHTG (C7074);
  - the Würth button (C5504987) and every new passive.
- **Thin at LCSC:**
  - AOTA-B201610S3R3-101-T (C42411119): 1 in stock. Buy it from Abracon's distributors; don't substitute another
    inductor.
  - ISM6HG256XTR (C51931514): 9 in stock.
- **The carrier's remaining parts** come from the sources in its FABRICATION-NOTES.md: U1 from SkyTraq; U2, U3/U4, J1,
  Y1 the TG2016SMN stand-in.
- **Shield (2026-10-26):** a Masach two-piece pair replaces the carrier's Laird BMI-S-202.
  - **Parts:** SH1 is the MS209-10F frame and SH2 the MS209-10C cover, both tin-plated steel; Masach sells through
    DigiKey.
  - **Size:** 20.9 × 15.3 × 1.7 mm, about 1.9 mm with the cover on. That leaves about 1.5 mm clear under the frame's
    top web.
  - **Footprint:** `Footprints:Masach_MS209-10F_20.9x15.3mm` is a 1.5 mm pad ring on the 20.7 × 15.1 mm wall line,
    from Masach's drawing. Its inside is 19.2 × 13.6 mm.
  - **Height:** every part that could go inside is 1.1 mm or less. The tallest are D7 (SOD-323), L16 (0603) and L17
    (1.0 mm), then U1, U6 and Y2 at about 0.9 mm. The Würth BOOTSEL button is taller and must stay outside.
