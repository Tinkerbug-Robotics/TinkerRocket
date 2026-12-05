#pragma once

#include <stdint.h>

// V8 PCB pin map + board topology for the flight computer (ESP32-P4)
// (#411, tracking #408). Selected with TR_BOARD_V8=1:
//   idf.py -B build_v8 -DTR_BOARD_V8=1 build
//
// Net names in comments are the V8 schematic nets (2026-07-05 capture).
// Values marked TODO are unconfirmed — replace as bring-up proceeds.
//
// THIS MAP IS V8-ONLY. It is bench-proven on the physical V8 boards
// (2026-08-17: commanding channel 3 fires connector 3, channel 1 fires
// connector 1), and the V8 PCB was never committed, so this header is its
// only record — do not "correct" it against hardware/tinker-mantis/, which
// holds V9/V10. Those boards moved PYRO_ARM to 16, PYRO2_FIRE to 11 and
// PYRO3_FIRE to 9, and gave GPIO5 to the power latch; build them with
// -DTR_BOARD_V9=1 (board_v9.h), which explains what this map does to them.
struct board_pins
{
    // ### Sensor SPI bus (SENS_* nets) ###
    static constexpr uint8_t SPI_SCK = 53;  // SENS_SCLK
    static constexpr uint8_t SPI_SDO = 51;  // SENS_SDO
    static constexpr uint8_t SPI_SDI = 52;  // SENS_SDI

    // ### GNSS serial ###
    // Label perspective RESOLVED 2026-08-03 against the as-built KiCad, both
    // ends, pad->net->component-pin. The nets are named from the MODULE's
    // point of view, not ours:
    //   net GNSS_TX = P4 GPIO3 -> J3.2 -> SAM-M10Q U1 pad 13 = TXD (it drives)
    //   net GNSS_RX = P4 GPIO4 -> J3.1 -> SAM-M10Q U1 pad 14 = RXD (it listens)
    // So OUR receive pin is GPIO3 and OUR transmit pin is GPIO4 — the reverse
    // of what the net names suggest if you read them from the FC's side. These
    // constants are the FC's own rx/tx (they are passed straight to
    // uartBegin(baud, rx, tx)), so they must be 3 and 4 in that order. V7 had
    // it right; the V8 header had it backwards and the driver's swap probe was
    // silently papering over it at ~1.5 s of boot cost.
    // J1 pin 5 is CARRIER-DEPENDENT, and the two carriers put opposite
    // directions on it (#837 item 4).  Both fit the same BM05B-SRSS-TB and
    // agree on pins 1-4 (module RXD / module TXD / VSYS / VSS), so they are
    // mechanically interchangeable — pin 5 is the one place they differ:
    //
    //   gnss-sam10m8-18mm-hv   J3.5 -> R9 (1k) -> PPS -> U1.7 TIMEPULSE
    //                          i.e. a module OUTPUT; an INPUT to the FC.
    //   gnss-px1105r-...-ext-ant  J4.5 -> net RXD2 -> U1.15 RXD2
    //                          i.e. a module INPUT; an OUTPUT from the FC.
    //
    // This used to read "GNSS_RXD2 on GPIO2 (the receiver's second UART) is
    // unused by firmware", which is only true of the px1105r.  Implementing
    // that "second UART" with a SAM-M10Q fitted would drive GPIO2 push-pull
    // into the module's push-pull TIMEPULSE through R9 — a sustained ~3 mA
    // contention on a u-blox output — and any read of that port would parse a
    // 1 Hz square wave as NMEA/UBX.  In the other direction it means the free
    // 1 PPS the SAM-M10Q carrier already routes to a P4 GPIO is being thrown
    // away because the header called it a UART line.
    //
    // Do not use GPIO2 without first establishing which carrier is fitted. The
    // default V8 image never does (it hard-selects the UBlox driver), so it
    // leaves GPIO2 alone. The auto image (-DTR_GNSS_AUTO=1) establishes it at
    // boot, as on the V9 (TR_Sensor_Collector's gnss_detect.h tells the u-blox
    // from the mosaic by what each answers on pins 1-2). Only once it has
    // found the mosaic-G5 does the mosaic's driver read pin 5, as the 1PPS
    // coming through the harness's 1 kOhm; the u-blox path never touches it.
    // The mosaic-only build (-DTR_GNSS_MOSAIC=1, the Goblin's) establishes it
    // by being built (config.h GNSS_PPS_PIN). None of them ever drives the
    // pin. J1 here is the V9's J1: the same
    // BM05B-SRSS-TB with the same pins 1-5, so the Goblin's mosaic harness
    // fits it as it is.
    static constexpr uint8_t GNSS_RX = 3;   // FC receives; module TXD drives this
    static constexpr uint8_t GNSS_TX = 4;   // FC drives;   module RXD listens here
    static constexpr int8_t  GNSS_J1_PIN5 = 2;   // net GNSS_RXD2: carrier-dependent, see above
    static constexpr int8_t GNSS_RESET_N = -1;
    static constexpr int8_t GNSS_SAFEBOOT_N = -1;

    // ### Sensor CS / bus pins ###
    static constexpr int MMC5983MA_CS = -1;    // no MMC5983MA on V8
    static constexpr uint8_t BMP585_CS = 41;   // BMP585_CS
    static constexpr uint8_t ISM6HG256_CS = 49;// ISM6HG256_CS
    static constexpr uint8_t IIS2MDC_SDA = 47; // IIS2MDCTR_SDA
    static constexpr uint8_t IIS2MDC_SCL = 48; // IIS2MDCTR_SCL
    // IIS2MDC -> board rotation (deg, CCW about +Z) on its normalized frame
    // (magTypeChipSign): U23 sits where V9's U3 does, so +90 (#204, #1589).
    static constexpr float MAG_ROT_Z_DEG_IIS2MDC = 90.0f;

    // --- IMU and MMC5983MA placement (sensor -> board frame) ---
    // A reading is multiplied by AXIS_SIGN, chip axis by chip axis, as it is
    // read (SensorCollector::configureAxisSigns), and the converter then turns
    // it ROT_Z_DEG, CCW about +Z. Every sign is +1 on a board whose parts sit
    // on the front, so what is logged is what the chip read; only a part on
    // the back has one (board_m2.h). These were config.h's, one pair for
    // every board, until the Beetle V2 moved its IMU and magnetometer to the
    // back.
    // No MMC5983MA here: its angle is still the one the status query reports.
    static constexpr float  ISM6HG256_ROT_Z_DEG    = -45.0f;
    static constexpr int8_t ISM6HG256_AXIS_SIGN[3] = {1, 1, 1};
    // The gyro's rail flag (config::EKF_SHOCK_GYRO_RAIL_FRAC), a fraction of
    // the nominal 4000 dps on each chip axis; and no roll through the rail
    // (the raw filter holds all three axes, as before)
    static constexpr float  GYRO_RAIL_FRAC         = 0.95f;
    static constexpr bool   ROLL_THROUGH_RAIL      = false;
    static constexpr float  MMC5983MA_ROT_Z_DEG    = 180.0f;
    static constexpr int8_t MMC5983MA_AXIS_SIGN[3] = {1, 1, 1};

    // ### Part presence ###
    static constexpr bool USE_BMP585 = true;
    static constexpr bool USE_MMC5983MA = false;  // not populated on V8
    static constexpr bool USE_GNSS = true;
    static constexpr bool USE_ISM6HG256 = true;
    // #1485: FIFO capture is proven on the mini first; this board keeps
    // one read per DRDY edge until it has been benched on the FIFO path.
    static constexpr bool ISM6_FIFO_CAPTURE = false;
    static constexpr bool USE_IIS2MDC = true;

    // ### Sensor interrupt pins ###
    static constexpr uint8_t ISM6HG256_INT = 50;  // ISM6HG256_INT1
    static constexpr uint8_t BMP585_INT = 42;     // BMP585_INT
    static constexpr int MMC5983MA_INT = -1;      // no MMC5983MA on V8
    static constexpr uint8_t IIS2MDC_INT = 46;    // IIS2MDCTR_INT

    // ### Camera (same nets as V7: Camera_TX=30, Camera_RX=31, CAM_ACT=32) ###
    // The camera nets are named from the FC's perspective — Camera_TX is the
    // line the FC transmits on, into the camera's RX pad — the OPPOSITE of
    // the GNSS_TX/GNSS_RX convention above (named from the module's side).
    // Netlist-verified against the archived V8 project: GPIO30 = Camera_TX ->
    // J6.4 and GPIO31 = Camera_RX -> J6.3, BOTH WIRED STRAIGHT THROUGH — V8
    // has NO series resistors on these nets (the 1k R30/R32 are a V9 addition,
    // see board_v9.h) and the connector is J6, not V9's J4. The constants below
    // are correct (two RunCam Split 4 units answered GET_DEVICE_INFO and
    // recorded on this mapping) — don't "fix" them to a module-perspective
    // reading of the nets.
    //
    // GoPro shutter: a Hero 10 toggles recording on a short pull-to-ground of
    // the line the FC drives, i.e. net Camera_TX / J6.4 / GPIO30 — the SAME pad
    // as RUNCAM_TX_PIN, so exactly one camera mode may own it at a time. There
    // is no separate GoPro power pin on this board: power is the CAM_ACT gate
    // below, shared with the RunCam path. (The old CAM_PWR_PIN = 30 constant
    // named a data pin as "power" and was never reachable — removed.)
    static constexpr int8_t CAM_SHUTTER_PIN = 30;  // GoPro shutter (net Camera_TX, J6.4)
    static constexpr int8_t RUNCAM_RX_PIN = 31;    // FC receives (net Camera_RX, camera's TX pad)
    static constexpr int8_t RUNCAM_TX_PIN = 30;    // FC transmits (net Camera_TX, camera's RX pad)
    static constexpr int8_t RUNCAM_PWR_PIN = 32;   // camera power gate (CAM_ACT)

    // ### Pyro channels — FULL REMAP vs V7 ###
    // SAFETY: first V8 power-up must scope-verify the FIRE pads stay quiet
    // at boot (no squibs connected). All output init goes through
    // safePyroOutputInit; check each pin's P4 IO-MUX default function
    // (the V7 hazard was pins 14-19 defaulting to SPI2/SPI3 — see 421dd63).
    static constexpr uint8_t PYRO_ARM_PIN   = 5;   // PYRO_ARM
    static constexpr uint8_t PYRO1_FIRE_PIN = 6;   // PYRO1_FIRE
    static constexpr uint8_t PYRO1_CONT_PIN = 7;   // PYRO1_CONT
    static constexpr uint8_t PYRO2_FIRE_PIN = 9;   // PYRO2_FIRE
    static constexpr uint8_t PYRO2_CONT_PIN = 10;  // PYRO2_CONT
    static constexpr uint8_t PYRO3_FIRE_PIN = 11;  // PYRO3_FIRE
    static constexpr uint8_t PYRO3_CONT_PIN = 12;  // PYRO3_CONT
    static constexpr uint8_t PYRO4_FIRE_PIN = 13;  // PYRO4_FIRE
    static constexpr uint8_t PYRO4_CONT_PIN = 14;  // PYRO4_CONT
    // One arm for all four channels: no further arm lines (V5's per-channel
    // arms ride PYRO_ARM_GANG_PINS). Continuity reads with the arm down, and
    // LOW means a load is present (#264).
    static constexpr int8_t PYRO_ARM_GANG_PINS[3] = {-1, -1, -1};
    static constexpr int  PYRO_CONT_CLOSED_LEVEL = 0;
    static constexpr bool PYRO_CONT_NEEDS_ARM    = false;

    // ### Fin servos ###
    // CONFIRMED against the board files: each EXP net's package pin was read
    // out of hardware/rocket-computer/rocket-computer.kicad_pcb and matched to
    // the ESP32-P4 pin assignment in the schematic. The four servo signals are
    // EXP_01..04 in order, which is what was already assumed here.
    //
    // The full expansion map, for anyone wiring the other eight channels:
    //
    //   net       GPIO   pkg pin      net       GPIO   pkg pin
    //   EXP_01     45      87         EXP_07     29      58
    //   EXP_02     44      86         EXP_08     28      57
    //   EXP_03     43      84         EXP_09     38      70
    //   EXP_04     54      98         EXP_10     37      69
    //   EXP_05     39      80         EXP_11     34      65
    //   EXP_06     40      81         EXP_12     33      64
    //
    // All twelve come out on the 16-pin Molex 878321620: pins 3..8 carry
    // EXP_01..06 ascending, then pins 9..14 carry EXP_12..07 DESCENDING --
    // pin 9 is EXP_12, not EXP_07. Pins 1-2 are a MOSFET-switched return
    // (Q8, PMPB14XNX, source on GND); pins 15-16 are VBATT.
    static constexpr uint8_t SERVO_PIN_1 = 45;  // EXP_01, connector pin 3
    static constexpr uint8_t SERVO_PIN_2 = 44;  // EXP_02, connector pin 4
    static constexpr uint8_t SERVO_PIN_3 = 43;  // EXP_03, connector pin 5
    static constexpr uint8_t SERVO_PIN_4 = 54;  // EXP_04, connector pin 6

    // ### Indicators ###
    // GPIO17 (PIEZZO) is left undriven: piezo firmware removed.
    // IND_1 = red, IND_2 = blue.  CONFIRMED on V9 hardware (bench 2026-08-24,
    // #847), which carries the SAME pins and the same IND_1/IND_2 nets — so this
    // is inferred here, not separately measured on a V8 board.  Good enough to
    // stop guessing; re-check on V8 silicon before relying on it for anything
    // beyond indicator polarity.
    //
    // #837 item 1: the V9 SCHEMATIC disagreed with the V9 bench result, and
    // the schematic was the one corrected (see board_v9.h).  The V8 archive
    // wires this identically — GPIO27 -> IND_1 -> R59 -> D4, GPIO26 -> IND_2
    // -> R60 -> D5 — so whatever the V8 archive's D4/D5 value fields say, the
    // inference above still stands on the same footing it always did.
    static constexpr uint8_t RED_LED_PIN = 27;    // IND_1
    static constexpr uint8_t BLUE_LED_PIN = 26;   // IND_2

    // No hold-up supercap sense on this board (#1409).
    static constexpr int   SCAP_ADC_PIN       = -1;
    static constexpr float SCAP_DIVIDER_RATIO = 1.0f;   // unused with no pin

    // ### I2C command/config channel to the OutComputer ###
    static constexpr uint8_t ESP_SDA_PIN = 23;  // ESP_SDA (OC pin 5)
    static constexpr uint8_t ESP_SCL_PIN = 22;  // ESP_SCL (OC pin 6)

    // ### I2S high-frequency telemetry to the OutComputer ###
    // ESP_* net convention (must match the OC's board_v8.h per-net):
    //   ESP_SCLK = bit clock, ESP_SDO = FC data out, ESP_CS = word select,
    //   ESP_SDI = frame sync.
    static constexpr int I2S_BCLK_PIN  = 21;  // ESP_SCLK (OC pin 2)
    static constexpr int I2S_WS_PIN    = 18;  // ESP_CS   (OC pin 1)
    static constexpr int I2S_DOUT_PIN  = 19;  // ESP_SDO  (OC pin 3)
    static constexpr int I2S_FSYNC_PIN = 20;  // ESP_SDI  (OC pin 4)

    // ### Power gates (new on V8: FC switches these rails) ###
    static constexpr int GPS_ACT_PIN = 15;    // GPS_ACT — GNSS rail enable
    static constexpr int SERVO_ACT_PIN = 8;   // SERVO_ACT — servo-power MOSFET
                                              // (the #345 "guaranteed fix";
                                              // driven high at boot for now,
                                              // pad-relax integration is a
                                              // follow-up)
    // #1768: which side the MOSFET switches is not confirmed against a
    // netlist here, so the rail is never cut in flight, as on the V7.
    static constexpr bool SERVO_ACT_SWITCHES_SUPPLY = false;

    // ### Power latch (V9+ only; -1 = the FC cannot hold its own rail) ###
    static constexpr int PWR_HOLD_PIN = -1;
};
