#pragma once

#include <stdint.h>

// V9 PCB pin map + board topology for the flight computer (ESP32-P4).
// Selected with TR_BOARD_V9=1:
//   idf.py -B build_v9 -DTR_BOARD_V9=1 build
//
// This is the map of the Tinker-Mantis as fabbed, tag rocket-computer-v9.0.0
// (the folder was hardware/rocket-computer/ until 2026-09-24). The V10 (tag
// tinker-mantis-v10.0.0) has its own map: board_v10.h. It is NOT board_v8.h either: no V8 PCB was ever committed (the
// physical V8 bench boards predate the import), and three pyro pins moved
// between them.
//
// Verified 2026-08-17 two independent ways: `kicad-cli sch export netlist` on
// rocket-computer.kicad_sch, and a pad -> pinfunction -> net walk of U17 in
// rocket-computer.kicad_pcb at every commit that has ever touched that file
// (199ecec, bdcc507, 8f87aa0, 25fb08d, HEAD). Every GPIO below is identical
// across all of them; the one thing that ever changed is GPIO5, unconnected
// in the first two and wired to P4_EN_HOLD from the V9 pre-fab close-out
// (8f87aa0) onward.
//
// That walk stopped short of V10. It said "this single header covers V9 and
// V10", and that stopped being true with the V10 arm rework: V10 moved the arm
// to GPIO33 (where this map has EXP_12) and split it across both processors,
// so a V9 image on a V10 never arms (#1593). Build V10 with TR_BOARD_V10=1.
//
//   signal        board_v8.h    here (V9)
//   PYRO_ARM           5             16
//   PYRO2_FIRE         9             11
//   PYRO3_FIRE        11              9
//
// Everything else — all four CONT pins, PYRO1/PYRO4 FIRE, and every sensor,
// servo, I2S, I2C, indicator and power-gate pin — is the same on both maps.
//
// ### Why flashing V9 hardware with TR_BOARD_V8=1 is a silent hazard ###
//   * ARM never fires. On this board the arming FET is U9 (CSD16323Q3),
//     gate driven from PYRO_ARM through R21 (100 R), drain on PYRO_GND (the
//     squib return at J2). With GPIO16 undriven the return never reaches
//     ground and the only path left is R73, a 1 k bleed — roughly 8 mA off
//     the pack. That is enough to light a bench LED and nowhere near enough
//     to fire a real igniter.
//   * Channels 2 and 3 fire each other's connector, while PYRO2_CONT and
//     PYRO3_CONT still read their own channel correctly — so the app shows
//     the right channel armed and continuous, and the wrong squib goes.
//   * GPIO5 is this board's power latch (P4_EN_HOLD, below), not ARM, so an
//     arm request holds the FC's own rail up and a disarm releases it.
//
// ### SAFETY: first power-up of this revision ###
// Carried forward from board_v8.h and NOT yet done on V9 hardware: with
// NO squibs connected, scope all four FIRE pads and the ARM pad across reset
// and the whole boot sequence and confirm they stay quiet. All output init
// goes through safePyroOutputInit() (main.cpp); check each pin's P4 IO-MUX
// default function before trusting it — the V7 hazard was pins 14-19
// defaulting to SPI2/SPI3, see commit 421dd63. Note that the pins this
// revision uses for ARM (16) and PYRO2/PYRO3 FIRE (11, 9) were NOT part of
// the V8 bring-up scope check, so none of them has been cleared yet.
struct board_pins
{
    // ### Sensor SPI bus (SENS_* nets) ###
    static constexpr uint8_t SPI_SCK = 53;  // SENS_SCLK
    static constexpr uint8_t SPI_SDO = 51;  // SENS_SDO
    static constexpr uint8_t SPI_SDI = 52;  // SENS_SDI

    // ### GNSS serial ###
    // Same nets and same label-perspective trap as V8: the nets are named
    // from the MODULE's point of view, not ours —
    //   net GNSS_TX = P4 GPIO3 -> J1 -> receiver TXD (it drives)
    //   net GNSS_RX = P4 GPIO4 -> J1 -> receiver RXD (it listens)
    // so OUR receive pin is 3 and OUR transmit pin is 4. These constants are
    // the FC's own rx/tx (passed straight to uartBegin(baud, rx, tx)) and
    // must stay in that order; do not "fix" them to match the net names.
    // J1 pin 5 is CARRIER-DEPENDENT, and the two carriers put opposite
    // directions on it (#837 item 4).  Both fit the same BM05B-SRSS-TB and
    // agree on pins 1-4 (module RXD / module TXD / VSYS / VSS), so they are
    // mechanically interchangeable — pin 5 is the one place they differ:
    //
    //   gnss-sam10m8-18mm-hv   J3.5 -> R9 (1k) -> PPS -> U1.7 TIMEPULSE
    //                          i.e. a module OUTPUT; an INPUT to the FC.
    //   gnss-px1105r-...-ext-ant  J4.5 -> net RXD2 -> U1.15 RXD2
    //                          i.e. a module INPUT; an OUTPUT from the FC.
    //   mosaic-go G5 harness   J1.5 <- 1k <- the receiver's PPS (10-pin
    //                          socket pin 8); J1.1/J1.2 to its COM1 through
    //                          1k each; J1.3 not used. A module OUTPUT, so an
    //                          FC input, read only by the mosaic build
    //                          (-DTR_GNSS_MOSAIC=1) as the 1PPS.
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
    // Do not use GPIO2 without first establishing which carrier is fitted.
    // The V9 image does at boot (TR_Sensor_Collector's gnss_detect.h, which
    // tells the u-blox from the mosaic by what each answers on pins 1-2) and
    // the mosaic's driver reads the pin only once the mosaic is found; the
    // u-blox path never touches it, which leaves the PX1105R's RXD2 alone.
    // The mosaic-only build establishes it by being built (config.h
    // GNSS_PPS_PIN). Neither ever drives the pin.
    static constexpr uint8_t GNSS_RX = 3;   // FC receives; module TXD drives this
    static constexpr uint8_t GNSS_TX = 4;   // FC drives;   module RXD listens here
    static constexpr int8_t  GNSS_J1_PIN5 = 2;   // net GNSS_RXD2: carrier-dependent, see above
    static constexpr int8_t GNSS_RESET_N = -1;
    static constexpr int8_t GNSS_SAFEBOOT_N = -1;

    // ### Sensor CS / bus pins ###
    static constexpr int MMC5983MA_CS = -1;    // no MMC5983MA on V9
    static constexpr uint8_t BMP585_CS = 41;   // BMP585_CS
    static constexpr uint8_t ISM6HG256_CS = 49;// ISM6HG256_CS
    static constexpr uint8_t IIS2MDC_SDA = 47; // IIS2MDCTR_SDA (V10: MAG_SDA)
    static constexpr uint8_t IIS2MDC_SCL = 48; // IIS2MDCTR_SCL (V10: MAG_SCL)

    // ### Magnetometer -> board rotation (deg, CCW about +Z) ###
    // Applied to each chip's normalized frame (magTypeChipSign in
    // RocketComputerTypes.h): right-handed, Z out of the top.  V9 fits an ST
    // IIS2MDC (U3, F.Cu, rotation 0): +90, from the #204 bench with the
    // chip's left-handed X negated first (#1589).  V10 fits a QST QMC5883P
    // instead, on the same two pins at 0x2C, and has its own image
    // (board_v10.h, #1593). This image still asks for either chip at boot
    // (TR_MAG_DRIVER_AUTO), so a V9 image flashed onto a V10 over USB still
    // gets a correctly oriented magnetometer; the QMC5883P value below is
    // there for that case only. board_v10.h's MAG_ROT_Z_DEG_QMC5883P is the
    // source of truth and this one must match it (test_mag_frame pins both
    // to the same matrix).
    static constexpr float MAG_ROT_Z_DEG_IIS2MDC  = 90.0f;
    static constexpr float MAG_ROT_Z_DEG_QMC5883P = 180.0f;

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
    static constexpr bool USE_MMC5983MA = false;  // no MMC5983MA net on this board
    static constexpr bool USE_GNSS = true;
    static constexpr bool USE_ISM6HG256 = true;
    // #1485: read the ISM6 from its FIFO, a burst per threshold interrupt,
    // not one sample per DRDY edge (which loses every sample the poll task
    // is late for). Proven on the mini first, then benched on a V9 at 3,840
    // and 7,680 Hz: every sample captured, none dropped.
    static constexpr bool ISM6_FIFO_CAPTURE = true;
    static constexpr bool USE_IIS2MDC = true;

    // ### Sensor interrupt pins ###
    static constexpr uint8_t ISM6HG256_INT = 50;  // ISM6HG256_INT1
    static constexpr uint8_t BMP585_INT = 42;     // BMP585_INT
    static constexpr int MMC5983MA_INT = -1;      // no MMC5983MA on V9
    // Poll-only: the collector never configures this pin.  On V10 GPIO46 is
    // EXP_12, and its QMC5883P has no DRDY (board_v10.h sets -1).
    static constexpr uint8_t IIS2MDC_INT = 46;    // IIS2MDCTR_INT

    // ### Camera ###
    // Unchanged from V8 (Camera_TX=30, Camera_RX=31, CAM_ACT=32). These nets
    // are named from the FC's perspective — Camera_TX is the line the FC
    // transmits on, into the camera's RX pad — the OPPOSITE of the
    // GNSS_TX/GNSS_RX convention above. Bench-proven on V8 hardware with two
    // RunCam units; don't "fix" them to a module-perspective reading.
    //
    // What DID change: CAM_ACT now enables U26, a TPS22811 HIGH-side switch
    // whose output is the camera V+ on J4.1 (V8 switched the camera's ground
    // through a low-side MOSFET). Still active-high, so firmware is unchanged,
    // but the connector's polarity is not what a V8 harness expects. The
    // switch's IMON is read by the OutComputer, not by us.
    // GoPro shutter = net Camera_TX -> R32 (1k) -> J4.4, pulled to ground for a
    // short press. Same pad as RUNCAM_TX_PIN — one mode owns it at a time. No
    // separate GoPro power pin: power is the CAM_ACT gate below. Unlike V8, V9
    // does have 1k series resistors (R30/R32) on both camera signal lines.
    static constexpr int8_t CAM_SHUTTER_PIN = 30;  // GoPro shutter (net Camera_TX, J4.4)
    static constexpr int8_t RUNCAM_RX_PIN = 31;    // FC receives (net Camera_RX, camera's TX pad)
    static constexpr int8_t RUNCAM_TX_PIN = 30;    // FC transmits (net Camera_TX, camera's RX pad)
    static constexpr int8_t RUNCAM_PWR_PIN = 32;   // camera power gate (CAM_ACT)

    // ### Pyro channels — ARM and FIRE 2/3 differ from V8 (see header note) ###
    // One shared arming FET (U9) feeds all four squib drivers. Each FIRE pin
    // drives a DTC123J pre-biased NPN, whose collector pulls the gate of a
    // TPN4R712MD high-side FET that sources V_CAP into the squib.
    //
    // THE DRIVER DESIGNATORS ARE NOT IN CHANNEL ORDER, AND THERE IS NO Q2.
    // This comment used to say "Q2-Q5"; the real map, read out of the netlist
    // 2026-08-25 (#837 item 2), is Q5/Q3/Q4/Q6 for channels 1/2/3/4. Counting
    // upward from a non-existent Q2 puts channel 4 on Q5 — which is channel
    // ONE's gate driver — so a scope check run that way reads a quiet pad and
    // clears a channel it never probed. Probe by this table, not by counting:
    //
    //   ch | FIRE net   | P4 pin | driver | gate pull-up | FET | squib out
    //   ---+------------+--------+--------+--------------+-----+-------------
    //    1 | PYRO1_FIRE |      6 | Q5     | R15          | U8  | PYRO1_EXT (J2.1)
    //    2 | PYRO2_FIRE |     11 | Q3     | R16          | U6  | PYRO2_EXT (J2.2)
    //    3 | PYRO3_FIRE |      9 | Q4     | R17          | U7  | PYRO3_EXT (J2.3)
    //    4 | PYRO4_FIRE |     13 | Q6     | R23          | U10 | PYRO4_EXT (J2.4)
    //
    // The gate resistor is a PULL-UP to V_CAP (R*.2 sits on V_CAP, R*.1 on the
    // driver collector and the FET gate), so the FET is held OFF by default and
    // the DTC123J pulls the gate down to turn it on. All four FET sources are
    // on V_CAP. Each FIRE net also carries a pulldown to GND — R78/R79/R80/R81
    // for channels 1/2/3/4 — keeping the driver base below Vbe while the P4 pad
    // is high-Z, which is what makes the boot-quiet requirement above testable.
    //
    // ALL output-pad init MUST go through safePyroOutputInit() — never
    // gpio_reset_pin() a FIRE or ARM pad.
    static constexpr uint8_t PYRO_ARM_PIN   = 16;  // PYRO_ARM   (V8: 5)
    static constexpr uint8_t PYRO1_FIRE_PIN = 6;   // PYRO1_FIRE
    static constexpr uint8_t PYRO1_CONT_PIN = 7;   // PYRO1_CONT
    static constexpr uint8_t PYRO2_FIRE_PIN = 11;  // PYRO2_FIRE (V8: 9)
    static constexpr uint8_t PYRO2_CONT_PIN = 10;  // PYRO2_CONT
    static constexpr uint8_t PYRO3_FIRE_PIN = 9;   // PYRO3_FIRE (V8: 11)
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
    // Same four EXP nets as V8, same P4 pins. Full expansion map (net, GPIO,
    // package pin), read out of the V9 .kicad_pcb (V10 reorders pins 9..14,
    // see board_v10.h):
    //
    //   net       GPIO   pkg pin      net       GPIO   pkg pin
    //   EXP_01     45      87         EXP_07     29      58
    //   EXP_02     44      86         EXP_08     28      57
    //   EXP_03     43      84         EXP_09     38      70
    //   EXP_04     54      98         EXP_10     37      69
    //   EXP_05     39      80         EXP_11     34      65
    //   EXP_06     40      81         EXP_12     33      64
    //
    // All twelve come out on the 16-pin Molex J3: pins 3..8 carry EXP_01..06
    // ascending, then pins 9..14 carry EXP_12..07 DESCENDING — pin 9 is
    // EXP_12, not EXP_07.
    //
    // CONNECTOR POLARITY CHANGED vs V8: J3 pins 1-2 are now the SWITCHED
    // POSITIVE servo rail (output of U28, a TPS22811 high-side switch gated
    // by SERVO_ACT) and pins 15-16 are GND. On V8 that was the other way
    // around — pins 1-2 a MOSFET-switched return, pins 15-16 VBATT. A V8
    // servo harness plugged into a V9 or V10 board is reverse-polarity.
    static constexpr uint8_t SERVO_PIN_1 = 45;  // EXP_01, connector pin 3
    static constexpr uint8_t SERVO_PIN_2 = 44;  // EXP_02, connector pin 4
    static constexpr uint8_t SERVO_PIN_3 = 43;  // EXP_03, connector pin 5
    static constexpr uint8_t SERVO_PIN_4 = 54;  // EXP_04, connector pin 6

    // ### Indicators ###
    // No piezo: the buzzer was dropped from the design and its firmware
    // removed.  GPIO17 (the V9 PIEZZO net) is deliberately left undriven —
    // V10 routes V_SCAP_ADC there (#1409), and has its own header.
    // IND_1 = RED, IND_2 = BLUE — CONFIRMED on the V9 first article, bench
    // 2026-08-24 (#847).  The mapping below was a guess when this header was
    // written; it turned out correct, so nothing moved.  Recorded rather than
    // deleted so the next revision does not re-open the question.
    //
    // #837 item 1 re-opened it anyway, from the other direction: the SCHEMATIC
    // said IND_1 -> R66 -> D7 and gave D7 the blue part, which would make this
    // header backwards.  The bench article wins — it is the physical board —
    // so the schematic and bom.csv were wrong, and were corrected instead:
    // D7 now carries NCD0402R1 (Red) and D8 APHHS1005QBC/D (Blue), matching
    // what the first article actually does.  Wiring did not change; only which
    // part sits at which designator.
    //
    // That correction matters beyond this comment: a production run built to
    // the OLD bom.csv would have fitted the two colours opposite to the board
    // this mapping was verified against.
    static constexpr uint8_t RED_LED_PIN = 27;    // IND_1
    static constexpr uint8_t BLUE_LED_PIN = 26;   // IND_2

    // No hold-up supercap sense on this board (#1409: the V10 added V_SCAP_ADC
    // on GPIO17, V9's piezo pad).
    static constexpr int   SCAP_ADC_PIN       = -1;
    static constexpr float SCAP_DIVIDER_RATIO = 1.0f;   // unused with no pin

    // ### I2C command/config channel to the OutComputer ###
    static constexpr uint8_t ESP_SDA_PIN = 23;  // ESP_SDA (OC GPIO5)
    static constexpr uint8_t ESP_SCL_PIN = 22;  // ESP_SCL (OC GPIO6)

    // ### I2S high-frequency telemetry to the OutComputer ###
    // ESP_I2S_* net convention (must match the OC's board header per-net):
    //   ESP_I2S_BCLK = bit clock,   ESP_I2S_SD    = FC data out,
    //   ESP_I2S_WS   = word select, ESP_I2S_FSYNC = frame sync.
    // These nets were renamed in the V10 working tree (2026-08-30) to say what
    // they are: ESP_SCLK -> ESP_I2S_BCLK, ESP_CS -> ESP_I2S_WS,
    // ESP_SDO -> ESP_I2S_SD, ESP_SDI -> ESP_I2S_FSYNC. Boards fabbed from the
    // rocket-computer-v9.0.0 tag still carry the old labels; the GPIO numbers
    // below are unchanged either way. ESP_I2S_FSYNC is a plain GPIO the master
    // pulses per frame, not an I2S peripheral signal.
    static constexpr int I2S_BCLK_PIN  = 21;  // ESP_I2S_BCLK  (OC GPIO2)
    static constexpr int I2S_WS_PIN    = 18;  // ESP_I2S_WS    (OC GPIO1)
    static constexpr int I2S_DOUT_PIN  = 19;  // ESP_I2S_SD    (OC GPIO3)
    static constexpr int I2S_FSYNC_PIN = 20;  // ESP_I2S_FSYNC (OC GPIO4)

    // ### Power gates ###
    // Same pins as V8, but both now enable high-side switches instead of
    // low-side MOSFETs. Both are still active-high enables, so the firmware
    // sequence is unchanged.
    //
    // The two parts are NOT the same, despite doing the same job here
    // (corrected 2026-08-25, #837 item 2 — this said "both TPS22811"):
    //
    //   GPS_ACT   -> U27, a TPS22810DRVR (7-pin SON). NO IMON pin.
    //   SERVO_ACT -> U28, a TPS22811LRPWR. Has IMON, read by the OC on its
    //                GPIO9 as SERVO_IMON (out_computer board_v9.h).
    //
    // So there is no GNSS-rail current monitor on this board and no test point
    // to look for. If #850 (read the staged CAM/SERVO IMON monitors) is ever
    // widened, it CANNOT be extended to the GNSS rail without a board change.
    // U29 (LoRa) and U30 (P4 latch) are TPS22810 as well; only U26 (camera)
    // and U28 (servo) are TPS22811, and only those two have IMON.
    static constexpr int GPS_ACT_PIN = 15;    // GPS_ACT — GNSS rail enable
    static constexpr int SERVO_ACT_PIN = 8;   // SERVO_ACT — servo rail enable
    // #1768: U28 switches the servo supply (high side), so the FC may cut the
    // rail in flight with the signal lines held low.
    static constexpr bool SERVO_ACT_SWITCHES_SUPPLY = true;

    // ### Power latch — new on V9, no equivalent on V7/V8 ###
    // GPIO5 = net P4_EN_HOLD, one anode of D9 (BAV170M dual diode). The other
    // anode is P4_EN_S3, which is the OutComputer's PWR_PIN (its GPIO7). The
    // common cathode is POWER_SWITCH = EN/UVLO of U30 (TPS22810), and U30's
    // output V_MCU_SWTCH feeds every P4 supply pin. So the OC switches this
    // board on, and either MCU can hold it on.
    //
    // #848: firmware DRIVES this pin while INFLIGHT (asserted in
    // enterInflight and the reboot-recovery restore; released at LANDED, sim
    // reset, and boot reconciliation — pwr_hold_policy.h has the full table).
    // The assert uses gpio_hold_en, so the pad stays latched HIGH through the
    // FC's own panic/WDT resets: an OC fault reset can no longer power the FC
    // off mid-flight (#825), and neither can the FC's own crash. Outside
    // flight the pin is driven LOW (== high-Z through D9 — an anode cannot
    // pull the rail down), so ground power-off via the OC works unchanged.
    // For reference, R84 (100 k) and C105 (10 uF) on POWER_SWITCH hold the
    // rail roughly 0.8 s after the last driver lets go.
    static constexpr int PWR_HOLD_PIN = 5;    // P4_EN_HOLD (held while INFLIGHT, #848)
};
