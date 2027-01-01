#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

// --- Board revision (#411, tracking #408) ---
// Pins + part-presence flags live in the per-board headers; everything in
// this file is board-independent policy and must not fork per revision.
//
// EXACTLY ONE of these must be set — there is no default. A wrong pyro pin
// map is completely silent at runtime (the board boots, continuity reads
// correctly, and the wrong channel fires or no channel fires at all), so the
// flight computer refuses to build rather than guess:
//
//   V5 legacy board:  idf.py -B build_v5 -DTR_BOARD_V5=1 build
//   V7 legacy board:  idf.py -B build_v7 -DTR_BOARD_V7=1 build
//   V8 bench boards:  idf.py -B build_v8 -DTR_BOARD_V8=1 build
//   V9 (Tinker-Mantis as fabbed):  idf.py -B build_v9 -DTR_BOARD_V9=1 build
//   V10 (Tinker-Mantis, ordered):  idf.py -B build_v10 -DTR_BOARD_V10=1 build
//   Tinker-Beetle V2:  idf.py -B build_m2 -DTR_BOARD_M2=1 build
//
// M2 is the one that is NOT an ESP32-P4 — the Beetle's flight computer is a
// second ESP32-S3, and its pyro map shares no useful pin with V9's. Building
// a V9 image for it fires the wrong channel silently. V10 moved the arm to
// GPIO33 and made it a two-processor vote, so a V9 image on a V10 (or the
// reverse) never arms (#1593).
//
// main/CMakeLists.txt enforces the same rule at configure time with a clearer
// message; this check is the backstop for anything that includes config.h
// without going through it.
#ifndef TR_BOARD_V5
#define TR_BOARD_V5 0
#endif
#ifndef TR_BOARD_V7
#define TR_BOARD_V7 0
#endif
#ifndef TR_BOARD_V8
#define TR_BOARD_V8 0
#endif
#ifndef TR_BOARD_V9
#define TR_BOARD_V9 0
#endif
#ifndef TR_BOARD_V10
#define TR_BOARD_V10 0
#endif
// TR_BOARD_M2=1 selects board_m2.h: the Tinker-Beetle V2, in work and not
// ordered. The V1's pyro map, power latch and sensor bus, with a PX100
// receiver in place of the LC86G, an MMC5983MA on the sensor SPI bus in place
// of the QMC5883P, the IMU and magnetometer on the back of the board, and an
// ESP32-S3FH4R2 whose boot flash is the 4 MB in its package. The V1 (rev1)
// is retired and has no build here.
#ifndef TR_BOARD_M2
#define TR_BOARD_M2 0
#endif
#if (TR_BOARD_V5 + TR_BOARD_V7 + TR_BOARD_V8 + TR_BOARD_V9 + TR_BOARD_V10 + TR_BOARD_M2) != 1
#error "Set exactly one board revision: -DTR_BOARD_V5=1, -DTR_BOARD_V7=1, -DTR_BOARD_V8=1, -DTR_BOARD_V9=1, -DTR_BOARD_V10=1 or -DTR_BOARD_M2=1. There is no default — the V8 and V9 pyro maps differ (ARM 5 vs 16, FIRE 2/3 swapped), V10 moved ARM again (33, and it needs the out computer's consent), and M2 (Tinker-Beetle V2) is an ESP32-S3 whose pyro map shares no pin with any of them. V5 has an arm per channel and V7's FIRE/CONT pins swapped. A wrong map fires the wrong channel, or none, silently."
#endif
#if TR_BOARD_M2
#include "board/board_m2.h"
#define TR_BOARD_REV_STR "M2 (Tinker-Beetle V2)"
#elif TR_BOARD_V10
#include "board/board_v10.h"
#define TR_BOARD_REV_STR "V10"
#elif TR_BOARD_V9
#include "board/board_v9.h"
#define TR_BOARD_REV_STR "V9"
#elif TR_BOARD_V8
#include "board/legacy/board_v8.h"
#define TR_BOARD_REV_STR "V8"
#elif TR_BOARD_V5
#include "board/legacy/board_v5.h"
#define TR_BOARD_REV_STR "V5"
#else
#include "board/legacy/board_v7.h"
#define TR_BOARD_REV_STR "V7"
#endif

#if TR_BOARD_M2
// ======================================================================
// Beetle invariants, asserted rather than trusted (this board fires pyros)
// ======================================================================
// The V2 kept the V1's pyro map, power latch and sensor bus pad for pad
// (board_m2.h). The Beetle's flight computer is an ESP32-S3, and its pyro map
// shares no useful pin with the P4 maps. Every failure below is SILENT at
// runtime — the board boots, continuity reads plausibly, and the wrong channel
// fires — so pin them at compile time.
static_assert(board_pins::PYRO_ARM_PIN   == 44 &&
              board_pins::PYRO1_FIRE_PIN == 38 && board_pins::PYRO1_CONT_PIN == 10 &&
              board_pins::PYRO2_FIRE_PIN == 35 && board_pins::PYRO2_CONT_PIN == 11 &&
              board_pins::PYRO3_FIRE_PIN == 34 && board_pins::PYRO3_CONT_PIN == 12 &&
              board_pins::PYRO4_FIRE_PIN == 33 && board_pins::PYRO4_CONT_PIN == 42,
              "board_m2.h pyro map changed — re-derive it from a netlist export of "
              "hardware/tinker-beetle before editing this assert away");
// No pyro line may land on a strapping pad. GPIO45 sets the flash rail
// voltage and GPIO46 is sampled at boot; a continuity input's level depends
// on whether an igniter happens to be connected, which the design does not
// control, so one armed channel could stop the board booting.
static_assert(board_pins::PYRO_ARM_PIN != 45 && board_pins::PYRO_ARM_PIN != 46 &&
              board_pins::PYRO1_FIRE_PIN != 45 && board_pins::PYRO1_FIRE_PIN != 46 &&
              board_pins::PYRO2_FIRE_PIN != 45 && board_pins::PYRO2_FIRE_PIN != 46 &&
              board_pins::PYRO3_FIRE_PIN != 45 && board_pins::PYRO3_FIRE_PIN != 46 &&
              board_pins::PYRO4_FIRE_PIN != 45 && board_pins::PYRO4_FIRE_PIN != 46 &&
              board_pins::PYRO1_CONT_PIN != 45 && board_pins::PYRO1_CONT_PIN != 46 &&
              board_pins::PYRO2_CONT_PIN != 45 && board_pins::PYRO2_CONT_PIN != 46 &&
              board_pins::PYRO3_CONT_PIN != 45 && board_pins::PYRO3_CONT_PIN != 46 &&
              board_pins::PYRO4_CONT_PIN != 45 && board_pins::PYRO4_CONT_PIN != 46,
              "board_m2.h: a pyro line landed on an ESP32-S3 strapping pad");
// The in-flight power latch (#848) needs gpio_hold_en to reach the RTC hold,
// which on this part covers GPIO0-GPIO21 only (SOC_RTCIO_PIN_COUNT = 22).
// Above that the call still returns ESP_OK and degrades to a deep-sleep-only
// hold that evaporates on the first panic reset — #825, silently.
static_assert(board_pins::PWR_HOLD_PIN >= 0 && board_pins::PWR_HOLD_PIN <= 21,
              "board_m2.h: PWR_HOLD_PIN must be an RTC pad (GPIO0-21) or the in-flight "
              "rail latch does not survive a reset — see #848/#825");
// GPIO3 is a strapping pin (JTAG source select); latching it HIGH through
// every in-flight reset is exactly what moving the hold off it avoided.
static_assert(board_pins::PWR_HOLD_PIN != 3,
              "board_m2.h: PWR_HOLD_PIN must not be GPIO3 — gpio_hold_en would latch a "
              "strapping pad HIGH through every in-flight reset");
// The sensor SPI bus moved on 2026-09-03 and the two constants below are the
// ones a maintainer is most likely to "restore" from a stale note that once
// sat above them in the V1's header: pads 36 and 37 (GPIO48 and GPIO47) were
// BARE on the V1, and the V2 spends them on IND_1 and the PX100's PPS, never
// on these two. A barometer whose chip select never asserts and an IMU
// interrupt that never fires are both silent at runtime.
static_assert(board_pins::BMP585_CS == 9 && board_pins::ISM6HG256_INT == 8,
              "board_m2.h: BMP585_CS is pad 14 (GPIO9) and ISM6HG256_INT is pad 13 "
              "(GPIO8) since the 2026-09-03 pin swap — GPIO47/48 are IND_1 and the PX100's PPS");
#endif

#if TR_BOARD_M2
// ======================================================================
// M2 invariants: what the V2 changed from the V1, pinned
// ======================================================================
// Each of these is silent at runtime when wrong. Re-derive them from a netlist
// export of the V2 schematic before changing one: the V2 is not ordered, and
// its map can still move.
//
// The magnetometer is an MMC5983MA on the sensor SPI bus (MAG_CS, GPIO1), not
// the V1's I2C QMC5883P: with the I2C slot on, the collector would probe a bus
// with no part and no pull-ups; with the MMC off, the board has no
// magnetometer and nothing says so.
static_assert(board_pins::USE_MMC5983MA && board_pins::MMC5983MA_CS == 1 &&
              !board_pins::USE_IIS2MDC && board_pins::IIS2MDC_SDA < 0 && board_pins::IIS2MDC_SCL < 0,
              "board_m2.h: U3 is an MMC5983MA on the sensor SPI bus (MAG_CS = GPIO1), and the I2C magnetometer slot is empty");
#if (defined(TR_MAG_DRIVER_QMC5883P) && TR_MAG_DRIVER_QMC5883P) || (defined(TR_MAG_DRIVER_AUTO) && TR_MAG_DRIVER_AUTO)
#error "board_m2.h: U3 is an MMC5983MA on SPI — no I2C magnetometer driver (TR_MAG_DRIVER_QMC5883P / TR_MAG_DRIVER_AUTO) belongs in an M2 build"
#endif
// U5 is a SkyTraq PX100 on this processor's UART: the PX1105R carrier's driver,
// which flight_computer/CMakeLists.txt sets for M2. Without it the image speaks
// UBX at a receiver that answers only SkyTraq binary and flies GNSS-absent
// (#557), looking exactly like a dead receiver.
#if !defined(TR_GNSS_DRIVER_PX1105R) || !TR_GNSS_DRIVER_PX1105R
#error "board_m2.h: U5 is a SkyTraq PX100 — an M2 build needs TR_GNSS_DRIVER_PX1105R=1 (flight_computer/CMakeLists.txt sets it under TR_BOARD_M2)"
#endif
// IND_1 moved from GPIO43 (U0TXD, now bare) to GPIO48; the PX100's PPS is on
// GPIO47.
static_assert(board_pins::RED_LED_PIN == 48 && board_pins::BLUE_LED_PIN == 45 &&
              board_pins::GNSS_PPS_PAD == 47,
              "board_m2.h: IND_1 is GPIO48 (pad 36), IND_2 GPIO45, and the PX100's PPS GPIO47 (pad 37) on the Tinker-Beetle V2");
// Both sensors are on the back: an M2 image with a front-side placement flies
// the IMU upside down.
static_assert(board_pins::ISM6HG256_AXIS_SIGN[2] == -1,
              "board_m2.h: U2 is on the back of the Tinker-Beetle V2 — its Z axis must be reversed");
#endif

// The GNSS antenna's offset from the IMU (BLE cmd 81, NVS "antenna"/"ofs"):
// kept, reported and given to the raw-GNSS filter on every board but the
// Beetle's, whose flight computer keeps none (RocketComputerTypes.h,
// F_ANTENNA_FROM_NVS). The V2 follows the V1, as its out computer's build
// does (out_computer config.h, TR_OC_ANTENNA_OFFSET): the two processors
// must agree, or one stages a setting the other never reads back. Its patch
// antenna is part of the board, so its PX100 filter always flies the offset
// measured on the layout (board_m2.h, GNSS_ANTENNA_OFFSET_MM). It replaced
// eight per-board checks in main.cpp.
#define TR_FC_ANTENNA_OFFSET (!TR_BOARD_M2)

#if TR_BOARD_V5
// ======================================================================
// V5 invariants, asserted rather than trusted
// ======================================================================
// V5 is V7's layout with an arm per channel and FIRE/CONT swapped on channels
// 1-3. A V7 value here builds clean and fires nothing; see board_v5.h.
static_assert(board_pins::PYRO_ARM_PIN   == 14 &&
              board_pins::PYRO_ARM_GANG_PINS[0] == 22 &&
              board_pins::PYRO_ARM_GANG_PINS[1] == 37 &&
              board_pins::PYRO_ARM_GANG_PINS[2] == 49 &&
              board_pins::PYRO1_FIRE_PIN == 15 && board_pins::PYRO1_CONT_PIN == 16 &&
              board_pins::PYRO2_FIRE_PIN == 18 && board_pins::PYRO2_CONT_PIN == 19 &&
              board_pins::PYRO3_FIRE_PIN == 38 && board_pins::PYRO3_CONT_PIN == 34 &&
              board_pins::PYRO4_FIRE_PIN == 50 && board_pins::PYRO4_CONT_PIN == 51,
              "board_v5.h pyro map changed — re-derive it from a netlist export of "
              "the archived TinkerRocket Full V5 before editing this assert away");
// The sense line is each driver's STATUS output: unarmed it floats to its
// pull-up, which reads as a connected charge on every channel. Reading it
// without the arm up, or with the V7+ polarity, reports continuity that is
// not there — the fail-deadly direction.
static_assert(board_pins::PYRO_CONT_NEEDS_ARM && board_pins::PYRO_CONT_CLOSED_LEVEL == 1,
              "board_v5.h: continuity is the VN5E160 STATUS line — it reads only with the "
              "arm up, and HIGH means a load is present");
// The camera power gate and the line the FC transmits on are the reverse of
// V7's (30/32). Swapped, the GoPro shutter press switches the camera off.
static_assert(board_pins::RUNCAM_PWR_PIN == 30 && board_pins::RUNCAM_TX_PIN == 32 &&
              board_pins::CAM_SHUTTER_PIN == board_pins::RUNCAM_TX_PIN,
              "board_v5.h: CAM_ACT is GPIO30 and Camera_TX (J6.4) is GPIO32 on V5");
#endif

// Every board: a further arm line is a pyro output of its own and must not
// share a pad with a FIRE or CONT line, or with the primary arm.
namespace board_pyro_check {
constexpr bool gangPinFree(int p)
{
    return p < 0 ||
           (p != board_pins::PYRO_ARM_PIN &&
            p != board_pins::PYRO1_FIRE_PIN && p != board_pins::PYRO1_CONT_PIN &&
            p != board_pins::PYRO2_FIRE_PIN && p != board_pins::PYRO2_CONT_PIN &&
            p != board_pins::PYRO3_FIRE_PIN && p != board_pins::PYRO3_CONT_PIN &&
            p != board_pins::PYRO4_FIRE_PIN && p != board_pins::PYRO4_CONT_PIN);
}
}  // namespace board_pyro_check
static_assert(board_pyro_check::gangPinFree(board_pins::PYRO_ARM_GANG_PINS[0]) &&
              board_pyro_check::gangPinFree(board_pins::PYRO_ARM_GANG_PINS[1]) &&
              board_pyro_check::gangPinFree(board_pins::PYRO_ARM_GANG_PINS[2]),
              "a PYRO_ARM_GANG_PINS entry shares a pad with another pyro line");
static_assert(board_pins::PYRO_CONT_CLOSED_LEVEL == 0 || board_pins::PYRO_CONT_CLOSED_LEVEL == 1,
              "PYRO_CONT_CLOSED_LEVEL is a GPIO level: 0 or 1");
// #1409: wherever this processor has the hold-up sense it is an ESP32-P4 ADC1
// pad (GPIO16-23, ADC1_CH0-7; soc/esp32p4 adc_channel.h). ADC2 shares its
// pads with the sensor SPI bus and the servo block, and a wrong pad reads a
// floating input as a verdict. The Beetle (an S3) has no sense here.
static_assert(board_pins::SCAP_ADC_PIN < 0 ||
              (!TR_BOARD_M2 && board_pins::SCAP_ADC_PIN >= 16 && board_pins::SCAP_ADC_PIN <= 23),
              "SCAP_ADC_PIN must be an ESP32-P4 ADC1 pad (GPIO16-23) or -1 (#1409)");
static_assert(board_pins::SCAP_ADC_PIN < 0 || board_pins::SCAP_DIVIDER_RATIO >= 1.0f,
              "SCAP_DIVIDER_RATIO is V_SCAP over the pad voltage: at least 1 (#1409)");

// Every board: the IMU's and the MMC5983MA's placement (the board header's
// "IMU and MMC5983MA placement"). A sign is +1 or -1, nothing else.
namespace board_axis_check {
constexpr bool signsOk(const int8_t s[3])
{
    return (s[0] == 1 || s[0] == -1) && (s[1] == 1 || s[1] == -1) && (s[2] == 1 || s[2] == -1);
}
}  // namespace board_axis_check
static_assert(board_axis_check::signsOk(board_pins::ISM6HG256_AXIS_SIGN) &&
              board_axis_check::signsOk(board_pins::MMC5983MA_AXIS_SIGN),
              "an AXIS_SIGN entry is +1 or -1");
// The ISM6HG256X's axes are right-handed, and no placement mirrors a part: one
// on the back is the front one turned over, two axes reversed. One reversed
// axis (or three) would fly a mirror image of the rocket's motion, the gyro and
// the accelerometer agreeing with each other and both wrong. (The MMC5983MA is
// not held to this: its datasheet axes are left-handed, so on the Beetle V2 the
// sign that turns them right-handed rides in the same triple, board_m2.h. The
// legacy V7's triple predates that reading and has no such sign; it was never
// checked against a dip angle.)
static_assert(board_pins::ISM6HG256_AXIS_SIGN[0] * board_pins::ISM6HG256_AXIS_SIGN[1] *
              board_pins::ISM6HG256_AXIS_SIGN[2] == 1,
              "ISM6HG256_AXIS_SIGN must reverse two axes or none: a part on the back is turned over, not mirrored");

#if TR_BOARD_V10
// ======================================================================
// V10 invariants (#1593), asserted rather than trusted
// ======================================================================
// The arm moved from V9's GPIO16 to GPIO33 and every FIRE and CONT pin stayed
// where V9 has it. A V9 value here builds clean and the board never arms;
// see board_v10.h.
static_assert(board_pins::PYRO_ARM_PIN   == 33 &&
              board_pins::PYRO1_FIRE_PIN == 6  && board_pins::PYRO1_CONT_PIN == 7  &&
              board_pins::PYRO2_FIRE_PIN == 11 && board_pins::PYRO2_CONT_PIN == 10 &&
              board_pins::PYRO3_FIRE_PIN == 9  && board_pins::PYRO3_CONT_PIN == 12 &&
              board_pins::PYRO4_FIRE_PIN == 13 && board_pins::PYRO4_CONT_PIN == 14,
              "board_v10.h pyro map changed — re-derive it from a netlist export of "
              "hardware/tinker-mantis before editing this assert away");
namespace board_v10_check {
// P4 strapping pins are GPIO34-38. A pyro line there would put a boot strap
// on a level that depends on whether an igniter is connected.
constexpr bool notStrap(int p) { return p < 34 || p > 38; }
// GPIO17 is V_SCAP_ADC, the hold-up sense divider (V9's piezo pad, #1409).
// Nothing this processor drives may land on it.
constexpr bool notScapSense(int p) { return p != 17; }
}  // namespace board_v10_check
static_assert(board_v10_check::notStrap(board_pins::PYRO_ARM_PIN) &&
              board_v10_check::notStrap(board_pins::PYRO1_FIRE_PIN) &&
              board_v10_check::notStrap(board_pins::PYRO2_FIRE_PIN) &&
              board_v10_check::notStrap(board_pins::PYRO3_FIRE_PIN) &&
              board_v10_check::notStrap(board_pins::PYRO4_FIRE_PIN) &&
              board_v10_check::notStrap(board_pins::PYRO1_CONT_PIN) &&
              board_v10_check::notStrap(board_pins::PYRO2_CONT_PIN) &&
              board_v10_check::notStrap(board_pins::PYRO3_CONT_PIN) &&
              board_v10_check::notStrap(board_pins::PYRO4_CONT_PIN),
              "board_v10.h: a pyro line landed on an ESP32-P4 strapping pin (GPIO34-38)");
static_assert(board_v10_check::notScapSense(board_pins::PYRO_ARM_PIN) &&
              board_v10_check::notScapSense(board_pins::PYRO1_FIRE_PIN) &&
              board_v10_check::notScapSense(board_pins::PYRO2_FIRE_PIN) &&
              board_v10_check::notScapSense(board_pins::PYRO3_FIRE_PIN) &&
              board_v10_check::notScapSense(board_pins::PYRO4_FIRE_PIN) &&
              board_v10_check::notScapSense(board_pins::RED_LED_PIN) &&
              board_v10_check::notScapSense(board_pins::BLUE_LED_PIN) &&
              board_v10_check::notScapSense(board_pins::GPS_ACT_PIN) &&
              board_v10_check::notScapSense(board_pins::SERVO_ACT_PIN) &&
              board_v10_check::notScapSense(board_pins::RUNCAM_PWR_PIN) &&
              board_v10_check::notScapSense(board_pins::RUNCAM_TX_PIN) &&
              board_v10_check::notScapSense(board_pins::PWR_HOLD_PIN) &&
              board_v10_check::notScapSense(board_pins::GNSS_TX) &&
              board_v10_check::notScapSense(board_pins::I2S_DOUT_PIN),
              "board_v10.h: GPIO17 is V_SCAP_ADC — nothing the flight computer drives may use it");
// The in-flight power latch (#848) needs gpio_hold_en to reach the LP IO hold,
// which on the P4 covers GPIO0-15 (SOC_RTCIO_PIN_COUNT = 16). Above that the
// hold does not survive a panic reset and #825 comes back silently.
static_assert(board_pins::PWR_HOLD_PIN >= 0 && board_pins::PWR_HOLD_PIN <= 15,
              "board_v10.h: PWR_HOLD_PIN must be an LP IO pad (GPIO0-15) or the in-flight "
              "rail latch does not survive a reset — see #848/#825");
// #1409: V_SCAP_ADC is read here (FcStatusData.scap_mv carries it to the out
// computer, whose "hu" verdict is the only thing on the board that reports a
// hold-up that silently is not there). -1 would compile the read out and the
// app would show no supercap at all.
static_assert(board_pins::SCAP_ADC_PIN == 17 && board_pins::SCAP_DIVIDER_RATIO == 2.0f,
              "board_v10.h: V_SCAP_ADC is P4 GPIO17 behind R125/R126 (100 k / 100 k) — "
              "re-derive it from the netlist before changing it (#1409)");
// U3 is a QST QMC5883P, poll-only. Driving it as an IIS2MDC (the default seam)
// finds no chip at 0x1E and the board flies with no magnetometer.
static_assert(board_pins::USE_IIS2MDC && board_pins::IIS2MDC_INT < 0,
              "board_v10.h: the QMC5883P is in the mag slot and has no DRDY pin");
#if !defined(TR_MAG_DRIVER_QMC5883P) || !TR_MAG_DRIVER_QMC5883P
#error "board_v10.h: U3 is a QMC5883P — a V10 build needs TR_MAG_DRIVER_QMC5883P=1 (flight_computer/CMakeLists.txt sets it under TR_BOARD_V10)"
#endif
#endif

// The V9 or the V8 flying a Septentrio mosaic-G5 on J1 (-DTR_GNSS_MOSAIC=1,
// CMakeLists.txt). The driver is the build's choice, like the Beetle's PX100; the
// harness puts the receiver's 1PPS on J1 pin 5, which only this build reads,
// and only as an input (board_v9.h, board_v8.h). The V8's J1 is the V9's,
// GPIO3/GPIO4 and pin 5 on GPIO2 (#1642). The Goblin flies the V9 on
// 2026-10-24 (its V8 lost its barometer); the V8 build stays supported.
// Refused anywhere else: the Beetle's receiver is soldered on, and no other
// board's J1 has been checked for this harness.
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
#if !TR_BOARD_V9 && !TR_BOARD_V8
#error "TR_GNSS_DRIVER_MOSAIC is a V9 or V8 build (-DTR_BOARD_V9=1 or -DTR_BOARD_V8=1, with -DTR_GNSS_MOSAIC=1)"
#endif
#endif

// The V9 flying a SkyTraq PX1105R carrier on J1 in place of the mosaic-G5
// (-DTR_GNSS_PX1105R=1, CMakeLists.txt; hardware/gnss-px1105r-18mm-hv, its J3
// on the V9's J1), with the mosaic image's raw-GNSS navigation filter. The
// driver is the build's choice, as the mosaic's. On this carrier J1 pin 5 is
// the receiver's RXD2, an INPUT (board_v9.h): no 1PPS reaches the FC, and
// the pin is never configured (GNSS_PPS_PIN -1 below). The V10's J1 is the
// V9's net for net (rocket-computer-v9.0.0 and tinker-mantis-v10.0.0
// netlists: pin 1 GNSS_RX = P4 GPIO4, pin 2 GNSS_TX = GPIO3, pin 3 the U27
// GPS_ACT switch through FL1, pin 4 GND, pin 5 GNSS_RXD2 = GPIO2), so it
// takes the carrier too. The Tinker-Beetle V2 (M2) solders the same receiver
// on, a PX100, on its own UART (board_m2.h), and its build always takes this
// driver. Refused anywhere else.
#if defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
#if !TR_BOARD_V9 && !TR_BOARD_V10 && !TR_BOARD_M2
#error "TR_GNSS_DRIVER_PX1105R is a V9 or V10 build (-DTR_BOARD_V9=1 or -DTR_BOARD_V10=1 with -DTR_GNSS_PX1105R=1), or the Tinker-Beetle V2's (-DTR_BOARD_M2=1): only their J1, and the V2's soldered PX100, have been checked for this receiver"
#endif
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
#error "One GNSS driver per build: TR_GNSS_DRIVER_PX1105R and TR_GNSS_DRIVER_MOSAIC are both set"
#endif
#if defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
#error "One GNSS driver per build: TR_GNSS_DRIVER_PX1105R and TR_GNSS_DRIVER_AUTO are both set"
#endif
#endif

// The V9 and V10 images (CMakeLists.txt, TR_GNSS_AUTO, on unless
// -DTR_GNSS_AUTO=0): whichever receiver is on J1, the u-blox carrier, the
// mosaic-G5 harness or the gnss-sdr-dev board, found at boot
// (TR_Sensor_Collector/gnss_auto_driver.h). J1 pin 5 is the mosaic's 1PPS on
// its harness, and the driver touches it only once the mosaic is found: on
// the PX1105R carrier it is a receiver input. The V10's J1 is the V9's
// (board_v10.h).
#if defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
// The V8 too, on request (-DTR_BOARD_V8=1 -DTR_GNSS_AUTO=1): its J1 is the
// V9's, the same connector with the SAM-M10Q carrier's UART on GPIO3/GPIO4
// and pin 5 on GPIO2 (board_v8.h). So one V8 image flies either receiver, the
// Goblin's mosaic-G5 with its 1PPS on pin 5 or a SAM-M10Q, with no reflash
// between the rockets.
#if !TR_BOARD_V9 && !TR_BOARD_V10 && !TR_BOARD_V8
#error "TR_GNSS_DRIVER_AUTO is the V9's and V10's (and a V8 bench build's): their J1 is where the receivers land"
#endif
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
#error "One GNSS driver per build: TR_GNSS_DRIVER_AUTO is set with TR_GNSS_DRIVER_MOSAIC"
#endif
#endif

// The V10 flying TinkerRocket's gnss-sdr-dev board on J1 with the raw-GNSS
// filter as its one navigation filter (-DTR_GNSS_SDR=1, CMakeLists.txt): the
// board's driver alone (TR_Sensor_Collector's TR_GNSS_DRIVER_SDR), no probe
// for another receiver, as the mosaic-only image is the mosaic's. The board's
// 100 Hz MSM7 and its 4001 records are the filter's measurements, its
// 1019/1046/1042 the ephemerides, its fix (4001 sub-type 2) the start's
// position and the GPS voter's fix. J1 pin 5 is not read (the V1 board has no
// 1PPS there). The V10 alone: the board flies the V10 (2026-11-14).
#if defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
#if !TR_BOARD_V10
#error "TR_GNSS_DRIVER_SDR is a V10 build (-DTR_BOARD_V10=1 -DTR_GNSS_SDR=1)"
#endif
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO)
#error "One GNSS driver per build: TR_GNSS_DRIVER_SDR is set with TR_GNSS_DRIVER_MOSAIC or TR_GNSS_DRIVER_AUTO"
#endif
#endif

// #1600 phase 4: the raw-GNSS shadow filter (TR_RawGnssShadow, main.cpp's
// "raw-GNSS shadow filter" section).  It needs a receiver's raw measurements,
// so it runs wherever a driver hands them over and nowhere else: the mosaic-G5's
// MeasEpoch (the mosaic-only image on the V8 or V9) and the gnss-sdr-dev
// board's MSM7 (the V10's SDR raw-nav image, which is not built without it).
// (The Beetle V1's LC86G MSM7 was the first; that image is retired.)
// -DTR_RAW_GNSS_SHADOW=0 builds the mosaic image without it
// (flight_computer/CMakeLists.txt passes it on): a mosaic image that flies
// GpsInsEKF alone, with PSRAM off. The auto image (TR_GNSS_DRIVER_AUTO) never
// has it: it finds its receiver at boot, and choosing its one filter then
// waits for after 10/24. The PX1105R image (TR_GNSS_DRIVER_PX1105R, the
// Tinker-Beetle V2's too) has it as the mosaic's does, from the receiver's
// 0xE5 raw measurements.
// The image that flies the raw-GNSS filter on every J1 receiver giving
// measurements (TR_GNSS_AUTO_RAW: the auto image's driver, which finds the
// receiver at boot, with the three raw receivers' raw outputs) has it too:
// compiled in, and run when the receiver found is one of them.
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
#if !(defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || !(TR_BOARD_V9 || TR_BOARD_V10)
#error "TR_GNSS_AUTO_RAW is the V9's or V10's auto image with the raw-GNSS filter (-DTR_GNSS_AUTO_RAW=1, CMakeLists.txt)"
#endif
#endif
#ifndef TR_RAW_GNSS_SHADOW
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || \
    (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR) || (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R) || \
    (defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW)
#define TR_RAW_GNSS_SHADOW 1
#else
#define TR_RAW_GNSS_SHADOW 0
#endif
#endif
#if TR_RAW_GNSS_SHADOW && defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO && !(defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW)
#error "TR_RAW_GNSS_SHADOW is not for the auto image: it finds its receiver at boot and flies GpsInsEKF (the mosaic-only image, -DTR_GNSS_MOSAIC=1, flies the raw-GNSS filter)"
#endif
#if TR_RAW_GNSS_SHADOW && !((defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || \
                             (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR) || (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R) || \
                             (defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW))
#error "TR_RAW_GNSS_SHADOW needs raw measurements: the mosaic-G5's MeasEpoch (TR_GNSS_DRIVER_MOSAIC=1), the gnss-sdr-dev board's MSM7 (TR_GNSS_DRIVER_SDR=1) or the PX1105R's 0xE5 (TR_GNSS_DRIVER_PX1105R=1)"
#endif
// The SDR raw-nav image is that filter or nothing: its driver hands the FC no
// fix GpsInsEKF could fly on the way the auto image's does not either.
#if defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR && !TR_RAW_GNSS_SHADOW
#error "TR_GNSS_DRIVER_SDR is the raw-GNSS filter's image: build the V10's auto image (no -DTR_GNSS_SDR) to fly GpsInsEKF beside the board"
#endif

// #1600: where the raw-GNSS filter runs it is the navigation filter: the
// Beetle, and the mosaic-only image (the Goblin's V9 on 10/24). GpsInsEKF does
// not run there; main.cpp's `ekf` is RawNavAdapter (raw_nav_adapter.h),
// GpsInsEKF's face on the raw filter's state. The V9 and V8 auto images keep
// GpsInsEKF on the receiver's fix. (On the retired Beetle V1's LC86G,
// -DTR_RAW_GNSS_PRIMARY=0 flew GpsInsEKF with the raw filter as a shadow
// beside it; every image that has the raw filter now refuses that.)
#ifndef TR_RAW_GNSS_PRIMARY
#define TR_RAW_GNSS_PRIMARY TR_RAW_GNSS_SHADOW
#endif
#if TR_RAW_GNSS_PRIMARY && !TR_RAW_GNSS_SHADOW
#error "TR_RAW_GNSS_PRIMARY needs the raw-GNSS filter (TR_RAW_GNSS_SHADOW=1)"
#endif
// One navigation filter on the mosaic-G5 (owner, 2026-10-17): the raw-GNSS
// filter, or with -DTR_RAW_GNSS_SHADOW=0 GpsInsEKF alone -- never both.
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC && TR_RAW_GNSS_SHADOW && !TR_RAW_GNSS_PRIMARY
#error "the mosaic-G5 image flies one navigation filter: the raw-GNSS filter, or GpsInsEKF alone with -DTR_RAW_GNSS_SHADOW=0"
#endif
#if defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR && !TR_RAW_GNSS_PRIMARY
#error "the SDR raw-nav image flies one navigation filter: the raw-GNSS filter (TR_RAW_GNSS_PRIMARY=1)"
#endif
// The PX1105R image the same: one navigation filter.
#if defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R && TR_RAW_GNSS_SHADOW && !TR_RAW_GNSS_PRIMARY
#error "the PX1105R image flies one navigation filter: the raw-GNSS filter, or GpsInsEKF alone with -DTR_RAW_GNSS_SHADOW=0"
#endif
// The mosaic-only image's own paths for its one filter (main.cpp: the
// profile, the restore's sigmas, the start's checks, the navigation blocks
// and the ionosphere). Defined there and only there, so `#if
// TR_RAW_NAV_MOSAIC` reads 0 everywhere else and no other image sees any of
// those lines.
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC && TR_RAW_GNSS_PRIMARY
#define TR_RAW_NAV_MOSAIC 1
#endif
// The image that flies the raw-GNSS filter on every receiver giving
// measurements: all three raw receivers' paths below compiled in (each
// TR_RAW_NAV_* 1), and TR_RAW_NAV_AUTO, which says main.cpp runs each only
// when its receiver is the one found at boot (raw_nav_auto.h), and the
// GpsInsEKF path when it is the u-blox or none at all.
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
#if !TR_RAW_GNSS_PRIMARY
#error "TR_GNSS_AUTO_RAW flies the raw-GNSS filter as the navigation filter on the raw receivers (TR_RAW_GNSS_PRIMARY=1)"
#endif
#define TR_RAW_NAV_AUTO 1
#define TR_RAW_NAV_MOSAIC 1
#define TR_RAW_NAV_SDR 1
#define TR_RAW_NAV_PX1105R 1
#endif
// The SDR raw-nav image's own paths, the same way (main.cpp: the board's
// profile and its Doppler means, the epochs' grid, no ionosphere, its console
// line); TR_RAW_NAV_SDR reads 0 everywhere else.
#if defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR && TR_RAW_GNSS_PRIMARY
#define TR_RAW_NAV_SDR 1
#endif
// The PX1105R image's own paths, the same way (main.cpp: its profile and
// flight safeguards, its decoded ephemerides, its console line); otherwise it
// flies the mosaic-only image's paths. TR_RAW_NAV_PX1105R reads 0 everywhere
// else.
#if defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R && TR_RAW_GNSS_PRIMARY
#define TR_RAW_NAV_PX1105R 1
#endif
// What the P4 images whose one navigation filter is the raw-GNSS filter
// share -- the mosaic-only image, the SDR raw-nav image and the PX1105R
// image: the restore's sigmas, the start's checks and memory floor, the
// crash-loop rule, the transonic lockout, the raw vote guard, the hold and
// restart of a filter that stops in flight, the antenna's offset, the rig
// replay's console. The Tinker-Beetle V2's PX1105R image takes it too, on its
// ESP32-S3: the name dates from when the Beetle V1's LC86G image, since
// retired, was the one raw-filter image without it.
#if (defined(TR_RAW_NAV_MOSAIC) && TR_RAW_NAV_MOSAIC) || (defined(TR_RAW_NAV_SDR) && TR_RAW_NAV_SDR) || \
    (defined(TR_RAW_NAV_PX1105R) && TR_RAW_NAV_PX1105R)
#define TR_RAW_NAV_P4 1
#endif

// The heading from thrust (TR_RawGnssShadow/HeadingFit.h): in flight the raw
// filter fits the pad's heading against the GNSS velocity, each raw epoch,
// and logs it (HEADING_FIT_MSG). 0 off; 1 observe (the fit is logged and
// GNSS never turns the attitude: the magnetometer and gyro alone); 2 act
// (GNSS turns the whole attitude from launch, the heading's prior the
// magnetometer's 10 deg -- RawGnssShadow's defaults; the fit is logged, never
// handed over). Act by default where the raw filter navigates, since
// 2026-10-16 (the RF rig's three skies); -DTR_HEADING_FIT=1 flies observe.
#ifndef TR_HEADING_FIT
#define TR_HEADING_FIT (TR_RAW_GNSS_PRIMARY ? 2 : 0)
#endif
#if TR_HEADING_FIT && !TR_RAW_GNSS_SHADOW
#error "TR_HEADING_FIT needs the raw-GNSS filter (TR_RAW_GNSS_SHADOW=1)"
#endif
#if TR_HEADING_FIT < 0 || TR_HEADING_FIT > 2
#error "TR_HEADING_FIT is 0 (off), 1 (observe) or 2 (act)"
#endif

// The descent without the IMU (TR_RawGnssShadow's descent_imu_free): from the
// apogee call the navigation filter takes its position and velocity from
// GNSS and the barometer alone, the IMU no longer driving the velocity. On
// wherever the raw filter navigates (the Beetle, the V9's mosaic image), since
// 2026-10-25; -DTR_RAW_DESCENT_IMU_FREE=0 flies the IMU-coupled descent
// instead. Replayed on the 2026-10-24 flights: the Beetle's 301 m under the
// chute to 12 m, the Goblin's 7.9 km and -753 m at landing to 21 m and 7 m.
#ifndef TR_RAW_DESCENT_IMU_FREE
#define TR_RAW_DESCENT_IMU_FREE TR_RAW_GNSS_PRIMARY
#endif
#if TR_RAW_DESCENT_IMU_FREE && !TR_RAW_GNSS_PRIMARY
#error "TR_RAW_DESCENT_IMU_FREE needs the raw-GNSS navigation filter (TR_RAW_GNSS_PRIMARY=1)"
#endif

// Each satellite's other bands with its L1 band's Doppler (the mosaic driver's
// setRawMultiband, MosaicMultiband.h): the mosaic-G5 tracks GPS L2C and L5,
// Galileo E6, E5a and E5b, BeiDou B1C, B2a and B3I beside the L1 band the
// filter fuses, and each satellite's anchor is checked against them -- voted
// out by two that agree, dropped by the drift guard, or averaged with them.
// On in the mosaic image since 2026-10-25; -DTR_RAW_MULTIBAND=0 flies the L1
// band's Dopplers alone. Replayed on the 2026-10-24 Goblin flight (five
// satellites' L1 C/A or B1I Dopplers 3-19 m/s off through the boost): the
// boost's attitude error 2.0 -> 0.8 deg.
// GLONASS from the PX1105R (2026-11-22, branch fc/v10-px1105r-glonass): the
// receiver asked for its GLONASS strings, their ephemerides decoded, and the
// 0xE5's GLONASS L1OF Dopplers fused with the rest (pseudoranges not: the
// filter has no GLONASS clock offset yet). Off until a bench capture pins the
// 0xE1 strings' layout (SkyTraqNav.h: none has been seen from this receiver);
// -DTR_RAW_GLONASS=1 turns it on. The 11-21 flight replayed with it
// (tools/raw_replay --glonass 1): the burn and the coast unchanged (the
// Doppler change check held GLONASS's with the rest), a third more Dopplers
// after. No default #define here: the PX1105R driver reads 0 where it is not
// set.
#if defined(TR_RAW_GLONASS) && TR_RAW_GLONASS && !TR_RAW_NAV_PX1105R
#error "TR_RAW_GLONASS needs the PX1105R's raw-GNSS filter (TR_RAW_NAV_PX1105R=1): only its driver asks for GLONASS"
#endif
// The L5 band from the PX1105R (2026-11-24, branch fc/px1105r-dual-band): its
// GPS L5, Galileo E5a and BeiDou B2a cells handed over beside the L1 band's
// (Px1105rRawEpoch.h l5), each satellite's L5-band Doppler fused at its own
// instant (rr_lag_l5_s, until its channel has held its carrier rr_l5_hold_ms),
// and its L5-band code fused only where its L1-band code is gone, moved onto the L1 band's (CodeBridge.h). On since 2026-12-21,
// the owner's call, wherever the PX1105R's raw-GNSS filter is built;
// -DTR_RAW_L5=0 turns it off. A cell flagged as slipped gives nothing
// (ReceiverProfileApply.h applyPx1105rFlightProfile). On the Tinker-Beetle V3
// the L5 band's rows fill only the places the L1 band leaves of its 12 an epoch
// (applyBeetlePx100FlightProfile). Like TR_RAW_GLONASS, no default #define here:
// the build sets it (flight_computer/CMakeLists.txt) because the PX1105R
// driver reads it too, and reads 0 where it is not set.
#if defined(TR_RAW_L5) && TR_RAW_L5 && !TR_RAW_NAV_PX1105R
#error "TR_RAW_L5 needs the PX1105R's raw-GNSS filter (TR_RAW_NAV_PX1105R=1): only its driver hands the L5 band over"
#endif
// The PX1105R's L5-band codes fused as their own band's pseudoranges
// (2026-12-21; gnss repo docs/l5-range-fusion-plan.md): the rows the
// gnss-sdr-dev board's TR_RAW_SDR_L5_PR builds, below. ON wherever TR_RAW_L5
// is since 2026-12-21, the owner's call, for ground testing with an eye on
// slips and other trouble; -DTR_RAW_L5_PR=0 turns it off. A GPS L5 or Galileo E5a
// code whose satellite has its L1-band code too is corrected as its own
// band's and fused beside it, the receiver's delay between its bands (it
// moves from one power-up to the next: CodeBridge.h) measured from those
// pairs and taken off (L5CodeBias.h). Where the L1-band code is gone the
// bridge moves the L5-band one onto it, as before. BeiDou B2a is not fused:
// its group delay comes in no message this receiver forwards. The noise
// numbers are the gnss-sdr-dev board's (ReceiverProfile.h enableL5Ranges):
// unmeasured on this receiver. What is known (tools/raw_replay/README.md,
// "The L5 band's codes"): one still capture replayed, its horizontal
// unchanged and its vertical scatter 1.5 m for 1.0. And, not in there: three
// still PX100 logs of 2026-12-14 replayed without a barometer, the V9's
// and V10's image's height moved by 0.6, 2 and 7 m on average (the 7: one
// satellite's L5-band code, 14 m off on average, taken in); never flown,
// never run on a flight computer. On the Tinker-Beetle V3, whose row budget
// leaves room for few satellites on both bands, the delay is measured only in
// epochs with four such pairs (RawGnssMeasStage.h kBudgetBiasPairs) and a
// code fused only beside its satellite's L1-band one: these codes join its
// filter only after a stretch with eight L1-band rows or fewer, and none did
// on those three logs (its height within 0.03 m of the
// L1 band's alone).
#ifndef TR_RAW_L5_PR
#if defined(TR_RAW_L5) && TR_RAW_L5
#define TR_RAW_L5_PR 1
#else
#define TR_RAW_L5_PR 0
#endif
#endif
#if TR_RAW_L5_PR && !(defined(TR_RAW_L5) && TR_RAW_L5)
#error "TR_RAW_L5_PR needs the PX1105R's L5 band handed over (TR_RAW_L5=1)"
#endif
// The L5 band's Dopplers from the gnss-sdr-dev board (2026-12-18, #2092): its
// GPS L5, Galileo E5a and BeiDou B2a cells handed over with their Dopplers
// beside the L1 band's (SdrRawEpoch.h l5_rates), each satellite's L5-band
// Doppler fused at its own instant (the profile's rr_lag_l5_s) and its
// L5-band code never.
// On wherever the board's raw-GNSS filter is built (TR_RAW_NAV_SDR) since
// 2026-12-19, the owner's call: what it buys in a flight is for flight logs
// made with it to show. -DTR_RAW_SDR_L5=0 turns it off: those cells then go
// to the app's GNSS page with their C/N0 alone, and the filter's input is the
// L1 band's as it was (the image before 2026-12-19).
// What is known (tools/raw_replay/README.md, "The L5 band's Dopplers"): a
// still antenna under the sky fuses 27.7 Dopplers an epoch for 16.0, none
// refused, the velocity's rms 0.0105 m/s for 0.0115. The one logged flight
// with these cells (2026-12-13) cannot tell: about 5 of them from the
// ignition to the apogee, none from there until just before the landing, and
// its replay applies no GNSS epoch through the ascent either way. An epoch
// carries up to twice the rows with it on (a picked satellite on both bands
// brings two), and the P4's time for one grows with them: every log's
// raw-filter records (0x96: build_us, update_us, epoch_age_ms) show it.
#ifndef TR_RAW_SDR_L5
#if defined(TR_RAW_NAV_SDR) && TR_RAW_NAV_SDR
#define TR_RAW_SDR_L5 1
#else
#define TR_RAW_SDR_L5 0
#endif
#endif
#if TR_RAW_SDR_L5 && !TR_RAW_NAV_SDR
#error "TR_RAW_SDR_L5 needs the gnss-sdr-dev board's raw-GNSS filter (TR_RAW_NAV_SDR=1): only its driver hands those Dopplers over"
#endif
// The L5 band's codes from the gnss-sdr-dev board, fused as their own band's
// pseudoranges (2026-12-21; gnss repo docs/l5-range-fusion-plan.md, level B).
// ON wherever TR_RAW_SDR_L5 is since 2026-12-21, the owner's call, for ground
// testing with an eye on slips and other trouble; -DTR_RAW_SDR_L5_PR=0 turns
// it off. With it the
// board's profile takes ReceiverProfile.h's enableL5Ranges: a GPS L5,
// Galileo E5a or BeiDou B2a code is corrected as that band's (the ionosphere
// at its carrier, the satellite's own group delay between the bands), the
// board's delay between its bands is measured from the satellites with both
// codes and taken off (L5CodeBias.h, in the measurement stage), and the row
// goes to the filter as a pseudorange: its 19 states are what they were.
// Needs TR_RAW_SDR_L5 (the L5 band's cells handed over at all) and an
// ionosphere model in the filter: without one no L5-band code is fused.
// What is known (tools/raw_replay/README.md, "The L5 band's codes"): five
// sky recordings and two RF-rig flights replayed, the position better on two
// and flat or mixed on the rest; never flown. On the P4 (a V9 still under the
// sky, 2026-12-21, 16 minutes): 29 ranges an epoch for 16, an epoch with
// ranges 69.5 ms of build and update at the median and 91.6 ms at the 99th
// percentile of the 100 ms between epochs, the epoch's age steady at 206 ms.
#ifndef TR_RAW_SDR_L5_PR
#define TR_RAW_SDR_L5_PR TR_RAW_SDR_L5
#endif
#if TR_RAW_SDR_L5_PR && !TR_RAW_SDR_L5
#error "TR_RAW_SDR_L5_PR needs the L5 band's cells from the gnss-sdr-dev board (TR_RAW_SDR_L5=1)"
#endif

#ifndef TR_RAW_MULTIBAND
#define TR_RAW_MULTIBAND TR_RAW_NAV_MOSAIC
#endif
#if TR_RAW_MULTIBAND && !TR_RAW_NAV_MOSAIC
#error "TR_RAW_MULTIBAND needs the mosaic image's raw-GNSS filter (TR_RAW_NAV_MOSAIC=1)"
#endif

struct config : board_pins
{

    // ### SPI parameters (pins in board header) ###
    static constexpr uint32_t SPI_SPEED = 10'000'000; // 10 MHz

    // ### Magnetometer I2C parameters (pins in board header) ###
    // The slot keeps its IIS2MDC name on every board; the part behind it is
    // the TR_Sensor_Collector seam's choice (#1312).  Both parts have one
    // fixed 7-bit address: ST IIS2MDC 0x1E (no SAD pin), QST QMC5883P 0x2C
    // (datasheet 5.4 — other addresses are "contact factory").  The V9
    // image (TR_MAG_DRIVER_AUTO) is handed the IIS2MDC's and asks for the
    // QMC5883P at its own fixed address if that one does not answer, so a V9
    // image on a V10 still finds its QMC5883P.  The V10 image drives the
    // QMC5883P only (TR_MAG_DRIVER_QMC5883P, #1593).
    static constexpr uint32_t IIS2MDC_I2C_FREQ_HZ = 400'000;
#if defined(TR_MAG_DRIVER_QMC5883P) && TR_MAG_DRIVER_QMC5883P
    static constexpr uint8_t IIS2MDC_I2C_ADDR = 0x2C;   // QMC5883P
#else
    static constexpr uint8_t IIS2MDC_I2C_ADDR = 0x1E;   // IIS2MDC
#endif

    // ### Data Update Rates (Hz) ###
    static constexpr uint16_t FLIGHT_LOOP_UPDATE_RATE = 1000;
    // An OVER-REQUEST, not a target: asking above the receiver's own ceiling
    // stops it self-limiting, and makes the poll task check often enough
    // (every 28 ms) to catch every fix.
    //
    // Measured 2026-08-27 on the four flights in examples/flights/: distinct
    // GNSS epochs land at 18.18 Hz on all four, while tracking 16-29
    // satellites.  Those flights predate OTP high-clock programming (#426,
    // 2026-07-07), so they ran on DEFAULT-clock modules — i.e. 18 Hz is
    // reached without the high clock, and the "~10 Hz with 4 constellations"
    // figure quoted in TR_GNSSReceiverUBlox_Serial.cpp was not what the
    // hardware does.  See the note above the OTP block there.
#if defined(TR_GNSS_RATE_HZ)
    // #491 bench only (-DTR_GNSS_RATE_HZ=N): does the navigation rate change
    // what a boost costs? Never set for flight.
    static constexpr uint16_t GNSS_UPDATE_RATE = TR_GNSS_RATE_HZ;
    static_assert(TR_GNSS_RATE_HZ >= 1 && TR_GNSS_RATE_HZ <= 25,
                  "TR_GNSS_RATE_HZ must be 1-25 Hz");
#elif defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    // Not an over-request: the mosaic-G5 makes what its streams ask for, and
    // its permission file allows 20 Hz, position and measurements alike. The
    // poll task runs at twice this (every 25 ms).
    static constexpr uint16_t GNSS_UPDATE_RATE = 20;
#elif defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
    // Not the board's rate (100 epochs a second; its own fix 10 a second until
    // the first, then once a second in the measurements mode it flies in,
    // main.cpp gnssFixOnceASecond): its driver is read every 25 ms, as on the
    // auto image (gnss_auto_driver.cpp kSdrPollRateHz), 1.4 kB a read of its
    // 16 kB UART ring.
    static constexpr uint16_t GNSS_UPDATE_RATE = 20;
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // The PX1105R's 0xE5 raw measurements and 0xDF navigation state, 20 Hz
    // (its driver sets the receiver up for it). The poll task runs at twice
    // this (every 25 ms).
    static constexpr uint16_t GNSS_UPDATE_RATE = 20;
#else
    // The u-blox's; on the V9 image, the rate when it finds the u-blox.
    static constexpr uint16_t GNSS_UPDATE_RATE = 18;
#endif
    // The mosaic-G5's rate on the V9 image, when it finds the mosaic (its
    // permission file allows 20 Hz). The mosaic build's own is GNSS_UPDATE_RATE.
    static constexpr uint8_t GNSS_MOSAIC_UPDATE_RATE = 20;
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || \
    (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO && (TR_BOARD_V9 || TR_BOARD_V10 || TR_BOARD_V8))
    // Where the mosaic's 1PPS lands: J1 pin 5 through the harness's 1 kOhm.
    // On the auto image the mosaic's driver reads it only once the mosaic is
    // found; a u-blox carrier's TIMEPULSE on the same pin is never read.
    static constexpr int8_t GNSS_PPS_PIN = GNSS_J1_PIN5;
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R && defined(TR_BOARD_M2) && TR_BOARD_M2
    // The Tinker-Beetle V2 solders the PX100 on, and its 1PPS reaches GPIO47
    // (board_m2.h): the PX1105R driver measures the receiver's delay with it
    // and takes it off every epoch (Px1105rPps.h, #1771).
    static constexpr int8_t GNSS_PPS_PIN = board_pins::GNSS_PPS_PAD;
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // NEVER J1 pin 5 on the PX1105R carrier: there it is the receiver's RXD2,
    // an input (board_v9.h). No 1PPS reaches the FC; the pin is left alone.
    static constexpr int8_t GNSS_PPS_PIN = -1;
#else
    static constexpr int8_t GNSS_PPS_PIN = -1;
#endif
#if defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R && !(defined(TR_BOARD_M2) && TR_BOARD_M2)
    // The collector hands the PX1105R driver whatever pin this is (#1771): on
    // the V9's and V10's carrier J1 pin 5 is the receiver's RXD2, an input
    static_assert(GNSS_PPS_PIN < 0, "config.h: the PX1105R carrier on the V9/V10 has no 1PPS on the FC (J1 pin 5 is its RXD2)");
#endif
    static constexpr uint16_t BMP585_UPDATE_RATE = 500;
    // MMC5983MA hardware supports 1/10/20/50/100/200/1000 Hz only.
    // 200 Hz is the highest step that fits within I2C budget.
    static constexpr uint16_t MMC5983MA_UPDATE_RATE = 200;
    // Collector-construction IMU rate.  No longer the effective default: the
    // shipped default setting is IMU_RATE_DYNAMIC ("4k Dynamic": 3840 Hz to
    // deployment, then 960 Hz), which setup() stages over this value before
    // begin().  This constant is what the collector is built with and the
    // fallback the NVS whitelist logs against.  The user can also select
    // "8k Dynamic" or a FIXED 960/1920/3840/7680 Hz from the app (BLE cmd
    // 67), up to IMU_RATE_MAX_HZ below; the FC persists the choice in NVS
    // ("imu"/"rate") and stages it into the collector before begin().  The
    // poll task's handoff queue + the loop's drain-all consumption log EVERY
    // sample regardless of loop rate; control/EKF/flight stabilization still consume the
    // freshest sample at loop rate.
    //
    // Link budget: tests_cpp/test_i2s_link_budget.cpp derives it from the
    // real wire sizes, per board at that board's IMU_RATE_MAX_HZ, during a
    // GUIDED coast (the worst case), and fails above 95 %.  The hand-kept
    // copy of it that lived here went stale twice (#1137 item 13), so the
    // numbers now live only in the test.  Frames past the limit are dropped
    // silently by enqueueI2STx, so the failure mode is telemetry that thins
    // out with no error anywhere.
    //
    // Bench gauges for any new rate: [GAP DIAG] imu_q_drops, [IMU FIFO],
    // FC I2S enqueue drops, OC rx_ovf/ring_peak, the OC's "[I2S] imu
    // batches" line, and the .bin per-type rates.
    //
    // With a mosaic-G5 on the V9 its SBF blocks (GNSS_RTCM_MSG) are the other
    // big stream, about the IMU's size at 3840 Hz, and the IMU stops there
    // (imuRateMaxForGnss) unless the GNSS log setting (cmd 79) is REDUCED,
    // which keeps ~9 kB/s of it and lets the IMU fly 7680 Hz: the test
    // budgets the V9 image for both receivers and both settings, on the link
    // and on the OC's flash. The gnss-sdr-dev board's RTCM3 on a V9 or V10 is
    // as big and logged whole, so it holds the IMU at 3840 Hz whatever the
    // setting; the test budgets it too.
    static constexpr uint16_t ISM6HG256_UPDATE_RATE = 1920;

    // #1485: the highest IMU logging rate this board can fly, fixed or as a
    // dynamic mode's boost rate.  7680 Hz needs FIFO capture (board header):
    // one read per data-ready edge cannot keep up with a 130 us period.  The
    // OC's board header states the same number for the same board, and the
    // apps offer the 8k rates only where the OC reports it ("irmax");
    // test_imu_rate_board_parity pins the FC and OC values together.
    static constexpr uint16_t IMU_RATE_MAX_HZ = ISM6_FIFO_CAPTURE ? 7680 : 3840;
    static constexpr uint16_t NON_SENSOR_UPDATE_RATE = 500;

    // #1154 item 4: FC_STATUS_MSG cadence.  5 Hz, sub-rated off the NonSensor
    // tick.  The camera state it carries changes a few times per flight, and
    // NonSensorData's 500 Hz was measured unaffordable: one byte there costs
    // 500 B/s and the guided-coast I2S budget had 390 B/s of headroom.
    static constexpr uint32_t FC_STATUS_RATE_HZ  = 5;
    static constexpr uint32_t FC_STATUS_PERIOD_US = 1000000UL / FC_STATUS_RATE_HZ;
    // #1409: how often the V10's hold-up cap sense (SCAP_ADC_PIN) is read. Each
    // FC_STATUS_MSG carries the latest reading; the out computer judges it once
    // a second, as the Beetle's does its own (#1166). The cap moves ~50 mV/s at
    // most while charging (100 mA into 2 F), so a second is plenty.
    static constexpr uint32_t SCAP_SAMPLE_PERIOD_MS = 1000;
    // Flight stabilization telemetry (FLIGHT_STABILIZATION_TELEM_MSG) log rate while flight stabilization is active.
    // Emitted from inside the NonSensor TX block, so it must divide
    // NON_SENSOR_UPDATE_RATE; 250 = every second NonSensor frame.
    //
    // #1137 item 13: was 500 (lockstep with NonSensor/roll_cmd), chosen for
    // 1:1 frame alignment without re-deriving the I2S budget above — which put
    // a guided coast at 98.6% of the link.  250 Hz buys back 6.75 KB/s and
    // takes it to 94.8%.  Nothing reads this stream at 500 Hz: the flight stabilization
    // law recomputes once per flight-loop iteration (~980 Hz, on the freshest
    // IMU sample), so the values are equally fresh at any rate up to
    // NON_SENSOR_UPDATE_RATE, and 250 Hz is still 4x the 60 Hz the flight
    // report renders.  The 1:1 alignment was a convenience, not a requirement
    // — every consumer keys off the frame's own timestamp.
    static constexpr uint16_t FLIGHT_STABILIZATION_TELEM_RATE_HZ = 250;
    static_assert(NON_SENSOR_UPDATE_RATE % FLIGHT_STABILIZATION_TELEM_RATE_HZ == 0,
                  "FLIGHT_STABILIZATION_TELEM_RATE_HZ must divide NON_SENSOR_UPDATE_RATE — "
                  "the emit is a modulo counter inside the NonSensor TX block");
    static_assert(FLIGHT_STABILIZATION_TELEM_RATE_HZ >= 1 &&
                  FLIGHT_STABILIZATION_TELEM_RATE_HZ <= NON_SENSOR_UPDATE_RATE,
                  "FLIGHT_STABILIZATION_TELEM_RATE_HZ must be in [1, NON_SENSOR_UPDATE_RATE]");
    // The same frame while flight stabilization is ENABLED in flight but not steering,
    // its guid_flags saying why (flight_stabilization_gate_policy.h).  Until this the
    // stream ran only while steering, so a flight where flight stabilization never engaged
    // logged nothing of it: GTV White (2026-11-01) flew with flight stabilization enabled,
    // the tilt latch tripped on the first control tick, and the log could only
    // show that by replaying the gate offline.  Exclusive with the 250 Hz
    // stream (one or the other, never both), so the link budget above is
    // unchanged.
    static constexpr uint16_t FLIGHT_STABILIZATION_STATUS_RATE_HZ = 10;
    static_assert(NON_SENSOR_UPDATE_RATE % FLIGHT_STABILIZATION_STATUS_RATE_HZ == 0,
                  "FLIGHT_STABILIZATION_STATUS_RATE_HZ must divide NON_SENSOR_UPDATE_RATE");
    static_assert(FLIGHT_STABILIZATION_STATUS_RATE_HZ <= FLIGHT_STABILIZATION_TELEM_RATE_HZ,
                  "the status stream must not cost more link than the steering stream");
    // Final actuator command snapshot (FIN_STATUS_MSG), 5 Hz while INFLIGHT.
    // 22-byte payload + 8-byte framing at 5 Hz = 150 B/s; the guided-coast
    // budget's 95% guard is the binding test (test_i2s_link_budget.cpp).  It
    // is deliberately not at the 250 Hz flight-stabilization rate: the full-rate per-fin
    // commands are reconstructable from the flight-stabilization/roll frames + launch
    // ConfigReportData snapshot, and this frame is the explicit final
    // servo-control output.  Emitted from the NonSensor tick, so the rate must
    // divide NON_SENSOR_UPDATE_RATE.
    static constexpr uint16_t FIN_STATUS_RATE_HZ = 5;
    static_assert(NON_SENSOR_UPDATE_RATE % FIN_STATUS_RATE_HZ == 0,
                  "FIN_STATUS_RATE_HZ must divide NON_SENSOR_UPDATE_RATE");
    // High-rate system-ID record (FLIGHT_STABILIZATION_ID_MSG), 500 Hz while INFLIGHT and
    // the configured IMU log rate is <=3840 Hz.  The 4k-dynamic (3840 Hz)
    // configuration is the normal flight and the Dec 6 case; the record is
    // skipped at 8k-dynamic because the V9-flash budget is already tight there.
    // 44 B payload + 8 B framing at 500 Hz = 26 kB/s; the u-blox 3840 Hz flash
    // model has ~126 kB/s of headroom.  It must divide NON_SENSOR_UPDATE_RATE
    // because it is emitted from the same telemetry pass.
    static constexpr uint16_t FLIGHT_STABILIZATION_ID_RATE_HZ = 500;
    static_assert(NON_SENSOR_UPDATE_RATE % FLIGHT_STABILIZATION_ID_RATE_HZ == 0,
                  "FLIGHT_STABILIZATION_ID_RATE_HZ must divide NON_SENSOR_UPDATE_RATE");
    // Above this peak IMU log rate the ID record is omitted (flash guard).
    static constexpr uint16_t FLIGHT_STABILIZATION_ID_IMU_MAX_HZ = 3840;  // 4k-dynamic peak; keep in step with IMU_RATE_DYNAMIC_BOOST_HZ
    // The pad context (PAD_CONTEXT_MSG), written once from 6 s after launch:
    // one record each this often. At most about 70 (the raw-GNSS filter's
    // state, its covariance and pad survey in parts, then each ephemeris it
    // held), so about 1.5 s of under 12 KB/s -- inside a guided coast, which
    // has the room (test_i2s_link_budget: ThePadContextFitsInAGuidedCoast).
    static constexpr uint32_t PAD_CONTEXT_PERIOD_MS = 20;
    // ISM6 full-scale configuration used by SensorConverter (and shared to OUT).
    static constexpr uint8_t ISM6_LOW_G_FS_G = 16;
    static constexpr uint16_t ISM6_HIGH_G_FS_G = 256;
    static constexpr uint16_t ISM6_GYRO_FS_DPS = 4000;

    // ### Sensor Frame Rotations ###
    // ISM6 frame -> board frame rotation (deg), CCW positive about +Z.
    // Note: board frame: +X forward, +Y left, +Z up.
    // ISM6HG256_ROT_Z_DEG and MMC5983MA_ROT_Z_DEG are the board header's (this
    // struct inherits board_pins), with the ISM6HG256_AXIS_SIGN /
    // MMC5983MA_AXIS_SIGN the collector applies first: a placement fact of
    // each board, not one value for all of them, since the Beetle V2 put its
    // IMU and magnetometer on the back (board_m2.h). -45 and 180, with no
    // signs, on every other board. Checked beside the other board facts,
    // above this struct.
    // MMC5983MA -> board frame (deg), CCW positive about +Z.
    // Note: board frame: +X forward, +Y left, +Z up.
    // Magnetometer -> board frame (deg), CCW positive about +Z, applied to the
    // chip's NORMALIZED frame (magTypeChipSign in RocketComputerTypes.h:
    // right-handed, Z out of the top).  A placement fact of each board and
    // chip, so it lives in the board header (MAG_ROT_Z_DEG_IIS2MDC /
    // MAG_ROT_Z_DEG_QMC5883P).  It used to be one IIS2MDC_ROT_Z_DEG = +90 for
    // every board: right for the V8/V9 IIS2MDC once its left-handed X is
    // negated (#1589), wrong for the Beetle V1's QMC5883P (#1590).
    //
    // The V9 image probes for either chip, so a V9 image on a V10 still finds
    // its QMC5883P; it learns which only at SensorCollector::begin()
    // (TR_MAG_DRIVER_AUTO), so this takes what it found:
    //   config::magRotZDeg(sensor_collector.magType() == MAG_TYPE_QMC5883P)
    // (a bool, because this header stays free of RocketComputerTypes.h).
#if defined(TR_MAG_DRIVER_AUTO) && TR_MAG_DRIVER_AUTO
    static constexpr float magRotZDeg(bool is_qmc5883p)
    {
        return is_qmc5883p ? board_pins::MAG_ROT_Z_DEG_QMC5883P
                           : board_pins::MAG_ROT_Z_DEG_IIS2MDC;
    }
#elif defined(TR_MAG_DRIVER_QMC5883P) && TR_MAG_DRIVER_QMC5883P
    static constexpr float magRotZDeg(bool) { return board_pins::MAG_ROT_Z_DEG_QMC5883P; }
#else
    static constexpr float magRotZDeg(bool) { return board_pins::MAG_ROT_Z_DEG_IIS2MDC; }
#endif

    // Board -> rocket mounting orientation.  Either IMU_ORIENT_AUTO (0xFF) or
    // a TR_Orientation code 0-23: nose_sel*4 + clock, nose_sel 0..5 =
    // +X,-X,+Y,-Y,+Z,-Z, clock = quarter-turns about the nose.  Applied after
    // the per-chip rotations above, so those stay PCB facts and this stays an
    // airframe fact.
    //
    // This is the value a VIRGIN board uses: main.cpp takes it only when the
    // "orient" NVS namespace has no "set" key, i.e. when the app has never
    // configured this board.  Once the app writes one, NVS wins.
    //
    // #1095 item 2: the default is pad auto-detect (0xFF), matching the
    // RocketProfile default in both apps.  The six-way lockstep in
    // docs/protocol-change-checklist.md means this constant, the iOS
    // RocketProfile default and the Android RocketProfile default move
    // together — a mismatch silently re-tunes the rocket on connect.
    //
    // KNOW WHAT AUTO CANNOT DO.  Pad gravity gives the NOSE AXIS and nothing
    // else: rotation ABOUT the nose — the clock quarter-turn — is unobservable
    // from a gravity vector parallel to it.  A manual code 0-23 fixes both.
    // So auto-detect resolves which way is up and leaves the roll clocking at
    // whatever the snap picks, and the roll clocking is exactly what the fin
    // mixer needs in order to know which way the control surfaces point.
    // RocketComputerTypes.h states the rule at IMU_ORIENT_AUTO: auto is "fine
    // for non-controlled flights", and a manual code is "required when roll
    // control / flight stabilization must know which way the control surfaces point".
    // servoControlEnabled defaults to TRUE in both apps, so a rocket flown on
    // defaults is roll-controlled — SET A MANUAL CODE before flying one.
    //
    // And AUTO only knows the nose axis once a 2 s still window has completed
    // with the rocket racked: the frame flown is the last window's, so a board
    // powered on a prep table and racked in wind used to fly the table's
    // frame (#1755).  Rail sway and gyro bias no longer stop a window (the
    // estimator judges 250 ms blocks), the launch log says when the frame was
    // last confirmed, and in the boost a measured thrust axis more than 25 deg
    // off the frame takes over burnout and stands down the pitch apogee voter
    // and roll control (thrust_axis_policy.h).  A manual code is still the
    // certain answer, and is flown as set.
    // Hardcoded to 0xFF rather than IMU_ORIENT_AUTO because this header is
    // included without RocketComputerTypes.h; a gtest pins the two equal.
    static constexpr uint8_t BOARD_TO_ROCKET_ORIENT = 0xFF;

    // ### Camera Controls ###
    // Camera type is a RUNTIME property (runtime_camera_type, set over BLE and
    // persisted in NVS).  CAMERA_TYPE is only the first-boot default for a
    // board that has never been told otherwise.  Nothing gates camera
    // *behaviour* at compile time: the old USE_GOPRO flag made the whole GoPro
    // path unreachable no matter what the app selected, which is why "set it to
    // GoPro" silently did nothing for so long.
    static constexpr uint8_t CAMERA_TYPE = 2;  // 0=none, 1=GoPro, 2=RunCam
    // Still compile-time: whether to install the UART2 driver at boot for the
    // RunCam protocol.  Left true so a board can be switched to RunCam at
    // runtime; the pins stay parked high-Z until a RunCam start attaches them.
    static constexpr bool USE_RUNCAM = true;

    // ### GoPro control (pin in board header: CAM_SHUTTER_PIN) ###
    // A Hero 10 toggles video recording on a short pull-to-ground of the
    // shutter line.  Power is the CAM_ACT gate (RUNCAM_PWR_PIN), shared with
    // the RunCam path.  Two invariants, both safety-critical on V8:
    //
    //   1. NEVER assert the shutter while the gate is open.  V8 switches the
    //      camera's RETURN (Q3 low-side) and J6.2 is always-on raw VCC, so an
    //      unpowered camera floats toward VBATT.  Pulling J6.4 to board ground
    //      then does not "press a button" — it BRIDGES the open low-side
    //      switch (VCC -> camera internals -> that pad's clamp -> the P4 pad ->
    //      GND), limited only by the camera's impedance because V8 has no
    //      series resistor.  goproShutterAssert() interlocks on camera_gate_on,
    //      and the shutter is parked BEFORE the gate ever drops.
    //   2. NEVER resend the start press.  START_RECORDING (RunCam) is
    //      idempotent so that path resends it; a GoPro shutter press is a
    //      TOGGLE, so a "reliability" resend would stop the recording, and
    //      there is no feedback channel to notice.
    //
    // Release is open-drain-high (high-Z), never a driven high — an FC-side
    // drive or even a weak pull on a resistor-less V8 camera net is the same
    // phantom-feed that broke battery cold-start (see the RunCam note below).
    //
    // The timings below are STARTING POINTS, not measurements — no build in
    // this repo's history has ever executed a GoPro pulse.  Sweep them on the
    // bench and record what the Hero 10 actually wants.
    // Both waits are deliberately generous.  Nothing is racing them — the
    // camera is started on the pad, and the stop is already 30 s behind LANDED
    // (CAMERA_STOP_DELAY_MS) — so the cost of waiting is nil and the cost of
    // being short is a press the camera slept through, or a truncated MP4.
    static constexpr uint32_t GOPRO_GATE_SETTLE_MS = 300;    // gate up -> safe to claim the pad
    static constexpr uint32_t GOPRO_BOOT_MS        = 7000;   // gate up -> first press
    static constexpr uint16_t GOPRO_PULSE_MS       = 200;    // start press width
    static constexpr uint16_t GOPRO_STOP_PULSE_MS  = 200;    // stop press width (separate knob)
    // 15 s, up from 10 s: a bench run ended with a large, corrupted file, and
    // closing a long recording is the step whose cost grows with the file.
    // Since 2026-12-04 this fixed wait applies only with no rail verdict; with
    // one the gate drops GOPRO_CLOSE_SETTLE_MS after the recording draw ends.
    static constexpr uint32_t GOPRO_FINALIZE_MS    = 15000;  // no verdict: stop press -> gate off
    // Start-press release -> earliest stop press.  The press is a TOGGLE and
    // the camera takes a moment to get a recording under way; a stop press
    // that lands inside that window (a stop, sim reset or power-off right
    // after the start) can be swallowed, and the camera then records straight
    // into the power cut.  The stop is held back, never dropped.
    static constexpr uint32_t GOPRO_MIN_RECORD_MS  = 3000;
    // 2026-12-04: the GoPro stop's power-off is closed on the camera rail's
    // current (gopro_close_policy.h).  The start and the stop press are as
    // before; the OC reports a GoPro's recording draw, and the FC keeps the
    // gate up until GOPRO_CLOSE_SETTLE_MS after the camera leaves it, pressing
    // once more if the camera is still recording GOPRO_REPRESS_MS after the
    // stop press.  With no monitor the stop is exactly the old one
    // (GOPRO_FINALIZE_MS after the press).  Rolly Polly V's 11-21 clip lost
    // its index to a power cut while it was still recording.
    // Owner 12-04: power off 15 s after the recording current ends (10 s on
    // the first bench run; the owner asked for more margin).  The OC's 0.5 s
    // debounce and the 250 ms poll put the FC's view of the end up to ~0.8 s
    // behind the rail, so the gate drops ~15.5-15.8 s after it.
    static constexpr uint32_t GOPRO_CLOSE_SETTLE_MS  = 15000;  // recording draw ended -> gate off
    static constexpr uint32_t GOPRO_REPRESS_MS       = 10000;  // still recording this long after a press: press again
    static constexpr uint32_t GOPRO_CLOSE_CAP_MS     = 35000;  // stop -> gate off, whatever the camera does
    static constexpr uint8_t  GOPRO_MAX_STOP_PRESSES = 2;      // the stop press and one retry

    // Time to keep the camera rolling after LANDED before issuing the stop.
    // Captures post-impact footage and, critically, removes the inline
    // delay() that previously stalled the main loop on the LANDED edge
    // (which saturated i2s_tx_queue and dropped END_FLIGHT; see #141).
    static constexpr uint32_t CAMERA_STOP_DELAY_MS = 30000;  // 30 s

    // RunCam UART baud (pins in board header; wiring history in board_v7.h
    // and #234 — the bench-confirmed orientation is RX=31/TX=30/PWR=32).
    static constexpr uint32_t RUNCAM_BAUD = 115200;

    // RunCam record-start timing (serviceCameraStart poll loop, #251 follow-up).
    // The camera cold-boots on every power-on and only answers UART once ready.
    // A fixed wait + single probe raced the boot time and, on a miss, fell back
    // to a record-less power toggle (camera on, not recording — the intermittent
    // failure).  Instead we poll GET_DEVICE_INFO from BOOT_MIN_MS to BOOT_MAX_MS
    // and fire START_RECORDING the moment it answers (or blind at the deadline).
    static constexpr uint32_t RUNCAM_BOOT_MIN_MS      = 2000;  // earliest probe
    static constexpr uint32_t RUNCAM_BOOT_MAX_MS      = 8000;  // give up, record blind
    static constexpr uint32_t RUNCAM_PROBE_INTERVAL_MS = 250;  // poll cadence
    static constexpr uint32_t RUNCAM_PROBE_READ_MS    = 60;    // per-probe reply window (read without blocking)
    // #1153 item 1: the RunCam needs its own finalize window, like the GoPro's.
    // The stop used to cut the rail 500 ms after a power-button TOGGLE — a
    // command the start path had already abandoned as blip-only (#234) — so a
    // camera that was still writing lost the tail of the file, and one that
    // ignored the toggle kept recording until the rail died under it.  Seconds
    // are free here: cameraStop() is invoked with CAMERA_STOP_DELAY_MS (30 s)
    // at LANDED, so the finalize is inside a window the operator already waits.
    static constexpr uint32_t RUNCAM_FINALIZE_MS      = 5000;  // stop -> gate off
    static constexpr uint8_t  RUNCAM_STOP_RESENDS     = 2;     // extra STOP sends
    static constexpr uint8_t  RUNCAM_RECORD_RESENDS   = 2;     // extra START sends
    static constexpr uint32_t RUNCAM_RECORD_RESEND_MS = 150;   // resend spacing
    // Battery-only starts leave the camera dark (no LED, UART silent) even
    // though the same rail runs it fine once booted (its own button boots it,
    // recording included) — bench-observed 2026-08-16 on V8; USB/charger
    // attached masks it.  Charged-pack test eliminated voltage level and
    // source impedance.  Prime suspect: PHANTOM POWER.  V8 wires the UART
    // pins straight to J6.3/4 with no series resistance (R30/R32 are a V9
    // addition — netlist-verified against the archived V8 project), and V8
    // switches the camera's RETURN (Q3 low-side; J6.2 is always-on VCC), so
    // the FC's idle-high TX back-feeds the "off" camera through its ESD
    // diodes and its power-on-reset never sees a clean rise.  Fix: the UART
    // pins are PARKED high-impedance whenever the camera is unpowered and
    // attached only while the gate is up.  A silent probe window gets a
    // park+power-cycle retry (off long enough for the camera's own load to
    // drain it) before the blind fallback.  NEVER drive these pins low to
    // "discharge" the branch on V8 — with no series resistors that dumps the
    // camera's stored charge straight into the P4 pads.
    static constexpr uint8_t  RUNCAM_POWER_RETRIES    = 2;     // extra power-cycle attempts
    static constexpr uint32_t RUNCAM_RETRY_OFF_MS     = 3000;  // parked+unpowered between attempts

    // ### Pyro timing (pins in board header) ###
    // One shared arming FET feeds all four squib drivers. ARM is raised only
    // during a FIRE pulse — never latched in flight, and NOT raised to read
    // continuity. The exception is V5 (board_pins::PYRO_CONT_NEEDS_ARM), whose
    // continuity is the squib driver's own STATUS output and means nothing
    // with the driver unpowered: there the pad reads raise the arm (all four
    // lines, ganged) for PYRO_CONT_ARM_SETTLE_MS with every FIRE held LOW.
    // The #837 note below is about every other board.
    //
    // #837 item 7: this used to say ARM was also raised "for the PRELAUNCH
    // continuity check", and that PYRO_ARM_SETTLE_MS gated the CONT read.
    // Neither is true of any continuity path. pyroPrelaunchContTest() and the
    // PYRO_CONT_TEST handler are both bare gpio_get_level() reads of the CONT
    // pins — no ARM assertion, no settle. Continuity is sensed from the
    // always-on VPP divider, so what it actually depends on is the FLIGHT
    // BATTERY being present, not ARM: with no pack fitted every channel reads
    // a false CONT. That is the fail-deadly case, and the old comment pointed
    // away from it — someone debugging a bad reading would lengthen
    // PYRO_ARM_SETTLE_MS (no effect on continuity whatsoever) or add an ARM
    // assertion to the pad test, energising the shared squib rail on the pad
    // for no measurement benefit.
    //
    // E-matches commit in <10 ms; 200 ms is ignition margin. It does NOT
    // bound a shorted match: the fire loop runs straight from the pack with
    // nothing limiting current, ~60-115 A on 2S, past the channel FET's and
    // Q11's single-pulse IDM in well under 200 ms (#1553, layout review
    // 2026-09-29 D1). On a real pack U9 often limits a short itself to
    // 11-30 A, under the 30 A limit (Beetle V3 review 2026-12-01, item 1).
    // What bounds it is the OC's fault-current trip, which drops arm consent
    // on an INA230 reading of 30 A, or 18 A for 2 ms, or 11 A for 5 ms (the
    // last two stand down for an air-start or staging pulse; out_computer
    // pyro_fault_trip_policy.h, whose hold-off is pinned to this value and
    // PYRO_ARM_SETTLE_MS by test_pyro_fault_trip_policy), the Beetle V3's U9
    // desat latch (R151), and the per-channel fuse of #1554. Shortening the
    // pulse toward the all-fire time cuts the copper's fault energy in
    // proportion but not the first-millisecond peak.
    static constexpr uint32_t PYRO_FIRE_DURATION_MS    = 200;
    // Time between raising ARM and pulsing FIRE, giving the upstream arming
    // FET its turn-on settle margin. Consumed ONLY by the fire paths.
    static constexpr uint32_t PYRO_ARM_SETTLE_MS       = 10;
    // One group at a time (Beetle V3 review, design-review-2026-12-01, items
    // 1 and 21; pyro_sequence_policy.h): a recovery channel, or the ascent
    // channels met on one pass, which fire together. A group's ARM settle
    // starts no sooner than this after the last pulse ended (its FIRE low).
    // Longer than the out computer's 250 ms fault-trip hold-off, so a group
    // queued behind a shorted one finds consent back up; on the Beetle V3 it
    // also lets the U9 desat latch (R151) release before the next FIRE.
    // Settle + pulse + gap = 470 ms is the least time between two groups'
    // FIRE: two air-start pairs set closer fire that far apart. Pinned
    // against the out computer's kFcPulseGapMs by test_pyro_fault_trip_policy.
    static constexpr uint32_t PYRO_PULSE_GAP_MS        = 260;
    // V5 only (PYRO_CONT_NEEDS_ARM): how long the arm is up before a pad
    // continuity read, so the VN5E160's supply and its off-state open-load
    // diagnostic settle. 10 ms is what the V5-era firmware used (0908dc8c).
    // Consumed only by the continuity reads, never by a fire path.
    static constexpr uint32_t PYRO_CONT_ARM_SETTLE_MS  = 10;

    // ### Servo Controls (pins in board header) ###
    static constexpr int SERVO_BIAS_1 = 0;
    static constexpr int SERVO_BIAS_2 = 0;
    static constexpr int SERVO_BIAS_3 = 0;
    static constexpr int SERVO_BIAS_4 = 0;

    static constexpr int SERVO_HZ = 333;
    static constexpr int SERVO_MIN_US = 1000;
    static constexpr int SERVO_MAX_US = 2000;

    static constexpr float ROLL_RATE_SET_POINT = 0.0f;
    // #267 retune for the corrected fin-angle calibration.  The old command-kp
    // hid a fixed PHYSICAL roll authority: 6/14 flew 0.04 cmd-kp x3 scale, #170
    // flew 0.02 cmd-kp x6 scale -> both ~0.12 physical kp.  Now command ==
    // physical fin-deg (1:1), so KP=0.12 reproduces that flown authority, and it
    // sits in the SIL crisp-roll-null band.  KI dropped to a small seed: the
    // FLOWN ki was ~0, high ki winds up on transients, and the SIL roll plant
    // (Cl_p) isn't validated enough to pin it -> KI is a BENCH/FLIGHT-tune knob,
    // raise it if a steady roll persists.  (Prior #170 SIL tune: 0.02/0.03;
    // RP IV 2026-03-08: 0.04/0.001/0.0003.)  Runtime-overridable via NVS / app.
    static constexpr float KP = 0.12f;
    static constexpr float KI = 0.01f;
    static constexpr float KD = 0.0f;
    static constexpr float MIN_CMD = -20.0f;   // max commanded fin deflection (deg); app-tunable via PIDConfigData min/max
    static constexpr float MAX_CMD = 20.0f;
    // #267 servo fin-angle calibration: the physical fin deflection (deg) at
    // SERVO_MIN_US and SERVO_MAX_US.  The fin is bolted directly to the servo arm
    // (1:1), so the full 1000-2000us travel = +/-60 deg of fin.  Kept separate
    // from the command clamp above so a commanded fin angle maps to the pulse
    // that produces that *physical* deflection (was: ±cmd stretched over full
    // travel -> 6x over-deflection).
    static constexpr float FIN_MIN_DEG = -60.0f;
    static constexpr float FIN_MAX_DEG = 60.0f;
    // 1-pole LP filter cutoff on the PID D-term. The raw backward-difference
    // derivative amplifies sample-to-sample gyro noise (≈1 dps Δ / 2 ms =
    // 500 dps/s "rate") into visible servo flutter even when the rocket is
    // barely moving. Cutoff sits well above the 2.2 Hz crossover from the
    // flight tune so damping is preserved, but below the 100+ Hz noise
    // floor. 0 disables the filter (legacy behavior).
    static constexpr float D_FILTER_CUTOFF_HZ = 10.0f;

    // Integral-separation anti-windup threshold (deg/s). The roll-rate PID
    // integrator is frozen while |rate error| exceeds this, so a launch roll
    // transient can't wind it up. Runtime-overridable via NVS "iwind" / the
    // app. <=0 disables.
    //
    // 200, not the 40 #170 validated. Since TR_PID holds the I term in fin
    // degrees, a kick wound up mid-burn keeps its angle while the speed, and
    // so its torque, is still rising: with the gate off, a 900 dps kick at
    // T+0.45 s on the 67 mm F67 rang at 126 dps RMS, 58 with the gate at 200.
    // And the gate must sit above the error the loop runs before its
    // integrator has caught the trim, or the integrator never starts: 40 kept
    // it frozen for the whole 2026-07-05 flight (P-only error 20-70 dps).
    static constexpr float INTEGRAL_SEP_THRESHOLD_DPS = 200.0f;

    static constexpr bool USE_SERVO_CONTROL = true;
    static constexpr bool SERVO_WIGGLE_ON_BOOT = true;

    // Relax the servos (stop the PWM pulse train) whenever we're sitting on the
    // pad in READY/PRELAUNCH and after LANDED.  The digital PTK 7308 servos hold
    // position stiffly and draw ~150 mA each while a valid pulse train is
    // present; cutting the pulses lets them go limp so the pad/post-flight idle
    // draw collapses to the servos' quiescent current.  PWM (and full holding
    // torque) resumes automatically the instant control commands them at launch.
    // NOTE: only saves current if the servo actually relaxes on signal loss —
    // some digital servos latch their last position regardless.  The future
    // servo-power MOSFET is the guaranteed fix; this is the interim lever.
    static constexpr bool SERVO_RELAX_ON_PAD = true;

    // #345 follow-up: pad-trim wake window (ms).  With SERVO_RELAX_ON_PAD the
    // servos are relaxed every tick on the pad, so a live trim/servo-config
    // change would be invisible — setBias only updates offsets, and the next
    // idle() strips the pulse train.  When a servo-config command lands on the
    // pad we drive the servos to the freshly-trimmed centre and hold them
    // energised for this long so the fin visibly moves to the new trim; each
    // further change re-arms the window, and it relaxes again once the operator
    // stops adjusting.  Only spent while actively trimming on the bench.
    static constexpr uint32_t SERVO_PAD_TRIM_WAKE_MS = 6000;

    // #1768: once the eject has occurred the fins' pulses are cut at once and
    // the servo rail (SERVO_ACT) this long after.  The LEDC latches a duty
    // change at the next PWM period, so the pulse under way runs to its end;
    // 50 ms is two periods at the slowest servo rate (40 Hz), and no signal
    // line is high when the rail goes.  main.cpp static_asserts the bound.
    static constexpr uint32_t SERVO_RAIL_CUT_DELAY_MS = 50;

    // EKF pad heading: compass heading of board Z+ (deg, 0=North, 90=East).
    // #1578: only the seed — a calibrated magnetometer sets the heading on the
    // pad (see PAD_HEADING_SIGMA_DEG); without one it stays at this value.
    static constexpr float PAD_HEADING_DEG = 0.0f;
    // #1578: 1σ of the pad attitude seed.  Tilt comes from gravity (a single
    // accel sample, plus rail wobble).  The heading is a config constant that
    // nothing on the pad checks, so it is seeded as unknown enough for the
    // magnetometer to take over: on Rolly Polly V 2026-08-29 (mag calibrated
    // offline) 30° let the pad mag pull an 89° seed error to within 10° in
    // under 2 s, the same as 90° or 180° (6° as first measured, with the
    // IIS2MDC frame still mirrored — magTypeChipSign), while on the flights
    // without a usable magnetometer it moved the climb's horizontal error
    // least of the values tried (Eagle Claw 05-17: 164 m RMS -> 170, against
    // 234 at 180°).
    static constexpr float PAD_TILT_SIGMA_DEG    = 1.0f;
    static constexpr float PAD_HEADING_SIGMA_DEG = 30.0f;

    // The pad calibration (the gyro's zero-rate offset and the high-g
    // accelerometer's bias against the low-g: the app's "Gyro Calibration")
    // opened by the FC itself, once a boot, when the rocket has stood still
    // and near vertical in PRELAUNCH (auto_pad_cal_policy.h has the limits).
    // false: only the app opens it, as before.
    static constexpr bool AUTO_PAD_CAL = true;

    // Magnetic declination fallback (deg, EAST-positive) used until a good GPS
    // fix lets TR_GeoMag (WMM2025) compute the true value from lat/lon/date.
    // 0 = the EKF heading tracks MAGNETIC north until the WMM value is set.
    static constexpr float MAGNETIC_DECLINATION_DEG = 0.0f;

    // GNSS quality gates — layered rejection of bad fixes
    // Note: h_acc is uint8_t (max 255). Many receivers report 255 = "unknown".
    // Set thresholds to 0 to disable h_acc gating when receiver doesn't populate it.
    static constexpr uint8_t  GNSS_MIN_SATS        = 4;      // minimum satellite count
    static constexpr float    GNSS_MAX_HACC_M       = 0.0f;  // max h_acc for EKF update (0 = disable)
    static constexpr float    GNSS_MAX_HACC_INIT_M  = 0.0f;  // max h_acc for EKF init  (0 = disable)
    static constexpr float    GNSS_MAX_VEL_INIT_MPS = 2.0f;  // max velocity magnitude for EKF init
    static constexpr uint8_t  GNSS_MIN_SATS_INIT    = 5;     // minimum sats for EKF init (stricter)
    // #834 item 4: minimum pad fixes averaged into ref_alt_m before the GNSS
    // AGL backstop may authorise a main deploy. An under-converged pad datum
    // has been measured 132 m off — far past the gate's margin — so a short
    // pad dwell must disqualify the backstop rather than bias it.
    static constexpr uint32_t MAIN_DEPLOY_REF_MIN_FIXES = 300;
    // The same dwell from a receiver whose fix comes once a second (the GNSS
    // board's own fix): 300 at the ~10 Hz assumed when the floor was set are
    // 30 s of pad fixes, and its datum freezes at about 121 (pad_datum_floor.h).
    static constexpr uint32_t MAIN_DEPLOY_REF_MIN_FIXES_1HZ   = 30;
    static constexpr uint32_t MAIN_DEPLOY_REF_MIN_SPAN_MS_1HZ = 30000;

    // EKF scorecard health (#303): the filter counts as "converged" when its
    // worst-axis attitude and velocity covariance sit below these.  stabilizeP()
    // caps the diagonals at P_MAX_ATT=10 (~180° σ) and P_MAX_VEL=1e4 (~100 m/s σ),
    // so a diverged filter pins at the cap while isHealthy() (NaN-only) still reads
    // true — these bars catch that.  Tuned from a 34 s stationary bench run
    // (Data_Analysis/analyze_ekf_cov.py, replay through this same EKF): converged
    // worst-axis attitude settled to ~0.01–0.028 rad² (1σ ~6–9.5°) and velocity to
    // ~0.03–1.0 (m/s)² (1σ ~0.2–1 m/s).  Bars sit a few× above that — pass a
    // converged filter, flag one that hasn't converged or is pinned at the cap.
    static constexpr float    EKF_ATT_VAR_OK        = 0.1f;   // rad²,  worst attitude axis (~18° 1σ)
    static constexpr float    EKF_VEL_VAR_OK        = 4.0f;   // (m/s)², worst velocity axis (~2 m/s 1σ)

    // Task stacks the raw filter's start floor counts (#1772; main.cpp): the
    // flight task's (app_main, the first task after setup_fc) and the raw
    // filter's own ("Raw GNSS", startRawShadow). Each is one block of
    // internal RAM.
    static constexpr uint32_t FLIGHT_TASK_STACK_B = 16u * 1024u;
#if defined(TR_BOARD_M2) && TR_BOARD_M2
    // The Beetle's ESP32-S3 needs more: with 8 KB, a Beetle V3 with satellites
    // had 220 B never used (2026-12-30). The deepest path is the filter's
    // start (beginGnssRawAs, initClockFrom), about 8,050 B by the image's own
    // frames, an interrupt's included; the deepest one in flight
    // (jobDvFinish) is about 6,800 B. The 2 KB come from the GNSS task
    // (RAW_MEAS_STACK_B): the two together stay 14 KB, all that leaves the
    // flight task its block.
    static constexpr uint32_t RAW_FILTER_STACK_B  = 10u * 1024u;
#else
    static constexpr uint32_t RAW_FILTER_STACK_B  = 8192;
#endif

#if TR_RAW_NAV_P4
    // The mosaic-only image's one navigation filter, the raw-GNSS filter
    // (main.cpp startRawShadow; the plan's section 2, 2026-10-17), and the
    // SDR raw-nav image's and the PX1105R image's, the same settings (a
    // reboot's restore, the start's floor, the GNSS task's stack: the SDR's
    // decodes RTCM3 ephemerides into the same 128-entry store; the vote guard
    // logs only).
    //   RESTORE_*: a flight restored after a reboot starts this unsure on
    //     every axis. The boot asks the OC for a flight before the mosaic's
    //     bring-up and does not wait on the receiver when there is one (its
    //     GNSS poll task brings it up; main.cpp setup_fc), but an OC still
    //     booting after a brownout of both is
    //     asked again after it, so the snapshot can be up to 30 s old
    //     (kBeginTimeoutMs); GpsInsEKF's 5 m / 5 m/s / ~10 deg was sized for
    //     a sub-second reboot. The start's height is the barometer's
    //     (raw_nav_policy.h). Proposals, tuned on replay.
    //   HEADING_GATE: what of the attitude GNSS reaches in flight
    //     (RawGnssShadow::HeadingGate): 1, the whole attitude from launch, as
    //     the Beetle flies. 2 (the heading only until the apogee call) is the
    //     user's to choose; TR_BENCH_HEADING_GATE_FULL overrides either on a
    //     bench image.
    //   INTERNAL_FLOOR: the filter does not start unless the largest internal
    //     block is at least this after its objects are allocated: its two
    //     tasks' stacks (14 KB) and the flight task's 16 KB come out of what
    //     is left, and G6 wants 40 KB free with the flight task running.
    //     That is the ESP32-P4's (the V10 and V9 boards). The Beetle V2's
    //     ESP32-S3 (#1772) has far less internal RAM, in several heaps, so its
    //     largest block says little: it probes instead (RAW_INTERNAL_PROBE,
    //     RawNavPolicy::roomForFlightTask). With blocks the size of the
    //     filter's two stacks taken, the flight task's stack must still find
    //     one block (RAW_INTERNAL_SLACK_B over), with RAW_INTERNAL_MARGIN_B
    //     more free beside it. That margin is a stand-in: the Beetle V1 flew
    //     with about 21 KB free once its flight task ran (its 2026-10-22 image:
    //     37,852 B left after its filter's 8 KB and 4 KB stacks), but a Beetle
    //     V2 has never booted. Its first boot's "[RAWGNSS] memory:" line gives
    //     both numbers; set the margin from them.
    //   The flight safeguards (the Doppler change check, the heading share,
    //     the turning body's Doppler allowance and the spinning body's
    //     settings) are not here: they are set in one place,
    //     gnss_raw::applyMosaicFlightSafeguards
    //     (TR_RawGnssShadow/ReceiverProfileApply.h), which tools/raw_replay's
    //     --receiver mosaic calls too.
    static constexpr double   RAW_RESTORE_POS_SIGMA_M   = 100.0;
    static constexpr double   RAW_RESTORE_VEL_SIGMA_MPS = 20.0;
    static constexpr double   RAW_RESTORE_ATT_SIGMA_DEG = 15.0;
    static constexpr uint8_t  RAW_HEADING_GATE          = 1;
#if defined(TR_BOARD_M2) && TR_BOARD_M2
    // the GNSS task, the PX100 alone (no SBF, no RTCM3): about 2,600 B by the
    // image's frames, 2,440 B seen on a Beetle V3 (2026-12-30)
    static constexpr uint32_t RAW_MEAS_STACK_B          = 4096;
#else
    static constexpr uint32_t RAW_MEAS_STACK_B          = 6144;   // the GNSS task: SBF decoding, a 128-entry store
#endif
    // the Beetle V2's probe (RAW_INTERNAL_PROBE); compiled everywhere, read only there
    static constexpr uint32_t RAW_INTERNAL_SLACK_B      = 1024;          // the tasks' control blocks, alignment
    static constexpr uint32_t RAW_INTERNAL_MARGIN_B     = 8u * 1024u;    // a stand-in: the first Beetle V2 sets it
#if defined(TR_BOARD_M2) && TR_BOARD_M2
    static constexpr bool     RAW_INTERNAL_PROBE        = true;
    static constexpr uint32_t RAW_INTERNAL_FLOOR_B      = 0;             // not used: it probes
#else
    static constexpr bool     RAW_INTERNAL_PROBE        = false;
    static constexpr uint32_t RAW_INTERNAL_FLOOR_B      = 56u * 1024u;
    // The floor leaves the flight task its block once the filter's two
    // stacks are out of the largest one, and 16 KB over.
    static_assert(RAW_INTERNAL_FLOOR_B >= RAW_FILTER_STACK_B + RAW_MEAS_STACK_B + FLIGHT_TASK_STACK_B + 16u * 1024u,
                  "the raw filter's start floor must leave the flight task's stack and a margin (#1772)");
#endif
    // The raw vote guard (raw_vote_guard.h) only logs on this image: it still
    // judges the filter against the barometer's climb rate and says when it
    // would have withheld the filter's apogee votes (console, FCS bit 1), but
    // the votes are cast. The user's apogee bar (2026-10-17): the call within
    // 2 s of the true apogee, never above 20 m/s of climb. Without the guard
    // the grid's worst early call from a GNSS fault was 1.2 s early at 12 m/s;
    // with it, a lagging static port tripped it on a good filter and the call
    // came up to 2.4 s late.
    static constexpr bool     RAW_VOTE_GUARD_ACTS       = false;
#endif

    // #1190 EKF shock gate: a SATURATED gyro or accelerometer axis is not a
    // measurement, so the filter holds its attitude through it.  The
    // 2026-08-29 nose burst (gyro to 4492 dps against ±4000) put a 38° step
    // into the logged pitch that lasted to apogee.  Saturation is the ONLY
    // criterion, per SENSOR axis (the chip sits at 45° to the thrust axis, so a
    // body-frame magnitude runs √2 above any axis): these computers fly other
    // rockets, and a value inside the sensor's range is a measurement whatever
    // this airframe can or cannot do.
    //   GYRO_RAIL_FRAC:  a gyro axis at or beyond this fraction of the nominal
    //     full scale, the board header's (0.95 × 4000 = 3800 dps; the Beetle
    //     V2's 1.0, 4000 dps; the ST digital rail is 4587).
    //   ACCEL_RAIL_FRAC: a high-g accelerometer axis at or beyond this fraction
    //     of its full scale (0.95 × 256 = 243 g).  The low-g channel's rail is
    //     handled by the channel switch, not here.
    //   SETTLE_MS: hold after the LAST trip.  Bridges the gaps between the rail
    //     samples inside one burst (22.5 ms was the longest on 2026-08-29) and
    //     the ring-down after the last one (~11 ms there).
    static constexpr float    EKF_SHOCK_GYRO_RAIL_FRAC  = board_pins::GYRO_RAIL_FRAC;
    static constexpr float    EKF_SHOCK_ACCEL_RAIL_FRAC = 0.95f;
    static constexpr uint32_t EKF_SHOCK_SETTLE_MS       = 50u;

    // Barometer spike rejection (#450: rate-aware).  A sample is rejected only
    // if BOTH hold between it and the previous sample the EKF gate consumed:
    //   |delta|        > BARO_SPIKE_THRESH_M   (absolute deadband), AND
    //   |delta| / dt   > BARO_SPIKE_RATE_MPS   (apparent rate over the ACTUAL
    //                                           pair spacing from timestamps)
    // Real subsonic flight through any legitimate sampling gap stays far below
    // the rate limit (a 66 ms gap at 100 m/s is 6.6 m but only 100 m/s), while
    // glitches — an in-band SPI-corrupted sample or an ejection-charge pressure
    // transient at the ~2 ms ODR — show km/s-scale apparent rates.
    static constexpr float BARO_SPIKE_THRESH_M  = 5.0f;
    static constexpr float BARO_SPIKE_RATE_MPS  = 500.0f;

    // Barometer fusion throttle: minimum spacing between baro samples ACCEPTED
    // into the EKF measurement update (0 disables).  Fusing at the full
    // ~487 Hz ODR buys nothing — altitude dynamics are slow against the sample
    // rate — but each fusion pays the EKF's 15x15 covariance update.  When
    // #450 restored every-sample fusion, per-tick EKF cost tripled
    // (554 -> ~1650 us) and the flight loop fell ~960 -> ~715/s.  20 ms
    // (50 Hz) keeps altitude aiding far above its information rate while
    // making the covariance cost negligible.  Spike/freshness tracking in
    // BaroGatePolicy still inspects every sample; only fusion is rate-limited.
    static constexpr uint32_t BARO_FUSE_MIN_INTERVAL_US = 20000u;

    // Transonic barometer lockout: shock waves near Mach 1 cause large static
    // pressure errors (the "transonic jump").  Lock out baro updates when EKF
    // speed estimate exceeds LOCK_ON and keep them locked until speed drops
    // below LOCK_OFF (hysteresis prevents chatter at the boundary).
    // Set BARO_MACH_LOCKOUT_ON to 0 to disable.
    static constexpr float BARO_MACH_LOCKOUT_ON  = 260.0f;  // m/s (~Mach 0.76)
    static constexpr float BARO_MACH_LOCKOUT_OFF = 240.0f;  // m/s (~Mach 0.70)

    // The apogee vote by sensor (owner's design, 2026-11-19; InertialVertical,
    // TR_KinematicChecks::InertialVote).  The voters are the barometer, GNSS,
    // the accelerometer and the gyro; the navigation filter, which fuses GNSS
    // and the barometer, casts no vote.  The accelerometer votes with its own
    // vertical velocity, the gyro with its own pitch, and pitch only below the
    // barometer's range (in thin air nothing keeps the nose on its path).
    // With one sensor left it calls apogee alone past a 15 m/s descent.
    // False restores the vote by filter (velocity and pitch from the filter).
    static constexpr bool  APOGEE_VOTE_BY_SENSOR = true;
    // Solidly in the atmosphere, for the pitch voter: below the barometer's
    // 25 kPa floor (ISA 10,363 m).  By the barometer while it reads; with no
    // fresh reading, by the IMU's height over the pad's pressure altitude.
    static constexpr float PITCH_VOTE_CEILING_MSL_M = 10363.0f;

    // EKF decimation: run EKF predict+update every Nth flight-loop iteration.
    // Navigation at 400–600 Hz is more than sufficient for rocket flight.
    // Setting this to 2 halves EKF compute load; the sensor read/log path
    // still runs every iteration so no IMU samples are lost.
    static constexpr uint8_t EKF_DECIMATION = 2;

    // Cascaded angle control: outer loop P-gain. Tuned to 2.0 via SIL (#170) —
    // 4.0 gave too narrow a deceleration band (rate_cap/kp_angle) so the
    // angle-hold rang; 2.0 returns to target cleanly within the controlled
    // window. Runtime-overridable via NVS "kpang" / the app.
    static constexpr float KP_ANGLE = 2.0f;
    static constexpr bool USE_ANGLE_CONTROL = false;  // default; overridden at runtime via app

    // Cascaded angle control: cap on outer-loop rate command (deg/s).
    // Prevents a large wrapped angle error from demanding rates the inner
    // loop / actuators cannot deliver, and keeps the inner-loop setpoint
    // sane during spin-recovery so the controller doesn't whipsaw direction.
    // Runtime-overridable via NVS key "rcap".
    static constexpr float KP_ANGLE_RATE_CAP_DPS = 60.0f;

    // Roll control activation delay after launch (ms).  Keeps fins neutral
    // for this many ms after launch detection before engaging any roll control.
    static constexpr uint16_t ROLL_CONTROL_DELAY_MS = 0;  // default; overridden at runtime via app

    // Roll control activation SPEED gate (m/s).  Fins stay neutral until the
    // EKF speed first reaches this value, ANDed with ROLL_CONTROL_DELAY_MS —
    // both gates must open before roll control or flight stabilization engages.  0
    // disables the gate (time-delay-only behaviour).
    //
    // Why a speed gate and not just a longer delay: fin authority scales with
    // V^2, so the useful trigger is a speed, and the time it takes to reach it
    // changes with motor, mass and rail exit.  On the 54 mm roll-control
    // flight of 2026-08-29 (delay 0 ms) the loop engaged at 7 m/s, saturated
    // the fin command at the +/-20 deg limit for 34% of the first half second
    // while the fins could not answer, and the vehicle departed to 904 deg/s
    // of roll at T+0.50 s before authority arrived around 40-55 m/s.  A gate
    // in the 25-30 m/s band (T+0.24 to T+0.31 s on that flight, and the same
    // band as GAIN_SCHEDULE_V_MIN below) holds the fins neutral through the
    // no-authority window instead.
    //
    // Default 0 so an un-configured vehicle keeps its existing behaviour;
    // set per-rocket from the app.  Runtime-overridable via NVS key "rmspd".
    static constexpr float ROLL_CONTROL_MIN_SPEED_MPS = 0.0f;
    // Upper bound accepted from the app, m/s.  Rejects a garbled frame rather
    // than latching a gate that can never open.
    static constexpr float ROLL_CONTROL_MIN_SPEED_MAX_MPS = 300.0f;
    // If the speed gate has not opened this long after launch, say so once in
    // the log.  Purely diagnostic — it does NOT open the gate.  A gate that
    // never opens leaves the fins neutral for the flight, which is the safe
    // failure: burnout, apogee and every pyro channel are detected outside the
    // servo branch and are unaffected.
    static constexpr uint32_t ROLL_CONTROL_SPEED_GATE_WARN_MS = 5000;

    // Gain scheduling — V_ref is the speed where base gains apply.
    // Gains scale as (V_ref/V)², capped at 3.0. At low speed, gains
    // increase to compensate for reduced aerodynamic effectiveness.
    static constexpr bool  GAIN_SCHEDULE_ENABLED = true;
    static constexpr float GAIN_SCHEDULE_V_REF = 50.0f;
    static constexpr float GAIN_SCHEDULE_V_MIN = 25.0f;

    // ### Flight stabilization (Proportional Navigation — coast only) ###
    // Textbook 3D PN (Yanushevsky Ch.2, eq 1.11 / 2.23)
    // Master enable (default off; overridden at runtime via NVS "guid_en")
    static constexpr bool FLIGHT_STABILIZATION_ENABLED = false;
    // PN navigation constant (dimensionless, 3-5 typical)
    static constexpr float PN_NAV_GAIN = 5.0f;
    // Max lateral acceleration command (m/s^2)
    static constexpr float PN_MAX_ACCEL_MPS2 = 20.0f;
    // Target altitude above pad (m) — set above expected apogee
    static constexpr float PN_TARGET_ALT_M = 600.0f;
    // Outer-loop angle P gains (pitch and yaw)
    static constexpr float PN_KP_PITCH_ANGLE = 4.0f;
    static constexpr float PN_KP_YAW_ANGLE = 4.0f;
    // Pitch/yaw inner-loop rate PID gains (start same as roll)
    static constexpr float PN_PITCH_KP = 0.04f;
    static constexpr float PN_PITCH_KI = 0.001f;
    static constexpr float PN_PITCH_KD = 0.0003f;
    static constexpr float PN_YAW_KP = 0.04f;
    static constexpr float PN_YAW_KI = 0.001f;
    static constexpr float PN_YAW_KD = 0.0003f;
    // Max individual fin deflection in guided mode (deg)
    static constexpr float PN_MAX_FIN_DEG = 15.0f;
    // Tilt-limit safety gate: if the off-vertical angle of the nose (from EKF
    // attitude) exceeds the phase limit, flight stabilization is LATCHED off and the
    // vehicle falls back to roll-only for the rest of the flight. Flight stabilization has
    // little authority once badly tilted (lateral accel ∝ q ∝ V², collapsing
    // in coast) and a heading-error could push the wrong way, so a hard tilt
    // ceiling is a safety floor. Boost limit is tighter (a vertical boost
    // should stay near-vertical); coast allows more before giving up.
    // These are the factory defaults: the app sets both (cmd 65's
    // FlightStabilizationTiltLimitData tail, NVS "gtlb"/"gtlc").  The FC refuses
    // anything outside (0, FLIGHT_STABILIZATION_TILT_LIMIT_MAX_DEG] and keeps the limit
    // it had — past 60 deg a lateral command is mostly along the flight path
    // and the latch has stopped being a safety floor.
    static constexpr float FLIGHT_STABILIZATION_TILT_LIMIT_BOOST_DEG = 15.0f;
    static constexpr float FLIGHT_STABILIZATION_TILT_LIMIT_COAST_DEG = 20.0f;
    static constexpr float FLIGHT_STABILIZATION_TILT_LIMIT_MAX_DEG   = 60.0f;
    // Fin→servo layout (cruciform mix shared by roll / ground-test / flight stabilization).
    // FIN_AZIMUTH_n_DEG = ring-POSITION azimuth of servo n's fin (0 = top slot,
    // 90 = right, … looking from the rear — what the app's ring GUI shows).
    // The mixer maps position→tangential force (a fin's lift is perpendicular
    // to its radial arm): deflection_n = sign_n·(pitch·sin(az_n) −
    // yaw·cos(az_n)) + roll — so with the "+" defaults the right/left pair
    // carries pitch (elevators) and the top/bottom pair carries yaw (rudders).
    // Bit n of FIN_REVERSE_MASK negates servo n's pitch/yaw (tilt) response;
    // FIN_ROLL_REVERSE_MASK bit n independently negates its roll response.
    static constexpr float   FIN_AZIMUTH_0_DEG = 0.0f;
    static constexpr float   FIN_AZIMUTH_1_DEG = 90.0f;
    static constexpr float   FIN_AZIMUTH_2_DEG = 180.0f;
    static constexpr float   FIN_AZIMUTH_3_DEG = 270.0f;
    static constexpr uint8_t FIN_REVERSE_MASK      = 0;
    static constexpr uint8_t FIN_ROLL_REVERSE_MASK = 0;
    // Minimum airspeed for flight stabilization (below this, fins have no authority)
    static constexpr float PN_MIN_SPEED_MPS = 15.0f;
    // Delay after burnout before engaging flight stabilization (ms)
    static constexpr uint16_t PN_COAST_DELAY_MS = 0;
    // Guided-mode accel(m/s^2) -> fin(deg) scale (coast path; was an inline literal)
    static constexpr float PN_ACCEL_TO_FIN_DEG = 4.0f;
    // The additions to the guided fin command (rate_tilt_policy.h,
    // tab_pulse_policy.h), all OFF from the factory: the app sets them per
    // rocket (cmd 65's FlightStabilizationRateTiltData tail, NVS
    // "gfs"/"grd"/"gbt"/"gpl").
    static constexpr float PN_GAIN_FALL_SPEED_MPS    = 0.0f;  // accel-to-fin and the tilt hold fall with 1/q above this, m/s
    static constexpr float PN_RATE_DAMP_DEG_PER_RPS  = 0.0f;  // fin deg per rad/s at 35 m/s
    static constexpr float PN_BOOST_TILT_DEG_PER_RAD = 0.0f;  // fin deg per rad of lean, motor burning
    static constexpr float PN_FIN_PULSE_DEG          = 0.0f;  // measuring pulses in the coast, deg
    // Target mode + point (ENU m rel. pad). OVERHEAD (0) = directly over pad (E=N=0).
    static constexpr uint8_t PN_TARGET_MODE = 0;  // GUIDE_TARGET_OVERHEAD
    static constexpr float   PN_TARGET_E_M  = 0.0f;
    static constexpr float   PN_TARGET_N_M  = 0.0f;

    // --- Flight stabilization law selection (#534) ---------------------------------
    // Which law the FC configures at boot.  GUIDE_LAW_PN (0) preserves every
    // flight flown to date; GUIDE_LAW_STATION_KEEP (1) is the PD regulator
    // from #335 (no 1/range singularity, degrades gracefully).  Overridden at
    // runtime by NVS "glw" and by the app's FlightStabilizationConfigData push, so this
    // is only the factory default.  FLIPPING THIS TO 1 IS A ONE-LINE CHANGE
    // AND IS DELIBERATELY DEFERRED to #534's acceptance sim A/B — do not flip
    // it until the sim run says station-keep beats PN on this airframe.
    static constexpr uint8_t FLIGHT_STABILIZATION_LAW_DEFAULT = 0;  // GUIDE_LAW_PN

    // Station-keep PD gains: a_lat = -kp*offset - kd*vel (ENU horizontal).
    // Seeded from the 6-DOF sim's flight stabilization scenario, NOT from the library
    // constructor (which is 0.5 / 1.5) and NOT from the closed_loop_sim
    // dataclass defaults (0.5 / 1.0) — the scenario is the only one of the
    // three that has actually been flown in the sim:
    //   tinkerrocket-sim/src/tinkerrocket_sim/simulation/scenarios.py:164-165
    //     pn_kp_pos=0.8, pn_kd_vel=1.5
    // Damping check at these values: wn = sqrt(kp) = 0.89 rad/s,
    // zeta = kd / (2*sqrt(kp)) = 0.84 — slightly under critical, ~7 s natural
    // period, which is long compared to a ~15 s coast.  PROVISIONAL: final
    // gains are pending the #534 acceptance sim A/B (PN vs station-keep on the
    // same scenario); keep these in lockstep with scenarios.py and with
    // RocketProfile.swift's pnKpPos/pnKdVel defaults.
    static constexpr float PN_KP_POS_PER_S2 = 0.8f;
    static constexpr float PN_KD_VEL_PER_S  = 1.5f;

    // Max horizontal aim-point radius from the pad (m), station-keep only.
    // The FC owns magnitude policy — TR_FlightStabilization.h explicitly refuses to
    // range-limit the aim point because a silent library clamp would make the
    // FLOWN target disagree with the uploaded and logged one.
    //
    // Why 100 m: the PD term alone saturates long before that.  At
    // kp = 0.8 /s^2 an offset of 25 m commands 0.8*25 = 20 m/s^2, i.e. the
    // ENTIRE PN_MAX_ACCEL_MPS2 budget, and this airframe cannot deliver even
    // that — the 67 mm fin tabs give near-negligible pitch/yaw authority on a
    // G80 (surface size is the lever, not stability margin).  Past ~25 m the
    // law is a saturated open-loop lean, so the limit is not a control bound
    // but a SANITY bound: 4x the saturation radius leaves ample room for a
    // real Drift-Cast (#435) wind offset (a ~600 m apogee flight drifts tens
    // of metres) while making a unit error, a garbage float, or a latitude
    // accidentally sent as metres impossible to fly.
    // REJECT, never clamp — see the handler.
    static constexpr float FLIGHT_STABILIZATION_MAX_AIM_RADIUS_M = 100.0f;

    // ### Burnout Detection ###
    // How long body-X accel must stay negative to latch burnout_detected, in
    // milliseconds (PassHold.h). It used to be 50 loop_fc() passes (#568), 50 ms
    // at the loop's design rate of 1 kHz but 120 ms at the 420 a second of a
    // Beetle V3 in a simulated flight. 50 ms of sustained deceleration is long
    // enough to filter vibration / sensor noise / wind gusts that briefly
    // drop body_ax below zero during boost, short enough to catch real
    // motor cutoff within one PN coast delay tick. See issue #197.
    static constexpr uint32_t BURNOUT_NEG_HOLD_MS = 50;

    // ### Deployment Detection ###
    // Tunables for tr::deploymentDetectStep (TR_KinematicChecks/
    // DeploymentDetector.h) — see that header for what each path measures and
    // where it fails.  Holds are in milliseconds, same convention as
    // BURNOUT_NEG_HOLD_MS above and LANDING_IMPACT_HOLD_MS in
    // TR_KinematicChecks: the loop steps the detector once per pass, however
    // many passes a second it makes (PassHold.h).
    //
    // FAST path — the ejection charge's two coincident signatures.
    // 8 g: post-burnout coast decel is ~1-2 g on the motors we fly and never
    // exceeds ~12 g even in a descent tumble (the LANDING_IMPACT_G rationale),
    // while an ejection charge and canopy snap read tens of g. accel_norm
    // switches to the high-g channel near low-g saturation, so the shock is
    // measured, not clipped.
    static constexpr float    DEPLOY_SHOCK_G          = 8.0f;
    static constexpr float    DEPLOY_SHOCK_MS2        = DEPLOY_SHOCK_G * 9.80665f;
    static constexpr uint32_t DEPLOY_SHOCK_HOLD_MS    = 3;      // and two passes at least (kShockMinPasses)
    // 3 m between consecutive BMP585 samples (500 Hz, ~0.1-0.3 m RMS noise).
    // Real motion moves indicated altitude ~0.2 m per sample even at 100 m/s,
    // so this is ~10 sigma of noise and an order of magnitude past flight.
    static constexpr float    DEPLOY_BARO_STEP_M      = 3.0f;
    // Shock and baro step must both be this recent. Wide enough to also catch
    // the case where the FC sees the pressure spike at the charge but the
    // acceleration only at canopy inflation a fraction of a second later.
    static constexpr uint32_t DEPLOY_COINCIDENCE_MS   = 250;
    //
    // SLOW path — descent-rate collapse (the canopy signature).
    // Arm above 18 m/s, confirm sustained below 10 m/s. Drogue descent runs
    // 25-30 m/s and a main 5-7 m/s, so the gap is wide; the 200 ms dwell
    // rejects the momentary rate wobble at inflation. It arms only once the
    // FC has called apogee (#1896): the baro rate's dip at burnout armed it
    // in the coast on two 05-17 flights.
    static constexpr float    DEPLOY_BALLISTIC_MPS    = 18.0f;
    static constexpr float    DEPLOY_CANOPY_MPS       = 10.0f;
    static constexpr uint32_t DEPLOY_CANOPY_HOLD_MS   = 200;
    //
    // No detection this soon after launch, on top of the burnout gate. Covers
    // a short-burn motor whose burnout latches while the airframe is still in
    // the high-vibration part of the flight.
    static constexpr uint32_t DEPLOY_LAUNCH_LOCKOUT_MS = 1000;
    //
    // #1733: before apogee the detector watches only once the coast is quiet:
    // under 2 g for 100 ms, latched (tr::deploymentWatching).  A hard
    // supersonic coast's drag (16 g at burnout on a Mach 1.7 boost) and the
    // static port's noise at that dynamic pressure otherwise meet both fast
    // features at burnout.  The coasts we fly are ~1-2 g, so this opens about
    // 100 ms after burnout on them.
    static constexpr float    DEPLOY_COAST_QUIET_G     = 2.0f;
    static constexpr float    DEPLOY_COAST_QUIET_MS2   = DEPLOY_COAST_QUIET_G * 9.80665f;
    static constexpr uint32_t DEPLOY_COAST_QUIET_HOLD_MS = 100;

    // ### Ground Test ###
    // Attitude-hold gain: virtual accel command per unit tilt (m/s² per rad)
    // Higher = more aggressive correction.  Only affects direction test on ground.
    static constexpr float GROUND_TEST_TILT_GAIN = 10.0f;
    // Accel-to-fin gain used on the ground (same as flight accel_to_fin_deg)
    static constexpr float GROUND_TEST_ACCEL_TO_FIN = 4.0f;
    // Roll-rate deadband (dps) for the ground-test roll PID input.
    // On the bench there is no aerodynamic damping, so the PID will react
    // to IMU noise with fin commands, the servo motion vibrates the board,
    // the gyro sees more noise, and a positive-feedback limit cycle can
    // drive the output to the ±MAX_CMD clamp even with the rocket still.
    // Zeroing the rate below this threshold breaks the feedback loop.
    // Stationary gyro noise is ~0.1 dps; any real roll you care about is
    // many tens of dps — 2 dps is well clear of noise and far below signal.
    static constexpr float GROUND_TEST_ROLL_RATE_DEADBAND_DPS = 2.0f;

    // ### Indicators (pins in board header) ###
    static constexpr uint16_t BLUE_LED_FLASH_MS = 40;
    // #2157: dark time between the two flashes of a waiting-for-launch beat
    // (heartbeat_policy.h).
    static constexpr uint16_t BLUE_LED_GAP_MS = 160;
    static constexpr uint32_t HEARTBEAT_INTERVAL_MS = 1000;
    // #1188: blue-LED half period of the "self-powered, nothing restored"
    // boot cue (boot_cue_policy.h). 250 ms is a 2 Hz square wave, which reads
    // as a blink where the heartbeat's 40 ms blip once a second reads as a tick.
    static constexpr uint32_t BOOT_CUE_BLINK_HALF_MS = 250;

    // ### I2C Parameters (command/config channel only; pins in board header) ###
    static constexpr uint8_t ESP_I2C_ADR = 0x42;
    static constexpr uint32_t ESP_I2C_FREQ_HZ = 400'000; // Reduced — only commands now
    static constexpr uint16_t I2S_TX_QUEUE_LEN = 512;    // Must handle ~2160 frames/sec burst rate
    // #402: after sending I2C_TX_RESYNC the FC suspends ALL I2C polling for
    // this window so the OC can reset its slave device at guaranteed bus-idle
    // (a reset racing an in-flight read destroys it — #279).  Sized to cover
    // the OC's observed loop-stall worst cases (#398, ~1.2 s) with margin; the
    // detector re-sends every 8 further failures if the OC lagged past it.
    static constexpr uint32_t I2C_RESYNC_GRACE_MS = 2000;

    // ### I2S Parameters (high-frequency telemetry FC→OC; pins in board
    //     header) ###
    // I2S bandwidth = sample_rate * 4 bytes (16-bit stereo).  The rate is the
    // shared I2S_LINK_SAMPLE_RATE_HZ (RocketComputerTypes.h, 88200 = 352.8
    // KB/s), which the OC reads too, so the two ends cannot disagree.  The
    // budget is computed, per board at its top IMU rate, by
    // tests_cpp/test_i2s_link_budget.cpp — not written here, where it went
    // stale twice.  Update the OC before the FC: an OC set for this rate reads
    // an older FC's slower clock, but an older OC cannot read this one.
    // Spelled out because this header is included without
    // RocketComputerTypes.h; main.cpp static_asserts the two equal.
    static constexpr uint32_t I2S_SAMPLE_RATE = 88200;
 
    // ### Execution Cores ###

    // Sensor (IMU, GNSS, and power) receiver
    static constexpr uint8_t SENSOR_CORE = 0;

};

#endif // CONFIG_H
