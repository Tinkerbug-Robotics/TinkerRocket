#pragma once

#include <stdint.h>

// V7 (current flight PCB) pin map + board topology for the flight computer
// (ESP32-P4). Selected when TR_BOARD_V8=0 (the default) — see config.h (#411).
//
// ONLY pins and part-presence flags live here (values verbatim from the
// pre-#411 config.h). Logic, rates, gains, and protocol constants stay in
// config.h and must not fork per board revision.
struct board_pins
{
    // ### Sensor SPI bus ###
    static constexpr uint8_t SPI_SCK = 9;
    static constexpr uint8_t SPI_SDO = 10;
    static constexpr uint8_t SPI_SDI = 8;

    // ### GNSS serial ###
    // Schematic-labeled wiring. The driver auto-detects the RX/TX swap on
    // boards where the labeling is reversed via a fast 9600-baud activity
    // probe at boot.
    static constexpr uint8_t GNSS_RX = 3;
    static constexpr uint8_t GNSS_TX = 4;
    static constexpr int8_t GNSS_RESET_N = -1;
    static constexpr int8_t GNSS_SAFEBOOT_N = -1;

    // ### Sensor CS / bus pins ###
    // Pin 13 is shared between MMC5983MA_CS and IIS2MDC_SDA — only one of
    // the two mag parts is populated on any given V7 board (boot auto-detect
    // probes IIS2MDC over I2C first, falls back to MMC5983MA over SPI).
    static constexpr int MMC5983MA_CS = 13;
    static constexpr uint8_t BMP585_CS = 6;
    static constexpr uint8_t ISM6HG256_CS = 7;
    static constexpr uint8_t IIS2MDC_SDA = 13;
    static constexpr uint8_t IIS2MDC_SCL = 20;
    // IIS2MDC -> board rotation (deg, CCW about +Z) on its normalized frame
    // (magTypeChipSign).  The V8/V9 value, kept as it always was here; the
    // placement on a V7 that carries one has never been checked.
    static constexpr float MAG_ROT_Z_DEG_IIS2MDC = 90.0f;

    // --- IMU and MMC5983MA placement (sensor -> board frame) ---
    // A reading is multiplied by AXIS_SIGN, chip axis by chip axis, as it is
    // read (SensorCollector::configureAxisSigns), and the converter then turns
    // it ROT_Z_DEG, CCW about +Z. Every sign is +1 on a board whose parts sit
    // on the front, so what is logged is what the chip read; only a part on
    // the back has one (board_m2.h). These were config.h's, one pair for
    // every board, until the Beetle V2 moved its IMU and magnetometer to the
    // back.
    // The MMC5983MA is the fallback when no IIS2MDC answers.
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
    static constexpr bool USE_MMC5983MA = true;
    static constexpr bool USE_GNSS = true;
    static constexpr bool USE_ISM6HG256 = true;
    // #1485: FIFO capture is proven on the mini first; this board keeps
    // one read per DRDY edge until it has been benched on the FIFO path.
    static constexpr bool ISM6_FIFO_CAPTURE = false;
    // When USE_MMC5983MA is true, the magnetometer slot first probes for an
    // IIS2MDC over I2C; if not detected, the MMC5983MA SPI path runs.
    static constexpr bool USE_IIS2MDC = true;

    // ### Sensor interrupt pins ###
    static constexpr uint8_t ISM6HG256_INT = 21;
    static constexpr uint8_t BMP585_INT = 11;
    static constexpr int MMC5983MA_INT = 12;
    static constexpr uint8_t IIS2MDC_INT = 12;  // shared with MMC5983MA_INT

    // ### Camera (RunCam wiring bench-confirmed, #234/#251) ###
    // Direction in camera-side terms: GPIO31 listens to the camera's TX pad,
    // GPIO30 drives its RX pad. (The V7 schematic isn't in-repo; V8+ names
    // these nets FC-perspective — Camera_RX on 31, Camera_TX on 30, the
    // reverse of the GNSS convention — see the note in board_v8.h.)
    // GoPro shutter = the line the FC drives (camera's input pad), pulled to
    // ground for a short press. Same pad as RUNCAM_TX_PIN — one mode owns it
    // at a time. No separate GoPro power pin: power is the CAM_ACT gate below.
    // V7 series resistance is unverified (the V7 schematic isn't in-repo);
    // assume none, as on V8.
    static constexpr int8_t CAM_SHUTTER_PIN = 30;  // GoPro shutter (net Camera_TX)
    static constexpr int8_t RUNCAM_RX_PIN = 31;    // FC receives (camera's TX pad)
    static constexpr int8_t RUNCAM_TX_PIN = 30;    // FC transmits (camera's RX pad)
    static constexpr int8_t RUNCAM_PWR_PIN = 32;   // camera power gate (CAM_ACT)

    // ### Pyro channels ###
    // One shared arming FET feeds all four squib drivers. ALL output-pad
    // init MUST go through safePyroOutputInit (see main.cpp) — never
    // gpio_reset_pin on a FIRE/ARM pad.
    static constexpr uint8_t PYRO_ARM_PIN   = 14;
    static constexpr uint8_t PYRO1_CONT_PIN = 15;
    static constexpr uint8_t PYRO1_FIRE_PIN = 16;
    static constexpr uint8_t PYRO2_CONT_PIN = 18;
    static constexpr uint8_t PYRO2_FIRE_PIN = 19;
    static constexpr uint8_t PYRO3_CONT_PIN = 38;
    static constexpr uint8_t PYRO3_FIRE_PIN = 34;
    static constexpr uint8_t PYRO4_CONT_PIN = 51;
    static constexpr uint8_t PYRO4_FIRE_PIN = 50;
    // One arm for all four channels: no further arm lines (V5's per-channel
    // arms ride PYRO_ARM_GANG_PINS). Continuity reads with the arm down, and
    // LOW means a load is present (#264).
    static constexpr int8_t PYRO_ARM_GANG_PINS[3] = {-1, -1, -1};
    static constexpr int  PYRO_CONT_CLOSED_LEVEL = 0;
    static constexpr bool PYRO_CONT_NEEDS_ARM    = false;

    // ### Fin servos ###
    static constexpr uint8_t SERVO_PIN_1 = 43;
    static constexpr uint8_t SERVO_PIN_2 = 44;
    static constexpr uint8_t SERVO_PIN_3 = 45;
    static constexpr uint8_t SERVO_PIN_4 = 46;

    // ### Indicators ###
    // GPIO53 (piezo) is left undriven: piezo firmware removed.
    static constexpr uint8_t RED_LED_PIN = 2;
    static constexpr uint8_t BLUE_LED_PIN = 29;

    // No hold-up supercap sense on this board (#1409).
    static constexpr int   SCAP_ADC_PIN       = -1;
    static constexpr float SCAP_DIVIDER_RATIO = 1.0f;   // unused with no pin

    // ### I2C command/config channel to the OutComputer ###
    static constexpr uint8_t ESP_SDA_PIN = 41;
    static constexpr uint8_t ESP_SCL_PIN = 42;

    // ### I2S high-frequency telemetry to the OutComputer ###
    static constexpr int I2S_BCLK_PIN  = 27;
    static constexpr int I2S_WS_PIN    = 28;
    static constexpr int I2S_DOUT_PIN  = 23;
    static constexpr int I2S_FSYNC_PIN = 17;

    // ### Power gates (-1 = rail not FC-switched) ###
    // The GNSS rail is the out computer's (its GPIO33, GPS_ACT). The servo
    // rail is ours: SERVO_ACT (GPIO22) -> R67 (1k) -> Q9, a low-side switch on
    // the servo return J7.8, with R68 (10k) holding it off. Left at -1 until
    // 2026-10-19, so a V7 never powered its servos; found by checking this
    // header against a netlist export of the archived V7 schematic, which
    // agrees with every other pin here. Driven high at boot, as on V8-V10.
    static constexpr int GPS_ACT_PIN = -1;
    static constexpr int SERVO_ACT_PIN = 22;   // SERVO_ACT -> Q9 (servo return)
    // #1768: Q9 switches the servo return (low side): the rail is never cut in
    // flight, or the servos' ground would float above signal lines held low.
    static constexpr bool SERVO_ACT_SWITCHES_SUPPLY = false;

    // ### Power latch (V9+ only; -1 = the FC cannot hold its own rail) ###
    static constexpr int PWR_HOLD_PIN = -1;
};
