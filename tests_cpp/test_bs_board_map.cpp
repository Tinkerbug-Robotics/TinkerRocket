#include <gtest/gtest.h>

#include "bs_storage_policy.h"
#include "config.h"
#include <TR_INA230_Cal.h>   // the CAL the Tinker-Base V2's constants program

// #835 items 1, 2 and 4 — board_v3.h described hardware that is not on the
// board. Netlist-verified against hardware/legacy/base-station (rev V6, electrically
// identical to the base-station-v5.0.0 fab tag on every pin that matters).
//
// Each of the three was a claim no test could contradict, because nothing
// asserted the headers against anything. This file is compiled once per board
// (TR_BS_BOARD=1/2/3/4/5) so a claim has to survive being stated on every board.
// Board 4 is the Tinker-Base (tag tinker-base-v1.0.0) and board 5 its V2
// (hardware/tinker-base), both netlist-verified.
//
// The V2 map is deliberately NOT asserted against the netlist: the bench unit
// is a real board that predates the repo's hardware import (which starts at
// V5), so every pin it names is an unconnected pad on the tracked schematic.
// Its numbers are bench-verified, not netlist-verified — do not "fix" them.

#if TR_BS_BOARD == 3

// Item 1. The only flash is U1, the boot NOR on the S3's DEDICATED SPI0 pins.
// GPIO4/5/6/7 are unconnected pads. Claiming a NAND made
// bs_storage_policy::demoted() report a demotion on every boot and log
// "**** STORAGE DEMOTED ****" for hardware working exactly as designed.
TEST(BsBoardMapV3, HasNoExternalNandOrSdSlot) {
    EXPECT_FALSE(config::HAS_EXT_NAND);
    EXPECT_FALSE(config::HAS_EXT_NOR);
    EXPECT_FALSE(config::HAS_SDMMC);
    EXPECT_EQ(config::FLASH_SCK, -1);
    EXPECT_EQ(config::FLASH_MOSI, -1);
    EXPECT_EQ(config::FLASH_CS, -1);
    EXPECT_EQ(config::FLASH_MISO, -1);
}

// The consequence, stated directly: with no NAND declared, SPIFFS is the
// intended backing and not a demotion.
TEST(BsBoardMapV3, SpiffsIsNotADemotionOnThisBoard) {
    EXPECT_FALSE(bs_storage_policy::demoted(config::HAS_EXT_NAND, /*on_spiffs=*/true))
        << "SPIFFS is where this board is supposed to log";
}

// Item 2. The MAX17303 was deleted in 15da738, two weeks before the fab tag,
// and replaced by DW01A + FS8205A. The cell is read through a divider instead.
TEST(BsBoardMapV3, HasNoFuelGaugeAndReadsADivider) {
    EXPECT_FALSE(config::HAS_FUEL_GAUGE);
    EXPECT_FALSE(config::EXPECT_MAX17303);
    EXPECT_EQ(config::BATT_VSENSE_GPIO, 1);          // net Volt_Read, ADC1_CH0
    EXPECT_FLOAT_EQ(config::BATT_VSENSE_DIVIDER, 2.0f);  // R44 1M / R46 1M
}

// The attenuation and the divider are one decision, not two: a full 4.2 V cell
// divides to 2.1 V, which is outside the ~1.75 V calibrated range at 6 dB. The
// cali curve is per-attenuation, so a mismatch mis-scales every read silently.
TEST(BsBoardMapV3, AttenuationCoversAFullCell) {
    const float full_cell_v = 4.2f;
    const float at_pin_v = full_cell_v / config::BATT_VSENSE_DIVIDER;
    EXPECT_NEAR(at_pin_v, 2.1f, 1e-4);
    EXPECT_EQ(config::BATT_VSENSE_ATTEN_DB, 12)
        << at_pin_v << " V at the pin does not fit 6 dB's ~1.75 V range";
}

// #714. The flight pack on J4 is read on two dividers: PosADC, the whole 2S
// pack (R40 1 M / R42 180 k since hardware PR #728), and MidADC, the top of
// cell 1 (R50 100 k / R51 100 k). Netlist: external_charger.kicad_sch.
TEST(BsBoardMapV3, ReadsTheFlightPackOnTwoDividers) {
    EXPECT_TRUE(config::HAS_PACK_CHARGER);
    EXPECT_EQ(config::PACK_VSENSE_GPIO, 8);                  // PosADC, ADC1_CH7
    EXPECT_NEAR(config::PACK_VSENSE_DIVIDER, 1180.0f / 180.0f, 1e-4);
    EXPECT_EQ(config::PACK_MID_VSENSE_GPIO, 9);              // MidADC, ADC1_CH8
    EXPECT_FLOAT_EQ(config::PACK_MID_VSENSE_DIVIDER, 2.0f);
}

// The two attenuations differ on purpose. A full 8.4 V pack puts 1.281 V on
// PosADC, inside 6 dB's ~1.75 V calibrated range; a full 4.2 V cell puts
// 2.1 V on MidADC, outside it — so the mid tap runs at 12 dB, and each
// channel needs its own adc_cali handle because the curve is per-attenuation.
TEST(BsBoardMapV3, PackAttenuationsMatchTheirDividers) {
    const float pos_at_pin = 8.4f / config::PACK_VSENSE_DIVIDER;
    EXPECT_NEAR(pos_at_pin, 1.281f, 1e-3);
    EXPECT_LT(pos_at_pin, 1.75f);
    EXPECT_EQ(config::PACK_VSENSE_ATTEN_DB, 6);
    const float mid_at_pin = 4.2f / config::PACK_MID_VSENSE_DIVIDER;
    EXPECT_NEAR(mid_at_pin, 2.1f, 1e-4);
    EXPECT_GT(mid_at_pin, 1.75f) << "would fit 6 dB, and then it should use it";
    EXPECT_EQ(config::PACK_MID_VSENSE_ATTEN_DB, 12);
}

// Item 4. LoRa_EN = GPIO21 -> R18 1k -> TPS61023 EN, R17 100k to +3V3.
TEST(BsBoardMapV3, HasTheDaughterboardPowerGate) {
    EXPECT_EQ(config::LORA_ACT_PIN, 21);
}

// The crossed UART link. Confirmed on BOTH ends of the cable, and the header
// warns against "fixing" it — pin numbers are the only unambiguous reference.
TEST(BsBoardMapV3, UartPinsMatchTheConnector) {
    EXPECT_EQ(config::LORA_UART_TX_PIN, 35);   // -> J6.4
    EXPECT_EQ(config::LORA_UART_RX_PIN, 36);   // <- J6.3
}

#elif TR_BS_BOARD == 4  // the Tinker-Base

// The radio is the on-board E220-900MM22S, driven directly over SPI — the path
// V1/V2 take — not the V3 daughterboard link. Pin for pin these are the nets
// on U3 in hardware/tinker-base, and the GPIOs the lora-daughterboard's own
// ESP32-S3 uses for the same module (projects/radio_board/main/config.h).
TEST(BsBoardMapV4, DrivesTheOnBoardRadioOverSpi) {
    EXPECT_FALSE(config::USE_UART_RADIO_MODEM);
    EXPECT_EQ(config::LORA_SPI_SCK, 17);    // L_SCK
    EXPECT_EQ(config::LORA_SPI_MISO, 33);   // L_MISO
    EXPECT_EQ(config::LORA_SPI_MOSI, 21);   // L_MOSI
    EXPECT_EQ(config::LORA_CS_PIN, 18);     // L_CS
    EXPECT_EQ(config::LORA_DIO1_PIN, 2);    // L_DI01
    EXPECT_EQ(config::LORA_RST_PIN, 38);    // L_RST
    EXPECT_EQ(config::LORA_BUSY_PIN, 34);   // L_BUSY
    EXPECT_EQ(config::LORA_RXEN_PIN, 35);   // L_RXEN
}

// TXEN is looped to the radio's own DIO2 on the module side and DIO3 is
// unconnected (the module has its own crystal), so the MCU drives neither.
// There is no daughterboard link and no power gate to drive either.
TEST(BsBoardMapV4, HasNoDaughterboardLinkOrMcuDrivenTxSwitch) {
    EXPECT_EQ(config::LORA_DIO2_PIN, -1);
    EXPECT_EQ(config::LORA_DIO3_PIN, -1);
    EXPECT_EQ(config::LORA_UART_TX_PIN, -1);
    EXPECT_EQ(config::LORA_UART_RX_PIN, -1);
    EXPECT_EQ(config::LORA_ACT_PIN, -1);
}

// No radio signal may sit on an S3 strapping pin (0, 3, 45, 46), the USB pair
// (19, 20) or the SPI0/1 pins the boot NOR and the in-package PSRAM use
// (26-32), and no two may share a pin.
TEST(BsBoardMapV4, RadioPinsAreDistinctAndOffReservedPins) {
    const int pins[] = {config::LORA_SPI_SCK, config::LORA_SPI_MISO, config::LORA_SPI_MOSI,
                        config::LORA_CS_PIN, config::LORA_DIO1_PIN, config::LORA_RST_PIN,
                        config::LORA_BUSY_PIN, config::LORA_RXEN_PIN};
    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
        const int p = pins[i];
        EXPECT_NE(p, 0);  EXPECT_NE(p, 3);  EXPECT_NE(p, 45); EXPECT_NE(p, 46);
        EXPECT_NE(p, 19); EXPECT_NE(p, 20);
        EXPECT_FALSE(p >= 26 && p <= 32) << "GPIO" << p << " is an SPI0/1 flash/PSRAM pin";
        for (size_t j = i + 1; j < sizeof(pins) / sizeof(pins[0]); ++j)
            EXPECT_NE(p, pins[j]) << "two radio signals on GPIO" << p;
    }
}

// Storage as on V3: the only flash is U1, the boot NOR; GPIO4-7 are
// unconnected pads, so SPIFFS is the intended backing, not a demotion.
TEST(BsBoardMapV4, LogsToSpiffsOnTheBootNor) {
    EXPECT_FALSE(config::HAS_EXT_NAND);
    EXPECT_FALSE(config::HAS_EXT_NOR);
    EXPECT_FALSE(config::HAS_PRIMARY_STORAGE);
    EXPECT_FALSE(config::HAS_SDMMC);
    EXPECT_EQ(config::FLASH_CS, -1);
    EXPECT_FALSE(bs_storage_policy::demoted(config::HAS_EXT_NAND, /*on_spiffs=*/true));
}

// No I2C device on the netlist at all: no gauge (DW01A + FS8205A protect the
// cell, as on V3) and no pack charger. main.cpp skips the bus on -1 pins.
TEST(BsBoardMapV4, HasNoI2cBusGaugeOrPackCharger) {
    EXPECT_EQ(config::I2C_SDA_PIN, -1);
    EXPECT_EQ(config::I2C_SCL_PIN, -1);
    EXPECT_FALSE(config::HAS_FUEL_GAUGE);
    EXPECT_FALSE(config::EXPECT_MAX17303);
    EXPECT_FALSE(config::HAS_PACK_CHARGER);
    EXPECT_EQ(config::PACK_VSENSE_GPIO, -1);
    EXPECT_EQ(config::PACK_MID_VSENSE_GPIO, -1);
}

// The cell divider is V3's, net for net: V_SWITCH -> R44 1M -> Volt_Read ->
// R46 1M -> GND on GPIO1, read at 12 dB because a full cell gives 2.1 V.
TEST(BsBoardMapV4, ReadsTheCellOnV3sDivider) {
    EXPECT_EQ(config::BATT_VSENSE_GPIO, 1);
    EXPECT_FLOAT_EQ(config::BATT_VSENSE_DIVIDER, 2.0f);
    EXPECT_EQ(config::BATT_VSENSE_ATTEN_DB, 12);
    EXPECT_FALSE(config::HAS_CELL_INA230);
}

#elif TR_BS_BOARD == 5  // the Tinker-Base V2

// Netlist-verified 2026-11-26 against hardware/tinker-base, U3 diffed pad by
// pad against tag tinker-base-v1.0.0: every radio net is where V1 had it.
TEST(BsBoardMapV5, RadioIsV1sPinForPin) {
    EXPECT_FALSE(config::USE_UART_RADIO_MODEM);
    EXPECT_EQ(config::LORA_SPI_SCK, 17);    // L_SCK
    EXPECT_EQ(config::LORA_SPI_MISO, 33);   // L_MISO
    EXPECT_EQ(config::LORA_SPI_MOSI, 21);   // L_MOSI
    EXPECT_EQ(config::LORA_CS_PIN, 18);     // L_CS
    EXPECT_EQ(config::LORA_DIO1_PIN, 2);    // L_DI01
    EXPECT_EQ(config::LORA_RST_PIN, 38);    // L_RST
    EXPECT_EQ(config::LORA_BUSY_PIN, 34);   // L_BUSY
    EXPECT_EQ(config::LORA_RXEN_PIN, 35);   // L_RXEN
    EXPECT_EQ(config::LORA_DIO2_PIN, -1);
    EXPECT_EQ(config::LORA_DIO3_PIN, -1);
    EXPECT_EQ(config::LORA_UART_TX_PIN, -1);
    EXPECT_EQ(config::LORA_UART_RX_PIN, -1);
    EXPECT_EQ(config::LORA_ACT_PIN, -1);
}

// The new bus: I2C_SCL on GPIO10 (U3 pad 15), I2C_SDA on GPIO12 (pad 17).
TEST(BsBoardMapV5, I2cIsOnGpio12And10) {
    EXPECT_EQ(config::I2C_SDA_PIN, 12);
    EXPECT_EQ(config::I2C_SCL_PIN, 10);
}

// Every signal the MCU drives or reads, on distinct pins, none on an S3
// strapping pin (0, 3, 45, 46), the USB pair (19, 20) or the SPI0/1 pins the
// in-package flash and PSRAM use (26-32).
TEST(BsBoardMapV5, SignalsAreDistinctAndOffReservedPins) {
    const int pins[] = {config::LORA_SPI_SCK, config::LORA_SPI_MISO, config::LORA_SPI_MOSI,
                        config::LORA_CS_PIN, config::LORA_DIO1_PIN, config::LORA_RST_PIN,
                        config::LORA_BUSY_PIN, config::LORA_RXEN_PIN,
                        config::I2C_SDA_PIN, config::I2C_SCL_PIN,
                        config::FLASH_SCK, config::FLASH_MOSI, config::FLASH_CS, config::FLASH_MISO,
                        config::BATT_VSENSE_GPIO};
    const size_t n = sizeof(pins) / sizeof(pins[0]);
    for (size_t i = 0; i < n; ++i) {
        const int p = pins[i];
        EXPECT_NE(p, 0);  EXPECT_NE(p, 3);  EXPECT_NE(p, 45); EXPECT_NE(p, 46);
        EXPECT_NE(p, 19); EXPECT_NE(p, 20);
        EXPECT_FALSE(p >= 26 && p <= 32) << "GPIO" << p << " is an SPI0/1 flash/PSRAM pin";
        for (size_t j = i + 1; j < n; ++j)
            EXPECT_NE(p, pins[j]) << "two signals on GPIO" << p;
    }
}

// U23 is a NOR on GPIO4-7, not a NAND: it is mounted by the NOR path, and the
// NAND path (which would probe it and fail) must not run on it.
TEST(BsBoardMapV5, LogsToTheNorOnGpio4To7) {
    EXPECT_TRUE(config::HAS_EXT_NOR);
    EXPECT_FALSE(config::HAS_EXT_NAND);
    EXPECT_FALSE(config::HAS_SDMMC);
    EXPECT_EQ(config::FLASH_SCK, 4);    // M_SCK
    EXPECT_EQ(config::FLASH_MOSI, 5);   // M_MOSI
    EXPECT_EQ(config::FLASH_CS, 6);     // M_FLASH_CS
    EXPECT_EQ(config::FLASH_MISO, 7);   // M_MISO
    EXPECT_EQ(config::NOR_EXPECTED_BYTES, 16u * 1024 * 1024);   // GD25Q128E
}

// With the NOR fitted, landing on the 1.94 MB internal spiffs is a demotion,
// and the storage frame must say so (BSS_FLAG_FALLBACK).
TEST(BsBoardMapV5, SpiffsIsADemotionOnThisBoard) {
    EXPECT_TRUE(config::HAS_PRIMARY_STORAGE);
    EXPECT_TRUE(bs_storage_policy::demoted(config::HAS_PRIMARY_STORAGE, /*on_spiffs=*/true));
    EXPECT_FALSE(bs_storage_policy::demoted(config::HAS_PRIMARY_STORAGE, /*on_spiffs=*/false));
}

// The WIP poll before esp_flash must outlast the longest erase the
// wear-levelling layer can leave running: a 4 KB sector, 400 ms worst case on
// the GD25Q128E. The NOR clocks are whole MHz (esp_flash's unit).
TEST(BsBoardMapV5, NorBringUpCoversASectorErase) {
    EXPECT_GE(config::NOR_READY_TIMEOUT_MS, 400u);
    EXPECT_EQ(config::NOR_CLOCK_HZ % 1000000, 0u);
    EXPECT_EQ(config::NOR_CLOCK_FALLBACK_HZ % 1000000, 0u);
    EXPECT_LT(config::NOR_CLOCK_FALLBACK_HZ, config::NOR_CLOCK_HZ);
}

// The bus carries the INA230 and nothing else: no gauge, no pack charger.
TEST(BsBoardMapV5, HasTheCellIna230AndNoGauge) {
    EXPECT_TRUE(config::HAS_CELL_INA230);
    EXPECT_EQ(config::CELL_INA230_ADDR, 0x40);              // A0 = A1 = GND
    EXPECT_FLOAT_EQ(config::CELL_INA230_SHUNT_OHM, 0.020f); // R62 20 mOhm
    EXPECT_FALSE(config::HAS_FUEL_GAUGE);
    EXPECT_FALSE(config::EXPECT_MAX17303);
    EXPECT_FALSE(config::HAS_PACK_CHARGER);
    EXPECT_EQ(config::PACK_VSENSE_GPIO, -1);
    EXPECT_EQ(config::PACK_MID_VSENSE_GPIO, -1);
}

// The current LSB is the shunt ADC's own step, 2.5 uV / 20 mOhm = 0.125 mA,
// so CAL is exactly 2048 (in range, no clamp) and the CURRENT register's full
// span is the shunt's +/-81.92 mV, +/-4.096 A.
TEST(BsBoardMapV5, Ina230CalIsExactAndInRange) {
    uint16_t cal = 0;
    ASSERT_TRUE(tr_ina230::computeCalibration(config::CELL_INA230_SHUNT_OHM,
                                              config::CELL_INA230_CURRENT_LSB_A, cal));
    EXPECT_EQ(cal, 2048u);
    EXPECT_LE(cal, 0x7FFFu);
    EXPECT_NEAR(2.5e-6 / config::CELL_INA230_SHUNT_OHM, config::CELL_INA230_CURRENT_LSB_A, 1e-9);
    EXPECT_NEAR(32767 * config::CELL_INA230_CURRENT_LSB_A, 0.08192 / config::CELL_INA230_SHUNT_OHM, 0.001);
    EXPECT_NEAR(0.08192 / config::CELL_INA230_SHUNT_OHM, 4.096, 1e-3);
    // Headroom over the most the cell carries: the BQ21040's 450 mA charge,
    // or the base station's draw, well under 1 A.
    EXPECT_GT(0.08192 / config::CELL_INA230_SHUNT_OHM, 1.0);
}

// No divider since 2026-12-02: R44, R46 and C30 are off the board and GPIO1
// (pad 6) is a no-connect, so the firmware must not read it. The INA230 is
// the cell's only source.
TEST(BsBoardMapV5, HasNoCellDividerTheIna230ReadsTheCell) {
    EXPECT_EQ(config::BATT_VSENSE_GPIO, -1);
    EXPECT_TRUE(config::HAS_CELL_INA230);
    EXPECT_FALSE(config::HAS_FUEL_GAUGE);
}

#else  // V1 / V2 — gauged boards

// The flag must be present and true on every gauged board, or the shared ADC
// path in updateBattery() would start reporting a voltage from a pin that is
// not connected to a divider.
TEST(BsBoardMapGauged, DeclaresAFuelGauge) {
    EXPECT_TRUE(config::HAS_FUEL_GAUGE);
    EXPECT_EQ(config::BATT_VSENSE_GPIO, -1) << "no divider on a gauged board";
    EXPECT_FALSE(config::HAS_CELL_INA230);
}

// #714: no charger jack on the gauged boards, so no pack dividers — the
// shared initSenseAdc() skips a -1 and updatePackSense() never runs.
TEST(BsBoardMapGauged, HasNoFlightPackDividers) {
    EXPECT_FALSE(config::HAS_PACK_CHARGER);
    EXPECT_EQ(config::PACK_VSENSE_GPIO, -1);
    EXPECT_EQ(config::PACK_MID_VSENSE_GPIO, -1);
}

#endif

// The NAND and NOR paths share SPI3_HOST, the GPIO4-7 pin names, the
// /extflash mount point and the bring-up latches, so a board has one or the
// other; and "primary storage" is exactly the three kinds there are.
TEST(BsBoardMapAll, AtMostOneExternalFlashKind) {
    EXPECT_FALSE(config::HAS_EXT_NAND && config::HAS_EXT_NOR);
    EXPECT_EQ(config::HAS_PRIMARY_STORAGE,
              config::HAS_EXT_NAND || config::HAS_EXT_NOR || config::HAS_SDMMC);
    if (config::HAS_EXT_NOR) {
        EXPECT_GE(config::FLASH_SCK, 0);
        EXPECT_GE(config::FLASH_MOSI, 0);
        EXPECT_GE(config::FLASH_MISO, 0);
        EXPECT_GE(config::FLASH_CS, 0);
    }
}

// The INA230 runs on the gauge-less path in updateBattery() and is probed in
// place of the gauges, so a board may have one or the other, and an INA230
// needs a bus to sit on.
TEST(BsBoardMapAll, CellIna230OnlyOnAGaugelessBoardWithABus) {
    if (config::HAS_CELL_INA230) {
        EXPECT_FALSE(config::HAS_FUEL_GAUGE);
        EXPECT_GE(config::I2C_SDA_PIN, 0);
        EXPECT_GE(config::I2C_SCL_PIN, 0);
    }
}

// True on every board: the two must agree, or main.cpp's `if constexpr`
// selects a path the hardware cannot serve. A gauge-less board needs a
// divider or the cell INA230 (the Tinker-Base V2 has only the INA230).
TEST(BsBoardMapAll, GaugeFlagAndDividerAreConsistent) {
    if (config::HAS_FUEL_GAUGE) {
        EXPECT_EQ(config::BATT_VSENSE_GPIO, -1);
    } else {
        EXPECT_TRUE(config::BATT_VSENSE_GPIO >= 0 || config::HAS_CELL_INA230)
            << "no gauge, no divider AND no INA230 would leave the battery unreadable";
    }
}
