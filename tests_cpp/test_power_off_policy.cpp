// The order of a commanded power-off, and the pads driven low after it, on each
// board's own config.h (built once per board, tests_cpp/CMakeLists.txt).
//
// The Tinker-Beetle's NAND is on the rail the power-off drops (U11.8 =
// V_MCU_SWTCH), so its flight log closes before the rail goes. Every other
// board's NAND is on the always-on +3V3 and keeps the order it had, the rail
// first, and the same pads low: those rows are the point as much as the
// Beetle's.
//
// Two more per-board facts are pinned here because they came with this change
// and must stay the Beetle's alone: the LoRa receive enable, and refusing fire tests
// on a high pack.

#include <gtest/gtest.h>
#include <SPI.h>       // host shim: SPI_MODE0, which the OC config.h names
#include "config.h"    // the SHIPPED constants for this board (TR_BOARD_* from CMake)
#include "power_off_policy.h"

#include <algorithm>
#include <array>
#include <vector>

using PowerOffPolicy::drivenLowPins;
using PowerOffPolicy::Step;
using PowerOffPolicy::steps;

namespace {
// The pads really driven, in order: what the loop in executePowerOff() does.
std::vector<int> driven()
{
    std::vector<int> v;
    for (int p : drivenLowPins<config>())
        if (p >= 0) v.push_back(p);
    return v;
}

// The list as it was before the Beetle's two pads joined it.
std::vector<int> drivenBefore()
{
    std::vector<int> v;
    for (int p : {config::LORA_ACT_PIN, config::LORA_UART_TX_PIN, config::LORA_SPI_SCK,
                  config::LORA_SPI_MOSI, config::LORA_CS_PIN, config::LORA_RST_PIN})
        if (p >= 0) v.push_back(p);
    return v;
}
}  // namespace

TEST(PowerOffPolicy, TheLogClosesFirstOnlyWhereTheNandLosesItsSupply) {
    EXPECT_EQ(steps(true), (std::array<Step, 2>{Step::CloseLog, Step::DropRail}));
    EXPECT_EQ(steps(false), (std::array<Step, 2>{Step::DropRail, Step::CloseLog}));
}

TEST(PowerOffPolicy, BothStepsAlwaysRun) {
    for (bool switched : {false, true})
    {
        const auto s = steps(switched);
        EXPECT_NE(s[0], s[1]) << switched;
    }
}

TEST(PowerOffBoard, NoPadIsDrivenTwice) {
    std::vector<int> v = driven();
    std::sort(v.begin(), v.end());
    EXPECT_EQ(std::adjacent_find(v.begin(), v.end()), v.end());
}

TEST(PowerOffBoard, NoPadADeadPartDrivesIsForcedLow) {
    // MISO, BUSY and DIO1 are the radio's and the NAND's outputs.
    for (int p : driven())
    {
        EXPECT_NE(p, config::SPI_MISO);
        EXPECT_NE(p, config::LORA_SPI_MISO);
        EXPECT_NE(p, config::LORA_BUSY_PIN);
        EXPECT_NE(p, config::LORA_DIO1_PIN);
    }
}

#if TR_BOARD_M2

TEST(PowerOffBoard, TheBeetleClosesItsLogAndThenDropsTheRail) {
    EXPECT_TRUE(config::NAND_ON_SWITCHED_RAIL);
    EXPECT_EQ(steps(config::NAND_ON_SWITCHED_RAIL)[0], Step::CloseLog);
}

TEST(PowerOffBoard, TheBeetleDrivesBothPartsOnTheDeadRailLow) {
    // U11 and U16 on V_MCU_SWTCH: M_SCK, M_MOSI, L_CS, L_RST, L_RXEN, M_FLASH_CS.
    EXPECT_EQ(driven(), (std::vector<int>{37, 38, 47, 18, 42, 36}));
}

TEST(PowerOffBoard, TheBeetleDrivesItsReceiveEnableAndRefusesAHighPack) {
    EXPECT_EQ(config::LORA_RXEN_PIN, 42);
    EXPECT_TRUE(config::OVERVOLTAGE_REFUSES_FIRE_TEST);
}

#else

TEST(PowerOffBoard, EveryOtherBoardKeepsItsOrderAndItsPads) {
    EXPECT_FALSE(config::NAND_ON_SWITCHED_RAIL);
    EXPECT_EQ(steps(config::NAND_ON_SWITCHED_RAIL)[0], Step::DropRail);
    EXPECT_EQ(driven(), drivenBefore());
    for (int p : driven()) EXPECT_NE(p, config::NAND_CS) << "U11 is still powered";
}

TEST(PowerOffBoard, NoOtherBoardDrivesAReceiveEnableOrRefusesAHighPack) {
    EXPECT_EQ(config::LORA_RXEN_PIN, -1);
    EXPECT_FALSE(config::OVERVOLTAGE_REFUSES_FIRE_TEST);
}

#endif
