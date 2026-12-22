#pragma once

#include <array>

// The order of a commanded power-off (cmd 8, executePowerOff() in main.cpp),
// and the pads it drives low once the switched rail is down. Both follow from
// one board fact, NAND_ON_SWITCHED_RAIL in the board header: does the rail
// PWR_PIN drops also feed the flight-log NAND?
//
//   false — every Mantis and the legacy boards. The NAND is on the always-on
//     +3V3, so dropping the rail cannot hurt a write in progress. The rail goes
//     first on purpose: the flight computer, which is the log's data source, is
//     then off, and the time the log takes to close doubles as discharge time
//     for its rail.
//
//   true — the Tinker-Beetle. U11 (the NAND) and U16 (the radio) are both on
//     V_MCU_SWTCH with the flight computer, so dropping the rail first cuts the
//     NAND's power with up to 512 KB of log still in PSRAM and perhaps a page
//     half programmed. The log is closed first. The flight computer stays on
//     while it closes; quiesceStorageForRestart() shuts its data out before it
//     waits, so the log still ends.
//
// Pure so both rules are host-tested against every board's own constants
// (test_power_off_policy, test_oc_board_map). main.cpp owns the pins.

namespace PowerOffPolicy {

enum class Step : unsigned char
{
    CloseLog,   // quiesceStorageForRestart(): drain the ring, close the flight, park the bus
    DropRail,   // PWR_PIN (and the GPS rail where it is separate) LOW
};

constexpr std::array<Step, 2> steps(bool nand_on_switched_rail)
{
    return nand_on_switched_rail ? std::array<Step, 2>{Step::CloseLog, Step::DropRail}
                                 : std::array<Step, 2>{Step::DropRail, Step::CloseLog};
}

// The out computer's outputs into parts that have just lost their supply, in
// the order they are driven low. A high output would feed the dead part through
// its input protection (#9). -1 = not on this board; the caller skips it.
//
// LORA_ACT_PIN is first: on a daughterboard radio it is the rail's own enable.
// NAND_CS is in the list only where the NAND has lost its supply. Everywhere
// else U11 is still powered, and a low chip select would address a live part.
// The pins such parts drive toward us are not here: they are left high-Z.
template <typename Board>
constexpr std::array<int, 8> drivenLowPins()
{
    return {Board::LORA_ACT_PIN,       // U29 EN -> LoRa daughterboard rail
            Board::LORA_UART_TX_PIN,   // OC -> J5 daughterboard
            Board::LORA_SPI_SCK,       // an SPI radio (V5/V7, and the Beetle, on the NAND's bus)
            Board::LORA_SPI_MOSI,
            Board::LORA_CS_PIN,
            Board::LORA_RST_PIN,
            Board::LORA_RXEN_PIN,
            Board::NAND_ON_SWITCHED_RAIL ? Board::NAND_CS : -1};
}

}   // namespace PowerOffPolicy
