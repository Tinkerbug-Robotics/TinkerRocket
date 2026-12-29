/**
 * fake_llcc68.h — the far end of the SPI bus and pins that EspHal drives, so a
 *                 host test can run the real TR_LoRa_Comms.cpp over the real
 *                 vendored RadioLib and look at what the chip was left with.
 *
 * It models the few commands that decide the transmitter's settings, from the
 * Semtech LLCC68 data sheet (rev 1.1, Dec 2024):
 *
 *   NRST low        every register back to its reset value (Table 12-1: the
 *                   over-current register 0x08E7 reads 0x18, 60 mA)
 *   SetPaConfig     loads the PA size, and loads 0x08E7 with 0x38, 140 mA, the
 *                   chip's own choice for its amplifier (section 5.1: "the
 *                   default value is re-configured automatically each time")
 *   SetModulationParams  keeps the four bytes; can be told to refuse one
 *   SetTx           records the settings the frame went out with
 *   the rest        accepted, with an "all fine" status
 *
 * It is not a radio: nothing is sent or received, no timing, and no model of
 * what a current limit does to the output power. That needs the bench
 * (docs/plans/2157-lora-tx-power-bench.md).
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

class FakeLlcc68
{
public:
    static constexpr uint16_t REG_VERSION = 0x0320;
    static constexpr uint16_t REG_OCP     = 0x08E7;
    static constexpr uint8_t  OCP_RESET   = 0x18;   // 60 mA, Table 12-1
    static constexpr uint8_t  OCP_CHIP    = 0x38;   // 140 mA, section 5.1

    /// SetModulationParams for LoRa, as the chip gets it (section 13.4.5).
    struct Modulation
    {
        uint8_t sf;
        uint8_t bw;     // 0x04 = 125 kHz, 0x05 = 250, 0x06 = 500
        uint8_t cr;
        uint8_t ldro;   // the low data rate mode, 0 or 1
    };

    /// What one SetTx went out with.
    struct Tx
    {
        uint8_t ocp;
        uint8_t duty_cycle;
        uint8_t hp_max;
        int8_t  power;
        Modulation mod;
    };

    static FakeLlcc68& instance()
    {
        static FakeLlcc68 chip;
        return chip;
    }

    /// A new board. `version` is the string the chip gives RadioLib: the E220
    /// modules here answer "SX1261", which makes LLCC68::begin() run the whole
    /// SX126x::begin() a second time.
    void powerUp(int rst_pin, const char* version)
    {
        *this = FakeLlcc68{};
        rst_pin_ = rst_pin;
        version_ = version;
        reset();
    }

    void setLevel(int pin, int level)
    {
        if (pin == rst_pin_ && level == 0) reset();
    }

    /// Full-duplex SPI, one chip-select's worth.
    void transfer(const uint8_t* tx, uint8_t* rx, size_t len)
    {
        std::vector<uint8_t> in(tx, tx + len);   // tx and rx may be one buffer
        if (rx != nullptr) std::memset(rx, 0, len);
        if (rx != nullptr && len > 1) rx[1] = STATUS_OK;

        const uint8_t op = in[0];
        if (op == 0x0D && len > 3)                    // WriteRegister
        {
            const uint16_t addr = (uint16_t)((in[1] << 8) | in[2]);
            for (size_t i = 3; i < len; i++) regs_[(uint16_t)(addr + i - 3)] = in[i];
        }
        else if (op == 0x1D && len > 4 && rx != nullptr)   // ReadRegister
        {
            const uint16_t addr = (uint16_t)((in[1] << 8) | in[2]);
            for (size_t i = 4; i < len; i++) rx[i] = reg((uint16_t)(addr + i - 4));
        }
        else if (op == 0x95 && len >= 5)              // SetPaConfig
        {
            pa_.duty_cycle = in[1];
            pa_.hp_max     = in[2];
            regs_[REG_OCP] = OCP_CHIP;
            pa_configs++;
        }
        else if (op == 0x8E && len >= 3)              // SetTxParams
        {
            pa_.power = (int8_t)in[1];
        }
        else if (op == 0x8B && len >= 5)              // SetModulationParams
        {
            // The real chip reports it with the next command; RadioLib looks
            // for it in the same transfer.
            const bool refuse = refuse_modulation_in > 0 && --refuse_modulation_in == 0;
            if (!refuse) mod_ = {in[1], in[2], in[3], in[4]};
            else if (rx != nullptr) rx[1] = STATUS_FAILED;
        }
        else if (op == 0x8A && len >= 2)              // SetPacketType
        {
            packet_type_ = in[1];
        }
        else if (op == 0x11 && len >= 3 && rx != nullptr)  // GetPacketType
        {
            rx[2] = packet_type_;
        }
        else if (op == 0x83)                          // SetTx
        {
            Tx t = pa_;
            t.ocp = ocp();
            t.mod = mod_;
            sent.push_back(t);
        }
    }

    uint8_t ocp() const { return reg(REG_OCP); }
    float   ocpMilliamps() const { return ocp() * 2.5f; }
    const Tx& pa() const { return pa_; }
    const Modulation& modulation() const { return mod_; }

    std::vector<Tx> sent;     ///< every SetTx since powerUp()
    int resets = 0;
    int pa_configs = 0;
    int refuse_modulation_in = 0;   ///< n: the nth SetModulationParams from now fails, once

private:
    // Standby, last command fine: neither RadioLib's three error codes nor the
    // 0x00 / 0xFF it reads as "no chip".
    static constexpr uint8_t STATUS_OK = 0x22;
    static constexpr uint8_t STATUS_FAILED = 0x2A;   // "failure to execute command"

    uint8_t reg(uint16_t addr) const { return regs_[addr]; }

    void reset()
    {
        resets++;
        regs_.assign(0x10000, 0);
        regs_[REG_OCP] = OCP_RESET;
        for (size_t i = 0; i < version_.size(); i++)
            regs_[(uint16_t)(REG_VERSION + i)] = (uint8_t)version_[i];
        pa_ = {};
        mod_ = {};
        packet_type_ = 0;
    }

    int rst_pin_ = -1;
    std::string version_;
    std::vector<uint8_t> regs_ = std::vector<uint8_t>(0x10000, 0);   // no <map>: Arduino.h's map() macro
    Tx pa_ = {};
    Modulation mod_ = {};
    uint8_t packet_type_ = 0;
};
