#pragma once
// #1797: what one build of RocketComputerTypes.h makes of the GNSS receivers,
// evaluated at compile time in the translation unit that includes it, so that
// the FC's side (imu_rate_cap_fc.cpp) and the OC's (imu_rate_cap_oc.cpp), each
// compiled with its own project's defines, can be compared in one test
// (test_imu_rate_board_parity). The two sides' tables are made in their own
// translation units: a runtime call of a shared inline function would be
// resolved to one side's copy by the linker, and hide the difference.
#include <stdint.h>

#include "RocketComputerTypes.h"

struct GnssTypeView
{
    static constexpr int kTypes = 8;       // GNSS_TYPE_* 0..7: past the last named
    static constexpr int kLogs = 3;        // DETAILED, REDUCED, and a value that is no setting
    static constexpr int kNames = 5;       // the names the FCs send (kGnssNameList)
    uint8_t last_named;
    const char* name[kTypes];              // gnssTypeName(type)
    uint8_t from_name[kNames];             // gnssTypeFromName(kGnssNameList[i])
    uint16_t limit[kTypes][kLogs];         // imuRateMaxForGnss(board_max, type, log)
};

// What the FC's identity push carries, one for each receiver it drives.
constexpr const char* kGnssNameList[GnssTypeView::kNames] = {"u-blox", "mosaic-G5", "LC86G", "gnss-sdr-dev",
                                                             "PX1105R"};
constexpr uint8_t kGnssLogList[GnssTypeView::kLogs] = {GNSS_LOG_DETAILED, GNSS_LOG_REDUCED, 0xFF};

constexpr GnssTypeView makeGnssTypeView(uint16_t board_max_hz)
{
    GnssTypeView v{};
    v.last_named = GNSS_TYPE_LAST_NAMED;
    for (int t = 0; t < GnssTypeView::kTypes; ++t)
    {
        v.name[t] = gnssTypeName(static_cast<uint8_t>(t));
        for (int l = 0; l < GnssTypeView::kLogs; ++l)
            v.limit[t][l] = imuRateMaxForGnss(board_max_hz, static_cast<uint8_t>(t), kGnssLogList[l]);
    }
    for (int i = 0; i < GnssTypeView::kNames; ++i)
        v.from_name[i] = gnssTypeFromName(kGnssNameList[i]);
    return v;
}
