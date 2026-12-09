#pragma once

#include <stdint.h>

#include <RocketComputerTypes.h>   // SensorHealthState, FCS_GNSS_IMU_WHY_*
#include <SdrAid.h>                // EpochAid: the board's per-epoch aiding block, kWhy*
#include <SdrRtcm.h>               // TrAlign: the board's mounting report (4001 sub-type 5)

// Whether the gnss-sdr-dev board's own IMU aids its tracking loops, as a
// sensor-health state for the apps' health dots, and why not (a
// FCS_GNSS_IMU_WHY_* code, the apps' line under the dots):
//   SH_NA        no board on J1;
//   SH_OK        an epoch's aiding block says the IMU aids fully (its heading
//                known). Only an epoch says so: before the board's first fix
//                it sends none, and nothing aids before a fix;
//   SH_DEGRADED  the board is there and its IMU does not aid yet (no word, its
//                start, no fix, its levelling) or aids the vertical only (its
//                mounting, this flight computer's attitude, their agreement);
//   SH_BAD       it will not aid: its IMU off or never started (its report
//                says so for kWontAidUs; a board that has sent no report
//                since this flight computer started: its epochs say never
//                given and never checked for kNeverGivenUs), watched only
//                (its report, kWontAidUs), refused by its at-rest check, or
//                given and dropped (its samples stopped).
// A normal boot is never SH_BAD: its report says its IMU off from its UART's
// start to the IMU's first read, about 7 s at most by the board's code
// (gnss_rx rx_live.c: rx_in_retry, 10 x 500 ms and only on ESP_ERR_NO_MEM;
// imu.c: the IMU's SPI wait, 1 s at most, and its reset; then up to a second
// to the next report), inside kWontAidUs; not yet measured on hardware. A lost
// report or two does not start the hold over (kRestartGapUs). The flight
// computer sends the state in FC_STATUS_MSG's flags (FCS_GNSS_IMU_*) and the
// reason in its v4 byte; the out computer passes them to the apps ("gi", "gw").
//
// From the board's own frames as the flight loop drains them: each epoch's
// aiding block (4001 sub-type 1, 100 a second after its first fix: what aids
// the loops now, and why the IMU does not), and its mounting report (4001
// sub-type 5, once a second from boot: whether its IMU runs, and its
// mounting). The epochs decide while they come; either goes stale after
// kStaleUs. A board from before the aiding block's version 2 never says why.
// The colour is the board's frames' alone; this flight computer's side (a
// valid attitude sent lately) only picks the reason for the vertical only.
//
// Advisory: the state is shown, never part of go/no-go.
//
// Pure: main.cpp's board-frame drain hands it the frames' decodes, its status
// sender asks for the verdict. Host-tested in tests_cpp/test_sdr_imu_status.cpp.

namespace sdr_imu_status
{

struct Verdict
{
    SensorHealthState state = SH_NA;
    uint8_t why = FCS_GNSS_IMU_WHY_NONE;   // FCS_GNSS_IMU_WHY_*: 0 with SH_OK and SH_NA
};

class Tracker
{
public:
    static constexpr int64_t kStaleUs = 2000000;         // 2 s without a frame: the board says nothing now
    static constexpr int64_t kWontAidUs = 10000000;      // its report: its IMU off or watched for 10 s
    static constexpr int64_t kRestartGapUs = 5000000;    // no report for 5 s: the board restarted, its hold starts
                                                         // over (one lost at 1 a second is a 2 s gap: not)
    static constexpr int64_t kNeverGivenUs = 60000000;   // no report: its epochs say never given, never checked
    static constexpr int64_t kAttLiveUs = 1000000;       // a valid attitude sent within 1 s (10 a second)

    void noteAid(const sdr_aid::EpochAid& a, int64_t now_us)
    {
        if (!a.present)
            return;
        // Never given and never checked: off, or not started (a running IMU's
        // pad check passes or refuses within a few still windows, and one
        // asked to aid is given at once, the vertical at least)
        const bool never = a.src != 2 && a.why == sdr_aid::kWhyAids && a.check == 0;
        if (!never)
            never_run_ = false;
        else if (!never_run_ || !have_aid_ || now_us - aid_us_ >= kStaleUs)
        {
            never_run_ = true;
            never_us_ = now_us;
        }
        aid_ = a;
        aid_us_ = now_us;
        have_aid_ = true;
    }

    void noteAlign(const sdr_rtcm::TrAlign& al, int64_t now_us)
    {
        if (!have_align_ || now_us - align_us_ >= kRestartGapUs || al.imu != align_imu_)
            imu_us_ = now_us;   // since when it says this
        align_imu_ = al.imu;
        // Whole as the board counts it (the gnss repo's imu_mount.c, imu_mount_use),
        // and into this flight computer's IMU, the frame its attitude is sent in
        using A = sdr_rtcm::TrAlign;
        const bool whole = al.from == 2 || al.from == 3 || (al.from == 1 && al.have == A::kHaveWhole);
        align_whole_ = whole && al.frame == A::kFrameImu;
        align_us_ = now_us;
        have_align_ = true;
    }

    // board_on_j1: the flight computer found the gnss-sdr-dev board on J1.
    // att_live: it sent the board a valid attitude within kAttLiveUs.
    Verdict verdict(bool board_on_j1, bool att_live, int64_t now_us) const
    {
        if (!board_on_j1)
            return {SH_NA, FCS_GNSS_IMU_WHY_NONE};
        const bool epochs = have_aid_ && now_us - aid_us_ < kStaleUs;
        const bool report = have_align_ && now_us - align_us_ < kStaleUs;
        const bool v2 = aid_.ver >= 2;
        if (epochs)
        {
            if (aid_.src == 2)   // aids: fully, or the vertical only
            {
                if (!v2 || aid_.why == sdr_aid::kWhyAids)
                    return {SH_OK, FCS_GNSS_IMU_WHY_NONE};
                if (aid_.why == sdr_aid::kWhyMountDisagrees)
                    return {SH_DEGRADED, FCS_GNSS_IMU_WHY_DISAGREE};
                if (aid_.why != sdr_aid::kWhyVertical)
                    return {SH_DEGRADED, FCS_GNSS_IMU_WHY_NONE};   // a later board's reason
                if (report && !align_whole_)
                    return {SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_MOUNT};
                if (!att_live)
                    return {SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_ATT};
                return {SH_DEGRADED, report ? FCS_GNSS_IMU_WHY_MATCHING : FCS_GNSS_IMU_WHY_NONE};
            }
            if (aid_.check == 2 || (v2 && aid_.why == sdr_aid::kWhyPadCheck))
                return {SH_BAD, FCS_GNSS_IMU_WHY_PAD_CHECK};
            if (v2 && aid_.why >= sdr_aid::kWhyStale && aid_.why <= sdr_aid::kWhyRange)
                return {SH_BAD, FCS_GNSS_IMU_WHY_DROPPED};   // given to the loops, then dropped
            // An older board (2026-11-21's evening image): watched until it has a whole mounting, its
            // report saying 1 meanwhile, so ahead of the report's rule
            if (v2 && aid_.why == sdr_aid::kWhyNoMount)
                return {SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_MOUNT};
        }
        if (report && align_imu_ < 2)   // its IMU off (0: not running) or watched only (1)
        {
            const SensorHealthState s = now_us - imu_us_ >= kWontAidUs ? SH_BAD : SH_DEGRADED;
            if (align_imu_ == 0)
                return {s, s == SH_BAD ? FCS_GNSS_IMU_WHY_IMU_OFF : FCS_GNSS_IMU_WHY_STARTING};
            return {s, FCS_GNSS_IMU_WHY_WATCH_ONLY};
        }
        if (epochs)
        {
            if (!have_align_ && never_run_ && now_us - never_us_ >= kNeverGivenUs)
                return {SH_BAD, FCS_GNSS_IMU_WHY_IMU_OFF};   // a board without the report (none since our start)
            if (!v2 || aid_.why == sdr_aid::kWhyAids || aid_.why == sdr_aid::kWhyLetGo)
                return {SH_DEGRADED, FCS_GNSS_IMU_WHY_SETTLING};   // asked to aid, nothing given yet
            return {SH_DEGRADED, FCS_GNSS_IMU_WHY_NONE};
        }
        if (report)   // its IMU asked to aid (2), no epochs: no fix; a later board's value (3): no reason
            return {SH_DEGRADED, align_imu_ == 2 ? FCS_GNSS_IMU_WHY_NO_FIX : FCS_GNSS_IMU_WHY_NONE};
        return {SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_WORD};
    }

    SensorHealthState state(bool board_on_j1, int64_t now_us) const
    {
        return verdict(board_on_j1, false, now_us).state;   // (the colour never needs this side)
    }

private:
    sdr_aid::EpochAid aid_{};
    int64_t aid_us_ = 0;
    bool    have_aid_ = false;
    bool    never_run_ = false;   // every fresh epoch since never_us_: never given, never checked
    int64_t never_us_ = 0;
    uint8_t align_imu_ = 0;
    bool    align_whole_ = false;
    int64_t align_us_ = 0;
    int64_t imu_us_ = 0;          // since when the report says align_imu_
    bool    have_align_ = false;  // a report since this flight computer started (a board that sends it)
};

}  // namespace sdr_imu_status
