#ifndef TRKINEMATICCHECKS_H
#define TRKINEMATICCHECKS_H

#include <compat.h>
#include "PassHold.h"

class TR_KinematicChecks
{
public:

    // Constructor
    TR_KinematicChecks();

    // Reset all state (for sim restart without reboot)
    void reset();

    // #1730: a launch detector is part way through its run (a push the
    // accelerometer is counting speed over, or the baro-only climb's hold) and
    // launch has not latched.  The FC holds its Out Computer poll while this
    // is true, so no app command stalls the pass that would confirm launch.
    // A push starts on the first sample above 2 g and outlasts it by up to
    // LAUNCH_PUSH_GAP_MS (#2157), so a bump holds the poll that much longer.
    bool launchCounting() const
    {
        return !launch_flag && (launch_run_ || launch_hold_baro_.passes > 0);
    }

    // The apogee vote by sensor (owner's design, 2026-11-19).  The vote
    // counts sensors, not filters: the navigation filter's velocity carries
    // GNSS and the barometer, so beside the GPS and barometer voters it is the
    // same receiver or port voting twice.  With in_use, the velocity voter is
    // the accelerometer's own vertical velocity and the pitch voter the
    // gyro's own pitch (InertialVertical), and the filter casts no vote.
    // Pitch votes only while the rocket is solidly in the atmosphere, where
    // the air keeps its nose on its path (pitch_may_vote: below the
    // barometer's range).  The accelerometer and the gyro share one
    // attitude, so together they are ONE voter, the IMU, passing when either
    // does (2026-12-18, Monarch): they never make a quorum by themselves.
    // When fewer than two sensors are left, the one that is may call apogee
    // alone once it reads a clear descent (SINGLE_SENSOR_DESCENT_MPS).
    // in_use false (the default) keeps the vote by filter, for every caller
    // that predates it.
    struct InertialVote
    {
        bool  in_use = false;
        bool  healthy = false;          // InertialVertical::healthy()
        float vz_up_mps = 0.0f;         // + up
        float height_m = 0.0f;          // above the pad
        float pitch_rad = 1.57f;        // + nose up
        bool  pitch_may_vote = false;   // below the barometer's range
    };

    void kinematicChecks(float pressure_altitude,
                         float acc_mag,
                         float position[3],
                         float velocity[3],
                         float roll_rate,
                         bool  new_baro = true,
                         float gps_altitude = 0.0f,
                         bool  new_gps = false,
                         float pitch_rad = 1.57f,
                         bool  burnout_detected = false,
                         bool  baro_locked_out = false,
                         float gps_vel_u = 0.0f,
                         bool  ekf_healthy = true,
                         bool  baro_healthy = true,
                         bool  imu_healthy = true,
                         // GnssAscentGate: GNSS may cast an apogee vote only
                         // once it has been admitted after burnout.  While
                         // false the GPS voter neither counts toward the
                         // quorum nor accumulates.  Default keeps every
                         // caller that predates the gate unchanged.
                         bool  gnss_may_vote = true,
                         // A fresh barometer reading in or out of its range:
                         // the extended-quiescence landing path keeps its
                         // altitude test while the barometer still reads,
                         // even above its 25 kPa floor (V10 pre-flight
                         // review).  False keeps the old rule (the test only
                         // while baro_healthy).
                         bool  baro_reading_fresh = false,
                         // The vote by sensor (InertialVote above); null
                         // keeps the vote by filter.
                         const InertialVote* inertial = nullptr,
                         // GnssAscentGate::baroVotes (#1764): false once the
                         // barometer has been judged stuck this flight.  It
                         // then casts no apogee vote, as an unhealthy one;
                         // its landing tests and the Layer-2 backstop still
                         // read baro_healthy.  Default keeps every caller
                         // that predates it unchanged.
                         bool  baro_may_vote = true);

    // How old a GNSS fix may be and still count the GPS apogee voter as
    // available: 500 ms by default, longer for a receiver whose fix comes
    // less often (the gnss-sdr-dev board's once a second).
    void setGpsApogeeFreshMs(uint32_t ms) { gps_apogee_fresh_ms_ = ms; }
    // How many descending fixes the GPS voter needs: 4 by default (about
    // 0.2 s at the u-blox's 18 Hz), fewer for a receiver whose fix comes once
    // a second, where 4 would put the call 3-4 s after apogee: past the
    // owner's bar of 2 s, and above the barometer's range GNSS is one of the
    // only two sensors left (the vote by sensor).
    void setGpsApogeeCountHi(uint8_t n) { gps_apogee_count_hi_ = n ? n : 1; }

    // Reboot recovery: the flight's maxima from the snapshot. The reported
    // maximum altitude (maxAltitudeReported(): telemetry, the log, the next
    // snapshot) and max_speed keep them (#1154 item 9). The running maximum
    // the apogee tests measure against (max_altitude) takes the snapshot's
    // only past apogee (#1754): before apogee the snapshot's is
    // the altitude of a moment ago, below the rocket's now, and the 50 m
    // spike window would refuse every reading of the climb above it, so the
    // barometer's apogee vote and backstop came on the descent, back near the
    // snapshot's altitude. Left at 0, the filter's first readings after the
    // reboot set it, as on the pad.
    void restoreFlightMaxima(float max_alt_m, float max_speed_mps, bool past_apogee);
    // The flight's highest altitude for reporting: the running maximum, or a
    // restored one above it.
    float maxAltitudeReported() const;

    bool launch_flag;
    // #1102: which detector latched launch_flag, and what the barometer claimed
    // on that tick -- read at INFLIGHT entry for the log.  Stays None when the
    // caller sets launch_flag directly (reboot-recovery restore).
    //   Speed     (#2157) the primary: a push that held 2 g for 50 ms and
    //             has gained LAUNCH_SPEED_MPS, by the accelerometer alone.
    //   AccelOnly (#258/#1102) a quarter second of uninterrupted 3 g.
    //   BaroOnly  (#1108) the IMU-stale path: a sustained barometric climb.
    // 1 was BaroClimb, 2 g for 50 samples with the barometer's filtered rate
    // above 1 m/s: retired by #2157, since lifting the rocket satisfies it.
    // Neither accelerometer path consults the barometer, so a blocked static
    // port no longer shows in the path: it shows as a healthy barometer whose
    // rate (d_alt_est_) is still flat when an AccelOnly latch comes.
    enum class LaunchPath : uint8_t { None = 0, AccelOnly = 2, BaroOnly = 3, Speed = 4 };
    LaunchPath launch_path;
    bool       launch_baro_healthy;
    // #2157: the speed the accelerometer has counted over the push in
    // progress, m/s; at the latch, what it had counted.  0 with no push.
    float      launch_speed;
    // #2157: something other than the launch call has shown the rocket
    // flying: the barometer above 15 m for a quarter second, or the IMU's own
    // estimate above 15 m and climbing faster than 10 m/s (by filter: the
    // filter's height above 15 m), or a restored flight that had been there.
    // Until then the pitch and GNSS apogee tests cast no vote
    // (APOGEE_FLOWN_ALT_M in the .cpp).  Latched for the flight.
    bool       flown_flag;
    bool alt_landed_flag;       // Voted master landed
    bool alt_apogee_flag;       // Test 2: baro altitude decreasing
    bool vel_u_apogee_flag;     // Test 1: EKF velocity negative
    bool gps_apogee_flag;       // Test 3: GPS altitude decreasing
    bool pitch_apogee_flag;     // Test 4: pitch below horizontal
    bool apogee_flag;           // Combined voted result
    bool apogee_backstop_flag;  // Layer-2 baro descent backstop fired (#257)
    // The vote by sensor: one sensor called apogee alone, with no second
    // sensor available to agree or disagree (InertialVote).
    bool apogee_single_sensor_flag;
    // Landing sub-detector flags (#166) — exposed for diagnostics/logging.
    bool impact_flag;           // High-G ground impact (one-shot latch)
    bool baro_stable_flag;      // palt low and stable
    bool gyro_quiet_flag;       // roll-rate quiescent
    bool gps_stationary_flag;   // EKF speed near zero (GPS fresh)
    bool accel_1g_flag;         // acc_mag near 1 g
    bool quiescent_flag;        // #824 sustained stillness; baro-independent
    bool baro_landed_flag;      // #574 IMU-independent; baro-only, IMU-dead only
    float max_altitude;
    float max_speed;
    float alt_est;    // Filtered altitude (m)
    float d_alt_est_; // Filtered altitude change rate (m/s)

private:

    // Holds in wall-clock time, not loop passes (PassHold.h).
    tr::PassHold launch_hold_2g_;    // over 2 g: the primary's 50 ms
    tr::PassHold launch_hold_3g_;    // #258 over 3 g: the accel-only launch fallback
    // #2157: the push the primary launch test counts speed over.
    bool     launch_run_;        // a push is in progress: it began above 2 g and has not ended
    bool     launch_run_ok_;     // ...and it has held 2 g for the 50 ms
    uint16_t launch_gap_ms_;     // how long the acceleration has been at or under the push bar
    uint16_t launch_run_ms_;     // how long this push has lasted
    bool     launch_clock_ok_;   // launch_last_ms_ holds the previous pass
    uint32_t launch_last_ms_;    // millis() at the previous pass before launch
    // #2157: the barometer's part of the flight evidence (flown_flag).
    bool     flown_baro_above_;     // the filtered altitude is above the bar...
    uint32_t flown_baro_since_ms_;  // ...and has been since this millis()
    tr::PassHold launch_hold_baro_;   // #1108 sustained climb: the baro-only launch fallback
    float    launch_baro_start_alt_;  // rate-gated raw altitude when the current baro-only run began
    uint32_t landing_check_time;
    float landing_look_back_alt;
    uint32_t landing_check_dt;
    uint8_t apogee_count;          // baro apogee leaky counter
    uint8_t vel_apogee_count_;     // velocity apogee leaky counter
    uint8_t pitch_apogee_count_;   // pitch apogee leaky counter
    uint8_t backstop_descent_count_; // #257 Layer-2 descent backstop leaky counter
    uint8_t single_accel_count_;     // the vote by sensor: the accelerometer's clear descent
    uint8_t single_gps_count_;       // the vote by sensor: GNSS's clear descent
    tr::PassHold impact_hold_;       // over the landing-impact bar
    // Landing sub-detector leaky counters (#166).
    uint8_t baro_stable_count_;
    uint8_t gyro_quiet_count_;
    uint8_t gps_stationary_count_;
    uint8_t accel_1g_count_;
    uint8_t quiescent_count_;
    uint8_t baro_landed_count_;   // #574

    // GPS apogee test state
    float max_gps_altitude_;
    uint8_t gps_apogee_count_;
    bool gps_available_;
    uint32_t last_gps_time_ms_;
    uint32_t gps_apogee_fresh_ms_ = 500;   // = GPS_APOGEE_FRESH_MS (the .cpp); setGpsApogeeFreshMs
    uint8_t  gps_apogee_count_hi_ = 4;     // = GPS_APOGEE_COUNT_HI (the .cpp); setGpsApogeeCountHi

    // Baro settle window after burnout (7/05 V2 F1): thrust tail-off can snap
    // the bay pressure back from its boost-suction offset, dropping indicated
    // altitude >10 m in ~0.25 s while still climbing — which satisfies the
    // baro apogee test the instant its burnout gate opens.  The baro voter is
    // ignored until BARO_BURNOUT_SETTLE_MS after burnout is first seen
    // (apogee physically cannot be at burnout).
    bool     burnout_seen_;
    uint32_t burnout_seen_ms_;

    // Baro rate-gate state (rejects ejection / sensor spikes before they
    // reach the KF or the landing fast path).
    bool     baro_gate_init_;
    float    palt_accepted_;
    uint32_t last_baro_gate_ms_;
    uint8_t  consec_baro_rejects_;
    
    // A restored flight's maximum altitude, for reporting only (#1754).
    float max_altitude_restored_ = 0.0f;
    // Accepted readings left for max_altitude to follow the filter after an
    // unseeded start (#1754, MAX_FOLLOW_BARO_SAMPLES).
    uint8_t max_follow_left_ = 0;

    // 1D CV Kalman filter for altitude & rate
    bool kf_init_;
    uint32_t kf_start_ms_ = 0;   // when it started (#1754: the stale-IMU backstop waits 1 s)

    // 2x2 covariance (row-major): [P00 P01; P10 P11]
    float P00_, P01_, P10_, P11_;

    // Tunables
    float Qz_;    // process noise (altitude random walk), m^2/s
    float Qv_;    // process noise (acceleration), (m/s)^2
    float R_;     // measurement noise variance (altitude), m^2

    uint32_t last_ms_; // to compute dt

    float updateAltKF(float z_meas, bool new_measurement);

};

#endif