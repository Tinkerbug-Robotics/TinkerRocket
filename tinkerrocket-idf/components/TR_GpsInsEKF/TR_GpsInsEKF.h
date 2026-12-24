#pragma once
// GPS/INS Fusion EKF — shared library for flight computer and simulation.
//
// Fuses 6-DOF IMU, GNSS, magnetometer, and barometer into a 15-state
// navigation solution: position (LLA), velocity (NED), attitude (quaternion),
// accelerometer bias, gyroscope bias.
//
// Unified EKF architecture (Mahony AHRS removed):
//   - Quaternion propagation via gyro in timeUpdate()
//   - Accelerometer gravity-reference measurement update (accelMeasUpdate)
//   - Magnetometer heading-only scalar Kalman update (magMeasUpdate):
//     tilt-compensated, true-north via magnetic declination, well-conditioned
//     at any attitude including vertical (no cos²(pitch) blind spot)
//   - cos⁴(pitch) gating on GNSS velocity-derived attitude correction only
//   - Specific force magnitude gating (0.5g–1.5g) during thrust/free-fall
//   - Canopy mode (#1580): under a parachute, velocity and position follow
//     GNSS and baro, not the accelerometer — see underCanopy()
//   - Consistent FRD body frame / NED world frame convention

#include <compat.h>

#include <cstdint>
#include <cmath>
#include <cstring>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ─── EKF Input Data Structures ──────────────────────────────────────
// Prefixed with "Ekf" to avoid collision with RocketComputerTypes.h

struct EkfIMUData {
    uint32_t time_us = 0;
    double acc_x = 0, acc_y = 0, acc_z = 0;    // m/s^2  (FRD body frame)
    double gyro_x = 0, gyro_y = 0, gyro_z = 0; // deg/s  (FRD body frame)
    // #1190: is any SENSOR axis of the gyro / the accelerometer at its rail in
    // the raw samples this update stands for?  Only the caller can answer:
    // the filter sees one sample per tick — since #1191 the mean of the
    // samples drained since the last one — in body axes after the mount
    // rotation, so a rail on a few samples averages away, and with the 45°
    // mount a single railed axis reads 0.71× on two body axes while a
    // magnitude bar at the rail trips on nothing saturated (the low-g reads
    // 15.5 g of magnitude with 11 g on each of two axes under thrust).  The
    // drain window keeps the per-sensor-axis max in raw counts and sets these
    // (imu_drain_window.h).  Either flag trips the shock gate; nothing else
    // does — a value inside the sensor's range is a measurement, whatever the
    // airframe it happens to be flying on can do.
    bool gyro_railed  = false;
    bool accel_railed = false;
};

/// GNSS input in ECEF coordinates (used by simulation)
struct EkfGNSSData {
    uint32_t time_us = 0;
    double ecef_x = 0, ecef_y = 0, ecef_z = 0;    // m
    double ecef_vx = 0, ecef_vy = 0, ecef_vz = 0;  // m/s
};

/// GNSS input in LLA + NED velocity (used by flight computer)
struct EkfGNSSDataLLA {
    uint32_t time_us = 0;
    double lat_rad = 0, lon_rad = 0, alt_m = 0; // radians, radians, meters
    float  vel_n_mps = 0, vel_e_mps = 0, vel_d_mps = 0; // m/s NED
};

struct EkfMagData {
    uint32_t time_us = 0;
    double mag_x = 0, mag_y = 0, mag_z = 0; // uT  (FRD body frame)
};

struct EkfBaroData {
    uint32_t time_us = 0;
    double altitude_m = 0;  // pressure altitude from ISA inversion
};


// Bulk snapshot of all EKF internal state for persistence across reboots.
struct EkfStateSnapshot {
    double pos_rrm[3];        // LLA position (rad, rad, m)
    float  vel_ned_mps[3];    // NED velocity (m/s)
    float  quat[4];           // body-to-NED quaternion (scalar-first)
    float  accel_bias[3];     // accelerometer bias (m/s²)
    float  gyro_bias[3];      // gyroscope bias (rad/s)
    float  P[15][15];         // error covariance matrix
    uint32_t t_prev_us;       // last time-update timestamp (µs)
    float  euler[3];          // cached Euler angles (rad)
};

class GpsInsEKF {
public:
    GpsInsEKF();

    // ─── Initialization (call once at startup) ──────────────────────
    /// Initialize from ECEF GNSS data (simulation path)
    void init(EkfIMUData imu_data, EkfGNSSData gnss_data, EkfMagData mag_data);
    /// Initialize from LLA GNSS data (flight computer path)
    void init(EkfIMUData imu_data, EkfGNSSDataLLA gnss_data, EkfMagData mag_data);

    // ─── Main filter update (call every IMU sample) ─────────────────
    /// Update from ECEF GNSS data (simulation path)
    void update(bool use_ahrs_acc,
                EkfIMUData imu_data,
                EkfGNSSData gnss_data,
                EkfMagData mag_data);
    /// Update from LLA GNSS data (flight computer path)
    void update(bool use_ahrs_acc,
                EkfIMUData imu_data,
                EkfGNSSDataLLA gnss_data,
                EkfMagData mag_data);

    /// Barometer-only measurement update.
    ///
    /// #1579: the barometer's noise grows with dynamic pressure.  The airflow
    /// over the static port biases the pressure in proportion to q = ½ρv², and
    /// the sign is the installation's: fitted over boost and early coast on
    /// five airframes, error = c·q with c = −0.015, +0.012, +0.010, +0.0005 and
    /// +0.0002 m/Pa — 45–100 m at burnout on three of them, smooth enough to
    /// pass the spike gate, at speeds far below the transonic lockout.  Fused at
    /// a fixed 2 m σ it dragged the altitude with it: the flown Eagle Claw
    /// filter put the rocket 20 m below the pad while it climbed at 50 m/s.
    /// The variance is (2 m)² + (BARO_PORT_K · q)², q from the filter's own
    /// speed and altitude; the slope is the mean |c| of the five.  At rest and
    /// under a main (q of a few tens of Pa) the barometer is fused as before.
    /// No sign correction: the coefficient is the airframe's and unknown here.
    /// No innovation gate either — once the IMU-carried altitude has drifted,
    /// a gate rejects the barometer that would bring it back (the Eagle Claw
    /// replay ended 17 m off at apogee and 19 m RMS under the chute).
    void baroMeasUpdate(EkfBaroData baro_data);
    static constexpr float BARO_PORT_K_M_PER_PA = 0.0075f;
    /// Dynamic pressure from speed and altitude (exponential atmosphere,
    /// 8.5 km scale height — a few % below 2 km, which is all this needs).
    static float dynamicPressurePa(float speed_mps, float alt_msl_m) {
        const float rho = 1.225f * std::exp(-alt_msl_m / 8500.0f);
        return 0.5f * rho * speed_mps * speed_mps;
    }

    /// #1418: zero-velocity update for a landed vehicle.
    ///
    /// After touchdown the filter can be left holding a velocity that nothing
    /// will ever take away.  On Eagle Claw (2026-08-29) the last GNSS fix was
    /// 6.17 s before the log closed and the IMU had been still for 3 s before
    /// the landed flag: with no fix there is no velocity measurement at all,
    /// and a still IMU means the prediction has nothing to subtract either, so
    /// the horizontal velocity sat FROZEN at 10 m/s and the logged position
    /// walked 20.9 m off the rocket.  This supplies the missing measurement —
    /// the landing detector's own verdict, fused as a measurement of zero
    /// velocity.  Reproduced on the host at 18.1 m, cut to 3.2 m (see
    /// test_ekf.cpp, EKFLandedZupt).
    ///
    /// sigma is the detector's own definition of stationary, not a tuned
    /// number: the landing vote calls the vehicle stopped below
    /// GPS_STATIONARY_SPEED_MS = 1 m/s, so ZUPT_SIGMA_MPS = 0.5 puts that
    /// threshold at 2 sigma.  A tighter sigma would claim more precision than
    /// the verdict this rests on, and measurably over-corrects: at 0.1 m/s the
    /// large innovation yanks POSITION through its covariance and the landing
    /// point ends up 2.6 m out, worse than 0.2 m/s achieves.
    ///
    /// Correcting a rocket that is still descending is the cost if the verdict
    /// is wrong, and it is bounded: GNSS velocity at 18 Hz and 0.3 m/s carries
    /// 5x the information per second of this at 10 Hz and 0.5 m/s, so under a
    /// fix a false verdict biases the descent rate by about a sixth and the
    /// position by metres over the LANDED debounce, never stalling it.  With
    /// no fix a false verdict freezes the estimate — which is the Eagle Claw
    /// case, where freezing is the right answer.
    ///
    /// There is no feedback with the detector even though its GPS-stationary
    /// voter reads this filter's speed: alt_landed_flag latches, and the vote
    /// runs only while it is unset, so a ZUPT cannot help raise the flag that
    /// enables it.
    void landedZeroVelocityUpdate(bool landed, uint32_t now_us);

    /// One 3-axis zero-velocity update, unconditional.  Public so a host test
    /// can exercise the update separately from the rate limiter.
    ///
    /// Corrects POSITION and VELOCITY only; attitude and all three bias
    /// triads are masked out of the gain.  A velocity measurement cannot tell
    /// an attitude error from an accelerometer bias — both produce the same
    /// velocity signature — so with the full gain the filter splits the
    /// correction between them and picks wrongly: on the host it drove a 60
    /// deg pitch to -46 deg and an accel bias to 1.9 m/s^2 while leaving the
    /// velocity WORSE than no update at all.  Nothing is lost by masking
    /// them, because a stale velocity is history rather than evidence about
    /// the current attitude, and gravity-referenced attitude is
    /// accelMeasUpdate's job — it is already running here (use_ahrs_acc is
    /// true post-apogee).  Joseph form is valid for any gain, so the masked
    /// states simply keep their covariance: reported as unobserved, which
    /// they are.
    void zeroVelocityUpdate(float sigma_mps);

    /// How many zero-velocity updates have been applied this filter run.
    uint32_t zuptCount() const { return zupt_count_; }

    static constexpr float    ZUPT_SIGMA_MPS   = 0.5f;
    static constexpr uint32_t ZUPT_INTERVAL_US = 100000u;   // 10 Hz

    // ─── State injection ────────────────────────────────────────────
    /// Inject a known quaternion (e.g. truth orientation at ignition).
    /// Also resets attitude covariance to near-zero.
    void setQuaternion(float q0, float q1, float q2, float q3);

    /// #1578: set the attitude covariance from what is actually known about
    /// the attitude — 1σ of tilt (about the two horizontal NED axes) and of the
    /// rotation about the vertical — mapped into the body-frame half-angle
    /// error state, so it is right at any attitude (for a nose-up rocket the
    /// vertical is the body X axis, not Z).  For the pad seed: gravity fixes
    /// the tilt, nothing on the pad fixes the heading but a calibrated
    /// magnetometer, so the heading is seeded as unknown and the mag sets it.
    /// setQuaternion()'s 1e-6 on every axis had declared it known to 0.06°.
    void setAttitudeCovariance(float tilt_sigma_rad, float heading_sigma_rad);

    /// Set GPS measurement noise scale factor (1.0 = nominal).
    /// Values >1 inflate R_ during measUpdate, useful for de-weighting
    /// GNSS fixes immediately after reacquisition when h_acc is high.
    void setGpsNoiseScale(float scale) { gpsNoiseScale_ = scale; }
    float getGpsNoiseScale() const { return gpsNoiseScale_; }

    /// GnssAscentGate: while held out, the GNSS update fuses horizontal
    /// position and velocity only — altitude and vertical velocity carry no
    /// information.  The receiver's own filter lags or collapses in the
    /// vertical under boost while flagging its fixes valid; the caller holds
    /// the vertical out from launch until the receiver qualifies after
    /// burnout.  Horizontal GNSS stays in: with the IMU alone the horizontal
    /// velocity drifted a median 14 m/s by then on the historical flights.
    /// #1579: while held out, the horizontal fix does not reach the vertical
    /// states through the covariance either — the vertical flies on the IMU
    /// and the barometer alone, as the hold intends.
    void setGnssVerticalHeldOut(bool held) { gnssVerticalHeldOut_ = held; }
    bool getGnssVerticalHeldOut() const { return gnssVerticalHeldOut_; }

    /// Magnetic declination (radians, EAST-positive) added to the measured
    /// magnetic heading so the filter tracks TRUE north.  0 = magnetic north.
    /// Set once from GPS lat/lon/date via the World Magnetic Model.
    void setDeclination(float dec_rad) { declination_rad_ = dec_rad; }
    float getDeclination() const { return declination_rad_; }

    /// #1135: whether the vehicle is still flying nose-first. Both GNSS-derived
    /// heading aids (velCourseHeadingUpdate, accelMatchHeadingUpdate) assume
    /// velocity direction ≈ nose direction; that holds under thrust and coast
    /// and is false under a canopy, where velocity is wind drift and the
    /// "lateral force" is swing. On four real flights 72–90 % of those aids'
    /// fusions happened on descent with ~90° mean innovation — noise, fused at
    /// full weight. The filter cannot see deployment; the caller can, so it
    /// clears this from its apogee/deployment flag. Defaults to true, so a
    /// caller that never sets it (the sim harness) is unchanged. This is not a
    /// plausibility test on any measurement — it is the aids' own precondition.
    /// Setting it true again also ends canopy mode (see underCanopy()).
    void setNoseFirstFlight(bool nose_first) {
        noseFirstFlight_ = nose_first;
        if (nose_first) { canopy_ = false; canopyForceLP_ = 0.0f; }
    }
    bool getNoseFirstFlight() const { return noseFirstFlight_; }

    // ── The pad's rate update: the gyro bias from the rail's zero mean rate ──
    //
    // A rocket on its rail sways but cannot keep turning, so over a second
    // its gyro's mean rate is the gyro's bias.  Nothing else on the pad
    // measures the bias well:
    //   - the seed is the gyro's mean over the caller's last 16 samples, the
    //     rate of the moment on a swaying rail;
    //   - the levelling learns the bias across the vertical only, and in the
    //     first fraction of a second of sway it books the sway as a rate
    //     (0.57 dps in the first 0.25 s on the 2026-12-13 pad), after which
    //     the sway trips the #508 gate on every swing and the gate holds the
    //     bias for the rest of the pad;
    //   - the bias along the vertical, the roll axis of a rocket on its rail,
    //     only a calibrated magnetometer sees;
    //   - and after a couple of minutes the bias's Gauss-Markov model has
    //     shrunk its doubt to 0.014 dps whatever was learned, so no update
    //     moves it much after that.
    // Eight flights since 2026-10-24 launched with the roll axis's bias up to
    // 6.4 dps from the pad's still mean, and the axes across it up to 0.23.
    //
    // So on the pad each second of the gyro is a measurement of its bias:
    // a block of PAD_RATE_BLOCK_S at rest (the rest limits InertialVertical
    // and OrientationEstimator judge a pad by: per axis a mean rate under 5
    // dps, a turn and not a bias, and a spread under 30, rail sway; the
    // specific force's size spreading under 3 m/s^2 with its mean within 2
    // of 1 g; no shock hold) gives a scalar update per axis, z = the block's
    // mean rate, with a variance that grows with the block's sway (the angle
    // it swings through over the block, over the block's length).  The
    // update moves the gyro bias and nothing else: what the rate says about
    // the attitude is the levelling's and the magnetometer's to say.
    //
    // On the 2026-12-13 pad (250 s, a fix every 100 ms, the caller's
    // 16-sample seed, eight places in the sway to start from) the bias across
    // the vertical ends 0.02 to 0.06 dps off the pad's mean rate, 0.01 to
    // 0.78 before; about the nose 0.20 to 0.27 (0.09 to 2.0), where the jolt
    // of a gust in each 1.5 s of the looped window fails two blocks in three
    // (the specific force's spread), and 0.01 to 0.03 on that pad's quiet
    // second (0.06 to 2.9).  On the quiet seconds of 18 other pads every axis
    // ends within 0.01 dps (up to 9.9 about the nose before).  Replayed with
    // its gyro bias at launch set to its still pad's, the 2026-11-01 flight
    // whose roll axis launched 6.4 dps off flew its coast 3.70 m/s rms off
    // its fixes, against 4.32.
    //
    // The caller says when the rocket stands on its rail (setOnPad); false
    // by default, so a caller that never says has no rate update (nor the
    // GNSS half of setLevelBiasHold).  setPadRateUpdate(false) is the filter
    // before it.
    void setOnPad(bool on_pad) {
        if (!on_pad) padRateReset();
        onPad_ = on_pad;
    }
    bool getOnPad() const { return onPad_; }
    void setPadRateUpdate(bool on) {
        if (!on) padRateReset();
        padRateUpdate_ = on;
    }
    bool getPadRateUpdate() const { return padRateUpdate_; }
    /// Blocks fused, and blocks refused as not at rest, since init().
    uint32_t padRateBlocks()  const { return padRateBlocks_; }
    uint32_t padRateRejects() const { return padRateRejects_; }

    // ── The pad's levelling leaves the sideways accelerometer bias alone ────
    //
    // At rest, gravity gives the tilt and the accelerometer bias across the
    // vertical only as a sum.  A rocket rocking on its rail offers the filter
    // a false way to part them: it turns about the rail, not about the IMU, so
    // the accelerometer's sideways reading moves with the twist, and the only
    // thing in the filter that turns with the body is gravity.  It leaned its
    // vertical to match and booked the mean as a bias.  The raw-GNSS filter
    // had the same fault (its level_bias_hold, #2062); here it was 0.15 to
    // 1.75 deg off the accelerometer's own mean at launch (median 0.66) on the
    // eight flights this filter flew from 2026-10-24 to 2026-12-06, each time
    // its sideways bias over g, at a stated 0.01 m/s^2.
    //
    // So the levelling keeps of its gain on the bias only the part along the
    // vertical, which no tilt imitates (the reading's length against g: on the
    // pad the nose's axis).  On the pad (setOnPad) the GNSS update keeps the
    // same part: a still fix gives that same sum, and its attitude rows are
    // all but gated away on a vertical rail (cos^4(pitch)), its bias rows not.
    // Across the vertical the bias is the calibration's on the pad and GNSS's
    // in flight.
    //
    // Pads replayed for 250 s, tilt off the accelerometer's mean, the worst of
    // eight starts in the sway, at 1/2/4 times the recorded motion:
    //   2026-12-13 V9 pad                  1.27/2.89/6.62   -> 0.01/0.14/0.35
    //   2026-12-13 V10 pad                 2.01/4.12/8.47   -> 0.00/0.04/0.48
    //   2026-12-06 pad (this filter flew)  0.84/1.61/3.35   -> 0.00/0.01/0.01
    // Without the GNSS half it is up to 0.03 at 1 and 1.3 at 4; with the smaller
    // starting sigma alone, 0.33 and 3.0.  With the bias held the seed, one
    // accelerometer sample, washes out in about 3 s.  Off the pad (under the
    // chute, after landing) the levelling's half still holds: the descents'
    // velocities were the same to 0.01 m/s with it and without.
    //
    // An accelerometer that is off sideways still tilts the pad's attitude by
    // its offset over g: nothing at rest tells the two apart.
    //
    // setLevelBiasHold(false), and setAccelBias(0, 0, 0, 0.981^2) after init()
    // for the starting sigma, is the filter before it to the bit.
    void setLevelBiasHold(bool on) { levelBiasHold_ = on; }
    bool getLevelBiasHold() const { return levelBiasHold_; }

    // ── #1580: canopy mode ──────────────────────────────────────────────
    //
    // Under a parachute the accelerometer is the wrong instrument for velocity.
    // The vehicle swings and spins — tens to hundreds of °/s across the force
    // axis on every real 2026 descent — so ∫R·f dt carries the swing through
    // an attitude that is itself off by degrees to tens of degrees, while the
    // vehicle's true acceleration averages to zero: it drifts with the wind at
    // its descent rate.  On the real 2026-08-29 Rolly Polly V flight (PX1105R
    // fixes, scored against its reconstructed truth) the IMU-led velocity was
    // 4.2 m/s RMS off under the chute, four times the receiver's own fix; on
    // eleven real descents with 3 s GNSS gaps cut in, holding the velocity
    // drifted less than integrating the IMU did (6.5 vs 11.6 m median, better
    // on 48 of 64 gaps).
    //
    // So once the caller has declared the vehicle past apogee
    // (setNoseFirstFlight(false)) and the low-passed specific force says drag
    // is holding it up, the filter latches canopy mode:
    //   * the velocity is propagated at constant velocity — specific force and
    //     gravity both leave the velocity prediction and its Jacobian — with
    //     CANOPY_ACCEL_SIGMA_MPS2 of process noise, so GNSS velocity and the
    //     baro lead, and a GNSS gap is crossed at the last velocity with an
    //     honestly growing variance;
    //   * the attitude and the biases become a separate problem: on entry the
    //     filter forgets their correlation with position and velocity, which no
    //     longer depend on them, so no attitude update moves position or
    //     velocity and no GNSS fix or baro sample moves the attitude;
    //   * accelerometer levelling still runs (use_ahrs_acc): it is what holds
    //     the attitude through a real descent — 5° median tilt error at
    //     touchdown on the same flights, against 38° for the gyro alone.
    //     Between apogee and canopy mode it waits: the specific force there is
    //     free fall or the opening shock, never gravity, and the filter is
    //     still IMU-led, so the opening would tilt the attitude and drag
    //     position and velocity with it (33 m in 0.3 s in the IMU-only replay
    //     of the simulated 8/29 flight; with a whole-descent GNSS outage the
    //     eleven real descents ended equal or closer for the wait).
    // The detector needs no deployment signal, which a motor-ejection drogue
    // never gives the flight computer.  Free fall between apogee and
    // deployment reads ~0 g and stays IMU-led, where gravity is the whole
    // story; a vehicle falling ballistically switches as its drag builds,
    // which is also when holding the velocity becomes the better model.
    // Ends when the caller sets nose-first flight again, and on init().
    bool underCanopy() const { return canopy_; }
    static constexpr float CANOPY_DETECT_G         = 0.5f;   // low-passed |f|, g
    static constexpr float CANOPY_DETECT_TAU_S     = 0.2f;   // its time constant
    static constexpr float CANOPY_ACCEL_SIGMA_MPS2 = 2.0f;   // velocity process noise

    // ── #1304: the magnetometer's validity reference ────────────────────
    //
    // The old gate asked whether |B| fell in 15–80 µT.  That is not a validity
    // test, it is a hard-iron detector with the wrong threshold: on the four
    // 2026-08-29 flights it rejected a magnetometer that recovers the site's
    // field to 0.4 µT once its offset is subtracted, and accepted one whose
    // field direction was 17° wrong.  A correctly calibrated magnetometer reads
    // the SAME magnitude at every attitude, and the model knows what that
    // magnitude is here.  So the test becomes: does |m| match WMM's total
    // intensity at our position?  Attitude-free, needs no accelerometer, and
    // the discrepancy is a direct bound on the leftover hard iron.
    //
    // Set from the same place declination is set (FC main, on a good fix).
    // Until then magRefValid_ is false and the legacy window is used, so a
    // filter that never gets a fix behaves exactly as before.
    void setMagReference(const float ned_uT[3]);
    bool  getMagReferenceValid() const { return magRefValid_; }

    /// #1788: whether the magnetometer's hard iron is out -- a stored
    /// calibration applied, or a sensor sim's field -- from the FC each pass.
    /// With no reference (a start with no pad datum) it is the only test of
    /// the calibration there is: a sample without one is refused and the
    /// verdict is cal-suspect, as the raw filter does (#1590). Until it is
    /// called, a sample is taken as calibrated (the legacy window alone).
    void setMagCalibration(bool hard_iron_applied, bool sim_field)
    {
        magCalKnown_   = true;
        magCalApplied_ = hard_iron_applied || sim_field;
    }
    float getMagReferenceTotal_uT() const { return magRefTotal_uT_; }

    /// Tolerance on |m| as a fraction of the reference total intensity.
    void setMagMagnitudeTolerance(float frac) { magMagTolFrac_ = frac; }

    /// Last |‖m‖ − ‖B_ref‖| in µT, and whether the last sample failed the
    /// magnitude test (#1788: with no reference, whether it had no
    /// calibration, setMagCalibration).  The FC turns these into the pre-launch mag health
    /// state, so an uncalibrated magnetometer is visible on the pad instead of
    /// silently never being fused.
    float getMagMagnitudeError_uT() const { return magMagErr_uT_; }
    bool  getMagCalSuspect() const { return magCalSuspect_; }

    /// Magnetometer samples actually FUSED, and samples refused by the
    /// magnitude gate — counted only where the mag is used at all (#1578:
    /// before launch, under a canopy, after landing).  Free-running, reset
    /// only by init().  Post-flight the
    /// pair answers "was the mag ever used, and if not, why" without having to
    /// re-derive it from the raw samples.
    uint32_t getMagFusedCount()    const { return magFusedCount_; }
    uint32_t getMagRejectedCount() const { return magRejectedCount_; }

    // ── #1281/#1282/#1135: the two GNSS-derived heading aids ────────────
    //
    // Both are OFF by default.  Neither survived measurement against the four
    // 2026-08-29 flights: the course aid was fusing a frozen GNSS velocity
    // through a whole boost at 13° assumed sigma, and the accel-match aid
    // compares a gravity-dominated body lateral force against a thrust-
    // dominated world acceleration, giving ~90° innovations at 26° assumed
    // sigma.  They stay in the tree because they are the only thing that has
    // ever nulled roll under a saturated gyro in the sim, and because a replay
    // must be able to turn them on to measure them — see the follow-up issue.
    //
    // Everything a replay needs to score them offline is already logged (GNSS
    // velocity, body specific force, the EKF quaternion), so switching them
    // off costs no post-flight information.
    enum class GnssHeadingAids : uint8_t { Off = 0, Fuse = 1 };
    void setGnssHeadingAids(GnssHeadingAids mode) { gnssHeadingAids_ = mode; }
    GnssHeadingAids getGnssHeadingAids() const { return gnssHeadingAids_; }

    /// Inject known position (lat_rad, lon_rad, alt_m) and reset pos covariance.
    void setPosition(double lat_rad, double lon_rad, double alt_m) {
        pEst_D_rrm_[0] = lat_rad; pEst_D_rrm_[1] = lon_rad; pEst_D_rrm_[2] = alt_m;
        P_[0][0] = 1.0f; P_[1][1] = 1.0f; P_[2][2] = 1.0f;
    }

    /// Inject known NED velocity and reset vel covariance.
    void setVelocity(float vn, float ve, float vd) {
        vEst_NED_mps_[0] = vn; vEst_NED_mps_[1] = ve; vEst_NED_mps_[2] = vd;
        P_[3][3] = 0.1f; P_[4][4] = 0.1f; P_[5][5] = 0.1f;
    }

    /// #1412: inject known IMU biases with their covariance.
    ///
    /// The companion to setQuaternion/setVelocity for the replay harness, and
    /// it exists for the same reason (#514): the firmware initialises its
    /// filter on the first good fix, which is BEFORE logging starts, so by the
    /// first logged sample its biases have converged over an unlogged stretch
    /// that cannot be re-run.  The log carries them — FlightSnapshotData's
    /// ekf_gyro_bias / ekf_accel_bias and the p_gbias / p_abias covariance
    /// diagonal — so they can be seeded rather than relearned.
    ///
    /// The covariance is the half that matters.  A fresh filter starts at
    /// wBiasSigma_Init_rps (1 deg/s), where a converged one logged 0.0127
    /// deg/s — 6200x in variance — and at that gain GNSS and barometer
    /// innovations dump their residual into the gyro bias instead of the
    /// states that own it.  Measured on the 2026-08-29 Rolly Polly 54 mm log:
    /// the replayed bias hit the 10 deg/s clamp on all three axes within 2 s
    /// of launch while the firmware's sat at 0.13-0.45 deg/s throughout, and
    /// that 14 deg/s of bias error integrated to 79 deg of attitude by T+8 s.
    ///
    /// Cross-covariances with the seeded states are zeroed, as setQuaternion
    /// does: a tiny diagonal left beside large off-diagonal terms is not a
    /// covariance matrix any more.  var_* are variances, not sigmas.
    void setGyroBias(float x_rps, float y_rps, float z_rps, float var_rps2) {
        wBias_rps_[0] = x_rps; wBias_rps_[1] = y_rps; wBias_rps_[2] = z_rps;
        clampGyroBias();
        for (int i = 12; i <= 14; i++) {
            for (int j = 0; j < 15; j++) { P_[i][j] = 0.0f; P_[j][i] = 0.0f; }
            P_[i][i] = var_rps2;
        }
        stabilizeP();
    }

    /// The gyro's zero-rate offsets changed under the running filter: from
    /// now on every sample reads `d_rps` lower (body FRD, rad/s: the new
    /// offsets less the old).  A pad calibration that commits does this.
    /// The bias moves by the same amount, so the rate the filter works with
    /// (the sample less the bias) is what it was, and nothing has to be
    /// learned again; the covariance stands, since what the filter knows of
    /// the gyro's error is unchanged.  Left to the filter, a step of one
    /// offset count (0.14 deg/s at 4000 deg/s full scale) was two-thirds
    /// still in the rate 30 s later, the pad's rate update included
    /// (Journey 75 and GTV Blue, 2026-12, a 200 s pad).
    /// The pad's rate block under way holds samples of both kinds: dropped.
    void shiftGyroBias(const float d_rps[3]) {
        for (int i = 0; i < 3; i++) wBias_rps_[i] -= d_rps[i];
        clampGyroBias();
        padRateReset();
    }

    /// Inject known accelerometer bias with its covariance.  See setGyroBias.
    void setAccelBias(float x, float y, float z, float var) {
        aBias_mps2_[0] = x; aBias_mps2_[1] = y; aBias_mps2_[2] = z;
        for (int i = 9; i <= 11; i++) {
            for (int j = 0; j < 15; j++) { P_[i][j] = 0.0f; P_[j][i] = 0.0f; }
            P_[i][i] = var;
        }
        stabilizeP();
    }

    // ─── Getters ────────────────────────────────────────────────────
    void getAccelEst(float (&r)[3]) const { r[0]=aEst_B_mps2_[0]; r[1]=aEst_B_mps2_[1]; r[2]=aEst_B_mps2_[2]; }
    void getAccelBias(float (&r)[3]) const { r[0]=aBias_mps2_[0]; r[1]=aBias_mps2_[1]; r[2]=aBias_mps2_[2]; }
    void getRotRateEst(float (&r)[3]) const { r[0]=wEst_B_rps_[0]; r[1]=wEst_B_rps_[1]; r[2]=wEst_B_rps_[2]; }
    void getRotRateBias(float (&r)[3]) const { r[0]=wBias_rps_[0]; r[1]=wBias_rps_[1]; r[2]=wBias_rps_[2]; }
    // #440 diagnostics: updates skipped on a frozen IMU timestamp.
    uint32_t frozenDtSkips() const { return frozen_dt_skips_; }
    // time_us of the last GNSS measurement actually fused (#1107).  The
    // caller's feed holds each fix until this catches up with it; a fix
    // presented on a tick that returned at the frozen-dt skip above shows
    // here only once a later tick has fused it.
    uint32_t lastGnssTimeUs() const { return timeWeekPrev_; }

    void getOrientEst(float (&r)[3]) const { r[0]=euler_BL_rad_[0]; r[1]=euler_BL_rad_[1]; r[2]=euler_BL_rad_[2]; }
    void getPosEst(double (&r)[3]) const { r[0]=pEst_D_rrm_[0]; r[1]=pEst_D_rrm_[1]; r[2]=pEst_D_rrm_[2]; }
    void getVelEst(float (&r)[3]) const { r[0]=vEst_NED_mps_[0]; r[1]=vEst_NED_mps_[1]; r[2]=vEst_NED_mps_[2]; }
    void getQuaternion(float (&r)[4]) const { r[0]=quat_BL_[0]; r[1]=quat_BL_[1]; r[2]=quat_BL_[2]; r[3]=quat_BL_[3]; }

    /// EKF health for downstream consumers (#257 apogee voter exclusion, #265
    /// servo-stow gate).  v1 signal: the quaternion + velocity + position
    /// estimates are finite AND stabilizeP() has not had to repair a
    /// non-finite covariance within the last divergence-cooldown window.
    /// #572: position was missing — a NaN reaching only pEst_D_rrm_ fed NaN
    /// into flight stabilization range/bearing and the landing estimate while isHealthy()
    /// still said true, so the voter and servo gate kept trusting it.
    /// Conservative — covariance-magnitude thresholds are deferred until
    /// tuned against flight logs.  (Bias states are deliberately not checked:
    /// a non-finite bias corrupts velocity/attitude within one predict step,
    /// so these checks already catch it a tick later.)
    bool isHealthy() const {
        for (int i = 0; i < 4; ++i) if (!std::isfinite(quat_BL_[i]))      return false;
        for (int i = 0; i < 3; ++i) if (!std::isfinite(vEst_NED_mps_[i])) return false;
        for (int i = 0; i < 3; ++i) if (!std::isfinite(pEst_D_rrm_[i]))   return false;  // #572
        return unhealthy_cooldown_ == 0;
    }

    void getCovPos(float (&r)[3]) const { r[0]=P_[0][0]; r[1]=P_[1][1]; r[2]=P_[2][2]; }
    void getCovVel(float (&r)[3]) const { r[0]=P_[3][3]; r[1]=P_[4][4]; r[2]=P_[5][5]; }
    void getCovOrient(float (&r)[3]) const { r[0]=P_[6][6]; r[1]=P_[7][7]; r[2]=P_[8][8]; }
    void getCovAccelBias(float (&r)[3]) const { r[0]=P_[9][9]; r[1]=P_[10][10]; r[2]=P_[11][11]; }
    void getCovRotRateBias(float (&r)[3]) const { r[0]=P_[12][12]; r[1]=P_[13][13]; r[2]=P_[14][14]; }

    // ─── #1530: WGS84 normal gravity ────────────────────────────────
    //
    // Magnitude of normal gravity (m/s², positive down) at geodetic latitude
    // lat_rad and ellipsoidal height h_m: Somigliana's formula (NIMA TR8350.2
    // eq. 4-1) with the second-order height expansion (eq. 4-3).  The next
    // term is ~1e-4 m/s² at 80 km.  The small north component of the normal
    // gravity vector (7e-4 m/s² at 80 km, 45°) is left out.
    // Float throughout: it runs every tick on a single-precision FPU, and
    // float holds it to ~1e-6 m/s².
    static float normalGravity(double lat_rad, double h_m) {
        const float sl = std::sin((float)lat_rad);
        const float s2 = sl * sl;
        const float h  = (float)h_m;
        const float g0 = (float)WGS84_GE * (1.0f + (float)WGS84_K * s2)
                       / std::sqrt(1.0f - (float)ECC2 * s2);
        const float c1 = (2.0f / EARTH_RADIUS)
                       * ((float)(1.0 + WGS84_F + WGS84_M) - (float)(2.0 * WGS84_F) * s2);
        return g0 * (1.0f - c1 * h + 3.0f * h * h / (EARTH_RADIUS * EARTH_RADIUS));
    }
    /// Gravity the filter is currently mechanizing with (m/s²).
    float getGravity() const { return g_mps2_; }

    // ─── #508: gyro-bias health, for the pre-launch go/no-go ───────
    //
    // These exist because accel/mag updates are gated OFF for the whole flight:
    // whatever the gyro bias holds at launch is FROZEN IN and integrates into
    // attitude at that rate for the entire ascent (a 5 dps error → 5°/s → ~50°
    // by apogee on a 10 s climb), and flight stabilization keys off attitude. So a bias that
    // is large, still un-learned, or has been clipped is a genuine no-go — and
    // before this there was nothing that could tell you.

    // Largest |gyro-bias| component, deg/s. A healthy ISM6 sits well under 2.
    float gyroBiasMaxDps() const {
        float m = 0.0f;
        for (int i = 0; i < 3; ++i) {
            const float a = std::fabs(wBias_rps_[i]);
            if (a > m) m = a;
        }
        return m * RAD2DEG;
    }

    // Largest gyro-bias 1σ, deg/s — how well the bias has actually been learned.
    // Stays high precisely when the observability gate has been cutting the
    // bias coupling, which is the case we must not launch on.
    float gyroBiasSigmaMaxDps() const {
        float m = 0.0f;
        for (int i = 12; i <= 14; ++i) {
            const float v = P_[i][i];
            if (v > m) m = v;
        }
        return std::sqrt(m) * RAD2DEG;
    }

    // True when the bias estimate is physically plausible and the bound never had
    // to bite. Note the sigma bound is a guard against a genuinely diverged
    // covariance (it can reach ~5.7 dps at the P cap), NOT a convergence test:
    // gyro bias is only weakly observable on a stationary, consistent pad — with
    // no rotation there is little information to separate bias from attitude — so
    // sigma sits near ~0.9 dps even when fully settled. That is expected.
    bool gyroBiasHealthy(float max_dps = 3.0f, float max_sigma_dps = 2.0f) const {
        return gbias_clip_count_ == 0
            && gyroBiasMaxDps()      <= max_dps
            && gyroBiasSigmaMaxDps() <= max_sigma_dps;
    }

    uint32_t gyroBiasGateTrips() const { return gbias_gate_trips_; }
    uint32_t gyroBiasClipCount() const { return gbias_clip_count_; }

    // ─── #1190: shock gate — a saturated IMU is not measuring rotation ────
    //
    // 2026-08-29, J570W, V9 nose computer: at T+0.76 s the nose took a 120 ms
    // mechanical burst — 94 g on the high-g accelerometer at 660-690 Hz — and
    // the gyro went wild with it, to 4492 dps against a ±4000 dps full scale.
    // timeUpdate() integrates whatever rate it is handed (the exponential map
    // is exact for a railed one too), so the logged pitch stepped 76° → 38°
    // across the burst and stayed there to apogee.  The vehicle had not
    // rotated: the filter's own velocity stayed within ~7° of vertical and the
    // thrust vector within 2° of body +X before and after.  Nothing could pull
    // it back — accel/mag updates are gated off for the whole ascent
    // (use_ahrs_acc) and the GNSS attitude rows are cos⁴(pitch)-gated near
    // vertical.
    //
    // The ONLY criterion is saturation, per sensor axis: the caller reports
    // through EkfIMUData::gyro_railed / accel_railed that some raw sample since
    // the previous update had a gyro or accelerometer axis at its rail (see the
    // struct for why the filter cannot judge that itself, and why a magnitude
    // bar would be wrong).  A value inside the sensor's range is never gated —
    // these computers fly other rockets, and what this airframe can or cannot
    // do says nothing about theirs.  On a trip, and for `settle_us` after the
    // last one, the quaternion is HELD — the rotation-vector propagation runs
    // with zero rate — while velocity, position and the covariance prediction
    // carry on and every measurement update still runs.  The settle window
    // bridges the gaps between rail samples inside one burst (22.5 ms was the
    // longest on 2026-08-29) and covers the ring-down after the last one
    // (~11 ms there).
    //
    // Honesty: the attitude variance grows by (SHOCK_HOLD_RATE_SIGMA · T / 2)²
    // over a hold of T seconds — the rotation that may have happened
    // unobserved, in the half-angle units of the error state — so the next
    // accel/GNSS update pulls harder and the scorecard can see it.
    //
    // `trips` counts update ticks whose sample tripped a criterion (it reaches
    // the flight log and the scorecard); `hold ticks` counts ticks whose
    // rotation was held, trips plus the settle window.

    // Settle window in µs (default 50 ms).  Configuration, so it survives
    // init() like the declination does.
    void setShockGateSettle(uint32_t settle_us) { shock_settle_us_ = settle_us; }
    uint32_t shockGateTrips()     const { return shock_gate_trips_; }
    uint32_t shockGateHoldTicks() const { return shock_hold_ticks_; }
    // True when the last update held the quaternion (it tripped, or fell inside
    // the settle window after a trip).
    bool shockGateHeld() const { return shock_hold_active_; }

    // ─── Bulk state save/restore (reboot recovery) ─────────────────
    void getState(EkfStateSnapshot& s) const {
        std::memcpy(s.pos_rrm,     pEst_D_rrm_,   sizeof(s.pos_rrm));
        std::memcpy(s.vel_ned_mps, vEst_NED_mps_,  sizeof(s.vel_ned_mps));
        std::memcpy(s.quat,        quat_BL_,       sizeof(s.quat));
        std::memcpy(s.accel_bias,  aBias_mps2_,    sizeof(s.accel_bias));
        std::memcpy(s.gyro_bias,   wBias_rps_,     sizeof(s.gyro_bias));
        std::memcpy(s.P,           P_,             sizeof(s.P));
        s.t_prev_us = tPrev_us_;
        std::memcpy(s.euler,       euler_BL_rad_,  sizeof(s.euler));
    }

    void setState(const EkfStateSnapshot& s) {
        std::memcpy(pEst_D_rrm_,   s.pos_rrm,     sizeof(pEst_D_rrm_));
        std::memcpy(vEst_NED_mps_,  s.vel_ned_mps, sizeof(vEst_NED_mps_));
        std::memcpy(quat_BL_,       s.quat,        sizeof(quat_BL_));
        std::memcpy(aBias_mps2_,    s.accel_bias,  sizeof(aBias_mps2_));
        std::memcpy(wBias_rps_,     s.gyro_bias,   sizeof(wBias_rps_));
        std::memcpy(P_,             s.P,           sizeof(P_));
        tPrev_us_ = s.t_prev_us;
        padRateReset();   // a block from before the restore is another run's
        // Euler is a CACHE of the quaternion, not independent state — the
        // filter recomputes it with Quat2Euler on every update.  Derive it
        // here rather than trusting s.euler, for the same reason the DCM is
        // rebuilt below (#386) and with the same benefit: a caller cannot
        // hand setState() an euler/quat pair that disagree.  This is what
        // let FlightSnapshotData v5 spend ekf_euler's 12 wire bytes on the
        // flight maxima (#1154 item 9) without growing the frame.
        Quat2Euler(quat_BL_, euler_BL_rad_);
        // Rebuild DCM from restored quaternion.  Quat2DCM produces T_NED2B;
        // transpose into T_B2NED (#386: this used to store the inverse —
        // latent because timeUpdate() recomputes the DCM every tick, but
        // wrong for any consumer in the window between a reboot-recovery
        // restore and the first EKF tick).  Same pattern as setQuaternion().
        float T_NED2B[3][3];
        Quat2DCM(T_NED2B, quat_BL_);
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                T_B2NED[j][i] = T_NED2B[i][j];
    }

    /// Add offset to covariance diagonal (inflate uncertainty after reboot)
    void inflateCovDiag(int idx, float delta) {
        if (idx >= 0 && idx < 15) P_[idx][idx] += delta;
    }

    /// Extract the 15 diagonal elements of P into a flat array.
    /// Used to fit the EKF covariance into a wire-format snapshot
    /// (see FlightSnapshotData) without serializing the full 225-element matrix.
    void getCovDiag(float (&out)[15]) const {
        for (int i = 0; i < 15; i++) out[i] = P_[i][i];
    }

    /// Set the diagonal of P from a flat array; zero all off-diagonal terms.
    /// Recovery path: cross-correlations are lost but the per-state
    /// uncertainty is preserved exactly; the filter rebuilds off-diagonals
    /// over the next ~0.5-1 s of measurement updates.
    void setCovFromDiag(const float (&in)[15]) {
        for (int i = 0; i < 15; i++) {
            for (int j = 0; j < 15; j++) {
                P_[i][j] = (i == j) ? in[i] : 0.0f;
            }
        }
    }

private:
    void timeUpdate();
    void measUpdate(double pMeas_D_rrm[3], float vMeas_NED_mps[3]);
    void accelMeasUpdate(const float aMeas[3]);
    /// #1530: set g_mps2_ and the gravity gradient Fs_[5][2] from pEst_D_rrm_.
    void refreshGravity();
    /// #1304: `accel_is_gravity` says whether aMeas may be used as the tilt
    /// reference; when false the tilt comes from the filter's own attitude.
    /// #1578: the measurement has no Euler angles, so it is defined at any
    /// attitude including nose-vertical; updateCore() calls it only before
    /// launch, under a canopy and after landing (see step 9 there).
    void magMeasUpdate(const float aMeas[3], const float magMeas[3],
                       bool accel_is_gravity);
protected:
    // #1135: protected rather than private ONLY so tests_cpp/test_ekf_heading_aids
    // can drive these two directly. Neither had any host coverage, and the
    // facts worth pinning are one-call facts — a stationary rocket on a tilted
    // rail predicts a horizontal acceleration, or it does not — which a
    // whole-filter test can only reach through a multi-second integration that
    // confounds them with every other update. No production caller outside
    // this class uses them; the on/off switch is setGnssHeadingAids().
    //
    // Heading update from the GNSS velocity course (direction of travel ≈ nose
    // heading at low AoA). Independent of mag/attitude tilt-comp (no
    // circularity). Caller gates on sufficient horizontal speed.
    void velCourseHeadingUpdate(const float vMeas_NED[3]);
    // Heading update by matching the body specific force, rotated into NED,
    // against the GNSS-derived world horizontal acceleration. The rotation
    // between the two frames IS the roll, so unlike the velocity course this
    // observes the roll DOF directly — strongest near vertical with an active
    // lateral force. aWorldHoriz = [aN, aE] (m/s²).
    //
    // #1135 item 2: the FULL specific force is rotated, not its lateral part.
    // Gravity is purely vertical in NED, so the horizontal components of the
    // rotated specific force are exactly the horizontal kinematic
    // acceleration — the same quantity aWorldHoriz measures. See the identity
    // and the four-flight contamination figures at the definition.
    void accelMatchHeadingUpdate(const float aMeas[3], const float aWorldHoriz[2]);
private:

    // Numerical safety net: floor P diagonals at a tiny positive value and
    // cap them at the per-state P_MAX_* values. Call after every path that
    // mutates P so float32 drift can't leave a negative or NaN on the diagonal
    // to propagate through sqrt(P) / 1/P downstream.
    void stabilizeP();

    // Shared core of update() — called after converting GNSS to LLA + NED
    void updateCore(bool use_ahrs_acc,
                    EkfIMUData imu_data,
                    EkfMagData mag_data,
                    double pMeas_D_rrm[3],
                    float vMeas_NED[3],
                    uint32_t gnss_time_us);

    // #834 item 5: restore P_ and the run-scoped state so init() is a real
    // from-scratch init. Called by the constructor and by initCore().
    void resetFilterState();

    // Shared core of init() — called after converting GNSS to LLA + NED
    void initCore(EkfIMUData imu_data,
                  EkfMagData mag_data,
                  double pMeas_D_rrm[3],
                  float vMeas_NED[3],
                  uint32_t gnss_time_us);

    // Sensor noise parameters
    float aNoiseSigma_mps2 = 0.20f;
    float aMarkovSigma_mps2 = 0.01f;
    float aMarkovTau_s = 100.0f;
    float wNoiseSigma_rps = 0.00175f;
    float wMarkovSigma_rps = 0.00025f;
    float wMarkovTau_s = 50.0f;
    float pNoiseSigma_NE_m = 3.0f;
    float pNoiseSigma_D_m = 6.0f;
    // GNSS Doppler velocity is better than the old values implied. Measured
    // sample noise in benign coast: horizontal ~0.2 m/s, vertical ~0.28 m/s.
    // The old 0.5 / 1.0 under-trusted it ~6×/13× in variance, so the filter
    // dead-reckoned instead of using a good measurement. Tighten both to ~0.3
    // (matched to the clean-case noise). The boost failure mode is NOT a uniform
    // 1 m/s degradation and NOT loss of fix (stays 3D, 13 sats) — it is a large
    // *systematic* corruption (~6 m/s vertical). That is exactly what the
    // per-axis NIS gate in measUpdate() rejects (horizontal 2-DOF, vertical
    // 1-DOF independently), so tight nominal R + the gate is the right model:
    // trust the clean measurement, reject the corrupted one. Vertical position
    // is also baro-anchored, so over-trusting vertical velocity is low risk.
    float vNoiseSigma_NE_mps = 0.3f;
    float vNoiseSigma_D_mps  = 0.3f;

    // Initial covariance
    static constexpr float pErrSigma_Init_m = 10.0f;
    static constexpr float vErrSigma_Init_mps = 1.0f;
    static constexpr float attErrSigma_Init_rad = 0.34906f;
    static constexpr float hdgErrSigma_Init_rad = 3.14159f;
    // What a calibrated accelerometer holds (one sphere-fitted unit: 0.03).  It
    // was 0.981, 0.1 g, which let the pad's tilt go 5.7 deg after a false bias.
    // With the bias held on the pad (setLevelBiasHold) it is also, less the
    // Gauss-Markov model's shrinking (100 s), the sideways bias's sigma at
    // launch, so what the climb's velocity errors may be booked to in place of
    // the attitude.  0.05 leaves that near what it was: 0.038 at launch after
    // 30 s on the pad, 0.011 after 250 (0.031 and 0.010 before).  The raw-GNSS
    // filter's 0.1 is too wide here, where no pad fix shrinks it: 0.074 after
    // 30 s, up to 2.1 m/s^2 of bias booked in the climb and the coast's
    // vertical velocity up to 0.4 m/s worse on nine recorded flights.  Along
    // the vertical the levelling learns the bias from any of these in seconds.
    static constexpr float aBiasSigma_Init_mps2 = 0.05f;
    static constexpr float wBiasSigma_Init_rps = 0.01745f;

    // State variables
    float aBias_mps2_[3];
    float wBias_rps_[3];
    double pEst_D_rrm_[3];
    float vEst_NED_mps_[3];
    float aEst_B_mps2_[3];
    float wEst_B_rps_[3];
    // #386: default-initialized — the FC path always runs init()/
    // setQuaternion() first, but the sim/ECEF path could reach measUpdate()'s
    // cos^4(pitch) gate with garbage euler_BL_rad_ (and dt math with garbage
    // tPrev_us_/timeWeekPrev_) on its very first update.
    // #440: updates skipped because the IMU timestamp didn't advance.
    // A nonzero value in flight means the IMU stream stalled or replayed.
    uint32_t frozen_dt_skips_ = 0;
    uint32_t tPrev_us_ = 0;
    float dt_s_ = 0.0f;
    uint32_t timeWeekPrev_ = 0;
    uint32_t baroTimePrev_ = 0;
    // #459: last fused mag sample time — fuse each unique sample exactly once
    // (the mag delivers ~98 Hz; updateCore ticks ~480 Hz).
    uint32_t magTimePrev_ = 0;
    float euler_BL_rad_[3] = {0.0f, 0.0f, 0.0f};

    // GNSS-acceleration estimate for accelMatchHeadingUpdate: previous GNSS
    // velocity + sample time to difference, and a low-pass on the result
    // (differencing 25 Hz velocity is noisy).
    float    prevGnssVel_NED_[3] = {0,0,0};
    uint32_t prevGnssSampleUs_   = 0;
    bool     haveGnssAccel_      = false;
    float    gnssAccelLP_NE_[2]  = {0,0};   // low-passed world horizontal accel

    // #1135: see setNoseFirstFlight(). Gates both GNSS-derived heading aids.
    bool     noseFirstFlight_    = true;
    // #1580: see underCanopy().  The low-pass runs only past apogee.
    bool     canopy_             = false;
    float    canopyForceLP_      = 0.0f;   // |f|, m/s²

    // The pad's rate update (see setOnPad).  The rest limits are
    // InertialVertical's kRestMeanDps, kRestRateDps and kRestRangeMps2, and
    // OrientationEstimator's acc_tol_ms2 (an uncalibrated accelerometer's
    // offset passes) and dir_tol_deg, block to block.  A block's variance per
    // axis is PAD_RATE_SIGMA0's plus (PAD_RATE_SWAY_K * its rate's rms about
    // its mean)^2: sway at f Hz with that rms swings through at most 0.45/f
    // of it in a second, the most it can move a second's mean rate, and over
    // a pad's blocks the swings cancel.  0.25 is that bound at 1.8 Hz; the
    // 2026-12-13 pad swayed at 2 Hz, 1.4 dps rms about the nose, and the
    // quiet seconds of 18 other pads at 1.6 Hz or faster.  PAD_RATE_SIGMA0
    // is what no sway leaves: the gyro's noise over a second is 0.005 dps.
    static constexpr float PAD_RATE_BLOCK_S        = 1.0f;
    static constexpr float PAD_REST_MEAN_RPS       = 5.0f  * (float)(M_PI / 180.0);
    static constexpr float PAD_REST_RANGE_RPS      = 30.0f * (float)(M_PI / 180.0);
    static constexpr float PAD_REST_F_RANGE_MPS2   = 3.0f;
    static constexpr float PAD_REST_F_TOL_MPS2     = 2.0f;
    static constexpr float PAD_REST_DIR_COS        = 0.99984770f;   // cos(1 deg)
    static constexpr float PAD_RATE_SIGMA0_RPS     = 0.05f * (float)(M_PI / 180.0);
    static constexpr float PAD_RATE_SWAY_K         = 0.25f;
    bool     onPad_              = false;
    bool     levelBiasHold_      = true;    // see setLevelBiasHold
    bool     padRateUpdate_      = true;
    uint32_t padRateBlocks_      = 0;
    uint32_t padRateRejects_     = 0;
    // the block being filled: rates about its first sample, so a float sum
    // keeps the spread
    uint32_t padBlkN_            = 0;
    bool     padBlkHeld_         = false;   // a shock hold fell inside it
    float    padBlkT_s_          = 0.0f;
    float    padBlkW0_[3]        = {0, 0, 0};
    float    padBlkW_[3]         = {0, 0, 0};    // integral of (w - w0) dt
    float    padBlkW2_[3]        = {0, 0, 0};    // integral of (w - w0)^2 dt
    float    padBlkWmin_[3]      = {0, 0, 0};
    float    padBlkWmax_[3]      = {0, 0, 0};
    float    padBlkF_            = 0.0f;         // integral of |f| dt
    float    padBlkFmin_         = 0.0f;
    float    padBlkFmax_         = 0.0f;
    float    padBlkA_[3]         = {0, 0, 0};    // integral of f dt
    // the last full block's mean specific-force direction, the next one's
    // reference (OrientationEstimator's dir_tol_deg: a rail being raised
    // turns it, a bias does not)
    float    padPrevDir_[3]      = {0, 0, 0};
    bool     padHavePrev_        = false;
    void padRateBlockReset() { padBlkN_ = 0; padBlkHeld_ = false; padBlkT_s_ = 0.0f; }
    void padRateReset() { padRateBlockReset(); padHavePrev_ = false; }
    void padRateFeed(const float wMeas[3], const float aMeas[3]);

    // #257/#265 health: counts down (one per timeUpdate) after stabilizeP()
    // repairs a non-finite covariance — a genuine divergence — keeping
    // isHealthy() false while the filter re-converges.
    uint16_t unhealthy_cooldown_ = 0;

    // Shared scalar measurement update: 1-row H with hn nonzero entries
    // (hval[m] at state index hidx[m]).  Computes the gain, applies the full
    // state correction (pos/vel/bias/quat), and updates P in Joseph form
    // exploiting the rank-1 structure of K*H.  Used by the baro-altitude and
    // the three heading updates (mag, GNSS course, accel-match).
    // `gate_gyro_bias` (#508) arms the gyro-bias observability gate. Set it ONLY
    // for measurements that carry ATTITUDE information (the three heading
    // updates) — those are the ones whose inconsistency can be laundered into
    // the bias. Baro measures altitude: its gyro-bias coupling is incidental, and
    // a large baro innovation during a climb is the filter lagging, not a bad
    // measurement, so gating there would fire constantly for no reason.
    // k_zero_mask: bit i zeroes K[i], so the correction never reaches state i.
    // Joseph form is valid for ANY gain, so P stays consistent and a masked
    // state's covariance is simply not reduced — it is reported as
    // unobserved, which is what it is.  Same device the #508 gyro-bias gate
    // uses on K[12..14]; see zeroVelocityUpdate for the #1418 use.
    void applyScalarMeasUpdate(const int* hidx, const float* hval, int hn,
                               float y, float R, float s_min,
                               bool gate_gyro_bias = false,
                               uint16_t k_zero_mask = 0);

    // Kalman matrices
    float quat_BL_[4];
    float T_B2NED[3][3];
    float x[15];
    float P_[15][15];
    // (GNSS H = [I6 | 0] is exploited structurally in measUpdate — no stored H.)
    float Rw_[12][12];
    float R_[6][6];
    float Gs_[15][12];
    float Fs_[15][15];

    // Constants
    // Nominal 1 g, for the accel-validity window only.  The mechanization and
    // the levelling reference use g_mps2_ (#1530).
    static constexpr float G_NOMINAL = 9.807f;
    // WGS84 normal-gravity parameters (NIMA TR8350.2): equatorial gravity,
    // Somigliana constant, flattening, and m = w²a²b/GM.
    static constexpr double WGS84_GE = 9.7803253359;
    static constexpr double WGS84_K  = 0.00193185265241;
    static constexpr double WGS84_F  = 1.0 / 298.257223563;
    static constexpr double WGS84_M  = 0.00344978650684;
    static constexpr double ECC2 = 0.0066943799901;
    static constexpr float EARTH_RADIUS = 6378137.0f;
    static constexpr float RAD2DEG = 180.0f / M_PI;
    static constexpr float DEG2RAD = M_PI / 180.0f;

    // Baro measurement noise variance (2m sigma)^2 at rest; #1579 adds the
    // static port's share with dynamic pressure (see baroMeasUpdate()).
    float R_baro_ = 4.0f;

    // #1530: WGS84 normal gravity at the current position estimate, refreshed
    // every tick by refreshGravity().  Used by the propagation, the levelling
    // reference (accelMeasUpdate) and the gravity gradient Fs_[5][2] alike, so
    // the pad levelling cannot park a gravity mismatch in the accel bias.
    float g_mps2_ = G_NOMINAL;

    // GPS measurement noise scale (1.0 = nominal, >1 during recovery)
    float gpsNoiseScale_ = 1.0f;
    // GnssAscentGate: GNSS altitude + vertical velocity not fused while set.
    // Owned by the caller (set every tick), so init() leaves it alone.
    bool  gnssVerticalHeldOut_ = false;
    // #1418: landed zero-velocity update — whether one has fired since the
    // verdict was raised, when the next may fire, and how many this run.
    bool     zupt_armed_   = false;
    uint32_t zupt_next_us_ = 0;
    uint32_t zupt_count_   = 0;

    // Accel gravity-reference measurement noise variance (sigma m/s²)^2
    float R_accel_ = 0.25f;

    // Mag heading-only Kalman measurement noise variance FLOOR (rad²; ~3°
    // sigma) — the level-attitude base, which also absorbs calibration
    // residuals. #480: the effective R is computed per sample in
    // magMeasUpdate from the tilt geometry (accel roll noise leaking the
    // vertical field into the heading), floored here and capped below.
    float R_mag_ = 0.0027f;
    // Cap on the per-sample mag R (rad²; ~14° sigma). Near exact vertical the
    // propagated noise diverges (roll unobservable from accel); the cap keeps
    // the pad heading usable — converging over seconds instead of never —
    // while staying ~5x more honest there than the old 3° constant. The SIL
    // honesty evidence (#480) constrains attitudes up to the ~85° rail, where
    // the propagation (~6.7°) rules and this cap is far from binding.
    float R_mag_ceiling_ = 0.06f;
    // Physical 1σ inputs for the #480 propagation. Mag: IIS2MDC RMS noise
    // (~0.4 µT) plus margin. Accel: ISM6 low-g noise density integrated over
    // the AHRS bandwidth plus pad vibration margin.
    float sigma_mag_uT_ = 0.5f;
    float sigma_accel_mps2_ = 0.05f;

    // ── #1304 magnetometer reference + verdict ──────────────────────────
    float magRef_NED_uT_[3] = {0.0f, 0.0f, 0.0f};
    float magRefTotal_uT_    = 0.0f;
    bool  magRefValid_       = false;
    // 0.15 → a sample may sit 15 % off the model's total intensity. At BARC's
    // ~50 µT that is 7.5 µT, which bounds the residual hard iron to the same,
    // and the per-sample R below charges for whatever discrepancy is actually
    // seen, so a marginal sample is fused weakly rather than at full weight.
    float magMagTolFrac_     = 0.15f;
    float magMagErr_uT_      = 0.0f;
    bool  magCalSuspect_     = false;
    bool  magCalKnown_       = false;   // #1788: setMagCalibration() has been called
    bool  magCalApplied_     = false;   //   and the magnetometer's hard iron is out
    uint32_t magFusedCount_    = 0;
    uint32_t magRejectedCount_ = 0;

    // #1281/#1282: both GNSS heading aids default OFF — see setGnssHeadingAids().
    GnssHeadingAids gnssHeadingAids_ = GnssHeadingAids::Off;

    // Magnetic declination (rad, EAST-positive); added to the measured magnetic
    // heading to yield a true-north heading.  Set from GPS+WMM at fix; 0 until.
    float declination_rad_ = 0.0f;

    // P diagonal clamping — prevents float32 overflow when states are
    // unobservable (e.g. no GPS fix on bench).  Caps are well above
    // initial P so they never fire during normal GNSS-aided operation.
    static constexpr float P_MAX_POS   = 1e8f;   // ~10 km sigma
    static constexpr float P_MAX_VEL   = 1e4f;   // ~100 m/s sigma
    static constexpr float P_MAX_ATT   = 10.0f;   // ~180 deg sigma
    static constexpr float P_MAX_ABIAS = 10.0f;   // ~3 m/s² sigma
    static constexpr float P_MAX_GBIAS = 0.01f;   // ~6 deg/s sigma

    // ── #508: gyro-bias observability gate + physical bound ──────────────
    //
    // Gyro bias is a PHYSICAL sensor parameter: the ISM6's zero-rate offset is
    // ~±1 dps typical, a few dps over temperature. It is observable ONLY through
    // slow, CONSISTENT attitude drift — a large transient innovation carries no
    // gyro-bias information at all; it means the attitude is off, or the
    // measurement is bad (pad bump, wind sway, a steel rail deflecting the mag,
    // a stale hard-iron cal, a wrong mounting setting).
    //
    // But accel/mag are the only updates that touch attitude, and K = P·Hᵀ·S⁻¹
    // is 15×N — so the correction reaches gyro bias through the attitude↔bias
    // cross-covariance whether or not H names those columns. Unlike the GNSS
    // update (NIS-gated since #174), accel/mag had NO consistency test, so an
    // inconsistent measurement was laundered straight into the bias state.
    // Observed on the bench: -190 dps, ~100x beyond anything physical. Because
    // accel/mag updates are gated off in flight, whatever the bias holds at
    // launch is FROZEN IN and integrates into attitude for the whole ascent.
    //
    // Fix: when the innovation is inconsistent with the state (NIS above the
    // gate), zero ONLY the gyro-bias rows of K. Attitude still corrects in full
    // — so genuinely re-orienting the rocket on the rail still works — but the
    // bias cannot absorb the inconsistency. Joseph form is valid for ANY gain,
    // not just the optimal one, so P stays consistent and PSD; and since those
    // rows are zeroed, the bias covariance is NOT reduced, so the filter
    // correctly reports that it has not learned the bias.
    //
    // Thresholds are deliberately generous — they must not fire in normal
    // operation, only on the wild innovations that indicate a bad measurement.
    // Reference: R_accel_ = 0.25 (σ ≈ 0.5 m/s²). A legitimate 5° pad tilt gives
    // NIS ≈ 3 (passes); the 81° frame step gives NIS ≈ 380 (trips).
    // Chi-squared 99.9% thresholds for the innovation's DOF — a textbook NIS
    // gate, not a tuned number. A legitimate 5° pad tilt sits at NIS ≈ 3 (passes);
    // the 81° frame step is ≈ 380 (trips).
    static constexpr float GBIAS_GATE_NIS_VEC    = 16.27f;  // chi2(3, 0.999)
    static constexpr float GBIAS_GATE_NIS_SCALAR = 10.83f;  // chi2(1, 0.999)

    // The gate LATCHES. Cutting the coupling only while NIS is above threshold
    // is not enough: as the attitude slews toward a genuinely new gravity vector
    // the innovation shrinks back under the gate, and the filter then absorbs the
    // remaining "attitude moved but the gyro reported nothing" discrepancy into
    // the bias — which is precisely the laundering we are trying to stop. So once
    // a trip occurs, hold the bias coupling cut until the measurements have been
    // consistent for a dwell, i.e. until the slew has finished. Sized to comfortably
    // outlast the accel update's attitude time constant.
    static constexpr uint32_t GBIAS_GATE_HOLD_US = 2000000u;   // 2 s
    // #572: store the TRIP time and compare elapsed, not an absolute
    // "hold-until" deadline. The old `tPrev_us_ < hold_until` broke across
    // the uint32 microsecond wrap (~71.6 min) twice over: a trip within 2 s
    // of the wrap computed a small hold_until so the hold dropped instantly,
    // and long after any trip the wrapped tPrev_us_ dipped BELOW the stale
    // nonzero hold_until, spuriously re-holding the coupling cut. Elapsed
    // arithmetic is wrap-safe, and the armed flag disarms on expiry so a
    // stale trip time can't re-trigger 71 minutes later.
    uint32_t gbias_gate_trip_us_ = 0;
    bool     gbias_gate_armed_   = false;

    // True while the gyro-bias coupling is held cut (gate tripped recently).
    inline bool gyroBiasGateHeld() {
        if (!gbias_gate_armed_) return false;
        if ((uint32_t)(tPrev_us_ - gbias_gate_trip_us_) >= GBIAS_GATE_HOLD_US) {
            gbias_gate_armed_ = false;   // expired — disarm so wrap can't re-hold
            return false;
        }
        return true;
    }
    // Arm/refresh the hold and count the trip.
    inline void tripGyroBiasGate() {
        ++gbias_gate_trips_;
        gbias_gate_armed_   = true;
        gbias_gate_trip_us_ = tPrev_us_;
    }

    // Hard physical bound on the gyro-bias state (rad/s). A backstop: no
    // estimate outside a real gyro's envelope is a bias, whatever path produced
    // it. ±10 dps is ~5-10x the ISM6 spec — generous enough never to clip a
    // genuine bias, tight enough that no path can reach -190 dps.
    static constexpr float GYRO_BIAS_MAX_RPS = 10.0f * (float)(M_PI / 180.0);

    // Clamp the gyro-bias state into its physical envelope. Called after every
    // state correction. Counts clips so the pre-launch scorecard can see that
    // the estimator has been driven somewhere impossible (#508).
    inline void clampGyroBias() {
        for (int i = 0; i < 3; ++i) {
            if (wBias_rps_[i] >  GYRO_BIAS_MAX_RPS) {
                wBias_rps_[i] =  GYRO_BIAS_MAX_RPS; ++gbias_clip_count_;
            } else if (wBias_rps_[i] < -GYRO_BIAS_MAX_RPS) {
                wBias_rps_[i] = -GYRO_BIAS_MAX_RPS; ++gbias_clip_count_;
            }
        }
    }

    uint32_t gbias_gate_trips_ = 0;   // updates whose gyro-bias coupling was cut
    uint32_t gbias_clip_count_ = 0;   // times the bound actually bit

    // ── #1190 shock gate (documented on the public API above) ──────────────
    uint32_t shock_settle_us_     = 50000u;
    uint32_t shock_trip_us_       = 0;       // stamp of the last tripped update
    bool     shock_hold_armed_    = false;   // inside the settle window of a trip
    bool     shock_hold_active_   = false;   // the last update held the quaternion
    float    shock_held_s_        = 0.0f;    // length of the current hold, for the variance growth
    uint32_t shock_gate_trips_    = 0;
    uint32_t shock_hold_ticks_    = 0;
    // The rate the vehicle is allowed to have reached unobserved while held.
    // Outside the burst the 2026-08-29 boost never exceeded 200 dps of gyro
    // norm and the real low-frequency motion was a few deg/s; 100 dps over
    // that whole 120 ms burst is a 12° (1σ) hole, under the scorecard's
    // EKF_ATT_VAR_OK.
    static constexpr float SHOCK_HOLD_RATE_SIGMA_RPS = 100.0f * (float)(M_PI / 180.0);

    // Helper methods
    void Quat2Euler(float q[4], float euler[3]);

    inline void ecefToLla(double x, double y, double z,
                          double &lat_deg, double &lon_deg, double &alt_m) {
        static constexpr double a = 6378137.0;
        static constexpr double e2 = 6.69437999014e-3;
        double lon = std::atan2(y, x);
        double p = std::sqrt(x*x + y*y);
        double b = a * std::sqrt(1.0 - e2);
        double ep2 = (a*a - b*b) / (b*b);
        double theta = std::atan2(z * a, p * b);
        double sin_th = std::sin(theta), cos_th = std::cos(theta);
        double lat = std::atan2(z + ep2*b*sin_th*sin_th*sin_th,
                                p - e2*a*cos_th*cos_th*cos_th);
        double N = a / std::sqrt(1.0 - e2*std::sin(lat)*std::sin(lat));
        double alt = p / std::cos(lat) - N;
        lat_deg = lat * 180.0 / M_PI;
        lon_deg = lon * 180.0 / M_PI;
        alt_m = alt;
    }

    inline void ecefVelToEnu(double vx, double vy, double vz,
                             double lat_deg, double lon_deg,
                             double& ve, double& vn, double& vu) {
        double phi = lat_deg * M_PI / 180.0;
        double lam = lon_deg * M_PI / 180.0;
        double sphi = std::sin(phi), cphi = std::cos(phi);
        double slam = std::sin(lam), clam = std::cos(lam);
        ve = -slam*vx + clam*vy;
        vn = -sphi*clam*vx - sphi*slam*vy + cphi*vz;
        vu = cphi*clam*vx + cphi*slam*vy + sphi*vz;
    }

    // Quat2DCM: produces the NED-to-body DCM from a body-to-NED quaternion.
    inline void Quat2DCM(float DCM[3][3], float q[4]) {
        DCM[0][0] = 1.0f - 2.0f*(q[2]*q[2]+q[3]*q[3]);
        DCM[0][1] = 2.0f*(q[1]*q[2]+q[0]*q[3]);
        DCM[0][2] = 2.0f*(q[1]*q[3]-q[0]*q[2]);
        DCM[1][0] = 2.0f*(q[1]*q[2]-q[0]*q[3]);
        DCM[1][1] = 1.0f - 2.0f*(q[1]*q[1]+q[3]*q[3]);
        DCM[1][2] = 2.0f*(q[2]*q[3]+q[0]*q[1]);
        DCM[2][0] = 2.0f*(q[1]*q[3]+q[0]*q[2]);
        DCM[2][1] = 2.0f*(q[2]*q[3]-q[0]*q[1]);
        DCM[2][2] = 1.0f - 2.0f*(q[1]*q[1]+q[2]*q[2]);
    }

    inline void EarthRad(double lat, double *Rew, double *Rns) {
        double denom = std::fabs(1.0 - ECC2*std::sin(lat)*std::sin(lat));
        double sqrt_denom = std::sqrt(denom);
        *Rew = EARTH_RADIUS / sqrt_denom;
        *Rns = EARTH_RADIUS * (1 - ECC2) / (denom * sqrt_denom);
    }

    inline void NED2D_Rate(double pDot_D[3], float v_NED[3], double pRef_D[3]) {
        double Rew, Rns;
        EarthRad(pRef_D[0], &Rew, &Rns);
        pDot_D[0] = v_NED[0] / (Rns + pRef_D[2]);
        pDot_D[1] = v_NED[1] / ((Rew + pRef_D[2]) * std::cos(pRef_D[0]));
        pDot_D[2] = -v_NED[2];
    }

    inline void Skew(float C[3][3], float w[3]) {
        C[0][0]=0;     C[0][1]=-w[2]; C[0][2]=w[1];
        C[1][0]=w[2];  C[1][1]=0;     C[1][2]=-w[0];
        C[2][0]=-w[1]; C[2][1]=w[0];  C[2][2]=0;
    }

    inline void multiplyMatrix3x3(const float A[3][3], const float B[3][3], float R[3][3]) {
        for (int i=0;i<3;i++)
            for (int j=0;j<3;j++) {
                R[i][j]=0;
                for (int k=0;k<3;k++) R[i][j]+=A[i][k]*B[k][j];
            }
    }

    inline void TransE2NED(float T[3][3], double pRef_D[3]) {
        T[0][0]=-std::sin(pRef_D[0])*std::cos(pRef_D[1]);
        T[0][1]=-std::sin(pRef_D[0])*std::sin(pRef_D[1]);
        T[0][2]=std::cos(pRef_D[0]);
        T[1][0]=-std::sin(pRef_D[1]);
        T[1][1]=std::cos(pRef_D[1]);
        T[1][2]=0.0f;
        T[2][0]=-std::cos(pRef_D[0])*std::cos(pRef_D[1]);
        T[2][1]=-std::cos(pRef_D[0])*std::sin(pRef_D[1]);
        T[2][2]=-std::sin(pRef_D[0]);
    }

    inline void D2E(double p_E[3], double p_D[3]) {
        double sinlat=std::sin(p_D[0]), coslat=std::cos(p_D[0]);
        double coslon=std::cos(p_D[1]), sinlon=std::sin(p_D[1]);
        double alt=p_D[2];
        double denom=std::fabs(1.0-ECC2*sinlat*sinlat);
        double Rew=EARTH_RADIUS/std::sqrt(denom);
        p_E[0]=(Rew+alt)*coslat*coslon;
        p_E[1]=(Rew+alt)*coslat*sinlon;
        p_E[2]=(Rew*(1.0-ECC2)+alt)*sinlat;
    }

    inline void multiplyQuaternions(const float q1[4], const float q2[4], float q3[4]) {
        q3[0]=q1[0]*q2[0]-q1[1]*q2[1]-q1[2]*q2[2]-q1[3]*q2[3];
        q3[1]=q1[0]*q2[1]+q1[1]*q2[0]+q1[2]*q2[3]-q1[3]*q2[2];
        q3[2]=q1[0]*q2[2]-q1[1]*q2[3]+q1[2]*q2[0]+q1[3]*q2[1];
        q3[3]=q1[0]*q2[3]+q1[1]*q2[2]-q1[2]*q2[1]+q1[3]*q2[0];
    }

    inline void normalizeQuaternion(const float qi[4], float qo[4]) {
        float m=std::sqrt(qi[0]*qi[0]+qi[1]*qi[1]+qi[2]*qi[2]+qi[3]*qi[3]);
        if (m > 1e-10f) {
            float inv_m = 1.0f / m;
            qo[0]=qi[0]*inv_m; qo[1]=qi[1]*inv_m; qo[2]=qi[2]*inv_m; qo[3]=qi[3]*inv_m;
        } else {
            // Degenerate — reset to identity
            qo[0]=1.0f; qo[1]=0.0f; qo[2]=0.0f; qo[3]=0.0f;
        }
    }

    inline bool invertMatrix6x6(const float* A, float* result) {
        float temp[6][12]={};
        for (int i=0;i<6;++i)
            for (int j=0;j<6;++j) {
                temp[i][j]=A[i*6+j];
                temp[i][j+6]=(i==j)?1.0f:0.0f;
            }
        for (int i=0;i<6;++i) {
            // Partial pivoting: find the row with the largest absolute pivot
            int max_row = i;
            float max_val = std::fabs(temp[i][i]);
            for (int r=i+1;r<6;++r) {
                float v = std::fabs(temp[r][i]);
                if (v > max_val) { max_val = v; max_row = r; }
            }
            if (max_val < 1e-20f) return false;  // singular
            // Swap rows if needed
            if (max_row != i) {
                for (int j=0;j<12;++j) {
                    float t = temp[i][j];
                    temp[i][j] = temp[max_row][j];
                    temp[max_row][j] = t;
                }
            }
            float pivot=temp[i][i];
            for (int j=0;j<12;++j) temp[i][j]/=pivot;
            for (int k=0;k<6;++k) {
                if (k!=i) {
                    float factor=temp[k][i];
                    for (int j=0;j<12;++j) temp[k][j]-=factor*temp[i][j];
                }
            }
        }
        for (int i=0;i<6;++i)
            for (int j=0;j<6;++j) result[i*6+j]=temp[i][j+6];
        return true;
    }

    inline bool invertMatrix3x3(const float A[9], float result[9]) {
        float a=A[0], b=A[1], c=A[2];
        float d=A[3], e=A[4], f=A[5];
        float g=A[6], h=A[7], i=A[8];
        float det = a*(e*i-f*h) - b*(d*i-f*g) + c*(d*h-e*g);
        if (std::fabs(det) < 1e-20f) return false;
        float inv_det = 1.0f / det;
        result[0] = (e*i-f*h)*inv_det;
        result[1] = (c*h-b*i)*inv_det;
        result[2] = (b*f-c*e)*inv_det;
        result[3] = (f*g-d*i)*inv_det;
        result[4] = (a*i-c*g)*inv_det;
        result[5] = (c*d-a*f)*inv_det;
        result[6] = (d*h-e*g)*inv_det;
        result[7] = (b*g-a*h)*inv_det;
        result[8] = (a*e-b*d)*inv_det;
        return true;
    }
};
