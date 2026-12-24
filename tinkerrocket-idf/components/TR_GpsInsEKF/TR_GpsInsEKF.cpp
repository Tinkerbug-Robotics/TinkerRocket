// GPS/INS Fusion EKF — shared library for flight computer and simulation.
//
// Refactored: Mahony AHRS removed. EKF handles quaternion propagation,
// accelerometer gravity reference, and magnetometer heading correction.

#include "TR_GpsInsEKF.h"
// Bench profiler laps (-DTR_LOOP_PROFILE=1 on the flight computer): the
// ekf.* sections of its report. Nothing at all otherwise, host builds included.
#if defined(TR_LOOP_PROFILE) && TR_LOOP_PROFILE
#include "tr_loop_profile.h"
#else
#define TR_LP_LAP(s) ((void)0)
#endif

GpsInsEKF::GpsInsEKF() {
    // (The GNSS observation matrix H = [I6 | 0] is exploited structurally in
    // measUpdate rather than stored and multiplied densely.)

    // Process noise Rw — 12x12
    std::memset(Rw_, 0, sizeof(Rw_));
    Rw_[0][0]=aNoiseSigma_mps2*aNoiseSigma_mps2;
    Rw_[1][1]=aNoiseSigma_mps2*aNoiseSigma_mps2;
    Rw_[2][2]=aNoiseSigma_mps2*aNoiseSigma_mps2;
    Rw_[3][3]=wNoiseSigma_rps*wNoiseSigma_rps;
    Rw_[4][4]=wNoiseSigma_rps*wNoiseSigma_rps;
    Rw_[5][5]=wNoiseSigma_rps*wNoiseSigma_rps;
    Rw_[6][6]=2.0f*(aMarkovSigma_mps2*aMarkovSigma_mps2)/aMarkovTau_s;
    Rw_[7][7]=2.0f*(aMarkovSigma_mps2*aMarkovSigma_mps2)/aMarkovTau_s;
    Rw_[8][8]=2.0f*(aMarkovSigma_mps2*aMarkovSigma_mps2)/aMarkovTau_s;
    Rw_[9][9]=2.0f*(wMarkovSigma_rps*wMarkovSigma_rps)/wMarkovTau_s;
    Rw_[10][10]=2.0f*(wMarkovSigma_rps*wMarkovSigma_rps)/wMarkovTau_s;
    Rw_[11][11]=2.0f*(wMarkovSigma_rps*wMarkovSigma_rps)/wMarkovTau_s;

    // Observation noise R — 6x6
    std::memset(R_, 0, sizeof(R_));
    R_[0][0]=pNoiseSigma_NE_m*pNoiseSigma_NE_m;
    R_[1][1]=pNoiseSigma_NE_m*pNoiseSigma_NE_m;
    R_[2][2]=pNoiseSigma_D_m*pNoiseSigma_D_m;
    R_[3][3]=vNoiseSigma_NE_mps*vNoiseSigma_NE_mps;
    R_[4][4]=vNoiseSigma_NE_mps*vNoiseSigma_NE_mps;
    R_[5][5]=vNoiseSigma_D_mps*vNoiseSigma_D_mps;

    // Initial covariance P and the run-scoped state (#834 item 5) — one
    // definition, shared by the constructor and every init().
    resetFilterState();

    // Gs — 15x12
    std::memset(Gs_, 0, sizeof(Gs_));
    Gs_[6][3]=-0.5f; Gs_[7][4]=-0.5f; Gs_[8][5]=-0.5f;
    Gs_[9][6]=1; Gs_[10][7]=1; Gs_[11][8]=1;
    Gs_[12][9]=1; Gs_[13][10]=1; Gs_[14][11]=1;

    // Fs — 15x15
    std::memset(Fs_, 0, sizeof(Fs_));
    Fs_[0][3]=1; Fs_[1][4]=1; Fs_[2][5]=1;
    // #1154 item 1: the sign was negative, which models the vertical channel
    // as DECAYING when it is physically unstable.  The error-state convention
    // is fixed by how corrections are applied — measUpdate() forms y[2] on NED
    // down and applies pEst_D_rrm_[2] -= xk[2], so x2 = delta(down) =
    // -delta(altitude).  With g(h) = g0(1 - 2h/R) and h = -D, g(D) =
    // g0(1 + 2D/R), hence d(vdot_D)/d(D) = +2g0/R.
    //
    // #1530: the propagation now uses WGS84 normal gravity, which carries this
    // gradient, so the Jacobian and the state agree.  refreshGravity() keeps
    // it at +2γ/R for the current γ; this is the value before the first fix.
    Fs_[5][2]=+2.0f*g_mps2_/EARTH_RADIUS;
    Fs_[6][12]=-0.5f; Fs_[7][13]=-0.5f; Fs_[8][14]=-0.5f;
    Fs_[9][9]=-1.0f/aMarkovTau_s;
    Fs_[10][10]=-1.0f/aMarkovTau_s;
    Fs_[11][11]=-1.0f/aMarkovTau_s;
    Fs_[12][12]=-1.0f/wMarkovTau_s;
    Fs_[13][13]=-1.0f/wMarkovTau_s;
    Fs_[14][14]=-1.0f/wMarkovTau_s;

    // Zero state vectors
    std::memset(aBias_mps2_, 0, sizeof(aBias_mps2_));
    std::memset(wBias_rps_, 0, sizeof(wBias_rps_));
    pEst_D_rrm_[0]=0; pEst_D_rrm_[1]=0; pEst_D_rrm_[2]=0;
    std::memset(vEst_NED_mps_, 0, sizeof(vEst_NED_mps_));
    std::memset(aEst_B_mps2_, 0, sizeof(aEst_B_mps2_));
    std::memset(wEst_B_rps_, 0, sizeof(wEst_B_rps_));
    std::memset(quat_BL_, 0, sizeof(quat_BL_));
    std::memset(x, 0, sizeof(x));

    // Initial quaternion: nose-up vertical rocket (FRD body frame)
    // Body X (nose) → NED Up (-D), Body Y (right) → East, Body Z (down) → North.
    // +90° rotation about Y: q = [cos(45°), 0, sin(45°), 0]
    quat_BL_[0] = 0.707107f; quat_BL_[1] = 0.0f;
    quat_BL_[2] = 0.707107f; quat_BL_[3] = 0.0f;
}

// ─── Filter reset ───────────────────────────────────────────────────

// Restore everything that describes a PARTICULAR run, as opposed to the
// sensor-noise configuration (Rw_, R_, Gs_) which never changes.
//
// #834 item 5: initCore() re-seeded position, velocity, gyro bias and the
// quaternion but left P_ and aBias_mps2_ exactly as the previous run had
// converged them, so init() was never the "re-init from scratch" that
// main.cpp claims when it clears ekf_initialized after a board->rocket
// orientation change.  The accel bias is estimated in the BODY frame, so
// permuting the axes 90 deg leaves a converged bias applied to the wrong
// axis — and because P_[9..11] stayed tight, the filter needed tens of
// seconds to unlearn it while accelMeasUpdate() tilted the attitude solution
// with it.  Accel and mag updates are gated off for the whole ascent, so
// whatever that leaves is frozen in for the flight.
//
// Safe against reboot recovery: setState() restores P_ and aBias_mps2_ from
// the snapshot, and the FC only reaches init() when !ekf_initialized, which a
// successful recovery has already set true.
void GpsInsEKF::resetFilterState() {
    std::memset(P_, 0, sizeof(P_));
    P_[0][0]=pErrSigma_Init_m*pErrSigma_Init_m;
    P_[1][1]=pErrSigma_Init_m*pErrSigma_Init_m;
    P_[2][2]=pErrSigma_Init_m*pErrSigma_Init_m;
    P_[3][3]=vErrSigma_Init_mps*vErrSigma_Init_mps;
    P_[4][4]=vErrSigma_Init_mps*vErrSigma_Init_mps;
    P_[5][5]=vErrSigma_Init_mps*vErrSigma_Init_mps;
    P_[6][6]=attErrSigma_Init_rad*attErrSigma_Init_rad;
    P_[7][7]=attErrSigma_Init_rad*attErrSigma_Init_rad;
    P_[8][8]=hdgErrSigma_Init_rad*hdgErrSigma_Init_rad;
    P_[9][9]=aBiasSigma_Init_mps2*aBiasSigma_Init_mps2;
    P_[10][10]=aBiasSigma_Init_mps2*aBiasSigma_Init_mps2;
    P_[11][11]=aBiasSigma_Init_mps2*aBiasSigma_Init_mps2;
    P_[12][12]=wBiasSigma_Init_rps*wBiasSigma_Init_rps;
    P_[13][13]=wBiasSigma_Init_rps*wBiasSigma_Init_rps;
    P_[14][14]=wBiasSigma_Init_rps*wBiasSigma_Init_rps;

    // Body-frame bias: meaningless once the body frame has been redefined.
    aBias_mps2_[0] = aBias_mps2_[1] = aBias_mps2_[2] = 0.0f;

    // The other two members with no default initializer in the header. Same
    // argument as aBias_mps2_ above on re-init — they describe a body frame
    // that no longer exists — and the same argument on FIRST construction:
    // without this a freshly built filter returns whatever was on the stack
    // through getAccelEst() / getRotRateEst(). Latent today (neither accessor
    // has a caller yet), which is exactly why it is worth closing now rather
    // than leaving for whoever adds the first one.
    aEst_B_mps2_[0] = aEst_B_mps2_[1] = aEst_B_mps2_[2] = 0.0f;
    wEst_B_rps_[0]  = wEst_B_rps_[1]  = wEst_B_rps_[2]  = 0.0f;

    // Derived and cadence state that refers to a run which has ended.
    unhealthy_cooldown_ = 0;
    magTimePrev_        = 0;
    baroTimePrev_       = 0;
    prevGnssSampleUs_   = 0;
    magFusedCount_      = 0;
    magRejectedCount_   = 0;
    haveGnssAccel_      = false;
    prevGnssVel_NED_[0] = prevGnssVel_NED_[1] = prevGnssVel_NED_[2] = 0.0f;
    gnssAccelLP_NE_[0]  = gnssAccelLP_NE_[1]  = 0.0f;
    frozen_dt_skips_    = 0;
    zupt_armed_         = false;   // #1418
    canopy_             = false;   // #1580
    canopyForceLP_      = 0.0f;
    zupt_next_us_       = 0;
    zupt_count_         = 0;
    dt_s_               = 0.0f;
    euler_BL_rad_[0] = euler_BL_rad_[1] = euler_BL_rad_[2] = 0.0f;

    // #1190: a hold belongs to the run that tripped it.  The thresholds are
    // configuration and survive, like declination_rad_.
    shock_trip_us_     = 0;
    shock_hold_armed_  = false;
    shock_hold_active_ = false;
    shock_held_s_      = 0.0f;
    shock_gate_trips_  = 0;
    shock_hold_ticks_  = 0;

    // The pad's rate update: a block and the counts belong to the run; whether
    // the rocket is on the pad, and the switch, are the caller's and survive.
    padRateReset();
    padRateBlocks_  = 0;
    padRateRejects_ = 0;
}

// ─── Init: shared core ──────────────────────────────────────────────

void GpsInsEKF::initCore(EkfIMUData imu_data,
                         EkfMagData mag_data,
                         double pMeas_D_rrm[3],
                         float vMeas_NED[3],
                         uint32_t gnss_time_us) {
    resetFilterState();   // #834 item 5 — make init() actually from scratch
    tPrev_us_ = imu_data.time_us;
    timeWeekPrev_ = gnss_time_us;

    float wMeas[3] = {(float)(imu_data.gyro_x*DEG2RAD),
                      (float)(imu_data.gyro_y*DEG2RAD),
                      (float)(imu_data.gyro_z*DEG2RAD)};

    pEst_D_rrm_[0]=pMeas_D_rrm[0]; pEst_D_rrm_[1]=pMeas_D_rrm[1]; pEst_D_rrm_[2]=pMeas_D_rrm[2];
    vEst_NED_mps_[0]=vMeas_NED[0]; vEst_NED_mps_[1]=vMeas_NED[1]; vEst_NED_mps_[2]=vMeas_NED[2];
    refreshGravity();

    // Coarse "assume stationary" seed: whatever the gyro reads at init IS the
    // bias. #508: that is unbounded — init while the vehicle is being handled or
    // rotated and the rate is baked straight into the bias state. Clamp it into
    // the physical envelope, and start the health counters clean.
    gbias_gate_trips_ = 0;
    gbias_clip_count_ = 0;
    gbias_gate_armed_   = false;   // #572: trip-time + armed flag (wrap-safe hold)
    gbias_gate_trip_us_ = 0;
    wBias_rps_[0]=wMeas[0]; wBias_rps_[1]=wMeas[1]; wBias_rps_[2]=wMeas[2];
    clampGyroBias();

    // Initial quaternion: nose-up vertical (same as constructor)
    quat_BL_[0] = 0.707107f; quat_BL_[1] = 0.0f;
    quat_BL_[2] = 0.707107f; quat_BL_[3] = 0.0f;

    float T_NED2B[3][3];
    Quat2DCM(T_NED2B, quat_BL_);
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) T_B2NED[j][i]=T_NED2B[i][j];
}

// ─── Init: ECEF path (simulation) ──────────────────────────────────

void GpsInsEKF::init(EkfIMUData imu_data, EkfGNSSData gnss_data, EkfMagData mag_data) {
    double pMeas_D_rrm[3];
    ecefToLla(gnss_data.ecef_x, gnss_data.ecef_y, gnss_data.ecef_z,
              pMeas_D_rrm[0], pMeas_D_rrm[1], pMeas_D_rrm[2]);
    pMeas_D_rrm[0] *= DEG2RAD;
    pMeas_D_rrm[1] *= DEG2RAD;

    double ve, vn, vu;
    ecefVelToEnu(gnss_data.ecef_vx, gnss_data.ecef_vy, gnss_data.ecef_vz,
                 pMeas_D_rrm[0]*RAD2DEG, pMeas_D_rrm[1]*RAD2DEG, ve, vn, vu);
    float vMeas_NED[3] = {(float)vn, (float)ve, (float)-vu};

    initCore(imu_data, mag_data, pMeas_D_rrm, vMeas_NED, gnss_data.time_us);
}

// ─── Init: LLA path (flight computer) ──────────────────────────────

void GpsInsEKF::init(EkfIMUData imu_data, EkfGNSSDataLLA gnss_data, EkfMagData mag_data) {
    double pMeas_D_rrm[3] = {gnss_data.lat_rad, gnss_data.lon_rad, gnss_data.alt_m};
    float vMeas_NED[3] = {gnss_data.vel_n_mps, gnss_data.vel_e_mps, gnss_data.vel_d_mps};

    initCore(imu_data, mag_data, pMeas_D_rrm, vMeas_NED, gnss_data.time_us);
}

// ─── Update: shared core ────────────────────────────────────────────

void GpsInsEKF::updateCore(bool use_ahrs_acc,
                           EkfIMUData imu_data,
                           EkfMagData mag_data,
                           double pMeas_D_rrm[3],
                           float vMeas_NED[3],
                           uint32_t gnss_time_us) {
    // 1. Compute dt
    uint32_t t_us = imu_data.time_us;
    // #440: a repeated/frozen IMU timestamp means no new time has provably
    // elapsed — a stalled sensor, a wedged I2C read, or a replayed frame.
    // The floor below used to rewrite dt=0 to 2 ms, re-integrating the SAME
    // sample as if time had passed: velocity/attitude drifted while
    // isHealthy() stayed true, feeding control a confidently wrong state.
    // Skip the tick entirely — the filter HOLDS its state through a stall
    // (the caller's raw-gyro fallbacks own control when the IMU is stale,
    // #262/#270). The floor below still handles small-but-real dts.
    if (t_us == tPrev_us_) {
        ++frozen_dt_skips_;
        return;
    }
    dt_s_ = ((float)(t_us - tPrev_us_)) / 1e6f;
    tPrev_us_ = t_us;
    if (dt_s_ > 0.1f) dt_s_ = 0.1f;
    if (dt_s_ < 0.0005f) dt_s_ = 0.002f;  // Floor at 0.5ms; use 2ms default (500 Hz)

    // 2. Convert sensor data
    float wMeas[3] = {(float)(imu_data.gyro_x*DEG2RAD),
                      (float)(imu_data.gyro_y*DEG2RAD),
                      (float)(imu_data.gyro_z*DEG2RAD)};
    float aMeas[3] = {(float)imu_data.acc_x, (float)imu_data.acc_y, (float)imu_data.acc_z};
    float magMeas[3] = {(float)mag_data.mag_x, (float)mag_data.mag_y, (float)mag_data.mag_z};

    // 3. Magnetometer validity (#1304).  With a WMM reference this asks the
    //    only attitude-free question worth asking — does the measured field
    //    have the magnitude the model says it should have here? — which is a
    //    direct bound on the leftover hard iron.  Without a reference (no fix
    //    yet) it falls back to the legacy 15–80 µT window.
    bool mag_valid = true;
    {
        const float mag_sq = magMeas[0]*magMeas[0] + magMeas[1]*magMeas[1]
                           + magMeas[2]*magMeas[2];
        if (!std::isfinite(mag_sq)) {
            mag_valid = false;
        } else if (magRefValid_ && magRefTotal_uT_ > 1.0f) {
            magMagErr_uT_ = std::fabs(std::sqrt(mag_sq) - magRefTotal_uT_);
            mag_valid = (magMagErr_uT_ <= magMagTolFrac_ * magRefTotal_uT_);
            magCalSuspect_ = !mag_valid;
        } else {
            // #1788: no reference (a start with no pad datum): the legacy
            // window, and the calibration itself once the FC says
            // (setMagCalibration) -- the only test of it left
            magCalSuspect_ = magCalKnown_ && !magCalApplied_;
            mag_valid = !magCalSuspect_ && (mag_sq >= 225.0f && mag_sq <= 6400.0f);
        }
    }

    // 4. Accelerometer validity check (0.5g–1.5g)
    bool accel_valid = use_ahrs_acc;
    if (accel_valid) {
        float sf_sq = aMeas[0]*aMeas[0] + aMeas[1]*aMeas[1] + aMeas[2]*aMeas[2];
        const float g = G_NOMINAL;   // a window, not the mechanization (#1530)
        if (sf_sq < (0.5f*g)*(0.5f*g) || sf_sq > (1.5f*g)*(1.5f*g)) {
            accel_valid = false;
        }
    }

    // 4b. #1190 shock gate: did a raw sample behind this update have a gyro or
    //     accelerometer axis at its rail?  Only the caller can say (see the
    //     header); the filter tests no magnitude of its own.
    {
        const bool trip = imu_data.gyro_railed || imu_data.accel_railed;
        if (trip) {
            ++shock_gate_trips_;
            shock_hold_armed_ = true;
            shock_trip_us_    = t_us;
        } else if (shock_hold_armed_ &&
                   (uint32_t)(t_us - shock_trip_us_) >= shock_settle_us_) {
            shock_hold_armed_ = false;     // the settle window is over — release
        }
        shock_hold_active_ = shock_hold_armed_;
        if (shock_hold_active_) ++shock_hold_ticks_;
        else                    shock_held_s_ = 0.0f;
    }

    // 4c. #1580 canopy detector (see underCanopy()): past apogee, does drag
    //     hold the vehicle up?  The raw magnitude — no attitude, no bias.
    if (!noseFirstFlight_) {
        const float f = std::sqrt(aMeas[0]*aMeas[0] + aMeas[1]*aMeas[1] + aMeas[2]*aMeas[2]);
        if (std::isfinite(f))
            canopyForceLP_ += (dt_s_ / (CANOPY_DETECT_TAU_S + dt_s_)) * (f - canopyForceLP_);
        if (!canopy_ && canopyForceLP_ > CANOPY_DETECT_G * G_NOMINAL) {
            canopy_ = true;
            // Position and velocity stop depending on the attitude and the
            // biases here, so forget the correlation between the two blocks.
            // Nothing re-creates it under the canopy (the velocity rows of the
            // Jacobian are zero), so from now on no attitude update — the
            // levelling is mostly swing, the mag sees the spin — can move
            // position or velocity, and no GNSS fix or baro sample can move the
            // attitude.  Dropping an off-diagonal block of a covariance only
            // forgets information: the result is still positive semi-definite.
            // Without it — canopy mode on the old correlation — the levelling
            // moved the position ~75 m in half a second in a GNSS gap across
            // the simulated drogue swing.
            for (int i = 0; i < 6; i++)
                for (int j = 6; j < 15; j++) { P_[i][j] = 0.0f; P_[j][i] = 0.0f; }
        }
    }
    // Past apogee and not yet under a canopy the vehicle is falling free or
    // the chute is opening: the specific force is not gravity, and the filter
    // is still IMU-led and correlated, so levelling waits for canopy mode.
    if (!noseFirstFlight_ && !canopy_) accel_valid = false;

    // 5. Bias-corrected gyro rate (needed for quaternion propagation in timeUpdate).
    //    #1190: zero while the shock gate holds — the exponential map then
    //    returns the identity and the attitude-error Jacobian block -[w×]
    //    vanishes with it; nothing else in the prediction reads the rate.
    for (int i=0;i<3;i++)
        wEst_B_rps_[i] = shock_hold_active_ ? 0.0f : (wMeas[i] - wBias_rps_[i]);

    // 6. Compute gravity in body frame and accel estimate using current quaternion.
    //    #1530: WGS84 normal gravity at the current position estimate, so it
    //    follows the propagated altitude through a GNSS outage.
    refreshGravity();
    {
        const float G = g_mps2_;
        float T_NED2B_local[3][3];
        Quat2DCM(T_NED2B_local, quat_BL_);
        float aGrav_B[3] = {T_NED2B_local[0][2]*G, T_NED2B_local[1][2]*G, T_NED2B_local[2][2]*G};
        for (int i=0;i<3;i++) aEst_B_mps2_[i] = aMeas[i] + aGrav_B[i] - aBias_mps2_[i];
    }

    TR_LP_LAP(EKF_IN);

    // 7. Time update (quaternion propagation + velocity/position/covariance prediction)
    timeUpdate();

    // 7b. #1190: while held, the attitude may have moved unobserved.  Grow the
    //     attitude variance by the increment of (σ_rate · T_held / 2)² from the
    //     previous tick to this one, so a hold of T seconds ends (σ · T / 2)²
    //     wider — the /2 because the attitude error state is the half-angle
    //     δθ/2 (see the quaternion corrections: dq = [1, x6, x7, x8]).
    if (shock_hold_active_) {
        const float t_prev = shock_held_s_;
        shock_held_s_ += dt_s_;
        const float s   = 0.5f * SHOCK_HOLD_RATE_SIGMA_RPS;
        const float add = s * s * (shock_held_s_ * shock_held_s_ - t_prev * t_prev);
        P_[6][6] += add; P_[7][7] += add; P_[8][8] += add;
        stabilizeP();   // a hold that never ends still stops at P_MAX_ATT
    }

    // 8. Accelerometer gravity reference update
    if (accel_valid) {
        accelMeasUpdate(aMeas);
        TR_LP_LAP(EKF_ACCEL);
    }

    // 8b. The pad's rate update: on the rail a second's mean rate is the
    //     gyro's bias (see setOnPad).
    padRateFeed(wMeas, aMeas);

    // 9. Magnetometer heading update — scalar Kalman, heading only (accel owns
    //    tilt, mag owns heading, so the two are complementary, not competing).
    //    #459: fuse each mag sample exactly once (same time_us dedup as
    //    baroMeasUpdate) — the mag delivers ~98 Hz while this runs every EKF
    //    tick (~480 Hz), and re-fusing one sample N times contracts yaw
    //    covariance N-fold faster than the sensor's real information rate.
    //    #1578: fused before launch, under a canopy and after landing — not in
    //    the ascent, nor between apogee and canopy mode.  #1304 had opened the
    //    ascent to the mag, but no flight's magnetometer was ever valid there
    //    (all were uncalibrated, 57–1630 µT against 50).  The one flight we
    //    could calibrate offline, Rolly Polly V 2026-08-29: with the mag on
    //    the pad only, its heading stayed within 10° of truth through the
    //    climb and its GNSS-out track matched a true-heading seed (26/48 m
    //    against 25/52 m at T+5/9.7 s); fused in flight it was thrown ~150°
    //    right after the T+0.85 s nose burst (84/133 m), and skipping samples
    //    during and after the shock did not prevent it.  Those numbers were
    //    first taken with the IIS2MDC frame mirrored (magTypeChipSign),
    //    which turns the field the wrong way under roll; the pad-only ones
    //    are re-measured in the corrected frame, the in-flight one is not.
    //    A heading set right on the pad holds through a ~10 s climb on the
    //    gyro.  Revisit with more calibrated flights, and the in-flight case
    //    in the corrected frame (#1586).  Under a canopy the mag reaches the
    //    attitude only (#1580), and the tilt comes from the state, not the
    //    swinging accel.
    if (mag_data.time_us != magTimePrev_) {
        magTimePrev_ = mag_data.time_us;
        const bool mag_phase = use_ahrs_acc && (noseFirstFlight_ || canopy_);
        if (mag_phase) {
            if (mag_valid) { ++magFusedCount_;    magMeasUpdate(aMeas, magMeas, accel_valid && !canopy_); TR_LP_LAP(EKF_MAG); }
            else           { ++magRejectedCount_; }
        }
    }

    // 10. GNSS measurement update
    if ((gnss_time_us - timeWeekPrev_) > 0) {
        timeWeekPrev_ = gnss_time_us;
        measUpdate(pMeas_D_rrm, vMeas_NED);
        // 10b. GNSS course-over-ground heading aiding — only with enough
        //      horizontal speed for a well-defined course (else it's noise),
        //      and only while still flying nose-first (#1135): under a canopy
        //      the course is wind drift and says nothing about the nose. On
        //      four real flights 69–82 % of these fusions were on descent with
        //      ~90° mean innovation, fused at full weight. Removing them cost
        //      ≤ 1.9° of ascent attitude on the worst flight and 0.0° on the
        //      rest; every belief-based alternative (tilt gate, innovation
        //      gate, R-inflation) rewrote ascent by 27–90° or regressed the
        //      saturated-gyro sim, because near vertical a large innovation is
        //      as often the aid correcting a broken attitude as it is noise.
        const float vh_sq = vMeas_NED[0]*vMeas_NED[0] + vMeas_NED[1]*vMeas_NED[1];
        if (gnssHeadingAids_ == GnssHeadingAids::Fuse &&
            noseFirstFlight_ && vh_sq > (3.0f*3.0f)) velCourseHeadingUpdate(vMeas_NED);

        // 10c. Accel-match heading aiding — differentiate the GNSS velocity to
        //      a world horizontal acceleration (low-passed), then match it to
        //      the body specific force rotated into NED to observe the roll
        //      DOF. #1135 item 2: the FULL force is rotated, so both sides are
        //      the same physical quantity (gravity is vertical in NED and drops
        //      out of the horizontal components) — see the identity at the
        //      function definition.
        //      The low-pass keeps running while gated so it is warm if the
        //      flag is ever re-raised; only the fusion is skipped (#1135 —
        //      64–90 % of these were on descent, where the "lateral force" is
        //      canopy swing).
        if (haveGnssAccel_ && prevGnssSampleUs_ != 0) {
            const float dtg = (float)(t_us - prevGnssSampleUs_) * 1e-6f;
            if (dtg > 0.005f && dtg < 0.5f) {
                const float aN_raw = (vMeas_NED[0] - prevGnssVel_NED_[0]) / dtg;
                const float aE_raw = (vMeas_NED[1] - prevGnssVel_NED_[1]) / dtg;
                const float lp = 0.3f;
                gnssAccelLP_NE_[0] += lp * (aN_raw - gnssAccelLP_NE_[0]);
                gnssAccelLP_NE_[1] += lp * (aE_raw - gnssAccelLP_NE_[1]);
                if (gnssHeadingAids_ == GnssHeadingAids::Fuse && noseFirstFlight_)
                    accelMatchHeadingUpdate(aMeas, gnssAccelLP_NE_);
            }
        }
        prevGnssVel_NED_[0] = vMeas_NED[0];
        prevGnssVel_NED_[1] = vMeas_NED[1];
        prevGnssVel_NED_[2] = vMeas_NED[2];
        prevGnssSampleUs_   = t_us;
        haveGnssAccel_      = true;
        TR_LP_LAP(EKF_GNSS);
    }

    // 11. Recompute estimates with post-update quaternion and biases
    {
        float T_NED2B_local[3][3];
        Quat2DCM(T_NED2B_local, quat_BL_);
        for (int i=0;i<3;i++) for (int j=0;j<3;j++) T_B2NED[j][i] = T_NED2B_local[i][j];
        const float G = g_mps2_;
        float aGrav_B[3] = {T_NED2B_local[0][2]*G, T_NED2B_local[1][2]*G, T_NED2B_local[2][2]*G};
        for (int i=0;i<3;i++) {
            aEst_B_mps2_[i] = aMeas[i] + aGrav_B[i] - aBias_mps2_[i];
            // #1190: a held tick reports no rate — the filter is not using one.
            wEst_B_rps_[i] = shock_hold_active_ ? 0.0f : (wMeas[i] - wBias_rps_[i]);
        }
    }

    // 12. Update Euler angles
    Quat2Euler(quat_BL_, euler_BL_rad_);
    TR_LP_LAP(EKF_OUT);
}

// ─── Update: ECEF path (simulation) ────────────────────────────────

void GpsInsEKF::update(bool use_ahrs_acc,
                       EkfIMUData imu_data,
                       EkfGNSSData gnss_data,
                       EkfMagData mag_data) {
    double pMeas_D_rrm[3];
    ecefToLla(gnss_data.ecef_x, gnss_data.ecef_y, gnss_data.ecef_z,
              pMeas_D_rrm[0], pMeas_D_rrm[1], pMeas_D_rrm[2]);
    pMeas_D_rrm[0] *= DEG2RAD;
    pMeas_D_rrm[1] *= DEG2RAD;

    double ve, vn, vu;
    ecefVelToEnu(gnss_data.ecef_vx, gnss_data.ecef_vy, gnss_data.ecef_vz,
                 pMeas_D_rrm[0]*RAD2DEG, pMeas_D_rrm[1]*RAD2DEG, ve, vn, vu);
    float vMeas_NED[3] = {(float)vn, (float)ve, (float)-vu};

    updateCore(use_ahrs_acc, imu_data, mag_data, pMeas_D_rrm, vMeas_NED, gnss_data.time_us);
}

// ─── Update: LLA path (flight computer) ────────────────────────────

void GpsInsEKF::update(bool use_ahrs_acc,
                       EkfIMUData imu_data,
                       EkfGNSSDataLLA gnss_data,
                       EkfMagData mag_data) {
    double pMeas_D_rrm[3] = {gnss_data.lat_rad, gnss_data.lon_rad, gnss_data.alt_m};
    float vMeas_NED[3] = {gnss_data.vel_n_mps, gnss_data.vel_e_mps, gnss_data.vel_d_mps};

    updateCore(use_ahrs_acc, imu_data, mag_data, pMeas_D_rrm, vMeas_NED, gnss_data.time_us);
}

// ─── Time Update (prediction) ───────────────────────────────────────

void GpsInsEKF::timeUpdate() {
    // #257/#265: age out the post-divergence unhealthy window one sample/cycle.
    if (unhealthy_cooldown_ > 0) unhealthy_cooldown_--;

    // Compute DCM from current (pre-propagation) quaternion
    float T_NED2B[3][3];
    Quat2DCM(T_NED2B, quat_BL_);
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) T_B2NED[j][i]=T_NED2B[i][j];

    // Propagate quaternion using bias-corrected gyro (rotation vector / exponential map).
    // Exact for constant angular velocity within the time step — much more accurate
    // than first-order Euler at high rotation rates (e.g. 500 deg/s roll).
    {
        float theta[3] = {dt_s_ * wEst_B_rps_[0],
                          dt_s_ * wEst_B_rps_[1],
                          dt_s_ * wEst_B_rps_[2]};
        float angle = std::sqrt(theta[0]*theta[0] + theta[1]*theta[1] + theta[2]*theta[2]);
        float dq[4];
        if (angle > 1e-8f) {
            float ha = 0.5f * angle;
            float s = std::sin(ha) / angle;
            dq[0] = std::cos(ha);
            dq[1] = s * theta[0];
            dq[2] = s * theta[1];
            dq[3] = s * theta[2];
        } else {
            dq[0] = 1.0f;
            dq[1] = 0.5f * theta[0];
            dq[2] = 0.5f * theta[1];
            dq[3] = 0.5f * theta[2];
        }
        float qTemp[4];
        multiplyQuaternions(quat_BL_, dq, qTemp);
        for (int i = 0; i < 4; i++) quat_BL_[i] = qTemp[i];
        normalizeQuaternion(quat_BL_, quat_BL_);
    }

    // Velocity update (using pre-propagation DCM).  #1580: under a canopy the
    // velocity is held — specific force and gravity are left out together,
    // since drag carries the vehicle's weight there (see underCanopy()).
    if (!canopy_) {
        float aEst_NED[3] = {0,0,0};
        for (int i=0;i<3;i++) for (int j=0;j<3;j++) aEst_NED[i]+=T_B2NED[i][j]*aEst_B_mps2_[j];
        for (int i=0;i<3;i++) vEst_NED_mps_[i]+=aEst_NED[i]*dt_s_;
    }

    // Position update
    double pDot_D[3];
    NED2D_Rate(pDot_D, vEst_NED_mps_, pEst_D_rrm_);
    for (int i=0;i<3;i++) pEst_D_rrm_[i]+=(double)dt_s_*pDot_D[i];
    TR_LP_LAP(EKF_NAV);

    // ── Assemble Jacobian (dynamic blocks of Fs_) ──
    float skew_temp[3][3], Fs_sub[3][3];
    Skew(skew_temp, aEst_B_mps2_);
    multiplyMatrix3x3(T_B2NED, skew_temp, Fs_sub);
    // #1580: under a canopy neither the attitude nor the accel bias reaches
    // the velocity, so neither may borrow from a velocity innovation.
    const float fv = canopy_ ? 0.0f : 1.0f;
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) Fs_[i+3][j+6]=-2.0f*fv*Fs_sub[i][j];
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) Fs_[i+3][j+9]=-fv*T_B2NED[i][j];
    float Fs_w[3][3];
    Skew(Fs_w, wEst_B_rps_);
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) Fs_[i+6][j+6]=-Fs_w[i][j];

    // Update Gs dynamic portion (rows 3-5, cols 0-2)
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) Gs_[i+3][j]=-T_B2NED[i][j];

    // ── Sparse Q computation and P propagation ────────────────────────
    // Exploits known zero structure of Fs, Gs, Rw to reduce ~14,500
    // FLOPs (7 dense 15×15 multiplies) to ~1,700 FLOPs.
    // Verified against dense reference: verify_sparse_ekf.py

    const float dt2 = dt_s_ * dt_s_;

    // ── Step 1: B[15][12] = (I + Fs*dt)*dt * Gs * diag(Rw) ─────────
    // Gs non-zero blocks:
    //   rows 3-5, cols 0-2:   Gs_[i+3][j] (dynamic, = -T_B2NED)
    //   rows 6-8, cols 3-5:   -0.5 (fixed)
    //   rows 9-11, cols 6-8:  1.0 (fixed)
    //   rows 12-14, cols 9-11: 1.0 (fixed)
    float B[15][12];
    std::memset(B, 0, sizeof(B));

    // Rw diagonal values (pre-scaled).  #1580: under a canopy the velocity's
    // process noise is the canopy's unmodelled acceleration, not the
    // accelerometer's noise (Gs rows 3-5 are a rotation, so it stays isotropic).
    const float aVar = canopy_ ? CANOPY_ACCEL_SIGMA_MPS2 * CANOPY_ACCEL_SIGMA_MPS2 : Rw_[0][0];
    const float rw[12] = {
        aVar, aVar, aVar,
        Rw_[3][3], Rw_[4][4], Rw_[5][5],
        Rw_[6][6], Rw_[7][7], Rw_[8][8],
        Rw_[9][9], Rw_[10][10], Rw_[11][11]
    };

    // Cols 0-2: Gs rows 3-5 have a 3×3 block
    for (int i = 0; i < 15; i++) {
        for (int c = 0; c < 3; c++) {
            float s = 0.0f;
            for (int k = 0; k < 3; k++) {
                float pdt = dt2 * Fs_[i][k+3];
                if (i == k+3) pdt += dt_s_;
                s += pdt * Gs_[k+3][c];
            }
            B[i][c] = s * rw[c];
        }
    }

    // Cols 3-11: each column has a single non-zero Gs row
    static const int src_row[9] = {6, 7, 8, 9, 10, 11, 12, 13, 14};
    static const float src_val[9] = {-0.5f, -0.5f, -0.5f,
                                      1.0f, 1.0f, 1.0f,
                                      1.0f, 1.0f, 1.0f};
    for (int i = 0; i < 15; i++) {
        for (int cc = 0; cc < 9; cc++) {
            const int c = cc + 3;
            const int k = src_row[cc];
            float pdt = dt2 * Fs_[i][k];
            if (i == k) pdt += dt_s_;
            B[i][c] = pdt * src_val[cc] * rw[c];
        }
    }

    // ── Step 2: Q[15][15] = B * Gs^T ───────────────────────────────
    // Gs^T non-zero blocks (transposed from Gs):
    //   rows 0-2, cols 3-5:   Gs_[j][c] for j=3..5 (dynamic)
    //   row 3→col 6, row 4→col 7, row 5→col 8: -0.5
    //   row 6→col 9, ..., row 8→col 11: 1.0
    //   row 9→col 12, ..., row 11→col 14: 1.0
    float Q[15][15];
    std::memset(Q, 0, sizeof(Q));

    for (int i = 0; i < 15; i++) {
        // j = 3..5: Gs^T[c][j] = Gs_[j][c] for c=0..2
        for (int j = 3; j < 6; j++) {
            float s = 0.0f;
            for (int c = 0; c < 3; c++)
                s += B[i][c] * Gs_[j][c];
            Q[i][j] = s;
        }
        // j = 6..8: single non-zero per column (Gs^T[3..5][6..8] = -0.5)
        Q[i][6] = B[i][3] * (-0.5f);
        Q[i][7] = B[i][4] * (-0.5f);
        Q[i][8] = B[i][5] * (-0.5f);
        // j = 9..14: single non-zero per column (Gs^T[6..11][9..14] = 1.0)
        for (int j = 9; j < 15; j++)
            Q[i][j] = B[i][j - 3];
    }

    // Symmetrize Q
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < i; j++) {
            float s = 0.5f * (Q[i][j] + Q[j][i]);
            Q[i][j] = s; Q[j][i] = s;
        }

    // ── Step 3: P propagation — PHI*P (row pass) ───────────────────
    // PHI = I + Fs*dt.  Instead of full 15×15×15 multiply, add
    // dt * Fs[row] contributions per row, touching only non-zero Fs entries.
    float PHI_P[15][15];
    std::memcpy(PHI_P, P_, sizeof(PHI_P));

    // Rows 0-2: Fs[i][i+3] = 1
    for (int j = 0; j < 15; j++) PHI_P[0][j] += dt_s_ * P_[3][j];
    for (int j = 0; j < 15; j++) PHI_P[1][j] += dt_s_ * P_[4][j];
    for (int j = 0; j < 15; j++) PHI_P[2][j] += dt_s_ * P_[5][j];

    // Rows 3-5: Fs[i+3][6..8] and Fs[i+3][9..11]
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 15; j++) {
            float s = 0.0f;
            for (int k = 0; k < 3; k++) {
                s += Fs_[i+3][k+6]  * P_[k+6][j];
                s += Fs_[i+3][k+9]  * P_[k+9][j];
            }
            PHI_P[i+3][j] += dt_s_ * s;
        }
    }

    // Row 5 extra: Fs[5][2]
    {
        const float f52_dt = dt_s_ * Fs_[5][2];
        for (int j = 0; j < 15; j++) PHI_P[5][j] += f52_dt * P_[2][j];
    }

    // Rows 6-8: Fs[i+6][6..8] (skew) and Fs[i+6][i+12] (-0.5)
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 15; j++) {
            float s = 0.0f;
            for (int k = 0; k < 3; k++)
                s += Fs_[i+6][k+6] * P_[k+6][j];
            s += Fs_[i+6][i+12] * P_[i+12][j];
            PHI_P[i+6][j] += dt_s_ * s;
        }
    }

    // Rows 9-14: diagonal only
    for (int i = 9; i < 15; i++) {
        const float f_dt = dt_s_ * Fs_[i][i];
        for (int j = 0; j < 15; j++) PHI_P[i][j] += f_dt * P_[i][j];
    }

    // ── Step 4: Column pass — PHI_P * PHI^T + Q → P ────────────────
    // Same logic transposed: add dt * Fs[col] contributions per column.
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 15; j++)
            P_[i][j] = PHI_P[i][j] + Q[i][j];

    // Cols 0-2: Fs[i][i+3] = 1
    for (int i = 0; i < 15; i++) P_[i][0] += dt_s_ * PHI_P[i][3];
    for (int i = 0; i < 15; i++) P_[i][1] += dt_s_ * PHI_P[i][4];
    for (int i = 0; i < 15; i++) P_[i][2] += dt_s_ * PHI_P[i][5];

    // Cols 3-5: Fs[j+3][6..8] and Fs[j+3][9..11]
    for (int j = 0; j < 3; j++) {
        for (int i = 0; i < 15; i++) {
            float s = 0.0f;
            for (int k = 0; k < 3; k++) {
                s += PHI_P[i][k+6]  * Fs_[j+3][k+6];
                s += PHI_P[i][k+9]  * Fs_[j+3][k+9];
            }
            P_[i][j+3] += dt_s_ * s;
        }
    }

    // Col 5 extra: Fs[5][2]
    {
        const float f52_dt = dt_s_ * Fs_[5][2];
        for (int i = 0; i < 15; i++) P_[i][5] += f52_dt * PHI_P[i][2];
    }

    // Cols 6-8: Fs[j+6][6..8] (skew) and Fs[j+6][j+12] (-0.5)
    for (int j = 0; j < 3; j++) {
        for (int i = 0; i < 15; i++) {
            float s = 0.0f;
            for (int k = 0; k < 3; k++)
                s += PHI_P[i][k+6] * Fs_[j+6][k+6];
            s += PHI_P[i][j+12] * Fs_[j+6][j+12];
            P_[i][j+6] += dt_s_ * s;
        }
    }

    // Cols 9-14: diagonal only
    for (int j = 9; j < 15; j++) {
        const float f_dt = dt_s_ * Fs_[j][j];
        for (int i = 0; i < 15; i++) P_[i][j] += f_dt * PHI_P[i][j];
    }

    // Symmetrize P
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < i; j++) {
            float s = 0.5f * (P_[i][j] + P_[j][i]);
            P_[i][j] = s; P_[j][i] = s;
        }

    stabilizeP();
    TR_LP_LAP(EKF_COV);
}

void GpsInsEKF::stabilizeP() {
    // Floor diagonals at a tiny positive value so float32 drift can't drive
    // them negative or NaN — downstream sqrt(P)/1/P would then propagate NaN
    // through the whole filter. Well below any legitimate filter state, so
    // it only fires as a numerical safety net.
    constexpr float P_MIN_DIAG = 1e-12f;
    static constexpr float pmax[15] = {
        P_MAX_POS, P_MAX_POS, P_MAX_POS,
        P_MAX_VEL, P_MAX_VEL, P_MAX_VEL,
        P_MAX_ATT, P_MAX_ATT, P_MAX_ATT,
        P_MAX_ABIAS, P_MAX_ABIAS, P_MAX_ABIAS,
        P_MAX_GBIAS, P_MAX_GBIAS, P_MAX_GBIAS
    };
    // Cooldown (in timeUpdate cycles) for which isHealthy() reports the filter
    // unhealthy after a genuine divergence, giving it time to re-converge before
    // consumers (#257 apogee voters, #265 servo gate) trust it again.
    constexpr uint16_t EKF_UNHEALTHY_COOLDOWN = 500;
    for (int i = 0; i < 15; i++) {
        if (!std::isfinite(P_[i][i]) || P_[i][i] < P_MIN_DIAG) {
            // A non-finite covariance is a genuine divergence (vs a benign
            // underflow below P_MIN_DIAG) — flag the filter unhealthy (#257/#265).
            if (!std::isfinite(P_[i][i])) unhealthy_cooldown_ = EKF_UNHEALTHY_COOLDOWN;
            // Zero the whole row and column so correlation terms can't carry
            // NaN forward even if this diagonal was non-finite.
            for (int j = 0; j < 15; j++) { P_[i][j] = 0.0f; P_[j][i] = 0.0f; }
            P_[i][i] = P_MIN_DIAG;
            continue;
        }
        if (P_[i][i] > pmax[i]) {
            float scale = std::sqrt(pmax[i] / P_[i][i]);
            for (int j = 0; j < 15; j++) {
                P_[i][j] *= scale;
                P_[j][i] *= scale;
            }
            // Diagonal was scaled twice; correct it
            P_[i][i] = pmax[i];
        }
    }
}

// ─── Accelerometer Gravity Reference Update ──────────────────────────

// ─── Shared scalar measurement update ────────────────────────────────
// Generalized scalar Kalman update for a 1-row H with hn nonzero entries
// (hval[m] at column hidx[m]).  Computes the gain, applies the full state
// correction, and updates P in Joseph form exploiting the RANK-1 structure of
// K*H: three outer-product passes (~700 MACs) instead of the dense 15x15
// products (~6750 MACs) each caller previously carried as a private copy of
// this exact sequence.  The dense form dominated the EKF budget whenever the
// AHRS updates ran (mag heading fused at every ~480 Hz tick).
//
//   A  = (I-KH)*P      -> A[i][j] = P[i][j] - K[i]*HP[j]
//   B  = A*(I-KH)^T    -> B[i][j] = A[i][j] - (A[i][:] . H) * K[j]
//   P' = B + R*K*K^T
//
// P is exactly symmetric on entry (every update ends with an explicit
// symmetrize), so K = P*H^T*S^-1 can be read from HP^T bit-identically.
void GpsInsEKF::applyScalarMeasUpdate(const int* hidx, const float* hval,
                                      int hn, float y, float R, float s_min,
                                      bool gate_gyro_bias,
                                      uint16_t k_zero_mask)
{
    // HP = H*P (1x15), snapshotted before P is modified
    float HP[15] = {};
    for (int m = 0; m < hn; m++) {
        const float h = hval[m];
        const float* Prow = P_[hidx[m]];
        for (int j = 0; j < 15; j++) HP[j] += h * Prow[j];
    }

    // S = H*P*H^T + R  (negated form of !(S > s_min) is deliberate: it also
    // rejects a NaN S instead of proceeding with a poisoned gain)
    float S = R;
    for (int m = 0; m < hn; m++) S += HP[hidx[m]] * hval[m];
    if (!(S > s_min)) return;
    const float S_inv = 1.0f / S;

    // K = P*H^T * S^-1  (= HP^T * S^-1 by symmetry of P)
    float K[15];
    for (int i = 0; i < 15; i++) K[i] = HP[i] * S_inv;

    // ── #508: gyro-bias observability gate (scalar form; see accelMeasUpdate) ──
    // NIS = y²/S. Cut the gyro-bias coupling when the measurement is
    // inconsistent with the state, so an off heading (steel rail, stale
    // hard-iron cal) can't be laundered into the bias. Every other state still
    // corrects normally.
    if (gate_gyro_bias) {
        const float nis = (y * y) * S_inv;
        if (!(nis <= GBIAS_GATE_NIS_SCALAR)) tripGyroBiasGate();  // negated: catches NaN
    }
    if (gate_gyro_bias && gyroBiasGateHeld()) {
        K[12] = 0.0f; K[13] = 0.0f; K[14] = 0.0f;
    }

    // Caller-declared unobservable states (#1418): same treatment, chosen by
    // the caller rather than by a gate.
    if (k_zero_mask) {
        for (int i = 0; i < 15; i++)
            if (k_zero_mask & (uint16_t)(1u << i)) K[i] = 0.0f;
    }

    // State correction xk = K*y — position via curvature radii, velocity,
    // biases, attitude via left-multiplied error quaternion (the shared
    // convention across all measurement updates).
    float xk[15];
    for (int i = 0; i < 15; i++) xk[i] = K[i] * y;

    double Rew, Rns;
    EarthRad(pEst_D_rrm_[0], &Rew, &Rns);
    pEst_D_rrm_[2] -= xk[2];
    pEst_D_rrm_[0] += xk[0] / (Rns + pEst_D_rrm_[2]);
    pEst_D_rrm_[1] += xk[1] / ((Rew + pEst_D_rrm_[2]) * std::cos(pEst_D_rrm_[0]));
    for (int i = 0; i < 3; i++) {
        vEst_NED_mps_[i] += xk[i + 3];
        aBias_mps2_[i]   += xk[i + 9];
        wBias_rps_[i]    += xk[i + 12];
    }
    clampGyroBias();   // #508 backstop: no path may leave a non-physical bias

    float quatDelta[4] = {1.0f, xk[6], xk[7], xk[8]};
    normalizeQuaternion(quatDelta, quatDelta);
    float qTemp[4];
    multiplyQuaternions(quat_BL_, quatDelta, qTemp);
    for (int i = 0; i < 4; i++) quat_BL_[i] = qTemp[i];

    // Rank-1 Joseph covariance update (in place)
    for (int i = 0; i < 15; i++) {
        const float Ki = K[i];
        for (int j = 0; j < 15; j++)
            P_[i][j] -= Ki * HP[j];
    }
    float Acol[15];
    for (int i = 0; i < 15; i++) {
        float s = 0.0f;
        for (int m = 0; m < hn; m++) s += P_[i][hidx[m]] * hval[m];
        Acol[i] = s;
    }
    for (int i = 0; i < 15; i++) {
        const float KR_i = K[i] * R;
        for (int j = 0; j < 15; j++)
            P_[i][j] += -Acol[i] * K[j] + KR_i * K[j];
    }

    // Symmetrize P
    for (int i = 0; i < 15; i++)
        for (int j = 0; j <= i; j++) {
            float s = 0.5f * (P_[i][j] + P_[j][i]);
            P_[i][j] = s; P_[j][i] = s;
        }

    stabilizeP();
}

// ─── The pad's rate update (see setOnPad) ──────────────────────────────
// Each tick adds its sample to a block; a block of PAD_RATE_BLOCK_S at rest
// gives three scalar updates, z = the block's mean rate per axis, H = 1 on that
// axis's gyro bias.  The gain reaches the gyro bias only (k_zero_mask): a rate
// measurement says nothing of the position, velocity or accelerometer bias, and
// the attitude is the levelling's and the magnetometer's.  No #508 gate: this
// measures the bias itself, and the rest limits are its consistency test.
void GpsInsEKF::padRateFeed(const float wMeas[3], const float aMeas[3]) {
    if (!(padRateUpdate_ && onPad_)) { padRateReset(); return; }
    const float f = std::sqrt(aMeas[0]*aMeas[0] + aMeas[1]*aMeas[1] + aMeas[2]*aMeas[2]);
    if (!std::isfinite(f) || !std::isfinite(wMeas[0]) || !std::isfinite(wMeas[1]) ||
        !std::isfinite(wMeas[2])) {
        padRateReset();
        return;
    }
    if (padBlkN_ == 0) {
        for (int a = 0; a < 3; a++) {
            padBlkW0_[a] = wMeas[a];
            padBlkW_[a] = 0.0f; padBlkW2_[a] = 0.0f;
            padBlkWmin_[a] = wMeas[a]; padBlkWmax_[a] = wMeas[a];
        }
        padBlkF_ = 0.0f; padBlkFmin_ = f; padBlkFmax_ = f;
        padBlkA_[0] = 0.0f; padBlkA_[1] = 0.0f; padBlkA_[2] = 0.0f;
        padBlkT_s_ = 0.0f; padBlkHeld_ = false;
    }
    if (shock_hold_active_) padBlkHeld_ = true;
    const float dt = dt_s_;
    for (int a = 0; a < 3; a++) {
        const float d = wMeas[a] - padBlkW0_[a];
        padBlkW_[a]  += d * dt;
        padBlkW2_[a] += d * d * dt;
        if (wMeas[a] < padBlkWmin_[a]) padBlkWmin_[a] = wMeas[a];
        if (wMeas[a] > padBlkWmax_[a]) padBlkWmax_[a] = wMeas[a];
    }
    padBlkF_ += f * dt;
    for (int a = 0; a < 3; a++) padBlkA_[a] += aMeas[a] * dt;
    if (f < padBlkFmin_) padBlkFmin_ = f;
    if (f > padBlkFmax_) padBlkFmax_ = f;
    padBlkT_s_ += dt;
    ++padBlkN_;
    if (padBlkT_s_ < PAD_RATE_BLOCK_S) return;

    // The block is full: at rest?
    const float T = padBlkT_s_;
    bool rest = !padBlkHeld_;
    float m[3], var[3];
    for (int a = 0; a < 3; a++) {
        const float dm = padBlkW_[a] / T;
        m[a] = padBlkW0_[a] + dm;
        var[a] = padBlkW2_[a] / T - dm * dm;
        if (!(var[a] > 0.0f)) var[a] = 0.0f;
        rest = rest && std::fabs(m[a]) < PAD_REST_MEAN_RPS
                    && (padBlkWmax_[a] - padBlkWmin_[a]) < PAD_REST_RANGE_RPS;
    }
    rest = rest && (padBlkFmax_ - padBlkFmin_) < PAD_REST_F_RANGE_MPS2
                && std::fabs(padBlkF_ / T - G_NOMINAL) < PAD_REST_F_TOL_MPS2;
    // and its mean specific force points where the last block's did: the
    // first block after a start is only the next one's reference
    const float an = std::sqrt(padBlkA_[0]*padBlkA_[0] + padBlkA_[1]*padBlkA_[1] + padBlkA_[2]*padBlkA_[2]);
    const bool had_prev = padHavePrev_;
    if (an > 0.0f) {
        const float dir[3] = {padBlkA_[0] / an, padBlkA_[1] / an, padBlkA_[2] / an};
        rest = rest && had_prev && (dir[0]*padPrevDir_[0] + dir[1]*padPrevDir_[1] + dir[2]*padPrevDir_[2]) > PAD_REST_DIR_COS;
        for (int a = 0; a < 3; a++) padPrevDir_[a] = dir[a];
        padHavePrev_ = true;
    } else {
        rest = false;
        padHavePrev_ = false;
    }
    padRateBlockReset();
    if (!rest) { if (had_prev) ++padRateRejects_; return; }
    ++padRateBlocks_;

    static constexpr uint16_t PAD_RATE_K_MASK = (uint16_t)(0x7FFFu & ~(0x7u << 12));
    static_assert(PAD_RATE_K_MASK == 0x0FFF, "the mask must leave states 12-14 only");
    for (int a = 0; a < 3; a++) {
        const int   hidx[1] = {12 + a};
        const float hval[1] = {1.0f};
        const float R = PAD_RATE_SIGMA0_RPS * PAD_RATE_SIGMA0_RPS
                      + PAD_RATE_SWAY_K * PAD_RATE_SWAY_K * var[a];
        applyScalarMeasUpdate(hidx, hval, 1, m[a] - wBias_rps_[a], R, 1e-12f,
                              /*gate_gyro_bias=*/false, PAD_RATE_K_MASK);
    }
}

// ─── #1418: zero-velocity update after landing ─────────────────────────
// Three scalar updates on the velocity states with z = 0.  Position and
// velocity correct; attitude (6-8) and the bias triads (9-14) are masked out
// of the gain — see the header for why a velocity measurement must not be
// allowed to choose between an attitude error and an accel bias.
void GpsInsEKF::zeroVelocityUpdate(float sigma_mps) {
    // Bits 6..14: attitude error, accel bias, gyro bias.
    static constexpr uint16_t ZUPT_K_MASK = 0x7FC0;
    static_assert(ZUPT_K_MASK == (0x1FFu << 6), "mask must cover states 6-14");
    const float R = sigma_mps * sigma_mps;
    for (int i = 0; i < 3; i++) {
        const int   hidx[1] = {3 + i};
        const float hval[1] = {1.0f};
        const float y = 0.0f - vEst_NED_mps_[i];
        applyScalarMeasUpdate(hidx, hval, 1, y, R, 1e-9f,
                              /*gate_gyro_bias=*/false, ZUPT_K_MASK);
    }
    ++zupt_count_;
}

void GpsInsEKF::landedZeroVelocityUpdate(bool landed, uint32_t now_us) {
    if (!landed) {
        zupt_armed_ = false;   // a withdrawn verdict re-arms the first update
        return;
    }
    // Signed difference so the comparison survives the micros() wrap.
    if (zupt_armed_ && (int32_t)(now_us - zupt_next_us_) < 0) return;
    zeroVelocityUpdate(ZUPT_SIGMA_MPS);
    zupt_armed_   = true;
    zupt_next_us_ = now_us + ZUPT_INTERVAL_US;
}

void GpsInsEKF::refreshGravity() {
    g_mps2_   = normalGravity(pEst_D_rrm_[0], pEst_D_rrm_[2]);
    Fs_[5][2] = +2.0f*g_mps2_/EARTH_RADIUS;
}

// Of a gain K (15 x M) the accelerometer bias's rows (9-11) keep only their
// part along `axis`, a body-frame unit vector (setLevelBiasHold).  Before the
// Joseph form, which is exact for any gain: the bias across the axis keeps its
// estimate and its variance.
template <int M>
static void accelBiasGainAlong(float (&K)[15][M], const float axis[3]) {
    for (int j = 0; j < M; j++) {
        const float d = axis[0]*K[9][j] + axis[1]*K[10][j] + axis[2]*K[11][j];
        for (int a = 0; a < 3; a++) K[9 + a][j] = axis[a] * d;
    }
}

void GpsInsEKF::accelMeasUpdate(const float aMeas[3]) {
    // Compute gravity in body frame from current quaternion.  #1530: the SAME
    // gravity the propagation uses.  Levelling against a different constant
    // would park the difference (0.03 m/s² on the equator against 9.807) in
    // the accel bias, which then acts as a real acceleration all flight.
    const float G = g_mps2_;
    float T_NED2B[3][3];
    Quat2DCM(T_NED2B, quat_BL_);
    float aGrav_B[3] = {T_NED2B[0][2]*G, T_NED2B[1][2]*G, T_NED2B[2][2]*G};

    // Innovation: bias-corrected specific force + estimated gravity ≈ 0 when stationary
    float y[3];
    for (int i = 0; i < 3; i++)
        y[i] = (aMeas[i] - aBias_mps2_[i]) + aGrav_B[i];

    // H matrix (3×15): attitude columns (6–8) and accel bias columns (9–11)
    // ∂y/∂δθ = -2 * skew(aGrav_B),  ∂y/∂δb_accel = +I
    float H[3][15] = {};
    H[0][6] =  0.0f;           H[0][7] =  2*aGrav_B[2];  H[0][8] = -2*aGrav_B[1];
    H[1][6] = -2*aGrav_B[2];   H[1][7] =  0.0f;          H[1][8] =  2*aGrav_B[0];
    H[2][6] =  2*aGrav_B[1];   H[2][7] = -2*aGrav_B[0];  H[2][8] =  0.0f;
    H[0][9]  = 1.0f;
    H[1][10] = 1.0f;
    H[2][11] = 1.0f;

    // S = H * P * H^T + R  (3×3)
    float HP[3][15] = {};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 15; j++)
            for (int k = 6; k <= 11; k++)
                HP[i][j] += H[i][k] * P_[k][j];

    float S[9] = {};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            for (int k = 6; k <= 11; k++)
                S[i*3+j] += HP[i][k] * H[j][k];
            if (i == j) S[i*3+j] += R_accel_;
        }

    float S_inv[9];
    if (!invertMatrix3x3(S, S_inv)) return;

    // K = P * H^T * S^-1  (15×3)
    float PHt[15][3] = {};
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 6; k <= 11; k++)
                PHt[i][j] += P_[i][k] * H[j][k];

    float K[15][3] = {};
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++)
                K[i][j] += PHt[i][k] * S_inv[k*3+j];

    // ── #508: gyro-bias observability gate ──
    // NIS = yᵀ·S⁻¹·y. A gravity innovation this far from what P predicts is not
    // an attitude error the bias can explain — it's a bad measurement (pad bump,
    // wind sway, a frame change). Gyro bias is observable only through slow,
    // CONSISTENT drift, so cut its coupling for this update: zero rows 12-14 of
    // K. Attitude (and accel bias) still correct in full, so a genuine
    // re-orientation on the rail converges exactly as before. Joseph form below
    // is valid for any gain, so P stays consistent — and with these rows zeroed
    // the bias covariance is NOT reduced, so the filter keeps reporting the bias
    // as un-learned. That is what the pre-launch scorecard reads.
    float nis = 0.0f;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            nis += y[i] * S_inv[i*3+j] * y[j];
    if (!(nis <= GBIAS_GATE_NIS_VEC)) tripGyroBiasGate();   // negated: catches NaN too
    if (gyroBiasGateHeld()) {
        for (int j = 0; j < 3; j++) {
            K[12][j] = 0.0f; K[13][j] = 0.0f; K[14][j] = 0.0f;
        }
    }

    // The levelling leaves the accelerometer bias across the vertical as it
    // is: at rest that part comes with the tilt as one sum, and what seems to
    // part them is the rocket's rocking, not gravity (see setLevelBiasHold).
    if (levelBiasHold_) {
        const float down[3] = {T_NED2B[0][2], T_NED2B[1][2], T_NED2B[2][2]};
        accelBiasGainAlong(K, down);
    }

    // State correction: xk = K * y
    float xk[15] = {};
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 3; j++)
            xk[i] += K[i][j] * y[j];

    // Apply corrections
    double Rew, Rns;
    EarthRad(pEst_D_rrm_[0], &Rew, &Rns);
    pEst_D_rrm_[2] -= xk[2];
    pEst_D_rrm_[0] += xk[0] / (Rns + pEst_D_rrm_[2]);
    pEst_D_rrm_[1] += xk[1] / ((Rew + pEst_D_rrm_[2]) * std::cos(pEst_D_rrm_[0]));

    for (int i = 0; i < 3; i++) {
        vEst_NED_mps_[i] += xk[i + 3];
        aBias_mps2_[i] += xk[i + 9];
        wBias_rps_[i] += xk[i + 12];
    }
    clampGyroBias();   // #508 backstop: no path may leave a non-physical bias

    // Quaternion correction
    float quatDelta[4] = {1.0f, xk[6], xk[7], xk[8]};
    normalizeQuaternion(quatDelta, quatDelta);
    float qTemp[4];
    multiplyQuaternions(quat_BL_, quatDelta, qTemp);
    for (int i = 0; i < 4; i++) quat_BL_[i] = qTemp[i];

    // Sparse Joseph form: P = (I-KH)*P*(I-KH)^T + K*R*K^T
    // Exploits H sparsity (non-zero only in cols 6-11) to avoid building
    // full KH and I_KH matrices.  Uses already-computed HP and K.

    // Step 1: I_KH_P[i][j] = P[i][j] - K[i][:] * HP[:][j]
    float I_KH_P[15][15];
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 15; j++) {
            float v = P_[i][j];
            for (int m = 0; m < 3; m++)
                v -= K[i][m] * HP[m][j];
            I_KH_P[i][j] = v;
        }

    // Step 2: AHt[i][m] = sum_{k=6}^{11} I_KH_P[i][k] * H[m][k]
    float AHt[15][3];
    for (int i = 0; i < 15; i++)
        for (int m = 0; m < 3; m++) {
            float s = 0.0f;
            for (int k = 6; k <= 11; k++)
                s += I_KH_P[i][k] * H[m][k];
            AHt[i][m] = s;
        }

    // Step 3: P = I_KH_P - AHt * K^T + K * R * K^T
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 15; j++) {
            float v = I_KH_P[i][j];
            for (int m = 0; m < 3; m++) {
                v -= AHt[i][m] * K[j][m];
                v += K[i][m] * R_accel_ * K[j][m];
            }
            P_[i][j] = v;
        }

    // Symmetrize P
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < i; j++) {
            float s = 0.5f * (P_[i][j] + P_[j][i]);
            P_[i][j] = s; P_[j][i] = s;
        }

    stabilizeP();
}

// ─── Magnetometer Heading Update (heading-only scalar Kalman) ────────
//
// Fuses a magnetic-heading measurement into the 15-state error covariance,
// correcting ONLY the rotation about NED-down.  The accelerometer owns tilt and
// the magnetometer owns heading; their measurement Jacobians are orthogonal in
// the attitude block, so the two updates are complementary, not competing.
// #1578: the measurement is formed without Euler angles (see magMeasUpdate),
// so it is defined at every attitude, nose-vertical included.

void GpsInsEKF::setMagReference(const float ned_uT[3]) {
    for (int i = 0; i < 3; ++i) magRef_NED_uT_[i] = ned_uT[i];
    magRefTotal_uT_ = std::sqrt(ned_uT[0]*ned_uT[0] + ned_uT[1]*ned_uT[1]
                              + ned_uT[2]*ned_uT[2]);
    // Guard against a model that returned nothing useful: a zero or absurd
    // total would either disable the mag forever or accept anything.
    magRefValid_ = std::isfinite(magRefTotal_uT_) &&
                   magRefTotal_uT_ > 20.0f && magRefTotal_uT_ < 70.0f;
    // #1788: a new reference, or none: no verdict until the next sample
    magCalSuspect_ = false;
    magMagErr_uT_  = 0.0f;
}

void GpsInsEKF::magMeasUpdate(const float aMeas[3], const float magMeas[3],
                              bool accel_is_gravity) {
    // Body-down unit vector from the current attitude; also the heading-error
    // axis (H below): a heading error is a rotation about NED-down.
    float T_NED2B[3][3];
    Quat2DCM(T_NED2B, quat_BL_);
    const float d[3] = { T_NED2B[0][2], T_NED2B[1][2], T_NED2B[2][2] };

    // ── #1578: the measurement, without Euler angles.  The old e-compass took
    //    roll and pitch from the down vector and then a yaw; at pitch ±90° roll
    //    and yaw are the same rotation, so within ~2° of vertical it was
    //    atan2(noise, noise) and #480 skipped the sample — every sample of a
    //    rocket on a vertical rail.  The rotation about the vertical is not
    //    unobservable there: it is the horizontal field, lying in the body's
    //    Y-Z plane.  So: turn the state's attitude onto the tilt reference by
    //    the shortest arc (about a horizontal axis — it does not rotate about
    //    the vertical), carry the field into NED with it, and compare its
    //    azimuth with magnetic north (the declination).  The innovation is the
    //    rotation about NED-down that would align them, at any attitude.
    //
    //    Tilt reference: the accelerometer's down when it measures gravity (the
    //    pad, after landing), else the state's own (under a canopy, where the
    //    specific force is swing).  Rolly Polly V 2026-08-29 sat 1.3° off
    //    vertical; with its magnetometer calibrated (offline, from its own
    //    descent) this measurement put the heading within 10° of the
    //    GNSS-fitted truth in under 2 s of pad data, where the e-compass never
    //    fused once.
    float dm[3] = {d[0], d[1], d[2]};
    float sig_tilt;
    if (accel_is_gravity) {
        const float aN = std::sqrt(aMeas[0]*aMeas[0] + aMeas[1]*aMeas[1] + aMeas[2]*aMeas[2]);
        if (aN < 0.01f) return;
        dm[0] = -aMeas[0]/aN; dm[1] = -aMeas[1]/aN; dm[2] = -aMeas[2]/aN;
        sig_tilt = sigma_accel_mps2_ / aN;
    } else {
        // The state's tilt 1σ: its attitude covariance about the two horizontal
        // NED axes (x = δθ/2, hence the 2), in no direction-dependent way.
        float pn[2] = {0.0f, 0.0f};
        for (int k = 0; k < 2; k++)
            for (int a = 0; a < 3; a++)
                for (int bb = 0; bb < 3; bb++)
                    pn[k] += T_NED2B[a][k] * P_[6 + a][6 + bb] * T_NED2B[bb][k];
        sig_tilt = std::min(2.0f * std::sqrt(std::max(std::max(pn[0], pn[1]), 0.0f)), 1.0f);
    }
    //    Body-frame shortest arc taking dm onto d, applied to the field: then the
    //    state's DCM puts the field in NED as if the state's tilt were dm's.
    float mb[3] = {magMeas[0], magMeas[1], magMeas[2]};
    {
        float k[3] = {dm[1]*d[2] - dm[2]*d[1], dm[2]*d[0] - dm[0]*d[2], dm[0]*d[1] - dm[1]*d[0]};
        const float sn = std::sqrt(k[0]*k[0] + k[1]*k[1] + k[2]*k[2]);
        const float cs = dm[0]*d[0] + dm[1]*d[1] + dm[2]*d[2];
        if (sn > 1e-6f) {
            for (int a = 0; a < 3; a++) k[a] /= sn;
            const float kxm[3] = {k[1]*mb[2] - k[2]*mb[1], k[2]*mb[0] - k[0]*mb[2], k[0]*mb[1] - k[1]*mb[0]};
            const float kdm = k[0]*mb[0] + k[1]*mb[1] + k[2]*mb[2];
            for (int a = 0; a < 3; a++) mb[a] = mb[a]*cs + kxm[a]*sn + k[a]*kdm*(1.0f - cs);
        }
    }
    float mn[3];                                     // field in NED (B->NED = T_NED2B^T)
    for (int a = 0; a < 3; a++)
        mn[a] = T_NED2B[0][a]*mb[0] + T_NED2B[1][a]*mb[1] + T_NED2B[2][a]*mb[2];
    const float Bh2 = mn[0]*mn[0] + mn[1]*mn[1];
    if (Bh2 < 9.0f) return;                          // |B_horiz| < 3 µT: heading
                                                     // unobservable (polar/vertical field)

    // ── Scalar innovation, wrapped to (-π, π] (≤2 iters: inputs are bounded):
    //    true north is the declination east of magnetic north.
    float y = declination_rad_ - std::atan2(mn[1], mn[0]);
    while (y >  (float)M_PI) y -= 2.0f * (float)M_PI;
    while (y < -(float)M_PI) y += 2.0f * (float)M_PI;

    // ── Per-sample measurement noise (#480, #1304).  Field noise on the
    //    horizontal pair, plus the tilt reference's error leaking the vertical
    //    field into the horizontal (δψ ≈ δtilt · B_v/|B_h|, B_v/|B_h| ≈ 1.9 at
    //    mid-latitudes) — with no 1/cos(pitch): there is no Euler roll here to
    //    go singular.  Floored at R_mag_ (calibration residuals, and the #483
    //    accel Markov bias in the pad tilt reference) and capped at
    //    R_mag_ceiling_.  #1304: a sample whose magnitude misses the model's by
    //    Δ can carry a horizontal hard iron of that size, a heading error of
    //    asin(Δ/|B_h|) — added after the clamp so it is never discounted.
    float r_cal = 0.0f;
    if (magRefValid_) {
        const float frac = std::min(magMagErr_uT_ / std::max(std::sqrt(Bh2), 1e-3f), 1.0f);
        const float dpsi = std::asin(frac);
        r_cal = dpsi * dpsi;
    }
    const float r_geom = 2.0f*sigma_mag_uT_*sigma_mag_uT_/Bh2
                       + sig_tilt*sig_tilt*(mn[2]*mn[2])/Bh2;
    const float R_eff = std::min(std::max(r_geom, R_mag_), R_mag_ceiling_) + r_cal;

    // ── H (1×15): ∂ψ/∂(δθ/2) in the body-frame error state.  ∂ψ/∂δθ is the
    //    body-down axis d (heading is rotation about NED-down); the factor 2
    //    accounts for the half-angle attitude error xk[6..8] = δθ/2 (matching
    //    accelMeasUpdate's -2·skew).  Nonzero only in cols 6,7,8.
    //    |H|=2 ⇒ S ≥ R_mag_ at any attitude, so the s_min gate is NaN-safety.
    const int   hidx[3] = {6, 7, 8};
    const float hval[3] = {2.0f*d[0], 2.0f*d[1], 2.0f*d[2]};
    applyScalarMeasUpdate(hidx, hval, 3, y, R_eff, 1e-9f, /*gate_gyro_bias=*/true);
}

// ─── Heading update from GNSS velocity course ───────────────────────
// Treats the horizontal velocity direction (course over ground) as a heading
// measurement: at low angle of attack the velocity vector ≈ the nose direction.
// Same scalar-heading Kalman as magMeasUpdate (H ∝ body-down d), but the
// measurement comes from the GNSS velocity — independent of the mag and of the
// attitude tilt-comp, so it has none of the in-flight circularity that
// destabilized the mag update. NOTE: it observes the NOSE direction, so near
// vertical it sees only ~sin(tilt) of an azimuth/roll error — weak when vertical.
void GpsInsEKF::velCourseHeadingUpdate(const float vMeas_NED[3]) {
    float T_NED2B[3][3];
    Quat2DCM(T_NED2B, quat_BL_);
    const float d[3] = { T_NED2B[0][2], T_NED2B[1][2], T_NED2B[2][2] };

    const float psi_meas = std::atan2(vMeas_NED[1], vMeas_NED[0]);     // course (E,N)
    const float psi_pred = std::atan2(T_NED2B[0][1], T_NED2B[0][0]);   // nose azimuth

    float y = psi_meas - psi_pred;
    while (y >  (float)M_PI) y -= 2.0f * (float)M_PI;
    while (y < -(float)M_PI) y += 2.0f * (float)M_PI;

    const float R_course = 0.05f;   // ~13° course noise (rad²)
    const int   hidx[3] = {6, 7, 8};
    const float hval[3] = {2.0f*d[0], 2.0f*d[1], 2.0f*d[2]};
    applyScalarMeasUpdate(hidx, hval, 3, y, R_course, 1e-9f, /*gate_gyro_bias=*/true);
}

// ─── Heading update by body↔world lateral-acceleration matching ─────
// The aero side force (AoA + fins) is measured in the BODY frame (accelerometer
// lateral components) and in the WORLD frame (GNSS-derived horizontal accel).
// They are the same force, so the azimuth between them IS the roll/heading —
// the one DOF the velocity course cannot see near vertical (rolling the body
// does not move the nose, but it does rotate the lateral force in the world).
// Only the LATERAL body force is used (axial/nose component zeroed) so boost
// thrust doesn't dominate; caller gates on a clear lateral force in both frames.
void GpsInsEKF::accelMatchHeadingUpdate(const float aMeas[3], const float aWorldHoriz[2]) {
    float T_NED2B[3][3];
    Quat2DCM(T_NED2B, quat_BL_);
    const float d[3] = { T_NED2B[0][2], T_NED2B[1][2], T_NED2B[2][2] };

    // #1135 item 2: rotate the FULL body specific force into NED, not the
    // lateral part of it. This is an identity, not a tuning choice.
    //
    // The measurement is aWorldHoriz = d/dt of the GNSS NED velocity, i.e. the
    // horizontal KINEMATIC acceleration. An accelerometer reads f = a - g, so
    //     T_B2NED * f = a_NED - g_NED,   g_NED = (0, 0, g)
    // and because gravity is purely vertical in NED it drops out of the two
    // horizontal components exactly:
    //     (T_B2NED * f)_N = a_N,   (T_B2NED * f)_E = a_E
    // With the full force on both sides the prediction and the measurement are
    // literally the same physical quantity, so the innovation is an attitude
    // error and nothing else.
    //
    // The old comment argued the opposite — "only the LATERAL body force is
    // used (axial/nose component zeroed) so boost thrust doesn't dominate" —
    // but zeroing the axial term on the PREDICTION side does not remove its
    // horizontal projection from the MEASUREMENT side. That left both sides
    // carrying a different contaminant, each scaling as sin(tilt), measured on
    // the four 2026-08-29 flights (see #1135):
    //   - omitted axial term f_x*sin(tilt): 9.4-18.4 m/s^2 on boost, i.e. as
    //     large as or larger than the entire world-frame measurement;
    //   - gravity's lateral projection g*sin(tilt), which the world side does
    //     not have at all: 35-100% of pred_h.
    // Neither side was the aero side force the aid is documented to observe.
    // Rotating the whole vector removes both contaminants in one move.
    const float ax = aMeas[0], ay = aMeas[1], az = aMeas[2];
    const float a_pred_N = T_NED2B[0][0]*ax + T_NED2B[1][0]*ay + T_NED2B[2][0]*az;
    const float a_pred_E = T_NED2B[0][1]*ax + T_NED2B[1][1]*ay + T_NED2B[2][1]*az;
    const float pred_h = std::sqrt(a_pred_N*a_pred_N + a_pred_E*a_pred_E);
    const float meas_h = std::sqrt(aWorldHoriz[0]*aWorldHoriz[0] + aWorldHoriz[1]*aWorldHoriz[1]);
    if (pred_h < 0.5f || meas_h < 0.5f) return;   // need a clear signal on both sides

    const float psi_pred = std::atan2(a_pred_E, a_pred_N);
    const float psi_meas = std::atan2(aWorldHoriz[1], aWorldHoriz[0]);
    float y = psi_meas - psi_pred;
    while (y >  (float)M_PI) y -= 2.0f * (float)M_PI;
    while (y < -(float)M_PI) y += 2.0f * (float)M_PI;

    const float R_am = 0.20f;   // ~26° (rad²) — GNSS-derived accel is noisy
    const int   hidx[3] = {6, 7, 8};
    const float hval[3] = {2.0f*d[0], 2.0f*d[1], 2.0f*d[2]};
    applyScalarMeasUpdate(hidx, hval, 3, y, R_am, 1e-9f, /*gate_gyro_bias=*/true);
}

// ─── Measurement Update (GNSS correction) ───────────────────────────

void GpsInsEKF::measUpdate(double pMeas_D_rrm[3], float vMeas_NED_mps[3]) {
    // Position error in NED
    float T_E2NED[3][3];
    TransE2NED(T_E2NED, pEst_D_rrm_);

    double pMeas_ecef[3], pEst_ecef[3], pDelta[3];
    D2E(pMeas_ecef, pMeas_D_rrm);
    D2E(pEst_ecef, pEst_D_rrm_);
    for (int i=0;i<3;i++) pDelta[i]=pMeas_ecef[i]-pEst_ecef[i];

    float pErr_NED[3];
    for (int i=0;i<3;i++) { pErr_NED[i]=0; for (int j=0;j<3;j++) pErr_NED[i]+=T_E2NED[i][j]*(float)pDelta[j]; }

    float vErr_NED[3];
    for (int i=0;i<3;i++) vErr_NED[i]=vMeas_NED_mps[i]-vEst_NED_mps_[i];

    float y[6];
    for (int i=0;i<3;i++) { y[i]=pErr_NED[i]; y[i+3]=vErr_NED[i]; }

    // Scaled measurement noise.
    // Position noise scales as σ*scale (GNSS h_acc directly inflated),
    // so variance scales as scale².  Velocity noise scales as σ*√scale
    // (Doppler less affected than code phase), so variance scales as scale.
    float pos_scale2 = gpsNoiseScale_ * gpsNoiseScale_;
    float vel_scale  = gpsNoiseScale_;
    float R_scaled[6][6]={};
    for (int i=0;i<3;i++) { R_scaled[i][i]     = R_[i][i]     * pos_scale2;
                            R_scaled[i+3][i+3] = R_[i+3][i+3] * vel_scale; }

    // GnssAscentGate: a held-out vertical carries no information.  A zero
    // innovation and an effectively infinite variance on the two Down rows is
    // the horizontal-only update in the limit: K's Down columns vanish, the
    // horizontal gain is the 4-row optimum, and the one 6x6 path, Gate 2 below
    // (whose vertical terms then read zero) and the Joseph form stay as they
    // are.  1e12 is 6+ orders above any P the filter carries, and the pivoted
    // inversion takes it without trouble.
    if (gnssVerticalHeldOut_) {
        static constexpr float HELD_OUT_VAR = 1e12f;
        y[2] = 0.0f;
        y[5] = 0.0f;
        R_scaled[2][2] = HELD_OUT_VAR;
        R_scaled[5][5] = HELD_OUT_VAR;
    }

    // S = H * P * H^T + R_scaled.  H = [I6 | 0] (position rows read states
    // 0-2, velocity rows states 3-5), so H*P is just the first six ROWS of P
    // and H*P*H^T its top-left 6x6 block — no dense products needed.
    float S[36];
    for (int i=0;i<6;i++) for (int j=0;j<6;j++)
        S[i*6+j] = P_[i][j] + R_scaled[i][j];

    float S_inv[36];
    if (!invertMatrix6x6(S, S_inv)) return;  // singular S — skip update

    // ── Gate 2: split position / velocity innovation tests (#174) ──
    // A single 6-DOF NIS gate let a large innovation in one block — e.g.
    // vertical velocity lagging during high-g boost — reject the ENTIRE
    // pos+vel update, discarding the good horizontal-velocity correction so
    // horizontal velocity dead-reckons and runs away.  Test the position
    // (3-DOF) and velocity blocks independently; on a trip de-weight only that
    // block (inflate its R) rather than dropping the whole measurement.  The
    // velocity block is split further into horizontal (2-DOF) and vertical
    // (1-DOF): the boost vertical-velocity lag is exactly the inconsistency
    // that must not be allowed to de-weight the GOOD horizontal velocity — else
    // horizontal velocity dead-reckons and snaps to GNSS position each fix (the
    // sawtooth seen in flight stabilization).  Marginal precision of each block is the
    // inverse of that block of S.  chi²(0.001): 3-DOF≈16.27, 2≈13.82, 1≈10.83.
    {
        static constexpr float CHI2_GATE_3DOF = 16.27f;  // χ²(3, 0.001) — position
        static constexpr float CHI2_GATE_2DOF = 13.82f;  // χ²(2, 0.001) — horiz velocity
        static constexpr float CHI2_GATE_1DOF = 10.83f;  // χ²(1, 0.001) — vert  velocity
        float Spp[9] = { S[0],  S[1],  S[2],  S[6],  S[7],  S[8],  S[12], S[13], S[14] };
        float Sinv3[9];
        // Huber soft de-weight: when a block's NIS exceeds the gate, inflate
        // that block's R by sqrt(NIS/gate) instead of rejecting it.  An
        // inconsistent measurement is down-weighted but never fully discarded,
        // so the filter can still recover after it has drifted (e.g. a large
        // reacquired-GNSS innovation following a GNSS gap keeps pulling the
        // estimate back).
        //
        // #741: the inflation was (NIS/gate), NOT its square root, and that is
        // a different estimator with the opposite tail behaviour.  NIS goes as
        // y^2, so inflating R by NIS/gate makes the applied correction
        //
        //     K*y  ~  P*y / (P + R*y^2/gate)   ->   ~ 1/y   for large y
        //
        // i.e. a REDESCENDING influence function: the further the estimate has
        // drifted, the LESS each good fix pulls it back.  Huber's defining
        // property is the opposite — influence is BOUNDED, not vanishing — and
        // the comment here always claimed the bounded behaviour.  sqrt(NIS/gate)
        // makes R scale as y, so K*y tends to a constant and a drifted filter
        // keeps being pulled back at full strength.
        //
        // Measured against this file through the sim bindings (settle 60 s so P
        // is small, then step GNSS): fraction of the step closed after 10 s —
        //
        //     step    NIS/gate    sqrt(NIS/gate)
        //      2 m      63.5%         63.5%      (below the gate: unchanged)
        //     10 m      63.5%         63.5%
        //     30 m      25.3%         47.9%
        //     50 m       9.0%         31.6%
        //     81 m       3.4%         20.6%      <- the #741 separation
        //
        // Below the gate nothing changes, which is the point: only the outlier
        // regime is touched.  81 m is the observed nav-vs-GNSS landing gap on
        // the CENJARS flight, where the two solutions diverge during a 1.9 s
        // boost satellite outage and never reconverge.
        float infl_pos = 1.0f, infl_vh = 1.0f, infl_vd = 1.0f;
        if (invertMatrix3x3(Spp, Sinv3)) {
            float nis = 0.0f;
            for (int i=0;i<3;i++){ float r=0; for(int j=0;j<3;j++) r+=Sinv3[i*3+j]*y[j]; nis+=y[i]*r; }
            if (nis > CHI2_GATE_3DOF) infl_pos = std::sqrt(nis / CHI2_GATE_3DOF);
        }
        // Horizontal velocity (vN, vE) — 2×2 innovation block, indices 3,4.
        {
            const float a = S[21], b = S[22], c = S[27], d = S[28];  // [[vN-vN,vN-vE],[vE-vN,vE-vE]]
            const float det = a*d - b*c;
            if (fabsf(det) > 1e-12f) {
                const float yN = y[3], yE = y[4];
                // NIS = yᵀ Sₕ⁻¹ y, with Sₕ⁻¹ = (1/det)[[d,-b],[-c,a]].
                const float nis = (yN*(d*yN - b*yE) + yE*(a*yE - c*yN)) / det;
                if (nis > CHI2_GATE_2DOF) infl_vh = std::sqrt(nis / CHI2_GATE_2DOF);
            }
        }
        // Vertical velocity (vD) — 1×1 block, index 5. This is the term that
        // lags in high-g boost; isolating it keeps that lag from de-weighting
        // the horizontal velocity above.
        {
            const float Svd = S[35];
            if (Svd > 1e-12f) {
                const float nis = (y[5]*y[5]) / Svd;
                if (nis > CHI2_GATE_1DOF) infl_vd = std::sqrt(nis / CHI2_GATE_1DOF);
            }
        }
        if (infl_pos > 1.0f || infl_vh > 1.0f || infl_vd > 1.0f) {
            R_scaled[0][0]*=infl_pos; R_scaled[1][1]*=infl_pos; R_scaled[2][2]*=infl_pos;
            R_scaled[3][3]*=infl_vh;  R_scaled[4][4]*=infl_vh;  R_scaled[5][5]*=infl_vd;
            for (int i=0;i<6;i++) for (int j=0;j<6;j++)
                S[i*6+j] = P_[i][j] + R_scaled[i][j];
            if (!invertMatrix6x6(S, S_inv)) return;
        }
    }

    // K = P * H^T * S^-1.  P*H^T is the first six COLUMNS of P.
    float K[15][6]={};
    for (int i=0;i<15;i++) for (int j=0;j<6;j++) for (int k=0;k<6;k++) K[i][j]+=P_[i][k]*S_inv[k*6+j];

    // Gate attitude rows of K by cos⁴(pitch) to suppress GNSS attitude
    // corrections near vertical, where position/velocity innovations have
    // negligible attitude observability.  cos⁴ is much more aggressive
    // than cos² at high pitch (5.8e-5 vs 7.6e-3 at 85°), preventing
    // accumulated corruption from many GNSS updates during vertical flight.
    // Applied before Joseph form so covariance is consistent with the
    // actual correction.
    {
        float sp = std::sin(euler_BL_rad_[1]);
        float cos2p = 1.0f - sp * sp;
        float cos4p = cos2p * cos2p;
        for (int j = 0; j < 6; j++) {
            K[6][j] *= cos4p;
            K[7][j] *= cos4p;
            K[8][j] *= cos4p;
        }
    }

    // On the pad a still fix says of the tilt and the accelerometer bias
    // across the vertical what the levelling does, their sum, and with the
    // attitude rows gated above all of it would go to the bias: held there
    // too, by the same rule (see setLevelBiasHold).  In flight the bias is
    // GNSS's to learn, as before.
    if (levelBiasHold_ && onPad_) {
        float T_NED2B[3][3];
        Quat2DCM(T_NED2B, quat_BL_);
        const float down[3] = {T_NED2B[0][2], T_NED2B[1][2], T_NED2B[2][2]};
        accelBiasGainAlong(K, down);
    }

    // #1579: while the GNSS vertical is held out (GnssAscentGate) the vertical
    // flies on the IMU and the barometer, by design — so the horizontal fix
    // may not reach it through the covariance either.  It did: once the
    // barometer stopped masking it (static-port noise, baroMeasUpdate), the
    // Rolly Polly V replay's ascent altitude ran 12.2 m RMS off on horizontal
    // fixes alone, 4.7 m with this cut.  Cut before the Joseph form, so the
    // vertical keeps its variance instead of being reported as corrected.
    if (gnssVerticalHeldOut_)
        for (int j = 0; j < 6; j++) { K[2][j] = 0.0f; K[5][j] = 0.0f; }

    // Joseph form: P = (I-KH)*P*(I-KH)^T + K*R_scaled*K^T.  With H = [I6|0],
    // K*H = [K | 0] — a rank-6 block — so each product is one 15x15x6 pass
    // against the first six rows/columns instead of a dense 15^3 multiply
    // (~4.6k MACs total vs ~13.8k before, and no 15x15 intermediates for
    // KH/I_KH).  R_scaled is diagonal, so K*R*K^T contracts over one index.
    //
    //   A = (I-KH)*P    -> A[i][j] = P[i][j] - sum_k K[i][k]*P[k][j]   (k<6)
    //   B = A*(I-KH)^T  -> B[i][j] = A[i][j] - sum_k A[i][k]*K[j][k]   (k<6)
    //   P' = B + K*R*K^T
    float A[15][15];
    for (int i=0;i<15;i++) for (int j=0;j<15;j++) {
        float s = P_[i][j];
        for (int k=0;k<6;k++) s -= K[i][k]*P_[k][j];
        A[i][j] = s;
    }
    const float Rdiag[6] = {R_scaled[0][0], R_scaled[1][1], R_scaled[2][2],
                            R_scaled[3][3], R_scaled[4][4], R_scaled[5][5]};
    for (int i=0;i<15;i++) {
        float KRrow[6];
        for (int k=0;k<6;k++) KRrow[k]=K[i][k]*Rdiag[k];
        for (int j=0;j<15;j++) {
            float s = A[i][j];
            for (int k=0;k<6;k++) s += -A[i][k]*K[j][k] + KRrow[k]*K[j][k];
            P_[i][j] = s;
        }
    }

    // Symmetrize P
    for (int i=0;i<15;i++) for (int j=0;j<=i;j++) {
        float s=0.5f*(P_[i][j]+P_[j][i]); P_[i][j]=s; P_[j][i]=s;
    }

    stabilizeP();

    // State update: x = K * y
    float xk[15]={};
    for (int i=0;i<15;i++) for (int j=0;j<6;j++) xk[i]+=K[i][j]*y[j];

    // Apply corrections
    double Rew, Rns;
    EarthRad(pEst_D_rrm_[0], &Rew, &Rns);
    pEst_D_rrm_[2]-=xk[2];
    pEst_D_rrm_[0]+=xk[0]/(Rns+pEst_D_rrm_[2]);
    pEst_D_rrm_[1]+=xk[1]/((Rew+pEst_D_rrm_[2])*std::cos(pEst_D_rrm_[0]));

    for (int i=0;i<3;i++) {
        vEst_NED_mps_[i]+=xk[i+3];
        aBias_mps2_[i]+=xk[i+9];
        wBias_rps_[i]+=xk[i+12];
    }
    clampGyroBias();   // #508 backstop: no path may leave a non-physical bias

    // Attitude correction (K rows 6-8 already gated by cos²(pitch) above)
    float quatDelta[4]={1.0f, xk[6], xk[7], xk[8]};
    normalizeQuaternion(quatDelta, quatDelta);
    float qTemp[4];
    multiplyQuaternions(quat_BL_, quatDelta, qTemp);
    quat_BL_[0]=qTemp[0]; quat_BL_[1]=qTemp[1]; quat_BL_[2]=qTemp[2]; quat_BL_[3]=qTemp[3];
}

// ─── Barometer Measurement Update ───────────────────────────────────

void GpsInsEKF::baroMeasUpdate(EkfBaroData baro_data) {
    if (baro_data.time_us == baroTimePrev_) return;
    baroTimePrev_ = baro_data.time_us;

    // pEst_D_rrm_[2] stores altitude (positive-up), but the EKF state
    // vector index 2 is "Down" in NED.  H_baro = [0..0, -1, 0..0] at
    // index 2 maps the Down state to altitude: z_baro = -x_down = alt.
    //
    // Innovation: y = z - H*x = baro_alt - (-1)*(-down) = baro_alt - alt
    //           = baro_alt - pEst_D_rrm_[2]
    float y = (float)(baro_data.altitude_m - pEst_D_rrm_[2]);

    // H_baro is a single -1 at the Down state; the shared helper does the
    // gain, state correction, and rank-1 Joseph covariance update.
    // #1579: plus the static port's error at this dynamic pressure.
    const float spd = std::sqrt(vEst_NED_mps_[0]*vEst_NED_mps_[0] +
                                vEst_NED_mps_[1]*vEst_NED_mps_[1] +
                                vEst_NED_mps_[2]*vEst_NED_mps_[2]);
    const float port_m = BARO_PORT_K_M_PER_PA * dynamicPressurePa(spd, (float)pEst_D_rrm_[2]);

    const int   hidx[1] = {2};
    const float hval[1] = {-1.0f};
    applyScalarMeasUpdate(hidx, hval, 1, y, R_baro_ + port_m * port_m, 1e-10f);
}

// ─── Set Quaternion ─────────────────────────────────────────────────

void GpsInsEKF::setQuaternion(float q0_in, float q1_in, float q2_in, float q3_in) {
    float q_in[4] = {q0_in, q1_in, q2_in, q3_in};
    normalizeQuaternion(q_in, quat_BL_);

    // Update DCM
    float T_NED2B[3][3];
    Quat2DCM(T_NED2B, quat_BL_);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            T_B2NED[j][i] = T_NED2B[i][j];

    // Update Euler angles
    Quat2Euler(quat_BL_, euler_BL_rad_);

    // Reset attitude covariance to near-zero (perfect orientation knowledge)
    // and zero all cross-covariances with attitude states
    float att_var = 1e-6f;  // (0.001 rad)^2 ~ 0.06 deg
    for (int i = 6; i <= 8; i++) {
        for (int j = 0; j < 15; j++) {
            P_[i][j] = 0.0f;
            P_[j][i] = 0.0f;
        }
        P_[i][i] = att_var;
    }
}

void GpsInsEKF::setAttitudeCovariance(float tilt_sigma_rad, float heading_sigma_rad) {
    // NED-frame rotation error φ_N with covariance diag(t², t², h²); the error
    // state is the body-frame half angle x = ½·C_N2B·φ_N, so P = ¼·C·diag·Cᵀ.
    // Cross-covariances with the attitude are cleared, as setQuaternion() does.
    float C[3][3];
    Quat2DCM(C, quat_BL_);   // NED -> body
    const float dg[3] = {tilt_sigma_rad * tilt_sigma_rad, tilt_sigma_rad * tilt_sigma_rad,
                         heading_sigma_rad * heading_sigma_rad};
    for (int i = 6; i <= 8; i++)
        for (int j = 0; j < 15; j++) { P_[i][j] = 0.0f; P_[j][i] = 0.0f; }
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            float sacc = 0.0f;
            for (int k = 0; k < 3; k++) sacc += C[i][k] * dg[k] * C[j][k];
            P_[6 + i][6 + j] = 0.25f * sacc;
        }
}

// ─── Quaternion to Euler ────────────────────────────────────────────

void GpsInsEKF::Quat2Euler(float q[4], float euler[3]) {
    euler[0] = std::atan2(2.0f*(q[0]*q[1]+q[2]*q[3]),
                          1.0f-2.0f*(q[1]*q[1]+q[2]*q[2]));
    float sinp = 2.0f*(q[0]*q[2]-q[3]*q[1]);
    if (std::fabs(sinp)>=1)
        euler[1] = std::copysign((float)M_PI/2.0f, sinp);
    else
        euler[1] = std::asin(sinp);
    euler[2] = std::atan2(2.0f*(q[0]*q[3]+q[1]*q[2]),
                          1.0f-2.0f*(q[2]*q[2]+q[3]*q[3]));
}
