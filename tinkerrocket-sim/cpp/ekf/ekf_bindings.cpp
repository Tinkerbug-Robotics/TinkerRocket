#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include "TR_GpsInsEKF.h"
#include "TR_GeoMag.h"

namespace py = pybind11;

PYBIND11_MODULE(_ekf, m) {
    m.doc() = "GPS/INS Fusion EKF (shared library: TR_GpsInsEKF)";

    // WMM2025 declination — the same routine the flight computer calls once at
    // EKF init (main.cpp) before setDeclination().  Exposed so the replay can
    // reproduce the firmware's TRUE-north heading reference exactly rather than
    // approximating it: without it the mag update converges to MAGNETIC north
    // and the whole attitude carries a constant declination-sized yaw offset.
    m.def("declination_rad", &TR_GeoMag::declinationRad,
          py::arg("lat_rad"), py::arg("lon_rad"), py::arg("alt_m"),
          py::arg("decimal_year"),
          "Magnetic declination in radians (east-positive), WMM2025.");

    // #1304: the full field, so a replay can hand the filter the same
    // validity reference the firmware computes at fix. Returns (N, E, D) µT.
    m.def("geomag_field_ned_uT", [](double lat_rad, double lon_rad, double alt_m,
                                    double decimal_year) {
        float b[3];
        TR_GeoMag::fieldNED_uT(lat_rad, lon_rad, alt_m, decimal_year, b);
        return py::make_tuple(b[0], b[1], b[2]);
    }, py::arg("lat_rad"), py::arg("lon_rad"), py::arg("alt_m"),
       py::arg("decimal_year"));

    // Expose under the old Python names for backward-compatibility
    py::class_<EkfIMUData>(m, "IMUData")
        .def(py::init<>())
        .def_readwrite("time_us", &EkfIMUData::time_us)
        .def_readwrite("acc_x", &EkfIMUData::acc_x)
        .def_readwrite("acc_y", &EkfIMUData::acc_y)
        .def_readwrite("acc_z", &EkfIMUData::acc_z)
        .def_readwrite("gyro_x", &EkfIMUData::gyro_x)
        .def_readwrite("gyro_y", &EkfIMUData::gyro_y)
        .def_readwrite("gyro_z", &EkfIMUData::gyro_z)
        // #1190: the caller's per-raw-sample saturation verdicts (the replay
        // judges every logged sample between two EKF ticks per sensor axis, as
        // the FC drain loop does; the sim its per-axis clip).
        .def_readwrite("gyro_railed", &EkfIMUData::gyro_railed)
        .def_readwrite("accel_railed", &EkfIMUData::accel_railed);

    py::class_<EkfGNSSData>(m, "GNSSData")
        .def(py::init<>())
        .def_readwrite("time_us", &EkfGNSSData::time_us)
        .def_readwrite("ecef_x", &EkfGNSSData::ecef_x)
        .def_readwrite("ecef_y", &EkfGNSSData::ecef_y)
        .def_readwrite("ecef_z", &EkfGNSSData::ecef_z)
        .def_readwrite("ecef_vx", &EkfGNSSData::ecef_vx)
        .def_readwrite("ecef_vy", &EkfGNSSData::ecef_vy)
        .def_readwrite("ecef_vz", &EkfGNSSData::ecef_vz);

    py::class_<EkfGNSSDataLLA>(m, "GNSSDataLLA")
        .def(py::init<>())
        .def_readwrite("time_us", &EkfGNSSDataLLA::time_us)
        .def_readwrite("lat_rad", &EkfGNSSDataLLA::lat_rad)
        .def_readwrite("lon_rad", &EkfGNSSDataLLA::lon_rad)
        .def_readwrite("alt_m", &EkfGNSSDataLLA::alt_m)
        .def_readwrite("vel_n_mps", &EkfGNSSDataLLA::vel_n_mps)
        .def_readwrite("vel_e_mps", &EkfGNSSDataLLA::vel_e_mps)
        .def_readwrite("vel_d_mps", &EkfGNSSDataLLA::vel_d_mps);

    py::class_<EkfMagData>(m, "MagData")
        .def(py::init<>())
        .def_readwrite("time_us", &EkfMagData::time_us)
        .def_readwrite("mag_x", &EkfMagData::mag_x)
        .def_readwrite("mag_y", &EkfMagData::mag_y)
        .def_readwrite("mag_z", &EkfMagData::mag_z);

    py::class_<EkfBaroData>(m, "BaroData")
        .def(py::init<>())
        .def_readwrite("time_us", &EkfBaroData::time_us)
        .def_readwrite("altitude_m", &EkfBaroData::altitude_m);

    py::class_<GpsInsEKF>(m, "GpsInsEKF")
        .def(py::init<>())
        // ECEF init (simulation path — backward compatible)
        .def("init", py::overload_cast<EkfIMUData, EkfGNSSData, EkfMagData>(&GpsInsEKF::init),
             py::arg("imu"), py::arg("gnss"), py::arg("mag"))
        // LLA init (flight computer path)
        .def("init_lla", py::overload_cast<EkfIMUData, EkfGNSSDataLLA, EkfMagData>(&GpsInsEKF::init),
             py::arg("imu"), py::arg("gnss"), py::arg("mag"))
        // ECEF update (simulation path — backward compatible)
        .def("update", py::overload_cast<bool, EkfIMUData, EkfGNSSData, EkfMagData>(&GpsInsEKF::update),
             py::arg("use_ahrs_acc"), py::arg("imu"), py::arg("gnss"), py::arg("mag"))
        // LLA update (flight computer path)
        .def("update_lla", py::overload_cast<bool, EkfIMUData, EkfGNSSDataLLA, EkfMagData>(&GpsInsEKF::update),
             py::arg("use_ahrs_acc"), py::arg("imu"), py::arg("gnss"), py::arg("mag"))
        .def("baro_meas_update", &GpsInsEKF::baroMeasUpdate,
             py::arg("baro"))
        .def("set_quaternion", [](GpsInsEKF& self, float q0, float q1, float q2, float q3) {
            self.setQuaternion(q0, q1, q2, q3);
        }, py::arg("q0"), py::arg("q1"), py::arg("q2"), py::arg("q3"))
        .def("set_position", &GpsInsEKF::setPosition,
             py::arg("lat_rad"), py::arg("lon_rad"), py::arg("alt_m"))
        .def("set_velocity", &GpsInsEKF::setVelocity,
             py::arg("vn"), py::arg("ve"), py::arg("vd"))
        .def("shift_gyro_bias",
             [](GpsInsEKF& e, float x, float y, float z) {
                 const float d[3] = {x, y, z};
                 e.shiftGyroBias(d);
             },
             "The gyro's zero-rate offsets changed: every sample reads this much lower (rad/s, body FRD)")
        .def("set_gyro_bias", &GpsInsEKF::setGyroBias,
             py::arg("x_rps"), py::arg("y_rps"), py::arg("z_rps"), py::arg("var_rps2"),
             "#1412: inject converged gyro bias + its variance (rad/s, (rad/s)^2).")
        .def("set_accel_bias", &GpsInsEKF::setAccelBias,
             py::arg("x"), py::arg("y"), py::arg("z"), py::arg("var"),
             "#1412: inject converged accel bias + its variance (m/s^2, (m/s^2)^2).")
        .def("set_declination", &GpsInsEKF::setDeclination,
             py::arg("decl_rad"))
        // #1303/#1304: the magnetometer's validity reference and verdict, and
        // the on/off switch for the two GNSS heading aids — a replay has to be
        // able to turn the aids back on to score them against flight data.
        .def("set_mag_reference", [](GpsInsEKF& self, float n, float e, float d) {
            const float ned[3] = {n, e, d};
            self.setMagReference(ned);
        }, py::arg("north_uT"), py::arg("east_uT"), py::arg("down_uT"))
        .def("mag_reference_valid", &GpsInsEKF::getMagReferenceValid)
        .def("mag_reference_total_uT", &GpsInsEKF::getMagReferenceTotal_uT)
        .def("mag_magnitude_error_uT", &GpsInsEKF::getMagMagnitudeError_uT)
        .def("mag_cal_suspect", &GpsInsEKF::getMagCalSuspect)
        .def("mag_fused_count", &GpsInsEKF::getMagFusedCount)
        .def("mag_rejected_count", &GpsInsEKF::getMagRejectedCount)
        .def("set_mag_magnitude_tolerance", &GpsInsEKF::setMagMagnitudeTolerance,
             py::arg("frac"))
        .def("set_gnss_heading_aids", [](GpsInsEKF& self, bool fuse) {
            self.setGnssHeadingAids(fuse ? GpsInsEKF::GnssHeadingAids::Fuse
                                         : GpsInsEKF::GnssHeadingAids::Off);
        }, py::arg("fuse"))
        .def("gnss_heading_aids_enabled", [](const GpsInsEKF& self) {
            return self.getGnssHeadingAids() == GpsInsEKF::GnssHeadingAids::Fuse;
        })
        .def("set_nose_first_flight", &GpsInsEKF::setNoseFirstFlight,
             py::arg("nose_first"))
        .def("get_nose_first_flight", &GpsInsEKF::getNoseFirstFlight)
        // The pad's rate update: the caller says when the rocket stands on its
        // rail; set_pad_rate_update(False) is the filter before it.
        .def("set_on_pad", &GpsInsEKF::setOnPad, py::arg("on_pad"))
        .def("get_on_pad", &GpsInsEKF::getOnPad)
        .def("set_pad_rate_update", &GpsInsEKF::setPadRateUpdate, py::arg("on"))
        .def("get_pad_rate_update", &GpsInsEKF::getPadRateUpdate)
        // The pad's levelling leaves the accelerometer bias across the
        // vertical alone; False, and set_accel_bias(0, 0, 0, 0.981**2) after
        // init, is the filter before it.
        .def("set_level_bias_hold", &GpsInsEKF::setLevelBiasHold, py::arg("on"))
        .def("get_level_bias_hold", &GpsInsEKF::getLevelBiasHold)
        .def("pad_rate_blocks", &GpsInsEKF::padRateBlocks)
        .def("pad_rate_rejects", &GpsInsEKF::padRateRejects)
        // #1580: canopy mode (velocity/position GNSS-led under a parachute).
        .def("under_canopy", &GpsInsEKF::underCanopy)
        // #1578: the attitude covariance from tilt / heading 1σ (NED-frame).
        .def("set_attitude_covariance", &GpsInsEKF::setAttitudeCovariance,
             py::arg("tilt_sigma_rad"), py::arg("heading_sigma_rad"))
        .def("set_gps_noise_scale", &GpsInsEKF::setGpsNoiseScale,
             py::arg("scale"))
        .def("get_gps_noise_scale", &GpsInsEKF::getGpsNoiseScale)
        // GnssAscentGate: GNSS altitude + vertical velocity not fused while set.
        .def("set_gnss_vertical_held_out", &GpsInsEKF::setGnssVerticalHeldOut,
             py::arg("held"))
        .def("get_gnss_vertical_held_out", &GpsInsEKF::getGnssVerticalHeldOut)
        // #1190 shock gate: the settle window and its counters.
        .def("set_shock_gate_settle", &GpsInsEKF::setShockGateSettle, py::arg("settle_us"))
        .def("shock_gate_trips", &GpsInsEKF::shockGateTrips)
        .def("shock_gate_hold_ticks", &GpsInsEKF::shockGateHoldTicks)
        .def("shock_gate_held", &GpsInsEKF::shockGateHeld)
        .def("get_orientation", [](const GpsInsEKF& self) {
            float r[3]; self.getOrientEst(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_position", [](const GpsInsEKF& self) {
            double r[3]; self.getPosEst(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_velocity", [](const GpsInsEKF& self) {
            float r[3]; self.getVelEst(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_accel_est", [](const GpsInsEKF& self) {
            float r[3]; self.getAccelEst(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_accel_bias", [](const GpsInsEKF& self) {
            float r[3]; self.getAccelBias(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_rot_rate_est", [](const GpsInsEKF& self) {
            float r[3]; self.getRotRateEst(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_rot_rate_bias", [](const GpsInsEKF& self) {
            float r[3]; self.getRotRateBias(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_quaternion", [](const GpsInsEKF& self) {
            float r[4]; self.getQuaternion(r);
            return py::make_tuple(r[0], r[1], r[2], r[3]);
        })
        .def("get_cov_pos", [](const GpsInsEKF& self) {
            float r[3]; self.getCovPos(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_cov_vel", [](const GpsInsEKF& self) {
            float r[3]; self.getCovVel(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_cov_orient", [](const GpsInsEKF& self) {
            float r[3]; self.getCovOrient(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_cov_accel_bias", [](const GpsInsEKF& self) {
            float r[3]; self.getCovAccelBias(r);
            return py::make_tuple(r[0], r[1], r[2]);
        })
        .def("get_cov_rot_rate_bias", [](const GpsInsEKF& self) {
            float r[3]; self.getCovRotRateBias(r);
            return py::make_tuple(r[0], r[1], r[2]);
        });
    // NB: get_baro_offset / get_cov_baro_offset bindings removed — the
    // component EKF is now 15-state (baro folded into position altitude).
    // Altitude and its covariance can be read via get_pos_est()/get_cov_pos().
}
