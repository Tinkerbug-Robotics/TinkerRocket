#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "TR_FlightStabilization.h"

namespace py = pybind11;

PYBIND11_MODULE(_flight_stabilization, m) {
    m.doc() = "Flight stabilization (shared library: TR_FlightStabilization)";

    py::class_<TR_FlightStabilization>(m, "FlightStabilization")
        .def(py::init<>())
        .def("configure", &TR_FlightStabilization::configure,
             py::arg("nav_gain"), py::arg("max_accel_mps2"),
             py::arg("target_alt_m"))
        .def("configure_station_keep", &TR_FlightStabilization::configureStationKeep,
             py::arg("kp_pos_per_s2"), py::arg("kd_vel_per_s"),
             py::arg("max_accel_mps2"))
        .def("get_mode", [](const TR_FlightStabilization& self) {
            return static_cast<int>(self.getMode());
        })
        .def("update", [](TR_FlightStabilization& self,
                          std::array<float, 3> pos_enu,
                          std::array<float, 3> vel_ned,
                          float dt) {
            return self.update(pos_enu.data(), vel_ned.data(), dt);
        }, py::arg("pos_enu"), py::arg("vel_ned"), py::arg("dt"))
        .def("get_accel_east_cmd", &TR_FlightStabilization::getAccelEastCmd)
        .def("get_accel_north_cmd", &TR_FlightStabilization::getAccelNorthCmd)
        .def("get_accel_up_cmd", &TR_FlightStabilization::getAccelUpCmd)
        .def("get_los_angle_deg", &TR_FlightStabilization::getLosAngleDeg)
        .def("get_closing_velocity", &TR_FlightStabilization::getClosingVelocity)
        .def("get_range", &TR_FlightStabilization::getRange)
        .def("get_lateral_offset", &TR_FlightStabilization::getLateralOffset)
        .def("is_active", &TR_FlightStabilization::isActive)
        .def("is_cpa_reached", &TR_FlightStabilization::isCpaReached)
        // #435 Drift-Cast horizontal aim point.  A separate named setter, not
        // extra args on configure_station_keep: C++ default arguments are
        // invisible through &TR_FlightStabilization::configureStationKeep, so widening
        // that arity would break the py::arg annotations above at COMPILE time.
        .def("set_horizontal_target", &TR_FlightStabilization::setHorizontalTarget,
             py::arg("target_e_m"), py::arg("target_n_m"))
        .def("get_target_east", &TR_FlightStabilization::getTargetEast)
        .def("get_target_north", &TR_FlightStabilization::getTargetNorth)
        .def("get_target_offset", &TR_FlightStabilization::getTargetOffset)
        .def("reset", &TR_FlightStabilization::reset);
}
