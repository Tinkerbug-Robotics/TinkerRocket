"""Build script for C++ pybind11 extensions (PID controller, EKF, FlightStabilization, ControlMixer).

All shared component sources live under ``tinkerrocket-idf/components/`` —
the canonical ESP-IDF component tree that is also flashed to the rocket.
TR_FlightStabilization is a git submodule pointing at Tinkerbug-Robotics/TR_FlightStabilization,
registered as a first-class IDF component under components/.

Migrated component headers unconditionally include <compat.h>, so the
pybind11 extensions add ``tests_cpp/host_shim`` (a small Arduino/compat
shim shared with the cpp unit tests) to their include path. TR_FlightStabilization
is framework-neutral (no <compat.h> include) and needs no shim.
"""
import os
from pybind11.setup_helpers import Pybind11Extension, build_ext
from setuptools import setup

_HERE = os.path.dirname(os.path.abspath(__file__))

# Canonical ESP-IDF component sources.
SHARED_LIB_DIR = os.path.relpath(
    os.path.join(_HERE, "..", "tinkerrocket-idf", "components"), _HERE
)
# Host-side shim providing Arduino.h/compat.h for components that #include <compat.h>.
SHIM_DIR = os.path.relpath(
    os.path.join(_HERE, "..", "tests_cpp", "host_shim"), _HERE
)

ext_modules = [
    Pybind11Extension(
        "tinkerrocket_sim._pid",
        ["cpp/pid/pid_bindings.cpp"],
        include_dirs=["cpp/pid", "cpp/common"],
        cxx_std=17,
    ),
]

# EKF: build from shared TR_GpsInsEKF library.
# TR_GeoMag rides along: the firmware feeds the EKF a WMM2025 declination at init,
# so a replay that cannot compute the same declination cannot reproduce the
# firmware's heading (it converges to magnetic north instead of true north).
ekf_lib_dir = os.path.join(SHARED_LIB_DIR, "TR_GpsInsEKF")
geomag_lib_dir = os.path.join(SHARED_LIB_DIR, "TR_GeoMag")
if os.path.exists("cpp/ekf/ekf_bindings.cpp") and os.path.exists(ekf_lib_dir):
    ext_modules.append(
        Pybind11Extension(
            "tinkerrocket_sim._ekf",
            [
                os.path.join(ekf_lib_dir, "TR_GpsInsEKF.cpp"),
                os.path.join(geomag_lib_dir, "TR_GeoMag.cpp"),
                "cpp/ekf/ekf_bindings.cpp",
            ],
            include_dirs=[SHIM_DIR, ekf_lib_dir, geomag_lib_dir,
                          "cpp/ekf", "cpp/common"],
            cxx_std=17,
        ),
    )

# FlightStabilization: private submodule under components/. Optional — if the
# submodule is not initialized, skip the _flight_stabilization pybind11 extension and
# the sim still builds + tests run for everything else (PID, EKF, mixer).
# No compat shim needed — the library is framework-neutral.
#
# TR_SKIP_FLIGHT_STABILIZATION=1 also skips it when the submodule IS present but its bindings
# are out of sync with it (e.g. a work-in-progress checkout where the binding calls
# an API the library no longer exposes). Without this escape hatch a stale flight stabilization
# binding takes the whole package down with it — including the EKF extension the
# flight-replay tooling depends on, which has nothing to do with flight stabilization.
flight_stabilization_src = os.path.join(SHARED_LIB_DIR, "TR_FlightStabilization", "TR_FlightStabilization.cpp")
if (os.environ.get("TR_SKIP_FLIGHT_STABILIZATION") not in ("1", "true", "TRUE")
        and os.path.exists("cpp/flight_stabilization/flight_stabilization_bindings.cpp")
        and os.path.exists(flight_stabilization_src)):
    flight_stabilization_lib_dir = os.path.join(SHARED_LIB_DIR, "TR_FlightStabilization")
    ext_modules.append(
        Pybind11Extension(
            "tinkerrocket_sim._flight_stabilization",
            [
                os.path.join(flight_stabilization_lib_dir, "TR_FlightStabilization.cpp"),
                "cpp/flight_stabilization/flight_stabilization_bindings.cpp",
            ],
            include_dirs=[flight_stabilization_lib_dir, "cpp/common"],
            cxx_std=17,
        ),
    )
else:
    print(
        "NOTE: TR_FlightStabilization submodule not initialized — skipping the _flight_stabilization "
        "pybind11 extension. (To enable: "
        "git submodule update --init tinkerrocket-idf/components/TR_FlightStabilization)"
    )

# ControlMixer: build from shared TR_ControlMixer + TR_PID libraries
mixer_lib_dir = os.path.join(SHARED_LIB_DIR, "TR_ControlMixer")
pid_lib_dir = os.path.join(SHARED_LIB_DIR, "TR_PID")
if (os.path.exists("cpp/mixer/mixer_bindings.cpp") and
        os.path.exists(mixer_lib_dir) and os.path.exists(pid_lib_dir)):
    ext_modules.append(
        Pybind11Extension(
            "tinkerrocket_sim._mixer",
            [
                os.path.join(mixer_lib_dir, "TR_ControlMixer.cpp"),
                os.path.join(pid_lib_dir, "TR_PID.cpp"),
                "cpp/mixer/mixer_bindings.cpp",
            ],
            include_dirs=[SHIM_DIR, mixer_lib_dir, pid_lib_dir, "cpp/common"],
            cxx_std=17,
        ),
    )

# ServoControl: the real firmware roll controller (controlAngle cascade, V^2
# gain schedule, KP_ANGLE rate cap). Build from shared TR_ServoControl_ledc_mult
# + TR_PID; needs the host shim for <compat.h> and the stubbed <driver/ledc.h>.
servo_lib_dir = os.path.join(SHARED_LIB_DIR, "TR_ServoControl_ledc_mult")
# ServoConfigGate.h (the SERVO_CONFIG acceptance policy, shared with the OC)
# lives in the header-only types component, and TR_ServoControl_ledc_mult.h
# includes it.
types_lib_dir = os.path.join(SHARED_LIB_DIR, "TR_RocketComputerTypes")
if (os.path.exists("cpp/servo/servo_bindings.cpp") and
        os.path.exists(servo_lib_dir) and os.path.exists(pid_lib_dir)):
    ext_modules.append(
        Pybind11Extension(
            "tinkerrocket_sim._servo",
            [
                os.path.join(servo_lib_dir, "TR_ServoControl_ledc_mult.cpp"),
                os.path.join(pid_lib_dir, "TR_PID.cpp"),
                "cpp/servo/servo_bindings.cpp",
            ],
            include_dirs=[SHIM_DIR, servo_lib_dir, types_lib_dir, pid_lib_dir,
                          "cpp/common"],
            cxx_std=17,
        ),
    )

# Raw-GNSS tightly coupled filter (#1600): the LC86G's RTCM through the flight
# code's own parser (TR_GNSSReceiverLC86_Serial), ephemeris store and
# measurement builder (TR_GNSSRaw), and the filter (TR_RawGnssEKF, its carrier
# range rate too), with the receivers' profiles, for the gnss repo's bench
# scorer to run beside the prototype it was ported from and for a log replayed
# through the flight code with the carrier observed or fused.
# The receiver's C core (eph.c, atmo.c) comes in through a C++ wrapper.
gnss_raw_dir = os.path.join(SHARED_LIB_DIR, "TR_GNSSRaw")
raw_ekf_dir = os.path.join(SHARED_LIB_DIR, "TR_RawGnssEKF")
lc86_dir = os.path.join(SHARED_LIB_DIR, "TR_GNSSReceiverLC86_Serial")
shadow_dir = os.path.join(SHARED_LIB_DIR, "TR_RawGnssShadow")
if (os.path.exists("cpp/rawgnss/rawgnss_bindings.cpp") and
        os.path.exists(gnss_raw_dir) and os.path.exists(raw_ekf_dir)):
    ext_modules.append(
        Pybind11Extension(
            "tinkerrocket_sim._rawgnss",
            [
                "cpp/rawgnss/gnss_core_c.cpp",
                os.path.join(gnss_raw_dir, "RtcmEphemeris.cpp"),
                os.path.join(gnss_raw_dir, "EphemerisStore.cpp"),
                os.path.join(gnss_raw_dir, "RawMeasBuilder.cpp"),
                os.path.join(gnss_raw_dir, "RawMeasCarrier.cpp"),
                os.path.join(gnss_raw_dir, "RawMeasBuilderLite.cpp"),
                os.path.join(raw_ekf_dir, "TR_RawGnssEKF.cpp"),
                os.path.join(raw_ekf_dir, "TR_RawGnssCarrier.cpp"),
                os.path.join(shadow_dir, "HeadingFit.cpp"),
                os.path.join(lc86_dir, "Lc86Parser.cpp"),
                os.path.join(lc86_dir, "Rtcm3Msm.cpp"),
                "cpp/rawgnss/rawgnss_bindings.cpp",
            ],
            include_dirs=[SHIM_DIR, gnss_raw_dir, os.path.join(gnss_raw_dir, "include"),
                          raw_ekf_dir, lc86_dir, types_lib_dir, shadow_dir],
            cxx_std=17,
        ),
    )

setup(
    ext_modules=ext_modules,
    cmdclass={"build_ext": build_ext},
)
