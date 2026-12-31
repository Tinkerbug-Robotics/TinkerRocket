cmake_minimum_required(VERSION 3.16)
project(tinkerrocket_tests C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---------- GoogleTest via FetchContent ----------
include(FetchContent)
FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

include(GoogleTest)
enable_testing()

# TR_FlightLog's cross-core lock (#388) is a std::mutex on the host build, which
# needs pthread on Linux. Targets that compile TR_FlightLog.cpp link this.
find_package(Threads REQUIRED)

# ---------- Path shortcuts ----------
# Component sources now live under the ESP-IDF tree. The libraries/
# mirror is being removed in a follow-up; all paths below point at
# the canonical components/ tree.
set(LIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/components")
set(SHIM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/host_shim")

# Every target needs ${SHIM_DIR} on its include path because the
# component headers now #include <compat.h> (previously <Arduino.h>).
# The shim resolves both to the host-side Arduino.h stub.

# ---------- test_pid ----------
add_executable(test_pid test_pid.cpp
    ${LIB_DIR}/TR_PID/TR_PID.cpp
)
target_include_directories(test_pid PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_PID
)
target_link_libraries(test_pid GTest::gtest_main)
gtest_discover_tests(test_pid)

# ---------- test_servo_control ----------
# TR_ServoControl's LEDC calls resolve to the host_shim no-ops; the
# controller math (controlAngle cascade, gain schedule, #372 setpoint
# semantics) runs as on target.
add_executable(test_servo_control test_servo_control.cpp
    ${LIB_DIR}/TR_ServoControl_ledc_mult/TR_ServoControl_ledc_mult.cpp
    ${LIB_DIR}/TR_PID/TR_PID.cpp
)
target_include_directories(test_servo_control PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_ServoControl_ledc_mult
    ${LIB_DIR}/TR_PID
)
target_link_libraries(test_servo_control GTest::gtest_main)
gtest_discover_tests(test_servo_control)

# ---------- test_fin_eject_policy ----------
# #1768: once the eject occurs (the deployment detected, or a deployment charge
# fired) the fins' pulse train is cut, then the servo rail, for the rest of the
# flight (flight_computer/main/fin_eject_policy.h); flown with the real
# TR_ServoControl (LEDC duty recorded by the host shim).
add_executable(test_fin_eject_policy test_fin_eject_policy.cpp
    ${LIB_DIR}/TR_ServoControl_ledc_mult/TR_ServoControl_ledc_mult.cpp
    ${LIB_DIR}/TR_PID/TR_PID.cpp
)
target_include_directories(test_fin_eject_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_ServoControl_ledc_mult
    ${LIB_DIR}/TR_PID
    ${LIB_DIR}/../projects/flight_computer/main   # fin_eject_policy.h only
)
target_link_libraries(test_fin_eject_policy GTest::gtest_main)
gtest_discover_tests(test_fin_eject_policy)

# ---------- test_restore_control_policy ----------
# #1769: after an FC reboot in flight the fins hold neutral until the restored
# filter's velocity is trusted, and angle mode stays off (flight_computer/main/
# restore_control_policy.h); the real RawNavAdapter and GpsInsEKF after a
# restore, and a restored flight with the real TR_ServoControl.
add_executable(test_restore_control_policy test_restore_control_policy.cpp
    ${LIB_DIR}/TR_ServoControl_ledc_mult/TR_ServoControl_ledc_mult.cpp
    ${LIB_DIR}/TR_PID/TR_PID.cpp
    ${LIB_DIR}/TR_GpsInsEKF/TR_GpsInsEKF.cpp
    ${LIB_DIR}/TR_GeoMag/TR_GeoMag.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
)
target_include_directories(test_restore_control_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_ServoControl_ledc_mult
    ${LIB_DIR}/TR_PID
    ${LIB_DIR}/TR_GpsInsEKF
    ${LIB_DIR}/TR_GeoMag
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/../projects/flight_computer/main   # restore_control_policy.h, raw_nav_adapter.h
)
# the adapter as the V10's raw images build it (its hold over a stop in flight)
target_compile_definitions(test_restore_control_policy PRIVATE
    TR_RAW_NAV_MOSAIC=1 TR_RAW_NAV_SDR=1 TR_RAW_NAV_PX1105R=1)
target_link_libraries(test_restore_control_policy GTest::gtest_main)
gtest_discover_tests(test_restore_control_policy)

# ---------- test_servo_pad_policy ----------
# #1770: with servo control off a servo test's stop still settles to neutral
# and relaxes, and the #363 failsafe stows (flight_computer/main/
# servo_pad_policy.h); a pad session and flight with the real TR_ServoControl.
add_executable(test_servo_pad_policy test_servo_pad_policy.cpp
    ${LIB_DIR}/TR_ServoControl_ledc_mult/TR_ServoControl_ledc_mult.cpp
    ${LIB_DIR}/TR_PID/TR_PID.cpp
)
target_include_directories(test_servo_pad_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_ServoControl_ledc_mult
    ${LIB_DIR}/TR_PID
    ${LIB_DIR}/../projects/flight_computer/main   # servo_pad_policy.h only
)
target_link_libraries(test_servo_pad_policy GTest::gtest_main)
gtest_discover_tests(test_servo_pad_policy)

# ---------- test_roll_path_parity ----------
# The FC mixes roll-only control in two places — the ground test via
# TR_ControlMixer, the flight via TR_ServoControl — so this links both and
# asserts they drive the servos identically.  See the file header.
add_executable(test_roll_path_parity test_roll_path_parity.cpp
    ${LIB_DIR}/TR_ServoControl_ledc_mult/TR_ServoControl_ledc_mult.cpp
    ${LIB_DIR}/TR_ControlMixer/TR_ControlMixer.cpp
    ${LIB_DIR}/TR_PID/TR_PID.cpp
)
target_include_directories(test_roll_path_parity PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_ServoControl_ledc_mult
    ${LIB_DIR}/TR_ControlMixer
    ${LIB_DIR}/TR_PID
)
target_link_libraries(test_roll_path_parity GTest::gtest_main)
gtest_discover_tests(test_roll_path_parity)

# ---------- test_servo_config_gate ----------
# ServoConfigGate.h is header-only and shared by BOTH computers; these tests
# are what stops the FC's policy and the OC's cache drifting apart again.
add_executable(test_servo_config_gate test_servo_config_gate.cpp)
target_include_directories(test_servo_config_gate PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_servo_config_gate GTest::gtest_main)
gtest_discover_tests(test_servo_config_gate)

# ---------- test_pid_config_gate ----------
# #1727: PidConfigGate.h is header-only and shared by BOTH computers (the FC
# applies and saves the roll PID config, the OC caches it for the readback);
# these tests pin the rule both refuse by.
add_executable(test_pid_config_gate test_pid_config_gate.cpp)
target_include_directories(test_pid_config_gate PRIVATE
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_pid_config_gate GTest::gtest_main)
gtest_discover_tests(test_pid_config_gate)

# ---------- test_uplink_address_policy ----------
# #1724: UplinkAddressPolicy.h is header-only and shared by the out computer
# (which runs a pyro test only when the uplink names it) and the base station
# (which never relays one to the broadcast id).
add_executable(test_uplink_address_policy test_uplink_address_policy.cpp)
target_include_directories(test_uplink_address_policy PRIVATE
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_uplink_address_policy GTest::gtest_main)
gtest_discover_tests(test_uplink_address_policy)

# ---------- test_pyro_test_age_policy ----------
# PyroTestAgePolicy.h is header-only and shared by all three boards: a pyro
# test that waited too long on its way (the out computer's Bluetooth ring
# during a file download, its LoRa inbox, its queue for the flight computer, the
# base station's uplink queue) is refused instead of run late.
add_executable(test_pyro_test_age_policy test_pyro_test_age_policy.cpp)
target_include_directories(test_pyro_test_age_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_pyro_test_age_policy GTest::gtest_main)
gtest_discover_tests(test_pyro_test_age_policy)

# ---------- test_start_command_age_policy ----------
# The same for the commands that move or start something without firing it, on
# the out computer: a servo test, a ground test or a simulation that waited for
# its loop during a file download, or stood still in its queue for the flight
# computer, is not run late. Their stops always are.
add_executable(test_start_command_age_policy test_start_command_age_policy.cpp)
target_include_directories(test_start_command_age_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_start_command_age_policy GTest::gtest_main)
gtest_discover_tests(test_start_command_age_policy)

# ---------- test_roll_tuning_bounds ----------
# #1727: the bounds the FC takes the roll and flight stabilization tuning values within,
# from the config frames and the boot's NVS load alike
# (flight_computer/main/roll_tuning_bounds.h, pure).
add_executable(test_roll_tuning_bounds test_roll_tuning_bounds.cpp)
target_include_directories(test_roll_tuning_bounds PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
)
target_link_libraries(test_roll_tuning_bounds GTest::gtest_main)
gtest_discover_tests(test_roll_tuning_bounds)

# ---------- test_settings_limits ----------
# The apps' copy of what the flight computer refuses
# (fixtures/app_behavior/settings_limits.json), asked of the firmware's own
# checks. config.h needs a board; the limits are the same for every one.
add_executable(test_settings_limits test_settings_limits.cpp)
target_include_directories(test_settings_limits PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
)
target_compile_definitions(test_settings_limits PRIVATE
    TR_BOARD_V5=1
    TR_SETTINGS_LIMITS_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/app_behavior/settings_limits.json"
)
target_link_libraries(test_settings_limits GTest::gtest_main)
gtest_discover_tests(test_settings_limits)

# ---------- test_rocket_computer_types ----------
add_executable(test_rocket_computer_types test_rocket_computer_types.cpp)
target_include_directories(test_rocket_computer_types PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_rocket_computer_types GTest::gtest_main)
gtest_discover_tests(test_rocket_computer_types)

# ---------- test_crc16_compat ----------
# CRC library needs Arduino.h shim (via CrcDefines.h).
# Note: the IDF components/CRC/ layout is flat — sources live directly
# under CRC/, not CRC/src/ like the old Arduino libraries/ layout.
add_executable(test_crc16_compat test_crc16_compat.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    # Need CRC8/12/32/64 because CRC.h pulls them all in
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_crc16_compat PRIVATE
    ${SHIM_DIR}   # Must come first so Arduino.h resolves to our shim
    ${LIB_DIR}/CRC
    ${LIB_DIR}/TR_I2C_Interface
)
target_link_libraries(test_crc16_compat GTest::gtest_main)
gtest_discover_tests(test_crc16_compat)

# ---------- test_uart_link_codec ----------
# UART radio-modem link (#409): tr_msg codec + deframer + protocol layouts.
# TR_MsgCodec.cpp is deliberately IDF-free so it compiles on the host; the
# CRC sources come along for calcCRC16 (same shim note as test_crc16_compat).
add_executable(test_uart_link_codec test_uart_link_codec.cpp
    ${LIB_DIR}/TR_UART_Link/TR_MsgCodec.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_uart_link_codec PRIVATE
    ${SHIM_DIR}   # Must come first so Arduino.h resolves to our shim
    ${LIB_DIR}/TR_UART_Link
    ${LIB_DIR}/CRC
)
target_link_libraries(test_uart_link_codec GTest::gtest_main)
gtest_discover_tests(test_uart_link_codec)

# ---------- test_pad_context_gnss ----------
# PCX_GNSS: the receiver model+version pad-context record round-trips through
# the shared SOF+CRC codec (TR_MsgCodec), and its wire layout is pinned. Uses
# RocketComputerTypes.h (via the SHIM, as test_rocket_computer_types does) for
# the struct + gnssTypeName(), and the CRC sources for the codec's calcCRC16.
add_executable(test_pad_context_gnss test_pad_context_gnss.cpp
    ${LIB_DIR}/TR_UART_Link/TR_MsgCodec.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_pad_context_gnss PRIVATE
    ${SHIM_DIR}   # Must come first so Arduino.h resolves to our shim
    ${LIB_DIR}/TR_UART_Link
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/CRC
)
target_link_libraries(test_pad_context_gnss GTest::gtest_main)
gtest_discover_tests(test_pad_context_gnss)

# ============================================================
# Phase 2: Safety-Critical Tests
# ============================================================

# ---------- test_ekf ----------
# #1304: the magnetometer validity gate is referenced to the WMM field, so the
# EKF tests evaluate the real model rather than a hardcoded site constant.
add_executable(test_ekf test_ekf.cpp
    ${LIB_DIR}/TR_GpsInsEKF/TR_GpsInsEKF.cpp
    ${LIB_DIR}/TR_GeoMag/TR_GeoMag.cpp
)
target_include_directories(test_ekf PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GpsInsEKF
    ${LIB_DIR}/TR_GeoMag
)
target_link_libraries(test_ekf GTest::gtest_main)
gtest_discover_tests(test_ekf)

# ---------- test_ekf_heading_aids (#1135) ----------
# The two GNSS-derived heading aids. They ship OFF, but they stay in the tree to
# be measured (#1281), and neither had any host coverage. Covers the item-2
# model fix, and characterises item 1 — whose every proposed remedy was measured
# and refused — so the verdict is in the tree rather than only in the issue.
add_executable(test_ekf_heading_aids test_ekf_heading_aids.cpp
    ${LIB_DIR}/TR_GpsInsEKF/TR_GpsInsEKF.cpp
    ${LIB_DIR}/TR_GeoMag/TR_GeoMag.cpp
)
target_include_directories(test_ekf_heading_aids PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GpsInsEKF
    ${LIB_DIR}/TR_GeoMag
)
target_link_libraries(test_ekf_heading_aids GTest::gtest_main)
gtest_discover_tests(test_ekf_heading_aids)

# ---------- test_ekf_gnss_feed (#1107) ----------
# What the flight loop hands the EKF as its GNSS input each tick: the last
# accepted fix, held unchanged until a newer one arrives — never a zeroed
# placeholder under a "consumed" timestamp.  The loop's own consume markers and
# the filter's dedup disagreed on a frozen-IMU-timestamp tick (the #440 skip
# returns before the GNSS block) and the filter then fused lat=0/lon=0/vel=0.
# Pure header in the shared TR_GpsInsEKF component; the
# end-to-end cases drive the real filter.
add_executable(test_ekf_gnss_feed test_ekf_gnss_feed.cpp
    ${LIB_DIR}/TR_GpsInsEKF/TR_GpsInsEKF.cpp
)
target_include_directories(test_ekf_gnss_feed PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GpsInsEKF
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_ekf_gnss_feed GTest::gtest_main)
gtest_discover_tests(test_ekf_gnss_feed)

# ---------- test_geomag ----------
# WMM2025 magnetic-declination model (TR_GeoMag), validated against the
# official NOAA WMM2025_TestValues.txt reference declinations.
add_executable(test_geomag test_geomag.cpp
    ${LIB_DIR}/TR_GeoMag/TR_GeoMag.cpp
)
target_include_directories(test_geomag PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GeoMag
)
target_link_libraries(test_geomag GTest::gtest_main)
gtest_discover_tests(test_geomag)

# ---------- test_kinematic_checks ----------
add_executable(test_kinematic_checks test_kinematic_checks.cpp
    ${LIB_DIR}/TR_KinematicChecks/TR_KinematicChecks.cpp
)
target_include_directories(test_kinematic_checks PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_KinematicChecks
)
target_link_libraries(test_kinematic_checks GTest::gtest_main)
gtest_discover_tests(test_kinematic_checks)

# ---------- test_baro_stuck_vote ----------
# #1764: a barometer judged stuck casts no apogee vote for the rest of the
# flight (GnssAscentGate::baroVotes), with the real TR_KinematicChecks and
# GnssAscentGate wired as main.cpp's kinematics block wires them.
add_executable(test_baro_stuck_vote test_baro_stuck_vote.cpp
    ${LIB_DIR}/TR_KinematicChecks/TR_KinematicChecks.cpp
)
target_include_directories(test_baro_stuck_vote PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_KinematicChecks
)
target_link_libraries(test_baro_stuck_vote GTest::gtest_main)
gtest_discover_tests(test_baro_stuck_vote)

# ---------- test_gnss_fix_policy ----------
# #1763: a receiver that loses its fix but keeps sending records drops out of
# the apogee vote as a silent one does (flight_computer/main/gnss_fix_policy.h,
# against the real TR_KinematicChecks above the barometer's range).
add_executable(test_gnss_fix_policy test_gnss_fix_policy.cpp
    ${LIB_DIR}/TR_KinematicChecks/TR_KinematicChecks.cpp
)
target_include_directories(test_gnss_fix_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_KinematicChecks
    ${LIB_DIR}/../projects/flight_computer/main   # gnss_fix_policy.h only
)
target_link_libraries(test_gnss_fix_policy GTest::gtest_main)
gtest_discover_tests(test_gnss_fix_policy)

# ---------- test_iis2mdc_poll_gate ----------
# The IIS2MDC attempt gate (#1111): a failed read advances the gate like a
# successful one, five in a row stall it into a 1->32 s back-off probe, and
# the clock seed survives a begin() long after boot.  Header-only and
# IDF-free; the I2C transfers it paces are bench-only.
add_executable(test_iis2mdc_poll_gate test_iis2mdc_poll_gate.cpp)
target_include_directories(test_iis2mdc_poll_gate PRIVATE
    ${LIB_DIR}/TR_Sensor_Collector
)
target_link_libraries(test_iis2mdc_poll_gate GTest::gtest_main)
gtest_discover_tests(test_iis2mdc_poll_gate)

# ---------- test_ism6_fifo_decoder ----------
# The ISM6HG256X FIFO word decoder (#1485): three words per time slot (gyro,
# low-g, high-g) grouped by the tag's slot counter, a slot split across two
# bursts, incomplete slots and counter gaps counted. Header-only and IDF-free;
# the SPI burst reads that feed it are bench-only.
add_executable(test_ism6_fifo_decoder test_ism6_fifo_decoder.cpp)
target_include_directories(test_ism6_fifo_decoder PRIVATE
    ${LIB_DIR}/TR_Sensor_Collector
)
target_link_libraries(test_ism6_fifo_decoder GTest::gtest_main)
gtest_discover_tests(test_ism6_fifo_decoder)

# ---------- test_ism6_whoami ----------
# The WHO_AM_I values the IMU driver accepts: the ISM6HG256X (0x73) and the
# ISM6HGK256X (0x75), which shares its pinout, register map and scaling.
# Header-only and IDF-free.
add_executable(test_ism6_whoami test_ism6_whoami.cpp)
target_include_directories(test_ism6_whoami PRIVATE
    ${LIB_DIR}/TR_ISM6HG256
)
target_link_libraries(test_ism6_whoami GTest::gtest_main)
gtest_discover_tests(test_ism6_whoami)

# ---------- test_imu_sample_clock ----------
# The FIFO sample clock (#1485): evenly spaced times steered toward the level
# read, following a chip a few percent off nominal, re-anchoring after an
# overflow, never running backwards, wrap-safe. Header-only and IDF-free.
add_executable(test_imu_sample_clock test_imu_sample_clock.cpp)
target_include_directories(test_imu_sample_clock PRIVATE
    ${LIB_DIR}/TR_Sensor_Collector
)
target_link_libraries(test_imu_sample_clock GTest::gtest_main)
gtest_discover_tests(test_imu_sample_clock)

# ---------- test_i2s_tx_fill_policy ----------
# The FC's I2S sender keeps the TX DMA ring full, so a frame never lands at the
# DMA's read point (the Beetle's IMU batch gaps, 2026-10-12). The policy's
# decisions, and a model of the IDF v6.0 TX driver on a DMA that reads ahead of
# its EOF. Header-only and IDF-free.
add_executable(test_i2s_tx_fill_policy test_i2s_tx_fill_policy.cpp)
target_include_directories(test_i2s_tx_fill_policy PRIVATE
    ${LIB_DIR}/TR_I2S_Stream
)
target_link_libraries(test_i2s_tx_fill_policy GTest::gtest_main)
gtest_discover_tests(test_i2s_tx_fill_policy)

# ---------- test_i2s_link_check ----------
# The bench I2S monitor's view of the link (TR_I2S_TX_MONITOR,
# flight_computer/main/i2s_link_check.h): frames reassembled across DMA buffers
# as the OC parses them, matched in write order against the sender's log, and
# ISM6 batch gaps. Header-only and IDF-free.
add_executable(test_i2s_link_check test_i2s_link_check.cpp)
target_include_directories(test_i2s_link_check PRIVATE
    ${LIB_DIR}/../projects/flight_computer/main
    ${LIB_DIR}/TR_I2C_Interface
)
target_link_libraries(test_i2s_link_check GTest::gtest_main)
gtest_discover_tests(test_i2s_link_check)

# ---------- test_qmc5883p_regs ----------
# The V10's magnetometer, and the Beetle V1's (#1312): register packing pinned to the QMC5883P
# datasheet's worked examples, the ±8 G scale MAG_TYPE_QMC5883P promises, and
# the saturating software hard-iron subtract.  Header-only and IDF-free.
add_executable(test_qmc5883p_regs test_qmc5883p_regs.cpp)
target_include_directories(test_qmc5883p_regs PRIVATE
    ${LIB_DIR}/TR_QMC5883P
)
target_link_libraries(test_qmc5883p_regs GTest::gtest_main)
gtest_discover_tests(test_qmc5883p_regs)

# ---------- test_qmc5883p_driver ----------
# The QMC5883P driver itself (#1590 scale) against a fake of the part's
# register file: SOFT_RST held until written back to 0, as the Beetle's boot
# readback shows.  begin() + configure() must leave ±8 G and sign word 0x00
# in the part, and the counts must keep the ±8 G scale even if they do not.
# The I2C calls resolve to the fake through host_shim/driver/i2c_master.h.
add_executable(test_qmc5883p_driver test_qmc5883p_driver.cpp
    ${LIB_DIR}/TR_QMC5883P/TR_QMC5883P.cpp
)
target_include_directories(test_qmc5883p_driver PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_QMC5883P
)
target_link_libraries(test_qmc5883p_driver GTest::gtest_main)
gtest_discover_tests(test_qmc5883p_driver)

# ---------- test_control_mixer ----------
add_executable(test_control_mixer test_control_mixer.cpp
    ${LIB_DIR}/TR_ControlMixer/TR_ControlMixer.cpp
    ${LIB_DIR}/TR_PID/TR_PID.cpp
)
target_include_directories(test_control_mixer PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_ControlMixer
    ${LIB_DIR}/TR_PID
)
target_link_libraries(test_control_mixer GTest::gtest_main)
gtest_discover_tests(test_control_mixer)

# ---------- test_flight_stabilization ----------
# TR_FlightStabilization is a private submodule (optional). Only build the test if
# the submodule is initialized. Contributors without access to the private
# upstream can work on every other feature; flight stabilization tests are skipped.
if(EXISTS "${LIB_DIR}/TR_FlightStabilization/TR_FlightStabilization.cpp")
    add_executable(test_flight_stabilization test_flight_stabilization.cpp
        ${LIB_DIR}/TR_FlightStabilization/TR_FlightStabilization.cpp
    )
    target_include_directories(test_flight_stabilization PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_FlightStabilization
    )
    target_link_libraries(test_flight_stabilization GTest::gtest_main)
    gtest_discover_tests(test_flight_stabilization)
else()
    message(STATUS "TR_FlightStabilization submodule not initialized — skipping test_flight_stabilization")
    message(STATUS "  (to enable: git submodule update --init tinkerrocket-idf/components/TR_FlightStabilization)")
endif()

# ============================================================
# Phase 3: Data Path Tests (Coordinates, Sensor Converter, LoRa)
# ============================================================

# ---------- test_coordinates ----------
add_executable(test_coordinates test_coordinates.cpp
    ${LIB_DIR}/TR_Coordinates/TR_Coordinates.cpp
)
target_include_directories(test_coordinates PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Coordinates
)
target_link_libraries(test_coordinates GTest::gtest_main)
gtest_discover_tests(test_coordinates)

# ---------- test_sensor_data_converter ----------
add_executable(test_sensor_data_converter test_sensor_data_converter.cpp
    ${LIB_DIR}/TR_Sensor_Data_Converter/TR_Sensor_Data_Converter.cpp
    ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
)
target_include_directories(test_sensor_data_converter PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Data_Converter
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_Orientation
    ${LIB_DIR}/TR_Sensor_Collector_Sim   # SimSensorModel.h: the sim's gyro LSB (#369)
    # The IIS2MDC frame tests pin config.h's chip rotations, not a copy.
    ${LIB_DIR}/../projects/flight_computer/main
)
# config.h needs a board revision; the chip rotations are shared by all of
# them, so V9 is picked only because one has to be (as for test_orientation).
target_compile_definitions(test_sensor_data_converter PRIVATE TR_BOARD_V9=1)
target_link_libraries(test_sensor_data_converter GTest::gtest_main)
gtest_discover_tests(test_sensor_data_converter)

# ---------- test_battery_type (#2157) ----------
# How a 2S pack is judged per battery type, against the table both apps are
# tested with, and the charge field through the flight log and the radio.
add_executable(test_battery_type test_battery_type.cpp
    ${LIB_DIR}/TR_Sensor_Data_Converter/TR_Sensor_Data_Converter.cpp
    ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
)
target_include_directories(test_battery_type PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Data_Converter
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_Orientation
)
target_compile_definitions(test_battery_type PRIVATE
    TR_BATTERY_TYPES_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/app_behavior/battery_types.json"
)
target_link_libraries(test_battery_type GTest::gtest_main)
gtest_discover_tests(test_battery_type)

# ---------- test_mag_frame_<BOARD> (#1589, #1590) ----------
# Each board's magnetometer, chip counts to board frame through the real
# converter at that board's MAG_ROT_Z_DEG_*, against the measured matrix.
# One build per board because each board's config.h is its own; the driver
# seam flags are the ones flight_computer/CMakeLists.txt sets for it.
foreach(BOARD V5 V8 V9 V10 M2)
    add_executable(test_mag_frame_${BOARD} test_mag_frame_board.cpp
        ${LIB_DIR}/TR_Sensor_Data_Converter/TR_Sensor_Data_Converter.cpp
        ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
    )
    target_include_directories(test_mag_frame_${BOARD} PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_Sensor_Data_Converter
        ${LIB_DIR}/TR_RocketComputerTypes
        ${LIB_DIR}/TR_Orientation
        ${LIB_DIR}/TR_Sensor_Collector
        ${LIB_DIR}/../projects/flight_computer/main
    )
    target_compile_definitions(test_mag_frame_${BOARD} PRIVATE TR_BOARD_${BOARD}=1)
    if(BOARD STREQUAL "V9")
        target_compile_definitions(test_mag_frame_${BOARD} PRIVATE TR_MAG_DRIVER_AUTO=1)
    elseif(BOARD STREQUAL "V10")
        target_compile_definitions(test_mag_frame_${BOARD} PRIVATE TR_MAG_DRIVER_QMC5883P=1)
    elseif(BOARD STREQUAL "M2")
        # The Tinker-Beetle V2: its MMC5983MA needs no driver seam; its PX100
        # needs the PX1105R driver (config.h refuses an M2 build without it).
        target_compile_definitions(test_mag_frame_${BOARD} PRIVATE TR_GNSS_DRIVER_PX1105R=1)
    endif()
    target_link_libraries(test_mag_frame_${BOARD} GTest::gtest_main)
    gtest_discover_tests(test_mag_frame_${BOARD} TEST_PREFIX "${BOARD}.")
endforeach()

# ---------- test_imu_frame_board ----------
# Every board's IMU, chip counts to board frame: the board header's axis signs
# as the collector applies them (axis_sign.h), then the real converter at the
# board's rotation, against the layout's matrix. One build per board, as the
# mag's above; the Tinker-Beetle V2 (M2) is the board whose IMU is on the back.
foreach(BOARD V5 V7 V8 V9 V10 M2)
    add_executable(test_imu_frame_${BOARD} test_imu_frame_board.cpp
        ${LIB_DIR}/TR_Sensor_Data_Converter/TR_Sensor_Data_Converter.cpp
        ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
    )
    target_include_directories(test_imu_frame_${BOARD} PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_Sensor_Data_Converter
        ${LIB_DIR}/TR_RocketComputerTypes
        ${LIB_DIR}/TR_Orientation
        ${LIB_DIR}/TR_Sensor_Collector
        ${LIB_DIR}/../projects/flight_computer/main
    )
    target_compile_definitions(test_imu_frame_${BOARD} PRIVATE TR_BOARD_${BOARD}=1)
    if(BOARD STREQUAL "V9")
        target_compile_definitions(test_imu_frame_${BOARD} PRIVATE TR_MAG_DRIVER_AUTO=1)
    elseif(BOARD STREQUAL "V10")
        target_compile_definitions(test_imu_frame_${BOARD} PRIVATE TR_MAG_DRIVER_QMC5883P=1)
    elseif(BOARD STREQUAL "M2")
        target_compile_definitions(test_imu_frame_${BOARD} PRIVATE TR_GNSS_DRIVER_PX1105R=1)
    endif()
    target_link_libraries(test_imu_frame_${BOARD} GTest::gtest_main)
    gtest_discover_tests(test_imu_frame_${BOARD} TEST_PREFIX "${BOARD}.")
endforeach()

# ---------- test_sensor_cal_math ----------
# Pad-calibration arithmetic (#1110): window sums -> gyro zero-rate offsets,
# high-g cross-cal bias, and the gravity plausibility gate.  Header-only and
# IDF-free, so it runs here; the poll-task handshake around it is bench-only.
add_executable(test_sensor_cal_math test_sensor_cal_math.cpp)
target_include_directories(test_sensor_cal_math PRIVATE
    ${LIB_DIR}/TR_Sensor_Collector
)
target_link_libraries(test_sensor_cal_math GTest::gtest_main)
gtest_discover_tests(test_sensor_cal_math)

# ---------- test_high_g_cal ----------
# The high-g's six-face alignment to the low-g (HG_CAL_*): what the FC stores,
# the converter with and without it (bit for bit the original without), the
# pad calibration after it, and the model end to end through counts.
add_executable(test_high_g_cal test_high_g_cal.cpp
    ${LIB_DIR}/TR_Sensor_Data_Converter/TR_Sensor_Data_Converter.cpp
    ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
)
target_include_directories(test_high_g_cal PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Data_Converter
    ${LIB_DIR}/TR_Sensor_Collector
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_Orientation
)
target_link_libraries(test_high_g_cal GTest::gtest_main)
gtest_discover_tests(test_high_g_cal)

# ---------- test_sensor_cal_session (#1114) ----------
# The request/answer handshake around the pad-calibration window: the flight
# task posts a seq and keeps flying, the poll task answers with it, a cancel
# drops the answer, and the refusal rule that keeps a flying rocket out of it.
# Header-only and IDF-free; the semaphore between the two tasks is the one
# part that needs a rocket.
add_executable(test_sensor_cal_session test_sensor_cal_session.cpp)
target_include_directories(test_sensor_cal_session PRIVATE
    ${LIB_DIR}/TR_Sensor_Collector
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_sensor_cal_session GTest::gtest_main)
gtest_discover_tests(test_sensor_cal_session)

# ---------- test_imu_drain_window (#1191) ----------
# Statistics over the IMU samples the flight loop drains between two
# estimator passes: the raw-count mean (the anti-alias step the freshest-
# sample pick never had), the per-sensor-axis max |raw| behind the low-g
# near-rail switch, and the centre-of-window stamp.  Pure header in
# TR_Sensor_Collector beside sensor_cal_math.h; needs only the packed sample
# struct from TR_RocketComputerTypes.
add_executable(test_imu_drain_window test_imu_drain_window.cpp)
target_include_directories(test_imu_drain_window PRIVATE
    ${LIB_DIR}/TR_Sensor_Collector
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_imu_drain_window GTest::gtest_main)
gtest_discover_tests(test_imu_drain_window)

# ---------- test_orientation ----------
# #1755 / #1734: the pad orientation estimator on a swaying rail, the
# thrust-axis check's window, and burnout read along the measured thrust axis
# in a right, reversed and lateral frame (real TR_Orientation + BurnoutDetector.h).
add_executable(test_orientation_sway test_orientation_sway.cpp
    ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
)
target_include_directories(test_orientation_sway PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Orientation
    ${LIB_DIR}/TR_KinematicChecks
    ${LIB_DIR}/TR_RocketComputerTypes              # SNAP_B2R_* for the snapshot verdict
    ${LIB_DIR}/../projects/flight_computer/main   # thrust_axis_policy.h only
)
target_link_libraries(test_orientation_sway GTest::gtest_main)
gtest_discover_tests(test_orientation_sway)

# ---------- test_mount_health_policy ----------
# #1755: the apps' "Mounting" dot: on AUTO, whether a still pad window
# confirmed the frame in the last 30 s (flight_computer
# main/mount_health_policy.h, pure; SensorHealthState from the types header).
add_executable(test_mount_health_policy test_mount_health_policy.cpp)
target_include_directories(test_mount_health_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main   # mount_health_policy.h only
)
target_link_libraries(test_mount_health_policy GTest::gtest_main)
gtest_discover_tests(test_mount_health_policy)

# Board→rocket mounting orientation utilities (discrete 24-code set,
# quaternion round-trips, gravity nose snap, pad attitude init).
add_executable(test_orientation test_orientation.cpp
    ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
)
target_include_directories(test_orientation PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Orientation
    # #1095 item 2: the board-default lockstep test needs IMU_ORIENT_AUTO and
    # the flight computer's config.h.  Only the FC's — the OC declares its
    # own `struct config`, so the two config.h files cannot share a TU.
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
# config.h refuses to compile without a board revision (a wrong pyro map fires
# the wrong channel silently, so there is deliberately no default). The
# board-default orientation is shared across revisions, so V9 is picked here
# simply because one has to be.
target_compile_definitions(test_orientation PRIVATE TR_BOARD_V9=1)
target_link_libraries(test_orientation GTest::gtest_main)
gtest_discover_tests(test_orientation)

# ---------- test_orient_auto_policy ----------
# #1785: on AUTO, a board mounted along an axis keeps it on a rail up to 20 deg
# (flight_computer/main/orient_auto_policy.h), run with the real TR_Orientation
# at the rails the issue names; and flight stabilization refuses the exact frame
# (flight_stabilization_gate_policy.h).
add_executable(test_orient_auto_policy test_orient_auto_policy.cpp
    ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
)
target_include_directories(test_orient_auto_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Orientation
    ${LIB_DIR}/../projects/flight_computer/main   # orient_auto_policy.h, flight_stabilization_gate_policy.h
)
target_link_libraries(test_orient_auto_policy GTest::gtest_main)
gtest_discover_tests(test_orient_auto_policy)

# ---------- test_frame_restart_policy ----------
# #1784: after a frame change on the pad the navigation filter starts again at
# once from the held fix (flight_computer/main/frame_restart_policy.h), once
# the gyro ring has refilled in the new frame and the rocket is at rest; with
# the real nav_start::RestWatch, a re-snap just before ignition.
add_executable(test_frame_restart_policy test_frame_restart_policy.cpp)
target_include_directories(test_frame_restart_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes              # RocketState, for nav_start_policy.h
    ${LIB_DIR}/../projects/flight_computer/main   # frame_restart_policy.h, nav_start_policy.h
)
target_link_libraries(test_frame_restart_policy GTest::gtest_main)
gtest_discover_tests(test_frame_restart_policy)

# ---------- test_auto_pad_cal_policy ----------
# The pad calibration the flight computer opens by itself in PRELAUNCH
# (flight_computer/main/auto_pad_cal_policy.h): after a run of still,
# near-vertical windows; cancelled when the run breaks; once a boot.
add_executable(test_auto_pad_cal_policy test_auto_pad_cal_policy.cpp
    ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
)
target_include_directories(test_auto_pad_cal_policy PRIVATE
    ${LIB_DIR}/TR_Orientation                      # the real estimator's windows
    ${LIB_DIR}/../projects/flight_computer/main   # auto_pad_cal_policy.h
)
target_link_libraries(test_auto_pad_cal_policy GTest::gtest_main)
gtest_discover_tests(test_auto_pad_cal_policy)

# ---------- test_guided_clock_policy ----------
# #1786: when flight stabilization comes back after a drop-out, the guided branch's step
# starts over (flight_computer/main/guided_clock_policy.h) for the flight stabilization law
# and the roll PID; a model of the branch on the real TR_PID.
add_executable(test_guided_clock_policy test_guided_clock_policy.cpp
    ${LIB_DIR}/TR_PID/TR_PID.cpp
)
target_include_directories(test_guided_clock_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_PID
    ${LIB_DIR}/../projects/flight_computer/main   # guided_clock_policy.h
)
target_link_libraries(test_guided_clock_policy GTest::gtest_main)
gtest_discover_tests(test_guided_clock_policy)

# ---------- test_rate_tilt_policy ----------
# The guided fin command's gain that falls with dynamic pressure, rate damping
# and boost tilt hold (flight_computer/main/rate_tilt_policy.h, pure), against
# the simulator's law.
add_executable(test_rate_tilt_policy test_rate_tilt_policy.cpp)
target_include_directories(test_rate_tilt_policy PRIVATE
    ${LIB_DIR}/../projects/flight_computer/main   # rate_tilt_policy.h
)
target_link_libraries(test_rate_tilt_policy GTest::gtest_main)
gtest_discover_tests(test_rate_tilt_policy)

# ---------- test_tab_pulse_policy ----------
# The deliberate fin pulses in the coast (flight_computer/main/
# tab_pulse_policy.h, pure).
add_executable(test_tab_pulse_policy test_tab_pulse_policy.cpp)
target_include_directories(test_tab_pulse_policy PRIVATE
    ${LIB_DIR}/../projects/flight_computer/main   # tab_pulse_policy.h
)
target_link_libraries(test_tab_pulse_policy GTest::gtest_main)
gtest_discover_tests(test_tab_pulse_policy)

# ---------- test_ublox_link_watch ----------
# #1787: a u-blox that goes silent is set up again
# (TR_GNSSReceiverUBlox_Serial/ublox_link_watch.h); a model of the GNSS poll
# task with a receiver whose supply blips.
add_executable(test_ublox_link_watch test_ublox_link_watch.cpp)
target_include_directories(test_ublox_link_watch PRIVATE
    ${LIB_DIR}/TR_GNSSReceiverUBlox_Serial   # ublox_link_watch.h only
)
target_link_libraries(test_ublox_link_watch GTest::gtest_main)
gtest_discover_tests(test_ublox_link_watch)

# ---------- test_mag_reference_policy ----------
# #1788: the magnetometer's reference field is the model's at the pad datum, or
# none (flight_computer/main/mag_reference_policy.h); a degraded start with the
# real GpsInsEKF and TR_GeoMag.
add_executable(test_mag_reference_policy test_mag_reference_policy.cpp
    ${LIB_DIR}/TR_GpsInsEKF/TR_GpsInsEKF.cpp
    ${LIB_DIR}/TR_GeoMag/TR_GeoMag.cpp
)
target_include_directories(test_mag_reference_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GpsInsEKF
    ${LIB_DIR}/TR_GeoMag
    ${LIB_DIR}/../projects/flight_computer/main   # mag_reference_policy.h
)
target_link_libraries(test_mag_reference_policy GTest::gtest_main)
gtest_discover_tests(test_mag_reference_policy)

# ---------- test_eph_week_check ----------
# #1792: whether an ephemeris is the receiver's today, its week counted
# (TR_RawGnssShadow/eph_week_check.h), RTCM's week of transmission included.
add_executable(test_eph_week_check test_eph_week_check.cpp)
target_include_directories(test_eph_week_check PRIVATE
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_link_libraries(test_eph_week_check GTest::gtest_main)
gtest_discover_tests(test_eph_week_check)

# ---------- test_lora_band_policy (#1143) ----------
# The module's matched band, which IDENTITY reports and nothing enforced.
add_executable(test_lora_band_policy test_lora_band_policy.cpp)
target_include_directories(test_lora_band_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_lora_band_policy GTest::gtest_main)
gtest_discover_tests(test_lora_band_policy)

# ---------- test_lora_rendezvous_policy ----------
# Fixed Channel after a one-sided restart: when the base station looks for a
# restarted rocket on rendezvous, and when a rocket stays there. Header-only.
add_executable(test_lora_rendezvous_policy test_lora_rendezvous_policy.cpp)
target_include_directories(test_lora_rendezvous_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_lora_rendezvous_policy GTest::gtest_main)
gtest_discover_tests(test_lora_rendezvous_policy)

# ---------- test_lora_kept_channel ----------
# IREC: the assigned channel is saved on both ends and survives power-off, and
# the base station's silence recovery next to it. Header-only.
add_executable(test_lora_kept_channel test_lora_kept_channel.cpp)
target_include_directories(test_lora_kept_channel PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_lora_kept_channel GTest::gtest_main)
gtest_discover_tests(test_lora_kept_channel)

# ---------- test_lora_modulation_policy (#1128) ----------
# The LLCC68's SF-window-follows-bandwidth rule, which is what makes the order
# of reconfigure()'s rollback part of its correctness. Header-only.
add_executable(test_lora_modulation_policy test_lora_modulation_policy.cpp)
target_include_directories(test_lora_modulation_policy PRIVATE
    ${LIB_DIR}/TR_LoRa_Comms
)
target_link_libraries(test_lora_modulation_policy GTest::gtest_main)
gtest_discover_tests(test_lora_modulation_policy)

# ---------- test_lora_roundtrip ----------
# This tests the OutComputer -> BaseStation -> iOS App data pipeline
add_executable(test_lora_roundtrip test_lora_roundtrip.cpp
    ${LIB_DIR}/TR_Sensor_Data_Converter/TR_Sensor_Data_Converter.cpp
)
target_include_directories(test_lora_roundtrip PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Data_Converter
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_lora_roundtrip GTest::gtest_main)
gtest_discover_tests(test_lora_roundtrip)

# ============================================================
# Phase 4: Flight-log layer (issue #50)
# ============================================================

# ---------- test_tr_flightlog_core ----------
# Scaffold + FakeNandBackend sanity. Additional executables
# (recovery, wire_format, property, timing) land as later steps in the
# issue #50 implementation plan fill in behavior.
add_executable(test_tr_flightlog_core
    test_tr_flightlog_core.cpp
    fakes/fake_nand_backend.cpp
    ${LIB_DIR}/TR_FlightLog/TR_FlightLog.cpp
    ${LIB_DIR}/TR_FlightLog/BlockStateBitmap.cpp
    ${LIB_DIR}/TR_FlightLog/FlightIndex.cpp
    ${LIB_DIR}/TR_FlightLog/TR_NandBackend_esp.cpp
    ${LIB_DIR}/TR_FlightLog/NvsBitmapStore.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_tr_flightlog_core PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_FlightLog/include
    ${LIB_DIR}/CRC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(test_tr_flightlog_core GTest::gtest_main Threads::Threads)
gtest_discover_tests(test_tr_flightlog_core)

# #671: the same binary re-registered at the two GD5F geometries — every test
# runs three times (legacy above, then V9's 2048B/2048blk and the Beetle V1's
# 2048B/1024blk). TEST_SUFFIX keeps the three sets distinct in ctest output.
gtest_discover_tests(test_tr_flightlog_core
    PROPERTIES ENVIRONMENT "TR_TEST_NAND_GEOMETRY=gd2g"
    TEST_SUFFIX ".gd2g")
gtest_discover_tests(test_tr_flightlog_core
    PROPERTIES ENVIRONMENT "TR_TEST_NAND_GEOMETRY=gd1g"
    TEST_SUFFIX ".gd1g")

# ---------- test_flight_log_end_policy (#1782) ----------
# A sim Stop on the pad, or an END_FLIGHT before the log opened, finalized the
# flight the OC prepared at PRELAUNCH, with the last closed session's byte
# count over erased blocks. An end request now ends the log only while it is
# logging. Run against the real TR_FlightLog on the fake NAND, at the three
# geometries.
add_executable(test_flight_log_end_policy
    test_flight_log_end_policy.cpp
    fakes/fake_nand_backend.cpp
    ${LIB_DIR}/TR_FlightLog/TR_FlightLog.cpp
    ${LIB_DIR}/TR_FlightLog/BlockStateBitmap.cpp
    ${LIB_DIR}/TR_FlightLog/FlightIndex.cpp
    ${LIB_DIR}/TR_FlightLog/TR_NandBackend_esp.cpp
    ${LIB_DIR}/TR_FlightLog/NvsBitmapStore.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_flight_log_end_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_FlightLog/include
    ${LIB_DIR}/CRC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_flight_log_end_policy GTest::gtest_main Threads::Threads)
gtest_discover_tests(test_flight_log_end_policy)
gtest_discover_tests(test_flight_log_end_policy
    PROPERTIES ENVIRONMENT "TR_TEST_NAND_GEOMETRY=gd2g"
    TEST_SUFFIX ".gd2g")
gtest_discover_tests(test_flight_log_end_policy
    PROPERTIES ENVIRONMENT "TR_TEST_NAND_GEOMETRY=gd1g"
    TEST_SUFFIX ".gd1g")

# ---------- test_nand_bitmap_store (#398) ----------
# NAND-backed dual-copy bitmap store — replaces the NVS store on the OC so the
# frequent bitmap persists never touch internal flash (whose compaction erase
# cache-disabled core 1). Uses FakeNandBackend + CRC (calcCRC32).
add_executable(test_nand_bitmap_store
    test_nand_bitmap_store.cpp
    fakes/fake_nand_backend.cpp
    ${LIB_DIR}/TR_FlightLog/NandBitmapStore.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_nand_bitmap_store PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_FlightLog/include
    ${LIB_DIR}/CRC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(test_nand_bitmap_store GTest::gtest_main Threads::Threads)
gtest_discover_tests(test_nand_bitmap_store)

# #671: GD5F geometry variants (see test_tr_flightlog_core above).
gtest_discover_tests(test_nand_bitmap_store
    PROPERTIES ENVIRONMENT "TR_TEST_NAND_GEOMETRY=gd2g"
    TEST_SUFFIX ".gd2g")
gtest_discover_tests(test_nand_bitmap_store
    PROPERTIES ENVIRONMENT "TR_TEST_NAND_GEOMETRY=gd1g"
    TEST_SUFFIX ".gd1g")

# ---------- test_tr_sha256 (2026-12-31) ----------
# TR_Sha256, the SHA-256 the update's image check runs in software: the
# published vectors, and agreement with a second implementation (the
# mbedtls/sha256.h shim over host_shim/sha256_impl.c) across lengths and chunk
# splits.
add_executable(test_tr_sha256
    test_tr_sha256.cpp
    ${LIB_DIR}/TR_OTA/TR_Sha256.cpp
    ${SHIM_DIR}/sha256_impl.c
)
target_include_directories(test_tr_sha256 PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_OTA/include
)
target_link_libraries(test_tr_sha256 GTest::gtest_main)
gtest_discover_tests(test_tr_sha256)

# ---------- test_tr_ota (#8 phase 2) ----------
# Host coverage for TR_OTA_Receiver: state machine, offset/size validation,
# SHA-256 verification, callback fan-out. Real esp_ota_* is replaced with
# FakeOTABackend (tests_cpp/fakes/). The receiver hashes with its own
# TR_Sha256; the tests' expected hashes come from the portable SHA-256 shim in
# host_shim/ (sha256_impl.c), a second implementation.
add_executable(test_tr_ota
    test_tr_ota.cpp
    ${LIB_DIR}/TR_OTA/TR_OTA_Receiver.cpp
    ${LIB_DIR}/TR_OTA/TR_Sha256.cpp
    ${SHIM_DIR}/sha256_impl.c
)
target_include_directories(test_tr_ota PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_OTA/include
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/fakes
)
target_link_libraries(test_tr_ota GTest::gtest_main)
gtest_discover_tests(test_tr_ota)

# ---------- test_tr_ota_backend_esp (2026-12-11) ----------
# WHEN TR_OTA_Backend_esp erases the target slot. The out computer's and base
# station's own BLE updates erase one 4 KB sector at a time as chunks arrive
# (a whole-image erase in OTA_BEGIN stalled the NimBLE host task ~3.5 s and
# dropped the phone's link); the FC relay keeps the up-front erase. esp_ota_*
# is replaced by a flash model of ESP-IDF v6.0.1's rules (fakes/esp_ota_host/
# headers, the model in the test), and the source pin reads the repo.
add_executable(test_tr_ota_backend_esp
    test_tr_ota_backend_esp.cpp
    ${LIB_DIR}/TR_OTA/TR_OTA_Backend_esp.cpp
    ${LIB_DIR}/TR_OTA/TR_OTA_Receiver.cpp
    ${LIB_DIR}/TR_OTA/TR_Sha256.cpp
    ${SHIM_DIR}/sha256_impl.c
)
target_include_directories(test_tr_ota_backend_esp PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/fakes/esp_ota_host
    ${SHIM_DIR}
    ${LIB_DIR}/TR_OTA/include
)
target_compile_definitions(test_tr_ota_backend_esp PRIVATE
    TR_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/.."
)
target_link_libraries(test_tr_ota_backend_esp GTest::gtest_main)
gtest_discover_tests(test_tr_ota_backend_esp)

# ---------- test_bs_log_policy ----------
# Host-side test for the base-station LoRa CSV logging policy helpers
# (silence-close gating + sequential-filename parser).  Header lives under
# projects/base_station/main/ so the test adds that to the include path
# directly — the helpers are pure and don't need any IDF stubs beyond the
# host_shim that other tests already use.  See test file + bs_log_policy.h
# for the #137 backstory.
add_executable(test_bs_log_policy test_bs_log_policy.cpp)
target_include_directories(test_bs_log_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    # bs_log_policy.h pulls the rocket-state enum + computeFreqLockForFlight
    # from the shared types header (#381 multi-rocket transitions)
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_bs_log_policy GTest::gtest_main)
gtest_discover_tests(test_bs_log_policy)

# ---------- test_bs_file_list ----------
# Host-side test for the BLE file-list top-N window (#835 item 5).  The header
# is pure (no IDF, no filesystem), so the test just adds base_station/main to
# the include path.  See the test file for why truncate-then-sort lost the
# newest logs.
add_executable(test_bs_file_list test_bs_file_list.cpp)
target_include_directories(test_bs_file_list PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_file_list GTest::gtest_main)
gtest_discover_tests(test_bs_file_list)

# ---------- test_bs_uplink_policy ----------
# Host-side test for the base-station uplink transmit gate (#379): an uplink TX
# during a LoRa frequency scan must be deferred, not sent on the scan channel.
# bs_uplink_policy.h is pure, so the test just adds the base_station/main dir.
add_executable(test_bs_uplink_policy test_bs_uplink_policy.cpp)
target_include_directories(test_bs_uplink_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_uplink_policy GTest::gtest_main)
gtest_discover_tests(test_bs_uplink_policy)

# ---------- test_bs_uplink_queue ----------
# Host-side test for the base-station uplink command FIFO (#502): the uplink was
# a single slot, so a new command discarded the pending one's remaining retries —
# and the uplink is blind, so those retries ARE the delivery mechanism.
# bs_uplink_queue.h is pure, so the test just adds the base_station/main dir.
add_executable(test_bs_uplink_queue test_bs_uplink_queue.cpp)
target_include_directories(test_bs_uplink_queue PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_uplink_queue GTest::gtest_main)
gtest_discover_tests(test_bs_uplink_queue)

# ---------- test_bs_pyro_relay ----------
# Host-side test for a relayed pyro test's place in that FIFO (bs_pyro_relay.h):
# ahead of the repeats of a log command or a heartbeat, continuity tests in turns,
# and dropped once it has waited for more than 3 s (PyroTestAgePolicy.h).
add_executable(test_bs_pyro_relay test_bs_pyro_relay.cpp)
target_include_directories(test_bs_pyro_relay PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_pyro_relay GTest::gtest_main)
gtest_discover_tests(test_bs_pyro_relay)

# ---------- test_bs_start_relay ----------
# Host-side test for a relayed servo test or simulation in that FIFO
# (bs_start_relay.h): the newest angles only, a stop that always gets in and
# takes out what it stops, and no start after a standstill or without its config.
add_executable(test_bs_start_relay test_bs_start_relay.cpp)
target_include_directories(test_bs_start_relay PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    # the rocket's own rule, which has to name the same starts
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_bs_start_relay GTest::gtest_main)
gtest_discover_tests(test_bs_start_relay)

# ---------- test_bs_uplink_txwin ----------
# Host-side test for the base-station uplink TX-window policy (#506): the radio is
# half-duplex, and a downlink packet (~82 ms on air) cannot fit in the ~49 ms gap
# between blind retries — so a burst lost essentially every packet that arrived
# during it. bs_uplink_txwin.h is pure, so the test just adds base_station/main.
add_executable(test_bs_uplink_txwin test_bs_uplink_txwin.cpp)
target_include_directories(test_bs_uplink_txwin PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    # bs_uplink_txwin.h delegates its time-on-air to the shared
    # loraTimeOnAirMs (#150) so BS window math and hop-dwell math agree
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_bs_uplink_txwin GTest::gtest_main)
gtest_discover_tests(test_bs_uplink_txwin)

# ---------- test_bs_dup_detect ----------
# Host-side test for the base station's duplicate rocket-ID flag (three-rocket
# support): every rocket computer ships as rid 1, and two of them on one BS look
# like one rocket whose name and seq jump around. bs_dup_detect.h is pure.
add_executable(test_bs_dup_detect test_bs_dup_detect.cpp)
target_include_directories(test_bs_dup_detect PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    ${LIB_DIR}/TR_RocketComputerTypes   # loraComputeObservedLoss, RocketState
)
target_link_libraries(test_bs_dup_detect GTest::gtest_main)
gtest_discover_tests(test_bs_dup_detect)

# ---------- test_bs_name_cache ----------
# Host-side test for the names the base station keeps across restarts: a
# hopping rocket sends no beacon (#150), so after a restart its last name comes
# from NVS (hop bench 2026-12-11). bs_name_cache.h is pure.
add_executable(test_bs_name_cache test_bs_name_cache.cpp)
target_include_directories(test_bs_name_cache PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_name_cache GTest::gtest_main)
gtest_discover_tests(test_bs_name_cache)

# ---------- test_bs_board_id ----------
# Host-side test for which board a rocket number is: the unit ID a name beacon
# carries, what the base station relays as "rui" after each beacon and each
# frame-counter restart, and what the duplicate check compares. bs_board_id.h
# is pure.
add_executable(test_bs_board_id test_bs_board_id.cpp)
target_include_directories(test_bs_board_id PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    ${LIB_DIR}/TR_RocketComputerTypes   # loraClassifySeqGap, RocketState
)
target_link_libraries(test_bs_board_id GTest::gtest_main)
gtest_discover_tests(test_bs_board_id)

# ---------- test_bs_collision_watch ----------
# Host-side test for the base station's collision watchdog (three-rocket
# support): a steady stream of CRC failures (two rockets on one grid point)
# becomes a broadcast transmit-slot release. bs_collision_watch.h is pure.
add_executable(test_bs_collision_watch test_bs_collision_watch.cpp)
target_include_directories(test_bs_collision_watch PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_collision_watch GTest::gtest_main)
gtest_discover_tests(test_bs_collision_watch)

# ---------- test_bs_tx_slots ----------
# Host-side test for the base-station transmit-slot controller (three-rocket
# support): the BS times each rocket's frames and moves each onto its own third
# of the 500 ms period with LORA_CMD_TX_SLOT_ADJUST. bs_tx_slots.h is pure; the
# closed-loop case models the rocket follower from the contract.
add_executable(test_bs_tx_slots test_bs_tx_slots.cpp)
target_include_directories(test_bs_tx_slots PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    ${LIB_DIR}/TR_RocketComputerTypes   # LORA_TX_SLOT_COUNT, loraTimeOnAirMs
)
target_link_libraries(test_bs_tx_slots GTest::gtest_main)
gtest_discover_tests(test_bs_tx_slots)

# ---------- test_bs_boot_scan ----------
# Host-side test for the base station's boot noise scan and the channel list a
# rocket on the ground is sent (bs_boot_scan.h, pure). The span tests read the
# real region table.
add_executable(test_bs_boot_scan test_bs_boot_scan.cpp)
target_include_directories(test_bs_boot_scan PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    ${LIB_DIR}/TR_RocketComputerTypes   # LoraRegionTable.h
)
target_link_libraries(test_bs_boot_scan GTest::gtest_main)
gtest_discover_tests(test_bs_boot_scan)

# ---------- test_bs_region_follow ----------
# Host-side test for the region a base station takes from its rockets' reports
# (bs_region_follow.h, pure, #2004): rockets that disagree never flip it.
add_executable(test_bs_region_follow test_bs_region_follow.cpp)
target_include_directories(test_bs_region_follow PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_region_follow GTest::gtest_main)
gtest_discover_tests(test_bs_region_follow)

# ---------- test_bs_region_sweep ----------
# How a base station with a region picked by hand looks for its rocket
# (bs_region_sweep.h, pure): one channel at a time, reported, not followed.
add_executable(test_bs_region_sweep test_bs_region_sweep.cpp)
target_include_directories(test_bs_region_sweep PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_bs_region_sweep GTest::gtest_main)
gtest_discover_tests(test_bs_region_sweep)

# ---------- test_bs_hop_follow ----------
# Several-rocket hopping, the base station's half (decided 2026-12-10): one
# hop-follow state per rocket and the receive scheduler that retunes to each
# rocket's channel in its slot. The closed-loop cases model the rockets from
# LoraHopSchedule.h.
add_executable(test_bs_hop_follow test_bs_hop_follow.cpp)
target_include_directories(test_bs_hop_follow PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_bs_hop_follow GTest::gtest_main)
gtest_discover_tests(test_bs_hop_follow)

# ---------- test_bs_log_writer ----------
# When the base station's log writer task may write (#2000): never in the gap
# before a hopping rocket's frame, unless a record has waited too long.
add_executable(test_bs_log_writer test_bs_log_writer.cpp)
target_include_directories(test_bs_log_writer PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_log_writer GTest::gtest_main)
gtest_discover_tests(test_bs_log_writer)

# ---------- test_bs_battery_soc ----------
# Host-side test for the base-station voltage-based SoC fallback (#501): the
# BQ27Z746 reported 0% on a 4.17 V pack because its coulomb counter was never
# calibrated. bs_battery_soc.h is pure, so the test just adds base_station/main.
add_executable(test_bs_battery_soc test_bs_battery_soc.cpp)
target_include_directories(test_bs_battery_soc PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_battery_soc GTest::gtest_main)
gtest_discover_tests(test_bs_battery_soc)

# ---------- test_bs_cell_current ----------
# The Tinker-Base V2's INA230 reads discharge positive; the base station
# reports charge positive. bs_cell_current.h flips it once and adds the shunt
# drop back onto the bus voltage; pinned here because a sign error reads as a
# plausible number.
add_executable(test_bs_cell_current test_bs_cell_current.cpp)
target_include_directories(test_bs_cell_current PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_cell_current GTest::gtest_main)
gtest_discover_tests(test_bs_cell_current)

# ---------- test_bs_pack_sense_policy ----------
# Host-side test for the base-station flight-pack sense (#714): the two
# dividers on the charger jack (PosADC whole pack, MidADC cell 1) into pack
# and per-cell voltages, with the presence floor and the charger's empty-jack
# veto. Pure header, so the test just adds base_station/main.
add_executable(test_bs_pack_sense_policy test_bs_pack_sense_policy.cpp)
target_include_directories(test_bs_pack_sense_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_pack_sense_policy GTest::gtest_main)
gtest_discover_tests(test_bs_pack_sense_policy)

# ---------- test_ble_command_ring ----------
# Host-side test for the shared BLE command intake ring (#517): the intake was a
# single latch, so a back-to-back command burst (the app's ~13-command connect
# sync, #366) collapsed to whichever command arrived last. BleCommandRing.h is
# pure — TR_BLE_To_APP owns the NimBLE locking around it — so the test just adds
# the component dir.
add_executable(test_ble_command_ring test_ble_command_ring.cpp)
target_include_directories(test_ble_command_ring PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_BLE_To_APP
)
target_link_libraries(test_ble_command_ring GTest::gtest_main)
gtest_discover_tests(test_ble_command_ring)

# ---------- test_ble_chunk_size ----------
# #524: BLE file downloads ran at ~17 kB/s because chunks were sized MTU-maximal
# (502 B), which puts 516 octets on the wire and fragments as 251 + 251 + 14 — a
# whole link-layer packet to carry fourteen bytes. Throughput here is bounded by
# packets per connection event, so that stub cost ~a third of the download.
# BleChunkSize.h is pure integer arithmetic over (ATT MTU, LL TX octets), so the
# alignment — and the degenerate links it has to survive — are tested on the host.
add_executable(test_ble_chunk_size test_ble_chunk_size.cpp)
target_include_directories(test_ble_chunk_size PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_BLE_To_APP
)
target_link_libraries(test_ble_chunk_size GTest::gtest_main)
gtest_discover_tests(test_ble_chunk_size)

# ---------- test_ble_adv_status ----------
# The once-a-minute BLE status line. The rocket has gone missing over BLE with no
# central connected; the line's job is to say, in any console capture, whether
# the board is connected, advertising (fast or slow) or advertising NOTHING, and
# why. BleAdvStatus.h is pure, so the verdicts (FAST_OVERDUE above all), their
# wrap-safety and the line's text are tested on the host.
add_executable(test_ble_adv_status test_ble_adv_status.cpp)
target_include_directories(test_ble_adv_status PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_BLE_To_APP
)
target_link_libraries(test_ble_adv_status GTest::gtest_main)
gtest_discover_tests(test_ble_adv_status)

# ---------- test_owner_gate ----------
# #2157: a board with an owner answers only a phone that has the owner's code.
# OwnerGate.h is pure and takes its SHA-256 as a parameter; OwnerHash.h is the
# one the firmware uses, over the PSA shim here. The bytes are checked against
# the fixture both apps read.
add_executable(test_owner_gate
    test_owner_gate.cpp
    ${SHIM_DIR}/sha256_impl.c
    ${SHIM_DIR}/psa_crypto_impl.c
)
target_include_directories(test_owner_gate PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_BLE_To_APP
)
target_compile_definitions(test_owner_gate PRIVATE
    TR_OWNER_CODE_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/ble_wire_format/owner_code_v1.json"
)
target_link_libraries(test_owner_gate GTest::gtest_main)
gtest_discover_tests(test_owner_gate)

# ---------- test_lora_uplink_mark ----------
# #2157: the owner's mark behind a command sent by radio, from the base
# station's queue to the rocket's check.
add_executable(test_lora_uplink_mark test_lora_uplink_mark.cpp)
target_include_directories(test_lora_uplink_mark PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_compile_definitions(test_lora_uplink_mark PRIVATE
    TR_OWNER_CODE_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/ble_wire_format/owner_code_v1.json"
)
target_link_libraries(test_lora_uplink_mark GTest::gtest_main)
gtest_discover_tests(test_lora_uplink_mark)

# ---------- test_lora_pyro_report ----------
# #2157: which charges fired, over the radio: the rocket's byte and how long the
# base station keeps it.
add_executable(test_lora_pyro_report test_lora_pyro_report.cpp)
target_include_directories(test_lora_pyro_report PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_lora_pyro_report GTest::gtest_main)
gtest_discover_tests(test_lora_pyro_report)

# ---------- test_fired_first_policy ----------
# #2157: a charge that just fired does not wait for the SLOW frame's turn.
add_executable(test_fired_first_policy test_fired_first_policy.cpp)
target_include_directories(test_fired_first_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_fired_first_policy GTest::gtest_main)
gtest_discover_tests(test_fired_first_policy)

# ---------- test_ble_download_chunk ----------
# #1160 / #1155 item 2: a log frame larger than the chunk capacity used to be
# appended and sent whole at an empty stage — an over-MTU notification NimBLE
# truncates while returning success. BleDownloadChunk.h is pure integer
# arithmetic, so the rule and the exhaustive no-payload-exceeds-chunk property
# are tested on the host.
add_executable(test_ble_download_chunk test_ble_download_chunk.cpp)
target_include_directories(test_ble_download_chunk PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_BLE_To_APP
)
target_link_libraries(test_ble_download_chunk GTest::gtest_main)
gtest_discover_tests(test_ble_download_chunk)

# ---------- test_mram_probe ----------
# #826: the MRAM ring used to be selected from a CS pin number alone, so a
# board with no MRAM part logged every flight from a floating SPI bus into
# valid-CRC NAND pages while reporting healthy. MramProbe.h is the pure
# verdict half of the boot probe — it asserts no constant bus value (what an
# absent part produces) can be mistaken for a live device.
add_executable(test_mram_probe test_mram_probe.cpp)
target_include_directories(test_mram_probe PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LogToFlash
)
target_link_libraries(test_mram_probe GTest::gtest_main)
gtest_discover_tests(test_mram_probe)

# ---------- test_bs_download_policy ----------
# Host-side test for the base-station cooperative BLE download (#380): chunk
# planning bounded by open-time file size + the 15 ms notify-drain pacing gate.
# bs_download_policy.h is pure, so the test just adds the base_station/main dir.
add_executable(test_bs_download_policy test_bs_download_policy.cpp)
target_include_directories(test_bs_download_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_download_policy GTest::gtest_main)
gtest_discover_tests(test_bs_download_policy)

# ---------- test_bs_board_map (x5) ----------
# #835 items 1/2/4: board_v3.h claimed an external NAND, a fuel gauge and no
# LoRa power gate — none of which match the netlist. Nothing asserted the board
# headers against anything, so all three claims stood. Built once per board so a
# claim has to survive being stated on every board (4 = the Tinker-Base, 5 =
# its V2); TR_BS_BOARD picks the header exactly as the firmware build does.
foreach(BSREV 1 2 3 4 5)
    add_executable(test_bs_board_map_v${BSREV} test_bs_board_map.cpp)
    target_compile_definitions(test_bs_board_map_v${BSREV} PRIVATE TR_BS_BOARD=${BSREV})
    target_include_directories(test_bs_board_map_v${BSREV} PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_RocketComputerTypes
        ${LIB_DIR}/TR_INA230   # TR_INA230_Cal.h: the V5 CAL check
        ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
    )
    target_link_libraries(test_bs_board_map_v${BSREV} GTest::gtest_main)
    gtest_discover_tests(test_bs_board_map_v${BSREV}
        TEST_PREFIX "v${BSREV}.")
endforeach()

# ---------- test_sim_landed_hold ----------
# #971: the sim's SIM_LANDED hold was exactly the FC's minimum requirement
# against a strictly-greater comparison, so no simulated flight ever reached
# LANDED. The rule is pure, so it is pinned here rather than trusted.
add_executable(test_sim_landed_hold test_sim_landed_hold.cpp)
target_include_directories(test_sim_landed_hold PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Collector_Sim
    ${LIB_DIR}/TR_KinematicChecks   # #1137: pin the FC_LANDED_DEBOUNCE_MS mirror
)
target_link_libraries(test_sim_landed_hold GTest::gtest_main)
gtest_discover_tests(test_sim_landed_hold)

# ---------- test_sim_flight_policy ----------
# #1104: the sim can end while the FC is still INFLIGHT (#971's 30 s give-up),
# and the FC only acted on the rising edge of isSimActive() — so the pyro
# dry-fire gate turned off and the I2C command poll stopped, with real
# ARM/FIRE outputs live on the bench. The edge rule and the latched dry-fire
# predicate are pure, so they are pinned here rather than trusted.
add_executable(test_sim_flight_policy test_sim_flight_policy.cpp)
target_include_directories(test_sim_flight_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Collector_Sim
)
target_link_libraries(test_sim_flight_policy GTest::gtest_main)
gtest_discover_tests(test_sim_flight_policy)

# ---------- test_modem_rail_sequence ----------
# #700: the host drove the LoRa daughterboard's UART while its rail was gated
# off (floating ground on V8, dead rail on V9 — same phantom feed either way).
# The ordering rules are pure, so they are pinned here rather than trusted.
add_executable(test_modem_rail_sequence test_modem_rail_sequence.cpp)
target_include_directories(test_modem_rail_sequence PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RadioLink
)
target_link_libraries(test_modem_rail_sequence GTest::gtest_main)
gtest_discover_tests(test_modem_rail_sequence)

# ---------- test_fc_gnss_reset_map (x4) ----------
# #837 item 6: the GNSS "reset and re-verify" path called a pulseReset() that
# opened with a silent `if (reset_n_pin < 0) return;` — and every FC board
# revision declares GNSS_RESET_N = -1, so the reset never happened and a fresh
# SAM-M10Q flew at the default nav-rate ceiling. The fix routes that path
# through UBX-CFG-RST; this pins the premise that there is no line to drive.
# Built once per revision, exactly as the firmware selects its header.
foreach(FCREV 5 7 8 9 10)
    add_executable(test_fc_gnss_reset_map_v${FCREV} test_fc_gnss_reset_map.cpp)
    target_compile_definitions(test_fc_gnss_reset_map_v${FCREV} PRIVATE TR_BOARD_V${FCREV}=1)
    if(FCREV EQUAL 10)
        # board_v10.h refuses a build without its magnetometer seam (#1593).
        target_compile_definitions(test_fc_gnss_reset_map_v${FCREV} PRIVATE TR_MAG_DRIVER_QMC5883P=1)
    endif()
    target_include_directories(test_fc_gnss_reset_map_v${FCREV} PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_RocketComputerTypes
        ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
    )
    target_link_libraries(test_fc_gnss_reset_map_v${FCREV} GTest::gtest_main)
    gtest_discover_tests(test_fc_gnss_reset_map_v${FCREV}
        TEST_PREFIX "v${FCREV}.")
endforeach()

# ---------- test_bs_storage_policy ----------
# Host-side test for the NAND bring-up retry policy (#761): mountExternalFlashFat
# was single-shot, so one transient error demoted the whole boot from a 512 MB
# NAND to a ~1.9 MB SPIFFS partition and truncated the flight. Two of these
# decisions are destructive if off by one (formatting on the wrong attempt wipes
# every stored flight), so they are pinned here. bs_storage_policy.h is pure;
# the test also pulls in config.h, which needs RocketComputerTypes on the path.
add_executable(test_bs_storage_policy test_bs_storage_policy.cpp)
target_include_directories(test_bs_storage_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_storage_policy GTest::gtest_main)
gtest_discover_tests(test_bs_storage_policy)

# ---------- test_burnout_detector (#197/#256) ----------
# Detector logic is shared with the firmware via
# components/TR_KinematicChecks/BurnoutDetector.h — the test exercises the
# real code, not a mirror.
add_executable(test_burnout_detector test_burnout_detector.cpp)
target_include_directories(test_burnout_detector PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_KinematicChecks
)
target_link_libraries(test_burnout_detector GTest::gtest_main)
gtest_discover_tests(test_burnout_detector)

# ---------- test_pass_hold ----------
# The hold timer those checks share: components/TR_KinematicChecks/PassHold.h.
add_executable(test_pass_hold test_pass_hold.cpp)
target_include_directories(test_pass_hold PRIVATE ${LIB_DIR}/TR_KinematicChecks)
target_link_libraries(test_pass_hold GTest::gtest_main)
gtest_discover_tests(test_pass_hold)

# ---------- test_deployment_detector ----------
# Recovery-deployment detector shared with the firmware via
# components/TR_KinematicChecks/DeploymentDetector.h — the test exercises the
# real code, not a mirror.  Drives the dynamic logging rate (IMU_RATE_DYNAMIC).
add_executable(test_deployment_detector test_deployment_detector.cpp)
target_include_directories(test_deployment_detector PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_KinematicChecks
)
target_link_libraries(test_deployment_detector GTest::gtest_main)
gtest_discover_tests(test_deployment_detector)

# ---------- test_tr_flightlog_wire_format ----------
# Golden-file regression guard on the BLE wire formats iOS depends on.
# Fixtures under tests_cpp/fixtures/ble_wire_format/ are the source of truth.
add_executable(test_tr_flightlog_wire_format
    test_tr_flightlog_wire_format.cpp
    ${LIB_DIR}/TR_FlightLog/WireFormat.cpp
)
target_include_directories(test_tr_flightlog_wire_format PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_FlightLog/include
)
target_compile_definitions(test_tr_flightlog_wire_format PRIVATE
    TR_FLIGHTLOG_FIXTURES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/ble_wire_format"
)
target_link_libraries(test_tr_flightlog_wire_format GTest::gtest_main)
gtest_discover_tests(test_tr_flightlog_wire_format)

# ---------- test_mag_calibrator ----------
# Issue #206 — exercises the post-accept verification state machine
# (REVIEW → VERIFYING → APPLIED on pass, → REVIEW + reject_code on fail).
add_executable(test_mag_calibrator test_mag_calibrator.cpp
    ${LIB_DIR}/TR_MagCalibrator/TR_MagCalibrator.cpp
)
target_include_directories(test_mag_calibrator PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_MagCalibrator
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_mag_calibrator GTest::gtest_main)
gtest_discover_tests(test_mag_calibrator)

# ---------- test_baro_gate_policy ----------
# Host-side test for the FC EKF barometer admission gate (#450): consume-on-use
# freshness (the old bmp_new_for_kf flag dropped ~50% of samples under the
# 487 Hz BMP / 479.5 Hz decimated-EKF beat) and the rate-aware spike test.
# baro_gate_policy.h is pure, so the test just adds the flight_computer/main dir.
add_executable(test_baro_gate_policy test_baro_gate_policy.cpp)
target_include_directories(test_baro_gate_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
)
target_link_libraries(test_baro_gate_policy GTest::gtest_main)
gtest_discover_tests(test_baro_gate_policy)

# ---------- test_flight_stabilization_gate_policy ----------
# Coast flight stabilization's gate, launch origin and heading trust (GTV Blue/White,
# 2026-11-01): the origin was the power-up datum 43 m from the rail, Blue's
# heading was ~90 deg off on an amber magnetometer, and nothing logged why
# White's flight stabilization never steered.  flight_stabilization_gate_policy.h is pure.
add_executable(test_flight_stabilization_gate_policy test_flight_stabilization_gate_policy.cpp)
target_include_directories(test_flight_stabilization_gate_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
)
target_link_libraries(test_flight_stabilization_gate_policy GTest::gtest_main)
gtest_discover_tests(test_flight_stabilization_gate_policy)

# ---------- test_blind_window_policy ----------
# #1271/#917: a launch during a BLE-download pause. The OC's launch edge is
# DELAYED by the pause rather than missed, so a short window leaves a log that
# merely starts late — only a long one loses the flight. These pin the duration
# floor and the sim exclusion, both of which exist to stop a persistent
# operator-facing warning firing when nothing was actually lost.
add_executable(test_blind_window_policy test_blind_window_policy.cpp)
target_include_directories(test_blind_window_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_blind_window_policy GTest::gtest_main)
gtest_discover_tests(test_blind_window_policy)

# ---------- test_phone_io_launch_watch ----------
# #2157 E5: a launch during a phone transfer (out_computer/main/
# phone_io_launch_watch.h, pure). The DMA callback drops the FC's stream for the
# length of a download; the tap it keeps on the dropped buffers, and the rule
# that ends the transfer on INFLIGHT, against the real frame layout and CRC.
add_executable(test_phone_io_launch_watch test_phone_io_launch_watch.cpp)
target_include_directories(test_phone_io_launch_watch PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/components/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/components/TR_I2C_Interface
)
target_link_libraries(test_phone_io_launch_watch GTest::gtest_main)
gtest_discover_tests(test_phone_io_launch_watch)

# ---------- test_gnss_framing ----------
# GNSS bring-up baud detection used to accept ANY byte, so a 9600 stream sampled
# at 38400 read as "alive" and ran a ~3 s recovery branch per wrong baud (bench
# 2026-08-19: 9.4 s lost before the sweep came back to 9600).  gnss_framing.h is
# pure, so the test just adds the component dir.
add_executable(test_gnss_framing test_gnss_framing.cpp)
target_include_directories(test_gnss_framing PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/components/TR_GNSSReceiverUBlox_Serial
)
target_link_libraries(test_gnss_framing GTest::gtest_main)
gtest_discover_tests(test_gnss_framing)

# ---------- test_dedup_reboot_policy ----------
# Host-side test for the OC's FC-reboot-vs-replay discriminator (#468): a
# reboot verdict requires the timestamp backstep to persist for the confirm
# window; replayed stale I2S TX descriptors (once per DMA ring revolution,
# interleaved with fresh frames) must be dropped without resetting the dedup
# baselines. dedup_reboot_policy.h is pure, so the test just adds the
# out_computer/main dir.
add_executable(test_dedup_reboot_policy test_dedup_reboot_policy.cpp)
target_include_directories(test_dedup_reboot_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_dedup_reboot_policy GTest::gtest_main)
gtest_discover_tests(test_dedup_reboot_policy)

# ---------- test_cmd_queue_dedupe_policy ----------
# Host-side test for the OC relay queue's dedupe key (#837 item 11). The queue
# collapses a re-pushed command onto the queued one so a settings slider can't
# flood it; that is wrong for PYRO_CONT_TEST / PYRO_FIRE_TEST, whose payload is
# a channel byte, so two channels merged and the earlier test was lost with no
# ack to report it. #1708: the two halves of an on/off setting (roll control,
# gain schedule, flight stabilization, camera) are one operation, so the FC gets the last
# tap. cmd_queue_dedupe_policy.h is pure apart from the shared command-id
# constants.
add_executable(test_cmd_queue_dedupe_policy test_cmd_queue_dedupe_policy.cpp)
target_include_directories(test_cmd_queue_dedupe_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_cmd_queue_dedupe_policy GTest::gtest_main)
gtest_discover_tests(test_cmd_queue_dedupe_policy)

# ---------- test_roll_readback_policy ----------
# #1708: which copy of roll control ("sen") and the gain schedule ("gs") the
# OC's config readback serves -- the FC's own from its config report once
# nothing the OC staged for the setting is still on its way, the OC's cache
# otherwise (out_computer/main/roll_readback_policy.h, pure; the test takes the
# command ids and report bits from RocketComputerTypes.h).
add_executable(test_roll_readback_policy test_roll_readback_policy.cpp)
target_include_directories(test_roll_readback_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_roll_readback_policy GTest::gtest_main)
gtest_discover_tests(test_roll_readback_policy)

# ---------- test_imu_orient_message ----------
# The OC's "imu_orient" config message (out_computer/main/imu_orient_message.h,
# pure): the FC's mounting code, mode, name and setting, and the rotation "q"
# so the apps can turn lx/ly/lz back into the board's frame on AUTO-exact;
# re-sent when the code, the mode or the rotation changes. The test checks q
# against the real TR_Orientation.
add_executable(test_imu_orient_message test_imu_orient_message.cpp
    ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp
)
target_include_directories(test_imu_orient_message PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_Orientation
)
target_link_libraries(test_imu_orient_message GTest::gtest_main)
gtest_discover_tests(test_imu_orient_message)

# ---------- test_cmd_queue_session_policy (#1105) ----------
# The OC relay queue and its serving slot outlive the FC, and the slot advances
# only on polls it receives, so an FC reset inside a repeat window froze it on
# PYRO_FIRE_TEST and the rebooted FC fired the channel again. When the FC
# reports a boot, one-shot actuating commands are retired from the slot and the
# queue; a config sync keeps its order. The ring compaction is the policy.
add_executable(test_cmd_queue_session_policy test_cmd_queue_session_policy.cpp)
target_include_directories(test_cmd_queue_session_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_cmd_queue_session_policy GTest::gtest_main)
gtest_discover_tests(test_cmd_queue_session_policy)

# ---------- test_oc_cmd_session_gate (#1105) ----------
# The FC half of the same fix: a one-shot actuating command is executed only
# on a 0 -> cmd edge observed this boot. The OC serves an idle poll between
# commands, so the only command that can arrive before any idle is one that
# was already being served when the FC came up. Pure header in the
# flight_computer project beside baro_gate_policy.h.
add_executable(test_oc_cmd_session_gate test_oc_cmd_session_gate.cpp)
target_include_directories(test_oc_cmd_session_gate PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_oc_cmd_session_gate GTest::gtest_main)
gtest_discover_tests(test_oc_cmd_session_gate)

# ---------- test_oc_cmd_dedup (#1112) ----------
# The FC's OC-command dedup key and config-retry budget. The dispatch block
# runs only on the pass that polled, so a config handler's "retry on next
# poll" re-arms it for the next poll rather than the next ~1 ms loop pass
# (which used to re-run readConfigFrame() at ~26 Hz against the same stale
# mirror, and forever once a real INFLIGHT stopped the poll); each served
# command gets CFG_RETRY_LIMIT retries. Pure header beside oc_cmd_session_gate.h.
add_executable(test_oc_cmd_dedup test_oc_cmd_dedup.cpp)
target_include_directories(test_oc_cmd_dedup PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_oc_cmd_dedup GTest::gtest_main)
gtest_discover_tests(test_oc_cmd_dedup)

# ---------- test_mram_dirty_policy ----------
# Host-side test for the #417 sink-mode dirty-marker gate: the marker means
# "logging was activated" (launch detect / manual cmd-23 start), not "a log
# file was pre-created at PRELAUNCH", so a bench power-cut from PRELAUNCH no
# longer spawns a bogus flight_mram_recovered_*.bin — while a genuine in-flight
# brownout (#274) still recovers. mram_dirty_policy.h is pure (no SPI/MRAM/LFS),
# so the test just adds the TR_LogToFlash component dir.
add_executable(test_mram_dirty_policy test_mram_dirty_policy.cpp)
target_include_directories(test_mram_dirty_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LogToFlash
)
target_link_libraries(test_mram_dirty_policy GTest::gtest_main)
gtest_discover_tests(test_mram_dirty_policy)

# ---------- test_bad_block_scan_policy (#511) ----------
# Host-side test for the boot bad-block-scan gate: the full 2048-block scan
# (~2.7 s of the cmd-8 Power-On stall) runs only until one scan has completed
# for the current chip — recorded by the NVS "scanned" marker written strictly
# AFTER the scan (the "chip" key is written BEFORE it and must not be trusted).
# A dead RDID bus skips the scan so 2048 failing reads can't poison the map.
# bad_block_scan_policy.h is pure, so the test just adds the component dir.
add_executable(test_bad_block_scan_policy test_bad_block_scan_policy.cpp)
target_include_directories(test_bad_block_scan_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LogToFlash
)
target_link_libraries(test_bad_block_scan_policy GTest::gtest_main)
gtest_discover_tests(test_bad_block_scan_policy)

# ---------- test_nand_geometry (#671) ----------
# The RDID -> geometry table: F35SQB004G (V8 bench), GD5F2GQ5UE (V9),
# GD5F1GQ5UE (Beetle V1), the unknown-ID legacy fallback, and dead-bus behaviour.
# nand_geometry.h is pure, so the test just adds the component dir.
add_executable(test_nand_geometry test_nand_geometry.cpp)
target_include_directories(test_nand_geometry PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LogToFlash
)
target_link_libraries(test_nand_geometry GTest::gtest_main)
gtest_discover_tests(test_nand_geometry)

# ---------- test_snapshot_tail_scan (#846) ----------
# The OC's boot re-seed of the snapshot cache: real TR_FlightLog over the
# fake NAND, parameterized over both page geometries, exercising the carry
# logic on frames straddling page-payload boundaries.
add_executable(test_snapshot_tail_scan
    test_snapshot_tail_scan.cpp
    fakes/fake_nand_backend.cpp
    ${LIB_DIR}/TR_FlightLog/TR_FlightLog.cpp
    ${LIB_DIR}/TR_FlightLog/BlockStateBitmap.cpp
    ${LIB_DIR}/TR_FlightLog/FlightIndex.cpp
    ${LIB_DIR}/TR_FlightLog/TR_NandBackend_esp.cpp
    ${LIB_DIR}/TR_FlightLog/NvsBitmapStore.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_snapshot_tail_scan PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_FlightLog/include
    ${LIB_DIR}/TR_LogToFlash
    ${LIB_DIR}/CRC
)
target_link_libraries(test_snapshot_tail_scan GTest::gtest_main)
gtest_discover_tests(test_snapshot_tail_scan)

# ---------- test_orphan_tail (#1717) ----------
# The OC's quick way to the last snapshot of a flight a reboot cut off, before
# the deferred scan has indexed it: real TR_FlightLog over the fake NAND at
# both page geometries, checked against the scan-then-tail-scan answer.
add_executable(test_orphan_tail
    test_orphan_tail.cpp
    fakes/fake_nand_backend.cpp
    ${LIB_DIR}/TR_FlightLog/TR_FlightLog.cpp
    ${LIB_DIR}/TR_FlightLog/BlockStateBitmap.cpp
    ${LIB_DIR}/TR_FlightLog/FlightIndex.cpp
    ${LIB_DIR}/TR_FlightLog/TR_NandBackend_esp.cpp
    ${LIB_DIR}/TR_FlightLog/NvsBitmapStore.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_orphan_tail PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_FlightLog/include
    ${LIB_DIR}/TR_LogToFlash
    ${LIB_DIR}/CRC
)
target_link_libraries(test_orphan_tail GTest::gtest_main)
gtest_discover_tests(test_orphan_tail)

# ---------- test_flight_snapshot_answer ----------
# The OC's answer to the FC's boot-time GET_FLIGHT_SNAPSHOT: how the FC reads
# it (flight_snapshot_answer.h, shared) and when the OC may say "no flight"
# (snapshot_answer_policy.h, OC project). An OC holding no flight used to say
# nothing, and every FC boot spent all five tries.
add_executable(test_flight_snapshot_answer
    test_flight_snapshot_answer.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_flight_snapshot_answer PRIVATE
    ${SHIM_DIR}   # Must come first so Arduino.h resolves to our shim
    ${LIB_DIR}/CRC
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_flight_snapshot_answer GTest::gtest_main)
gtest_discover_tests(test_flight_snapshot_answer)

# ---------- test_snapshot_reseed (#1717) ----------
# The OC's boot re-seed after a reset of its own: the RTC copy of its snapshot
# cache (snapshot_rtc_copy.h) and what it does with a flight a reboot cut off,
# found on NAND before the deferred scan indexed it (snapshot_reseed_policy.h).
add_executable(test_snapshot_reseed
    test_snapshot_reseed.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_snapshot_reseed PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/CRC
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_snapshot_reseed GTest::gtest_main)
gtest_discover_tests(test_snapshot_reseed)

# ---------- test_landed_clear (#1779) ----------
# The FC's LANDED snapshot clear is retried until it is in the I2S queue,
# ahead of END_FLIGHT (landed_sends_policy.h), and the OC, given END_FLIGHT
# while its cache still reads INFLIGHT, marks the cache and its RTC copy
# LANDED (snapshot_end_flight_policy.h).
add_executable(test_landed_clear
    test_landed_clear.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
target_include_directories(test_landed_clear PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/CRC
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
)
target_link_libraries(test_landed_clear GTest::gtest_main)
gtest_discover_tests(test_landed_clear)

# ---------- test_snapshot_replay_filter (#383, #846) ----------
# Which of the FC's 10 Hz SNAPSHOT_MSG frames the OC keeps: DMA replays are
# dropped, clears never are, and a clear sent with no flight in progress (its
# elapsed is the FC's uptime) no longer becomes the next flight's baseline.
# Pure header in the OC project.
add_executable(test_snapshot_replay_filter test_snapshot_replay_filter.cpp)
target_include_directories(test_snapshot_replay_filter PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_snapshot_replay_filter GTest::gtest_main)
gtest_discover_tests(test_snapshot_replay_filter)

# ---------- test_pwr_hold_policy (#848) ----------
# FC power-hold latch boot reconciliation (P4_EN_HOLD): keep/release/assert
# decision for a hold inherited across a reset. Pure header in the FC project.
add_executable(test_pwr_hold_policy test_pwr_hold_policy.cpp)
target_include_directories(test_pwr_hold_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
)
target_link_libraries(test_pwr_hold_policy GTest::gtest_main)
gtest_discover_tests(test_pwr_hold_policy)

# ---------- test_boot_cue_policy (#1188) ----------
# FC boot LED cue: which of the two owner-mandated cues (restored flight /
# self-powered idle) the board shows, computed from its current belief. Pure
# header in the FC project.
add_executable(test_boot_cue_policy test_boot_cue_policy.cpp)
target_include_directories(test_boot_cue_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
)
target_link_libraries(test_boot_cue_policy GTest::gtest_main)
gtest_discover_tests(test_boot_cue_policy)

# ---------- test_heartbeat_policy (#2157) ----------
# FC blue heartbeat light: two flashes a beat while waiting for launch, one in
# every other state. Pure header in the FC project, with config.h's timing.
add_executable(test_heartbeat_policy test_heartbeat_policy.cpp)
target_compile_definitions(test_heartbeat_policy PRIVATE TR_BOARD_M2=1 TR_GNSS_DRIVER_PX1105R=1)
target_include_directories(test_heartbeat_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_heartbeat_policy GTest::gtest_main)
gtest_discover_tests(test_heartbeat_policy)

# ---------- test_runcam_probe_policy (CENJARS 2026-11-01) ----------
# The RunCam readiness probe without waiting on the camera: the CRC, the reply
# parser fed in pieces, the per-pass decision and a silent camera's cadence.
# Pure header in the FC project.
add_executable(test_runcam_probe_policy test_runcam_probe_policy.cpp)
target_include_directories(test_runcam_probe_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
)
target_link_libraries(test_runcam_probe_policy GTest::gtest_main)
gtest_discover_tests(test_runcam_probe_policy)

# ---------- test_gopro_close_policy (2026-12-04) ----------
# The GoPro's shutter presses closed on the camera rail's current: the start
# never presses a camera that records on its own, the stop presses only a
# recording one and keeps the gate up until it has stopped. Decisions,
# properties, and an end-to-end model with the OC's verdict
# (out_computer/main/cam_draw_policy.h). Built against the V10's config.h; the
# FC's main dir comes first so "config.h" is the FC's, not the OC's.
add_executable(test_gopro_close_policy test_gopro_close_policy.cpp)
target_include_directories(test_gopro_close_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_compile_definitions(test_gopro_close_policy PRIVATE TR_BOARD_V10=1 TR_MAG_DRIVER_QMC5883P=1)
target_link_libraries(test_gopro_close_policy GTest::gtest_main)
gtest_discover_tests(test_gopro_close_policy)

# ---------- test_rail_restore_policy (#825) ----------
# OC boot rail re-assert decision: fault reset restores, the deliberate
# power-off reboot stands down. Pure header in the OC project.
add_executable(test_rail_restore_policy test_rail_restore_policy.cpp)
target_include_directories(test_rail_restore_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_rail_restore_policy GTest::gtest_main)
gtest_discover_tests(test_rail_restore_policy)

# ---------- test_holdup_policy (#1166) ----------
# The out computer's verdict on the Tinker-Beetle's hold-up supercap from a
# stream of V_SCAP readings: charging through the ~2 min ramp, charged at the
# 2.2 V bar, NOT_CHARGING after three minutes under it, with the grace window
# running from the last charged reading after a drain. Pure header in the OC
# project; the ADC read and the telemetry key stay in main.cpp.
add_executable(test_holdup_policy test_holdup_policy.cpp)
# The suite also includes the OC config.h as the M2 build sees it, so the
# window/bar cases are tied to the shipped HOLDUP_* constants rather than to
# local copies of them (test_bs_storage_policy / test_fc_gnss_reset_map pattern).
target_compile_definitions(test_holdup_policy PRIVATE TR_BOARD_M2=1)
target_include_directories(test_holdup_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_holdup_policy GTest::gtest_main)
gtest_discover_tests(test_holdup_policy)

# ---------- test_flight_token_policy (#1176) ----------
# Tier 2 of the OC boot rail decision: a durable NVS token says a flight was in
# progress and never cleanly ended, so the rail comes back even though the reset
# looks like a cold start. The reset reason is deliberately NOT an input -- the
# S3 aliases chip-brownout to power-on in its reset-cause register, so no
# predicate built on it can be sound. Pure header in the OC project.
add_executable(test_flight_token_policy test_flight_token_policy.cpp)
target_include_directories(test_flight_token_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_flight_token_policy GTest::gtest_main)
gtest_discover_tests(test_flight_token_policy)

# ---------- test_token_launch_edge_policy (#1714) ----------
# Which of the FC's edges into INFLIGHT write the flight token INFLIGHT: every
# launch (from PRELAUNCH, READY, MAG_CALIBRATION, or INITIALIZATION with a dead
# barometer), and an INITIALIZATION edge only when the token is not INFLIGHT
# already, so a restored flight never refills its own restore budget. Pure
# header in the OC project, run against the token's tier-2 verdict.
add_executable(test_token_launch_edge_policy test_token_launch_edge_policy.cpp)
target_include_directories(test_token_launch_edge_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_token_launch_edge_policy GTest::gtest_main)
gtest_discover_tests(test_token_launch_edge_policy)

# ---------- test_sim_token_retire_policy (#1781) ----------
# A sim that the operator stops, or that the landing hold gives up, drops the
# FC to READY with the flight token still INFLIGHT; a pack pulled then made the
# next connect power the FC on. The OC remembers a sim's INFLIGHT phase and
# clears the token at the next READY, after the launch-edge write. Pure header
# in the OC project, run against the token's tier-2 verdict.
add_executable(test_sim_token_retire_policy test_sim_token_retire_policy.cpp)
target_include_directories(test_sim_token_retire_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_sim_token_retire_policy GTest::gtest_main)
gtest_discover_tests(test_sim_token_retire_policy)

# ---------- test_token_page_policy (#1659) ----------
# The launch-edge flight-token write must be a plain NVS append, never the
# write that pays for a sector erase in the boost: W1 checks the active page
# on the pad and turns it when W2 would not fit. Cross-checked against IDF's
# own page-request rule for every page fill. Pure header in the OC project.
add_executable(test_token_page_policy test_token_page_policy.cpp)
target_include_directories(test_token_page_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_token_page_policy GTest::gtest_main)
gtest_discover_tests(test_token_page_policy)

# ---------- test_inflight_refusal_policy (#1162) ----------
# The INFLIGHT hold behind the OC's cmd-8 power-off and self-OTA veto: a live
# FC saying INFLIGHT always refuses, a silent one refuses until the FC's own
# MAX_FLIGHT_TIME has elapsed since the OC first saw INFLIGHT. The load-bearing
# rows are the silent ones -- the 3 s freshness term this replaces opened the
# gate during an FC reboot. Pure header in the OC project.
add_executable(test_inflight_refusal_policy test_inflight_refusal_policy.cpp)
target_include_directories(test_inflight_refusal_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_inflight_refusal_policy GTest::gtest_main)
gtest_discover_tests(test_inflight_refusal_policy)

# ---------- test_ota_veto_policy (#2157) ----------
# When the OC refuses an update of either computer: in flight, and while the
# pyro arm line is up. Pure header in the OC project.
add_executable(test_ota_veto_policy test_ota_veto_policy.cpp)
target_include_directories(test_ota_veto_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_ota_veto_policy GTest::gtest_main)
gtest_discover_tests(test_ota_veto_policy)

# ---------- test_bs_last_fix (#2157) ----------
# The last usable position the base station keeps for a phone that connects
# later. Pure header in the base station project.
add_executable(test_bs_last_fix test_bs_last_fix.cpp)
target_include_directories(test_bs_last_fix PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_link_libraries(test_bs_last_fix GTest::gtest_main)
gtest_discover_tests(test_bs_last_fix)

# ---------- test_restore_radio_defer_policy ----------
# #1715: on a restore boot the OC brings its LoRa radio up after the FC is
# heard, so the radio's probe cannot hold arm consent low.
add_executable(test_restore_radio_defer_policy test_restore_radio_defer_policy.cpp)
target_include_directories(test_restore_radio_defer_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_restore_radio_defer_policy GTest::gtest_main)
gtest_discover_tests(test_restore_radio_defer_policy)

# ---------- test_arm_consent_policy (#1168) ----------
# When the OC raises OC_ARM_EN, its half of the Beetle's two-processor pyro
# arm: a window around each staged PYRO_FIRE_TEST, and a REAL flight held
# through a silent FC (the #1162 hold, sims excluded). Load-bearing rows: the
# window covers the FC's next-poll + 210 ms pulse even on the last delivery,
# and the sim's give-up tick never reads as a real flight. Pure header in the
# OC project.
add_executable(test_arm_consent_policy test_arm_consent_policy.cpp)
target_include_directories(test_arm_consent_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_arm_consent_policy GTest::gtest_main)
gtest_discover_tests(test_arm_consent_policy)

# ---------- test_pack_overvoltage_policy (2026-12-22) ----------
# The Tinker-Beetle's answer to a pack over 9 V (a 3S on a 2S-only board): report
# it and refuse fire tests, where the readings used to be thrown away as failed
# ones. Load-bearing rows: a flight fires whatever the pack reads, a missing
# reading decides nothing, and one high reading is still a glitch. Pure header
# in the OC project.
add_executable(test_pack_overvoltage_policy test_pack_overvoltage_policy.cpp)
target_include_directories(test_pack_overvoltage_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_pack_overvoltage_policy GTest::gtest_main)
gtest_discover_tests(test_pack_overvoltage_policy)

# ---------- test_pack_sleep_policy (#2157) ----------
# When the out computer switches itself off to save a LiPo that nobody uses, on
# a board whose own pack switch opens too late for one. Load-bearing rows: never
# with the flight computer on, a flight not over, a phone or USB. Pure header in
# the OC project.
add_executable(test_pack_sleep_policy test_pack_sleep_policy.cpp)
target_include_directories(test_pack_sleep_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_pack_sleep_policy GTest::gtest_main)
gtest_discover_tests(test_pack_sleep_policy)

# ---------- test_battery_return_policy (#2157) ----------
# The battery taken off and put back with the flight computer off: what lets a
# new owner take the board back when the owner code is lost.
add_executable(test_battery_return_policy test_battery_return_policy.cpp)
target_include_directories(test_battery_return_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_battery_return_policy GTest::gtest_main)
gtest_discover_tests(test_battery_return_policy)

# ---------- test_power_off_policy (2026-12-22) ----------
# The order of a commanded power-off and the pads driven low after it, against
# each board's own config.h: the Tinker-Beetle's NAND loses its supply with the
# rail, so its log closes first; every other board's order and pads are pinned
# as they were. Built once per out computer board, the legacy ones included.
foreach(BOARD V5 V7 V8 V9 V10 M2)
    add_executable(test_power_off_policy_${BOARD} test_power_off_policy.cpp)
    target_compile_definitions(test_power_off_policy_${BOARD} PRIVATE TR_BOARD_${BOARD}=1)
    target_include_directories(test_power_off_policy_${BOARD} PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_RocketComputerTypes
        ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    )
    target_link_libraries(test_power_off_policy_${BOARD} GTest::gtest_main)
    gtest_discover_tests(test_power_off_policy_${BOARD} TEST_PREFIX "${BOARD}.")
endforeach()

# ---------- test_cam_draw_policy (CENJARS 2026-11-01) ----------
# The out computer's camera-rail verdict for the FC's RunCam start: running vs
# dark from the #850 current monitor, debounced, with an unreadable monitor
# reported as unknown. Pure header in the OC project.
add_executable(test_cam_draw_policy test_cam_draw_policy.cpp)
target_include_directories(test_cam_draw_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_cam_draw_policy GTest::gtest_main)
gtest_discover_tests(test_cam_draw_policy)

# ---------- test_scap_sense_policy (#1409) ----------
# The V10's hold-up cap sense on the flight computer (P4 GPIO17): eight
# calibrated pad samples, averaged, times the R125/R126 divider, as the
# FcStatusData.scap_mv field. Built against the V10's own config.h.
add_executable(test_scap_sense_policy test_scap_sense_policy.cpp)
target_include_directories(test_scap_sense_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_compile_definitions(test_scap_sense_policy PRIVATE TR_BOARD_V10=1 TR_MAG_DRIVER_QMC5883P=1)
target_link_libraries(test_scap_sense_policy GTest::gtest_main)
gtest_discover_tests(test_scap_sense_policy)

# ---------- test_supply_status_policy (#1593) ----------
# The Tinker-Mantis V10's PG_RAIL and VBUCK_OK, as the out computer reports
# them: the boot level counts nothing, each change is one fall or rise, and a
# repeated level is not a change. Pure header in the OC project. The suite also
# builds the OC config.h for V10, so the two pins are the shipped ones.
add_executable(test_supply_status_policy test_supply_status_policy.cpp)
target_compile_definitions(test_supply_status_policy PRIVATE TR_BOARD_V10=1)
target_include_directories(test_supply_status_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_supply_status_policy GTest::gtest_main)
gtest_discover_tests(test_supply_status_policy)

# ---------- test_pyro_fault_trip_policy (#1553) ----------
# The OC drops arm consent on an INA230 shunt over-limit (a shorted e-match or
# harness mid-pulse), holds it low past the FC's settle + pulse, then re-arms so
# a later channel still fires. Load-bearing rows: a clipped hard short always
# trips and two channels firing together never do; the hold-off is pinned to
# the FC's own PYRO_ARM_SETTLE_MS / PYRO_FIRE_DURATION_MS (pyro_timing_fc.cpp,
# its own library because both projects have a config.h); a dead INA230 never
# holds consent low; SOL owns the alert pin while consent is up (#1409). Since
# 2026-12-02 it also trips on sustained current (18 A x 2 or 11 A x 5 polls),
# except during an air start or staging pulse, and the FC's PYRO_PULSE_GAP_MS
# is pinned to outlast the hold-off.
add_library(pyro_timing_fc STATIC pyro_timing_fc.cpp)
target_include_directories(pyro_timing_fc PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_compile_definitions(pyro_timing_fc PRIVATE TR_BOARD_M2=1 TR_GNSS_DRIVER_PX1105R=1)
add_executable(test_pyro_fault_trip_policy test_pyro_fault_trip_policy.cpp)
target_include_directories(test_pyro_fault_trip_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_pyro_fault_trip_policy pyro_timing_fc GTest::gtest_main)
gtest_discover_tests(test_pyro_fault_trip_policy)

# ---------- test_pyro_sequence_policy (Beetle V3 U9 latch, 2026-12-02) ----------
# One group at a time: a deployment channel alone, the ascent channels met on
# one pass together (an air start is never staggered). A queued group starts
# its settle only when no channel is in its settle or pulse and
# PYRO_PULSE_GAP_MS after the last pulse ended. Load-bearing rows: a group's
# FIREs rise and fall on the same pass, two groups' FIREs are never high
# together, ARM up before every FIRE and down only after it, nothing queued is
# dropped, a lone group is not delayed. Run on the FC's own timing.
add_executable(test_pyro_sequence_policy test_pyro_sequence_policy.cpp)
target_include_directories(test_pyro_sequence_policy PRIVATE
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_pyro_sequence_policy pyro_timing_fc GTest::gtest_main)
gtest_discover_tests(test_pyro_sequence_policy)

# ---------- test_pad_cont_policy (#1716) ----------
# Pad continuity: the FC reads the four pins once a second in READY, PRELAUNCH
# and LANDED, never on V5 (its read raises the arm), or with the arm up or a
# channel Queued, settling or firing. A fired channel does not stop it (#2157).
# A change stands after two reads in a row agree, so one spike never flips a
# channel, and the one-shot reads (the PRELAUNCH edge, Test Continuity) still
# land at once.
add_executable(test_pad_cont_policy test_pad_cont_policy.cpp)
target_include_directories(test_pad_cont_policy PRIVATE
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main   # pad_cont_policy.h, pyro_sequence_policy.h
)
target_link_libraries(test_pad_cont_policy GTest::gtest_main)
gtest_discover_tests(test_pad_cont_policy)

# ---------- test_record_schedule ----------
# When the flight loop's 500 Hz record is due: a period after the last was due,
# not after it was sent, so a loop near the record's own rate sends one a pass.
# At most the setting's rate, and a stall is not made up in a burst.
add_executable(test_record_schedule test_record_schedule.cpp)
target_include_directories(test_record_schedule PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main   # record_schedule.h, config.h
)
target_compile_definitions(test_record_schedule PRIVATE TR_BOARD_M2=1 TR_GNSS_DRIVER_PX1105R=1)   # config.h wants a board
target_link_libraries(test_record_schedule GTest::gtest_main)
gtest_discover_tests(test_record_schedule)

# ---------- test_oc_poll_hold (#1730) ----------
# The FC starts no Out Computer poll while a launch detector is counting, so no
# app command can stall the pass that confirms launch; a hold that runs past
# 1 s with no launch polls again. The last test runs the real
# TR_KinematicChecks over the as-flown 2026-05-17 boost.
add_executable(test_oc_poll_hold test_oc_poll_hold.cpp
    ${LIB_DIR}/TR_KinematicChecks/TR_KinematicChecks.cpp
)
target_include_directories(test_oc_poll_hold PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_KinematicChecks
    ${LIB_DIR}/../projects/flight_computer/main   # oc_poll_hold.h only
)
target_link_libraries(test_oc_poll_hold GTest::gtest_main)
gtest_discover_tests(test_oc_poll_hold)

# ---------- test_pyro_restore_policy (#1760) ----------
# A channel that had started to fire when the FC reset is spent: the snapshot
# records it as started from its settle on (sent on the pass it leaves Idle),
# and the restore keeps it off. Pinned to the FC's own settle and pulse.
add_executable(test_pyro_restore_policy test_pyro_restore_policy.cpp)
target_include_directories(test_pyro_restore_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_pyro_restore_policy pyro_timing_fc GTest::gtest_main)
gtest_discover_tests(test_pyro_restore_policy)

# ---------- test_nav_start_policy (#1762) ----------
# The navigation filter's start without GNSS on every receiver: a receiver that
# failed bring-up starts degraded at once, one that answers but never fixes
# 2 min after boot or when armed; the review's three routes; the old rule.
add_executable(test_nav_start_policy test_nav_start_policy.cpp)
target_include_directories(test_nav_start_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_nav_start_policy GTest::gtest_main)
gtest_discover_tests(test_nav_start_policy)

# ---------- test_flush_iter_ledger (#510) ----------
# Host-side test for the flush-task per-iteration accounting: section sums,
# clamped unaccounted/drain-other arithmetic, and the WARN/INFO classification
# (a long iteration the section timers explain — arm-time erase, activation
# ring drain — logs INFO; a genuine blind spot stays WARN with a breakdown).
# flush_iter_ledger.h is pure arithmetic, so the test just adds the dir.
add_executable(test_flush_iter_ledger test_flush_iter_ledger.cpp)
target_include_directories(test_flush_iter_ledger PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LogToFlash
)
target_link_libraries(test_flush_iter_ledger GTest::gtest_main)
gtest_discover_tests(test_flush_iter_ledger)

# ---------- test_log_to_flash_sink (#837 items 8 and 9, #271) ----------
# The first target that compiles TR_LogToFlash.cpp itself rather than one of
# its pure headers.  It covers SINK mode only — openLogSession,
# flushRingToNand and closeLogSession all branch on cfg.write_sink before
# they reach LittleFS, so the sink path needs no filesystem and lfs is
# STUBBED (fakes/lfs_host_stub.c) instead of built.  Building the real lfs.c
# would need a block device, and the block device is the component's own NAND
# driver talking to a chip that is not there.
#
# The ESP-IDF surface comes from host_shim: freertos/ (mutexes and the
# deterministic task driver that makes the close path reachable), esp_timer,
# esp_heap_caps, esp_system, an in-memory TR_NVS, and an SPI stub that answers
# RDID so the test can pick which NAND geometry begin() resolves.
add_executable(test_log_to_flash_sink
    test_log_to_flash_sink.cpp
    fakes/lfs_host_stub.c
    ${LIB_DIR}/TR_LogToFlash/TR_LogToFlash.cpp
)
target_include_directories(test_log_to_flash_sink PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LogToFlash
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/CRC
)
target_link_libraries(test_log_to_flash_sink GTest::gtest_main)
gtest_discover_tests(test_log_to_flash_sink)

# ---------- test_log_to_flash_begin_retry (#1228) ----------
# begin() re-entered after a failure: the OC retries a NAND that would not
# mount at power-on.  Same harness as test_log_to_flash_sink; the LFS stub's
# lfs_host_stub_fail_mount knob drives begin() down its real mount-failure
# exit, and the host_shim's live-object counters prove the retry reuses the
# mutexes and the ring slot instead of leaking a set per attempt.
add_executable(test_log_to_flash_begin_retry
    test_log_to_flash_begin_retry.cpp
    fakes/lfs_host_stub.c
    ${LIB_DIR}/TR_LogToFlash/TR_LogToFlash.cpp
)
target_include_directories(test_log_to_flash_begin_retry PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LogToFlash
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/CRC
)
target_link_libraries(test_log_to_flash_begin_retry GTest::gtest_main)
gtest_discover_tests(test_log_to_flash_begin_retry)

# ---------- test_logger_retry_policy (#1228) ----------
# The OC's bounded, deferrable schedule for retrying that begin().
add_executable(test_logger_retry_policy test_logger_retry_policy.cpp)
target_include_directories(test_logger_retry_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_logger_retry_policy GTest::gtest_main)
gtest_discover_tests(test_logger_retry_policy)

# ---------- test_sensor_staleness_policy (#1137 items 10, 12) ----------
# The scorecard's go/no-go debounce: it has to fire on a wedged sensor and not
# chatter on a healthy one, and neither could be exercised without hardware.
add_executable(test_sensor_staleness_policy test_sensor_staleness_policy.cpp)
target_include_directories(test_sensor_staleness_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_sensor_staleness_policy GTest::gtest_main)
gtest_discover_tests(test_sensor_staleness_policy)

# ---------- test_ground_baseline_policy (#1150) ----------
# The comms side's ground-pressure reference after an in-flight reset: a baro
# sample may only become the reference while the flight side's state is KNOWN
# and not INFLIGHT, and a comms side that is INFLIGHT with no reference adopts
# the flight side's own from the snapshot it already streams, once. Pure header
# in TR_RocketComputerTypes, used by the OC.
# ---------- test_baro_restart_policy ----------
# When the sensor task restarts a BMP585 that stopped converting
# (TR_Sensor_Collector/baro_restart_policy.h, pure): 50 ms silent, a soft reset,
# re-initialised 5 ms later, again every 0.5 s while it stays silent; a healthy
# one, or one whose task was only away, never.
add_executable(test_baro_restart_policy test_baro_restart_policy.cpp)
target_include_directories(test_baro_restart_policy PRIVATE
    ${LIB_DIR}/TR_Sensor_Collector
)
target_link_libraries(test_baro_restart_policy GTest::gtest_main)
gtest_discover_tests(test_baro_restart_policy)

add_executable(test_ground_baseline_policy test_ground_baseline_policy.cpp)
target_include_directories(test_ground_baseline_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_ground_baseline_policy GTest::gtest_main)
gtest_discover_tests(test_ground_baseline_policy)

# ---------- test_live_maxima_policy ----------
# The maxima the comms side reports as the flight happens (Monarch 2026-12-13):
# a pad reference that never uses the newest 0.5 s of pad samples (the motor's
# ignition transient), a max altitude with each deployment charge's pressure
# pulse cut out, and a max speed that stops at the FC's master apogee. Pure
# header in TR_RocketComputerTypes, used by the OC.
add_executable(test_live_maxima_policy test_live_maxima_policy.cpp)
target_include_directories(test_live_maxima_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_live_maxima_policy GTest::gtest_main)
gtest_discover_tests(test_live_maxima_policy)

# ---------- test_pwr_hold_release_policy (#1137 item 9) ----------
# Whether the FC may hand its rail back at LANDED. Pure, and the wraparound
# case is not something a bench can produce.
add_executable(test_pwr_hold_release_policy test_pwr_hold_release_policy.cpp)
target_include_directories(test_pwr_hold_release_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_pwr_hold_release_policy GTest::gtest_main)
gtest_discover_tests(test_pwr_hold_release_policy)

# ---------- test_i2s_link_budget (#1137 item 13) ----------
# The FC->OC link budget lived only in a config.h comment and went stale twice.
# Derived here from the real sizeof()s and rates so a struct that grows on the
# link fails a test instead of silently dropping frames in flight.
# Built once per board: the wire sizes and the link rate are shared, but the
# fastest IMU rate is not (#1485: IMU_RATE_MAX_HZ, 7680 only where the FC
# reads the IMU from its FIFO), and that is the stream that dominates.
foreach(BOARD V5 V7 V8 V9 V10 M2)
    add_executable(test_i2s_link_budget_${BOARD} test_i2s_link_budget.cpp)
    target_include_directories(test_i2s_link_budget_${BOARD} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${SHIM_DIR}
        ${LIB_DIR}/TR_RocketComputerTypes
        ${LIB_DIR}/../projects/flight_computer/main
    )
    target_compile_definitions(test_i2s_link_budget_${BOARD} PRIVATE TR_BOARD_${BOARD}=1)
    if(BOARD STREQUAL "M2")
        # The Tinker-Beetle V2's PX100: the PX1105R image's stream on the link
        target_compile_definitions(test_i2s_link_budget_${BOARD} PRIVATE TR_GNSS_DRIVER_PX1105R=1)
    elseif(BOARD STREQUAL "V10")
        # The V10 image finds its receiver at boot as the V9's does.
        target_compile_definitions(test_i2s_link_budget_${BOARD} PRIVATE TR_MAG_DRIVER_QMC5883P=1
            TR_GNSS_DRIVER_AUTO=1)
    elseif(BOARD STREQUAL "V9")
        # The V9 image finds its receiver at boot, so it flies any of them:
        # the budget is checked for each (TR_GNSS_DRIVER_AUTO, CMakeLists.txt).
        target_compile_definitions(test_i2s_link_budget_${BOARD} PRIVATE TR_GNSS_DRIVER_AUTO=1)
    endif()
    target_link_libraries(test_i2s_link_budget_${BOARD} GTest::gtest_main)
    gtest_discover_tests(test_i2s_link_budget_${BOARD} TEST_PREFIX "${BOARD}.")
endforeach()
# The V9's and V10's one image (-DTR_GNSS_AUTO_RAW=1): it finds a PX1105R
# carrier too, whose stream the plain auto image never carries.
foreach(BOARD V9 V10)
    add_executable(test_i2s_link_budget_${BOARD}_RAW test_i2s_link_budget.cpp)
    target_include_directories(test_i2s_link_budget_${BOARD}_RAW PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${SHIM_DIR}
        ${LIB_DIR}/TR_RocketComputerTypes
        ${LIB_DIR}/../projects/flight_computer/main
    )
    target_compile_definitions(test_i2s_link_budget_${BOARD}_RAW PRIVATE TR_BOARD_${BOARD}=1 TR_GNSS_DRIVER_AUTO=1
        TR_GNSS_AUTO_RAW=1)
    if(BOARD STREQUAL "V10")
        target_compile_definitions(test_i2s_link_budget_${BOARD}_RAW PRIVATE TR_MAG_DRIVER_QMC5883P=1)
    endif()
    target_link_libraries(test_i2s_link_budget_${BOARD}_RAW GTest::gtest_main)
    gtest_discover_tests(test_i2s_link_budget_${BOARD}_RAW TEST_PREFIX "${BOARD}_RAW.")
endforeach()
# The V9 flying a mosaic-G5 (-DTR_GNSS_MOSAIC=1): its SBF stream on the same link,
# at the IMU limit the mosaic sets (imuRateMaxForGnss).
add_executable(test_i2s_link_budget_V9_MOSAIC test_i2s_link_budget.cpp)
target_include_directories(test_i2s_link_budget_V9_MOSAIC PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_compile_definitions(test_i2s_link_budget_V9_MOSAIC PRIVATE TR_BOARD_V9=1 TR_GNSS_DRIVER_MOSAIC=1)
target_link_libraries(test_i2s_link_budget_V9_MOSAIC GTest::gtest_main)
gtest_discover_tests(test_i2s_link_budget_V9_MOSAIC TEST_PREFIX "V9_MOSAIC.")

# ---------- test_imu_rate_board_parity (#1485) ----------
# The FC and the OC each state the fastest IMU rate their board flies: the FC
# derives it from its FIFO-capture flag, the OC's board header spells it out
# (it reports it to the apps as "irmax" and refuses settings above it). If the
# two disagree, the OC accepts and echoes a rate the FC then refuses — the
# app shows 8k while the vehicle flies the old rate. The two config.h files
# cannot share a translation unit (both declare `struct config`), so each is
# compiled into its own small library and the test compares the answers.
foreach(BOARD V5 V7 V8 V9 V10 M2)
    add_library(imu_cap_fc_${BOARD} STATIC imu_rate_cap_fc.cpp)
    target_include_directories(imu_cap_fc_${BOARD} PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_RocketComputerTypes
        ${LIB_DIR}/../projects/flight_computer/main
    )
    target_compile_definitions(imu_cap_fc_${BOARD} PRIVATE TR_BOARD_${BOARD}=1)
    # A board header refuses a build without the driver seams its parts need
    # (flight_computer/CMakeLists.txt sets them for the firmware).
    # A receiver define each board's FC builds with: the V9's and V10's one
    # image (TR_GNSS_AUTO_RAW, which drives every receiver; the V9 also flies
    # other images) and the Beetle V2's PX1105R driver, so the FC's side names
    # what that FC can report (#1797 compares the two sides' names).
    if(BOARD STREQUAL "V10")
        target_compile_definitions(imu_cap_fc_${BOARD} PRIVATE TR_MAG_DRIVER_QMC5883P=1
            TR_GNSS_DRIVER_AUTO=1 TR_GNSS_AUTO_RAW=1)
    elseif(BOARD STREQUAL "V9")
        target_compile_definitions(imu_cap_fc_${BOARD} PRIVATE TR_GNSS_DRIVER_AUTO=1 TR_GNSS_AUTO_RAW=1)
    elseif(BOARD STREQUAL "M2")
        target_compile_definitions(imu_cap_fc_${BOARD} PRIVATE TR_GNSS_DRIVER_PX1105R=1)
    endif()
    add_library(imu_cap_oc_${BOARD} STATIC imu_rate_cap_oc.cpp)
    target_include_directories(imu_cap_oc_${BOARD} PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_RocketComputerTypes
        ${LIB_DIR}/../projects/out_computer/main
    )
    target_compile_definitions(imu_cap_oc_${BOARD} PRIVATE TR_BOARD_${BOARD}=1)
    add_executable(test_imu_rate_board_parity_${BOARD} test_imu_rate_board_parity.cpp)
    target_include_directories(test_imu_rate_board_parity_${BOARD} PRIVATE
        ${LIB_DIR}/TR_RocketComputerTypes
    )
    target_link_libraries(test_imu_rate_board_parity_${BOARD}
        imu_cap_fc_${BOARD} imu_cap_oc_${BOARD} GTest::gtest_main)
    gtest_discover_tests(test_imu_rate_board_parity_${BOARD} TEST_PREFIX "${BOARD}.")
endforeach()

# ---------- test_oc_board_map ----------
# The out computer's config.h, built for one board at a time: the antenna-offset
# switch and the reset pull-up rule that the Tinker-Beetle target put in code
# every board compiles, and for M2 the Beetle V3 pin map itself (the seven signals
# that moved from rev1, pinned beside everything that stayed). The firmware
# build job compiles the whole M2 image too; this pins the map on the host.
foreach(BOARD V9 V10 M2)
    add_executable(test_oc_board_map_${BOARD} test_oc_board_map.cpp)
    target_compile_definitions(test_oc_board_map_${BOARD} PRIVATE TR_BOARD_${BOARD}=1)
    target_include_directories(test_oc_board_map_${BOARD} PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_RocketComputerTypes
        ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    )
    target_link_libraries(test_oc_board_map_${BOARD} GTest::gtest_main)
    gtest_discover_tests(test_oc_board_map_${BOARD} TEST_PREFIX "${BOARD}.")
endforeach()
# The Tinker-Mantis V11 (#1595): the V10 map with TR_MANTIS_V11, whose INA230
# ALERT drives the hardware arm trip and still reaches GPIO18. The V10 build
# above keeps pinning the V10's own words.
add_executable(test_oc_board_map_V11 test_oc_board_map.cpp)
target_compile_definitions(test_oc_board_map_V11 PRIVATE TR_BOARD_V10=1 TR_MANTIS_V11=1)
target_include_directories(test_oc_board_map_V11 PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_oc_board_map_V11 GTest::gtest_main)
gtest_discover_tests(test_oc_board_map_V11 TEST_PREFIX "V11.")

# ---------- test_test_mode_gate_policy (#1137 item 5) ----------
add_executable(test_test_mode_gate_policy test_test_mode_gate_policy.cpp)
target_include_directories(test_test_mode_gate_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_test_mode_gate_policy GTest::gtest_main)
gtest_discover_tests(test_test_mode_gate_policy)

# ---------- test_flight_timeout_policy (#1753) ----------
# The INFLIGHT timeout: a main due after T+600 s fires, and the flight stays
# open past its pulse. flight_timeout_policy.h is pure.
add_executable(test_flight_timeout_policy test_flight_timeout_policy.cpp)
target_include_directories(test_flight_timeout_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_flight_timeout_policy GTest::gtest_main)
gtest_discover_tests(test_flight_timeout_policy)

# ---------- test_landing_transition_policy (#1137 items 7-8) ----------
# Pure header: the LANDED dwell, the sustained-false reset arm and the bounded
# gyro veto, none of which could be exercised without a flight before.
add_executable(test_landing_transition_policy test_landing_transition_policy.cpp)
target_include_directories(test_landing_transition_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_KinematicChecks
)
target_link_libraries(test_landing_transition_policy GTest::gtest_main)
gtest_discover_tests(test_landing_transition_policy)

# ---------- test_roll_control_mode_policy (#1137 item 6) ----------
# Pure header, no ESP/Arduino deps — the roll-control mode choice was extracted
# out of the flight loop precisely so the table could be pinned on the host.
add_executable(test_roll_control_mode_policy test_roll_control_mode_policy.cpp)
target_include_directories(test_roll_control_mode_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_roll_control_mode_policy GTest::gtest_main)
gtest_discover_tests(test_roll_control_mode_policy)

# ---------- test_servo_pin_policy ----------
# Pure header: servoPinsValid()'s rule. The Beetle spells its absent servo pins int -1,
# and the old `!= 255U` comparison read that as four mapped servos.
add_executable(test_servo_pin_policy test_servo_pin_policy.cpp)
target_include_directories(test_servo_pin_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_servo_pin_policy GTest::gtest_main)
gtest_discover_tests(test_servo_pin_policy)

# ---------- test_sim_pad_align (#508) ----------
# Header-only pure math (no ESP/Arduino deps), so there is no component .cpp to
# compile — the alignment solve was extracted out of SensorCollectorSim precisely
# so it could be tested on the host.
add_executable(test_sim_pad_align test_sim_pad_align.cpp)
target_include_directories(test_sim_pad_align PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Collector_Sim
)
target_link_libraries(test_sim_pad_align GTest::gtest_main)
gtest_discover_tests(test_sim_pad_align)

# ---------- test_sim_sensor_model (#512) ----------
# Header-only pure math. Pins the rigid-body kinematic identity that the sim's
# three synthetic sensors must jointly satisfy — the guard that was missing.
add_executable(test_sim_sensor_model test_sim_sensor_model.cpp)
target_include_directories(test_sim_sensor_model PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Collector_Sim
)
target_link_libraries(test_sim_sensor_model GTest::gtest_main)
gtest_discover_tests(test_sim_sensor_model)

# ---------- test_gnss_wire_rtcm ----------
# What the GNSS wire formats and the RTCM3 decoders share: the packed GNSSData
# and GNSS_SAT_MSG layouts the log and the radio links carry, the RTCM3 helpers
# (Rtcm3Msm.cpp: CRC-24Q, DF407 lock times, the MSM7 decode), and the RTCM3
# half of Lc86Parser.cpp, the host decoder for the Tinker-Beetle V1's logged
# raw frames (tools/raw_replay, tinkerrocket-sim). Both sources are IDF-free.
# Moved from test_lc86_parser when the V1 and its LC86G flight driver were
# retired.
add_executable(test_gnss_wire_rtcm test_gnss_wire_rtcm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Lc86Parser.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
)
target_include_directories(test_gnss_wire_rtcm PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_gnss_wire_rtcm GTest::gtest_main)
gtest_discover_tests(test_gnss_wire_rtcm)

# ---------- test_sbf_parser / test_mosaic_link ----------
# The protocol half of the V9's Septentrio mosaic-G5 driver
# (TR_GNSSReceiverMosaic_Serial): SbfParser.cpp splits the receiver's stream
# into CRC-checked SBF blocks, command-reply lines and prompts and decodes the
# blocks the driver reads (PVTGeodetic -> GNSSData on the u-blox driver's
# scale); MosaicLink.cpp finds and sets up the receiver whatever state it is
# in (booting, factory baud, already saved, reset in flight) against a
# scripted receiver; PpsPairer.h pairs 1PPS edges with GPS seconds. All three
# are IDF-free; the UART and interrupt glue is not compiled here.
add_executable(test_sbf_parser test_sbf_parser.cpp
    ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial/SbfParser.cpp
)
target_include_directories(test_sbf_parser PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_sbf_parser GTest::gtest_main)
gtest_discover_tests(test_sbf_parser)

add_executable(test_mosaic_link test_mosaic_link.cpp
    ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial/MosaicLink.cpp
)
target_include_directories(test_mosaic_link PRIVATE
    ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial
)
target_link_libraries(test_mosaic_link GTest::gtest_main)
gtest_discover_tests(test_mosaic_link)

# ---------- test_gnss_detect ----------
# The V9 image finds its receiver at boot (TR_Sensor_Collector/gnss_detect.cpp,
# TR_GNSS_DRIVER_AUTO): the u-blox SAM-M10Q or the mosaic-G5 on J1, each in
# the state a boot finds it in (set up or factory, booting, absent), against a
# serial line simulated bit by bit, so a receiver heard at the wrong baud
# gives what a real UART gives. The mosaic's stream is recorded
# (fixtures/gnss_detect_sbf.h). Also the order of things at boot (BringUp),
# the receiver's name in the FC's identity push (BoardIdentity.h) and the IMU
# limit it sets (RocketComputerTypes.h imuRateMaxForGnss).
add_executable(test_gnss_detect test_gnss_detect.cpp
    ${LIB_DIR}/TR_Sensor_Collector/gnss_detect.cpp
    ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial/SbfParser.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrRtcm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqBinary.cpp
)
target_include_directories(test_gnss_detect PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Collector
    ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_gnss_detect GTest::gtest_main)
gtest_discover_tests(test_gnss_detect)

# ---------- test_sdr_rtcm ----------
# The gnss-sdr-dev board's RTCM3 stream on the V9 and V10 flight computer
# (TR_GNSSReceiverSdr_Serial/SdrRtcm.cpp): its frames pulled out of the byte
# stream in any slicing, a lost or corrupted byte costing only its own frame,
# and the fields of TinkerRocket's message 4001 the FC reads, on the board's
# own recorded stream (fixtures/sdr_rtcm_stream.h).
add_executable(test_sdr_rtcm test_sdr_rtcm.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrRtcm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
)
target_include_directories(test_sdr_rtcm PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
)
target_link_libraries(test_sdr_rtcm GTest::gtest_main)
gtest_discover_tests(test_sdr_rtcm)

# ---------- test_sdr_raw_epoch ----------
# The gnss-sdr-dev board's epochs as the raw-GNSS filter takes them
# (TR_GNSSReceiverSdr_Serial/SdrRawEpoch.h): made whole by their 4001, the
# board's clock steps put back into every range, its marks obeyed, the fused
# grid, a lost or lone record; on the board's recorded stream. And the L5
# band's cells: after every L1-band one, with a C/N0 and a lock time alone.
add_executable(test_sdr_raw_epoch test_sdr_raw_epoch.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrRtcm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
)
target_include_directories(test_sdr_raw_epoch PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_link_libraries(test_sdr_raw_epoch GTest::gtest_main)
gtest_discover_tests(test_sdr_raw_epoch)

# ---------- test_sdr_raw_feed ----------
# The gnss-sdr-dev board's stream as the V10's SDR raw-nav image hands it to
# the raw-GNSS filter, on its driver's path (SdrRawEpoch.h's Doppler means,
# SdrRawFeed.h's clock-line sample, placement and the fix as GNSSData): the
# means' rules, the recorded epochs averaged, a 20 s stream re-timed from them
# placed by the line its records build, a late record left off the line.
add_executable(test_sdr_raw_feed test_sdr_raw_feed.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrRtcm.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrAid.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/GnssTimeSync.cpp
)
set_source_files_properties(${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrAid.cpp PROPERTIES COMPILE_OPTIONS -ffp-contract=off)
target_include_directories(test_sdr_raw_feed PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_sdr_raw_feed GTest::gtest_main)
gtest_discover_tests(test_sdr_raw_feed)

# ---------- test_sdr_nav_start_policy ----------
# The V10's gnss-sdr-dev image's start without the board and a late board's
# take-over (flight_computer/main/sdr_nav_start_policy.h, pure).
add_executable(test_sdr_nav_start_policy test_sdr_nav_start_policy.cpp)
target_include_directories(test_sdr_nav_start_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_sdr_nav_start_policy GTest::gtest_main)
gtest_discover_tests(test_sdr_nav_start_policy)

# ---------- test_raw_nav_choice ----------
# Which navigation filter the one V9/V10 image (TR_GNSS_AUTO_RAW) flies at
# boot (flight_computer/main/raw_nav_auto.h rawNavChoice, pure), and that its
# gates are nothing in every other image.
add_executable(test_raw_nav_choice test_raw_nav_choice.cpp)
target_include_directories(test_raw_nav_choice PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_raw_nav_choice GTest::gtest_main)
gtest_discover_tests(test_raw_nav_choice)

# ---------- test_beetle_v2_raw_floor ----------
# #1772: the Beetle V2's raw-GNSS filter start check (config.h with TR_BOARD_M2
# and TR_GNSS_DRIVER_PX1105R; raw_nav_policy.h roomForFlightTask): room for the
# flight task's stack beside the filter's, not the ESP32-P4's 56 KB floor.
add_executable(test_beetle_v2_raw_floor test_beetle_v2_raw_floor.cpp)
target_include_directories(test_beetle_v2_raw_floor PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_compile_definitions(test_beetle_v2_raw_floor PRIVATE TR_BOARD_M2=1 TR_GNSS_DRIVER_PX1105R=1)
target_link_libraries(test_beetle_v2_raw_floor GTest::gtest_main)
gtest_discover_tests(test_beetle_v2_raw_floor)

# ---------- test_sensor_bringup_retry ----------
# #1773: a sensor's bounded bring-up (TR_Sensor_Collector/sensor_bringup_retry.h):
# the MMC5983MA tried three times in about 2 s, then given up, where it used to
# retry forever inside setup_fc.
add_executable(test_sensor_bringup_retry test_sensor_bringup_retry.cpp)
target_include_directories(test_sensor_bringup_retry PRIVATE ${LIB_DIR}/TR_Sensor_Collector)
target_link_libraries(test_sensor_bringup_retry GTest::gtest_main)
gtest_discover_tests(test_sensor_bringup_retry)

# ---------- test_sensor_core_prio (#1798) ----------
# The sensor core's task priorities: the raw filter's epoch builder above the
# idle task and below the filter, every other task in its old order.
add_executable(test_sensor_core_prio test_sensor_core_prio.cpp)
target_include_directories(test_sensor_core_prio PRIVATE ${LIB_DIR}/TR_Sensor_Collector)
target_link_libraries(test_sensor_core_prio GTest::gtest_main)
gtest_discover_tests(test_sensor_core_prio)

# ---------- test_sdr_board_config ----------
# The V10's SDR raw-nav image's switches (config.h with TR_BOARD_V10 and
# TR_GNSS_DRIVER_SDR, as its CMake sets them) and the receiver profile it flies
# (ReceiverProfileApply.h applySdrFlightProfile, the Doppler means' lag).
add_executable(test_sdr_board_config test_sdr_board_config.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssMeasStage.cpp
    ${LIB_DIR}/TR_RawGnssShadow/PadSurvey.cpp
    ${LIB_DIR}/TR_RawGnssShadow/SatJumpCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/FixCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/EphemerisFrames.cpp
    ${LIB_DIR}/TR_RawGnssShadow/HeadingFit.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/eph.c
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
    ${LIB_DIR}/TR_GNSSRaw/EphemerisStore.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilder.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilderLite.cpp
)
target_include_directories(test_sdr_board_config PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/../projects/flight_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_compile_definitions(test_sdr_board_config PRIVATE TR_BOARD_V10=1 TR_MAG_DRIVER_QMC5883P=1
    TR_GNSS_DRIVER_SDR=1 TR_EPH_CAPACITY=128)
target_link_libraries(test_sdr_board_config GTest::gtest_main)
gtest_discover_tests(test_sdr_board_config TEST_PREFIX "V10_SDR.")

# The same image's link budget: the board's stream, its fixes as GNSSData and
# the raw-GNSS filter's records (test_i2s_link_budget.cpp under
# TR_GNSS_DRIVER_SDR).
add_executable(test_i2s_link_budget_V10_SDR test_i2s_link_budget.cpp)
target_include_directories(test_i2s_link_budget_V10_SDR PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_compile_definitions(test_i2s_link_budget_V10_SDR PRIVATE TR_BOARD_V10=1 TR_MAG_DRIVER_QMC5883P=1
    TR_GNSS_DRIVER_SDR=1)
target_link_libraries(test_i2s_link_budget_V10_SDR GTest::gtest_main)
gtest_discover_tests(test_i2s_link_budget_V10_SDR TEST_PREFIX "V10_SDR.")

# ---------- test_gnss_log_policy ----------
# The GNSS log setting (BLE cmd 79): the IMU limit each value gives
# (RocketComputerTypes.h imuRateMaxForGnss) and the REDUCED log's SBF cut
# (TR_RocketComputerTypes/gnss_log_policy.h), on made-up streams and on a
# recorded mosaic-G5 epoch (fixtures/gnss_detect_sbf.h).
add_executable(test_gnss_log_policy test_gnss_log_policy.cpp)
target_include_directories(test_gnss_log_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_gnss_log_policy GTest::gtest_main)
gtest_discover_tests(test_gnss_log_policy)

# ---------- test_gnss_raw ----------
# Host test for TR_GNSSRaw, what a raw-measurement (tightly coupled) GNSS/INS
# filter needs beside the receiver's measurements: the LC86G's RTCM broadcast
# ephemeris (1019 GPS, 1046 Galileo, 1042 BeiDou) decoded, satellites placed and
# clocked by the GNSS receiver's own eph.c, and its Klobuchar and Saastamoinen
# corrections. Reference values come from the bench prototype that scored the
# filter (fixtures/gnss_raw_golden.h, generated from frames the Beetle's LC86G
# sent on the COCOM rig).
add_executable(test_gnss_raw test_gnss_raw.cpp
    ${LIB_DIR}/TR_GNSSRaw/eph.c
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
    ${LIB_DIR}/TR_GNSSRaw/EphemerisStore.cpp
)
target_include_directories(test_gnss_raw PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_link_libraries(test_gnss_raw GTest::gtest_main)
gtest_discover_tests(test_gnss_raw)

# ---------- test_l5_code_bias ----------
# L5CodeBias.h: the receiver's delay between its bands, measured from an
# epoch's satellites with both codes and taken out of the L5-band codes a
# filter fuses as their own (ReceiverProfile.h enableL5Ranges).
add_executable(test_l5_code_bias test_l5_code_bias.cpp)
target_include_directories(test_l5_code_bias PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_link_libraries(test_l5_code_bias GTest::gtest_main)
gtest_discover_tests(test_l5_code_bias)

# ---------- test_raw_gnss_meas ----------
# The raw-GNSS measurement builder (#1600): two MSM7 epochs the Beetle's LC86G
# sent on the COCOM rig, through the flight code's own parser (Lc86Parser),
# Lc86RawEpoch.h and TR_GNSSRaw's RawMeasBuilder, against the corrected
# measurements the bench prototype's filter took (fixtures/raw_meas_golden.h).
add_executable(test_raw_gnss_meas test_raw_gnss_meas.cpp
    ${LIB_DIR}/TR_GNSSRaw/eph.c
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
    ${LIB_DIR}/TR_GNSSRaw/EphemerisStore.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilder.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilderLite.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Lc86Parser.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
)
target_include_directories(test_raw_gnss_meas PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_raw_gnss_meas GTest::gtest_main)
gtest_discover_tests(test_raw_gnss_meas)

# ---------- test_raw_gnss_ekf ----------
# TR_RawGnssEKF, the tightly coupled GNSS/INS filter (#1600), on a synthetic
# sky: convergence from a wrong start, the clock and system offsets from the
# first epoch, clock steps, a bad satellite refused then let back in, an epoch
# applied late at its own time, a Doppler that lags its tag, float against
# double. Its parity with the bench prototype is checked through the
# tinkerrocket_sim bindings (gnss repo sim/tc_ekf_cocom.py, mode ins-cpp).
add_executable(test_raw_gnss_ekf test_raw_gnss_ekf.cpp
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
)
target_include_directories(test_raw_gnss_ekf PRIVATE
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_RawGnssEKF
)
target_link_libraries(test_raw_gnss_ekf GTest::gtest_main)
gtest_discover_tests(test_raw_gnss_ekf)

# ---------- test_raw_gnss_windup ----------
# The carrier wind-up (TR_RawGnssEKF/RawGnssWindup.h) and the covariance's
# exact attitude transition (RawGnssEKFParams::att_exact), the windup study
# (2026-10-18): the model's sign against the spin rig, Wu's rate form, the
# two-band and one-band roll rates, the gyro's history, the monitor; a fast
# roll the first-order transition stretches into the tilt's variance and the
# exact one only turns. The shadow's correction end to end is
# test_raw_gnss_shadow's.
add_executable(test_raw_gnss_windup test_raw_gnss_windup.cpp
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
)
target_include_directories(test_raw_gnss_windup PRIVATE
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_RawGnssEKF
)
target_link_libraries(test_raw_gnss_windup GTest::gtest_main)
gtest_discover_tests(test_raw_gnss_windup)

# ---------- test_raw_gnss_carrier ----------
# TR_RawGnssEKF's carrier range rate (#1600): a synthetic sky with exact
# carrier phases beside its pseudoranges and Dopplers, a receiver clock with
# white FM and a common wind-up. Observe never moves the state; fusing beats
# the Doppler alone; the screen's half-cycle steps; under four rates; a
# missed epoch; a correction between epochs; float against double; the
# attitude gate.
add_executable(test_raw_gnss_carrier test_raw_gnss_carrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
)
target_include_directories(test_raw_gnss_carrier PRIVATE
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_RawGnssEKF
)
target_link_libraries(test_raw_gnss_carrier GTest::gtest_main)
gtest_discover_tests(test_raw_gnss_carrier)

# ---------- test_raw_gnss_share_los ----------
# TR_RawGnssEKF's shared epoch geometry (RawGnssEKFParams share_los, rr_float):
# off by default and in every profile; the units before any update give the
# same bits shared or not; an epoch worked in slices stays within micrometres
# of the unshared filter and uses the same measurements; the ranges follow the
# receiver and are taken again past the limit, for another epoch or another
# measurement; the frame kept; the boost screen's copy; the Doppler in float.
add_executable(test_raw_gnss_share_los test_raw_gnss_share_los.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssMeasStage.cpp
    ${LIB_DIR}/TR_RawGnssShadow/PadSurvey.cpp
    ${LIB_DIR}/TR_RawGnssShadow/SatJumpCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/FixCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/EphemerisFrames.cpp
    ${LIB_DIR}/TR_RawGnssShadow/HeadingFit.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/eph.c
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
    ${LIB_DIR}/TR_GNSSRaw/EphemerisStore.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilder.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilderLite.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasCarrier.cpp
)
target_include_directories(test_raw_gnss_share_los PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_raw_gnss_share_los GTest::gtest_main)
gtest_discover_tests(test_raw_gnss_share_los)

# ---------- test_raw_gnss_shadow ----------
# The raw-GNSS shadow filter's flight-computer side (#1600 phase 4): the
# core-1 -> core-0 handoffs (ShadowLink.h: a lock-free ring and a seqlock,
# stressed across two threads) and RawGnssShadow -- start and stop, raw epochs
# held to their own time and applied with their age, the pad resync, the
# 10 Hz RAW_GNSS_EKF_MSG record -- and the Beetle's own RTCM from the flight
# parser into a running shadow filter (fixtures/raw_meas_golden.h).
add_executable(test_raw_gnss_shadow test_raw_gnss_shadow.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssMeasStage.cpp
    ${LIB_DIR}/TR_RawGnssShadow/PadSurvey.cpp
    ${LIB_DIR}/TR_RawGnssShadow/SatJumpCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/FixCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/EphemerisFrames.cpp
    ${LIB_DIR}/TR_RawGnssShadow/HeadingFit.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/eph.c
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
    ${LIB_DIR}/TR_GNSSRaw/EphemerisStore.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilder.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilderLite.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Lc86Parser.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
)
target_include_directories(test_raw_gnss_shadow PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_raw_gnss_shadow GTest::gtest_main)
gtest_discover_tests(test_raw_gnss_shadow)

# ---------- test_roll_through ----------
# The roll through a railed gyro (TR_RawGnssShadow/RollThrough.h): the raw
# filter's roll-through mode and its roll measurements (the magnetometer's
# angle, the centripetal rate, the two-band carrier turn counter), the
# centripetal's fit, the counter and the geometry-free carrier's track, and
# the shadow flying a synthetic spin through the rail against the full hold.
add_executable(test_roll_through test_roll_through.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssMeasStage.cpp
    ${LIB_DIR}/TR_RawGnssShadow/PadSurvey.cpp
    ${LIB_DIR}/TR_RawGnssShadow/SatJumpCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/FixCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/EphemerisFrames.cpp
    ${LIB_DIR}/TR_RawGnssShadow/HeadingFit.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/eph.c
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
    ${LIB_DIR}/TR_GNSSRaw/EphemerisStore.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilder.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilderLite.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Lc86Parser.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
)
target_include_directories(test_roll_through PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_roll_through GTest::gtest_main)
gtest_discover_tests(test_roll_through)

# ---------- test_receiver_profile ----------
# The receiver profiles (#1600): TR_GNSSRaw/ReceiverProfile.h, and
# TR_RawGnssShadow/ReceiverProfileApply.h putting one into the builder's, the
# EKF's and the shadow's configs. The LC86G's is exactly what the filter flew
# with before profiles, and the configs' own defaults; the other receivers'
# are its numbers marked UNMEASURED; the carrier phase's sigma by C/N0.
add_executable(test_receiver_profile test_receiver_profile.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.cpp
    ${LIB_DIR}/TR_RawGnssShadow/RawGnssMeasStage.cpp
    ${LIB_DIR}/TR_RawGnssShadow/PadSurvey.cpp
    ${LIB_DIR}/TR_RawGnssShadow/SatJumpCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/FixCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/EphemerisFrames.cpp
    ${LIB_DIR}/TR_RawGnssShadow/HeadingFit.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/eph.c
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
    ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
    ${LIB_DIR}/TR_GNSSRaw/EphemerisStore.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilder.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilderLite.cpp
)
target_include_directories(test_receiver_profile PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_receiver_profile GTest::gtest_main)
gtest_discover_tests(test_receiver_profile)

# ---------- test_raw_nav_adapter ----------
# GpsInsEKF's face on the raw-GNSS filter's state (#1600): the Beetle's
# navigation filter as main.cpp reads it -- the start before it runs, heights
# turned from the ellipsoid to the geoid, the state brought forward to the
# latest IMU tick (against TR_RawGnssEKF's own propagation, #1626 K2),
# staleness, the snapshot a reboot restores, and the magnetometer it hands the
# raw filter.
add_executable(test_raw_nav_adapter test_raw_nav_adapter.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
)
target_include_directories(test_raw_nav_adapter PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GpsInsEKF
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
)
target_link_libraries(test_raw_nav_adapter GTest::gtest_main)
gtest_discover_tests(test_raw_nav_adapter)

# ---------- test_pad_survey ----------
# gnss_raw::PadSurvey (#1600 phase 5): each satellite's pseudorange against
# the pad's known position -- the backup ionosphere -- through a wandering
# receiver clock, relocks, a late riser, a refused residual and the pad
# moving, and correct() in flight.
add_executable(test_pad_survey test_pad_survey.cpp
    ${LIB_DIR}/TR_RawGnssShadow/PadSurvey.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
)
target_include_directories(test_pad_survey PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_link_libraries(test_pad_survey GTest::gtest_main)
gtest_discover_tests(test_pad_survey)

# ---------- test_gnss_sat_from_raw ----------
# The per-satellite record from a raw epoch (flight_computer/main/
# gnss_sat_from_raw.h: the PX1105R, the mosaic-G5 and the gnss-sdr-dev board,
# for the app's GNSS page) and the record as the out computer forwards it
# behind 0xD3 (RocketComputerTypes.h gnssSatForApp).
add_executable(test_gnss_sat_from_raw test_gnss_sat_from_raw.cpp)
target_include_directories(test_gnss_sat_from_raw PRIVATE
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/../projects/flight_computer/main   # gnss_sat_from_raw.h only
)
target_link_libraries(test_gnss_sat_from_raw GTest::gtest_main)
gtest_discover_tests(test_gnss_sat_from_raw)

# ---------- test_pad_average ----------
# #1783: the pad average the survey measures against
# (flight_computer/main/pad_average.h): a sim's reset opens a sim's freeze
# again with its fixes kept, and restarts a real flight's, a restored flight's
# or a rig replay's; and the average, its scatter and its span.
add_executable(test_pad_average test_pad_average.cpp)
target_include_directories(test_pad_average PRIVATE
    ${LIB_DIR}/../projects/flight_computer/main   # pad_average.h only
)
target_link_libraries(test_pad_average GTest::gtest_main)
gtest_discover_tests(test_pad_average)

# ---------- test_iono_offer_policy ----------
# The broadcast ionosphere on its own (BLE 84 -> IONO_SET_PENDING): stored on
# the ground, and only when newer than the set the flight computer holds
# (flight_computer/main/iono_offer_policy.h).
add_executable(test_iono_offer_policy test_iono_offer_policy.cpp)
target_include_directories(test_iono_offer_policy PRIVATE
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main   # iono_offer_policy.h only
)
target_link_libraries(test_iono_offer_policy GTest::gtest_main)
gtest_discover_tests(test_iono_offer_policy)

# ---------- test_pad_datum_floor ----------
# #834 item 4: when the pad datum may back the GNSS main-deploy backstop
# (flight_computer/main/pad_datum_floor.h, config.h's floor as the V10 board's
# GNSS-board image builds it): 300 fixes on every receiver, or 30 spanning
# 30 s from one whose fix comes once a second, the GNSS board, whose 2-minute
# datum holds about 121 and never armed it; and the snapshot byte that keeps
# the backstop's own height datum (the receiver's) across a reboot.
add_executable(test_pad_datum_floor test_pad_datum_floor.cpp)
target_include_directories(test_pad_datum_floor PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_compile_definitions(test_pad_datum_floor PRIVATE TR_BOARD_V10=1 TR_MAG_DRIVER_QMC5883P=1
    TR_GNSS_DRIVER_SDR=1 TR_EPH_CAPACITY=128)
target_link_libraries(test_pad_datum_floor GTest::gtest_main)
gtest_discover_tests(test_pad_datum_floor)

# ---------- test_gnss_geoid_policy ----------
# #1790: the geoid separation each receiver's fix heights take
# (TR_RocketComputerTypes/gnss_geoid_policy.h: the mosaic-G5's own, a known 0
# for the PX1105R and the gnss-sdr-dev board, none for the others), and the
# pad average it lets fill (flight_computer/main/pad_average.h addFix).
add_executable(test_gnss_geoid_policy test_gnss_geoid_policy.cpp)
target_include_directories(test_gnss_geoid_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main   # pad_average.h only
)
target_link_libraries(test_gnss_geoid_policy GTest::gtest_main)
gtest_discover_tests(test_gnss_geoid_policy)

# ---------- test_pad_datum_iono_policy ----------
# The raw-GNSS filter's height above the pad gets a height datum of its own
# when its ionosphere (its source, or its model chosen anew) changes on the pad
# and the change holds, started over once more after the filter has followed
# it (flight_computer/main/pad_datum_iono_policy.h); the pad datum, modelled
# beside it, untouched; the cases #1790's review named.
add_executable(test_pad_datum_iono_policy test_pad_datum_iono_policy.cpp)
target_include_directories(test_pad_datum_iono_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes              # PAD_IONO_*
    ${LIB_DIR}/../projects/flight_computer/main   # pad_datum_iono_policy.h
)
target_link_libraries(test_pad_datum_iono_policy GTest::gtest_main)
gtest_discover_tests(test_pad_datum_iono_policy)

# ---------- test_heading_fit ----------
# gnss_raw::HeadingFit: the heading from thrust against GNSS velocity, as a
# batch fit on the raw Doppler -- any seed heading and the lateral biases from
# a boosted, leaning body, silence on a vertical flight, the robust cut, close
# epochs' shared weight, the fast profile against the prototype's full grid
# and its second valley -- and the Doppler velocity that feeds it.
add_executable(test_heading_fit test_heading_fit.cpp
    ${LIB_DIR}/TR_RawGnssShadow/HeadingFit.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
)
target_include_directories(test_heading_fit PRIVATE
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_link_libraries(test_heading_fit GTest::gtest_main)
gtest_discover_tests(test_heading_fit)

# ---------- bench_heading_fit (not a test) ----------
# The heading fit's bench (HeadingFitBench.h) on the host: what the flight
# computer prints at boot with -DTR_HEADING_FIT_BENCH=1. Built, never run by ctest.
add_executable(bench_heading_fit bench_heading_fit.cpp
    ${LIB_DIR}/TR_RawGnssShadow/HeadingFit.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
)
target_include_directories(bench_heading_fit PRIVATE
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)

# ---------- test_gnss_checks ----------
# The physics checks on the GNSS (#1508): the raw filter's IMU-only motion
# between two times, each satellite's pseudorange against the IMU epoch to
# epoch (SatJumpCheck), and the receiver's fix against the IMU (FixCheck).
add_executable(test_gnss_checks test_gnss_checks.cpp
    ${LIB_DIR}/TR_RawGnssShadow/SatJumpCheck.cpp
    ${LIB_DIR}/TR_RawGnssShadow/FixCheck.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
    ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp
    ${LIB_DIR}/TR_GNSSRaw/atmo.c
)
target_include_directories(test_gnss_checks PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIB_DIR}/TR_RawGnssShadow
    ${LIB_DIR}/TR_RawGnssEKF
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_link_libraries(test_gnss_checks GTest::gtest_main)
gtest_discover_tests(test_gnss_checks)

# ---------- test_sim_replay ----------
# The rig replay (#1600): the flight a TR_SIM_REPLAY build carries, as
# tools/sim_replay_blob.py writes it (fixtures/sim_replay_tiny.bin, kept in
# step by tests/unit/test_sim_replay_blob.py), and its clock from the
# receiver's fixes.
add_executable(test_sim_replay test_sim_replay.cpp
    ${LIB_DIR}/TR_Sensor_Collector_Sim/SimReplay.cpp
)
target_include_directories(test_sim_replay PRIVATE
    ${LIB_DIR}/TR_Sensor_Collector_Sim
)
target_compile_definitions(test_sim_replay PRIVATE
    TR_SIM_REPLAY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/sim_replay_tiny.bin"
)
target_link_libraries(test_sim_replay GTest::gtest_main)
gtest_discover_tests(test_sim_replay)

# ---------- test_sim_replay_sdr ----------
# The rig replay's clock from the gnss-sdr-dev board's clock line (#1600 on the
# V10's auto image): the records the flight loop drains, each its own instant
# in GPS time, follow the pad and freeze the clock as the LC86G's fixes do.
add_executable(test_sim_replay_sdr test_sim_replay_sdr.cpp
    ${LIB_DIR}/TR_Sensor_Collector_Sim/SimReplay.cpp
)
target_include_directories(test_sim_replay_sdr PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_Sensor_Collector_Sim
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_sim_replay_sdr GTest::gtest_main)
gtest_discover_tests(test_sim_replay_sdr)

# ---------- test_level_gate ----------
# When the raw-GNSS shadow may level on its accelerometer in flight (#1600):
# once its velocity has held steady from epoch to epoch and the specific force
# is g's size -- the rig replay's drogue opening, descent and main opening.
add_executable(test_level_gate test_level_gate.cpp)
target_include_directories(test_level_gate PRIVATE
    ${LIB_DIR}/TR_RawGnssShadow
)
target_link_libraries(test_level_gate GTest::gtest_main)
gtest_discover_tests(test_level_gate)

# ---------- test_gnss_time_sync ----------
# lc86::GnssTimeSync, the MCU clock against GPS time from the receiver's
# sentence stamps alone (no 1PPS on the Beetle M1; #1600): a simulated LC86G
# and a simulated 27 ms GNSS poll that backdates each sentence by the bytes
# behind it, as the driver does, against a crystal 30 ppm off.
add_executable(test_gnss_time_sync test_gnss_time_sync.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/GnssTimeSync.cpp
)
target_include_directories(test_gnss_time_sync PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_gnss_time_sync GTest::gtest_main)
gtest_discover_tests(test_gnss_time_sync)

# ---------- test_sdr_aid ----------
# TinkerRocket's message 4002, the flight computer to the gnss-sdr-dev board
# (TR_GNSSReceiverSdr_Serial/SdrAid.cpp): the golden frames the board's own
# tests pin too, the stamp, the P1 bench script and the schedule that paces
# it, the aiding block the board appends to its 4001 epoch and the frames it
# says it took, and the bench's stamps from the board's epochs through
# GnssTimeSync, and the flight image's phase (flight_computer/main/
# sdr_phase_policy.h, pure): its map, the IMU's ignition cue, its keeping of
# the board's line and its gating on it, and its pacing; and the attitude and
# the rests it sends beside the phase (sdr_aid_policy.h, pure). SdrAid.cpp is
# built as the firmware builds it, with no fused multiply-add, so its bytes
# are the reference codec's on any host.
add_executable(test_sdr_aid test_sdr_aid.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrAid.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrRtcm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/GnssTimeSync.cpp
)
set_source_files_properties(${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrAid.cpp PROPERTIES COMPILE_OPTIONS -ffp-contract=off)
target_include_directories(test_sdr_aid PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_sdr_aid GTest::gtest_main)
gtest_discover_tests(test_sdr_aid)

# ---------- test_sdr_align ----------
# The gnss-sdr-dev board IMU's mounting between the apps and the board: its
# 4001 sub-type 5 report (SdrRtcm.cpp decodeTrAlign) and the 4002 sub-type 6
# command (SdrAid.cpp), against the alignment protocol's golden frames, and
# the relay between them (flight_computer/main/sdr_align_policy.h, pure): the
# command until the board echoes it, its own board id, the status the apps
# get in this IMU's frame.
add_executable(test_sdr_align test_sdr_align.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrAid.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrRtcm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/GnssTimeSync.cpp
)
target_include_directories(test_sdr_align PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_sdr_align GTest::gtest_main)
gtest_discover_tests(test_sdr_align)

# ---------- test_sdr_imu_status ----------
# Whether the gnss-sdr-dev board's own IMU aids its loops, for the apps' health
# dot (flight_computer/main/sdr_imu_status_policy.h, pure): from each epoch's
# aiding block (SdrAid.cpp decodeEpochAid) and the mounting report.
add_executable(test_sdr_imu_status test_sdr_imu_status.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrAid.cpp
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrRtcm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/GnssTimeSync.cpp
)
target_include_directories(test_sdr_imu_status PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverSdr_Serial
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main
)
target_link_libraries(test_sdr_imu_status GTest::gtest_main)
gtest_discover_tests(test_sdr_imu_status)

# ---------- wire fixture corpus (docs/plans/android-port.md §2.1) ----------
# Golden-vector generation from the REAL packed structs: wire_fixture_gen
# writes tests_cpp/fixtures/wire/ (committed), test_wire_fixture_freshness
# fails CI whenever the committed bytes drift from what the current header
# would generate.  The Swift and Kotlin golden walks consume the same files.
set(WIRE_FIXTURES_SRCS
    wire_fixtures_lib.cpp
    # #850: the base-station log golden is packed with the REAL LoRa packers,
    # so the Python/Kotlin/Swift readers test against firmware-produced bytes
    # rather than against each other's idea of the layout.
    ${LIB_DIR}/TR_Sensor_Data_Converter/TR_Sensor_Data_Converter.cpp
    ${LIB_DIR}/CRC/CRC16.cpp
    ${LIB_DIR}/CRC/CRC.cpp
    ${LIB_DIR}/CRC/CrcFastReverse.cpp
    ${LIB_DIR}/CRC/CRC8.cpp
    ${LIB_DIR}/CRC/CRC12.cpp
    ${LIB_DIR}/CRC/CRC32.cpp
    ${LIB_DIR}/CRC/CRC64.cpp
    ${LIB_DIR}/CRC/FastCRC32.cpp
)
set(WIRE_FIXTURES_INCLUDES
    ${SHIM_DIR}   # Must come first so Arduino.h resolves to our shim
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_Sensor_Data_Converter
    ${LIB_DIR}/CRC
)

add_executable(wire_fixture_gen wire_fixture_gen_main.cpp ${WIRE_FIXTURES_SRCS})
target_include_directories(wire_fixture_gen PRIVATE ${WIRE_FIXTURES_INCLUDES})
target_compile_definitions(wire_fixture_gen PRIVATE
    TR_WIRE_FIXTURES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/wire"
)

# Convenience: cmake --build <build> --target regen-wire-fixtures
add_custom_target(regen-wire-fixtures
    COMMAND wire_fixture_gen
    DEPENDS wire_fixture_gen
    COMMENT "Regenerating tests_cpp/fixtures/wire/ from RocketComputerTypes.h"
)

add_executable(test_wire_fixture_freshness
    test_wire_fixture_freshness.cpp ${WIRE_FIXTURES_SRCS})
target_include_directories(test_wire_fixture_freshness PRIVATE ${WIRE_FIXTURES_INCLUDES})
target_compile_definitions(test_wire_fixture_freshness PRIVATE
    TR_WIRE_FIXTURES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/wire"
)
target_link_libraries(test_wire_fixture_freshness GTest::gtest_main)
gtest_discover_tests(test_wire_fixture_freshness)

# ---------- test_main_deploy_gate (#834 item 4) ----------
# Source-of-truth gate for the ALTITUDE_ON_DESCENT main-deploy trigger: refuses
# a free-running (dead-baro) altitude estimate, catches a stuck static port via
# a GNSS Doppler cross-check, and backstops both with a late-biased GNSS AGL
# comparison. Pure header in the shared TR_KinematicChecks component (the FC
# uses it).
add_executable(test_main_deploy_gate test_main_deploy_gate.cpp)
target_include_directories(test_main_deploy_gate PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/components/TR_KinematicChecks
)
target_link_libraries(test_main_deploy_gate GTest::gtest_main)
gtest_discover_tests(test_main_deploy_gate)

# ---------- test_pyro_config_gate (#1775) ----------
# The pyro channel config's acceptance check, shared by the FC (apply, boot
# load, pad health bits) and the OC (command 34, boot load). Pure header in
# TR_RocketComputerTypes; the deploy gate shows what the refused altitudes do.
add_executable(test_pyro_config_gate test_pyro_config_gate.cpp)
target_include_directories(test_pyro_config_gate PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_KinematicChecks
)
target_link_libraries(test_pyro_config_gate GTest::gtest_main)
gtest_discover_tests(test_pyro_config_gate)

# ---------- test_pyro_ascent_policy (staging / air start) ----------
# When an ascent pyro channel (time after launch or after burnout) fires: its
# delay, before apogee, never on a restored flight, the latched tilt lockout
# and the hard height and climb floors; and the config check for those modes.
# Pure headers in TR_RocketComputerTypes.
add_executable(test_pyro_ascent_policy test_pyro_ascent_policy.cpp)
target_include_directories(test_pyro_ascent_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_pyro_ascent_policy GTest::gtest_main)
gtest_discover_tests(test_pyro_ascent_policy)

# ---------- test_gnss_ascent_gate (owner's rule 2026-09-26) ----------
# GNSS is held out of the EKF and the apogee vote from launch until, after
# burnout, its altitude has agreed with the barometer (or, when the barometer
# cannot vouch, the EKF's IMU-carried altitude) for a sustained second; a
# barometer flat while GNSS climbs is judged stuck.  Pure header in the shared
# TR_KinematicChecks component.
add_executable(test_gnss_ascent_gate test_gnss_ascent_gate.cpp)
target_include_directories(test_gnss_ascent_gate PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/components/TR_KinematicChecks
)
target_link_libraries(test_gnss_ascent_gate GTest::gtest_main)
gtest_discover_tests(test_gnss_ascent_gate)

# ---------- test_inertial_vertical (owner's design 2026-11-19) ----------
# The IMU's own vertical velocity, height and pitch for the apogee vote's
# accelerometer and gyro voters: pad levelling, a boost through apogee, and
# the ways it gives up (no still pad moment, a gap, a railed gyro).  Pure
# header in the shared TR_KinematicChecks component.
add_executable(test_inertial_vertical test_inertial_vertical.cpp)
target_include_directories(test_inertial_vertical PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/components/TR_KinematicChecks
)
target_link_libraries(test_inertial_vertical GTest::gtest_main)
gtest_discover_tests(test_inertial_vertical)

# ---------- test_ground_ref_freeze (#1108) ----------
# May the barometric ground reference follow the current sample?  Before
# PRELAUNCH the FC re-seeds the datum every pass; this helper holds it while
# the pressure moves at launch rates so the baro-only launch fallback can see
# a climb from READY, and rolls the datum back to the pre-motion pressure.
# Pure header in the shared TR_KinematicChecks component.
add_executable(test_ground_ref_freeze test_ground_ref_freeze.cpp)
target_include_directories(test_ground_ref_freeze PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/components/TR_KinematicChecks
)
target_link_libraries(test_ground_ref_freeze GTest::gtest_main)
gtest_discover_tests(test_ground_ref_freeze)

# ---------- test_recovery_arm_gate (#1176) ----------
# May a flight restored by reboot recovery arm a deployment channel? Default-deny,
# opened only by live this-boot evidence of motion that ground handling cannot
# produce, and refuted by sustained stillness. Every arm is a RATE or an
# acceleration: a reboot cannot establish absolute altitude, because a stale token
# supplies a foreign ground reference. Pure header in the shared TR_KinematicChecks
# component, beside MainDeployGate.
add_executable(test_recovery_arm_gate test_recovery_arm_gate.cpp)
target_include_directories(test_recovery_arm_gate PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/components/TR_KinematicChecks
)
target_link_libraries(test_recovery_arm_gate GTest::gtest_main)
gtest_discover_tests(test_recovery_arm_gate)

# ---------- test_restored_burnout (#1776) ----------
# A flight restored from a snapshot with no burnout (the flight token's
# launch-edge frame, #1717) latches burnout once the recovery arm gate is Open
# and this boot's own sensors show it past thrust, so a section hanging nose-up
# under the drogue reaches the apogee vote. Driven with the real kinematic
# checks, the live burnout detector and the main-deploy gate at 1 kHz.
add_executable(test_restored_burnout test_restored_burnout.cpp
    ${LIB_DIR}/TR_KinematicChecks/TR_KinematicChecks.cpp
)
target_include_directories(test_restored_burnout PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_KinematicChecks
)
target_link_libraries(test_restored_burnout GTest::gtest_main)
gtest_discover_tests(test_restored_burnout)

# ---------- test_restore_clock (#1777) ----------
# A restore in flight rebases the flight's times on this boot's start, so the
# setup before the restore stays in the flight's clock: a time-after-apogee
# channel still owed fires late only by the snapshot's age and the reset, never
# early. Driven with the real recovery arm gate and its apogee hand-over.
add_executable(test_restore_clock test_restore_clock.cpp)
target_include_directories(test_restore_clock PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIB_DIR}/../projects/flight_computer/main
    ${LIB_DIR}/TR_KinematicChecks
)
target_link_libraries(test_restore_clock GTest::gtest_main)
gtest_discover_tests(test_restore_clock)

# ---------- test_modem_config_ack (#835 item 7) ----------
add_executable(test_modem_config_ack test_modem_config_ack.cpp)
target_include_directories(test_modem_config_ack PRIVATE
    ${CMAKE_SOURCE_DIR}/../tinkerrocket-idf/components/TR_RadioLink
    ${CMAKE_SOURCE_DIR}/../tinkerrocket-idf/components/TR_UART_Link)
target_link_libraries(test_modem_config_ack GTest::gtest_main)
gtest_discover_tests(test_modem_config_ack)

# ---------- test_modem_status_watch (#1709) ----------
add_executable(test_modem_status_watch test_modem_status_watch.cpp)
target_include_directories(test_modem_status_watch PRIVATE
    ${CMAKE_SOURCE_DIR}/../tinkerrocket-idf/components/TR_RadioLink
    ${CMAKE_SOURCE_DIR}/../tinkerrocket-idf/components/TR_UART_Link)
target_link_libraries(test_modem_status_watch GTest::gtest_main)
gtest_discover_tests(test_modem_status_watch)

# ---------- test_tx_frame_policy (#1152) ----------
# Which TX_FRAMEs the modem accepts, and which rejections still owe the host a
# credit return. Pure header in TR_UART_Link so the "every accepted seq is
# answered" invariant can be swept without a modem or a UART.
add_executable(test_tx_frame_policy test_tx_frame_policy.cpp)
target_include_directories(test_tx_frame_policy PRIVATE
    ${CMAKE_SOURCE_DIR}/../tinkerrocket-idf/components/TR_UART_Link)
target_link_libraries(test_tx_frame_policy GTest::gtest_main)
gtest_discover_tests(test_tx_frame_policy)

# ---------- test_i2c_slave_recovery_policy (#1151) ----------
# The OC's retry for a slave device it failed to re-create. Header-only policy;
# the IDF-side imperative half stays in out_computer/main.cpp.
add_executable(test_i2c_slave_recovery_policy test_i2c_slave_recovery_policy.cpp)
target_include_directories(test_i2c_slave_recovery_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_i2c_slave_recovery_policy GTest::gtest_main)
gtest_discover_tests(test_i2c_slave_recovery_policy)

# ---------- test_ota_relay_policy (#834 items 6/7) ----------
# Timing for the OC's I2S relay recovery: how often to retry a failed slave-RX
# begin, and when to abandon a relay whose app has stopped pumping. Pure header
# in the out_computer project.
add_executable(test_ota_relay_policy test_ota_relay_policy.cpp)
target_include_directories(test_ota_relay_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_ota_relay_policy GTest::gtest_main)
gtest_discover_tests(test_ota_relay_policy)

# ---------- test_fc_ota_session_policy (#1116) ----------
# The FC's own exit from an OTA image session that nobody ends: the I2S link
# was flipped to slave RX for the image and only an OC-delivered FINISH/ABORT
# flipped it back, so a dropped command (or an OC reboot) left the FC without
# telemetry or EKF until a battery pull. The decision — no accepted image byte
# for 30 s, once the OC has released the clock — is the policy; it includes
# the OC's ota_relay_policy.h to pin that the OC's watchdog fires first.
add_executable(test_fc_ota_session_policy test_fc_ota_session_policy.cpp)
target_include_directories(test_fc_ota_session_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_fc_ota_session_policy GTest::gtest_main)
gtest_discover_tests(test_fc_ota_session_policy)

# ---------- test_fc_rescue_policy ----------
# Rescue mode: an FC whose setup_fc() stalls or crash-loops comes up serving
# only the OTA relay, so the OC can still deliver an image. Which boots count,
# what clears them, the setup watchdog, and the rule that rescue mode is never
# entered while the OC could hand back a flight to resume. Pure header in the
# FC project; includes fc_ota_session_policy.h for the validation-window check.
add_executable(test_fc_rescue_policy test_fc_rescue_policy.cpp)
target_include_directories(test_fc_rescue_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/flight_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_fc_rescue_policy GTest::gtest_main)
gtest_discover_tests(test_fc_rescue_policy)

# ---------- test_cmd_queue_admit_policy (#1116) ----------
# The OC half: the relay queue holds two slots back for OTA_FINISH_CMD /
# OTA_ABORT_CMD, the FC's only way out of image mode, so a queue full of a
# profile sync can no longer drop them. Pure apart from the shared command-id
# constants.
add_executable(test_cmd_queue_admit_policy test_cmd_queue_admit_policy.cpp)
target_include_directories(test_cmd_queue_admit_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_cmd_queue_admit_policy GTest::gtest_main)
gtest_discover_tests(test_cmd_queue_admit_policy)

# ---------- test_wall_clock (#1155 item 3) ----------
# Flight filenames are "phone sync + elapsed"; the day carry used to stop at
# the month boundary and wrap at 256 days. WallClock.h is pure integer
# arithmetic used by the OC.
add_executable(test_wall_clock test_wall_clock.cpp)
target_include_directories(test_wall_clock PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_wall_clock GTest::gtest_main)
gtest_discover_tests(test_wall_clock)

# ---------- test_json_escape (#1155 item 4) ----------
# A unit name with a quote or backslash used to make the config_identity
# readback unparseable on both phones. JsonEscape.h is the escaper the three
# readbacks use and the validator cmd 40 uses.
add_executable(test_json_escape test_json_escape.cpp)
target_include_directories(test_json_escape PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_BLE_To_APP
)
target_link_libraries(test_json_escape GTest::gtest_main)
gtest_discover_tests(test_json_escape)

# ---------- test_telemetry_json_packer (#282 / #283) ----------
# The BLE telemetry frame's fit rules: each field at the width it really prints
# (a number was charged 24 B, which trimmed frames up to ~30 B short of the
# window), never past the window, "tr" when anything was left
# out (1 when Tier 1 lost a field, 2 when only Tiers 2 and 3 did), and the
# Tier 1 floor. TelemetryJsonPacker.h is pure; TR_BLE_To_APP.cpp
# builds the frame with it.
add_executable(test_telemetry_json_packer test_telemetry_json_packer.cpp)
target_include_directories(test_telemetry_json_packer PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_BLE_To_APP
)
target_link_libraries(test_telemetry_json_packer GTest::gtest_main)
gtest_discover_tests(test_telemetry_json_packer)

# ---------- test_lora_dio1_policy (#1155 item 7) ----------
# A packet decoded during a spectrum-scan dwell was booked as a transmit
# completion. The DIO1 owner rule is three lines; the test pins the
# scan-dwell case that mattered.
add_executable(test_lora_dio1_policy test_lora_dio1_policy.cpp)
target_include_directories(test_lora_dio1_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LoRa_Comms
)
target_link_libraries(test_lora_dio1_policy GTest::gtest_main)
gtest_discover_tests(test_lora_dio1_policy)

# ---------- test_lora_slot_follow_policy (three-rocket transmit slots) ----------
# The rocket's half of the base-station-run slots: the (seq, send time) ring
# an uplink 82 names its frame from, the grid it then transmits on (late passes
# step whole periods, never re-anchor; the millis wrap), a repeated adjust being
# a no-op, the release, and beacons only after a SLOW frame while locked.
add_executable(test_lora_slot_follow_policy test_lora_slot_follow_policy.cpp)
target_include_directories(test_lora_slot_follow_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
)
target_link_libraries(test_lora_slot_follow_policy GTest::gtest_main)
gtest_discover_tests(test_lora_slot_follow_policy)

# ---------- test_ina230_cal (#1155 item 17) ----------
# The INA230 CAL narrowed to uint16_t before the clamp, so an out-of-range
# value wrapped into a plausible one. TR_INA230_Cal.h is the arithmetic on its
# own; the driver (I2C) is not compiled here.
add_executable(test_ina230_cal test_ina230_cal.cpp)
target_include_directories(test_ina230_cal PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_INA230
)
target_link_libraries(test_ina230_cal GTest::gtest_main)
gtest_discover_tests(test_ina230_cal)

# ---------- test_board_identity (#773 step 2) ----------
# Board identity that survives a reflash: normalising a revision string,
# comparing a provisioned value against what an image asserts, and the
# FC->OC payload encoding that rides the existing FC_IDENTITY message.
add_executable(test_board_identity test_board_identity.cpp)
target_include_directories(test_board_identity PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_board_identity GTest::gtest_main)
gtest_discover_tests(test_board_identity)

# ---------- test_storage_health_policy (#1235 items 3 and 4) ----------
# The flight-log storage verdict on the pre-launch scorecard. The free-block
# input has to be the flight REGION's count (the whole-die count sat 36 high and
# shifted both trip points), and a V9/V10 PSRAM ring that fell back to the
# 64 KB internal ring has to reach the verdict at all. The older fold-ins
# (#566, #1127, #281, #826) are pinned here for the first time too.
add_executable(test_storage_health_policy test_storage_health_policy.cpp)
target_include_directories(test_storage_health_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_storage_health_policy GTest::gtest_main)
gtest_discover_tests(test_storage_health_policy)

# ---------- test_landed_lockout_policy (#317, #1235 item 5) ----------
# The OC's post-LANDED flight-log lockout. It has to hold through an FC-only
# reset after a real landing (the FC's own lockout is plain RAM) and clear on
# the two departures that genuinely are the FC's sim reset. A bench cannot
# reset one MCU of a two-MCU board on cue; this table can.
add_executable(test_landed_lockout_policy test_landed_lockout_policy.cpp)
target_include_directories(test_landed_lockout_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_landed_lockout_policy GTest::gtest_main)
gtest_discover_tests(test_landed_lockout_policy)

# ---------- test_sim_flag_run (#1774) ----------
# The OC believes NSF_SIM_ACTIVE only once ten frames in a row carry it. The
# real CRC and NonSensorData layout make the issue's frame (flags bit 7 and
# payload byte 6 bit 6 flipped, which the CRC-16 misses), and both OC policies
# that read the flag, arm consent and the landed lockout, are fed the stream
# around it. Pure headers in the OC project.
add_executable(test_sim_flag_run test_sim_flag_run.cpp)
target_include_directories(test_sim_flag_run PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/TR_I2C_Interface
)
target_link_libraries(test_sim_flag_run GTest::gtest_main)
gtest_discover_tests(test_sim_flag_run)

# ---------- test_fc_reboot_display_policy ----------
# What the direct BLE link shows while the FC reboots and the OC stays up: a
# ground state reads as a fresh boot, a flight phase is kept. Another FC-only
# reset a bench cannot stage on cue.
add_executable(test_fc_reboot_display_policy test_fc_reboot_display_policy.cpp)
target_include_directories(test_fc_reboot_display_policy PRIVATE
    ${SHIM_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/out_computer/main
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_fc_reboot_display_policy GTest::gtest_main)
gtest_discover_tests(test_fc_reboot_display_policy)

# ---------- v9raw/*.cmake ----------
# The raw-GNSS filter on the mosaic-G5 V8/V9 (fc/v9-raw-primary): each piece
# registers its own tests in tests_cpp/v9raw/<piece>.cmake, so pieces built at
# the same time never edit this file. Each .cmake uses LIB_DIR and SHIM_DIR as
# the targets above do.
# ---------- test_px1105r_epoch_tag ----------
# #1771: the PX1105R's raw epochs on the FC's clock, each 0xE5 a sample of the
# time sync's line at its frame's first byte (Px1105rRawEpoch.h frameStartUs,
# arrivalUs), through a simulated 921600-baud wire, the real SkyTraq frame
# parser and GnssTimeSync, the signal count dropping and coming back.
add_executable(test_px1105r_epoch_tag test_px1105r_epoch_tag.cpp
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqBinary.cpp
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/GnssTimeSync.cpp
)
target_include_directories(test_px1105r_epoch_tag PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial
    ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_px1105r_epoch_tag GTest::gtest_main)
gtest_discover_tests(test_px1105r_epoch_tag)

# ---------- test_skytraq_binary / test_skytraq_link ----------
# The PX1105R's binary stream (TR_GNSSReceiverPX1105R_Serial/SkyTraqBinary.cpp:
# framing, resync, the 0xE5 / 0xDF / 0xE7 decoders on its own frames,
# fixtures/skytraq_frames.h), its 0xE5 as the raw filter's cells and the
# epoch's GPS instant (Px1105rRawEpoch.h), and its setup against a simulated
# receiver (SkyTraqLink.cpp). With PX1105R_CAPTURE naming the 09-26 open-sky
# capture (.log.gz), its 20 minutes too.
add_executable(test_skytraq_binary test_skytraq_binary.cpp
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqBinary.cpp
)
target_include_directories(test_skytraq_binary PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_link_libraries(test_skytraq_binary GTest::gtest_main)
gtest_discover_tests(test_skytraq_binary)

# ---------- test_gnss_tracking ----------
# What the receiver tracks, fix or no fix (FC_STATUS_MSG v5, the apps' "gt"):
# the PX1105R's channel list summed (SkyTraqBinary.cpp, on two frames from
# flight logs), the word and its rules (RocketComputerTypes.h), and the flight
# computer's choice of source (flight_computer/main/gnss_track_policy.h).
add_executable(test_gnss_tracking test_gnss_tracking.cpp
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqBinary.cpp
)
target_include_directories(test_gnss_tracking PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
    ${LIB_DIR}/TR_RocketComputerTypes
    ${LIB_DIR}/../projects/flight_computer/main   # gnss_track_policy.h only
)
target_link_libraries(test_gnss_tracking GTest::gtest_main)
gtest_discover_tests(test_gnss_tracking)

add_executable(test_skytraq_link test_skytraq_link.cpp
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqBinary.cpp
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqLink.cpp
)
target_include_directories(test_skytraq_link PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial
)
target_link_libraries(test_skytraq_link GTest::gtest_main)
gtest_discover_tests(test_skytraq_link)

file(GLOB V9RAW_CMAKE CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/v9raw/*.cmake)
list(SORT V9RAW_CMAKE)
foreach(_v9raw_cmake IN LISTS V9RAW_CMAKE)
    include(${_v9raw_cmake})
endforeach()

# ---------- test_skytraq_nav ----------
# The PX1105R's navigation-message assembler (TR_GNSSReceiverPX1105R_Serial/
# SkyTraqNav.cpp): 0xE0 GPS LNAV subframes, 0xE6 Galileo I/NAV page pairs
# and 0xE2 BeiDou D1 subframes to gps_eph_t, checked field for field against
# the bench prototype's decode (gnss_raw.py EphStore) of the frames of the
# 09-26 outdoor capture (fixtures/skytraq_nav_frames.h); what is refused (bad
# preamble, GPS cutover, Galileo CRC, BeiDou GEO, short frames, unknown
# week); GPS subframe 4 page 18 to the 8 Klobuchar bytes. With
# TR_SKYTRAQ_NAV_CAPTURE naming the capture, all of it (statistics only).
add_executable(test_skytraq_nav test_skytraq_nav.cpp
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqNav.cpp
    ${LIB_DIR}/TR_GNSSRaw/eph.c
    ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
    ${LIB_DIR}/TR_GNSSRaw/EphemerisStore.cpp
)
target_include_directories(test_skytraq_nav PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${SHIM_DIR}
    ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial
    ${LIB_DIR}/TR_GNSSRaw
    ${LIB_DIR}/TR_GNSSRaw/include
)
target_link_libraries(test_skytraq_nav GTest::gtest_main)
gtest_discover_tests(test_skytraq_nav)

# ---------- test_lora_region ----------
# LoRa band by region: the generated profile table and country grid, the
# once-per-power-on latch, the hourly airtime meter, per-region channel checks
# and hop tables, and the v7 SLOW frame's region byte. Header-only.
add_executable(test_lora_region test_lora_region.cpp)
target_include_directories(test_lora_region PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_lora_region GTest::gtest_main)
gtest_discover_tests(test_lora_region)

# ---------- test_lora_hop_schedule ----------
# Several-rocket hopping (decided 2026-12-10): the per-network channel order,
# dwell 1, and the rocket's hop position (LoraHopSchedule.h).
add_executable(test_lora_hop_schedule test_lora_hop_schedule.cpp)
target_include_directories(test_lora_hop_schedule PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_lora_hop_schedule GTest::gtest_main)
gtest_discover_tests(test_lora_hop_schedule)

# ---------- test_lora_image_cal_policy ----------
# The hop retune's image calibration: once on the first hop into a band, not
# again while the radio stays in it (LoRaImageCalPolicy.h). Pins the band
# table to RadioLib's, every region's hop bands to one calibration band, and
# the scan-outside-the-band case RadioLib's 20 MHz rule misses.
add_executable(test_lora_image_cal_policy test_lora_image_cal_policy.cpp)
target_include_directories(test_lora_image_cal_policy PRIVATE
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LoRa_Comms
    ${LIB_DIR}/TR_RocketComputerTypes
)
target_link_libraries(test_lora_image_cal_policy GTest::gtest_main)
gtest_discover_tests(test_lora_image_cal_policy)

# ---------- test_lora_tx_current_limit (#2157) ----------
# The transmitter's current limit after begin(), a second begin(), every power
# through reconfigure(), a rollback, hopping, a scan. The real TR_LoRa_Comms.cpp
# over the real vendored RadioLib (only the files LLCC68 needs), on a chip model
# behind stubs of the ESP-IDF pin and SPI headers: fakes/llcc68_host/. RadioLib
# is third-party code we do not patch, so its warnings are off here as in
# components/RadioLib/CMakeLists.txt.
file(GLOB RADIOLIB_LLCC68_SOURCES
    ${LIB_DIR}/RadioLib/src/*.cpp
    ${LIB_DIR}/RadioLib/src/modules/SX126x/*.cpp
    ${LIB_DIR}/RadioLib/src/modules/LLCC68/*.cpp
    ${LIB_DIR}/RadioLib/src/protocols/PhysicalLayer/*.cpp
    ${LIB_DIR}/RadioLib/src/utils/*.cpp
)
add_library(radiolib_llcc68_host STATIC ${RADIOLIB_LLCC68_SOURCES})
target_include_directories(radiolib_llcc68_host PUBLIC ${LIB_DIR}/RadioLib/src)
target_compile_options(radiolib_llcc68_host PRIVATE -w)
add_executable(test_lora_tx_current_limit test_lora_tx_current_limit.cpp
    ${LIB_DIR}/TR_LoRa_Comms/TR_LoRa_Comms.cpp
)
target_include_directories(test_lora_tx_current_limit PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/fakes/llcc68_host
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LoRa_Comms
    ${LIB_DIR}/TR_RocketComputerTypes
)
# EspHal.h overrides RadioLib's SPI hooks without saying so; GCC on the device
# does not mind, clang on a Mac does.
target_compile_options(test_lora_tx_current_limit PRIVATE -Wno-inconsistent-missing-override)
target_link_libraries(test_lora_tx_current_limit radiolib_llcc68_host GTest::gtest_main)
gtest_discover_tests(test_lora_tx_current_limit)

# ---------- test_lora_low_data_rate ----------
# Which settings use LoRa's low data rate mode (LoraLowDataRate.h): what the
# chip is told after begin(), every reconfigure(), a rollback and a refusal, and
# that the airtime the hopping rules count is RadioLib's own for that setting.
# The same real driver and chip model as above.
add_executable(test_lora_low_data_rate test_lora_low_data_rate.cpp
    ${LIB_DIR}/TR_LoRa_Comms/TR_LoRa_Comms.cpp
)
target_include_directories(test_lora_low_data_rate PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/fakes/llcc68_host
    ${SHIM_DIR}
    ${LIB_DIR}/TR_LoRa_Comms
    ${LIB_DIR}/TR_RocketComputerTypes
    ${CMAKE_CURRENT_SOURCE_DIR}/../tinkerrocket-idf/projects/base_station/main
)
target_compile_options(test_lora_low_data_rate PRIVATE -Wno-inconsistent-missing-override)
target_link_libraries(test_lora_low_data_rate radiolib_llcc68_host GTest::gtest_main)
gtest_discover_tests(test_lora_low_data_rate)
