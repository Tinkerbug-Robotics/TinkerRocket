cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components")

# TR_FlightStabilization is a private submodule. Detect whether it's initialized
# (working tree populated) and either include it + the stub is excluded,
# or exclude it + the stub fills in so consumer code compiles unchanged.
set(_flight_stabilization_real_src "${CMAKE_CURRENT_LIST_DIR}/../../components/TR_FlightStabilization/TR_FlightStabilization.cpp")
if(EXISTS "${_flight_stabilization_real_src}")
    message(STATUS "TR_FlightStabilization submodule found — flight stabilization compiled in")
    list(APPEND EXCLUDE_COMPONENTS TR_FlightStabilization_Stub)
    add_compile_definitions(TR_FLIGHT_STABILIZATION_AVAILABLE=1)
else()
    message(STATUS "TR_FlightStabilization submodule not initialized — building with no-op stub")
    list(APPEND EXCLUDE_COMPONENTS TR_FlightStabilization)
    add_compile_definitions(TR_FLIGHT_STABILIZATION_AVAILABLE=0)
endif()
# NB: main/CMakeLists.txt runs the same EXISTS check to decide whether to
# list TR_FlightStabilization or TR_FlightStabilization_Stub in its REQUIRES. Kept in sync
# by hand — both checks must agree.

# Exclude BLE and LoRa components not used by FlightComputer
list(APPEND EXCLUDE_COMPONENTS TR_BLE_To_APP TR_LoRa_Comms TR_INA230)

# Embed git short-sha + build timestamp into the firmware image header
# (esp_app_desc.version), max 32 chars. Read at runtime via
# esp_app_get_description()->version and reported as the "fw" field so the OTA
# flow can verify the running FC image — the OC relays it up over BLE (#8 §7).
#
# The per-flight settings snapshot takes the same two answers: TR_FW_GIT_SHA
# and TR_FW_GIT_DIRTY, set here, are what main/CMakeLists.txt compiles in as
# FW_GIT_SHA and FW_GIT_DIRTY. Git is asked once, before project(), so an
# image's version and its flights' settings cannot disagree. Until 2026-12-30
# main/CMakeLists.txt asked again, after project() had run the component
# manager; on the Tinker-Beetle that had just rewritten dependencies.lock (see
# DEPENDENCIES_LOCK, below), so an image built from a clean tree had a clean
# version and logged fw_dirty in every flight.
execute_process(
    COMMAND git rev-parse --short HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE TR_GIT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(NOT TR_GIT_SHA)
    set(TR_GIT_SHA "unknown")
endif()
set(TR_FW_GIT_SHA "${TR_GIT_SHA}")
# `git diff`, not `git diff-index`: diff-index goes by a file's timestamp, and
# calls a tracked file that was written back with the same content changed
# until something refreshes the index. Any answer but "no difference" is
# dirty, a git that cannot run included.
#
# Git is asked about tinkerrocket-idf alone (../.. from this folder). Nothing
# outside it is compiled into an image, so uncommitted board files, app sources
# or docs in the same checkout do not make an image dirty. Every firmware
# project and every shared component is inside it, the private flight
# stabilization submodule included, and a change to any of them does.
execute_process(
    COMMAND git diff --quiet HEAD -- ../..
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    RESULT_VARIABLE TR_GIT_DIRTY_CODE
    OUTPUT_QUIET ERROR_QUIET
)
if(TR_GIT_DIRTY_CODE EQUAL 0)
    set(TR_FW_GIT_DIRTY 0)
else()
    set(TR_FW_GIT_DIRTY 1)
    set(TR_GIT_SHA "${TR_GIT_SHA}-dirty")
endif()
string(TIMESTAMP TR_BUILD_DATE "%Y%m%d-%H%M" UTC)
# Board revision marker (#411): every build is identifiable from the app
# version string (BLE config_identity "fw" field, boot log, OTA metadata), so
# an image flashed onto the wrong revision can be spotted after the fact.
# main/CMakeLists.txt is what validates the flag; this only labels the image.
# #491 bench diagnostic: per-satellite C/N0 on the console, so a withheld
# position can be told from a lost signal. Off unless asked for; the flight
# path neither sets nor needs it.
if(TR_GNSS_COCOM_DIAG)
    add_compile_definitions(TR_GNSS_COCOM_DIAG=1)
    message(STATUS "TR_GNSS_COCOM_DIAG=1 -- per-satellite GNSS diagnostic ENABLED")
endif()
# #491 bench: the u-blox navigation rate, to test whether it changes what a boost
# costs. Unset, the flight's GNSS_UPDATE_RATE stands (18 Hz, config.h).
if(TR_GNSS_RATE_HZ)
    add_compile_definitions(TR_GNSS_RATE_HZ=${TR_GNSS_RATE_HZ})
    message(STATUS "TR_GNSS_RATE_HZ=${TR_GNSS_RATE_HZ} -- bench GNSS rate override")
endif()
# Bench diagnostic: watch what the I2S TX DMA really sends, frame by frame,
# with a loopback receiver on I2S1 (main/i2s_tx_monitor.h). ~80 KB of internal
# RAM and two ISR copies per DMA buffer; never set for flight.
if(TR_I2S_TX_MONITOR)
    add_compile_definitions(TR_I2S_TX_MONITOR=1)
    message(STATUS "TR_I2S_TX_MONITOR=1 -- I2S TX monitor ENABLED (bench)")
endif()
# Bench only: make setup_fc() fail at the sensor step, to exercise the setup
# watchdog and rescue mode (main/fc_rescue_policy.h) on a board. 1 = park there
# forever (a stall: restarts into rescue mode after the setup watchdog), 2 =
# abort() there (a crash loop: rescue mode after three boots). Flash it over
# USB: an image delivered over the air rolls back on its first restart, which
# tests the rollback instead. Never set for flight.
if(TR_TEST_SETUP_FAIL)
    add_compile_definitions(TR_TEST_SETUP_FAIL=${TR_TEST_SETUP_FAIL})
    message(WARNING "TR_TEST_SETUP_FAIL=${TR_TEST_SETUP_FAIL} -- setup_fc() fails ON PURPOSE (bench rescue-mode test image)")
endif()
# Bench test of FCB_NO_FLIGHT_LOOP: 1 = app_main holds internal RAM until no
# block can take the flight task's 16 KB stack, so the flight task is never
# created and the FC reports "no flight loop" (main.cpp app_main). Never set
# for flight.
if(TR_TEST_NO_FLIGHT_LOOP)
    add_compile_definitions(TR_TEST_NO_FLIGHT_LOOP=${TR_TEST_NO_FLIGHT_LOOP})
    message(WARNING "TR_TEST_NO_FLIGHT_LOOP=${TR_TEST_NO_FLIGHT_LOOP} -- the flight task is starved ON PURPOSE (bench no-flight-loop test image)")
endif()
# The one image is the V9's and V10's default build (owner, 2026-12-11): with
# no receiver switch, a V9 or V10 build finds whichever receiver is on J1 at
# boot and flies the raw-GNSS filter on the Septentrio mosaic-G5, the SkyTraq
# PX1105R or PX100 and the gnss-sdr-dev board, and GpsInsEKF on the u-blox
# SAM-M10Q (-DTR_GNSS_AUTO_RAW=1, below). Set here, before anything reads it.
# -DTR_GNSS_AUTO_RAW=0 builds the auto image that flies GpsInsEKF on every
# receiver and never looks for the PX1105R (the default until 2026-12-11), as
# do -DTR_RAW_GNSS_SHADOW=0 and -DTR_RAW_GNSS_PRIMARY=0; -DTR_GNSS_AUTO=0 builds
# the u-blox-only image, and -DTR_GNSS_MOSAIC=1, -DTR_GNSS_SDR=1 or
# -DTR_GNSS_PX1105R=1 one receiver's own image, as before. A normal variable,
# not a cache entry, so a build dir reconfigured with another switch is not
# held to it.
if(NOT DEFINED TR_GNSS_AUTO_RAW AND (TR_BOARD_V9 OR TR_BOARD_V10)
   AND NOT TR_GNSS_MOSAIC AND NOT TR_GNSS_SDR AND NOT TR_GNSS_PX1105R
   AND (NOT DEFINED TR_GNSS_AUTO OR TR_GNSS_AUTO)
   AND (NOT DEFINED TR_RAW_GNSS_SHADOW OR TR_RAW_GNSS_SHADOW)
   AND (NOT DEFINED TR_RAW_GNSS_PRIMARY OR TR_RAW_GNSS_PRIMARY))
    set(TR_GNSS_AUTO_RAW ON)
    message(STATUS "flight_computer: the one image, the V9's and V10's default (-DTR_GNSS_AUTO_RAW=0 for the auto image that flies GpsInsEKF on every receiver)")
endif()
# #1600 phase 4: the raw-GNSS shadow filter runs wherever a driver hands over
# raw measurements (main/config.h). -DTR_RAW_GNSS_SHADOW=0 builds the
# mosaic-only or PX1105R image without it (GpsInsEKF alone).
if(DEFINED TR_RAW_GNSS_SHADOW)
    add_compile_definitions(TR_RAW_GNSS_SHADOW=${TR_RAW_GNSS_SHADOW})
    message(STATUS "TR_RAW_GNSS_SHADOW=${TR_RAW_GNSS_SHADOW} -- raw-GNSS shadow filter set by hand")
endif()
# #1600: the raw-GNSS filter is the navigation filter wherever it runs
# (main/config.h); -DTR_RAW_GNSS_PRIMARY=0 flies GpsInsEKF beside it instead.
if(DEFINED TR_RAW_GNSS_PRIMARY)
    add_compile_definitions(TR_RAW_GNSS_PRIMARY=${TR_RAW_GNSS_PRIMARY})
    message(STATUS "TR_RAW_GNSS_PRIMARY=${TR_RAW_GNSS_PRIMARY} -- raw-GNSS navigation filter set by hand")
endif()
# The heading from thrust (main/config.h): -DTR_HEADING_FIT=0 off, 1 observe
# (fit and log), 2 act (GNSS turns the attitude from launch; the default where
# the raw filter navigates).
if(DEFINED TR_HEADING_FIT)
    add_compile_definitions(TR_HEADING_FIT=${TR_HEADING_FIT})
    message(STATUS "TR_HEADING_FIT=${TR_HEADING_FIT} -- the heading from thrust set by hand")
endif()
# The descent without the IMU (main/config.h; on wherever the raw filter
# navigates): -DTR_RAW_DESCENT_IMU_FREE=0 flies the IMU-coupled descent instead.
if(DEFINED TR_RAW_DESCENT_IMU_FREE)
    add_compile_definitions(TR_RAW_DESCENT_IMU_FREE=${TR_RAW_DESCENT_IMU_FREE})
    message(STATUS "TR_RAW_DESCENT_IMU_FREE=${TR_RAW_DESCENT_IMU_FREE} -- the descent without the IMU set by hand")
endif()
# GLONASS from the PX1105R (main/config.h; off): -DTR_RAW_GLONASS=1 asks the
# receiver for its GLONASS strings and fuses its GLONASS Dopplers.
if(DEFINED TR_RAW_GLONASS)
    add_compile_definitions(TR_RAW_GLONASS=${TR_RAW_GLONASS})
    message(STATUS "TR_RAW_GLONASS=${TR_RAW_GLONASS} -- GLONASS from the PX1105R set by hand")
endif()
# The L5 band from the PX1105R (TR_RAW_L5): below, once the image's receiver
# is known.
# The PX1105R's L5-band codes as pseudoranges of their own band
# (main/config.h; on wherever TR_RAW_L5 is, since 2026-12-21):
# -DTR_RAW_L5_PR=0 keeps them out.
if(DEFINED TR_RAW_L5_PR)
    add_compile_definitions(TR_RAW_L5_PR=${TR_RAW_L5_PR})
    message(STATUS "TR_RAW_L5_PR=${TR_RAW_L5_PR} -- the PX1105R's L5-band codes set by hand")
endif()
# The L5 band's Dopplers from the gnss-sdr-dev board (main/config.h; on with
# the board's raw-GNSS filter since 2026-12-19): its GPS L5, Galileo E5a and
# BeiDou B2a Dopplers go to the raw-GNSS filter beside the L1 band's;
# -DTR_RAW_SDR_L5=0 keeps them out.
if(DEFINED TR_RAW_SDR_L5)
    add_compile_definitions(TR_RAW_SDR_L5=${TR_RAW_SDR_L5})
    message(STATUS "TR_RAW_SDR_L5=${TR_RAW_SDR_L5} -- the L5 band's Dopplers from the gnss-sdr-dev board set by hand")
endif()
# The L5 band's codes from the gnss-sdr-dev board as pseudoranges of their own
# band (main/config.h; on with TR_RAW_SDR_L5 since 2026-12-21):
# -DTR_RAW_SDR_L5_PR=0 keeps them out.
if(DEFINED TR_RAW_SDR_L5_PR)
    add_compile_definitions(TR_RAW_SDR_L5_PR=${TR_RAW_SDR_L5_PR})
    message(STATUS "TR_RAW_SDR_L5_PR=${TR_RAW_SDR_L5_PR} -- the L5 band's codes from the gnss-sdr-dev board set by hand")
endif()
# Each satellite's other bands with its L1 band's Doppler (main/config.h; on in
# the mosaic image): -DTR_RAW_MULTIBAND=0 flies the L1 band's Dopplers alone.
if(DEFINED TR_RAW_MULTIBAND)
    add_compile_definitions(TR_RAW_MULTIBAND=${TR_RAW_MULTIBAND})
    message(STATUS "TR_RAW_MULTIBAND=${TR_RAW_MULTIBAND} -- the bands combined set by hand")
endif()
# Bench: what the heading fit costs core 0, timed once when the raw-GNSS task
# starts (TR_RawGnssShadow/HeadingFitBench.h). Never set for flight.
if(TR_HEADING_FIT_BENCH)
    add_compile_definitions(TR_HEADING_FIT_BENCH=1)
    message(STATUS "TR_HEADING_FIT_BENCH=1 -- the heading fit's bench ENABLED (bench)")
endif()
# Bench: what each satellite's bands combined cost this CPU (main.cpp mbBenchTask,
# TR_GNSSReceiverMosaic_Serial/MosaicMultibandBench.h), timed 8 s after boot on
# recorded mosaic-G5 MeasEpochs from FILE -- a scratch header (blocks, lengths,
# roll rates) that holds a sky and so a place: never commit it. Any board.
if(TR_BENCH_MB_BLOCKS)
    if(NOT EXISTS "${TR_BENCH_MB_BLOCKS}")
        message(FATAL_ERROR "TR_BENCH_MB_BLOCKS: no file ${TR_BENCH_MB_BLOCKS}")
    endif()
    add_compile_definitions(TR_BENCH_MB_BLOCKS="${TR_BENCH_MB_BLOCKS}")
    message(STATUS "TR_BENCH_MB_BLOCKS=${TR_BENCH_MB_BLOCKS} -- the bands' combination's bench ENABLED (bench)")
endif()
# Bench (P1 of docs/plans/sdr-v10-aided-receiver-plan.md): with the
# gnss-sdr-dev board on J1 the FC sends it TinkerRocket 4002 frames of scripted
# values (TR_GNSSReceiverSdr_Serial/SdrAid.h), stamped in GPS time from the
# board's own epochs, and logs each beside the board's frames (0x95). They
# replace the flight image's own 4002, the real flight phase that picks the
# board's tracking loops (main.cpp sdrPhaseStep): an image sends one or the
# other. The auto images only (the V9's and V10's, and a V8's with
# -DTR_GNSS_AUTO=1; main.cpp refuses any other). Never set for flight.
if(TR_BENCH_SDR_AID)
    add_compile_definitions(TR_BENCH_SDR_AID=1)
    message(WARNING "TR_BENCH_SDR_AID=1 -- scripted 4002 frames to the gnss-sdr-dev board (bench)")
endif()
# Bench: the pad's heading turned this many degrees (added to the magnetic
# declination), so the heading fit has a known error to find -- a rig replay
# with and without it should differ by it in the fit's turn. Never set for flight.
# The camera connector as a switched output: powered whenever the flight
# computer runs, camera commands ignored (main.cpp, kCamOnWithFc). A bench
# image, marked "-bench" like every TR_BENCH_* build.
if(TR_BENCH_CAM_ON_WITH_FC)
    add_compile_definitions(TR_BENCH_CAM_ON_WITH_FC=1)
    message(WARNING "TR_BENCH_CAM_ON_WITH_FC=1 -- the camera connector is powered whenever the flight computer runs; camera start/stop ignored (bench)")
endif()
if(DEFINED TR_BENCH_HEADING_ERROR_DEG)
    add_compile_definitions(TR_BENCH_HEADING_ERROR_DEG=${TR_BENCH_HEADING_ERROR_DEG})
    message(STATUS "TR_BENCH_HEADING_ERROR_DEG=${TR_BENCH_HEADING_ERROR_DEG} -- the pad heading turned on purpose (bench)")
endif()
# Bench (local, rig comparison): act's heading prior -- with the
# magnetometer's heading (TR_BENCH_HEADING_PAD_SIGMA_DEG), with a stale one
# (TR_BENCH_HEADING_PAD_SIGMA_FALLBACK_DEG) and with none at all
# (TR_BENCH_HEADING_PAD_SIGMA_UNSET_DEG) -- and the hand-off thresholds (with
# none: TR_BENCH_HEADING_HANDOFF_UNSET_DEG).
foreach(_v TR_BENCH_HEADING_PAD_SIGMA_DEG TR_BENCH_HEADING_PAD_SIGMA_FALLBACK_DEG TR_BENCH_HEADING_PAD_SIGMA_UNSET_DEG
           TR_BENCH_HEADING_HANDOFF_DEG TR_BENCH_HEADING_HANDOFF_UNSET_DEG)
    if(DEFINED ${_v})
        add_compile_definitions(${_v}=${${_v}})
        message(STATUS "${_v}=${${_v}} (bench)")
    endif()
endforeach()
# Bench (rig comparison): act's attitude gate in flight (RawGnssShadow
# heading_gate) -- 0 the heading's, 1 whole from launch, 2 the heading's until
# the flight computer's apogee call and whole from it -- and the tilt's floor
# at launch, deg (heading_launch_tilt_sigma_deg). Never set for flight.
foreach(_v TR_BENCH_HEADING_GATE_FULL TR_BENCH_LAUNCH_TILT_SIGMA_DEG)
    if(DEFINED ${_v})
        add_compile_definitions(${_v}=${${_v}})
        message(STATUS "${_v}=${${_v}} (bench)")
    endif()
endforeach()
# Bench (rig comparison): the carrier range rates -- 0 off, 1 observed (the
# LC86G profile's), 2 fused (RawGnssEKFParams cr_mode) -- and a rate a
# half-cycle step explains repaired (1) rather than dropped (0). Each sets the
# receiver's profile before it is applied (main.cpp startRawShadow). Never set
# for flight.
foreach(_v TR_BENCH_CARRIER_MODE TR_BENCH_HALF_CYCLE_REPAIR)
    if(DEFINED ${_v})
        add_compile_definitions(${_v}=${${_v}})
        message(STATUS "${_v}=${${_v}} (bench)")
    endif()
endforeach()
# Bench (the mosaic-only image's CPU ladder, P1): the raw-GNSS filter's fused
# grid in ms of GPS time (TR_BENCH_RAW_FUSE_MS: 100 is the profile's 10 Hz,
# 200 its 5 Hz), the satellites it builds an epoch at most
# (TR_BENCH_RAW_SAT_CAP: 16 is the profile's, 12 the Tinker-Beetle V3's), the
# rows it builds in all with the L1 band's first (TR_BENCH_RAW_ROW_CAP: 0, no
# budget, is the profile's, 12 the Beetle V3's), and the boost screen's
# threshold in g (TR_BENCH_BOOST_SCREEN_G: 0 screens every epoch, its worst
# cost), and the Doppler change check (TR_BENCH_DV_CHECK: 1 observes, 2 acts,
# at Grid B's recommended settings; exp/v9-dvcheck), and the cheaper epoch
# build (TR_BENCH_RAW_BUILD_LITE: 1 on, 0 off; exp/v9-cpu-build), and the
# filter's epoch geometry (TR_BENCH_RAW_SHARE_LOS: 1 taken once an epoch and
# shared by its units, 2 and the Doppler's prediction in float;
# TR_RawGnssEKF.h share_los, rr_float), and the Dopplers in pairs
# (TR_BENCH_RAW_DOP_AVG=1: each grid epoch's averaged with the receiver's
# epoch 50 ms before it, the filter taking the mean 25 ms early;
# exp/v9-dop-avg). And (exp/v9-cap-adapt) the satellite cap that follows the
# filter's slack, up to TR_BENCH_RAW_CAP_MAX from the cap above (CapGovernor.h;
# TR_BENCH_RAW_CAP_PAD=1 lets it climb in PRELAUNCH too, which it holds at the
# floor, to watch the climb under an open sky), and the filter's slice of an
# epoch's work a step in us (TR_BENCH_RAW_SLICE_US: the profile's 2500), and
# the troposphere's rate off each Doppler (TR_BENCH_RAW_TROPO_RATE: 1 on, the
# gnss-sdr-dev image's flight profile and the Tinker-Beetle V3's, 0 off). The
# mosaic-only image flies the cheaper build, the shared geometry at 2 and the
# Dopplers in pairs (ReceiverProfileApply.h applyMosaicFlightProfile, the
# owner's 10/24 set): those three at 0 build the high-roll-only twin. Each
# sets the filter's start (main.cpp startRawShadow) and marks the image
# -bench. Never set for flight.
#
# These and TR_RAW_GNSS_IRAM below act only where the raw-GNSS filter is the
# one navigation filter (main.cpp's TR_RAW_NAV_P4): the mosaic-G5 image, the
# V10's gnss-sdr-dev image (-DTR_GNSS_SDR=1, below), where TR_BENCH_RAW_DOP_AVG
# turns the board's Doppler means on or off and the fused grid is any whole
# number of its 10 ms epochs, and the PX1105R image (-DTR_GNSS_PX1105R=1,
# below). Any other build refuses them rather than build an image that
# silently ignores them. _tr_mosaic_rawnav is the mosaic-only and gnss-sdr-dev
# images' alone (their rig replay and the TR_BENCH_MOSAIC_* switches below);
# _tr_p4_rawnav adds the PX1105R image and the one image (-DTR_GNSS_AUTO_RAW=1,
# which compiles every TR_RAW_NAV_P4 path: the rig's restored-flight, panic and
# start-fail checks run on it).
#
# The Tinker-Beetle V3 is the PX1105R image by its board alone: U5 is a SkyTraq
# PX100 on this processor's UART (board_m2.h), so its driver and filter, through
# the PX1105R block below. Set here, before the first line that asks which
# image this is, so its bench ladder (#1966) builds too. Not a choice an M2
# build makes: config.h refuses one without the driver.
if(TR_BOARD_M2)
    if(TR_GNSS_MOSAIC OR TR_GNSS_SDR OR TR_GNSS_AUTO OR TR_GNSS_AUTO_RAW OR (DEFINED TR_GNSS_PX1105R AND NOT TR_GNSS_PX1105R))
        message(FATAL_ERROR "-DTR_BOARD_M2=1 carries a PX100 soldered on: its build is the PX1105R image, with no other GNSS switch")
    endif()
    set(TR_GNSS_PX1105R ON)
endif()
if(TR_GNSS_MOSAIC AND (NOT DEFINED TR_RAW_GNSS_SHADOW OR TR_RAW_GNSS_SHADOW))
    set(_tr_mosaic_rawnav ON)
elseif(TR_GNSS_SDR)
    set(_tr_mosaic_rawnav ON)
else()
    set(_tr_mosaic_rawnav OFF)
endif()
if(_tr_mosaic_rawnav OR (TR_GNSS_PX1105R AND (NOT DEFINED TR_RAW_GNSS_SHADOW OR TR_RAW_GNSS_SHADOW)) OR TR_GNSS_AUTO_RAW)
    set(_tr_p4_rawnav ON)
else()
    set(_tr_p4_rawnav OFF)
endif()
set(_tr_mosaic_rawnav_hooks TR_BENCH_RAW_START_FAIL TR_BENCH_RESTORE_SIM TR_BENCH_PANIC_AT_S
    TR_BENCH_PANIC_FILTER_AT_S TR_BENCH_RAW_STOP_AT_S)
foreach(_v TR_BENCH_RAW_FUSE_MS TR_BENCH_RAW_SAT_CAP TR_BENCH_RAW_ROW_CAP TR_BENCH_BOOST_SCREEN_G TR_BENCH_DV_CHECK TR_BENCH_RAW_BUILD_LITE
        TR_BENCH_RAW_SHARE_LOS TR_BENCH_RAW_DOP_AVG TR_RAW_GNSS_IRAM TR_BENCH_RAW_CAP_MAX TR_BENCH_RAW_CAP_PAD
        TR_BENCH_RAW_SLICE_US TR_BENCH_RAW_TROPO_RATE ${_tr_mosaic_rawnav_hooks})
    if(DEFINED ${_v} AND NOT _tr_p4_rawnav)
        message(FATAL_ERROR "${_v} is for the raw-GNSS navigation filter of the mosaic-only image (-DTR_GNSS_MOSAIC=1 on a V8 or V9), the V10's gnss-sdr-dev image (-DTR_GNSS_SDR=1), the PX1105R image (-DTR_GNSS_PX1105R=1 on a V9 or V10, or the Tinker-Beetle V3's -DTR_BOARD_M2=1) or the one image (-DTR_GNSS_AUTO_RAW=1): this build would ignore it. A build dir keeps every -D value: use a fresh one.")
    endif()
endforeach()
foreach(_v TR_BENCH_RAW_FUSE_MS TR_BENCH_RAW_SAT_CAP TR_BENCH_RAW_ROW_CAP TR_BENCH_BOOST_SCREEN_G TR_BENCH_DV_CHECK TR_BENCH_RAW_BUILD_LITE
        TR_BENCH_RAW_SHARE_LOS TR_BENCH_RAW_DOP_AVG TR_BENCH_RAW_CAP_MAX TR_BENCH_RAW_CAP_PAD TR_BENCH_RAW_SLICE_US
        TR_BENCH_RAW_TROPO_RATE)
    if(DEFINED ${_v})
        add_compile_definitions(${_v}=${${_v}})
        message(STATUS "${_v}=${${_v}} (bench)")
    endif()
endforeach()
# Bench hooks for the mosaic-only image's robustness bench (P3, gate G8), one
# image each, never flown (main.cpp, TR_RAW_NAV_P4: the PX1105R image's too):
#   TR_BENCH_RAW_START_FAIL=1     the filter's start fails before it allocates:
#                                 NO NAVIGATION FILTER and FCB_DEG_SENSORS
#   TR_BENCH_RESTORE_SIM=1        a sim flight's snapshot is restored like a
#                                 real one (power cut mid sim), every pyro dry
#   TR_BENCH_PANIC_AT_S=N         one panic N s after the loop starts, once a
#                                 power-on: the crash boot after it
#   TR_BENCH_PANIC_FILTER_AT_S=N  the filter's task aborts N s after the filter
#                                 runs in flight, every boot: with
#                                 TR_BENCH_RESTORE_SIM, the crash loop
#   TR_BENCH_RAW_STOP_AT_S=N      the filter stops N s into each flight: held
#                                 over and restarted from its last good state
foreach(_v ${_tr_mosaic_rawnav_hooks})
    if(DEFINED ${_v})
        add_compile_definitions(${_v}=${${_v}})
        message(WARNING "${_v}=${${_v}} -- a BENCH hook of the raw-GNSS navigation image (P3): never fly this image")
    endif()
endforeach()
# Bench: the raw-GNSS filter's EKF and measurement builder in internal RAM
# (main/raw_gnss_iram.lf, the Tinker-Beetle V2's placement) on another board too:
# -DTR_RAW_GNSS_IRAM=1 on the mosaic-only image, to measure what the P4's
# PSRAM-and-flash fetches cost it. main/CMakeLists.txt places the fragment.
if(DEFINED TR_RAW_GNSS_IRAM)
    if(TR_BOARD_M2)
        message(FATAL_ERROR "TR_RAW_GNSS_IRAM=${TR_RAW_GNSS_IRAM}: the Tinker-Beetle V3's image has the raw-GNSS filter in internal RAM whatever this says (main/CMakeLists.txt): this build would ignore it. A build dir keeps every -D value: use a fresh one.")
    endif()
    add_compile_definitions(TR_RAW_GNSS_IRAM=${TR_RAW_GNSS_IRAM})
    message(STATUS "TR_RAW_GNSS_IRAM=${TR_RAW_GNSS_IRAM} -- the raw-GNSS filter in internal RAM (bench)")
endif()
# Bench: a per-section cycle and Xtensa performance-counter profile of the
# flight task, printed every 5 s (main/loop_profile.h). Never set for flight.
if(TR_LOOP_PROFILE)
    add_compile_definitions(TR_LOOP_PROFILE=1)
    message(STATUS "TR_LOOP_PROFILE=1 -- flight-loop section profiler ENABLED (bench)")
endif()
# Bench: 1 = the EKF runs from internal RAM (main/bench_iram.lf),
# 2 = loop_fc() as well. Measures the flash-fetch cost. Never set for flight.
if(TR_BENCH_IRAM)
    add_compile_definitions(TR_BENCH_IRAM=${TR_BENCH_IRAM})
    message(STATUS "TR_BENCH_IRAM=${TR_BENCH_IRAM} -- hot code in internal RAM (bench)")
endif()
# RF rig bench switches for the mosaic-G5 (never set for flight): a C/N0 and
# tracking line every 5 s, a cold start (erst,Soft,PVTData+SatData) after
# the setup at each boot, so a simulated sky is not searched with the real
# sky's time and ephemerides, and a time-tag trace line every whole second
# (TOW, RxClkBias, CumClkJumps, the bias the tag carried, the 1PPS edge, the
# PPS check's residual and whether the epoch went out timed: the raw outputs'
# MosaicTimeTag.h, so it needs the raw-GNSS filter's image).
#
# The rig replay (#1600: -DTR_SIM_REPLAY_BLOB=FILE, TR_Sensor_Collector_Sim/
# CMakeLists.txt) plays a flight's sensors against the receiver's GPS time,
# which only these receivers give it: the mosaic-only image's mosaic-G5 (the
# raw-GNSS filter's timed epochs, which its GNSS task drains), the V10's
# gnss-sdr-dev image and, on the V9's or V10's auto image, the gnss-sdr-dev
# board (the GPS-to-MCU line its RTCM epochs build, which the flight loop
# drains: the P1 rig's boost through the V10). The Beetle V1's LC86G (its
# timed fixes) was the first, and went with the V1. Any other build would play
# the pad for ever, so it is refused. On the mosaic-only image a replay build
#   - cold-starts the receiver at each boot, as TR_BENCH_MOSAIC_COLD_START
#     does: the rig's sky is another day and place than the one the receiver
#     last tracked, and every good rig capture of the mosaic was cold-started
#     first;
#   - tells main.cpp it flies the rig's sky (TR_RAW_NAV_RIG_REPLAY): the
#     sky's broadcast ionosphere wins over the app's or NVS's, whatever their
#     days, and no set dated more than a day from the sky's is taken
#     (raw_iono_rule.h offerRigReplay); the console carries the navigation
#     state at its own instant and each apogee voter's changes, which the
#     rig's scorer reads (tools/rig_replay/score_v9.py); and the replayed
#     high-g counts carry the converter's high-g bias, so where the low-g rail
#     hands over the flight's own force comes out (SimHighGBias.h; the low-g
#     hand offset is off in any sim, #1629).
# The rig's files are too short to broadcast GPSIon, so the build should carry
# the sky's own set: -DTR_SIM_REPLAY_GPS_IONO=$(tools/rig_replay/
# rinex_gps_iono.py <the scenario's RINEX>) (TR_Sensor_Collector_Sim). Without
# it the filter builds the rig's sky with no Klobuchar.
if(TR_SIM_REPLAY_BLOB)
    if(TR_GNSS_PX1105R)
        message(FATAL_ERROR "TR_SIM_REPLAY_BLOB is not for the PX1105R image (-DTR_GNSS_PX1105R=1, and so not the Tinker-Beetle V2's): the rig replay is the mosaic-only image's (-DTR_GNSS_MOSAIC=1) or the gnss-sdr-dev board's")
    elseif(TR_GNSS_MOSAIC AND NOT _tr_mosaic_rawnav)
        message(FATAL_ERROR "TR_SIM_REPLAY_BLOB on the mosaic-only image takes its clock from the raw-GNSS filter's timed epochs: build it with the filter (no -DTR_RAW_GNSS_SHADOW=0)")
    elseif(NOT TR_GNSS_MOSAIC AND NOT TR_GNSS_SDR AND NOT ((TR_BOARD_V9 OR TR_BOARD_V10) AND (NOT DEFINED TR_GNSS_AUTO OR TR_GNSS_AUTO)))
        message(FATAL_ERROR "TR_SIM_REPLAY_BLOB needs a receiver whose time sets the replay's clock: the mosaic-only image (-DTR_GNSS_MOSAIC=1 on a V8 or V9), the V10's gnss-sdr-dev image (-DTR_GNSS_SDR=1) or the gnss-sdr-dev board on the V9's or V10's auto image")
    endif()
    if(TR_GNSS_AUTO_RAW)
        # The one image (-DTR_GNSS_AUTO_RAW=1) with the gnss-sdr-dev board on
        # J1: as the gnss-sdr-dev image's replay (below), the raw-GNSS filter's
        # timed epochs set the replay's clock and main.cpp's rig replay paths
        # are its (TR_RAW_NAV_RIG_REPLAY: the sky's ionosphere rule, the
        # navigation console the scorer reads, the replayed high-g counts with
        # the converter's bias, the transport the clock carries taken off the
        # board's epochs). With any other receiver on J1 it stays on the pad.
        add_compile_definitions(TR_RAW_NAV_RIG_REPLAY=1)
        message(STATUS "flight_computer: RIG REPLAY of the one image (TR_RAW_NAV_RIG_REPLAY=1): the gnss-sdr-dev board's timed epochs set the replay's clock, as on the gnss-sdr-dev image (with any other receiver on J1 the replay stays on the pad)")
    elseif(NOT TR_GNSS_MOSAIC AND NOT TR_GNSS_SDR)
        message(STATUS "flight_computer: RIG REPLAY of the V9/V10 auto image: the gnss-sdr-dev board's clock line sets the replay's clock (with any other receiver on J1 the replay stays on the pad)")
    endif()
    if(TR_GNSS_SDR)
        # The V10's gnss-sdr-dev image: its raw-GNSS filter's timed epochs set
        # the replay's clock, as the mosaic's do, and main.cpp's rig replay
        # paths (the navigation console the scorer reads, the replayed high-g
        # counts with the converter's bias) are the mosaic image's. The board
        # is cold-started by the rig's own kit (rfrig-kit run_start.sh), not
        # the flight computer. The board sends the GPS ionosphere it has (its
        # 4001 sub-type 4: decoded, or from the scenario's navigation file
        # loaded with `rx eph load`); a build may carry the sky's set instead
        # (-DTR_SIM_REPLAY_GPS_IONO, as the mosaic's), which then wins.
        add_compile_definitions(TR_RAW_NAV_RIG_REPLAY=1)
        message(STATUS "flight_computer: RIG REPLAY of the V10's gnss-sdr-dev image (TR_RAW_NAV_RIG_REPLAY=1): the raw-GNSS filter's timed epochs set the replay's clock")
    endif()
    if(TR_GNSS_MOSAIC)
        set(TR_BENCH_MOSAIC_COLD_START ON)
        add_compile_definitions(TR_RAW_NAV_RIG_REPLAY=1)
        message(STATUS "flight_computer: RIG REPLAY of the mosaic-only image (TR_RAW_NAV_RIG_REPLAY=1): the receiver cold-starts at boot, the sky's broadcast ionosphere wins")
        if(NOT TR_SIM_REPLAY_GPS_IONO)
            message(WARNING "flight_computer: RIG REPLAY without the sky's ionosphere (-DTR_SIM_REPLAY_GPS_IONO): the rig's files never broadcast GPSIon, so the filter builds the sky with no Klobuchar (a few metres in the pseudoranges)")
        endif()
    endif()
endif()
if(TR_SIM_REPLAY_GPS_IONO AND NOT (TR_SIM_REPLAY_BLOB AND (TR_GNSS_MOSAIC OR TR_GNSS_SDR OR TR_GNSS_AUTO_RAW)))
    message(FATAL_ERROR "TR_SIM_REPLAY_GPS_IONO is the rig sky's ionosphere for a rig replay (-DTR_SIM_REPLAY_BLOB) of the mosaic-only image (-DTR_GNSS_MOSAIC=1), the V10's gnss-sdr-dev image (-DTR_GNSS_SDR=1) or the one image (-DTR_GNSS_AUTO_RAW=1)")
endif()
foreach(_v TR_BENCH_MOSAIC_CN0 TR_BENCH_MOSAIC_COLD_START TR_BENCH_MOSAIC_TAG_TRACE)
    if(${_v} AND NOT TR_GNSS_MOSAIC)
        message(FATAL_ERROR "${_v} is for the mosaic-only image (-DTR_GNSS_MOSAIC=1 on a V8 or V9)")
    endif()
endforeach()
if(TR_BENCH_MOSAIC_TAG_TRACE AND NOT _tr_mosaic_rawnav)
    message(FATAL_ERROR "TR_BENCH_MOSAIC_TAG_TRACE traces the raw-GNSS filter's time tag: this build has no raw outputs (TR_RAW_GNSS_SHADOW=0)")
endif()
if(TR_BENCH_MOSAIC_TAG_TRACE)
    add_compile_definitions(TR_BENCH_MOSAIC_TAG_TRACE=1)
    message(WARNING "TR_BENCH_MOSAIC_TAG_TRACE=1 -- mosaic time-tag trace line every whole second (bench)")
endif()
if(TR_BENCH_MOSAIC_CN0)
    add_compile_definitions(TR_BENCH_MOSAIC_CN0=1)
    message(WARNING "TR_BENCH_MOSAIC_CN0=1 -- mosaic tracking/C/N0 console line (bench)")
endif()
if(TR_BENCH_MOSAIC_COLD_START)
    add_compile_definitions(TR_BENCH_MOSAIC_COLD_START=1)
    message(WARNING "TR_BENCH_MOSAIC_COLD_START=1 -- mosaic-G5 cold start at every boot (bench)")
endif()
# #491 bench: cold-start the u-blox at every boot, so repeated runs of one file
# start from the same state. Never set for flight.
if(TR_GNSS_BENCH_COLD_START)
    add_compile_definitions(TR_GNSS_BENCH_COLD_START=1)
    message(STATUS "TR_GNSS_BENCH_COLD_START=1 -- u-blox cold start at every boot (bench)")
endif()

if(TR_BOARD_M2)
    set(TR_BOARD_SUFFIX "-m2")
elseif(TR_BOARD_V10)
    set(TR_BOARD_SUFFIX "-v10")
elseif(TR_BOARD_V9)
    set(TR_BOARD_SUFFIX "-v9")
elseif(TR_BOARD_V8)
    set(TR_BOARD_SUFFIX "-v8")
elseif(TR_BOARD_V7)
    set(TR_BOARD_SUFFIX "-v7")
elseif(TR_BOARD_V5)
    set(TR_BOARD_SUFFIX "-v5")
else()
    set(TR_BOARD_SUFFIX "")
endif()
# Bench marker, as the out_computer stamps its own: a build with any bench
# switch above -- every TR_BENCH_* the cache holds, whatever its value, and
# the others as each is applied -- says "-bench" after the board in its
# version, which the boot log, the app's Firmware screen and OTA show. A bench
# image installed over the air is then never taken for the flight image it
# was built beside, and a bench build dir (its cache keeps every -D) reused
# for a flight build stays marked. Before the date, so esp_app_desc's 31
# characters clip the date and never the marker.
set(TR_BENCH_SUFFIX "")
get_cmake_property(_tr_cache_vars CACHE_VARIABLES)
foreach(_v ${_tr_cache_vars})
    if(_v MATCHES "^TR_BENCH_")
        set(TR_BENCH_SUFFIX "-bench")
    endif()
endforeach()
# A rig replay image (TR_SIM_REPLAY_BLOB) plays a canned flight from boot as a
# sim, every pyro dry: the last image to take for the flight one.
if(DEFINED TR_RAW_GNSS_IRAM OR TR_LOOP_PROFILE OR TR_HEADING_FIT_BENCH OR TR_BENCH_MB_BLOCKS OR TR_I2S_TX_MONITOR OR TR_TEST_SETUP_FAIL
   OR TR_TEST_NO_FLIGHT_LOOP OR TR_GNSS_BENCH_COLD_START OR TR_GNSS_COCOM_DIAG OR TR_GNSS_RATE_HZ OR TR_SIM_REPLAY_BLOB)
    set(TR_BENCH_SUFFIX "-bench")
endif()
if(TR_BENCH_SUFFIX)
    message(STATUS "flight_computer: a BENCH image (version marked ${TR_BENCH_SUFFIX}): never fly it")
endif()
set(PROJECT_VER "${TR_GIT_SHA}${TR_BOARD_SUFFIX}${TR_BENCH_SUFFIX}+${TR_BUILD_DATE}")

# #1125: the same board suffix reaches the compiler, so the OTA receiver can
# refuse an image built for a different board. CMake stays the single source of
# truth — a second copy in config.h would drift, and this value decides whether
# a firmware image is installed.
add_compile_definitions(TR_BOARD_OTA_SUFFIX="${TR_BOARD_SUFFIX}")

# Board revision has to reach sdkconfig, not just the compiler. M2 (the
# Tinker-Beetle V2) is the only flight computer that is NOT an ESP32-P4 — its
# FC is an ESP32-S3FH4R2 — so the overlay changes CONFIG_IDF_TARGET as well as
# turning on that part's in-package PSRAM.
#
# For V9 and V10 the overlay sets nothing any more. Until #916 it raised the boot
# NOR declaration to 16 MB for the GD25Q128 those boards carry; since the
# owner's 2026-09-09 decision every project declares the smallest standard size
# that fits its OWN partition table, not the part fitted — 8 MB here, from
# sdkconfig.defaults, on every board — and
# tinkerrocket-idf/tools/check_flash_declarations.py enforces it.
# Under-declaring only costs a V9 the top half of its part plus a harmless
# "Detected size(16384k) larger than ... (8192k)" boot line; over-declaring is
# the direction that boot-loops an 8 MB V7/V8 inside the bootloader, before
# any firmware runs. The comments-only overlay stays as the V9 per-board hook,
# so a future V9-only setting has the same home the M2 branch below uses.
#
# Both lines matter, and the second is the one that is easy to leave out.
# SDKCONFIG_DEFAULTS picks the overlay. SDKCONFIG moves the GENERATED config
# into the build dir, because IDF's default is a single sdkconfig at the
# PROJECT ROOT shared by every build dir, and it does not re-apply defaults to
# an sdkconfig that already exists. Without it, builds with different -B dirs
# quietly share one config — a wrong target or a wrong flash size ride into
# the next build with a correct-looking log. `idf.py -B <dir> reconfigure`
# re-seeds from these defaults; a root sdkconfig is now ignored (untracked).
if(TR_BOARD_M2)
    # The Tinker-Beetle V2: the ESP32-S3 overlay (the target, its quad PSRAM,
    # no radio stack, 240 MHz, QIO, the brownout level). Its flash is the 4 MB
    # in the ESP32-S3FH4R2's package: sdkconfig.defaults.flash4mb, appended
    # last below, so nothing after it puts the 8 MB declaration back.
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.defaults.m2")
    # CONFIG_IDF_TARGET in the overlay is NOT enough on its own. idf.py
    # resolves the target before SDKCONFIG_DEFAULTS is applied, so an M2 build
    # with only the overlay produces a perfectly successful ESP32-P4 image
    # carrying the ESP32-S3 pin map — the exact silent wrong-chip build this
    # project refuses to allow for pin maps. Force it into the cache here, and
    # main/CMakeLists.txt asserts the result after resolution.
    set(IDF_TARGET "esp32s3" CACHE STRING "M2 flight computer is an ESP32-S3" FORCE)
    message(STATUS "flight_computer: sdkconfig overlay sdkconfig.defaults.m2 (ESP32-S3 target, PSRAM on)")
    # its receiver, a PX100: TR_GNSS_PX1105R, set with the bench switches above
    # U3 is an MMC5983MA on the sensor SPI bus, driven by the collector's own
    # MMC5983MA path: no I2C magnetometer driver (config.h refuses one).
elseif(TR_BOARD_V10)
    # The V9 overlay is the Tinker-Mantis per-board hook, and it sets nothing
    # since #916; V10 shares it, so a setting both revisions need has one home.
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.defaults.v9")
    message(STATUS "flight_computer: sdkconfig overlay sdkconfig.defaults.v9 (shared with V9, comments only — boot NOR keeps the base 8 MB declaration, #916)")
    # U3 on the V10 is a QST QMC5883P (0x2C, no DRDY), where the V9 fits an ST
    # IIS2MDC. The same seam the Beetle V1 used; config.h refuses a V10 build
    # without it, and the board rotation is board_v10.h's
    # MAG_ROT_Z_DEG_QMC5883P (#1590, #1593).
    add_compile_definitions(TR_MAG_DRIVER_QMC5883P=1)
    message(STATUS "flight_computer: magnetometer driver QMC5883P (TR_MAG_DRIVER_QMC5883P=1)")
elseif(TR_BOARD_V9)
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.defaults.v9")
    # V9 fits an ST IIS2MDC. This image asks for either chip at boot (#1590),
    # which it needed while V10's QMC5883P shared the V9 header; V10 has its
    # own build above since #1593.
    add_compile_definitions(TR_MAG_DRIVER_AUTO=1)
    message(STATUS "flight_computer: magnetometer driver auto (IIS2MDC or QMC5883P, TR_MAG_DRIVER_AUTO=1)")
    message(STATUS "flight_computer: sdkconfig overlay sdkconfig.defaults.v9 (comments only since #916 — boot NOR keeps the base 8 MB declaration, sized to the partition table)")
endif()
# A V9 or a V8 flying a Septentrio mosaic-G5 on J1 instead of its u-blox
# carrier (`idf.py -B build_v9_rawnav -DTR_BOARD_V9=1 -DTR_GNSS_MOSAIC=1 build`,
# the Goblin's, or `-B build_v8_rawnav -DTR_BOARD_V8=1 -DTR_GNSS_MOSAIC=1`;
# docs/builds/v9-mosaic-rawnav.md names the configuration). The same seam as
# TR_GNSS_DRIVER_PX1105R on the Tinker-Beetle V2: the driver is the build's
# choice, and config.h refuses it on any other board. The V8's J1 is
# the V9's (the receiver's UART on GPIO3/GPIO4, its 1PPS on pin 5 = GPIO2), so
# the harness lands the same way on both. Its own overlay puts the UART
# interrupt in IRAM: at 2 Mbaud the RX FIFO lasts 0.64 ms, shorter than a
# flash write keeps a cache-dependent interrupt waiting.
#
# sdkconfig.defaults.rawnav turns the in-package PSRAM on, for the raw-GNSS
# navigation filter this image runs (#1600 on the mosaic): it does not fit in
# internal RAM. Only this image takes it -- the V9 and V8 auto images also take
# sdkconfig.defaults.mosaic, so PSRAM cannot go there -- and
# -DTR_RAW_GNSS_SHADOW=0 builds the mosaic image without the filter and
# without PSRAM, as every board flew before (sdkconfig.defaults, #851).
# main/CMakeLists.txt checks the resolved sdkconfig against this rule: a build
# dir's sdkconfig keeps CONFIG_SPIRAM=y once this overlay has written it.
if(TR_GNSS_MOSAIC)
    if(NOT TR_BOARD_V9 AND NOT TR_BOARD_V8)
        message(FATAL_ERROR "TR_GNSS_MOSAIC is for the V9 (-DTR_BOARD_V9=1) or the V8 (-DTR_BOARD_V8=1): their J1 is where the harness lands")
    endif()
    if(TR_GNSS_AUTO)
        message(FATAL_ERROR "TR_GNSS_MOSAIC and TR_GNSS_AUTO are both on: the mosaic-only image or the image that finds either receiver, not both")
    endif()
    add_compile_definitions(TR_GNSS_DRIVER_MOSAIC=1)
    # The V8 (legacy) sets no defaults list of its own: start it from the base
    # file, as the auto image below does, or the overlays alone would replace
    # it and the build lose its P4 target.
    if(NOT SDKCONFIG_DEFAULTS)
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    endif()
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.mosaic")
    if(NOT DEFINED TR_RAW_GNSS_SHADOW OR TR_RAW_GNSS_SHADOW)
        list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.rawnav")
        # The receiver sends every GPS, Galileo and BeiDou ephemeris it
        # tracks, ~50 satellites over a 2-4 h pad wait: the raw-GNSS filter's
        # store holds 128 (the default is 64). Project-wide, before project(),
        # so TR_GNSSRaw, TR_RawGnssShadow and main lay the pool out alike;
        # main.cpp checks at boot that they did (ephCapacityAgrees).
        add_compile_definitions(TR_EPH_CAPACITY=128)
        message(STATUS "flight_computer: GNSS driver Septentrio mosaic-G5 (TR_GNSS_DRIVER_MOSAIC=1), overlays sdkconfig.defaults.mosaic + sdkconfig.defaults.rawnav (PSRAM on)")
        message(STATUS "flight_computer: raw-GNSS NAVIGATION filter; GpsInsEKF not instantiated (ephemeris store 128)")
    else()
        message(STATUS "flight_computer: GNSS driver Septentrio mosaic-G5 (TR_GNSS_DRIVER_MOSAIC=1), overlay sdkconfig.defaults.mosaic (TR_RAW_GNSS_SHADOW=0: no raw-GNSS filter, PSRAM off)")
    endif()
endif()
# The V10 flying TinkerRocket's gnss-sdr-dev board with the raw-GNSS filter as
# its one navigation filter (`idf.py -B build_v10_sdr -DTR_BOARD_V10=1
# -DTR_GNSS_SDR=1 build`; docs/plans/sdr-raw-filter-plan.md): the board's
# driver alone in the GNSS slot, no probing (TR_GNSS_DRIVER_SDR, as
# TR_GNSS_DRIVER_MOSAIC is the mosaic's), the filter on its 100 Hz MSM7, its
# ephemerides and its fix, GpsInsEKF not built in. Like the mosaic-only image
# it takes the mosaic's overlay (the UART interrupt in IRAM, 2 Mbaud) and the
# PSRAM overlay with 128 ephemerides; it is that filter or nothing
# (config.h refuses -DTR_RAW_GNSS_SHADOW=0 or -DTR_RAW_GNSS_PRIMARY=0 with it).
# The auto image (-DTR_BOARD_V10=1 alone) stays the image that finds any
# receiver and flies GpsInsEKF beside the board.
if(TR_GNSS_SDR)
    if(NOT TR_BOARD_V10)
        message(FATAL_ERROR "TR_GNSS_SDR is for the V10 (-DTR_BOARD_V10=1): the board flies on its J1")
    endif()
    if(TR_GNSS_AUTO OR TR_GNSS_MOSAIC)
        message(FATAL_ERROR "TR_GNSS_SDR and TR_GNSS_AUTO or TR_GNSS_MOSAIC are both on: the gnss-sdr-dev image, the auto image or the mosaic-only image, one of them")
    endif()
    if((DEFINED TR_RAW_GNSS_SHADOW AND NOT TR_RAW_GNSS_SHADOW) OR (DEFINED TR_RAW_GNSS_PRIMARY AND NOT TR_RAW_GNSS_PRIMARY))
        message(FATAL_ERROR "TR_GNSS_SDR is the raw-GNSS filter's image: it flies that filter alone (no -DTR_RAW_GNSS_SHADOW=0 or -DTR_RAW_GNSS_PRIMARY=0); the auto image flies GpsInsEKF beside the board")
    endif()
    add_compile_definitions(TR_GNSS_DRIVER_SDR=1)
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.mosaic" "sdkconfig.defaults.rawnav")
    # The board sends every GPS, Galileo and BeiDou ephemeris it holds, again
    # every 30 s: the store holds 128, as the mosaic-only image's (main.cpp
    # checks at boot that every component laid the pool out alike).
    add_compile_definitions(TR_EPH_CAPACITY=128)
    message(STATUS "flight_computer: GNSS driver gnss-sdr-dev alone (TR_GNSS_DRIVER_SDR=1), overlays sdkconfig.defaults.mosaic + sdkconfig.defaults.rawnav (PSRAM on)")
    message(STATUS "flight_computer: raw-GNSS NAVIGATION filter on the gnss-sdr-dev board; GpsInsEKF not instantiated (ephemeris store 128)")
endif()
# A V9 flying a SkyTraq PX1105R carrier on J1 in place of the mosaic-G5
# (`idf.py -B build_v9_px1105r -DTR_BOARD_V9=1 -DTR_GNSS_PX1105R=1 build`;
# hardware/gnss-px1105r-18mm-hv, its J3 on the V9's J1), or a V10 with the
# same carrier (-DTR_BOARD_V10=1; its J1 is the V9's net for net), with the mosaic
# image's raw-GNSS navigation filter (main.cpp's TR_RAW_NAV_P4). The same seam
# as TR_GNSS_MOSAIC: the driver is the build's choice
# (TR_Sensor_Collector's TR_GNSS_DRIVER_PX1105R), and config.h refuses it on
# any other board -- only the V9's J1 has been checked for this carrier, whose
# J3 pin 5 is the receiver's RXD2 (an input: no 1PPS, the pin never touched).
# The receiver runs at 921600 baud, so its UART interrupt goes in IRAM as the
# mosaic's does (sdkconfig.defaults.mosaic: at 921600 the 128-byte RX FIFO
# lasts 1.4 ms, under a flash write's wait), and the raw-GNSS filter takes
# PSRAM and the 128-entry ephemeris store as the mosaic image's
# (sdkconfig.defaults.rawnav; main/CMakeLists.txt checks the resolved
# sdkconfig). -DTR_RAW_GNSS_SHADOW=0 builds it without the filter (GpsInsEKF
# alone, PSRAM off).
if(TR_GNSS_PX1105R)
    if(NOT TR_BOARD_V9 AND NOT TR_BOARD_V10 AND NOT TR_BOARD_M2)
        message(FATAL_ERROR "TR_GNSS_PX1105R is for the V9 or V10 (-DTR_BOARD_V9=1 or -DTR_BOARD_V10=1): only their J1 has been checked for the PX1105R carrier (the Tinker-Beetle V2, -DTR_BOARD_M2=1, takes it by itself)")
    endif()
    if(TR_GNSS_MOSAIC)
        message(FATAL_ERROR "TR_GNSS_PX1105R and TR_GNSS_MOSAIC are both on: one GNSS receiver per image")
    endif()
    if(TR_GNSS_SDR)
        message(FATAL_ERROR "TR_GNSS_PX1105R and TR_GNSS_SDR are both on: one GNSS receiver per image")
    endif()
    if(TR_GNSS_AUTO)
        message(FATAL_ERROR "TR_GNSS_PX1105R and TR_GNSS_AUTO are both on: the PX1105R image or the image that finds the u-blox or the mosaic, not both")
    endif()
    add_compile_definitions(TR_GNSS_DRIVER_PX1105R=1)
    if(NOT SDKCONFIG_DEFAULTS)
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    endif()
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.mosaic")
    if(NOT DEFINED TR_RAW_GNSS_SHADOW OR TR_RAW_GNSS_SHADOW)
        # The P4's PSRAM overlay (hex, 200 MHz). Not on the Tinker-Beetle V2:
        # its ESP32-S3 has quad PSRAM, which sdkconfig.defaults.m2 already
        # turns on, and the P4's mode and speed would undo that.
        if(NOT TR_BOARD_M2)
            list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.rawnav")
        endif()
        # The receiver sends every GPS, Galileo and BeiDou ephemeris it
        # tracks, as the mosaic's: the store holds 128, laid out alike by
        # every component (main.cpp checks at boot, ephCapacityAgrees).
        add_compile_definitions(TR_EPH_CAPACITY=128)
        message(STATUS "flight_computer: GNSS driver SkyTraq PX1105R (TR_GNSS_DRIVER_PX1105R=1), overlay sdkconfig.defaults.mosaic (UART ISR in IRAM), PSRAM on")
        message(STATUS "flight_computer: raw-GNSS NAVIGATION filter; GpsInsEKF not instantiated (ephemeris store 128)")
    else()
        message(STATUS "flight_computer: GNSS driver SkyTraq PX1105R (TR_GNSS_DRIVER_PX1105R=1), overlay sdkconfig.defaults.mosaic (TR_RAW_GNSS_SHADOW=0: no raw-GNSS filter, PSRAM off)")
    endif()
endif()
# The V9 and V10 images find their GNSS receiver at boot: the stock u-blox
# SAM-M10Q carrier, the mosaic-G5 harness or TinkerRocket's gnss-sdr-dev
# board, all on J1 (TR_Sensor_Collector's TR_GNSS_DRIVER_AUTO,
# gnss_auto_driver.h). On for the V9 and V10 unless -DTR_GNSS_AUTO=0, which
# builds the u-blox-only image every V9 and V10 flew before; -DTR_GNSS_MOSAIC=1
# builds the V9's mosaic-only one. Since 2026-12-11 the V9's and V10's default
# is the one image below; this auto image is -DTR_GNSS_AUTO_RAW=0. It takes the mosaic's overlay too, because
# it may find the mosaic or the gnss-sdr-dev board: at 2 Mbaud the UART
# interrupt has to run through flash writes (gnss_auto_driver.cpp refuses a
# build dir whose sdkconfig predates it). -DTR_BOARD_V8=1 -DTR_GNSS_AUTO=1 builds it for a V8
# as well, on request: the V8's J1 is the V9's (the SAM-M10Q carrier's UART on
# GPIO3/GPIO4, the mosaic's 1PPS on pin 5 = GPIO2), so one V8 image flies
# either receiver. The V8's default build stays u-blox-only. Neither auto
# image takes sdkconfig.defaults.rawnav: they fly GpsInsEKF, PSRAM off.
# One image for every receiver on a V9's or V10's J1, flying the raw-GNSS
# filter on each one that gives measurements -- the mosaic-G5, the PX1105R
# carrier, the gnss-sdr-dev board -- and GpsInsEKF on the u-blox SAM-M10Q,
# chosen at boot (`idf.py -B build_v10_one -DTR_BOARD_V10=1
# -DTR_GNSS_AUTO_RAW=1 build`; docs/plans/gnss-one-image-plan.md). It is the
# auto image below (TR_GNSS_DRIVER_AUTO) with the PX1105R looked for too, the
# three raw receivers' raw outputs compiled in (TR_GNSS_AUTO_RAW), and the
# raw-GNSS filter's PSRAM overlay and 128-entry ephemeris store besides the
# mosaic's overlay. Its filter is the raw-GNSS filter or GpsInsEKF, never both
# (config.h TR_RAW_NAV_AUTO). The V9's and V10's default since 2026-12-11 (set
# near the top of this file). Flown 2026-11-21 with the gnss-sdr-dev board, run
# on the rig with it (replay: -DTR_SIM_REPLAY_BLOB), and run on the bench with
# the PX1105R carrier; not yet run with the mosaic-G5. Before flying any
# receiver but the gnss-sdr-dev board, boot with it once and check the
# console's "GNSS auto:" line names it.
if(TR_GNSS_AUTO_RAW)
    if(NOT TR_BOARD_V9 AND NOT TR_BOARD_V10)
        message(FATAL_ERROR "TR_GNSS_AUTO_RAW is for the V9 or V10 (-DTR_BOARD_V9=1 or -DTR_BOARD_V10=1): its J1 takes every receiver")
    endif()
    if(TR_GNSS_MOSAIC OR TR_GNSS_SDR OR TR_GNSS_PX1105R)
        message(FATAL_ERROR "TR_GNSS_AUTO_RAW finds its receiver at boot: not with -DTR_GNSS_MOSAIC, -DTR_GNSS_SDR or -DTR_GNSS_PX1105R")
    endif()
    if(DEFINED TR_GNSS_AUTO AND NOT TR_GNSS_AUTO)
        message(FATAL_ERROR "TR_GNSS_AUTO_RAW is the auto image with the raw-GNSS filter: not with -DTR_GNSS_AUTO=0")
    endif()
    if((DEFINED TR_RAW_GNSS_SHADOW AND NOT TR_RAW_GNSS_SHADOW) OR (DEFINED TR_RAW_GNSS_PRIMARY AND NOT TR_RAW_GNSS_PRIMARY))
        message(FATAL_ERROR "TR_GNSS_AUTO_RAW flies the raw-GNSS filter on the raw receivers: not with -DTR_RAW_GNSS_SHADOW=0 or -DTR_RAW_GNSS_PRIMARY=0 (the auto image flies GpsInsEKF alone)")
    endif()
    set(TR_GNSS_AUTO ON)
    # Every ephemeris each raw receiver sends, as their own images hold them
    add_compile_definitions(TR_GNSS_AUTO_RAW=1 TR_EPH_CAPACITY=128)
    # The V10's J1 is wired one way: the u-blox driver's swapped-wire search
    # (for older boards' wiring) would drive J1 pin 2, the gnss-sdr-dev
    # board's TX, against the board whenever its search runs with the board
    # silent (the rig owner's #1705 review, 2026-11-15)
    if(TR_BOARD_V10)
        add_compile_definitions(TR_GNSS_UBLOX_NO_SWAP=1)
    endif()
    # Bench (-DTR_BENCH_GNSS_HINT=<GNSS_TYPE_*>, 0 for none): the receiver
    # found last boot forced each boot, so the rig reaches that hint's path
    # with the board on J1 (TR_GNSSAuto::rememberedType). Marked -bench.
    if(DEFINED TR_BENCH_GNSS_HINT)
        add_compile_definitions(TR_BENCH_GNSS_HINT=${TR_BENCH_GNSS_HINT})
        message(WARNING "TR_BENCH_GNSS_HINT=${TR_BENCH_GNSS_HINT} -- the receiver found last boot forced every boot (bench): never fly it")
    endif()
endif()
if(DEFINED TR_BENCH_GNSS_HINT AND NOT TR_GNSS_AUTO_RAW)
    message(FATAL_ERROR "TR_BENCH_GNSS_HINT is for the one image (-DTR_GNSS_AUTO_RAW=1)")
endif()
# The L5 band from the PX1105R (main/config.h): its GPS L5, Galileo E5a and
# BeiDou B2a cells handed to the raw-GNSS filter. On since 2026-12-21, the
# owner's call, wherever the PX1105R's raw-GNSS filter is built (the PX1105R
# image, the Tinker-Beetle V2's, and the one image); -DTR_RAW_L5=0 turns it
# off (and with it the L5-band codes' rows, TR_RAW_L5_PR). Set here and not in
# config.h because the PX1105R driver, a component, reads it too; here and not
# above because the receiver's choice is only final by this line.
if(NOT DEFINED TR_RAW_L5)
    if((TR_GNSS_PX1105R AND (NOT DEFINED TR_RAW_GNSS_SHADOW OR TR_RAW_GNSS_SHADOW)) OR TR_GNSS_AUTO_RAW)
        set(TR_RAW_L5 1)
    endif()
elseif(NOT TR_RAW_L5 AND DEFINED TR_RAW_L5_PR AND TR_RAW_L5_PR)
    message(FATAL_ERROR "TR_RAW_L5_PR=1 needs the PX1105R's L5 band handed over: not with -DTR_RAW_L5=0")
endif()
if(DEFINED TR_RAW_L5)
    add_compile_definitions(TR_RAW_L5=${TR_RAW_L5})
    message(STATUS "TR_RAW_L5=${TR_RAW_L5} -- the L5 band from the PX1105R")
endif()
if(NOT DEFINED TR_GNSS_AUTO AND (TR_BOARD_V9 OR TR_BOARD_V10) AND NOT TR_GNSS_MOSAIC AND NOT TR_GNSS_SDR AND NOT TR_GNSS_PX1105R)
    set(TR_GNSS_AUTO ON)
endif()
if(TR_GNSS_AUTO)
    if(NOT TR_BOARD_V9 AND NOT TR_BOARD_V10 AND NOT TR_BOARD_V8)
        message(FATAL_ERROR "TR_GNSS_AUTO is for the V9 (-DTR_BOARD_V9=1), the V10 (-DTR_BOARD_V10=1) or the V8 (-DTR_BOARD_V8=1): their J1 takes any of the receivers")
    endif()
    add_compile_definitions(TR_GNSS_DRIVER_AUTO=1)
    # The V8 (legacy) sets no defaults list of its own: start it from the base
    # file, or the overlay alone would replace it and the build lose its P4
    # target.
    if(NOT SDKCONFIG_DEFAULTS)
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    endif()
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.mosaic")
    if(TR_GNSS_AUTO_RAW)
        list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.rawnav")
        message(STATUS "flight_computer: GNSS driver auto with raw navigation (u-blox, mosaic-G5, PX1105R or gnss-sdr-dev, found at boot: TR_GNSS_DRIVER_AUTO=1 TR_GNSS_AUTO_RAW=1), overlays sdkconfig.defaults.mosaic + sdkconfig.defaults.rawnav (PSRAM on)")
        message(STATUS "flight_computer: navigation filter chosen at boot: the raw-GNSS filter on a mosaic-G5, PX1105R or gnss-sdr-dev board, GpsInsEKF on the u-blox (ephemeris store 128)")
    else()
    message(STATUS "flight_computer: GNSS driver auto (u-blox, mosaic-G5 or gnss-sdr-dev, found at boot: TR_GNSS_DRIVER_AUTO=1), overlay sdkconfig.defaults.mosaic")
    endif()
elseif((TR_BOARD_V9 OR TR_BOARD_V10) AND NOT TR_GNSS_MOSAIC AND NOT TR_GNSS_SDR AND NOT TR_GNSS_PX1105R)
    message(STATUS "flight_computer: GNSS driver u-blox only (-DTR_GNSS_AUTO=0)")
endif()
# The Tinker-Beetle V2's boot flash, last of all its overlays (see the M2
# branch above, and sdkconfig.defaults.flash4mb).
if(TR_BOARD_M2)
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.flash4mb")
    message(STATUS "flight_computer: overlay sdkconfig.defaults.flash4mb (4 MB boot flash in the package, partitions_4mb.csv)")
endif()
set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# The Tinker-Beetle's flight computer has a lock file of its own. The component
# manager writes the build's chip target into the lock at every configure, and
# dependencies.lock is the ESP32-P4's: an M2 build rewrote that tracked file to
# `target: esp32s3`, which left the checkout modified, so the next configure in
# it (this project's or another's) was stamped -dirty, and this one's flights
# said fw_dirty (see the version stamp, above). dependencies.lock.esp32s3 is
# dependencies.lock with the other target and must stay so
# (tests/unit/test_fw_dirty_stamp_wiring.py compares them). To change a
# dependency, run `idf.py update-dependencies` from a P4 build folder, never
# from build_m2: there it deletes dependencies.lock, writes none back and
# leaves this board's lock as it was. Then write this board's lock from the
# P4's (CONTRIBUTING.md has the line).
if(TR_BOARD_M2)
    idf_build_set_property(DEPENDENCIES_LOCK "dependencies.lock.esp32s3")
endif()
project(flight_computer)
