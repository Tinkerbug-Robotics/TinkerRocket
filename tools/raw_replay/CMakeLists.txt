cmake_minimum_required(VERSION 3.16)
project(raw_replay C CXX)

# The Beetle's raw-GNSS navigation filter, offline: the firmware's own sources
# (RawGnssShadow, TR_RawGnssEKF, RawMeasBuilder, the LC86G's parser), compiled
# unmodified for the host, driven by raw_replay.cpp from one OC flight log's
# event stream (extract.py). See README.md.
#
# Two binaries from the same sources: raw_replay, with the Beetle's 64-entry
# ephemeris store, and raw_replay_mosaic, with the mosaic-only build's 128
# (TR_EPH_CAPACITY, set build-wide as the flight computer's CMake sets it).
# Each replays either receiver, and says so when it is not the one its store
# was built for.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# SRC_ROOT: the tree whose firmware sources are compiled (default: this one). The options say what that tree
# has; the defaults are this tree's (the design flown since #1637). For an older tree: RAW_REPLAY_OLD=ON before the
# receiver profiles and the carrier (the rig's r20-r26 code, aef947c5), RAW_REPLAY_VCHECK=OFF before the vertical
# check (fc/gnss-heading-fuse 7966f2cb), RAW_REPLAY_LATCH=OFF before its latch (4755f128), RAW_REPLAY_MOSAIC=OFF
# before the mosaic-G5's decoders, the stage's addEphemeris and the unaided switch (fc/v9-raw-primary), RAW_REPLAY_ROT=OFF
# before the turning body's allowances (exp/v9-robust), RAW_REPLAY_DVHDG=OFF before the change check's heading
# allowance for a launch with no magnetometer heading (fc/v9raw-dopp after 357e7021), RAW_REPLAY_ANTENNA=OFF before
# the antenna's offset where it is known (fc/v9-antenna-offset), RAW_REPLAY_BUILD_LITE=OFF before the cheaper epoch
# build (exp/v9-cpu-build; off by itself where the tree has no RawMeasBuilderLite.cpp), RAW_REPLAY_SHARELOS=OFF
# before the shared epoch geometry (exp/v9-cpu-los), RAW_REPLAY_DOPAVG=OFF before the Dopplers in pairs
# (exp/v9-dop-avg), RAW_REPLAY_CAPGOV=OFF before the satellite cap's governor and the profile's slice
# (exp/v9-cap-adapt), RAW_REPLAY_FLIGHT_PROFILE=OFF before the mosaic image's flight profile (fc/v9-1024-candidate; off
# by itself where the tree has no applyMosaicFlightProfile), RAW_REPLAY_MULTIBAND=OFF before the multi-band combiner
# (exp/v9-multiband-eval; off by itself where the tree has no MosaicMultiband.h). DYNMEM and FITGATE are experiments the
# firmware does not carry: build them against a copy with experiments/*.patch applied (README.md).
set(SRC_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." CACHE PATH "the tree whose firmware sources are compiled")
option(RAW_REPLAY_OLD "the firmware tree has no receiver profile or carrier (aef947c5)" OFF)
option(RAW_REPLAY_VCHECK "the firmware tree has the vertical check and the boost window (fc/gnss-heading-fuse 7966f2cb)" ON)
option(RAW_REPLAY_DYNMEM "the firmware tree has the Doppler's settling (rr_dyn_tau_s: experiments/doppler_settling_fade.patch)" OFF)
option(RAW_REPLAY_LATCH "the firmware tree has the vertical check's latch (vert_release_mps)" ON)
option(RAW_REPLAY_FITGATE "the firmware tree has the Dopplers' fit gate (rr_fit_gate: experiments/doppler_fit_gate.patch)" OFF)
option(RAW_REPLAY_MOSAIC "the firmware tree has the mosaic-G5 path (SBF decoders, addEphemeris, att_gnss_off, the raw vote guard)" ON)
option(RAW_REPLAY_DVCHECK "the firmware tree has the Doppler change check (RawGnssShadow::Config::dv_check, exp/v9-dvcheck)" ON)
option(RAW_REPLAY_HDGOBS "the firmware tree has the heading gain by its observability (hdg_obs_mode, exp/v9-observ)" ON)
option(RAW_REPLAY_ROT "the firmware tree has the turning body's allowances (rot_lever_*, att_hold_*: exp/v9-robust)" ON)
option(RAW_REPLAY_DVHDG "the firmware tree has the change check's heading allowance for a launch with no magnetometer heading (dv_hdg_unset_deg)" ON)
option(RAW_REPLAY_ANTENNA "the firmware tree has the antenna's offset where it is known (lever_on, applyAntennaOffset: fc/v9-antenna-offset)" ON)
option(RAW_REPLAY_BUILD_LITE "the firmware tree has the cheaper epoch build (RawMeasBuilder::Config::lite, build_lite: exp/v9-cpu-build)" ON)
option(RAW_REPLAY_SHARELOS "the firmware tree has the shared epoch geometry (share_los, rr_float: exp/v9-cpu-los)" ON)
option(RAW_REPLAY_DOPAVG "the firmware tree has the Dopplers in pairs (rr_pair_avg, averageDopplerPairs: exp/v9-dop-avg)" ON)
option(RAW_REPLAY_CAPGOV "the firmware tree has the satellite cap's governor and the profile's slice (sat_cap_max, epoch_slice_us: exp/v9-cap-adapt)" ON)
if(RAW_REPLAY_OLD AND RAW_REPLAY_MOSAIC)
    message(STATUS "raw_replay: RAW_REPLAY_OLD turns RAW_REPLAY_MOSAIC off")
    set(RAW_REPLAY_MOSAIC OFF)
endif()
if(RAW_REPLAY_OLD AND RAW_REPLAY_DVCHECK)
    set(RAW_REPLAY_DVCHECK OFF)
endif()
if(NOT RAW_REPLAY_DVCHECK AND RAW_REPLAY_DVHDG)
    set(RAW_REPLAY_DVHDG OFF)
endif()
if(NOT RAW_REPLAY_MOSAIC AND RAW_REPLAY_HDGOBS)
    set(RAW_REPLAY_HDGOBS OFF)
endif()
if(RAW_REPLAY_OLD AND RAW_REPLAY_ROT)
    message(STATUS "raw_replay: RAW_REPLAY_OLD turns RAW_REPLAY_ROT off")
    set(RAW_REPLAY_ROT OFF)
endif()
if(NOT RAW_REPLAY_ROT AND RAW_REPLAY_ANTENNA)
    set(RAW_REPLAY_ANTENNA OFF)
endif()
if(NOT RAW_REPLAY_MOSAIC AND RAW_REPLAY_DOPAVG)
    set(RAW_REPLAY_DOPAVG OFF)
endif()
if(NOT RAW_REPLAY_MOSAIC AND RAW_REPLAY_CAPGOV)
    set(RAW_REPLAY_CAPGOV OFF)
endif()
# the multi-band combiner (MosaicMultiband.h: each satellite's other bands in its row's Doppler; offline only, --rr-
# multiband): a tree with the header, the mosaic path and the Dopplers in pairs (it combines both ends of a pair)
option(RAW_REPLAY_MULTIBAND "the firmware tree has the multi-band combiner (MosaicMultiband.h, exp/v9-multiband-eval)" ON)
if(RAW_REPLAY_MULTIBAND AND NOT (RAW_REPLAY_MOSAIC AND RAW_REPLAY_DOPAVG))
    set(RAW_REPLAY_MULTIBAND OFF)
endif()
# the mosaic-only image's flight safeguards in one call (gnss_raw::applyMosaicFlightSafeguards, ReceiverProfileApply.h):
# a tree with all three of the features it sets
option(RAW_REPLAY_MOSAIC_SAFEGUARDS "the firmware tree sets the mosaic's flight safeguards in one call (applyMosaicFlightSafeguards)" ON)
if(RAW_REPLAY_MOSAIC_SAFEGUARDS AND NOT (RAW_REPLAY_MOSAIC AND RAW_REPLAY_DVCHECK AND RAW_REPLAY_HDGOBS AND RAW_REPLAY_ROT))
    message(STATUS "raw_replay: RAW_REPLAY_MOSAIC_SAFEGUARDS off (one of RAW_REPLAY_MOSAIC, DVCHECK, HDGOBS and ROT is "
                   "off): --receiver mosaic will not apply the image's flight safeguards")
    set(RAW_REPLAY_MOSAIC_SAFEGUARDS OFF)
endif()
# the spinning body (the windup study, fc/v9-windup): the carrier wind-up's correction and monitor, the exact attitude
# transition and the change check's lever mode (RawGnssShadow::Config::windup_*, dv_lever_mode;
# RawGnssEKFParams::att_exact)
option(RAW_REPLAY_WINDUP "the firmware tree has the carrier wind-up's switches (windup_k, att_exact, dv_lever_mode)" ON)
if(RAW_REPLAY_WINDUP AND NOT (RAW_REPLAY_MOSAIC AND RAW_REPLAY_DVCHECK AND RAW_REPLAY_ROT))
    set(RAW_REPLAY_WINDUP OFF)
endif()
# the IMU-free descent (fc/raw-descent-mode): RawGnssShadow::Config::descent_imu_free, RawGnssEKFParams::imu_free_*
option(RAW_REPLAY_DESCENT "the firmware tree has the IMU-free descent (descent_imu_free, imu_free_acc_psd, imu_free_vel_sigma)" ON)
if(RAW_REPLAY_DESCENT AND NOT RAW_REPLAY_WINDUP)
    set(RAW_REPLAY_DESCENT OFF)
endif()
set(LIB_DIR "${SRC_ROOT}/tinkerrocket-idf/components")
if(RAW_REPLAY_MULTIBAND AND NOT EXISTS "${LIB_DIR}/TR_GNSSReceiverMosaic_Serial/MosaicMultiband.h")
    message(STATUS "raw_replay: ${SRC_ROOT} has no multi-band combiner (MosaicMultiband.h): RAW_REPLAY_MULTIBAND off")
    set(RAW_REPLAY_MULTIBAND OFF)
endif()
if(RAW_REPLAY_BUILD_LITE AND NOT EXISTS "${LIB_DIR}/TR_GNSSRaw/RawMeasBuilderLite.cpp")
    message(STATUS "raw_replay: ${SRC_ROOT} has no cheaper epoch build (RawMeasBuilderLite.cpp): RAW_REPLAY_BUILD_LITE off")
    set(RAW_REPLAY_BUILD_LITE OFF)
endif()
# the mosaic-only image's flight profile in one call (gnss_raw::applyMosaicFlightProfile, ReceiverProfileApply.h: the
# owner's 10/24 set, the cheaper build, the shared geometry with the Doppler in float, the Dopplers in pairs, 16
# satellites with the cap fixed), applied by --receiver mosaic: a tree that has it (off by itself where its
# ReceiverProfileApply.h has no such call), with the image's safeguards and the three switches it turns on, so
# --build-lite 0, --share-los 0 and --rr-pair-avg 0 each turn their own off
option(RAW_REPLAY_FLIGHT_PROFILE "the firmware tree sets the mosaic image's flight profile in one call (applyMosaicFlightProfile)" ON)
if(RAW_REPLAY_FLIGHT_PROFILE)
    set(_tr_fp "")
    if(EXISTS "${LIB_DIR}/TR_RawGnssShadow/ReceiverProfileApply.h")
        file(STRINGS "${LIB_DIR}/TR_RawGnssShadow/ReceiverProfileApply.h" _tr_fp REGEX "void applyMosaicFlightProfile\\(")
    endif()
    if(NOT _tr_fp)
        message(STATUS "raw_replay: ${SRC_ROOT} has no applyMosaicFlightProfile: RAW_REPLAY_FLIGHT_PROFILE off")
        set(RAW_REPLAY_FLIGHT_PROFILE OFF)
    elseif(NOT (RAW_REPLAY_MOSAIC_SAFEGUARDS AND RAW_REPLAY_BUILD_LITE AND RAW_REPLAY_SHARELOS AND RAW_REPLAY_DOPAVG))
        message(STATUS "raw_replay: RAW_REPLAY_FLIGHT_PROFILE off (one of RAW_REPLAY_MOSAIC_SAFEGUARDS, BUILD_LITE, "
                       "SHARELOS and DOPAVG is off): --receiver mosaic keeps the profile's epoch settings")
        set(RAW_REPLAY_FLIGHT_PROFILE OFF)
    endif()
endif()
# the heading fit under the Doppler change check's latch (heading_fit_latched, --fit-latched; fc/raw-heading-handoff-latch):
# a tree that has it (off by itself where its RawGnssShadow.h has no such setting), with the change check
option(RAW_REPLAY_FITLATCH "the firmware tree's heading fit takes the Dopplers the change check's latch holds (heading_fit_latched)" ON)
if(RAW_REPLAY_FITLATCH)
    set(_tr_fl "")
    if(EXISTS "${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.h")
        file(STRINGS "${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.h" _tr_fl REGEX "bool +heading_fit_latched")
    endif()
    if(NOT _tr_fl)
        message(STATUS "raw_replay: ${SRC_ROOT} has no heading_fit_latched: RAW_REPLAY_FITLATCH off")
        set(RAW_REPLAY_FITLATCH OFF)
    elseif(NOT RAW_REPLAY_DVCHECK)
        set(RAW_REPLAY_FITLATCH OFF)
    endif()
endif()
# one satellite steadily wrong kept from holding the rest out (stuck_sat_guard, --stuck-sat-guard): a tree that has it
# (off by itself elsewhere), with the change check
option(RAW_REPLAY_STUCKSAT "the firmware tree has the guard against one satellite's steady Doppler error (stuck_sat_guard)" ON)
if(RAW_REPLAY_STUCKSAT)
    set(_tr_ss "")
    if(EXISTS "${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.h")
        file(STRINGS "${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.h" _tr_ss REGEX "bool +stuck_sat_guard")
    endif()
    if(NOT _tr_ss)
        message(STATUS "raw_replay: ${SRC_ROOT} has no stuck_sat_guard: RAW_REPLAY_STUCKSAT off")
        set(RAW_REPLAY_STUCKSAT OFF)
    elseif(NOT RAW_REPLAY_DVCHECK)
        set(RAW_REPLAY_STUCKSAT OFF)
    endif()
endif()
# the IMU-free descent's let-in asked of the other satellites (rr_let_in_vote_s, --rr-let-in-vote-s): a tree that has it
option(RAW_REPLAY_LETIN "the firmware tree's Doppler let-in can ask the other satellites (rr_let_in_vote_s)" ON)
if(RAW_REPLAY_LETIN)
    set(_tr_li "")
    if(EXISTS "${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.h")
        file(STRINGS "${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.h" _tr_li REGEX "double +rr_let_in_vote_s")
    endif()
    if(NOT _tr_li)
        message(STATUS "raw_replay: ${SRC_ROOT} has no rr_let_in_vote_s: RAW_REPLAY_LETIN off")
        set(RAW_REPLAY_LETIN OFF)
    endif()
endif()
# the SkyTraq PX1105R's path (--receiver px1105r, skytraq_feed.h): its driver's pure code (SkyTraqBinary, SkyTraqNav,
# Px1105rRawEpoch.h), the LC86G driver's GnssTimeSync it places epochs with, and the PX1105R image's flight profile and
# safeguards (applyPx1105rFlightProfile / applyPx1105rFlightSafeguards) on the mosaic's design: a tree that has them
# all (off by itself elsewhere), with the mosaic's path, its safeguards, its flight profile and the Dopplers in pairs
option(RAW_REPLAY_PX1105R "the firmware tree has the PX1105R's driver code and image profile (--receiver px1105r)" ON)
if(RAW_REPLAY_PX1105R)
    set(_tr_px "")
    if(EXISTS "${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/Px1105rRawEpoch.h" AND
       EXISTS "${LIB_DIR}/TR_RawGnssShadow/ReceiverProfileApply.h")
        file(STRINGS "${LIB_DIR}/TR_RawGnssShadow/ReceiverProfileApply.h" _tr_px REGEX "void applyPx1105rFlightSafeguards\\(")
    endif()
    if(NOT _tr_px)
        message(STATUS "raw_replay: ${SRC_ROOT} has no PX1105R driver code or image profile: RAW_REPLAY_PX1105R off")
        set(RAW_REPLAY_PX1105R OFF)
    elseif(NOT (RAW_REPLAY_MOSAIC AND RAW_REPLAY_MOSAIC_SAFEGUARDS AND RAW_REPLAY_FLIGHT_PROFILE AND RAW_REPLAY_DOPAVG))
        message(STATUS "raw_replay: RAW_REPLAY_PX1105R off (it flies the mosaic image's design: RAW_REPLAY_MOSAIC, "
                       "MOSAIC_SAFEGUARDS, FLIGHT_PROFILE and DOPAVG)")
        set(RAW_REPLAY_PX1105R OFF)
    endif()
endif()
# the PX1105R's ephemerides in the pad context (PadEphRelay.h: the GNSS task encodes each set its driver decoded as
# the RTCM3 message of its system and hands it on to the filter's task): a tree that has it (off by itself
# elsewhere), with the PX1105R's path. Off, a PX1105R replay's own pad context holds only the PEPH frames its events
# file brought, as before.
option(RAW_REPLAY_PADEPH "the firmware tree hands the PX1105R's ephemerides on for the pad context (PadEphRelay.h)" ON)
if(RAW_REPLAY_PADEPH AND NOT RAW_REPLAY_PX1105R)
    set(RAW_REPLAY_PADEPH OFF)
elseif(RAW_REPLAY_PADEPH AND NOT EXISTS "${LIB_DIR}/TR_RawGnssShadow/PadEphRelay.h")
    message(STATUS "raw_replay: ${SRC_ROOT} has no PadEphRelay.h: RAW_REPLAY_PADEPH off")
    set(RAW_REPLAY_PADEPH OFF)
endif()
set(PX_SRC "")
set(PX_INC "")
if(RAW_REPLAY_PX1105R)
    set(PX_SRC
        ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqBinary.cpp
        ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqNav.cpp
        ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/GnssTimeSync.cpp)
    set(PX_INC ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial)
endif()
set(FC_MAIN "${SRC_ROOT}/tinkerrocket-idf/projects/flight_computer/main")
set(SHIM_DIR "${SRC_ROOT}/tests_cpp/host_shim")
# A later tree whose filter needs a source file or include directory this list does not name: its paths, relative
# to SRC_ROOT (';'-separated). bitident.sh builds this file as it was frozen, so a tree that grows is linked here,
# not by editing it.
set(RAW_REPLAY_EXTRA_SRC "" CACHE STRING "more firmware sources, relative to SRC_ROOT")
set(RAW_REPLAY_EXTRA_INC "" CACHE STRING "more include directories, relative to SRC_ROOT")
list(TRANSFORM RAW_REPLAY_EXTRA_SRC PREPEND "${SRC_ROOT}/")
list(TRANSFORM RAW_REPLAY_EXTRA_INC PREPEND "${SRC_ROOT}/")

set(CARRIER_SRC ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssCarrier.cpp ${LIB_DIR}/TR_GNSSRaw/RawMeasCarrier.cpp)
if(RAW_REPLAY_OLD)
    set(CARRIER_SRC "")
endif()
# the cheaper epoch build, linked wherever the tree has it (its builder calls it); --build-lite only with
# RAW_REPLAY_BUILD_LITE
set(LITE_SRC "")
if(EXISTS "${LIB_DIR}/TR_GNSSRaw/RawMeasBuilderLite.cpp")
    set(LITE_SRC ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilderLite.cpp)
endif()
# The mosaic-G5's path: its SBF decoders (the driver's and the GNSS task's), the RINEX reader, and what the flight
# loop's apogee quorum runs on (TR_KinematicChecks, the start's attitude and the magnetic model)
set(MOSAIC_SRC "")
set(MOSAIC_INC "")
if(RAW_REPLAY_MOSAIC)
    set(MOSAIC_SRC
        rinex_nav.cpp
        ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial/SbfMeas.cpp
        ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial/SbfNav.cpp
        ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial/SbfParser.cpp
        ${LIB_DIR}/TR_KinematicChecks/TR_KinematicChecks.cpp
        ${LIB_DIR}/TR_GeoMag/TR_GeoMag.cpp
        ${LIB_DIR}/TR_Orientation/TR_Orientation.cpp)
    set(MOSAIC_INC
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${LIB_DIR}/TR_GNSSReceiverMosaic_Serial
        ${LIB_DIR}/TR_KinematicChecks
        ${LIB_DIR}/TR_GpsInsEKF
        ${LIB_DIR}/TR_GeoMag
        ${LIB_DIR}/TR_Orientation)
    # the gnss-sdr-dev board's path (--receiver sdr): its RTCM3 epochs (SdrRawEpoch.h), placed by the time sync its
    # records' latches build (GnssTimeSync, SdrAid's latchGps) the way the V10 image's driver does (SdrRawFeed.h),
    # where the tree has them
    if(EXISTS "${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrRawFeed.h")
        list(APPEND MOSAIC_SRC ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrRtcm.cpp
                               ${LIB_DIR}/TR_GNSSReceiverSdr_Serial/SdrAid.cpp
                               ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/GnssTimeSync.cpp)
        list(APPEND MOSAIC_INC ${LIB_DIR}/TR_GNSSReceiverSdr_Serial)
        set(RAW_REPLAY_SDR ON)
    else()
        set(RAW_REPLAY_SDR OFF)
        message(STATUS "raw_replay: ${SRC_ROOT} has no gnss-sdr-dev path (SdrRawFeed.h): --receiver sdr off")
    endif()
else()
    set(RAW_REPLAY_SDR OFF)
endif()

function(raw_replay_target name)
    # an optional second argument: another main over the same firmware sources (px_meas_check.cpp)
    set(_main raw_replay.cpp)
    if(ARGC GREATER 1)
        set(_main ${ARGV1})
    endif()
    add_executable(${name} ${_main} ${CARRIER_SRC} ${LITE_SRC} ${MOSAIC_SRC} ${PX_SRC} ${RAW_REPLAY_EXTRA_SRC}
        ${LIB_DIR}/TR_RawGnssShadow/RawGnssShadow.cpp
        ${LIB_DIR}/TR_RawGnssShadow/RawGnssMeasStage.cpp
        ${LIB_DIR}/TR_RawGnssShadow/PadSurvey.cpp
        ${LIB_DIR}/TR_RawGnssShadow/SatJumpCheck.cpp
        ${LIB_DIR}/TR_RawGnssShadow/FixCheck.cpp
        ${LIB_DIR}/TR_RawGnssShadow/EphemerisFrames.cpp
        ${LIB_DIR}/TR_RawGnssShadow/HeadingFit.cpp
        ${LIB_DIR}/TR_RawGnssEKF/TR_RawGnssEKF.cpp
        ${LIB_DIR}/TR_GNSSRaw/eph.c
        ${LIB_DIR}/TR_GNSSRaw/atmo.c
        ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
        ${LIB_DIR}/TR_GNSSRaw/EphemerisStore.cpp
        ${LIB_DIR}/TR_GNSSRaw/RawMeasBuilder.cpp
        ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Lc86Parser.cpp
        ${LIB_DIR}/TR_GNSSReceiverLC86_Serial/Rtcm3Msm.cpp
    )
    target_include_directories(${name} PRIVATE
        ${SHIM_DIR}
        ${LIB_DIR}/TR_RawGnssShadow
        ${LIB_DIR}/TR_RawGnssEKF
        ${LIB_DIR}/TR_GNSSRaw
        ${LIB_DIR}/TR_GNSSRaw/include
        ${LIB_DIR}/TR_GNSSReceiverLC86_Serial
        ${LIB_DIR}/TR_RocketComputerTypes
        ${FC_MAIN}
        ${MOSAIC_INC}
        ${PX_INC}
        ${RAW_REPLAY_EXTRA_INC}
    )
    target_compile_definitions(${name} PRIVATE RAW_REPLAY_OLD=$<BOOL:${RAW_REPLAY_OLD}>
        RAW_REPLAY_VCHECK=$<BOOL:${RAW_REPLAY_VCHECK}>
        RAW_REPLAY_DYNMEM=$<BOOL:${RAW_REPLAY_DYNMEM}>
        RAW_REPLAY_LATCH=$<BOOL:${RAW_REPLAY_LATCH}>
        RAW_REPLAY_FITGATE=$<BOOL:${RAW_REPLAY_FITGATE}>
        RAW_REPLAY_MOSAIC=$<BOOL:${RAW_REPLAY_MOSAIC}>
        RAW_REPLAY_DVCHECK=$<BOOL:${RAW_REPLAY_DVCHECK}>
        RAW_REPLAY_HDGOBS=$<BOOL:${RAW_REPLAY_HDGOBS}>
        RAW_REPLAY_SHARELOS=$<BOOL:${RAW_REPLAY_SHARELOS}>
        RAW_REPLAY_ROT=$<BOOL:${RAW_REPLAY_ROT}>
        RAW_REPLAY_DVHDG=$<BOOL:${RAW_REPLAY_DVHDG}>
        RAW_REPLAY_FITLATCH=$<BOOL:${RAW_REPLAY_FITLATCH}>
        RAW_REPLAY_STUCKSAT=$<BOOL:${RAW_REPLAY_STUCKSAT}>
        RAW_REPLAY_LETIN=$<BOOL:${RAW_REPLAY_LETIN}>
        RAW_REPLAY_ANTENNA=$<BOOL:${RAW_REPLAY_ANTENNA}>
        RAW_REPLAY_BUILD_LITE=$<BOOL:${RAW_REPLAY_BUILD_LITE}>
        RAW_REPLAY_DOPAVG=$<BOOL:${RAW_REPLAY_DOPAVG}>
        RAW_REPLAY_CAPGOV=$<BOOL:${RAW_REPLAY_CAPGOV}>
        RAW_REPLAY_MOSAIC_SAFEGUARDS=$<BOOL:${RAW_REPLAY_MOSAIC_SAFEGUARDS}>
        RAW_REPLAY_FLIGHT_PROFILE=$<BOOL:${RAW_REPLAY_FLIGHT_PROFILE}>
        RAW_REPLAY_WINDUP=$<BOOL:${RAW_REPLAY_WINDUP}>
        RAW_REPLAY_DESCENT=$<BOOL:${RAW_REPLAY_DESCENT}>
        RAW_REPLAY_MULTIBAND=$<BOOL:${RAW_REPLAY_MULTIBAND}>
        RAW_REPLAY_SDR=$<BOOL:${RAW_REPLAY_SDR}>
        RAW_REPLAY_PX1105R=$<BOOL:${RAW_REPLAY_PX1105R}>
        RAW_REPLAY_PADEPH=$<BOOL:${RAW_REPLAY_PADEPH}>)
endfunction()

raw_replay_target(raw_replay)
if(RAW_REPLAY_MOSAIC)
    raw_replay_target(raw_replay_mosaic)
    target_compile_definitions(raw_replay_mosaic PRIVATE TR_EPH_CAPACITY=128)
endif()
# the PX1105R's measurements through the PX1105R image's GNSS task against a known receiver (px_meas_check.cpp), with
# the image's 128-entry store
if(RAW_REPLAY_PX1105R)
    raw_replay_target(px_meas_check px_meas_check.cpp)
    target_compile_definitions(px_meas_check PRIVATE TR_EPH_CAPACITY=128)
endif()
# a synthetic PX1105R session as an OC log holds its sensors (px_synth_log.cpp), for the end-to-end test of the
# PX1105R's ephemerides in the pad context (tests/unit/test_px1105r_pad_eph_replay.py): the driver's decoders and the
# orbit and atmosphere models alone, none of the filter. Only where the tree has the navigation frame fixture it
# takes its satellites from.
if(RAW_REPLAY_PX1105R AND EXISTS "${SRC_ROOT}/tests_cpp/fixtures/skytraq_nav_frames.h")
    add_executable(px_synth_log px_synth_log.cpp
        ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqBinary.cpp
        ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial/SkyTraqNav.cpp
        ${LIB_DIR}/TR_GNSSRaw/RtcmEphemeris.cpp
        ${LIB_DIR}/TR_GNSSRaw/eph.c
        ${LIB_DIR}/TR_GNSSRaw/atmo.c)
    target_include_directories(px_synth_log PRIVATE
        ${SHIM_DIR}
        ${SRC_ROOT}/tests_cpp
        ${LIB_DIR}/TR_GNSSRaw
        ${LIB_DIR}/TR_GNSSRaw/include
        ${LIB_DIR}/TR_GNSSReceiverPX1105R_Serial
        ${LIB_DIR}/TR_RocketComputerTypes)
endif()
