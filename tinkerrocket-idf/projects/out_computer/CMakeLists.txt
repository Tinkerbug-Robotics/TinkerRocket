cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components")
# out_computer doesn't use flight stabilization — exclude both the real submodule and
# the stub so neither ends up in the component list.
set(EXCLUDE_COMPONENTS "TR_FlightStabilization TR_FlightStabilization_Stub")

# Embed git short-sha + build timestamp into the firmware image header
# (esp_app_desc.version), max 32 chars. Read at runtime via
# esp_app_get_description()->version and surfaced in BLE config_identity's
# "fw" field. See docs/plans/08-ota-firmware-update.md §3.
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
# `git diff`, not `git diff-index`, as in flight_computer: diff-index goes by a
# file's timestamp, and calls a tracked file that was written back with the
# same content changed until something refreshes the index. Asked about
# tinkerrocket-idf alone (../.. from this folder), also as in flight_computer:
# nothing outside it is compiled into an image.
execute_process(
    COMMAND git diff --quiet HEAD -- ../..
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    RESULT_VARIABLE TR_GIT_DIRTY_CODE
    OUTPUT_QUIET ERROR_QUIET
)
if(NOT TR_GIT_DIRTY_CODE EQUAL 0)
    set(TR_GIT_SHA "${TR_GIT_SHA}-dirty")
endif()
string(TIMESTAMP TR_BUILD_DATE "%Y%m%d-%H%M" UTC)
# Board revision marker (#411): V8/V9 builds are identifiable from the app
# version string (BLE config_identity "fw" field, boot log, OTA metadata), so
# an image can be traced back to the board it was built for. Since #822 that
# matters at runtime and not only for provenance: the two select different
# headers (V9/V10 has no MRAM), so a "-v8" image on V9 hardware is a real
# misconfiguration, not just a mislabel.
# TR_BOARD_M2 is the Tinker-Beetle V3: "-m3", the board, not the flag. A board
# still running an older "-m2" image takes its first "-m3" one over USB: the
# OTA receiver compares the whole suffix.
# TR_MANTIS_V11 (with TR_BOARD_V10) is the Tinker-Mantis V11 (#1595): "-v11",
# so the OTA receiver refuses a V10 image on a V11 (8 MB declared on a 4 MB
# part, and CNVR on the ALERT that holds its arm off) and a V11 image on a V10.
# The V9 and V10 keep their own images and suffixes.
if(TR_BOARD_M2)
    set(TR_BOARD_SUFFIX "-m3")
elseif(TR_BOARD_V10 AND TR_MANTIS_V11)
    set(TR_BOARD_SUFFIX "-v11")
elseif(TR_BOARD_V10)
    set(TR_BOARD_SUFFIX "-v10")
elseif(TR_BOARD_V9)
    set(TR_BOARD_SUFFIX "-v9")
elseif(TR_BOARD_V8)
    set(TR_BOARD_SUFFIX "-v8")
elseif(TR_BOARD_V5)
    set(TR_BOARD_SUFFIX "-v5")
else()
    set(TR_BOARD_SUFFIX "")
endif()
# Bench-debug marker: a TR_OC_BENCH_DEBUG image keeps light sleep off for the
# whole session (see main/CMakeLists.txt), so it draws ~22 mA instead of ~1 mA.
# Stamping it here makes that visible everywhere the version travels — boot
# log, BLE config_identity "fw", the app's Firmware screen, OTA metadata — so
# one can't end up on a rocket unnoticed.
#
# esp_app_desc.version is 32 bytes, and "<sha>-dirty-bench+<date>" overflows it
# — the suffixes come BEFORE the timestamp deliberately, so the safety marker
# always survives and only the build date gets clipped.
if(TR_OC_BENCH_DEBUG)
    set(TR_BENCH_SUFFIX "-bench")
else()
    set(TR_BENCH_SUFFIX "")
endif()
# Config-drop test hook (#1112 / #1231 bench): `-DTR_TEST_CFG_DROP=1` builds the
# BLE cmd-200 hook that drops config frames to the FC on demand. Stamped for the
# same reason as -bench: a bench log must never be mistaken for production.
if(TR_TEST_CFG_DROP)
    set(TR_CFGDROP_SUFFIX "-cfgdrop")
else()
    set(TR_CFGDROP_SUFFIX "")
endif()
set(PROJECT_VER "${TR_GIT_SHA}${TR_BOARD_SUFFIX}${TR_BENCH_SUFFIX}${TR_CFGDROP_SUFFIX}+${TR_BUILD_DATE}")

# #1125: the same board suffix reaches the compiler, so the OTA receiver can
# refuse an image built for a different board. CMake stays the single source of
# truth — a second copy in config.h would drift, and this value decides whether
# a firmware image is installed.
add_compile_definitions(TR_BOARD_OTA_SUFFIX="${TR_BOARD_SUFFIX}")

# Board revision has to reach sdkconfig, not just the compiler (#822): V9/V10
# enables the S3RH2's in-package PSRAM and V7/V8 must NOT, because those boards
# have no PSRAM part and would spend every boot failing to find one. PSRAM is
# all the overlay sets. From 2026-08-24 until #916 it also raised the boot NOR
# declaration to 16 MB for the GD25Q128 V9/V10 carry; since the owner's
# 2026-09-09 decision every project declares the smallest standard size that
# fits its OWN partition table, not the part fitted — 8 MB here, from
# sdkconfig.defaults, on every board — and
# tinkerrocket-idf/tools/check_flash_declarations.py enforces it.
# Under-declaring only costs a V9 the top half of its part plus a harmless
# "Detected size(16384k) larger than ... (8192k)" boot line; over-declaring is
# the direction that boot-loops an 8 MB V7/V8 inside the bootloader, before
# any firmware runs.
#
# Both lines matter. SDKCONFIG_DEFAULTS picks the overlay; SDKCONFIG moves the
# GENERATED config into the build dir, because the default is one shared
# sdkconfig at the project root and IDF does not re-apply defaults to an
# existing one. Without the second line, a root sdkconfig written by a V9 build
# would silently carry CONFIG_SPIRAM into the next V8 build — the same
# stale-cache trap as a wrong -DTR_BOARD_* flag, and just as quiet.
if(TR_BOARD_V9 OR TR_BOARD_V10 OR TR_BOARD_M2)
    # V10 is the same ESP32-S3RH2 as V9 (#1593). M2 (Tinker-Beetle V3) shares
    # the overlay: U15 is an ESP32-S3FH4R2 there, with the same 2 MB of
    # in-package quad PSRAM and its flash in the package, also quad, so the
    # log ring belongs in the same place. The file's V9-specific prose about
    # U13's VCC and WORKLIST M-4 is rocket-computer's history, not the
    # Beetle's; the CONFIG_* lines are what apply here.
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.defaults.v9")
    if(TR_BOARD_M2)
        message(STATUS "out_computer: sdkconfig overlay sdkconfig.defaults.v9 (PSRAM on, QIO flash and a 32 KB I-cache, shared with M2)")
        # The one board whose boot flash is smaller than the base declares: the
        # 4 MB inside its ESP32-S3FH4R2, where rev1 had an external 16 MB
        # NOR. 8 MB on that part is the FATAL direction (the "Boot NOR size"
        # block in sdkconfig.defaults, and docs/board-versioning.md), so M2 takes
        # a second overlay with a partition table that fits 4 MB and the
        # declaration that covers it. LAST in the list: the later file wins, and
        # this one must win over the base's 8 MB and partitions.csv.
        # main.cpp refuses an M2 image without the 4 MB declaration, which is
        # what a build dir configured before this overlay existed still has.
        list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.flash4mb")
        message(STATUS "out_computer: sdkconfig overlay sdkconfig.defaults.flash4mb (4 MB boot flash in the package, partitions_4mb.csv)")
    elseif(TR_BOARD_V10 AND TR_MANTIS_V11)
        # The Tinker-Mantis V11 (#1595): U15 is an ESP32-S3FH4R2, the Beetle's
        # part, and the V10's U13 NOR is gone, so it boots from the 4 MB
        # in the package and takes the same second overlay, LAST for the same
        # reason. main.cpp refuses a V11 image without the 4 MB declaration.
        message(STATUS "out_computer: sdkconfig overlay sdkconfig.defaults.v9 (PSRAM on, QIO flash and a 32 KB I-cache, shared with V11)")
        list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.defaults.flash4mb")
        message(STATUS "out_computer: sdkconfig overlay sdkconfig.defaults.flash4mb (4 MB boot flash in the package, partitions_4mb.csv)")
    elseif(TR_BOARD_V10)
        message(STATUS "out_computer: sdkconfig overlay sdkconfig.defaults.v9 (PSRAM on, QIO flash and a 32 KB I-cache, shared with V10 — boot NOR keeps the base 8 MB declaration, #916)")
    else()
        message(STATUS "out_computer: sdkconfig overlay sdkconfig.defaults.v9 (PSRAM on, QIO flash and a 32 KB I-cache — boot NOR keeps the base 8 MB declaration, #916)")
    endif()
endif()
set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(out_computer)
