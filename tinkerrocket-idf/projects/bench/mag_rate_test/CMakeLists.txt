cmake_minimum_required(VERSION 3.16)

# Bench load for the Tinker-Beetle flight computer: how fast its MMC5983MA
# really measures at each setting. Runs from RAM; see README.md.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../../components/TR_MMC5983MA")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
set(COMPONENTS main)
project(mag_rate_test)
