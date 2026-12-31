# nb_cell: the ESP32-S3 as a small NB-IoT test cell, band 1 (main/app_main.c). NB_CELL_LAB=1 in the environment at configure time adds
# sdkconfig.lab (the radio may transmit: the cabled, shielded lab only).
cmake_minimum_required(VERSION 3.22)
set(side tower)
if("$ENV{NB_CELL_LAB}" STREQUAL "1")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab")
endif()
include(${CMAKE_CURRENT_LIST_DIR}/../project.cmake)
# The devices' packets go to a PC program and back (components/tower/core/tower_host.h), 576 bytes at most, 0.5 s: with what is around them in NB-IoT 608.
idf_build_set_property(COMPILE_DEFINITIONS "TOWER_HOST=1;TOWER_HOST_HEAD=32" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-US3_LTE_RLC_SDU_BYTES;-DS3_LTE_RLC_SDU_BYTES=608" APPEND)
idf_build_set_property(COMPILE_DEFINITIONS "SDR_CONSOLE_GONE_US=2000" APPEND)	# a full port may hold a task for 2 ms, not for 500
project(nb_cell)
