# dect: the ESP32-S3 as either side of a DECT NR+ link (main/app_main.c). DECT_LAB=1 in the environment adds sdkconfig.lab (the radio may
# transmit: the cabled, shielded lab only).
cmake_minimum_required(VERSION 3.22)
set(side modem)
if("$ENV{DECT_LAB}" STREQUAL "1")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab")
endif()
include(${CMAKE_CURRENT_LIST_DIR}/../project.cmake)
# The radio's core may write a line: a full port holds it for 2 ms, not for 500.
idf_build_set_property(COMPILE_DEFINITIONS "SDR_CONSOLE_GONE_US=2000" APPEND)
project(dect)
