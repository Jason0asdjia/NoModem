# umts_cell: the ESP32-S3 as a small 3G test cell, band 1. One board alone (main/cell.c); or two, in the environment at configure time:
# UMTS_CELL_PART=send (main/cell.c) and UMTS_CELL_PART=hear (main/ear.c, receive only: no transmit code is linked, checked after the link).
# UMTS_CELL_LAB=1 adds sdkconfig.lab (the radio may transmit: the cabled, shielded lab only).
cmake_minimum_required(VERSION 3.22)
set(side tower)
set(part "$ENV{UMTS_CELL_PART}")
if(NOT part)
  set(part alone)
endif()
list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.${part}")
if("$ENV{UMTS_CELL_LAB}" STREQUAL "1" AND NOT part STREQUAL "hear")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab")
endif()

include(${CMAKE_CURRENT_LIST_DIR}/../project.cmake)
# The phones' packets go to a PC program and back (components/tower/core/tower_host.h), 576 bytes at most down: 0.4 s; up to 1,500 up. The sending one of two
# boards has a dedicated channel for them, too (dch.h): 1,200 down, longer blocks, and to make up for their room fewer in store for what comes in.
idf_build_set_property(COMPILE_DEFINITIONS "TOWER_HOST=1" APPEND)
set(packet 578)
set(out 144)	# (at 25 kB/s 70 are on their way)
set(in 192)
if(part STREQUAL "send")
  set(packet 1202)
  set(out 256)
  set(in 128)
  idf_build_set_property(COMPILE_DEFINITIONS "UMTS_BODY=82" APPEND)
endif()
idf_build_set_property(COMPILE_DEFINITIONS "UMTS_PDUS=${out};UMTS_RX_PDUS=${in}" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-US3_LTE_RLC_SDU_BYTES;-DS3_LTE_RLC_SDU_BYTES=${packet}" APPEND)	# tower_attach.h asks for it
idf_build_set_property(COMPILE_DEFINITIONS "SDR_CONSOLE_GONE_US=2000" APPEND)	# a full port may hold a task for 2 ms, not for 500
project(umts_cell)

include(${CMAKE_BINARY_DIR}/config/sdkconfig.cmake)
if(CONFIG_UMTS_CELL_HEAR)
  add_custom_command(TARGET ${CMAKE_PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf> -P ${CMAKE_CURRENT_LIST_DIR}/../cell_scan/no_tx.cmake)
endif()
