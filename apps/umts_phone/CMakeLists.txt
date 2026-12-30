# umts_phone: the 3G phone behind lte_netif, with a console (main/app_main.c). UMTS_PHONE_LAB=1 in the environment adds sdkconfig.lab (the radio may
# transmit: the cabled, shielded lab only); without it no transmit code is in the image, checked after the link.
cmake_minimum_required(VERSION 3.22)
set(side modem)
if("$ENV{UMTS_PHONE_LAB}" STREQUAL "1")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab")
endif()

include(${CMAKE_CURRENT_LIST_DIR}/../project.cmake)
project(umts_phone)

include(${CMAKE_BINARY_DIR}/config/sdkconfig.cmake)
if(NOT CONFIG_LTE_NETIF_ALLOW_TX)
  add_custom_command(TARGET ${CMAKE_PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf> -P ${CMAKE_CURRENT_LIST_DIR}/../cell_scan/no_tx.cmake)
endif()
