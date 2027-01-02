set(core ${CMAKE_CURRENT_LIST_DIR}/../../../components/tower/core)
idf_component_register(SRCS "app_main.c" "../../phone_shell.c" "../../lab_shell.c" "${core}/tower_host.c" INCLUDE_DIRS "../.."
                       REQUIRES dect dect_ue lte_netif lte_ue lte_sec esp_sdr sdr_os board_xtal nvs_flash esp_netif esp_event lwip)
target_include_directories(${COMPONENT_LIB} PRIVATE ${core})
# The cells' way to a PC, for packets of 1,280 bytes behind two of its own.
target_compile_definitions(${COMPONENT_LIB} PRIVATE TOWER_HOST=1 S3_LTE_RLC_SDU_BYTES=1282)
set(stamped ../../phone_shell.c)
include(${CMAKE_CURRENT_LIST_DIR}/../../build_stamp.cmake)
