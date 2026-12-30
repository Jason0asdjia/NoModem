idf_component_register(SRCS "app_main.c" "../../phone_shell.c" "../../lab_shell.c" INCLUDE_DIRS "." "../.."
                       REQUIRES lte_netif umts_ue esp_netif esp_event lwip sdr_os)
set(stamped ../../phone_shell.c)
include(${CMAKE_CURRENT_LIST_DIR}/../../build_stamp.cmake)
