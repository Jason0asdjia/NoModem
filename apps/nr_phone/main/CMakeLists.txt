set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)
idf_component_register(SRCS "app_main.c" "../../phone_shell.c" "../../lab_shell.c" INCLUDE_DIRS "." "../.."
                       REQUIRES lte_netif nr_ue esp_netif esp_event lwip sdr_os)

set(stamped ../../phone_shell.c)
include(${repo}/apps/build_stamp.cmake)
