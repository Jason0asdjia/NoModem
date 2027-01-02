# DECT NR+: the physical layer (dect_phy.h), the MAC (dect_mac.h) and one link on the air (dect_link.h).
# The vector kernels are those of the 4G and 5G receivers.
idf_component_register(SRCS "dect_send.c" "dect_hear.c" "dect_mac.c" "dect_ip.c" "dect_link.c" "dect_air.c" INCLUDE_DIRS "include" REQUIRES nr lte_phy esp_sdr PRIV_REQUIRES lte_sec)
target_include_directories(${COMPONENT_LIB} PRIVATE ../nr ../lte_phy ../esp_sdr/src)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -ffast-math)
