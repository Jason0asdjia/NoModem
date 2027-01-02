# dect_ue: the portable side of a DECT NR+ link behind lte_netif (CONFIG_LTE_RADIO_DECT): dect_phone.c.
idf_component_register(SRCS "dect_phone.c" INCLUDE_DIRS "include" REQUIRES dect lte_ue lte_sec sdr_os board_xtal esp_timer)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
