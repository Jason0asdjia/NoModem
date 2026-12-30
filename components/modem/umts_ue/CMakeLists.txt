# umts_ue: the 3G phone behind lte_netif (CONFIG_LTE_RADIO_3G): umts_phone.c. The transmit code is there only with CONFIG_LTE_NETIF_ALLOW_TX.
set(srcs "umts_phone.c" "umts_si.c" "umts_fach.c" "umts_tx.c")
if(CONFIG_LTE_NETIF_ALLOW_TX)
  list(APPEND srcs "umts_fire.c")
endif()
idf_component_register(SRCS ${srcs} INCLUDE_DIRS "include" PRIV_INCLUDE_DIRS "." "../../common/lte_phy" "../phy10"
                       REQUIRES umts lte_ue lte_phy lte_sec esp_sdr sdr_os esp_timer)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -fno-strict-aliasing -Werror=frame-larger-than=2048)
