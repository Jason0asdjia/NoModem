# lte_netif: the LTE link as a standard esp_netif + lwIP interface (raw IPv4, point to point, no ARP), so BSD
# sockets, getaddrinfo, esp_http_client and MQTT run over LTE, used like Wi-Fi (include/lte_netif.h, docs/sockets.md).
# lte_netif.c: the interface and the library's own radio task (lte_netif_start). Radio side: lte_ue_hold
# (components/modem/lte_ue).
# Project settings the radio needs: sdkconfig.lte (add it to SDKCONFIG_DEFAULTS, as apps/lte_sockets does).
idf_component_register(SRCS "lte_netif.c"
                       INCLUDE_DIRS "include"
                       REQUIRES lte_ue esp_netif lwip esp_event
                       PRIV_REQUIRES sdr_os)
# lwIP asks a name server 4 times in 7 s; the first answer after a quiet time can take 10. 8 times in 29 s (copies within 6 s are dropped here).
idf_component_get_property(lwip lwip COMPONENT_LIB)
target_compile_definitions(${lwip} PRIVATE DNS_MAX_RETRIES=8)
