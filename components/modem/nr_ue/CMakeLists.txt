# nr_ue: the 5G phone's radio side: slots on both cores, the random access; nr_hold.c: the phone behind lte_netif (CONFIG_LTE_RADIO_5G).
set(search ../../../apps/cell_scan/main)	# the SSB search is the scanner's
idf_component_register(SRCS "nr_radio.c" "nr_camp.c" "nr_air.c" "nr_access.c" "nr_connect.c" "nr_dci.c" "nr_look.c" "nr_hold.c" "../phy10/prach_gen.c"
                            ${search}/scan.c ${search}/sib1.c ${search}/pss.c ${search}/sss.c ${search}/nr.c ${search}/nr_scan.c ${search}/synth.c
                       INCLUDE_DIRS "include" PRIV_INCLUDE_DIRS "../../common/lte_phy" "../phy10" "${search}"
                       REQUIRES nr nr_l3 lte_ue lte_phy lte20 esp_sdr sdr_os board_xtal esp_partition esp_timer)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
set_source_files_properties(${search}/pss.c ${search}/sss.c ${search}/synth.c ${search}/nr.c PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math")
set_source_files_properties(${search}/pss.c PROPERTIES COMPILE_DEFINITIONS CS_REF_LEN=NR_PSS_LEN)
