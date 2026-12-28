set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)
set(ue ${repo}/components/modem/umts_ue)
set(uicc ${repo}/third_party/onomondo-uicc)
if(CONFIG_UMTS_PHONE_ALLOW_TX)
  set(fire "${ue}/umts_fire.c")
endif()
# The burst (components/modem/umts_ue: no component of its own), and the soft SIM (components/modem/lte_ue's, without the 4G phone around it).
set(sim ${repo}/components/modem/lte_ue/s3_softsim.c ${uicc}/src/softsim/milenage/milenage.c ${uicc}/src/softsim/milenage/milenage_usim.c)
idf_component_register(SRCS "app_main.c" "${ue}/umts_tx.c" ${fire} ${sim} INCLUDE_DIRS "." REQUIRES umts lte_sec esp_sdr sdr_os board_xtal esp_timer)
target_include_directories(${COMPONENT_LIB} PRIVATE ${ue} ${repo}/components/common/lte_phy ${uicc}/include ${uicc}/src/softsim)
target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_USE_SYSTEM_HEAP)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -fno-strict-aliasing -Werror=frame-larger-than=2048)
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u s3_softsim_authenticate")	# umts, linked after this, wants it
set_source_files_properties(${sim} PROPERTIES COMPILE_OPTIONS "-Wno-pointer-sign")
