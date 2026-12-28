# umts: what the 3G cell and the 3G phone share: the layers above the radio (umts_core.h: the cell, umts_ue.h: the phone; each app links only its side), the
# channel coding, and the downlink receiver, which is the phone's and the hearing board's. k9_pie.S, k9_tab.h: made here, by gen_k9.py.
set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)
set(uicc ${repo}/third_party/onomondo-uicc)
set(made ${CMAKE_CURRENT_BINARY_DIR}/k9_pie.S ${CMAKE_CURRENT_BINARY_DIR}/k9_tab.h)
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
  idf_build_get_property(python PYTHON)
  add_custom_command(OUTPUT ${made} COMMAND ${python} ${CMAKE_CURRENT_LIST_DIR}/gen_k9.py ${CMAKE_CURRENT_BINARY_DIR} DEPENDS ${CMAKE_CURRENT_LIST_DIR}/gen_k9.py)
endif()
idf_component_register(SRCS "umts_rrc.c" "umts_link.c" "umts_sec.c" "umts_nas.c" "umts_core.c" "umts_ue.c" "wcdma.c" "dch.c" "wcdma_rx.c" "wcdma_lean16.S" "${CMAKE_CURRENT_BINARY_DIR}/k9_pie.S"
                       INCLUDE_DIRS "include" "${repo}/components/modem/lte_ue" "${repo}/components/tower/core"
                       PRIV_INCLUDE_DIRS "${repo}/components/common/lte_phy" "${uicc}/include" "${uicc}/src/softsim" "${CMAKE_CURRENT_BINARY_DIR}"
                       REQUIRES lte_sec sms esp_sdr)
set_source_files_properties(wcdma.c PROPERTIES OBJECT_DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/k9_tab.h)
target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:C>:-O2> -fno-strict-aliasing -Werror=frame-larger-than=2048)	# (the tasks' stacks are 6 to 16 KB)
