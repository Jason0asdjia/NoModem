set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)
set(nb ${repo}/components/tower/nb)
set(enb ${repo}/components/tower/enb)
set(phy ${repo}/components/common/lte_phy)
# The cell (components/tower/nb: no component of its own) with the 4G cell's channel coding and core.
idf_component_register(SRCS "app_main.c" "${nb}/nb_dl.c" "${nb}/nb_wave.c" "${nb}/nb_pie.S" "${nb}/nb_ul.c" "${nb}/nb_site.c" "${enb}/enb_code.c"
                       INCLUDE_DIRS "."
                       REQUIRES core lte_sec lte_phy esp_sdr sdr_os board_xtal esp_timer heap esp_phy)
target_include_directories(${COMPONENT_LIB} PRIVATE ${nb} ${enb} ${phy} ${repo}/components/common/esp_sdr/src)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -fno-strict-aliasing)
