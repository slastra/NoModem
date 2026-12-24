set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)

# The console (app_main.c, on apps/lab_shell.c), the scan (scan.c) and the cell search (pss.c, sss.c, synth.c,
# sib1.c and, for 5G, nr.c: plain C, also built on the PC); nr_scan.c: the 5G scan.
idf_component_register(SRCS "app_main.c" "scan.c" "pss.c" "sss.c" "synth.c" "sib1.c" "nr.c" "nr_scan.c" "light.c" "../../lab_shell.c"
                       INCLUDE_DIRS "." "../.."
                       REQUIRES esp_sdr sdr_os lte_phy lte20 board_xtal esp_timer esp_driver_gpio)
# lte_phy_internal.h (the PHY worker's start) and srsRAN's headers (nr.c) are not in lte_phy's public include folder.
target_include_directories(${COMPONENT_LIB} PRIVATE ${repo}/components/common/lte_phy ${repo}/third_party/srsran/include)
set_source_files_properties(pss.c sss.c synth.c nr.c PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math")
set_source_files_properties(pss.c PROPERTIES COMPILE_DEFINITIONS CS_REF_LEN=NR_PSS_LEN)

# The build stamp (apps/build_stamp.cmake): <build dir>/build_stamp/build_stamp.h, given to app_main.c.
set(stamp_h ${CMAKE_BINARY_DIR}/build_stamp/build_stamp.h)
add_custom_target(lte_build_stamp
  COMMAND ${CMAKE_COMMAND} -DSRC_DIR=${repo} -DOUT=${stamp_h}
          -P ${repo}/apps/build_stamp.cmake
  BYPRODUCTS ${stamp_h}
  COMMENT "Refreshing the build stamp")
add_dependencies(${COMPONENT_LIB} lte_build_stamp)
set_source_files_properties(app_main.c PROPERTIES COMPILE_OPTIONS "-include;${stamp_h}"
                                                  OBJECT_DEPENDS ${stamp_h})
