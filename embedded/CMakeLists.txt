# C99 ECU library shared by the host and Cortex-M3 firmware.
add_library(rs_ecu STATIC
  src/can.c
  src/crc8.c
  src/e2e.c
  src/monitor.c
  src/filter.c
  src/vehicle_can.c
  src/ecu.c
  src/replay.c)
add_library(rs::ecu ALIAS rs_ecu)
target_include_directories(rs_ecu PUBLIC include)
set_target_properties(rs_ecu PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_link_libraries(rs_ecu PRIVATE rs_c_options)

if(RS_BUILD_TESTS)
  add_executable(rs_ecu_selftest tests/selftest.c tests/selftest_host.c)
  set_target_properties(rs_ecu_selftest PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
  target_link_libraries(rs_ecu_selftest PRIVATE rs::ecu rs_c_options)
  add_test(NAME EcuSelftest.Host COMMAND rs_ecu_selftest)
endif()
