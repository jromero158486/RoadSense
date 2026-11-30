add_library(rs_test_support STATIC test_support.cpp)
target_include_directories(rs_test_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rs_test_support PUBLIC rs::core GTest::gtest PRIVATE rs_project_options)
target_compile_definitions(rs_test_support PUBLIC
  RS_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
  RS_FIXTURE_DIR="${PROJECT_SOURCE_DIR}/tests/fixtures")

add_executable(rs_tests
  test_time.cpp
  test_result.cpp
  test_synth.cpp
  test_fixture.cpp
  test_real_kitti.cpp
  io/test_timestamps.cpp
  io/test_oxts.cpp
  io/test_velodyne.cpp
  io/test_calibration.cpp
  io/test_image.cpp
  io/test_drive.cpp
  io/test_corruption_fuzz.cpp
  preprocess/test_geodesy.cpp
  preprocess/test_trajectory.cpp
  preprocess/test_sync.cpp
  preprocess/test_filters.cpp
  geometry/test_rig_projection.cpp
  geometry/test_rectify.cpp
  geometry/test_deskew.cpp
  player/test_player.cpp
  vehicle/test_can_bus.cpp
  test_optimised_equivalence.cpp)
target_link_libraries(rs_tests PRIVATE rs_baseline rs::core rs::io rs::preprocess rs::geometry rs::player rs::synth rs::vehicle rs_test_support
  opencv_core opencv_imgcodecs opencv_calib3d GTest::gtest GTest::gtest_main rs_project_options)

include(GoogleTest)
gtest_discover_tests(rs_tests DISCOVERY_TIMEOUT 60)

find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  add_test(NAME CliContracts
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_cli.py $<TARGET_FILE:roadsense>)
  if(UNIX)
    add_test(NAME CiFailureHandling
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_ci.py)
  endif()
endif()
