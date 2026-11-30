add_library(rs_core
  core/result.cpp
  core/time.cpp)
add_library(rs::core ALIAS rs_core)
target_include_directories(rs_core PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(rs_core PUBLIC fmt::fmt PRIVATE rs_project_options)

# readers and validation for KITTI raw files.
add_library(rs_io
  io/text.cpp
  io/timestamps.cpp
  io/oxts.cpp
  io/velodyne.cpp
  io/calibration.cpp
  io/image.cpp
  io/drive.cpp)
add_library(rs::io ALIAS rs_io)
target_link_libraries(rs_io
  PUBLIC rs::core Eigen3::Eigen opencv_core
  PRIVATE opencv_imgcodecs rs_project_options)

# Synthetic KITTI-format drive generator (fixtures for tests, CI and the player).
add_library(rs_synth
  synth/world.cpp
  synth/synthetic_drive.cpp)
add_library(rs::synth ALIAS rs_synth)
target_link_libraries(rs_synth
  PUBLIC rs::core Eigen3::Eigen
  PRIVATE opencv_core opencv_imgcodecs rs_project_options)

# preprocessing (time sync, filtering, unit conversion, OXTS -> local ENU trajectory).
add_library(rs_preprocess
  preprocess/units.cpp
  preprocess/geodesy.cpp
  preprocess/trajectory.cpp
  preprocess/sync.cpp
  preprocess/filters.cpp)
add_library(rs::preprocess ALIAS rs_preprocess)
target_link_libraries(rs_preprocess PUBLIC rs::core rs::io Eigen3::Eigen PRIVATE rs_project_options)

# geometry (calibration chain, LiDAR -> camera projection, rectification, deskew).
add_library(rs_geometry
  geometry/rig.cpp
  geometry/camera_model.cpp
  geometry/projection.cpp
  geometry/rectify.cpp
  geometry/deskew.cpp
  geometry/evaluation.cpp)
add_library(rs::geometry ALIAS rs_geometry)
target_link_libraries(rs_geometry
  PUBLIC rs::core rs::io rs::preprocess Eigen3::Eigen opencv_core
  PRIVATE rs_project_options)

# Player pipeline with stage toggles and CPU rendering of its views.
add_library(rs_player
  player/session.cpp
  player/render.cpp)
add_library(rs::player ALIAS rs_player)
target_link_libraries(rs_player
  PUBLIC rs::core rs::io rs::preprocess rs::geometry Eigen3::Eigen opencv_core
  PRIVATE opencv_imgproc rs_project_options)

# simulated vehicle bus (OXTS -> CAN, candump, fault injection) around the C99 ECU library.
add_library(rs_vehicle
  vehicle/can_bus.cpp)
add_library(rs::vehicle ALIAS rs_vehicle)
target_link_libraries(rs_vehicle PUBLIC rs::core rs::io rs::ecu PRIVATE rs_project_options)
