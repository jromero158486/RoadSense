cmake_minimum_required(VERSION 3.22)
project(roadsense VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(RS_BUILD_TESTS "Build GoogleTest unit tests" ON)
option(RS_ENABLE_SANITIZERS "Build with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)
option(RS_BUILD_BENCHMARKS "Build the Google Benchmark suite (bench/)" ON)
option(RS_BUILD_PLAYER "Build the Dear ImGui player (apps/player, needs imgui + GLFW)" ON)
option(RS_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

include(cmake/CompilerOptions.cmake)

find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(nlohmann_json 3.10 REQUIRED)

if(RS_BUILD_TESTS)
  enable_testing()
endif()

add_subdirectory(embedded)
add_subdirectory(src)
add_subdirectory(apps)
add_subdirectory(bench)

if(RS_BUILD_TESTS)
  find_package(GTest REQUIRED)
  add_subdirectory(tests)
endif()
