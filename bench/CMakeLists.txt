# Reference implementations: the "before" side of the benchmarks and the reference for the
# equivalence tests (always built so the tests can link it).
add_library(rs_baseline STATIC baseline/baseline.cpp)
target_include_directories(rs_baseline PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rs_baseline PUBLIC rs::io rs::preprocess rs::geometry PRIVATE rs_project_options)

if(RS_BUILD_BENCHMARKS)
  find_package(benchmark REQUIRED)
  add_executable(rs_bench
    bench_main.cpp
    bench_data.cpp
    bench_io.cpp
    bench_preprocess.cpp
    bench_geometry.cpp)
  target_link_libraries(rs_bench PRIVATE rs_baseline rs::io rs::preprocess rs::geometry
    opencv_core opencv_imgproc benchmark::benchmark rs_project_options)
  target_compile_definitions(rs_bench PRIVATE RS_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
endif()
