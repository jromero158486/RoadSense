add_executable(roadsense roadsense_cli.cpp metrics.cpp can.cpp)
target_link_libraries(roadsense PRIVATE rs::core rs::io rs::preprocess rs::geometry rs::player rs::synth rs::vehicle opencv_imgcodecs spdlog::spdlog nlohmann_json::nlohmann_json rs_project_options)

# interactive player (Dear ImGui + GLFW + OpenGL 3; runs on Mesa llvmpipe without a GPU).
if(RS_BUILD_PLAYER)
  find_package(glfw3 3.3 QUIET)
  find_package(OpenGL QUIET)
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(IMGUI QUIET IMPORTED_TARGET imgui)
  endif()
  if(glfw3_FOUND AND OpenGL_FOUND AND IMGUI_FOUND)
    add_executable(roadsense_player player/roadsense_player.cpp)
    target_link_libraries(roadsense_player PRIVATE rs::player glfw OpenGL::GL PkgConfig::IMGUI
      opencv_imgproc opencv_imgcodecs fmt::fmt spdlog::spdlog rs_project_options)
    target_compile_definitions(roadsense_player PRIVATE
      RS_PLAYER_FONT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/player/fonts")
  else()
    message(STATUS "roadsense_player skipped: needs libimgui-dev, libglfw3-dev and OpenGL")
  endif()
endif()
