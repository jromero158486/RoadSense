# Shared warning / sanitizer flags applied through an interface target.
add_library(rs_project_options INTERFACE)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(rs_project_options INTERFACE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion
    -Wnon-virtual-dtor -Wold-style-cast -Wnull-dereference -Wdouble-promotion)
  if(RS_WARNINGS_AS_ERRORS)
    target_compile_options(rs_project_options INTERFACE -Werror)
  endif()
  if(RS_ENABLE_SANITIZERS)
    target_compile_options(rs_project_options INTERFACE
      -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
    target_link_options(rs_project_options INTERFACE -fsanitize=address,undefined)
  endif()
elseif(MSVC)
  target_compile_options(rs_project_options INTERFACE /W4 /permissive-)
  if(RS_WARNINGS_AS_ERRORS)
    target_compile_options(rs_project_options INTERFACE /WX)
  endif()
endif()

# C99 flags for the embedded ECU library (embedded/), same strictness as the C++ code.
add_library(rs_c_options INTERFACE)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(rs_c_options INTERFACE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Wnull-dereference
    -Wstrict-prototypes -Wmissing-prototypes -Wcast-qual -Wundef -Wvla -Wdouble-promotion)
  if(RS_WARNINGS_AS_ERRORS)
    target_compile_options(rs_c_options INTERFACE -Werror)
  endif()
  if(RS_ENABLE_SANITIZERS)
    target_compile_options(rs_c_options INTERFACE
      -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
    target_link_options(rs_c_options INTERFACE -fsanitize=address,undefined)
  endif()
endif()
