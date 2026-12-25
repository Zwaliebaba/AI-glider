cmake_minimum_required(VERSION 3.21)
project(ai_glider LANGUAGES C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(glider_warnings INTERFACE)
if(MSVC)
  target_compile_options(glider_warnings INTERFACE /W4 /WX)
else()
  target_compile_options(glider_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wconversion
    -Wstrict-prototypes -Wmissing-prototypes -Werror)
endif()

enable_testing()
if(NOT CMAKE_CROSSCOMPILING)
  add_subdirectory(sim)
endif()
add_subdirectory(supervisor)
