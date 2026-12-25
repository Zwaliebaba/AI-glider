cmake_minimum_required(VERSION 3.20)
project(ai_glider LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(glider_warnings INTERFACE)
if(MSVC)
  target_compile_options(glider_warnings INTERFACE /W4 /WX /permissive-)
else()
  target_compile_options(glider_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Werror)
endif()

enable_testing()
add_subdirectory(sim)
