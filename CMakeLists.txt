# rammp-mobility: the control of a RAMMP base that is more than driving it, for a PC (Unreal, a
# parallel simulation, a program on a Jetson) and for a microcontroller.
#
# The components are ESP-IDF components too: an ESP-IDF project lists components/ in
# EXTRA_COMPONENT_DIRS and this file is not used (example/esp_idf).
#
# Host build:
#   cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
#   cmake --build build && ctest --test-dir build --output-on-failure
cmake_minimum_required(VERSION 3.24)
if(TARGET rammp::level)
  if(NOT TARGET rammp::curb OR NOT TARGET rammp::stability)
    message(WARNING "The rammp-mobility another part of the program has brought is an older one, and is the one "
      "used: it has not all the components that this one has.")
  endif()
  return() # another part of the program has brought it already
endif()
project(rammp_mobility VERSION 0.1.0 LANGUAGES CXX)

option(RAMMP_MOBILITY_BUILD_TESTS "Build the unit tests" ${PROJECT_IS_TOP_LEVEL})
option(RAMMP_MOBILITY_FLOAT "Compute in float, as on a microcontroller, instead of double" OFF)
option(RAMMP_MOBILITY_FAST_MATH "Compile with fast math, as game engines do (Unreal): for the tests" OFF)
option(RAMMP_MOBILITY_WERROR "Treat warnings as errors" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(RammpMobilityDependencies)
include(RammpMobilityOptions)

add_subdirectory(components/rammp_math)
add_subdirectory(components/rammp_motion)
add_subdirectory(components/rammp_level)
add_subdirectory(components/rammp_level_sim)
add_subdirectory(components/rammp_support)
add_subdirectory(components/rammp_linkage)
add_subdirectory(components/rammp_terrain)
add_subdirectory(components/rammp_stability)
add_subdirectory(components/rammp_monitor)
add_subdirectory(components/rammp_curb)
add_subdirectory(components/rammp_curb_sim)

if(RAMMP_MOBILITY_BUILD_TESTS)
  enable_testing()
  add_subdirectory(test)
endif()
