# rammp_linkage: planar leg kinematics: a crank-rocker's wheel height, a 5-bar's endpoint, and back.
if(ESP_PLATFORM)
  idf_component_register(SRC_DIRS "src" INCLUDE_DIRS "include" REQUIRES rammp_math rammp_support)
  return()
endif()

add_library(rammp_linkage
  src/five_bar.cpp
  src/four_bar.cpp)
add_library(rammp::linkage ALIAS rammp_linkage)
target_include_directories(rammp_linkage PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_linkage PUBLIC rammp::math rammp::support)
rammp_mobility_options(rammp_linkage)
