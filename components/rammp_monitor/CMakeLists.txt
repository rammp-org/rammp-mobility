# rammp_monitor: what stops a robot that crosses a curb. Always in double.
if(ESP_PLATFORM)
  idf_component_register(SRC_DIRS "src" INCLUDE_DIRS "include"
                         REQUIRES rammp_math rammp_support rammp_terrain)
  return()
endif()

add_library(rammp_monitor
  src/terrain_check.cpp
  src/watches.cpp)
add_library(rammp::monitor ALIAS rammp_monitor)
target_include_directories(rammp_monitor PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_monitor PUBLIC rammp::math rammp::support rammp::terrain)
rammp_mobility_options(rammp_monitor)
