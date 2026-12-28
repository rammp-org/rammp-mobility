# rammp_stability: how far a robot on wheels is from tipping. Always in double.
if(ESP_PLATFORM)
  idf_component_register(SRC_DIRS "src" INCLUDE_DIRS "include" REQUIRES rammp_math rammp_support)
  return()
endif()

add_library(rammp_stability
  src/margin.cpp
  src/robot.cpp
  src/support_hull.cpp
  src/wheel_contact.cpp)
add_library(rammp::stability ALIAS rammp_stability)
target_include_directories(rammp_stability PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_stability PUBLIC rammp::math rammp::support)
rammp_mobility_options(rammp_stability)
