# rammp_motion: a setpoint that follows its commands no faster than an actuator can. Always in
# double: it is what stands for an actuator in a simulator.
if(ESP_PLATFORM)
  idf_component_register(SRC_DIRS "src" INCLUDE_DIRS "include" REQUIRES rammp_math)
  return()
endif()

add_library(rammp_motion src/follower.cpp)
add_library(rammp::motion ALIAS rammp_motion)
target_include_directories(rammp_motion PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_motion PUBLIC rammp::math)
rammp_mobility_options(rammp_motion)
