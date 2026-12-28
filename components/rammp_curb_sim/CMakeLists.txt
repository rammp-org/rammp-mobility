# rammp_curb_sim: a made-up robot that follows its commands with a lag, to run a plan and the executor
# on with no simulator.
if(ESP_PLATFORM)
  idf_component_register(SRC_DIRS "src" INCLUDE_DIRS "include" REQUIRES rammp_curb)
  return()
endif()

add_library(rammp_curb_sim src/dry_run.cpp)
add_library(rammp::curb_sim ALIAS rammp_curb_sim)
target_include_directories(rammp_curb_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_curb_sim PUBLIC rammp::curb)
rammp_mobility_options(rammp_curb_sim)
