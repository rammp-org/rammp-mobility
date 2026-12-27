# rammp_level_sim: a made-up robot on a made-up ground, to run the levelling law against with no
# simulator. Always in double, whatever the law computes in.
if(ESP_PLATFORM)
  idf_component_register(SRC_DIRS "src" INCLUDE_DIRS "include" REQUIRES rammp_level rammp_motion)
  return()
endif()

add_library(rammp_level_sim src/dry_run.cpp)
add_library(rammp::level_sim ALIAS rammp_level_sim)
target_include_directories(rammp_level_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_level_sim PUBLIC rammp::level rammp::motion)
rammp_mobility_options(rammp_level_sim)
