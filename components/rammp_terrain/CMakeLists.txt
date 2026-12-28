# rammp_terrain: the ground ahead as two planes and the edge between them. Always in double.
if(ESP_PLATFORM)
  idf_component_register(INCLUDE_DIRS "include" REQUIRES rammp_math)
  return()
endif()

add_library(rammp_terrain INTERFACE)
add_library(rammp::terrain ALIAS rammp_terrain)
target_include_directories(rammp_terrain INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_terrain INTERFACE rammp::math)
