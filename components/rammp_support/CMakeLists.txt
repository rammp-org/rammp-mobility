# rammp_support: what a planner leans on and a control law does not need: settings by name, work done
# side by side, strings. (It allocates.)
if(ESP_PLATFORM)
  idf_component_register(SRC_DIRS "src" INCLUDE_DIRS "include" REQUIRES pthread)
  return()
endif()

find_package(Threads REQUIRED)
add_library(rammp_support
  src/setting.cpp
  src/threads.cpp
  src/workers.cpp)
add_library(rammp::support ALIAS rammp_support)
target_include_directories(rammp_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(rammp_support PUBLIC cxx_std_20)
target_link_libraries(rammp_support PUBLIC Threads::Threads)
rammp_mobility_options(rammp_support)
