# rammp_level: the self-levelling law (rammp::level::Law::step).
if(ESP_PLATFORM)
  idf_component_register(SRC_DIRS "src" INCLUDE_DIRS "include" REQUIRES rammp_math)
  if(CONFIG_RAMMP_REAL_FLOAT)
    # The constants are float too: nothing is worked out in double on the way.
    target_compile_options(${COMPONENT_LIB} PRIVATE -fsingle-precision-constant)
  endif()
  return()
endif()

add_library(rammp_level
  src/allocate.cpp
  src/arbiter.cpp
  src/law.cpp
  src/loop.cpp)
add_library(rammp::level ALIAS rammp_level)
target_include_directories(rammp_level PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_level PUBLIC rammp::math)
rammp_mobility_options(rammp_level)
rammp_mobility_real_options(rammp_level)
