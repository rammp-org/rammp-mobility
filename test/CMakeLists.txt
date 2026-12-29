include(FetchContent)
# doctest; offline, point FETCHCONTENT_SOURCE_DIR_DOCTEST at a checkout.
FetchContent_Declare(doctest
  GIT_REPOSITORY https://github.com/doctest/doctest.git
  GIT_TAG v2.4.11
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR doctest) # no CMakeLists.txt there: the header is all that is used
FetchContent_MakeAvailable(doctest)

# PARTS: in so many runs, side by side with ctest -j, for tests that take minutes; COUNT: how many
# tests there are at most, for that.
function(rammp_mobility_test component library)
  cmake_parse_arguments(arg "" "PARTS;COUNT" "" ${ARGN})
  set(name ${component}_tests)
  file(GLOB sources CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/components/${component}/test/*_test.cpp)
  if(NOT sources)
    message(FATAL_ERROR "no tests found for ${component}")
  endif()
  add_executable(${name} ${PROJECT_SOURCE_DIR}/test/main.cpp ${sources})
  target_include_directories(${name} PRIVATE ${PROJECT_SOURCE_DIR}/test)
  target_include_directories(${name} SYSTEM PRIVATE ${doctest_SOURCE_DIR})
  target_link_libraries(${name} PRIVATE ${library} rammp::math rammp::support)
  rammp_mobility_options(${name})
  # GCC 13 sees an overflow in std::vector's own copy of an element (a known false alarm).
  target_compile_options(${name} PRIVATE $<$<CXX_COMPILER_ID:GNU>:-Wno-stringop-overflow>)
  # MSVC would have std::getenv be another one of its own.
  target_compile_definitions(${name} PRIVATE $<$<CXX_COMPILER_ID:MSVC>:_CRT_SECURE_NO_WARNINGS>)
  target_compile_definitions(${name} PRIVATE $<$<BOOL:${RAMMP_MOBILITY_FAST_MATH}>:RAMMP_TEST_FAST_MATH>)
  if(NOT arg_PARTS)
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES TIMEOUT 600)
    return()
  endif()
  math(EXPR each "(${arg_COUNT} + ${arg_PARTS} - 1) / ${arg_PARTS}")
  foreach(part RANGE 1 ${arg_PARTS})
    math(EXPR first "(${part} - 1) * ${each} + 1")
    math(EXPR last "${part} * ${each}")
    if(part EQUAL arg_PARTS)
      set(last 100000) # and any there are more
    endif()
    add_test(NAME ${name}_${part} COMMAND ${name} --first=${first} --last=${last})
    set_tests_properties(${name}_${part} PROPERTIES TIMEOUT 3600)
  endforeach()
endfunction()

rammp_mobility_test(rammp_math rammp::math)
rammp_mobility_test(rammp_motion rammp::motion)
rammp_mobility_test(rammp_level rammp::level)
rammp_mobility_test(rammp_level_sim rammp::level_sim)
rammp_mobility_test(rammp_support rammp::support)
rammp_mobility_test(rammp_linkage rammp::linkage)
rammp_mobility_test(rammp_terrain rammp::terrain)
rammp_mobility_test(rammp_stability rammp::stability)
rammp_mobility_test(rammp_monitor rammp::monitor)
rammp_mobility_test(rammp_curb rammp::curb)
rammp_mobility_test(rammp_curb_sim rammp::curb_sim PARTS 12 COUNT 134)

# The README's example of a crossing, up and down.
add_executable(curb_example ${PROJECT_SOURCE_DIR}/example/curb/curb_example.cpp)
target_link_libraries(curb_example PRIVATE rammp::curb)
rammp_mobility_options(curb_example)
add_test(NAME curb_example_up COMMAND curb_example 10)
add_test(NAME curb_example_down COMMAND curb_example -10)

# And of a robot that is only watched.
add_executable(monitor_example ${PROJECT_SOURCE_DIR}/example/monitor/monitor_example.cpp)
target_link_libraries(monitor_example PRIVATE rammp::monitor rammp::stability)
rammp_mobility_options(monitor_example)
add_test(NAME monitor_example COMMAND monitor_example)
