include(FetchContent)
# doctest; offline, point FETCHCONTENT_SOURCE_DIR_DOCTEST at a checkout.
FetchContent_Declare(doctest
  GIT_REPOSITORY https://github.com/doctest/doctest.git
  GIT_TAG v2.4.11
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR doctest) # no CMakeLists.txt there: the header is all that is used
FetchContent_MakeAvailable(doctest)

function(rammp_mobility_test component library)
  set(name ${component}_tests)
  file(GLOB sources CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/components/${component}/test/*_test.cpp)
  if(NOT sources)
    message(FATAL_ERROR "no tests found for ${component}")
  endif()
  add_executable(${name} ${PROJECT_SOURCE_DIR}/test/main.cpp ${sources})
  target_include_directories(${name} PRIVATE ${PROJECT_SOURCE_DIR}/test)
  target_include_directories(${name} SYSTEM PRIVATE ${doctest_SOURCE_DIR})
  target_link_libraries(${name} PRIVATE ${library})
  rammp_mobility_options(${name})
  # GCC 13 sees an overflow in std::vector's own copy of an element (a known false alarm).
  target_compile_options(${name} PRIVATE $<$<CXX_COMPILER_ID:GNU>:-Wno-stringop-overflow>)
  # MSVC would have std::getenv be another one of its own.
  target_compile_definitions(${name} PRIVATE $<$<CXX_COMPILER_ID:MSVC>:_CRT_SECURE_NO_WARNINGS>)
  target_compile_definitions(${name} PRIVATE $<$<BOOL:${RAMMP_MOBILITY_FAST_MATH}>:RAMMP_TEST_FAST_MATH>)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES TIMEOUT 600)
endfunction()

rammp_mobility_test(rammp_math rammp::math)
rammp_mobility_test(rammp_motion rammp::motion)
rammp_mobility_test(rammp_level rammp::level)
rammp_mobility_test(rammp_level_sim rammp::level_sim)
