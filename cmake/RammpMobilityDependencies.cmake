# espp's vectors, for the host build: headers only, of its math component.
#
# One of, in order:
#   espp::espp                   a target the parent project provides
#   RAMMP_MOBILITY_ESPP_SOURCE   an espp checkout (with its fmt submodule)
#   find_package(espp)           an installed espp (CMAKE_PREFIX_PATH / espp_DIR)
#   RAMMP_MOBILITY_ESPP_GIT_TAG  fetched
include(FetchContent)

set(RAMMP_MOBILITY_ESPP_SOURCE "" CACHE PATH "An espp checkout to take the math headers from")
set(RAMMP_MOBILITY_ESPP_GIT_TAG "v1.6.0" CACHE STRING
    "The espp tag or commit to fetch when it is neither given nor installed")

add_library(rammp_mobility_espp INTERFACE)
add_library(rammp::espp_math ALIAS rammp_mobility_espp)

function(_rammp_mobility_use_espp_headers source)
  target_include_directories(rammp_mobility_espp SYSTEM INTERFACE
    ${source}/components/math/include
    ${source}/components/format/include
    ${source}/components/format/detail/fmt/include)
  # espp/fast_math.hpp uses M_PI, which MSVC's <cmath> defines only on request.
  target_compile_definitions(rammp_mobility_espp INTERFACE $<$<CXX_COMPILER_ID:MSVC>:_USE_MATH_DEFINES>)
  # fmt needs its strings read as UTF-8.
  target_compile_options(rammp_mobility_espp INTERFACE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
endfunction()

if(TARGET espp::espp)
  target_link_libraries(rammp_mobility_espp INTERFACE espp::espp)
elseif(RAMMP_MOBILITY_ESPP_SOURCE)
  _rammp_mobility_use_espp_headers(${RAMMP_MOBILITY_ESPP_SOURCE})
else()
  find_package(espp CONFIG QUIET)
  if(espp_FOUND)
    target_link_libraries(rammp_mobility_espp INTERFACE espp::espp)
  else()
    # SOURCE_SUBDIR has no CMakeLists.txt: espp is fetched, not built.
    FetchContent_Declare(espp_headers
      GIT_REPOSITORY https://github.com/esp-cpp/espp.git
      GIT_TAG ${RAMMP_MOBILITY_ESPP_GIT_TAG}
      GIT_SHALLOW TRUE
      GIT_SUBMODULES components/format/detail/fmt
      SOURCE_SUBDIR components/math/include)
    FetchContent_MakeAvailable(espp_headers)
    _rammp_mobility_use_espp_headers(${espp_headers_SOURCE_DIR})
  endif()
endif()
