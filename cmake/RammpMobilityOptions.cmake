# How this project's own sources are compiled.
function(rammp_mobility_options target)
  # Also for what goes into a shared library (a Python module, a simulator's plugin).
  set_target_properties(${target} PROPERTIES POSITION_INDEPENDENT_CODE ON)
  if(MSVC)
    # C4127: a constant condition (kSinglePrecision). C4244, C4305: with float, a constant such as
    # 0.1 is made one.
    target_compile_options(${target} PRIVATE /W4 /wd4127
                           $<IF:$<BOOL:${RAMMP_MOBILITY_FAST_MATH}>,/fp:fast,/fp:precise>
                           $<$<BOOL:${RAMMP_MOBILITY_FLOAT}>:/wd4244> $<$<BOOL:${RAMMP_MOBILITY_FLOAT}>:/wd4305>
                           $<$<BOOL:${RAMMP_MOBILITY_WERROR}>:/WX>)
  else()
    # -ffp-contract=off: no fused multiply-adds, so that an Arm and an x86 give the same answers to
    # the last bit.
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wshadow
                           $<IF:$<BOOL:${RAMMP_MOBILITY_FAST_MATH}>,-ffast-math,-ffp-contract=off>
                           $<$<BOOL:${RAMMP_MOBILITY_FAST_MATH}>:-Wno-nan-infinity-disabled>
                           $<$<BOOL:${RAMMP_MOBILITY_WERROR}>:-Werror>)
  endif()
endfunction()

# The sources of a control law that computes in Real: with float, its constants are float too, so
# that nothing is worked out in double (which a microcontroller does in software) on the way.
function(rammp_mobility_real_options target)
  if(RAMMP_MOBILITY_FLOAT AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(${target} PRIVATE -fsingle-precision-constant -Wdouble-promotion)
  endif()
endfunction()
