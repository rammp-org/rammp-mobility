# rammp_curb: crossing a curb: the terrain ahead fitted (fit_terrain), a crossing planned over it
# (CurbPlanner, plan_crossing) and driven (Executor). Always in double.
if(ESP_PLATFORM)
  idf_component_register(SRC_DIRS "src" INCLUDE_DIRS "include"
                         REQUIRES rammp_linkage rammp_math rammp_monitor rammp_motion rammp_stability
                                  rammp_support rammp_terrain)
  return()
endif()

add_library(rammp_curb
  src/back_out.cpp
  src/check_plan.cpp
  src/curb_planner.cpp
  src/executor.cpp
  src/level.cpp
  src/load_share.cpp
  src/plan_parts.cpp
  src/plan_task.cpp
  src/planner.cpp
  src/robot_model.cpp
  src/run_stats.cpp
  src/seat.cpp
  src/speed_law.cpp
  src/steady_planner.cpp
  src/stick.cpp
  src/stop_short.cpp
  src/terrain_fit.cpp)
add_library(rammp::curb ALIAS rammp_curb)
target_include_directories(rammp_curb PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_curb PUBLIC rammp::linkage rammp::math rammp::monitor rammp::motion
                                        rammp::stability rammp::support rammp::terrain)
rammp_mobility_options(rammp_curb)
