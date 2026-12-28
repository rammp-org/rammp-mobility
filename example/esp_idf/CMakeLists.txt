# The levelling law on an ESP32: idf.py set-target esp32s3 build flash monitor
cmake_minimum_required(VERSION 3.20)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components")
# What main needs, and the curb's, which main does not use: to see that it compiles for these too.
set(COMPONENTS main rammp_curb rammp_curb_sim)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(rammp_level_example)
