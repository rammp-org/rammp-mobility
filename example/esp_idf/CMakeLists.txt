# The levelling law on an ESP32: idf.py set-target esp32s3 build flash monitor
cmake_minimum_required(VERSION 3.20)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components")
set(COMPONENTS main) # only what main needs
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(rammp_level_example)
