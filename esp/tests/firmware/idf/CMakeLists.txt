# Test firmware for the ESP32-C3 on a Super Mini, with ESP-IDF. PROGRAM names the
# source in main. ../build.sh builds them all.
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
# Without the commit of this repository.
set(PROJECT_VER "1")
project(${PROGRAM})
