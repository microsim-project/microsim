# Test firmware for the RP2350 on a Raspberry Pi Pico 2, with the Pico SDK.
# ../build.sh builds it for each of the chip's architectures.
cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico2)
# It would be fetched to make files that the tests do not use.
set(PICO_NO_PICOTOOL 1)
include($ENV{PICO_SDK_PATH}/pico_sdk_init.cmake)
project(sdk2350 C CXX ASM)
pico_sdk_init()

add_executable(pico2 pico2.c)
target_link_libraries(pico2 pico_runtime hardware_gpio)
# It needs TIMER0, which has no model.
target_compile_definitions(pico2 PRIVATE PICO_TIME_DEFAULT_ALARM_POOL_DISABLED=1)

# No debugging information, which has the paths of the machine that built it.
target_link_options(pico2 PRIVATE -Wl,--strip-debug)
