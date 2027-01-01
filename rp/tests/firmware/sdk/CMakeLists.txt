# Test firmware for the RP2040 on a Raspberry Pi Pico, with the Pico SDK.
# ../build.sh builds it.
cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico)
# It would be fetched to make files that the tests do not use.
set(PICO_NO_PICOTOOL 1)
include($ENV{PICO_SDK_PATH}/pico_sdk_init.cmake)
project(sdk C CXX ASM)
pico_sdk_init()

add_executable(divide divide.c)
target_link_libraries(divide pico_stdlib)

add_executable(shout shout.c)
target_link_libraries(shout pico_stdlib)
pico_enable_stdio_usb(shout 1)
pico_enable_stdio_uart(shout 0)

add_executable(measure measure.c)
target_link_libraries(measure pico_stdlib hardware_adc hardware_dma)

add_executable(launch launch.c)
target_link_libraries(launch pico_stdlib pico_multicore)

add_executable(keys keys.c)
target_include_directories(keys PRIVATE keys)
target_link_libraries(keys pico_stdlib tinyusb_host)

add_executable(reboot reboot.c)
target_link_libraries(reboot pico_stdlib hardware_watchdog)

add_executable(frequencies frequencies.c)
target_link_libraries(frequencies pico_stdlib hardware_clocks)

add_executable(revive revive.c)
target_link_libraries(revive pico_stdlib hardware_clocks hardware_pll)

add_executable(sleep sleep.c)
target_link_libraries(sleep pico_stdlib pico_low_power)

add_executable(dormant dormant.c)
target_link_libraries(dormant pico_stdlib pico_low_power hardware_clocks)

# No debugging information, which has the paths of the machine that built it.
target_link_options(divide PRIVATE -Wl,--strip-debug)
target_link_options(shout PRIVATE -Wl,--strip-debug)
target_link_options(measure PRIVATE -Wl,--strip-debug)
target_link_options(launch PRIVATE -Wl,--strip-debug)
target_link_options(keys PRIVATE -Wl,--strip-debug)
target_link_options(reboot PRIVATE -Wl,--strip-debug)
target_link_options(frequencies PRIVATE -Wl,--strip-debug)
target_link_options(revive PRIVATE -Wl,--strip-debug)
target_link_options(sleep PRIVATE -Wl,--strip-debug)
target_link_options(dormant PRIVATE -Wl,--strip-debug)
