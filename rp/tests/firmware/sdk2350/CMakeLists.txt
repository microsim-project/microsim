# Test firmware for the RP2350 on a Raspberry Pi Pico 2, with the Pico SDK.
# ../build.sh builds it for each of the chip's architectures.
cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico2)
# It would be fetched to make files that the tests do not use.
set(PICO_NO_PICOTOOL 1)
include($ENV{PICO_SDK_PATH}/pico_sdk_init.cmake)
project(sdk2350 C CXX ASM)
pico_sdk_init()

foreach(program pico2 serial sensors double cores blocks naps)
    add_executable(${program} ${program}.c)
    target_link_libraries(${program} pico_stdlib)
    # No debugging information, which has the paths of the machine that built it.
    target_link_options(${program} PRIVATE -Wl,--strip-debug)
endforeach()
target_link_libraries(sensors hardware_adc hardware_i2c hardware_spi)
target_link_libraries(cores hardware_riscv_platform_timer pico_multicore)
target_link_libraries(naps pico_aon_timer pico_low_power)
pico_generate_pio_header(blocks ${CMAKE_CURRENT_LIST_DIR}/blocks.pio)
target_link_libraries(blocks hardware_dma hardware_pio)

# The RP2040's programs for USB: a serial port, and the host of a keyboard.
foreach(program shout keys)
    add_executable(${program} ../sdk/${program}.c)
    target_link_libraries(${program} pico_stdlib)
    target_link_options(${program} PRIVATE -Wl,--strip-debug)
endforeach()
pico_enable_stdio_usb(shout 1)
pico_enable_stdio_uart(shout 0)
target_include_directories(keys PRIVATE ../sdk/keys)
target_link_libraries(keys tinyusb_host)
