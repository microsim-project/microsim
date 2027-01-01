#!/bin/sh
# Rebuild the checked-in nRF52840 test firmware.
# Needs arm-none-eabi-gcc, and curl and the network for Arm's CMSIS headers.
#
# The start-up code, the linker script and the drivers are those of Nordic's
# nrfx, which has the BSD 3-Clause licence and is a submodule.
set -eu
cd "$(dirname "$0")"

nrfx=../../../vendor/nrfx
if [ ! -f "$nrfx/nrfx.h" ]; then
    echo "fetch nrfx: git submodule update --init vendor/nrfx" >&2
    exit 1
fi
bsp=$nrfx/bsp/stable
chip=$bsp/mdk/nrf52/nrf52840
build=../../../target/tmp/nrfx-build
cmsis=$build/cmsis
mkdir -p "$cmsis" "$build/objects"

# The core's headers, of CMSIS 5.9.0.
cmsis_commit=2b7495b8535bdcb306dac29b9ded4cfb679d7e5c
while read -r sum header; do
    if ! echo "$sum  $cmsis/$header" | sha256sum --check --status 2>/dev/null; then
        curl -sSfL -o "$cmsis/$header" \
            "https://raw.githubusercontent.com/ARM-software/CMSIS_5/$cmsis_commit/CMSIS/Core/Include/$header"
        echo "$sum  $cmsis/$header" | sha256sum --check --quiet
    fi
done <<HEADERS
b51963d271c1571ca3463654c76aa7ea50c4eac5d0a2710df10414ac64d9e0f8 cmsis_compiler.h
43bfd1fe69fbbc2ca70aaf7d43cc3e20f16e0c7f66e1bdef9b51af6dc14b2617 cmsis_gcc.h
184c19fd3ee73632edf35a0b4d49cd48be75fbf49e6ccb19d9db05fa83bea4b3 cmsis_version.h
f5b63d52dd1557b15ca414cb59c264f595a7b5669db2a5878dffe22f4caedc8c core_cm4.h
29206b52ee02290ed6f5a5415ebd4187de802cf176d9b3cb844390d8e5571372 mpu_armv7.h
HEADERS

# main is called without a C library before it, so the start-up code clears the
# variables.
cc="arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -Os
    -ffunction-sections -fdata-sections -DNRF52840_XXAA
    -D__STARTUP_CLEAR_BSS -D__START=main -D__STACK_SIZE=2048 -D__HEAP_SIZE=0
    -I. -isystem $nrfx -isystem $nrfx/drivers/include -isystem $nrfx/templates
    -isystem $bsp -isystem $bsp/mdk -isystem $bsp/mdk/common -isystem $bsp/mdk/nrf52
    -isystem $chip -isystem $bsp/templates -isystem $cmsis"

# nrfx is not free of warnings.
rm -f "$build"/objects/*.o
for source in "$chip"/gcc_startup_nrf52840.S "$chip"/system_nrf52840.c \
    "$nrfx"/helpers/nrfx_flag32_allocator.c "$nrfx"/lib/nrfx_atomic.c \
    "$nrfx"/drivers/src/nrfx_clock.c "$nrfx"/drivers/src/nrfx_clock_hfclk.c \
    "$nrfx"/drivers/src/nrfx_clock_lfclk.c "$nrfx"/drivers/src/nrfx_gpiote.c \
    "$nrfx"/drivers/src/nrfx_pwm.c "$nrfx"/drivers/src/nrfx_qdec.c \
    "$nrfx"/drivers/src/nrfx_rng.c \
    "$nrfx"/drivers/src/nrfx_rtc.c "$nrfx"/drivers/src/nrfx_saadc.c \
    "$nrfx"/drivers/src/nrfx_spi.c "$nrfx"/drivers/src/nrfx_spim.c \
    "$nrfx"/drivers/src/nrfx_spis.c \
    "$nrfx"/drivers/src/nrfx_temp.c "$nrfx"/drivers/src/nrfx_timer.c \
    "$nrfx"/drivers/src/nrfx_twi_twim.c "$nrfx"/drivers/src/nrfx_twim.c \
    "$nrfx"/drivers/src/nrfx_twis.c "$nrfx"/drivers/src/nrfx_uarte.c \
    "$nrfx"/drivers/src/nrfx_wdt.c; do
    $cc -w -c -o "$build/objects/$(basename "${source%.*}").o" "$source"
done

for program in analog blink each echo guard hello knob ping qspi spi threshold twi usb; do
    # The drivers of the comparators, the QSPI and the USBD have the handlers of
    # their interrupts, by which they would be in every program.
    case $program in
    knob) driver=nrfx_lpcomp ;;
    qspi) driver=nrfx_qspi ;;
    threshold) driver=nrfx_comp ;;
    usb) driver=nrfx_usbd ;;
    *) driver= ;;
    esac
    objects=
    if [ -n "$driver" ]; then
        objects=$build/$driver.o
        $cc -w -c -o "$objects" "$nrfx/drivers/src/$driver.c"
    fi
    # Without --nmagic the ELF headers would be in the first segment, before the
    # vectors.
    $cc -Wall -Wextra -nostartfiles -nostdlib -s -L "$bsp/mdk" -L "$bsp/mdk/common" \
        -T "$chip/nrf52840_xxaa.ld" -Wl,--gc-sections,--nmagic,--no-warn-rwx-segments \
        -o "$program.elf" "$program.c" $objects "$build"/objects/*.o -lc_nano -lgcc
done

# A serial port over the USB, with TinyUSB.
tinyusb=../../../vendor/pico-sdk/lib/tinyusb/src
if [ ! -d "$tinyusb" ]; then
    echo "fetch TinyUSB: git submodule update --init vendor/pico-sdk" >&2
    echo "and git -C vendor/pico-sdk submodule update --init lib/tinyusb" >&2
    exit 1
fi
$cc -Wall -Wextra -nostartfiles -s -Iserial -I"$tinyusb" \
    -isystem "$nrfx/drivers/src" -L "$bsp/mdk" -L "$bsp/mdk/common" \
    -T "$chip/nrf52840_xxaa.ld" -Wl,--gc-sections,--nmagic,--no-warn-rwx-segments \
    --specs=nano.specs -o serial.elf serial/serial.c "$tinyusb/tusb.c" \
    "$tinyusb/common/tusb_fifo.c" "$tinyusb/device/usbd.c" "$tinyusb/device/usbd_control.c" \
    "$tinyusb/class/cdc/cdc_device.c" "$tinyusb/portable/nordic/nrf5x/dcd_nrf5x.c" \
    "$build/objects/gcc_startup_nrf52840.o" "$build/objects/system_nrf52840.o"
