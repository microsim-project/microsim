#!/bin/sh
# Rebuild the checked-in LPC55S69 test firmware.
# Needs arm-none-eabi-gcc with newlib, and curl and the network for Arm's CMSIS
# headers.
#
# The start-up code, the linker script and the drivers are those of NXP's
# MCUXpresso SDK, which has the BSD 3-Clause licence and is two submodules.
# TinyUSB is a submodule of the Pico SDK, or in the folder that TINYUSB names.
set -eu
cd "$(dirname "$0")"

devices=${MCUX_DEVICES:-../../../vendor/mcux-devices-lpc}/LPC5500
sdk=${MCUX_SDK:-../../../vendor/mcuxsdk-core}
if [ ! -d "$devices/LPC55S69" ] || [ ! -d "$sdk/drivers" ]; then
    echo "fetch NXP's SDK:" >&2
    echo "git submodule update --init vendor/mcux-devices-lpc vendor/mcuxsdk-core" >&2
    exit 1
fi
tinyusb=${TINYUSB:-../../../vendor/pico-sdk/lib/tinyusb}
if [ ! -d "$tinyusb/src" ]; then
    echo "fetch TinyUSB: git submodule update --init vendor/pico-sdk" >&2
    echo "and git -C vendor/pico-sdk submodule update --init lib/tinyusb" >&2
    exit 1
fi
chip=$devices/LPC55S69
drivers=$sdk/drivers
build=../../../target/tmp/mcux-build
cmsis=$build/cmsis
mkdir -p "$cmsis" "$build/objects/digest" "$build/objects/logic" "$build/objects/meter" \
    "$build/objects/pwm" "$build/objects/secret" "$build/objects/update" "$build/objects/vault" \
    "$build/objects/serial" "$build/objects/serial1"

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
225c47c36230edaa314f1e7a45b38279f6ab4d58faeb132226db35f7007d58aa core_cm33.h
2c7d22a344cedcc1e35380d1f76f0e6c55da5e3101e6a41fd85497d1841fe8c9 mpu_armv8.h
HEADERS

# main is called without a C library before it, so the start-up code clears the
# variables.
cc="arm-none-eabi-gcc -mcpu=cortex-m33 -mthumb -mfloat-abi=hard -mfpu=fpv5-sp-d16 -Os
    -ffunction-sections -fdata-sections -DCPU_LPC55S69JBD100_cm33_core0 -DNDEBUG
    -DMCUXPRESSO_SDK -D__STARTUP_CLEAR_BSS -D__START=main -I.
    -isystem $chip -isystem $chip/drivers -isystem $devices/periph -isystem $cmsis
    -isystem $drivers/anactrl -isystem $drivers/cmp_1 -isystem $drivers/common -isystem $drivers/ctimer -isystem $drivers/flexcomm
    -isystem $drivers/flexcomm/i2c -isystem $drivers/flexcomm/spi
    -isystem $drivers/flexcomm/usart -isystem $drivers/gint -isystem $drivers/iap1 -isystem $drivers/inputmux
    -isystem $drivers/mailbox
    -isystem $drivers/lpadc -isystem $drivers/lpc_crc -isystem $drivers/lpc_dma -isystem $drivers/lpc_gpio -isystem $drivers/lpc_iocon -isystem $drivers/mrt
    -isystem $drivers/lpc_rtc -isystem $drivers/ostimer -isystem $drivers/pint -isystem $drivers/plu
    -isystem $drivers/utick -isystem $drivers/wwdt
    -isystem $drivers/hashcrypt -isystem $drivers/prince -isystem $drivers/puf -isystem $drivers/rng_1
    -isystem $drivers/sctimer"

# The SDK is not free of warnings.
compile() {
    $cc -w -c -o "$1/$(basename "${2%.*}").o" "$2"
}

rm -f "$build"/objects/*.o "$build"/objects/*/*.o
for source in "$chip"/gcc/startup_LPC55S69_cm33_core0.S \
    "$chip"/system_LPC55S69_cm33_core0.c "$chip"/drivers/fsl_clock.c \
    "$chip"/drivers/fsl_power.c "$chip"/drivers/fsl_reset.c \
    "$drivers"/common/fsl_common.c "$drivers"/common/fsl_common_arm.c \
    "$drivers"/ctimer/fsl_ctimer.c \
    "$drivers"/flexcomm/fsl_flexcomm.c "$drivers"/flexcomm/i2c/fsl_i2c.c \
    "$drivers"/flexcomm/spi/fsl_spi.c \
    "$drivers"/flexcomm/usart/fsl_usart.c \
    "$drivers"/gint/fsl_gint.c "$drivers"/inputmux/fsl_inputmux.c \
    "$drivers"/lpc_gpio/fsl_gpio.c "$drivers"/mrt/fsl_mrt.c \
    "$drivers"/lpc_rtc/fsl_rtc.c "$drivers"/ostimer/fsl_ostimer.c \
    "$drivers"/pint/fsl_pint.c "$drivers"/utick/fsl_utick.c \
    "$drivers"/wwdt/fsl_wwdt.c; do
    compile "$build/objects" "$source"
done

# The driver of the DMA has an interrupt handler that every program would get.
for source in "$drivers"/lpadc/fsl_lpadc.c "$drivers"/lpc_dma/fsl_dma.c; do
    compile "$build/objects/meter" "$source"
done
for source in "$drivers"/cmp_1/fsl_cmp.c "$drivers"/lpc_crc/fsl_crc.c "$drivers"/plu/fsl_plu.c; do
    compile "$build/objects/logic" "$source"
done

compile "$build/objects/pwm" "$drivers"/sctimer/fsl_sctimer.c
compile "$build/objects/update" "$drivers"/iap1/fsl_iap.c
for source in "$drivers"/hashcrypt/fsl_hashcrypt.c "$drivers"/rng_1/fsl_rng.c; do
    compile "$build/objects/digest" "$source"
done
for source in "$drivers"/hashcrypt/fsl_hashcrypt.c "$drivers"/puf/fsl_puf.c; do
    compile "$build/objects/vault" "$source"
done
for source in "$drivers"/iap1/fsl_iap.c "$drivers"/prince/fsl_prince.c "$drivers"/puf/fsl_puf.c; do
    compile "$build/objects/secret" "$source"
done

# A serial port over USB, with TinyUSB, for USB0 and for USB1. The program is in a
# directory of its own, with TinyUSB's configuration.
cc="$cc -Iserial -isystem $tinyusb/src"
for source in src/tusb.c src/common/tusb_fifo.c src/device/usbd.c src/device/usbd_control.c \
    src/class/cdc/cdc_device.c src/portable/nxp/lpc_ip3511/dcd_lpc_ip3511.c; do
    compile "$build/objects/serial" "$tinyusb/$source"
    cc="$cc -DUSB_PORT=1" compile "$build/objects/serial1" "$tinyusb/$source"
done

# The program of CPU1 is linked for the RAM that NXP's linker script gives it, and
# is in the flash as a part of that of CPU0, which copies it.
mkdir -p "$build/objects/pair"
second="arm-none-eabi-gcc -mcpu=cortex-m33+nodsp+nofp -mthumb -mfloat-abi=soft
    ${cc#*-mfpu=fpv5-sp-d16}"
second=$(echo "$second" | sed 's/CPU_LPC55S69JBD100_cm33_core0/CPU_LPC55S69JBD100_cm33_core1/')
$second -w -nostartfiles -nostdlib -T "$chip/gcc/LPC55S69_cm33_core1_ram.ld" \
    -Wl,--gc-sections,--nmagic,--no-warn-rwx-segments -o "$build/cpu1.elf" pair/cpu1.c \
    "$chip"/gcc/startup_LPC55S69_cm33_core1.S "$chip"/system_LPC55S69_cm33_core1.c \
    "$chip"/drivers/fsl_clock.c "$chip"/drivers/fsl_reset.c "$drivers"/common/fsl_common.c \
    "$drivers"/common/fsl_common_arm.c "$drivers"/lpc_gpio/fsl_gpio.c -lc_nano -lgcc
arm-none-eabi-objcopy -O binary "$build/cpu1.elf" "$build/cpu1.bin"
$cc -c -I"$build" -o "$build/objects/pair/image.o" pair/image.S

for program in blink digest doze eeprom flash hello logic meter pair pwm secret serial serial1 sleep timers update vault watch; do
    source=$program.c
    extra=
    [ ! -d "$program" ] || source=$program/$program.c
    [ "$program" != serial1 ] || source="-DUSB_PORT=1 serial/serial.c"
    [ ! -d "$build/objects/$program" ] || extra=$(echo "$build/objects/$program"/*.o)
    $cc -Wall -Wextra -nostartfiles -nostdlib -s \
        -T "$chip/gcc/LPC55S69_cm33_core0_flash.ld" \
        -Wl,--gc-sections,--nmagic,--no-warn-rwx-segments \
        -o "$program.elf" $source "$build"/objects/*.o $extra -lc_nano -lgcc
done
