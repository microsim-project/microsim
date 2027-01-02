#!/bin/sh
# Rebuild the checked-in programs that use ST's HAL.
# Needs arm-none-eabi-gcc and git, and the network to fetch the HALs.
#
# The HALs have the BSD 3-Clause licence, which LICENSE.txt has.
set -eu
cd "$(dirname "$0")"

SOURCE=../../../target/tmp/st-hal-build
# fetch NAME COMMIT PATH...: directories of a repository of ST's, at a commit.
fetch() {
    name=$1 commit=$2
    shift 2
    [ -d "$SOURCE/$name/.git" ] || git init -q "$SOURCE/$name"
    git -C "$SOURCE/$name" cat-file -e "$commit" 2>/dev/null ||
        git -C "$SOURCE/$name" fetch -q --depth 1 --filter=blob:none \
            "https://github.com/STMicroelectronics/$name.git" "$commit"
    git -C "$SOURCE/$name" sparse-checkout set "$@"
    git -C "$SOURCE/$name" checkout -q "$commit"
}
# STM32CubeC0 1.4.1, and its submodules.
fetch STM32CubeC0 c557eee2b7fcf036d50d7fb46c1770142ece8d9c Drivers/CMSIS/Include
fetch cmsis_device_c0 dba6cf80cf62292de36e9ca0689249db6097d5fb Include
fetch stm32c0xx_hal_driver 50844c44176373363c1a40196a1f03f80522e613 Inc Src
# STM32CubeG0 1.6.3, and its submodules.
fetch STM32CubeG0 878a6fd8ad440c70ee32bc6d7ad526babb6e04f4 Drivers/CMSIS/Include
fetch cmsis_device_g0 f576c24e123edf3332988ecd49512c0f35f85186 Include
fetch stm32g0xx_hal_driver a0cf8a8b96183fdcc2e3b1cf0bcf0825f27bd0c9 Inc Src
# STM32CubeU5, and its submodules.
fetch STM32CubeU5 91d576d48e92e7b02c9c30bf98f4788301b31e71 Drivers/CMSIS/Include
fetch cmsis_device_u5 624374fa1e21ca195d6f2102ac0caaa50d0ea4c8 Include
fetch stm32u5xx_hal_driver e2007e33cad187ed599a483d63c9b0299e944b73 Inc Src

# build CHIP SERIES CPU FLASH RAM PROGRAM...: the programs for a chip, such as
# stm32c031 of the series c0, with its core and its sizes of flash and RAM.
build() {
    chip=$1 series=$2 cpu=$3 flash=$4 ram=$5
    shift 5
    hal=$SOURCE/stm32${series}xx_hal_driver
    objects=$SOURCE/$chip
    define=$(echo "$chip" | tr a-z A-Z)xx SERIES=$(echo "$series" | tr a-z A-Z)
    cc="arm-none-eabi-gcc -mcpu=$cpu -mfloat-abi=soft -mthumb -Os -ffunction-sections -fdata-sections
        -D$define -DSTM32$SERIES -DUSE_HAL_DRIVER -I. -isystem $hal/Inc
        -isystem $SOURCE/STM32Cube$SERIES/Drivers/CMSIS/Include
        -isystem $SOURCE/cmsis_device_$series/Include"
    rm -rf "$objects"
    mkdir -p "$objects"
    # The HAL's parts for SD cards, memories and the USB are on top of these,
    # which few chips have.
    for source in "$hal"/Src/*_hal*.c "$hal"/Src/*_ll_sdmmc.c "$hal"/Src/*_ll_fmc.c \
        "$hal"/Src/*_ll_usb.c; do
        case $source in *template* | *"*"*) continue ;; esac
        # The HAL is not free of warnings.
        $cc -w -c -o "$objects/$(basename "$source" .c).o" "$source" &
    done
    wait
    for program in "$@"; do
        # Without --nmagic the ELF headers would be in the first segment, before
        # the flash.
        $cc -Wall -Wextra -nostartfiles -nostdlib -s -T hal.ld -Wl,--gc-sections \
            -Wl,--nmagic,--no-warn-rwx-segments \
            -Wl,--defsym=_flash_size=$flash,--defsym=_ram_size=$ram \
            -o "$chip-$program.elf" start.S system.c bench.c "$program.c" "$objects"/*.o -lgcc
    done
}

build stm32c031 c0 cortex-m0plus 32K 12K gpio uart spi wires target i2c timers stop calendar
build stm32g071 g0 cortex-m0plus 128K 36K gpio wires target timers stop second lpuart lptim rtc
build stm32u545 u5 cortex-m33 512K 192K gpio uart spi target i2c timers stop sd sound camera keyboard
build stm32u575 u5 cortex-m33 2048K 768K usb graphics keyboard psram nand
build stm32u5a5 u5 cortex-m33 4096K 2496K usb usb_high keyboard terminal ports dual
build stm32u5a9 u5 cortex-m33 4096K 2496K display
