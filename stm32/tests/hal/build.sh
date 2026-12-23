#!/bin/sh
# Rebuild the checked-in programs that use ST's HAL.
# Needs arm-none-eabi-gcc and git, and the network to fetch the HAL.
#
# The HAL has the BSD 3-Clause licence, which LICENSE.txt has.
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

HAL=$SOURCE/stm32c0xx_hal_driver
OBJECTS=$SOURCE/stm32c031
CC="arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -Os -ffunction-sections -fdata-sections
    -DSTM32C031xx -DUSE_HAL_DRIVER -I. -isystem $HAL/Inc
    -isystem $SOURCE/STM32CubeC0/Drivers/CMSIS/Include -isystem $SOURCE/cmsis_device_c0/Include"
rm -rf "$OBJECTS"
mkdir -p "$OBJECTS"
for source in "$HAL"/Src/*_hal*.c; do
    case $source in *template*) continue ;; esac
    # The HAL is not free of warnings.
    $CC -w -c -o "$OBJECTS/$(basename "$source" .c).o" "$source" &
done
wait
for program in gpio uart spi wires target i2c timers stop calendar; do
    # Without --nmagic the ELF headers would be in the first segment, before the
    # flash.
    $CC -Wall -Wextra -nostartfiles -nostdlib -s -T hal.ld -Wl,--gc-sections \
        -Wl,--nmagic,--no-warn-rwx-segments \
        -Wl,--defsym=_flash_size=32K,--defsym=_ram_size=12K \
        -o "stm32c031-$program.elf" start.S system.c bench.c "$program.c" "$OBJECTS"/*.o -lgcc
done
