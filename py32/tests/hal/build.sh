#!/bin/sh
# Rebuild the checked-in programs that use Puya's HAL.
# Needs arm-none-eabi-gcc and git, and the network to fetch the HAL.
#
# The HAL comes from OpenPuya, an unofficial mirror of Puya's releases. Its
# drivers have the BSD 3-Clause licence, which LICENSE.txt has. CherryUSB, in the
# repositories of the PY32F072 and the PY32F072-E, has the Apache License 2.0.
set -eu
cd "$(dirname "$0")"

SOURCE=../../../target/tmp/puya-hal-build
# fetch NAME COMMIT FOLDER...: folders of a repository of OpenPuya, at a commit.
fetch() {
    name=$1 commit=$2
    shift 2
    [ -d "$SOURCE/$name/.git" ] || git init -q "$SOURCE/$name"
    git -C "$SOURCE/$name" cat-file -e "$commit" 2>/dev/null ||
        git -C "$SOURCE/$name" fetch -q --depth 1 --filter=blob:none \
            "https://github.com/OpenPuya/$name.git" "$commit"
    git -C "$SOURCE/$name" sparse-checkout set "$@"
    git -C "$SOURCE/$name" checkout -q "$commit"
}
# Release 1.5.0, and releases 1.2.1.
fetch PY32F0xx_Firmware ae83041d2ed88a0eace4fb4ab522a41c83882a92 Drivers
fetch PY32F002B_Firmware 394627d99085c5eae72142503b0405b84428bb20 Drivers
fetch PY32L020_Firmware dc5935d4960b730671c867e3edd9b70762a133a6 Drivers
# Release 0.6.0.
fetch PY32F031_Firmware 96600bee4f613e2971e260aa7f5e2a55a724b04e Drivers
# Release 0.5.6.
fetch PY32F032_Firmware 36cb236dc170000e7d4fa8b5605710e40c76bde7 Drivers
# Release 0.5.9.
fetch PY32L090_Firmware e5bc609e6a8c1a3965325868725f5890b1c41f1c Drivers
# Releases 1.1.1.
fetch PY32F040_Firmware 3a3e586720fcca21d59ecb04bc9cf3c95261cd6e Drivers
fetch PY32F040E_Firmware dadb69bf9b2e00257dbbbba56e434c2c38bca182 Drivers
fetch PY32F072_Firmware 0b646fb7705f3c1f29de27e613c047ddd0cdf770 Drivers \
    Middlewares/Third_Party/CherryUSB
fetch PY32F072E_Firmware ee645ef6e2f10342f8c49ebd1e7576c61149204f Drivers \
    Middlewares/Third_Party/CherryUSB

# build CHIP DEFINE FLASH RAM REPOSITORY DRIVER PROGRAM...: each program as
# CHIP-PROGRAM.elf. MIDDLEWARE has the folders of more headers and sources.
MIDDLEWARE=
build() {
    chip=$1 define=$2 flash=$3 ram=$4 drivers=$SOURCE/$5/Drivers hal=$6
    shift 6
    objects=$SOURCE/$chip
    CC="arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -Os -ffunction-sections -fdata-sections
        -D$define -DUSE_HAL_DRIVER -I. -isystem $drivers/$hal/Inc -isystem $drivers/CMSIS/Include
        $(printf ' -isystem %s' "$drivers"/CMSIS/Device/*/Include $MIDDLEWARE)"
    rm -rf "$objects"
    mkdir -p "$objects"
    for source in "$drivers/$hal"/Src/*_hal*.c $(printf '%s/*.c ' $MIDDLEWARE); do
        case $source in *template* | *'*'*) continue ;; esac
        # The HAL is not free of warnings.
        $CC -w -c -o "$objects/$(basename "$source" .c).o" "$source" &
    done
    wait
    # Without --nmagic the ELF headers would be in the first segment, before the
    # flash.
    for program; do
        $CC -Wall -Wextra -nostartfiles -nostdlib -s -T hal.ld -Wl,--gc-sections \
            -Wl,--nmagic,--no-warn-rwx-segments \
            -Wl,--defsym=_flash_size="$flash",--defsym=_ram_size="$ram" \
            -o "$chip-$program.elf" start.S system.c bench.c "$program.c" "$objects"/*.o -lgcc
    done
}
F0="PY32F0xx_Firmware PY32F0xx_HAL_Driver"
build py32f030 PY32F030x8 64K 8K $F0 \
    gpio uart spi i2c target timers analog stop storage led
build py32f031 PY32F031x8 64K 8K PY32F031_Firmware PY32F031_HAL_Driver \
    gpio uart spi i2c target timers pairs measure maths stop storage lcd
build py32f032 PY32F032x8 64K 8K PY32F032_Firmware PY32F032_HAL_Driver \
    gpio uart ports spi i2c target timers fast levels stop ebb storage
build py32f040 PY32F040xB 128K 16K PY32F040_Firmware PY32F040_HAL_Driver \
    gpio uart spi i2c target waves links sense stop storage lcd
build py32f040e PY32F040ExB 128K 16K PY32F040E_Firmware PY32F040E_HAL_Driver \
    gpio uart spi i2c target waves links sense stop storage lcd
build py32f003 PY32F003x8 64K 8K $F0 tour
build py32f002a PY32F002Ax5 20K 3K $F0 tour
build py32f002b PY32F002Bx5 24K 3K PY32F002B_Firmware PY32F002B_HAL_Driver tour
build py32l020 PY32L020x5 24K 3K PY32L020_Firmware PY32L020_HAL_Driver tour deep
# In 8 KB, as Stop 1 and Stop 3 switch the rest of the SRAM off.
build py32l090 PY32L090xC 256K 8K PY32L090_Firmware PY32L090_HAL_Driver \
    gpio uart ports spi i2c target pulses senses modes storage panel
# cherry REPOSITORY: MIDDLEWARE for its CherryUSB.
cherry() {
    folder=$SOURCE/$1/Middlewares/Third_Party/CherryUSB
    MIDDLEWARE="$folder/common $folder/core $folder/port $folder/class/cdc"
}
cherry PY32F072_Firmware
build py32f072 PY32F072xB 128K 16K PY32F072_Firmware PY32F072_HAL_Driver usb can ttcan
cherry PY32F072E_Firmware
build py32f072e PY32F072ExB 128K 16K PY32F072E_Firmware PY32F072E_HAL_Driver usb can ttcan
