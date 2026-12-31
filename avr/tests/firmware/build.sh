#!/bin/sh
# Rebuild the checked-in test firmware and the expected results.
# Needs avr-gcc, avr-libc and a host C compiler.
set -eu
cd "$(dirname "$0")"

# Several optimisation levels, because each uses a different mix of
# instructions.
for opt in O0 Os O2; do
    avr-gcc -mmcu=atmega328p -"$opt" -Wall -Wextra -o "arith-$opt.elf" ../../../firmware/arith.c
done

# The unoptimised program and the one optimised for speed do not fit the flash of
# the ATtiny84A and the ATtiny85.
for chip in attiny84a attiny85; do
    for opt in O1 Os; do
        avr-gcc -mmcu="$chip" -"$opt" -Wall -Wextra -o "arith-$chip-$opt.elf" ../../../firmware/arith.c
    done
done

# A voltage sampled and sent over SPI, and registers behind a two-wire slave,
# both with the USI of the ATtiny. The first needs an ADC, which the ATtiny2313A
# and 4313 do not have, and OC0A, which the ATtiny261A, 461A and 861A do not.
#
# avr-gcc does not find the start-up code of chips without SPH in the avr-libc of
# nixpkgs, so this names its directory.
tiny_stack="$(dirname "$(avr-gcc -mmcu=attiny84a -print-file-name=crtattiny84a.o)")/tiny-stack/"
for chip in attiny24a attiny44a attiny84a attiny25 attiny45 attiny85; do
    avr-gcc -mmcu="$chip" -B"$tiny_stack" -Os -Wall -Wextra -o "$chip-spi.elf" attiny-spi.c
done
for chip in attiny2313a attiny4313 attiny24a attiny44a attiny84a attiny25 attiny45 attiny85 \
    attiny261a attiny461a attiny861a; do
    avr-gcc -mmcu="$chip" -B"$tiny_stack" -Os -Wall -Wextra -o "$chip-two-wire.elf" attiny-two-wire.c
done

# Directed instruction test, assembled without the C runtime.
avr-gcc -mmcu=atmega328p -nostartfiles -nostdlib -o instr.elf instr.S

# Timer interrupt firmware, idling in a busy loop and in sleep mode.
avr-gcc -mmcu=atmega328p -Os -Wall -Wextra -o blink.elf blink.c
avr-gcc -mmcu=atmega328p -Os -Wall -Wextra -DUSE_SLEEP -o blink-sleep.elf blink.c

# Serial echo, interrupt driven.
avr-gcc -mmcu=atmega328p -Os -Wall -Wextra -o echo.elf echo.c

# Code above 128 kB and a table above 64 kB, on the ATmega2560.
avr-gcc -mmcu=atmega2560 -Os -Wall -Wextra \
    -Wl,--section-start=.far=0x30000 -Wl,--section-start=.fartable=0x18000 \
    -o far.elf far.c

# Three-byte return addresses, EICALL, EIJMP and ELPM, on the ATmega2560.
avr-gcc -mmcu=atmega2560 -nostartfiles -nostdlib \
    -Wl,--section-start=.far=0x30000 -Wl,--section-start=.table=0xFFFC \
    -o far-diff.elf far.S

# Times the external memory interface. Also a test to run on an Arduino Mega
# 2560: see the source.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o xmem-timing.elf xmem-timing.c

# What the external memory interface does on its pins during internal
# accesses. A test to run on an Arduino Mega 2560: see the source.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o xmem-internal.elf xmem-internal.c

# What the datasheet leaves open about the watchdog and the sleep modes. Tests
# to run on an Arduino Mega 2560: see the sources.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o watchdog.elf watchdog.c
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o sleep.elf sleep.c

# Timings that the datasheet leaves open about the CPU, SPM, the EEPROM, the
# interrupts, CLKPR and Timer/Counter2's prescaler. A test to run on an
# Arduino Mega 2560: see the source.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o timing.elf timing.c

# What the datasheet leaves open about the ADC and the analog comparator. A
# test to run on an Arduino Mega 2560: see the source.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o analog.elf analog.c

# What the datasheet leaves open about EEPROM writes and IVCE. A test to run
# on an Arduino Mega 2560: see the source.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o eeprom.elf eeprom.c

# More of what the datasheet leaves open about the input capture of the
# comparator, the differential conversions and DIDR. A test to run on an
# Arduino Mega 2560: see the source.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o analog-edges.elf analog-edges.c

# When the CPU reads the end of the ADC's first conversion in ADCSRA. A test
# to run on an Arduino Mega 2560: see the source.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o adif.elf adif.c

# How long the first conversion since ADEN takes, single ended and
# differential, at phases of CKADC2. A test to run on an Arduino Mega 2560:
# see the source.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o first-differential.elf first-differential.c

# When the ADC's auto triggered conversions start, sample and end, and whether
# clearing ACD sets ACI. A test to run on an Arduino Mega 2560: see the
# source.
avr-gcc -mmcu=atmega2560 -DF_CPU=16000000UL -Os -Wall -Wextra -o triggered.elf triggered.c

# A USB device that answers the standard requests and sends back what it
# receives, on the ATmega32U4 and the ATmega16U2, and at low speed on the
# ATmega32U4.
avr-gcc -mmcu=atmega32u4 -Os -Wall -Wextra -o usb-device-32u4.elf usb-device.c
avr-gcc -mmcu=atmega16u2 -Os -Wall -Wextra -o usb-device-16u2.elf usb-device.c
avr-gcc -mmcu=atmega32u4 -DLOW_SPEED -Os -Wall -Wextra -o usb-device-low-speed.elf usb-device.c

# What the ATmega32U4's datasheet leaves open about its USB controller. A test
# to run on a board with usb-measure.py: see the source.
avr-gcc -mmcu=atmega32u4 -DF_CPU=16000000UL -Os -Wall -Wextra -o usb-measure.elf usb-measure.c

# What follows builds from Arduino's core for AVR and two versions of LUFA, which
# are submodules.
vendor=$(cd ../../.. && pwd)/vendor
arduino=$vendor/ArduinoCore-avr
for module in ArduinoCore-avr/cores lufa-100807/LUFA lufa-111009/LUFA; do
    if [ ! -e "$vendor/$module" ]; then
        echo "The rest needs: git submodule update --init vendor/${module%/*}" >&2
        exit 1
    fi
done

# The USB to serial firmware of the Arduino Uno R3's ATmega16U2, built as its
# makefile does: see usb-serial/README.md.
lufa=$vendor/lufa-100807
usb=$lufa/LUFA/Drivers/USB
usbserial=$arduino/firmwares/atmegaxxu2/arduino-usbserial
avr-gcc -mmcu=atmega16u2 -w -Os -std=gnu99 \
    -funsigned-char -funsigned-bitfields -ffunction-sections -fno-inline-small-functions \
    -fpack-struct -fshort-enums -fno-strict-aliasing -Wl,--relax -Wl,--gc-sections \
    -DF_CPU=16000000UL -DF_CLOCK=16000000UL -DBOARD=BOARD_USER -DARDUINO_MODEL_PID=0x0001 \
    -DUSB_DEVICE_ONLY -DFIXED_CONTROL_ENDPOINT_SIZE=8 -DFIXED_NUM_CONFIGURATIONS=1 \
    -DUSE_FLASH_DESCRIPTORS -DINTERRUPT_CONTROL_ENDPOINT -DDEVICE_STATE_AS_GPIOR=0 \
    "-DUSE_STATIC_OPTIONS=(USB_DEVICE_OPT_FULLSPEED | USB_OPT_REG_ENABLED | USB_OPT_AUTO_PLL)" \
    -DAVR_RESET_LINE_PORT=PORTD -DAVR_RESET_LINE_DDR=DDRD "-DAVR_RESET_LINE_MASK=(1 << 7)" \
    -DTX_RX_LED_PULSE_MS=3 -DPING_PONG_LED_PULSE_MS=100 \
    -I"$lufa" -I"$usbserial" -o usb-serial.elf \
    "$usbserial/Arduino-usbserial.c" "$usbserial/Descriptors.c" \
    "$usb/LowLevel/Device.c" "$usb/LowLevel/Endpoint.c" "$usb/LowLevel/USBController.c" \
    "$usb/LowLevel/USBInterrupt.c" "$usb/HighLevel/Events.c" "$usb/HighLevel/USBTask.c" \
    "$usb/HighLevel/DeviceStandardReq.c" "$usb/HighLevel/ConfigDescriptor.c" \
    "$usb/Class/Device/CDC.c"

# The boot loader of the Arduino Leonardo and two of LUFA's demos: see
# leonardo/README.md.
#
# GCC 16.2 makes the boot loader too big for its 4 kB without -flto. With it, it
# clears r18 after restoring it in the handler of TIMER1_COMPA, unless
# -mno-gas-isr-prologues is given.
lufa=$vendor/lufa-111009
usb=$lufa/LUFA/Drivers/USB
demos=$lufa/Demos/Device/ClassDriver
leonardo() {
    out=$1
    shift
    avr-gcc -mmcu=atmega32u4 -w -Os -std=gnu99 -fcommon \
        -funsigned-char -funsigned-bitfields -ffunction-sections -fno-inline-small-functions \
        -fpack-struct -fshort-enums -fno-strict-aliasing -Wl,--relax -Wl,--gc-sections \
        -mcall-prologues -DF_CPU=16000000UL -DF_USB=16000000UL -DARCH=ARCH_AVR8 \
        -DBOARD=BOARD_USER -DUSB_DEVICE_ONLY \
        -DFIXED_CONTROL_ENDPOINT_SIZE=8 -DFIXED_NUM_CONFIGURATIONS=1 \
        "-DUSE_STATIC_OPTIONS=(USB_DEVICE_OPT_FULLSPEED | USB_OPT_REG_ENABLED | USB_OPT_AUTO_PLL)" \
        -I. -I"$lufa" -o "../$out" "$@" \
        "$usb/Core/AVR8/Device_AVR8.c" "$usb/Core/AVR8/Endpoint_AVR8.c" \
        "$usb/Core/AVR8/EndpointStream_AVR8.c" "$usb/Core/AVR8/USBController_AVR8.c" \
        "$usb/Core/AVR8/USBInterrupt_AVR8.c" "$usb/Core/Events.c" "$usb/Core/USBTask.c" \
        "$usb/Core/DeviceStandardReq.c" "$usb/Core/ConfigDescriptor.c"
}
caterina=$arduino/bootloaders/caterina
(
    cd leonardo
    leonardo caterina.elf -flto -mno-gas-isr-prologues -I"$caterina" \
        -DDEVICE_VID=0x1209UL -DDEVICE_PID=0x0001UL \
        -DBOOT_START_ADDR=0x7000UL -Wl,--section-start=.text=0x7000 \
        -DDEVICE_STATE_AS_GPIOR=0 -DORDERED_EP_CONFIG -DUSE_RAM_DESCRIPTORS \
        -DNO_INTERNAL_SERIAL -DNO_DEVICE_SELF_POWER -DNO_DEVICE_REMOTE_WAKEUP \
        -DNO_SOF_EVENTS -DNO_LOCK_BYTE_WRITE_SUPPORT \
        "$caterina/Caterina.c" "$caterina/Descriptors.c"
    leonardo lufa-keyboard.elf -DUSE_FLASH_DESCRIPTORS -I"$demos/Keyboard" \
        "$demos/Keyboard/Keyboard.c" "$demos/Keyboard/Descriptors.c" "$usb/Class/Device/HID.c"
    leonardo lufa-virtual-serial.elf -DUSE_FLASH_DESCRIPTORS -I"$demos/VirtualSerial" \
        "$demos/VirtualSerial/VirtualSerial.c" "$demos/VirtualSerial/Descriptors.c" \
        "$usb/Class/Device/CDC.c"
)

# A sketch with Arduino's core for the Leonardo: see leonardo-sketch/README.md.
# The options are those of its platform.txt, with -mno-gas-isr-prologues for the
# bug above.
objects=$(mktemp -d)
trap 'rm -rf "$objects"' EXIT
sketch() {
    compiler=$1
    source=$2
    shift 2
    "$compiler" -mmcu=atmega32u4 -w -Os -ffunction-sections -fdata-sections \
        -flto -mno-gas-isr-prologues -DF_CPU=16000000L -DARDUINO=10819 \
        -DARDUINO_AVR_LEONARDO -DARDUINO_ARCH_AVR -DUSB_VID=0x1209 -DUSB_PID=0x0001 \
        '-DUSB_MANUFACTURER="Unknown"' '-DUSB_PRODUCT="USB IO board"' \
        -I"$arduino/cores/arduino" -I"$arduino/variants/leonardo" \
        "$@" -c "$source" -o "$objects/$(basename "$source").o"
}
for source in "$arduino"/cores/arduino/*.c; do
    sketch avr-gcc "$source" -std=gnu11
done
for source in "$arduino"/cores/arduino/*.cpp leonardo-sketch/sketch.cpp; do
    sketch avr-g++ "$source" -std=gnu++11 -fpermissive -fno-exceptions \
        -fno-threadsafe-statics -Wno-error=narrowing
done
sketch avr-gcc "$arduino/cores/arduino/wiring_pulse.S" -x assembler-with-cpp
avr-gcc -mmcu=atmega32u4 -w -Os -flto -fuse-linker-plugin -mno-gas-isr-prologues \
    -Wl,--gc-sections -o leonardo-sketch.elf "$objects"/*.o -lm
