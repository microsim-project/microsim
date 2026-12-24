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
# receives, on the ATmega32U4 and the ATmega16U2.
avr-gcc -mmcu=atmega32u4 -Os -Wall -Wextra -o usb-device-32u4.elf usb-device.c
avr-gcc -mmcu=atmega16u2 -Os -Wall -Wextra -o usb-device-16u2.elf usb-device.c

# The USB to serial firmware of the Arduino Uno R3's ATmega16U2, built as its
# makefile does: see usb-serial/README.md.
usb=LUFA/Drivers/USB
(
    cd usb-serial
    avr-gcc -mmcu=atmega16u2 -w -Os -std=gnu99 \
        -funsigned-char -funsigned-bitfields -ffunction-sections -fno-inline-small-functions \
        -fpack-struct -fshort-enums -fno-strict-aliasing -Wl,--relax -Wl,--gc-sections \
        -DF_CPU=16000000UL -DF_CLOCK=16000000UL -DBOARD=BOARD_USER -DARDUINO_MODEL_PID=0x0001 \
        -DUSB_DEVICE_ONLY -DFIXED_CONTROL_ENDPOINT_SIZE=8 -DFIXED_NUM_CONFIGURATIONS=1 \
        -DUSE_FLASH_DESCRIPTORS -DINTERRUPT_CONTROL_ENDPOINT -DDEVICE_STATE_AS_GPIOR=0 \
        "-DUSE_STATIC_OPTIONS=(USB_DEVICE_OPT_FULLSPEED | USB_OPT_REG_ENABLED | USB_OPT_AUTO_PLL)" \
        -DAVR_RESET_LINE_PORT=PORTD -DAVR_RESET_LINE_DDR=DDRD "-DAVR_RESET_LINE_MASK=(1 << 7)" \
        -DTX_RX_LED_PULSE_MS=3 -DPING_PONG_LED_PULSE_MS=100 \
        -I. -Iarduino-usbserial -o ../usb-serial.elf \
        arduino-usbserial/Arduino-usbserial.c arduino-usbserial/Descriptors.c \
        $usb/LowLevel/Device.c $usb/LowLevel/Endpoint.c $usb/LowLevel/USBController.c \
        $usb/LowLevel/USBInterrupt.c $usb/HighLevel/Events.c $usb/HighLevel/USBTask.c \
        $usb/HighLevel/DeviceStandardReq.c $usb/HighLevel/ConfigDescriptor.c \
        $usb/Class/Device/CDC.c
)
