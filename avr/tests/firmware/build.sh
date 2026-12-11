#!/bin/sh
# Rebuild the checked-in test firmware and the expected results.
# Needs avr-gcc, avr-libc and a host C compiler.
set -eu
cd "$(dirname "$0")"

# Expected results come from running the same source on the host.
cc -O1 -ffp-contract=off -Wall -Wextra -o arith.host arith.c
./arith.host > arith.expected
rm arith.host

# Several optimisation levels, because each uses a different mix of
# instructions.
for opt in O0 Os O2; do
    avr-gcc -mmcu=atmega328p -"$opt" -Wall -Wextra -o "arith-$opt.elf" arith.c
done

# Directed instruction test, assembled without the C runtime.
avr-gcc -mmcu=atmega328p -nostartfiles -nostdlib -o instr.elf instr.S

# Timer interrupt firmware, idling in a busy loop and in sleep mode.
avr-gcc -mmcu=atmega328p -Os -Wall -Wextra -o blink.elf blink.c
avr-gcc -mmcu=atmega328p -Os -Wall -Wextra -DUSE_SLEEP -o blink-sleep.elf blink.c

# Serial echo, interrupt driven.
avr-gcc -mmcu=atmega328p -Os -Wall -Wextra -o echo.elf echo.c
