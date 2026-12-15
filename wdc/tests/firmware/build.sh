#!/bin/sh
# Rebuild the checked-in test firmware. Needs cc65 and binutils.
set -eu
cd "$(dirname "$0")"

ca65 --cpu 65C02 -o blink.o blink.s
ld65 -C sbc.cfg -o blink blink.o
objcopy -I binary -O ihex --change-addresses 0x8000 blink.code blink.code.hex
objcopy -I binary -O ihex --change-addresses 0xFFFA blink.vectors blink.vectors.hex
# One file: the code's records without their end, then the vectors'.
# objcopy gives each a start address record, which a 6502 has no use for.
{ grep -v '^:00000001FF' blink.code.hex; cat blink.vectors.hex; } | grep -v '^:04000003' > blink.hex
rm blink.o blink.code blink.vectors blink.code.hex blink.vectors.hex
