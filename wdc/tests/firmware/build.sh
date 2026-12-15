#!/bin/sh
# Rebuild the checked-in test firmware. Needs cc65 and binutils.
set -eu
cd "$(dirname "$0")"

for name in blink echo; do
    ca65 --cpu 65C02 -o "$name.o" "$name.s"
    ld65 -C sbc.cfg -o "$name" "$name.o"
    objcopy -I binary -O ihex --change-addresses 0x8000 "$name.code" "$name.code.hex"
    objcopy -I binary -O ihex --change-addresses 0xFFFA "$name.vectors" "$name.vectors.hex"
    # One file: the code's records without their end, then the vectors'.
    # objcopy gives each a start address record, which a 6502 has no use for.
    { grep -v '^:00000001FF' "$name.code.hex"; cat "$name.vectors.hex"; } |
        grep -v '^:04000003' > "$name.hex"
    rm "$name.o" "$name.code" "$name.vectors" "$name.code.hex" "$name.vectors.hex"
done
