#!/bin/sh
# Rebuild the checked-in STM8S103F3 test firmware, as Intel HEX.
# Needs SDCC.
set -eu
cd "$(dirname "$0")"

# build SOURCE OUTPUT [SDCC FLAGS...]
build() {
    source=$1
    output=$2
    shift 2
    work=$(mktemp -d)
    sdcc -mstm8 --std-c99 -o "$work/" "$@" "$source.c"
    cp "$work/$source.ihx" "$output.ihx"
    rm -r "$work"
}

# PB5 blinking from a busy loop, at 16 MHz and at the 2 MHz of reset.
build blink blink
build blink blink-2mhz -DRESET_CLOCK

# UART1 echoing in upper case, at 16 MHz and 115 200 Bd.
build echo echo
