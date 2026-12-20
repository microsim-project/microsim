#!/usr/bin/env bash
# Rebuild every crate's cache of assembled test programs from scratch,
# which also removes the programs no test uses any more. Needs the
# toolchains the macros run: avr-gcc with avr-libc, arm-none-eabi-gcc,
# riscv32-none-elf-gcc, cc65, SDCC, pioasm and msp430-elf-gcc.
set -euxo pipefail
cd "$(dirname "$0")/.."

find . -name target -prune -o -name resources -prune -o -name .claude -prune -o \
    \( -path '*/tests/asm/*.elf' -o -path '*/tests/asm/*.hex' \
    -o -path '*/tests/asm/*.json' \) -type f -print0 | xargs -0 rm -f --
MICROSIM_ASM=update cargo test --workspace --all-targets --all-features --no-run
