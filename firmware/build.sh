#!/bin/sh
# Rebuild the expected results of the shared test programs. Each chip's
# tests/firmware/build.sh compiles them for that chip.
# Needs a host C compiler.
set -eu
cd "$(dirname "$0")"

# Expected results come from running the same source on the host.
cc -O1 -ffp-contract=off -Wall -Wextra -o arith.host arith.c
./arith.host > arith.expected
rm arith.host
