#!/bin/sh
# Rebuild elfs/: riscv-arch-test's self-checking programs for the RP2350's
# Hazard3, from the configuration in rp2350/, and for the QingKe V2A, from that
# in qingke/. The latter are those in elfs/rv32e.
#
# Needs the submodule vendor/riscv-arch-test, uv, Sail 0.17.1's
# sail_riscv_sim and riscv32-none-elf-gcc on PATH:
#
#     nix develop .#riscv-arch-test -c riscv/tests/arch/build.sh
#
# The suite's Python environment is synced without nix develop's CC and CXX,
# which name the cross compiler.
#
# The programs are stripped to keep them small.
set -eu
here="$(cd "$(dirname "$0")" && pwd)"
suite="$here/../../../vendor/riscv-arch-test"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

[ -f "$suite/Makefile" ] || {
    echo "no suite: git submodule update --init vendor/riscv-arch-test" >&2
    exit 1
}
sail_riscv_sim --version | grep -qx 0.17.1 || {
    echo "needs Sail 0.17.1 as sail_riscv_sim" >&2
    exit 1
}

cd "$suite"
unset CC CXX
uv sync --frozen
make CONFIG_FILES="$here/rp2350/test_config.yaml" WORKDIR="$work" CLEAN_INTERMEDIATES=True
# The same for RV32E, which the suite's own program cannot build.
uv run python "$here/qingke/rv32e.py" "$here/qingke/test_config.yaml" \
    --workdir "$work" --clean-intermediates

rm -rf "$here/elfs"
cp -r "$work/rp2350/elfs" "$here/elfs"
cp -r "$work/qingke/elfs/rv32e" "$here/elfs/rv32e"
find "$here/elfs" -name '*.elf' -exec riscv32-none-elf-strip {} +
