#!/bin/sh
# Rebuild elfs/: riscv-arch-test's self-checking programs for the RP2350's
# Hazard3, from the configuration in rp2350/.
#
# Needs the submodule vendor/riscv-arch-test, uv, Sail 0.17.1's
# sail_riscv_sim and riscv32-none-elf-gcc on PATH. `nix develop` has the
# compiler. The suite's Python environment is synced without nix develop's
# CC and CXX, which name the cross compiler.
#
# The PMP suite is left out, as the core does not model the PMP yet. The
# programs are stripped to keep them small.
set -eu
here="$(cd "$(dirname "$0")" && pwd)"
suite="$here/../../../../vendor/riscv-arch-test"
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

(cd "$suite" && env -u CC -u CXX uv sync --frozen)
env -u CC -u CXX make -C "$suite" \
    CONFIG_FILES="$here/rp2350/test_config.yaml" \
    WORKDIR="$work" \
    EXCLUDE_EXTENSIONS=PMP \
    CLEAN_INTERMEDIATES=True

rm -rf "$here/elfs"
cp -r "$work/rp2350/elfs" "$here/elfs"
find "$here/elfs" -name '*.elf' -exec riscv32-none-elf-strip {} +
