#!/bin/sh
# Rebuild the checked-in programs that others wrote for a PY32.
# Needs rustup with the thumbv6m-none-eabi target, arm-none-eabi-strip and git,
# and the network to fetch the sources.
#
# They are examples, unchanged, of two hardware abstraction layers in Rust:
# https://github.com/py32-rs/py32-hal, whose examples run on Embassy, and
# https://github.com/py32-rust/py32f0xx-hal. These and the crates that they link
# are under the Apache License 2.0, which LICENSE-APACHE of this crate has, or the
# MIT licence, at your choice, but for cordyceps, of Eliza Weisman and others,
# and void, of Jonathan Reem, which have the licence in LICENSE-MIT.txt.
#
# The repositories have no Cargo.lock for the examples, so those used are here.
set -eu
cd "$(dirname "$0")"

HERE=$(pwd)
SOURCE=$(cd ../../.. && pwd)/target/tmp/third-party-build
export CARGO_TARGET_DIR="$SOURCE/target"
# No paths of this machine in the programs. Cargo adds these flags to those of
# the repositories.
FLAGS="target.thumbv6m-none-eabi.rustflags = [
    '--remap-path-prefix=$SOURCE=/source',
    '--remap-path-prefix=${CARGO_HOME:-$HOME/.cargo}=/cargo',
]"

# fetch NAME COMMIT: a repository at a commit.
fetch() {
    [ -d "$SOURCE/$2/.git" ] || git init -q "$SOURCE/$2"
    git -C "$SOURCE/$2" cat-file -e "$3" 2>/dev/null ||
        git -C "$SOURCE/$2" fetch -q --depth 1 "https://github.com/$1/$2.git" "$3"
    git -C "$SOURCE/$2" checkout -q -f "$3"
}
fetch py32-rs py32-hal 9162289364d85785f7065ac0422af315bf95c820
fetch py32-rust py32f0xx-hal d594a69cea13580b67ad755c5b701695cdd56a9e

# build LOCK FOLDER KIND CARGO-FLAGS PROGRAM...: each program as
# LOCK-PROGRAM.elf, with the dependencies of LOCK.lock.
build() {
    lock=$1 folder=$SOURCE/$2 kind=$3 flags=$4
    shift 4
    # The folder may be in the workspace of this repository.
    grep -q '^\[workspace\]' "$folder/Cargo.toml" || echo '[workspace]' >> "$folder/Cargo.toml"
    [ ! -e "$lock.lock" ] || cp "$lock.lock" "$folder/Cargo.lock"
    for program; do
        # shellcheck disable=SC2086
        (cd "$folder" && cargo --config "$FLAGS" build -q --release \
            --target thumbv6m-none-eabi $flags "--$kind" "$program")
        out=$CARGO_TARGET_DIR/thumbv6m-none-eabi/release
        [ "$kind" = bin ] || out=$out/examples
        arm-none-eabi-strip -R .defmt -o "$HERE/$lock-$program.elf" "$out/$program"
    done
    cp "$folder/Cargo.lock" "$lock.lock"
}
build py32-hal-f030 py32-hal/examples/py32f030 bin "" usart_buffered i2c_slave_async_dma
build py32-hal-f002b py32-hal/examples/py32f002b bin "" usart
build py32-hal-f072 py32-hal/examples/py32f072 bin "" usb_serial
build py32f0xx-hal py32f0xx-hal example "--features py32f030xx6,defmt" serial_echo pwm
