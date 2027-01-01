#!/bin/sh
# Rebuild the checked-in firmware of Solo 2, `solo2.elf`.
# Needs rustup, which gets the version of Rust that the firmware asks for,
# flip-link, arm-none-eabi-strip, and the network for the crates.
#
# The source is a submodule, or in the folder that SOLO2 names.
set -eu
cd "$(dirname "$0")"

solo2=${SOLO2:-../../../vendor/solo2}
if [ ! -d "$solo2/runners/lpc55" ]; then
    echo "fetch Solo 2's firmware: git submodule update --init vendor/solo2" >&2
    exit 1
fi
here=$PWD
mkdir -p ../../../target/tmp/solo2-build
CARGO_TARGET_DIR=$(cd ../../../target/tmp/solo2-build && pwd)
export CARGO_TARGET_DIR

# For the LPCXpresso55S69, without encryption of the file system, which needs keys
# in the protected flash, and with each request of a touch granted. All the
# applications are in but that for OpenPGP cards, opcard, which has the LGPL.
apps=admin-app,fido-authenticator,ndef-app,oath,oath-export,piv-authenticator,mldsa44-backend
cd "$solo2/runners/lpc55"
cargo build --locked --release --no-default-features --features \
    "$apps,board-lpcxpresso55,no-encrypted-storage,no-buttons,no-reset-time-window"
arm-none-eabi-strip -o "$here/solo2.elf" \
    "$CARGO_TARGET_DIR/thumbv8m.main-none-eabi/release/runner"
