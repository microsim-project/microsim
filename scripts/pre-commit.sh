#!/usr/bin/env bash
# The checks of CI (.github/workflows/ci.yml), apart from the build with the
# oldest supported Rust, `just semver` and `just publish-check`.
set -euxo pipefail

# assemble nothing: the tests must build from the cache, as in CI
export MICROSIM_ASM=offline

# check toml file formatting and syntax
RUST_LOG=error taplo fmt --check $(git ls-files '*.toml')
RUST_LOG=error taplo check $(git ls-files '*.toml')

# check rust code formatting, with the nightly rustfmt that nix develop
# names in RUSTFMT, or else rustup's nightly: the comment wrapping in
# rustfmt.toml needs one
if [ -z "${RUSTFMT:-}" ] && command -v rustup > /dev/null; then
  RUSTFMT="$(rustup which --toolchain nightly rustfmt)"
  export RUSTFMT
fi
if ! "${RUSTFMT:-rustfmt}" --version | grep -q nightly; then
  echo "rustfmt is not a nightly: run in nix develop, or set RUSTFMT" >&2
  exit 1
fi
cargo fmt --all --check

# check clippy warnings, in tests, benches and examples too. Only the
# microsim façade has features: turning them all on lints everything
# through it.
cargo clippy --quiet --workspace --all-targets --all-features --locked -- -Dwarnings

# check that the docs build without warnings
RUSTDOCFLAGS="-D warnings" cargo doc --quiet --workspace --no-deps --all-features --locked --exclude microsim-cli

# run the tests, and build the façade with no features
cargo test --quiet --workspace --locked --no-fail-fast --all-features
cargo check --quiet -p microsim --locked --no-default-features

# check dependencies: advisories, licenses, bans and sources. Last, as
# the advisories need the network.
cargo deny check all
