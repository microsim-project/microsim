#!/usr/bin/env bash
set -euxo pipefail

# assemble nothing: the tests must build from the cache, as in CI
export MICROSIM_ASM=offline

# check toml file formatting
taplo fmt --check $(git ls-files '*.toml')

# check rust code formatting
cargo fmt --check

# check clippy warnings, in tests, benches and examples too
cargo clippy --workspace --all-targets -- -Dwarnings

# check that the docs build without warnings
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps

# run unit tests
cargo test

# check dependencies: advisories, licenses, bans and sources. Last, as
# the advisories need the network.
cargo deny check
