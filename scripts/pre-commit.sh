#!/usr/bin/env bash
set -euxo pipefail

# check toml file formatting
taplo fmt --check

# check rust code formatting
cargo fmt --check

# check clippy warnings
cargo clippy -- -Dwarnings

# run unit tests
cargo test
