#!/usr/bin/env bash
set -euxo pipefail

# taplo is used to check toml configuration files.
cargo install --locked taplo-cli

# cargo deny is used to check dependencies for issues.
cargo install --locked cargo-deny
