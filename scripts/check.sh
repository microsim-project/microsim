#!/usr/bin/env bash
# The checks of CI (.github/workflows/ci.yml), apart from the tests, the build with
# the oldest supported Rust, `just semver` and `just publish-check`. Run the tests
# of what you changed with `just test-crate`.
#
# Prints a line per check, and the output of a check only if it fails. Stops
# at the first that does.
set -euo pipefail

# assemble nothing: clippy must build the tests from the cache, as in CI
export MICROSIM_ASM=offline

log="$(mktemp)"
trap 'rm -f "$log"' EXIT

green="" red="" reset="" tty=""
if [ -t 1 ]; then
  tty=1
  if [ -z "${NO_COLOR:-}" ]; then
    green=$'\e[32m' red=$'\e[31m' reset=$'\e[0m'
    # the output goes through a file, where cargo would leave colours out
    export CARGO_TERM_COLOR="${CARGO_TERM_COLOR:-always}"
  fi
fi

# check NAME COMMAND...: runs the command and prints how it went. `set -e`
# does not work inside the command, so functions chain with &&.
check() {
  local name="$1" start=$SECONDS status=0
  shift
  if [ -n "$tty" ]; then printf '  %s' "$name"; fi
  "$@" > "$log" 2>&1 || status=$?
  if [ -n "$tty" ]; then printf '\r'; fi
  if [ "$status" -eq 0 ]; then
    printf '%s✓%s %-10s %4ds\n' "$green" "$reset" "$name" $((SECONDS - start))
  else
    printf '%s✗%s %-10s %4ds\n' "$red" "$reset" "$name" $((SECONDS - start))
    cat "$log"
    exit "$status"
  fi
}

toml() {
  local files
  mapfile -t files < <(git ls-files '*.toml')
  RUST_LOG=error taplo fmt --check --diff "${files[@]}" &&
    RUST_LOG=error taplo check "${files[@]}"
}

# With the nightly rustfmt that nix develop names in RUSTFMT, or else the same
# one from rustup: the comment wrapping in rustfmt.toml needs a nightly, and
# another one may format differently. flake.nix has its date, as CI does.
format() {
  if [ -z "${RUSTFMT:-}" ] && command -v rustup > /dev/null; then
    local nightly
    nightly="nightly-$(sed -n 's/.*rust-bin\.nightly\."\([0-9-]*\)".*/\1/p' flake.nix)"
    if ! RUSTFMT="$(rustup which --toolchain "$nightly" rustfmt 2> /dev/null)"; then
      echo "no rustfmt of $nightly. Install it with:" >&2
      echo "rustup toolchain install $nightly --profile minimal --component rustfmt" >&2
      return 1
    fi
    export RUSTFMT
  fi
  if ! "${RUSTFMT:-rustfmt}" --version | grep -q nightly; then
    echo "rustfmt is not a nightly: run in nix develop, or set RUSTFMT" >&2
    return 1
  fi
  cargo fmt --all --check
}

check toml toml
check format format

# In tests, benches and examples too, with every feature.
check clippy cargo clippy --quiet --workspace --all-targets --all-features --locked -- -Dwarnings

check docs env RUSTDOCFLAGS="-D warnings" \
  cargo doc --quiet --workspace --no-deps --all-features --locked --exclude microsim-cli

check book mdbook build

# each feature alone, none and all of them. CI runs clippy on these, with the
# tests
check features cargo hack --each-feature check --locked --all-targets

# Advisories, licenses, bans and sources. Last, as the advisories need the
# network.
check deny cargo deny check all
