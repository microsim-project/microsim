#!/usr/bin/env bash
# The checks of CI (.github/workflows/ci.yml), apart from the build with the
# oldest supported Rust, `just semver` and `just publish-check`.
#
# Prints a line per check, and the output of a check only if it fails. Stops
# at the first that does.
set -euo pipefail

# assemble nothing: the tests must build from the cache, as in CI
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

# With the nightly rustfmt that nix develop names in RUSTFMT, or else rustup's
# nightly: the comment wrapping in rustfmt.toml needs one.
format() {
  if [ -z "${RUSTFMT:-}" ] && command -v rustup > /dev/null; then
    RUSTFMT="$(rustup which --toolchain nightly rustfmt)" || return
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

# nextest does not run doctests
check tests cargo nextest run --workspace --locked --no-fail-fast --all-features \
  --cargo-quiet --show-progress none --status-level none --final-status-level fail
check doctests cargo test --quiet --doc --workspace --locked --no-fail-fast --all-features

# the façade builds without features too
check features cargo check --quiet -p microsim --locked --no-default-features
# and with one series of the STM32, or with the PY32 alone
for feature in stm32f4 py32; do
  check "$feature" cargo check --quiet -p microsim --locked --no-default-features \
    --features "$feature"
done

# microsim-stm32 without a series, and with each alone, and their tests
for series in "" stm32c0 stm32f3 stm32f4 stm32g0 stm32u5; do
  check "stm32 ${series:-none}" cargo clippy --quiet -p microsim-stm32 --all-targets --locked \
    --features "$series" -- -Dwarnings
done

# Advisories, licenses, bans and sources. Last, as the advisories need the
# network.
check deny cargo deny check all
