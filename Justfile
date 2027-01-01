# Tasks for working on Microsim. Most need the tools of `nix develop`.

# The oldest supported Rust, from rust-version in Cargo.toml.
msrv := `sed -n 's/^rust-version = "\(.*\)"/\1/p' Cargo.toml`

# List available targets
list:
  @just --list

# Run the tests, as CI does
test *args:
  cargo test --workspace --all-features --locked --no-fail-fast {{args}}

# Run the tests of one crate, such as `microsim-stm32`, or of one module, with its name after it
test-crate crate *args:
  cargo test -p {{crate}} --all-features {{args}}

# Run the tests with the ignored ones: the differential tests, and the RP2040 boot ROM's
test-all:
  cargo test --workspace --all-features --no-fail-fast -- --include-ignored

# Run the checks of CI but for the tests, before handing over a change
check:
  scripts/check.sh

# Format the Rust and TOML files, with the nightly rustfmt that RUSTFMT names, as in `nix develop`,
# or else the same one from rustup
fmt:
  if [ -n "${RUSTFMT:-}" ]; then cargo fmt --all; else cargo +nightly-"$(sed -n 's/.*rust-bin\.nightly\."\([0-9-]*\)".*/\1/p' flake.nix)" fmt --all; fi
  taplo fmt $(git ls-files '*.toml')

# Lint with clippy, with warnings denied
clippy:
  cargo clippy --workspace --all-targets --all-features --locked -- -Dwarnings

# Build the docs, with warnings denied
doc *args:
  RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps --all-features {{args}}

# Build the book of docs/ into target/book
book *args:
  mdbook build {{args}}

# Serve the book of docs/ and rebuild it on a change, such as `just book-serve --open`
book-serve *args:
  mdbook serve {{args}}

# Build the site of GitHub Pages into target/site, which has the book in a folder for its version
site:
  scripts/site.sh

# Build with the oldest supported Rust
msrv:
  cargo +{{msrv}} check --workspace --all-targets --all-features --locked

# Check the dependencies: advisories, licences, bans and sources
deny:
  cargo deny check all

# Check that the crates' versions fit the changes of their APIs since the published ones
semver:
  scripts/semver.sh

# Check that every crate can be published, without publishing
publish-check *args:
  cargo publish --workspace --dry-run --locked {{args}}

# Assemble the inline test programs of one crate into its cache, such as `microsim-stm32`
asm crate:
  MICROSIM_ASM=update cargo test -p {{crate}} --all-targets --all-features --no-run

# Rebuild every crate's cache of test programs, dropping unused ones
asm-cache:
  scripts/asm-cache.sh

# Rebuild the test firmware in a directory with a build.sh, such as `stm32/tests/firmware`
firmware dir:
  {{dir}}/build.sh

# Fetch the submodules: the Microchip packs, the test suites by others, Arduino's core and LUFA
submodules:
  git submodule update --init resources vendor

# Run the command-line frontend, such as `just run run --chip STM32C031C6T firmware.elf`
run *args:
  cargo run -p microsim-cli -- {{args}}

# Run the benchmarks, or those with a name in their names, such as `just bench rp2040 --save`
bench *args:
  cargo run --release --quiet -p microsim-bench -- {{args}}
