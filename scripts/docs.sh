#!/usr/bin/env bash
# Builds the documentation of one version, as the site of GitHub Pages has it: the
# book, with the API documentation in its folder rustdoc.
#
# Usage: scripts/docs.sh VERSION DIR
#
# VERSION is main or a tag, such as v0.3.0, and DIR is replaced. Builds what is
# checked out, whatever VERSION says. Needs rustup, for the nightly that flake.nix
# has the date of, which it installs if it is missing.
set -euo pipefail

if [ $# -ne 2 ]; then
  echo "usage: scripts/docs.sh VERSION DIR" >&2
  exit 2
fi
version="$1"
mkdir -p "$2"
out="$(realpath "$2")"

cd "$(dirname "$0")/.."

export MDBOOK_OUTPUT__HTML__SITE_URL="/microsim/$version/"
if [ "$version" != main ]; then
  # A release is not edited. The link shows the page's source in it instead.
  export MDBOOK_OUTPUT__HTML__EDIT_URL_TEMPLATE="https://github.com/microsim-project/microsim/blob/$version/{path}"
fi
rm -rf "$out"
mdbook build --dest-dir "$out"

# The published crates. The binary of microsim-cli has the name of the façade, so
# the docs of both would be written to the same folder at once.
crates="$(cargo metadata --no-deps --format-version 1 --locked |
  jq -r '.packages[] | select(.publish != [] and .name != "microsim-cli") | .name')"
packages=()
for crate in $crates; do
  packages+=(--package "$crate")
done

# Without the pages of the source, which would be half of the size, as GitHub Pages
# allows 1 GB for all versions. That and the list of crates need a nightly.
nightly="nightly-$(sed -n 's/.*rust-bin\.nightly\."\([0-9-]*\)".*/\1/p' flake.nix)"
if ! rustup which --toolchain "$nightly" rustdoc > /dev/null 2>&1; then
  rustup toolchain install "$nightly" --profile minimal
fi
# A folder of its own, from scratch: rustdoc keeps the crates that it finds there,
# and cargo does not write those again that it has built before.
rm -rf target/rustdoc
RUSTDOCFLAGS="-Z unstable-options --html-no-source --enable-index-page" \
  cargo "+$nightly" doc --no-deps --all-features --locked --target-dir target/rustdoc \
  "${packages[@]}"
mv target/rustdoc/doc "$out/rustdoc"
# Items that a crate re-exports from another have a link to their source still.
find "$out/rustdoc" -name '*.html' -exec \
  sed -i -E 's|<a class="src[^"]*" href="(\.\./)+src/[^"]*">Source</a>||g' {} +
