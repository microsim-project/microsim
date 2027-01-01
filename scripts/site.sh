#!/usr/bin/env bash
# Builds the site that GitHub Pages serves into target/site: the book in a folder
# named after its version, with the API documentation in its folder rustdoc,
# versions.json, which the book's list of versions comes from, and a front page
# that leads to the latest release, or to main without one.
#
# Needs rustup, for the nightly that flake.nix has the date of.
set -euo pipefail

cd "$(dirname "$0")/.."

site=target/site
rm -rf "$site"
mkdir -p "$site"

mdbook build --dest-dir "$PWD/$site/main"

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
# A folder of its own, from scratch: rustdoc keeps the crates that it finds there,
# and cargo does not write those again that it has built before.
rm -rf target/rustdoc
RUSTDOCFLAGS="-Z unstable-options --html-no-source --enable-index-page" \
  cargo "+$nightly" doc --no-deps --all-features --locked --target-dir target/rustdoc \
  "${packages[@]}"
mv target/rustdoc/doc "$site/main/rustdoc"
# Items that a crate re-exports from another have a link to their source still.
find "$site/main/rustdoc" -name '*.html' -exec \
  sed -i -E 's|<a class="src[^"]*" href="(\.\./)+src/[^"]*">Source</a>||g' {} +

# The latest release, and every version, the newest first.
echo '{ "latest": null, "versions": ["main"] }' > "$site/versions.json"
front=main

cat > "$site/index.html" <<HTML
<!DOCTYPE html>
<html lang="en-GB">
<meta charset="utf-8">
<title>Microsim</title>
<meta http-equiv="refresh" content="0; url=$front/">
<p>The documentation is at <a href="$front/">$front</a>.</p>
</html>
HTML

# GitHub Pages serves only the one at the root. Its links lead to main.
cp "$site/main/404.html" "$site/404.html"
