#!/usr/bin/env bash
# Builds the site that GitHub Pages serves into target/site: a folder with the
# documentation of each version, versions.json, which the book's list of versions
# comes from, and a front page that leads to the latest release, or to main
# without one.
#
# Usage: scripts/site.sh [DIR]
#
# DIR has the documentation of the releases, from scripts/docs-download.sh. Without
# it, the site has only main, which is built from what is checked out.
set -euo pipefail

releases="${1:+$(realpath "$1")}"

cd "$(dirname "$0")/.."

site=target/site
rm -rf "$site"
mkdir -p "$site"

scripts/docs.sh main "$site/main"

versions=()
if [ -n "$releases" ]; then
  shopt -s nullglob
  for archive in "$releases"/microsim-docs-v*.tar.gz; do
    version="$(basename "$archive" .tar.gz)"
    version="${version#microsim-docs-}"
    mkdir "$site/$version"
    tar -xzf "$archive" -C "$site/$version" --strip-components=1
    versions+=("$version")
  done
fi

# The newest first, and main at the end. A version with a hyphen, such as
# v0.4.0-rc.1, is a pre-release, which is never the latest. The tilde sorts it
# before its release.
sorted="$(printf '%s\n' "${versions[@]}" | sed 's/-/~/' | sort -rV | sed 's/~/-/')"
jq -n --arg sorted "$sorted" '($sorted | split("\n") | map(select(. != ""))) as $releases
  | { latest: ($releases | map(select(contains("-") | not)) | first),
      versions: ($releases + ["main"]) }' > "$site/versions.json"
front="$(jq -r '.latest // "main"' "$site/versions.json")"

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
