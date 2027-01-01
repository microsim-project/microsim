#!/usr/bin/env bash
# Builds the site that GitHub Pages serves into target/site: the book in a folder
# named after its version, versions.json, which the book's list of versions comes
# from, and a front page that leads to the latest release, or to main without one.
set -euo pipefail

cd "$(dirname "$0")/.."

site=target/site
rm -rf "$site"
mkdir -p "$site"

mdbook build --dest-dir "$PWD/$site/main"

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
