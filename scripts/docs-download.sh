#!/usr/bin/env bash
# Downloads the documentation of every release from GitHub, for scripts/site.sh.
#
# Usage: scripts/docs-download.sh DIR
#
# release.yml attaches it to a release as microsim-docs-v0.3.0.tar.gz. A release
# without it is left out, but a download that fails is an error, so that a version
# does not disappear from the site. Needs gh, logged in or with GH_TOKEN.
set -euo pipefail

if [ $# -ne 1 ]; then
  echo "usage: scripts/docs-download.sh DIR" >&2
  exit 2
fi
repo=microsim-project/microsim

# shellcheck disable=SC2016 # $tag is jq's
tags="$(gh api --paginate "repos/$repo/releases" --jq '.[] | select(.draft | not)
  | .tag_name as $tag | .assets[] | select(.name == "microsim-docs-\($tag).tar.gz") | $tag')"
mkdir -p "$1"
for tag in $tags; do
  echo "Downloading the documentation of $tag"
  gh release download "$tag" --repo "$repo" --pattern "microsim-docs-$tag.tar.gz" --dir "$1" --clobber
done
