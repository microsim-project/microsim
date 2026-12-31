#!/usr/bin/env bash
# Checks that the crates' versions fit the changes of their APIs since the
# latest releases on crates.io. Arguments go to cargo semver-checks.
#
# Leaves out the crates that crates.io does not have, which have nothing to
# compare with: cargo semver-checks fails on them and has no option to skip
# them.
set -euo pipefail

# index_status CRATE: prints the crate and the status of its entry in the
# index of crates.io. The path is that of names with four characters or more.
index_status() {
  local url="https://index.crates.io/${1:0:2}/${1:2:2}/$1"
  curl -sS --retry 3 --max-time 30 -o /dev/null -w "$1 %{http_code}\n" "$url"
}
export -f index_status

metadata="$(cargo metadata --no-deps --format-version 1 --locked)"
# shellcheck disable=SC2016 # the inner bash expands it
statuses="$(jq -r '.packages[] | select(.publish != []) | .name' <<< "$metadata" |
  xargs -P 8 -I{} bash -c 'index_status "$1"' _ {})"

exclude=()
while read -r crate status; do
  case "$status" in
    200) ;;
    404)
      echo "Skipping $crate, which is not on crates.io" >&2
      exclude+=(--exclude "$crate")
      ;;
    *)
      echo "crates.io answered $status for $crate" >&2
      exit 1
      ;;
  esac
done <<< "$statuses"

exec cargo semver-checks --workspace "${exclude[@]}" "$@"
