# Changelog

What changes for users of `microsim-board`.

## 0.2.0 (unreleased)

- Breaking: uses `microsim-core` 0.2.0.
- Breaking: `Error` is `#[non_exhaustive]`, so a `match` on it needs an arm for
  the rest.

## 0.1.0

The first release, which builds boards from their netlists.
