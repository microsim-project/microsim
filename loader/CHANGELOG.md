# Changelog

What changes for users of `microsim-loader`.

## 0.2.0 (unreleased)

- Breaking: `LoadError` is `#[non_exhaustive]`, so a `match` on it needs an arm
  for the rest.

## 0.1.0

The first release, which reads ELF and Intel HEX.
