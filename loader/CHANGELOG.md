# Changelog

What changes for users of `microsim-loader`.

## 0.3.0 (unreleased)

- Breaking: the noun comes first in the names of functions.
- `elf_sections_parse`, which gives the sections of an ELF file at the addresses
  that the program has them at.
- Needs Rust 1.95 or later. It was 1.91.

## 0.2.0

- Breaking: `LoadError` is `#[non_exhaustive]`, so a `match` on it needs an arm
  for the rest.

## 0.1.0

The first release, which reads ELF and Intel HEX.
