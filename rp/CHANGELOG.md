# Changelog

What changes for users of `microsim-rp`.

## 0.2.0 (unreleased)

- `rp2040` has the names that the modules of the other chips have, `part`,
  `device`, `Mcu`, `Standalone`, `Stop` and `Param`, so that
  `use microsim_rp::rp2040::*` is all that a test needs.
- Breaking: `rp2040::Config::new` takes the part too, as in
  `Config::new(device(), &rom)`. `Standalone::new(config)` replaces
  `rp2040::standalone(config)`, and `rp2040::device()` or `CHIPS` replaces
  `rp2040::description()`.
- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- Breaking: `rp2040::Config::param` and `param_force` fail with
  `microsim_core::part::SetupError`, which was a `String`.
  `blueprint::blueprint` fails with `blueprint::Error`.
- RP2040: models the SIO's integer divider, which the Pico SDK uses for C's `/`
  and `%`.

## 0.1.0

The first release, with the RP2040.
