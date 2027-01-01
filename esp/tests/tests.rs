//! The integration tests of `microsim-esp`, as one binary. A file next to this
//! one runs only if it is a module here.

#![cfg(feature = "esp32c3")]

mod chip;
mod esp32c3_description;
mod gpio;
mod interrupts;
mod start;
