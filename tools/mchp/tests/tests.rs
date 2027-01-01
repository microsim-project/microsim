//! The integration tests of `microsim-mchp`, as one binary. A file next to this
//! one runs only if it is a module here.

#![cfg(all(target_os = "linux", target_arch = "x86_64"))]

mod atmega2560;
mod attiny;
mod attiny10;
mod attiny104;
mod attiny20;
mod attiny40;
mod attiny4313;
mod attiny84a;
mod avrxt;
mod compare;
