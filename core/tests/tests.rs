//! The integration tests of `microsim-core`, as one binary. A file next to this
//! one runs only if it is a module here.

mod air;
mod board_clock;
#[path = "support/circuit.rs"]
mod circuit;
mod domains;
mod machine;
mod oscillators;
mod outage;
mod properties;
mod reset;
mod standalone;
#[path = "support/toy.rs"]
mod toy;
mod two_cores;
