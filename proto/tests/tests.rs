//! The integration tests of `microsim-proto`, as one binary. A file next to
//! this one runs only if it is a module here.

mod context;
#[path = "../../core/tests/support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;
mod usb_in_a_chip;
