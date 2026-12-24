//! The integration tests of `microsim-parts`, as one binary. A file next to
//! this one runs only if it is a module here.

#[cfg(feature = "memory")]
mod avr_24lc256;
#[cfg(feature = "logic")]
mod avr_hc595;
#[cfg(feature = "io")]
mod avr_mcp23s17;
