//! The integration tests of `microsim-riscv`, as one binary. A file next to
//! this one runs only if it is a module here.

#[cfg(feature = "hazard3")]
mod arch;
#[cfg(feature = "hazard3")]
mod hazard3_diff;
#[cfg(all(feature = "hazard3", feature = "qingke"))]
mod qingke_diff;
