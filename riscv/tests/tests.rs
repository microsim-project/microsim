//! The integration tests of `microsim-riscv`, as one binary. A file next to
//! this one runs only if it is a module here.

#[cfg(feature = "hazard3")]
mod arch;
#[cfg(all(feature = "hazard3", feature = "qingke"))]
mod arch_qingke;
#[cfg(feature = "esp-rv")]
mod esp_rv_arch;
#[cfg(all(feature = "esp-rv", feature = "hazard3"))]
mod esp_rv_diff;
#[cfg(feature = "hazard3")]
mod hazard3_diff;
#[cfg(all(feature = "hazard3", feature = "qingke"))]
mod qingke_diff;
