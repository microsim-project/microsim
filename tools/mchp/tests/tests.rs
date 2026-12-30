//! The integration tests of `microsim-mchp`, as one binary. A file next to this
//! one runs only if it is a module here.

#[cfg(all(target_os = "linux", target_arch = "x86_64"))]
mod atmega2560;
#[cfg(all(target_os = "linux", target_arch = "x86_64"))]
mod attiny;
mod attiny4313;
mod attiny84a;
#[cfg(all(target_os = "linux", target_arch = "x86_64"))]
mod compare;
