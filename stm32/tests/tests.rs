//! The integration tests of `microsim-stm32`, as one binary. A file next to
//! this one runs only if it is a module here.

mod blink;
mod c031_description;
mod echo;
mod f303_description;
mod f303_echo;
mod f411_description;
mod f411_firmware;
mod family;
mod g071_description;
mod g071_hello;
mod hal;
#[cfg(feature = "stm32u5")]
mod u535_description;
#[cfg(feature = "stm32u5")]
mod u545_description;
#[cfg(feature = "stm32u5")]
mod u545_firmware;
