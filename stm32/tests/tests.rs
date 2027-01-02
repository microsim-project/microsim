//! The integration tests of `microsim-stm32`, as one binary. A file next to
//! this one runs only if it is a module here.

#[cfg(feature = "stm32c0")]
mod blink;
#[cfg(feature = "stm32c0")]
mod c031_description;
#[cfg(feature = "stm32c0")]
mod echo;
#[cfg(feature = "stm32f3")]
mod f303_description;
#[cfg(feature = "stm32f3")]
mod f303_echo;
#[cfg(feature = "stm32f4")]
mod f411_description;
#[cfg(feature = "stm32f4")]
mod f411_firmware;
#[cfg(feature = "armv6m")]
mod family;
#[cfg(feature = "stm32g0")]
mod g071_description;
#[cfg(feature = "stm32g0")]
mod g071_hello;
#[cfg(all(feature = "stm32c0", feature = "stm32g0", feature = "stm32u5"))]
mod hal;
#[cfg(feature = "stm32u5")]
mod u535_description;
#[cfg(feature = "stm32u5")]
mod u545_description;
#[cfg(feature = "stm32u5")]
mod u545_firmware;
#[cfg(feature = "stm32u5")]
mod u575_firmware;
#[cfg(feature = "stm32u5")]
mod u585_description;
#[cfg(feature = "stm32u5")]
mod u595_description;
#[cfg(feature = "stm32u5")]
mod u599_description;
#[cfg(feature = "stm32u5")]
mod u5a5_firmware;
