//! The integration tests of `microsim-avr`, as one binary. A file next to this
//! one runs only if it is a module here.

#[cfg(feature = "classic")]
mod atmega16u4_description;
#[cfg(feature = "classic")]
mod atmega2560_adif;
#[cfg(feature = "classic")]
mod atmega2560_analog;
#[cfg(feature = "classic")]
mod atmega2560_edges;
#[cfg(feature = "classic")]
mod atmega2560_eeprom;
#[cfg(feature = "classic")]
mod atmega2560_far;
#[cfg(feature = "classic")]
mod atmega2560_first_differential;
#[cfg(feature = "classic")]
mod atmega2560_sleep;
#[cfg(feature = "classic")]
mod atmega2560_timing;
#[cfg(feature = "classic")]
mod atmega2560_triggered;
#[cfg(feature = "classic")]
mod atmega2560_watchdog;
#[cfg(feature = "classic")]
mod atmega2560_xmem;
#[cfg(feature = "classic")]
mod atmega48_description;
#[cfg(feature = "classic")]
mod atmega640_description;
#[cfg(feature = "classic")]
mod atmega8u2_description;
#[cfg(feature = "rc")]
mod attiny102_description;
#[cfg(feature = "classic")]
mod attiny13a_description;
#[cfg(feature = "xt")]
mod attiny1614_description;
#[cfg(feature = "xt")]
mod attiny1624_description;
#[cfg(feature = "classic")]
mod attiny1634_description;
#[cfg(feature = "rc")]
mod attiny20_description;
#[cfg(feature = "classic")]
mod attiny2313a_description;
#[cfg(feature = "classic")]
mod attiny24a_description;
#[cfg(feature = "classic")]
mod attiny25_description;
#[cfg(feature = "classic")]
mod attiny261a_description;
#[cfg(feature = "rc")]
mod attiny40_description;
#[cfg(feature = "classic")]
mod attiny43u_description;
#[cfg(feature = "classic")]
mod attiny441_description;
#[cfg(feature = "classic")]
mod attiny48_description;
#[cfg(feature = "rc")]
mod attiny4_description;
#[cfg(feature = "classic")]
mod attiny828_description;
#[cfg(feature = "classic")]
mod attiny87_description;
#[cfg(feature = "classic")]
mod attiny_usi;
#[cfg(feature = "classic")]
mod c_programs;
#[cfg(feature = "classic")]
#[path = "support/crystal.rs"]
mod crystal;
#[cfg(feature = "classic")]
mod leonardo;
#[cfg(feature = "classic")]
mod serial_echo;
#[cfg(feature = "classic")]
mod simavr_diff;
#[cfg(feature = "classic")]
mod usb_device;
#[cfg(feature = "classic")]
mod usb_measure;
#[cfg(feature = "classic")]
mod usb_serial;
#[cfg(any(feature = "classic", feature = "xt"))]
mod witness;
