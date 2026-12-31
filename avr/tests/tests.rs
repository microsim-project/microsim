//! The integration tests of `microsim-avr`, as one binary. A file next to this
//! one runs only if it is a module here.

mod atmega16u4_description;
mod atmega2560_adif;
mod atmega2560_analog;
mod atmega2560_edges;
mod atmega2560_eeprom;
mod atmega2560_far;
mod atmega2560_first_differential;
mod atmega2560_sleep;
mod atmega2560_timing;
mod atmega2560_triggered;
mod atmega2560_watchdog;
mod atmega2560_xmem;
mod atmega48_description;
mod atmega640_description;
mod atmega8u2_description;
mod attiny13a_description;
mod attiny1614_description;
mod attiny1634_description;
mod attiny2313a_description;
mod attiny24a_description;
mod attiny25_description;
mod attiny261a_description;
mod attiny43u_description;
mod attiny441_description;
mod attiny48_description;
mod attiny828_description;
mod attiny87_description;
mod attiny_usi;
mod c_programs;
#[path = "support/crystal.rs"]
mod crystal;
mod leonardo;
mod serial_echo;
mod simavr_diff;
mod usb_device;
mod usb_measure;
mod usb_serial;
mod witness;
