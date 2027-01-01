//! The integration tests of `microsim-lpc`, as one binary. A file next to this
//! one runs only if it is a module here.

mod adc;
mod bench;
mod boot;
mod clocks;
mod comparator;
mod cpu1;
mod crc;
mod ctimer;
mod dma;
mod firmware;
mod flash_controller;
mod gpio;
mod hashcrypt;
mod i2c;
mod lpc55s69;
mod lpc55s69_description;
mod mailbox;
mod mrt;
mod oscillators;
mod ostimer;
mod pfr;
mod pin_interrupts;
mod pll;
mod plu;
mod resets;
mod rng;
mod rom_api;
mod rtc;
mod secure_pins;
mod security;
mod spi;
mod usart;
mod usb;
mod utick;
mod wwdt;
