//! The integration tests of `microsim-esp`, as one binary. A file next to this
//! one runs only if it is a module here.

#![cfg(feature = "esp32c3")]

mod apb_ctrl;
mod assist_debug;
mod boot;
mod bus;
mod chip;
mod clocks;
mod efuse;
mod esp32c3_description;
mod flash;
mod gpio;
mod interrupts;
mod programs;
mod radio;
mod random;
mod rtc_cntl;
mod sensitive;
mod sha;
mod start;
mod systimer;
mod timg;
mod uart;
mod usb_device;
mod watchdogs;
