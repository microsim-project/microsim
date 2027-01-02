//! Microsim runs unmodified firmware on an emulated microcontroller, with
//! the hardware around it simulated too.
//!
//! This crate is the one to depend on. It re-exports the others:
//!
//! - The core is at the root: simulation time and nets in [`sim`], pins in
//!   [`pin`], [`Fault`], [`Finding`], waveform output in [`vcd`], and so on.
//! - Firmware loading is in [`loader`].
//! - The format that describes chips is in [`desc`], and the parts of the
//!   enabled chip families, by name, in [`registry`].
//! - [`part`](part()) builds a part by its name, such as `"ATmega328P-PU"`,
//!   whatever its family.
//! - [`load`](load()) reads a board file, to build the board that it describes.
//! - Each architecture, chip family and part library is a module behind a
//!   feature of the same name.
//!
//! | Feature   | Module      | What it has                                   |
//! |-----------|-------------|-----------------------------------------------|
//! | `avr`     | `avr`       | the AVR cores and the ATmega and ATtiny chips |
//! | `avr-classic` | `avr`   | of these, only the chips with the classic core |
//! | `avr-rc`  | `avr`       | those, and the ATtiny4, ATtiny5, ATtiny9, ATtiny10, ATtiny20, ATtiny40, ATtiny102 and ATtiny104 |
//! | `avr-xt`  | `avr`       | of these, only the chips of the tinyAVR 0-, 1- and 2-series |
//! | `arm`     | `arm`       | the Cortex-M0+, Cortex-M4 and Cortex-M33 cores and a bare machine |
//! | `armv6m`  | `arm`       | of these, only the Cortex-M0+                 |
//! | `armv7m`  | `arm`       | of these, only the Cortex-M4                  |
//! | `armv8m`  | `arm`       | of these, only the Cortex-M33                 |
//! | `riscv`   | `riscv`     | the Hazard3, QingKe V2A and ESP-RISC-V cores  |
//! | `esp-rv`  | `riscv`     | of these, only the ESP-RISC-V CPU             |
//! | `hazard3` | `riscv`     | of these, only the Hazard3                    |
//! | `qingke`  | `riscv`     | of these, only the QingKe V2A                 |
//! | `stm8`    | `stm8`      | the STM8 core, a bare machine and STM8S chips |
//! | `stm32`   | `stm32`     | every series of the STM32 (turns on `arm`)    |
//! | `stm32c0` | `stm32`     | the STM32C031 (turns on `armv6m`) |
//! | `stm32f3` | `stm32`     | the STM32F303 (turns on `armv7m`) |
//! | `stm32f4` | `stm32`     | the STM32F411 (turns on `armv7m`) |
//! | `stm32g0` | `stm32`     | the STM32G071 (turns on `armv6m`) |
//! | `stm32u5` | `stm32`     | the STM32U535, STM32U545, STM32U575, STM32U585, STM32U595, STM32U599, STM32U5A5 and STM32U5A9 (turns on `armv8m`) |
//! | `py32`    | `py32`      | Puya PY32 chips (turns on `armv6m`)              |
//! | `ch32`    | `ch32`      | WCH CH32V chips: the CH32V003 (turns on `qingke`) |
//! | `msp430`  | `msp430`    | the MSP430 core, a bare machine and two chips |
//! | `rp`      | `rp`        | Raspberry Pi chips: the RP2040 and the RP2350 |
//! | `rp2040`  | `rp`        | of these, only the RP2040 (turns on `armv6m`) |
//! | `rp2350`  | `rp`        | of these, only the RP2350 (turns on `hazard3`) |
//! | `lpc`     | `lpc`       | NXP LPC chips: the LPC55S69 (turns on `armv8m`)  |
//! | `nrf`     | `nrf`       | Nordic chips: the nRF52840 (turns on `armv7m`)   |
//! | `esp`     | `esp`       | Espressif chips: the ESP32-C3                    |
//! | `esp32c3` | `esp`       | of these, only the ESP32-C3 (turns on `esp-rv`)  |
//! | `wdc`     | `wdc`       | the W65C02S core and a board with a W65C22 and a W65C51N |
//! | `devices` | `devices`   | things on the test bench, such as a serial port |
//! | `parts`   | `parts`     | parts, such as the 74HC595 and the W25Q16JV flash |
//! | `proto`   | `proto`     | the I²C, I²S, SPI, 1-Wire, USB and CAN protocols at the pins |
//! | `board`   | `board`     | boards built from board files or KiCad netlists (turns on `parts`) |
//!
//! `devices`, `parts`, `proto` and `board` are on by default. The architectures
//! are not, so a build compiles only the chips it needs. For an STM32, prefer
//! the feature of its series to `stm32`, as the models of the others take time
//! to compile. `full` turns everything on.

/// ARM Cortex-M0+, Cortex-M4 and Cortex-M33: the CPU cores whose features are
/// on, and a bare machine with only flash and RAM. See [`microsim_arm`].
#[cfg(any(feature = "armv6m", feature = "armv7m", feature = "armv8m"))]
pub use microsim_arm as arm;
/// AVR: the CPU core, and chips built from their descriptions. See
/// [`microsim_avr`].
#[cfg_attr(feature = "avr-classic", doc = "```")]
#[cfg_attr(not(feature = "avr-classic"), doc = "```ignore")]
/// use microsim::avr::atmega328p::{Config, Standalone, device};
///
/// // An ATmega328P on its own, on its internal RC oscillator, undivided.
/// let mcu = Standalone::new(Config::new(device()).unprogram("CKDIV8")).
/// unwrap(); assert!(mcu.pad("PB5").is_ok());
/// ```
#[cfg(any(feature = "avr-classic", feature = "avr-xt"))]
pub use microsim_avr as avr;
/// Boards built from board files, or from their netlists with parts from a
/// catalogue. See [`microsim_board`].
#[cfg(feature = "board")]
pub use microsim_board as board;
#[cfg(feature = "board")]
pub use microsim_board::load;
/// WCH CH32V microcontrollers. See [`microsim_ch32`].
///
/// ```
/// use microsim::ch32::ch32v003::*;
///
/// // A CH32V003 as it comes out of reset.
/// let mcu = Standalone::new(Config::new(device())).unwrap();
/// assert!(mcu.pad("PD6").is_ok());
/// ```
#[cfg(feature = "ch32")]
pub use microsim_ch32 as ch32;
pub use microsim_core::*;
pub use microsim_desc as desc;
/// Things that connect to a chip's pins from outside. See
/// [`microsim_devices`].
#[cfg(feature = "devices")]
pub use microsim_devices as devices;
/// Espressif microcontrollers. See [`microsim_esp`].
#[cfg(feature = "esp32c3")]
pub use microsim_esp as esp;
pub use microsim_loader as loader;
/// NXP's LPC microcontrollers. See [`microsim_lpc`].
#[cfg(feature = "lpc")]
pub use microsim_lpc as lpc;
/// TI MSP430: the CPU core, a bare machine with only flash and RAM, and the
/// MSP430G2553 and MSP430FR2433. See [`microsim_msp430`].
#[cfg(feature = "msp430")]
pub use microsim_msp430 as msp430;
/// Nordic microcontrollers. See [`microsim_nrf`].
#[cfg(feature = "nrf")]
pub use microsim_nrf as nrf;
/// Models of real parts, written from their datasheets. See
/// [`microsim_parts`].
#[cfg(feature = "parts")]
pub use microsim_parts as parts;
/// The protocols of the buses that parts and chips share. See
/// [`microsim_proto`].
#[cfg(feature = "proto")]
pub use microsim_proto as proto;
/// Puya PY32 microcontrollers. See [`microsim_py32`].
///
/// ```
/// use microsim::py32::*;
///
/// // A PY32F030 as it comes out of reset.
/// let mcu = py32f030::Standalone::new(py32f030::device()).unwrap();
/// assert!(mcu.pad("PA5").is_ok());
/// ```
#[cfg(feature = "py32")]
pub use microsim_py32 as py32;
pub use microsim_registry::{PartBuilder, PartError, part, registry};
/// RISC-V: the Hazard3 core of the RP2350, the QingKe V2A core of the CH32V003
/// and the ESP-RISC-V CPU of the ESP32-C3, if their features are on, each with
/// a bare machine with only flash and RAM. See [`microsim_riscv`].
#[cfg(any(feature = "esp-rv", feature = "hazard3", feature = "qingke"))]
pub use microsim_riscv as riscv;
/// Raspberry Pi microcontrollers. See [`microsim_rp`].
#[cfg(any(feature = "rp2040", feature = "rp2350"))]
pub use microsim_rp as rp;
/// STM8: the CPU core of ST's 8-bit microcontrollers, a bare machine with
/// only flash and RAM, and the STM8S003, STM8S103, STM8S105 and STM8S207. See
/// [`microsim_stm8`].
#[cfg(feature = "stm8")]
pub use microsim_stm8 as stm8;
/// STM32 microcontrollers, of the series whose features are on. See
/// [`microsim_stm32`].
#[cfg_attr(feature = "stm32c0", doc = "```")]
#[cfg_attr(not(feature = "stm32c0"), doc = "```ignore")]
/// use microsim::stm32::*;
///
/// // An STM32C031 as it comes out of reset.
/// let mcu = stm32c031::Standalone::new(stm32c031::device()).unwrap();
/// assert!(mcu.pad("PA5").is_ok());
/// ```
#[cfg(any(
    feature = "stm32c0",
    feature = "stm32f3",
    feature = "stm32f4",
    feature = "stm32g0",
    feature = "stm32u5"
))]
pub use microsim_stm32 as stm32;
/// Western Design Center's W65C02S: the CPU core, and a board around it
/// with RAM, ROM, a W65C22 and a W65C51N. See [`microsim_wdc`].
///
/// ```
/// use microsim::chip::Standalone;
/// use microsim::wdc::*;
///
/// // The board of `sbc.toml`, clocked at 1 MHz.
/// let board = Standalone::<Processor>::new(Config::new(sbc::sbc().unwrap(), 1_000_000)).unwrap();
/// assert!(board.pad("VIA.PB0").is_ok());
/// ```
#[cfg(feature = "wdc")]
pub use microsim_wdc as wdc;

/// The examples of the READMEs, which are compiled with the doctests.
#[cfg(all(doctest, feature = "stm32", feature = "devices"))]
mod readme {
    #[doc = include_str!("../README.md")]
    struct Crate;
    #[doc = include_str!("../../README.md")]
    struct Repository;
}

/// The examples of the book's guide, which run as doctests on the test firmware
/// of the chips' crates.
#[cfg(all(doctest, feature = "stm32", feature = "avr", feature = "devices", feature = "board"))]
mod guide {
    #[doc = include_str!("../../docs/guide/getting-started.md")]
    struct GettingStarted;
    #[doc = include_str!("../../docs/guide/tests.md")]
    struct Tests;
    #[doc = include_str!("../../docs/guide/parts.md")]
    struct Parts;
    #[doc = include_str!("../../docs/guide/boards.md")]
    struct Boards;
    #[doc = include_str!("../../docs/guide/findings.md")]
    struct Findings;
}
