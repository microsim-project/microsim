//! AVR (8-bit megaAVR and tinyAVR) support for Microsim: the CPU core, and
//! chips built from their descriptions. The ATmega328P and the ATmega168P come
//! with the crate, described in `chips/atmega48` from their datasheets, the
//! ATmega32U4, described in `chips/atmega16u4`, the ATmega2560, described in
//! `chips/atmega640`, and the ATmega16U2, described in `chips/atmega8u2`.
//! The ATtiny13A is described in `chips/attiny13a`, the ATtiny24A, ATtiny44A
//! and ATtiny84A in `chips/attiny24a`, the ATtiny25, ATtiny45 and ATtiny85 in
//! `chips/attiny25`, the ATtiny2313A and ATtiny4313 in `chips/attiny2313a`, the
//! ATtiny48 and ATtiny88 in `chips/attiny48`, the ATtiny261A, ATtiny461A and
//! ATtiny861A in `chips/attiny261a`, the ATtiny441 and ATtiny841 in
//! `chips/attiny441`, the ATtiny828 in `chips/attiny828`, the ATtiny1634 in
//! `chips/attiny1634`, the ATtiny87 and ATtiny167 in `chips/attiny87`, the
//! ATtiny43U in `chips/attiny43u`, and the ATtiny1614, ATtiny1616
//! and ATtiny1617 in `chips/attiny1614`.
//!
//! Each ATmega has its ports, external interrupts, EEPROM, Timer/Counter0 and
//! 1, USARTs, SPI, watchdog and self-programming of the flash modelled. The
//! ATmega328P and ATmega168P have Timer/Counter2 too, in synchronous operation,
//! the TWI but for arbitration and bus errors, and the ADC and the analog
//! comparator. The ATmega32U4 has Timer/Counter3 and 4, the TWI likewise, its
//! ADC but for the temperature sensor, analog comparator, PLL, USB controller
//! and JTAG pins too, the ATmega2560 Timer/Counter2, 3, 4 and 5, the TWI
//! likewise, its ADC, analog comparator, external memory interface and JTAG
//! pins, and the ATmega16U2 its analog comparator, PLL and USB controller.
//! The ATtiny24A, ATtiny44A and ATtiny84A have their ports, external
//! interrupts, EEPROM, Timer/Counter0 and 1, watchdog, ADC, analog comparator,
//! USI and self-programming. So have the ATtiny25, ATtiny45 and ATtiny85, with
//! the PLL that clocks their Timer/Counter1 too. The ATtiny13A has the same but
//! for Timer/Counter1 and the USI, and the ATtiny2313A and ATtiny4313 a USART
//! in place of the ADC. The ATtiny48 and ATtiny88 have the ATmega328P's SPI and
//! TWI in place of the USI. The ATtiny261A, ATtiny461A and ATtiny861A have what
//! the ATtiny85 has, with a Timer/Counter0 of 16 bits and a Timer/Counter1 of
//! 10 bits with three complementary PWM outputs. The ATtiny441 and ATtiny841
//! have the ATmega328P's SPI, two USARTs, a Timer/Counter2 of 16 bits, a
//! second analog comparator and a TWI that is a slave only. The ATtiny828 has
//! one USART, two timers and an ADC with 28 channels besides that SPI and TWI,
//! and a boot loader section. The ATtiny1634 has two USARTs, the USI and that
//! TWI, and an ADC with 12 channels. The ATtiny87 and ATtiny167 have the SPI,
//! the USI, an asynchronous Timer/Counter0 with one compare unit, a
//! Timer/Counter1 with eight outputs, and an ADC with 11 channels. The
//! ATtiny43U has what the ATtiny24A has, with a Timer/Counter1 of 8 bits, but
//! not its boost converter: the board supplies VCC. The ATtiny1614,
//! ATtiny1616 and ATtiny1617, of the tinyAVR 1-series, have another core and
//! other peripherals than these, in [`xt`]. All of those are modelled but for
//! the touch controller and UPDI. The chips' other peripherals fault when the
//! firmware touches them.
//!
//! Each chip has a module, such as [`atmega328p`], with its parts and what
//! it takes to use one:
//!
//! ```
//! use microsim_avr::atmega328p::*;
//!
//! let mcu = Standalone::new(Config::new(device())).unwrap();
//! assert!(mcu.pad("PB5").is_ok());
//! ```

mod adc;
mod alu;
pub mod atmega168p;
pub mod atmega16u2;
mod atmega16u4;
pub mod atmega2560;
pub mod atmega328p;
pub mod atmega32u4;
mod atmega48;
mod atmega640;
mod atmega8u2;
pub mod attiny13a;
pub mod attiny1614;
mod attiny1614_family;
pub mod attiny1616;
pub mod attiny1617;
pub mod attiny1634;
pub mod attiny167;
pub mod attiny2313a;
mod attiny2313a_family;
pub mod attiny24a;
mod attiny24a_family;
pub mod attiny25;
mod attiny25_family;
pub mod attiny261a;
mod attiny261a_family;
pub mod attiny4313;
pub mod attiny43u;
pub mod attiny441;
mod attiny441_family;
pub mod attiny44a;
pub mod attiny45;
pub mod attiny461a;
pub mod attiny48;
mod attiny48_family;
pub mod attiny828;
pub mod attiny841;
pub mod attiny84a;
pub mod attiny85;
pub mod attiny861a;
pub mod attiny87;
mod attiny87_family;
pub mod attiny88;
pub mod blueprint;
mod ccp;
pub mod chip;
mod clkcr;
mod clkcsr;
mod clock_switch;
mod comparator;
pub mod cpu;
mod device;
mod didr;
mod edge_detector;
mod eeprom;
mod exint;
mod fast_pll;
mod fast_timer;
mod fuses;
mod gpio;
mod gpior;
mod gtccr;
mod jtag;
mod layout;
mod lin;
mod pll;
mod portcr;
mod power;
mod rc;
mod remap;
mod reset;
mod revision;
mod shared;
mod sleep;
mod spi;
mod spm;
mod system;
mod timer;
mod timer10;
mod timer16;
mod timer8;
mod timer8_16;
mod tocpm;
mod twi;
mod twi_slave;
mod ulp_erratum;
mod usart;
mod usb;
mod usi;
mod wdt;
mod xmem;
pub mod xt;
mod xtal1;

#[cfg(test)]
mod asm;
#[cfg(test)]
mod atdf_tests;
#[cfg(test)]
mod output_tests;
#[cfg(test)]
mod pull_tests;
#[cfg(test)]
mod testing;
#[cfg(test)]
mod tests;

/// The descriptions of the chips this crate models, for a registry of
/// parts by name. Each has the chip's parts, by ordering code.
pub const CHIPS: &[fn() -> Result<microsim_desc::Chip, microsim_desc::Error>] = &[
    atmega48::atmega328p,
    atmega48::atmega168p,
    atmega640::atmega2560,
    atmega16u4::atmega32u4,
    atmega8u2::atmega16u2,
    attiny13a::description,
    attiny24a_family::attiny24a,
    attiny24a_family::attiny44a,
    attiny24a_family::attiny84a,
    attiny25_family::attiny25,
    attiny25_family::attiny45,
    attiny25_family::attiny85,
    attiny2313a_family::attiny2313a,
    attiny2313a_family::attiny4313,
    attiny48_family::attiny48,
    attiny48_family::attiny88,
    attiny261a_family::attiny261a,
    attiny261a_family::attiny461a,
    attiny261a_family::attiny861a,
    attiny441_family::attiny441,
    attiny441_family::attiny841,
    attiny828::description,
    attiny1614_family::attiny1614,
    attiny1614_family::attiny1616,
    attiny1614_family::attiny1617,
    attiny1634::description,
    attiny87_family::attiny87,
    attiny87_family::attiny167,
    attiny43u::description,
];

pub use cpu::{Cpu, Cycles};
pub use device::{Device, Error};
pub use microsim_core::ComponentFault;
use microsim_core::FindingKind;
use shared::{Shared, Vectors};

/// What the CPU core needs from the rest of the chip.
///
/// AVR has two address spaces: program memory, addressed in 16-bit words, and
/// data memory, addressed in bytes. The CPU handles the parts of data memory
/// that live inside the core (r0..r31, SP and SREG) and never passes those
/// addresses to the bus.
pub trait Bus {
    /// What ends an instruction early: a fault, or whatever else the bus
    /// stops an instruction for.
    type Error: From<ComponentFault>;

    /// Read one word of program memory.
    fn fetch(&mut self, word_addr: u32) -> Result<u16, Self::Error>;

    /// Read one byte of data memory.
    ///
    /// `cycle` says in which cycle of the instruction the access happens,
    /// counting from zero. A read sees the state during that cycle. A write
    /// takes effect at the clock edge that ends it.
    fn read(&mut self, addr: u16, cycle: Cycles) -> Result<u8, Self::Error>;

    /// Write one byte of data memory.
    fn write(&mut self, addr: u16, value: u8, cycle: Cycles) -> Result<(), Self::Error>;

    /// Note an access to data memory at `addr`, in `cycle` of the
    /// instruction, through the data space: one that LD, ST, LDS, STS, PUSH,
    /// POP, a call, a return or an interrupt entry makes, but not IN, OUT,
    /// SBI, CBI, SBIC or SBIS. `write` has what a write stores.
    ///
    /// It comes just before the access, and for the registers the core
    /// holds too. The ATmega2560's external memory interface shows such
    /// accesses on its pins.
    fn data_space(
        &mut self,
        _addr: u16,
        _write: Option<u8>,
        _cycle: Cycles,
    ) -> Result<(), Self::Error> {
        Ok(())
    }

    /// Change a single bit of an I/O register, as SBI and CBI do.
    ///
    /// This is separate from `write` because on this chip family SBI and CBI
    /// affect only the addressed bit. A read-modify-write of the whole byte
    /// would wrongly clear other flags that clear when written with 1.
    fn bit_write(
        &mut self,
        addr: u16,
        bit: u8,
        value: bool,
        cycle: Cycles,
    ) -> Result<(), Self::Error>;

    /// Report a finding of `kind` in `cycle` of the instruction, which then
    /// goes on.
    fn report(&mut self, kind: FindingKind, cycle: Cycles) -> Result<(), Self::Error>;

    /// The CPU executed SLEEP. Returns whether it should actually stop,
    /// which depends on the chip's sleep-enable bit.
    fn sleep(&mut self) -> Result<bool, Self::Error>;

    /// The CPU executed WDR, which starts the watchdog's count again.
    fn watchdog_restart(&mut self) -> Result<(), Self::Error>;

    /// The CPU executed LPM or ELPM at the word address `at`, which reads the
    /// byte of program memory at `byte_addr`, unless self-programming has it
    /// read something else.
    fn lpm(&mut self, _at: u32, byte_addr: u32) -> Result<u8, Self::Error> {
        let word = self.fetch(byte_addr >> 1)?;
        Ok(word.to_le_bytes()[(byte_addr & 1) as usize])
    }

    /// The CPU executed SPM at the word address `at`, with RAMPZ:Z the byte
    /// address `z` and R1:R0 the word `data`.
    fn spm(&mut self, at: u32, _z: u32, _data: u16) -> Result<(), Self::Error> {
        Err(ComponentFault::Unsupported { pc: at, what: "SPM" }.into())
    }
}
