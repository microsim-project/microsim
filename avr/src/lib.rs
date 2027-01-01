//! AVR (8-bit megaAVR and tinyAVR) support for Microsim: the CPU core, and
//! chips built from their descriptions. The ATmega328P and the ATmega168P come
//! with the crate, described in `chips/atmega48` from their datasheets, the
//! ATmega32U4, described in `chips/atmega16u4`, the ATmega2560, described in
//! `chips/atmega640`, and the ATmega16U2, described in `chips/atmega8u2`. The
//! ATtiny4, ATtiny5, ATtiny9 and ATtiny10 are described in `chips/attiny4`, the
//! ATtiny20 in `chips/attiny20`, the ATtiny40 in `chips/attiny40`, the
//! ATtiny102 and ATtiny104 in `chips/attiny102`, the ATtiny13A in
//! `chips/attiny13a`, the ATtiny24A, ATtiny44A and ATtiny84A in
//! `chips/attiny24a`, the ATtiny25, ATtiny45 and ATtiny85 in `chips/attiny25`,
//! the ATtiny2313A and ATtiny4313 in `chips/attiny2313a`, the ATtiny48 and
//! ATtiny88 in `chips/attiny48`, the ATtiny261A, ATtiny461A and ATtiny861A in
//! `chips/attiny261a`, the ATtiny441 and ATtiny841 in `chips/attiny441`, the
//! ATtiny828 in `chips/attiny828`, the ATtiny1634 in `chips/attiny1634`, the
//! ATtiny87 and ATtiny167 in `chips/attiny87`, the ATtiny43U in
//! `chips/attiny43u`, and the ATtiny202, ATtiny204, ATtiny402, ATtiny404,
//! ATtiny406, ATtiny804, ATtiny806, ATtiny807, ATtiny1604, ATtiny1606,
//! ATtiny1607, ATtiny212, ATtiny214, ATtiny412, ATtiny414, ATtiny416,
//! ATtiny417, ATtiny814, ATtiny816, ATtiny817, ATtiny1614, ATtiny1616,
//! ATtiny1617, ATtiny3216 and ATtiny3217 in `chips/attiny1614`, and the
//! ATtiny424, ATtiny426, ATtiny427, ATtiny824, ATtiny826, ATtiny827,
//! ATtiny1624, ATtiny1626, ATtiny1627, ATtiny3224, ATtiny3226 and ATtiny3227 in
//! `chips/attiny1624`.
//!
//! Each ATmega has its ports, external interrupts, EEPROM, Timer/Counter0 and
//! 1, USARTs, SPI, watchdog and self-programming of the flash modelled. The
//! ATmega328P and ATmega168P have Timer/Counter2 too, in synchronous operation,
//! the TWI but for arbitration and bus errors, and the ADC and the analog
//! comparator. The ATmega32U4 has Timer/Counter3 and 4, the TWI likewise, its
//! ADC but for the temperature sensor, analog comparator, PLL, USB controller
//! and JTAG pins too, the ATmega2560 Timer/Counter2, 3, 4 and 5, the TWI
//! likewise, its ADC, analog comparator, external memory interface and JTAG
//! pins, and the ATmega16U2 its analog comparator, PLL and USB controller. The
//! ATtiny24A, ATtiny44A and ATtiny84A have their ports, external interrupts,
//! EEPROM, Timer/Counter0 and 1, watchdog, ADC, analog comparator, USI and
//! self-programming. So have the ATtiny25, ATtiny45 and ATtiny85, with the PLL
//! that clocks their Timer/Counter1 too. The ATtiny13A has the same but for
//! Timer/Counter1 and the USI, and the ATtiny2313A and ATtiny4313 a USART in
//! place of the ADC. The ATtiny48 and ATtiny88 have the ATmega328P's SPI and
//! TWI in place of the USI. The ATtiny261A, ATtiny461A and ATtiny861A have what
//! the ATtiny85 has, with a Timer/Counter0 of 16 bits and a Timer/Counter1 of
//! 10 bits with three complementary PWM outputs. The ATtiny441 and ATtiny841
//! have the ATmega328P's SPI, two USARTs, a Timer/Counter2 of 16 bits, a second
//! analog comparator and a TWI that is a slave only. The ATtiny828 has one
//! USART, two timers and an ADC with 28 channels besides that SPI and TWI, and
//! a boot loader section. The ATtiny1634 has two USARTs, the USI and that TWI,
//! and an ADC with 12 channels. The ATtiny87 and ATtiny167 have the SPI, the
//! USI, an asynchronous Timer/Counter0 with one compare unit, a Timer/Counter1
//! with eight outputs, and an ADC with 11 channels. The ATtiny43U has what the
//! ATtiny24A has, with a Timer/Counter1 of 8 bits, but not its boost converter:
//! the board supplies VCC. The ATtiny4, ATtiny5, ATtiny9 and ATtiny10 have the
//! reduced core, `ReducedCpu`, with their port, external interrupts, a
//! Timer/Counter0 of 16 bits, the watchdog, the analog comparator and the VCC
//! level monitor, and the ATtiny5 and ATtiny10 an ADC of 8 bits. The ATtiny20
//! has that core too, with two ports, external interrupts, an 8-bit and a
//! 16-bit timer, the watchdog, the brown-out detector, an ADC with 8 channels,
//! the analog comparator, the ATmega328P's SPI and the ATtiny841's TWI. The
//! ATtiny40 has the same with a third port, 12 channels, and a Timer/Counter1
//! of 8 or 16 bits without outputs. The ATtiny102 and ATtiny104 have that core
//! with two ports, external interrupts, a Timer/Counter0 of 16 bits with two
//! sets of pins, the watchdog, a USART, the VCC level monitor, the ADC, and the
//! analog comparator with its output. The chips of the tinyAVR 0-, 1- and
//! 2-series have another core and other peripherals than these, in [`xt`]. All
//! of those are modelled but for the touch controller, UPDI and the temperature
//! sensor of the 2-series. The chips' other peripherals fault when the firmware
//! touches them.
//!
//! Each chip has a module, such as [`atmega328p`], with its parts and what
//! it takes to use one:
#![cfg_attr(feature = "classic", doc = "```")]
#![cfg_attr(not(feature = "classic"), doc = "```ignore")]
//! use microsim_avr::atmega328p::*;
//!
//! let mcu = Standalone::new(Config::new(device())).unwrap();
//! assert!(mcu.pad("PB5").is_ok());
//! ```
//! 
//! The chips need the feature of their core: `classic` for the ATmega and
//! ATtiny chips with the AVRe or AVRe+ core, `rc` for the ATtiny4, ATtiny5,
//! ATtiny9, ATtiny10, ATtiny20, ATtiny40, ATtiny102 and ATtiny104, with the
//! AVRrc core, and `xt` for the tinyAVR 0-, 1- and 2-series, with the AVRxt core.
//! None is on by default.

#![cfg_attr(
    not(all(feature = "classic", feature = "xt")),
    allow(dead_code, reason = "what the cores share, not every core uses")
)]

#[cfg(feature = "classic")]
mod adc;
mod alu;
#[cfg(feature = "classic")]
pub mod atmega168p;
#[cfg(feature = "classic")]
pub mod atmega16u2;
#[cfg(feature = "classic")]
mod atmega16u4;
#[cfg(feature = "classic")]
pub mod atmega2560;
#[cfg(feature = "classic")]
pub mod atmega328p;
#[cfg(feature = "classic")]
pub mod atmega32u4;
#[cfg(feature = "classic")]
mod atmega48;
#[cfg(feature = "classic")]
mod atmega640;
#[cfg(feature = "classic")]
mod atmega8u2;
#[cfg(feature = "rc")]
pub mod attiny10;
#[cfg(feature = "rc")]
pub mod attiny102;
#[cfg(feature = "rc")]
mod attiny102_family;
#[cfg(feature = "rc")]
pub mod attiny104;
#[cfg(feature = "classic")]
pub mod attiny13a;
#[cfg(feature = "xt")]
pub mod attiny1604;
#[cfg(feature = "xt")]
pub mod attiny1606;
#[cfg(feature = "xt")]
pub mod attiny1607;
#[cfg(feature = "xt")]
pub mod attiny1614;
#[cfg(feature = "xt")]
mod attiny1614_family;
#[cfg(feature = "xt")]
pub mod attiny1616;
#[cfg(feature = "xt")]
pub mod attiny1617;
#[cfg(feature = "xt")]
pub mod attiny1624;
#[cfg(feature = "xt")]
mod attiny1624_family;
#[cfg(feature = "xt")]
pub mod attiny1626;
#[cfg(feature = "xt")]
pub mod attiny1627;
#[cfg(feature = "classic")]
pub mod attiny1634;
#[cfg(feature = "classic")]
pub mod attiny167;
#[cfg(feature = "rc")]
pub mod attiny20;
#[cfg(feature = "xt")]
pub mod attiny202;
#[cfg(feature = "xt")]
pub mod attiny204;
#[cfg(feature = "xt")]
pub mod attiny212;
#[cfg(feature = "xt")]
pub mod attiny214;
#[cfg(feature = "classic")]
pub mod attiny2313a;
#[cfg(feature = "classic")]
mod attiny2313a_family;
#[cfg(feature = "classic")]
pub mod attiny24a;
#[cfg(feature = "classic")]
mod attiny24a_family;
#[cfg(feature = "classic")]
pub mod attiny25;
#[cfg(feature = "classic")]
mod attiny25_family;
#[cfg(feature = "classic")]
pub mod attiny261a;
#[cfg(feature = "classic")]
mod attiny261a_family;
#[cfg(feature = "xt")]
pub mod attiny3216;
#[cfg(feature = "xt")]
pub mod attiny3217;
#[cfg(feature = "xt")]
pub mod attiny3224;
#[cfg(feature = "xt")]
pub mod attiny3226;
#[cfg(feature = "xt")]
pub mod attiny3227;
#[cfg(feature = "rc")]
pub mod attiny4;
#[cfg(feature = "rc")]
pub mod attiny40;
#[cfg(feature = "xt")]
pub mod attiny402;
#[cfg(feature = "xt")]
pub mod attiny404;
#[cfg(feature = "xt")]
pub mod attiny406;
#[cfg(feature = "xt")]
pub mod attiny412;
#[cfg(feature = "xt")]
pub mod attiny414;
#[cfg(feature = "xt")]
pub mod attiny416;
#[cfg(feature = "xt")]
pub mod attiny417;
#[cfg(feature = "xt")]
pub mod attiny424;
#[cfg(feature = "xt")]
pub mod attiny426;
#[cfg(feature = "xt")]
pub mod attiny427;
#[cfg(feature = "classic")]
pub mod attiny4313;
#[cfg(feature = "classic")]
pub mod attiny43u;
#[cfg(feature = "classic")]
pub mod attiny441;
#[cfg(feature = "classic")]
mod attiny441_family;
#[cfg(feature = "classic")]
pub mod attiny44a;
#[cfg(feature = "classic")]
pub mod attiny45;
#[cfg(feature = "classic")]
pub mod attiny461a;
#[cfg(feature = "classic")]
pub mod attiny48;
#[cfg(feature = "classic")]
mod attiny48_family;
#[cfg(feature = "rc")]
mod attiny4_family;
#[cfg(feature = "rc")]
pub mod attiny5;
#[cfg(feature = "xt")]
pub mod attiny804;
#[cfg(feature = "xt")]
pub mod attiny806;
#[cfg(feature = "xt")]
pub mod attiny807;
#[cfg(feature = "xt")]
pub mod attiny814;
#[cfg(feature = "xt")]
pub mod attiny816;
#[cfg(feature = "xt")]
pub mod attiny817;
#[cfg(feature = "xt")]
pub mod attiny824;
#[cfg(feature = "xt")]
pub mod attiny826;
#[cfg(feature = "xt")]
pub mod attiny827;
#[cfg(feature = "classic")]
pub mod attiny828;
#[cfg(feature = "classic")]
pub mod attiny841;
#[cfg(feature = "classic")]
pub mod attiny84a;
#[cfg(feature = "classic")]
pub mod attiny85;
#[cfg(feature = "classic")]
pub mod attiny861a;
#[cfg(feature = "classic")]
pub mod attiny87;
#[cfg(feature = "classic")]
mod attiny87_family;
#[cfg(feature = "classic")]
pub mod attiny88;
#[cfg(feature = "rc")]
pub mod attiny9;
pub mod blueprint;
#[cfg(feature = "classic")]
mod ccp;
#[cfg(feature = "classic")]
pub mod chip;
#[cfg(feature = "classic")]
mod clkcr;
#[cfg(feature = "classic")]
mod clkcsr;
#[cfg(feature = "classic")]
mod clock_switch;
#[cfg(feature = "classic")]
mod comparator;
#[cfg(feature = "classic")]
pub mod cpu;
#[cfg(feature = "classic")]
mod device;
#[cfg(feature = "classic")]
mod didr;
#[cfg(feature = "classic")]
mod edge_detector;
#[cfg(feature = "classic")]
mod eeprom;
mod error;
#[cfg(feature = "classic")]
mod exint;
#[cfg(feature = "classic")]
mod fast_pll;
#[cfg(feature = "classic")]
mod fast_timer;
mod frame;
#[cfg(feature = "classic")]
mod fuses;
#[cfg(feature = "classic")]
mod gpio;
#[cfg(feature = "classic")]
mod gpior;
#[cfg(feature = "classic")]
mod gtccr;
#[cfg(feature = "classic")]
mod jtag;
#[cfg(feature = "classic")]
mod layout;
#[cfg(feature = "classic")]
mod lin;
#[cfg(feature = "classic")]
mod pll;
#[cfg(feature = "classic")]
mod portcr;
#[cfg(feature = "classic")]
mod power;
#[cfg(feature = "classic")]
mod ram_interface;
#[cfg(feature = "classic")]
mod rc;
#[cfg(feature = "classic")]
mod remap;
#[cfg(any(feature = "classic", feature = "xt"))]
mod reset;
#[cfg(feature = "classic")]
mod revision;
#[cfg(feature = "classic")]
mod shared;
mod signature;
#[cfg(feature = "classic")]
mod sleep;
#[cfg(feature = "classic")]
mod spi;
#[cfg(feature = "classic")]
mod spm;
#[cfg(feature = "classic")]
mod system;
#[cfg(feature = "classic")]
mod timer;
#[cfg(feature = "classic")]
mod timer10;
#[cfg(feature = "classic")]
mod timer16;
#[cfg(feature = "classic")]
mod timer8;
#[cfg(feature = "classic")]
mod timer8_16;
#[cfg(feature = "classic")]
mod tocpm;
#[cfg(feature = "classic")]
mod twi;
#[cfg(feature = "classic")]
mod twi_slave;
#[cfg(feature = "classic")]
mod ulp_erratum;
#[cfg(feature = "classic")]
mod usart;
#[cfg(feature = "classic")]
mod usb;
#[cfg(feature = "classic")]
mod usi;
#[cfg(feature = "classic")]
mod vlm;
#[cfg(feature = "classic")]
mod wdt;
#[cfg(feature = "classic")]
mod xmem;
#[cfg(feature = "xt")]
pub mod xt;
#[cfg(feature = "classic")]
mod xtal1;

#[cfg(all(test, feature = "classic"))]
mod asm;
#[cfg(all(test, feature = "classic"))]
mod atdf_tests;
#[cfg(all(test, feature = "classic"))]
mod output_tests;
#[cfg(all(test, feature = "classic"))]
mod pull_tests;
#[cfg(all(test, feature = "classic"))]
mod testing;
#[cfg(all(test, feature = "classic"))]
mod tests;

/// The descriptions of the chips this crate models, for a registry of
/// parts by name. Each has the chip's parts, by ordering code.
pub const CHIPS: &[fn() -> Result<microsim_desc::Chip, microsim_desc::Error>] = &[
    #[cfg(feature = "classic")]
    atmega48::atmega328p,
    #[cfg(feature = "classic")]
    atmega48::atmega168p,
    #[cfg(feature = "classic")]
    atmega640::atmega2560,
    #[cfg(feature = "classic")]
    atmega16u4::atmega32u4,
    #[cfg(feature = "classic")]
    atmega8u2::atmega16u2,
    #[cfg(feature = "classic")]
    attiny13a::description,
    #[cfg(feature = "classic")]
    attiny24a_family::attiny24a,
    #[cfg(feature = "classic")]
    attiny24a_family::attiny44a,
    #[cfg(feature = "classic")]
    attiny24a_family::attiny84a,
    #[cfg(feature = "classic")]
    attiny25_family::attiny25,
    #[cfg(feature = "classic")]
    attiny25_family::attiny45,
    #[cfg(feature = "classic")]
    attiny25_family::attiny85,
    #[cfg(feature = "classic")]
    attiny2313a_family::attiny2313a,
    #[cfg(feature = "classic")]
    attiny2313a_family::attiny4313,
    #[cfg(feature = "classic")]
    attiny48_family::attiny48,
    #[cfg(feature = "classic")]
    attiny48_family::attiny88,
    #[cfg(feature = "classic")]
    attiny261a_family::attiny261a,
    #[cfg(feature = "classic")]
    attiny261a_family::attiny461a,
    #[cfg(feature = "classic")]
    attiny261a_family::attiny861a,
    #[cfg(feature = "classic")]
    attiny441_family::attiny441,
    #[cfg(feature = "classic")]
    attiny441_family::attiny841,
    #[cfg(feature = "classic")]
    attiny828::description,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny202,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny204,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny402,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny404,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny406,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny804,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny806,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny807,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny1604,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny1606,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny1607,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny212,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny214,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny412,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny414,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny416,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny417,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny814,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny816,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny817,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny1614,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny1616,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny1617,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny3216,
    #[cfg(feature = "xt")]
    attiny1614_family::attiny3217,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny424,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny426,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny427,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny824,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny826,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny827,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny1624,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny1626,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny1627,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny3224,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny3226,
    #[cfg(feature = "xt")]
    attiny1624_family::attiny3227,
    #[cfg(feature = "classic")]
    attiny1634::description,
    #[cfg(feature = "classic")]
    attiny87_family::attiny87,
    #[cfg(feature = "classic")]
    attiny87_family::attiny167,
    #[cfg(feature = "classic")]
    attiny43u::description,
    #[cfg(feature = "rc")]
    attiny4_family::attiny4,
    #[cfg(feature = "rc")]
    attiny4_family::attiny5,
    #[cfg(feature = "rc")]
    attiny4_family::attiny9,
    #[cfg(feature = "rc")]
    attiny4_family::attiny10,
    #[cfg(feature = "rc")]
    attiny20::description,
    #[cfg(feature = "rc")]
    attiny40::description,
    #[cfg(feature = "rc")]
    attiny102_family::attiny102,
    #[cfg(feature = "rc")]
    attiny102_family::attiny104,
];

pub use alu::Cycles;
#[cfg(feature = "rc")]
pub use cpu::ReducedCpu;
#[cfg(feature = "classic")]
pub use cpu::{AvrCpu, Cpu};
#[cfg(feature = "classic")]
pub use device::Device;
pub use error::Error;
pub use microsim_core::ComponentFault;
#[cfg(feature = "classic")]
use microsim_core::FindingKind;
#[cfg(feature = "classic")]
use shared::{Shared, Vectors};

/// What the CPU core needs from the rest of the chip.
///
/// AVR has two address spaces: program memory, addressed in 16-bit words, and
/// data memory, addressed in bytes. The CPU handles the parts of data memory
/// that live inside the core (r0..r31, SP and SREG) and never passes those
/// addresses to the bus.
#[cfg(feature = "classic")]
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

    /// The load that made the last read has a cycle after it, in which the core
    /// fetches the next instruction. A memory with one port for both has not
    /// delayed the core then.
    fn load_precedes_fetch(&mut self) {}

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
