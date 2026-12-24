//! AVR (8-bit megaAVR) support for Microsim: the CPU core, and chips built
//! from their descriptions. The ATmega328P and the ATmega168P come with the
//! crate, described in `chips/atmega48` from their datasheets, the
//! ATmega32U4, described in `chips/atmega16u4`, the ATmega2560, described in
//! `chips/atmega640`, and the ATmega16U2, described in `chips/atmega8u2`.
//! Each has its ports, external interrupts, EEPROM, Timer/Counter0 and 1,
//! USARTs, SPI, watchdog and self-programming of the flash modelled. The
//! ATmega328P and ATmega168P have Timer/Counter2 too, in synchronous operation,
//! the TWI but for arbitration and bus errors, and the ADC and the analog
//! comparator. The ATmega32U4 has
//! Timer/Counter3 and 4, the TWI likewise, its PLL, USB controller and JTAG
//! pins too, the ATmega2560 Timer/Counter2, 3, 4 and 5, the TWI likewise, its
//! ADC, analog comparator, external memory interface and JTAG pins, and the
//! ATmega16U2 its analog comparator, PLL and USB controller.
//! Their other peripherals fault when the firmware touches them.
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

pub mod adc;
pub mod atmega168p;
pub mod atmega16u2;
pub mod atmega16u4;
pub mod atmega2560;
pub mod atmega328p;
pub mod atmega32u4;
pub mod atmega48;
pub mod atmega640;
pub mod atmega8u2;
pub mod blueprint;
pub mod clock_switch;
pub mod comparator;
pub mod cpu;
pub mod device;
pub mod didr;
pub mod eeprom;
pub mod exint;
pub mod fuses;
pub mod gpio;
pub mod gpior;
mod gtccr;
pub mod jtag;
pub mod layout;
pub mod mega;
pub mod pll;
pub mod power;
pub mod reset;
mod sleep;
pub mod spi;
pub mod spm;
pub mod system;
mod timer;
pub mod timer10;
pub mod timer16;
pub mod timer8;
pub mod twi;
pub mod usart;
pub mod usb;
pub mod wdt;
pub mod xmem;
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
];

pub use cpu::{Cpu, Cycles};
pub use microsim_core::ComponentFault;
use microsim_core::FindingKind;
use microsim_core::chip::DomainId;
use microsim_core::sim::net::Square;

/// What an AVR chip's peripherals share, through
/// [`BusCx::shared`](microsim_core::peripheral::BusCx::shared).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Shared {
    /// The clock domain of clkI/O, which sleep modes other than idle stop.
    pub io_clock: Option<DomainId>,
    /// The clock domain of Timer/Counter2, which the timer itself stops and
    /// starts: it runs from clkI/O or from its oscillator (DS40002211A section
    /// 20.9).
    pub timer2_clock: Option<DomainId>,
    /// The clock Timer/Counter4 counts on, which the PLL's PLLTM selects.
    pub timer_clock: pll::TimerClock,
    /// What the USB controller's registers and its side of the bus tell each
    /// other, with its clock from the PLL.
    pub usb: usb::bus::Link,
    /// WDRF in MCUSR, which keeps the watchdog's WDE set.
    pub wdrf: bool,
    /// The clock on XTAL1, while the chip uses one.
    pub external_clock: Option<Square>,
    /// The EEPROM is being written, which blocks SPM.
    pub eeprom_busy: bool,
    /// The writes of the EEPROM so far, each of which can lose what SPM's
    /// page buffer holds.
    pub eeprom_writes: u32,
    /// EERIE in EECR, which enables the EEPROM Ready interrupt.
    pub eeprom_ready_enabled: bool,
    /// SPM is erasing or writing the flash or the lock bits, during which the
    /// EEPROM cannot be written.
    pub flash_busy: bool,
    /// Where interrupts find their vectors, and when they are held.
    pub vectors: Vectors,
    /// The pins whose digital inputs are disabled, and those of interrupts.
    pub inputs: didr::Inputs,
}

/// What the interrupt vector bits of MCUCR, IVSEL and IVCE, say to the CPU.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Vectors {
    /// IVSEL: the vectors are at the start of the boot loader section.
    pub in_boot: bool,
    /// The first cycle in which an interrupt can be taken again, after a
    /// write of IVCE or IVSEL.
    pub held_until: u64,
}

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
    fn write_bit(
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
    fn restart_watchdog(&mut self) -> Result<(), Self::Error>;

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
