//! What an AVR chip's peripherals share.

use microsim_core::chip::DomainId;
use microsim_core::sim::net::Square;

use crate::rc::Trim;
use crate::{didr, fast_pll, pll, ulp_erratum, usb};

/// What an AVR chip's peripherals share, through
/// [`BusCx::shared`](microsim_core::peripheral::BusCx::shared).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shared {
    /// The clock domain of clkI/O, which sleep modes other than idle stop.
    pub io_clock: Option<DomainId>,
    /// The clock domain of Timer/Counter2, which the timer itself stops and
    /// starts: it runs from clkI/O or from its oscillator (DS40002211A section
    /// 20.9).
    pub timer2_clock: Option<DomainId>,
    /// CLKPS: the clock source is divided by two to the power of it.
    pub clkps: u8,
    /// The clock domain of the TWI, which the TWI itself stops and starts.
    pub twi_clock: Option<DomainId>,
    /// The clock Timer/Counter4 counts on, which the PLL's PLLTM selects.
    pub timer_clock: pll::TimerClock,
    /// The clock the Timer/Counter1 of the ATtiny85 and the ATtiny861A counts
    /// on, which their PLL's PCKE selects.
    pub fast_clock: fast_pll::FastClock,
    /// What the USB controller's registers and its side of the bus tell each
    /// other, with its clock from the PLL.
    pub usb: usb::bus::Link,
    /// The USB controller's endpoints, which the CPU and the host both change.
    pub usb_endpoints: usb::endpoints::Endpoints,
    /// WDRF in MCUSR, which keeps the watchdog's WDE set.
    pub wdrf: bool,
    /// Whether the chip runs from the calibrated RC oscillator, on one whose
    /// USARTs detect start frames.
    pub rc_clock: bool,
    /// The clock on XTAL1, while the chip uses one.
    pub external_clock: Option<Square>,
    /// The clock that has replaced that one, until the chip runs from it.
    pub external_replaced: Option<Square>,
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
    /// How far OSCCAL has the RC oscillator off, which times the writes of the
    /// EEPROM and the flash.
    pub rc: Trim,
    /// Where interrupts find their vectors, and when they are held.
    pub vectors: Vectors,
    /// The edge at the end of the last cycle in which the registers that CCP
    /// protects can be written, after its signature. The CPU takes no interrupt
    /// before it.
    pub unprotected_until: Option<u64>,
    /// The pins whose digital inputs are disabled, and those of interrupts.
    pub inputs: didr::Inputs,
    /// The pin that needs the ULP oscillator to be a reliable input, on a chip
    /// with that erratum.
    pub ulp_erratum: Option<ulp_erratum::Pin>,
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
