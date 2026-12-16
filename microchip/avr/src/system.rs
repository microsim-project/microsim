//! The ATmega328P's system registers: sleep mode (SMCR), the MCU's status
//! (MCUSR) and control (MCUCR), and the clock prescaler (CLKPR).
//!
//! The chip owns its clock: this works out what the new frequency is and
//! from which edge, and asks for the change through [`BusCx`].

use super::Fault;
use crate::fuses::SystemClock;
use crate::layout::{Layout, ModelledRegister};
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

/// Sleep mode control register.
pub const SMCR: u16 = 0x53;
const SMCR_SE: u8 = 1 << 0;
const SMCR_MODE: u8 = 0b1110;

/// MCU status register, DS40002061B section 11.9.1: which resets have
/// happened since its flags were last cleared. Bits 7:4 read as zero.
pub const MCUSR: u16 = 0x54;
/// Power-on Reset Flag: "set if a Power-on Reset occurs", and "reset only by
/// writing a logic zero to the flag".
pub const MCUSR_PORF: u8 = 1 << 0;
/// External Reset Flag: "set if an External Reset occurs". A power-on
/// reset clears it, and so does writing a zero.
pub const MCUSR_EXTRF: u8 = 1 << 1;
/// The flags: PORF, EXTRF, BORF and WDRF.
const MCUSR_FLAGS: u8 = 0b1111;

/// MCU control register. Three of its bits change behaviour that is
/// modelled as fixed, so setting them is a fault.
pub const MCUCR: u16 = 0x55;
const MCUCR_IVSEL: u8 = 1 << 1;
const MCUCR_PUD: u8 = 1 << 4;
/// JTD, which disables the JTAG interface, Atmel-7766J section 26.5.1.
/// Reserved on the ATmega328P.
const MCUCR_JTD: u8 = 1 << 7;

/// Clock prescaler register.
///
/// Changing the division takes two writes: one that sets only CLKPCE, then
/// within four cycles one that clears it and gives the new CLKPS value.
/// Any other write is ignored, as on the chip.
// TODO: measure on hardware: exactly how long the window after CLKPCE is,
// and at which edge the new frequency starts. The datasheet only says it
// takes between one old plus one new period and one old plus two new ones.
// The model uses the shorter.
pub const CLKPR: u16 = 0x61;
const CLKPR_CLKPCE: u8 = 1 << 7;
const CLKPR_CLKPS: u8 = 0b1111;
/// Cycles for which CLKPCE stays set after it is written.
const CLKPCE_CYCLES: u64 = 4;

pub struct System {
    /// The clock the fuses select, which a reset returns to.
    clock: SystemClock,
    smcr: u8,
    mcusr: u8,
    mcucr: u8,
    /// Frequency of the clock source, before the prescaler.
    source_hz: u64,
    /// The CLKPS bits of the clock prescaler register.
    clkps: u8,
    /// While CLKPCE is set: the first cycle in which it is clear again.
    clkpce_until: Option<u64>,
    layout: Layout,
}

impl System {
    /// The registers as on the ATmega328P, with the prescaler at a division
    /// by 1, as with the CKDIV8 fuse unprogrammed.
    pub fn new(source_hz: u64) -> Self {
        System::placed(SystemClock { source_hz, clkps: 0 }, Layout::as_on_the_atmega328p())
    }

    /// The registers where a device has them, for the clock the fuses
    /// select, as after the power-on reset that a chip starts with.
    pub(crate) fn placed(clock: SystemClock, layout: Layout) -> Self {
        let SystemClock { source_hz, clkps } = clock;
        let mcusr = MCUSR_PORF;
        System { clock, smcr: 0, mcusr, mcucr: 0, source_hz, clkps, clkpce_until: None, layout }
    }

    /// The registers the model implements. MCUSR's flags say which resets
    /// there were, and CLKPR starts as the CKDIV8 fuse says.
    pub const REGISTERS: [ModelledRegister; 4] = [
        ModelledRegister { name: "SMCR", bytes: &[SMCR], reset: Some(0) },
        ModelledRegister { name: "MCUSR", bytes: &[MCUSR], reset: None },
        ModelledRegister { name: "MCUCR", bytes: &[MCUCR], reset: Some(0) },
        ModelledRegister { name: "CLKPR", bytes: &[CLKPR], reset: None },
    ];

    /// What SLEEP does: `Ok(true)` if the CPU stops.
    pub fn sleep(&self) -> Result<bool, Fault> {
        if self.smcr & SMCR_SE == 0 {
            return Ok(false);
        }
        if self.smcr & SMCR_MODE != 0 {
            // The deeper modes stop clocks that the timers run from.
            return Err(Fault::Unmodelled { what: "sleep modes other than idle" });
        }
        Ok(true)
    }

    fn write_clkpr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), Fault> {
        let cycle = cx.cycle;
        let armed = self.clkpce_until.is_some_and(|until| cycle <= until);
        if value == CLKPR_CLKPCE {
            self.clkpce_until = Some(cycle + CLKPCE_CYCLES);
        } else if armed && value & CLKPR_CLKPCE == 0 {
            let clkps = value & CLKPR_CLKPS;
            if clkps > 8 {
                return Err(Fault::Unmodelled {
                    what: "a reserved clock prescaler setting (CLKPS)",
                });
            }
            let division = 1 << clkps;
            if !self.source_hz.is_multiple_of(division) {
                return Err(Fault::Unmodelled {
                    what: "a prescaled clock that is not a whole number of hertz",
                });
            }
            self.clkps = clkps;
            self.clkpce_until = None;
            // The cycle that starts at the edge of the write is the last
            // one at the old frequency.
            cx.set_frequency(cycle + 1, self.source_hz / division);
        }
        Ok(())
    }
}

impl MemoryMapped for System {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(match self.layout.model(addr as u16) {
            SMCR => self.smcr,
            MCUSR => self.mcusr,
            MCUCR => self.mcucr,
            CLKPR => {
                let armed = self.clkpce_until.is_some_and(|until| cx.cycle < until);
                self.clkps | if armed { CLKPR_CLKPCE } else { 0 }
            }
            _ => unreachable!("not a system register: {addr:#x}"),
        }))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = value as u8;
        match self.layout.model(addr as u16) {
            SMCR => self.smcr = value & (SMCR_SE | SMCR_MODE),
            // Section 11.9.1 says how to clear a flag, by writing a zero,
            // and not what writing a one to a clear flag does.
            MCUSR if value & MCUSR_FLAGS & !self.mcusr != 0 => {
                return Err(Fault::Undefined {
                    what: "writing a one to a clear reset flag in MCUSR",
                });
            }
            MCUSR => self.mcusr &= value,
            MCUCR if value & MCUCR_PUD != 0 => {
                return Err(Fault::Unmodelled { what: "the global pull-up disable (PUD)" });
            }
            MCUCR if value & MCUCR_JTD != 0 => {
                return Err(Fault::Unmodelled { what: "the JTAG interface disable (JTD)" });
            }
            MCUCR if value & MCUCR_IVSEL != 0 => {
                return Err(Fault::Unmodelled { what: "moving the interrupt vectors (IVSEL)" });
            }
            MCUCR => self.mcucr = value,
            CLKPR => self.write_clkpr(value, cx)?,
            _ => unreachable!("not a system register: {addr:#x}"),
        }
        Ok(())
    }
}

/// Nothing here changes over time except CLKPCE, which is worked out from
/// the cycle when it is read.
impl Peripheral for System {
    fn poll(&mut self, _: &mut BusCx) {}

    /// The registers as built. DS40002061B section 9.12.2: "The CKDIV8
    /// Fuse determines the initial value of the CLKPS bits." The chip puts
    /// its clock back to match.
    ///
    /// MCUSR keeps its flags, section 11.9.1, and sets the one of the
    /// reset's cause. A power-on reset clears the others.
    fn reset(&mut self, cause: Reset, _: &mut BusCx) -> Result<(), Fault> {
        let mcusr = match cause {
            Reset::PowerOn => MCUSR_PORF,
            Reset::External => self.mcusr | MCUSR_EXTRF,
            Reset::Software => {
                return Err(Fault::Unmodelled {
                    what: "a software reset, which an AVR cannot have",
                });
            }
            Reset::Watchdog => {
                return Err(Fault::Unmodelled { what: "a watchdog reset (MCUSR WDRF)" });
            }
            Reset::WindowWatchdog => {
                return Err(Fault::Unmodelled {
                    what: "a window watchdog reset, which an AVR cannot have",
                });
            }
        };
        *self = System::placed(self.clock, self.layout.clone());
        self.mcusr = mcusr;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
