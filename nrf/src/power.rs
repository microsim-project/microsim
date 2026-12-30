//! POWER, the power supply control, and APPROTECT, the access port protection.
//!
//! 4413_417 v1.11 sections 5.3 and 4.8.2.
//!
//! RESETREAS says what reset the chip, and gathers the reasons until firmware
//! clears them. Which registers a reset leaves alone is in section 5.3.6.8.
//! After a reset by the pin, more bits than RESETPIN "might also be set" on the
//! chip (4413_679 v1.4 section 3.9, erratum 136). Here they are not.
//!
//! The DC/DC converters, the sub-power modes and the retention of the RAM have
//! no effect here: the model has no currents, wakes the core at once, and has
//! no System OFF mode. The access port protection has none either, as a test's
//! accesses do not go through the debug port.
//!
//! # What has no model, and faults
//!
//! The System OFF mode, the power-fail comparator, the USB supply, switching a
//! section of the RAM off, and the events of the core's sleep.

use microsim_core::peripheral::Reset;

use crate::interface::Refused;

const CONSTLAT: u32 = 0x078;
const LOWPWR: u32 = 0x07C;
const RESETREAS: u32 = 0x400;
const RAMSTATUS: u32 = 0x428;
const POFCON: u32 = 0x510;
const GPREGRET: u32 = 0x51C;
const GPREGRET2: u32 = 0x520;
const FORCEPROTECT: u32 = 0x550;
const DISABLE: u32 = 0x558;
const DCDCEN: u32 = 0x578;
const DCDCEN0: u32 = 0x580;
const MAINREGSTATUS: u32 = 0x640;
/// RAM[0].POWER. RAM[0].POWERSET and RAM[0].POWERCLR follow, and the other
/// blocks, 0x10 apart.
const RAM: u32 = 0x900;
const RAM_END: u32 = RAM + 0x10 * RAMS as u32;
const RAMS: usize = 9;

/// EVENTS_POFWARN, EVENTS_SLEEPENTER, EVENTS_SLEEPEXIT, EVENTS_USBDETECTED,
/// EVENTS_USBREMOVED and EVENTS_USBPWRRDY.
pub(crate) const SILENT: [u32; 6] = [0x108, 0x114, 0x118, 0x11C, 0x120, 0x124];

/// The bits of RESETREAS.
const RESETPIN: u32 = 1 << 0;
const DOG: u32 = 1 << 1;
const SREQ: u32 = 1 << 2;
const REASONS: u32 = 0x001F_000F;

/// POF, THRESHOLD and THRESHOLDVDDH of POFCON.
const POF: u32 = 1;
const POFCON_BITS: u32 = 0xF1F;

/// What the RAM[n].POWER registers are after reset: every section has power,
/// and none is retained in System OFF.
const RAM_RESET: u32 = 0xFFFF;

#[derive(Clone)]
pub(crate) struct Power {
    resetreas: u32,
    pofcon: u32,
    gpregret: [u32; 2],
    dcdcen: [u32; 2],
    ram: [u32; RAMS],
    forceprotect: u32,
    disable: u32,
}

/// The bits of RAM[n].POWER for the power of the sections that the block has.
/// Section 4.2: RAM0 to RAM7 have 2 sections of 4 kB each, and RAM8 has 6 of
/// 32 kB.
fn sections(block: usize) -> u32 {
    if block < 8 { 0x3 } else { 0x3F }
}

impl Power {
    pub fn new() -> Power {
        Power {
            resetreas: 0,
            pofcon: 0,
            gpregret: [0; 2],
            dcdcen: [0; 2],
            ram: [RAM_RESET; RAMS],
            forceprotect: !0,
            disable: 0,
        }
    }

    pub fn task(&mut self, task: u32) -> Result<(), Refused> {
        match task {
            CONSTLAT | LOWPWR => Ok(()),
            _ => Err(Refused::NoModel),
        }
    }

    pub fn read(&self, offset: u32) -> Result<u32, Refused> {
        Ok(match offset {
            RESETREAS => self.resetreas,
            // Every block is on.
            RAMSTATUS => 0xF,
            POFCON => self.pofcon,
            GPREGRET => self.gpregret[0],
            GPREGRET2 => self.gpregret[1],
            FORCEPROTECT => self.forceprotect,
            DISABLE => self.disable,
            DCDCEN => self.dcdcen[0],
            DCDCEN0 => self.dcdcen[1],
            // Normal voltage mode.
            MAINREGSTATUS => 0,
            RAM..RAM_END if offset % 0x10 < 0xC => self.ram[(offset - RAM) as usize / 0x10],
            _ => return Err(Refused::NoModel),
        })
    }

    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        match offset {
            // "A field is cleared by writing '1' to it."
            RESETREAS => self.resetreas &= !value,
            POFCON if value & POF != 0 => {
                return Err(Refused::Unmodelled("the power-fail comparator"));
            }
            POFCON if value & !POFCON_BITS != 0 => {
                return Err(Refused::Undefined("a write of 1 to a reserved bit of POFCON"));
            }
            POFCON => self.pofcon = value,
            GPREGRET => self.gpregret[0] = value & 0xFF,
            GPREGRET2 => self.gpregret[1] = value & 0xFF,
            // "Write 0x0 to force enable APPROTECT mechanism".
            FORCEPROTECT if value == 0 => self.forceprotect = 0,
            FORCEPROTECT => {
                return Err(Refused::Undefined("a write of other than 0 to FORCEPROTECT"));
            }
            DISABLE => self.disable = value & 0xFF,
            DCDCEN => self.dcdcen[0] = value & 1,
            DCDCEN0 => self.dcdcen[1] = value & 1,
            RAM..RAM_END if offset % 0x10 < 0xC => {
                let block = (offset - RAM) as usize / 0x10;
                let power = match offset % 0x10 {
                    0x0 => value,
                    0x4 => self.ram[block] | value,
                    _ => self.ram[block] & !value,
                };
                if power & sections(block) != sections(block) {
                    return Err(Refused::Unmodelled("a section of the RAM without power"));
                }
                self.ram[block] = power;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// The table of section 5.3.6.8: a soft reset leaves the retained
    /// registers, and only one of the supply resets RESETREAS. Section 4.8.2:
    /// DISABLE "is reset after pin reset, power or brownout reset, watchdog
    /// reset, or wake from System OFF", and FORCEPROTECT "after any reset".
    pub fn reset(&mut self, cause: Reset) {
        let before = std::mem::replace(self, Power::new());
        self.resetreas = match cause {
            Reset::External => before.resetreas | RESETPIN,
            Reset::Watchdog => before.resetreas | DOG,
            Reset::Software => before.resetreas | SREQ,
            _ => 0,
        } & REASONS;
        if cause == Reset::Software {
            self.gpregret = before.gpregret;
            self.ram = before.ram;
            self.disable = before.disable;
        }
    }
}
