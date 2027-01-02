//! The trigger module: breakpoints and watchpoints that firmware sets itself.
//!
//! ESP32-C3 TRM 1.4, section 1.7. There is no debugger, so a trigger cannot
//! enter the debug mode. It raises a breakpoint exception.

use super::pmp::Access;

/// The addresses of the CSRs. Section 1.7.4.
pub const TSELECT: u16 = 0x7A0;
pub const TDATA1: u16 = 0x7A1;
pub const TDATA2: u16 = 0x7A2;
pub const TCONTROL: u16 = 0x7A5;

/// "8 independent trigger units".
const UNITS: usize = 8;

// The fields of tcontrol. Register 1.25.
const TCONTROL_MTE: u32 = 1 << 3;
const TCONTROL_MPTE: u32 = 1 << 7;

// The fields of mcontrol. Register 1.26.
const LOAD: u32 = 1 << 0;
const STORE: u32 = 1 << 1;
const EXECUTE: u32 = 1 << 2;
const USER: u32 = 1 << 3;
const MACHINE: u32 = 1 << 6;
const MATCH: u32 = 0b1111 << 7;
const MATCH_NAPOT: u32 = 1 << 7;
const HIT: u32 = 1 << 20;
/// What mcontrol reads as with every field clear: its type, 2, and the 0x1F
/// that its reserved bits 25 to 21 have.
const MCONTROL_FIXED: u32 = 0x23E0_0000;
/// The fields that firmware sets as it likes. Only the debug mode sets dmode,
/// and without that an action of 1 is invalid and sets 0.
const MCONTROL_WRITABLE: u32 = LOAD | STORE | EXECUTE | USER | MACHINE | HIT;

/// A trigger unit.
#[derive(Clone, Copy, Debug, Default)]
struct Unit {
    /// mcontrol, without its fixed bits.
    control: u32,
    maddress: u32,
}

impl Unit {
    /// Whether it matches one of the `len` bytes at `addr`. Table 1.7-1.
    fn matches(&self, addr: u32, len: u32) -> bool {
        // The lowest bit that is clear, and those below it, are the offset in
        // the region.
        let is_region = self.control & MATCH != 0;
        let offset = if is_region { self.maddress ^ self.maddress.wrapping_add(1) } else { 0 };
        (0..len).any(|i| (addr.wrapping_add(i) ^ self.maddress) & !offset == 0)
    }
}

/// The trigger units with the CSRs that reach them.
#[derive(Clone, Debug, Default)]
pub struct Triggers {
    select: usize,
    units: [Unit; UNITS],
    /// mte and mpte.
    control: u32,
    /// The kinds of access, as in mcontrol, that any unit is set to match.
    kinds: u32,
}

impl Triggers {
    /// Read one of the four CSRs.
    pub fn read(&self, addr: u16) -> u32 {
        let unit = &self.units[self.select];
        match addr {
            TSELECT => self.select as u32,
            TDATA1 => MCONTROL_FIXED | unit.control,
            TDATA2 => unit.maddress,
            _ => self.control,
        }
    }

    /// Write one of the four CSRs.
    pub fn write(&mut self, addr: u16, value: u32) {
        let unit = &mut self.units[self.select];
        match addr {
            // "Writing larger than allowed indexes to tselect will clip the
            // written value to the largest valid index".
            TSELECT => self.select = (value as usize).min(UNITS - 1),
            TDATA1 => {
                let napot = if value & MATCH != 0 { MATCH_NAPOT } else { 0 };
                unit.control = value & MCONTROL_WRITABLE | napot;
                let all = self.units.iter().fold(0, |all, unit| all | unit.control);
                self.kinds = all & (LOAD | STORE | EXECUTE);
            }
            TDATA2 => unit.maddress = value,
            _ => self.control = value & (TCONTROL_MTE | TCONTROL_MPTE),
        }
    }

    /// Whether a unit fires at an `access` to the `len` bytes at `addr`, by
    /// code with U-mode's privilege if `user`. Each that does sets its hit.
    ///
    /// For an instruction only its first byte counts: the unit matches "the
    /// address of program counter".
    ///
    /// With mte clear none fires. Register 1.25 has the triggers "disabled
    /// globally" then. The RISC-V Debug Specification 0.13 has it so in M-mode
    /// only.
    // TODO: measure on hardware whether one fires in U-mode with mte clear.
    #[inline]
    pub fn fires(&mut self, access: Access, addr: u32, len: u32, user: bool) -> bool {
        let kind = match access {
            Access::Fetch => EXECUTE,
            Access::Load => LOAD,
            Access::Store => STORE,
        };
        self.kinds & kind != 0 && self.units_fire(kind, addr, len, user)
    }

    fn units_fire(&mut self, kind: u32, addr: u32, len: u32, user: bool) -> bool {
        if self.control & TCONTROL_MTE == 0 {
            return false;
        }
        let needs = kind | if user { USER } else { MACHINE };
        let mut fires = false;
        for unit in &mut self.units {
            if unit.control & needs == needs && unit.matches(addr, len) {
                unit.control |= HIT;
                fires = true;
            }
        }
        fires
    }

    /// Entering a handler moves mte to mpte, and clears it.
    pub fn trap_enter(&mut self) {
        let enabled = self.control & TCONTROL_MTE != 0;
        self.control = if enabled { TCONTROL_MPTE } else { 0 };
    }

    /// Returning from a handler moves mpte to mte, and sets it.
    ///
    /// Register 1.25 has mpte become 0. On an ESP32-C3 of revision 0.4 it is
    /// set after an MRET, with mte set or not.
    pub fn trap_return(&mut self) {
        let enabled = self.control & TCONTROL_MPTE != 0;
        self.control = TCONTROL_MPTE | if enabled { TCONTROL_MTE } else { 0 };
    }
}
