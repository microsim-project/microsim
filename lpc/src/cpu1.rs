//! The registers of SYSCON that start and stop CPU1: UM11126 rev 2.8 sections
//! 4.5.71, 4.5.72 and 4.5.87.
//!
//! CPU1 runs while CPU1ENABLE of CPUCFG is set, its clock is on and CPUCTRL
//! does not hold it in reset. It starts with its vector table at CPBOOT. A
//! write of CPUCTRL needs the key 0xC0C4 in its upper half to have an effect.
//!
//! Table 136 has the values of CPU1CLKEN and CPU1RSTEN the other way round: 1
//! for a clock that is off and for a CPU that is not in reset. Here 1 is a
//! clock that is on and a CPU in reset, as NXP's header `PERI_SYSCON.h` has it
//! and as NXP's multicore manager starts CPU1, and as it has to be for section
//! 4.5.71, by which CPU1 is in reset after that of the chip, where both bits
//! are 1.
//!
//! Not modelled, and faults: CPSTAT, turning the clock off while CPU1 is not in
//! reset, and starting it from an address that is not a multiple of 128.
// TODO: measure on hardware: the values of CPU1CLKEN and CPU1RSTEN, what the
// reserved bits of CPUCTRL read as (the model: bit 2 is 1, as in the SVD, and
// the others 0), and what the low bits of CPBOOT do.

use microsim_core::peripheral::BusCx;

use crate::bus::{Modelled, Refused};
use crate::clocks::RESERVED;

/// CPU1's number among the chip's cores.
pub(crate) const CPU1: usize = 1;

const CPUCTRL: u32 = 0x800;
const CPBOOT: u32 = 0x804;
const CPUCFG: u32 = 0xFD4;

/// CPUCTRL (table 136).
const CPU1CLKEN: u32 = 1 << 3;
const CPU1RSTEN: u32 = 1 << 5;
const KEY: u32 = 0xC0C4;
/// The reserved bits that NXP's code writes as 1 all the same: bit 2 as it
/// reads it, and bit 15 by itself.
const WRITTEN: u32 = 1 << 2 | 1 << 15;
/// The reserved bits that read as 1.
const READ: u32 = 1 << 2;
/// CPUCFG (table 152), whose two lowest bits read as 0x2.
const CPU1ENABLE: u32 = 1 << 2;
const CONFIG: u32 = 0x2;

/// "CPBOOT sets CPU1 Vector Table Offset Register (128 byte aligned)" (section
/// 4.5.72).
const ALIGNMENT: u32 = 128;

pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CPUCTRL", offset: CPUCTRL, reset: Some(READ | CPU1CLKEN | CPU1RSTEN) },
    Modelled { name: "CPBOOT", offset: CPBOOT, reset: Some(0) },
    Modelled { name: "CPUCFG", offset: CPUCFG, reset: Some(CONFIG) },
];

/// What the registers have.
#[derive(Clone, Copy)]
pub(crate) struct Cpu1 {
    is_clocked: bool,
    is_held: bool,
    is_enabled: bool,
    vectors: u32,
}

impl Cpu1 {
    pub const RESET: Cpu1 = Cpu1 { is_clocked: true, is_held: true, is_enabled: false, vectors: 0 };

    /// Whether it is out of reset.
    pub fn is_out(self) -> bool {
        self.is_enabled && !self.is_held
    }

    fn runs(self) -> bool {
        self.is_out() && self.is_clocked
    }

    /// Read the register at `offset`, if it is one of these.
    pub fn read(self, offset: u32) -> Option<u32> {
        let bit = |on, bit| if on { bit } else { 0 };
        match offset {
            CPUCTRL => Some(READ | bit(self.is_clocked, CPU1CLKEN) | bit(self.is_held, CPU1RSTEN)),
            CPBOOT => Some(self.vectors),
            CPUCFG => Some(CONFIG | bit(self.is_enabled, CPU1ENABLE)),
            _ => None,
        }
    }

    /// Write `value` to the register at `offset`, if it is one of these.
    pub fn write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Option<Result<(), Refused>> {
        let old = *self;
        match offset {
            CPUCTRL if value >> 16 != KEY => {}
            CPUCTRL if value & 0xFFFF & !(CPU1CLKEN | CPU1RSTEN | WRITTEN) != 0 => {
                return Some(Err(Refused::Unmodelled(RESERVED)));
            }
            CPUCTRL => {
                self.is_clocked = value & CPU1CLKEN != 0;
                self.is_held = value & CPU1RSTEN != 0;
            }
            CPBOOT => self.vectors = value,
            CPUCFG if value & !(CPU1ENABLE | CONFIG) != 0 => {
                return Some(Err(Refused::Unmodelled(RESERVED)));
            }
            CPUCFG => self.is_enabled = value & CPU1ENABLE != 0,
            _ => return None,
        }
        Some(self.follow(old, cx))
    }

    /// Have CPU1 do what the registers say, which were `old`.
    fn follow(self, old: Cpu1, cx: &mut BusCx) -> Result<(), Refused> {
        match (old.runs(), self.runs()) {
            (true, false) if self.is_out() => {
                return Err(Refused::Unmodelled("turning the clock of CPU1 off while it runs"));
            }
            (true, false) => cx.core_reset(CPU1, true),
            (false, true) if !self.vectors.is_multiple_of(ALIGNMENT) => {
                let what = "starting CPU1 from a CPBOOT that is not a multiple of 128";
                return Err(Refused::Unmodelled(what));
            }
            (false, true) => cx.core_release_with(CPU1, self.vectors),
            _ => {}
        }
        Ok(())
    }

    /// Put the registers back with a reset of the chip, which has let CPU1 out.
    pub fn reset(&mut self, cx: &mut BusCx) {
        *self = Cpu1::RESET;
        cx.core_reset(CPU1, true);
    }
}
