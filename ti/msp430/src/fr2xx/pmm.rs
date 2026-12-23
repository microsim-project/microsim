//! The power management module, PMM: its password, the software BOR and
//! POR, the flags of the resets it knows of, and LOCKLPM5. SLAU445I chapter
//! 2.
//!
//! "The password defined in the PMMCTL0 register controls access to all PMM
//! registers except PM5CTL0. After the correct password is written, write
//! access is enabled ... Write access is disabled by writing a wrong password
//! in byte mode to the PMMCTL0 upper byte. Word access to PMMCTL0 with a wrong
//! password causes a PUC. Write access to a register other than PMMCTL0 while
//! write access is not enabled causes a PUC", SLAU445I section 2.3. Such a
//! PUC sets SYSRSTIV's flag 20h, "PMMPW PMM password violation", SLASE59F
//! table 6-9. A PUC locks the registers again.
//!
//! PMMSWBOR and PMMSWPOR reset the chip with a BOR and a POR, as
//! [`Reset::SoftwareBrownout`] and [`Reset::SoftwarePowerOn`].
//!
//! PMMIFG's flags are those of the causes of resets that SYSRSTIV gives, see
//! [`crate::fr2xx::sys`]: each is "cleared by software or by reading the
//! reset vector word", section 2.3.5. So a read of SYSRSTIV that gives one
//! clears it in PMMIFG, and a write to PMMIFG that clears one clears it in
//! SYSRSTIV. A write that sets one faults, as section 2.3.5 does not say
//! what it does.
//!
//! LOCKLPM5 is set after a BOR, figure 2-9, which leaves the pins
//! "high-impedance with Schmitt triggers and module functions disabled"
//! until firmware clears it, SLASE59F section 6.10.3. A POR and a PUC keep
//! it. The PMM drives a net of the chip's, `PMM.LOCKLPM5`, high while it is
//! set and low while it is clear, which the ports follow: see
//! [`crate::port`].
//!
//! PMMCTL2, the shared reference and the temperature sensor, has no model.
//! Neither have LPM3.5 and LPM4.5: entering one faults. Nor has the LPM3.5
//! switch's manual mode, LPM5SM in PM5CTL0. The supply voltage supervisor is
//! not modelled either: the chip's supply does not drop below its level.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId};

use super::sys::{Depth, Shared, depth, flag, source};
use super::{read_lane, write_lane};

/// The offsets of the registers.
const PMMCTL0: u32 = 0x00;
const PMMCTL1: u32 = 0x02;
const PMMIFG: u32 = 0x0A;
const PM5CTL0: u32 = 0x10;

/// The bits of PMMCTL0. SLAU445I section 2.3.1.
mod pmmctl0 {
    /// "Reserved. Must be written with 0."
    pub const RESERVED: u16 = 0x0080;
    pub const SVSHE: u16 = 0x0040;
    pub const PMMREGOFF: u16 = 0x0010;
    pub const PMMSWPOR: u16 = 0x0008;
    pub const PMMSWBOR: u16 = 0x0004;
    /// PMMPW, which "Always reads as 096h".
    pub const READ_PASSWORD: u16 = 0x9600;
    /// "Write with 0A5h to unlock the PMM registers."
    pub const PASSWORD: u8 = 0xA5;
}

/// PMMCTL1, which "Always reads as 9600h". SLAU445I section 2.3.2.
const PMMCTL1_VALUE: u16 = 0x9600;

/// The bits of PMMIFG with the causes of resets they are the flags of.
/// SLAU445I section 2.3.5 and SLASE59F table 6-9.
const PMMIFG_FLAGS: [(u16, u16); 5] = [
    (0x8000, 0x08), // PMMLPM5IFG, an LPMx.5 wake-up
    (0x2000, 0x0E), // SVSHIFG, an SVSH event
    (0x0400, source::PMMSWPOR),
    (0x0200, source::RST),
    (0x0100, source::PMMSWBOR),
];

/// The bits of PM5CTL0. SLAU445I section 2.3.6.
mod pm5ctl0 {
    pub const LOCKLPM5: u16 = 0x0001;
    pub const LPM5SW: u16 = 0x0010;
    pub const LPM5SM: u16 = 0x0020;
}

/// The low-power modes' bits of SR, as [`microsim_core::chip::Request::Sleep`]
/// numbers them: SR's bits from CPUOFF. SLAU445I section 1.4.
mod mode {
    pub const CPUOFF: u32 = 0x1;
    pub const SCG0: u32 = 0x4;
    pub const SCG1: u32 = 0x8;
}

/// The power management module.
#[derive(Clone, Debug)]
pub struct Pmm {
    base: u32,
    /// The correct password was written.
    unlocked: bool,
    /// PMMCTL0's SVSHE and PMMREGOFF.
    pmmctl0: u16,
    pm5ctl0: u16,
    /// The PUC that the module asked for, by its cause, which it adds to
    /// SYSRSTIV's flags as it resets.
    requested: Option<u16>,
    /// The driver of LOCKLPM5's net.
    lock: DriverId,
}

impl Pmm {
    /// The PMM at `base`, which drives LOCKLPM5's net with `lock`.
    pub fn new(base: u32, lock: DriverId) -> Pmm {
        Pmm {
            base,
            unlocked: false,
            pmmctl0: pmmctl0::SVSHE,
            pm5ctl0: pm5ctl0::LPM5SW | pm5ctl0::LOCKLPM5,
            requested: None,
            lock,
        }
    }

    /// Drive LOCKLPM5's net as PM5CTL0 has it.
    fn drive_lock(&self, cx: &mut BusCx) {
        let locked = self.pm5ctl0 & pm5ctl0::LOCKLPM5 != 0;
        cx.drive(self.lock, if locked { Drive::High } else { Drive::Low });
    }

    /// Reset the chip with a PUC for a password violation.
    fn violation(&mut self, cx: &mut BusCx) {
        self.requested = Some(source::PMMPW);
        cx.hold_in_reset(Reset::Software);
    }

    /// Write `low` to PMMCTL0's low byte, which the password allows.
    fn write_control(&mut self, low: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if low & pmmctl0::RESERVED != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a 1 written to bit 7 of PMMCTL0, which \"Must be written with 0\"",
            });
        }
        self.pmmctl0 = low & (pmmctl0::SVSHE | pmmctl0::PMMREGOFF);
        if low & pmmctl0::PMMSWBOR != 0 {
            cx.hold_in_reset(Reset::SoftwareBrownout);
        } else if low & pmmctl0::PMMSWPOR != 0 {
            cx.hold_in_reset(Reset::SoftwarePowerOn);
        }
        Ok(())
    }

    /// Write `value` to PMMIFG, with the password.
    fn write_flags(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let resets = &mut cx.shared_mut::<Shared>().resets;
        for (bit, source) in PMMIFG_FLAGS {
            match (value & bit != 0, *resets & flag(source) != 0) {
                (false, _) => *resets &= !flag(source),
                (true, true) => {}
                (true, false) => {
                    return Err(PeripheralFault::Undefined { what: "a flag set in PMMIFG" });
                }
            }
        }
        Ok(())
    }
}

impl MemoryMapped for Pmm {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        let value = match offset & !1 {
            PMMCTL0 => pmmctl0::READ_PASSWORD | self.pmmctl0,
            PMMCTL1 => PMMCTL1_VALUE,
            // PMMCTL2 has no model.
            PMMIFG => {
                let resets = cx.shared::<Shared>().resets;
                let set = PMMIFG_FLAGS.iter().filter(|&&(_, source)| resets & flag(source) != 0);
                set.fold(0, |value, &(bit, _)| value | bit)
            }
            PM5CTL0 => self.pm5ctl0,
            _ => return Err(PeripheralFault::NoModel { register: None, offset }),
        };
        Ok(read_lane(value, offset, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        let register = offset & !1;
        if register == PMMCTL0 {
            let (high, low) = match (size, offset & 1) {
                (Size::Byte, 1) => (Some(value as u8), None),
                (Size::Byte, _) => (None, Some(value as u16)),
                _ => (Some((value >> 8) as u8), Some(value as u16 & 0xFF)),
            };
            match (high, low) {
                (Some(pmmctl0::PASSWORD), _) => self.unlocked = true,
                (Some(_), None) => self.unlocked = false,
                (Some(_), Some(_)) => {
                    self.violation(cx);
                    return Ok(());
                }
                (None, _) => {}
            }
            return match low {
                Some(_) if !self.unlocked => {
                    self.violation(cx);
                    Ok(())
                }
                Some(low) => self.write_control(low, cx),
                None => Ok(()),
            };
        }
        if register == PM5CTL0 {
            let new = write_lane(self.pm5ctl0, offset, size, value);
            if new & pm5ctl0::LPM5SM != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "LPM5SM in PM5CTL0, the LPM3.5 switch's manual mode",
                });
            }
            // LPM5SW only reports the switch in the automatic mode.
            self.pm5ctl0 = new & pm5ctl0::LOCKLPM5 | self.pm5ctl0 & pm5ctl0::LPM5SW;
            self.drive_lock(cx);
            return Ok(());
        }
        if !self.unlocked {
            self.violation(cx);
            return Ok(());
        }
        match register {
            // "PMMCTL1 can be written as word only", SLAU445I table 2-1.
            PMMCTL1 if size == Size::Byte => {
                Err(PeripheralFault::Undefined { what: "a byte written to PMMCTL1" })
            }
            PMMCTL1 => Ok(()),
            PMMIFG => {
                let resets = cx.shared::<Shared>().resets;
                let old = PMMIFG_FLAGS.iter().filter(|&&(_, source)| resets & flag(source) != 0);
                let old = old.fold(0, |value, &(bit, _)| value | bit);
                self.write_flags(write_lane(old, offset, size, value), cx)
            }
            _ => Err(PeripheralFault::NoModel { register: None, offset }),
        }
    }
}

impl Peripheral for Pmm {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// LPM3 and LPM4 with PMMREGOFF set are LPM3.5 and LPM4.5. SLAU445I
    /// section 2.3.1.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<(), PeripheralFault> {
        let lpm3 = mode::CPUOFF | mode::SCG0 | mode::SCG1;
        if mode.is_some_and(|mode| mode & lpm3 == lpm3) && self.pmmctl0 & pmmctl0::PMMREGOFF != 0 {
            return Err(PeripheralFault::Unmodelled { what: "LPM3.5 and LPM4.5" });
        }
        Ok(())
    }

    /// PMMCTL0's SVSHE and PMMREGOFF, and PM5CTL0's bits, are `-[0]` or `-[1]`:
    /// a BOR resets them. SLAU445I figures 2-4 and 2-9.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let initial = Pmm::new(self.base, self.lock);
        if depth(cause)? >= Depth::Bor {
            (self.pmmctl0, self.pm5ctl0) = (initial.pmmctl0, initial.pm5ctl0);
        }
        self.unlocked = false;
        let shared = cx.shared_mut::<Shared>();
        if let Some(source) = self.requested.take()
            && cause == Reset::Software
        {
            shared.resets |= flag(source);
        }
        self.drive_lock(cx);
        Ok(())
    }
}
