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
//! # LPM3.5 and LPM4.5
//!
//! LPM4's bits in SR with PMMREGOFF set enter LPM3.5 or LPM4.5, SLAU445I
//! table 1-2. "The device enters LPM3.5 if any module that is connected to
//! the RTC LDO is enabled ... LPM4.5 if none", section 1.4.3.1: on the
//! MSP430FR2433 that is the RTC, which is enabled while RTCSS selects a clock.
//! The chip is held in reset as it enters the mode, [`Reset::Standby`] for
//! LPM3.5 and [`Reset::Shutdown`] for LPM4.5, which is a BOR (see
//! [`crate::fr2xx::sys::depth`]): "The register content of all modules and
//! the CPU is lost", and so is the RAM. A BOR sets LOCKLPM5, so the ports
//! hold their pins as they were (see [`crate::port`]), and the RTC goes on
//! counting in LPM3.5 (see [`crate::fr2xx::rtc`]), as does the backup memory
//! keep what it holds (see [`crate::fr2xx::bakmem`]).
//!
//! An edge at a pin of P1 or P2 that its PxIE and PxIES armed, the RTC's
//! interrupt in LPM3.5, or RST/NMI low wakes the chip, section 1.4.3.2. The
//! wake-up is a BOR, which sets PMMLPM5IFG, SYSRSTIV's 08h, and the reset
//! logic lets the chip go after tWAKE-UP LPM3.5 or tWAKE-UP LPM4.5 (see
//! [`crate::fr2xx::reset`]). RST/NMI resets the chip as it does otherwise.
//!
//! What the documents leave open faults: LPM3's bits with PMMREGOFF set,
//! which table 1-2 gives no mode, and LPM4's with the watchdog in watchdog
//! mode, as then "the device does not enter LPMx.5", section 1.4.3.1, without
//! saying what it does instead (see [`crate::fr2xx::wdt`]).
//!
//! # The shared reference and the temperature sensor
//!
//! PMMCTL2's INTREFEN switches on the internal 1.5-V reference, which the ADC
//! converts against and as its channel 13, and TSENSOREN the temperature
//! sensor, its channel 12 (section 2.2.8 and 2.2.9, SLASE59F section 6.10.1):
//! see [`crate::fr2xx::adc`]. The reference settles within 30 µs, SLAU445I
//! section 21.2.3.1, the parameter tSETTLE(REF) of the chip's description, of
//! which the chip has a value of its own. REFGENACT and REFBGACT are set while
//! INTREFEN is, and REFGENRDY and REFBGRDY once the reference has settled.
//! BGMODE reads as 0, the static mode, as the CPU reads it only in active
//! mode. The bits are `-(0)`, reset by a POR, but for REFGEN and REFBGEN,
//! figure 2-6.
//!
//! EXTREFEN puts the buffered 1.2-V reference on P1.4/A4/VREF+, which "only
//! works when the ADC is selected as the function on this pin" and drives up to
//! 1 mA (section 2.2.8, SLASE59F section 6.10.1). The ADC drives the pin, as it
//! has A4's analog enable: see [`crate::fr2xx::adc`]. The module drives a net
//! of its own, `PMM.EXTREFEN`, high while the bit is set. SLAU445I does not say
//! whether EXTREFEN turns the reference on by itself: without INTREFEN it
//! faults.
// TODO: measure on an MSP430FR2433 what PMMCTL2's status bits read. Table 2-4
// note 1 says that REFGENRDY and REFBGRDY "might change to logic 1 shortly
// after reset", and that PMMCTL2 "often reads as 0x3200", without INTREFEN.
// The model has them 0 until INTREFEN is set and the reference has settled,
// which firmware that waits for them works with either way, and has the
// bandgap's bits follow the generator's.
//!
//! # Not modelled
//!
//! A fault: REFGEN and REFBGEN, the triggers that table 2-4 does not say the
//! effect of, and a REFVSEL other than 00b, 1.5 V, which only "enhanced shared
//! reference systems" have, or which is reserved. The LPM3.5 switch's manual
//! mode, LPM5SM in PM5CTL0, has no model either. The supply voltage supervisor
//! is not modelled: the chip's supply does not drop below its level.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId};

use super::sys::{Depth, Lpmx5, Reference, Shared, depth, flag, source};
use super::{lane_read, lane_write, rtc};

/// The offsets of the registers.
const PMMCTL0: u32 = 0x00;
const PMMCTL1: u32 = 0x02;
const PMMCTL2: u32 = 0x04;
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

/// The bits of PMMCTL2. SLAU445I section 2.3.3, table 2-4.
pub mod pmmctl2 {
    pub const REFBGRDY: u16 = 0x2000;
    pub const REFGENRDY: u16 = 0x1000;
    pub const REFBGACT: u16 = 0x0200;
    pub const REFGENACT: u16 = 0x0100;
    pub const REFBGEN: u16 = 0x0080;
    pub const REFGEN: u16 = 0x0040;
    pub const REFVSEL: u16 = 0x0030;
    pub const TSENSOREN: u16 = 0x0008;
    pub const EXTREFEN: u16 = 0x0002;
    pub const INTREFEN: u16 = 0x0001;
}

/// PMMCTL1, which "Always reads as 9600h". SLAU445I section 2.3.2.
const PMMCTL1_VALUE: u16 = 0x9600;

/// The bits of PMMIFG with the causes of resets they are the flags of.
/// SLAU445I section 2.3.5 and SLASE59F table 6-9.
const PMMIFG_FLAGS: [(u16, u16); 5] = [
    (0x8000, source::LPMX5), // PMMLPM5IFG
    (0x2000, 0x0E),          // SVSHIFG, an SVSH event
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
    /// The driver of `PMM.EXTREFEN`'s net.
    extref: DriverId,
    /// LPM3.5 or LPM4.5, which the chip enters as it resets.
    entering: Option<Lpmx5>,
    /// What PMMCTL2 enables.
    reference: Reference,
    /// This chip's tSETTLE(REF).
    settle: Time,
}

impl Pmm {
    /// The PMM at `base`, which drives LOCKLPM5's net with `lock` and
    /// `PMM.EXTREFEN`'s with `extref`, of a chip whose reference settles in
    /// `settle`.
    pub fn new(base: u32, (lock, extref): (DriverId, DriverId), settle: Time) -> Pmm {
        Pmm {
            base,
            unlocked: false,
            pmmctl0: pmmctl0::SVSHE,
            pm5ctl0: pm5ctl0::LPM5SW | pm5ctl0::LOCKLPM5,
            requested: None,
            lock,
            extref,
            entering: None,
            reference: Reference::default(),
            settle,
        }
    }

    /// PMMCTL2, with its status bits at `now`.
    fn pmmctl2(&self, now: Time) -> u16 {
        let Reference { since, sensor, external } = self.reference;
        let mut value = if sensor { pmmctl2::TSENSOREN } else { 0 };
        if external {
            value |= pmmctl2::EXTREFEN;
        }
        if let Some(since) = since {
            value |= pmmctl2::INTREFEN | pmmctl2::REFGENACT | pmmctl2::REFBGACT;
            if now >= since + self.settle {
                value |= pmmctl2::REFGENRDY | pmmctl2::REFBGRDY;
            }
        }
        value
    }

    /// Write `value` to PMMCTL2's low byte, with the password.
    fn reference_write(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & (pmmctl2::REFGEN | pmmctl2::REFBGEN) != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "PMMCTL2's REFGEN and REFBGEN, whose effect SLAU445I table 2-4 does not say",
            });
        }
        if value & pmmctl2::REFVSEL != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a REFVSEL other than 00b, which the MSP430FR2433's basic shared reference \
                       does not have",
            });
        }
        let on = value & pmmctl2::INTREFEN != 0;
        let external = value & pmmctl2::EXTREFEN != 0;
        if external && !on {
            return Err(PeripheralFault::Undefined {
                what: "PMMCTL2's EXTREFEN without INTREFEN, which SLAU445I section 2.2.8 does \
                       not say turns the reference on",
            });
        }
        let since = self.reference.since.filter(|_| on).or(on.then(|| cx.time()));
        let sensor = value & pmmctl2::TSENSOREN != 0;
        self.reference = Reference { since, sensor, external };
        cx.shared_mut::<Shared>().reference = self.reference;
        self.extref_drive(cx);
        Ok(())
    }

    /// Drive `PMM.EXTREFEN`'s net as PMMCTL2's EXTREFEN has it.
    fn extref_drive(&self, cx: &mut BusCx) {
        cx.drive(self.extref, if self.reference.external { Drive::High } else { Drive::Low });
    }

    /// Drive LOCKLPM5's net as PM5CTL0 has it.
    fn lock_drive(&self, cx: &mut BusCx) {
        let locked = self.pm5ctl0 & pm5ctl0::LOCKLPM5 != 0;
        cx.drive(self.lock, if locked { Drive::High } else { Drive::Low });
    }

    /// Reset the chip with a PUC for a password violation.
    fn violation(&mut self, cx: &mut BusCx) {
        self.requested = Some(source::PMMPW);
        cx.hold_in_reset(Reset::Software);
    }

    /// Write `low` to PMMCTL0's low byte, which the password allows.
    fn control_write(&mut self, low: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if low & pmmctl0::RESERVED != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a 1 written to bit 7 of PMMCTL0, which \"Must be written with 0\"",
            });
        }
        self.pmmctl0 = low & (pmmctl0::SVSHE | pmmctl0::PMMREGOFF);
        cx.shared_mut::<Shared>().regulator_off = self.pmmctl0 & pmmctl0::PMMREGOFF != 0;
        if low & pmmctl0::PMMSWBOR != 0 {
            cx.hold_in_reset(Reset::SoftwareBrownout);
        } else if low & pmmctl0::PMMSWPOR != 0 {
            cx.hold_in_reset(Reset::SoftwarePowerOn);
        }
        Ok(())
    }

    /// Write `value` to PMMIFG, with the password.
    fn flags_write(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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
            PMMCTL2 => self.pmmctl2(cx.time()),
            PMMIFG => {
                let resets = cx.shared::<Shared>().resets;
                let set = PMMIFG_FLAGS.iter().filter(|&&(_, source)| resets & flag(source) != 0);
                set.fold(0, |value, &(bit, _)| value | bit)
            }
            PM5CTL0 => self.pm5ctl0,
            _ => return Err(PeripheralFault::NoModel { register: None, offset }),
        };
        Ok(lane_read(value, offset, size))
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
                Some(low) => self.control_write(low, cx),
                None => Ok(()),
            };
        }
        if register == PM5CTL0 {
            let new = lane_write(self.pm5ctl0, offset, size, value);
            if new & pm5ctl0::LPM5SM != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "LPM5SM in PM5CTL0, the LPM3.5 switch's manual mode",
                });
            }
            // LPM5SW only reports the switch in the automatic mode.
            self.pm5ctl0 = new & pm5ctl0::LOCKLPM5 | self.pm5ctl0 & pm5ctl0::LPM5SW;
            self.lock_drive(cx);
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
            // The upper byte is read-only.
            PMMCTL2 if size == Size::Byte && offset & 1 == 1 => Ok(()),
            PMMCTL2 => self.reference_write(value as u16 & 0xFF, cx),
            PMMIFG => {
                let resets = cx.shared::<Shared>().resets;
                let old = PMMIFG_FLAGS.iter().filter(|&&(_, source)| resets & flag(source) != 0);
                let old = old.fold(0, |value, &(bit, _)| value | bit);
                self.flags_write(lane_write(old, offset, size, value), cx)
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

    /// LPM4 with PMMREGOFF set is LPM3.5 while the RTC counts, and LPM4.5
    /// otherwise, which the chip enters as it resets. SLAU445I table 1-2 and
    /// section 1.4.3.1.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(mode) = mode else { return Ok(()) };
        let shared = cx.shared::<Shared>();
        if shared.enters_lpmx5(mode) {
            let rtc = shared.clocks.counted_by(rtc::WHO).is_some();
            let svs = self.pmmctl0 & pmmctl0::SVSHE != 0;
            self.entering = Some(Lpmx5 { rtc, svs, woken: None });
            cx.hold_in_reset(if rtc { Reset::Standby } else { Reset::Shutdown });
            return Ok(());
        }
        let lpm3 = mode::CPUOFF | mode::SCG0 | mode::SCG1;
        if mode & lpm3 == lpm3 && shared.regulator_off {
            return Err(PeripheralFault::Undefined {
                what: "LPM3 with PMMREGOFF set, which SLAU445I table 1-2 gives no mode",
            });
        }
        Ok(())
    }

    /// PMMCTL0's SVSHE and PMMREGOFF, and PM5CTL0's bits, are `-[0]` or `-[1]`:
    /// a BOR resets them. SLAU445I figures 2-4 and 2-9.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let initial = Pmm::new(self.base, (self.lock, self.extref), self.settle);
        let depth = depth(cause)?;
        if depth >= Depth::Bor {
            (self.pmmctl0, self.pm5ctl0) = (initial.pmmctl0, initial.pm5ctl0);
        }
        if depth >= Depth::Por {
            self.reference = initial.reference;
        }
        self.unlocked = false;
        let shared = cx.shared_mut::<Shared>();
        shared.regulator_off = self.pmmctl0 & pmmctl0::PMMREGOFF != 0;
        shared.reference = self.reference;
        let entering = self.entering.take();
        if matches!(cause, Reset::Standby | Reset::Shutdown) {
            shared.lpmx5 = entering;
        }
        if let Some(source) = self.requested.take()
            && cause == Reset::Software
        {
            shared.resets |= flag(source);
        }
        self.lock_drive(cx);
        self.extref_drive(cx);
        Ok(())
    }
}
