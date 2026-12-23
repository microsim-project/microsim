//! The special function registers SFRIE1, SFRIFG1 and SFRRPCR. SLAU445I
//! section 1.14.
//!
//! Each bit belongs to a module, whose model gives it its meaning: WDTIE to
//! the watchdog, OFIFG to the clock system, NMIIFG and SFRRPCR's bits to the
//! RST/NMI pin, whose reset logic has SFRRPCR (see [`crate::fr2xx::reset`]),
//! VMAIFG to vacant memory (see [`crate::fr2xx::vacant`]), and JMBINIFG and
//! JMBOUTIFG to the JTAG mailbox (see [`crate::fr2xx::sys`]). The registers
//! are what the peripherals share, see
//! [`Shared::sfr`](super::sys::Shared::sfr).
//!
//! WDTIFG with WDTIE set requests the watchdog's interval timer interrupt
//! while the watchdog is in interval timer mode, and entering its handler
//! clears WDTIFG, SLAU445I section 12.2.4. See [`crate::fr2xx::wdt`].
//!
//! OFIFG with OFIE set requests the user NMI, the clock system's oscillator
//! fault interrupt. Entering its handler clears neither: "the OFIE is not
//! reset automatically as it is in previous MSP430 families", and "The OFIFG
//! flag must be cleared by software", SLAU445I section 3.2.13. The clock
//! system sets OFIFG while a fault flag is set, see [`crate::fr2xx::cs`], and
//! reading SYSUNIV clears it, see [`crate::fr2xx::sys`].
//!
//! NMIIFG with NMIIE set requests the user NMI too, and entering its handler
//! clears neither. The pin's edge sets NMIIFG in its NMI function, and
//! reading SYSUNIV clears it, which gives it ahead of OFIFG.
//!
//! VMAIFG with VMAIE set, JMBINIFG with JMBINIE and JMBOUTIFG with JMBOUTIE
//! request the system NMI, SLAU445I sections 1.9.2 and 1.10.4, and entering
//! its handler clears none of them. Reading SYSSNIV clears the flag it
//! gives. The mailbox's flags are set by a debugger, which has no model: a
//! write that sets JMBINIFG or JMBOUTIFG faults, as nothing says how the
//! mailbox goes on from there. JMBOUTIFG is set after a POR.
//!
//! A bit that "Always reads as 0" ignores what is written to it, and so does
//! bit 5 of SFRIE1, which table 1-9 has as "RW" and "Reserved".
//!
//! A PUC resets the bits that SLAU445I marks `-0` or `-1`, and only a POR or
//! a BOR those marked `-(0)` or `-(1)`: SFRIFG1's JMBOUTIFG, JMBINIFG and
//! OFIFG. The values after power-on are the description's.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_desc::Chip;

use super::sys::{Depth, Shared, depth};
use super::{read_lane, write_lane};

/// SFRIFG1's index among the SFRs.
pub const IFG1: usize = 1;

/// The bits of SFRIFG1. SLAU445I section 1.14.2.
pub mod ifg1 {
    pub const WDTIFG: u16 = 0x0001;
    pub const OFIFG: u16 = 0x0002;
    pub const VMAIFG: u16 = 0x0008;
    pub const NMIIFG: u16 = 0x0010;
    pub const JMBINIFG: u16 = 0x0040;
    pub const JMBOUTIFG: u16 = 0x0080;
}

/// SFRRPCR's index among the SFRs.
pub const RPCR: usize = 2;

/// The bits of SFRRPCR. SLAU445I section 1.14.3.
pub mod rpcr {
    pub const SYSNMI: u16 = 0x0001;
    pub const SYSNMIIES: u16 = 0x0002;
    pub const SYSRSTUP: u16 = 0x0004;
    pub const SYSRSTRE: u16 = 0x0008;
    /// The bits that the chip has.
    pub const BITS: u16 = 0x001F;
}

/// The bits of SFRIE1 and SFRIFG1, by register, that the chip has. SLAU445I
/// figures 1-18 and 1-19.
const BITS: [u16; 2] = [0x00DB, 0x00DB];

/// SFRIE1's index among the SFRs.
pub const IE1: usize = 0;

/// The bits of SFRIE1. SLAU445I section 1.14.1.
pub mod ie1 {
    pub const WDTIE: u16 = 0x0001;
    pub const OFIE: u16 = 0x0002;
    pub const VMAIE: u16 = 0x0008;
    pub const NMIIE: u16 = 0x0010;
    pub const JMBINIE: u16 = 0x0040;
    pub const JMBOUTIE: u16 = 0x0080;
}

/// The bits that only a POR resets, by register. SLAU445I figure 1-19.
const POR_ONLY: [u16; 3] = [0, 0x00C2, 0];

/// The SFRs.
#[derive(Clone, Debug)]
pub struct Sfr {
    base: u32,
    /// The registers as the SFRs last saw them, for a PUC to keep the bits
    /// that only a POR resets.
    seen: [u16; 3],
    /// The vector of the watchdog's interval timer interrupt.
    interval: Option<u32>,
    /// The vector of the clock system's oscillator fault interrupt.
    oscillator_fault: Option<u32>,
    /// The vector of the user NMI, which the RST/NMI pin requests.
    user_nmi: Option<u32>,
    /// The vector of the system NMI, which vacant memory and the JTAG
    /// mailbox request.
    system_nmi: Option<u32>,
    /// The interrupts the flags request.
    lines: u64,
}

impl Sfr {
    /// The SFRs of `device` at `base`, as `shared` has them after power-on.
    pub fn new(device: &Chip, base: u32, shared: &Shared) -> Result<Sfr, String> {
        let vector = |kind: &str, name: &str| {
            let Some(peripheral) = device.peripherals.iter().find(|p| p.kind == kind) else {
                return Ok(None);
            };
            match peripheral.interrupts.iter().find(|i| i.name == name) {
                Some(interrupt) => Ok(Some(interrupt.number)),
                None => Err(format!("its {} has no interrupt {name}", peripheral.name)),
            }
        };
        let interval = vector("wdt_a", "interval")?;
        let oscillator_fault = vector("cs", "oscillator_fault")?;
        let user_nmi = vector("sys", "user_nmi")?;
        let system_nmi = vector("sys", "system_nmi")?;
        let seen = shared.sfr;
        Ok(Sfr { base, seen, interval, oscillator_fault, user_nmi, system_nmi, lines: 0 })
    }

    /// The index of the register at `addr` among the SFRs. SFRRPCR is the
    /// reset logic's.
    fn register(&self, addr: u32) -> Result<usize, PeripheralFault> {
        let offset = addr - self.base;
        match offset / 2 {
            index @ 0..2 => Ok(index as usize),
            _ => Err(PeripheralFault::NoModel { register: None, offset }),
        }
    }
}

impl MemoryMapped for Sfr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = self.register(addr)?;
        Ok(read_lane(cx.shared::<Shared>().sfr[register], addr - self.base, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = self.register(addr)?;
        let old = cx.shared::<Shared>().sfr[register];
        let new = write_lane(old, addr - self.base, size, value) & BITS[register];
        let mailbox = ifg1::JMBINIFG | ifg1::JMBOUTIFG;
        if register == IFG1 && !old & new & mailbox != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "JMBINIFG or JMBOUTIFG set by firmware, as the JTAG mailbox has no \
                       debugger",
            });
        }
        cx.shared_mut::<Shared>().sfr[register] = new;
        Ok(())
    }
}

impl Peripheral for Sfr {
    /// Take the registers as they are now, and the interrupts they request.
    fn poll(&mut self, cx: &mut BusCx) {
        let shared = cx.shared::<Shared>();
        self.seen = shared.sfr;
        let wdt = shared.wdt_interval
            && shared.sfr[IE1] & ie1::WDTIE != 0
            && shared.sfr[IFG1] & ifg1::WDTIFG != 0;
        let pending = shared.sfr[IE1] & shared.sfr[IFG1];
        let oscillator = pending & ifg1::OFIFG != 0;
        let pin = pending & ifg1::NMIIFG != 0;
        let system = pending & (ifg1::VMAIFG | ifg1::JMBINIFG | ifg1::JMBOUTIFG) != 0;
        let line = |vector: Option<u32>, on| vector.filter(|_| on).map_or(0, |vector| 1 << vector);
        self.lines = line(self.interval, wdt)
            | line(self.oscillator_fault, oscillator)
            | line(self.user_nmi, pin)
            | line(self.system_nmi, system);
    }

    fn interrupts(&self, _: u64) -> u64 {
        self.lines
    }

    /// Entering the interval timer interrupt's handler clears WDTIFG.
    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) {
        if self.interval == Some(vector) {
            cx.shared_mut::<Shared>().sfr[IFG1] &= !ifg1::WDTIFG;
        }
    }

    /// The chip has put the SFRs back to their power-on values. A PUC
    /// keeps the bits that only a POR resets.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if depth(cause)? == Depth::Puc {
            let sfr = &mut cx.shared_mut::<Shared>().sfr;
            for (register, value) in sfr.iter_mut().enumerate() {
                *value = *value & !POR_ONLY[register] | self.seen[register] & POR_ONLY[register];
            }
        }
        self.seen = cx.shared::<Shared>().sfr;
        Ok(())
    }
}
