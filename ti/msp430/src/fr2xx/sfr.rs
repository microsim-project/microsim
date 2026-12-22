//! The special function registers SFRIE1, SFRIFG1 and SFRRPCR. SLAU445I
//! section 1.14.
//!
//! Each bit belongs to a module, whose model gives it its meaning: WDTIE to
//! the watchdog, OFIFG to the clock system, SFRRPCR's bits to the RST/NMI
//! pin. The registers are what the peripherals share, see
//! [`Shared::sfr`](super::sys::Shared::sfr). None of their owners has a model
//! yet, so a write that changes a bit faults, naming the bit and its owner.
//! A bit that "Always reads as 0" ignores what is written to it, and so does
//! bit 5 of SFRIE1, which table 1-9 has as "RW" and "Reserved".
//!
//! A PUC resets the bits that SLAU445I marks `-0` or `-1`, and only a POR or
//! a BOR those marked `-(0)` or `-(1)`: SFRIFG1's JMBOUTIFG, JMBINIFG and
//! OFIFG. The values after power-on are the description's.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::sys::{Depth, Shared, depth};
use super::{read_lane, write_lane};

/// SFRIFG1's index among the SFRs.
pub const IFG1: usize = 1;

/// The bits of SFRIFG1. SLAU445I section 1.14.2.
pub mod ifg1 {
    pub const WDTIFG: u16 = 0x0001;
    pub const OFIFG: u16 = 0x0002;
}

/// The bits of SFRIE1, SFRIFG1 and SFRRPCR, by register, that the chip
/// has. SLAU445I figures 1-18 to 1-20.
const BITS: [u16; 3] = [0x00DB, 0x00DB, 0x001F];

/// The bits that only a POR resets, by register. SLAU445I figure 1-19.
const POR_ONLY: [u16; 3] = [0, 0x00C2, 0];

/// Each bit, by register, with what a write that changes it faults with.
const OWNERS: [[Option<&str>; 8]; 3] = [
    [
        Some("WDTIE in SFRIE1, the watchdog's"),
        Some("OFIE in SFRIE1, the clock system's"),
        None,
        Some("VMAIE in SFRIE1, the vacant memory access interrupt's"),
        Some("NMIIE in SFRIE1, the RST/NMI pin's"),
        None,
        Some("JMBINIE in SFRIE1, the JTAG mailbox's"),
        Some("JMBOUTIE in SFRIE1, the JTAG mailbox's"),
    ],
    [
        Some("WDTIFG in SFRIFG1, the watchdog's"),
        Some("OFIFG in SFRIFG1, the clock system's"),
        None,
        Some("VMAIFG in SFRIFG1, the vacant memory access interrupt's"),
        Some("NMIIFG in SFRIFG1, the RST/NMI pin's"),
        None,
        Some("JMBINIFG in SFRIFG1, the JTAG mailbox's"),
        Some("JMBOUTIFG in SFRIFG1, the JTAG mailbox's"),
    ],
    [
        Some("SYSNMI in SFRRPCR, the RST/NMI pin's function"),
        Some("SYSNMIIES in SFRRPCR, the RST/NMI pin's NMI edge"),
        Some("SYSRSTUP in SFRRPCR, the RST/NMI pin's pull"),
        Some("SYSRSTRE in SFRRPCR, the RST/NMI pin's resistor"),
        Some("SYSFLTE in SFRRPCR, the RST/NMI pin's filter"),
        None,
        None,
        None,
    ],
];

/// The SFRs.
#[derive(Clone, Debug)]
pub struct Sfr {
    base: u32,
    /// The registers as the SFRs last saw them, for a PUC to keep the bits
    /// that only a POR resets.
    seen: [u16; 3],
}

impl Sfr {
    /// The SFRs at `base`, as `shared` has them after power-on.
    pub fn new(base: u32, shared: &Shared) -> Sfr {
        Sfr { base, seen: shared.sfr }
    }

    /// The index of the register at `addr` among the SFRs.
    fn register(&self, addr: u32) -> Result<usize, PeripheralFault> {
        let offset = addr - self.base;
        match offset / 2 {
            index @ 0..3 => Ok(index as usize),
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
        let changed = old ^ new;
        if changed != 0 {
            let bit = changed.trailing_zeros() as usize;
            let what = OWNERS[register][bit].expect("a bit the chip has");
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }
}

impl Peripheral for Sfr {
    fn poll(&mut self, cx: &mut BusCx) {
        self.seen = cx.shared::<Shared>().sfr;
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
