//! The Memory Protection Unit, PMSAv8: its registers (DDI 0553B.z sections
//! D1.2.168 to D1.2.176), and what they permit at an address (sections B10.1
//! and E2.1.306, MPUCheck()).
//!
//! A write to a register takes effect with the next access. The architecture
//! guarantees that only after a DSB and an ISB, so firmware that forgets them
//! is not found out.
//!
//! What it calls UNPREDICTABLE is a fault once an access hits it: a region with
//! a reserved shareability, or with a reserved encoding of its attributes.
//! 100230 0004-00 section C.10 has what the Cortex-M33 makes of them.

use std::ops::RangeInclusive;

use microsim_core::ComponentFault;

use super::cpu::cpuid::CORTEX_M33_R1P0;

pub(super) mod reg {
    pub const TYPE: u32 = 0xD90;
    pub const CTRL: u32 = 0xD94;
    pub const RNR: u32 = 0xD98;
    pub const RBAR: u32 = 0xD9C;
    /// MPU_RLAR_A3, the last of the aliases of MPU_RBAR and MPU_RLAR.
    pub const RLAR_A3: u32 = 0xDB8;
    pub const MAIR0: u32 = 0xDC0;
    pub const MAIR1: u32 = 0xDC4;
}

const ENABLE: u32 = 1 << 0;
const HFNMIENA: u32 = 1 << 1;
const PRIVDEFENA: u32 = 1 << 2;
/// MPU_RBAR.XN.
const XN: u32 = 1 << 0;
/// MPU_RLAR.EN.
const EN: u32 = 1 << 0;
/// The lowest bits of an address, which a region's base and limit leave out.
const OFFSET: u32 = 0x1F;
/// Bit 4 of MPU_RLAR, which is PXN from ARMv8.1-M on.
const RLAR_RES0: u32 = 1 << 4;

#[derive(Clone, Copy, Debug, Default)]
struct Region {
    rbar: u32,
    rlar: u32,
}

impl Region {
    fn addresses(&self) -> RangeInclusive<u32> {
        self.rbar & !OFFSET..=self.rlar | OFFSET
    }
}

/// What the MPU, or the system address map, says of an address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Found {
    /// The one region that the address is in.
    pub region: Option<u32>,
    pub read: bool,
    pub write: bool,
    /// Whether instructions may be fetched from it.
    pub execute: bool,
    /// Whether an access is refused whatever it does, as the address is in no
    /// region or in several.
    pub refused: bool,
    /// Device memory, and not Normal memory.
    pub device: bool,
    /// Normal memory shared with other bus masters.
    pub shareable: bool,
}

/// Whether `addr` is Device memory in the system address map, which is Execute
/// Never too: the Peripheral, Device and System regions (DDI 0553B.z section
/// B8.1).
pub(super) fn is_device(addr: u32) -> bool {
    matches!(addr >> 29, 2 | 5 | 6 | 7)
}

/// The system address map at `addr`, which permits all but to execute from
/// Device memory (sections E2.1.101 and E2.1.102).
fn system_map(addr: u32) -> Found {
    let device = is_device(addr);
    Found {
        region: None,
        read: true,
        write: true,
        execute: !device,
        refused: false,
        device,
        shareable: false,
    }
}

/// The MPU, of 0 to 16 regions.
#[derive(Clone, Debug)]
pub(super) struct Mpu {
    regions: Vec<Region>,
    ctrl: u32,
    rnr: u32,
    /// MPU_MAIR0 and MPU_MAIR1, once they are known.
    mair: [Option<u32>; 2],
    /// Bits \[31:4\] of MPU_RNR are hardwired to 0, as on the r1p0.
    rnr_narrow: bool,
}

/// The bits of MPU_RNR that the Cortex-M33 r1p0 can have, of its at most 16
/// regions.
const RNR_NARROW: u32 = 0xF;

impl Mpu {
    /// All but MPU_CTRL and MPU_RLAR.EN are UNKNOWN after reset (100230 0004-00
    /// table B3-2, and DDI 0553B.z section D1.2.173). They read as zero here. A
    /// region with attributes that were never written is a fault.
    ///
    /// On the r1p0 MPU_MAIR0 and MPU_MAIR1 are 0 (RP2350 datasheet
    /// f6dffdf503a8, tables 249 and 250). That chip's boot ROM relies on it.
    pub fn new(regions: u32, cpuid: u32) -> Mpu {
        let r1p0 = cpuid == CORTEX_M33_R1P0;
        Mpu {
            regions: vec![Region::default(); regions as usize],
            ctrl: 0,
            rnr: 0,
            mair: [r1p0.then_some(0); 2],
            rnr_narrow: r1p0,
        }
    }

    /// Whether the regions matter to an access: MPU_CTRL.ENABLE, and HFNMIENA
    /// if the execution priority asked for is `negative`.
    #[inline]
    pub fn is_on(&self, negative: impl FnOnce() -> bool) -> bool {
        self.ctrl & ENABLE != 0 && (self.ctrl & HFNMIENA != 0 || !negative())
    }

    /// What an access to `addr`, `privileged` or not, finds while
    /// [`Mpu::is_on`]. The private peripheral bus is always that of the system
    /// address map (section B10.1, R_VCTC). Fails with what the architecture
    /// calls UNPREDICTABLE.
    pub fn find(&self, addr: u32, privileged: bool) -> Result<Found, &'static str> {
        let map = system_map(addr);
        if addr >> 20 == 0xE00 {
            return Ok(map);
        }
        let mut hits = (0..)
            .zip(&self.regions)
            .filter(|(_, region)| region.rlar & EN != 0 && region.addresses().contains(&addr));
        let (number, region) = match (hits.next(), hits.next()) {
            (Some(hit), None) => hit,
            (None, _) if privileged && self.ctrl & PRIVDEFENA != 0 => return Ok(map),
            _ => {
                let nothing = Found { read: false, write: false, execute: false, ..map };
                return Ok(Found { refused: true, ..nothing });
            }
        };
        let (device, shareable) = self.attributes(region)?;
        // AP[2] is read-only, and AP[1] permits unprivileged code.
        let read = privileged || region.rbar & 0b01 << 1 != 0;
        Ok(Found {
            region: Some(number),
            read,
            write: read && region.rbar & 0b10 << 1 == 0,
            // "System space is always XN", and always Device memory (R_KDJG).
            execute: read && region.rbar & XN == 0 && addr >> 29 != 7,
            refused: false,
            device: device || addr >> 29 == 7,
            shareable,
        })
    }

    /// Whether `region` is Device memory, and whether it is shareable Normal
    /// memory (section E2.1.286, MAIRDecode()).
    fn attributes(&self, region: &Region) -> Result<(bool, bool), &'static str> {
        let index = region.rlar >> 1 & 7;
        let Some(mair) = self.mair[index as usize / 4] else {
            return Err("an MPU region with attributes from an MPU_MAIR that was never written");
        };
        let attributes = mair >> (8 * (index % 4)) & 0xFF;
        let shareability = region.rbar >> 3 & 3;
        match (attributes >> 4, attributes & 0xF) {
            (0, 0b0000 | 0b0100 | 0b1000 | 0b1100) => Ok((true, false)),
            (0, _) | (_, 0) => Err("an MPU region with a reserved encoding in MPU_MAIR"),
            _ if shareability == 0b01 => Err("an MPU region with the reserved MPU_RBAR.SH"),
            _ => Ok((false, shareability != 0)),
        }
    }

    /// The region that the register at `offset` accesses, and whether that is
    /// its MPU_RLAR.
    ///
    /// MPU_RBAR and MPU_RLAR are of the region in MPU_RNR, and their aliases
    /// n = 1 to 3 of region MPU_RNR\[7:2\]:n (sections D1.2.172 and D1.2.174).
    fn selected(&self, offset: u32) -> (usize, bool) {
        let index = (offset - reg::RBAR) / 4;
        let region = match index / 2 {
            0 => self.rnr,
            alias => self.rnr & !3 | alias,
        };
        (region as usize, !index.is_multiple_of(2))
    }

    /// Read the register at `offset`, one of [`reg`]. Without regions, they
    /// all read as zero.
    pub fn read(&self, offset: u32) -> u32 {
        if self.regions.is_empty() {
            return 0;
        }
        match offset {
            // DREGION. SEPARATE "reads as zero" (section D1.2.176).
            reg::TYPE => (self.regions.len() as u32) << 8,
            reg::CTRL => self.ctrl,
            reg::RNR => self.rnr,
            reg::MAIR0 => self.mair[0].unwrap_or(0),
            reg::MAIR1 => self.mair[1].unwrap_or(0),
            _ => match self.selected(offset) {
                (region, false) => self.regions[region].rbar,
                (region, true) => self.regions[region].rlar,
            },
        }
    }

    /// Write the register at `offset`, one of [`reg`], by the instruction at
    /// `pc`. Without regions, all ignore writes.
    pub fn write(&mut self, offset: u32, value: u32, pc: u32) -> Result<(), ComponentFault> {
        let unmodelled = |what| Err(ComponentFault::Unmodelled { what });
        let unpredictable = |what| Err(ComponentFault::Unpredictable { pc, what });
        if self.regions.is_empty() {
            return Ok(());
        }
        match offset {
            reg::TYPE => {}
            reg::CTRL if value & !(ENABLE | HFNMIENA | PRIVDEFENA) != 0 => {
                return unmodelled("MPU_CTRL's reserved bits");
            }
            // "If HFNMIENA is set to 1 when ENABLE is set to 0, behavior is
            // UNPREDICTABLE" (section D1.2.168).
            reg::CTRL if value & (ENABLE | HFNMIENA) == HFNMIENA => {
                return unpredictable("MPU_CTRL.HFNMIENA with the MPU disabled");
            }
            reg::CTRL => self.ctrl = value,
            // An unimplemented region is CONSTRAINED UNPREDICTABLE. The boot
            // ROM of the RP2350, on an r1p0, writes 0x02CE0700 and 0xF0, and
            // works only if they read as 0.
            reg::RNR if self.rnr_narrow && ((value & RNR_NARROW) as usize) < self.regions.len() => {
                self.rnr = value & RNR_NARROW;
            }
            reg::RNR if value > 0xFF => return unmodelled("MPU_RNR's reserved bits"),
            reg::RNR if value as usize >= self.regions.len() => {
                return unpredictable("an MPU region number past the MPU's regions");
            }
            reg::RNR => self.rnr = value,
            reg::MAIR0 => self.mair[0] = Some(value),
            reg::MAIR1 => self.mair[1] = Some(value),
            _ => match self.selected(offset) {
                (region, false) => self.regions[region].rbar = value,
                // A bit that is RES0 may keep what is written (the Glossary,
                // RES0). This is "hardwired to 0": the boot ROM of the RP2350
                // writes it, and stops unless it reads as 0.
                (region, true) => self.regions[region].rlar = value & !RLAR_RES0,
            },
        }
        Ok(())
    }
}
