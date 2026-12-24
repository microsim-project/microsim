//! The registers of the Memory Protection Unit, PMSAv8 (DDI 0553B.z sections
//! D1.2.168 to D1.2.176).
//!
//! Its regions can be set up, but not put to use: MPU_CTRL.ENABLE has no
//! model and faults.

use microsim_core::ComponentFault;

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
/// Bit 4 of MPU_RLAR, which is PXN from ARMv8.1-M on.
const RLAR_RES0: u32 = 1 << 4;

#[derive(Clone, Copy, Debug, Default)]
struct Region {
    rbar: u32,
    rlar: u32,
}

/// The MPU, of 0 to 16 regions.
#[derive(Clone, Debug)]
pub(super) struct Mpu {
    regions: Vec<Region>,
    ctrl: u32,
    rnr: u32,
    mair: [u32; 2],
}

impl Mpu {
    /// All but MPU_CTRL are UNKNOWN after reset (100230 0004-00 table B3-2).
    /// They read as zero here. Nothing else depends on them while the MPU is
    /// off.
    pub fn new(regions: u32) -> Mpu {
        Mpu { regions: vec![Region::default(); regions as usize], ctrl: 0, rnr: 0, mair: [0; 2] }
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
            reg::MAIR0 => self.mair[0],
            reg::MAIR1 => self.mair[1],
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
            reg::CTRL if value & ENABLE != 0 => return unmodelled("the MPU (MPU_CTRL.ENABLE)"),
            // "If HFNMIENA is set to 1 when ENABLE is set to 0, behavior is
            // UNPREDICTABLE" (section D1.2.168).
            reg::CTRL if value & HFNMIENA != 0 => {
                return unpredictable("MPU_CTRL.HFNMIENA with the MPU disabled");
            }
            reg::CTRL => self.ctrl = value,
            reg::RNR if value > 0xFF => return unmodelled("MPU_RNR's reserved bits"),
            reg::RNR if value as usize >= self.regions.len() => {
                return unpredictable("an MPU region number past the MPU's regions");
            }
            reg::RNR => self.rnr = value,
            reg::MAIR0 => self.mair[0] = value,
            reg::MAIR1 => self.mair[1] = value,
            _ => match self.selected(offset) {
                (region, false) => self.regions[region].rbar = value,
                (_, true) if value & RLAR_RES0 != 0 => {
                    return unmodelled("MPU_RLAR's reserved bit 4");
                }
                (region, true) => self.regions[region].rlar = value,
            },
        }
        Ok(())
    }
}
