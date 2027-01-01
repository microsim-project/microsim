//! The block-based memory protection controllers: RM0456 rev 7 sections 5.8 and
//! 5.11.
//!
//! GTZCy_MPCBBz_SECCFGRx and GTZCy_MPCBBz_PRIVCFGRx have a bit for each block
//! of 512 bytes of an SRAM, with rules on who writes them as those of a TZSC.
//! With TrustZone on, a reset sets them all.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, MemoryRequest, Partition, Peripheral, Reset, Size,
};

use super::{
    BLOCK, RESERVED, Source, Sram, access_check, refused, source_of, trusted_passes, tzsc,
};
use crate::gate::Gate;
use crate::ramcfg::access;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

const CR: u32 = 0x00;
const CFGLOCKR1: u32 = 0x10;
const CFGLOCKR2: u32 = 0x14;
const SECCFGR0: u32 = 0x100;
const PRIVCFGR0: u32 = 0x200;

// GTZCy_MPCBBz_CR, section 5.8.1.
const GLOCK: u32 = 1 << 0;
const INVSECSTATE: u32 = 1 << 30;
const SRWILADIS: u32 = 1 << 31;

/// A register whose reset value goes by TZEN.
const fn blocks(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: None }
}

/// The registers of an MPCBB1 of 192 Kbytes. MPCBB2 has those of its first four
/// super-blocks, and MPCBB3 those of [`REGISTERS_3`] too.
pub const REGISTERS_1: &[ModelledRegister] = &[
    tzsc::register("CR", CR),
    tzsc::register("CFGLOCKR1", CFGLOCKR1),
    blocks("SECCFGR0", SECCFGR0),
    blocks("SECCFGR1", SECCFGR0 + 4),
    blocks("SECCFGR2", SECCFGR0 + 8),
    blocks("SECCFGR3", SECCFGR0 + 12),
    blocks("SECCFGR4", SECCFGR0 + 16),
    blocks("SECCFGR5", SECCFGR0 + 20),
    blocks("SECCFGR6", SECCFGR0 + 24),
    blocks("SECCFGR7", SECCFGR0 + 28),
    blocks("SECCFGR8", SECCFGR0 + 32),
    blocks("SECCFGR9", SECCFGR0 + 36),
    blocks("SECCFGR10", SECCFGR0 + 40),
    blocks("SECCFGR11", SECCFGR0 + 44),
    blocks("PRIVCFGR0", PRIVCFGR0),
    blocks("PRIVCFGR1", PRIVCFGR0 + 4),
    blocks("PRIVCFGR2", PRIVCFGR0 + 8),
    blocks("PRIVCFGR3", PRIVCFGR0 + 12),
    blocks("PRIVCFGR4", PRIVCFGR0 + 16),
    blocks("PRIVCFGR5", PRIVCFGR0 + 20),
    blocks("PRIVCFGR6", PRIVCFGR0 + 24),
    blocks("PRIVCFGR7", PRIVCFGR0 + 28),
    blocks("PRIVCFGR8", PRIVCFGR0 + 32),
    blocks("PRIVCFGR9", PRIVCFGR0 + 36),
    blocks("PRIVCFGR10", PRIVCFGR0 + 40),
    blocks("PRIVCFGR11", PRIVCFGR0 + 44),
];

/// The registers that larger SRAMs have besides: an SRAM3 of 512 Kbytes those
/// up to 31, an SRAM1 of 768 Kbytes up to 47, and an SRAM3 or SRAM5 of 832
/// Kbytes all.
pub const REGISTERS_3: &[ModelledRegister] = &[
    tzsc::register("CFGLOCKR2", CFGLOCKR2),
    blocks("SECCFGR12", SECCFGR0 + 48),
    blocks("SECCFGR13", SECCFGR0 + 52),
    blocks("SECCFGR14", SECCFGR0 + 56),
    blocks("SECCFGR15", SECCFGR0 + 60),
    blocks("SECCFGR16", SECCFGR0 + 64),
    blocks("SECCFGR17", SECCFGR0 + 68),
    blocks("SECCFGR18", SECCFGR0 + 72),
    blocks("SECCFGR19", SECCFGR0 + 76),
    blocks("SECCFGR20", SECCFGR0 + 80),
    blocks("SECCFGR21", SECCFGR0 + 84),
    blocks("SECCFGR22", SECCFGR0 + 88),
    blocks("SECCFGR23", SECCFGR0 + 92),
    blocks("SECCFGR24", SECCFGR0 + 96),
    blocks("SECCFGR25", SECCFGR0 + 100),
    blocks("SECCFGR26", SECCFGR0 + 104),
    blocks("SECCFGR27", SECCFGR0 + 108),
    blocks("SECCFGR28", SECCFGR0 + 112),
    blocks("SECCFGR29", SECCFGR0 + 116),
    blocks("SECCFGR30", SECCFGR0 + 120),
    blocks("SECCFGR31", SECCFGR0 + 124),
    blocks("PRIVCFGR12", PRIVCFGR0 + 48),
    blocks("PRIVCFGR13", PRIVCFGR0 + 52),
    blocks("PRIVCFGR14", PRIVCFGR0 + 56),
    blocks("PRIVCFGR15", PRIVCFGR0 + 60),
    blocks("PRIVCFGR16", PRIVCFGR0 + 64),
    blocks("PRIVCFGR17", PRIVCFGR0 + 68),
    blocks("PRIVCFGR18", PRIVCFGR0 + 72),
    blocks("PRIVCFGR19", PRIVCFGR0 + 76),
    blocks("PRIVCFGR20", PRIVCFGR0 + 80),
    blocks("PRIVCFGR21", PRIVCFGR0 + 84),
    blocks("PRIVCFGR22", PRIVCFGR0 + 88),
    blocks("PRIVCFGR23", PRIVCFGR0 + 92),
    blocks("PRIVCFGR24", PRIVCFGR0 + 96),
    blocks("PRIVCFGR25", PRIVCFGR0 + 100),
    blocks("PRIVCFGR26", PRIVCFGR0 + 104),
    blocks("PRIVCFGR27", PRIVCFGR0 + 108),
    blocks("PRIVCFGR28", PRIVCFGR0 + 112),
    blocks("PRIVCFGR29", PRIVCFGR0 + 116),
    blocks("PRIVCFGR30", PRIVCFGR0 + 120),
    blocks("PRIVCFGR31", PRIVCFGR0 + 124),
    blocks("SECCFGR32", SECCFGR0 + 128),
    blocks("SECCFGR33", SECCFGR0 + 132),
    blocks("SECCFGR34", SECCFGR0 + 136),
    blocks("SECCFGR35", SECCFGR0 + 140),
    blocks("SECCFGR36", SECCFGR0 + 144),
    blocks("SECCFGR37", SECCFGR0 + 148),
    blocks("SECCFGR38", SECCFGR0 + 152),
    blocks("SECCFGR39", SECCFGR0 + 156),
    blocks("SECCFGR40", SECCFGR0 + 160),
    blocks("SECCFGR41", SECCFGR0 + 164),
    blocks("SECCFGR42", SECCFGR0 + 168),
    blocks("SECCFGR43", SECCFGR0 + 172),
    blocks("SECCFGR44", SECCFGR0 + 176),
    blocks("SECCFGR45", SECCFGR0 + 180),
    blocks("SECCFGR46", SECCFGR0 + 184),
    blocks("SECCFGR47", SECCFGR0 + 188),
    blocks("SECCFGR48", SECCFGR0 + 192),
    blocks("SECCFGR49", SECCFGR0 + 196),
    blocks("SECCFGR50", SECCFGR0 + 200),
    blocks("SECCFGR51", SECCFGR0 + 204),
    blocks("PRIVCFGR32", PRIVCFGR0 + 128),
    blocks("PRIVCFGR33", PRIVCFGR0 + 132),
    blocks("PRIVCFGR34", PRIVCFGR0 + 136),
    blocks("PRIVCFGR35", PRIVCFGR0 + 140),
    blocks("PRIVCFGR36", PRIVCFGR0 + 144),
    blocks("PRIVCFGR37", PRIVCFGR0 + 148),
    blocks("PRIVCFGR38", PRIVCFGR0 + 152),
    blocks("PRIVCFGR39", PRIVCFGR0 + 156),
    blocks("PRIVCFGR40", PRIVCFGR0 + 160),
    blocks("PRIVCFGR41", PRIVCFGR0 + 164),
    blocks("PRIVCFGR42", PRIVCFGR0 + 168),
    blocks("PRIVCFGR43", PRIVCFGR0 + 172),
    blocks("PRIVCFGR44", PRIVCFGR0 + 176),
    blocks("PRIVCFGR45", PRIVCFGR0 + 180),
    blocks("PRIVCFGR46", PRIVCFGR0 + 184),
    blocks("PRIVCFGR47", PRIVCFGR0 + 188),
    blocks("PRIVCFGR48", PRIVCFGR0 + 192),
    blocks("PRIVCFGR49", PRIVCFGR0 + 196),
    blocks("PRIVCFGR50", PRIVCFGR0 + 200),
    blocks("PRIVCFGR51", PRIVCFGR0 + 204),
];

/// The registers of MPCBB4, of GTZC2.
pub const REGISTERS_2: &[ModelledRegister] = &[
    tzsc::register("CR", CR),
    tzsc::register("CFGLOCKR1", CFGLOCKR1),
    blocks("SECCFGR0", SECCFGR0),
    blocks("PRIVCFGR0", PRIVCFGR0),
];

/// The MPCBB of an SRAM.
struct Mpcbb {
    base: u32,
    names: Names,
    gate: Gate,
    /// The place of its SRAM in [`super::State`].
    sram: usize,
    source: Source,
    /// GLOCK.
    is_locked: bool,
    /// CFGLOCKR1, and CFGLOCKR2 above it: a bit for each super-block.
    locked: u64,
    /// The base and the size of the regions of the SRAM, with the partition
    /// that each has.
    regions: Vec<((u32, u32), Option<Partition>)>,
    is_told: bool,
}

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let (sram, memory) = match description.name.as_str() {
        "GTZC1_MPCBB1" => (0, access::SRAM1),
        "GTZC1_MPCBB2" => (1, access::SRAM2),
        "GTZC1_MPCBB3" => (2, access::SRAM3),
        "GTZC2_MPCBB4" => (3, access::SRAM4),
        "GTZC1_MPCBB5" => (4, access::SRAM5),
        name => panic!("{name} is no MPCBB that the model has"),
    };
    let regions = &access::regions(chip)[memory];
    let mpcbb = Mpcbb {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        sram,
        source: source_of(&description.name),
        is_locked: false,
        locked: 0,
        regions: regions.iter().map(|&region| (region, None)).collect(),
        is_told: false,
    };
    cx.add(description, mpcbb);
}

/// What a register of an MPCBB is.
#[derive(Clone, Copy)]
enum Register {
    Control,
    /// CFGLOCKR1 or CFGLOCKR2, by the place of its bits in the lock.
    Lock(u32),
    /// SECCFGRx and PRIVCFGRx.
    Secure(usize),
    Privileged(usize),
}

impl Mpcbb {
    fn find(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<Register, PeripheralFault> {
        access_check(self.gate.is_on(cx), size)?;
        let offset = addr - self.base;
        let index = (offset % 0x100 / 4) as usize;
        let super_blocks = self.super_blocks(cx);
        let has = index < super_blocks;
        match offset & !0xFF {
            _ if offset == CR => Ok(Register::Control),
            _ if offset == CFGLOCKR1 => Ok(Register::Lock(0)),
            _ if offset == CFGLOCKR2 && super_blocks > 32 => Ok(Register::Lock(32)),
            SECCFGR0 if has => Ok(Register::Secure(index)),
            PRIVCFGR0 if has => Ok(Register::Privileged(index)),
            _ => Err(self.names.no_model(offset)),
        }
    }

    fn super_blocks(&self, cx: &BusCx) -> usize {
        cx.shared::<Shared>().u5.gtzc.srams[self.sram].secure.len()
    }

    /// Have the SRAM take the accesses that its blocks permit.
    fn publish(&mut self, cx: &mut BusCx) {
        self.is_told = true;
        for ((base, size), told) in &mut self.regions {
            let gtzc = &cx.shared::<Shared>().u5.gtzc;
            let sram = &gtzc.srams[self.sram];
            let rule = |addr| sram.rule(addr);
            let partition = gtzc.partition((*base, *size), BLOCK, sram.is_lenient, rule);
            if *told != partition {
                told.clone_from(&partition);
                cx.memory(MemoryRequest::Partition { addr: *base, partition });
            }
        }
    }
}

impl MemoryMapped for Mpcbb {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = self.find(addr, size, cx)?;
        let sram = &cx.shared::<Shared>().u5.gtzc.srams[self.sram];
        let value = match register {
            // "Any read is allowed."
            Register::Secure(index) => return Ok(sram.secure[index]),
            Register::Privileged(index) => return Ok(sram.privileged[index]),
            Register::Control => {
                let is_set = [
                    (GLOCK, self.is_locked),
                    (INVSECSTATE, sram.is_clock_inverted),
                    (SRWILADIS, sram.is_lenient),
                ];
                is_set.iter().filter(|(_, is_set)| *is_set).fold(0, |bits, (bit, _)| bits | bit)
            }
            Register::Lock(shift) => (self.locked >> shift) as u32,
        };
        Ok(if trusted_passes(true, self.source, cx) { value } else { 0 })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = self.find(addr, size, cx)?;
        let rights = cx.rights();
        let passes = match register {
            Register::Privileged(_) => rights.privileged,
            Register::Secure(_) => trusted_passes(false, self.source, cx),
            Register::Control | Register::Lock(_) => trusted_passes(true, self.source, cx),
        };
        if !passes {
            return Ok(());
        }
        let super_blocks = self.super_blocks(cx);
        let Sram { secure, privileged, is_lenient, is_clock_inverted, .. } =
            &mut cx.shared_mut::<Shared>().u5.gtzc.srams[self.sram];
        match register {
            Register::Control if value & !(GLOCK | INVSECSTATE | SRWILADIS) != 0 => {
                return refused(RESERVED);
            }
            Register::Control if self.is_locked => {}
            Register::Control => {
                *is_lenient = value & SRWILADIS != 0;
                *is_clock_inverted = value & INVSECSTATE != 0;
                self.is_locked = value & GLOCK != 0;
            }
            Register::Lock(shift) if u64::from(value) << shift >> super_blocks != 0 => {
                return refused(RESERVED);
            }
            Register::Lock(shift) => self.locked |= u64::from(value) << shift,
            Register::Secure(index) | Register::Privileged(index)
                if self.locked >> index & 1 != 0 => {}
            Register::Secure(index) => {
                let kept = if rights.privileged { 0 } else { privileged[index] };
                secure[index] = secure[index] & kept | value & !kept;
            }
            Register::Privileged(index) => {
                let kept = if rights.secure { 0 } else { secure[index] };
                privileged[index] = privileged[index] & kept | value & !kept;
            }
        }
        self.publish(cx);
        Ok(())
    }
}

impl Peripheral for Mpcbb {
    fn poll(&mut self, cx: &mut BusCx) {
        if !self.is_told {
            self.publish(cx);
        }
    }

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// The chip puts back the state that the GTZCs share.
    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        (self.is_locked, self.locked) = (false, 0);
        self.publish(cx);
        Ok(())
    }
}
