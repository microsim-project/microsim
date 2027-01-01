//! Unit tests of the MPU's registers, where section numbers are those of DDI
//! 0553B.z.

use super::*;
use crate::v8m::cpu::cpuid;

const MPU_TYPE: u32 = 0xE000_ED90;
const MPU_CTRL: u32 = 0xE000_ED94;
const MPU_RNR: u32 = 0xE000_ED98;
const MPU_RBAR: u32 = 0xE000_ED9C;
const MPU_RLAR: u32 = 0xE000_EDA0;
const MPU_MAIR0: u32 = 0xE000_EDC0;
const MPU_MAIR1: u32 = 0xE000_EDC4;

fn system(mpu_regions: u32) -> scs::Scs {
    scs::Scs::new(Config { mpu_regions, ..Config::cortex_m33() })
}

fn get(scs: &mut scs::Scs, addr: u32) -> u32 {
    scs.read(addr - scs::BASE, Size::Word, 0, 0).unwrap()
}

fn set(scs: &mut scs::Scs, addr: u32, value: u32) -> Option<ComponentFault> {
    scs.write(addr - scs::BASE, Size::Word, value, 0, 0x100).err()
}

/// Section D1.2.176: DREGION, bits 15 to 8, is the "Number of regions
/// supported by the MPU", and writes are ignored.
#[test]
fn mpu_type_has_the_number_of_regions() {
    for (regions, value) in [(0, 0), (4, 0x400), (8, 0x800), (16, 0x1000)] {
        let mut scs = system(regions);
        assert_eq!(set(&mut scs, MPU_TYPE, 0xFFFF_FFFF), None);
        assert_eq!(get(&mut scs, MPU_TYPE), value);
    }
}

/// Sections D1.2.171 and D1.2.173 to D1.2.175: MPU_RNR selects the region
/// that MPU_RBAR and MPU_RLAR access, and each region has its own.
#[test]
fn mpu_rnr_selects_the_region() {
    let mut scs = system(8);
    for region in 0..8 {
        assert_eq!(set(&mut scs, MPU_RNR, region), None);
        assert_eq!(set(&mut scs, MPU_RBAR, region << 5 | 0x1F), None);
        assert_eq!(set(&mut scs, MPU_RLAR, region << 5 | 0x0F), None);
    }
    for region in 0..8 {
        assert_eq!(set(&mut scs, MPU_RNR, region), None);
        assert_eq!(get(&mut scs, MPU_RNR), region);
        assert_eq!(get(&mut scs, MPU_RBAR), region << 5 | 0x1F);
        assert_eq!(get(&mut scs, MPU_RLAR), region << 5 | 0x0F);
    }
}

/// Sections D1.2.172 and D1.2.174: MPU_RBAR_An and MPU_RLAR_An, at
/// 0xE000_EDA4 and 0xE000_EDA8 plus 8(n - 1), access region
/// "MPU_RNR[7:2]:(n[1:0])".
#[test]
fn the_aliases_access_the_regions_around_mpu_rnr() {
    let mut scs = system(8);
    // The low bits of MPU_RNR do not matter to them.
    assert_eq!(set(&mut scs, MPU_RNR, 6), None);
    for n in 1..4 {
        assert_eq!(set(&mut scs, MPU_RBAR + 8 * n, n << 5), None);
        assert_eq!(set(&mut scs, MPU_RLAR + 8 * n, n << 8), None);
    }
    for n in 1..4 {
        assert_eq!(set(&mut scs, MPU_RNR, 4 + n), None);
        assert_eq!((get(&mut scs, MPU_RBAR), get(&mut scs, MPU_RLAR)), (n << 5, n << 8));
        assert_eq!(set(&mut scs, MPU_RNR, n), None);
        assert_eq!((get(&mut scs, MPU_RBAR), get(&mut scs, MPU_RLAR)), (0, 0));
    }
}

/// Sections D1.2.169 and D1.2.170: MPU_MAIR0 and MPU_MAIR1 have four fields
/// of 8 bits each.
#[test]
fn the_memory_attributes_read_back() {
    let mut scs = system(8);
    assert_eq!(set(&mut scs, MPU_MAIR0, 0x0044_FFAA), None);
    assert_eq!(set(&mut scs, MPU_MAIR1, 0x1234_5678), None);
    assert_eq!((get(&mut scs, MPU_MAIR0), get(&mut scs, MPU_MAIR1)), (0x0044_FFAA, 0x1234_5678));
}

/// Section D1.2.168: the bits of MPU_CTRL read back. "If HFNMIENA is set to 1
/// when ENABLE is set to 0, behavior is UNPREDICTABLE".
#[test]
fn hfnmiena_needs_enable() {
    let mut scs = system(8);
    for value in [4, 1, 5, 3, 7, 0] {
        assert_eq!(set(&mut scs, MPU_CTRL, value), None);
        assert_eq!(get(&mut scs, MPU_CTRL), value);
    }
    let what = "MPU_CTRL.HFNMIENA with the MPU disabled";
    for value in [2, 6] {
        let fault = ComponentFault::Unpredictable { pc: 0x100, what };
        assert_eq!(set(&mut scs, MPU_CTRL, value), Some(fault));
    }
}

/// Section D1.2.175: "Writing a value corresponding to an unimplemented
/// region is CONSTRAINED UNPREDICTABLE".
#[test]
fn a_region_the_mpu_does_not_have_is_unpredictable() {
    let what = "an MPU region number past the MPU's regions";
    for regions in [4, 8, 16] {
        let mut scs = system(regions);
        assert_eq!(set(&mut scs, MPU_RNR, regions - 1), None);
        let fault = ComponentFault::Unpredictable { pc: 0x100, what };
        assert_eq!(set(&mut scs, MPU_RNR, regions), Some(fault));
    }
}

/// As above for a Cortex-M33 r1p0, on which the boot ROM of the RP2350 writes
/// 0xF0 to MPU_RNR and then counts on from the 0 that it reads. Of a region in
/// bits \[3:0\] that there is not, nothing tells what becomes.
#[test]
fn an_r1p0_keeps_only_the_low_bits_of_the_region_number() {
    let r1p0 = Config { cpuid: cpuid::CORTEX_M33_R1P0, ..Config::cortex_m33() };
    let mut scs = scs::Scs::new(r1p0);
    for (value, region) in [(3, 3), (0xF0, 0), (0x02CE_0700, 0), (0xF7, 7)] {
        assert_eq!(set(&mut scs, MPU_RNR, value), None);
        assert_eq!(get(&mut scs, MPU_RNR), region, "{value:#x}");
    }
    let what = "an MPU region number past the MPU's regions";
    let fault = ComponentFault::Unpredictable { pc: 0x100, what };
    assert_eq!(set(&mut scs, MPU_RNR, 8), Some(fault));
}

/// Section D1.2.173: before ARMv8.1-M bit 4 of MPU_RLAR is RES0. The Glossary
/// leaves it to the implementation whether such a bit keeps what is written.
/// The boot ROM of the RP2350, which runs on a Cortex-M33 r1p0, writes it and
/// panics unless it reads as 0.
#[test]
fn the_reserved_bit_of_mpu_rlar_reads_as_zero_whatever_is_written() {
    let mut scs = system(8);
    assert_eq!(set(&mut scs, MPU_RLAR, 0x2008_1FF1), None);
    assert_eq!(get(&mut scs, MPU_RLAR), 0x2008_1FE1);
}

/// Sections D1.2.168 and D1.2.175: MPU_CTRL[31:3] and MPU_RNR[31:8] are RES0.
#[test]
fn the_reserved_bits_have_no_model() {
    let cases = [
        (MPU_CTRL, 1 << 3, "MPU_CTRL's reserved bits"),
        (MPU_RNR, 1 << 8, "MPU_RNR's reserved bits"),
    ];
    for (addr, value, what) in cases {
        assert_eq!(set(&mut system(8), addr, value), Some(ComponentFault::Unmodelled { what }));
    }
}

/// Sections D1.2.168 to D1.2.175: "If no MPU regions are implemented, this
/// register is RAZ/WI".
#[test]
fn without_regions_the_registers_read_as_zero_and_ignore_writes() {
    let mut scs = system(0);
    // MPU_RLAR_A3 is the last before MPU_MAIR0.
    for addr in (MPU_TYPE..=0xE000_EDB8).chain(MPU_MAIR0..=MPU_MAIR1).step_by(4) {
        assert_eq!(set(&mut scs, addr, 0xFFFF_FFFF), None, "{addr:#x}");
        assert_eq!(get(&mut scs, addr), 0, "{addr:#x}");
    }
}

mod protection;
