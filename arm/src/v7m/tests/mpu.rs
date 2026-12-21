//! Unit tests of the MPU's registers, which keep what is written while the
//! MPU stays disabled.
//!
//! Registers are from DDI 0403E.e B3.5.4 to B3.5.10, 100166 0001-04 table
//! 5-1 and PM0214 rev 10 section 4.2.

use super::*;
use crate::v7m::Config;

const MPU_TYPE: u32 = 0xE000_ED90;
const MPU_CTRL: u32 = 0xE000_ED94;
const MPU_RNR: u32 = 0xE000_ED98;
const MPU_RBAR: u32 = 0xE000_ED9C;
const MPU_RASR: u32 = 0xE000_EDA0;

/// MPU_RBAR.VALID.
const VALID: u32 = 1 << 4;
/// MPU_CTRL's fields.
const ENABLE: u32 = 1 << 0;
const HFNMIENA: u32 = 1 << 1;
const PRIVDEFENA: u32 = 1 << 2;

/// The System Control Space of a Cortex-M4 with the MPU.
fn scs() -> Scs {
    Scs::new(Config::cortex_m4f())
}

/// Write a register as a debugger would, without running an instruction.
fn poke(scs: &mut Scs, addr: u32, value: u32) -> Result<(), ComponentFault> {
    scs.write(addr - scs::BASE, Size::Word, value, 0, 0).map(|_| ())
}

/// Read a register as a debugger would.
fn peek(scs: &mut Scs, addr: u32) -> Result<u32, ComponentFault> {
    scs.read(addr - scs::BASE, Size::Word, 0, 0)
}

/// The fault for an UNPREDICTABLE write a debugger makes.
fn unpredictable(what: &'static str) -> Result<(), ComponentFault> {
    Err(ComponentFault::Unpredictable { pc: 0, what })
}

/// MPU_TYPE gives 8 unified regions, and the other registers are zero.
///
/// 100166 0001-04 table 5-1, and PM0214 rev 10 sections 4.2.5 to 4.2.9,
/// give MPU_RNR, MPU_RBAR and MPU_RASR as zero, where DDI 0403E.e table
/// B3-11 leaves them unknown. No hardware test settles it.
#[test]
fn mpu_registers_reset_as_the_trm_gives() {
    let mut scs = scs();
    assert_eq!(peek(&mut scs, MPU_TYPE), Ok(0x0000_0800));
    for addr in [MPU_CTRL, MPU_RNR, MPU_RBAR, MPU_RASR] {
        assert_eq!(peek(&mut scs, addr), Ok(0), "{addr:#x}");
    }
    for region in 1..8 {
        poke(&mut scs, MPU_RNR, region).unwrap();
        assert_eq!(peek(&mut scs, MPU_RBAR), Ok(region), "region {region}");
        assert_eq!(peek(&mut scs, MPU_RASR), Ok(0), "region {region}");
    }
}

/// MPU_TYPE is read-only.
///
/// DDI 0403E.e table B3-11.
#[test]
fn mpu_type_ignores_writes() {
    let mut scs = scs();
    poke(&mut scs, MPU_TYPE, 0xFFFF_FFFF).unwrap();
    assert_eq!(peek(&mut scs, MPU_TYPE), Ok(0x0000_0800));
}

/// Each region keeps its own MPU_RBAR and MPU_RASR, which MPU_RNR selects.
/// MPU_RBAR reads with VALID clear and REGION as MPU_RNR's. The reserved
/// bits of MPU_RASR are forced to zero.
///
/// DDI 0403E.e B3.5.7 to B3.5.9. PM0214 rev 10 section 4.2.9 for the
/// reserved bits.
#[test]
fn each_region_keeps_its_base_address_and_attributes() {
    let mut scs = scs();
    for (region, base) in [(2, 0x2000_0000), (5, 0x0800_0000)] {
        poke(&mut scs, MPU_RNR, region).unwrap();
        poke(&mut scs, MPU_RBAR, base | 0xF).unwrap();
        // 128 MB regions, with all the other bits set.
        poke(&mut scs, MPU_RASR, 0xFFFF_FFC1 ^ region << 8 | 26 << 1).unwrap();
    }
    for (region, base) in [(2, 0x2000_0000), (5, 0x0800_0000)] {
        poke(&mut scs, MPU_RNR, region).unwrap();
        assert_eq!(peek(&mut scs, MPU_RNR), Ok(region));
        assert_eq!(peek(&mut scs, MPU_RBAR), Ok(base | region));
        assert_eq!(peek(&mut scs, MPU_RASR), Ok(0x173F_FF01 ^ region << 8 | 26 << 1));
    }
}

/// A write of MPU_RBAR with VALID set selects the region in REGION first,
/// changing MPU_RNR.
///
/// DDI 0403E.e B3.5.8.
#[test]
fn rbar_with_valid_set_selects_its_region() {
    let mut scs = scs();
    poke(&mut scs, MPU_RBAR, 0x2000_0000 | VALID | 6).unwrap();
    assert_eq!(peek(&mut scs, MPU_RNR), Ok(6));
    assert_eq!(peek(&mut scs, MPU_RBAR), Ok(0x2000_0006));
    poke(&mut scs, MPU_RNR, 0).unwrap();
    assert_eq!(peek(&mut scs, MPU_RBAR), Ok(0));
}

/// MPU_RBAR and MPU_RASR have aliases 8, 16 and 24 bytes on, which reach
/// the same registers.
///
/// DDI 0403E.e B3.5.10.
#[test]
fn the_aliases_reach_the_selected_region() {
    let mut scs = scs();
    for alias in 1..4 {
        let rbar = MPU_RBAR + 8 * alias;
        poke(&mut scs, rbar, (0x2000_0000 * alias) | VALID | alias).unwrap();
        poke(&mut scs, rbar + 4, 0x0300_0000 | 9 << 1 | 1).unwrap();
    }
    for alias in 1..4 {
        poke(&mut scs, MPU_RNR, alias).unwrap();
        assert_eq!(peek(&mut scs, MPU_RBAR), Ok((0x2000_0000 * alias) | alias));
        assert_eq!(peek(&mut scs, MPU_RASR), Ok(0x0300_0000 | 9 << 1 | 1));
        assert_eq!(peek(&mut scs, MPU_RBAR + 16), Ok((0x2000_0000 * alias) | alias));
    }
}

/// Region numbers run from 0 to 7. Writing a higher one to MPU_RNR, or to
/// MPU_RBAR with VALID set, is UNPREDICTABLE.
///
/// DDI 0403E.e B3.5.7 and B3.5.8. PM0214 rev 10 section 4.2.7.
#[test]
fn region_numbers_past_7_are_unpredictable() {
    let mut scs = scs();
    let what = "an MPU region number past the MPU's 8 regions";
    assert_eq!(poke(&mut scs, MPU_RNR, 8), unpredictable(what));
    assert_eq!(poke(&mut scs, MPU_RBAR, VALID | 8), unpredictable(what));
    // Without VALID, REGION is ignored.
    assert_eq!(poke(&mut scs, MPU_RBAR, 8), Ok(()));
}

/// An enabled region's SIZE must be at least 4, 32 bytes. A region smaller
/// than 256 bytes has no subregions to disable.
///
/// DDI 0403E.e B3.5.9. A disabled region with SIZE zero is accepted, as
/// firmware writes MPU_RASR as zero to clear a region and the TRM gives
/// zero as its reset value.
#[test]
fn small_regions_are_unpredictable() {
    let mut scs = scs();
    let what = "an enabled MPU region smaller than 32 bytes";
    assert_eq!(poke(&mut scs, MPU_RASR, 3 << 1 | 1), unpredictable(what));
    assert_eq!(poke(&mut scs, MPU_RASR, 0), Ok(()));
    assert_eq!(poke(&mut scs, MPU_RASR, 4 << 1 | 1), Ok(()));
    let what = "MPU_RASR.SRD for a region smaller than 256 bytes";
    assert_eq!(poke(&mut scs, MPU_RASR, 0x0100 | 6 << 1), unpredictable(what));
    assert_eq!(poke(&mut scs, MPU_RASR, 0x0100 | 7 << 1), Ok(()));
}

/// Where a region's base address has bits set below the region's size,
/// reading MPU_RBAR faults: the sources disagree on what it reads as.
///
/// PM0214 rev 10 section 4.2.8 gives those bits as "forced by hardware to
/// 0". DDI 0403E.e B3.5.8 has software find the smallest region by writing
/// ones to ADDR and reading back what is kept, whatever the size. No
/// hardware test settles it.
#[test]
fn rbar_bits_below_the_region_size_fault_when_read() {
    let mut scs = scs();
    poke(&mut scs, MPU_RBAR, 0x2000_0400).unwrap();
    poke(&mut scs, MPU_RASR, 9 << 1).unwrap();
    assert_eq!(peek(&mut scs, MPU_RBAR), Ok(0x2000_0400));
    poke(&mut scs, MPU_RASR, 10 << 1).unwrap();
    let what = "MPU_RBAR with address bits below its region's size";
    assert_eq!(peek(&mut scs, MPU_RBAR), Err(ComponentFault::Unmodelled { what }));
}

/// MPU_CTRL keeps PRIVDEFENA, and its reserved bits are forced to zero.
/// Setting ENABLE faults, as the MPU is not modelled, and HFNMIENA without
/// ENABLE is UNPREDICTABLE.
///
/// DDI 0403E.e B3.5.6. PM0214 rev 10 section 4.2.6 for the reserved bits.
#[test]
fn enabling_the_mpu_faults() {
    let mut scs = scs();
    poke(&mut scs, MPU_CTRL, PRIVDEFENA | 0xFFFF_FFF8).unwrap();
    assert_eq!(peek(&mut scs, MPU_CTRL), Ok(PRIVDEFENA));
    let what = "MPU_CTRL.HFNMIENA with the MPU disabled";
    assert_eq!(poke(&mut scs, MPU_CTRL, HFNMIENA), unpredictable(what));
    let what = "the MPU (MPU_CTRL.ENABLE)";
    assert_eq!(write(MPU_CTRL, ENABLE).err(), Some(ComponentFault::Unmodelled { what }));
    assert_eq!(peek(&mut scs, MPU_CTRL), Ok(PRIVDEFENA));
}

/// With the MPU disabled, the regions have no effect: memory follows the
/// default map, even where an enabled region allows no access.
///
/// DDI 0403E.e B3.5.2 and B3.5.9: "Enabling a region has no effect unless
/// the MPU_CTRL.ENABLE bit is set to 1".
#[test]
fn a_disabled_mpu_leaves_the_default_memory_map() {
    let program = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r1]"));
    let m = run(&program, |m| {
        let scs = &mut m.cpu.scs;
        // Region 7: all 4 GB, no access, execute never.
        poke(scs, MPU_RBAR, VALID | 7).unwrap();
        poke(scs, MPU_RASR, 1 << 28 | 31 << 1 | 1).unwrap();
        m.cpu.r[0] = 0x1234_5678;
        m.cpu.r[1] = RAM_BASE + 0x100;
    });
    assert_eq!(m.cpu.r[2], 0x1234_5678);
}

/// MPU_RASR and its aliases take halfwords as well as words. The other MPU
/// registers take words only, and bytes are UNPREDICTABLE.
///
/// PM0214 rev 10 section 4.2.9. DDI 0403E.e B3.5.4.
#[test]
fn rasr_takes_halfwords() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        strh r0, [r1, #2]
        strh r0, [r1, #26]
        ldr r2, [r1]
        ldrh r3, [r1, #2]
        "
    ));
    let m = run(&program, |m| {
        m.cpu.r[0] = 0x1307;
        m.cpu.r[1] = MPU_RASR;
    });
    assert_eq!((m.cpu.r[2], m.cpu.r[3]), (0x1307_0000, 0x1307));
    let what = "an access to a System Control Space register of a size it does not take";
    let strb = code(thumb_asm!(cpu = "cortex-m4", "strb r0, [r1]"));
    assert_eq!(
        fault(&strb, |m| m.cpu.r[1] = MPU_RASR),
        ComponentFault::Unpredictable { pc: CODE, what }
    );
    let strh = code(thumb_asm!(cpu = "cortex-m4", "strh r0, [r1]"));
    assert_eq!(
        fault(&strh, |m| m.cpu.r[1] = MPU_RBAR),
        ComponentFault::Unpredictable { pc: CODE, what }
    );
}

/// The MPU's registers need privilege: an unprivileged access raises a
/// BusFault, which escalates to HardFault while BusFaults are disabled.
///
/// DDI 0403E.e B3.5.4.
#[test]
fn unprivileged_access_to_the_mpu_raises_a_bus_fault() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "movs r0, #1\n msr control, r0\n ldr r0, [r1]"));
    let why = hard_fault(&code, |m| m.cpu.r[1] = MPU_TYPE);
    assert_eq!(why, "an unprivileged access to the System Control Space");
}

/// Without an MPU, MPU_TYPE reads as zero and MPU_CTRL is RAZ/WI. The
/// other registers are reserved.
///
/// DDI 0403E.e B3.5.4 to B3.5.6.
#[test]
fn without_an_mpu_only_mpu_type_and_mpu_ctrl_answer() {
    let mut scs = Scs::new(Config { mpu: false, ..Config::cortex_m4f() });
    assert_eq!(peek(&mut scs, MPU_TYPE), Ok(0));
    poke(&mut scs, MPU_CTRL, ENABLE).unwrap();
    assert_eq!(peek(&mut scs, MPU_CTRL), Ok(0));
    for addr in [MPU_RNR, MPU_RBAR, MPU_RASR, MPU_RBAR + 8] {
        assert!(matches!(peek(&mut scs, addr), Err(ComponentFault::Unmodelled { .. })));
        assert!(matches!(poke(&mut scs, addr, 0), Err(ComponentFault::Unmodelled { .. })));
    }
}
