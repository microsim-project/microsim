//! Unit tests of what the MPU makes of the core's accesses, where section
//! numbers are those of DDI 0553B.z.

use super::super::exceptions::*;
use super::*;
use crate::nvic::exception::*;

const MMFAR: u32 = 0xE000_ED34;
const FPCCR: u32 = 0xE000_EF34;
const SHPR1: u32 = 0xE000_ED18;

const DACCVIOL: u32 = 1 << 1;
const MUNSTKERR: u32 = 1 << 3;
const MSTKERR: u32 = 1 << 4;
const MLSPERR: u32 = 1 << 5;
const MMARVALID: u32 = 1 << 7;

// MPU_CTRL.
const ENABLE: u32 = 1;
const HFNMIENA: u32 = 2;
const PRIVDEFENA: u32 = 4;

// MPU_RBAR: XN, and the AP field.
const XN: u32 = 1;
const PRIVILEGED: u32 = 0b00 << 1;
const ANY: u32 = 0b01 << 1;
const READ_ONLY_PRIVILEGED: u32 = 0b10 << 1;
const READ_ONLY: u32 = 0b11 << 1;

/// MPU_MAIR0 of [`regions`]: attribute 0 is Normal memory, Write-Through, 1 is
/// Device-nGnRnE, and 2 and 3 are reserved. MPU_MAIR1 is not written.
const MAIR0: u32 = 0xF0_01_00_AA;
const NORMAL: u32 = 0 << 1;
const DEVICE: u32 = 1 << 1;

/// Some memory apart from the stack: 0x100 bytes of the RAM.
const DATA: u32 = RAM_BASE + 0x100;

/// A region: its first and last address, the low bits of MPU_RBAR, and
/// AttrIndx.
type Region = (u32, u32, u32, u32);

/// All of the flash but the vector table, for any code.
const CODE_REGION: Region = (FLASH_BASE + 0x100, FLASH_BASE + 0xFFF, READ_ONLY, NORMAL);

/// Write `regions` to the MPU from region 0 up, and `ctrl` to MPU_CTRL.
fn regions(m: &mut M33, ctrl: u32, regions: &[Region]) {
    poke(m, MPU_MAIR0, MAIR0).unwrap();
    for (number, &(first, last, rbar, attributes)) in (0..).zip(regions) {
        poke(m, MPU_RNR, number).unwrap();
        poke(m, MPU_RBAR, first | rbar).unwrap();
        poke(m, MPU_RLAR, last & !0x1F | attributes | 1).unwrap();
    }
    poke(m, MPU_CTRL, ctrl).unwrap();
}

/// A machine at `main`, with every fault handler enabled.
fn protected(main: &[u16], ctrl: u32, with: &[Region]) -> M33 {
    let mut m = machine_with_handlers(main, &[]);
    poke(&mut m, SHCSR, MEMFAULTENA | BUSFAULTENA | USGFAULTENA).unwrap();
    regions(&mut m, ctrl, with);
    m
}

fn word(m: &M33, addr: u32) -> u32 {
    m.mem.peek(addr, Size::Word).unwrap()
}

fn word_set(m: &mut M33, addr: u32, value: u32) {
    let Answer::Now(()) = m.mem.write(addr, Size::Word, value, &all, 0).unwrap();
}

/// CFSR and MMFAR once `m` is in the MemManage handler.
fn mem_manage(m: &mut M33) -> (u32, u32) {
    run_to(m, handler(MEM_MANAGE));
    (peek(m, CFSR), peek(m, MMFAR))
}

/// TT and TTT of `addr`.
fn test_target(m: &mut M33, addr: u32) -> (u32, u32) {
    m.cpu.pc = MAIN;
    m.cpu.r[1] = addr;
    m.step().unwrap();
    m.step().unwrap();
    (m.cpu.r[0], m.cpu.r[2])
}

fn tt() -> Vec<u16> {
    code(thumb_asm!(cpu = "cortex-m33", "tt r0, r1\n ttt r2, r1"))
}

/// Sections D1.2.171 and D1.2.269: AP permits reads, bit 18 of TT_RESP, and
/// reads and writes, bit 19, by privileged and by unprivileged code. MREGION is
/// the region, and MRVALID bit 16.
#[test]
fn ap_permits_reads_and_writes_by_privilege() {
    let (r, rw) = (1 << 18, 1 << 18 | 1 << 19);
    for (ap, privileged, unprivileged) in
        [(PRIVILEGED, rw, 0), (ANY, rw, rw), (READ_ONLY_PRIVILEGED, r, 0), (READ_ONLY, r, r)]
    {
        let region = (DATA, DATA + 0xFF, ap, NORMAL);
        let mut m = protected(&tt(), ENABLE, &[CODE_REGION, region]);
        let hit = 1 << 16 | 1;
        assert_eq!(test_target(&mut m, DATA + 0x23), (hit | privileged, hit | unprivileged));
    }
}

/// Section B10.1, R_JVCN: "Address >= MPU_RBAR.BASE:'00000' && Address <=
/// MPU_RLAR.LIMIT:'11111'". Section E2.1.306, MPUCheck(): an address in no
/// region or in several, "matches more than one MPU region" (R_LLLP), is
/// refused. PRIVDEFENA has the system address map behind the regions for
/// privileged code, but not where they overlap.
#[test]
fn an_address_in_no_region_or_in_two_is_refused() {
    let with =
        [CODE_REGION, (DATA, DATA + 0x3F, ANY, NORMAL), (DATA + 0x20, DATA + 0x5F, ANY, NORMAL)];
    let hit = |region: u32| (1 << 16 | region | 3 << 18, 1 << 16 | region | 3 << 18);
    for (ctrl, map) in [(ENABLE, 0), (ENABLE | PRIVDEFENA, 3 << 18)] {
        let mut m = protected(&tt(), ctrl, &with);
        for (addr, response) in [
            (DATA - 1, (map, 0)),
            (DATA, hit(1)),
            (DATA + 0x1F, hit(1)),
            (DATA + 0x20, (0, 0)),
            (DATA + 0x3F, (0, 0)),
            (DATA + 0x40, hit(2)),
            (DATA + 0x5F, hit(2)),
            (DATA + 0x60, (map, 0)),
        ] {
            assert_eq!(test_target(&mut m, addr), response, "{addr:#x} with {ctrl}");
        }
        // Without EN, the region is not one.
        poke(&mut m, MPU_RNR, 1).unwrap();
        poke(&mut m, MPU_RLAR, DATA + 0x20).unwrap();
        assert_eq!(test_target(&mut m, DATA), (map, 0));
        assert_eq!(test_target(&mut m, DATA + 0x20), hit(2));
    }
}

/// Section B10.1, R_VCTC: accesses to the PPB "are checked against the system
/// address map", whatever the regions are.
#[test]
fn the_ppb_is_outside_the_regions() {
    let ppb = (0xE000_0000, 0xE00F_FFFF, READ_ONLY, NORMAL);
    let mut m = protected(&tt(), ENABLE, &[CODE_REGION, ppb]);
    assert_eq!(test_target(&mut m, MPU_CTRL), (3 << 18, 3 << 18));
    assert_eq!(test_target(&mut m, 0xE010_0000), (0, 0));
}

/// Section E2.1.48, CheckPermission(): a data access that is not permitted
/// raises a MemManage fault, with DACCVIOL and MMARVALID in CFSR, and its
/// address in MMFAR. The access does not happen.
#[test]
fn a_data_access_that_is_not_permitted_raises_daccviol() {
    let cases = [
        (code(thumb_asm!(cpu = "cortex-m33", "str r0, [r1, #4]")), READ_ONLY, 0),
        (code(thumb_asm!(cpu = "cortex-m33", "strt r0, [r1, #4]")), PRIVILEGED, 0),
        (code(thumb_asm!(cpu = "cortex-m33", "ldrt r2, [r1, #4]")), PRIVILEGED, 0),
        (code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n ldr r2, [r1, #4]")), PRIVILEGED, 4),
        (code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n str r0, [r1, #4]")), PRIVILEGED, 4),
    ];
    for (main, ap, at) in cases {
        let region = (DATA, DATA + 0xFF, ap, NORMAL);
        // The frame of the exception is unprivileged code's too.
        let stack = (STACK_TOP - 0x100, STACK_TOP - 1, ANY, NORMAL);
        let mut m = protected(&main, ENABLE, &[CODE_REGION, region, stack]);
        word_set(&mut m, DATA + 4, 0x55);
        m.cpu.r[..4].copy_from_slice(&[0x1234, DATA, 0x99, 1]);
        assert_eq!(mem_manage(&mut m), (DACCVIOL | MMARVALID, DATA + 4));
        assert_eq!((word(&m, DATA + 4), m.cpu.r[2]), (0x55, 0x99));
        assert_eq!(stacked(&m, 6), MAIN + at);
    }
}

/// The accesses that the regions permit happen, and so do all with the MPU off
/// (section B10.1, R_JVJC).
#[test]
fn a_permitted_access_happens() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "str r0, [r1]\n ldrt r2, [r1]"));
    let region = (DATA, DATA + 0x1F, READ_ONLY, NORMAL);
    for (ctrl, ap) in [(ENABLE, ANY), (0, PRIVILEGED), (PRIVDEFENA, PRIVILEGED)] {
        let mut m = protected(&main, ctrl, &[CODE_REGION, (region.0, region.1, ap, NORMAL)]);
        (m.cpu.r[0], m.cpu.r[1]) = (0x1234, DATA);
        run_to(&mut m, MAIN + 6);
        assert_eq!((word(&m, DATA), m.cpu.r[2]), (0x1234, 0x1234));
    }
}

/// Section D1.2.166: MMFAR "is UNKNOWN if BFSR.BFARVALID" is set, as they are
/// one register (100166 0001-04 table 4-1): the later fault has it.
#[test]
fn mmfar_and_bfar_are_valid_one_at_a_time() {
    // An unprivileged access to the PPB is a BusFault, whose handler goes on
    // to an address in no region.
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr control, r2\n ldr r4, [r3]"));
    let second = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    let mut m = machine_with_handlers(&main, &[(BUS_FAULT, &second)]);
    poke(&mut m, SHCSR, MEMFAULTENA | BUSFAULTENA).unwrap();
    // BusFault below MemManage.
    poke(&mut m, SHPR1, 0x80 << 8).unwrap();
    let stack = (STACK_TOP - 0x100, STACK_TOP - 1, ANY, NORMAL);
    regions(&mut m, ENABLE, &[CODE_REGION, stack]);
    m.cpu.r[1..4].copy_from_slice(&[DATA, 1, 0xE004_4000]);
    run_to(&mut m, OWN_HANDLERS);
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, BFAR)), (PRECISERR | BFARVALID, 0xE004_4000));
    assert_eq!(mem_manage(&mut m), (PRECISERR | DACCVIOL | MMARVALID, DATA));
}

/// As [`mmfar_and_bfar_are_valid_one_at_a_time`], with the BusFault later.
#[test]
fn a_bus_fault_takes_mmfar_from_a_mem_manage_fault() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr control, r2\n ldr r4, [r1]"));
    let give_up = code(thumb_asm!(cpu = "cortex-m33", "str r3, [sp, #24]\n bx lr"));
    let mut m = machine_with_handlers(&main, &[(MEM_MANAGE, &give_up)]);
    poke(&mut m, SHCSR, MEMFAULTENA | BUSFAULTENA).unwrap();
    let stack = (STACK_TOP - 0x100, STACK_TOP - 1, ANY, NORMAL);
    regions(&mut m, ENABLE, &[CODE_REGION, stack]);
    m.cpu.r[1..4].copy_from_slice(&[DATA, 1, MAIN + 4]);
    run_to(&mut m, OWN_HANDLERS);
    // The load runs again, from the PPB.
    m.cpu.r[1] = 0xE004_4000;
    run_to(&mut m, MAIN + 4);
    m.cpu.r[1] = 0xE004_4000;
    run_to(&mut m, handler(BUS_FAULT));
    let cfsr = peek(&mut m, CFSR);
    assert_eq!((cfsr, peek(&mut m, BFAR)), (DACCVIOL | PRECISERR | BFARVALID, 0xE004_4000));
}

/// Section E2.1.78, CreateException(): with MEMFAULTENA clear, the fault
/// escalates to a HardFault, and HFSR has FORCED.
#[test]
fn a_disabled_mem_manage_fault_escalates() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    let mut m = protected(&main, ENABLE | PRIVDEFENA, &[(DATA, DATA + 0x1F, ANY, NORMAL); 2]);
    poke(&mut m, SHCSR, 0).unwrap();
    m.cpu.r[1] = DATA;
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, HFSR)), (DACCVIOL | MMARVALID, FORCED));
}

/// Sections D1.2.171, XN: "Execution only permitted if read permitted", and
/// E2.1.48: a fetch that is not permitted raises IACCVIOL, without an address
/// in MMFAR. Each halfword of an instruction is checked.
#[test]
fn a_fetch_that_is_not_permitted_raises_iaccviol() {
    let jump = code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n bx r1"));
    let stack = (STACK_TOP - 0x100, STACK_TOP - 1, ANY, NORMAL);
    for (rbar, unprivileged, permitted) in [
        (ANY, false, true),
        (ANY, true, true),
        (READ_ONLY, true, true),
        (PRIVILEGED, false, true),
        (PRIVILEGED, true, false),
        (READ_ONLY_PRIVILEGED, true, false),
        (ANY | XN, false, false),
        (ANY | XN, true, false),
    ] {
        let region = (DATA, DATA + 0x1F, rbar, NORMAL);
        let mut m = protected(&jump, ENABLE, &[CODE_REGION, stack, region]);
        // NOPs, and a NOP.W across the end of the region.
        for addr in (DATA..DATA + 0x1C).step_by(4) {
            word_set(&mut m, addr, 0xBF00_BF00);
        }
        word_set(&mut m, DATA + 0x1C, 0xF3AF_BF00);
        word_set(&mut m, DATA + 0x20, 0xBF00_8000);
        (m.cpu.r[1], m.cpu.r[3]) = (DATA | 1, u32::from(unprivileged));
        run_to(&mut m, handler(MEM_MANAGE));
        assert_eq!(peek(&mut m, CFSR), IACCVIOL);
        // The region ends in the middle of the NOP.W, at its latest.
        let at = if permitted { DATA + 0x1E } else { DATA };
        assert_eq!(stacked(&m, 6), at, "{rbar:#b} {unprivileged}");
    }
}

/// Section B10.1, R_KDJG: "system space is always XN", which a region does not
/// change.
#[test]
fn a_region_cannot_make_system_space_executable() {
    let jump = code(thumb_asm!(cpu = "cortex-m33", "bx r1"));
    let vendor = (0xE010_0000, 0xE010_FFFF, ANY, NORMAL);
    let mut m = protected(&jump, ENABLE | PRIVDEFENA, &[vendor]);
    m.cpu.r[1] = 0xE010_0001;
    run_to(&mut m, handler(MEM_MANAGE));
    assert_eq!(peek(&mut m, CFSR), IACCVIOL);
}

/// Section B10.1, R_KDJG: system space "is always Device-nGnRE", whatever type
/// a region gives it.
#[test]
fn a_region_cannot_make_system_space_normal_memory() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "ldr r2, [r1, #1]"));
    let vendor = (0xE010_0000, 0xE010_FFFF, ANY, NORMAL);
    let mut m = protected(&main, ENABLE | PRIVDEFENA, &[vendor]);
    m.cpu.r[1] = 0xE010_0000;
    run_to(&mut m, handler(USAGE_FAULT));
    assert_eq!(peek(&mut m, CFSR), UNALIGNED);
}

/// 100230 0004-00 section C.8: "each part of an access to a different 32-byte
/// aligned region is dealt with independently". A store writes up to the end of
/// what it may, and the base register stays.
#[test]
fn a_store_stops_at_the_end_of_the_region() {
    let region = (DATA, DATA + 0x1F, ANY, NORMAL);
    for (main, base, stored) in [
        (code(thumb_asm!(cpu = "cortex-m33", "stm r1!, {r2-r5}")), DATA + 0x18, [2, 3]),
        (code(thumb_asm!(cpu = "cortex-m33", "strd r2, r3, [r1], #8")), DATA + 0x1C, [0, 2]),
        // The first halfword of an unaligned word.
        (code(thumb_asm!(cpu = "cortex-m33", "str r2, [r1], #4")), DATA + 0x1E, [0, 2 << 16]),
    ] {
        let stack = (STACK_TOP - 0x100, STACK_TOP - 1, ANY, NORMAL);
        let mut m = protected(&main, ENABLE, &[CODE_REGION, stack, region]);
        m.cpu.r[1..6].copy_from_slice(&[base, 2, 3, 4, 5]);
        assert_eq!(mem_manage(&mut m), (DACCVIOL | MMARVALID, DATA + 0x20));
        assert_eq!([word(&m, DATA + 0x18), word(&m, DATA + 0x1C)], stored);
        assert_eq!((word(&m, DATA + 0x20), m.cpu.r[1]), (0, base));
    }
}

/// Section C2.4.76, LDM: an instruction that faults can run again, as its base
/// register is as before. The model leaves the others too.
#[test]
fn a_load_past_the_end_of_the_region_changes_no_register() {
    let region = (DATA, DATA + 0x1F, ANY, NORMAL);
    for main in [
        code(thumb_asm!(cpu = "cortex-m33", "ldm r1, {r1-r4}")),
        code(thumb_asm!(cpu = "cortex-m33", "ldrd r1, r2, [r1, #4]")),
        code(thumb_asm!(cpu = "cortex-m33", "ldr r2, [r1, #5]")),
    ] {
        let stack = (STACK_TOP - 0x100, STACK_TOP - 1, ANY, NORMAL);
        let mut m = protected(&main, ENABLE, &[CODE_REGION, stack, region]);
        let before = [DATA + 0x18, 2, 3, 4];
        m.cpu.r[1..5].copy_from_slice(&before);
        assert_eq!(mem_manage(&mut m), (DACCVIOL | MMARVALID, DATA + 0x20));
        assert_eq!(m.cpu.r[1..5], before);
    }
}

/// Sections D1.2.165, MAIR_ATTR, and B7.12, R_CSKG: "Any unaligned access to
/// Device memory generates an UNALIGNED UsageFault". The region says what is
/// Device memory. Section E2.1.419, ValidateAddress(): that comes before a
/// check of the permissions, but after one of whether a region matches.
#[test]
fn the_region_decides_what_is_device_memory() {
    for main in [
        code(thumb_asm!(cpu = "cortex-m33", "ldr r2, [r1, #1]")),
        code(thumb_asm!(cpu = "cortex-m33", "strh r2, [r1, #1]")),
    ] {
        let stack = (STACK_TOP - 0x100, STACK_TOP - 1, ANY, NORMAL);
        for ap in [ANY, READ_ONLY] {
            let device = (DATA, DATA + 0x1F, ap | XN, DEVICE);
            let mut m = protected(&main, ENABLE, &[CODE_REGION, stack, device]);
            m.cpu.r[1] = DATA;
            run_to(&mut m, handler(USAGE_FAULT));
            assert_eq!(peek(&mut m, CFSR), UNALIGNED);
        }
        let mut m = protected(&main, ENABLE, &[CODE_REGION, stack]);
        m.cpu.r[1] = DATA;
        assert_eq!(mem_manage(&mut m), (DACCVIOL | MMARVALID, DATA + 1));
        // Peripheral space as Normal memory: the access goes to the bus, where
        // nothing is.
        let normal = (0x4000_0000, 0x4000_001F, ANY, NORMAL);
        let mut m = protected(&main, ENABLE, &[CODE_REGION, stack, normal]);
        m.cpu.r[1] = 0x4000_0000;
        assert_eq!(run_to_fault(&mut m), ComponentFault::BadDataAddress { addr: 0x4000_0001 });
    }
}

/// 100230 0004-00 section C.8: "an unaligned access that spans a boundary
/// between different memory types is UNPREDICTABLE", and so is an LDM or STM
/// that does.
#[test]
fn an_access_to_normal_and_device_memory_is_unpredictable() {
    let with =
        [CODE_REGION, (DATA, DATA + 0x1F, ANY, NORMAL), (DATA + 0x20, DATA + 0x3F, ANY, DEVICE)];
    for main in [
        code(thumb_asm!(cpu = "cortex-m33", "ldr r2, [r1, #2]")),
        code(thumb_asm!(cpu = "cortex-m33", "stm r1, {r2-r3}")),
    ] {
        let mut m = protected(&main, ENABLE, &with);
        m.cpu.r[1] = DATA + 0x1C;
        let what = "an access to both Normal and Device memory";
        assert_eq!(run_to_fault(&mut m), ComponentFault::Unpredictable { pc: MAIN, what });
    }
}

/// Sections D1.2.165 and D1.2.171: reserved encodings of MPU_RBAR.SH and
/// MPU_MAIRn are UNPREDICTABLE, and MPU_MAIR1 is UNKNOWN until written. They
/// matter once an access hits the region. "For any type of Device memory", SH
/// "is ignored".
#[test]
fn a_reserved_attribute_is_unpredictable_once_used() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "ldr r2, [r3]\n ldr r2, [r1]"));
    let reserved = "an MPU region with a reserved encoding in MPU_MAIR";
    for (rbar, attributes, what) in [
        (ANY | 0b01 << 3, NORMAL, Some("an MPU region with the reserved MPU_RBAR.SH")),
        (ANY | 0b01 << 3, DEVICE, None),
        (ANY, 2 << 1, Some(reserved)),
        (ANY, 3 << 1, Some(reserved)),
        (
            ANY,
            4 << 1,
            Some("an MPU region with attributes from an MPU_MAIR that was never written"),
        ),
    ] {
        let region = (DATA, DATA + 0x1F, rbar, attributes);
        let mut m = protected(&main, ENABLE | PRIVDEFENA, &[region]);
        (m.cpu.r[1], m.cpu.r[3]) = (DATA, RAM_BASE);
        m.step().unwrap();
        match what {
            None => assert_eq!(m.step().map(|_| ()), Ok(())),
            Some(what) => {
                let fault = ComponentFault::Unpredictable { pc: MAIN + 2, what };
                assert_eq!(run_to_fault(&mut m), fault);
            }
        }
    }
}

/// 100230 0004-00 section C.8: "Any instruction fetch must only access Normal
/// memory. If it accesses Device memory, the result is UNPREDICTABLE."
#[test]
fn a_fetch_from_device_memory_without_xn_is_unpredictable() {
    let jump = code(thumb_asm!(cpu = "cortex-m33", "bx r1"));
    let region = (DATA, DATA + 0x1F, ANY, DEVICE);
    let mut m = protected(&jump, ENABLE | PRIVDEFENA, &[region]);
    m.cpu.r[1] = DATA | 1;
    let what = "a fetch from Device memory that is not Execute Never";
    assert_eq!(run_to_fault(&mut m), ComponentFault::Unpredictable { pc: DATA, what });
}

/// Section D1.2.168, HFNMIENA: at 0, "MPU disabled for these accesses", those
/// of the HardFault and NMI handlers and with FAULTMASK set.
#[test]
fn hfnmiena_applies_the_mpu_at_negative_priorities() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr faultmask, r3\n ldr r0, [r1]"));
    let with = [CODE_REGION, (STACK_TOP - 0x100, STACK_TOP - 1, ANY, NORMAL)];
    let mut m = protected(&main, ENABLE, &with);
    (m.cpu.r[1], m.cpu.r[3]) = (DATA, 1);
    run_to(&mut m, MAIN + 2 * main.len() as u32);
    // The fault escalates, and a HardFault cannot preempt.
    let mut m = protected(&main, ENABLE | HFNMIENA, &with);
    (m.cpu.r[1], m.cpu.r[3]) = (DATA, 1);
    assert!(matches!(run_to_fault(&mut m), ComponentFault::Lockup { .. }));
    for number in [NMI, HARD_FAULT] {
        for ctrl in [ENABLE, ENABLE | HFNMIENA] {
            let load = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
            // NMI by ICSR, and a HardFault by an SVC with PRIMASK set.
            let main = match number {
                NMI => code(thumb_asm!(cpu = "cortex-m33", "str r3, [r2]\n nop")),
                _ => code(thumb_asm!(cpu = "cortex-m33", "cpsid i\n svc #0")),
            };
            let mut m = machine_with_handlers(&main, &[(number, &load)]);
            regions(&mut m, ctrl, &with);
            m.cpu.r[1..4].copy_from_slice(&[DATA, ICSR, 1 << 31]);
            run_to(&mut m, OWN_HANDLERS);
            assert_eq!(m.step().is_ok(), ctrl == ENABLE, "{number} with {ctrl}");
        }
    }
}

/// Section B10.1, R_HBBJ: "Exception vector reads from the Vector Address Table
/// always use the system address map". The table is in no region here.
#[test]
fn vector_reads_are_not_checked() {
    let stack = (STACK_TOP - 0x100, STACK_TOP - 1, ANY, NORMAL);
    let mut m = protected(&svc(), ENABLE, &[CODE_REGION, stack]);
    run_to(&mut m, handler(SVCALL));
}

/// Section E2.1.394, Stack(): stacking where the MPU does not permit it raises
/// MSTKERR, without an address in MMFAR. SP goes to the frame (section
/// E2.1.335). Section E2.1.103, DerivedLateArrival(): the more urgent of the
/// two exceptions is taken, and the other stays pending.
#[test]
fn stacking_that_is_not_permitted_raises_mstkerr() {
    for (svcall, first, second) in [(0x80, MEM_MANAGE, SVCALL), (0, SVCALL, MEM_MANAGE)] {
        let read_only = (STACK_TOP - 0x100, STACK_TOP - 1, READ_ONLY, NORMAL);
        let mut m = protected(&svc(), ENABLE, &[CODE_REGION, read_only]);
        poke(&mut m, SHPR2, svcall << 24).unwrap();
        poke(&mut m, SHPR1, 0x40).unwrap();
        m.cpu.r[0] = 0x1234;
        run_to(&mut m, handler(first));
        assert_eq!(peek(&mut m, CFSR), MSTKERR);
        assert_eq!((m.cpu.sp(), m.cpu.lr), (STACK_TOP - 0x20, TO_THREAD));
        assert_eq!(stacked(&m, 0), 0);
        assert!(m.cpu.scs.nvic.is_pending(second));
    }
}

/// Section E2.1.394: "isPriv = CONTROL_NS.nPRIV == '0'", or in Handler mode.
/// Every word of the frame is checked, that of the floating-point state too
/// without lazy stacking.
#[test]
fn stacking_is_checked_as_the_code_interrupted() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n svc #0"));
    for (control, size, denied) in
        [(0, 0x20, false), (1, 0x20, true), (4, 0x68, false), (5, 0x68, true)]
    {
        let stack = (STACK_TOP - 0x100, STACK_TOP - 1, PRIVILEGED, NORMAL);
        let mut m = protected(&main, ENABLE, &[CODE_REGION, stack]);
        fpu_permit(&mut m);
        poke(&mut m, FPCCR, 1 << 31).unwrap();
        m.cpu.r[3] = control;
        run_to(&mut m, handler(if denied { MEM_MANAGE } else { SVCALL }));
        assert_eq!(peek(&mut m, CFSR), if denied { MSTKERR } else { 0 });
        assert_eq!(m.cpu.msp(), STACK_TOP - size);
    }
    // The floating-point state is above the region, and the basic frame in it.
    let low = (STACK_TOP - 0x100, STACK_TOP - 0x41, ANY, NORMAL);
    for (lspen, exception) in [(0, MEM_MANAGE), (1 << 30, SVCALL)] {
        let mut m = protected(&main, ENABLE, &[CODE_REGION, low]);
        fpu_permit(&mut m);
        poke(&mut m, FPCCR, 1 << 31 | lspen).unwrap();
        m.cpu.r[3] = 4;
        run_to(&mut m, handler(exception));
    }
}

/// Section E2.1.330, PopStack(): unstacking where the MPU does not permit it
/// raises MUNSTKERR. The handler is entered as by a tail-chain, with the frame
/// left on the stack (section E2.1.196). "All stack accesses are performed as
/// Unprivileged accesses if returning to Thread mode and CONTROL.nPRIV is 1".
#[test]
fn unstacking_that_is_not_permitted_raises_munstkerr() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "svc #0"));
    let give_up = code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n bx lr"));
    for (rbar, npriv, denied) in [
        (READ_ONLY, 0, false),
        (READ_ONLY, 1, false),
        (PRIVILEGED, 0, false),
        (PRIVILEGED, 1, true),
    ] {
        let mut m = machine_with_handlers(&main, &[(SVCALL, &give_up)]);
        poke(&mut m, SHCSR, MEMFAULTENA).unwrap();
        run_to(&mut m, OWN_HANDLERS);
        let stack = (STACK_TOP - 0x100, STACK_TOP - 1, rbar, NORMAL);
        regions(&mut m, ENABLE, &[CODE_REGION, stack]);
        m.cpu.r[3] = npriv;
        if denied {
            run_to(&mut m, handler(MEM_MANAGE));
            assert_eq!(peek(&mut m, CFSR), MUNSTKERR);
            assert_eq!((m.cpu.sp(), m.cpu.lr), (STACK_TOP - 0x20, TO_THREAD));
            assert!(!m.cpu.scs.nvic.is_active(SVCALL));
        } else {
            run_to(&mut m, MAIN + 2);
            assert_eq!(m.cpu.sp(), STACK_TOP);
        }
    }
}

/// Section E2.1.330: a return to Handler mode is privileged, whatever
/// CONTROL.nPRIV.
#[test]
fn unstacking_for_a_handler_is_privileged() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n svc #0"));
    let nested = code(thumb_asm!(cpu = "cortex-m33", "str r2, [r1]\n nop"));
    let mut m = machine_with_handlers(&main, &[(SVCALL, &nested), (NMI, &bx_lr())]);
    m.cpu.r[1..4].copy_from_slice(&[ICSR, 1 << 31, 1]);
    run_to(&mut m, OWN_HANDLERS + 0x100);
    let stack = (STACK_TOP - 0x100, STACK_TOP - 1, PRIVILEGED, NORMAL);
    regions(&mut m, ENABLE, &[CODE_REGION, stack]);
    run_to(&mut m, OWN_HANDLERS + 2);
}

/// Section E2.1.330: S0 to S15 and FPSCR are checked too, at 0x20 to 0x60 of
/// the frame.
#[test]
fn unstacking_the_floating_point_state_is_checked() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n svc #0"));
    for (above, denied) in [(0x04, false), (0x08, false), (0x20, true), (0x40, true)] {
        let mut m = machine_with_handlers(&main, &[(SVCALL, &bx_lr())]);
        poke(&mut m, SHCSR, MEMFAULTENA).unwrap();
        fpu_permit(&mut m);
        poke(&mut m, FPCCR, 1 << 31).unwrap();
        m.cpu.r[3] = 4;
        // The frame is at the start of 32 bytes.
        m.cpu.set_sp(STACK_TOP - 0x18);
        run_to(&mut m, OWN_HANDLERS);
        assert_eq!(m.cpu.sp(), STACK_TOP - 0x80);
        let stack = (STACK_TOP - 0x80, STACK_TOP - above - 1, ANY, NORMAL);
        regions(&mut m, ENABLE, &[CODE_REGION, stack]);
        let to = if denied { handler(MEM_MANAGE) } else { MAIN + 6 };
        run_to(&mut m, to);
        assert_eq!(peek(&mut m, CFSR), if denied { MUNSTKERR } else { 0 });
    }
}

/// The lazy save of [`lazy_save_denied`]: the FPU's use in the SVC handler.
fn lazy_machine(own: &[(u32, &[u16])]) -> M33 {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr control, r3\n svc #0"));
    let mut m = machine_with_handlers(&main, own);
    fpu_permit(&mut m);
    m.cpu.r[3] = 4;
    m
}

/// The stack, but for where the floating-point state of a frame at the top
/// goes.
const BELOW_STATE: Region = (STACK_TOP - 0x200, STACK_TOP - 0x61, ANY, NORMAL);

fn vmov() -> Vec<u16> {
    code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r1\n nop"))
}

/// Sections E2.1.331, PreserveFPState(), and E2.1.401,
/// TakePreserveFPException(): a lazy save that the MPU does not permit raises
/// MLSPERR. If MemManage preempts, the instruction is abandoned with LSPACT
/// set. The state needs no room in the frame of that exception.
#[test]
fn a_lazy_save_that_is_not_permitted_raises_mlsperr() {
    let mut m = lazy_machine(&[(SVCALL, &vmov())]);
    poke(&mut m, SHCSR, MEMFAULTENA).unwrap();
    poke(&mut m, SHPR2, 0x80 << 24).unwrap();
    run_to(&mut m, OWN_HANDLERS);
    regions(&mut m, ENABLE, &[CODE_REGION, BELOW_STATE]);
    let sp = m.cpu.sp();
    run_to(&mut m, handler(MEM_MANAGE));
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, HFSR)), (MLSPERR, 0));
    assert_eq!((stacked(&m, 6), m.cpu.sp()), (OWN_HANDLERS, sp - 0x20));
    assert_eq!(peek(&mut m, FPCCR) & 1, 1);
}

/// Section E2.1.331: FPSCR, the last word of the state, is checked too. With
/// [`Config::stop_on_hard_fault`], a HardFault stops the run.
#[test]
fn a_lazy_save_is_checked_up_to_fpscr() {
    for (last, denied) in [(0x3F, true), (0x5F, false)] {
        let main = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r1"));
        let mut m = machine(&main);
        fpu_permit(&mut m);
        poke(&mut m, FPCCR + 4, DATA).unwrap();
        poke(&mut m, FPCCR, 0xC000_0000 | 1 << 4 | 1).unwrap();
        regions(
            &mut m,
            ENABLE,
            &[(FLASH_BASE, FLASH_BASE + 0xFF, READ_ONLY, NORMAL), (DATA, DATA + last, ANY, NORMAL)],
        );
        match finish(m, &main) {
            Ok(_) => assert!(!denied),
            Err(ComponentFault::HardFault { pc: CODE, why }) => {
                assert!(denied && why.contains("lazy save"), "{why}");
            }
            Err(fault) => panic!("{fault:?}"),
        }
    }
}

/// Section E2.1.401: a MemManage fault that does not preempt is "pending so it
/// will be taken after the current handler returns", and the instruction runs.
#[test]
fn a_mem_manage_of_a_lazy_save_waits_for_a_more_urgent_handler() {
    let mut m = lazy_machine(&[(SVCALL, &vmov())]);
    poke(&mut m, SHCSR, MEMFAULTENA).unwrap();
    poke(&mut m, SHPR1, 0x80).unwrap();
    run_to(&mut m, OWN_HANDLERS);
    regions(&mut m, ENABLE, &[CODE_REGION, BELOW_STATE]);
    m.cpu.r[1] = 0x1234;
    run_to(&mut m, OWN_HANDLERS + 4);
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, FPCCR) & 1), (MLSPERR, 0));
    assert_eq!(m.cpu.s[0], 0x1234);
    assert!(m.cpu.scs.nvic.is_pending(MEM_MANAGE));
}

/// Section E2.1.401: "escalate = fpccr.MMRDY == '0'". MemManage was disabled at
/// the exception entry, so it is a HardFault.
#[test]
fn a_mem_manage_of_a_lazy_save_escalates_by_mmrdy() {
    let mut m = lazy_machine(&[(SVCALL, &vmov())]);
    run_to(&mut m, OWN_HANDLERS);
    regions(&mut m, ENABLE, &[CODE_REGION, BELOW_STATE]);
    poke(&mut m, SHCSR, MEMFAULTENA | 1 << 7).unwrap();
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, HFSR)), (MLSPERR, FORCED));
    // With MemManage disabled since, no document says what happens.
    let mut m = lazy_machine(&[(SVCALL, &vmov())]);
    poke(&mut m, SHCSR, MEMFAULTENA).unwrap();
    run_to(&mut m, OWN_HANDLERS);
    regions(&mut m, ENABLE, &[CODE_REGION, BELOW_STATE]);
    poke(&mut m, SHCSR, 1 << 7).unwrap();
    assert!(matches!(run_to_fault(&mut m), ComponentFault::Unsupported { .. }));
}

/// Section E2.1.262, IsReqExcPriNeg(): a lazy save goes by FPCCR.HFRDY, and not
/// by what runs. HFRDY is clear for a state that code with FAULTMASK left,
/// whose accesses the MPU does not check without HFNMIENA. With it, the core
/// locks up, as no HardFault could be taken (section E2.1.401).
#[test]
fn a_lazy_save_is_checked_at_the_priority_of_its_code() {
    for (ctrl, hfrdy) in [(ENABLE, 1 << 4), (ENABLE, 0), (ENABLE | HFNMIENA, 0)] {
        let mut m = lazy_machine(&[(SVCALL, &vmov())]);
        poke(&mut m, SHCSR, MEMFAULTENA).unwrap();
        run_to(&mut m, OWN_HANDLERS);
        regions(&mut m, ctrl, &[CODE_REGION, BELOW_STATE]);
        let fpccr = peek(&mut m, FPCCR) & !(0x7F << 4);
        poke(&mut m, FPCCR, fpccr | hfrdy).unwrap();
        // The handler itself runs at a negative priority.
        m.cpu.special_register_write(FAULTMASK, 1);
        match (ctrl, hfrdy) {
            (ENABLE, 0) => {
                run_to(&mut m, OWN_HANDLERS + 4);
                assert_eq!(peek(&mut m, CFSR), 0);
            }
            (_, 0) => assert!(matches!(run_to_fault(&mut m), ComponentFault::Lockup { .. })),
            // The HardFault waits for the handler to return.
            _ => {
                run_to(&mut m, OWN_HANDLERS + 4);
                assert_eq!((peek(&mut m, CFSR), peek(&mut m, HFSR)), (MLSPERR, FORCED));
                assert!(m.cpu.scs.nvic.is_pending(HARD_FAULT));
            }
        }
    }
}

/// Section E2.1.331: the save is made with the privilege in FPCCR.USER, and not
/// with that of the code whose instruction needs it.
#[test]
fn a_lazy_save_is_checked_with_the_privilege_of_its_code() {
    for (user, denied) in [(0, false), (1 << 1, true)] {
        let mut m = lazy_machine(&[(SVCALL, &vmov())]);
        poke(&mut m, SHCSR, MEMFAULTENA).unwrap();
        poke(&mut m, SHPR2, 0x80 << 24).unwrap();
        run_to(&mut m, OWN_HANDLERS);
        let stack = (STACK_TOP - 0x200, STACK_TOP - 1, PRIVILEGED, NORMAL);
        regions(&mut m, ENABLE, &[CODE_REGION, stack]);
        let fpccr = peek(&mut m, FPCCR);
        poke(&mut m, FPCCR, fpccr | user).unwrap();
        run_to(&mut m, if denied { handler(MEM_MANAGE) } else { OWN_HANDLERS + 4 });
        assert_eq!(peek(&mut m, CFSR), if denied { MLSPERR } else { 0 });
    }
}

/// Section B9.3: an exclusive access to shareable Normal memory uses the chip's
/// global monitor, as with EXTEXCLALL.
#[test]
fn an_exclusive_access_to_shareable_memory_uses_the_global_monitor() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "ldrex r0, [r1]\n strex r2, r0, [r1]"));
    let global_monitor = Some(GlobalMonitor { first: 0, last: 0, granule: 16 });
    for (sh, status) in [(0b00, 0), (0b11, 1)] {
        let region = (DATA, DATA + 0x1F, ANY | sh << 3, NORMAL);
        let mut m = protected(&main, ENABLE | PRIVDEFENA, &[region]);
        m.cpu.config.global_monitor = global_monitor;
        m.cpu.r[1] = DATA;
        run_to(&mut m, MAIN + 8);
        assert_eq!(m.cpu.r[2], status);
    }
}

/// As above in a chip whose monitor has no model. The core's own does for the
/// rest.
#[test]
fn an_exclusive_access_to_shareable_memory_has_no_model() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "ldrex r0, [r1]\n strex r2, r0, [r1]"));
    for (sh, modelled) in [(0b00, true), (0b10, false), (0b11, false)] {
        let region = (DATA, DATA + 0x1F, ANY | sh << 3, NORMAL);
        let mut m = protected(&main, ENABLE | PRIVDEFENA, &[region]);
        (m.cpu.r[1], m.cpu.r[2]) = (DATA, 9);
        if modelled {
            run_to(&mut m, MAIN + 8);
            assert_eq!(m.cpu.r[2], 0);
        } else {
            let what = "an exclusive access to shareable memory";
            assert_eq!(run_to_fault(&mut m), ComponentFault::Unsupported { pc: MAIN, what });
        }
    }
}
