//! Unit tests of the floating-point extension's registers, loads, stores
//! and transfers, and of CPACR, FPCCR, FPCAR, FPDSCR and CONTROL.FPCA.
//!
//! Encodings are from DDI 0403E.e A6.5 to A6.7 tables A6-7 to A6-9, and
//! cycles from 100166 0001-04 table 7-1.

use super::*;
use crate::v7m::Config;

const CPACR: u32 = 0xE000_ED88;
const FPCCR: u32 = 0xE000_EF34;
const FPCAR: u32 = 0xE000_EF38;
const FPDSCR: u32 = 0xE000_EF3C;
const MVFR0: u32 = 0xE000_EF40;
const MVFR1: u32 = 0xE000_EF44;

/// CPACR with CP10 and CP11 permitting any use, or only privileged use.
const FULL_ACCESS: u32 = 0x00F0_0000;
const PRIVILEGED_ACCESS: u32 = 0x0050_0000;

const ASPEN: u32 = 1 << 31;
const LSPEN: u32 = 1 << 30;

/// Where the tests keep data in RAM.
const DATA: u32 = RAM_BASE + 0x100;

/// Write a System Control Space register as a debugger would, without
/// running an instruction.
fn poke_scs(m: &mut M4, addr: u32, value: u32) {
    m.cpu.scs.write(addr - scs::BASE, Size::Word, value, 0, 0).unwrap();
}

/// Read a System Control Space register as a debugger would.
fn peek_scs(m: &mut M4, addr: u32) -> u32 {
    m.cpu.scs.read(addr - scs::BASE, Size::Word, 0, 0).unwrap()
}

/// Let any code use the FPU.
fn enable_fpu(m: &mut M4) {
    poke_scs(m, CPACR, FULL_ACCESS);
}

/// The FPU's registers reset as the Cortex-M4 TRM gives: CPACR denies
/// access, FPCCR has ASPEN and LSPEN set, and MVFR0 and MVFR1 give
/// FPv4-SP's features. FPCAR, FPDSCR, FPSCR and CONTROL.FPCA are zero.
///
/// 100166 0001-04 table 7-4. PM0214 rev 10 sections 4.6.1, 4.6.3 and
/// 4.6.4 give CPACR, FPCAR and FPSCR as zero, where DDI 0403E.e tables B3-4
/// and B3-5 and A2.5.3 leave them unknown. No hardware test settles it.
#[test]
fn fpu_registers_reset_as_the_trm_gives() {
    let registers = [
        (CPACR, 0),
        (FPCCR, ASPEN | LSPEN),
        (FPCAR, 0),
        (FPDSCR, 0),
        (MVFR0, 0x1011_0021),
        (MVFR1, 0x1100_0011),
    ];
    for (addr, value) in registers {
        assert_eq!(read(addr), value, "{addr:#x}");
    }
    let m = machine(&[]);
    assert_eq!((m.cpu.fpscr, m.cpu.control()), (0, 0));
}

/// CPACR keeps CP10 and CP11, and its other fields read as zero. Different
/// values for the two are UNPREDICTABLE.
///
/// DDI 0403E.e B3.2.20. PM0214 rev 10 section 4.6.1.
#[test]
fn cpacr_keeps_only_cp10_and_cp11() {
    let mut m = write(CPACR, 0xFFFF_FFFF).unwrap();
    assert_eq!(peek_scs(&mut m, CPACR), FULL_ACCESS);
    let what = "CPACR with CP10 and CP11 different";
    assert_eq!(
        write(CPACR, 0x0010_0000).err(),
        Some(ComponentFault::Unpredictable { pc: CODE, what })
    );
}

/// CPACR denies the FPU's use at reset, so a floating-point instruction
/// raises a NOCP UsageFault, as it does from unprivileged code where CPACR
/// permits only privileged use. CPACR's reserved value is UNPREDICTABLE.
///
/// DDI 0403E.e B1.6.3, CheckVFPEnabled(), and B3.2.20.
#[test]
fn cpacr_decides_who_may_use_the_fpu() {
    // VMOV s0, r0, after MSR CONTROL, r1 to drop privilege with r1 1.
    let program =
        code(thumb_asm!(cpu = "cortex-m4", ".fpu fpv4-sp-d16\n msr control, r1\n vmov s0, r0"));
    let nocp = "a floating-point instruction while CPACR denies access";
    let setup = |cpacr: u32, unprivileged: bool| {
        move |m: &mut M4| {
            poke_scs(m, CPACR, cpacr);
            m.cpu.r[0] = 0x3F80_0000;
            m.cpu.r[1] = u32::from(unprivileged);
        }
    };
    assert_eq!(hard_fault(&program, setup(0, false)), nocp);
    assert_eq!(hard_fault(&program, setup(PRIVILEGED_ACCESS, true)), nocp);
    for (cpacr, unprivileged) in [(PRIVILEGED_ACCESS, false), (FULL_ACCESS, true)] {
        assert_eq!(run(&program, setup(cpacr, unprivileged)).cpu.s[0], 0x3F80_0000);
    }
    let fault = fault(&program, setup(0x00A0_0000, false));
    let what = "a floating-point instruction with CPACR reserved";
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE + 4, what });
}

/// The core has no coprocessor but the FPU, CP10 and CP11, so the
/// instructions of any other raise a NOCP UsageFault.
///
/// DDI 0403E.e A5.3.18, "Note", and B3.2.20: "Of these, only CP10 and CP11
/// are implemented in the Armv7-M architecture profile".
#[test]
fn other_coprocessors_raise_nocp() {
    let program = code(thumb_asm!(cpu = "cortex-m4", "mcr p7, 0, r0, c0, c0, 0"));
    let why = "an instruction for a coprocessor the core does not have";
    assert_eq!(hard_fault(&program, enable_fpu), why);
}

/// Without the floating-point extension, CPACR's CP10 and CP11 read as
/// zero, FPCCR is reserved, the FPU's instructions raise NOCP UsageFaults,
/// and MSR leaves CONTROL.FPCA clear.
///
/// DDI 0403E.e B3.2.20: "If a coprocessor is not implemented, a write of
/// 0b01 or 0b11 to the corresponding CPACR field reads back as 0b00", B3.2.21
/// and B5.2.3.
#[test]
fn without_an_fpu_cp10_and_cp11_are_absent() {
    let config = Config { fpu: false, stop_on_hard_fault: true, ..Config::cortex_m4f() };
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        ".fpu fpv4-sp-d16\n str r0, [r1]\n ldr r2, [r1]\n msr control, r3\n vmov s0, r0"
    ));
    let mut m = Machine::with_v7m_config(config);
    let mut image = Vec::new();
    image.extend(STACK_TOP.to_le_bytes());
    image.extend((CODE | 1).to_le_bytes());
    image.extend(program.iter().flat_map(|h| h.to_le_bytes()));
    m.load(&[Segment { addr: FLASH_BASE, data: image }]).unwrap();
    m.reset().unwrap();
    m.cpu.r[..4].copy_from_slice(&[FULL_ACCESS, CPACR, 0, 4]);
    for _ in 0..3 {
        m.step().unwrap();
    }
    assert_eq!((m.cpu.r[2], m.cpu.control()), (0, 0));
    let fpccr = m.cpu.scs.read(FPCCR - scs::BASE, Size::Word, 0, 0);
    assert!(matches!(fpccr, Err(ComponentFault::Unmodelled { .. })), "{fpccr:?}");
    let why = "an instruction for a coprocessor the core does not have";
    assert_eq!(m.step(), Err(ComponentFault::HardFault { pc: CODE + 8, why }));
}

/// VMOV moves a word from a core register to an S register in 1 cycle and
/// back in 2, half of a D register in 1, and two words between two core
/// registers and two S registers or a D register in 2.
///
/// DDI 0403E.e A7.7.241 to A7.7.245. 100166 0001-04 table 7-1 gives 2 for a
/// word between a core register and an S register. A revision Y
/// STM32F303RET6 takes 1 from the core register.
#[test]
fn vmov_moves_words_between_core_and_fp_registers() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vmov s3, r1
            vmov r0, s3
            .inst.w 0xee222b10 @ vmov.32 d2[1], r2
            .inst.w 0xee323b10 @ vmov.32 r3, d2[1]
            vmov s6, s7, r1, r2
            vmov r4, r5, d3
        "
    ));
    let setup = |m: &mut M4| {
        enable_fpu(m);
        m.cpu.r[1] = 0x1111_1111;
        m.cpu.r[2] = 0x2222_2222;
    };
    assert_eq!(cycles(&program, setup), [1, 2, 1, 1, 2, 2]);
    let m = run(&program, setup);
    assert_eq!(m.cpu.s[3..8], [0x1111_1111, 0, 0x2222_2222, 0x1111_1111, 0x2222_2222]);
    assert_eq!(
        m.cpu.r[..6],
        [0x1111_1111, 0x1111_1111, 0x2222_2222, 0x2222_2222, 0x1111_1111, 0x2222_2222]
    );
}

/// VMSR writes FPSCR, and VMRS reads it into a core register, or its flags
/// into APSR's. Each takes 1 cycle. FPSCR's reserved bits are not
/// modelled.
///
/// DDI 0403E.e A2.5.3, A7.7.246 and A7.7.247. 100166 0001-04 table 7-1.
#[test]
fn vmrs_and_vmsr_move_fpscr() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        ".fpu fpv4-sp-d16\n vmsr fpscr, r1\n vmrs r0, fpscr\n vmrs APSR_nzcv, fpscr"
    ));
    let setup = |value: u32| {
        move |m: &mut M4| {
            enable_fpu(m);
            m.cpu.r[1] = value;
        }
    };
    assert_eq!(cycles(&program, setup(0xF7C0_009F)), [1, 1, 1]);
    let m = run(&program, setup(0xF7C0_009F));
    assert_eq!((m.cpu.fpscr, m.cpu.r[0], m.cpu.apsr), (0xF7C0_009F, 0xF7C0_009F, 0xF000_0000));
    let fault = fault(&program, setup(1 << 8));
    assert_eq!(fault, ComponentFault::Unmodelled { what: "FPSCR's reserved bits" });
}

/// VLDR moves an S register in 2 cycles and VSTR in 1, and both a D
/// register in 3, at an offset from a core register, or VLDR from the
/// word-aligned PC.
///
/// DDI 0403E.e A7.7.236 and A7.7.259. 100166 0001-04 table 7-1 gives VSTR.32
/// 2 cycles. A revision Y STM32F303RET6 takes 1, as for STR.
#[test]
fn vldr_and_vstr_move_one_register() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vstr s1, [r1, #4]
            vstr d1, [r1, #-8]
            vldr s4, [r1, #-4]
            vldr d3, [r1, #4]
        "
    ));
    let setup = |m: &mut M4| {
        enable_fpu(m);
        m.cpu.s[1..4].copy_from_slice(&[0x1111_1111, 0x2222_2222, 0x3333_3333]);
        m.cpu.r[1] = DATA;
    };
    assert_eq!(cycles(&program, setup), [1, 3, 2, 3]);
    let m = run(&program, setup);
    let words = [DATA - 8, DATA - 4, DATA + 4].map(|a| m.mem.peek(a, Size::Word).unwrap());
    assert_eq!(words, [0x2222_2222, 0x3333_3333, 0x1111_1111]);
    assert_eq!(m.cpu.s[4..8], [0x3333_3333, 0, 0x1111_1111, 0]);

    // The word is at CODE + 8, and the PC, CODE + 4, is word-aligned.
    let literal = code(thumb_asm!(
        cpu = "cortex-m4",
        ".fpu fpv4-sp-d16\n vldr s0, [pc, #4]\n b 1f\n nop\n .word 0x12345678\n 1:"
    ));
    assert_eq!(run(&literal, enable_fpu).cpu.s[0], 0x1234_5678);
}

/// The loads and stores of the floating-point extension raise an
/// UNALIGNED UsageFault at an address that is not word-aligned, even with
/// CCR.UNALIGN_TRP clear.
///
/// DDI 0403E.e A3.2.1.
#[test]
fn unaligned_fp_loads_and_stores_fault() {
    let program = code(thumb_asm!(cpu = "cortex-m4", ".fpu fpv4-sp-d16\n vldr s0, [r1]"));
    let why = "an unaligned floating-point load or store";
    let setup = |m: &mut M4| {
        enable_fpu(m);
        m.cpu.r[1] = DATA + 2;
    };
    assert_eq!(hard_fault(&program, setup), why);
}

/// VPUSH, VPOP, VLDM and VSTM move consecutive registers as consecutive
/// words in 1 cycle and 1 a word, with S<2n> at the lower address of D<n>.
/// They write the base back where they say.
///
/// DDI 0403E.e A7.7.235, A7.7.251, A7.7.252 and A7.7.258. 100166 0001-04
/// table 7-1: "1+2*N, where N is the number of doubles" and "1+N, where N
/// is the number of floats".
#[test]
fn vpush_vpop_vldm_and_vstm_move_consecutive_registers() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vpush {d0-d1}
            vpop {s4-s7}
            vstmia r1!, {s0-s2}
            vldmdb r1!, {s8-s10}
            vldmia r1, {d6}
        "
    ));
    let setup = |m: &mut M4| {
        enable_fpu(m);
        m.cpu.s[..4].copy_from_slice(&[1, 2, 3, 4]);
        m.cpu.r[1] = DATA;
    };
    assert_eq!(cycles(&program, setup), [5, 5, 4, 4, 3]);
    let m = run(&program, setup);
    let pushed = [16, 12, 8, 4].map(|o| m.mem.peek(STACK_TOP - o, Size::Word).unwrap());
    assert_eq!(pushed, [1, 2, 3, 4]);
    assert_eq!((m.cpu.sp(), m.cpu.r[1]), (STACK_TOP, DATA));
    assert_eq!(m.cpu.s[4..14], [1, 2, 3, 4, 1, 2, 3, 0, 1, 2]);
}

/// With FPCCR.ASPEN set, as at reset, a floating-point instruction sets
/// CONTROL.FPCA, and FPSCR takes FPDSCR's fields, with the rest clear. One
/// with FPCA set leaves FPSCR as it is. With ASPEN clear, FPCA stays clear.
///
/// DDI 0403E.e B1.6.3, ExecuteFPCheck(), B3.2.21 and B3.2.23. The pseudocode
/// keeps FPSCR's other fields, but a revision Y STM32F303RET6 clears them.
#[test]
fn a_new_fp_context_sets_fpca_and_takes_fpdscr() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        ".fpu fpv4-sp-d16\n vmov s0, r0\n vmsr fpscr, r1\n vmov s1, r0\n mrs r2, control"
    ));
    let setup = |fpccr: u32| {
        move |m: &mut M4| {
            poke_scs(m, FPCCR, fpccr);
            poke_scs(m, FPDSCR, 0x07C0_0000);
            enable_fpu(m);
            m.cpu.fpscr = 0x9F;
        }
    };
    let mut m = machine(&program);
    setup(ASPEN | LSPEN)(&mut m);
    m.step().unwrap();
    assert_eq!((m.cpu.fpscr, m.cpu.control()), (0x07C0_0000, 4));
    let m = run(&program, setup(ASPEN | LSPEN));
    assert_eq!((m.cpu.fpscr, m.cpu.r[2]), (0, 4));
    let mut m = machine(&program);
    setup(LSPEN)(&mut m);
    m.step().unwrap();
    assert_eq!((m.cpu.fpscr, m.cpu.control()), (0x9F, 0));
}

/// MSR writes CONTROL.FPCA. Exception entry clears it, and so does the
/// return to a frame without room for the floating-point state.
///
/// DDI 0403E.e B5.2.3, B1.5.6, ExceptionTaken(): "CONTROL.FPCA = '0'", and
/// B1.5.8, PopStack(): "CONTROL.FPCA = NOT(EXC_RETURN<4>)".
#[test]
fn exceptions_clear_fpca() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            msr control, r4
            mrs r0, control
            msr control, r5
            svc #0
            b .
            .thumb_func
        svc:
            vmov s0, r0
            mrs r6, control
            bx lr
        "
    );
    let mut m = Machine::cortex_m4();
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    enable_fpu(&mut m);
    m.cpu.r[4] = 4;
    for _ in 0..7 {
        m.step().unwrap();
    }
    assert_eq!((m.cpu.r[0], m.cpu.r[6], m.cpu.control()), (4, 4, 0));
}

/// FPCCR keeps its fields, and its reserved bits are not modelled.
/// Changing ASPEN or LSPEN while
/// CPACR permits access to the FPU, or with CONTROL.FPCA set, is
/// UNPREDICTABLE. FPCAR keeps bits [31:3], and FPDSCR its fields.
///
/// DDI 0403E.e B3.2.21 to B3.2.23.
#[test]
fn fpccr_fpcar_and_fpdscr_keep_their_fields() {
    let mut m = write(FPCCR, 0xC000_017B).unwrap();
    assert_eq!(peek_scs(&mut m, FPCCR), 0xC000_017B);
    let what = "FPCCR's reserved bits";
    let reserved = ASPEN | LSPEN | 1 << 2;
    assert_eq!(write(FPCCR, reserved).err(), Some(ComponentFault::Unmodelled { what }));

    let program = code(thumb_asm!(cpu = "cortex-m4", "msr control, r2\n str r0, [r1]"));
    let setup = |cpacr: u32, control: u32| {
        move |m: &mut M4| {
            poke_scs(m, CPACR, cpacr);
            m.cpu.r[..3].copy_from_slice(&[LSPEN, FPCCR, control]);
        }
    };
    let what = "changing FPCCR.ASPEN or LSPEN while CPACR permits access to the FPU";
    let unpredictable = ComponentFault::Unpredictable { pc: CODE + 4, what };
    assert_eq!(fault(&program, setup(FULL_ACCESS, 0)), unpredictable);
    let what = "changing FPCCR.ASPEN or LSPEN with CONTROL.FPCA set";
    let unpredictable = ComponentFault::Unpredictable { pc: CODE + 4, what };
    assert_eq!(fault(&program, setup(0, 4)), unpredictable);

    let mut m = write(FPCAR, 0xFFFF_FFFF).unwrap();
    assert_eq!(peek_scs(&mut m, FPCAR), 0xFFFF_FFF8);
    let mut m = write(FPDSCR, 0x07C0_0000).unwrap();
    assert_eq!(peek_scs(&mut m, FPDSCR), 0x07C0_0000);
    let what = "FPDSCR's reserved bits";
    assert_eq!(write(FPDSCR, 1).err(), Some(ComponentFault::Unmodelled { what }));
}

/// FPv4-SP has no encodings with T set, no D16 to D31, and nothing in the
/// 64-bit transfers but VMOV.
///
/// DDI 0403E.e A6.4 to A6.7, and A2.5.2: "if n >= 16 &&
/// VFPSmallRegisterBank() then UNDEFINED".
#[test]
fn encodings_fpv4_sp_does_not_have_are_undefined() {
    // VSEL's space; VLDR d16, [r1]; VMOV r0, r1, d0 with bit 6 set.
    for program in [[0xFE00, 0x0A00], [0xEDD1, 0x0B00], [0xEC51, 0x0B50]] {
        assert_eq!(hard_fault(&program, enable_fpu), "an undefined instruction", "{program:04x?}");
    }
}

/// The FPU's transfers and loads and stores are UNPREDICTABLE with SP or
/// PC where they do not take them, with (0) bits set, or with no
/// registers to move.
///
/// DDI 0403E.e A7.7.235, A7.7.243, A7.7.246 and A7.7.259.
#[test]
fn fp_transfers_check_their_registers() {
    let cases: [([u16; 2], &str); 4] = [
        // VMOV s0, sp.
        ([0xEE00, 0xDA10], "VMOV with SP or PC"),
        // VLDMIA r1, with no registers.
        ([0xEC91, 0x0A00], "VLDM or VSTM of no registers, or past the last"),
        // VSTR s0, [pc].
        ([0xED8F, 0x0A00], "VSTR with PC as its base"),
        // VMRS r0 of system register 0.
        ([0xEEF0, 0x0A10], "VMRS or VMSR with a (0) or (1) bit wrong"),
    ];
    for (program, what) in cases {
        assert_eq!(fault(&program, enable_fpu), ComponentFault::Unpredictable { pc: CODE, what });
    }
}

const LSPACT: u32 = 1 << 0;
const USER: u32 = 1 << 1;
const THREAD: u32 = 1 << 3;
const HFRDY: u32 = 1 << 4;
const MMRDY: u32 = 1 << 5;
const BFRDY: u32 = 1 << 6;

/// A machine whose Thread mode, with CONTROL from r3, uses the FPU, sets
/// FPSCR from r4, makes room for a padding word, and calls SVC. The SVC handler
/// uses the FPU unless r2 is zero, and returns.
fn fp_context_machine(setup: impl FnOnce(&mut M4)) -> M4 {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            msr control, r3
            vmov s0, r0
            vmsr fpscr, r4
            sub sp, #4
            svc #0
            b .
            .thumb_func
        svc:
            cbz r2, 1f
            vmov s0, r1
        1:
            bx lr
        "
    );
    let mut m = Machine::cortex_m4();
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    setup(&mut m);
    enable_fpu(&mut m);
    m.cpu.s[..16].copy_from_slice(&std::array::from_fn::<u32, 16, _>(|i| i as u32 + 1));
    m.cpu.r[..5].copy_from_slice(&[0x1111, 0x2222, 1, 0, 0x9F]);
    m
}

/// The frame of the SVC in [`fp_context_machine`]: room for the basic and
/// floating-point state, 8-byte aligned below the padding word.
const FP_FRAME: u32 = STACK_TOP - 4 - 0x6C;

/// The words of a machine's memory from `addr`.
fn words<const N: usize>(m: &M4, addr: u32) -> [u32; N] {
    std::array::from_fn(|i| m.mem.peek(addr + 4 * i as u32, Size::Word).unwrap())
}

/// Without lazy stacking, an exception entry with CONTROL.FPCA set stacks
/// the extended frame: the basic frame, S0 to S15, FPSCR and a reserved
/// word, 8-byte aligned whatever CCR.STKALIGN says. EXC_RETURN has bit 4
/// clear. The entry takes 29 cycles. The return unstacks S0 to S15 and
/// FPSCR in 27, takes back the padding word, and sets FPCA again.
///
/// DDI 0403E.e B1.5.6, PushStack(), B1.5.7 figure B1-4, B1.5.8, PopStack(),
/// and table B1-9. 100166 0001-04 section 3.9.2: "this maximum latency is
/// increased to twenty nine cycles" and "the return from interrupt takes
/// twenty-seven cycles".
#[test]
fn an_fp_context_stacks_the_extended_frame() {
    let mut m = fp_context_machine(|m| {
        poke_scs(m, CCR, 0);
        poke_scs(m, FPCCR, ASPEN);
    });
    for _ in 0..4 {
        m.step().unwrap();
    }
    assert_eq!(m.step().unwrap(), 29);
    assert_eq!((m.cpu.msp(), m.cpu.lr, m.cpu.control()), (FP_FRAME, 0xFFFF_FFE9, 0));
    assert_eq!(m.mem.peek(FP_FRAME + 0x1C, Size::Word).unwrap() >> 9 & 1, 1);
    let mut stacked = [0x1111, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 0x9F].to_vec();
    stacked.push(0);
    assert_eq!(words::<18>(&m, FP_FRAME + 0x20).to_vec(), stacked);
    m.step().unwrap();
    m.step().unwrap();
    assert_eq!(m.cpu.s[0], 0x2222);
    assert_eq!(m.step().unwrap(), 27);
    assert_eq!((m.cpu.s[0], m.cpu.fpscr, m.cpu.control()), (0x1111, 0x9F, 4));
    assert_eq!(m.cpu.msp(), STACK_TOP - 4);
}

/// With lazy stacking, as at reset, an exception entry with CONTROL.FPCA
/// set makes room for the floating-point state in 12 cycles, and leaves it
/// to a lazy save: FPCAR points at the room for S0, and FPCCR.LSPACT is
/// set. The handler's first floating-point instruction saves the state
/// first, in 19 cycles, and runs once that is done. The return unstacks it.
///
/// DDI 0403E.e B1.5.6, UpdateFPCCR(), B1.5.7, "Lazy context save of FP
/// state", B1.6.3, ExecuteFPCheck() and PreserveFPState(), and B3.2.22.
/// 100166 0001-04 table 7-4 for FPCCR's reset value. It gives no cycles
/// for the save: 19 are those of a revision Y STM32F303RET6.
#[test]
fn lazy_stacking_saves_the_fp_state_on_first_use() {
    let mut m = fp_context_machine(|_| {});
    for _ in 0..4 {
        m.step().unwrap();
    }
    assert_eq!(m.step().unwrap(), 12);
    assert_eq!((m.cpu.msp(), m.cpu.lr), (FP_FRAME, 0xFFFF_FFE9));
    let fpccr = ASPEN | LSPEN | LSPACT | THREAD | HFRDY;
    assert_eq!((peek_scs(&mut m, FPCCR), peek_scs(&mut m, FPCAR)), (fpccr, FP_FRAME + 0x20));
    assert_eq!(words::<17>(&m, FP_FRAME + 0x20), [0; 17]);
    m.step().unwrap();
    let handler = m.cpu.pc;
    assert_eq!(m.step().unwrap(), 19);
    assert_eq!((m.cpu.pc, m.cpu.s[0]), (handler, 0x1111));
    assert_eq!(peek_scs(&mut m, FPCCR) & LSPACT, 0);
    assert_eq!(
        words::<17>(&m, FP_FRAME + 0x20),
        [0x1111, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 0x9F]
    );
    m.step().unwrap();
    assert_eq!(m.cpu.s[0], 0x2222);
    assert_eq!(m.step().unwrap(), 27);
    assert_eq!((m.cpu.s[0], m.cpu.control(), m.cpu.msp()), (0x1111, 4, STACK_TOP - 4));
}

/// A handler that returns without a floating-point instruction leaves the
/// lazy save undone: the return clears FPCCR.LSPACT, leaves the state in
/// the registers, and takes 10 cycles.
///
/// DDI 0403E.e B1.5.8, PopStack(): "if FPCCR.LSPACT == '1' then
/// FPCCR.LSPACT = '0'". 100166 0001-04 section 3.9.2.
#[test]
fn a_return_before_the_lazy_save_leaves_the_fp_state() {
    let mut m = fp_context_machine(|_| {});
    m.cpu.r[2] = 0;
    for _ in 0..6 {
        m.step().unwrap();
    }
    m.cpu.s[1] = 0x3333;
    assert_eq!(m.step().unwrap(), 10);
    assert_eq!((m.cpu.s[0], m.cpu.s[1], m.cpu.control()), (0x1111, 0x3333, 4));
    assert_eq!(peek_scs(&mut m, FPCCR) & LSPACT, 0);
    assert_eq!(words::<17>(&m, FP_FRAME + 0x20), [0; 17]);
}

/// UpdateFPCCR() records that the code was unprivileged, in Thread mode,
/// and at a priority at which HardFault, and MemManage and BusFault where
/// enabled, could have been taken.
///
/// DDI 0403E.e B1.5.6, UpdateFPCCR(), and B3.2.21.
#[test]
fn lazy_stacking_records_who_was_running() {
    let mut m = fp_context_machine(|m| poke_scs(m, SHCSR, 3 << 16));
    m.cpu.r[3] = 1;
    for _ in 0..5 {
        m.step().unwrap();
    }
    let fpccr = ASPEN | LSPEN | LSPACT | USER | THREAD | HFRDY | MMRDY | BFRDY;
    assert_eq!(peek_scs(&mut m, FPCCR), fpccr);
}

/// On a core without the FP extension, EXC_RETURN bit 4 is reserved, and a
/// return with it clear is UNPREDICTABLE.
///
/// DDI 0403E.e B1.5.8: "Bit[4], if the processor does not implement the FP
/// extension: Reserved, SBOP".
#[test]
fn exc_return_bit_4_clear_without_an_fpu_is_unpredictable() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            svc #0
            .thumb_func
        svc:
            mvn r0, #0x16
            bx r0
        "
    );
    let config = Config { fpu: false, stop_on_hard_fault: true, ..Config::cortex_m4f() };
    let mut m = Machine::with_v7m_config(config);
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    m.step().unwrap();
    m.step().unwrap();
    let fault = m.step().unwrap_err();
    assert!(
        matches!(fault, ComponentFault::Unpredictable { what, .. } if what.contains("bit 4")),
        "{fault:?}"
    );
}

/// VLDR and VSTR of an S register pipeline after a load as LDR and STR do,
/// and leave a load for the next to pipeline with. Those of a D register
/// do neither.
///
/// 100166 0001-04 section 3.3.3 names only LDR and STR. The cycles are those
/// of a revision Y STM32F303RET6.
#[test]
fn vldr_and_vstr_of_a_word_pipeline_as_ldr_and_str() {
    for (program, expected) in [
        (
            code(thumb_asm!(
                cpu = "cortex-m4",
                ".fpu fpv4-sp-d16\n ldr r0, [r1]\n vldr s0, [r1, #4]"
            )),
            [2, 1],
        ),
        (
            code(thumb_asm!(
                cpu = "cortex-m4",
                ".fpu fpv4-sp-d16\n ldr r0, [r1]\n vstr s0, [r1, #4]"
            )),
            [2, 0],
        ),
        (
            code(thumb_asm!(
                cpu = "cortex-m4",
                ".fpu fpv4-sp-d16\n vldr s0, [r1]\n ldr r0, [r1, #4]"
            )),
            [2, 1],
        ),
        (
            code(thumb_asm!(
                cpu = "cortex-m4",
                ".fpu fpv4-sp-d16\n ldr r0, [r1]\n vldr d0, [r1, #8]"
            )),
            [2, 3],
        ),
        (
            code(thumb_asm!(
                cpu = "cortex-m4",
                ".fpu fpv4-sp-d16\n vldr d0, [r1]\n ldr r0, [r1, #8]"
            )),
            [3, 2],
        ),
    ] {
        let setup = |m: &mut M4| {
            enable_fpu(m);
            m.cpu.r[1] = DATA;
        };
        assert_eq!(cycles(&program, setup), expected, "{program:x?}");
    }
}

/// A NOP right after VLDR of a single register takes no cycle, and after VLDR
/// of a double one it takes its own.
///
/// 100166 0001-04 does not say. The cycles are those of an STM32F411RET6
/// without wait states.
#[test]
fn a_nop_after_vldr_of_a_word_takes_no_cycle() {
    let setup = |m: &mut M4| {
        enable_fpu(m);
        m.cpu.r[1] = RAM_BASE;
    };
    let word = code(thumb_asm!(cpu = "cortex-m4", ".fpu fpv4-sp-d16\n vldr s0, [r1]\n nop"));
    let double = code(thumb_asm!(cpu = "cortex-m4", ".fpu fpv4-sp-d16\n vldr d0, [r1]\n nop"));
    assert_eq!(cycles(&word, setup), [2, 0]);
    assert_eq!(cycles(&double, setup), [3, 1]);
}
