//! Unit tests of the cycles that 100166 0001-04 table 3-1 leaves open, as a
//! revision Y STM32F303RET6 on a NUCLEO-F303RE takes them. It was timed with
//! DWT_CYCCNT, running from flash at 8 MHz with no wait states.

use super::*;

/// The cycles of `udiv r0, r1, r2`, or SDIV, with `dividend` and `divisor`.
fn division(signed: bool, dividend: u32, divisor: u32) -> u32 {
    let code = if signed {
        code(thumb_asm!(cpu = "cortex-m4", "sdiv r0, r1, r2"))
    } else {
        code(thumb_asm!(cpu = "cortex-m4", "udiv r0, r1, r2"))
    };
    let [cycles] = cycles(&code, |m| m.cpu.r[1..3].copy_from_slice(&[dividend, divisor]))[..]
    else {
        panic!("one instruction")
    };
    cycles
}

/// A division with an operand of 0 takes 2 cycles, the fewest table 3-1
/// gives.
///
/// 100166 0001-04 table 3-1 gives SDIV and UDIV "2-12" cycles.
#[test]
fn a_division_with_an_operand_of_0_takes_2_cycles() {
    let cases = [(false, 0, 5), (false, 5, 0), (true, 0, u32::MAX), (true, 5, 0)];
    assert_eq!(cases.map(|(signed, n, d)| division(signed, n, d)), [2; 4]);
}

/// A division takes 4 cycles and a cycle for each 4 bits that its quotient
/// may have, as the leading zeros of its operands give them, up to 12.
///
/// 100166 0001-04 table 3-1: "Division operations use early termination to
/// minimize the number of cycles required based on the number of leading
/// ones and zeroes in the input operands." The count is that of a revision Y
/// STM32F303RET6.
#[test]
fn a_division_takes_a_cycle_for_each_4_bits_of_its_quotient() {
    let cases = [
        (0xF, 1, 5),
        (0x1F, 1, 6),
        (0x1234, 0x1234, 5),
        (0xFFFF, 0xFF, 7),
        (0x100_0000, 3, 10),
        (0xFFFF_FFFF, 1, 12),
        (0xFFFF_FFFF, 0x10, 11),
    ];
    let cycles = cases.map(|(n, d, _)| division(false, n, d));
    assert_eq!(cycles, cases.map(|(_, _, cycles)| cycles));
}

/// A division whose divisor has as many leading zeros as its dividend or
/// fewer, and more bits, takes 3 cycles.
///
/// 100166 0001-04 table 3-1. The count is that of a revision Y
/// STM32F303RET6.
#[test]
fn a_division_by_a_longer_divisor_takes_3_cycles() {
    let cases = [(7, 8), (1, u32::MAX), (0x7FFF_FFFF, 0x8000_0000)];
    assert_eq!(cases.map(|(n, d)| division(false, n, d)), [3; 3]);
}

/// SDIV sizes its dividend by its magnitude, but a negative divisor by its
/// ones' complement: 1 / -2 takes as long as 1 / 1.
///
/// 100166 0001-04 table 3-1. The counts are those of a revision Y
/// STM32F303RET6.
#[test]
fn sdiv_sizes_a_negative_divisor_by_its_ones_complement() {
    let cases = [
        (-1, 1, 5),
        (1, -2, 5),
        (-4, -4, 5),
        (0x7FFF_FFFF, i32::MIN, 5),
        (16, i32::MIN, 3),
        (0x0FFF_FFFF, -1, 12),
        (0x0FFF_FFFF, 1, 11),
        (i32::MIN, -1, 12),
    ];
    let cycles = cases.map(|(n, d, _)| division(true, n as u32, d as u32));
    assert_eq!(cycles, cases.map(|(_, _, cycles)| cycles));
}

/// BX, BLX and MOV PC through LR take 1+P with P 1, through any other
/// register with P 2.
///
/// 100166 0001-04 table 3-1 gives P 1 to 3, "depending on the alignment and
/// width of the target instruction, and whether the processor manages to
/// speculate the address early". P is that of a revision Y STM32F303RET6.
#[test]
fn a_branch_through_lr_takes_a_cycle_less_than_through_another_register() {
    let bx_lr = code(thumb_asm!(cpu = "cortex-m4", "bx lr"));
    let bx_r0 = code(thumb_asm!(cpu = "cortex-m4", "bx r0"));
    let mov_lr = code(thumb_asm!(cpu = "cortex-m4", "mov pc, lr"));
    let mov_r0 = code(thumb_asm!(cpu = "cortex-m4", "mov pc, r0"));
    let totals = [bx_lr, bx_r0, mov_lr, mov_r0].map(|code| {
        let target = end(&code) | 1;
        cycles(&code, |m| (m.cpu.lr, m.cpu.r[0]) = (target, target))
    });
    assert_eq!(totals, [[2], [3], [2], [3]]);
}

/// A branch through LR takes a cycle more right after an instruction that
/// wrote LR, unless that branched there, as BL does.
///
/// 100166 0001-04 table 3-1. The cycles are those of a revision Y
/// STM32F303RET6.
#[test]
fn a_branch_through_lr_just_written_takes_a_cycle_more() {
    let just = code(thumb_asm!(cpu = "cortex-m4", "mov lr, r0\n bx lr"));
    let between = code(thumb_asm!(cpu = "cortex-m4", "mov lr, r0\n nop\n bx lr"));
    let bl = code(thumb_asm!(cpu = "cortex-m4", "bl 1f\n b 2f\n 1: bx lr\n 2:"));
    assert_eq!(cycles(&just, |m| m.cpu.r[0] = end(&just) | 1), [1, 3]);
    assert_eq!(cycles(&between, |m| m.cpu.r[0] = end(&between) | 1), [1, 1, 2]);
    assert_eq!(cycles(&bl, |_| {}), [2, 2, 2]);
}

/// A 32-bit instruction at a halfword address that a branch lands on takes
/// a cycle more. One at a word address does not, nor a 16-bit one.
///
/// 100166 0001-04 table 3-1: P depends on "the alignment and width of the
/// target instruction". The cycles are those of a revision Y STM32F303RET6.
#[test]
fn a_32_bit_instruction_at_a_halfword_after_a_branch_takes_a_cycle_more() {
    // The code starts at a word address.
    let halfword = code(thumb_asm!(cpu = "cortex-m4", "b 1f\n 1: mov.w r0, r1"));
    let word = code(thumb_asm!(cpu = "cortex-m4", "b.w 1f\n 1: mov.w r0, r1"));
    let narrow = code(thumb_asm!(cpu = "cortex-m4", "b 1f\n 1: mov r0, r1"));
    let totals = [halfword, word, narrow].map(|code| cycles(&code, |_| {}));
    assert_eq!(totals, [[2, 2], [2, 1], [2, 1]]);
}

/// IT folds onto the 16-bit data processing instruction before it, and
/// takes no cycle.
///
/// 100166 0001-04 table 3-1: "IT instructions can be folded onto a preceding
/// 16-bit Thumb instruction". Which ones are those of a revision Y
/// STM32F303RET6.
#[test]
fn it_folds_onto_16_bit_data_processing() {
    for code in [
        code(thumb_asm!(cpu = "cortex-m4", "movs r0, #0\n it eq\n moveq r1, #1")),
        code(thumb_asm!(cpu = "cortex-m4", "cmp r0, r8\n it eq\n moveq r1, #1")),
        code(thumb_asm!(cpu = "cortex-m4", "add r2, sp, #4\n it eq\n moveq r1, #1")),
        code(thumb_asm!(cpu = "cortex-m4", "uxth r2, r3\n it eq\n moveq r1, #1")),
        code(thumb_asm!(cpu = "cortex-m4", "nop\n it eq\n moveq r1, #1")),
    ] {
        assert_eq!(cycles(&code, |_| {}), [1, 0, 1], "{code:x?}");
    }
}

/// IT takes a cycle after a load, a store, MULS, ADD SP, CPS or a 32-bit
/// instruction, after an instruction in an IT block, and where a branch
/// lands on it.
///
/// 100166 0001-04 table 3-1. Where IT does not fold is that of a revision Y
/// STM32F303RET6.
#[test]
fn it_does_not_fold_onto_loads_stores_or_multiplies() {
    for (code, before) in [
        (code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r2]\n it eq\n moveq r1, #1")), 2),
        (code(thumb_asm!(cpu = "cortex-m4", "str r0, [r2]\n it eq\n moveq r1, #1")), 1),
        (code(thumb_asm!(cpu = "cortex-m4", "muls r0, r0\n it eq\n moveq r1, #1")), 1),
        (code(thumb_asm!(cpu = "cortex-m4", "add sp, #0\n it eq\n moveq r1, #1")), 1),
        (code(thumb_asm!(cpu = "cortex-m4", "cpsie i\n it eq\n moveq r1, #1")), 1),
        (code(thumb_asm!(cpu = "cortex-m4", "add.w r0, r0, #0\n it eq\n moveq r1, #1")), 1),
        (code(thumb_asm!(cpu = "cortex-m4", "b 1f\n 1: it eq\n moveq r1, #1")), 2),
    ] {
        assert_eq!(cycles(&code, |m| m.cpu.r[2] = RAM_BASE), [before, 1, 1], "{code:x?}");
    }
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "cmp r0, r0\n it eq\n moveq r1, #1\n it eq\n moveq r2, #1"
    ));
    assert_eq!(cycles(&code, |_| {}), [1, 0, 1, 1, 1]);
}

/// CPS and MSR take 2 cycles where PRIMASK, FAULTMASK or BASEPRI masks more
/// than it did, even with PRIMASK set, and 1 otherwise.
///
/// 100166 0001-04 table 3-1 gives MSR and CPS "1 or 2". Which is which is
/// that of a revision Y STM32F303RET6.
#[test]
fn cps_and_msr_take_2_cycles_where_they_mask_more() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        cpsid i
        cpsid i
        msr basepri, r0
        cpsie i
        msr basepri_max, r1
        msr basepri, r0
        msr basepri, r2
        cpsid f
        cpsie f
        msr primask, r3
        msr primask, r2
        "
    ));
    let setup = |m: &mut M4| m.cpu.r[..4].copy_from_slice(&[0x80, 0x40, 0, 1]);
    assert_eq!(cycles(&code, setup), [2, 1, 2, 1, 2, 1, 1, 2, 1, 2, 1]);
}

/// A machine that runs `main`, with PendSV and IRQ 0 going to a handler
/// that halts. IRQ 0 is enabled.
fn exception_machine(main: &[u8]) -> M4 {
    let mut m = Machine::cortex_m4();
    m.load(&parse_elf(main, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    // NVIC_ISER0, as a debugger would write it.
    m.cpu.scs.write(0x100, Size::Word, 1, 0, 0).unwrap();
    m
}

/// The cycles of each step of `m` until the core is in a handler.
fn steps_to_handler(m: &mut M4) -> Vec<u32> {
    let mut steps = Vec::new();
    while m.cpu.ipsr == 0 {
        steps.push(m.step().unwrap());
    }
    steps
}

/// A store to ICSR, NVIC_ISPRn or STIR that pends an exception requests it
/// in the cycle it starts. The handler's first instruction starts 12
/// cycles after that, so the entry takes the cycles of the store less.
///
/// 100166 0001-04 section 3.9.2 gives 12 cycles from the request to the
/// handler. Where the request comes is that of a revision Y STM32F303RET6.
#[test]
fn a_store_that_pends_an_exception_starts_its_handler_12_cycles_after_it() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 14
            .word handler
            .org 4 * 16
            .word handler
            .org 4 * 48
            .thumb_func
        main:
            str r7, [r5]
            b .
            .thumb_func
        handler:
            b .
        "
    );
    let cases = [(0xE000_ED04, 1 << 28, PENDSV), (0xE000_E200, 1, IRQ0), (STIR, 0, IRQ0)];
    for (addr, value, number) in cases {
        let mut m = exception_machine(elf);
        (m.cpu.r[5], m.cpu.r[7]) = (addr, value);
        let steps = steps_to_handler(&mut m);
        assert_eq!((steps.iter().sum::<u32>(), steps.len()), (12, 2), "{addr:#x}");
        assert_eq!(m.cpu.ipsr, number);
    }
}

/// An exception requested by a store more than 3 cycles before the
/// instruction boundary it is taken at, as when PRIMASK held it, takes 12
/// cycles from that boundary.
///
/// 100166 0001-04 section 3.9.2. The 3 cycles the core runs on for after
/// a request are those of a revision Y STM32F303RET6.
#[test]
fn an_exception_held_back_takes_12_cycles_from_the_boundary() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 14
            .word handler
            .org 4 * 48
            .thumb_func
        main:
            cpsid i
            str r7, [r5]
            nop
            nop
            nop
            cpsie i
            b .
            .thumb_func
        handler:
            b .
        "
    );
    let mut m = exception_machine(elf);
    (m.cpu.r[5], m.cpu.r[7]) = (0xE000_ED04, 1 << 28);
    let steps = steps_to_handler(&mut m);
    assert_eq!(steps.last(), Some(&12));
    assert_eq!(m.cpu.ipsr, PENDSV);
}

/// With lazy stacking off, the handler of an exception that a store pends
/// with CONTROL.FPCA set starts 29 cycles after the store starts.
///
/// 100166 0001-04 section 3.9.2 gives 29 cycles for an entry that stacks
/// the floating-point state. Where the request comes is that of a revision Y
/// STM32F303RET6.
#[test]
fn a_store_that_pends_an_exception_stacks_the_fp_state_29_cycles_after_it() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            .word 0x20003000, main
            .org 4 * 14
            .word handler
            .org 4 * 48
            .thumb_func
        main:
            vmov s0, r0
            str r7, [r5]
            b .
            .thumb_func
        handler:
            b .
        "
    );
    let mut m = exception_machine(elf);
    // FPCCR with ASPEN and not LSPEN, then CPACR with full access to CP10
    // and CP11.
    m.cpu.scs.write(0xF34, Size::Word, 1 << 31, 0, 0).unwrap();
    m.cpu.scs.write(0xD88, Size::Word, 0xF << 20, 0, 0).unwrap();
    (m.cpu.r[5], m.cpu.r[7]) = (0xE000_ED04, 1 << 28);
    let steps = steps_to_handler(&mut m);
    assert_eq!((steps[1..].iter().sum::<u32>(), steps.len()), (29, 3));
    assert_eq!(m.cpu.msp(), 0x2000_3000 - 0x68);
}
