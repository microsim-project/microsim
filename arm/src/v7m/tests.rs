//! Unit tests of the ARMv7-M core: cycle counts, the System Control Space,
//! and the instructions and features that must stop the run while they
//! are not modelled.
//!
//! Cycle counts cite the Cortex-M4 Technical Reference Manual, 100166
//! 0001-04, and the rest the ARMv7-M Architecture Reference Manual,
//! DDI 0403E.e.

use microsim_asm::thumb_asm;
use microsim_core::ComponentFault;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::Cpu;
use super::scs::exception::*;
use super::scs::{self, Masks, Scs};
use crate::Size;
use crate::alu::flag;
use crate::bare::{FLASH_BASE, Machine, RAM_BASE, RAM_SIZE};

const STACK_TOP: u32 = RAM_BASE + RAM_SIZE;
const CODE: u32 = FLASH_BASE + 8;

const ICTR: u32 = 0xE000_E004;
const ACTLR: u32 = 0xE000_E008;
const CPUID: u32 = 0xE000_ED00;
const VTOR: u32 = 0xE000_ED08;
const AIRCR: u32 = 0xE000_ED0C;
const CCR: u32 = 0xE000_ED14;
const SHPR1: u32 = 0xE000_ED18;
const SHPR3: u32 = 0xE000_ED20;
const SHCSR: u32 = 0xE000_ED24;
const STIR: u32 = 0xE000_EF00;

type M4 = Machine<Cpu>;

mod bit_band;
mod dsp;
mod faults;
mod fetch_unit;
mod fp;
mod fp_data_processing;
mod mpu;
mod pipeline;
mod timing;

/// The halfwords of a program from `thumb_asm!`. It is linked at the start
/// of flash and runs at [`CODE`], so it must not use its own absolute
/// addresses.
fn code(elf: &[u8]) -> Vec<u16> {
    let segments = elf_parse(elf, EM_ARM).unwrap();
    let [segment] = &segments[..] else { panic!("one segment of code") };
    assert_eq!(segment.addr, FLASH_BASE);
    segment.data.chunks(2).map(|h| u16::from_le_bytes([h[0], h[1]])).collect()
}

/// A machine with `code` right after the vector table, reset and ready.
fn machine(code: &[u16]) -> M4 {
    let mut image = Vec::new();
    image.extend(STACK_TOP.to_le_bytes());
    image.extend((CODE | 1).to_le_bytes());
    image.extend(code.iter().flat_map(|h| h.to_le_bytes()));
    // Halt after the code.
    image.extend(0xE7FEu16.to_le_bytes());
    let mut machine = Machine::cortex_m4();
    machine.load(&[Segment { addr: FLASH_BASE, data: image }]).unwrap();
    machine.reset().unwrap();
    machine
}

/// The end of `code`, where the machine halts.
fn end(code: &[u16]) -> u32 {
    CODE + 2 * code.len() as u32
}

/// The cycles each instruction of `code` takes, run in order.
fn cycles(code: &[u16], setup: impl FnOnce(&mut M4)) -> Vec<u32> {
    let mut machine = machine(code);
    setup(&mut machine);
    let mut result = Vec::new();
    while machine.cpu.pc != end(code) {
        let before = machine.cycles();
        machine.step().unwrap();
        result.push((machine.cycles() - before) as u32);
    }
    result
}

/// Run `code` after `setup` to its end.
fn run(code: &[u16], setup: impl FnOnce(&mut M4)) -> M4 {
    let mut machine = machine(code);
    setup(&mut machine);
    while machine.cpu.pc != end(code) {
        machine.step().unwrap();
    }
    machine
}

fn fault(code: &[u16], setup: impl FnOnce(&mut M4)) -> ComponentFault {
    let mut machine = machine(code);
    setup(&mut machine);
    loop {
        if let Err(fault) = machine.step() {
            return fault;
        }
        assert_ne!(machine.cpu.pc, end(code), "the code ran without a fault");
    }
}

/// What an unmodelled instruction's fault says it is.
fn unsupported(code: &[u16]) -> &'static str {
    match fault(code, |_| {}) {
        ComponentFault::Unsupported { pc, what } => {
            assert_eq!(pc, CODE);
            what
        }
        other => panic!("{other:?} is not an unsupported instruction"),
    }
}

/// Why the HardFault was raised that stopped the run.
fn hard_fault(code: &[u16], setup: impl FnOnce(&mut M4)) -> &'static str {
    match fault(code, setup) {
        ComponentFault::HardFault { why, .. } => why,
        other => panic!("{other:?} is not a HardFault"),
    }
}

/// Load the word at `addr` into r0.
fn read(addr: u32) -> u32 {
    let code = code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1]"));
    run(&code, |m| m.cpu.r[1] = addr).cpu.r[0]
}

/// What storing `value` at `addr` does.
fn write(addr: u32, value: u32) -> Result<M4, ComponentFault> {
    let code = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]"));
    let mut machine = machine(&code);
    machine.cpu.r[0] = value;
    machine.cpu.r[1] = addr;
    machine.step().map(|_| machine)
}

/// Reset takes the main stack pointer from word 0 of the vector table and the
/// entry point from word 1.
///
/// DDI 0403E.e B1.5.5, TakeReset().
#[test]
fn reset_takes_the_stack_pointer_and_entry_from_the_vector_table() {
    let machine = machine(&[]);
    assert_eq!(machine.cpu.sp(), STACK_TOP);
    assert_eq!(machine.cpu.msp(), STACK_TOP);
    assert_eq!(machine.cpu.pc, CODE);
}

/// The 16-bit instructions of ARMv6-M work as they do there.
#[test]
fn the_armv6m_instructions_run() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        movs r0, #200
        lsls r0, r0, #4
        subs r1, r0, #1
        muls r1, r0, r1
        push {r0, r1}
        pop {r2, r3}
        rev r4, r2
        sxtb r5, r0
        "
    ));
    let m = run(&code, |_| {});
    assert_eq!(m.cpu.r[..6], [3200, 3200 * 3199, 3200, 3200 * 3199, 0x800C_0000, 0xFFFF_FF80]);
    assert_eq!(m.cpu.sp(), STACK_TOP);
}

/// Data processing, multiplication, ADR, ADD SP, NOP and CPSIE take one
/// cycle each, and CPSID, which masks interrupts here, two.
///
/// 100166 0001-04 table 3-1. It gives CPS "1 or 2". A revision Y
/// STM32F303RET6 takes 2 for a CPS that masks more.
#[test]
fn data_processing_takes_one_cycle() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        movs r0, #1
        adds r0, r0, r1
        lsls r0, r0, #3
        muls r0, r1, r0
        mov r8, r0
        cmp r0, r8
        add r2, pc, #0      @ ADR
        add sp, #8
        nop
        cpsid i
        cpsie i
        "
    ));
    assert_eq!(cycles(&code, |_| {}), [1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 1]);
}

/// Loads take two cycles, and so do stores with a register offset. A store
/// with an immediate offset takes one.
///
/// 100166 0001-04 table 3-1 gives 2 for both, but section 3.3.3 says
/// "STR Rx,[Ry,#imm] is always one cycle". No hardware test settles it yet.
#[test]
fn loads_take_two_cycles_and_stores_with_an_immediate_offset_one() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        ldr r0, [r1, #0]
        nop
        ldrb r0, [r1, r2]
        nop
        str r0, [r1, #4]
        strh r0, [r1, #4]
        str r0, [r1, r2]
        str r0, [sp, #0]
        ldr r0, [sp, #0]
        "
    ));
    let setup = |m: &mut M4| {
        m.cpu.r[1] = RAM_BASE;
        m.cpu.r[2] = 8;
        m.cpu.set_sp(STACK_TOP - 8);
    };
    // The NOPs keep the loads from pipelining with what follows them, and
    // overlap with them: see `pipeline`.
    assert_eq!(cycles(&code, setup), [2, 0, 2, 0, 1, 1, 2, 1, 2]);
}

/// PUSH and POP take one cycle plus one per register, and three more for
/// the pipeline reload when POP loads the PC.
///
/// 100166 0001-04 table 3-1 gives 1+N, and 1+N+P with the PC. P is 1 to 3;
/// section 3.3.3 gives "three cycles for the pipeline reload" for LDR PC.
#[test]
fn push_and_pop_take_one_cycle_per_register() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        push {r0-r2, lr}
        pop {r0-r2}
        pop {pc}
        "
    ));
    let setup = |m: &mut M4| m.cpu.lr = end(&code) | 1;
    assert_eq!(cycles(&code, setup), [5, 4, 5]);
}

/// Taken branches take 1+P cycles, and a conditional branch not taken one.
/// P is 1 after B and BL, and 2 after BX through a register other than LR.
/// BL takes one more, as a 32-bit instruction at a halfword address that B
/// lands on.
///
/// 100166 0001-04 table 3-1: B, BL and BX take 1+P, B<cc> "1 or 1 + P",
/// with P 1 to 3. The values of P are those of a revision Y STM32F303RET6.
#[test]
fn taken_branches_take_two_cycles() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            b 1f
        1:  bl 2f
        2:  cmp r0, r0
            beq 3f
        3:  bne 3b
            mov r0, pc
            adds r0, #5
            bx r0
            udf #0
        "
    ));
    assert_eq!(cycles(&code, |_| {}), [2, 3, 1, 2, 1, 1, 1, 3]);
}

/// BL takes a 25-bit offset either way, and leaves the return address with
/// bit 0 set in LR.
///
/// DDI 0403E.e A7.7.18.
#[test]
fn bl_branches_and_links() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            bl 1f
            udf #0
        1:  bl 2f
            b 3f
        2:  bx lr
        3:
        "
    ));
    let m = run(&code, |_| {});
    assert_eq!(m.cpu.lr, (CODE + 10) | 1);
}

/// DSB and DMB take one cycle, with nothing to wait for. ISB takes one
/// plus a pipeline refill, 3 on an STM32F411RET6. MRS and MSR take one.
///
/// 100166 0001-04 table 3-1: barriers take 1+B, where "for DSB and DMB, the
/// minimum number of cycles is zero. For ISB, the minimum number of cycles
/// is equivalent to the number required for a pipeline refill". MRS and MSR
/// take "1 or 2"; the model takes 1.
#[test]
fn barriers_and_special_registers_take_their_cycles() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        dsb
        dmb
        isb
        mrs r0, primask
        msr primask, r0
        "
    ));
    assert_eq!(cycles(&code, |_| {}), [1, 1, 3, 1, 1]);
}

/// MRS of the PSR views gives the flags with APSR, the 9-bit exception
/// number with IPSR, and neither from EPSR.
///
/// DDI 0403E.e B5.2.2.
#[test]
fn mrs_reads_the_psr_views() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        mrs r0, apsr
        mrs r1, ipsr
        mrs r2, xpsr
        mrs r3, epsr
        mrs r4, control
        "
    ));
    let m = run(&code, |m| {
        m.cpu.apsr = 0xA000_0000;
        m.cpu.ipsr = 0x123;
    });
    assert_eq!(m.cpu.r[..5], [0xA000_0000, 0x123, 0xA000_0123, 0, 0]);
}

/// MSR to CONTROL sets the process stack for Thread mode, and an
/// unprivileged MSR to PRIMASK is ignored.
///
/// DDI 0403E.e B5.2.3.
#[test]
fn msr_writes_control_and_ignores_unprivileged_writes() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        msr psp, r1
        movs r0, #3
        msr control, r0
        isb
        msr primask, r0
        "
    ));
    let m = run(&code, |m| m.cpu.r[1] = RAM_BASE + 0x100);
    assert_eq!((m.cpu.control(), m.cpu.sp(), m.cpu.primask), (3, RAM_BASE + 0x100, false));
}

/// Each class of 32-bit instruction not modelled yet stops the run, naming
/// the class of DDI 0403E.e table A5-9.
#[test]
fn unmodelled_32_bit_instructions_name_their_class() {
    let cases: [(&[u8], &str); 2] = [
        // LDRH.W pc, [r0].
        (thumb_asm!(cpu = "cortex-m4", ".inst.w 0xf8b0f000"), "an unallocated memory hint"),
        (thumb_asm!(cpu = "cortex-m4", ".inst.w 0xf3af8005"), "an unallocated hint"),
    ];
    for (elf, what) in cases {
        assert_eq!(unsupported(&code(elf)), what);
    }
}

/// The 32-bit hints take 1 cycle. SEV.W sets the event that WFE.W then
/// takes instead of sleeping. CSDB and DBG do nothing here.
///
/// DDI 0403E.e table A5-14.
#[test]
fn wide_hints_take_one_cycle() {
    let code =
        code(thumb_asm!(cpu = "cortex-m4", "nop.w\n yield.w\n sev.w\n wfe.w\n csdb\n dbg #3"));
    let mut m = machine(&code);
    for _ in 0..6 {
        assert_eq!(m.step().unwrap(), 1);
    }
    assert!(!m.cpu.sleeping());
}

/// STREX stores, and writes 0 to its status register, only after a
/// Load-Exclusive, and leaves the monitor open: a second one writes 1 and
/// stores nothing, and so does one after CLREX. Each takes 2 cycles, CLREX
/// 1.
///
/// DDI 0403E.e A3.4.1, A7.7.23, A7.7.52 to A7.7.54 and A7.7.167 to
/// A7.7.169. 100166 0001-04 table 3-1.
#[test]
fn strex_stores_only_after_a_load_exclusive() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        ldrex r2, [r1]
        nop
        strex r3, r4, [r1]
        nop
        strex r5, r6, [r1]
        nop
        ldrexb r7, [r1]
        clrex
        strexb r8, r6, [r1]
        nop
        ldrexh r9, [r1]
        nop
        strexh r10, r6, [r1]
        "
    ));
    let setup = |m: &mut M4| {
        m.cpu.r[1] = RAM_BASE;
        m.cpu.r[4] = 0x1122_3344;
        m.cpu.r[6] = 0x5566;
        for r in [3, 5, 8, 10] {
            m.cpu.r[r] = 7;
        }
    };
    let m = run(&code, setup);
    assert_eq!((m.cpu.r[2], m.cpu.r[7], m.cpu.r[9]), (0, 0x44, 0x3344));
    assert_eq!([m.cpu.r[3], m.cpu.r[5], m.cpu.r[8], m.cpu.r[10]], [0, 1, 1, 0]);
    assert_eq!(m.mem.peek(RAM_BASE, Size::Word), Some(0x1122_5566));
    // The NOPs keep each from pipelining with the one before. One after LDREX,
    // or after STREX that stores, overlaps with it.
    assert_eq!(cycles(&code, setup), [2, 0, 2, 0, 2, 1, 2, 1, 2, 1, 2, 0, 2]);
}

/// The Cortex-M4's monitor holds no address: STREX to any address matches
/// the last LDREX.
///
/// 100166 0001-04 section 3.6: "treats any access as matching the address
/// of the previous LDREX".
#[test]
fn strex_to_another_address_matches_the_last_ldrex() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "ldrex r2, [r1]\n strex r3, r4, [r1, #8]"));
    let m = run(&code, |m| {
        m.cpu.r[1] = RAM_BASE;
        m.cpu.r[4] = 9;
    });
    assert_eq!(m.cpu.r[3], 0);
    assert_eq!(m.mem.peek(RAM_BASE + 8, Size::Word), Some(9));
}

/// STREX of another size than the Load-Exclusive before it is
/// UNPREDICTABLE, and an unaligned exclusive access raises an UNALIGNED
/// UsageFault, which escalates, whatever CCR.UNALIGN_TRP says.
///
/// DDI 0403E.e A3.4.5 and A3.2.1.
#[test]
fn mismatched_or_unaligned_exclusives_fault() {
    let mismatched = code(thumb_asm!(cpu = "cortex-m4", "ldrexb r2, [r1]\n strex r3, r4, [r1]"));
    let fault = fault(&mismatched, |m| m.cpu.r[1] = RAM_BASE);
    let what = "STREX of another size than the LDREX before it";
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE + 4, what });
    let unaligned = code(thumb_asm!(cpu = "cortex-m4", "ldrexh r0, [r1]"));
    let why = hard_fault(&unaligned, |m| m.cpu.r[1] = RAM_BASE + 1);
    assert_eq!(why, "an unaligned exclusive load or store");
}

/// Exception entry clears the local monitor, so a STREX after an
/// interrupting handler fails.
///
/// DDI 0403E.e B1.5.6, ExceptionTaken(), and B1.5.8.
#[test]
fn exception_entry_clears_the_monitor() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            ldrex r2, [r1]
            svc #0
            strex r3, r4, [r1]
            b .
            .thumb_func
        svc:
            bx lr
        "
    );
    let mut m = Machine::cortex_m4();
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    m.cpu.r[1] = RAM_BASE;
    for _ in 0..4 {
        m.step().unwrap();
    }
    assert_eq!(m.cpu.r[3], 1);
}

/// BASEPRI keeps only the priority bits the NVIC implements, four on the
/// STM32F303, and MRS reads it back. BASEPRI_MAX writes it only to raise
/// the priority it masks to, and never to clear it.
///
/// DDI 0403E.e B1.4.3, B5.2.2 and B5.2.3. PM0214 rev 10 section 2.1.3.
#[test]
fn basepri_max_only_raises_the_masked_priority() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        msr basepri, r0
        mrs r4, basepri
        msr basepri_max, r1
        mrs r5, basepri
        msr basepri_max, r2
        mrs r6, basepri
        msr basepri_max, r3
        mrs r7, basepri
        "
    ));
    let m = run(&program, |m| m.cpu.r[0..4].copy_from_slice(&[0x8F, 0xA0, 0x40, 0]));
    assert_eq!(m.cpu.r[4..8], [0x80, 0x80, 0x40, 0x40]);
}

/// CPSID f and MSR set FAULTMASK, and CPSIE f clears it. Any exception
/// return but from NMI clears it too.
///
/// DDI 0403E.e B5.2.1, B5.2.3 and B1.5.8.
#[test]
fn faultmask_is_cleared_by_cpsie_and_exception_return() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        cpsid f
        mrs r1, faultmask
        cpsie f
        mrs r2, faultmask
        msr faultmask, r0
        mrs r3, faultmask
        "
    ));
    let m = run(&program, |m| m.cpu.r[0] = 1);
    assert_eq!(m.cpu.r[1..4], [1, 0, 1]);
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
            mrs r0, faultmask
            b .
            .thumb_func
        svc:
            cpsid f
            bx lr
        "
    );
    let mut m = Machine::cortex_m4();
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    m.cpu.r[0] = 7;
    for _ in 0..4 {
        m.step().unwrap();
    }
    assert_eq!(m.cpu.r[0], 0);
}

/// The execution priority is the group priority of the most urgent active
/// exception, raised by the masks: BASEPRI to its group priority, PRIMASK
/// to 0 and FAULTMASK to -1.
///
/// DDI 0403E.e B1.5.4, ExecutionPriority().
#[test]
fn the_masks_raise_the_execution_priority() {
    let mut scs = Scs::new(super::Config::cortex_m4f());
    let none = Masks::default();
    assert_eq!(scs.nvic.execution_priority(none), 256);
    assert_eq!(scs.nvic.execution_priority(Masks { basepri: 0x70, ..none }), 0x70);
    assert_eq!(scs.nvic.execution_priority(Masks { basepri: 0x70, primask: true, ..none }), 0);
    assert_eq!(scs.nvic.execution_priority(Masks { primask: true, faultmask: true, ..none }), -1);
    // PRIGROUP 5: the group priority is bits [7:6].
    scs.write(0xD0C, Size::Word, 0x05FA_0500, 0, 0).unwrap();
    assert_eq!(scs.nvic.execution_priority(Masks { basepri: 0x70, ..none }), 0x40);
    scs.write(0x400, Size::Word, 0x70, 0, 0).unwrap();
    scs.nvic.activate(IRQ0);
    assert_eq!(scs.nvic.execution_priority(none), 0x40);
}

/// Only the group priority decides whether a pending exception preempts.
/// The subpriority sorts the pending exceptions of a group, and the
/// exception number those of one priority.
///
/// DDI 0403E.e B1.5.4 and table B1-7: "If multiple pending exceptions have the
/// same group priority, the exception processing logic uses the
/// subpriority field to resolve priority within the group".
#[test]
fn only_the_group_priority_preempts() {
    let mut scs = Scs::new(super::Config::cortex_m4f());
    let none = Masks::default();
    // PRIGROUP 5. IRQ 0 to 3: group 0x40 sub 0x30, group 0x40 sub 0x10,
    // group 0x80, and group 0x40 sub 0x10.
    scs.write(0xD0C, Size::Word, 0x05FA_0500, 0, 0).unwrap();
    scs.write(0x400, Size::Word, 0x5080_5070, 0, 0).unwrap();
    scs.write(0x100, Size::Word, 0xF, 0, 0).unwrap();
    scs.write(0x200, Size::Word, 0xF, 0, 0).unwrap();
    assert_eq!(scs.nvic.most_urgent_pending(), Some(IRQ0 + 1));
    scs.nvic.activate(IRQ0 + 1);
    assert_eq!(scs.nvic.most_urgent_pending(), Some(IRQ0 + 3));
    assert_eq!(scs.nvic.to_take(none), None);
    // BASEPRI masks by group too: 0x50 masks group 0x40.
    scs.nvic.deactivate(IRQ0 + 1);
    assert_eq!(scs.nvic.to_take(Masks { basepri: 0x50, ..none }), None);
    assert_eq!(scs.nvic.to_take(Masks { basepri: 0x80, ..none }), Some(IRQ0 + 3));
}

/// SHPR1 keeps the priorities of MemManage, BusFault and UsageFault, with
/// its reserved byte reading as zero.
///
/// DDI 0403E.e B3.2.10.
#[test]
fn shpr1_keeps_the_fault_priorities() {
    let program = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r1]"));
    let m = run(&program, |m| {
        m.cpu.r[0] = u32::MAX;
        m.cpu.r[1] = SHPR1;
    });
    assert_eq!(m.cpu.r[2], 0x00F0_F0F0);
    assert_eq!((4..7).map(|n| m.cpu.scs.nvic.priority(n)).collect::<Vec<_>>(), [0xF0; 3]);
}

/// STIR makes the external interrupt it names pending, if the chip has it.
/// It is write-only.
///
/// DDI 0403E.e B3.2.26 and table B3-6.
#[test]
fn stir_makes_an_interrupt_pending() {
    let program = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n str r2, [r1]"));
    let m = run(&program, |m| {
        m.cpu.r[0] = 3;
        m.cpu.r[1] = STIR;
        m.cpu.r[2] = 100;
    });
    assert!(m.cpu.scs.nvic.is_pending(IRQ0 + 3));
    assert!(!m.cpu.scs.nvic.is_pending(IRQ0 + 100));
    let what = "a read of STIR, which is write-only";
    assert_eq!(
        fault(&code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1]")), |m| m.cpu.r[1] = STIR),
        ComponentFault::Unmodelled { what }
    );
}

/// Unprivileged, CPS does nothing and MRS reads the masks as zero.
///
/// DDI 0403E.e B5.2.1 and B5.2.2.
#[test]
fn unprivileged_code_cannot_see_or_change_the_masks() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "cpsid i\n movs r0, #1\n msr control, r0\n cpsid f\n cpsie i\n mrs r1, primask"
    ));
    let m = run(&code, |m| m.cpu.r[1] = 7);
    assert_eq!(m.cpu.r[1], 0);
    assert!(m.cpu.primask);
}

/// UDF, in either width, and BKPT without a debugger raise a HardFault: an
/// UNDEFINSTR UsageFault or a debug event that escalates, as UsageFaults are
/// disabled at reset.
///
/// DDI 0403E.e table A5-9, A7.7.194, B1.5.14 and C1.4.
#[test]
fn undefined_instructions_and_bkpt_raise_a_hard_fault() {
    let udf = code(thumb_asm!(cpu = "cortex-m4", "udf #0"));
    assert_eq!(hard_fault(&udf, |_| {}), "an undefined instruction");
    let udf_w = code(thumb_asm!(cpu = "cortex-m4", "udf.w #0"));
    assert_eq!(hard_fault(&udf_w, |_| {}), "an undefined instruction");
    // Table A5-9 leaves op1 11, op2 001xxx0 unallocated.
    let unallocated = code(thumb_asm!(cpu = "cortex-m4", ".inst.w 0xf9000000"));
    assert_eq!(hard_fault(&unallocated, |_| {}), "an undefined instruction");
    let bkpt = code(thumb_asm!(cpu = "cortex-m4", "bkpt #0"));
    assert_eq!(hard_fault(&bkpt, |_| {}), "BKPT without a debugger");
}

/// An unaligned load multiple raises a HardFault, an UNALIGNED UsageFault
/// that escalates.
///
/// DDI 0403E.e A3.2.1.
#[test]
fn unaligned_load_multiple_raises_a_hard_fault() {
    let ldm = code(thumb_asm!(cpu = "cortex-m4", "ldmia r1!, {r0, r2}"));
    let why = hard_fault(&ldm, |m| m.cpu.r[1] = RAM_BASE + 2);
    assert_eq!(why, "an unaligned load or store multiple or dual");
}

/// Unaligned LDR, LDRH, STR and STRH work with CCR.UNALIGN_TRP clear, as
/// it is at reset. The core does them as aligned parts, which take a cycle
/// more each past the first: a halfword at an odd address is two bytes, a
/// word at a halfword two halfwords, and a word at an odd address a byte, a
/// halfword and a byte.
///
/// DDI 0403E.e A3.2.1. 100166 0001-04 section 3.3.3.
#[test]
fn unaligned_loads_and_stores_take_a_cycle_per_extra_part() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        str r2, [r1, #1]
        strh r3, [r1, #7]
        str r4, [r1, #10]
        ldr r5, [r1, #1]
        nop
        ldrsh.w r6, [r1, #7]
        nop
        ldr r7, [r1, #10]
        nop
        ldrh r0, [r1, #3]
        "
    ));
    let setup = |m: &mut M4| {
        m.cpu.r[1] = RAM_BASE;
        m.cpu.r[2] = 0x4433_2211;
        m.cpu.r[3] = 0x8866;
        m.cpu.r[4] = 0xDDCC_BBAA;
    };
    let m = run(&code, setup);
    assert_eq!(
        m.mem.ram()[..14],
        [0, 0x11, 0x22, 0x33, 0x44, 0, 0, 0x66, 0x88, 0, 0xAA, 0xBB, 0xCC, 0xDD]
    );
    assert_eq!(m.cpu.r[5..8], [0x4433_2211, 0xFFFF_8866, 0xDDCC_BBAA]);
    assert_eq!(m.cpu.r[0], 0x4433);
    // An unaligned store takes 1 cycle and 1 a part, as a load does, and
    // the store after it pipelines with it, a cycle less. The NOPs keep the
    // loads from pipelining, and overlap with them.
    assert_eq!(cycles(&code, setup), [4, 2, 2, 3, 0, 3, 0, 3, 0, 3]);
}

/// TBH may read an unaligned table entry.
///
/// DDI 0403E.e A3.2.1.
#[test]
fn tbh_reads_an_unaligned_entry() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "str r2, [r1]\n tbh [r1, r0, lsl #1]\n movs r3, #1\n movs r4, #1"
    ));
    let setup = |m: &mut M4| {
        m.cpu.r[1] = RAM_BASE + 1;
        m.cpu.r[2] = 2;
    };
    assert_eq!(run(&code, setup).cpu.r[3], 0);
    // The STR is unaligned, in three parts.
    assert_eq!(cycles(&code, setup), [4, 7]);
}

/// With CCR.UNALIGN_TRP set, an unaligned LDR raises an UNALIGNED
/// UsageFault, which escalates.
///
/// DDI 0403E.e A3.2.1 and B3.2.8.
#[test]
fn unaligned_accesses_trap_with_unalign_trp_set() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "str r2, [r3]\n ldr r0, [r1]"));
    let why = hard_fault(&code, |m| {
        m.cpu.r[1] = RAM_BASE + 2;
        m.cpu.r[2] = 0x208;
        m.cpu.r[3] = CCR;
    });
    assert_eq!(why, "an unaligned access with CCR.UNALIGN_TRP set");
}

/// An unaligned access to Device or Strongly-ordered memory, such as the
/// peripherals and the System Control Space, is UNPREDICTABLE, and so is
/// one that crosses into another region or into a bit-band alias.
///
/// DDI 0403E.e A3.5.7 and table B3-1. 100166 0001-04 section 3.4.3.
#[test]
fn unaligned_accesses_to_devices_or_across_regions_are_unpredictable() {
    let ldr = code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1]"));
    let device = "an unaligned access to Device or Strongly-ordered memory";
    let across = "an unaligned access across a region boundary";
    for (addr, what) in [
        (0x4000_0001, device),
        (CPUID + 2, device),
        (0x3FFF_FFFE, device),
        (0x1FFF_FFFE, across),
        (0x21FF_FFFE, across),
    ] {
        let fault = fault(&ldr, |m| m.cpu.r[1] = addr);
        assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what }, "{addr:#x}");
    }
}

/// CPUID reads as a Cortex-M4 r0p1.
///
/// PM0214 rev 10 section 4.4.2: reset value 0x410F C241.
#[test]
fn cpuid_reads_as_a_cortex_m4_r0p1() {
    assert_eq!(read(CPUID), 0x410F_C241);
}

/// ICTR gives the interrupt lines in groups of 32, less one.
///
/// DDI 0403E.e B3.2.24.
#[test]
fn ictr_counts_the_interrupt_lines() {
    assert_eq!(read(ICTR), 0);
}

/// CCR resets with STKALIGN set, and keeps USERSETMPEND, UNALIGN_TRP,
/// DIV_0_TRP and STKALIGN. It takes no other value while the features its
/// other bits control are not modelled. ACTLR reads as zero and takes no
/// disable bit.
///
/// 100166 0001-04 table 4-1: CCR resets to 0x0000_0200. DDI 0403E.e B3.2.8.
#[test]
fn ccr_and_actlr_keep_their_reset_values() {
    assert_eq!(read(CCR), 0x200);
    assert!(write(CCR, 0x200).is_ok());
    let code = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r1]"));
    let m = run(&code, |m| {
        m.cpu.r[0] = 0x21A;
        m.cpu.r[1] = CCR;
    });
    assert_eq!(m.cpu.r[2], 0x21A);
    assert!(!write(CCR, 0).unwrap().cpu.scs.stkalign);
    let what = "CCR other than its reset value, apart from USERSETMPEND, UNALIGN_TRP, DIV_0_TRP and \
                STKALIGN";
    let unmodelled = ComponentFault::Unmodelled { what };
    assert_eq!(write(CCR, 0x201).err(), Some(unmodelled));
    assert_eq!(read(ACTLR), 0);
    let unmodelled = ComponentFault::Unmodelled { what: "ACTLR's disable bits" };
    assert_eq!(write(ACTLR, 1).err(), Some(unmodelled));
}

/// VTOR takes a table offset aligned to the table's size. With 48
/// exceptions, that is 256 bytes.
///
/// DDI 0403E.e B1.5.3: "naturally aligned to a power of two whose alignment
/// value is greater than or equal to (Number of Exceptions supported x 4),
/// with a minimum alignment of 128 bytes".
#[test]
fn vtor_takes_an_offset_aligned_to_the_table() {
    let m = write(VTOR, 0x2000_0100).unwrap();
    assert_eq!(m.cpu.scs.vtor, 0x2000_0100);
    let fault = write(VTOR, 0x2000_0080).err().unwrap();
    assert!(matches!(fault, ComponentFault::Unpredictable { .. }), "{fault:?}");
}

/// DDI 0403E.e B3.2.5 gives TBLOFF as bits [31:7], and lets one or two of the
/// high-order bits be RAZ/WI. PM0214 rev 10 section 4.4.4 reserves bits
/// [31:30] on ST's Cortex-M4, but a revision Y STM32F303RET6 on a
/// NUCLEO-F303RE takes 0xFFFF_FF80 whole.
#[test]
fn vtor_takes_bits_31_and_30() {
    let m = write(VTOR, 0xC000_0000).unwrap();
    assert_eq!(m.cpu.scs.vtor, 0xC000_0000);
}

/// AIRCR keeps PRIGROUP, the binary point of the priorities.
///
/// DDI 0403E.e B3.2.6.
#[test]
fn aircr_keeps_prigroup() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r1]"));
    let m = run(&code, |m| {
        m.cpu.r[0] = 0x05FA_0500;
        m.cpu.r[1] = AIRCR;
    });
    assert_eq!(m.cpu.r[2], 0xFA05_0500);
}

/// A write to AIRCR without the key 0x05FA is ignored.
///
/// DDI 0403E.e B3.2.6.
#[test]
fn aircr_ignores_writes_without_the_key() {
    let m = write(AIRCR, 0x0000_0404).unwrap();
    assert!(!m.cpu.reset_requested);
}

/// SYSRESETREQ asks the chip for a reset.
///
/// DDI 0403E.e B3.2.6.
#[test]
fn sysresetreq_asks_for_a_reset() {
    let m = write(AIRCR, 0x05FA_0004).unwrap();
    assert!(m.cpu.reset_requested);
}

/// SHPR3 keeps SysTick's and PendSV's priorities, with the bits a Cortex-M4
/// in an STM32F3 does not implement reading as zero. PRI_12, DebugMonitor's,
/// is not modelled.
///
/// DDI 0403E.e B3.2.12. RM0316 rev 10 section 14.1.1 gives the 4 bits.
#[test]
fn shpr3_keeps_the_implemented_priority_bits() {
    let m = write(SHPR3, 0xFFFF_0000).unwrap();
    assert_eq!((m.cpu.scs.nvic.priority(SYSTICK), m.cpu.scs.nvic.priority(PENDSV)), (0xF0, 0xF0));
    let what = "DebugMonitor (SHPR3 PRI_12)";
    assert_eq!(write(SHPR3, 0x10).err(), Some(ComponentFault::Unmodelled { what }));
}

/// The priority registers take bytes and halfwords, which change only
/// their own fields. Other registers take words only: a byte or halfword
/// access to them is UNPREDICTABLE.
///
/// DDI 0403E.e B3.1.1, B3.2.12 and B3.4.9.
#[test]
fn priority_registers_take_bytes_and_halfwords() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        strb r0, [r1, #1]
        strh r0, [r2, #2]
        ldr r3, [r1]
        ldr r4, [r2]
        ldrb r5, [r2, #3]
        "
    ));
    let m = run(&program, |m| {
        m.cpu.r[0] = 0xFFFF;
        m.cpu.r[1] = 0xE000_E400;
        m.cpu.r[2] = SHPR3;
    });
    assert_eq!(m.cpu.r[3..6], [0xF000, 0xF0F0_0000, 0xF0]);
    let ldrb = code(thumb_asm!(cpu = "cortex-m4", "ldrb r0, [r1]"));
    let fault = fault(&ldrb, |m| m.cpu.r[1] = CPUID);
    let what = "an access to a System Control Space register of a size it does not take";
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what });
}

/// An unprivileged access to the System Control Space raises a HardFault: a
/// BusFault, which escalates while BusFaults are disabled.
///
/// DDI 0403E.e B3.1.1.
#[test]
fn unprivileged_access_to_the_scs_raises_a_hard_fault() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "movs r0, #1\n msr control, r0\n ldr r0, [r1]"));
    let why = hard_fault(&code, |m| m.cpu.r[1] = CPUID);
    assert_eq!(why, "an unprivileged access to the System Control Space");
}

/// SVC stacks the registers in 12 cycles, the handler returns in 10, and an
/// exception that waits as it returns is entered by tail-chaining in 6.
///
/// 100166 0001-04 section 3.9.2. DDI 0403E.e B1.5.6 and B1.5.8 for the frame
/// and EXC_RETURN.
#[test]
fn exception_entry_return_and_tail_chaining_take_their_cycles() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 14
            .word pendsv
            .org 4 * 48
            .thumb_func
        main:
            movs r0, #1
            svc #0
            b .
            .thumb_func
        svc:
            str r2, [r1]
            bx lr
            .thumb_func
        pendsv:
            bx lr
        "
    );
    let mut m = Machine::cortex_m4();
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    // ICSR.PENDSVSET, from the SVC handler.
    m.cpu.r[1] = 0xE000_ED04;
    m.cpu.r[2] = 1 << 28;
    m.step().unwrap();
    assert_eq!(m.step().unwrap(), 12, "entry");
    assert_eq!((m.cpu.ipsr, m.cpu.lr), (SVCALL, 0xFFFF_FFF9));
    assert_eq!(m.mem.peek(STACK_TOP - 0x20, Size::Word), Some(1));
    m.step().unwrap();
    assert_eq!(m.step().unwrap(), 6, "tail-chain");
    assert_eq!(m.cpu.ipsr, PENDSV);
    assert_eq!(m.step().unwrap(), 10, "return");
    assert_eq!((m.cpu.ipsr, m.cpu.sp()), (0, STACK_TOP));
}

/// With CCR.STKALIGN set, as at reset, exception entry aligns the frame to
/// 8 bytes, adding a word of padding where SP is not, and sets bit 9 of the
/// stacked xPSR to say so. With it clear, the frame is 4-byte aligned. The
/// return takes back the padding the bit records.
///
/// DDI 0403E.e B1.5.7, PushStack() and PopStack(). 100166 0001-04 table 4-1:
/// "The processor implements bit[9] of CCR, STKALIGN, as RW".
#[test]
fn stkalign_aligns_the_exception_frame_to_8_bytes() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20002ffc, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            str r1, [r0]
            svc #0
            b .
            .thumb_func
        svc:
            bx lr
        "
    );
    for (ccr, frame, padded) in [(0x200, STACK_TOP - 0x28, true), (0, STACK_TOP - 0x24, false)] {
        let mut m = Machine::cortex_m4();
        m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        m.reset().unwrap();
        m.cpu.r[0] = CCR;
        m.cpu.r[1] = ccr;
        m.step().unwrap();
        m.step().unwrap();
        assert_eq!(m.cpu.sp(), frame, "{ccr:#x}");
        let xpsr = m.mem.peek(frame + 28, Size::Word).unwrap();
        assert_eq!(xpsr >> 9 & 1 != 0, padded, "{ccr:#x}");
        m.step().unwrap();
        assert_eq!(m.cpu.sp(), STACK_TOP - 4, "{ccr:#x}");
    }
}

/// Exception entry stacks xPSR whole: the flags and Q of APSR, the T bit,
/// and all 9 bits of IPSR, here 100 for IRQ 84, whose handler an SVC
/// preempts.
///
/// DDI 0403E.e B1.5.6, PushStack(), and B1.4.2.
#[test]
fn exception_entry_stacks_q_and_the_whole_ipsr() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 100
            .word irq
            .thumb_func
        main:
            msr apsr_nzcvq, r2
            strb r4, [r3]
            str r1, [r0]
            b .
            .thumb_func
        irq:
            svc #0
            .thumb_func
        svc:
            b .
        "
    );
    let mut m = machine_with_85_irqs(elf);
    m.cpu.r[0] = 0xE000_E108;
    m.cpu.r[1] = 1 << 20;
    m.cpu.r[2] = 1 << 27;
    // IRQ 84 at a lower priority than SVCall, which it must let preempt.
    m.cpu.r[3] = 0xE000_E454;
    m.cpu.r[4] = 0x10;
    m.cpu.irq_lines_set(&[0, 1 << 20]);
    for _ in 0..5 {
        m.step().unwrap();
    }
    assert_eq!((m.cpu.ipsr, m.cpu.lr), (SVCALL, 0xFFFF_FFF1));
    let xpsr = m.mem.peek(m.cpu.sp() + 28, Size::Word).unwrap();
    assert_eq!(xpsr, 1 << 27 | 1 << 24 | 100);
}

/// MSR to APSR sets the flags and Q, the sticky saturation flag, which MRS
/// reads back.
///
/// DDI 0403E.e A2.3.2 and B5.2.3.
#[test]
fn msr_apsr_sets_the_flags_and_q() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "msr apsr_nzcvq, r0\n mrs r1, apsr"));
    let m = run(&code, |m| m.cpu.r[0] = 0xFFFF_FFFF);
    assert_eq!((m.cpu.apsr, m.cpu.r[1]), (0xF800_0000, 0xF800_0000));
}

/// CBZ and CBNZ branch forward on a register being zero or not, in 1+P cycles
/// taken and 1 not, with P 2.
///
/// DDI 0403E.e A7.7.21. 100166 0001-04 table 3-1: "1 or 1 + P", with P 1 to
/// 3. P is that of a revision Y STM32F303RET6.
#[test]
fn cbz_and_cbnz_branch_on_zero() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            cbz r0, 1f
            movs r1, #1
        1:  cbnz r0, 2f
            movs r2, #1
        2:
        "
    ));
    assert_eq!(cycles(&code, |_| {}), [3, 1, 1]);
    let m = run(&code, |_| {});
    assert_eq!((m.cpu.r[1], m.cpu.r[2]), (0, 1));
    let m = run(&code, |m| m.cpu.r[0] = 1);
    assert_eq!((m.cpu.r[1], m.cpu.r[2]), (1, 0));
}

/// IT makes up to four instructions conditional, on its condition or, for
/// an E, its inverse.
///
/// DDI 0403E.e A7.7.38 and A7.3.3.
#[test]
fn it_makes_the_following_instructions_conditional() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        cmp r0, r0
        itete eq
        moveq r1, #1
        movne r2, #1
        moveq r3, #1
        movne r4, #1
        movs r5, #1
        "
    ));
    let m = run(&code, |_| {});
    assert_eq!(m.cpu.r[1..6], [1, 0, 1, 0, 1]);
}

/// 16-bit data processing in an IT block leaves the flags alone, apart from
/// CMP, CMN and TST.
///
/// DDI 0403E.e A7.7.38: "16-bit instructions in the IT block, other than CMP,
/// CMN, and TST, do not set the condition flags".
#[test]
fn data_processing_in_an_it_block_leaves_the_flags() {
    let add = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        movs r0, #0
        itt eq
        addeq r0, #1
        lsleq r1, r0, #31
        "
    ));
    let cmp = code(thumb_asm!(cpu = "cortex-m4", "movs r0, #0\n it eq\n cmpeq r0, #5"));
    let m = run(&add, |_| {});
    assert_eq!((m.cpu.r[0], m.cpu.r[1]), (1, 1 << 31));
    assert!(m.cpu.flag(flag::Z) && !m.cpu.flag(flag::N));
    let m = run(&cmp, |_| {});
    assert!(!m.cpu.flag(flag::Z) && m.cpu.flag(flag::N));
}

/// An instruction that fails its condition takes one cycle, a load too.
/// IT folds onto the CMP before it.
///
/// 100166 0001-04 table 3-1 gives no count for an instruction that fails its
/// condition. A revision Y STM32F303RET6 takes 1.
#[test]
fn an_instruction_failing_its_condition_takes_one_cycle() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        cmp r0, r0
        itt ne
        ldrne r1, [r2]
        movne r2, #1
        "
    ));
    assert_eq!(cycles(&code, |m| m.cpu.r[2] = RAM_BASE), [1, 0, 1, 1]);
}

/// An undefined instruction that fails its condition does nothing.
///
/// DDI 0403E.e A7.3.2.
#[test]
fn an_undefined_instruction_failing_its_condition_does_nothing() {
    let code = code(thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbf08\n .inst.n 0xde00"));
    run(&code, |_| {});
}

/// BKPT runs whatever the condition of its IT block.
///
/// DDI 0403E.e A7.7.17: "BKPT is an unconditional instruction and executes
/// as such both inside and outside an IT instruction block".
#[test]
fn bkpt_ignores_the_it_condition() {
    let code = code(thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbf08\n bkpt #0"));
    assert_eq!(hard_fault(&code, |_| {}), "BKPT without a debugger");
}

/// A branch in an IT block other than its last instruction, an IT, CBZ,
/// CPS, B<c> or MOVS Rd, Rm in one, and IT with an invalid condition, are
/// UNPREDICTABLE, whether the condition passes or not. Each block here
/// fails its condition, EQ, with the flags clear.
///
/// DDI 0403E.e A7.3.3, and the encodings in A7.7.
#[test]
fn what_it_blocks_do_not_allow_is_unpredictable() {
    let cases: [(&[u8], &str); 8] = [
        // ITT EQ; B; NOP.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbf04\n .inst.n 0xe000\n nop"),
            "a branch in an IT block, not as its last instruction",
        ),
        // ITT EQ; BX LR; NOP.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbf04\n .inst.n 0x4770\n nop"),
            "a branch in an IT block, not as its last instruction",
        ),
        // IT EQ; IT EQ.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbf08\n .inst.n 0xbf08\n nop"),
            "an instruction not allowed in an IT block",
        ),
        // IT EQ; CBZ r0.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbf08\n .inst.n 0xb100"),
            "an instruction not allowed in an IT block",
        ),
        // IT EQ; CPSID i.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbf08\n .inst.n 0xb672"),
            "an instruction not allowed in an IT block",
        ),
        // IT EQ; BNE.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbf08\n .inst.n 0xd1ff"),
            "an instruction not allowed in an IT block",
        ),
        // IT EQ; MOVS r0, r1.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbf08\n .inst.n 0x0008"),
            "an instruction not allowed in an IT block",
        ),
        // ITE AL.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.n 0xbfec\n nop\n nop"),
            "IT with an invalid condition",
        ),
    ];
    for (elf, want) in cases {
        match fault(&code(elf), |_| {}) {
            ComponentFault::Unpredictable { what, .. } => assert_eq!(what, want),
            other => panic!("{other:?} is not UNPREDICTABLE"),
        }
    }
}

/// An exception between the instructions of an IT block stacks ITSTATE in
/// the IT bits of xPSR, runs the handler outside the block, and returns
/// into it.
///
/// DDI 0403E.e B1.4.2 table B1-2, B1.5.6 and B1.5.8.
#[test]
fn an_exception_in_an_it_block_returns_into_it() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 14
            .word pendsv
            .org 4 * 48
            .thumb_func
        main:
            cmp r0, r0
            itte eq
            streq r2, [r1]
            moveq r3, #1
            movne r4, #1
            b .
            .thumb_func
        pendsv:
            mrs r5, xpsr
            bx lr
        "
    );
    let mut m = Machine::cortex_m4();
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    // ICSR.PENDSVSET.
    m.cpu.r[1] = 0xE000_ED04;
    m.cpu.r[2] = 1 << 28;
    m.step().unwrap();
    m.step().unwrap();
    m.step().unwrap();
    m.step().unwrap();
    assert_eq!(m.cpu.ipsr, PENDSV);
    // ITTE EQ is ITSTATE 0x06, and 0x0C after the first instruction: IT[7:2]
    // in xPSR bits [15:10].
    let stacked = m.mem.peek(STACK_TOP - 4, Size::Word).unwrap();
    assert_eq!(stacked & 0x0600_FC00, 0x0C00);
    m.step().unwrap();
    assert_eq!(m.cpu.r[5] & 0x0600_FC00, 0, "MRS reads the IT bits as zero");
    assert_eq!(m.cpu.xpsr() & 0x0600_FC00, 0, "the handler runs outside the block");
    while m.cpu.ipsr != 0 {
        m.step().unwrap();
    }
    m.step().unwrap();
    m.step().unwrap();
    assert_eq!((m.cpu.r[3], m.cpu.r[4]), (1, 0));
}

/// Modified immediates expand from 12 bits: a byte, a byte repeated in a
/// pattern, or a byte with its top bit set rotated. A rotated constant
/// sets the carry to its top bit.
///
/// DDI 0403E.e A5.3.2 table A5-11, ThumbExpandImm_C().
#[test]
fn modified_immediates_expand() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        mov.w r0, #0xAB
        mov.w r1, #0x00AB00AB
        mov.w r2, #0xAB00AB00
        mov.w r3, #0xABABABAB
        movs.w r4, #0x80000000
        "
    ));
    let m = run(&code, |_| {});
    assert_eq!(m.cpu.r[..5], [0xAB, 0x00AB_00AB, 0xAB00_AB00, 0xABAB_ABAB, 0x8000_0000]);
    assert!(m.cpu.flag(flag::C) && m.cpu.flag(flag::N));
}

/// A replicated pattern of a zero byte is UNPREDICTABLE.
///
/// DDI 0403E.e A5.3.2 table A5-11, note b.
#[test]
fn a_modified_immediate_replicating_zero_is_unpredictable() {
    // MOV.W r0 with i:imm3 0001 and imm8 0.
    let code = code(thumb_asm!(cpu = "cortex-m4", ".inst.w 0xf04f1000"));
    let fault = fault(&code, |_| {});
    let what = "a modified immediate that replicates zero";
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what });
}

/// The data-processing instructions with a modified immediate, each in one
/// cycle.
///
/// DDI 0403E.e A5.3.1 table A5-10. 100166 0001-04 table 3-1.
#[test]
fn data_processing_with_modified_immediates() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        and r1, r0, #0xF0
        bic r2, r0, #0xF0
        orr r3, r0, #0x100
        orn r4, r0, #0xFF
        eor r5, r0, #0xFF
        mvn r6, #1
        add r7, r0, #0x1000
        sub r8, r0, #0x1000
        rsb r9, r0, #0x1000
        add.w sp, sp, #8
        sub.w sp, sp, #8
        "
    ));
    let m = run(&code, |m| m.cpu.r[0] = 0x1234);
    let r0 = 0x1234u32;
    let want = [r0 & 0xF0, r0 & !0xF0, r0 | 0x100, r0 | !0xFF, r0 ^ 0xFF, !1, r0 + 0x1000];
    assert_eq!(m.cpu.r[1..8], want);
    assert_eq!(m.cpu.r[8..10], [r0 - 0x1000, 0x1000u32.wrapping_sub(r0)]);
    assert_eq!(m.cpu.sp(), STACK_TOP);
    assert_eq!(cycles(&code, |_| {}), [1; 11]);
}

/// ADC and SBC take the carry in, and the compare forms only set flags.
///
/// DDI 0403E.e A5.3.1 table A5-10.
#[test]
fn adc_sbc_and_the_compares_with_modified_immediates() {
    let adds = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        adcs r1, r0, #1
        sbcs r2, r0, #1
        cmp.w r0, #0x100
        "
    ));
    let m = run(&adds, |m| {
        m.cpu.r[0] = 0x100;
        m.cpu.apsr = 1 << flag::C;
    });
    // ADCS leaves C clear, so SBCS borrows.
    assert_eq!((m.cpu.r[1], m.cpu.r[2]), (0x102, 0xFE));
    assert!(m.cpu.flag(flag::Z) && m.cpu.flag(flag::C));
    let tests = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        tst.w r0, #0x80000000
        teq.w r0, #0x100
        cmn.w r0, #1
        "
    ));
    let m = run(&tests, |m| m.cpu.r[0] = 0xFFFF_FFFF);
    // CMN of -1 and 1: zero, with a carry out.
    assert_eq!(m.cpu.r[0], 0xFFFF_FFFF);
    assert!(m.cpu.flag(flag::Z) && m.cpu.flag(flag::C) && !m.cpu.flag(flag::V));
}

/// ADDW, SUBW, ADR, MOVW and MOVT take plain 12-bit and 16-bit immediates.
///
/// DDI 0403E.e A5.3.3 table A5-12.
#[test]
fn plain_binary_immediates() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        addw r1, r0, #0xFFF
        subw r2, r0, #0xFFF
        movw r3, #0xBEEF
        movt r3, #0xDEAD
        adr.w r4, .+0x400
        addw r5, sp, #4
        "
    ));
    let m = run(&code, |m| m.cpu.r[0] = 0x1000);
    assert_eq!(m.cpu.r[1..4], [0x1FFF, 1, 0xDEAD_BEEF]);
    // ADR at CODE + 16: Align(PC, 4) + imm.
    assert_eq!(m.cpu.r[4], (CODE + 16 + 4) / 4 * 4 + 0x400 - 4);
    assert_eq!(m.cpu.r[5], STACK_TOP + 4);
}

/// SSAT and USAT saturate a shifted register, and set Q when they do.
///
/// DDI 0403E.e A7.7.152 and A7.7.213.
#[test]
fn ssat_and_usat_saturate_and_set_q() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        ssat r1, #8, r0
        usat r2, #8, r0
        ssat r3, #16, r0, asr #4
        "
    ));
    let m = run(&code, |m| m.cpu.r[0] = 0x0000_1000);
    assert_eq!(m.cpu.r[1..4], [0x7F, 0xFF, 0x100]);
    assert!(m.cpu.apsr & 1 << 27 != 0);
    let m = run(&code, |m| m.cpu.r[0] = (-200i32) as u32);
    assert_eq!(m.cpu.r[1..4], [(-128i32) as u32, 0, (-13i32) as u32]);
    let m = run(&code, |m| m.cpu.r[0] = 5);
    assert_eq!((m.cpu.r[1], m.cpu.apsr & 1 << 27), (5, 0), "no saturation, no Q");
}

/// SBFX and UBFX extract a field, and BFI and BFC insert or clear one.
///
/// DDI 0403E.e A7.7.126, A7.7.193, A7.7.14 and A7.7.13.
#[test]
fn bit_fields() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        sbfx r1, r0, #4, #8
        ubfx r2, r0, #4, #8
        mov r3, r0
        bfi r3, r4, #8, #8
        mov r5, r0
        bfc r5, #0, #16
        "
    ));
    let m = run(&code, |m| {
        m.cpu.r[0] = 0x1234_5FA6;
        m.cpu.r[4] = 0xFFFF_FF42;
    });
    assert_eq!(m.cpu.r[1..6], [0xFFFF_FFFA, 0xFA, 0x1234_42A6, 0xFFFF_FF42, 0x1234_0000]);
}

/// A bit field past bit 31, or with its top below its bottom, is
/// UNPREDICTABLE.
///
/// DDI 0403E.e A7.7.193 and A7.7.14.
#[test]
fn bit_fields_out_of_range_are_unpredictable() {
    // UBFX r0, r1, #31, #2 and BFI r0, r1 with msb 3, lsb 4.
    for (inst, want) in [
        (thumb_asm!(cpu = "cortex-m4", ".inst.w 0xf3c170c1"), "SBFX or UBFX past bit 31"),
        (thumb_asm!(cpu = "cortex-m4", ".inst.w 0xf3611003"), "BFI or BFC with msb below lsb"),
    ] {
        let fault = fault(&code(inst), |_| {});
        assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what: want });
    }
}

/// SP or PC where an encoding does not allow it is UNPREDICTABLE.
///
/// DDI 0403E.e A7.7.9 and A7.7.4: AND.W with Rd SP, ADDW with Rd PC.
#[test]
fn sp_and_pc_where_not_allowed_are_unpredictable() {
    for inst in [
        thumb_asm!(cpu = "cortex-m4", ".inst.w 0xf0000d01"),
        thumb_asm!(cpu = "cortex-m4", ".inst.w 0xf2000f01"),
    ] {
        let fault = fault(&code(inst), |_| {});
        assert!(matches!(fault, ComponentFault::Unpredictable { .. }), "{fault:?}");
    }
}

/// B.W and conditional B.W reach further than the 16-bit branches, in 1+P
/// cycles taken and 1 not.
///
/// DDI 0403E.e A7.7.12, encodings T3 and T4. 100166 0001-04 table 3-1.
#[test]
fn wide_branches() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            b.w 1f
            udf #0
            .space 4096
        1:  cmp r0, r0
            bne.w 2f
            beq.w 2f
            udf #0
            .space 4096
        2:
        "
    ));
    assert_eq!(cycles(&code, |_| {}), [2, 1, 1, 2]);
}

/// The data-processing instructions with a register shifted by an
/// immediate, each in one cycle.
///
/// DDI 0403E.e A5.3.11 table A5-22. 100166 0001-04 table 3-1.
#[test]
fn data_processing_with_shifted_registers() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        and.w r2, r0, r1, lsl #4
        bic.w r3, r0, r1, lsr #4
        orr.w r4, r0, r1, asr #4
        orn r5, r0, r1, ror #4
        eor.w r6, r0, r1, rrx
        add.w r7, r0, r1, lsl #1
        sub.w r8, r0, r1, lsr #1
        rsb r9, r0, r1, lsl #2
        add.w sp, sp, r10, lsl #2
        "
    ));
    let (r0, r1) = (0x0F0F_0F0F, 0x8000_00F1u32);
    let m = run(&code, |m| {
        m.cpu.r[0] = r0;
        m.cpu.r[1] = r1;
        m.cpu.r[10] = 2;
    });
    let want = [
        r0 & r1 << 4,
        r0 & !(r1 >> 4),
        r0 | ((r1 as i32) >> 4) as u32,
        r0 | !r1.rotate_right(4),
        r0 ^ r1 >> 1,
        r0.wrapping_add(r1 << 1),
        r0.wrapping_sub(r1 >> 1),
        (r1 << 2).wrapping_sub(r0),
    ];
    assert_eq!(m.cpu.r[2..10], want);
    assert_eq!(m.cpu.sp(), STACK_TOP + 8);
    assert_eq!(cycles(&code, |m| m.cpu.r[10] = 0), [1; 9]);
}

/// MOV and MVN with a shift, and the shifts by an immediate, set the carry
/// from the bit shifted out. RRX shifts the carry in.
///
/// DDI 0403E.e A5.3.11 table A5-23, and A7.4.2 Shift_C().
#[test]
fn shifts_by_an_immediate_set_the_carry() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        lsrs.w r1, r0, #1
        rrxs r2, r0
        asrs.w r3, r0, #31
        rors.w r4, r0, #8
        mvn.w r5, r0, lsl #4
        "
    ));
    let m = run(&code, |m| m.cpu.r[0] = 0x8000_0081);
    assert_eq!(m.cpu.r[1..6], [0x4000_0040, 0xC000_0040, 0xFFFF_FFFF, 0x8180_0000, !0x0000_0810]);
    // The last flag setter, ROR #8, takes the carry from bit 31 of its result.
    assert!(m.cpu.flag(flag::C) && m.cpu.flag(flag::N));
}

/// The compares with a shifted register only set the flags.
///
/// DDI 0403E.e A5.3.11 table A5-22.
#[test]
fn compares_with_shifted_registers() {
    let cmp = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        cmp.w r0, r1, lsl #8
        "
    ));
    let m = run(&cmp, |m| {
        m.cpu.r[0] = 0x100;
        m.cpu.r[1] = 1;
    });
    assert!(m.cpu.flag(flag::Z) && m.cpu.flag(flag::C));
    let tst = code(thumb_asm!(cpu = "cortex-m4", "tst.w r0, r1, lsr #1"));
    let m = run(&tst, |m| {
        m.cpu.r[0] = 1;
        m.cpu.r[1] = 3;
    });
    // TST: 1 & (3 >> 1), and the carry from the shift.
    assert!(!m.cpu.flag(flag::Z) && m.cpu.flag(flag::C));
}

/// Shifts by a register shift by its bottom byte, up to 255.
///
/// DDI 0403E.e A5.3.12 table A5-24, and A7.4.2 Shift_C().
#[test]
fn shifts_by_a_register_use_its_bottom_byte() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        lsl.w r2, r0, r1
        lsr.w r3, r0, r1
        asr.w r4, r0, r1
        ror.w r5, r0, r1
        lsls.w r6, r0, r7
        "
    ));
    let m = run(&code, |m| {
        m.cpu.r[0] = 0x8000_0001;
        m.cpu.r[1] = 0x104;
        m.cpu.r[7] = 32;
    });
    assert_eq!(m.cpu.r[2..7], [0x10, 0x0800_0000, 0xF800_0000, 0x1800_0000, 0]);
    // LSL by 32 moves bit 0 into the carry.
    assert!(m.cpu.flag(flag::C) && m.cpu.flag(flag::Z));
}

/// SXTH, UXTH, SXTB and UXTB rotate their operand by 0, 8, 16 or 24 first.
///
/// DDI 0403E.e A5.3.12 table A5-24.
#[test]
fn extends_rotate_first() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        sxth.w r1, r0, ror #8
        uxth.w r2, r0, ror #16
        sxtb.w r3, r0, ror #24
        uxtb.w r4, r0
        "
    ));
    let m = run(&code, |m| m.cpu.r[0] = 0x80F0_8F01);
    assert_eq!(m.cpu.r[1..5], [0xFFFF_F08F, 0x80F0, 0xFFFF_FF80, 0x01]);
}

/// REV, REV16, REVSH, RBIT and CLZ.
///
/// DDI 0403E.e A5.3.15 table A5-27.
#[test]
fn miscellaneous_operations() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        rev.w r1, r0
        rev16.w r2, r0
        revsh.w r3, r0
        rbit r4, r0
        clz r5, r0
        "
    ));
    let m = run(&code, |m| m.cpu.r[0] = 0x0012_3480);
    assert_eq!(m.cpu.r[1..6], [0x8034_1200, 0x1200_8034, 0xFFFF_8034, 0x012C_4800, 11]);
}

/// Rm must be the same in both halfwords of a miscellaneous operation, and
/// MOV.W from SP to SP is UNPREDICTABLE.
///
/// DDI 0403E.e A7.7.113, Consistent(Rm), and A7.7.77.
#[test]
fn register_forms_check_their_registers() {
    // REV.W r0 with Rm 1 and 2, and MOV.W sp, sp.
    for inst in [
        thumb_asm!(cpu = "cortex-m4", ".inst.w 0xfa91f082"),
        thumb_asm!(cpu = "cortex-m4", ".inst.w 0xea4f0d0d"),
    ] {
        let fault = fault(&code(inst), |_| {});
        assert!(matches!(fault, ComponentFault::Unpredictable { .. }), "{fault:?}");
    }
}

/// MUL, MLA and MLS take one cycle.
///
/// DDI 0403E.e A5.3.16 table A5-28. 100166 0001-04 table 3-1.
#[test]
fn multiply_and_accumulate() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        mul r3, r0, r1
        mla r4, r0, r1, r2
        mls r5, r0, r1, r2
        "
    ));
    let m = run(&code, |m| m.cpu.r[..3].copy_from_slice(&[0x10001, 0x10001, 5]));
    assert_eq!(m.cpu.r[3..6], [0x20001, 0x20006, 5u32.wrapping_sub(0x20001)]);
    assert_eq!(cycles(&code, |_| {}), [1, 1, 1]);
}

/// The long multiplies give 64 bits, signed or unsigned, and accumulate into
/// 64, in one cycle.
///
/// DDI 0403E.e A5.3.17 table A5-29. 100166 0001-04 table 3-1.
#[test]
fn long_multiplies() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        smull r2, r3, r0, r1
        umull r4, r5, r0, r1
        mov r6, #1
        mov r7, #1
        smlal r6, r7, r0, r1
        mov r8, #0xFFFFFFFF
        mov r9, #0
        umlal r8, r9, r0, r1
        "
    ));
    let m = run(&code, |m| {
        m.cpu.r[0] = (-3i32) as u32;
        m.cpu.r[1] = 7;
    });
    let signed = (-21i64) as u64;
    let unsigned = u64::from((-3i32) as u32) * 7;
    let parts = |v: u64| [v as u32, (v >> 32) as u32];
    assert_eq!(m.cpu.r[2..4], parts(signed));
    assert_eq!(m.cpu.r[4..6], parts(unsigned));
    assert_eq!(m.cpu.r[6..8], parts(signed.wrapping_add(1 << 32 | 1)));
    assert_eq!(m.cpu.r[8..10], parts(unsigned + 0xFFFF_FFFF));
    assert_eq!(cycles(&code, |_| {}), [1; 8]);
}

/// SDIV and UDIV round towards zero, and a division by zero gives 0.
///
/// DDI 0403E.e A7.7.127 and A7.7.195.
#[test]
fn divisions_round_towards_zero_and_by_zero_give_zero() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        sdiv r2, r0, r1
        udiv r3, r0, r1
        sdiv r4, r0, r5
        udiv r6, r0, r5
        sdiv r7, r8, r9
        "
    ));
    let m = run(&code, |m| {
        m.cpu.r[0] = (-7i32) as u32;
        m.cpu.r[1] = 2;
        m.cpu.r[8] = 0x8000_0000;
        m.cpu.r[9] = u32::MAX;
    });
    assert_eq!(m.cpu.r[2..5], [(-3i32) as u32, ((-7i32) as u32) / 2, 0]);
    assert_eq!((m.cpu.r[6], m.cpu.r[7]), (0, 0x8000_0000));
}

/// A long multiply into one register for both halves is UNPREDICTABLE.
///
/// DDI 0403E.e A7.7.149.
#[test]
fn a_long_multiply_into_one_register_is_unpredictable() {
    // SMULL r2, r2, r0, r1.
    let code = code(thumb_asm!(cpu = "cortex-m4", ".inst.w 0xfb802201"));
    let fault = fault(&code, |_| {});
    let what = "a long multiply with SP, PC, or RdLo as RdHi";
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what });
}

/// The 32-bit loads take 2 cycles, with an immediate offset, before or after
/// which the base register is written back, with a shifted register offset
/// and relative to the PC. Signed loads extend the sign.
///
/// DDI 0403E.e A7.7.43 to A7.7.65. 100166 0001-04 table 3-1 for the cycles.
#[test]
fn wide_loads_take_every_addressing_mode_in_two_cycles() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        adr r0, data
        nop
        ldrsb.w r1, [r0]
        nop
        ldrsh.w r2, [r0, #2]
        nop
        ldrb.w r3, [r0, #1]
        nop
        ldr r4, [r0, #4]!
        nop
        ldrh r5, [r0, #-4]
        nop
        ldr r6, [r0], #-4
        nop
        ldr.w r7, [r0, r8, lsl #2]
        nop
        ldr.w r9, data + 4
        b 1f
        .align 2
        data: .word 0x8000FF80, 0x12345678
        1:
        "
    ));
    let m = run(&code, |m| m.cpu.r[8] = 1);
    let data = end(&code) - 8;
    assert_eq!(m.cpu.r[0], data);
    assert_eq!(m.cpu.r[1..4], [0xFFFF_FF80, 0xFFFF_8000, 0xFF]);
    assert_eq!(m.cpu.r[4..8], [0x1234_5678, 0xFF80, 0x1234_5678, 0x1234_5678]);
    assert_eq!(m.cpu.r[9], 0x1234_5678);
    // The NOPs keep the loads from pipelining, and from waiting for the
    // register bank. They overlap with them.
    let alone = [1, 1, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 2];
    assert_eq!(cycles(&code, |m| m.cpu.r[8] = 1), alone);
}

/// The 32-bit stores take 1 cycle with an immediate offset and 2 with a
/// register offset, as the 16-bit ones do.
///
/// DDI 0403E.e A7.7.161 to A7.7.171. 100166 0001-04 table 3-1 gives 2 cycles
/// for every store, but section 3.3.3 says "STR Rx,[Ry,#imm] is always one
/// cycle". No hardware test settles it.
#[test]
fn wide_stores_take_one_cycle_with_an_immediate_offset_and_two_with_a_register() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        str.w r1, [r0, #8]
        strh r2, [r0, #-2]
        strb r3, [r0], #16
        str r4, [r0, #4]!
        str.w r5, [r0, r6, lsl #2]
        "
    ));
    let base = RAM_BASE + 0x100;
    let setup = |m: &mut M4| {
        m.cpu.r[0] = base;
        m.cpu.r[1..7].copy_from_slice(&[0x1111_1111, 0xABCD_2222, 0x33, 0x4444_4444, 0x5555, 1]);
    };
    let m = run(&code, setup);
    assert_eq!(m.cpu.r[0], base + 20);
    assert_eq!(m.mem.peek(base + 8, Size::Word), Some(0x1111_1111));
    assert_eq!(m.mem.peek(base - 2, Size::Half), Some(0x2222));
    assert_eq!(m.mem.peek(base, Size::Word), Some(0x33));
    assert_eq!(m.mem.peek(base + 20, Size::Word), Some(0x4444_4444));
    assert_eq!(m.mem.peek(base + 24, Size::Word), Some(0x5555));
    assert_eq!(cycles(&code, setup), [1, 1, 1, 1, 2]);
}

/// LDR into the PC branches, with the T bit from bit 0, and takes 2+P
/// cycles: "at least two cycles for the load, and three cycles for the
/// pipeline reload".
///
/// DDI 0403E.e A7.7.43. 100166 0001-04 table 3-1 and section 3.3.3.
#[test]
fn a_load_into_the_pc_branches_in_five_cycles() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "str r1, [r0]\n ldr pc, [r0]\n movs r2, #1"));
    let target = end(&code) | 1;
    let setup = |m: &mut M4| {
        m.cpu.r[0] = RAM_BASE;
        m.cpu.r[1] = target;
    };
    assert_eq!(run(&code, setup).cpu.r[2], 0);
    assert_eq!(cycles(&code, setup), [1, 5]);
}

/// A load into the PC from an address that is not word aligned is
/// UNPREDICTABLE.
///
/// DDI 0403E.e A7.7.43.
#[test]
fn a_load_into_the_pc_from_an_unaligned_address_is_unpredictable() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "ldr pc, [r0, #2]"));
    let fault = fault(&code, |m| m.cpu.r[0] = RAM_BASE);
    let what = "a load into the PC from an unaligned address";
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what });
}

/// A load or store that writes back the register it loads or stores is
/// UNPREDICTABLE.
///
/// DDI 0403E.e A7.7.43.
#[test]
fn a_load_that_writes_back_its_own_register_is_unpredictable() {
    // LDR r0, [r0], #4.
    let code = code(thumb_asm!(cpu = "cortex-m4", ".inst.w 0xf8500b04"));
    let fault = fault(&code, |m| m.cpu.r[0] = RAM_BASE);
    let what = "a load or store that writes back its own register";
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what });
}

/// LDRT accesses memory as unprivileged code does, so from privileged code
/// it cannot read the System Control Space either.
///
/// DDI 0403E.e A7.7.66 and B3.1.1.
#[test]
fn ldrt_accesses_the_scs_as_unprivileged_code() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "ldrt r0, [r1]"));
    let why = hard_fault(&code, |m| m.cpu.r[1] = CPUID);
    assert_eq!(why, "an unprivileged access to the System Control Space");
}

/// PLD and PLI do nothing without caches. The model takes 1 cycle, as
/// 100166 0001-04 table 3-1 does not list them.
///
/// DDI 0403E.e A7.7.94 to A7.7.98.
#[test]
fn preloads_do_nothing() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "pld [r0]\n pld [r0, r1]\n pli [r0, #4]"));
    assert_eq!(cycles(&code, |m| m.cpu.r[0] = 0xDEAD_0000), [1, 1, 1]);
}

/// LDRD and STRD move two words, in either register order, in 1+N cycles.
/// LDRD relative to the PC needs a word-aligned PC.
///
/// DDI 0403E.e A7.7.50, A7.7.51 and A7.7.166. 100166 0001-04 table 3-1 and
/// section 3.3.3: "this operation requires three cycles".
#[test]
fn ldrd_and_strd_move_two_words_in_three_cycles() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        strd r2, r3, [r0, #8]!
        ldrd r5, r4, [r0], #-8
        ldrd r6, r7, data
        b 1f
        .align 2
        data: .word 0x11223344, 0x55667788
        1:
        "
    ));
    let setup = |m: &mut M4| {
        m.cpu.r[0] = RAM_BASE;
        m.cpu.r[2] = 0xAAAA;
        m.cpu.r[3] = 0xBBBB;
    };
    let m = run(&code, setup);
    assert_eq!(m.cpu.r[0], RAM_BASE);
    assert_eq!(m.mem.peek(RAM_BASE + 8, Size::Word), Some(0xAAAA));
    assert_eq!(m.mem.peek(RAM_BASE + 12, Size::Word), Some(0xBBBB));
    assert_eq!((m.cpu.r[5], m.cpu.r[4]), (0xAAAA, 0xBBBB));
    assert_eq!((m.cpu.r[6], m.cpu.r[7]), (0x1122_3344, 0x5566_7788));
    assert_eq!(cycles(&code, setup), [3, 3, 3, 2]);
}

/// LDRD and STRD must be word aligned, whatever CCR.UNALIGN_TRP says, or
/// raise an UNALIGNED UsageFault, which escalates.
///
/// DDI 0403E.e A3.2.1.
#[test]
fn unaligned_ldrd_raises_a_hard_fault() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "ldrd r0, r1, [r2]"));
    let why = hard_fault(&code, |m| m.cpu.r[2] = RAM_BASE + 2);
    assert_eq!(why, "an unaligned load or store multiple or dual");
}

/// The 32-bit LDM, STM, PUSH and POP take the high registers, count up or
/// down, and take 1+N cycles, plus P with the PC.
///
/// DDI 0403E.e A7.7.41, A7.7.42, A7.7.99, A7.7.101, A7.7.159 and A7.7.160.
/// 100166 0001-04 table 3-1.
#[test]
fn wide_load_and_store_multiple_take_one_cycle_per_register() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        stmdb r0!, {r1, r2, r8, lr}
        ldmia.w r0, {r3, r4, r9, r10}
        push.w {r1, r8}
        pop.w {r5, r11}
        ldmdb r12, {r6, r7}
        push.w {r8, lr}
        pop.w {r9, pc}
        movs r0, #0
        "
    ));
    let target = end(&code) | 1;
    let base = RAM_BASE + 0x100;
    let setup = move |m: &mut M4| {
        m.cpu.r[0] = base;
        m.cpu.r[1] = 1;
        m.cpu.r[2] = 2;
        m.cpu.r[8] = 8;
        m.cpu.r[12] = base;
        m.cpu.lr = target;
    };
    let m = run(&code, setup);
    assert_eq!(m.cpu.r[0], base - 16);
    assert_eq!(m.cpu.r[3..5], [1, 2]);
    assert_eq!((m.cpu.r[9], m.cpu.r[10]), (8, target));
    assert_eq!((m.cpu.r[5], m.cpu.r[11]), (1, 8));
    assert_eq!(m.cpu.r[6..8], [8, target]);
    assert_eq!(m.cpu.sp(), STACK_TOP);
    assert_eq!(cycles(&code, setup), [5, 5, 3, 3, 3, 3, 6]);
}

/// LDM with one register, LDM of both LR and PC, and LDM or STM that
/// writes back a register in its list are UNPREDICTABLE.
///
/// DDI 0403E.e A7.7.41 and A7.7.159.
#[test]
fn forbidden_register_lists_are_unpredictable() {
    let cases = [
        // LDMIA.W r0, {r1}.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.w 0xe8900002"),
            "LDM or STM from PC, of SP, or of one register",
        ),
        // LDMIA.W r0, {r1, lr, pc}.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.w 0xe890c002"),
            "LDM of both LR and PC, or STM of PC",
        ),
        // STMIA.W r0!, {r0, r1}.
        (
            thumb_asm!(cpu = "cortex-m4", ".inst.w 0xe8a00003"),
            "LDM or STM that writes back a register in its list",
        ),
    ];
    for (elf, what) in cases {
        let fault = fault(&code(elf), |m| m.cpu.r[0] = RAM_BASE);
        assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what });
    }
}

/// TBB and TBH branch forward by twice the entry of a table of bytes or
/// halfwords. The model takes 6 cycles.
///
/// DDI 0403E.e A7.7.185. 100166 0001-04 table 3-1 gives 2+P, but section
/// 3.3.3 says "at least two cycles for the load, one cycle for the add, and
/// three cycles for the pipeline reload. This means at least six cycles".
/// No hardware test settles it.
#[test]
fn table_branches_branch_by_twice_the_entry() {
    let tbb = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        tbb [pc, r0]
        0: .byte (1f - 0b) / 2, (2f - 0b) / 2
        1: movs r1, #1
        b 3f
        2: movs r1, #2
        3:
        "
    ));
    let tbh = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        tbh [pc, r0, lsl #1]
        0: .hword (1f - 0b) / 2, (2f - 0b) / 2
        1: movs r1, #1
        b 3f
        2: movs r1, #2
        3:
        "
    ));
    for program in [tbb, tbh] {
        assert_eq!(run(&program, |m| m.cpu.r[0] = 0).cpu.r[1], 1);
        assert_eq!(run(&program, |m| m.cpu.r[0] = 1).cpu.r[1], 2);
        assert_eq!(cycles(&program, |m| m.cpu.r[0] = 1), [6, 1]);
    }
}

/// A load into the PC is a branch: in an IT block, it must be the last
/// instruction.
///
/// DDI 0403E.e A7.7.43 and A7.7.38.
#[test]
fn a_load_into_the_pc_must_be_last_in_an_it_block() {
    // ITT EQ; LDR.W pc, [r0]; MOV r1, #1.
    let code =
        code(thumb_asm!(cpu = "cortex-m4", ".hword 0xbf04\n .inst.w 0xf8d0f000\n .hword 0x2101"));
    let fault = fault(&code, |_| {});
    let what = "a branch in an IT block, not as its last instruction";
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE + 2, what });
}

/// An event that ends a WFE stays in the event register, so that the next WFE
/// does not sleep.
///
/// DDI 0403E.e section B1.5.18: "Any WFE wakeup event [...] sets the Event
/// Register", and "A WFE instruction clears the Event Register".
#[test]
fn an_event_that_ends_a_wfe_is_there_for_the_next() {
    let mut m = machine(&code(thumb_asm!(cpu = "cortex-m4", "wfe\n wfe\n wfe")));
    m.step().unwrap();
    assert!(m.cpu.sleeping());
    m.cpu.event_receive();
    m.step().unwrap();
    assert!(!m.cpu.sleeping());
    m.step().unwrap();
    assert!(m.cpu.sleeping());
}

/// A machine with 85 external interrupts, as the STM32F303xE has, that
/// runs `elf`, which brings its own vector table.
fn machine_with_85_irqs(elf: &[u8]) -> M4 {
    let config =
        super::Config { irq_count: 85, stop_on_hard_fault: true, ..super::Config::cortex_m4f() };
    let mut m = Machine::with_v7m_config(config);
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    m
}

/// Interrupt line 84, the STM32F303xE's last, raises IRQ 84 once
/// NVIC_ISER2 enables it, and the core enters its handler, exception 100.
///
/// DDI 0403E.e B3.4.4 and B1.5.2. RM0316 rev 10 table 82: SPI4 at position
/// 84.
#[test]
fn line_84_raises_its_interrupt() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 100
            .word irq
            .thumb_func
        main:
            str r1, [r0]
            b .
            .thumb_func
        irq:
            b .
        "
    );
    let mut m = machine_with_85_irqs(elf);
    m.cpu.r[0] = 0xE000_E108;
    m.cpu.r[1] = 1 << 20;
    m.step().unwrap();
    m.cpu.irq_lines_set(&[0, 1 << 20]);
    assert_eq!(m.step().unwrap(), 12);
    assert_eq!(m.cpu.ipsr, 100);
}

/// With 85 interrupts, ICTR gives three groups of 32. In the third NVIC
/// register of each bank, the bits of interrupts 85 to 95 are RAZ/WI, as
/// are their priorities, in the 24 priority registers implemented. The
/// registers past those are reserved, and stop the run.
///
/// DDI 0403E.e B3.4.2, B3.4.4, B3.4.9 and B3.2.24.
#[test]
fn nvic_registers_cover_the_implemented_interrupts() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 101
            .thumb_func
        main:
            ldr r2, [r0, #0x004]
            str r1, [r0, #0x108]
            ldr r3, [r0, #0x108]
            str r1, [r0, #0x454]
            ldr r4, [r0, #0x454]
            str r1, [r0, #0x45C]
            ldr r5, [r0, #0x45C]
            ldr r6, [r0, #0x10C]
        "
    );
    let mut m = machine_with_85_irqs(elf);
    m.cpu.r[0] = 0xE000_E000;
    m.cpu.r[1] = u32::MAX;
    for _ in 0..7 {
        m.step().unwrap();
    }
    assert_eq!(m.cpu.r[2..6], [2, 0x1F_FFFF, 0xF0, 0]);
    let what = "this System Control Space register";
    assert_eq!(m.step(), Err(ComponentFault::Unmodelled { what }));
}
