//! Unit tests for what the Unicorn comparison cannot check: cycle counts,
//! sleep and events, privilege, and the instructions that must stop the run.

use microsim_core::Fault;
use microsim_loader::Segment;

use crate::Size;
use crate::bare::{FLASH_BASE, Machine, RAM_BASE, RAM_SIZE};
use crate::cpu::flag;

const STACK_TOP: u32 = RAM_BASE + RAM_SIZE;
const CODE: u32 = FLASH_BASE + 8;

/// A machine with `code` right after the vector table, reset and ready.
fn machine(code: &[u16]) -> Machine {
    let mut image = Vec::new();
    image.extend(STACK_TOP.to_le_bytes());
    image.extend((CODE | 1).to_le_bytes());
    image.extend(code.iter().flat_map(|h| h.to_le_bytes()));
    // Halt after the code.
    image.extend(0xE7FEu16.to_le_bytes());
    let mut machine = Machine::new();
    machine.load(&[Segment { addr: FLASH_BASE, data: image }]).unwrap();
    machine.reset().unwrap();
    machine
}

/// The cycles each instruction of `code` takes, run in order.
fn cycles(code: &[u16], setup: impl FnOnce(&mut Machine)) -> Vec<u32> {
    let mut machine = machine(code);
    setup(&mut machine);
    let mut result = Vec::new();
    let end = CODE + 2 * code.len() as u32;
    while machine.cpu.pc != end {
        let before = machine.cycles();
        machine.step().unwrap();
        result.push((machine.cycles() - before) as u32);
    }
    result
}

fn fault(code: &[u16], setup: impl FnOnce(&mut Machine)) -> Fault {
    let mut machine = machine(code);
    setup(&mut machine);
    loop {
        if let Err(fault) = machine.step() {
            return fault;
        }
        assert_ne!(machine.cpu.pc, CODE + 2 * code.len() as u32, "the code ran without a fault");
    }
}

#[test]
fn reset_takes_the_stack_pointer_and_entry_from_the_vector_table() {
    let machine = machine(&[]);
    assert_eq!(machine.cpu.sp(), STACK_TOP);
    assert_eq!(machine.cpu.msp(), STACK_TOP);
    assert_eq!(machine.cpu.pc, CODE);
}

#[test]
fn data_processing_takes_one_cycle() {
    // MOVS, ADDS, LSLS, ANDS, CMP, MOV high, ADD high, SXTB, REV, ADR,
    // ADD SP, NOP, CPSID, CPSIE.
    let code = [
        0x2001, 0x1840, 0x0080, 0x4008, 0x2800, 0x4680, 0x4440, 0xB240, 0xBA00, 0xA000, 0xB001,
        0xBF00, 0xB672, 0xB662,
    ];
    assert_eq!(cycles(&code, |_| {}), [1; 14]);
}

#[test]
fn multiply_takes_the_configured_cycles() {
    assert_eq!(cycles(&[0x4348], |_| {}), [1]);
    let mut slow = machine(&[0x4348]);
    slow.cpu =
        crate::Cpu::new(crate::Config { multiply_cycles: 32, ..crate::Config::cortex_m0plus() });
    slow.reset().unwrap();
    slow.step().unwrap();
    assert_eq!(slow.cycles(), 32);
}

#[test]
fn loads_and_stores_take_two_cycles() {
    // LDR literal, STR, LDR, STRB, LDRSH (register), STR SP, LDR SP.
    let code = [0x4800, 0x6008, 0x6808, 0x7008, 0x5E88, 0x9000, 0x9800];
    let setup = |m: &mut Machine| {
        m.cpu.r[1] = RAM_BASE;
        m.cpu.set_sp(RAM_BASE + 0x100);
    };
    assert_eq!(cycles(&code, setup), [2; 7]);
}

#[test]
fn multiple_transfers_take_one_cycle_plus_one_per_register() {
    // PUSH {r0-r2, lr}, POP {r0-r2}, POP {r0}, STM r3!, {r0, r1}, LDM r3, {r0-r2}
    let code = [0xB507, 0xBC07, 0xBC01, 0xC303, 0xCB07];
    let setup = |m: &mut Machine| m.cpu.r[3] = RAM_BASE;
    assert_eq!(cycles(&code, setup), [5, 4, 2, 3, 4]);
}

#[test]
fn branches_take_two_cycles_and_three_for_calls() {
    let code = [
        0xD0FF, // BEQ to the next instruction, not taken
        0xD1FF, // BNE to the next instruction, taken
        0xE7FF, // B to the next instruction
        0xF000, 0xF800, // BL to the next instruction
        0x4700, // BX r0
        0xBF00, 0xBF00,
    ];
    let mut m = machine(&code);
    m.cpu.r[0] = (CODE + 14) | 1;
    let mut got = vec![];
    for _ in 0..5 {
        let before = m.cycles();
        m.step().unwrap();
        got.push(m.cycles() - before);
    }
    assert_eq!(got, [1, 2, 2, 3, 2]);
    assert_eq!(m.cpu.pc, CODE + 14);
    assert_eq!(m.cpu.lr, (CODE + 10) | 1);
}

#[test]
fn writing_pc_takes_two_cycles_and_pop_into_pc_four_plus_registers() {
    // MOV pc, r0 (over a NOP); PUSH {lr}; POP {pc}.
    let mut m = machine(&[0x4687, 0xBF00, 0xB500, 0xBD00, 0xBF00]);
    m.cpu.r[0] = CODE + 4;
    m.cpu.lr = (CODE + 8) | 1;
    m.step().unwrap();
    assert_eq!((m.cycles(), m.cpu.pc), (2, CODE + 4));
    m.step().unwrap(); // PUSH {lr}
    let before = m.cycles();
    m.step().unwrap(); // POP {pc}
    assert_eq!((m.cycles() - before, m.cpu.pc), (4, CODE + 8));
}

#[test]
fn system_instructions_take_three_cycles() {
    // MRS r0, APSR; MSR APSR, r0; DSB; DMB; ISB.
    let code = [0xF3EF, 0x8000, 0xF380, 0x8800, 0xF3BF, 0x8F4F, 0xF3BF, 0x8F5F, 0xF3BF, 0x8F6F];
    assert_eq!(cycles(&code, |_| {}), [3; 5]);
}

#[test]
fn wfi_sleeps_and_wfe_sleeps_unless_an_event_is_pending() {
    let mut m = machine(&[0xBF30]); // WFI
    m.step().unwrap();
    assert!(m.cpu.sleeping());
    assert_eq!(m.cycles(), 2);

    let mut m = machine(&[0xBF20]); // WFE
    m.step().unwrap();
    assert!(m.cpu.sleeping());

    // SEV, then WFE consumes the event and carries on; a second WFE sleeps.
    let mut m = machine(&[0xBF40, 0xBF20, 0xBF20]);
    m.step().unwrap();
    m.step().unwrap();
    assert!(!m.cpu.sleeping());
    m.step().unwrap();
    assert!(m.cpu.sleeping());
}

#[test]
fn the_bare_machine_reports_sleep() {
    let mut m = machine(&[0xBF00, 0xBF30]);
    assert_eq!(m.run(10).unwrap(), crate::bare::Stop::Asleep);
}

#[test]
fn shifts_by_registers_use_the_bottom_byte() {
    // LSLS r0, r1 with r1 = 0x101: a shift by 1, not by 257.
    let mut m = machine(&[0x4088]);
    m.cpu.r[0] = 0x8000_0001;
    m.cpu.r[1] = 0x101;
    m.step().unwrap();
    assert_eq!(m.cpu.r[0], 2);
    assert!(m.cpu.flag(flag::C));
}

#[test]
fn writes_to_sp_keep_it_word_aligned() {
    // MOV sp, r0
    let mut m = machine(&[0x4685]);
    m.cpu.r[0] = RAM_BASE + 0x103;
    m.step().unwrap();
    assert_eq!(m.cpu.sp(), RAM_BASE + 0x100);
}

#[test]
fn thread_mode_can_switch_to_the_process_stack() {
    // MSR PSP, r0; MSR CONTROL, r1; MOV r2, sp; MRS r3, MSP
    let mut m = machine(&[0xF380, 0x8809, 0xF381, 0x8814, 0x466A, 0xF3EF, 0x8308]);
    m.cpu.r[0] = RAM_BASE + 0x800;
    m.cpu.r[1] = 2;
    m.run(4).unwrap();
    assert_eq!(m.cpu.r[2], RAM_BASE + 0x800);
    assert_eq!(m.cpu.r[3], STACK_TOP);
    assert_eq!(m.cpu.control(), 2);
}

#[test]
fn unprivileged_code_cannot_change_privileged_state() {
    // MSR CONTROL, r0 (nPRIV); then MSR PRIMASK, r1; CPSID i; MSR MSP, r2;
    // MSR CONTROL, r3 (back to privileged).
    let mut m = machine(&[0xF380, 0x8814, 0xF381, 0x8810, 0xB672, 0xF382, 0x8808, 0xF383, 0x8814]);
    m.cpu.r[0] = 1;
    m.cpu.r[1] = 1;
    m.cpu.r[2] = RAM_BASE;
    m.cpu.r[3] = 0;
    m.run(5).unwrap();
    assert_eq!(m.cpu.control(), 1, "unprivileged code cannot make itself privileged");
    assert!(!m.cpu.primask);
    assert_eq!(m.cpu.msp(), STACK_TOP);
}

#[test]
fn msr_writes_only_the_condition_flags() {
    let mut m = machine(&[0xF380, 0x8800]); // MSR APSR, r0
    m.cpu.r[0] = 0xFFFF_FFFF;
    m.step().unwrap();
    assert_eq!(m.cpu.apsr, 0xF000_0000);
}

#[test]
fn unaligned_accesses_fault() {
    let setup = |m: &mut Machine| m.cpu.r[1] = RAM_BASE + 1;
    for op in [0x6808, 0x6008, 0x8808, 0x8008] {
        // LDR, STR, LDRH, STRH at an odd address
        assert_eq!(
            fault(&[op], setup),
            Fault::HardFault { pc: CODE, why: "an unaligned access" },
            "{op:#06x}"
        );
    }
    // Bytes are fine.
    let mut m = machine(&[0x7808]);
    setup(&mut m);
    m.step().unwrap();
}

#[test]
fn branching_without_the_thumb_bit_faults() {
    let setup = |m: &mut Machine| m.cpu.r[0] = CODE + 4;
    // BX itself succeeds; the instruction at the target raises the
    // HardFault.
    let mut m = machine(&[0x4700, 0xBF00, 0xBF00]);
    setup(&mut m);
    m.step().unwrap();
    assert_eq!(
        m.step(),
        Err(Fault::HardFault { pc: CODE + 4, why: "execution without the Thumb bit" })
    );
    // MOV pc does not interwork: bit 0 is ignored.
    let mut m = machine(&[0x4687, 0xBF00, 0xBF00]);
    setup(&mut m);
    m.step().unwrap();
    assert_eq!(m.cpu.pc, CODE + 4);
}

#[test]
fn bkpt_and_udf_raise_a_hard_fault() {
    assert_eq!(
        fault(&[0xBE00], |_| {}),
        Fault::HardFault { pc: CODE, why: "BKPT without a debugger" }
    );
    assert_eq!(
        fault(&[0xDE00], |_| {}),
        Fault::HardFault { pc: CODE, why: "an undefined instruction" }
    );
}

#[test]
fn undefined_encodings_are_invalid() {
    // CBZ, IT and a 32-bit Thumb-2 instruction do not exist on ARMv6-M.
    for code in [&[0xB100][..], &[0xBF08], &[0xF8D0, 0x0004], &[0xE800, 0x0000]] {
        assert_eq!(
            fault(code, |_| {}),
            Fault::HardFault { pc: CODE, why: "an undefined instruction" },
            "{code:04x?}"
        );
    }
}

#[test]
fn unpredictable_encodings_are_refused() {
    let unsupported = |code: &[u16]| {
        matches!(fault(code, |m| m.cpu.r[0] = RAM_BASE), Fault::Unpredictable { .. })
    };
    assert!(unsupported(&[0x44FF]), "ADD pc, pc");
    assert!(unsupported(&[0x4508]), "CMP with two low registers");
    assert!(unsupported(&[0x45F8]), "CMP with pc");
    assert!(unsupported(&[0x47F8]), "BLX pc");
    assert!(unsupported(&[0x4701]), "BX with nonzero low bits");
    assert!(unsupported(&[0xC000]), "STM with no registers");
    assert!(unsupported(&[0xC103]), "STM storing its base register, not as the lowest");
    assert!(unsupported(&[0xF38D, 0x8800]), "MSR from sp");
    assert!(unsupported(&[0xF3EF, 0x8004]), "MRS from an unknown register");
}

#[test]
fn unallocated_hints_are_refused() {
    assert!(matches!(fault(&[0xBF50], |_| {}), Fault::Unsupported { .. }));
}

#[test]
fn stm_may_store_its_base_register_as_the_lowest() {
    // STM r0!, {r0, r1}: stores the original r0.
    let mut m = machine(&[0xC003]);
    m.cpu.r[0] = RAM_BASE;
    m.cpu.r[1] = 7;
    m.step().unwrap();
    assert_eq!(m.mem.peek(RAM_BASE, Size::Word), Some(RAM_BASE));
    assert_eq!(m.cpu.r[0], RAM_BASE + 8);
}

#[test]
fn writes_to_flash_and_unmapped_addresses_fault() {
    let setup = |m: &mut Machine| m.cpu.r[1] = FLASH_BASE;
    assert_eq!(fault(&[0x6008], setup), Fault::BadDataAddress { addr: FLASH_BASE });
    let setup = |m: &mut Machine| m.cpu.r[1] = 0x4000_0000;
    assert_eq!(fault(&[0x6808], setup), Fault::BadDataAddress { addr: 0x4000_0000 });
}
