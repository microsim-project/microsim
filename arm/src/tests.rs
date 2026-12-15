//! Unit tests for what the Unicorn comparison cannot check: cycle counts,
//! sleep and events, privilege, and the instructions that must stop the run.
//!
//! Programs are written with `thumb_asm!`, except where a test is about an
//! encoding the assembler refuses or would encode differently.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_loader::{EM_ARM, Segment, parse_elf};

use crate::Size;
use crate::bare::{FLASH_BASE, Machine, RAM_BASE, RAM_SIZE};
use crate::cpu::flag;

const STACK_TOP: u32 = RAM_BASE + RAM_SIZE;
const CODE: u32 = FLASH_BASE + 8;

/// The halfwords of a program from `thumb_asm!`. It is linked at the start
/// of flash and runs at [`CODE`], so it must not use its own absolute
/// addresses.
fn code(elf: &[u8]) -> Vec<u16> {
    let segments = parse_elf(elf, EM_ARM).unwrap();
    let [segment] = &segments[..] else { panic!("one segment of code") };
    assert_eq!(segment.addr, FLASH_BASE);
    segment.data.chunks(2).map(|h| u16::from_le_bytes([h[0], h[1]])).collect()
}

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
    let code = code(thumb_asm!(
        "
        movs r0, #1
        adds r0, r0, r1
        lsls r0, r0, #2
        ands r0, r1
        cmp r0, #0
        mov r8, r0
        add r0, r8
        sxtb r0, r0
        rev r0, r0
        add r0, pc, #0      @ ADR
        add sp, #4
        .inst.n 0xbf00      @ NOP, the hint
        cpsid i
        cpsie i
        "
    ));
    assert_eq!(cycles(&code, |_| {}), [1; 14]);
}

#[test]
fn multiply_takes_the_configured_cycles() {
    let muls = code(thumb_asm!("muls r0, r1, r0"));
    assert_eq!(cycles(&muls, |_| {}), [1]);
    let mut slow = machine(&muls);
    slow.cpu =
        crate::Cpu::new(crate::Config { multiply_cycles: 32, ..crate::Config::cortex_m0plus() });
    slow.reset().unwrap();
    slow.step().unwrap();
    assert_eq!(slow.cycles(), 32);
}

#[test]
fn loads_and_stores_take_two_cycles() {
    let code = code(thumb_asm!(
        "
        .p2align 2
        ldr r0, [pc, #0]
        str r0, [r1]
        ldr r0, [r1]
        strb r0, [r1]
        ldrh r0, [r1]
        ldrsh r0, [r1, r2]
        str r0, [sp]
        ldr r0, [sp]
        "
    ));
    let setup = |m: &mut Machine| {
        m.cpu.r[1] = RAM_BASE;
        m.cpu.set_sp(RAM_BASE + 0x100);
    };
    assert_eq!(cycles(&code, setup), [2; 8]);
}

#[test]
fn multiple_transfers_take_one_cycle_plus_one_per_register() {
    let code = code(thumb_asm!(
        "
        push {r0-r2, lr}
        pop {r0-r2}
        pop {r0}
        stm r3!, {r0, r1}
        ldm r3!, {r0-r2}
        "
    ));
    let setup = |m: &mut Machine| m.cpu.r[3] = RAM_BASE;
    assert_eq!(cycles(&code, setup), [5, 4, 2, 3, 4]);
}

#[test]
fn branches_take_two_cycles_and_three_for_calls() {
    let code = code(thumb_asm!(
        "
            beq 1f      @ not taken
        1:  bne 2f      @ taken
        2:  b 3f
        3:  bl 4f
        4:  bx r0
            nop
            nop
        "
    ));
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
    let mut m = machine(&code(thumb_asm!(
        "
        mov pc, r0      @ over the NOP
        nop
        push {lr}
        pop {pc}
        nop
        "
    )));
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
    let code = code(thumb_asm!(
        "
        mrs r0, apsr
        msr apsr, r0
        dsb sy
        dmb sy
        isb sy
        "
    ));
    assert_eq!(cycles(&code, |_| {}), [3; 5]);
}

#[test]
fn wfi_sleeps_and_wfe_sleeps_unless_an_event_is_pending() {
    let mut m = machine(&code(thumb_asm!("wfi")));
    m.step().unwrap();
    assert!(m.cpu.sleeping());
    assert_eq!(m.cycles(), 2);

    let mut m = machine(&code(thumb_asm!("wfe")));
    m.step().unwrap();
    assert!(m.cpu.sleeping());

    // SEV, then WFE consumes the event and carries on; a second WFE sleeps.
    let mut m = machine(&code(thumb_asm!(
        "
        sev
        wfe
        wfe
        "
    )));
    m.step().unwrap();
    m.step().unwrap();
    assert!(!m.cpu.sleeping());
    m.step().unwrap();
    assert!(m.cpu.sleeping());
}

#[test]
fn the_bare_machine_reports_sleep() {
    let mut m = machine(&code(thumb_asm!(
        "
        nop
        wfi
        "
    )));
    assert_eq!(m.run(10).unwrap(), crate::bare::Stop::Asleep);
}

#[test]
fn shifts_by_registers_use_the_bottom_byte() {
    // r1 = 0x101: a shift by 1, not by 257.
    let mut m = machine(&code(thumb_asm!("lsls r0, r1")));
    m.cpu.r[0] = 0x8000_0001;
    m.cpu.r[1] = 0x101;
    m.step().unwrap();
    assert_eq!(m.cpu.r[0], 2);
    assert!(m.cpu.flag(flag::C));
}

#[test]
fn writes_to_sp_keep_it_word_aligned() {
    let mut m = machine(&code(thumb_asm!("mov sp, r0")));
    m.cpu.r[0] = RAM_BASE + 0x103;
    m.step().unwrap();
    assert_eq!(m.cpu.sp(), RAM_BASE + 0x100);
}

#[test]
fn thread_mode_can_switch_to_the_process_stack() {
    let mut m = machine(&code(thumb_asm!(
        "
        msr psp, r0
        msr control, r1
        mov r2, sp
        mrs r3, msp
        "
    )));
    m.cpu.r[0] = RAM_BASE + 0x800;
    m.cpu.r[1] = 2;
    m.run(4).unwrap();
    assert_eq!(m.cpu.r[2], RAM_BASE + 0x800);
    assert_eq!(m.cpu.r[3], STACK_TOP);
    assert_eq!(m.cpu.control(), 2);
}

#[test]
fn unprivileged_code_cannot_change_privileged_state() {
    let mut m = machine(&code(thumb_asm!(
        "
        msr control, r0     @ nPRIV
        msr primask, r1
        cpsid i
        msr msp, r2
        msr control, r3     @ back to privileged
        "
    )));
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
    let mut m = machine(&code(thumb_asm!("msr apsr, r0")));
    m.cpu.r[0] = 0xFFFF_FFFF;
    m.step().unwrap();
    assert_eq!(m.cpu.apsr, 0xF000_0000);
}

#[test]
fn unaligned_accesses_fault() {
    let setup = |m: &mut Machine| m.cpu.r[1] = RAM_BASE + 1;
    for (name, program) in [
        ("LDR", thumb_asm!("ldr r0, [r1]")),
        ("STR", thumb_asm!("str r0, [r1]")),
        ("LDRH", thumb_asm!("ldrh r0, [r1]")),
        ("STRH", thumb_asm!("strh r0, [r1]")),
    ] {
        assert_eq!(
            fault(&code(program), setup),
            Fault::HardFault { pc: CODE, why: "an unaligned access" },
            "{name}"
        );
    }
    // Bytes are fine.
    let mut m = machine(&code(thumb_asm!("ldrb r0, [r1]")));
    setup(&mut m);
    m.step().unwrap();
}

#[test]
fn branching_without_the_thumb_bit_faults() {
    let setup = |m: &mut Machine| m.cpu.r[0] = CODE + 4;
    // BX itself succeeds; the instruction at the target raises the
    // HardFault.
    let mut m = machine(&code(thumb_asm!(
        "
        bx r0
        nop
        nop
        "
    )));
    setup(&mut m);
    m.step().unwrap();
    assert_eq!(
        m.step(),
        Err(Fault::HardFault { pc: CODE + 4, why: "execution without the Thumb bit" })
    );
    // MOV pc does not interwork: bit 0 is ignored.
    let mut m = machine(&code(thumb_asm!(
        "
        mov pc, r0
        nop
        nop
        "
    )));
    setup(&mut m);
    m.step().unwrap();
    assert_eq!(m.cpu.pc, CODE + 4);
}

#[test]
fn bkpt_and_udf_raise_a_hard_fault() {
    assert_eq!(
        fault(&code(thumb_asm!("bkpt #0")), |_| {}),
        Fault::HardFault { pc: CODE, why: "BKPT without a debugger" }
    );
    assert_eq!(
        fault(&code(thumb_asm!("udf #0")), |_| {}),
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
    // Stores the original r0.
    let mut m = machine(&code(thumb_asm!("stm r0!, {r0, r1}")));
    m.cpu.r[0] = RAM_BASE;
    m.cpu.r[1] = 7;
    m.step().unwrap();
    assert_eq!(m.mem.peek(RAM_BASE, Size::Word), Some(RAM_BASE));
    assert_eq!(m.cpu.r[0], RAM_BASE + 8);
}

#[test]
fn writes_to_flash_and_unmapped_addresses_fault() {
    let setup = |m: &mut Machine| m.cpu.r[1] = FLASH_BASE;
    let str = code(thumb_asm!("str r0, [r1]"));
    assert_eq!(fault(&str, setup), Fault::BadDataAddress { addr: FLASH_BASE });
    let setup = |m: &mut Machine| m.cpu.r[1] = 0x4000_0000;
    let ldr = code(thumb_asm!("ldr r0, [r1]"));
    assert_eq!(fault(&ldr, setup), Fault::BadDataAddress { addr: 0x4000_0000 });
}
