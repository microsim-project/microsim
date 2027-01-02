//! Unit tests for what the Unicorn comparison cannot check: cycle counts,
//! sleep and events, privilege, and the instructions that must stop the run.
//!
//! Programs are written with `thumb_asm!`, except where a test is about an
//! encoding the assembler refuses or would encode differently.

use microsim_asm::thumb_asm;
use microsim_core::ComponentFault;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use crate::Size;
use crate::bare::{FLASH_BASE, Machine, RAM_BASE, RAM_SIZE};
use crate::cpu::flag;

const STACK_TOP: u32 = RAM_BASE + RAM_SIZE;
const CODE: u32 = FLASH_BASE + 8;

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

fn fault(code: &[u16], setup: impl FnOnce(&mut Machine)) -> ComponentFault {
    let mut machine = machine(code);
    setup(&mut machine);
    loop {
        if let Err(fault) = machine.step() {
            return fault;
        }
        assert_ne!(machine.cpu.pc, CODE + 2 * code.len() as u32, "the code ran without a fault");
    }
}

/// Reset takes the main stack pointer from word 0 of the vector table and the
/// entry point from word 1.
///
/// DDI 0419E section B1.5.5, TakeReset(): SP_main is read from the vector table
/// at VTOR, which reset sets to 0, and the current stack is Main.
#[test]
fn reset_takes_the_stack_pointer_and_entry_from_the_vector_table() {
    let machine = machine(&[]);
    assert_eq!(machine.cpu.sp(), STACK_TOP);
    assert_eq!(machine.cpu.msp(), STACK_TOP);
    assert_eq!(machine.cpu.pc, CODE);
}

/// Data processing, ADR, ADD SP, NOP and CPS take one cycle each.
///
/// DDI 0484C table 3-1.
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

/// MULS takes one cycle, or 32 with the small multiplier.
///
/// DDI 0484C table 3-1: "1 or 32", which "Depends on multiplier
/// implementation".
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

/// Loads and stores take two cycles.
///
/// DDI 0484C table 3-1: "2 if to AHB interface or SCS, 1 if to single-cycle I/O
/// port". This core has no I/O port.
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

/// Single loads and stores on the I/O port take one cycle, and those elsewhere
/// two.
///
/// DDI 0484C table 3-1: "2 if to AHB interface or SCS, 1 if to single-cycle I/O
/// port". LDM and STM have no such note, and take 1+N.
#[test]
fn loads_and_stores_on_the_io_port_take_one_cycle() {
    let code = code(thumb_asm!(
        "
        str r0, [r1]
        ldr r0, [r1]
        strb r0, [r1]
        ldrh r0, [r1]
        ldrsh r0, [r1, r2]
        ldr r0, [r3]
        str r0, [r3]
        ldm r1!, {r0, r4}
        "
    ));
    let setup = |m: &mut Machine| {
        let io_port = Some((RAM_BASE, RAM_BASE + 0xFF));
        m.cpu = crate::Cpu::new(crate::Config { io_port, ..crate::Config::cortex_m0plus() });
        m.reset().unwrap();
        // The last addresses on the port, and the first after it.
        (m.cpu.r[1], m.cpu.r[3]) = (RAM_BASE + 0xFC, RAM_BASE + 0x100);
    };
    assert_eq!(cycles(&code, setup), [1, 1, 1, 1, 1, 2, 2, 3]);
}

/// The chip's wait states make each access of a load or store later, and the
/// instruction longer. An access without any, one on the I/O port and one to
/// the core's own registers are as before.
///
/// DDI 0484C section 3.3: "The cycle counts are based on a system with zero
/// wait-states".
#[test]
fn wait_states_make_loads_and_stores_longer() {
    let code = code(thumb_asm!(
        "
        str r0, [r1]
        ldr r0, [r1]
        strb r0, [r1]
        ldrh r0, [r1]
        ldm r1!, {r0, r4}
        push {r0, r4, r5}
        pop {r0, r4, r5}
        ldr r0, [r3]
        str r0, [r3]
        ldr r0, [r6]
        "
    ));
    let setup = |m: &mut Machine| {
        let wait_states: fn(u32, bool) -> u32 = |addr, write| match addr {
            0x2000_0000..0x2000_0100 if write => 3,
            0x2000_0000..0x2000_0100 => 2,
            _ => 0,
        };
        assert_eq!(RAM_BASE, 0x2000_0000);
        let wait_states = Some(wait_states);
        let io_port = Some((RAM_BASE + 0x100, RAM_BASE + 0x103));
        let config = crate::Config { io_port, wait_states, ..crate::Config::cortex_m0plus() };
        m.cpu = crate::Cpu::new(config);
        m.reset().unwrap();
        (m.cpu.r[1], m.cpu.r[3], m.cpu.r[6]) = (RAM_BASE, RAM_BASE + 0x100, 0xE000_E010);
        m.cpu.set_sp(RAM_BASE + 0x80);
    };
    assert_eq!(cycles(&code, setup), [5, 4, 5, 4, 7, 13, 10, 1, 1, 2]);
}

/// Running code on the I/O port faults.
///
/// DDI 0484C section 2.2.2: "You cannot execute code from the I/O port."
#[test]
fn code_does_not_run_from_the_io_port() {
    let code = code(thumb_asm!("bx r1"));
    let mut machine = machine(&code);
    let io_port = Some((RAM_BASE, RAM_BASE + 0xFF));
    machine.cpu = crate::Cpu::new(crate::Config { io_port, ..crate::Config::cortex_m0plus() });
    machine.reset().unwrap();
    machine.cpu.r[1] = RAM_BASE | 1;
    machine.step().unwrap();
    let fault = ComponentFault::BadProgramAddress { word_addr: RAM_BASE };
    assert_eq!(machine.step(), Err(fault));
}

/// LDM, STM, PUSH and POP take one cycle plus one per register.
///
/// DDI 0484C table 3-1: 1+N, where N counts LR in PUSH.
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

/// Taken branches and BX take two cycles, BL three, and a branch not taken one.
///
/// DDI 0484C table 3-1. DDI 0419E section A6.7.13: BL sets LR to the next
/// instruction's address with bit 0 set.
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

/// MOV PC takes two cycles, and POP into PC four plus one per other register.
///
/// DDI 0484C table 3-1: MOV PC, Rm takes 2, and POP {<loreglist>, PC} 3+N with
/// PC counted in N.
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

/// MRS, MSR and the barriers take three cycles.
///
/// DDI 0484C table 3-1.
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

/// An event that ends a WFE stays in the event register, so that the next WFE
/// does not sleep.
///
/// DDI 0419E section B1.5.18: "Any WFE wakeup event [...] sets the Event
/// Register", and "A WFE instruction clears the Event Register". So it is on an
/// RP2040 B1 with the SEV of the other core.
#[test]
fn an_event_that_ends_a_wfe_is_there_for_the_next() {
    let mut m = machine(&code(thumb_asm!("wfe\n wfe\n wfe")));
    m.step().unwrap();
    assert!(m.cpu.sleeping());
    m.cpu.event_receive();
    m.step().unwrap();
    assert!(!m.cpu.sleeping());
    m.step().unwrap();
    assert!(m.cpu.sleeping());
}

/// WFI sleeps, and WFE sleeps unless SEV has left an event to consume.
///
/// DDI 0419E sections B1.5.18 and B1.5.19. DDI 0484C table 3-1: both take two
/// cycles, which "Excludes time spent waiting for an interrupt or event".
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

/// A shift by a register shifts by its bottom byte.
///
/// DDI 0419E section A6.7.36: shift_n = UInt(R[m]<7:0>).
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

/// A write to SP clears its bottom two bits.
///
/// DDI 0419E section B1.4.7: the assignment form of R[] writes SP as
/// value<31:2>:'00'.
#[test]
fn writes_to_sp_keep_it_word_aligned() {
    let mut m = machine(&code(thumb_asm!("mov sp, r0")));
    m.cpu.r[0] = RAM_BASE + 0x103;
    m.step().unwrap();
    assert_eq!(m.cpu.sp(), RAM_BASE + 0x100);
}

/// Setting CONTROL.SPSEL in Thread mode makes the process stack the current
/// one.
///
/// DDI 0419E section B1.4.4: SPSEL = 1 "In Thread mode, use SP_process as the
/// current stack".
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

/// Unprivileged Thread mode cannot write CONTROL, PRIMASK or the stack
/// pointers, by MSR or CPS.
///
/// DDI 0419E section B4.2.3: "the processor ignores writes from unprivileged
/// Thread mode to any stack pointer, the EPSR, the IPSR, the masks, or
/// CONTROL". Section B4.2.1: "Any unprivileged code attempt to write the masks
/// is ignored."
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

/// MSR to the APSR writes only N, Z, C and V.
///
/// DDI 0419E section B1.4.2, figure B1-1, gives the APSR only those four, and
/// section B1.4.5 makes reserved bits RAZ/WI. The pseudocode in section B4.2.3
/// writes APSR<31:27>, as on ARMv7-M, where bit 27 is Q.
#[test]
fn msr_writes_only_the_condition_flags() {
    let mut m = machine(&code(thumb_asm!("msr apsr, r0")));
    m.cpu.r[0] = 0xFFFF_FFFF;
    m.step().unwrap();
    assert_eq!(m.cpu.apsr, 0xF000_0000);
}

/// Word and halfword accesses that are not naturally aligned raise a HardFault,
/// and byte accesses are fine.
///
/// DDI 0419E section A3.2.1: "Non word-aligned LDR and STR" and "Non
/// halfword-aligned LDR{S}H and STRH" always generate an alignment fault.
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
            ComponentFault::HardFault { pc: CODE, why: "an unaligned access" },
            "{name}"
        );
    }
    // Bytes are fine.
    let mut m = machine(&code(thumb_asm!("ldrb r0, [r1]")));
    setup(&mut m);
    m.step().unwrap();
}

/// BX to an address without bit 0 set faults at the target, and MOV PC ignores
/// bit 0.
///
/// DDI 0419E section A2.3.1: BXWritePC() sets EPSR.T from bit 0, "if EPSR.T ==
/// 0, a HardFault is taken on the next instruction". ALUWritePC() is
/// BranchWritePC(), which clears bit 0.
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
        Err(ComponentFault::HardFault { pc: CODE + 4, why: "execution without the Thumb bit" })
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

/// BKPT without a debugger and UDF raise a HardFault.
///
/// DDI 0419E section A6.7.12: BKPT "causes a HardFault exception or a debug
/// halt". Section A6.7.72: UDF "generates an Undefined Instruction exception",
/// which section B1.5.14 reports as a HardFault.
#[test]
fn bkpt_and_udf_raise_a_hard_fault() {
    assert_eq!(
        fault(&code(thumb_asm!("bkpt #0")), |_| {}),
        ComponentFault::HardFault { pc: CODE, why: "BKPT without a debugger" }
    );
    assert_eq!(
        fault(&code(thumb_asm!("udf #0")), |_| {}),
        ComponentFault::HardFault { pc: CODE, why: "an undefined instruction" }
    );
}

/// CBZ, IT and the 32-bit Thumb-2 instructions are undefined.
///
/// DDI 0419E section A5.1.1: "Unless otherwise specified, Thumb instructions
/// present in other architecture variants are UNDEFINED in ARMv6-M."
#[test]
fn undefined_encodings_are_invalid() {
    // CBZ, IT and a 32-bit Thumb-2 instruction do not exist on ARMv6-M.
    for code in [&[0xB100][..], &[0xBF08], &[0xF8D0, 0x0004], &[0xE800, 0x0000]] {
        assert_eq!(
            fault(code, |_| {}),
            ComponentFault::HardFault { pc: CODE, why: "an undefined instruction" },
            "{code:04x?}"
        );
    }
}

/// UNPREDICTABLE encodings stop the run instead of guessing.
///
/// DDI 0419E section A5.1.1, and each instruction's description in section A6.7
/// or B4.2.
#[test]
fn unpredictable_encodings_are_refused() {
    let unsupported = |code: &[u16]| {
        matches!(fault(code, |m| m.cpu.r[0] = RAM_BASE), ComponentFault::Unpredictable { .. })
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

/// Unallocated hints stop the run.
///
/// DDI 0419E section A5.2.5: they "execute as NOPs, but software must not use
/// them".
#[test]
fn unallocated_hints_are_refused() {
    assert!(matches!(fault(&[0xBF50], |_| {}), ComponentFault::Unsupported { .. }));
}

/// STM with write-back stores its base register's original value when it is
/// the lowest in the list.
///
/// DDI 0419E section A6.7.58: only a base register that is "not the
/// lowest-numbered register in the list" stores an UNKNOWN value.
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
    assert_eq!(fault(&str, setup), ComponentFault::BadDataAddress { addr: FLASH_BASE });
    let setup = |m: &mut Machine| m.cpu.r[1] = 0x4000_0000;
    let ldr = code(thumb_asm!("ldr r0, [r1]"));
    assert_eq!(fault(&ldr, setup), ComponentFault::BadDataAddress { addr: 0x4000_0000 });
}
