//! Jumps, calls, returns, TRAP and reset.

use microsim_asm::stm8_asm;
use microsim_core::ComponentFault;
use microsim_loader::parse_ihex;

use super::{cycles, fault, machine, ram, run};
use crate::bare::Machine;
use crate::flag::{C, H, I0, I1, N, V, Z};

/// The top of the bare machine's stack.
const TOP: u32 = 0x17FF;

/// Whether the jump at the start of the program is taken with CC set to
/// `cc`. The program loads A with 2 if it is and 1 if not.
fn taken(hex: &str, cc: u8) -> bool {
    let mut machine = machine(hex);
    let registers = machine.cpu.registers();
    machine.cpu.set_registers(crate::Registers { cc, ..registers });
    machine.run(super::MAX_STEPS).unwrap();
    match machine.cpu.registers().a {
        1 => false,
        2 => true,
        a => panic!("the program ended with A = {a}"),
    }
}

/// Every flag that the conditions test, alone and in the pairs that tell
/// the signed and unsigned ones apart.
const CCS: [u8; 12] = [0, C, Z, N, V, H, I1, I1 | I0, C | Z, N | V, N | Z, V | Z];

/// Which of [`CCS`] take a jump.
fn which(hex: &str) -> Vec<u8> {
    CCS.into_iter().filter(|&cc| taken(hex, cc)).collect()
}

/// Each JRxx tests what PM0044 rev 3 gives it in section 7.4, JRxx, and in
/// table 42.
#[test]
fn conditional_jumps_test_their_flags() {
    let all = CCS.to_vec();
    assert_eq!(which(stm8_asm!("jrt yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")), all);
    assert_eq!(which(stm8_asm!("jrf yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")), []);
    assert_eq!(which(stm8_asm!("jrc yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")), [C, C | Z]);
    assert_eq!(
        which(stm8_asm!("jrnc yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")).len(),
        all.len() - 2
    );
    assert_eq!(
        which(stm8_asm!("jreq yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")),
        [Z, C | Z, N | Z, V | Z]
    );
    assert_eq!(
        which(stm8_asm!("jrne yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")).len(),
        all.len() - 4
    );
    assert_eq!(
        which(stm8_asm!("jrmi yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")),
        [N, N | V, N | Z]
    );
    assert_eq!(
        which(stm8_asm!("jrpl yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")).len(),
        all.len() - 3
    );
    assert_eq!(
        which(stm8_asm!("jrv yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")),
        [V, N | V, V | Z]
    );
    assert_eq!(
        which(stm8_asm!("jrnv yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")).len(),
        all.len() - 3
    );
    assert_eq!(which(stm8_asm!("jrh yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")), [H]);
    assert_eq!(
        which(stm8_asm!("jrnh yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")).len(),
        all.len() - 1
    );
    assert_eq!(
        which(stm8_asm!("jrugt yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")),
        [0, N, V, H, I1, I1 | I0, N | V]
    );
    assert_eq!(
        which(stm8_asm!("jrule yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")),
        [C, Z, C | Z, N | Z, V | Z]
    );
    assert_eq!(
        which(stm8_asm!("jrsgt yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")),
        [0, C, H, I1, I1 | I0, N | V]
    );
    assert_eq!(
        which(stm8_asm!("jrsle yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")),
        [Z, N, V, C | Z, N | Z, V | Z]
    );
    assert_eq!(
        which(stm8_asm!("jrsge yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")),
        [0, C, Z, H, I1, I1 | I0, C | Z, N | V]
    );
    assert_eq!(
        which(stm8_asm!("jrslt yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")),
        [N, V, N | Z, V | Z]
    );
    assert_eq!(which(stm8_asm!("jrm yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")), [I1 | I0]);
    assert_eq!(
        which(stm8_asm!("jrnm yes\n ld a, #1\n jra .\n yes: ld a, #2\n jra .")).len(),
        all.len() - 1
    );
}

/// JRULT is JRC and JRUGE JRNC: they share an opcode. PM0044 rev 3,
/// section 7.4, JRxx.
#[test]
fn unsigned_lower_is_carry() {
    assert_eq!(stm8_asm!("jrult .\n jruge ."), stm8_asm!("jrc .\n jrnc ."));
}

/// A relative jump takes 1 cycle, and 2 when it jumps. PM0044 rev 3,
/// section 7.4, JRxx.
#[test]
fn relative_jumps_take_a_cycle_more_to_jump() {
    assert_eq!(cycles(stm8_asm!("jreq next\n next: jrne end\n end: jra .")), [1, 2]);
}

/// JRIL and JRIH test an interrupt line that PM0044 and RM0016 do not
/// name for the STM8S, so they fault.
#[test]
fn jril_and_jrih_are_unsupported() {
    assert!(matches!(fault(stm8_asm!("jril .")), ComponentFault::Unsupported { .. }));
    assert!(matches!(fault(stm8_asm!("jrih .")), ComponentFault::Unsupported { .. }));
}

/// CALL pushes the return address, PCL first, and RET pops it. PM0044
/// rev 3, section 7.4, CALL and RET.
#[test]
fn call_pushes_the_return_address() {
    let machine = run(stm8_asm!("call sub\n jra .\n sub: ld a, #1\n ret"));
    assert_eq!((ram(&machine, TOP), ram(&machine, TOP - 1)), (0x03, 0x80));
    let registers = machine.cpu.registers();
    assert_eq!((registers.a, registers.pc, u32::from(registers.sp)), (1, 0x8003, TOP));
}

/// CALLR calls relative to the PC. PM0044 rev 3, section 7.4, CALLR.
#[test]
fn callr_pushes_the_return_address() {
    let machine = run(stm8_asm!("callr sub\n jra .\n sub: ret"));
    assert_eq!((ram(&machine, TOP), ram(&machine, TOP - 1)), (0x02, 0x80));
    assert_eq!(machine.cpu.registers().pc, 0x8002);
}

/// CALL (X) calls the address in X. PM0044 rev 3, section 7.4, CALL.
#[test]
fn call_indexed() {
    let machine = run(stm8_asm!("ldw x, #sub\n call (x)\n jra .\n sub: ld a, #1\n ret"));
    assert_eq!(machine.cpu.registers().a, 1);
}

/// CALLF pushes PCL, PCH and PCE, and RETF pops them. RETF changes no
/// flag. PM0044 rev 3, section 7.4, CALLF and RETF.
#[test]
fn callf_pushes_the_extended_return_address() {
    let machine = run(stm8_asm!("callf sub\n jra .\n sub: scf\n retf"));
    let stack = [ram(&machine, TOP), ram(&machine, TOP - 1), ram(&machine, TOP - 2)];
    assert_eq!(stack, [0x04, 0x80, 0x00]);
    let registers = machine.cpu.registers();
    assert_eq!((registers.pc, u32::from(registers.sp), registers.cc & C), (0x8004, TOP, C));
}

/// The program, linked at 0x8000, in flash at `base` instead, and the PC
/// there. The program has to be position independent.
fn machine_at(hex: &str, base: u32) -> Machine {
    let mut machine = machine(hex);
    let mut segments = parse_ihex(hex).unwrap();
    for segment in &mut segments {
        segment.addr += base - 0x8000;
    }
    machine.load(&segments).unwrap();
    let registers = machine.cpu.registers();
    machine.cpu.set_registers(crate::Registers { pc: base, ..registers });
    machine
}

/// JP keeps PCE: it jumps within the section. PM0044 rev 3, section 4.1.
#[test]
fn jp_stays_in_its_section() {
    let mut machine = machine_at(stm8_asm!("ldw x, #0x1234\n jp (x)"), 0x1_0000);
    machine.step().unwrap();
    machine.step().unwrap();
    assert_eq!(machine.cpu.registers().pc, 0x1_1234);
}

/// RET keeps PCE as well. PM0044 rev 3, section 4.1.
#[test]
fn call_and_ret_stay_in_their_section() {
    let mut machine = machine_at(stm8_asm!("callr sub\n jra .\n sub: ret"), 0x1_0000);
    machine.run(super::MAX_STEPS).unwrap();
    assert_eq!(machine.cpu.registers().pc, 0x1_0002);
    assert_eq!((ram(&machine, TOP), ram(&machine, TOP - 1)), (0x02, 0x00));
}

/// An indexed JP adds a 17-bit address to PCE. PM0044 rev 3, section 4.1.
#[test]
fn indexed_jp_reaches_the_next_section() {
    let mut machine = machine(stm8_asm!("ldw x, #0xFFFF\n jp (0x0011, x)"));
    machine.step().unwrap();
    machine.step().unwrap();
    assert_eq!(machine.cpu.registers().pc, 0x1_0010);
}

/// JPF jumps to a 24-bit address, and an instruction runs on into the
/// next section. PM0044 rev 3, section 4.1 and section 7.4, JPF.
#[test]
fn jpf_jumps_anywhere() {
    let mut machine = machine(stm8_asm!("jpf 0x00FFFF"));
    machine.mem.poke(0xFFFF, 0x9D);
    machine.step().unwrap();
    assert_eq!(machine.cpu.registers().pc, 0xFFFF);
    assert_eq!(machine.step(), Ok(1), "a NOP");
    assert_eq!(machine.cpu.registers().pc, 0x1_0000);
}

/// Reset starts at the reset vector, an INT, which takes 2 cycles.
/// PM0044 rev 3, section 4.1 and section 7.4, INT.
#[test]
fn reset_runs_the_reset_vector() {
    let mut machine = machine(stm8_asm!("int start\n start: ld a, #1\n jra ."));
    assert_eq!(machine.step(), Ok(2));
    assert_eq!(machine.cpu.registers().pc, 0x8004);
}

/// Reset sets the registers as DS7147 rev 10, section 6.2.3, table 10,
/// gives them, with SP at the end of the machine's RAM.
#[test]
fn reset_sets_the_registers() {
    let mut machine = run(stm8_asm!("ldw x, #1\n ldw y, #2\n ld a, #3\n push a\n rim\n jra ."));
    machine.reset();
    let expected = crate::Registers { a: 0, x: 0, y: 0, sp: TOP as u16, pc: 0x8000, cc: 0x28 };
    assert_eq!(machine.cpu.registers(), expected);
}

/// TRAP pushes PCL, PCH, PCE, YL, YH, XL, XH, A and CC, sets I1 and I0,
/// and goes to the vector at 0x8004. IRET pops them. PM0044 rev 3,
/// section 3.2, figure 2, and section 7.4, TRAP and IRET.
#[test]
fn trap_and_iret() {
    let machine = run(stm8_asm!(
        "int start\n int handler\n\
         start: ldw x, #0x1234\n ldw y, #0x5678\n ld a, #0x9A\n rim\n scf\n trap\n jra .\n\
         handler: ld a, #0\n clrw x\n clrw y\n rcf\n iret"
    ));
    let stack: Vec<u8> = (0..9).map(|i| ram(&machine, TOP - i)).collect();
    // TRAP is 11 bytes after the vectors, at 0x8013.
    let after = 0x8014;
    // RIM leaves I1, LD A,#0x9A sets N, and SCF C.
    let cc = I1 | N | C;
    assert_eq!(stack, [0x14, 0x80, 0x00, 0x78, 0x56, 0x34, 0x12, 0x9A, cc]);
    let registers = machine.cpu.registers();
    assert_eq!((registers.a, registers.x, registers.y), (0x9A, 0x1234, 0x5678));
    assert_eq!((registers.cc, u32::from(registers.sp)), (cc, TOP));
    assert_eq!(registers.pc, after);
}

/// TRAP masks interrupts at level 3. PM0044 rev 3, section 7.4, TRAP.
#[test]
fn trap_sets_level_3() {
    let hex = stm8_asm!("int start\n int handler\n start: rim\n trap\n handler: jra .");
    let registers = run(hex).cpu.registers();
    assert_eq!(registers.cc & (I1 | I0), I1 | I0);
}

/// TRAP takes 9 cycles and IRET 11. The INT at TRAP's vector takes 2.
/// PM0044 rev 3, section 7.4, TRAP, IRET and INT.
#[test]
fn trap_and_iret_take_their_cycles() {
    let hex = stm8_asm!("int start\n int handler\n start: trap\n jra .\n handler: iret");
    assert_eq!(cycles(hex), [2, 9, 2, 11]);
}

/// BREAK is a NOP without a debugger. PM0044 rev 3, section 7.4, BREAK.
#[test]
fn break_is_a_nop() {
    let registers = run(stm8_asm!("break\n jra .")).cpu.registers();
    assert_eq!((registers.pc, registers.cc), (0x8001, I1 | I0));
}

/// WFE waits for an event from a peripheral, PM0044 rev 3, section 7.4,
/// WFE. RM0016 rev 14 names none for the STM8S, so it faults.
#[test]
fn wfe_is_unsupported() {
    assert!(matches!(fault(stm8_asm!("wfe")), ComponentFault::Unsupported { .. }));
}

/// An illegal opcode stops the step, and the core is as it was before.
/// On hardware it resets the MCU. PM0044 rev 3, section 4.1.
#[test]
fn an_illegal_opcode_leaves_the_core_as_it_was() {
    let mut machine = machine(stm8_asm!("ld a, #5\n .db 0x75"));
    machine.step().unwrap();
    let before = machine.cpu.registers();
    let now = machine.cycles();
    assert_eq!(machine.step(), Err(ComponentFault::InvalidOpcode { pc: 0x8002, opcode: 0x75 }));
    assert_eq!((machine.cpu.registers(), machine.cycles()), (before, now));
}

/// An opcode that is legal alone can be illegal after a prefix, which
/// the opcode then carries in the byte above it.
#[test]
fn an_illegal_opcode_after_a_prefix() {
    let hex = stm8_asm!(".db 0x90, 0x00");
    assert_eq!(fault(hex), ComponentFault::InvalidOpcode { pc: 0x8000, opcode: 0x9000 });
}
