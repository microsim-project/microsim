//! Words: the index registers, their arithmetic, and the stack.

use microsim_asm::stm8_asm;
use microsim_core::ComponentFault;

use super::{fault, ram, run};
use crate::Registers;
use crate::bare::Machine;
use crate::flag::{C, H, N, V, Z};

const FLAGS: u8 = V | H | N | Z | C;

fn after(hex: &str) -> Registers {
    run(hex).cpu.registers()
}

/// X and the arithmetic flags after the program.
fn x_and_flags(hex: &str) -> (u16, u8) {
    let registers = after(hex);
    (registers.x, registers.cc & FLAGS)
}

/// ADDW sets H on a carry from bit 7. PM0044 rev 3, section 3.2 and
/// section 7.4, ADDW.
#[test]
fn addw_sets_half_carry_from_bit_7() {
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x00FF\n addw x, #1\n jra .")), (0x0100, H));
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x7FFF\n addw x, #1\n jra .")), (0x8000, V | H | N));
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0xFFFF\n addw x, #1\n jra .")), (0, H | Z | C));
}

/// SUBW sets H on a borrow from bit 7. PM0044 rev 3, section 7.4, SUBW.
#[test]
fn subw_sets_half_carry_from_bit_7() {
    let registers = after(stm8_asm!("ldw y, #0x0100\n subw y, #1\n jra ."));
    assert_eq!((registers.y, registers.cc & FLAGS), (0x00FF, H));
    let registers = after(stm8_asm!("ldw y, #0\n subw y, #1\n jra ."));
    assert_eq!((registers.y, registers.cc & FLAGS), (0xFFFF, H | N | C));
}

/// CPW sets V, N, Z and C, and leaves H. PM0044 rev 3, section 7.4, CPW.
#[test]
fn cpw_leaves_half_carry() {
    let hex = stm8_asm!("ldw x, #0x00FF\n addw x, #1\n cpw x, #0x0101\n jra .");
    assert_eq!(x_and_flags(hex), (0x0100, H | N | C));
}

/// With an indexed mode, CPW compares the other register: CPW Y,(X).
/// PM0044 rev 3, section 7.4, CPW.
#[test]
fn cpw_with_x_indexed_compares_y() {
    let hex = stm8_asm!(
        "mov 0x50, #0x12\n mov 0x51, #0x34\n ldw x, #0x50\n ldw y, #0x1234\n cpw y, (x)\n jra ."
    );
    assert_eq!(after(hex).cc & FLAGS, Z);
}

/// LDW sets N and Z, and LDW between registers none. PM0044 rev 3,
/// section 7.4, LDW.
#[test]
fn ldw_sets_n_and_z_except_between_registers() {
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x8000\n jra .")), (0x8000, N));
    assert_eq!(x_and_flags(stm8_asm!("ldw y, #0\n ldw x, #1\n ldw x, y\n jra .")), (0, 0));
}

/// A word is in memory with its most significant byte first. LDW (X),Y
/// stores Y, and LDW X,(X) loads X. PM0044 rev 3, section 7.4, LDW.
#[test]
fn ldw_stores_and_loads_big_endian() {
    let machine = run(stm8_asm!("ldw x, #0x50\n ldw y, #0x1234\n ldw (x), y\n ldw x, (x)\n jra ."));
    assert_eq!((ram(&machine, 0x50), ram(&machine, 0x51)), (0x12, 0x34));
    assert_eq!(machine.cpu.registers().x, 0x1234);
}

/// ADDW SP and SUB SP change SP by a byte, and no flag. PM0044 rev 3,
/// section 7.4, ADDW and SUB.
#[test]
fn sp_arithmetic_sets_no_flags() {
    let registers =
        after(stm8_asm!("ldw x, #0x0100\n ldw sp, x\n addw sp, #0xFF\n sub sp, #0x0F\n jra ."));
    assert_eq!((registers.sp, registers.cc & FLAGS), (0x01F0, 0));
}

/// PM0044 rev 3, section 7.4, EXG and EXGW.
#[test]
fn exchanges() {
    let registers = after(stm8_asm!(
        "ldw x, #0x1234\n ldw y, #0x5678\n exgw x, y\n ld a, #0xAB\n exg a, xl\n jra ."
    ));
    assert_eq!((registers.x, registers.y, registers.a), (0x56AB, 0x1234, 0x78));
    let machine = run(stm8_asm!("mov 0x50, #0x11\n ld a, #0x22\n exg a, 0x50\n jra ."));
    assert_eq!((ram(&machine, 0x50), machine.cpu.registers().a), (0x22, 0x11));
}

/// MUL multiplies XL by A, ignoring XH, and clears H and C. PM0044 rev 3,
/// section 7.4, MUL.
#[test]
fn mul_multiplies_the_low_byte() {
    let hex = stm8_asm!("scf\n ldw x, #0xFF20\n ld a, #0x10\n mul x, a\n jra .");
    assert_eq!(x_and_flags(hex), (0x0200, 0));
}

/// DIV puts the quotient in the register and the remainder in A. PM0044
/// rev 3, section 7.4, DIV.
#[test]
fn div_divides_by_a() {
    let registers = after(stm8_asm!("ldw y, #1000\n ld a, #7\n div y, a\n jra ."));
    assert_eq!((registers.y, registers.a, registers.cc & FLAGS), (142, 6, 0));
}

/// DIV by zero leaves the registers and sets C. PM0044 rev 3, section
/// 7.4, DIV.
#[test]
fn div_by_zero_sets_carry() {
    let registers = after(stm8_asm!("ldw x, #1000\n clr a\n div x, a\n jra ."));
    assert_eq!((registers.x, registers.a, registers.cc & C), (1000, 0, C));
}

/// DIV and DIVW take the cycles measured on an STM8S103F3 with TIM1, for
/// each of the 894 divisions in `division.txt`. PM0044 rev 3, section 7.4,
/// gives both "2 to 17" without saying what decides.
#[test]
fn divisions_take_the_cycles_of_an_stm8s103() {
    let mut rows = 0;
    let mut wrong = Vec::new();
    for line in include_str!("division.txt").lines().filter(|line| !line.starts_with('#')) {
        let [op, dividend, divisor, cycles] = line.split(' ').collect::<Vec<_>>()[..] else {
            panic!("not a row: {line}");
        };
        let word = |text| u16::from_str_radix(text, 16).unwrap();
        let (x, divisor) = (word(dividend), word(divisor));
        let mut machine = Machine::new();
        let (opcode, a, y) = match op {
            "div" => (0x62, divisor as u8, 0),
            "divw" => (0x65, 0, divisor),
            _ => panic!("not a division: {line}"),
        };
        machine.mem.poke(0x8000, opcode);
        machine.cpu.registers_set(Registers { a, x, y, sp: 0x0400, pc: 0x8000, cc: 0x28 });
        let took = machine.step().unwrap();
        if took != cycles.parse().unwrap() {
            wrong.push(format!("{line}: {took}"));
        }
        rows += 1;
    }
    assert_eq!(rows, 894);
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// Z is clear after a division by zero, whatever the dividend, as on an
/// STM8S103F3. PM0044 rev 3, section 7.4, has Z tell whether the quotient
/// is 0, which there is none of.
#[test]
fn a_division_by_zero_clears_z() {
    for hex in [
        stm8_asm!("clrw x\n clr a\n div x, a\n jra ."),
        stm8_asm!("clrw x\n clrw y\n divw x, y\n jra ."),
        stm8_asm!("ldw x, #1\n clr a\n div x, a\n jra ."),
    ] {
        assert_eq!(after(hex).cc & FLAGS, C);
    }
}

/// PM0044 rev 3, section 7.4, DIVW.
#[test]
fn divw_divides_x_by_y() {
    let registers = after(stm8_asm!("ldw x, #1000\n ldw y, #7\n divw x, y\n jra ."));
    assert_eq!((registers.x, registers.y, registers.cc & FLAGS), (142, 6, 0));
}

/// After DIVW by zero, X and Y are "indeterminate", PM0044 rev 3, section
/// 7.4, DIVW: using one is a fault, and loading it makes it defined again.
#[test]
fn divw_by_zero_leaves_x_and_y_undefined() {
    let hex = stm8_asm!("ldw x, #1000\n clrw y\n divw x, y\n ldw y, x\n jra .");
    assert!(matches!(fault(hex), ComponentFault::Undefined { .. }));
    let hex = stm8_asm!("ldw x, #1000\n clrw y\n divw x, y\n ld a, yl\n jra .");
    assert!(matches!(fault(hex), ComponentFault::Undefined { .. }));
    let hex = stm8_asm!("ldw x, #1000\n clrw y\n divw x, y\n ldw x, #1\n ldw y, x\n jra .");
    let registers = after(hex);
    assert_eq!((registers.y, registers.cc & C), (1, C), "DIVW by zero sets C");
}

/// RRWA rotates A and the register right by a byte, RLWA left. PM0044
/// rev 3, section 7.4, RRWA and RLWA.
#[test]
fn rrwa_and_rlwa_rotate_by_a_byte() {
    let registers = after(stm8_asm!("ldw x, #0x1234\n ld a, #0x56\n rrwa x\n jra ."));
    assert_eq!((registers.x, registers.a), (0x5612, 0x34));
    let registers = after(stm8_asm!("ldw x, #0x1234\n ld a, #0x56\n rlwa x\n jra ."));
    assert_eq!((registers.x, registers.a), (0x3456, 0x12));
}

/// The word operations on an index register. PM0044 rev 3, section 7.4.
#[test]
fn word_operations_on_an_index_register() {
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x8000\n negw x\n jra .")), (0x8000, V | N | C));
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x00FF\n cplw x\n jra .")), (0xFF00, N | C));
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x8001\n sllw x\n jra .")), (0x0002, C));
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x8001\n srlw x\n jra .")), (0x4000, C));
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x8001\n sraw x\n jra .")), (0xC000, N | C));
    assert_eq!(x_and_flags(stm8_asm!("scf\n ldw x, #0x4000\n rlcw x\n jra .")), (0x8001, N));
    assert_eq!(x_and_flags(stm8_asm!("scf\n ldw x, #0x0002\n rrcw x\n jra .")), (0x8001, N));
    assert_eq!(
        x_and_flags(stm8_asm!("scf\n ldw x, #0x7FFF\n incw x\n jra .")),
        (0x8000, V | N | C)
    );
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x8000\n decw x\n jra .")), (0x7FFF, V));
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x12F0\n swapw x\n jra .")), (0xF012, N));
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #1\n decw x\n tnzw x\n jra .")), (0, Z));
    assert_eq!(x_and_flags(stm8_asm!("ldw x, #0x8000\n clrw x\n jra .")), (0, Z));
}

/// PUSHW pushes the low byte first, so that the word is in memory with
/// its most significant byte first, and POPW takes it back. PM0044 rev 3,
/// section 7.4, PUSHW and POPW.
#[test]
fn pushw_and_popw() {
    let machine = run(stm8_asm!("ldw x, #0x1234\n pushw x\n popw y\n jra ."));
    let registers = machine.cpu.registers();
    let top = 0x17FF;
    assert_eq!((ram(&machine, top - 1), ram(&machine, top)), (0x12, 0x34));
    assert_eq!((registers.y, registers.sp), (0x1234, top as u16));
}

/// PUSH writes at SP and then decrements it, and POP increments SP and
/// then reads. PM0044 rev 3, section 7.4, PUSH and POP.
#[test]
fn push_and_pop() {
    let machine = run(stm8_asm!(
        "push #0x11\n ld a, #0x22\n push a\n mov 0x50, #0x33\n push 0x50\n pop 0x51\n pop a\n jra ."
    ));
    let top = 0x17FF;
    assert_eq!((ram(&machine, top), ram(&machine, top - 1)), (0x11, 0x22));
    assert_eq!(ram(&machine, 0x51), 0x33);
    assert_eq!(machine.cpu.registers().a, 0x22);
    assert_eq!(machine.cpu.registers().sp, top as u16 - 1);
}

/// POP CC sets every bit, with bit 6, as on an STM8S103F3. PM0044 rev 3,
/// section 3.2, and RM0016 rev 14, table 2, have bit 6 reserved.
#[test]
fn pop_cc_sets_every_bit() {
    assert_eq!(after(stm8_asm!("push #0xFF\n pop cc\n jra .")).cc, 0xFF);
    assert_eq!(after(stm8_asm!("push #0x40\n pop cc\n jra .")).cc, 0x40);
}
