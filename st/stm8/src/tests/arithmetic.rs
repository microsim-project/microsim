//! Arithmetic and logic on bytes: on A, and read-modify-write in memory.

use microsim_asm::stm8_asm;
use microsim_core::ComponentFault;

use super::{ram, run};
use crate::flag::{C, H, I0, I1, N, V, Z};

/// The flags of CC that arithmetic sets.
const FLAGS: u8 = V | H | N | Z | C;

/// A and the arithmetic flags after the program.
fn a_and_flags(hex: &str) -> (u8, u8) {
    let registers = run(hex).cpu.registers();
    (registers.a, registers.cc & FLAGS)
}

/// The example of PM0044: 0xB5 + 0x94 = 0x149, which carries. Both are
/// negative and the result is not, which overflows.
///
/// PM0044 rev 3, section 3.2, and section 7.4, ADD.
#[test]
fn add_carries_out_of_bit_7() {
    let hex = stm8_asm!("ld a, #0xB5\n add a, #0x94\n jra .");
    assert_eq!(a_and_flags(hex), (0x49, V | C));
}

/// PM0044 rev 3, section 7.4, ADD: H is the carry from bit 3, V a signed
/// overflow.
#[test]
fn add_sets_half_carry_and_overflow() {
    let hex = stm8_asm!("ld a, #0x7F\n add a, #0x01\n jra .");
    assert_eq!(a_and_flags(hex), (0x80, V | H | N));
}

/// PM0044 rev 3, section 7.4, ADC.
#[test]
fn adc_adds_the_carry() {
    let hex = stm8_asm!("scf\n ld a, #0x0F\n adc a, #0x00\n jra .");
    assert_eq!(a_and_flags(hex), (0x10, H));
}

/// C is the borrow, and V a signed overflow. PM0044 rev 3, section 7.4,
/// SUB.
#[test]
fn sub_borrows_and_overflows() {
    let hex = stm8_asm!("ld a, #0x00\n sub a, #0x01\n jra .");
    assert_eq!(a_and_flags(hex), (0xFF, N | C));
    let hex = stm8_asm!("ld a, #0x80\n sub a, #0x01\n jra .");
    assert_eq!(a_and_flags(hex), (0x7F, V));
}

/// SUB, SBC and CP leave H as it was. PM0044 rev 3, section 7.4, SUB.
#[test]
fn sub_leaves_half_carry() {
    let hex = stm8_asm!("ld a, #0x0F\n add a, #0x01\n sub a, #0x01\n jra .");
    assert_eq!(a_and_flags(hex), (0x0F, H));
}

/// PM0044 rev 3, section 7.4, SBC.
#[test]
fn sbc_subtracts_the_carry() {
    let hex = stm8_asm!("scf\n ld a, #0x10\n sbc a, #0x0F\n jra .");
    assert_eq!(a_and_flags(hex), (0x00, Z));
}

/// CP sets the flags of the subtraction, and A keeps its value. PM0044
/// rev 3, section 7.4, CP.
#[test]
fn cp_leaves_a() {
    let hex = stm8_asm!("ld a, #5\n cp a, #6\n jra .");
    assert_eq!(a_and_flags(hex), (5, N | C));
}

/// AND, OR, XOR and BCP set N and Z, and leave V and C. PM0044 rev 3,
/// section 7.4, AND, OR, XOR and BCP.
#[test]
fn logic_sets_only_n_and_z() {
    let hex = stm8_asm!("ld a, #0x7F\n add a, #0x01\n scf\n ld a, #0xF0\n and a, #0x0F\n jra .");
    assert_eq!(a_and_flags(hex), (0x00, V | H | Z | C));
    let hex = stm8_asm!("ld a, #0x40\n or a, #0x80\n jra .");
    assert_eq!(a_and_flags(hex), (0xC0, N));
    let hex = stm8_asm!("ld a, #0x81\n xor a, #0x81\n jra .");
    assert_eq!(a_and_flags(hex), (0x00, Z));
}

/// BCP ANDs without changing A. PM0044 rev 3, section 7.4, BCP.
#[test]
fn bcp_leaves_a() {
    let hex = stm8_asm!("ld a, #0x80\n bcp a, #0x80\n jra .");
    assert_eq!(a_and_flags(hex), (0x80, N));
}

/// LD from memory and to memory sets N and Z, and LD between registers
/// none. PM0044 rev 3, section 7.4, LD.
#[test]
fn ld_sets_n_and_z_except_between_registers() {
    let hex = stm8_asm!("ld a, #0x00\n jra .");
    assert_eq!(a_and_flags(hex), (0x00, Z));
    let hex = stm8_asm!("ld a, #0x90\n ld 0x50, a\n ld a, #0x01\n ld xl, a\n ld a, xh\n jra .");
    assert_eq!(a_and_flags(hex), (0x00, 0), "LD A,XH sets no flag");
    let machine = run(stm8_asm!("ld a, #0x90\n ld 0x50, a\n jra ."));
    assert_eq!(ram(&machine, 0x50), 0x90);
    assert_eq!(machine.cpu.registers().cc & FLAGS, N);
}

/// NEG of 0x80 overflows, and C is set unless the operand was 0. PM0044
/// rev 3, section 7.4, NEG.
#[test]
fn neg_negates() {
    let hex = stm8_asm!("ld a, #0x01\n neg a\n jra .");
    assert_eq!(a_and_flags(hex), (0xFF, N | C));
    let hex = stm8_asm!("ld a, #0x80\n neg a\n jra .");
    assert_eq!(a_and_flags(hex), (0x80, V | N | C));
    let hex = stm8_asm!("ld a, #0x00\n neg a\n jra .");
    assert_eq!(a_and_flags(hex), (0x00, Z));
}

/// PM0044 rev 3, section 7.4, CPL: C is set.
#[test]
fn cpl_complements_and_sets_carry() {
    let hex = stm8_asm!("ld a, #0x0F\n cpl a\n jra .");
    assert_eq!(a_and_flags(hex), (0xF0, N | C));
}

/// PM0044 rev 3, section 7.4, SLL, SRL and SRA.
#[test]
fn shifts_move_a_bit_into_carry() {
    assert_eq!(a_and_flags(stm8_asm!("ld a, #0x81\n sll a\n jra .")), (0x02, C));
    assert_eq!(a_and_flags(stm8_asm!("ld a, #0x81\n srl a\n jra .")), (0x40, C));
    assert_eq!(a_and_flags(stm8_asm!("ld a, #0x81\n sra a\n jra .")), (0xC0, N | C));
}

/// The rotations go through C. PM0044 rev 3, section 7.4, RLC and RRC.
#[test]
fn rotations_go_through_carry() {
    assert_eq!(a_and_flags(stm8_asm!("scf\n ld a, #0x40\n rlc a\n jra .")), (0x81, N));
    assert_eq!(a_and_flags(stm8_asm!("scf\n ld a, #0x02\n rrc a\n jra .")), (0x81, N));
    assert_eq!(a_and_flags(stm8_asm!("rcf\n ld a, #0x01\n rrc a\n jra .")), (0x00, Z | C));
}

/// INC and DEC overflow at the sign, and leave C. PM0044 rev 3, section
/// 7.4, INC and DEC.
#[test]
fn inc_and_dec_overflow_at_the_sign() {
    assert_eq!(a_and_flags(stm8_asm!("scf\n ld a, #0x7F\n inc a\n jra .")), (0x80, V | N | C));
    assert_eq!(a_and_flags(stm8_asm!("ld a, #0x80\n dec a\n jra .")), (0x7F, V));
    assert_eq!(a_and_flags(stm8_asm!("ld a, #0xFF\n inc a\n jra .")), (0x00, Z));
}

/// PM0044 rev 3, section 7.4, SWAP, TNZ and CLR.
#[test]
fn swap_tnz_and_clr() {
    assert_eq!(a_and_flags(stm8_asm!("ld a, #0x8F\n swap a\n jra .")), (0xF8, N));
    assert_eq!(a_and_flags(stm8_asm!("ld a, #0x00\n inc a\n dec a\n tnz a\n jra .")), (0, Z));
    assert_eq!(a_and_flags(stm8_asm!("ld a, #0x80\n clr a\n jra .")), (0, Z));
}

/// A read-modify-write instruction writes its result back to memory.
/// PM0044 rev 3, section 7.4, INC.
#[test]
fn inc_in_memory_writes_back() {
    let machine = run(stm8_asm!("mov 0x50, #0x41\n inc 0x50\n jra ."));
    assert_eq!(ram(&machine, 0x50), 0x42);
}

/// TNZ only tests: on flash, which a bare machine cannot write, it runs
/// without a fault. PM0044 rev 3, section 7.4, TNZ.
#[test]
fn tnz_does_not_write() {
    let hex = stm8_asm!("tnz 0x8000\n jra .");
    assert_eq!(run(hex).cpu.registers().cc & FLAGS, 0);
    let hex = stm8_asm!("inc 0x8000\n jra .");
    assert_eq!(super::fault(hex), ComponentFault::ReadOnly { addr: 0x8000 });
}

/// SCF, RCF, CCF and RVF set, clear and complement C, and clear V.
/// PM0044 rev 3, section 7.4.
#[test]
fn carry_and_overflow_instructions() {
    assert_eq!(a_and_flags(stm8_asm!("scf\n jra .")).1, C);
    assert_eq!(a_and_flags(stm8_asm!("scf\n rcf\n jra .")).1, 0);
    assert_eq!(a_and_flags(stm8_asm!("ccf\n jra .")).1, C);
    let hex = stm8_asm!("ld a, #0x7F\n inc a\n rvf\n jra .");
    assert_eq!(a_and_flags(hex).1, N);
}

/// RIM sets level 0, I1 set and I0 clear, and SIM level 3, both set.
/// PM0044 rev 3, section 7.4, RIM and SIM.
#[test]
fn rim_and_sim_set_the_interrupt_level() {
    let level = |hex| run(hex).cpu.registers().cc & (I1 | I0);
    assert_eq!(level(stm8_asm!("rim\n jra .")), I1);
    assert_eq!(level(stm8_asm!("rim\n sim\n jra .")), I1 | I0);
}
