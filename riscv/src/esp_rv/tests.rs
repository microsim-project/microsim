//! Unit tests of the core on the bare machine.
//!
//! Programs are written with `riscv_asm!`. The integration test `esp_rv_diff`
//! compares the instructions with the Hazard3 core's, and `esp_rv_arch` runs
//! riscv-arch-test. These are about what is the core's own. The TRM is the
//! ESP32-C3 Technical Reference Manual, version 1.4.

use microsim_core::ComponentFault;
use microsim_loader::{EM_RISCV, LoadError, Segment, elf_parse};

use super::bare::{
    FLASH_BASE, FLASH_DATA_BASE, FLASH_SIZE, Machine, RAM_BASE, RAM_CODE_BASE, Stop,
};
use super::{Config, Cpu};
use crate::Size;

const S0: usize = 8;
const A0: usize = 10;
const A1: usize = 11;
const A2: usize = 12;
const A3: usize = 13;
const A4: usize = 14;
const A5: usize = 15;

/// Assemble a program without compressed instructions, unless it asks for them
/// with `.option rvc`.
macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32im_zicsr_zifencei", base = "0x42000000", $text)
    };
}

/// A machine with the program in flash.
fn machine(elf: &[u8]) -> Machine {
    let mut machine = Machine::new();
    machine.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    machine
}

/// Run the program until it jumps to itself.
#[track_caller]
fn run(elf: &[u8]) -> Machine {
    let mut machine = machine(elf);
    assert_eq!(machine.run(10_000), Ok(Stop::Halted));
    machine
}

/// Run the program until it stops with a fault.
#[track_caller]
fn fault(elf: &[u8]) -> ComponentFault {
    machine(elf).run(10_000).expect_err("the program stops with a fault")
}

/// Run the program until it jumps to itself. An illegal instruction traps.
#[track_caller]
fn run_illegal(elf: &[u8]) -> Machine {
    let mut machine = machine(elf);
    machine.allow_illegal = true;
    assert_eq!(machine.run(10_000), Ok(Stop::Halted));
    machine
}

// ---- the bare machine ----

/// TRM section 3.3.2 and table 3.3-1: the internal SRAM 1 is on the data bus
/// and on the instruction bus.
#[test]
fn each_memory_is_at_two_addresses() {
    let machine = run(asm!(
        "
        lui a0, 0x3fc80
        lui a1, 0x40380
        li a2, 0x1234
        sw a2, 16(a0)
        lw a3, 16(a1)
        lui a4, 0x3c000
        lw a4, 0(a4)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A3), 0x1234);
    // `lui a0, 0x3fc80` itself.
    assert_eq!(machine.cpu.x(A4), 0x3FC8_0537);
    assert_eq!(machine.mem.peek(RAM_BASE + 16, Size::Word), Some(0x1234));
    assert_eq!(machine.mem.peek(RAM_CODE_BASE + 16, Size::Word), Some(0x1234));
}

#[test]
fn a_segment_outside_flash_is_refused() {
    let segment = |addr| [Segment { addr, data: vec![0; 4] }];
    let mut machine = Machine::new();
    for addr in [FLASH_BASE, FLASH_BASE + FLASH_SIZE - 4, FLASH_DATA_BASE] {
        assert_eq!(machine.load(&segment(addr)), Ok(()));
    }
    for addr in [FLASH_BASE + FLASH_SIZE - 2, RAM_BASE, 0, u32::MAX] {
        assert_eq!(machine.load(&segment(addr)), Err(LoadError::OutOfRange { addr, len: 4 }));
    }
}

#[test]
fn an_access_that_memory_refuses_stops_the_run() {
    let elf = asm!("lui a0, 0x42000\nsw zero, 0x100(a0)");
    assert_eq!(fault(elf), ComponentFault::ReadOnly { addr: 0x4200_0100 });
    let elf = asm!("lui a0, 0x10000\nlw a1, 4(a0)");
    assert_eq!(fault(elf), ComponentFault::BadDataAddress { addr: 0x1000_0004 });
    let elf = asm!("lui a0, 0x10000\njr a0");
    assert_eq!(fault(elf), ComponentFault::BadProgramAddress { word_addr: 0x1000_0000 });
}

#[test]
fn a_run_ends_at_its_limit() {
    assert_eq!(machine(asm!("nop\nj . - 4")).run(100), Ok(Stop::Limit));
}

/// Time does not go back, and memory keeps what it has.
#[test]
fn reset_starts_the_program_again() {
    let mut machine = run(asm!(
        "
        csrr a3, mscratch
        lui a0, 0x3fc80
        lw a1, 0(a0)
        addi a1, a1, 1
        sw a1, 0(a0)
        csrw mscratch, a1
        j .
        "
    ));
    let cycles = machine.cycles();
    machine.reset();
    assert_eq!((machine.cpu.pc, machine.cpu.x(A1), machine.cycles()), (FLASH_BASE, 0, cycles));
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!((machine.cpu.x(A1), machine.cpu.x(A3)), (2, 0));
    assert_eq!(machine.cycles(), 2 * cycles);
}

// ---- instructions ----

/// TRM section 1.2: "RISC-V RV32IMC ISA".
#[test]
fn a_compressed_instruction_takes_two_bytes() {
    let machine = run(asm!(
        "
        .option rvc
        c.li a0, 5
        c.addi a0, 2
        auipc a1, 0
        c.j .
        "
    ));
    assert_eq!((machine.cpu.x(A0), machine.cpu.x(A1)), (7, FLASH_BASE + 4));
}

/// The core has no atomic instructions: misa has no A (TRM register 1.6).
#[test]
fn an_atomic_instruction_is_illegal() {
    // lr.w a0, (a1)
    let fault = fault(asm!(".word 0x1005a52f"));
    assert_eq!(fault, ComponentFault::InvalidOpcode { pc: FLASH_BASE, opcode: 0x1005_A52F });
}

#[test]
fn a_misaligned_load_or_store_works() {
    let machine = run(asm!(
        "
        lui a0, 0x3fc80
        li a1, 0x80818283
        sw a1, 1(a0)
        lw a2, 1(a0)
        lh a3, 3(a0)
        lhu a4, 1(a0)
        sh a1, 7(a0)
        lhu a5, 7(a0)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 0x8081_8283);
    assert_eq!(machine.cpu.x(A3), 0xFFFF_8081);
    assert_eq!(machine.cpu.x(A4), 0x8283);
    assert_eq!(machine.cpu.x(A5), 0x8283);
    assert_eq!(machine.mem.ram()[..9], [0, 0x83, 0x82, 0x81, 0x80, 0, 0, 0x83, 0x82]);
}

/// The cycles that each of the program's first instructions takes.
#[track_caller]
fn assert_cycles(elf: &[u8], expected: &[u32]) {
    let mut machine = machine(elf);
    let cycles: Vec<_> = expected.iter().map(|_| machine.step().unwrap()).collect();
    assert_eq!(cycles, expected);
}

/// No document has the cycles. They are measured with mpccr on an ESP32-C3 of
/// revision 0.4 on a carrier board, as the difference that one, two, three and
/// eight of the instruction make. So are those of the tests below.
#[test]
fn each_kind_of_instruction_takes_its_cycles() {
    let elf = asm!(
        "
        lui a0, 0x3fc80
        lw a1, 0(a0)
        nop
        lw a1, 2(a0)
        nop
        sw a1, 0(a0)
        sw a1, 2(a0)
        mul a1, a1, a1
        mulh a2, a1, a1
        mulhsu a2, a1, a1
        mulhu a2, a1, a1
        bnez zero, .
        beqz zero, . + 4
        j . + 4
        csrr a1, mscratch
        fence
        fence.i
        ecall
        "
    );
    assert_cycles(elf, &[1, 1, 1, 2, 1, 1, 2, 1, 5, 5, 5, 1, 3, 2, 1, 4, 4, 5]);
}

/// Measured with these operands: 0 / 1, 7 / 3, 0x7FFFFFFF / 0x7FFFFFFE, -7 / 3,
/// 7 / 0, 0x80000000 / -1, 0xFFFFFFFF / 7 without a sign and 0x12345678 % 7.
#[test]
fn a_division_takes_longer_by_a_smaller_divisor() {
    let cycles = |op: fn() -> &'static [u8], dividend, divisor| {
        let mut machine = machine(op());
        machine.cpu.set_x(A0, dividend);
        machine.cpu.set_x(A1, divisor);
        machine.step().unwrap()
    };
    let div = || asm!("div a2, a0, a1") as &[u8];
    let divu = || asm!("divu a2, a0, a1") as &[u8];
    let rem = || asm!("rem a2, a0, a1") as &[u8];
    assert_eq!(cycles(div, 0, 1), 34);
    assert_eq!(cycles(div, 7, 3), 33);
    assert_eq!(cycles(div, 0x7FFF_FFFF, 0x7FFF_FFFE), 4);
    assert_eq!(cycles(div, -7i32 as u32, 3), 33);
    assert_eq!(cycles(div, 7, 0), 35);
    assert_eq!(cycles(div, 0x8000_0000, u32::MAX), 34);
    assert_eq!(cycles(divu, u32::MAX, 7), 32);
    assert_eq!(cycles(rem, 0x1234_5678, 7), 32);
}

#[test]
fn an_instruction_waits_for_what_the_one_before_it_loads() {
    let elf = asm!(
        "
        lui a0, 0x3fc80
        lw a1, 0(a0)
        add a2, a2, a1
        lw a1, 0(a0)
        nop
        add a2, a2, a1
        lw a1, 0(a0)
        beqz a1, . + 4
        lw zero, 0(a0)
        add a2, a2, zero
        "
    );
    assert_cycles(elf, &[1, 1, 2, 1, 1, 1, 1, 4, 1, 1]);
}

/// Measured as AUIPC and a JALR from what it has, four cycles, and as a JALR
/// from a register set before to a RET, four too.
#[test]
fn a_jalr_waits_for_an_address_that_was_just_computed() {
    let elf = asm!(
        "
        auipc a3, 0
        jalr t0, 8(a3)
        addi a3, a3, 20
        nop
        jalr a3
        j .
        ret
        "
    );
    assert_cycles(elf, &[1, 3, 1, 1, 2, 2]);
}

/// The NOP of 32 bits is at 6, and no other is in two words.
#[test]
fn a_jump_to_an_instruction_in_two_words_costs_one_more() {
    let elf = asm!(
        "
        .option push
        .option rvc
        .option norelax
        .balign 4
        c.nop
        c.j 1f
    1:  c.j 2f
    2:  .option push
        .option norvc
        nop
        .option pop
        c.j 3f
    3:  c.nop
        .option pop
        "
    );
    assert_cycles(elf, &[1, 2, 2, 2, 2, 1]);
}

/// Measured with the SRAM's addresses there: one, two and three loads take 3, 4
/// and 5 cycles with what comes after them. Eight take 14, where these are 10.
#[test]
fn code_waits_for_an_access_to_data_on_the_instruction_bus() {
    let mut machine = machine(asm!(
        "
        lui a0, 0x40380
        lw a1, 0(a0)
        nop
        sw a1, 0(a0)
        sw a1, 0(a0)
        nop
        nop
        "
    ));
    let instruction_bus = Some((0x4000_0000, 0x4FFF_FFFF));
    machine.cpu = Cpu::new(Config { instruction_bus, ..Config::new(FLASH_BASE) });
    let cycles: Vec<_> = (0..7).map(|_| machine.step().unwrap()).collect();
    assert_eq!(cycles, [1, 1, 3, 1, 1, 3, 1]);
}

/// ESP32-C3 Series SoC Errata v1.4, section 3.1 (CPU-863).
#[test]
fn a_store_after_a_split_load_from_read_only_memory_stops_the_run() {
    // Flash is read-only with a locked region, and RAM is open.
    let elf = asm!(
        "
        lui a0, 0x3c000
        lui a1, 0x3fc80
        li a2, 0x0f001fff
        csrw pmpaddr0, a2
        li a2, 0x99
        csrw pmpcfg0, a2
        lw a3, 2(a0)
        sw a3, 0(a1)
        j .
        "
    );
    assert!(matches!(fault(elf), ComponentFault::Unpredictable { pc: 0x4200_0020, .. }));
}

/// The workaround of ESP32-C3 Series SoC Errata v1.4, section 3.1: something
/// else between the two. And it takes a load that is split.
#[test]
fn a_store_is_fine_if_it_does_not_follow_a_split_load() {
    let machine = run(asm!(
        "
        lui a0, 0x3c000
        lui a1, 0x3fc80
        li a2, 0x0f001fff
        csrw pmpaddr0, a2
        li a2, 0x99
        csrw pmpcfg0, a2
        lw a3, 2(a0)
        nop
        sw a3, 0(a1)
        lh a4, 1(a0)
        sw a4, 4(a1)
        lw a5, 2(a1)
        sw a5, 8(a1)
        j .
        "
    ));
    assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(0x05B7_3C00));
}

// ---- CSRs ----

/// TRM registers 1.1 to 1.4 and 1.6.
#[test]
fn the_core_says_what_it_is() {
    let machine = run(asm!(
        "
        csrr a0, mvendorid
        csrr a1, marchid
        csrr a2, mimpid
        csrr a3, mhartid
        csrw misa, zero
        csrr a4, misa
        j .
        "
    ));
    let x = [A0, A1, A2, A3, A4].map(|n| machine.cpu.x(n));
    assert_eq!(x, [0x612, 0x8000_0001, 1, 0, 0x4010_1104]);
}

/// TRM section 1.4: "if write/set/clear operation is attempted on any of the
/// CSRs which are read-only (RO)", the instruction is illegal.
#[test]
fn a_write_to_a_read_only_csr_is_illegal() {
    let elf = asm!("csrw mhartid, zero");
    let opcode = 0xF140_1073;
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: FLASH_BASE, opcode });
    // CSRRS with x0 does not write.
    run(asm!("csrrs a0, mhartid, zero\nj ."));
}

/// TRM register 1.7: mtvec's MODE is always vectored, and BASE has bits 31 to
/// 8.
#[test]
fn mtvec_keeps_a_base_aligned_to_256_bytes() {
    let machine = run(asm!("li a0, -1\ncsrw mtvec, a0\ncsrr a1, mtvec\nj ."));
    assert_eq!(machine.cpu.x(A1), 0xFFFF_FF01);
}

/// TRM register 1.5: MPP's "higher bit [...] is directly tied to the lower
/// bit".
#[test]
fn mstatus_has_only_its_own_fields() {
    let machine = run(asm!(
        "
        li a0, -1
        csrw mstatus, a0
        csrr a1, mstatus
        li a0, 0x1000
        csrw mstatus, a0
        csrr a2, mstatus
        j .
        "
    ));
    assert_eq!((machine.cpu.x(A1), machine.cpu.x(A2)), (0x0020_1889, 0));
}

#[test]
fn a_csr_instruction_writes_sets_and_clears() {
    let machine = run(asm!(
        "
        li a0, 0xf0
        csrrw a1, mscratch, a0
        li a0, 0x0f
        csrrs a2, mscratch, a0
        csrrci a3, mscratch, 0x11
        csrrwi a4, mscratch, 3
        csrrsi a5, mscratch, 4
        csrr s0, mscratch
        j .
        "
    ));
    let x = [A1, A2, A3, A4, A5, S0].map(|n| machine.cpu.x(n));
    assert_eq!(x, [0, 0xF0, 0xFF, 0xEE, 3, 7]);
}

/// The manual does not list ustatus. The boot ROM writes 0 and 1 to it, and
/// then bit 0 of mstatus reads 1 on an ESP32-C3 of revision 0.4, in a handler
/// too.
#[test]
fn ustatus_has_bit_0_of_mstatus_and_no_more() {
    let machine = run(asm!(
        "
        csrw ustatus, zero
        csrr a0, ustatus
        csrwi ustatus, 1
        csrr a1, ustatus
        la a2, vectors
        csrw mtvec, a2
        ecall
        csrr a4, mstatus
        j .
        .balign 256
        vectors:
        csrr a3, mstatus
        csrr a2, mepc
        addi a2, a2, 4
        csrw mepc, a2
        mret
        "
    ));
    let read = [A0, A1, A3, A4].map(|n| machine.cpu.x(n));
    assert_eq!(read, [0, 1, 0x1801, 1]);
    let what = "a write of more than UIE to ustatus";
    let fault = fault(asm!("csrwi ustatus, 2"));
    assert_eq!(fault, ComponentFault::Unpredictable { pc: FLASH_BASE, what });
}

#[test]
fn a_csr_of_what_is_not_modelled_stops_the_run() {
    let unsupported = |what| ComponentFault::Unsupported { pc: FLASH_BASE, what };
    assert_eq!(fault(asm!("csrr a0, 0x7b0")), unsupported("a CSR of the debug mode"));
    assert_eq!(fault(asm!("csrr a0, 0x803")), unsupported("a CSR of the CPU's own GPIO"));
}

/// TRM section 1.4.1 has neither mie nor mcycle.
#[test]
fn a_csr_that_the_manual_does_not_list_stops_the_run() {
    for elf in [asm!("csrw mie, zero"), asm!("csrr a0, mcycle")] {
        assert!(matches!(fault(elf), ComponentFault::Unpredictable { pc: FLASH_BASE, .. }));
    }
}

// ---- the performance counter ----

/// TRM registers 1.12 to 1.14.
#[test]
fn the_counter_counts_cycles() {
    let machine = run(asm!(
        "
        csrwi 0x7e0, 1
        csrwi 0x7e2, 0
        nop
        nop
        lui a0, 0x3fc80
        lw a1, 0(a0)
        csrr a2, 0x7e2
        csrwi 0x7e1, 0
        csrr a3, 0x7e2
        nop
        csrr a4, 0x7e2
        j .
        "
    ));
    // The write of the counter ends its own cycle.
    assert_eq!(machine.cpu.x(A2), 5);
    assert_eq!(machine.cpu.x(A3), machine.cpu.x(A4));
}

/// TRM register 1.12: each event has a bit, and "if more than one event is
/// selected and occurs simultaneously, then counter increments by one only".
#[test]
fn the_counter_counts_the_events_that_are_selected() {
    let elf = asm!(
        "
        lui a0, 0x3fc80
        lw a1, 0(a0)
        csrw 0x7e0, a1
        csrwi 0x7e2, 0
        lw a2, 0(a0)
        lw a2, 0(a0)
        sw a2, 4(a0)
        bnez zero, .
        beqz zero, . + 4
        beqz zero, . + 4
        j . + 4
        .option rvc
        c.nop
        c.nop
        .option norvc
        csrwi 0x7e1, 0
        csrr a3, 0x7e2
        j .
        "
    );
    let cases = [
        ("none", 0, 0),
        ("LOAD", 1 << 5, 2),
        ("STORE", 1 << 6, 1),
        ("JMP_UNCOND", 1 << 7, 1),
        ("BRANCH", 1 << 8, 3),
        ("BRANCH_TAKEN", 1 << 9, 2),
        ("INST_COMP", 1 << 10, 2),
        ("LOAD and STORE", 3 << 5, 3),
        ("BRANCH and BRANCH_TAKEN", 3 << 8, 3),
    ];
    for (name, events, expected) in cases {
        let mut machine = machine(elf);
        ram_write(&mut machine, RAM_BASE, events);
        assert_eq!(machine.run(100), Ok(Stop::Halted));
        assert_eq!(machine.cpu.x(A3), expected, "{name}");
    }
}

/// TRM register 1.13: with COUNT_SAT the counter halts at its maximum, and
/// else it wraps.
#[test]
fn the_counter_saturates_or_wraps() {
    let machine = run(asm!(
        "
        csrwi 0x7e0, 1
        li a0, -2
        csrw 0x7e2, a0
        nop
        nop
        nop
        csrr a1, 0x7e2
        csrwi 0x7e1, 1
        csrw 0x7e2, a0
        nop
        nop
        nop
        csrr a2, 0x7e2
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A1), u32::MAX);
    assert!(machine.cpu.x(A2) < 8, "{:#x}", machine.cpu.x(A2));
}

/// The manual does not list the CSRs 0x800 to 0x802. The ESP32-C3's boot ROM
/// counts cycles with them, and ESP-IDF's `rv_utils.h` reads 0x802 in U-mode.
#[test]
fn the_performance_counter_is_open_to_u_mode() {
    let machine = run(asm!(
        "
        csrwi 0x800, 1
        csrwi 0x801, 1
        li a0, 0x14000000
        csrw pmpaddr0, a0
        csrwi pmpcfg0, 0x0F
        la a0, user
        csrw mepc, a0
        csrwi 0x802, 0
        mret
        user:
        csrr a1, 0x802
        nop
        csrr a2, 0x802
        csrwi 0x802, 0
        csrr a3, 0x802
        j .
        "
    ));
    assert!(machine.cpu.is_user());
    assert_eq!(machine.cpu.x(A2) - machine.cpu.x(A1), 2);
    // The write of the counter ends its own cycle.
    assert_eq!(machine.cpu.x(A3), 1);
    // It is the one that mpccr has.
    let machine = run(asm!("csrwi 0x800, 1\ncsrwi 0x802, 0\nnop\ncsrr a1, 0x7e2\nj ."));
    assert_eq!(machine.cpu.x(A1), 2);
}

/// They take a model of the pipeline.
#[test]
fn counting_hazards_stops_the_run() {
    let what = "counting hazards or idle cycles with mpcer";
    let pc = FLASH_BASE;
    assert_eq!(fault(asm!("csrwi 0x7e0, 4")), ComponentFault::Unsupported { pc, what });
}

// ---- traps ----

/// Write a word of RAM, for a program to read.
fn ram_write(machine: &mut Machine, addr: u32, value: u32) {
    use super::Bus;
    assert!(machine.mem.write(addr, Size::Word, value, 0).is_ok());
}

/// TRM table 1.5-1 and section 1.5.2: an exception enters entry 0 of the vector
/// table, with MIE in MPIE, and MRET returns.
#[test]
fn an_exception_enters_the_first_entry_and_mret_returns() {
    let machine = run(asm!(
        "
        la a0, vectors
        csrw mtvec, a0
        csrsi mstatus, 8
        ecall
        csrr a5, mstatus
        j .
        .balign 256
        vectors:
        csrr a1, mcause
        csrr a2, mepc
        csrr a3, mstatus
        addi a4, a2, 4
        csrw mepc, a4
        mret
        "
    ));
    assert_eq!(machine.cpu.x(A1), 11);
    assert_eq!(machine.cpu.x(A2), FLASH_BASE + 16);
    assert_eq!(machine.cpu.x(A3), 0x1880);
    // MRET "subsequently clears MPIE".
    assert_eq!(machine.cpu.x(A5), 0x8);
}

/// TRM registers 1.10 and 1.11.
#[test]
fn mcause_and_mtval_say_what_the_exception_was() {
    let illegal = run_illegal(asm!(
        "
        la a0, vectors
        csrw mtvec, a0
        .word 0xffffffff
        .balign 256
        vectors:
        csrr a1, mcause
        csrr a2, mtval
        j .
        "
    ));
    assert_eq!((illegal.cpu.x(A1), illegal.cpu.x(A2)), (2, u32::MAX));
}

/// Register 1.11 calls the value "not valid" for these. On an ESP32-C3 of
/// revision 0.4 it is the opcode, and that of the instruction at a trigger.
#[test]
fn mtval_has_the_opcode_of_a_call_or_a_breakpoint() {
    let machine = run(asm!(
        "
        .option push
        .option rvc
        la a0, vectors
        csrw mtvec, a0
        lui a1, 0x3fc80
        ecall
        .option norvc
        ebreak
        .option rvc
        c.ebreak
        # A trigger at the last instruction, for M-mode.
        la a0, 2f
        csrw 0x7a2, a0
        li a0, 1 << 6 | 1 << 2
        csrw 0x7a1, a0
        csrwi 0x7a5, 8
    2:  c.li a5, 21
        j .
        .option pop
        .balign 256
        vectors:
        csrr a3, mtval
        sw a3, 0(a1)
        addi a1, a1, 4
        csrr a3, mepc
        addi a3, a3, 4
        # Go on after an instruction of 16 bits, or of 32.
        csrr a4, mtval
        srli a4, a4, 16
        csrr a5, mcause
        addi a5, a5, -11
        beqz a5, 3f
        bnez a4, 3f
        addi a3, a3, -2
    3:  csrw mepc, a3
        mret
        "
    ));
    let values = [0, 4, 8, 12].map(|at| machine.mem.peek(RAM_BASE + at, Size::Word).unwrap());
    assert_eq!(values, [0x0000_0073, 0x0010_0073, 0x9002, 0x47D5]);
}

/// The program lets interrupts in once it has run two instructions after the
/// label, and its entry for interrupt 5 is its own.
const INTERRUPTED: &[u8] = asm!(
    "
    la a0, vectors
    csrw mtvec, a0
    nop
    csrsi mstatus, 8
    li a4, 1
    j .
    .balign 256
    vectors:
    j .
    .org vectors + 4 * 5
    j handler
    handler:
    csrr a1, mcause
    csrr a2, mepc
    csrr a3, mstatus
    j .
    "
);

/// TRM section 1.5.2: interrupt n enters mtvec plus 4n, once mstatus.MIE is
/// set.
#[test]
fn an_interrupt_enters_its_entry_once_it_is_let_in() {
    let mut machine = machine(INTERRUPTED);
    machine.cpu.lines_set(1 << 5);
    assert!(!machine.cpu.has_work());
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!(machine.cpu.x(A1), 0x8000_0005);
    assert_eq!(machine.cpu.x(A2), FLASH_BASE + 20);
    assert_eq!(machine.cpu.x(A3), 0x1880);
    assert_eq!(machine.cpu.x(A4), 0);
}

/// TRM section 1.5.1: the interrupts are 1 to 31.
#[test]
fn there_is_no_interrupt_0() {
    let mut machine = machine(INTERRUPTED);
    machine.cpu.lines_set(1);
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!((machine.cpu.x(A1), machine.cpu.x(A4)), (0, 1));
}

// ---- WFI ----

/// RISC-V privileged architecture 20211203, section 3.3.3: WFI goes on without
/// a handler if an interrupt is pending that mstatus.MIE keeps out.
#[test]
fn an_interrupt_ends_wfi_even_if_it_is_not_taken() {
    let mut machine = machine(asm!("wfi\nli a0, 1\nj ."));
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    assert!(machine.cpu.sleeping());
    machine.cpu.lines_set(1 << 31);
    assert!(machine.cpu.has_work());
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!(machine.cpu.x(A0), 1);
}

/// TRM register 1.12: "Cycle count does not increment during WFI mode". An
/// ESP32-C3 of revision 0.4 counted 7 cycles over a sleep of 1 ms.
#[test]
fn the_counter_stands_still_in_wfi() {
    let mut machine = machine(asm!(
        "
        csrwi 0x7e0, 1
        csrwi 0x7e2, 0
        wfi
        csrr a0, 0x7e2
        j .
        "
    ));
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    let cycles = machine.cycles();
    machine.cpu.skip_until(cycles + 1000);
    machine.cpu.lines_set(1 << 1);
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert!(machine.cycles() > cycles + 1000);
    assert_eq!(machine.cpu.x(A0), 7);
}

// ---- U-mode and the PMP ----

/// A program that opens its code to U-mode, for reading and execution, and the
/// first 4 bytes of RAM for all but execution. It then goes on in U-mode, with
/// the first word of RAM in mstatus, in the slot of the second. What traps
/// leaves mcause, mepc less the address of the slots, mtval and mstatus in a1
/// to a4.
const SLOTS: &[u8] = asm!(
    "
    la a0, vectors
    csrw mtvec, a0
    li a0, 0x10801fff
    csrw pmpaddr0, a0
    li a0, 0x0ff20000
    csrw pmpaddr1, a0
    li a0, 0x131d
    csrw pmpcfg0, a0
    lui a0, 0x3fc80
    lw a1, 0(a0)
    csrw mstatus, a1
    la a1, slots
    lw a2, 4(a0)
    slli a2, a2, 4
    add a1, a1, a2
    csrw mepc, a1
    li a1, 0
    mret
    .balign 256
    vectors:
    j . + 8
    j . + 4
    csrr a1, mcause
    csrr a2, mepc
    la a3, slots
    sub a2, a2, a3
    csrr a3, mtval
    csrr a4, mstatus
    j .
    .balign 256
    slots:
    ecall
    .balign 16
    sw a0, 0(a0)
    lw a5, 0(a0)
    lw a5, 4(a0)
    .balign 16
    sw a0, 4(a0)
    .balign 16
    jr a0
    .balign 16
    csrr a5, mscratch
    .balign 16
    mret
    .balign 16
    wfi
    ecall
    .balign 16
    li a5, 1
    j .
    .balign 16
    lw a5, 2(a0)
    "
);

/// [`SLOTS`] in slot `slot`, with `mstatus`.
fn slot(slot: u32, mstatus: u32) -> Machine {
    let mut machine = machine(SLOTS);
    machine.allow_illegal = true;
    ram_write(&mut machine, RAM_BASE, mstatus);
    ram_write(&mut machine, RAM_BASE + 4, slot);
    machine
}

/// Run [`SLOTS`] until it has trapped: mcause, mepc in the slot, and mtval.
#[track_caller]
fn trapped(number: u32) -> [u32; 3] {
    let mut machine = slot(number, 0);
    assert_eq!(machine.run(1_000), Ok(Stop::Halted));
    // It came from U-mode, which MPP says.
    assert!(!machine.cpu.is_user());
    assert_eq!(machine.cpu.x(A4), 0);
    let [cause, at, value] = [A1, A2, A3].map(|n| machine.cpu.x(n));
    [cause, at - 16 * number, value]
}

/// TRM register 1.10: 8 is an ECALL from U-mode.
#[test]
fn an_ecall_from_u_mode_has_its_own_cause() {
    assert_eq!(trapped(0), [8, 0, 0x73]);
}

/// TRM section 1.8.3: "any load/store access without valid read/write
/// permissions, will result in exception generation", with the address in
/// mtval.
#[test]
fn u_mode_reaches_only_what_a_region_allows() {
    assert_eq!(trapped(1), [5, 8, RAM_BASE + 4]);
    assert_eq!(trapped(2), [7, 0, RAM_BASE + 4]);
    // The fetch is at the address of the RAM, for which mepc stands.
    let mut machine = slot(3, 0);
    assert_eq!(machine.run(1_000), Ok(Stop::Halted));
    assert_eq!((machine.cpu.x(A1), machine.cpu.x(A3)), (1, RAM_BASE));
}

/// Of a load that is split, the second word is checked too.
#[test]
fn a_split_load_is_refused_by_its_second_word() {
    assert_eq!(trapped(8), [5, 0, RAM_BASE + 4]);
}

/// RISC-V privileged architecture 20211203, sections 2.1 and 3.3.2.
#[test]
fn u_mode_has_no_machine_csrs_and_no_mret() {
    assert_eq!(trapped(4)[..2], [2, 0]);
    assert_eq!(trapped(5)[..2], [2, 0]);
}

/// TRM register 1.5: with TW, WFI in U-mode is illegal.
#[test]
fn tw_keeps_u_mode_from_wfi() {
    let mut machine = slot(6, 0);
    assert_eq!(machine.run(1_000), Ok(Stop::Asleep));
    let mut machine = slot(6, 1 << 21);
    assert_eq!(machine.run(1_000), Ok(Stop::Halted));
    assert_eq!(machine.cpu.x(A1), 2);
}

/// RISC-V privileged architecture 20211203, section 3.1.6.1: interrupts for a
/// higher privilege are always let in, whatever its MIE is.
#[test]
fn an_interrupt_is_taken_in_u_mode_with_mie_clear() {
    let mut machine = slot(7, 0);
    assert_eq!(machine.run(1_000), Ok(Stop::Halted));
    assert_eq!((machine.cpu.is_user(), machine.cpu.x(A5)), (true, 1));
    machine.cpu.lines_set(1 << 1);
    assert_eq!(machine.run(1_000), Ok(Stop::Halted));
    assert_eq!((machine.cpu.is_user(), machine.cpu.x(A1)), (false, 0x8000_0001));
}

// ---- the trigger module ----

// The fields of mcontrol. TRM register 1.26.
const ON_LOAD: u32 = 1 << 0;
const ON_STORE: u32 = 1 << 1;
const ON_EXECUTE: u32 = 1 << 2;
const IN_USER: u32 = 1 << 3;
const IN_MACHINE: u32 = 1 << 6;
const NAPOT: u32 = 1 << 7;
const HIT: u32 = 1 << 20;

/// Where the program of [`triggered`] has its store of a byte at `RAM_BASE` +
/// 5, which its store of a word at + 8 and its load of a halfword at + 12
/// follow.
const TARGET: u32 = FLASH_BASE + 0x100;

/// Run a program with mcontrol and maddress of trigger 2 as given, in U-mode if
/// `user`.
///
/// It returns mcause, which is 0 if nothing traps, mepc, and the trigger's
/// mcontrol and tcontrol in the handler.
fn triggered(control: u32, address: u32, user: bool) -> [u32; 4] {
    let mut machine = machine(asm!(
        "
        lui s1, 0x3fc80
        la t0, vectors
        csrw mtvec, t0
        li t0, -1
        csrw pmpaddr0, t0
        csrwi pmpcfg0, 0x0f
        csrwi 0x7a0, 2
        csrw 0x7a1, a0
        csrw 0x7a2, a1
        li t0, 0x88
        csrw 0x7a5, t0
        csrw mstatus, a2
        la t0, target
        csrw mepc, t0
        mret
        .org 0x100
        target:
        sb zero, 5(s1)
        sw zero, 8(s1)
        lh t0, 12(s1)
        j .
        .org 0x200
        vectors:
        csrr a3, mcause
        csrr a4, mepc
        csrr a5, 0x7a1
        csrr s0, 0x7a5
        j .
        "
    ));
    machine.cpu.set_x(A0, control);
    machine.cpu.set_x(A1, address);
    machine.cpu.set_x(A2, if user { 0 } else { 0x1800 });
    assert_eq!(machine.run(1_000), Ok(Stop::Halted));
    [A3, A4, A5, S0].map(|n| machine.cpu.x(n))
}

/// Where a trigger of M-mode fires, as the offset from the first store.
fn fired(control: u32, address: u32) -> Option<u32> {
    let [cause, at, ..] = triggered(control | IN_MACHINE, address, false);
    assert!(matches!(cause, 0 | 3), "mcause is {cause}");
    (cause == 3).then(|| at - TARGET)
}

/// TRM section 1.7.3: mcause is 3, mepc the instruction, hit is set, and mte
/// moves to mpte.
#[test]
fn a_trigger_raises_a_breakpoint_exception_before_the_instruction() {
    let control = ON_EXECUTE | IN_MACHINE;
    let [cause, at, mcontrol, tcontrol] = triggered(control, TARGET + 4, false);
    assert_eq!((cause, at), (3, TARGET + 4));
    assert_eq!(mcontrol, 0x23E0_0000 | HIT | control);
    assert_eq!(tcontrol, 1 << 7);
}

/// TRM register 1.26: execute, store and load.
#[test]
fn a_trigger_fires_at_the_accesses_it_is_set_to() {
    assert_eq!(fired(ON_STORE, RAM_BASE + 5), Some(0));
    assert_eq!(fired(ON_STORE, RAM_BASE + 8), Some(4));
    assert_eq!(fired(ON_LOAD, RAM_BASE + 12), Some(8));
    assert_eq!(fired(ON_LOAD, RAM_BASE + 8), None);
    assert_eq!(fired(ON_STORE, RAM_BASE + 12), None);
    assert_eq!(fired(ON_EXECUTE, RAM_BASE + 8), None);
    assert_eq!(fired(0, RAM_BASE + 8), None);
}

/// TRM register 1.26: "address corresponding to one of the bytes in an access
/// must match the value of maddress exactly".
#[test]
fn an_exact_match_is_of_any_byte_of_an_access() {
    assert_eq!(fired(ON_STORE, RAM_BASE + 4), None);
    assert_eq!(fired(ON_STORE, RAM_BASE + 6), None);
    assert_eq!(fired(ON_STORE, RAM_BASE + 11), Some(4));
    assert_eq!(fired(ON_LOAD, RAM_BASE + 13), Some(8));
    assert_eq!(fired(ON_LOAD, RAM_BASE + 14), None);
}

/// TRM table 1.7-1.
#[test]
fn a_napot_match_is_of_a_region() {
    // 2 bytes at 4.
    assert_eq!(fired(ON_STORE | NAPOT, RAM_BASE + 4), Some(0));
    // 2 bytes at 6.
    assert_eq!(fired(ON_STORE | NAPOT, RAM_BASE + 6), None);
    // 4 bytes at 8.
    assert_eq!(fired(ON_STORE | NAPOT, RAM_BASE + 0b1001), Some(4));
    // 8 bytes at 8, and at 0.
    assert_eq!(fired(ON_LOAD | NAPOT, RAM_BASE + 0b1011), Some(8));
    assert_eq!(fired(ON_LOAD | NAPOT, RAM_BASE + 0b0011), None);
    // 1 GiB at 0.
    assert_eq!(fired(ON_STORE | NAPOT, 0x1FFF_FFFF), Some(0));
    assert_eq!(fired(ON_EXECUTE | NAPOT, 0x1FFF_FFFF), None);
}

/// TRM register 1.26: m and u.
#[test]
fn a_trigger_fires_in_the_modes_it_is_set_to() {
    let address = RAM_BASE + 8;
    for (mode, user, cause) in
        [(IN_USER, true, 3), (IN_USER, false, 0), (IN_MACHINE, true, 0), (IN_MACHINE, false, 3)]
    {
        assert_eq!(triggered(ON_STORE | mode, address, user)[0], cause, "{mode:#x} {user}");
    }
}

/// TRM register 1.25: with mte clear the triggers "are disabled globally", and
/// MRET moves mpte to it. The manual has mpte "become 0" then. On an ESP32-C3
/// of revision 0.4 it is 1.
#[test]
fn triggers_are_off_in_a_handler_and_on_again_after_it() {
    let machine = run(asm!(
        "
        lui s1, 0x3fc80
        la t0, vectors
        csrw mtvec, t0
        csrw 0x7a2, s1
        li t0, 0x42
        csrw 0x7a1, t0
        sw zero, 0(s1)
        csrwi 0x7a5, 8
        ecall
        csrr a1, 0x7a5
        sw zero, 0(s1)
        j .
        .org 0x100
        vectors:
        addi a0, a0, 1
        csrr a2, mcause
        sw zero, 0(s1)
        csrr t0, mepc
        addi t0, t0, 4
        csrw mepc, t0
        mret
        "
    ));
    assert_eq!(machine.cpu.x(A0), 2, "the ECALL and the second store trap");
    assert_eq!((machine.cpu.x(A1), machine.cpu.x(A2)), (1 << 3 | 1 << 7, 3));
}

/// TRM section 1.7.2: a larger index than the last, 7, selects that, and each
/// unit has registers of its own.
#[test]
fn tselect_selects_one_of_eight_units() {
    let machine = run(asm!(
        "
        csrwi 0x7a0, 3
        csrwi 0x7a2, 5
        csrwi 0x7a0, 9
        csrr a0, 0x7a0
        csrr a1, 0x7a2
        csrwi 0x7a0, 3
        csrr a2, 0x7a2
        j .
        "
    ));
    assert_eq!([A0, A1, A2].map(|n| machine.cpu.x(n)), [7, 0, 5]);
}

/// TRM registers 1.22 to 1.26. Only the debug mode writes dmode, and without
/// that an action of 1 is invalid, which "will set this to the default value
/// 0x0". A larger match than 1 becomes 1.
#[test]
fn the_trigger_registers_keep_only_their_fields() {
    let machine = run(asm!(
        "
        csrr a0, 0x7a1
        li t0, -1
        csrw 0x7a1, t0
        csrr a1, 0x7a1
        csrw 0x7a2, t0
        csrr a2, 0x7a2
        csrw 0x7a1, zero
        csrr a4, 0x7a1
        csrw 0x7a5, t0
        csrr a3, 0x7a5
        j .
        "
    ));
    let fields = HIT | NAPOT | IN_MACHINE | IN_USER | ON_EXECUTE | ON_STORE | ON_LOAD;
    assert_eq!(machine.cpu.x(A0), 0x23E0_0000);
    assert_eq!(machine.cpu.x(A1), 0x23E0_0000 | fields);
    assert_eq!(machine.cpu.x(A2), u32::MAX);
    assert_eq!(machine.cpu.x(A3), 0x88);
    assert_eq!(machine.cpu.x(A4), 0x23E0_0000);
}
