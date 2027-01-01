//! A chip with two Hazard3 cores that share its memory. Both start at address 0
//! in the same cycle, and tell themselves apart by mhartid.

use microsim_core::chip::SecondCore;
use microsim_core::sim::Time;
use microsim_loader::{EM_RISCV, elf_parse};

use super::mcu::{Builder, Config, Standalone};
use crate::Size;

const RAM: u32 = 0x2000_0000;

const A0: usize = 10;
const A1: usize = 11;
const A2: usize = 12;
const A3: usize = 13;

macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32imac_zicsr_zcmp", $text)
    };
}

/// A chip whose RAM, and nothing else, has exclusive support.
fn described() -> Builder {
    let core =
        super::Config { reset_vector: 0, mtvec_reset: 0, hart_id: 0, irqs: 52, power_up: None };
    let mut config = Config::new(core);
    config.exclusive = Some(RAM..=RAM + 0xFFF);
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", 0, 0x1000, false, 0xFF).memory("ram", RAM, 0x1000, true, 0);
    builder.second_core(SecondCore::default());
    builder
}

/// A chip that has run `program` for a millisecond, which is 1000 cycles.
fn ran(program: &[u8]) -> Standalone {
    let mut chip = Standalone::new(described()).expect("the chip builds");
    chip.load(&elf_parse(program, EM_RISCV).expect("it is an ELF file")).expect("it fits");
    chip.run_until(Time::from_ms(1)).expect("the program runs");
    chip
}

/// Register `n` of each core.
fn x(chip: &Standalone, n: usize) -> [u32; 2] {
    [0, 1].map(|core| chip.core(core).x(n))
}

/// Without a config of its own, the second core has the next hart ID.
#[test]
fn the_second_core_is_the_next_hart() {
    let chip = ran(asm!("csrr a0, mhartid\nj ."));
    assert_eq!(x(&chip, A0), [0, 1]);
}

#[test]
fn the_second_core_need_not_be_like_the_first() {
    let mut builder = described();
    let core =
        super::Config { reset_vector: 0, mtvec_reset: 0x40, hart_id: 7, irqs: 52, power_up: None };
    builder.second_config(Config::new(core));
    let mut chip = Standalone::new(builder).unwrap();
    let program = asm!("csrr a0, mhartid\ncsrr a1, mtvec\nj .");
    chip.load(&elf_parse(program, EM_RISCV).unwrap()).unwrap();
    chip.run_until(Time::from_ms(1)).unwrap();
    assert_eq!((x(&chip, A0), x(&chip, A1)), ([0, 7], [0, 0x40]));
}

/// The unblock signals "are cross-connected between the two processors", and
/// each "is also fed back into its input". RP2350 datasheet f6dffdf503a8,
/// section 3.4.
#[test]
fn h3_unblock_wakes_the_other_core_from_h3_block() {
    let chip = ran(asm!(
        "
        csrr a0, mhartid
        bnez a0, second
        li a1, 100
    1:  addi a1, a1, -1
        bnez a1, 1b
        slt x0, x0, x1 # h3.unblock
        slt x0, x0, x0 # h3.block, which the own signal lets through
        li a2, 1
        j .
    second:
        slt x0, x0, x0
        li a2, 1
        slt x0, x0, x0
        li a3, 1
        j .
        "
    ));
    assert_eq!(x(&chip, A2), [1, 1]);
    assert_eq!(chip.core(1).x(A3), 0, "there was one signal");
    assert!(chip.core(1).now() > 200, "{}", chip.core(1).now());
}

/// "No other PEs successfully wrote to the same granule since that exclusive
/// read", where a granule is "any 16-byte, naturally aligned area". RP2350
/// datasheet f6dffdf503a8, section 2.1.6.
#[test]
fn a_store_of_the_other_core_ends_a_reservation_of_its_granule() {
    let mut chip = ran(asm!(
        "
        .option norvc
        lui a4, 0x20000
        li a5, 7
        csrr a0, mhartid
        bnez a0, second
        lr.w a0, (a4)
        .rept 16
        nop
        .endr
        sc.w a1, a5, (a4)
        addi a4, a4, 16
        lr.w a0, (a4)
        .rept 32
        nop
        .endr
        sc.w a2, a5, (a4)
        j .
    second:
        .rept 8
        nop
        .endr
        sw a5, 12(a4)
        .rept 24
        nop
        .endr
        sw a5, 12(a4)
        sw a5, 32(a4)
        j .
        "
    ));
    assert_eq!([A1, A2].map(|n| chip.core(0).x(n)), [1, 0]);
    let word = |at| chip.read(RAM + at, Size::Word).unwrap();
    assert_eq!([0, 12, 16, 32].map(word), [0, 7, 7, 7]);
}

/// "The global monitor also posts an unblock signal to each core when that core
/// loses a reservation due to an access by another core". RP2350 datasheet
/// f6dffdf503a8, section 3.4.
#[test]
fn a_core_that_loses_its_reservation_is_unblocked() {
    let chip = ran(asm!(
        "
        lui a4, 0x20000
        csrr a0, mhartid
        bnez a0, second
        lr.w a1, (a4)
        slt x0, x0, x0
        lw a1, 0(a4)
        j .
    second:
        li a1, 100
    1:  addi a1, a1, -1
        bnez a1, 1b
        sw a0, 16(a4) # another granule
        li a1, 100
    1:  addi a1, a1, -1
        bnez a1, 1b
        sw a0, 0(a4)
        slt x0, x0, x0 # its own store is no signal
        li a3, 1
        j .
        "
    ));
    assert_eq!(chip.core(0).x(A1), 1);
    assert_eq!(chip.core(1).x(A3), 0);
}

/// "Multiple exclusive writes to the same reservation granule, reserved on each
/// PE: in this case the lowest-numbered PE succeeds", in the same cycle. RP2350
/// datasheet f6dffdf503a8, section 2.1.6.1. The SC.W is in its second cycle
/// then, as it follows LR.W at once.
#[test]
fn of_two_exclusive_writes_in_a_cycle_the_first_core_s_succeeds() {
    let mut chip = ran(asm!(
        "
        .option norvc
        lui a4, 0x20000
        csrr a0, mhartid
        addi a0, a0, 5
        lr.w a2, (a4)
        sc.w a1, a0, (a4)
        j .
        "
    ));
    assert_eq!((x(&chip, A2), x(&chip, A1)), ([0, 0], [0, 1]));
    assert_eq!(chip.read(RAM, Size::Word), Ok(5));
}

/// An AMO "retries until the write succeeds", with four cycles for each try.
/// RP2350 datasheet f6dffdf503a8, sections 2.1.6 and 3.8.7.9, footnote 3.
#[test]
fn an_amo_that_the_other_core_interrupts_tries_again() {
    let mut chip = ran(asm!(
        "
        .option norvc
        lui a4, 0x20000
        li a0, 3
        csrci mcountinhibit, 1
        csrr a2, mcycle
        amoadd.w a1, a0, (a4)
        csrr a3, mcycle
        j .
        "
    ));
    let cycles = [0, 1].map(|core| chip.core(core).x(A3) - chip.core(core).x(A2));
    assert_eq!(cycles, [5, 9]);
    assert_eq!(x(&chip, A1), [0, 3]);
    assert_eq!(chip.read(RAM, Size::Word), Ok(6));
}

/// The loops of the cores take different times, so that their AMOs meet in
/// every way.
#[test]
fn amos_of_both_cores_lose_no_update() {
    let mut chip = ran(asm!(
        "
        lui a4, 0x20000
        li a0, 1
        li a1, 40
        csrr a2, mhartid
    1:  amoadd.w x0, a0, (a4)
        beqz a2, 2f
        nop
    2:  addi a1, a1, -1
        bnez a1, 1b
        j .
        "
    ));
    assert_eq!(chip.read(RAM, Size::Word), Ok(80));
}

/// cm.push stores a register a cycle, from the lowest address up. RP2350
/// datasheet f6dffdf503a8, table 386.
#[test]
fn a_core_sees_the_other_half_way_through_a_push() {
    let chip = ran(asm!(
        "
        lui sp, 0x20000
        csrr a0, mhartid
        addi sp, sp, 64
        li s11, 11
        li ra, 1
        bnez a0, second
        .rept 16
        nop
        .endr
        cm.push {ra, s0-s11}, -64
        j .
    second:
        lw a1, 12(sp)
        addi sp, sp, -64
    1:  lw a1, 12(sp)
        lw a2, 60(sp)
        beqz a1, 1b
        lw a3, 60(sp)
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lw a3, 60(sp)
        j .
        "
    ));
    assert_eq!([A1, A2, A3].map(|n| chip.core(1).x(n)), [1, 0, 11]);
}
