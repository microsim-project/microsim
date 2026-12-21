//! Addressing modes: where an operand comes from.

use microsim_asm::stm8_asm;

use super::{machine, ram, run};

/// A after the program.
fn a(hex: &str) -> u8 {
    run(hex).cpu.registers().a
}

/// A short pointer holds a word, its most significant byte first, at a
/// byte's address. PM0044 rev 3, sections 6.5 and 6.6.
#[test]
fn short_pointer_is_big_endian() {
    let hex =
        stm8_asm!("mov 0x10, #0x01\n mov 0x11, #0x23\n mov 0x0123, #0x55\n ld a, [0x10]\n jra .");
    assert_eq!(a(hex), 0x55);
}

/// A long pointer is at a word's address. PM0044 rev 3, section 6.7.
#[test]
fn long_pointer() {
    let hex = stm8_asm!(
        "mov 0x0200, #0x01\n mov 0x0201, #0x23\n mov 0x0123, #0x66\n ld a, [0x0200]\n jra ."
    );
    assert_eq!(a(hex), 0x66);
}

/// An indexed pointer adds the index to the word it points to. PM0044
/// rev 3, sections 6.9 and 6.10.
#[test]
fn indexed_pointers_add_the_index() {
    let hex = stm8_asm!(
        "mov 0x10, #0x01\n mov 0x11, #0x20\n mov 0x0123, #0x77\n ldw x, #3\n ld a, ([0x10], x)\n jra ."
    );
    assert_eq!(a(hex), 0x77);
    let hex = stm8_asm!(
        "mov 0x10, #0x01\n mov 0x11, #0x20\n mov 0x0124, #0x78\n ldw y, #4\n ld a, ([0x10], y)\n jra ."
    );
    assert_eq!(a(hex), 0x78);
}

/// A write through a pointer goes where it points. PM0044 rev 3, section
/// 6.6.
#[test]
fn store_through_a_pointer() {
    let machine =
        run(stm8_asm!("mov 0x10, #0x01\n mov 0x11, #0x23\n ld a, #0x99\n ld [0x10], a\n jra ."));
    assert_eq!(ram(&machine, 0x123), 0x99);
}

/// Indexed addresses are unsigned sums, and reach past 0xFFFF: up to
/// 0x100FE with a short offset and 0x1FFFE with a long one. PM0044 rev 3,
/// section 6.4, table 24.
#[test]
fn indexed_addresses_reach_past_64_kib() {
    let mut machine = machine(stm8_asm!(
        "ldw x, #0xFFFF\n ld a, (0x02, x)\n ldw y, #0xFFFF\n ld a, (0x1000, y)\n jra ."
    ));
    machine.mem.poke(0x1_0001, 0x5A);
    machine.mem.poke(0x1_0FFF, 0xA5);
    machine.step().unwrap();
    machine.step().unwrap();
    assert_eq!(machine.cpu.registers().a, 0x5A);
    machine.step().unwrap();
    machine.step().unwrap();
    assert_eq!(machine.cpu.registers().a, 0xA5);
}

/// The SP indexed mode adds a byte to SP. PUSH leaves SP below the byte
/// it pushed, at (1,SP). PM0044 rev 3, section 6.4.3.
#[test]
fn sp_indexed() {
    assert_eq!(a(stm8_asm!("push #0x77\n push #0x88\n ld a, (2, sp)\n jra .")), 0x77);
}

/// LDF reads a 24-bit address, and an extended pointer holds one, the
/// most significant byte first. PM0044 rev 3, sections 6.4.5 and 6.11,
/// and section 7.4, LDF.
#[test]
fn ldf_reads_anywhere() {
    // The program starts 0xA6 0x80, the LD A,#0x80 below.
    let hex = stm8_asm!("ld a, #0x80\n ldf a, 0x008001\n jra .");
    assert_eq!(a(hex), 0x80);
    let hex = stm8_asm!("ldw x, #2\n ldf a, (0x008000, x)\n jra .");
    assert_eq!(a(hex), 0x02, "the last byte of LDW X,#2");
    let hex = stm8_asm!(
        "mov 0x0200, #0x00\n mov 0x0201, #0x80\n mov 0x0202, #0x00\n ldf a, [0x0200]\n jra ."
    );
    assert_eq!(a(hex), 0x35, "MOV's opcode");
}

/// LDF writes anywhere too, as far as the bus lets it. PM0044 rev 3,
/// section 7.4, LDF.
#[test]
fn ldf_writes_anywhere() {
    let mut machine =
        machine(stm8_asm!("ld a, #0x42\n ldw y, #0x0200\n ldf (0x000001, y), a\n jra ."));
    machine.run(super::MAX_STEPS).unwrap();
    assert_eq!(ram(&machine, 0x201), 0x42);
}

/// MOV copies a byte without a flag, with short, long or immediate
/// sources. PM0044 rev 3, section 7.4, MOV.
#[test]
fn mov_copies_without_flags() {
    let machine = run(stm8_asm!("mov 0x10, #0x80\n mov 0x11, 0x10\n mov 0x0200, 0x0011\n jra ."));
    assert_eq!((ram(&machine, 0x11), ram(&machine, 0x200)), (0x80, 0x80));
    assert_eq!(machine.cpu.registers().cc, 0x28);
}
