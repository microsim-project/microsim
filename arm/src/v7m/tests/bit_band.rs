//! Unit tests of the bit-band aliases: 100166 0001-04 section 3.7 and PM0214
//! rev 10 section 2.2.5.

use super::super::Config;
use super::*;

/// The alias of bit `bit` of the SRAM byte at `byte`.
fn alias(byte: u32, bit: u32) -> u32 {
    0x2200_0000 + (byte - RAM_BASE) * 32 + bit * 4
}

/// Run `ldr r0, [r1]` with r1 at `addr`, and the word of RAM at `at` set to
/// `word`.
fn load_with(word: u32, at: u32, addr: u32) -> u32 {
    let code = code(thumb_asm!(cpu = "cortex-m4", "str r2, [r3]\n ldr r0, [r1]"));
    let m = run(&code, |m| {
        (m.cpu.r[1], m.cpu.r[2], m.cpu.r[3]) = (addr, word, at);
    });
    m.cpu.r[0]
}

/// The word of RAM at `at`, set to `word`, after `str r0, [r1]` with r0 at
/// `value` and r1 at `addr`.
fn store_over(word: u32, at: u32, addr: u32, value: u32) -> u32 {
    let code = code(thumb_asm!(cpu = "cortex-m4", "str r2, [r3]\n str r0, [r1]"));
    let m = run(&code, |m| {
        (m.cpu.r[0], m.cpu.r[1]) = (value, addr);
        (m.cpu.r[2], m.cpu.r[3]) = (word, at);
    });
    m.mem.peek(at, Size::Word).unwrap()
}

/// 100166 0001-04 section 3.7.2: a word of the alias reads as 1 or 0, the
/// target bit, with "Bits [31:1]" zero.
#[test]
fn a_word_of_the_alias_reads_as_its_bit() {
    for bit in 0..32 {
        let addr = alias(RAM_BASE + 4, bit);
        assert_eq!(load_with(1 << bit, RAM_BASE + 4, addr), 1, "bit {bit}");
        assert_eq!(load_with(!(1 << bit), RAM_BASE + 4, addr), 0, "bit {bit}");
    }
}

/// RM0383 rev 4 section 2.3.3: "map bit 2 of the byte located at SRAM address
/// 0x20000300 to the alias region: 0x22006008".
#[test]
fn the_alias_of_bit_2_of_0x20000300_is_0x22006008() {
    assert_eq!(alias(0x2000_0300, 2), 0x2200_6008);
    assert_eq!(store_over(0, 0x2000_0300, 0x2200_6008, 1), 1 << 2);
}

/// 100166 0001-04 section 3.7.2: a write "has the same effect as a
/// read-modify-write operation on the targeted bit".
#[test]
fn a_store_to_the_alias_changes_its_bit_alone() {
    for bit in 0..32 {
        let addr = alias(RAM_BASE, bit);
        let word = 0xA5C3_0F96;
        assert_eq!(store_over(word, RAM_BASE, addr, 1), word | 1 << bit, "bit {bit}");
        assert_eq!(store_over(word, RAM_BASE, addr, 0), word & !(1 << bit), "bit {bit}");
    }
}

/// 100166 0001-04 section 3.7.2: "Writing 0x01 has the same effect as writing
/// 0xFF. Writing 0x00 has the same effect as writing 0x0E."
#[test]
fn only_bit_0_of_the_value_stored_counts() {
    assert_eq!(store_over(0, RAM_BASE, alias(RAM_BASE, 3), 0xFF), 1 << 3);
    assert_eq!(store_over(!0, RAM_BASE, alias(RAM_BASE, 3), 0x0E), !(1 << 3));
}

/// PM0214 rev 10 section 2.2.5: "Bit band accesses can use byte, halfword, or
/// word transfers."
#[test]
fn bytes_and_halfwords_reach_the_bit_too() {
    let code = code(thumb_asm!(
        cpu = "cortex-m4",
        "strb r0, [r1]\n strh r0, [r2]\n ldrb r3, [r1]\n ldrsh r4, [r2, r5]"
    ));
    let m = run(&code, |m| {
        m.cpu.r[0] = 1;
        m.cpu.r[1] = alias(RAM_BASE + 7, 6);
        m.cpu.r[2] = alias(RAM_BASE + 5, 1);
    });
    assert_eq!(m.mem.peek(RAM_BASE + 4, Size::Word), Some(1 << 30 | 1 << 9));
    assert_eq!((m.cpu.r[3], m.cpu.r[4]), (1, 1));
}

/// The base register is written back with the alias's address, not the
/// target's.
#[test]
fn a_store_to_the_alias_writes_its_base_back() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1], #4\n str r0, [r1, #4]!"));
    let m = run(&code, |m| (m.cpu.r[0], m.cpu.r[1]) = (1, alias(RAM_BASE, 0)));
    assert_eq!(m.cpu.r[1], alias(RAM_BASE, 2));
    assert_eq!(m.mem.peek(RAM_BASE, Size::Word), Some(0b101));
}

/// 100166 0001-04 section 3.7.1: "The processor does not stall during bit-band
/// operations".
#[test]
fn an_access_to_the_alias_takes_the_cycles_of_any_other() {
    let code = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n nop\n ldr r2, [r1]"));
    let at = |addr| cycles(&code, |m| m.cpu.r[1] = addr);
    assert_eq!(at(alias(RAM_BASE, 5)), at(RAM_BASE));
}

/// 100166 0001-04 section 3.7.1: the bits are "directly accessible from a
/// word-aligned address using a single LDR instruction". It says nothing of
/// the others, so they stop the run.
#[test]
fn other_accesses_to_the_alias_are_not_modelled() {
    let other = "an access to a bit-band alias other than a load or store of one register";
    let unaligned = "an access to a bit-band alias that is not at a word";
    let addr = alias(RAM_BASE, 0);
    for (elf, what) in [
        (thumb_asm!(cpu = "cortex-m4", "ldm r1, {r2, r3}"), other),
        (thumb_asm!(cpu = "cortex-m4", "strd r2, r3, [r1]"), other),
        (thumb_asm!(cpu = "cortex-m4", "ldrb r2, [r1, #1]"), unaligned),
        (thumb_asm!(cpu = "cortex-m4", "strh r2, [r1, #2]"), unaligned),
        (thumb_asm!(cpu = "cortex-m4", "ldr r2, [r1, #2]"), unaligned),
    ] {
        let fault = fault(&code(elf), |m| m.cpu.r[1] = addr);
        assert_eq!(fault, ComponentFault::Unsupported { pc: CODE, what });
    }
}

/// 100166 0001-04 section 3.7: "Bit-banding is an optional feature".
#[test]
fn a_core_without_the_aliases_has_nothing_there() {
    let config = Config { bit_band: false, stop_on_hard_fault: true, ..Config::cortex_m4f() };
    let mut m = Machine::with_v7m_config(config);
    let code = code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1]"));
    let image = [STACK_TOP, CODE | 1].into_iter().flat_map(u32::to_le_bytes);
    let data = image.chain(code.iter().flat_map(|half| half.to_le_bytes())).collect();
    m.load(&[Segment { addr: FLASH_BASE, data }]).unwrap();
    m.reset().unwrap();
    let addr = alias(RAM_BASE, 0);
    m.cpu.r[1] = addr;
    assert_eq!(m.step(), Err(ComponentFault::BadDataAddress { addr }));
}
