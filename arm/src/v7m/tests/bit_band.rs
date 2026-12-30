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

/// No document says what the other bytes of a word of the alias read as. On an
/// STM32F411RET6 it reads as the bytes of 1 or 0.
#[test]
fn the_upper_bytes_of_a_word_of_the_alias_read_as_0() {
    let load = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        str r2, [r3]
        ldrb r4, [r1, #1]
        ldrb r5, [r1, #2]
        ldrh r6, [r1, #2]
        ldrb r7, [r1]
        "
    ));
    let m = run(&load, |m| {
        (m.cpu.r[1], m.cpu.r[2], m.cpu.r[3]) = (alias(RAM_BASE, 3), !0, RAM_BASE);
        (m.cpu.r[4], m.cpu.r[5], m.cpu.r[6]) = (9, 9, 9);
    });
    assert_eq!(m.cpu.r[4..8], [0, 0, 0, 1]);
}

/// On an STM32F411RET6, a byte or a halfword written anywhere in a word of the
/// alias writes its bit.
#[test]
fn a_store_to_the_upper_bytes_of_the_alias_writes_the_bit() {
    for elf in [
        thumb_asm!(cpu = "cortex-m4", "str r2, [r3]\n strb r0, [r1, #1]"),
        thumb_asm!(cpu = "cortex-m4", "str r2, [r3]\n strh r0, [r1, #2]"),
    ] {
        for (value, word, expected) in [(1, 0, 1 << 3), (0, !0, !(1 << 3))] {
            let m = run(&code(elf), |m| {
                (m.cpu.r[0], m.cpu.r[1]) = (value, alias(RAM_BASE, 3));
                (m.cpu.r[2], m.cpu.r[3]) = (word, RAM_BASE);
            });
            assert_eq!(m.mem.peek(RAM_BASE, Size::Word), Some(expected));
        }
    }
}

/// On an STM32F411RET6, bit 3 of the word 0xFFFF_FF08 read from 1, 2 and 3
/// bytes into its word of the alias gives 0x0100_0000, 0x0001_0000 and
/// 0x0000_0100: the parts in the next word are bit 3 as well, though bit 4 is
/// 0. A store so writes bit 3 alone.
#[test]
fn an_unaligned_word_of_the_alias_is_its_first_bit_alone() {
    for (offset, read) in [(1, 0x0100_0000), (2, 0x0001_0000), (3, 0x0000_0100)] {
        let addr = alias(RAM_BASE, 3) + offset;
        assert_eq!(load_with(0xFFFF_FF08, RAM_BASE, addr), read, "+{offset}");
        assert_eq!(load_with(0xFFFF_FFF7, RAM_BASE, addr), 0, "+{offset}");
        assert_eq!(store_over(0, RAM_BASE, addr, !0), 1 << 3, "+{offset}");
        assert_eq!(store_over(!0, RAM_BASE, addr, 0), !(1 << 3), "+{offset}");
    }
    let addr = alias(RAM_BASE, 3) + 2;
    assert_eq!(store_over(0, RAM_BASE, addr, 0x0001_0001), 1 << 3);
}

/// On an STM32F411RET6, LDRD and STM move a bit for each of their words, across
/// the bytes and words of the target. LDM and STRD are taken to do the same.
#[test]
fn the_multiple_accesses_move_a_bit_for_each_word() {
    let store = code(thumb_asm!(cpu = "cortex-m4", "stm r1!, {r2, r3, r4}\n strd r4, r3, [r1]"));
    let m = run(&store, |m| {
        m.cpu.r[1] = alias(RAM_BASE, 30);
        (m.cpu.r[2], m.cpu.r[3], m.cpu.r[4]) = (1, 0, 3);
    });
    assert_eq!(m.cpu.r[1], alias(RAM_BASE + 4, 1));
    assert_eq!(m.mem.peek(RAM_BASE, Size::Word), Some(1 << 30));
    assert_eq!(m.mem.peek(RAM_BASE + 4, Size::Word), Some(1 << 0 | 1 << 1));

    let load = code(thumb_asm!(
        cpu = "cortex-m4",
        "str r2, [r3]\n ldrd r6, r5, [r1]\n ldm r1, {r7, r8, r9}"
    ));
    let m = run(&load, |m| {
        (m.cpu.r[1], m.cpu.r[2], m.cpu.r[3]) = (alias(RAM_BASE, 7), 0b1_0100_0000 << 1, RAM_BASE);
    });
    assert_eq!((m.cpu.r[6], m.cpu.r[5]), (1, 0));
    assert_eq!(m.cpu.r[7..10], [1, 0, 1]);
}

/// The registers of a multiple access take the cycles they take elsewhere: no
/// measurement has them apart.
#[test]
fn a_multiple_access_to_the_alias_takes_the_cycles_of_any_other() {
    for elf in [
        thumb_asm!(cpu = "cortex-m4", "ldm r1, {r2, r3, r4}"),
        thumb_asm!(cpu = "cortex-m4", "strd r2, r3, [r1]"),
    ] {
        let at = |addr| cycles(&code(elf), |m| m.cpu.r[1] = addr);
        assert_eq!(at(alias(RAM_BASE, 5)), at(RAM_BASE));
    }
}

/// What was not measured stops the run.
#[test]
fn other_accesses_to_the_alias_are_not_modelled() {
    let other = "an access to a bit-band alias by an instruction other than the loads and stores \
                 of core registers";
    let addr = alias(RAM_BASE, 0);
    for (elf, what) in [
        (thumb_asm!(cpu = "cortex-m4", "ldm r1, {r2, pc}"), other),
        (thumb_asm!(cpu = "cortex-m4", "ldr pc, [r1]"), other),
        (
            thumb_asm!(cpu = "cortex-m4", "ldrh r2, [r1, #1]"),
            "an unaligned halfword in a bit-band alias",
        ),
        (
            thumb_asm!(cpu = "cortex-m4", "str r1, [r1, #2]"),
            "an unaligned store to a bit-band alias whose parts write different bits",
        ),
    ] {
        // Bit 16 of what is stored is set, and bit 0 is not.
        let fault = fault(&code(elf), |m| m.cpu.r[1] = addr + (1 << 16));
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
