//! The registers, through CRE and through the software sequence.

use super::*;

/// Pages 25, 31 and 33: the BCR is 9D1Fh and the RCR 0010h after power-up. The
/// DIDR has rows of 128 words, 64 Mbit, CellularRAM 1.5 and Micron.
#[test]
fn the_registers_have_their_defaults() {
    let mut rig = Rig::new();
    assert_eq!(rig.register_read(BCR), Some(0x9D1F));
    assert_eq!(rig.register_read(RCR), Some(0x0010));
    assert_eq!(rig.register_read(DIDR), Some(0b010 << 8 | 0b010 << 5 | 0b00011));
    assert_eq!(rig.findings(), []);
}

/// Page 19: "The configuration register values are written via addresses
/// A[21:0]", and figure 12.
#[test]
fn cre_writes_a_register_from_the_address() {
    let mut rig = Rig::new();
    rig.register_write(RCR, 0x0090);
    rig.register_write(BCR, 0x9D0F);
    assert_eq!(rig.register_read(RCR), Some(0x0090));
    assert_eq!(rig.register_read(BCR), Some(0x9D0F));
    assert_eq!(rig.findings(), []);
}

/// Figures 16 and 17: two reads and a write of the last word, whose data name
/// the register, and then an access of its value. "The contents of this address
/// are not changed by using this sequence" (page 23).
#[test]
fn the_software_sequence_reads_and_writes_the_registers() {
    let mut rig = Rig::new();
    rig.write(LAST, 0x7777);
    let start = |rig: &mut Rig, name| {
        assert_eq!(rig.read(LAST), Some(0x7777));
        assert_eq!(rig.read(LAST), Some(0x7777));
        rig.write(LAST, name);
    };
    for (name, value) in [(0, 0x0010), (1, 0x9D1F), (2, 0x0243)] {
        start(&mut rig, name);
        assert_eq!(rig.read(LAST), Some(value));
    }
    for (name, value) in [(0, 0x0090), (1, 0x9D0F)] {
        start(&mut rig, name);
        rig.write(LAST, value);
        start(&mut rig, name);
        assert_eq!(rig.read(LAST), Some(value));
    }
    assert_eq!(rig.memory(LAST, 1), [Some(0x7777)]);
    assert_eq!(rig.findings(), []);
}

/// Page 23: the sequence is two reads and a write, all of the last word.
#[test]
fn other_accesses_of_the_last_word_are_not_the_software_sequence() {
    let mut rig = Rig::new();
    rig.write(LAST, 1);
    rig.read(LAST);
    rig.write(LAST, 2);
    rig.read(LAST);
    rig.read(0);
    rig.read(LAST);
    rig.write(LAST, 1);
    assert_eq!(rig.read(LAST), Some(1));
}

/// Page 23: the third access names one of three registers, and the fourth is an
/// access of it.
#[test]
fn a_software_sequence_that_goes_astray_is_undefined() {
    let mut rig = Rig::new();
    rig.read(LAST);
    rig.read(LAST);
    rig.write_start(LAST, 3, [true; 2]);
    rig.set(rig.we, true);
    assert!(matches!(rig.fault(ns(10)), ComponentFault::Undefined { .. }));

    let mut rig = Rig::new();
    rig.read(LAST);
    rig.read(LAST);
    rig.write(LAST, 1);
    rig.write_start(0, 0, [true; 2]);
    rig.set(rig.we, true);
    let what = "the fourth access of the software sequence of a PSRAM elsewhere";
    assert_eq!(rig.fault(ns(10)), undefined(what));
}

/// Figures 18 and 24, and page 18: bits that "must be set to 0", reserved
/// codes, and the DIDR, which "is read-only".
#[test]
fn a_reserved_value_of_a_register_is_undefined() {
    let bcr = "a reserved value of the BCR of a PSRAM";
    let cases: [(usize, u16, &str); 9] = [
        // Bits 9 and 7, a drive strength of 11b, a burst length of 000b, and
        // latencies of 1, 7, and 5 while variable.
        (BCR, 0x9F1F, bcr),
        (BCR, 0x9D9F, bcr),
        (BCR, 0x9D3F, bcr),
        (BCR, 0x9D18, bcr),
        (BCR, 0x8D1F, bcr),
        (BCR, 0xBD1F, bcr),
        (BCR, 0xAD1F, bcr),
        (RCR, 0x0018, "a reserved value of the RCR of a PSRAM"),
        (DIDR, 0x0243, "a write to the DIDR of a PSRAM"),
    ];
    for (register, value, what) in cases {
        let mut rig = Rig::new();
        rig.set(rig.cre, true);
        rig.write_start(register | usize::from(value), 0, [false; 2]);
        rig.set(rig.we, true);
        assert_eq!(rig.fault(ns(1)), undefined(what), "{value:#x}");
    }
}

/// Figure 13 and figure 15: with a clock, the rising edge with ADV# low takes
/// the register's value, and a read is a burst of one.
#[test]
fn bursts_read_and_write_the_registers() {
    let mut rig = Rig::burst(VARIABLE_2);
    rig.set(rig.cre, true);
    rig.burst_start(RCR | 0x0090, true);
    rig.set(rig.cre, false);
    for _ in 0..3 {
        rig.clock();
    }
    rig.idle();
    rig.set(rig.cre, true);
    let seen = rig.burst_read(RCR, 3);
    assert_eq!(seen[2], Seen { wait: Level::High, data: Some(0x0090) });
    assert_eq!(rig.findings(), []);
}
