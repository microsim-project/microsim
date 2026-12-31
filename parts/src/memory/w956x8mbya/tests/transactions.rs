//! Reads and writes of the memory.

use super::*;

/// Sections 7.2 and 7.3: a linear burst goes on from word to word. Table 1: the
/// first byte of a word comes first.
#[test]
fn a_linear_read_returns_what_was_written() {
    let mut rig = Rig::new();
    let bytes = counted(1, 40);
    rig.write(Kind::Write, 0x12345, &bytes);
    assert_eq!(rig.memory(0x12345, 40), known(&bytes));
    assert_eq!(rig.read(Kind::Read, 0x12345, 40), known(&bytes));
    assert_eq!(rig.findings(), []);
}

/// Table 3: the word address has 22 bits, A21 to A3 in CA34 to CA16 and A2 to
/// A0 in CA2 to CA0.
#[test]
fn each_bit_of_the_address_counts() {
    let mut rig = Rig::new();
    for bit in 0..22 {
        rig.write(Kind::Write, 1 << bit, &[bit, !bit]);
    }
    for bit in 0..22 {
        assert_eq!(rig.memory(1 << bit, 2), known(&[bit as u8, !bit as u8]), "A{bit}");
    }
}

/// Table 2: the bits 15 to 3 are "don't care".
#[test]
fn the_reserved_bits_of_the_address_are_ignored() {
    let mut rig = Rig::new();
    let mut edges = write_edges(14, Kind::Write, 0x41, &[(1, false), (2, false)]);
    edges[4].byte = Some(0xFF);
    edges[5].byte = Some(0xF9);
    rig.transfer(&edges);
    assert_eq!(rig.memory(0x41, 2), known(&[1, 2]));
}

/// Table 2: "Any upper Row address bits not used by a particular device density
/// should be set to 0". 64 Mbit are 4M words.
#[test]
fn an_address_beyond_the_memory_is_undefined() {
    let edges = write_edges(14, Kind::Write, SIZE as u32 / 2, &[(1, false), (2, false)]);
    assert_eq!(Rig::new().undefined(&edges), "an address beyond the memory of a HyperRAM");
}

/// Section 7.3: "When data is being written and RWDS is High the byte will be
/// masked and the array will not be altered."
#[test]
fn a_masked_byte_stays_as_it_was() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 8, &[1, 2, 3, 4]);
    rig.transfer(&write_edges(14, Kind::Write, 8, &[(5, true), (6, false), (7, false), (8, true)]));
    assert_eq!(rig.memory(8, 4), known(&[1, 6, 7, 4]));
}

/// With RWDS floating, nothing says whether the byte is written.
#[test]
fn a_byte_with_a_floating_mask_is_unknown() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 8, &[1, 2, 3, 4]);
    rig.sim.allow(FindingKind::FloatingInput);
    let mut edges = write_edges(14, Kind::Write, 8, &[(5, false), (6, false)]);
    edges.last_mut().unwrap().mask = None;
    rig.transfer(&edges);
    assert_eq!(rig.memory(8, 4), [Some(5), None, Some(3), Some(4)]);
}

/// Without a clock no command comes.
#[test]
fn cs_that_is_low_without_a_clock_does_nothing() {
    let mut rig = Rig::new();
    rig.transfer(&[]);
    assert_eq!(rig.register_read(14, CR0), CR0_RESET);
    assert_eq!(rig.findings(), []);
}

/// Sections 7.2 and 7.3: past the last address a linear burst goes on at the
/// first one.
#[test]
fn a_linear_burst_goes_on_at_the_first_address() {
    let mut rig = Rig::new();
    let last = SIZE as u32 / 2 - 1;
    rig.write(Kind::Write, last, &[1, 2, 3, 4]);
    assert_eq!(rig.memory(0, 2), known(&[3, 4]));
    assert_eq!(rig.read(Kind::Read, last, 4), known(&[1, 2, 3, 4]));
}

/// The low bytes of the words that `rig` reads from `address` on, in a wrapped
/// burst.
fn wrapped(rig: &mut Rig, address: u32, words: usize) -> Vec<usize> {
    let bytes = rig.read(Kind::ReadWrapped, address, 2 * words);
    bytes.chunks(2).map(|word| word[1].unwrap().into()).collect()
}

/// A chip whose first 128 words hold their addresses, with `cr0`.
fn numbered(cr0: u16) -> Rig {
    let mut rig = Rig::new();
    let bytes: Vec<u8> = (0..128).flat_map(|word| [0, word]).collect();
    rig.write(Kind::Write, 0, &bytes);
    rig.register_write(CR0, cr0);
    rig
}

/// Table 8's burst lengths, and table 10's "Wrap 16", "Wrap 32" and "Wrap 64".
#[test]
fn a_wrapped_burst_stays_in_its_group() {
    let expected = |start: usize, words: usize| {
        (0..words + 2).map(move |n| start / words * words + (start + n) % words)
    };
    for (length, words, starts) in
        [(0b10, 8, [0x02, 0x0C]), (0b11, 16, [0x0A, 0x1F]), (0b01, 32, [0x03, 0x2E])]
    {
        let mut rig = numbered(CR0_RESET & !0b11 | length);
        for start in starts {
            let read = wrapped(&mut rig, start as u32, words + 2);
            assert_eq!(read, expected(start, words).collect::<Vec<_>>(), "{words} from {start:#x}");
        }
    }
    let mut rig = numbered(CR0_RESET & !0b11);
    assert_eq!(wrapped(&mut rig, 0x43, 66), expected(0x43, 64).collect::<Vec<_>>());
}

/// Table 10's "Hybrid 16", "Hybrid 32", "Hybrid 64" and "Hybrid 128": "Wrap
/// once then Linear".
#[test]
fn a_hybrid_burst_goes_on_after_its_group() {
    for (length, words, start) in [
        (0b10, 8, 0x02),
        (0b10, 8, 0x0C),
        (0b11, 16, 0x0A),
        (0b01, 32, 0x03),
        (0b01, 32, 0x2E),
        (0b00, 64, 0x03),
    ] {
        let mut rig = numbered(CR0_RESET & !0b111 | length);
        let first = start / words * words;
        let wrap = (0..words).map(|n| first + (start + n) % words);
        let expected: Vec<usize> = wrap.chain(first + words..first + words + 4).collect();
        let read = wrapped(&mut rig, start as u32, words + 4);
        assert_eq!(read, expected, "{words} from {start:#x}");
    }
}

/// Section 7.3: writes wrap as reads do.
#[test]
fn a_wrapped_write_stays_in_its_group() {
    let mut rig = Rig::new();
    rig.register_write(CR0, 0x8F2E);
    rig.write(Kind::WriteWrapped, 6, &counted(0, 8));
    assert_eq!(rig.memory(6, 4), known(&[0, 1, 2, 3]));
    assert_eq!(rig.memory(0, 4), known(&[4, 5, 6, 7]));
}

/// Section 11.3.4: nothing is said of what the memory holds after power-up.
#[test]
fn bytes_that_were_never_written_are_unknown() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 4, &[1, 2]);
    assert_eq!(rig.read(Kind::Read, 3, 6), [None, None, Some(1), Some(2), None, None]);
}

/// Section 7.2: "Read transfers can be ended at any time by bringing CS# High
/// when the clock is idle", which is low.
#[test]
fn cs_that_rises_while_ck_is_high_is_undefined() {
    let mut edges = write_edges(14, Kind::Write, 8, &[(1, false), (2, false), (3, false)]);
    assert_eq!(Rig::new().undefined(&edges), "CS# of a HyperRAM rising while CK is high");
    edges.truncate(4);
    assert_eq!(
        Rig::new().undefined(&edges),
        "CS# of a HyperRAM rising within the command and address"
    );
}

/// Section 7.1: "A bus transaction is started with CS# going Low with clock in
/// idle state (CK=Low and CK#=High)."
#[test]
fn cs_that_falls_while_ck_is_high_is_undefined() {
    let mut rig = Rig::new();
    rig.sim.drive(rig.ck, Drive::High);
    rig.wait(ns(20));
    assert_eq!(rig.undefined(&[]), "CS# of a HyperRAM falling while CK is high");
}
