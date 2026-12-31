//! The registers.

use super::*;

/// Tables 6 and 7: 13 row and 9 column address bits, Winbond, HyperRAM 2.0.
#[test]
fn the_identification_registers_name_the_chip() {
    let mut rig = Rig::new();
    assert_eq!(rig.register_read(14, ID0), 0x0C86);
    assert_eq!(rig.register_read(14, ID1), 0x0001);
}

/// Tables 8 and 11, the defaults.
#[test]
fn the_configuration_registers_have_their_defaults() {
    let mut rig = Rig::new();
    assert_eq!(rig.register_read(14, CR0), CR0_RESET);
    assert_eq!(rig.register_read(14, CR1), CR1_RESET);
}

/// Section 9.2: "If more than one word is read, the same register value is
/// repeated in each word read." Table 5: "CA\[45\] may be either 0 or 1".
#[test]
fn a_register_repeats_in_a_longer_read() {
    let mut rig = Rig::new();
    let expected = known(&[0x0C, 0x86, 0x0C, 0x86]);
    assert_eq!(rig.read(Kind::RegisterRead, ID0, 4), expected);
    let mut edges = command(Kind::RegisterRead, ID0);
    edges[0].byte = Some(0xC0);
    edges.resize(2 * 16 + 6, Driven::default());
    rig.transfer(&edges);
    let read: Vec<_> = rig.strobed().into_iter().map(|(_, byte)| byte).take(4).collect();
    assert_eq!(read, expected);
}

/// Table 8: the drive strength reads as it was written, and table 11 has the
/// refresh interval read-only.
#[test]
fn the_configuration_registers_hold_what_is_written() {
    let mut rig = Rig::new();
    rig.register_write(CR0, 0xDF2C);
    assert_eq!(rig.register_read(14, CR0), 0xDF2C);
    rig.register_write(CR1, 0xFFC2);
    assert_eq!(rig.register_read(14, CR1), 0xFFC1);
}

/// Section 9.2: "Reserved register fields must be written with their default
/// value." Table 8 has five latencies.
#[test]
fn reserved_values_are_undefined() {
    let latencies = (0x3..0xE).map(|code| (CR0, 0x8F0F | code << 4));
    let others = [(CR0, 0x872F), (CR0, 0x8E2F), (CR1, 0x7FC1), (CR1, 0xFF41)];
    for (register, value) in latencies.chain(others) {
        let what = Rig::new().undefined(&register_write_edges(register, value));
        assert!(what.starts_with("a reserved value of Configuration Register"), "{value:#x}");
    }
}

/// Table 11.
#[test]
fn what_configuration_register_1_has_without_a_model_is_refused() {
    let partial = (1..8).map(|part| (CR1_RESET | part << 2, "the partial array refresh"));
    for (value, name) in partial.chain([(0xFF81, "the differential clock")]) {
        match Rig::new().try_transfer(&register_write_edges(CR1, value)) {
            Err(ComponentFault::Unmodelled { what }) => {
                assert!(what.starts_with(name), "{value:#x}: {what}");
            }
            other => panic!("{other:?}"),
        }
    }
}

/// Table 5: the identification registers are read-only, and there are four
/// registers. "CA\[45\] must be 1" in a write.
#[test]
fn a_register_that_is_not_there_is_undefined() {
    let write = |register| register_write_edges(register, 0xFFFF);
    let mut wrapped = write(CR0);
    wrapped[0].byte = Some(0x40);
    for edges in [write(ID0), write(ID1), write(0x0100_0002), wrapped] {
        assert_eq!(Rig::new().undefined(&edges), "a register write that a HyperRAM does not have");
    }
    for register in [2, 0x0100_0002, 0x0200_0000, 0x0001_0000] {
        assert_eq!(
            Rig::new().undefined(&command(Kind::RegisterRead, register)),
            "a register that a HyperRAM does not have"
        );
    }
}

/// Section 9.2: "Each register is written with a separate single word write
/// transaction."
#[test]
fn a_register_write_is_of_one_word() {
    let mut edges = register_write_edges(CR0, CR0_RESET);
    edges.extend([Driven { byte: Some(0), mask: None }; 2]);
    assert_eq!(Rig::new().undefined(&edges), "a register write of a HyperRAM of more than a word");
    edges.truncate(6);
    assert_eq!(Rig::new().undefined(&edges), "a register write of a HyperRAM without its word");
}
