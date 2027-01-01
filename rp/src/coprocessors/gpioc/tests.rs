//! Unit tests of the GPIO coprocessor, against tables 109 to 113 of the RP2350
//! datasheet, build f6dffdf503a8.

use microsim_arm::Rights;

use super::*;

const OUT: u8 = 0;
const OE: u8 = 4;

fn ask(second: bool, operation: Operation, secure: bool) -> Result<Outcome, ComponentFault> {
    let context = Context { rights: Rights { secure, ..Rights::ALL }, now: 0, pc: 0x100 };
    Gpioc.execute(Instruction { second, operation }, context)
}

fn mcr(opc1: u8, crm: u8, value: u32) -> Outcome {
    ask(false, Operation::Mcr { opc1, crn: 0, crm, opc2: 0, value }, true).unwrap()
}

fn mcrr(opc1: u8, crm: u8, values: [u32; 2]) -> Outcome {
    ask(false, Operation::Mcrr { opc1, crm, values }, true).unwrap()
}

fn mrc(crm: u8) -> Operation {
    Operation::Mrc { opc1: 0, crn: 0, crm, opc2: 0, flags: false }
}

/// A store to the SIO's register at this offset.
fn store(offset: u32, value: u32) -> Outcome {
    Outcome::Store([Some((0xD000_0000 + offset, value)), None])
}

/// Stores to two of them at once.
fn stores(low: (u32, u32), high: (u32, u32)) -> Outcome {
    Outcome::Store([low, high].map(|(offset, value)| Some((0xD000_0000 + offset, value))))
}

/// Tables 109 and 110, with the offsets of the registers from section 3.1.11.
#[test]
fn a_mask_is_written_to_the_register_that_the_instruction_names() {
    // Put, XOR, set and clear.
    for (opc1, out, oe) in [(0, 0x10, 0x30), (1, 0x28, 0x48), (2, 0x18, 0x38), (3, 0x20, 0x40)] {
        assert_eq!(mcr(opc1, 0, 0x1234), store(out, 0x1234));
        assert_eq!(mcr(opc1, 1, 0x1234), store(out + 4, 0x1234));
        assert_eq!(mcr(opc1, 4, 0x1234), store(oe, 0x1234));
        assert_eq!(mcr(opc1, 5, 0x1234), store(oe + 4, 0x1234));
        assert_eq!(mcrr(opc1, OUT, [1, 2]), stores((out, 1), (out + 4, 2)));
        assert_eq!(mcrr(opc1, OE, [1, 2]), stores((oe, 1), (oe + 4, 2)));
    }
}

/// Table 111.
#[test]
fn a_single_bit_is_written_by_its_number() {
    for (opc1, out, oe) in [(5, 0x28, 0x48), (6, 0x18, 0x38), (7, 0x20, 0x40)] {
        assert_eq!(mcr(opc1, OUT, 25), store(out, 1 << 25));
        assert_eq!(mcr(opc1, OUT, 32), store(out + 4, 1));
        assert_eq!(mcr(opc1, OE, 0), store(oe, 1));
        assert_eq!(mcr(opc1, OE, 63), store(oe + 4, 1 << 31));
        // By bit 0 of Rt2.
        assert_eq!(mcrr(opc1, OUT, [3, 1]), store(out, 1 << 3));
        assert_eq!(mcrr(opc1, OE, [35, 3]), store(oe + 4, 1 << 3));
        assert_eq!(mcrr(opc1, OUT, [3, 2]), Outcome::Done([0; 2]));
    }
    assert_eq!(mcrr(4, OUT, [3, 1]), store(0x18, 1 << 3));
    assert_eq!(mcrr(4, OUT, [3, 2]), store(0x20, 1 << 3));
    assert_eq!(mcrr(4, OE, [40, 1]), store(0x3C, 1 << 8));
    assert_eq!(mcrr(4, OE, [40, 0]), store(0x44, 1 << 8));
}

/// Table 112.
#[test]
fn a_mask_is_written_to_the_register_that_rt2_selects() {
    for (opc1, out, oe) in [(8, 0x10, 0x30), (9, 0x28, 0x48), (10, 0x18, 0x38), (11, 0x20, 0x40)] {
        assert_eq!(mcrr(opc1, OUT, [0xF0, 0]), store(out, 0xF0));
        assert_eq!(mcrr(opc1, OUT, [0xF0, 1]), store(out + 4, 0xF0));
        assert_eq!(mcrr(opc1, OE, [0xF0, 0]), store(oe, 0xF0));
        assert_eq!(mcrr(opc1, OE, [0xF0, 1]), store(oe + 4, 0xF0));
    }
}

/// Table 113.
#[test]
fn the_registers_are_read_alone_or_as_a_pair() {
    for (crm, low) in [(0, 0x10), (4, 0x30), (8, 0x04)] {
        let [low, high] = [0xD000_0000 + low, 0xD000_0004 + low];
        assert_eq!(ask(false, mrc(crm), true).unwrap(), Outcome::Load([low, 0]));
        assert_eq!(ask(false, mrc(crm + 1), true).unwrap(), Outcome::Load([high, 0]));
        let pair = Operation::Mrrc { opc1: 0, crm };
        assert_eq!(ask(false, pair, true).unwrap(), Outcome::Load([low, high]));
    }
}

/// "GPIOs not granted for Non-secure use will ignore writes from the Non-secure
/// state, and read back as zero": none are after reset (section 10.6).
#[test]
fn non_secure_code_reads_zero_and_writes_nothing() {
    let write = Operation::Mcr { opc1: 0, crn: 0, crm: OUT, opc2: 0, value: 1 };
    for operation in [write, mrc(8), Operation::Mrrc { opc1: 0, crm: 8 }] {
        assert_eq!(ask(false, operation, false).unwrap(), Outcome::Done([0; 2]));
    }
}

/// "Any combinations not listed in the preceding tables are reserved for future
/// use."
#[test]
fn a_reserved_instruction_is_refused() {
    let mcr = |opc1, crn, crm, opc2, value| Operation::Mcr { opc1, crn, crm, opc2, value };
    let reserved = [
        Operation::Cdp { opc1: 0, crd: 0, crn: 0, crm: 0, opc2: 0 },
        mcr(4, 0, 0, 0, 0),
        mcr(0, 1, 0, 0, 0),
        mcr(0, 0, 2, 0, 0),
        mcr(0, 0, 8, 0, 0),
        mcr(0, 0, 0, 1, 0),
        mcr(5, 0, 1, 0, 0),
        mcr(6, 0, 0, 0, 64),
        Operation::Mcrr { opc1: 0, crm: 1, values: [0; 2] },
        Operation::Mcrr { opc1: 12, crm: 0, values: [0; 2] },
        Operation::Mcrr { opc1: 5, crm: 0, values: [64, 0] },
        Operation::Mcrr { opc1: 8, crm: 0, values: [0, 2] },
        Operation::Mrc { opc1: 1, crn: 0, crm: 0, opc2: 0, flags: false },
        mrc(2),
        mrc(12),
        Operation::Mrrc { opc1: 0, crm: 9 },
        Operation::Mrrc { opc1: 0, crm: 12 },
    ];
    for operation in reserved {
        let result = ask(false, operation, true);
        assert!(matches!(result, Err(ComponentFault::Unsupported { .. })), "{operation:?}");
    }
    assert!(ask(true, mrc(0), true).is_err(), "MRC2");
}
