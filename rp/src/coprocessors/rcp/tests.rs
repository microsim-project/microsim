//! Unit tests of the RCP, against section 3.6.3 of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_arm::Rights;

use super::*;

const SALT: u64 = 0xFEDC_BA98_7654_3210;
/// The delays and random numbers that follow from it, worked out by hand from
/// table 119.
const RANDOM: [u8; 8] = [0x84, 0x91, 0x44, 0x70, 0x37, 0xED, 0x8D, 0xA2];

fn run(rcp: &mut Rcp, now: u64, secure: bool, instruction: Instruction) -> Outcome {
    let context = Context { rights: Rights { secure, ..Rights::ALL }, now, pc: 0x100 };
    rcp.execute(instruction, context).unwrap()
}

/// An instruction without a delay, in Secure state.
fn ask(rcp: &mut Rcp, operation: Operation) -> Outcome {
    run(rcp, 0, true, Instruction { second: true, operation })
}

/// What an instruction reads, in Secure state.
fn read(rcp: &mut Rcp, operation: Operation) -> u32 {
    match ask(rcp, operation) {
        Outcome::Done([value, _]) => value,
        other => panic!("{other:?}"),
    }
}

fn mcr(opc1: u8, tag: u8, opc2: u8, value: u32) -> Operation {
    Operation::Mcr { opc1, crn: tag >> 4, crm: tag & 0xF, opc2, value }
}

fn mrc(opc1: u8, tag: u8, opc2: u8) -> Operation {
    Operation::Mrc { opc1, crn: tag >> 4, crm: tag & 0xF, opc2, flags: false }
}

fn mcrr(opc1: u8, crm: u8, values: [u32; 2]) -> Operation {
    Operation::Mcrr { opc1, crm, values }
}

fn salt(core: u8) -> Operation {
    mcrr(8, core, [SALT as u32, (SALT >> 32) as u32])
}

const STATUS: Operation = Operation::Mrc { opc1: 1, crn: 0, crm: 0, opc2: 0, flags: false };
const PANIC: Operation = Operation::Cdp { opc1: 0, crd: 0, crn: 0, crm: 0, opc2: 1 };

/// That of core 0 after a reset of the chip.
fn unsalted() -> Rcp {
    Rcp::new(0, Arc::default())
}

/// One whose salt is written.
fn salted() -> Rcp {
    let mut rcp = unsalted();
    ask(&mut rcp, salt(0));
    rcp
}

/// What `operation` on a salted RCP finds.
fn found(operation: Operation) -> Option<&'static str> {
    let mut rcp = salted();
    ask(&mut rcp, operation);
    let finding = rcp.finding();
    assert_eq!(rcp.nmi(), finding.is_some());
    finding.map(|(kind, name)| {
        assert_eq!(kind, FindingKind::Assertion);
        name
    })
}

/// Section 3.6.3.1, and `rcp_canary_status` in section 3.6.3.7.1.
#[test]
fn without_a_salt_only_its_status_and_a_salt_are_allowed() {
    let mut rcp = unsalted();
    assert_eq!(read(&mut rcp, STATUS), 0x00C3_00C3);
    ask(&mut rcp, salt(1));
    assert_eq!(read(&mut rcp, STATUS), 0x00C3_00C3, "that was the other core's");
    ask(&mut rcp, salt(0));
    assert_eq!(read(&mut rcp, STATUS), 0xA500_A500);
    assert!(!rcp.nmi());

    for (operation, name) in [
        (mcr(1, 0, 0, TRUE), "rcp_bvalid"),
        (mrc(0, 0x40, 1), "rcp_canary_get"),
        (mcr(4, 0, 0, 0), "rcp_count_set"),
        (PANIC, "rcp_panic"),
    ] {
        let mut rcp = unsalted();
        ask(&mut rcp, operation);
        assert!(rcp.nmi());
        assert_eq!(rcp.finding(), Some((FindingKind::Assertion, name)));
    }
}

/// "Attempting to write to an already-valid RCP salt register triggers an RCP
/// fault."
#[test]
fn a_salt_can_be_written_once() {
    for (core, name) in [(0, "rcp_salt_core0"), (1, "rcp_salt_core1")] {
        let mut rcp = unsalted();
        ask(&mut rcp, salt(core));
        assert!(!rcp.nmi());
        ask(&mut rcp, salt(core));
        assert_eq!(rcp.finding(), Some((FindingKind::Assertion, name)));
    }
}

/// Section 3.6.3.5, whose code in C gives these.
#[test]
fn a_canary_follows_from_the_salt_and_its_tag() {
    let canaries =
        [(0x00, 0x54AA_1000), (0x40, 0x14AA_5000), (0xBF, 0xEB32_2600), (0xFF, 0xAB32_6600)];
    for (tag, canary) in canaries {
        assert_eq!(read(&mut salted(), mrc(0, tag, 1)), canary);
        assert_eq!(found(mcr(0, tag, 1, canary)), None);
        assert_eq!(found(mcr(0, tag, 1, canary ^ 1)), Some("rcp_canary_check"));
        assert_eq!(found(mcr(0, tag ^ 1, 1, canary)), Some("rcp_canary_check"));
    }
}

/// Section 3.6.3.7.3.
#[test]
fn booleans_are_checked_for_their_bit_patterns() {
    const POISON: u32 = TRUE | 1;
    let booleans = [TRUE, FALSE, POISON];
    // Of a single boolean: which it may be.
    for (opc1, opc2, name, valid) in [
        (1, 0, "rcp_bvalid", &[TRUE, FALSE][..]),
        (2, 0, "rcp_btrue", &[TRUE]),
        (3, 1, "rcp_bfalse", &[FALSE]),
    ] {
        for value in booleans {
            let fault = (!valid.contains(&value)).then_some(name);
            assert_eq!(found(mcr(opc1, 0, opc2, value)), fault, "{value:#x}");
        }
    }
    // Of two.
    let valid = [(TRUE, TRUE), (TRUE, FALSE), (FALSE, TRUE), (FALSE, FALSE)];
    for (opc1, crm, name, valid) in [
        (0, 8, "rcp_b2valid", &valid[..]),
        (1, 0, "rcp_b2and", &valid[..1]),
        (2, 0, "rcp_b2or", &valid[..3]),
    ] {
        for a in booleans {
            for b in booleans {
                let fault = (!valid.contains(&(a, b))).then_some(name);
                assert_eq!(found(mcrr(opc1, crm, [a, b])), fault, "{a:#x} and {b:#x}");
            }
        }
    }
    // Of one with a mask.
    const MASK: u32 = 0x1234_5678;
    for (opc1, crm, name, valid) in [
        (3, 8, "rcp_bxorvalid", &[TRUE, FALSE][..]),
        (4, 0, "rcp_bxortrue", &[TRUE]),
        (5, 8, "rcp_bxorfalse", &[FALSE]),
    ] {
        for value in booleans {
            let fault = (!valid.contains(&value)).then_some(name);
            assert_eq!(found(mcrr(opc1, crm, [value ^ MASK, MASK])), fault, "{value:#x}");
        }
    }
}

/// Section 3.6.3.7.4.
#[test]
fn integers_are_checked_against_their_parity_and_each_other() {
    assert_eq!(found(mcrr(6, 8, [5, 5 ^ 0x9600_9600])), None);
    assert_eq!(found(mcrr(6, 8, [5, 5])), Some("rcp_ivalid"));
    assert_eq!(found(mcrr(7, 0, [5, 5])), None);
    assert_eq!(found(mcrr(7, 0, [5, 6])), Some("rcp_iequal"));
}

/// Section 3.6.3.7.6: the counter wraps "back to 0x00 after reaching 0xff".
#[test]
fn a_sequence_count_goes_up_with_each_check() {
    let mut rcp = salted();
    ask(&mut rcp, mcr(4, 0xFE, 0, 0));
    for count in [0xFE, 0xFF, 0x00, 0x01] {
        ask(&mut rcp, mcr(5, count, 1, 0));
        assert!(!rcp.nmi(), "{count:#x}");
    }
    ask(&mut rcp, mcr(5, 0x01, 1, 0));
    assert_eq!(rcp.finding(), Some((FindingKind::Assertion, "rcp_count_check")));
}

/// Sections 3.6.3.6 and 3.6.3.7.5.
#[test]
fn random_bytes_follow_from_the_salt_without_a_delay() {
    let mut rcp = salted();
    for (now, expected) in RANDOM.into_iter().enumerate() {
        let byte = Instruction { second: now % 2 != 0, operation: mrc(2, 0, 0) };
        assert_eq!(run(&mut rcp, now as u64, true, byte), Outcome::Done([expected.into(), 0]));
    }
}

/// "When an LFSR's state is all-zeroes, a one bit is shifted into the LSB."
#[test]
fn a_state_of_zero_does_not_stay_zero() {
    let mut random = Random(0);
    let numbers = [(); 8].map(|()| random.next());
    assert_eq!(numbers, [0x00, 0x94, 0x2F, 0xB1, 0x10, 0x66, 0x04, 0xA4]);
}

/// Section 3.6.3.6: "a pseudorandom delay in the range of 0 to 127 cycles", and
/// none for the variants with a 2.
#[test]
fn an_instruction_waits_for_its_delay() {
    let mut rcp = salted();
    let valid = |second| Instruction { second, operation: mcr(1, 0, 0, TRUE) };
    let mut now = 1000;
    for random in RANDOM {
        let until = now + u64::from(random & 0x7F);
        assert_eq!(run(&mut rcp, now, true, valid(false)), Outcome::Stall(Some(until)));
        assert_eq!(run(&mut rcp, until, true, valid(false)), Outcome::Done([0; 2]));
        now = until + 1;
        assert_eq!(run(&mut rcp, now, true, valid(true)), Outcome::Done([0; 2]));
    }
    // Of a delay of no cycles too, the first with this salt.
    let mut rcp = unsalted();
    ask(&mut rcp, mcrr(8, 0, [0; 2]));
    assert_eq!(run(&mut rcp, now, true, valid(false)), Outcome::Done([0; 2]));
}

/// "If the Cortex-M33 issues another RCP instruction whilst the delay counter
/// is still running (either in the interrupt, or after returning to the
/// interrupted RCP instruction), this instruction executes once the existing
/// countdown completes. However, if the delay counter of an abandoned
/// instruction has already expired before the next RCP instruction executes,
/// the next instruction samples a pseudorandom delay count."
#[test]
fn the_delay_of_an_abandoned_instruction_goes_on() {
    let valid = Instruction { second: false, operation: mcr(1, 0, 0, TRUE) };
    let other = Instruction { second: true, operation: mcr(2, 0, 0, TRUE) };
    let first = u64::from(RANDOM[0] & 0x7F);

    let mut rcp = salted();
    assert_eq!(run(&mut rcp, 0, true, valid), Outcome::Stall(Some(first)));
    rcp.abandoned();
    assert_eq!(run(&mut rcp, 2, true, other), Outcome::Stall(Some(first)));
    assert_eq!(run(&mut rcp, first, true, other), Outcome::Done([0; 2]));

    // One with a delay of its own does not take that on top.
    let mut rcp = salted();
    run(&mut rcp, 0, true, valid);
    rcp.abandoned();
    assert_eq!(run(&mut rcp, 2, true, valid), Outcome::Stall(Some(first)));
    assert_eq!(run(&mut rcp, first, true, valid), Outcome::Done([0; 2]));

    let mut rcp = salted();
    assert_eq!(run(&mut rcp, 0, true, valid), Outcome::Stall(Some(first)));
    rcp.abandoned();
    let second = 50 + u64::from(RANDOM[1] & 0x7F);
    assert_eq!(run(&mut rcp, 50, true, valid), Outcome::Stall(Some(second)));
    assert_eq!(run(&mut rcp, second, true, valid), Outcome::Done([0; 2]));
}

/// Section 3.6.3: after an RCP fault "any further RCP instructions stall the
/// coprocessor port until a warm reset", and the NMI stays.
#[test]
fn after_a_fault_every_instruction_stalls_for_ever() {
    let mut rcp = salted();
    ask(&mut rcp, mcr(2, 0, 0, FALSE));
    assert!(rcp.finding().is_some());
    for secure in [true, false] {
        let status = Instruction { second: true, operation: STATUS };
        assert_eq!(run(&mut rcp, 9, secure, status), Outcome::Stall(None));
    }
    rcp.abandoned();
    assert!(rcp.nmi());
    assert_eq!(rcp.finding(), None, "it is found once");
}

/// Section 3.6.3.7.7: a panic stalls the core, and "if the processor abandons
/// the coprocessor access, asserts NMI and continues stalling".
#[test]
fn a_panic_stalls_and_requests_the_nmi_once_it_is_abandoned() {
    let mut rcp = salted();
    assert_eq!(ask(&mut rcp, PANIC), Outcome::Stall(None));
    assert_eq!(rcp.finding(), Some((FindingKind::Assertion, "rcp_panic")));
    assert!(!rcp.nmi());
    rcp.abandoned();
    assert!(rcp.nmi());
    assert_eq!(ask(&mut rcp, STATUS), Outcome::Stall(None));
}

/// Section 3.6.3.3.
#[test]
fn an_invalid_instruction_is_a_fault_in_secure_state_and_undefined_otherwise() {
    let invalid = [
        // The wrong parity.
        mcr(1, 0, 1, TRUE),
        mrc(0, 0, 0),
        mcrr(7, 8, [0; 2]),
        // "The instruction must not be an mrrc."
        Operation::Mrrc { opc1: 1, crm: 0 },
        // Opc1 out of its range.
        mcr(7, 0, 0, 0),
        mrc(4, 0, 0),
        mcrr(9, 8, [0; 2]),
        // CRn or CRm not zero, or the salt of a third core.
        mcr(1, 1, 0, TRUE),
        mrc(1, 0x10, 0),
        mcrr(7, 1, [0; 2]),
        mcrr(8, 2, [0; 2]),
    ];
    for operation in invalid {
        assert_eq!(found(operation), Some("an invalid instruction of the RCP"), "{operation:?}");
        let mut rcp = salted();
        let instruction = Instruction { second: false, operation };
        assert_eq!(run(&mut rcp, 0, false, instruction), Outcome::Undefined, "{operation:?}");
        assert!(!rcp.nmi());
    }
}

/// Section 3.6.3.2: "Masks read data to all-zeroes", "Ignores write data" and
/// "Skips the pseudorandom instruction delay".
#[test]
fn non_secure_code_reads_zero_and_cannot_cause_a_fault() {
    let mut rcp = unsalted();
    let harmless = [
        STATUS,
        mrc(0, 0x40, 1),
        mrc(2, 0, 0),
        mcr(2, 0, 0, FALSE),
        mcr(5, 9, 1, 0),
        mcrr(7, 0, [1, 2]),
        salt(0),
    ];
    for operation in harmless {
        let instruction = Instruction { second: false, operation };
        assert_eq!(run(&mut rcp, 0, false, instruction), Outcome::Done([0; 2]), "{operation:?}");
    }
    assert!(!rcp.nmi());
    assert_eq!(read(&mut rcp, STATUS), FALSE, "it did not write the salt");
}

/// What the datasheet does not say stops the run.
#[test]
fn what_is_not_documented_is_refused() {
    let refused = |operation, secure| {
        let context = Context { rights: Rights { secure, ..Rights::ALL }, now: 0, pc: 0x100 };
        let result = salted().execute(Instruction { second: true, operation }, context);
        assert!(matches!(result, Err(ComponentFault::Unsupported { .. })), "{operation:?}");
    };
    refused(mcr(1, 0, 2, TRUE), true);
    refused(mcr(6, 0, 1, 0), true);
    refused(Operation::Cdp { opc1: 1, crd: 0, crn: 0, crm: 0, opc2: 0 }, true);
    refused(PANIC, false);
}
