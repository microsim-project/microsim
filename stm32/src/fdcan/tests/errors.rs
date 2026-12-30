//! Tests of the error management: RM0456 rev 7 sections 70.3.5, 70.4.12 and
//! 70.4.13.

use super::*;

const LEC: u32 = 0b111;

/// Have the bus dominant for `us` microseconds, `after` microseconds after the
/// controller's request to send a frame without data.
fn disturbed(after: u64, us: u64) -> Bench {
    let mut b = bench();
    b.fill(0, &std(0x555, &[]), 0).start(0).set(reg::TXBAR, 1);
    b.pass(after).hold(us).pass(us + 2);
    b
}

/// Section 70.4.13: what LEC has for each error, until it is read. "This
/// bitfield is cleared when a message has been transferred".
#[test]
fn lec_has_the_last_error() {
    let mut b = bench();
    assert_eq!(b.get(reg::PSR), 0x707);
    b.start(0).send(std(1, &[])).pass(200);
    // Idle.
    assert_eq!(b.get(reg::PSR), 0x700 | 1 << 3);
    assert_eq!(b.get(reg::PSR), 0x707 | 1 << 3);
    // Six dominant bits: a stuff error.
    b.hold(16).pass(14);
    assert_eq!((b.get(reg::PSR) & LEC, b.get(reg::IR)), (1, PEA | RF0N));
    // A recessive bit that is dominant, in the control field.
    let mut b = disturbed(2 * 17, 14);
    assert_eq!(b.get(reg::PSR) & LEC, 4);
    // Nobody acknowledges.
    let mut b = bench();
    b.station.lock().unwrap().mode.silent = true;
    b.fill(0, &std(0x555, &[]), 0).start(0).set(reg::TXBAR, 1).pass(120);
    assert_eq!(b.get(reg::PSR) & LEC, 3);
}

/// The same for a receiver, from bits that the test drives.
#[test]
fn a_receiver_tells_form_and_crc_errors() {
    // An empty frame with the identifier 0x555, from SOF to the CRC sequence,
    // as the CAN specification 2.0 section 3.2.1 has it.
    let bits = {
        let mut b = bench();
        b.set(reg::CCCR, INIT | CCE | TEST).set(reg::TEST, LBCK);
        b.fill(0, &std(0x555, &[]), 0).start(TEST).set(reg::TXBAR, 1);
        let from = b.mcu.now();
        b.pass(200);
        let start = b.edges(from)[0];
        let tx = b.mcu.pad("PA12").unwrap();
        let bit = |n: u64| b.mcu.nets().level_at(tx, start + Time::from_us(2 * n + 1));
        (0..60).map(|n| bit(n) == Level::High).collect::<Vec<_>>()
    };
    let end = bits.iter().rposition(|&bit| !bit).unwrap();
    let error = |bits: &[bool]| {
        let mut b = bench();
        // The other node does not disturb it.
        b.station.lock().unwrap().mode.silent = true;
        b.start(0);
        let from = b.mcu.now() + Time::from_us(2);
        for (n, &bit) in (0..).zip(bits) {
            let drive = if bit { Drive::HighZ } else { Drive::Low };
            b.mcu.sim.driver_schedule(b.driver, drive, from + Time::from_us(2 * n));
        }
        b.pass(200).get(reg::PSR) & LEC
    };
    assert_eq!(error(&bits), 0);
    // The last bits up to the CRC delimiter.
    let mut wrong = bits.clone();
    wrong[end] = true;
    assert_eq!(error(&wrong), 6);
    let mut wrong = bits.clone();
    // The second bit of END OF FRAME, at the latest.
    wrong[end + 8] = false;
    assert_eq!(error(&wrong), 2);
}

/// Section 70.4.12: TEC, REC and CEL, which counts what raises them and is
/// "cleared on read". Section 70.4.13: EW at 96 and EP at 128, whose flags tell
/// of a change.
#[test]
fn the_counters_make_it_error_passive() {
    let mut b = bench();
    b.station.lock().unwrap().mode.silent = true;
    b.fill(0, &std(0x555, &[]), EFC).start(0).set(reg::TXBAR, 1).pass(120);
    assert_eq!(b.get(reg::ECR), 1 << 16 | 8);
    assert_eq!(b.get(reg::ECR), 8);
    let (mut warning, mut passive) = (0, 0);
    for _ in 0..40 {
        b.pass(100);
        let (ecr, psr, ir) = (b.get(reg::ECR), b.get(reg::PSR), b.get(reg::IR));
        let tec = ecr & 0xFF;
        assert_eq!((psr >> 6 & 1, ir >> 18 & 1), (u32::from(tec >= 96), u32::from(tec >= 96)));
        assert_eq!((psr >> 5 & 1, ir >> 17 & 1), (u32::from(tec >= 128), u32::from(tec >= 128)));
        warning += psr >> 6 & 1;
        passive += psr >> 5 & 1;
    }
    // It stays there, without an acknowledgement.
    assert!(warning > passive && passive > 0);
    assert_eq!(b.get(reg::ECR), 128);
    b.set(reg::IR, FLAGS);
    b.fill(1, &std(1, &[]), EFC).set(reg::TXBAR, 0b10);
    // With one, TEC goes down again.
    b.station.lock().unwrap().mode.silent = false;
    b.pass(400);
    assert_eq!((b.get(reg::ECR), b.get(reg::IR) & (EP | EW)), (126, EP));
    // ESI in the Tx events (section 70.3.10): the first frame went out from an
    // error passive node, the second from an error active one.
    assert_eq!([b.peek(EVENTS) >> 31, b.peek(EVENTS + 8) >> 31], [1, 0]);
}

/// Section 70.4.12: RP and REC, "values between 0 and 127".
#[test]
fn a_receiver_becomes_error_passive_too() {
    let mut b = bench();
    b.station.lock().unwrap().mode.silent = true;
    b.start(0);
    b.hold(26).pass(60);
    // 1 for the stuff error, and 8 as the bus is dominant after the flag.
    assert_eq!(b.get(reg::ECR) >> 8 & 0xFF, 1 + 8);
    b.hold(400).pass(300);
    let ecr = b.get(reg::ECR);
    assert_eq!((ecr >> 8 & 0xFF, ecr & 0xFF), (1 << 7 | 127, 0));
    assert_eq!(b.get(reg::PSR) >> 5 & 0b111, 0b011);
    // "The counter stops at 0xFF".
    assert_eq!(b.get(reg::IR) & ELO, 0);
}

/// Section 70.4.12: "The counter stops at 0xFF; the next increment of TEC[7:0]
/// or REC[6:0] sets the ELO interrupt flag".
#[test]
fn cel_stops_at_its_end() {
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | ASM).start(ASM);
    for n in 1..=256 {
        // A frame that is broken off.
        b.hold(14).pass(50);
        assert_eq!(b.get(reg::IR) & ELO != 0, n == 256, "{n}");
    }
    assert_eq!(b.get(reg::ECR), 0xFF << 16);
    assert_eq!(b.get(reg::ECR), 0);
}

/// Section 70.4.13: "If the device enters bus-off, it sets the INIT bit of its
/// own". Once that is cleared, it waits for 129 times 11 recessive bits, which
/// REC counts, each with a bit0 error in LEC.
#[test]
fn a_controller_that_is_bus_off_waits_for_the_firmware() {
    let mut b = bench();
    // An error as a receiver, which REC has no trace of later.
    b.fill(0, &std(0x555, &[]), 0).start(0).hold(26).pass(60);
    assert_eq!(b.get(reg::ECR) & 0xFFFF, 9 << 8);
    b.set(reg::TXBAR, 1).pass(40);
    // Each eight dominant bits after the error flag cost 8.
    b.hold(1200).pass(1200);
    assert_eq!(b.get(reg::CCCR), INIT);
    assert_eq!(b.get(reg::PSR) >> 3 & 0b1_1111, 0b1_1100);
    assert_eq!(b.get(reg::IR) & (BO | EP | EW), BO | EP | EW);
    assert_eq!(b.get(reg::ECR) & 0xFFFF, 255);
    assert_eq!(b.get(reg::TXBRP), 1);
    // Nothing happens while INIT is set.
    b.pass(4000).set(reg::IR, FLAGS);
    assert_eq!(b.get(reg::ECR) & 0xFFFF, 255);
    b.set(reg::CCCR, 0).pass(2 * 11 * 10 + 5);
    assert_eq!(b.get(reg::ECR), 10 << 8 | 255);
    assert_eq!((b.get(reg::PSR) & LEC, b.get(reg::PSR) & LEC), (5, 7));
    // Neither INIT nor what follows shortens the sequence.
    b.set(reg::CCCR, INIT).set(reg::CCCR, 0).pass(2 * 11 * 118 + 5);
    // REC has 7 bits.
    assert_eq!(b.get(reg::ECR), 255);
    assert_eq!((b.get(reg::IR) & BO, b.received().len()), (0, 0));
    b.pass(2 * 11);
    assert_eq!((b.get(reg::ECR), b.get(reg::IR) & (BO | EP | EW)), (0, BO | EP | EW));
    // The request is still there.
    b.pass(200);
    assert_eq!(b.received(), [std(0x555, &[])]);
}

/// Section 70.4.13: ACT.
#[test]
fn act_tells_what_the_node_does() {
    let mut b = bench();
    let act = |b: &mut Bench| b.get(reg::PSR) >> 3 & 0b11;
    b.fill(0, &std(0x555, &[]), 0);
    assert_eq!(act(&mut b), 0);
    b.set(reg::CCCR, 0).pass(10);
    assert_eq!(act(&mut b), 0);
    b.pass(20);
    assert_eq!(act(&mut b), 1);
    b.send(std(1, &[])).pass(20);
    assert_eq!(act(&mut b), 2);
    b.pass(180);
    assert_eq!(act(&mut b), 1);
    b.set(reg::TXBAR, 1).pass(20);
    assert_eq!(act(&mut b), 3);
    b.set(reg::CCCR, INIT);
    assert_eq!(act(&mut b), 0);
}
