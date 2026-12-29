//! Tests of the RDY signal, with SPI1 as a controller whose target the test
//! bench plays. SPI1_RDY is on PA8 with AF5 (DS14216 rev 5 table 28).
//!
//! The sections cited are those of RM0456 rev 7.

use super::*;

/// The board with MOSI looped back, RDY on its pin and driven at `ready`.
fn board_with_rdy(ready: bool) -> (Bench, DriverId) {
    let mut b = bench();
    b.or(GPIOA + 0x24, 5);
    let moder = b.peek(GPIOA) & !(0b11 << 16);
    b.poke(GPIOA, moder | 0b10 << 16);
    let net = b.mcu.pad("PA8").unwrap();
    let rdy = b.driver(net);
    b.mcu.sim.drive(rdy, if ready { Drive::High } else { Drive::Low });
    b.wait(2);
    (b, rdy)
}

/// A controller starts a frame once its target is ready, and none while it is
/// not. RDIOP has the level that is ready.
///
/// Section 68.4.8: "By default, a low level indicates that the slave is not
/// ready for transfer", and "When the RDY signal input is enabled at master
/// side, the master suspends the communication once the slave indicates not
/// ready status". Section 68.8.4: with RDIOP the signal is ready at a low
/// level.
#[test]
fn a_controller_waits_for_its_target_to_be_ready() {
    for (rdiop, ready) in [(0, true), (RDIOP, false)] {
        let (mut b, rdy) = board_with_rdy(!ready);
        b.configure(BYTES, CONTROLLER | RDIOM | rdiop, 2).enable(0).send(Size::Half, 0x3C_A5);
        let start = b.start();
        b.wait(50);
        assert_eq!(b.edges(b.sck, start), []);
        let at = b.now() + 5;
        b.drive_at(rdy, ready, at);
        // Not ready in the first frame, which goes on.
        b.drive_at(rdy, !ready, at + 6 * HALF);
        b.at(at + 40 * HALF);
        let sck = b.edges(b.sck, start);
        assert_eq!(sck.len(), 16);
        assert!((at..=at + 3).contains(&(sck[0].0 - HALF)), "{at} {sck:?}");
        assert!(!b.has(SUSP), "SUSP is for CSUSP and MASRX: section 68.8.6");
        let again = b.now() + 5;
        b.drive_at(rdy, ready, again);
        b.until(EOT);
        assert_eq!(b.receive(Size::Half), 0x3C_A5);
        b.clean();
    }
}

/// CSUSP ends a transfer that waits for RDY.
#[test]
fn csusp_ends_a_wait_for_rdy() {
    let (mut b, _) = board_with_rdy(false);
    b.configure(BYTES, CONTROLLER | RDIOM, 2).enable(0).send(Size::Half, 0).start();
    b.wait(10).set(reg::CR1, SSI | SPE | CSTART | CSUSP).wait(4);
    assert!(b.has(SUSP));
    assert_eq!(b.edges(b.sck, 0).iter().filter(|edge| edge.1 == Level::High).count(), 0);
}

/// Without RDIOM, and in TI mode, a controller does not look at RDY.
///
/// Section 68.8.4: "RDY signal is defined internally fixed as permanently
/// active". Section 68.5.1 for TI mode.
#[test]
fn rdy_does_nothing_without_rdiom() {
    for cfg2 in [CONTROLLER, CONTROLLER | RDIOP, MASTER | RDIOM | 1 << 19] {
        let (mut b, _) = board_with_rdy(cfg2 & RDIOP != 0);
        b.configure(BYTES, cfg2, 1).enable(0).send(Size::Byte, 0x69).start();
        b.until(EOT);
        assert_eq!(b.receive(Size::Byte), 0x69);
    }
}

/// An RDY that floats is a finding, frames shorter than a byte cannot have it,
/// and the level of a target's is not known.
///
/// Section 68.8.4: "When DSIZE in the SPI_CFG1 register is configured shorter
/// than 8 bits, the RDIOM bit must be kept at zero."
#[test]
fn what_rdy_cannot_do() {
    let (mut b, rdy) = board_with_rdy(true);
    b.mcu.sim.drive(rdy, Drive::HighZ);
    b.configure(BYTES, SSM, 1).enable(0).wait(2);
    assert_eq!(b.level(b.mcu.pad("PA8").unwrap()), Level::Unknown, "SPI1 is a target");
    b.disable();
    b.configure(BYTES, CONTROLLER | RDIOM, 1).enable(0).send(Size::Byte, 0).start();
    let until = b.now() + 20;
    let (kind, by) = finding(b.stops(until));
    assert_eq!((kind, &*by), (FindingKind::FloatingInput, BY));

    for cfg2 in [CONTROLLER, SSM] {
        let (mut b, _) = board_with_rdy(true);
        b.configure(frames(7), cfg2 | RDIOM, 1);
        let what_short = "an SPI's RDY signal (SPI_CFG2 RDIOM) with DSIZE below 8 bits";
        assert_eq!(b.refused(reg::CR1, SSI | SPE), what_short);
    }
}
