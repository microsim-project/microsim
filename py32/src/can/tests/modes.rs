//! RBALL, and ROP and CES in CAN_TSNCR.

use super::*;

/// RM section 33.4.1: "If ROP is enabled, data frame transmission cannot be
/// initiated." The controller receives, and acknowledges, as before.
#[test]
fn a_restricted_controller_receives_but_does_not_send() {
    let mut bus = Bus::started(0);
    bus.set(reg::TSNCR, CES | ROP);
    assert_eq!(bus.get(reg::TSNCR), TSNCR_RESET | ROP);
    bus.load_primary(&standard(1, &[]), 0);
    bus.or(TPE);
    bus.sends(standard(2, &[]));
    assert_eq!(bus.unload(), standard(2, &[]));
    // Without an acknowledgement the other node would signal an error.
    assert_eq!(bus.flags() & (RIF | BEIF), RIF);
    assert_eq!((bus.mcr(TPE), bus.arrived()), (TPE, vec![]));
    bus.set(reg::TSNCR, CES);
    bus.bits(100);
    assert_eq!((bus.mcr(TPE), bus.arrived()), (0, vec![standard(1, &[])]));
}

/// The same: "ROP cannot be changed while the transmission is active". The
/// manual speaks of data frames alone.
#[test]
fn rop_during_a_message_or_with_a_remote_frame_is_a_fault() {
    let mut bus = Bus::started(0);
    bus.load_primary(&standard(1, &[]), 0);
    bus.or(TPE);
    bus.bits(10);
    assert!(bus.b.refused(reg::TSNCR, CES | ROP).contains("being sent"));

    let mut bus = Bus::started(0);
    bus.set(reg::TSNCR, CES | ROP);
    bus.load_primary(&Frame::remote(Id::Standard(1), 0), 0);
    bus.or(TPE);
    assert!(bus.try_wait(BIT).unwrap_err().contains("remote"));
}

/// RM section 33.4.1: "If CES=1, an error is signalled using the error flag and
/// the error counter is incremented." With CES=0 it "will not modify the error
/// counter".
#[test]
fn an_error_is_only_signalled_and_counted_with_ces() {
    for ces in [CES, 0] {
        let mut bus = Bus::started(0);
        bus.set(reg::TSNCR, ces);
        assert_eq!(bus.get(reg::TSNCR) & CES, ces);
        let tx = bus.b.mcu.pad("PB9").unwrap();
        let before = bus.b.mcu.sim.nets().changes(tx);
        // Six dominant bits are a stuff error.
        bus.disturb(7);
        bus.bits(30);
        assert_eq!(bus.b.mcu.sim.nets().changes(tx) != before, ces != 0);
        assert_eq!(bus.get(reg::WECR) >> 16 != 0, ces != 0);
        assert_eq!(bus.flags(), BEIF);
        bus.sends(standard(3, &[4]));
        assert_eq!(bus.unload(), standard(3, &[4]));
    }
}

/// Have the other node send a frame of which only the first bits arrive, and
/// then send it again.
fn damage(bus: &mut Bus, frame: Frame, bits: u64) {
    bus.queue(frame);
    bus.bits(bits);
    bus.disturb(7);
    bus.bits(200);
}

/// RM section 33.4.7: RBALL "stores all data including those with errors",
/// and section 33.3.7: "If RBALL=1, the KOER of the received frame becomes
/// meaningful". What did not arrive cannot be read.
#[test]
fn rball_stores_messages_with_errors() {
    let frame = standard(0x2AA, &[1, 2, 3, 4, 0x55, 0x55, 0x55, 0x55]);
    let mut bus = Bus::started(RBALL);
    damage(&mut bus, frame, 62);
    assert_eq!(bus.mcr(RBALL | 3 << RSTAT), RBALL | 0b10 << RSTAT);
    assert_eq!(bus.get(reg::RBUF), 0x2AA << 18);
    // A stuff error, and eight bytes.
    assert_eq!(bus.get(reg::RBUF + llc::FORMAT), 3 << 24 | 8);
    assert_eq!(bus.get(reg::RBUF + llc::DATA), 0x0403_0201);
    assert!(bus.b.unreadable(reg::RBUF + llc::DATA + 4).contains("error"));
    assert_eq!(bus.flags() & (RIF | BEIF), RIF | BEIF);
    bus.or(RREL);
    bus.sends(standard(5, &[]));
    assert_eq!(bus.get(reg::RBUF + llc::FORMAT), 8, "the frame that was sent again");
    assert_eq!(bus.unload(), frame);

    let mut bus = Bus::started(0);
    damage(&mut bus, frame, 62);
    assert_eq!(bus.unload(), frame);
}

/// The same, of an identifier that did not arrive whole.
#[test]
fn an_identifier_that_did_not_arrive_cannot_be_read() {
    let mut bus = Bus::started(RBALL);
    damage(&mut bus, standard(0x2AA, &[]), 6);
    for offset in [llc::ID, llc::FORMAT, llc::DATA] {
        assert!(bus.b.unreadable(reg::RBUF + offset).contains("error"), "{offset:#x}");
    }
}

/// RM section 33.3.7: "if RBALL=1, the filter set is normally disabled."
#[test]
fn rball_passes_by_the_filters() {
    for (mcr, stored) in [(0, 0), (RBALL, 0b10)] {
        let mut bus = Bus::new();
        bus.filter([1 << 18, 0, 0], [0, u32::MAX, u32::MAX]);
        bus.start(mcr);
        bus.sends(standard(2, &[]));
        assert_eq!(bus.mcr(3 << RSTAT) >> RSTAT, stored);
    }
}
