//! The receive buffer and the modes.

use super::*;

/// RM sections 33.3.5 and 33.3.7.
#[test]
fn messages_are_read_oldest_first() {
    let frames = [
        standard(0x7A5, &[1, 2, 3, 4, 5, 6, 7, 8]),
        Frame::data(Id::Extended(0x1234_5678), &[9]),
        Frame::remote(Id::Standard(0x456), 4),
    ];
    let mut bus = Bus::started(0);
    for frame in frames {
        bus.sends(frame);
    }
    assert_eq!(bus.get(reg::RBUF), 0x7A5 << 18);
    assert_eq!(bus.get(reg::RBUF + llc::FORMAT), 8);
    assert_eq!(bus.get(reg::RBUF + llc::DATA), 0x0403_0201);
    assert_eq!(bus.get(reg::RBUF + llc::DATA + 4), 0x0807_0605);
    for frame in frames {
        assert_eq!(bus.unload(), frame);
    }
    assert!(bus.b.unreadable(reg::RBUF).contains("without a message"));
}

/// V0.7 section 33.3.7: the unused payload words in RBUF "contain garbage data
/// that needs to be ignored".
#[test]
fn a_message_ends_in_garbage() {
    let mut bus = Bus::started(0);
    bus.sends(standard(1, &[1, 2, 3]));
    assert_eq!(bus.get(reg::RBUF + llc::DATA), 0xA503_0201);
    assert!(bus.b.unreadable(reg::RBUF + llc::TYPE).contains("HANDLE"));
    assert!(bus.b.unreadable(reg::RBUF + llc::CYCLE_TIME).contains("time stamp"));
}

/// RM section 33.4.4 of the flags, 33.4.8 of AFWL, and Puya's HAL of RSTAT.
#[test]
fn the_flags_and_rstat_tell_how_full_the_buffer_is() {
    let mut bus = Bus::started(0);
    bus.set(reg::WECR, 2 << AFWL | EWL_RESET);
    assert_eq!(bus.mcr(3 << RSTAT), 0);
    for (flags, rstat) in [(RIF, 1), (RIF | RAFIF, 2), (RIF | RAFIF | RFIF, 3)] {
        bus.sends(standard(1, &[]));
        assert_eq!((bus.flags(), bus.mcr(3 << RSTAT)), (flags, rstat << RSTAT));
    }
    bus.or(RREL);
    assert_eq!((bus.flags(), bus.mcr(3 << RSTAT)), (0, 2 << RSTAT));
}

/// RM section 33.4.7: ROM "0: The earliest received data is overwritten", "1:
/// Newly received data is not stored", and ROV "Cleared by writing RREL to 1".
#[test]
fn an_overflow_drops_the_oldest_message_or_the_newest() {
    for (rom, kept) in [(0, [2, 3, 4]), (ROM, [1, 2, 3])] {
        let mut bus = Bus::started(rom);
        for id in 1..4 {
            bus.sends(standard(id, &[]));
        }
        assert_eq!((bus.flags() & ROIF, bus.mcr(ROV)), (0, 0));
        bus.sends(standard(4, &[]));
        assert_eq!((bus.flags() & (ROIF | RFIF), bus.mcr(ROV)), (ROIF | RFIF, ROV));
        assert_eq!(bus.unload(), standard(kept[0], &[]));
        assert_eq!(bus.mcr(ROV), 0);
        assert_eq!([(); 2].map(|()| bus.unload()), [kept[1], kept[2]].map(|id| standard(id, &[])));
    }
}

/// RM section 33.4.5 of the enables, which are set after a reset by CAN_IER's
/// reset value, and 33.4.4 of the flags, which writing 1 clears.
#[test]
fn a_flag_requests_the_interrupt_if_enabled() {
    let mut bus = Bus::started(0);
    bus.sends(standard(1, &[]));
    assert!(bus.b.requests(IRQ));
    bus.set(reg::IER, TPIF);
    bus.wait(Time::from_us(1));
    assert!(!bus.b.requests(IRQ));
    bus.set(reg::IER, RIF);
    bus.wait(Time::from_us(1));
    assert!(bus.b.requests(IRQ));
    bus.set(reg::IFR, RIF);
    bus.wait(Time::from_us(1));
    assert!(!bus.b.requests(IRQ));
}

/// RM section 33.3.15: "the module internally connects the receive data line to
/// the transmit data line and the transmit data is not output", and "the node
/// generates a self-answer signal". LBF is that of section 33.3.7.
#[test]
fn internal_loopback_hears_itself_alone() {
    let mut bus = Bus::started(LBMI);
    let frame = standard(0x123, &[1, 2]);
    bus.load_primary(&frame, 0);
    bus.or(TPE);
    bus.queue(standard(5, &[]));
    bus.bits(100);
    assert_eq!(bus.flags(), TPIF | RIF | RAFIF);
    assert_eq!(bus.get(reg::RBUF + llc::FORMAT), buffers::LBF | 2);
    assert_eq!(bus.unload(), frame);
    assert_eq!(bus.mcr(3 << RSTAT), 0);
    assert_eq!(bus.arrived(), []);
}

/// RM section 33.3.15: external loopback, where another node acknowledges the
/// frame.
#[test]
fn external_loopback_hears_itself_and_others() {
    let mut bus = Bus::started(LBME);
    let frame = standard(0x123, &[1, 2]);
    bus.load_primary(&frame, 0);
    bus.or(TPE);
    bus.bits(100);
    bus.sends(standard(5, &[]));
    assert_eq!(bus.arrived(), [frame]);
    assert_eq!(bus.get(reg::RBUF + llc::FORMAT), buffers::LBF | 2);
    assert_eq!(bus.unload(), frame);
    assert_eq!(bus.get(reg::RBUF + llc::FORMAT), 0);
    assert_eq!(bus.unload(), standard(5, &[]));
}

/// RM section 33.3.15: a self-answer signal is generated "when SACK=1".
/// No other node is on the bus.
#[test]
fn sack_has_the_controller_acknowledge_itself() {
    for (mode, flags) in [(LBME, BEIF), (SACK, BEIF), (LBME | SACK, TPIF | RIF | RAFIF)] {
        let mut bus = Bus::alone(mode);
        bus.load_primary(&standard(1, &[]), 0);
        bus.or(TPE);
        bus.bits(48);
        assert_eq!(bus.flags(), flags);
    }
}

/// RM section 33.3.15: "in addition to clearing the mode bit, a software reset
/// of the CAN controller is required".
#[test]
fn leaving_a_loopback_mode_takes_a_software_reset() {
    let mut bus = Bus::started(LBME);
    let mcr = bus.get(reg::MCR);
    bus.set(reg::MCR, mcr & !LBME);
    bus.queue(standard(1, &[]));
    assert!(bus.try_wait(BIT * 10).unwrap_err().contains("software reset"));
    let mut bus = Bus::started(LBME);
    bus.set(reg::MCR, mcr & !LBME).or(RESET);
    bus.start(0);
    bus.sends(standard(1, &[]));
    assert_eq!(bus.flags(), RIF | RAFIF);
}

/// RM section 33.4.7 of LOM, LBME and LBMI: "Setting this bit is prohibited in
/// communication."
#[test]
fn a_mode_cannot_change_during_a_frame() {
    let mut bus = Bus::started(0);
    bus.queue(standard(1, &[]));
    bus.bits(20);
    let mcr = bus.get(reg::MCR);
    for mode in [LOM, LBME, LBMI] {
        assert!(bus.b.refused(reg::MCR, mcr | mode).contains("during a frame"));
    }
    bus.bits(50);
    bus.or(LOM);
}

/// RM section 33.3.16: "In silent mode, data can be received from the CAN bus
/// and no data is sent to the bus." With nobody to acknowledge it, the frame
/// has an error, and never becomes valid.
#[test]
fn a_silent_controller_does_not_acknowledge() {
    for (mode, flag) in [(0, RIF), (LOM, BEIF)] {
        let mut bus = Bus::started(mode);
        bus.queue(standard(1, &[]));
        bus.bits(60);
        assert_eq!(bus.get(reg::IFR) & (RIF | BEIF), flag);
    }
}

/// RM section 33.4.2: the sync jump width "is the maximum time to shorten or
/// lengthen the resync bit time". The other node's clock is 1.5% off, or 1.9
/// quanta in the 8 bits from one edge that synchronises to the next.
#[test]
fn a_wide_jump_follows_a_node_that_is_off() {
    for (width, received) in [(0, false), (3, true)] {
        let mut bus = Bus::with(Some(507_500)).set_up();
        bus.set(reg::ACBTR, width << 24 | 3 << 16 | 10);
        bus.start(0);
        bus.queue(standard(0x7C1, &[0x0F; 8]));
        bus.bits(140);
        assert_eq!(bus.get(reg::IFR) & RIF != 0, received, "AC_SJW {width}");
    }
}
