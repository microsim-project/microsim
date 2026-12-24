//! The transmit buffers.

use super::*;

const LONG: [u8; 8] = [1, 2, 3, 4, 5, 6, 7, 8];

/// RM section 33.3.8, and 33.3.7 of the layout of the message.
#[test]
fn the_ptb_sends_each_kind_of_frame() {
    let frames = [
        standard(0x7A5, &LONG),
        standard(0x123, &[0xAA]),
        standard(0, &[]),
        Frame::data(Id::Extended(0x1234_5678), &[9, 8, 7, 6, 5]),
        Frame::remote(Id::Standard(0x456), 4),
        Frame::with_code(Id::Extended(1), 15, &LONG),
    ];
    let mut bus = Bus::started(0);
    for frame in frames {
        bus.load_primary(&frame, 0x5A);
        bus.or(TPE);
        assert_eq!(bus.mcr(TPE), TPE);
        bus.bits(20);
        // "Status code of the currently transmitting frame", and its handle.
        assert_eq!(bus.get(reg::TSR) & 0xFFFF, 0x015A);
        bus.bits(150);
        assert_eq!(bus.mcr(TPE), 0);
        assert_eq!(bus.get(reg::TSR), 0x035A_0000);
        assert_eq!(bus.flags(), TPIF);
        assert_eq!(bus.arrived(), [frame]);
    }
}

/// RM section 33.4.7: "Software cannot clear this bit by writing a 0."
#[test]
fn tpe_stays_set_until_the_message_is_sent() {
    let mut bus = Bus::started(0);
    bus.load_primary(&standard(1, &[]), 0);
    bus.or(TPE).set(reg::MCR, 0);
    assert_eq!(bus.mcr(TPE), TPE);
    bus.bits(60);
    assert_eq!((bus.mcr(TPE), bus.arrived().len()), (0, 1));
}

/// RM section 33.3.8: "the TPE is locked during PTB transmission".
#[test]
fn the_ptb_cannot_be_written_while_it_is_sent() {
    let mut bus = Bus::started(0);
    bus.load_primary(&standard(1, &[]), 0);
    bus.or(TPE);
    assert!(bus.b.refused(reg::TBUF, 0).contains("TPE set"));
}

#[test]
fn a_message_that_was_not_written_whole_cannot_be_sent() {
    let mut bus = Bus::started(0);
    let mcr = bus.get(reg::MCR);
    assert!(bus.b.refused(reg::MCR, mcr | TPE).contains("not written whole"));
    bus.set(reg::TBUF, 0).set(reg::TBUF + llc::FORMAT, 5).set(reg::TBUF + llc::DATA, 0);
    assert!(bus.b.refused(reg::MCR, mcr | TPE).contains("not written whole"));
    bus.set(reg::TBUF + llc::FORMAT, buffers::FDF);
    assert!(bus.b.refused(reg::MCR, mcr | TPE).contains("CAN FD"));
    bus.set(reg::TBUF + llc::FORMAT, 4).set(reg::MCR, mcr | TPE);
    // HANDLE was not written.
    assert!(bus.b.unreadable(reg::TSR).contains("HANDLE"));
}

/// RM section 33.4.7: TSNEXT says that "the current STB SLOT has been filled".
#[test]
fn a_slot_that_was_not_written_cannot_be_filled() {
    let mut bus = Bus::started(0);
    bus.fill(&standard(1, &[]), 0);
    let mcr = bus.get(reg::MCR);
    assert!(bus.b.refused(reg::MCR, mcr | TSNEXT).contains("not written whole"));
}

/// RM section 33.4.7: TSSTAT's codes for up to half full, more than that and
/// full, TSFF, and "TSNEXT remains at 1 until an STB SLOT is released".
#[test]
fn the_stb_tells_how_full_it_is() {
    let mut bus = Bus::started(0);
    let state = TSNEXT | TSFF | 3 << TSSTAT;
    assert_eq!(bus.mcr(state), 0);
    for (n, bits) in [(1, 1 << TSSTAT), (2, 2 << TSSTAT), (3, state)] {
        bus.fill(&standard(n, &[]), 0);
        assert_eq!(bus.mcr(state), bits);
    }
    assert!(bus.b.refused(reg::TBUF, 0).contains("full"));
    bus.or(TSONE);
    bus.bits(60);
    assert_eq!(bus.mcr(state), 2 << TSSTAT);
}

/// RM section 33.3.4: "In FIFO mode, the first data written is sent first, in
/// priority mode, the data with the lowest ID is sent first."
#[test]
fn tsall_sends_the_stb_in_order_or_by_priority() {
    let frames = [
        Frame::data(Id::Extended(0x100 << 18), &[1]),
        standard(0x200, &[2]),
        standard(0x100, &[3]),
    ];
    for (mode, order) in [(0, [0, 1, 2]), (TSMODE, [2, 0, 1])] {
        let mut bus = Bus::started(mode);
        for (n, frame) in (0..).zip(&frames) {
            bus.fill(frame, n);
        }
        bus.or(TSALL);
        bus.bits(130);
        // "TSIF for TSALL transmission completion, when all STB SLOT data to be
        // set are sent" (section 33.3.8).
        assert_eq!((bus.flags(), bus.mcr(TSALL)), (0, TSALL));
        bus.bits(130);
        assert_eq!((bus.flags(), bus.mcr(TSALL | 3 << TSSTAT)), (TSIF, 0));
        assert_eq!(bus.arrived(), order.map(|n| frames[n]));
    }
}

/// RM section 33.4.7: TSONE sends "one frame of STB data".
#[test]
fn tsone_sends_one_message() {
    let mut bus = Bus::started(0);
    bus.fill(&standard(1, &[]), 0);
    bus.fill(&standard(2, &[]), 0);
    bus.or(TSONE);
    bus.bits(150);
    assert_eq!((bus.flags(), bus.mcr(TSONE | 3 << TSSTAT)), (TSIF, 1 << TSSTAT));
    assert_eq!(bus.arrived(), [standard(1, &[])]);
}

/// RM section 33.3.4: "PTB sends can defer STB sends, but STBs that have
/// already won arbitration and started sending cannot be deferred".
#[test]
fn the_ptb_goes_before_what_the_stb_has_not_started() {
    let mut bus = Bus::started(0);
    bus.fill(&standard(1, &[]), 0);
    bus.fill(&standard(2, &[]), 0);
    bus.load_primary(&standard(0x700, &[]), 0);
    bus.or(TSALL);
    bus.bits(20);
    bus.or(TPE);
    bus.bits(200);
    assert_eq!(bus.arrived(), [1, 0x700, 2].map(|id| standard(id, &[])));
}

/// RM section 33.4.7: "The TSMODE bit can only be set when the STB is empty."
#[test]
fn tsmode_cannot_change_with_a_message_in_the_stb() {
    let mut bus = Bus::started(0);
    bus.fill(&standard(1, &[]), 0);
    let mcr = bus.get(reg::MCR);
    assert!(bus.b.refused(reg::MCR, mcr | TSMODE).contains("TSMODE"));
}

/// RM section 33.3.10. The message waits for another node's to end.
#[test]
fn a_message_that_has_not_started_can_be_cancelled() {
    let mut bus = Bus::started(0);
    bus.load_primary(&standard(1, &[]), 7);
    bus.queue(standard(2, &LONG));
    bus.bits(20);
    bus.or(TPE).or(TPA);
    assert_eq!(bus.mcr(TPE | TPA), 0);
    // "TSTAT_H" as Puya's HAL has it: aborted.
    assert_eq!(bus.get(reg::TSR), 0x0407_0000);
    assert_eq!(bus.flags(), AIF);
    bus.bits(300);
    assert_eq!(bus.arrived(), []);
}

/// RM section 33.3.10: "data is successfully sent and ACK is received, the
/// corresponding flag and status are set normally. The data send is not
/// cancelled."
#[test]
fn a_message_that_is_being_sent_is_not_cancelled() {
    let mut bus = Bus::started(0);
    bus.load_primary(&standard(1, &[]), 0);
    bus.or(TPE);
    bus.bits(20);
    bus.or(TPA);
    assert_eq!(bus.mcr(TPE | TPA), TPE | TPA);
    bus.bits(60);
    assert_eq!((bus.mcr(TPE | TPA), bus.flags()), (0, TPIF));
    assert_eq!(bus.arrived().len(), 1);
}

/// RM section 33.3.10: "The node fails arbitration, the data transmission is
/// cancelled."
#[test]
fn a_cancelled_message_that_loses_arbitration_is_not_sent_again() {
    let mut bus = Bus::started(0);
    bus.load_primary(&standard(0x7FF, &[]), 0);
    // Both wait for the same frame to end.
    bus.queue(standard(1, &LONG));
    bus.queue(standard(2, &LONG));
    bus.bits(20);
    bus.or(TPE);
    bus.bits(115);
    assert_eq!(bus.mcr(TPE | TPA), TPE);
    assert_eq!(bus.flags() & ALIF, ALIF);
    bus.or(TPA);
    bus.bits(300);
    assert_eq!((bus.mcr(TPE), bus.arrived()), (0, vec![]));
}

/// RM section 33.3.10: "Data sent successfully but ACK not received, data send
/// cancelled and error counter increased."
#[test]
fn a_cancelled_message_without_an_acknowledgement_is_not_sent_again() {
    let mut bus = Bus::alone(0);
    bus.load_primary(&standard(0, &[]), 0);
    bus.or(TPE);
    bus.bits(3);
    bus.or(TPA);
    bus.bits(60);
    assert_eq!(bus.mcr(TPE | TPA), 0);
    assert_eq!(bus.flags(), AIF | BEIF);
}

/// RM section 33.3.10: "TSA releases one STB SLOT or all STB SLOTs depending on
/// whether the transmission is enabled by TSONE or TSALL".
#[test]
fn tsa_cancels_one_message_or_all() {
    for (request, left) in [(TSONE, 2), (TSALL, 0)] {
        let mut bus = Bus::started(0);
        for n in 1..4 {
            bus.fill(&standard(n, &[]), 0);
        }
        bus.queue(standard(0, &LONG));
        bus.bits(20);
        bus.or(request).or(TSA);
        assert_eq!(bus.mcr(TSONE | TSALL | TSA | 3 << TSSTAT), left << TSSTAT);
        assert_eq!(bus.flags(), AIF);
    }
}

/// RM section 33.3.10: "TSALL=1 set to send data, STB SLOT data being sent is
/// sent normally, STB SLOT that has not started sending is cancelled."
#[test]
fn tsa_lets_the_message_that_is_being_sent_end() {
    for (mode, first) in [(0, 3), (TSMODE, 1)] {
        let mut bus = Bus::started(mode);
        for id in [3, 1, 2] {
            bus.fill(&standard(id, &[]), 0);
        }
        bus.or(TSALL);
        bus.bits(20);
        bus.or(TSA);
        assert_eq!(bus.mcr(3 << TSSTAT), 1 << TSSTAT);
        // One that comes after TSA waits to be asked for again.
        // TSA is not written back, as it would cancel this one too.
        bus.set(reg::MCR, mode | TBSEL);
        bus.load(&standard(4, &[]), 0);
        bus.set(reg::MCR, mode | TBSEL | TSNEXT);
        bus.bits(200);
        assert_eq!(bus.mcr(TSALL | TSA | 3 << TSSTAT), 1 << TSSTAT);
        assert_eq!(bus.flags(), TSIF | AIF);
        assert_eq!(bus.arrived(), [standard(first, &[])]);
        bus.or(TSONE);
        bus.bits(60);
        assert_eq!(bus.arrived(), [standard(4, &[])]);
    }
}

/// RM section 33.4.7: "LOM=1 & LBME=0 forbids transmission", and TPE "is reset
/// to a reset value by hardware".
#[test]
fn a_silent_controller_does_not_send() {
    let mut bus = Bus::started(LOM);
    bus.load_primary(&standard(1, &[]), 0);
    bus.or(TPE);
    assert_eq!(bus.mcr(TPE), 0);
    bus.bits(60);
    assert_eq!(bus.arrived(), []);
}

/// RM section 33.4.7: "STBY cannot be set to 1 if TPE=1, TSONE=1 or TSALL=1."
#[test]
fn stby_cannot_be_set_while_a_message_is_to_be_sent() {
    let mut bus = Bus::started(0);
    bus.load_primary(&standard(1, &[]), 0);
    bus.or(TPE).or(STBY);
    assert_eq!(bus.mcr(STBY), 0);
    bus.bits(60);
    bus.or(STBY);
    assert_eq!(bus.mcr(STBY), STBY);
}

/// RM section 33.3.14: "The first ID data bit ALC is 0", and "if a standard
/// format remote frame and an extended frame arbitrate and the extended frame
/// fails at the IDE bit, then ALC = 12".
#[test]
fn alc_has_the_bit_at_which_arbitration_was_lost() {
    for (own, other, position) in [
        (standard(0x400, &[]), standard(0x3FF, &[]), 0),
        (standard(0x001, &[]), standard(0x000, &[]), 10),
        (Frame::data(Id::Extended(1 << 18), &[]), Frame::remote(Id::Standard(1), 0), 12),
    ] {
        let mut bus = Bus::started(0);
        bus.load_primary(&own, 3);
        bus.queue(standard(0, &[]));
        bus.queue(other);
        bus.bits(20);
        bus.or(TPE);
        bus.bits(60);
        assert_eq!(bus.get(reg::WECR) >> ALC & 0x1F, position);
        assert_eq!(bus.get(reg::TSR), 0x0203);
        bus.bits(200);
        assert_eq!(bus.arrived(), [own]);
        assert_eq!(bus.flags(), TPIF | ALIF | RIF | RAFIF);
    }
}

/// RM section 33.4.3: REALIM "001: 2 attempts" by the table's rule.
#[test]
fn realim_limits_the_attempts_after_a_lost_arbitration() {
    for (limit, sent) in [(0, 0), (1, 0), (2, 1), (7, 1)] {
        let mut bus = Bus::new();
        bus.set(reg::RLSSP, 7 << RETLIM | limit << REALIM | PRESCALER);
        bus.start(0);
        bus.load_primary(&standard(0x7FF, &[]), 0);
        for n in 0..3 {
            bus.queue(standard(n, &[]));
        }
        bus.bits(20);
        bus.or(TPE);
        bus.bits(300);
        assert_eq!((bus.arrived().len(), bus.mcr(TPE)), (sent, 0), "REALIM {limit}");
        assert_eq!(bus.flags() & TPIF != 0, sent == 1);
    }
}

/// RM section 33.4.3: RETLIM "000: 1 attempt (no retransmission)". Each attempt
/// without an acknowledgement counts 8 errors (CAN 2.0B section 8, rule 3).
#[test]
fn retlim_limits_the_attempts_after_an_error() {
    for (limit, errors) in [(0, 8), (2, 24), (6, 56)] {
        let mut bus = Bus::alone(0);
        bus.set(reg::RLSSP, limit << RETLIM | 7 << REALIM | PRESCALER);
        bus.load_primary(&standard(0, &[]), 1);
        bus.or(TPE);
        bus.bits(700);
        assert_eq!(bus.get(reg::WECR) >> 24, errors, "RETLIM {limit}");
        // "TSTAT_H" as Puya's HAL has it: disturbed.
        assert_eq!((bus.mcr(TPE), bus.get(reg::TSR)), (0, 0x0501_0000));
        assert_eq!(bus.flags(), BEIF);
    }
}
