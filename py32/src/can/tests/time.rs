//! Time-triggered CAN: RM section 33.3.18.
//!
//! CAN_REFMSG is 0 after a reset, so that identifiers up to 7 are those of
//! reference messages.

use super::*;
use crate::can::time::{
    IMMEDIATE, SINGLE_SHOT, START, STOP, TBE, TBF, TBPTR, TEW, TIME, TT_WTRIG, TTEN, TTYPE,
};

const TTCAN: u32 = reg::RBUF + llc::CYCLE_TIME;
/// The watch trigger as late as it can be.
const LATE: u32 = 0xFFFF << TT_WTRIG;

/// Take part with `mcr`, then start the counter with `ttcr`.
fn timed(mcr: u32, ttcr: u32) -> Bus {
    enable(Bus::started(mcr), ttcr)
}

fn enable(mut bus: Bus, ttcr: u32) -> Bus {
    bus.set(reg::TTTR, LATE).set(reg::TTCR, TTEN | ttcr);
    bus
}

/// Clear TTTBM, which is set after a reset, and start the counter.
fn stamped() -> Bus {
    let mut bus = Bus::started(0);
    let old = bus.get(reg::MCR);
    bus.set(reg::MCR, old & !TTTBM);
    enable(bus, 0)
}

/// Write a message to a slot and fill it.
fn fill(bus: &mut Bus, slot: u32, frame: &Frame) {
    let old = bus.get(reg::TTCR) & !(0x3F << TBPTR) | slot << TBPTR;
    bus.set(reg::TTCR, old);
    bus.load(frame, slot as u8);
    bus.set(reg::TTCR, old | TBF);
}

fn trigger(bus: &mut Bus, kind: u32, slot: u32, time: u32) {
    let old = bus.get(reg::TTCR) & !(0b111 << TTYPE | 0x3F);
    bus.set(reg::TTCR, old | kind << TTYPE | slot);
    bus.set(reg::TTTR, LATE | time);
}

/// The time stamp of the message in CAN_RBUF, which is then released.
fn stamp(bus: &mut Bus) -> u32 {
    let time = bus.get(TTCAN);
    bus.or(RREL);
    time
}

/// Section 33.3.18.3: the counter runs at the bit time, and "if TTEN = 1, there
/// is an additional prescaler T_PRESC". The value at the SOF is the time stamp.
#[test]
fn a_message_has_the_time_of_its_sof() {
    for (prescaler, ticks) in [(0, 160), (1, 80), (2, 40), (3, 20)] {
        let mut bus = timed(0, prescaler << 25);
        bus.bits(160);
        bus.sends(standard(0x11, &[]));
        let time = stamp(&mut bus);
        assert!((ticks..=ticks + 2).contains(&time), "{time} with T_PRESC at {prescaler}");
    }
}

/// Without TTEN no counter runs.
#[test]
fn a_message_without_tten_has_no_time_stamp() {
    let mut bus = Bus::started(0);
    bus.sends(standard(0x11, &[]));
    assert!(bus.b.unreadable(TTCAN).contains("TTEN"));
}

/// Section 33.3.18.2: "when the reference message is successfully received
/// [...] the CAN controller copies the Sync_Mark to the Ref_Mark". V0.7 section
/// 33.3.7: "The cycle time of the reference message is always 0." Section
/// 33.4.9: "REF_ID[2:0] is fixed to 0 and its value is not checked".
#[test]
fn a_reference_message_starts_a_cycle() {
    let (id, extended) = (Id::Standard(0x125), Id::Extended(0x1234_5675));
    // The standard identifier is in REF_ID[10:0].
    for (refmsg, id, refers) in [
        (0x120, id, true),
        (0x128, id, false),
        (1 << 31 | 0x120, id, false),
        (1 << 31 | 0x1234_5670, extended, true),
        (1 << 31 | 0x1234_5678, extended, false),
        (0x670, extended, false),
    ] {
        let mut bus = timed(0, 0);
        bus.set(reg::REFMSG, refmsg);
        bus.bits(20);
        bus.sends(Frame::data(id, &[]));
        bus.sends(standard(0x17, &[]));
        let (first, second) = (stamp(&mut bus), stamp(&mut bus));
        assert_eq!(first == 0, refers, "{refmsg:#x}");
        assert!((168..=172).contains(&(second - first)), "{second}");
    }
}

/// Section 33.4.9.
#[test]
fn the_last_bits_of_ref_id_read_as_0() {
    let mut bus = Bus::untouched();
    bus.set(reg::REFMSG, 1 << 31 | 0x1FFF_FFFF);
    assert_eq!(bus.get(reg::REFMSG), 1 << 31 | 0x1FFF_FFF8);
}

/// Section 33.3.18.2: "or the Time Master successfully sends a reference
/// message".
#[test]
fn a_reference_message_that_is_sent_starts_a_cycle() {
    let mut bus = timed(0, 0);
    bus.set(reg::REFMSG, 0x120);
    fill(&mut bus, 0, &standard(0x121, &[]));
    bus.bits(300);
    trigger(&mut bus, IMMEDIATE, 0, 0);
    bus.bits(100);
    bus.sends(standard(0x17, &[]));
    assert!((98..=101).contains(&stamp(&mut bus)));
}

/// Section 33.4.4: "TTIF is set when CYCLECOUNT value = TT_TRIG set value and
/// TTIE = 1. If TT_TRIG is not updated, TTIF is only set once".
#[test]
fn a_time_trigger_sets_ttif_once() {
    for ttie in [TTIF, 0] {
        let mut bus = timed(0, 0);
        bus.set(reg::IER, ttie).set(reg::REFMSG, 0x120);
        trigger(&mut bus, TIME, 0, 50);
        bus.bits(49);
        assert_eq!(bus.flags(), 0);
        bus.bits(2);
        assert_eq!(bus.b.requests(IRQ), ttie != 0);
        assert_eq!(bus.flags(), ttie);
        // The next cycle passes the time again.
        bus.sends(standard(0x120, &[]));
        assert_eq!(bus.flags() & (TTIF | TEIF), 0);
    }
}

/// Section 33.3.18.4: "If the TT_TRIG value is less than the actual cycle time,
/// then TEIF is set and no other action is taken."
#[test]
fn a_time_that_has_passed_sets_teif() {
    for kind in [TIME, SINGLE_SHOT, START] {
        let mut bus = timed(0, 0);
        fill(&mut bus, 0, &standard(0x11, &[]));
        bus.bits(60);
        trigger(&mut bus, kind, 0, 50);
        bus.bits(100);
        assert_eq!(bus.flags(), TEIF);
        assert_eq!((bus.mcr(TSFF), bus.arrived()), (TSFF, vec![]));
    }
}

/// Section 33.3.18.1: "TBPTR=0 points to the PTB, TBPTR=1 is to the STB SLOT1
/// and so on", and section 33.4.7 of TSFF and TSSTAT with TTEN and TTTBM set.
#[test]
fn tbptr_points_at_one_of_four_slots() {
    let mut bus = timed(0, 0);
    assert_eq!(bus.mcr(TSFF | 3 << TSSTAT), 0);
    for slot in 0..4 {
        fill(&mut bus, slot, &standard(slot as u16 + 0x10, &[]));
        let status = if slot == 3 { 0b11 } else { 0b01 };
        assert_eq!(bus.mcr(TSFF | 3 << TSSTAT), TSFF | status << TSSTAT);
        assert_eq!(bus.get(reg::TBUF), (slot + 0x10) << 18);
    }
    assert!(bus.b.refused(reg::TBUF, 0).contains("filled"));
    // Section 33.4.10: "The SLOT selected by TBPTR is marked as empty", which
    // "has a higher priority than TBF".
    bus.set(reg::TTCR, TTEN | TBE | TBF | 2 << TBPTR);
    assert_eq!(bus.get(reg::TTCR), TTEN | 2 << TBPTR);
    assert_eq!(bus.mcr(TSFF | 3 << TSSTAT), 0b01 << TSSTAT);
    // V0.7 section 33.4.7 and section 33.3.18.1: these are fixed at 0.
    bus.or(TBSEL | TSNEXT | TPE | TSONE | TPA);
    assert_eq!(bus.mcr(TBSEL | TSNEXT | TPE | TSONE | TPA), 0);
    bus.bits(100);
    assert_eq!((bus.flags(), bus.arrived()), (0, vec![]));
}

/// Section 33.3.18.4: "the data in the TBUF SLOT selected by TTPTR is sent
/// immediately. TTIF is not set." Section 33.3.18.1: "the transmission
/// completion flag is TSIF", of the PTB too.
#[test]
fn an_immediate_trigger_sends_a_slot() {
    for slot in [0, 2] {
        let mut bus = timed(0, 0);
        let frame = standard(0x100, &[1, 2]);
        fill(&mut bus, slot, &frame);
        bus.bits(20);
        trigger(&mut bus, IMMEDIATE, slot, 0);
        bus.bits(100);
        assert_eq!((bus.flags(), bus.arrived()), (TSIF, vec![frame]));
        assert_eq!(bus.mcr(TSFF | 3 << TSSTAT), 0);
        // The slot has its message still.
        let ttcr = bus.get(reg::TTCR);
        bus.set(reg::TTCR, ttcr | TBF);
        trigger(&mut bus, IMMEDIATE, slot, 0);
        bus.bits(100);
        assert_eq!(bus.arrived(), [frame]);
    }
}

/// Section 33.4.11: "for send triggers the send SOF time is approximately the
/// TT_TRIG setting + 1".
#[test]
fn a_transmit_trigger_sends_at_its_time() {
    for kind in [SINGLE_SHOT, START] {
        let mut bus = timed(LBME | SACK, 0);
        fill(&mut bus, 1, &standard(0x11, &[]));
        trigger(&mut bus, kind, 1, 150);
        bus.bits(300);
        assert_eq!(bus.flags(), TTIF | TSIF | RIF | RAFIF);
        let time = stamp(&mut bus);
        assert!((150..=151).contains(&time), "{time}");
    }
}

/// Section 33.4.10: "If the pointing TB SLOT is marked empty, TEIF is set when
/// the trigger time is reached."
#[test]
fn a_transmit_trigger_of_an_empty_slot_sets_teif() {
    for (kind, ttif) in [(IMMEDIATE, 0), (SINGLE_SHOT, TTIF), (START, TTIF), (STOP, TTIF)] {
        let mut bus = timed(0, 0);
        fill(&mut bus, 1, &standard(0x11, &[]));
        trigger(&mut bus, kind, 2, 20);
        bus.bits(100);
        assert_eq!((bus.flags(), bus.arrived()), (TEIF | ttif, vec![]));
    }
}

/// Section 33.3.18.4: "If the data does not start to be sent within the
/// specified send enable time window, the frame is discarded. The corresponding
/// transmit BUF SLOT is marked empty and the AIF is set." Section 33.4.10: "a
/// window of TEW+1 cycle time can be set".
#[test]
fn a_single_shot_starts_within_its_window() {
    // The bus is busy from the bit 20 to 27, and idle after 11 more.
    for (tew, sent) in [(9, false), (15, true)] {
        let mut bus = timed(0, tew << TEW);
        fill(&mut bus, 1, &standard(0x11, &[]));
        trigger(&mut bus, SINGLE_SHOT, 1, 32);
        bus.bits(20);
        bus.disturb(7);
        bus.bits(16);
        let flags = if sent { TTIF } else { TTIF | AIF };
        assert_eq!(bus.flags() & (TTIF | AIF), flags, "TEW {tew}");
        bus.bits(100);
        assert_eq!(bus.arrived().len(), usize::from(sent));
        assert_eq!(bus.mcr(TSFF), 0);
    }
}

/// The same trigger's name: the message is not sent again. "The data in the
/// corresponding transmit BUF is not rewritten as it can be sent again by
/// setting" TBF.
#[test]
fn a_single_shot_is_sent_once() {
    let mut bus = enable(Bus::alone(0), 0);
    fill(&mut bus, 1, &standard(0x11, &[]));
    trigger(&mut bus, SINGLE_SHOT, 1, 20);
    bus.bits(200);
    assert_eq!(bus.flags(), TTIF | AIF | BEIF);
    // One error without an acknowledgement.
    assert_eq!(bus.get(reg::WECR) >> 24, 8);
    assert_eq!(bus.mcr(TSFF), 0);
    let ttcr = bus.get(reg::TTCR);
    bus.set(reg::TTCR, ttcr | TBF);
    assert_eq!(bus.mcr(TSFF), TSFF);
}

/// Section 33.3.18.4: "The send stop trigger is used to stop a send that has
/// been started by the send start trigger. If a transmission is stopped, the
/// transmission frame is discarded, AIF is set and the selected TBUF SLOT is
/// marked empty".
#[test]
fn a_stop_trigger_ends_the_attempts_of_a_start_trigger() {
    let mut bus = enable(Bus::alone(0), 0);
    fill(&mut bus, 1, &standard(0x11, &[]));
    trigger(&mut bus, START, 1, 20);
    bus.bits(200);
    assert_eq!(bus.flags(), TTIF | BEIF);
    let errors = bus.get(reg::WECR) >> 24;
    assert!(errors > 8, "it is sent again");
    trigger(&mut bus, STOP, 1, 250);
    bus.bits(140);
    assert_eq!(bus.flags() & (TTIF | AIF), TTIF | AIF);
    assert_eq!(bus.mcr(TSFF), 0);
    let errors = bus.get(reg::WECR) >> 24;
    bus.bits(200);
    assert_eq!(bus.get(reg::WECR) >> 24, errors);
}

/// The same: "If the TT_TRIG value is less than the actual cycle time then TEIF
/// is set and" the stop is executed (V0.7 section 33.3.17.4). A message that
/// waits for the bus is dropped at once.
#[test]
fn a_stop_trigger_in_the_past_stops_too() {
    let mut bus = timed(0, 0);
    fill(&mut bus, 1, &standard(0x11, &[]));
    bus.queue(standard(0, &[0; 8]));
    bus.bits(20);
    trigger(&mut bus, START, 1, 30);
    bus.bits(20);
    trigger(&mut bus, STOP, 1, 30);
    assert_eq!(bus.flags(), TTIF | TEIF | AIF);
    bus.bits(200);
    assert_eq!((bus.mcr(TSFF), bus.arrived()), (0, vec![]));
}

/// Section 33.4.10: "TBE = 1 if there is data being sent in the selected SLOT,
/// then TBE is reset to 0 when sending is complete".
#[test]
fn tbe_waits_for_a_message_that_is_being_sent() {
    let mut bus = timed(0, 1 << TBPTR);
    fill(&mut bus, 1, &standard(0x11, &[]));
    trigger(&mut bus, IMMEDIATE, 1, 0);
    bus.bits(10);
    let ttcr = bus.get(reg::TTCR);
    bus.set(reg::TTCR, ttcr | TBE);
    assert_eq!((bus.get(reg::TTCR) & TBE, bus.mcr(TSFF)), (TBE, TSFF));
    bus.bits(100);
    assert_eq!((bus.get(reg::TTCR) & TBE, bus.mcr(TSFF)), (0, 0));
    assert_eq!((bus.flags(), bus.arrived().len()), (TSIF, 1));
}

/// Section 33.3.18.5: "If cycle count is equal to TT_WTRIG, WTIF is set. Write
/// 0 via WTIE to turn off the watchdog trigger." A reference message starts the
/// cycle anew.
#[test]
fn the_watch_trigger_waits_for_a_reference_message() {
    for (wtie, id, flag) in [(WTIF, 0x120, 0), (WTIF, 0x130, WTIF), (0, 0x130, 0)] {
        let mut bus = Bus::started(0);
        bus.set(reg::IER, wtie).set(reg::REFMSG, 0x120);
        bus.set(reg::TTTR, 200 << TT_WTRIG).set(reg::TTCR, TTEN);
        bus.bits(20);
        bus.sends(standard(id, &[]));
        bus.bits(20);
        assert_eq!(bus.flags() & WTIF, flag, "{wtie:#x} {id:#x}");
    }
}

/// The same: "If TT_WTRIG is smaller than the actual cycle time, then TEIF is
/// set."
#[test]
fn a_watch_time_that_has_passed_sets_teif() {
    let mut bus = timed(0, TIME << TTYPE);
    bus.bits(60);
    bus.set(reg::TTTR, 50 << TT_WTRIG | 1000);
    assert_eq!(bus.flags(), TEIF);
}

/// Section 33.3.18.1: "When TTTBM=0, a combination of event driven
/// communication and receive timestamp functions are used."
#[test]
fn the_buffers_work_as_ever_without_tttbm() {
    let mut bus = stamped();
    bus.load_primary(&standard(0x11, &[]), 0);
    bus.or(TPE);
    bus.bits(100);
    assert_eq!((bus.flags(), bus.arrived().len()), (TPIF, 1));
    bus.fill(&standard(0x12, &[]), 0);
    bus.or(TSALL);
    bus.bits(100);
    assert_eq!((bus.flags(), bus.arrived().len()), (TSIF, 1));
    bus.sends(standard(0x13, &[]));
    assert!((200..=205).contains(&stamp(&mut bus)));
    // The slots are for triggers with TTTBM set.
    let ttcr = bus.get(reg::TTCR);
    assert!(bus.b.refused(reg::TTCR, ttcr | TBF).contains("TTTBM"));
    assert!(bus.b.refused(reg::TTTR, LATE).contains("TTTBM"));
}

/// Section 33.4.10: "T_PRESC can only be modified when TTEN=0", TBPTR and TTPTR
/// above 3 are "invalid", and TTYPE above 4 is "reserved".
#[test]
fn ttcr_refuses_what_the_manual_does() {
    for (value, what) in [
        (TTEN | 1 << 25, "T_PRESC"),
        (TTEN | 4 << TBPTR, "TBPTR"),
        (TTEN | 4, "TTPTR"),
        (TTEN | 5 << TTYPE, "TTYPE"),
        (TTEN | TBF, "not written"),
    ] {
        let mut bus = timed(0, 0);
        let fault = bus.b.refused(reg::TTCR, value);
        assert!(fault.contains(what), "{value:#x}: {fault}");
    }
    let mut bus = Bus::new();
    assert!(bus.b.refused(reg::TTCR, TTEN).contains("RESET"));
}

/// Leaving the mode with a filled slot is not described.
#[test]
fn a_change_of_tten_or_tttbm_with_a_filled_slot_is_a_fault() {
    let mut bus = timed(0, 0);
    fill(&mut bus, 1, &standard(0x11, &[]));
    let mcr = bus.get(reg::MCR);
    assert!(bus.b.refused(reg::TTCR, 0).contains("TTEN"));
    assert!(bus.b.refused(reg::MCR, mcr & !TTTBM).contains("TTTBM"));
}

/// Section 33.4.7: a controller in listen-only mode does not send.
#[test]
fn a_transmit_trigger_with_lom_is_a_fault() {
    let mut bus = timed(LOM, 0);
    fill(&mut bus, 0, &standard(0x11, &[]));
    assert!(bus.b.refused(reg::TTTR, LATE).contains("LOM"));
}

/// Table 33-5: TTEN and the slots are reset, and the times and pointers not.
#[test]
fn a_software_reset_stops_the_counter() {
    let mut bus = timed(0, 0);
    bus.set(reg::REFMSG, 0x120);
    fill(&mut bus, 1, &standard(0x11, &[]));
    trigger(&mut bus, TIME, 2, 50);
    let ttcr = bus.get(reg::TTCR);
    bus.or(RESET);
    assert_eq!(bus.get(reg::TTCR), ttcr & !TTEN);
    assert_eq!(bus.get(reg::TTTR), LATE | 50);
    assert_eq!(bus.get(reg::REFMSG), 0x120);
    assert_eq!(bus.mcr(TSFF | 3 << TSSTAT), 0);
    bus.start(0);
    bus.bits(100);
    assert_eq!(bus.flags(), 0);
}
