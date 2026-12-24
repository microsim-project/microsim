//! Errors, their counters and bus off.

use super::*;

fn koer(bus: &mut Bus) -> u32 {
    bus.get(reg::WECR) >> KOER & 0b111
}

/// RM section 33.4.8 of KOER's codes. A bus held dominant is a stuff error to a
/// receiver, and one nobody else is on gets no acknowledgement.
#[test]
fn koer_has_the_kind_of_the_last_error() {
    let mut bus = Bus::started(0);
    bus.disturb(8);
    bus.bits(30);
    assert_eq!((koer(&mut bus), bus.flags()), (3, BEIF));
    // "The KOER bit remains unchanged when sending and receiving normally."
    bus.sends(standard(1, &[]));
    assert_eq!(koer(&mut bus), 3);
    let mut bus = Bus::alone(0);
    bus.load_primary(&standard(1, &[]), 0);
    bus.or(TPE);
    bus.bits(48);
    assert_eq!(koer(&mut bus), 4);
}

/// CAN 2.0B section 8, rules 1 and 2 of a receiver, which RM section 33.3.12
/// has TECNT and RECNT follow.
#[test]
fn recnt_counts_the_errors_of_a_receiver() {
    let mut bus = Bus::started(0);
    bus.disturb(6);
    bus.bits(40);
    // The other node sees the same, and its flag ends with this one's.
    assert_eq!(bus.get(reg::WECR) >> 16, 1);
    bus.sends(standard(1, &[]));
    assert_eq!(bus.get(reg::WECR) >> 16, 0);
}

/// RM section 33.4.8: the limit is "(EWL+1)*8". Nobody acknowledges, so each
/// attempt counts 8 errors.
#[test]
fn ewarn_and_eif_follow_the_warning_limit() {
    let mut bus = Bus::alone(0);
    bus.set(reg::WECR, 1 << AFWL | 2);
    bus.set(reg::RLSSP, 1 << RETLIM | 7 << REALIM | PRESCALER);
    bus.load_primary(&standard(1, &[]), 0);
    bus.or(TPE);
    bus.bits(200);
    assert_eq!((bus.get(reg::WECR) >> 24, bus.get(reg::IFR) & EWARN), (16, 0));
    assert_eq!(bus.flags(), BEIF);
    bus.or(TPE);
    bus.bits(48);
    assert_eq!((bus.get(reg::WECR) >> 24, bus.get(reg::IFR)), (24, EWARN | BEIF | EIF));
}

/// RM section 33.4.4: "EPIF will be set if EPASS changes and EPIE=1." An error
/// passive transmitter counts no more errors without an acknowledgement (CAN
/// 2.0B section 8, exception 1 of rule 3).
#[test]
fn epass_shows_an_error_passive_node() {
    for (enable, flag) in [(0, 0), (EPIF, EPIF)] {
        let mut bus = Bus::alone(0);
        bus.set(reg::IER, enable);
        bus.load_primary(&standard(1, &[]), 0);
        bus.or(TPE);
        bus.bits(1500);
        assert_eq!(bus.get(reg::WECR) >> 24, 128);
        assert_eq!(bus.get(reg::IFR) & (EWARN | EPASS), EWARN | EPASS);
        assert_eq!(bus.get(reg::IFR) & IFR_BITS, BEIF | EIF | flag);
        assert_eq!(bus.mcr(BUSOFF | RESET), 0);
        // Table 33-5: a software reset resets EPIF, and not EIF.
        bus.or(RESET);
        assert_eq!(bus.get(reg::IFR), EWARN | EPASS | EIF);
    }
}

/// Hold the bus dominant while the controller sends, until it is bus off.
fn bus_off() -> Bus {
    let mut bus = Bus::started(0);
    bus.load_primary(&standard(0, &[0xFF; 8]), 0);
    bus.or(TPE);
    // Past arbitration, where a dominant bit would be another node's.
    bus.bits(40);
    bus.b.mcu.sim.drive(bus.noise, Drive::Low);
    // 8 errors for the first bit, then for the flag's end and each 8 bits.
    bus.bits(300);
    bus.b.mcu.sim.drive(bus.noise, Drive::HighZ);
    bus.bits(30);
    bus
}

/// RM section 33.3.13: "When the number of transmit errors is greater than 255,
/// the CAN node automatically enters the Node Off state", and 33.4.7: "the
/// hardware automatically sets RESET position 1".
#[test]
fn a_node_with_more_than_255_errors_is_bus_off() {
    let mut bus = bus_off();
    assert_eq!(bus.mcr(BUSOFF | RESET | TPE), BUSOFF | RESET);
    assert_eq!(bus.get(reg::WECR) >> 16, 0xFF00);
    assert_eq!(bus.get(reg::IFR), EWARN | EPASS | EIF);
}

/// RM section 33.3.13: "Receiving a sequence of 128 consecutive 11-bit"
/// recessive bits, "the TECNT value remains unchanged and RECNT is used to
/// count the recovery sequence. After recovery [...] TECNT and RECNT are reset
/// to 0."
#[test]
fn a_node_recovers_from_bus_off_after_128_times_11_bits() {
    let mut bus = bus_off();
    bus.flags();
    // BUSOFF as 0, so that the counters stay.
    bus.set(reg::MCR, 0);
    bus.bits(11 * 64 + 5);
    assert_eq!(bus.get(reg::WECR) >> 16, 0xFF40);
    assert_eq!(bus.mcr(BUSOFF | RESET), BUSOFF);
    bus.bits(11 * 64);
    assert_eq!(bus.get(reg::WECR) >> 16, 0);
    assert_eq!((bus.mcr(BUSOFF | RESET), bus.get(reg::IFR)), (0, EIF));
    bus.sends(standard(1, &[]));
    assert_eq!(bus.unload(), standard(1, &[]));
}

/// RM section 33.4.7: BUSOFF "Writing 1 clears the TECNT and RECNT registers",
/// so that the recovery counts anew.
#[test]
fn writing_busoff_clears_the_counters() {
    let mut bus = bus_off();
    bus.set(reg::MCR, RESET | BUSOFF);
    assert_eq!((bus.get(reg::WECR) >> 16, bus.mcr(BUSOFF)), (0, BUSOFF));
    bus.set(reg::MCR, 0);
    bus.bits(11 * 100 + 5);
    bus.set(reg::WECR, 1 << AFWL | EWL_RESET);
    // 96 errors would be the warning limit, but these are none.
    assert_eq!((bus.get(reg::WECR) >> 16, bus.get(reg::IFR) & EWARN), (100, 0));
    bus.flags();
    bus.or(ROM);
    assert_eq!(bus.get(reg::WECR) >> 16, 0);
    bus.bits(11 * 127);
    assert_eq!(bus.mcr(BUSOFF), BUSOFF);
    assert_eq!(bus.get(reg::IFR), 0);
    bus.bits(12);
    // "The BUSOFF bit has changed" (section 33.4.4).
    assert_eq!((bus.mcr(BUSOFF), bus.get(reg::IFR)), (0, EIF));
}

/// RM section 33.4.7: TPE "is reset to a reset value by hardware" with
/// "BUSOFF=1".
#[test]
fn a_node_that_is_bus_off_takes_no_message() {
    let mut bus = bus_off();
    bus.set(reg::MCR, 0);
    bus.or(TPE);
    assert_eq!(bus.mcr(TPE), 0);
}
