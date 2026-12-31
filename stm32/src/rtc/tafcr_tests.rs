//! Tests of the tamper input and the outputs of the STM32F4's RTC on PC13, with
//! the bench of its tests: the LSE as RTCCLK, and a driver outside on PC13.

use f3_reg as reg;
use microsim_core::sim::net::Level;
use microsim_core::{Fault, FindingKind};

use super::f4_tests::*;
use super::testing::{FAST, dr, tr};
use super::*;

/// RTC_ISR's TAMP1F. RM0383 rev 4 section 17.6.4.
const ISR_TAMP1F: u32 = 1 << 13;
/// RTC_TAFCR with TAMPFREQ at a sample every 256 edges, and TAMPFLT at two in
/// a row; and its TAMPPUDIS. RM0383 rev 4 section 17.6.17.
const TWICE: u32 = 0b01 << 11 | 7 << 8;
const PUDIS: u32 = 1 << 15;
/// RTC_CR's OSEL for alarm A. RM0383 rev 4 section 17.6.3.
const ALARM_A: u32 = 0b01 << 21;

/// The chip a few cycles on, for the RTC to follow a pin.
fn settle(b: &mut Bench) -> &mut Bench {
    b.at(b.mcu.cycles() + 4)
}

fn level(b: &Bench) -> Level {
    b.mcu.nets().level(b.mcu.pad("PC13").unwrap())
}

/// A rising edge of RTC_TAMP1 sets TAMP1F at once, without RTCCLK, and clears
/// the backup registers. They take no writes until firmware clears TAMP1F.
///
/// RM0383 rev 4 sections 17.3.13, "A tamper detection event resets all backup
/// registers (RTC_BKPxR)", and 17.6.20, "as long as TAMPxF=1". RTC_TAFCR needs
/// no keys (section 17.3.5).
#[test]
fn a_rising_edge_of_rtc_tamp1_clears_the_backup_registers() {
    let mut b = unclocked();
    let pc13 = b.pc13(Drive::Low);
    settle(&mut b).set(reg::BKP0R, 1).set(0x9C, 2).set(reg::TAFCR, TAMP1E);
    assert_eq!((b.read(reg::TAFCR), b.isr(ISR_TAMP1F)), (Ok(TAMP1E), 0));
    b.mcu.drive(pc13, Drive::High);
    settle(&mut b);
    assert_eq!(b.isr(ISR_TAMP1F), ISR_TAMP1F);
    b.set(reg::BKP0R, 3);
    assert_eq!((b.read(reg::BKP0R), b.read(0x9C)), (Ok(0), Ok(0)));
    b.set(reg::ISR, !ISR_TAMP1F);
    b.set(reg::BKP0R, 3);
    assert_eq!((b.isr(ISR_TAMP1F), b.read(reg::BKP0R)), (0, Ok(3)));
}

/// With TAMP1TRG, a falling edge is the event, and a rising one is not.
///
/// RM0383 rev 4 section 17.6.17: "1: TAMPER1 falling edge triggers a tamper
/// detection event".
#[test]
fn tamp1trg_selects_the_falling_edge() {
    let mut b = unclocked();
    let pc13 = b.pc13(Drive::High);
    settle(&mut b).set(reg::TAFCR, TAMP1TRG | TAMP1E);
    assert_eq!(b.isr(ISR_TAMP1F), 0);
    b.mcu.drive(pc13, Drive::Low);
    settle(&mut b);
    assert_eq!(b.isr(ISR_TAMP1F), ISR_TAMP1F);
    b.set(reg::ISR, !ISR_TAMP1F);
    b.mcu.drive(pc13, Drive::High);
    settle(&mut b);
    assert_eq!(b.isr(ISR_TAMP1F), 0);
}

/// Enabling the input at its active level is no event, of either level. The
/// next edge to that level is.
///
/// RM0383 rev 4 section 17.3.13 has it otherwise: "a tamper event is detected
/// as soon as TAMPERx is enabled, even if there was no rising edge on TAMPERx
/// after TAMPxE was set." An STM32F411RET6 sets no TAMP1F.
#[test]
fn enabling_rtc_tamp1_at_its_active_level_is_no_event() {
    for (active, idle, trg) in [(Drive::High, Drive::Low, 0), (Drive::Low, Drive::High, TAMP1TRG)] {
        let mut b = unclocked();
        let pc13 = b.pc13(active);
        settle(&mut b).set(reg::TAFCR, trg).set(reg::TAFCR, trg | TAMP1E);
        settle(&mut b);
        assert_eq!(b.isr(ISR_TAMP1F), 0, "{active:?}");
        b.mcu.drive(pc13, idle);
        settle(&mut b);
        b.mcu.drive(pc13, active);
        settle(&mut b);
        assert_eq!(b.isr(ISR_TAMP1F), ISR_TAMP1F, "{active:?}");
    }
}

/// Disabling the input while its pin is high, set up for a falling edge, is a
/// false tamper event and a finding. For a rising edge it is neither, and nor
/// is it with the pin low.
///
/// ES0287 rev 6 section 2.8.1.
#[test]
fn disabling_a_falling_edge_input_while_high_is_a_false_event() {
    let erratum = F4.tafcr.unwrap().disable_erratum.unwrap();
    for (trg, last, flag, errata) in [
        (TAMP1TRG, Drive::High, ISR_TAMP1F, vec![erratum]),
        (TAMP1TRG, Drive::Low, 0, vec![]),
        (0, Drive::High, 0, vec![]),
    ] {
        let mut b = unclocked();
        b.mcu.sim.allow(FindingKind::Erratum);
        let pc13 = b.pc13(Drive::High);
        settle(&mut b).set(reg::TAFCR, trg | TAMP1E);
        b.mcu.drive(pc13, last);
        settle(&mut b).set(reg::ISR, !ISR_TAMP1F);
        b.set(reg::BKP0R, 1).set(reg::TAFCR, trg);
        assert_eq!((b.isr(ISR_TAMP1F), b.errata()), (flag, errata));
        assert_eq!(b.read(reg::BKP0R), Ok(u32::from(flag == 0)));
    }
}

/// With TAMPFLT, two samples in a row at the active level, low with TAMP1TRG
/// clear, set TAMP1F three ck_apre later. A pin at the other level does not.
///
/// RM0383 rev 4 section 17.3.13: "A tamper detection event is generated when
/// either 2, 4, or 8 (depending on TAMPFLT) consecutive samples are observed at
/// the level designated by the TAMPxTRG bits". The manual gives no latency.
/// The model has that of RM0316 rev 10 section 27.3.14, which an STM32F411RET6
/// agrees with: with ck_apre at 256 Hz the flag came 9.2 ms after the second
/// sample. The first sample is 30 edges after the write, as on a revision B
/// STM32G071.
#[test]
fn filtering_takes_two_samples_at_the_active_level() {
    let mut b = bench();
    b.pc13(Drive::Low);
    b.start(FAST, 0, DR_RESET);
    b.at_edge(20).set(reg::TAFCR, TWICE | PUDIS | TAMP1E);
    b.at(b.edge(20 + 30 + 256 + 3) - 1);
    assert_eq!(b.isr(ISR_TAMP1F), 0);
    b.at_edge(20 + 30 + 256 + 3);
    assert_eq!(b.isr(ISR_TAMP1F), ISR_TAMP1F);

    let mut b = bench();
    b.pc13(Drive::High);
    b.at_edge(20).set(reg::TAFCR, TWICE | PUDIS | TAMP1E).at_edge(2000);
    assert_eq!(b.isr(ISR_TAMP1F), 0);
}

/// Before each sample the RTC pulls the pin up, for TAMPPRCH's edges, unless
/// TAMPPUDIS is set. An open pin then reads high, and is no event for an
/// active level of low. A system reset does not end that.
///
/// RM0383 rev 4 sections 17.3.13 and 17.6.17: "0x3: 8 RTCCLK cycles".
#[test]
fn the_precharge_pulls_an_open_pin_up_before_each_sample() {
    let mut b = bench();
    b.at_edge(20).set(reg::TAFCR, TWICE | 0b11 << 13 | TAMP1E);
    let sample = 20 + 30;
    b.at(b.edge(sample - 8) - 1);
    assert_eq!(level(&b), Level::Floating);
    b.at(b.edge(sample - 8) + 2);
    assert_eq!(level(&b), Level::High);
    b.at(b.edge(sample) + 2);
    assert_eq!(level(&b), Level::Floating);
    b.at(b.edge(sample + 256 - 4));
    b.mcu.reset(Reset::External).unwrap();
    b.at(b.edge(sample + 256 - 2));
    assert_eq!(level(&b), Level::High, "after a system reset");
    b.at_edge(2000);
    assert_eq!(b.isr(ISR_TAMP1F), 0);
}

/// With TAMPTS, a tamper event takes a timestamp, also with TSE clear, and sets
/// TAMP1F together with TSF, or with TSOVF while TSF is set.
///
/// RM0383 rev 4 sections 17.3.13, "The tamper flag register (TAMP1F) is set at
/// the same time that TSF or TSOVF is set", and 17.6.17.
#[test]
fn tampts_sets_tsf_together_with_tamp1f() {
    let mut b = bench();
    let pc13 = b.pc13(Drive::Low);
    let from = b.start(FAST, tr(1, 2, 3), dr(0x24, 3, 0x12, 0x25));
    b.set(reg::TAFCR, TAFCR_TAMPTS | TAMP1E);
    b.at(b.edge(from) + 10);
    b.mcu.drive(pc13, Drive::High);
    let all = ISR_TSF | ISR_TSOVF | ISR_TAMP1F;
    b.at(b.edge(from + 3) - 1);
    assert_eq!(b.isr(all), 0);
    b.at_edge(from + 3);
    assert_eq!(b.isr(all), ISR_TSF | ISR_TAMP1F);
    assert_eq!(b.read(reg::TSTR), Ok(tr(1, 2, 3)));
    b.set(reg::ISR, !(ISR_TAMP1F | INIT));
    b.mcu.drive(pc13, Drive::Low);
    settle(&mut b);
    b.mcu.drive(pc13, Drive::High);
    b.at_edge(b.next_edge() + 4);
    assert_eq!(b.isr(all), all);
}

/// TAMP1F with TAMPIE requests TAMP_STAMP through EXTI line 21.
///
/// RM0383 rev 4 section 17.5 and table 37.
#[test]
fn tampie_requests_tamp_stamp_through_exti_line_21() {
    for (tampie, requested) in [(0, false), (TAMPIE, true)] {
        let mut b = unclocked();
        let pc13 = b.pc13(Drive::Low);
        settle(&mut b).route(TAMP_STAMP_LINE).set(reg::TAFCR, tampie | TAMP1E);
        assert!(!b.requests(TAMP_STAMP));
        b.mcu.drive(pc13, Drive::High);
        settle(&mut b);
        assert_eq!((b.isr(ISR_TAMP1F), b.requests(TAMP_STAMP)), (ISR_TAMP1F, requested));
    }
}

/// A system reset keeps RTC_TAFCR and TAMP1F, and a backup domain reset clears
/// them.
///
/// RM0383 rev 4 sections 17.6.4 and 17.6.17: "System reset: not affected".
#[test]
fn a_system_reset_keeps_the_tamper_input() {
    let mut b = unclocked();
    let pc13 = b.pc13(Drive::Low);
    settle(&mut b).set(reg::TAFCR, TAMP1E);
    b.mcu.reset(Reset::External).unwrap();
    b.mcu.drive(pc13, Drive::High);
    settle(&mut b).enable();
    assert_eq!((b.read(reg::TAFCR), b.isr(ISR_TAMP1F)), (Ok(TAMP1E), ISR_TAMP1F));
    b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    assert_eq!((b.read(reg::TAFCR), b.isr(ISR_TAMP1F)), (Ok(0), 0));
}

/// RTC_ALARM drives PC13 with the flag that OSEL selects, inverted by POL:
/// open drain, or push-pull with ALARMOUTTYPE.
///
/// RM0383 rev 4 sections 17.3.15 and 17.6.17, and table 25.
#[test]
fn rtc_alarm_drives_pc13_with_alarm_as_flag() {
    for (tafcr, pol, before, after) in [
        (ALARMOUTTYPE, 0, Level::Low, Level::High),
        (ALARMOUTTYPE, POL, Level::High, Level::Low),
        (0, 0, Level::Low, Level::Floating),
        (0, POL, Level::Floating, Level::Low),
    ] {
        let mut b = bench();
        let from = b.start(FAST, 0, DR_RESET);
        b.set(reg::ALRMAR, EACH_SECOND).set(reg::TAFCR, tafcr);
        b.set(reg::CR, ALRAE | ALARM_A | pol);
        b.at_edge(from + 3);
        assert_eq!((b.isr(ISR_ALRAF), level(&b)), (0, before), "{tafcr:#x} {pol:#x}");
        b.at(b.edge(from + 4) + 2);
        assert_eq!((b.isr(ISR_ALRAF), level(&b)), (ISR_ALRAF, after), "{tafcr:#x} {pol:#x}");
    }
}

/// RTC_CALIB is RTCCLK over 64 on PC13, from its first rising edge after COE is
/// set, and RTC_ALARM has priority over it.
///
/// RM0383 rev 4 section 17.3.14: "If the COSEL bit in the RTC_CR register is
/// reset and PREDIV_A = 0x7F, the RTC_CALIB frequency is fRTCCLK/64", and
/// section 17.3.15: "Once RTC_ALARM is enabled, it has priority over
/// RTC_CALIB".
#[test]
fn rtc_calib_is_rtcclk_over_64() {
    let mut b = bench();
    let from = b.start(ONE_HZ, 0, DR_RESET);
    b.set(reg::CR, COE);
    for half in 1..8 {
        b.at_edge(from + 32 * half + 16);
        let expected = if half % 2 == 1 { Level::High } else { Level::Low };
        assert_eq!(level(&b), expected, "half {half}");
    }

    let mut b = bench();
    let from = b.start(ONE_HZ, 0, DR_RESET);
    b.set(reg::TAFCR, ALARMOUTTYPE).set(reg::CR, ALARM_A | COE);
    b.at_edge(from + 48);
    assert_eq!(level(&b), Level::Low, "RTC_ALARM, with ALRAF clear");
}

/// What the manual rules out or does not describe is refused: the reserved
/// inputs, a change of TAMP1TRG while the input is enabled, filtering without
/// RTCCLK, TAMPTS without a calendar, RTC_TS on the pin of a filtered input
/// without TAMPTS, and an output on the pin of the input, both ways.
///
/// RM0383 rev 4 sections 17.3.12 and 17.6.17, and table 25.
#[test]
fn what_rtc_tafcr_does_not_have_is_refused() {
    let write = |b: &mut Bench, offset, value| -> Result<(), Fault> { b.write(offset, value) };
    let mut b = unclocked();
    b.pc13(Drive::Low);
    settle(&mut b);
    let insel = "a reserved input of RTC_TAFCR's TAMP1INSEL or TSINSEL";
    for (value, what) in [
        (1 << 3, "a reserved bit of RTC_TAFCR"),
        (1 << 16, insel),
        (1 << 17, insel),
        (TWICE | TAMP1E, "level detection with filtering of the tamper inputs without RTCCLK"),
        (TAFCR_TAMPTS, "the RTC's timestamp while the calendar does not count"),
    ] {
        assert_eq!(write(&mut b, reg::TAFCR, value), refused(what), "{value:#x}");
    }
    b.set(reg::TAFCR, TAMP1E);
    let changed = "a change of RTC_TAFCR's TAMPxTRG or filter while a tamper input is enabled";
    assert_eq!(write(&mut b, reg::TAFCR, TAMP1TRG | TAMP1E), refused(changed));

    let mut b = bench();
    b.pc13(Drive::Low);
    b.start(FAST, 0, DR_RESET);
    b.set(reg::CR, TSE);
    let shared = "RTC_TS on the pin of a tamper input with filtering without TAMPTS, which the \
                  manual rules out";
    assert_eq!(write(&mut b, reg::TAFCR, TWICE | TAMP1E), refused(shared));
    b.set(reg::CR, 0).set(reg::TAFCR, TAMP1E);
    let on_input = "an output of the RTC on a pin that a tamper input or RTC_TS has (RM0444 rev 6 \
                    table 153, RM0383 rev 4 table 25, RM0316 rev 10 table 136)";
    assert_eq!(write(&mut b, reg::CR, ALARM_A), refused(on_input));
    b.set(reg::TAFCR, 0).set(reg::CR, ALARM_A);
    let driven = "a tamper input on a pin that an output of the RTC drives (RTC_TAFCR TAMPxE)";
    assert_eq!(write(&mut b, reg::TAFCR, TAMP1E), refused(driven));
}
