//! Tests of the serial interface and its modes.

use microsim_core::sim::net::Square;
use microsim_core::units::Frequency;

use super::*;

/// RM0456 rev 7 figure 363: bs0_r has the bits at the rising edges of the
/// clock, and bs0_f those at the falling ones, which BSSEL selects.
#[test]
fn the_stream_of_each_edge_reaches_the_filter() {
    for (ckgcr, sitfcr) in [(HALF, LF), (QUARTER, SPI), (2 << 24 | 4 << 16 | HALF, LF)] {
        for (bssel, expected) in [(0, FULL), (1, -FULL)] {
            let mut b = bench();
            b.microphone("PB3", |_| [true, false]);
            b.set(reg::BSMXCR, bssel).start(ckgcr, sitfcr).filter(SINC5, BARE, 4 << 20);
            assert_eq!(b.samples(3), [expected; 3], "{ckgcr:#x} {sitfcr:#x}");
        }
    }
}

/// SCKSRC has the interface on CCK1.
#[test]
fn cck1_can_be_the_clock() {
    for (divider, sitfcr) in [(1, LF), (3, SPI)] {
        let mut b = bench();
        b.microphone("PC10", |_| [true, true]);
        b.start(CCK1DIR | CCK1EN | CKGDEN | divider << 16, sitfcr | 1 << 1);
        b.filter(SINC5, BARE, 4 << 20);
        assert_eq!(b.samples(2), [FULL; 2]);
    }
}

/// A clock of `half` a period each on a pad from now on.
fn clock(b: &mut Bench, pad: &str, half: Time) -> DriverId {
    let driver = b.driver(pad);
    let (hz, from) = (500_000_000_000 / half.as_ps(), b.mcu.now() + half);
    let square = Square::new(Frequency::from_hz(hz), from);
    b.mcu.drive(driver, Drive::Clock(square));
    driver
}

/// RM0456 rev 7 table 392: with both bits clear, the clock comes from outside.
#[test]
fn the_clock_can_come_from_outside() {
    let mut b = bench();
    b.microphone("PB3", |_| [true, false]);
    clock(&mut b, "PB3", Time::from_ns(1_000));
    b.set(reg::CKGCR, CKGDEN).pass(5).set(reg::SITFCR, SPI).pass(20);
    b.filter(SINC5, BARE, 4 << 20);
    assert_eq!(b.samples(2), [FULL; 2]);
}

/// RM0456 rev 7 table 393: the processing clock has to be four times as fast as
/// that of the bits.
#[test]
fn a_clock_that_is_too_fast_is_a_finding() {
    for (half, is_too_fast) in [(510, false), (490, true)] {
        let mut b = bench();
        clock(&mut b, "PB3", Time::from_ns(half));
        b.set(reg::CKGCR, CKGDEN).pass(5).set(reg::SITFCR, SPI);
        if is_too_fast {
            assert_eq!(b.stops(20), (FindingKind::ClockFrequency, BY.into()));
        } else {
            b.pass(20);
        }
    }
}

/// RM0456 rev 7 section 40.4.3: "If the ADF does not detect clock transitions
/// for a duration of STH[4:0] x Tadf_proc_ck, then the CKABF flag is set", and
/// it "remains to 1 until a first clock transition is detected".
#[test]
fn ckabf_tells_that_there_is_no_clock() {
    let mut b = bench();
    b.set(reg::DFLTIER, filter::CKABF).set(reg::CKGCR, CKGDEN).pass(5);
    assert_eq!(b.flags(), 0);
    let cck = b.driver("PB3");
    b.mcu.drive(cck, Drive::Low);
    // 20 cycles of 250 ns.
    b.set(reg::SITFCR, 20 << 8 | 1 << 4 | 1).pass(10);
    assert_eq!(b.flags(), filter::CKABF);
    assert!(b.interrupt());
    b.set(reg::DFLTISR, filter::CKABF);
    assert_eq!(b.flags(), filter::CKABF);
    b.mcu.drive(cck, Drive::High);
    b.pass(1).set(reg::DFLTISR, filter::CKABF);
    assert_eq!(b.flags(), 0);
    b.mcu.drive(cck, Drive::Low);
    b.pass(4);
    assert_eq!(b.flags(), 0);
    b.pass(2);
    assert_eq!(b.flags(), filter::CKABF);
}

/// "The clock absence detection feature is not available in the LF_MASTER SPI
/// mode."
#[test]
fn the_lf_master_mode_has_no_ckabf() {
    let mut b = bench();
    b.start(CCK0DIR | CKGDEN | 1 << 16, LF).pass(100);
    assert_eq!(b.flags(), 0);
}

/// A sender of the Manchester code on SDI0, where the level in the second half
/// of a bit is the bit itself, or its complement.
fn sender(b: &mut Bench, symbol: Time, one_rises: bool, bits: Vec<bool>) {
    let sdi = b.mcu.pad("PB4").unwrap();
    let mut part = b.part();
    let driver = part.driver_add(sdi, Electrical::PLACEHOLDER);
    let half = Time::from_ps(symbol.as_ps() / 2);
    part.spawn(move |cx| async move {
        for bit in bits {
            let rises = bit == one_rises;
            cx.drive(driver, if rises { Drive::Low } else { Drive::High });
            cx.delay(half).await;
            cx.drive(driver, if rises { Drive::High } else { Drive::Low });
            cx.delay(half).await;
        }
    });
}

/// RM0456 rev 7 section 40.4.3: both codings, with the processing clock at 4
/// MHz and a bit of 2 us, where OVR is 8 and STH 5. Without data that
/// changes there is no synchronisation.
#[test]
fn the_manchester_code_has_its_clock_in_it() {
    for (mode, one_rises) in [(2, false), (3, true)] {
        let mut b = bench();
        let start: Vec<_> = (0..40).map(|n| n % 2 == 0).collect();
        let bits = [start, vec![true; 120], vec![false; 200]].concat();
        b.set(reg::CKGCR, CKGDEN).pass(5);
        sender(&mut b, Time::from_us(2), one_rises, bits);
        b.set(reg::SITFCR, 5 << 8 | mode << 4 | 1).pass(20);
        b.set(reg::DFLTISR, filter::CKABF);
        assert_eq!(b.flags(), 0);
        b.filter(SINC5, BARE, 0);
        let samples = b.samples(30);
        assert!(samples.contains(&FULL) && samples.contains(&-FULL), "{samples:?}");
        let first = samples.iter().position(|&sample| sample == -FULL).unwrap();
        assert!(samples[..first].contains(&FULL));
        assert_eq!(b.flags() & filter::CKABF, 0);
        // The sender ends.
        b.pass(400);
        assert_eq!(b.flags() & filter::CKABF, filter::CKABF);
    }
}

/// "If the serial interface is not yet synchronized the hardware immediately
/// set the CKABF flag to 1."
#[test]
fn equal_bits_do_not_synchronise_the_manchester_code() {
    let mut b = bench();
    b.set(reg::CKGCR, CKGDEN).pass(5);
    let bits = [vec![true; 100], vec![false; 100]].concat();
    sender(&mut b, Time::from_us(2), true, bits);
    b.pass(1).set(reg::SITFCR, 5 << 8 | 3 << 4 | 1).pass(20);
    b.set(reg::DFLTISR, filter::CKABF);
    assert_eq!(b.flags(), filter::CKABF);
    b.pass(190).set(reg::DFLTISR, filter::CKABF);
    assert_eq!(b.flags(), 0);
}

/// RM0456 rev 7 table 393: the processing clock has to be six times as fast as
/// the bits of a Manchester code.
#[test]
fn a_manchester_code_that_is_too_fast_is_a_finding() {
    for (symbol, is_too_fast) in [(1_600, false), (1_400, true)] {
        let mut b = bench();
        b.set(reg::CKGCR, CKGDEN).pass(5);
        let bits = (0..40).map(|n| n % 2 == 0).collect();
        sender(&mut b, Time::from_ns(symbol), true, bits);
        b.set(reg::SITFCR, 4 << 8 | 3 << 4 | 1);
        if is_too_fast {
            assert_eq!(b.stops(40), (FindingKind::ClockFrequency, BY.into()));
        } else {
            b.pass(40);
        }
    }
}

/// DS14216 rev 5 table 120: tsu(SDI) and th(SDI) around the rising edges, at
/// which the filter takes its bits here: 19.5 and 0 ns in the LF_MASTER SPI
/// mode, 5.5 and 3 ns with the ADF's own clock, and 4.5 and 1.5 ns with one
/// from outside. DS13086 rev 10 table 120 has 0 and 1 ns for the two hold
/// times, and DS13633 rev 3 table 110 0 ns for both.
#[test]
fn a_change_of_sdi_at_its_edge_is_a_finding() {
    for (ckgcr, sitfcr, setup, hold, line) in [
        (HALF, LF, 19_500, 0, Line::U545),
        (QUARTER, SPI, 5_500, 3_000, Line::U545),
        (CKGDEN, SPI, 4_500, 1_500, Line::U545),
        (HALF, LF, 19_500, 0, Line::U585),
        (QUARTER, SPI, 5_500, 0, Line::U585),
        (CKGDEN, SPI, 4_500, 1_000, Line::U585),
        (QUARTER, SPI, 5_500, 0, Line::U595),
        (CKGDEN, SPI, 4_500, 0, Line::U595),
    ] {
        let (early, late) = (FindingKind::SetupTime, FindingKind::HoldTime);
        for (offset, expected) in [
            (-setup - 500, None),
            (500 - setup, Some(early)),
            (hold - 500, (hold > 0).then_some(late)),
            (hold + 500, None),
        ] {
            if offset < 0 && hold == 0 && offset > -1_000 {
                continue;
            }
            let mut b = match line {
                Line::U545 => bench(),
                Line::U585 => bench_of(of(u585()), MSIK),
                Line::U595 => bench_of(of(u595()), MSIK),
            };
            let sdi = b.driver("PB4");
            b.mcu.drive(sdi, Drive::Low);
            if ckgcr == CKGDEN {
                clock(&mut b, "PB3", Time::from_ns(500));
            }
            b.start(ckgcr, sitfcr).filter(SINC5, BARE, 0).pass(10);
            let edges = b.edges("PB3", Time::from_us(1));
            let rise = edges.iter().rev().find(|edge| edge.1 == Level::High).unwrap().0;
            let at = (rise + Time::from_us(3)).as_ps().strict_add_signed(offset);
            b.mcu.sim.driver_schedule(sdi, Drive::High, Time::from_ps(at));
            match expected {
                Some(kind) => assert_eq!(b.stops(6), (kind, BY.into()), "{offset}"),
                None => _ = b.pass(6),
            }
        }
    }
}

#[test]
fn a_floating_sdi_is_a_finding_once_the_filter_reads_it() {
    let mut b = bench();
    // PB4 has a pull-up after a reset, for the debug port.
    let pupdr = b.peek(GPIOB + 0x0C) & !(0b11 << 8);
    b.poke(GPIOB + 0x0C, pupdr);
    b.start(HALF, LF).pass(50).filter(SINC5, BARE, 0);
    assert_eq!(b.stops(10), (FindingKind::FloatingInput, BY.into()));
}
