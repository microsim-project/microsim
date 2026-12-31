//! Table 24, and what misses it.

use super::*;

/// tCLQV and tCLQX: the data come 8 ns after the falling edge, and are held for
/// 1 ns after the next.
#[test]
fn data_at_single_rate_follow_the_falling_edge() {
    for mode in [Mode::Spi, Mode::Str] {
        let mut rig = Rig::of(mode, &[0xFF; 4]);
        rig.program(0, &[0x55, 0x55]);
        rig.read(0, 2);
        let line = rig.pins.sio[1];
        let ps = Time::from_ps(1);
        for n in 0..2 {
            let fell = rig.edges[rig.sent - 1 + 2 * n];
            let is = rig.level_at(line, fell + ns(8));
            assert!(is.bit().is_some(), "{mode:?}");
            assert_eq!(rig.level_at(line, fell + ns(8) - ps), Level::Unknown, "{mode:?}");
            assert_eq!(rig.level_at(line, fell + ns(17) - ps), is, "{mode:?}");
            assert_eq!(rig.level_at(line, fell + ns(17)), Level::Unknown, "{mode:?}");
        }
    }
}

/// Figures 4 and 43: DQS is low before the data, rises with the first byte and
/// changes with each, tDQSQ before it. The data end tQHS before the next.
#[test]
fn dqs_comes_with_each_byte_at_double_rate() {
    let mut rig = Rig::of(Mode::Dtr, &counted(0x40, 8));
    rig.read(0, 4);
    let ps = Time::from_ps(1);
    let first = rig.edges[rig.sent];
    let second_dummy = rig.edges[rig.sent - 38];
    let dqs = |rig: &Rig, time| rig.level_at(rig.pins.dqs, time);
    assert_eq!(dqs(&rig, second_dummy + ns(8) - ps), Level::Floating);
    assert_eq!(dqs(&rig, second_dummy + ns(8)), Level::Low);
    assert_eq!(dqs(&rig, first + ns(7) - ps), Level::Low);
    for (n, byte) in [0x41, 0x40, 0x43, 0x42].into_iter().enumerate() {
        let edge = rig.edges[rig.sent + n];
        let level = if n % 2 == 0 { Level::High } else { Level::Low };
        assert_eq!(dqs(&rig, edge + ns(7)), level);
        assert_eq!(rig.byte_at(edge + ns(8) - ps), None);
        assert_eq!(rig.byte_at(edge + ns(8)), Some(byte));
        if n < 3 {
            // The next edge of DQS is at 15 ns.
            assert_eq!(rig.byte_at(edge + ns(15) - Time::from_ps(1_201)), Some(byte));
            assert_eq!(rig.byte_at(edge + ns(15) - Time::from_ps(1_200)), None);
        }
    }
}

/// Figures 15 and 42: the lines are driven a clock before the data. Figures 16
/// and 43: from the last dummy cycle on.
#[test]
fn the_lines_are_driven_from_the_last_dummy_cycle_on() {
    for mode in OCTAL {
        let mut rig = Rig::of(mode, &[]);
        rig.read(0, 2);
        let began = match mode {
            Mode::Str => rig.edges[rig.sent - 3],
            _ => rig.edges[rig.sent - 2],
        };
        let line = rig.pins.sio[7];
        let before = began + ns(8) - Time::from_ps(1);
        assert_eq!(rig.level_at(line, before), Level::Floating, "{mode:?}");
        assert_eq!(rig.level_at(line, began + ns(8)), Level::Unknown, "{mode:?}");
    }
}

/// Note 8 of table 13: "Data bytes are always output in STR" for a register,
/// and figure 16 has DQS toggle once for each.
#[test]
fn a_register_lasts_a_whole_clock_at_double_rate() {
    let mut rig = Rig::of(Mode::Dtr, &[]);
    assert_eq!(rig.registers(RDID, 0, 2), known(&[0xC2, 0x85]));
    let first = rig.edges[rig.sent];
    // Half a clock is 8 ns.
    assert_eq!(rig.byte_at(first + ns(8 + 8)), Some(0xC2));
    assert_eq!(rig.level_at(rig.pins.dqs, first + ns(7)), Level::High);
    assert_eq!(rig.level_at(rig.pins.dqs, first + ns(8 + 7)), Level::Low);
}

/// tSHQZ: 8 ns after CS# rises.
#[test]
fn the_outputs_are_released_after_cs_rises() {
    let mut rig = Rig::of(Mode::Dtr, &[0; 8]);
    rig.read(0, 4);
    let rose = *rig.edges.last().unwrap() + rig.half;
    for net in [rig.pins.sio[0], rig.pins.dqs] {
        assert!(rig.level_at(net, rose + ns(8) - Time::from_ps(1)).bit().is_some());
        assert_eq!(rig.level_at(net, rose + ns(8)), Level::Floating);
    }
}

/// Table 24, fSCLK and fRSCLK, and section 9-3-1.
#[test]
fn a_clock_too_fast_for_the_instruction_is_a_finding() {
    let clock = "the clock for the instruction and its dummy cycles";
    // The half periods just within and just beyond the limits.
    let read = |mode, code, dummies: usize, bits: Option<u8>, half: u64| {
        let mut rig = Rig::of(mode, &[]).lenient();
        if let Some(bits) = bits {
            rig.cr2_write(DUMMIES, bits);
        }
        (rig.half, rig.setup) = (Time::from_ps(half), ns(3));
        rig.read_with(code, dummies, 0, 1);
        rig.findings().contains(&(FindingKind::ClockFrequency, clock))
    };
    for (code, dummies, half) in [(0x13, 0, 7_576), (0x0C, 8, 3_759)] {
        assert!(!read(Mode::Spi, code, dummies, None, half), "{code:02X}h");
        assert!(read(Mode::Spi, code, dummies, None, half - 2), "{code:02X}h");
    }
    for mode in OCTAL {
        let code = if mode == Mode::Str { 0xEC } else { 0xEE };
        for (bits, dummies, half) in [
            (0, 20, 3_759),
            (3, 14, 3_759),
            (4, 12, 4_808),
            (5, 10, 4_808),
            (6, 8, 5_952),
            (7, 6, 7_576),
        ] {
            assert!(!read(mode, code, dummies, Some(bits), half), "{mode:?} {bits}");
            assert!(read(mode, code, dummies, Some(bits), half - 2), "{mode:?} {bits}");
        }
    }
}

/// tDVCH: 2 ns at single transfer rate, and 0.8 ns at double.
#[test]
fn data_need_their_setup_time() {
    let by = "SIO before SCLK (tDVCH, tDVCL)";
    for (mode, least) in [(Mode::Spi, 2_000), (Mode::Str, 2_000), (Mode::Dtr, 800)] {
        let mut rig = Rig::of(mode, &[]).lenient();
        rig.setup = Time::from_ps(least);
        rig.command(WREN);
        assert_eq!(rig.findings(), [], "{mode:?}");
        rig.setup = Time::from_ps(least - 1);
        rig.command(WREN);
        assert!(rig.findings().contains(&(FindingKind::SetupTime, by)), "{mode:?}");
    }
}

/// tSHSL: 10 ns after a read, and 40 ns after a write.
#[test]
fn cs_stays_high_for_longer_after_a_write() {
    let by = "CS# high (tSHSL)";
    let after = |sent: &[u8], gap: u64| {
        let mut rig = Rig::new().lenient();
        rig.command(WREN);
        rig.gap = ns(gap);
        rig.send(sent);
        rig.command(RDSR);
        rig.findings().contains(&(FindingKind::PulseDuration, by))
    };
    let read = [RDSR];
    let program = [0x12, 0, 0, 0, 0, 1];
    let erase = [0x21, 0, 0, 0, 0];
    let modes = [0x72, 0, 0, 3, 0, 1];
    assert!(!after(&read, 10) && after(&read, 9));
    for sent in [&program[..], &erase, &modes, &[0xC0, 1], &[0x01, 0]] {
        assert!(!after(sent, 40), "{sent:02X?}");
        assert!(after(sent, 39), "{sent:02X?}");
    }
    let mut rig = Rig::new();
    rig.write(&[0xC0, 1], ns(0));
    rig.gap = ns(10);
    rig.command(RDSR);
    rig.command(RDSR);
    assert_eq!(rig.findings(), []);
}

/// tVSL: 3 ms from power-up to the first instruction.
#[test]
fn an_instruction_soon_after_power_up_is_a_finding() {
    for (wait, expected) in [(3_000, 0), (2_999, 1)] {
        let mut rig = Rig::cold(Timing::MAX, &[]).lenient();
        rig.wait(Time::from_us(wait));
        rig.command(0x00);
        let found = [(FindingKind::SetupTime, "power-up (tVSL)")];
        assert_eq!(rig.findings(), found[..expected]);
    }
}

/// Tables 19 and 20: tRLRH, tRHSL, and tREADY1 or tREADY2 from RESET# falling,
/// as figure 123 has it.
#[test]
fn a_reset_takes_its_time() {
    let by = "RESET# (tRHSL, tREADY1, tREADY2)";
    let us = Time::from_us;
    for (low, high, is_early) in [(10, 25, false), (10, 24, true), (50, 10, false), (50, 9, true)] {
        let mut rig = Rig::new().lenient();
        rig.reset_pulse(us(low));
        rig.wait(us(high));
        rig.command(0x00);
        let found = [(FindingKind::SetupTime, by)];
        assert_eq!(rig.findings(), found[..usize::from(is_early)], "{low} {high}");
    }
    let mut rig = Rig::new().lenient();
    rig.reset_pulse(us(9));
    assert_eq!(rig.findings(), []);
    rig.wait(us(1));
    assert_eq!(rig.findings(), [(FindingKind::PulseDuration, "RESET# low (tRLRH)")]);
}

/// Table 20: 40 µs while an instruction goes on.
#[test]
fn a_reset_during_a_read_takes_longer() {
    for (high, expected) in [(30, 0), (29, 1)] {
        let mut rig = Rig::with(&[0x55]).lenient();
        rig.sim.drive(rig.cs, Drive::Low);
        rig.wait(ns(20));
        rig.reset_pulse(Time::from_us(10));
        rig.sim.drive(rig.cs, Drive::High);
        rig.wait(Time::from_us(high));
        assert_eq!(rig.read(0, 1), [Some(0x55)]);
        assert_eq!(rig.findings().len(), expected);
    }
}

/// Table 20 and figure 110: tREADY2 after Reset Memory.
#[test]
fn a_reset_by_instructions_takes_its_time() {
    // CS# has been high for 60 ns after the instruction.
    for (wait, expected) in [(39_940, 0), (39_939, 1)] {
        let mut rig = Rig::new().lenient();
        rig.command(0x66);
        rig.command(0x99);
        rig.wait(ns(wait));
        rig.command(0x00);
        let found = [(FindingKind::SetupTime, "Reset Memory (tREADY2)")];
        assert_eq!(rig.findings(), found[..expected]);
    }
}

/// Table 24: tDP, tCRDP and tRES1.
#[test]
fn deep_power_down_takes_its_time() {
    let by = [
        (FindingKind::SetupTime, "Deep Power-down (tDP)"),
        (FindingKind::PulseDuration, "CS# low to end deep power-down (tCRDP)"),
        (FindingKind::SetupTime, "the end of deep power-down (tRES1)"),
    ];
    // How long after the instruction, how long CS# is low, and how long it is
    // high after.
    let cases = [
        (10_000, 20, 30_000, None),
        (9_999, 20, 30_000, Some(0)),
        (10_000, 19, 30_000, Some(1)),
        (10_000, 20, 29_999, Some(2)),
    ];
    for (down, low, up, expected) in cases {
        let mut rig = Rig::new().lenient();
        rig.command(0xB9);
        rig.wait(ns(down - 60));
        rig.sim.drive(rig.cs, Drive::Low);
        rig.wait(ns(low));
        rig.sim.drive(rig.cs, Drive::High);
        rig.wait(ns(up));
        rig.command(0x00);
        let expected: Vec<_> = expected.map(|n: usize| by[n]).into_iter().collect();
        assert_eq!(rig.findings(), expected);
    }
}

/// tSLCH and tCH.
#[test]
fn cs_and_the_clock_need_their_widths() {
    let mut rig = Rig::new().lenient();
    (rig.half, rig.setup) = (Time::from_ps(4_499), ns(2));
    rig.command(0x00);
    let found = [(FindingKind::SetupTime, "CS# before SCLK↑ (tSLCH)")];
    assert_eq!(rig.findings(), found);
    let mut rig = Rig::new().lenient();
    (rig.half, rig.setup) = (Time::from_ps(3_383), ns(2));
    rig.command(0x00);
    let findings = rig.findings();
    assert!(findings.contains(&(FindingKind::PulseDuration, "SCLK high (tCH)")));
    assert!(findings.contains(&(FindingKind::PulseDuration, "SCLK low (tCL)")));
}
