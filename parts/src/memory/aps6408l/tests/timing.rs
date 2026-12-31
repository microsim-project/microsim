//! The delays of the outputs, and what is checked on the inputs: tables 28 and
//! 29.

use super::*;

/// What the only finding is about.
fn finding(rig: &Rig) -> (FindingKind, &'static str) {
    let [finding] = rig.findings()[..] else { panic!("{:?}", rig.findings()) };
    finding
}

/// Figures 5 and 9: DQS/DM is low tCQLZ after the fourth rising edge, 6 ns at
/// most, and then follows CLK by tDQSCK, 5.5 ns at most. The data follow it by
/// tDQSQ, 0.6 ns at most. All are at high impedance tHZ after CE# rises, 6 ns
/// at most.
#[test]
fn the_outputs_follow_the_clock_and_the_strobe() {
    let mut rig = Rig::new();
    rig.write(WRITE, 0, &[0xFF, 0x00]);
    let from = rig.sim.now();
    assert_eq!(rig.read(READ, 0, 2), known(&[0xFF, 0x00]));
    let since = |net| -> Vec<_> {
        let history = rig.sim.nets().history(net).iter();
        history.copied().filter(|&(at, _)| at > from && at > rig.rises[2] + ns(5)).collect()
    };
    let (first, delay) = (rig.rises[7], Time::from_ps(5_500));
    // The clock's last rising edge, after both bytes, shows the next byte's
    // strobe while CE# rises.
    let strobe = since(rig.pins.dqs);
    assert_eq!(
        strobe[..3],
        [
            (rig.rises[3] + ns(6), Level::Low),
            (first + delay, Level::High),
            (first + ns(5) + delay, Level::Low),
        ]
    );
    assert_eq!(strobe.last(), Some(&(rig.ended + ns(6), Level::Floating)));
    let data = since(rig.pins.adq[0]);
    let skew = Time::from_ps(600);
    assert_eq!(
        data[data.len() - 6..],
        [
            (first + delay, Level::Unknown),
            (first + delay + skew, Level::High),
            (first + ns(5) + delay, Level::Unknown),
            (first + ns(5) + delay + skew, Level::Low),
            (first + ns(10) + delay, Level::Unknown),
            (rig.ended + ns(6), Level::Floating),
        ]
    );
}

/// Table 29 has no least tDQSQ, so the data may come with the strobe.
#[test]
fn the_data_may_come_with_the_strobe() {
    let mut rig = Rig::with(Timing {
        strobe_to_data: Time::ZERO,
        refresh: Refresh::Never,
        ..Timing::STANDARD
    });
    rig.write(WRITE, 0, &[0x55, 0xAA]);
    assert_eq!(rig.read(READ, 0, 2), known(&[0x55, 0xAA]));
}

/// Nothing is driven once tHZ is over, though an edge of CLK came before CE#
/// rose.
#[test]
fn an_edge_before_the_end_does_not_drive_the_released_lines() {
    let timing =
        Timing { disable: Time::from_ps(100), refresh: Refresh::Never, ..Timing::STANDARD };
    let mut rig = Rig::with(timing);
    rig.write(WRITE, 0, &[1, 2]);
    // The strobe follows the last edge after 5.5 ns, 0.5 ns after CE# rises.
    rig.read(READ, 0, 1);
    for net in [rig.pins.dqs, rig.pins.adq[0]] {
        let last = rig.sim.nets().history(net).last();
        assert_eq!(last, Some(&(rig.ended + Time::from_ps(100), Level::Floating)));
    }
}

/// Table 28: tCSP is 2.5 ns.
#[test]
fn ce_has_to_be_low_before_the_clock_rises() {
    for (setup, is_found) in [(2_500, false), (2_499, true)] {
        let mut rig = Rig::new().lenient();
        rig.drive(Driven { byte: Some(REGISTER_READ), mask: None });
        rig.wait(ns(10));
        rig.sim.drive(rig.ce, Drive::Low);
        rig.wait(Time::from_ps(setup));
        rig.sim.drive(rig.clk, Drive::High);
        rig.wait(ns(5));
        assert_eq!(!rig.findings().is_empty(), is_found, "{setup}");
        if is_found {
            assert_eq!(finding(&rig), (FindingKind::SetupTime, "CE# before CLK↑ (tCSP)"));
        }
    }
}

/// Tables 28 and 29: tSP and tDS are 1.1 ns, for the data and for DM.
#[test]
fn the_data_have_to_be_steady_before_the_clock() {
    let what = (FindingKind::SetupTime, "A/DQ and DM before CLK (tSP, tDS)");
    for (setup, is_found) in [(1_100, false), (1_099, true)] {
        for edges in
            [register_write_edges(0, 0b1001), write_edges(5, WRITE, 0, &[(0, false), (0, true)])]
        {
            let mut rig = Rig::new().lenient();
            rig.setup = Time::from_ps(setup);
            rig.transfer(&edges);
            assert_eq!(!rig.findings().is_empty(), is_found, "{setup}");
            assert!(rig.findings().iter().all(|&found| found == what));
        }
    }
}

/// Tables 5 and 15: a latency of 3 is for up to 66 MHz, 4 for 109 MHz and 5 for
/// 133 MHz, whose period is 7.5 ns.
#[test]
fn each_latency_has_a_highest_clock() {
    let what = (FindingKind::ClockFrequency, "the clock for the latency code");
    for (code, half) in [(0b000, 7_576), (0b001, 4_587), (0b010, 3_750)] {
        for (half, is_found) in [(half, false), (half - 1, true)] {
            for write in [false, true] {
                let mut rig = Rig::new().lenient();
                let edges = if write {
                    let mr4 = [0b000, 0b100, 0b010][usize::from(code)] << 5;
                    rig.register_write(4, mr4);
                    write_edges(3 + usize::from(code), WRITE, 0, &[(0, false); 2])
                } else {
                    rig.register_write(0, code << 2);
                    let mut edges = command(READ, 0);
                    edges.resize(20, Driven::default());
                    edges
                };
                rig.half = Time::from_ps(half);
                rig.transfer(&edges);
                let findings = rig.findings();
                assert_eq!(findings.contains(&what), is_found, "{code:#b} {half} {write}");
                assert!(findings.iter().all(|&found| found == what), "{findings:?}");
            }
        }
    }
}

/// Table 28: tCH and tCL are 45% of 7.5 ns at least.
#[test]
fn the_clock_has_a_shortest_pulse() {
    let mut rig = Rig::new().lenient();
    rig.drive(Driven { byte: Some(REGISTER_READ), mask: None });
    rig.wait(ns(20));
    rig.sim.drive(rig.ce, Drive::Low);
    rig.wait(ns(5));
    for (clk, span) in [(Drive::High, 3_374), (Drive::Low, 3_375), (Drive::High, 3_375)] {
        rig.sim.drive(rig.clk, clk);
        rig.wait(Time::from_ps(span));
    }
    rig.sim.drive(rig.clk, Drive::Low);
    rig.wait(Time::from_ps(3_374));
    assert!(rig.findings().contains(&(FindingKind::PulseDuration, "CLK high (tCH)")));
    assert!(!rig.findings().contains(&(FindingKind::PulseDuration, "CLK low (tCL)")));
    rig.sim.drive(rig.clk, Drive::High);
    rig.wait(ns(1));
    assert!(rig.findings().contains(&(FindingKind::PulseDuration, "CLK low (tCL)")));
}

/// Table 28: tCPH is 18 ns and tRC 60 ns.
#[test]
fn commands_have_to_be_apart() {
    let apart = (FindingKind::PulseDuration, "CE# high (tCPH)");
    let cycle = (FindingKind::PulseDuration, "a command after another (tRC)");
    // A command of 40 ns from its first rising edge on, and the next one 5 ns
    // after CE# falls.
    for (high, expected) in
        [(17_999, &[apart][..]), (18_000, &[]), (15_000, &[apart]), (14_999, &[apart, cycle])]
    {
        let mut rig = Rig::new().lenient();
        rig.half = Time::from_ps(5_000);
        rig.gap = Time::from_ps(high);
        rig.transfer(&register_write_edges(0, 0b1001));
        rig.transfer(&register_write_edges(0, 0b1001));
        assert_eq!(rig.findings(), expected, "{high}");
    }
}

/// Table 28: tCEM is 8 µs at most, and three clocks at least.
#[test]
fn ce_may_be_low_for_no_longer_than_the_refresh_can_wait() {
    let mut rig = Rig::new().lenient();
    rig.sim.drive(rig.ce, Drive::Low);
    rig.wait(Time::from_us(8));
    rig.sim.drive(rig.ce, Drive::High);
    rig.wait(ns(60));
    // No clock at all, which is less than three.
    assert_eq!(finding(&rig), (FindingKind::PulseDuration, "CE# low for three clocks (tCEM)"));
    let mut rig = Rig::new().lenient();
    rig.sim.drive(rig.ce, Drive::Low);
    rig.wait(Time::from_us(8) + Time::from_ps(1));
    let by = "CE# low for longer than tCEM, which keeps an APS6408L from its refresh";
    assert_eq!(finding(&rig), (FindingKind::Protocol, by));
}

/// Table 28: tCEM is "Minimum 3 clocks".
#[test]
fn a_command_has_three_clocks_at_least() {
    for (clocks, is_found) in [(2, true), (3, false)] {
        let mut rig = Rig::new().lenient();
        rig.transfer(&command(REGISTER_READ, 0)[..2 * clocks]);
        assert_eq!(!rig.findings().is_empty(), is_found, "{clocks}");
    }
}
