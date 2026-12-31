//! The latency, the strobe, and what the chip asks of its inputs.

use super::*;

/// The chip with a variable latency, and what its refresh does.
fn variable(refresh: Refresh) -> Rig {
    let mut rig = Rig::with(Timing { refresh, ..Timing::STANDARD });
    rig.register_write(CR0, VARIABLE);
    rig
}

/// When RWDS first rises for the data, in clocks from the first rising edge of
/// CK, rounded down.
fn first_strobe(rig: &Rig) -> u64 {
    (rig.strobed()[0].0 - rig.edges[0]).as_ps() / 10_000
}

/// Table 8: "1 or 2 times Initial Latency depending on RWDS". Figures 27 and
/// 28: the latency counts from the falling edge of the second clock.
#[test]
fn the_latency_comes_twice_if_rwds_is_high() {
    for (refresh, level, latency) in
        [(Refresh::Never, Level::Low, 7), (Refresh::Always, Level::High, 14)]
    {
        let mut rig = variable(refresh);
        rig.transfer(&write_edges(latency, Kind::Write, 8, &[(1, false), (2, false)]));
        assert_eq!(rig.memory(8, 2), known(&[1, 2]));
        assert_eq!(rig.read_after(latency, Kind::Read, 8, 2), known(&[1, 2]));
        assert_eq!(rig.level_at(rig.pins.rwds, rig.edges[0]), Level::Floating);
        // RWDS is there tDSV after CS# falls, 12 ns.
        for edge in &rig.edges[2..6] {
            assert_eq!(rig.level_at(rig.pins.rwds, *edge), level);
        }
        assert_eq!(first_strobe(&rig), 2 + latency as u64);
    }
}

/// Section 9.4.4: the fixed latency drives "RWDS High during the CA".
#[test]
fn the_fixed_latency_always_comes_twice() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 8, &[1, 2]);
    assert_eq!(rig.read(Kind::Read, 8, 2), known(&[1, 2]));
    assert_eq!(rig.level_at(rig.pins.rwds, rig.edges[3]), Level::High);
    assert_eq!(first_strobe(&rig), 16);
}

/// Section 9.4.3: the refresh gets in the way of some transactions. Which ones
/// follows from the seed.
#[test]
fn the_refresh_gets_in_the_way_of_some_transactions() {
    let levels = || {
        let mut rig = variable(Refresh::Random);
        let levels: Vec<Level> = (0..20)
            .map(|_| {
                rig.transfer(&register_write_edges(CR0, VARIABLE));
                rig.level_at(rig.pins.rwds, rig.edges[3])
            })
            .collect();
        levels
    };
    let first = levels();
    assert!(first.contains(&Level::High) && first.contains(&Level::Low));
    assert_eq!(first, levels());
}

/// Table 8's latencies, and the fastest clock with each. The clock has a
/// finding if it is faster.
#[test]
fn the_latency_codes_have_their_clocks() {
    for (code, latency, period) in
        [(0xE, 3, 12_048), (0xF, 4, 10_000), (0x0, 5, 7_500), (0x1, 6, 6_000), (0x2, 7, 5_000)]
    {
        for (less, found) in [(0, false), (2, true)] {
            let mut rig = Rig::new().lenient();
            rig.register_write(CR0, 0x8F07 | code << 4);
            rig.half = Time::from_ps((period - less) / 2);
            rig.setup = ns(1);
            let read = {
                let mut edges = command(Kind::RegisterRead, ID0);
                edges.resize(2 * (2 + latency) + 2, Driven::default());
                rig.transfer(&edges);
                rig.sim.nets().history(rig.pins.dq[1]).to_vec()
            };
            // The low byte of 0x0C86 has bit 1 set.
            let after = rig.edges[2 * (2 + latency) + 1];
            let rose = read.iter().any(|&(at, level)| at > after && level == Level::High);
            assert!(rose, "{code:#x}");
            let findings = rig.findings();
            let clock = (FindingKind::ClockFrequency, "the clock for the latency");
            assert_eq!(findings.contains(&clock), found, "{code:#x}: {findings:?}");
        }
    }
}

/// Section 9.4.3: a register write has "zero initial latency", so the latency
/// does not limit its clock.
#[test]
fn a_register_write_may_be_as_fast_as_the_chip() {
    let mut rig = Rig::new().lenient();
    rig.register_write(CR0, 0x8FE7);
    (rig.half, rig.setup) = (Time::from_ps(3_000), ns(1));
    rig.register_write(CR0, 0x8FE7);
    assert_eq!(rig.findings(), []);
}

/// Table 21, for 3 V: tDSV, tCKDSR, tCKDS, tDSS and tDSZ.
#[test]
fn the_outputs_follow_after_their_delays() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 8, &[0xFF, 0]);
    rig.read(Kind::Read, 8, 2);
    let (rwds, dq0) = (rig.pins.rwds, rig.pins.dq[0]);
    let first = rig.edges[2 * 16];
    let edge = |net, time: Time, from, to| {
        assert_eq!(rig.level_at(net, time - Time::from_ps(1)), from);
        assert_eq!(rig.level_at(net, time), to);
    };
    edge(rwds, rig.began + ns(12), Level::Floating, Level::High);
    edge(rwds, rig.edges[5] + ns(7), Level::High, Level::Low);
    edge(rwds, first + ns(7), Level::Low, Level::High);
    edge(dq0, first + ns(7), Level::Floating, Level::Unknown);
    edge(dq0, first + Time::from_ps(7_800), Level::Unknown, Level::High);
    edge(dq0, rig.ended + ns(7), Level::Unknown, Level::Floating);
    assert_eq!(rig.level_at(rwds, rig.ended + ns(7)), Level::Floating);
}

/// Figure 30: "At the end of Command-Address cycles the memory stops driving
/// RWDS", by tDSZ.
#[test]
fn a_write_frees_rwds_after_the_address() {
    let mut rig = Rig::new();
    rig.write(Kind::Write, 8, &[1, 2]);
    let end = rig.edges[5] + ns(7);
    assert_eq!(rig.level_at(rig.pins.rwds, end - Time::from_ps(1)), Level::High);
    assert_eq!(rig.level_at(rig.pins.rwds, end), Level::Floating);
}

/// Section 7.4: a register write has no latency, and RWDS no part in it once
/// the command and address are through.
#[test]
fn a_register_write_frees_rwds_after_the_address() {
    let mut rig = Rig::new();
    rig.register_write(CR0, VARIABLE);
    assert_eq!(rig.level_at(rig.pins.rwds, rig.edges[5]), Level::High);
    assert_eq!(rig.level_at(rig.pins.rwds, rig.ended), Level::Floating);
}

/// The finding of a chip whose rig `change` makes a register write with, after
/// another one.
fn finding(change: impl FnOnce(&mut Rig)) -> Vec<(FindingKind, &'static str)> {
    let mut rig = Rig::new().lenient();
    change(&mut rig);
    rig.register_write(CR0, CR0_RESET);
    rig.register_write(CR0, CR0_RESET);
    let mut findings = rig.findings();
    findings.dedup();
    findings
}

/// Tables 21 and 22, the least of their columns.
#[test]
fn inputs_that_come_too_late_are_findings() {
    assert_eq!(finding(|rig| rig.setup = Time::from_ps(500)), []);
    let setup = (FindingKind::SetupTime, "DQ and RWDS before CK (tIS)");
    assert_eq!(finding(|rig| rig.setup = Time::from_ps(499)), [setup]);

    // The fourth edge comes 20 ns after CS# falls.
    assert_eq!(finding(|rig| rig.gap = ns(15)), []);
    let recovery = (FindingKind::PulseDuration, "a transaction after another (tRWR)");
    assert_eq!(finding(|rig| rig.gap = Time::from_ps(14_999)), [recovery]);

    let deselect = (FindingKind::PulseDuration, "CS# high (tCSHI)");
    assert_eq!(finding(|rig| rig.gap = Time::from_ps(5_999)), [deselect, recovery]);

    let quick =
        |half: u64| finding(move |rig| (rig.half, rig.setup) = (Time::from_ps(half), ns(1)));
    assert_eq!(quick(3_000), []);
    let select = (FindingKind::SetupTime, "CS# before CK↑ (tCSS)");
    assert_eq!(quick(2_999), [select]);
    let kinds: Vec<_> = quick(2_249).into_iter().map(|(_, by)| by).collect();
    for by in ["CK high (tCKHP)", "CK low (tCKHP)", "the clock for the latency"] {
        assert!(kinds.contains(&by), "{by}: {kinds:?}");
    }
}

/// Table 24: tCSM is 4 µs.
#[test]
fn cs_low_for_too_long_is_a_finding() {
    for (span, found) in [(Time::from_us(4), false), (Time::from_ps(4_000_002), true)] {
        let mut rig = Rig::new().lenient();
        rig.select_pulse(span);
        let findings = rig.findings();
        assert_eq!(findings.iter().any(|&(kind, _)| kind == FindingKind::Protocol), found);
        assert_eq!(findings.len(), usize::from(found), "{findings:?}");
    }
}
