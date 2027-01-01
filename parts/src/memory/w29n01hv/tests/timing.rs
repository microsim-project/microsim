//! The delays and the requirements of tables 10.5 and 10.6.

use super::*;

/// The findings of `act` on a chip that has nothing to do.
fn found(act: impl FnOnce(&mut Rig)) -> Vec<(FindingKind, &'static str)> {
    let mut rig = Rig::new().lenient();
    rig.wait(ns(200));
    act(&mut rig);
    rig.findings()
}

/// Run `cycle`, a write with #WE low for `low`, with the levels of CLE and the
/// data `setup` before its end.
fn write(rig: &mut Rig, low: u64, setup: u64) {
    rig.set(rig.we, false);
    rig.wait(ns(low - setup));
    rig.set(rig.cle, true);
    rig.io_set(Some(0x70));
    rig.wait(ns(setup));
    rig.set(rig.we, true);
}

/// Figure 10-1: RY/#BY is undefined at first, low from 1 ms on, and high after
/// 5 ms at the latest.
#[test]
fn the_chip_is_ready_5_ms_after_power_up() {
    let mut rig = Rig::cold(&[]);
    for (wait, level) in [(500, Level::Unknown), (600, Level::Low), (3_900, Level::High)] {
        rig.wait(Time::from_us(wait));
        assert_eq!(rig.level(rig.pins.ready), level, "{wait}");
    }
}

/// Section 10.3: "A recovery time of minimum 1ms is required before internal
/// circuit gets ready for any command sequences".
#[test]
fn a_command_in_the_first_millisecond_is_a_finding() {
    let mut rig = Rig::cold(&[]).lenient();
    rig.set(rig.ce, false);
    rig.wait(Time::from_us(900));
    rig.command(0xFF);
    let by = "a W29N01HV less than 1 ms after power-up (section 10.3)";
    assert_eq!(rig.findings(), [(FindingKind::Busy, by)]);
    rig.wait(Time::from_us(100));
    rig.command(0xFF);
    assert_eq!(rig.status(), 0x80, "busy until 5 ms");
    assert_eq!(rig.findings().len(), 1);
}

/// Table 10.6: RY/#BY falls tWB, 100 ns, after #WE rises. Note 3: "Do not issue
/// new command during tWB, even if RY/#BY is ready."
#[test]
fn a_command_during_twb_is_a_finding() {
    let mut rig = Rig::new().lenient();
    rig.command(0x00);
    rig.place(0, 0);
    rig.command(0x30);
    rig.wait(ns(79));
    assert_eq!(rig.level(rig.pins.ready), Level::High);
    rig.wait(ns(1));
    assert_eq!(rig.level(rig.pins.ready), Level::Low);
    rig.wait(Time::from_us(26));
    rig.command(0x00);
    rig.place(0, 0);
    rig.command(0x30);
    rig.command(0x70);
    let by = "a W29N01HV that is about to be busy (tWB)";
    assert_eq!(rig.findings(), [(FindingKind::Busy, by)]);
}

/// Table 10.6 and figure 11-4: tREA is 20 ns and tCEA 25 ns, the data hold
/// for 15 ns, and float 100 ns after #RE and 30 ns after #CE at the latest.
#[test]
fn the_data_come_and_go_as_table_10_6_has_it() {
    let mut rig = Rig::with(&[0x5A, 0xA5]);
    rig.load(0, 0);
    rig.turn();
    let io = rig.pins.io[1];
    rig.set(rig.ce, true);
    rig.wait(ns(50));
    rig.set(rig.ce, false);
    rig.set(rig.re, false);
    for (wait, level) in [(24, Level::Unknown), (1, Level::High)] {
        rig.wait(ns(wait));
        assert_eq!(rig.level(io), level, "{wait}");
    }
    rig.set(rig.re, true);
    for (wait, level) in
        [(14, Level::High), (1, Level::Unknown), (84, Level::Unknown), (1, Level::Floating)]
    {
        rig.wait(ns(wait));
        assert_eq!(rig.level(io), level, "{wait}");
    }
    rig.set(rig.re, false);
    rig.wait(ns(19));
    assert_eq!(rig.shown(), None);
    rig.wait(ns(1));
    assert_eq!(rig.shown(), Some(0xA5));
    rig.set(rig.re, true);
    rig.wait(ns(5));
    rig.set(rig.ce, true);
    rig.wait(ns(30));
    assert_eq!(rig.level(io), Level::Floating);
}

/// Figure 11-5: with #RE low again within the 15 ns, the data hold for tRLOH, 5
/// ns, after it falls.
#[test]
fn a_short_re_high_holds_the_data_until_after_the_next_fall() {
    let mut rig = Rig::with(&[0x5A, 0xA5]);
    rig.load(0, 0);
    rig.turn();
    rig.set(rig.re, false);
    rig.wait(ns(20));
    rig.set(rig.re, true);
    rig.wait(ns(10));
    rig.set(rig.re, false);
    rig.wait(ns(4));
    assert_eq!(rig.shown(), Some(0x5A));
    rig.wait(ns(1));
    assert_eq!(rig.shown(), None);
    rig.wait(ns(15));
    assert_eq!(rig.shown(), Some(0xA5));
}

/// Table 10.5: tCLS and tDS are 10 ns, tCS is 15 ns, and tWP is 12 ns.
#[test]
fn a_write_checks_what_comes_before_its_end() {
    let (setup, pulse) = (FindingKind::SetupTime, FindingKind::PulseDuration);
    assert_eq!(found(|rig| write(rig, 12, 10)), []);
    let late = found(|rig| {
        write(rig, 12, 9);
        rig.wait(ns(1));
    });
    assert_eq!(late[0], (setup, "CLE before #WE rises (tCLS)"));
    assert_eq!(late[1..], [(setup, "the data before #WE rises (tDS)"); 8]);
    let short = found(|rig| {
        write(rig, 11, 10);
        rig.wait(ns(1));
    });
    assert_eq!(short, [(pulse, "#WE low (tWP)")]);
    for (low, findings) in [(15, 0), (14, 1)] {
        let found = found(|rig| {
            rig.set(rig.ce, true);
            rig.wait(ns(50));
            rig.set(rig.ce, false);
            write(rig, low, 10);
            rig.wait(ns(1));
        });
        assert_eq!(found, [(setup, "#CE before #WE rises (tCS)")][..findings]);
    }
}

/// Table 10.5: tCLH, tCH and tDH are 5 ns.
#[test]
fn a_write_checks_what_comes_after_its_end() {
    for (wait, findings) in [(5, 0), (4, 3)] {
        let found = found(|rig| {
            write(rig, 20, 20);
            rig.wait(ns(wait));
            rig.set(rig.cle, false);
            rig.set(rig.ce, true);
            rig.sim.drive(rig.io[0], Drive::High);
            rig.wait(ns(1));
        });
        let all = [
            (FindingKind::HoldTime, "CLE after #WE rises (tCLH)"),
            (FindingKind::HoldTime, "#CE after #WE rises (tCH)"),
            (FindingKind::HoldTime, "the data after #WE rises (tDH)"),
        ];
        assert_eq!(found, all[..findings]);
    }
}

/// Table 10.5: tWC is 25 ns, tWH 10 ns and tADL 70 ns. Table 10.6: tRC is 25
/// ns, tREH 10 ns, tRP 12 ns.
#[test]
fn cycles_that_are_too_short_are_findings() {
    let pulse = FindingKind::PulseDuration;
    // Each of these has the two cycles of #WE or #RE, as low, high, low.
    for (is_read, [low, high], expected) in [
        (false, [15, 10], vec![]),
        (false, [16, 9], vec![(pulse, "#WE high (tWH)")]),
        (false, [14, 10], vec![(pulse, "a write cycle (tWC)")]),
        (true, [15, 10], vec![]),
        (true, [16, 9], vec![(pulse, "#RE high (tREH)")]),
        (true, [14, 10], vec![(pulse, "a read cycle (tRC)")]),
        (true, [11, 20], vec![(pulse, "#RE low (tRP)")]),
    ] {
        let found = found(|rig| {
            rig.io_set(if is_read { None } else { Some(0x70) });
            rig.set(rig.cle, !is_read);
            rig.wait(ns(20));
            let strobe = if is_read { rig.re } else { rig.we };
            rig.set(strobe, false);
            rig.wait(ns(low));
            rig.set(strobe, true);
            rig.wait(ns(high));
            rig.set(strobe, false);
            rig.wait(ns(20));
        });
        assert_eq!(found, expected, "{is_read} {low} {high}");
    }
}

/// Table 10.5, note 1: tADL "is the time from the #WE rising edge of final
/// address cycle to the #WE rising edge of first data cycle", 70 ns.
#[test]
fn the_first_data_come_tadl_after_the_address() {
    for (wait, findings) in [(50, 0), (49, 1)] {
        let found = found(|rig| {
            rig.command(0x80);
            rig.addresses(&[0, 0, 0]);
            rig.cycle_begin(false, true, 0);
            rig.wait(ns(5));
            rig.set(rig.ale, false);
            rig.wait(ns(wait - 5));
            rig.cycle(false, false, 0);
        });
        let by = "the last address before the first data (tADL)";
        assert_eq!(found, [(FindingKind::SetupTime, by)][..findings]);
    }
}

/// Table 10.6: tWHR is 60 ns, tCLR 10 ns, tRR 20 ns and tRHW 100 ns.
#[test]
fn a_read_keeps_its_distance_from_a_write() {
    let setup = FindingKind::SetupTime;
    let status = |low: u64, clear: u64| {
        found(|rig| {
            rig.cycle_begin(true, false, 0x70);
            rig.wait(ns(5));
            rig.io_set(None);
            rig.wait(ns(low - clear - 5));
            rig.set(rig.cle, false);
            rig.wait(ns(clear));
            rig.set(rig.re, false);
            rig.wait(ns(20));
        })
    };
    assert_eq!(status(60, 10), []);
    assert_eq!(status(59, 10), [(setup, "#WE high before #RE falls (tWHR)")]);
    assert_eq!(status(60, 9), [(setup, "CLE low before #RE falls (tCLR)")]);

    for (wait, findings) in [(100, 0), (99, 1)] {
        let found = found(|rig| {
            rig.read_cycle();
            rig.wait(ns(wait - 20));
            // The chip's outputs float 100 ns after #RE rises.
            rig.set(rig.we, false);
            rig.wait(ns(1));
            rig.command(0x70);
        });
        assert_eq!(found, [(setup, "#RE high before #WE falls (tRHW)")][..findings]);
    }
    for (wait, findings) in [(20, 0), (19, 1)] {
        let found = found(|rig| {
            rig.command(0x00);
            rig.place(0, 0);
            rig.command(0x30);
            rig.turn();
            rig.wait(ns(20) + Time::from_us(25) + ns(wait));
            rig.set(rig.re, false);
            rig.wait(ns(20));
        });
        assert_eq!(found, [(setup, "RY/#BY high before #RE falls (tRR)")][..findings]);
    }
}

/// Table 10.5 and figure 9-12: tWW is 100 ns, to the end of the first command.
#[test]
fn wp_is_steady_before_the_first_command() {
    for (wait, findings) in [(80, 0), (79, 1)] {
        let found = found(|rig| {
            rig.set(rig.wp, false);
            rig.wait(ns(wait));
            rig.command(0x60);
        });
        let by = "#WP before #WE rises (tWW)";
        assert_eq!(found, [(FindingKind::SetupTime, by)][..findings]);
    }
}

/// Table 7.1: with #CE high the chip does not see its other inputs, and other
/// memories can share them.
#[test]
fn a_chip_that_is_not_selected_ignores_the_bus() {
    let mut rig = Rig::with(&[0x5A]);
    rig.load(0, 0);
    rig.turn();
    rig.set(rig.ce, true);
    rig.wait(ns(20));
    rig.command(0xFF);
    rig.turn();
    assert_eq!(rig.read_cycle(), None);
    rig.wait(ns(100));
    rig.set(rig.ce, false);
    rig.wait(ns(20));
    assert_eq!(rig.read(1), [Some(0x5A)]);
}

/// The longest times of tables 10.6 and 10.7.
#[test]
fn the_longest_times_are_those_of_the_tables() {
    assert_eq!(Cycles::MAX, Timing::MAX.cycles);
    assert_eq!(Timing::MAX.write_to_busy, ns(100));
}
