//! Accesses with a clock.

use super::*;

const LOW: Level = Level::Low;
const HIGH: Level = Level::High;

/// A chip with the BCR at `bus` and the words of `address` on counting up from
/// 100h, all written without a clock.
fn counted(bus: u16, address: usize, count: u16) -> Rig {
    let mut rig = Rig::new();
    for n in 0..count {
        rig.write(address + usize::from(n), 0x100 + n);
    }
    rig.register_write(BCR, bus);
    rig
}

fn waits(seen: &[Seen]) -> Vec<Level> {
    seen.iter().map(|seen| seen.wait).collect()
}

fn data(seen: &[Seen]) -> Vec<Option<u16>> {
    seen.iter().map(|seen| seen.data).collect()
}

/// Figures 8 and 34: at a latency of 2, the controller takes the first word at
/// the third clock after the address, and another with each one after that.
/// WAIT is asserted until the data come.
#[test]
fn a_burst_reads_a_word_with_every_clock() {
    let mut rig = counted(VARIABLE_2, 8, 4);
    let seen = rig.burst_read(8, 6);
    assert_eq!(data(&seen), [None, None, Some(0x100), Some(0x101), Some(0x102), Some(0x103)]);
    assert_eq!(waits(&seen), [LOW, LOW, HIGH, HIGH, HIGH, HIGH]);
    assert_eq!(rig.findings(), []);
}

/// Figures 20 and 21: with BCR\[8\] set, WAIT speaks of the next cycle. Page
/// 27: with BCR\[10\] set, it is active high.
#[test]
fn wait_has_a_configuration_and_a_polarity() {
    let mut rig = counted(EARLY, 8, 4);
    assert_eq!(waits(&rig.burst_read(8, 4)), [LOW, HIGH, HIGH, HIGH]);
    let mut rig = counted(VARIABLE_2 | 1 << 10, 8, 4);
    assert_eq!(waits(&rig.burst_read(8, 4)), [HIGH, HIGH, LOW, LOW]);
}

/// Tables 6 and 7, and figures 22 and 23: the clocks until the data, after
/// which "Data is transferred on the next clock cycle".
#[test]
fn the_latency_is_that_of_the_code() {
    let cases = [(0, 2, 2), (0, 3, 3), (0, 4, 4), (1, 2, 2), (1, 6, 6), (1, 0, 8)];
    for (fixed, code, latency) in cases {
        let bus = VARIABLE_2 & !(0b111 << 11) | fixed << 14 | code << 11;
        let mut rig = counted(bus, 0, 1);
        rig.half = ns(40);
        let seen = rig.burst_read(0, latency + 1);
        assert_eq!(seen.iter().position(|seen| seen.data.is_some()), Some(latency), "{bus:#x}");
        assert_eq!(seen.iter().position(|seen| seen.wait == HIGH), Some(latency), "{bus:#x}");
        assert_eq!(rig.findings(), []);
    }
}

/// Table 17: tACLK of 7 ns and tKOH of 2 ns, and 5.5 ns at the longest latency.
#[test]
fn the_data_follow_the_clock() {
    for (code, span) in [(2, 7_000), (4, 5_500)] {
        let bus = VARIABLE_2 & !(0b111 << 11) | code << 11;
        let mut rig = counted(bus, 0, 2);
        rig.burst_start(0, false);
        // After the edge that the second word follows.
        for _ in 0..code {
            rig.clock();
        }
        rig.wait(rig.half);
        rig.set(rig.clk, true);
        rig.wait(Time::from_ps(1_999));
        assert_eq!(rig.data(), Some(0x100));
        rig.wait(Time::from_ps(1));
        assert_eq!(rig.all(), Level::Unknown);
        rig.wait(Time::from_ps(span - 2_001));
        assert_eq!(rig.all(), Level::Unknown);
        rig.wait(Time::from_ps(1));
        assert_eq!(rig.data(), Some(0x101));
    }
}

/// Table 17: tBOE of 20 ns, tOLZ of 3 ns and tOHZ of 7 ns.
#[test]
fn oe_enables_the_outputs_of_a_burst() {
    let mut rig = counted(VARIABLE_2, 0, 1);
    rig.burst_start(0, false);
    rig.set(rig.oe, true);
    for _ in 0..3 {
        rig.clock();
    }
    rig.wait(ns(10));
    assert_eq!(rig.all(), Level::Floating);
    rig.set(rig.oe, false);
    rig.wait(ns(3));
    assert_eq!(rig.all(), Level::Unknown);
    rig.wait(ns(16));
    assert_eq!(rig.all(), Level::Unknown);
}

/// Page 14 and figure 37: a burst is suspended as CLK stops, and OE# may take
/// the outputs off the bus.
#[test]
fn a_burst_goes_on_after_a_suspension() {
    let mut rig = counted(VARIABLE_2, 0, 3);
    rig.burst_start(0, false);
    for _ in 0..3 {
        rig.clock();
    }
    rig.wait(ns(20));
    assert_eq!(rig.data(), Some(0x101));
    rig.set(rig.oe, true);
    rig.wait(ns(500));
    assert_eq!(rig.all(), Level::Floating);
    rig.set(rig.oe, false);
    rig.wait(ns(20));
    assert_eq!(rig.clock(), Seen { wait: HIGH, data: Some(0x101) });
    assert_eq!(rig.clock().data, Some(0x102));
    assert_eq!(rig.findings(), []);
}

/// Table 4: with BCR\[3\] clear, a burst wraps within its length.
#[test]
fn a_burst_wraps_within_its_length() {
    for (code, length) in [(1, 4_u16), (2, 8), (3, 16), (4, 32)] {
        let mut rig = counted(VARIABLE_2 & !0b1111 | code, 32, 32);
        let seen = rig.burst_read(32 + 3, 2 + usize::from(length));
        let expected: Vec<_> = (0..length).map(|n| Some(0x100 + (3 + n) % length)).collect();
        assert_eq!(data(&seen[2..]), expected);
        assert_eq!(rig.findings(), []);
    }
}

/// Table 4: with BCR\[3\] set, "the device accesses data from sequential
/// addresses up to the end of the row".
#[test]
fn a_burst_that_does_not_wrap_goes_on() {
    let mut rig = counted(VARIABLE_2 & !0b111 | 1, 2, 8);
    let seen = rig.burst_read(2, 10);
    assert_eq!(data(&seen[2..]), (0..8).map(|n| Some(0x100 + n)).collect::<Vec<_>>());
}

/// The datasheet does not say what comes after the last word of a burst that
/// wraps.
#[test]
fn a_burst_read_after_it_has_wrapped_shows_unknown_levels() {
    let mut rig = counted(VARIABLE_2 & !0b1111 | 1, 0, 8);
    let seen = rig.burst_read(0, 7);
    assert_eq!(data(&seen[5..]), [Some(0x103), None]);
}

/// Figures 9 and 43: the chip takes the first word at the third clock after the
/// address at a latency of 2, each with its LB# and UB#.
#[test]
fn a_burst_writes_a_word_with_every_clock() {
    let mut rig = counted(VARIABLE_2, 0, 4);
    let both = [true; 2];
    rig.burst_write(
        0,
        3,
        &[(0xAAAA, both), (0xBBBB, [true, false]), (0xCCCC, [false; 2]), (0xDDDD, [false, true])],
    );
    assert_eq!(rig.memory(0, 5), [Some(0xAAAA), Some(0x01BB), Some(0x102), Some(0xDD03), None]);
    assert_eq!(rig.findings(), []);
}

/// Figure 43: WAIT is asserted for as many clocks in a write, whatever the
/// refresh. Page 14: "WRITE operations always use fixed latency".
#[test]
fn a_burst_write_is_not_put_off() {
    let timing = Timing { refresh: Refresh::Always, ..Timing::MT45W4MW16BCGB_7013 };
    let mut rig = Rig::with(timing);
    rig.register_write(BCR, VARIABLE_2);
    rig.burst_start(0, true);
    let waits = [rig.clock(), rig.clock(), rig.clock()].map(|seen| seen.wait);
    assert_eq!(waits, [LOW, LOW, HIGH]);
}

/// Figure 11 and table 6: a refresh in the way makes the latency up to twice as
/// long, which WAIT shows. At a fixed latency it makes no difference.
#[test]
fn a_refresh_puts_off_a_burst_read() {
    for (bus, refresh, latency) in [
        (VARIABLE_2, Refresh::Never, 2),
        (VARIABLE_2, Refresh::Always, 4),
        (VARIABLE_2 | FIXED, Refresh::Always, 2),
    ] {
        let mut rig = Rig::with(Timing { refresh, ..Timing::MT45W4MW16BCGB_7013 });
        rig.write(0, 0x1234);
        rig.register_write(BCR, bus);
        rig.half = ns(40);
        let seen = rig.burst_read(0, 5);
        assert_eq!(seen.iter().position(|seen| seen.wait == HIGH), Some(latency));
        assert_eq!(seen[latency].data, Some(0x1234));
    }
}

/// Table 6: "READ latency can range from the normal latency to the value shown
/// for refresh collision."
#[test]
fn a_random_refresh_puts_off_some_reads() {
    let refresh = Refresh::Random;
    let mut rig = Rig::with(Timing { refresh, ..Timing::MT45W4MW16BCGB_7013 });
    rig.register_write(BCR, VARIABLE_2);
    let mut latencies: Vec<_> = (0..32)
        .map(|_| rig.burst_read(0, 5).iter().position(|seen| seen.wait == HIGH).unwrap())
        .collect();
    latencies.sort_unstable();
    latencies.dedup();
    assert_eq!(latencies, [2, 3, 4]);
}

/// Figure 38: after the last of the 128 words of a row, WAIT is asserted, and
/// with BCR\[8\] set one clock sooner.
#[test]
fn wait_shows_the_end_of_a_row() {
    for (bus, expected) in
        [(VARIABLE_2, [LOW, LOW, HIGH, HIGH, LOW]), (EARLY, [LOW, HIGH, HIGH, LOW, LOW])]
    {
        let mut rig = counted(bus, 126, 4);
        let seen = rig.burst_read(126, 5);
        assert_eq!(data(&seen), [None, None, Some(0x100), Some(0x101), None]);
        assert_eq!(waits(&seen), expected);
        assert_eq!(rig.findings(), []);
    }
}

/// Note 3 of figure 45: in a write "the end-of-row data is input 1 cycle before
/// the WAIT period begins", and what comes after it is not written.
#[test]
fn a_burst_write_ends_with_its_row() {
    let mut rig = counted(VARIABLE_2, 126, 4);
    rig.burst_start(126, true);
    let mut seen = Vec::new();
    for n in 1..=6 {
        rig.data_set(Some(n));
        rig.bytes_set([true; 2]);
        seen.push(rig.clock().wait);
    }
    rig.idle();
    assert_eq!(seen, [LOW, LOW, HIGH, HIGH, HIGH, LOW]);
    assert_eq!(rig.memory(126, 3), [Some(3), Some(4), Some(0x102)]);
    assert_eq!(rig.findings(), []);
}

/// Note 2 of figures 38 and 45: "CE# must go HIGH before the third CLK after
/// the WAIT period begins".
#[test]
fn ce_has_to_rise_soon_after_the_end_of_a_row() {
    let by = "a burst of a PSRAM three clocks after the end of its row";
    let found = vec![(FindingKind::Protocol, by)];
    // The clock that the last word is taken with, and two or three more.
    for (is_write, clocks, findings) in
        [(false, 5, vec![]), (false, 6, found.clone()), (true, 6, vec![]), (true, 7, found)]
    {
        let mut rig = Rig::burst(VARIABLE_2).lenient();
        rig.burst_start(127, is_write);
        for _ in 0..clocks {
            rig.clock();
        }
        rig.idle();
        assert_eq!(rig.findings(), findings, "{is_write} {clocks}");
    }
}

/// Figures 47 and 49: CE# can stay low between bursts, and another burst
/// interrupts one "after the first data".
#[test]
fn a_burst_interrupts_another() {
    let mut rig = counted(VARIABLE_2, 0, 2);
    rig.burst_start(0, false);
    for _ in 0..4 {
        rig.clock();
    }
    rig.set(rig.oe, true);
    rig.burst_start(1, false);
    let seen: Vec<_> = (0..3).map(|_| rig.clock()).collect();
    assert_eq!(waits(&seen), [LOW, LOW, HIGH]);
    assert_eq!(seen[2].data, Some(0x101));
    rig.idle();
    assert_eq!(rig.findings(), []);

    let mut rig = rig.lenient();
    rig.burst_start(0, false);
    rig.clock();
    rig.burst_start(1, false);
    for _ in 0..3 {
        rig.clock();
    }
    rig.idle();
    let by = "a burst of a PSRAM interrupted before its first data";
    assert_eq!(rig.findings(), [(FindingKind::Protocol, by)]);
}

/// Page 16: "During a burst cycle, CE# must remain asserted until the first
/// data is valid."
#[test]
fn ce_has_to_stay_low_until_the_first_data() {
    let by = "CE# of a PSRAM high before the first data of a burst";
    for (clocks, findings) in [(3, vec![]), (2, vec![(FindingKind::Protocol, by)])] {
        let mut rig = Rig::burst(VARIABLE_2).lenient();
        rig.burst_read(0, clocks);
        assert_eq!(rig.findings(), findings);
    }
}

/// Page 15, mixed mode: with BCR\[15\] clear, accesses without a clock work as
/// before.
#[test]
fn accesses_without_a_clock_work_in_burst_mode() {
    let mut rig = Rig::burst(VARIABLE_2);
    rig.write(3, 0x3333);
    assert_eq!(rig.read(3), Some(0x3333));
    assert_eq!(data(&rig.burst_read(3, 3))[2], Some(0x3333));
    assert_eq!(rig.findings(), []);
}

/// Note 2 of figure 50: "When transitioning between asynchronous and
/// variable-latency burst operations, CE# must go HIGH. CE# can stay LOW when
/// transitioning to fixed-latency burst READs."
#[test]
fn a_burst_follows_a_write_at_the_fixed_latency_only() {
    let by = "a burst of a PSRAM at the variable latency with CE# low since a write";
    for (fixed, findings) in [(FIXED, vec![]), (0, vec![(FindingKind::Protocol, by)])] {
        let mut rig = Rig::burst(VARIABLE_2 | fixed).lenient();
        rig.half = ns(20);
        rig.write_start(0, 0x1234, [true; 2]);
        rig.set(rig.we, true);
        rig.wait(ns(1));
        rig.data_set(None);
        assert_eq!(rig.burst_read(0, 3)[2].data, Some(0x1234));
        assert_eq!(rig.findings(), findings);
    }
}

/// Figure 52, which the model leaves out.
#[test]
fn a_write_after_a_burst_with_ce_low_is_unmodelled() {
    let mut rig = Rig::burst(VARIABLE_2 | FIXED);
    rig.half = ns(20);
    rig.burst_start(0, false);
    for _ in 0..4 {
        rig.clock();
    }
    rig.set(rig.oe, true);
    rig.write_start(0, 0, [true; 2]);
    rig.set(rig.we, true);
    let what = "an asynchronous access of a PSRAM after a burst, with CE# low";
    assert_eq!(rig.fault(ns(1)), ComponentFault::Unmodelled { what });
}

/// Table 17: tCEM of 4 µs. Note 2: CE# high for longer than 15 ns is an
/// opportunity to refresh, and so is "clocked CE# HIGH". Less is none.
#[test]
fn bursts_need_an_opportunity_to_refresh() {
    let by = "a PSRAM without an opportunity to refresh for longer than tCEM";
    let found = vec![(FindingKind::Protocol, by)];
    for (gap, is_clocked, findings) in [(10, false, found), (16, false, vec![]), (10, true, vec![])]
    {
        let mut rig = Rig::burst(VARIABLE_2).lenient();
        for _ in 0..2 {
            rig.burst_start(0, false);
            for _ in 0..125 {
                rig.clock();
            }
            rig.set(rig.ce, true);
            rig.wait(ns(gap / 2));
            rig.set(rig.clk, is_clocked);
            rig.wait(ns(gap / 2));
            rig.set(rig.clk, false);
        }
        assert_eq!(rig.findings(), findings, "{gap}");
    }
}

/// Table 6: a variable latency of 2 is for a period of 15 ns. Table 17: tKP of
/// 3 ns.
#[test]
fn a_clock_too_fast_for_the_latency_is_a_finding() {
    for (low, high, findings) in [
        (12_000, 3_000, vec![]),
        (11_999, 3_000, vec![(FindingKind::ClockFrequency, "CLK for the latency (tCLK)")]),
        (12_001, 2_999, vec![(FindingKind::PulseDuration, "CLK high or low (tKP)")]),
    ] {
        let mut rig = Rig::burst(VARIABLE_2).lenient();
        rig.burst_start(0, false);
        rig.wait(ns(20));
        for (high, span) in [(true, high), (false, low), (true, 20_000)] {
            rig.set(rig.clk, high);
            rig.wait(Time::from_ps(span));
        }
        rig.set(rig.clk, false);
        rig.clock();
        rig.idle();
        assert_eq!(rig.findings(), findings);
    }
}

/// Tables 17 and 19: tCSP of 2.5 ns, tSP of 2 ns and tHD of 1.5 ns.
#[test]
fn a_burst_reports_the_setup_and_hold_times_that_it_misses() {
    let setup = FindingKind::SetupTime;
    let hold = FindingKind::HoldTime;
    for (before, after, data, findings) in [
        (2_500, 1_500, [2_000, 1_500], vec![]),
        (2_499, 1_500, [2_000, 1_500], vec![(setup, "CE# before CLK rises (tCSP)")]),
        (2_500, 1_499, [2_000, 1_500], vec![(hold, "an input after CLK rises (tHD)"); 2]),
        (2_500, 1_500, [1_999, 1_500], vec![(setup, "the data before CLK rises (tSP)")]),
        (2_500, 1_500, [2_000, 1_499], vec![(hold, "an input after CLK rises (tHD)")]),
    ] {
        let mut rig = Rig::burst(VARIABLE_2).lenient();
        rig.address_set(0);
        rig.data_set(Some(0));
        rig.bytes_set([true; 2]);
        rig.set(rig.adv, false);
        rig.set(rig.we, false);
        rig.wait(ns(10));
        rig.set(rig.ce, false);
        rig.wait(Time::from_ps(before));
        rig.set(rig.clk, true);
        rig.wait(Time::from_ps(after));
        rig.set(rig.adv, true);
        rig.address_set(1);
        rig.wait(ns(10));
        rig.set(rig.clk, false);
        rig.clock();
        rig.clock();
        rig.wait(ns(10));
        rig.data_set(Some(1));
        rig.wait(Time::from_ps(data[0]));
        rig.set(rig.clk, true);
        rig.wait(Time::from_ps(data[1]));
        rig.data_set(Some(0));
        rig.wait(ns(10));
        rig.idle();
        assert_eq!(rig.findings(), findings);
    }
}

/// Page 16: "LB#/UB# must be LOW during READ cycles." Table 3 has OE# high in
/// the first cycle of a write.
#[test]
fn bursts_with_the_wrong_enables_are_undefined() {
    let mut rig = Rig::burst(VARIABLE_2);
    rig.address_set(0);
    rig.bytes_set([true, false]);
    rig.set(rig.ce, false);
    rig.set(rig.adv, false);
    rig.wait(ns(10));
    rig.set(rig.clk, true);
    let what = "a burst read of a PSRAM with LB# or UB# high";
    assert_eq!(rig.fault(ns(1)), undefined(what));

    let mut rig = Rig::burst(VARIABLE_2);
    for driver in [rig.ce, rig.adv, rig.we, rig.oe] {
        rig.set(driver, false);
    }
    rig.wait(ns(10));
    rig.set(rig.clk, true);
    assert_eq!(rig.fault(ns(1)), undefined("a burst write to a PSRAM with OE# low"));
}
