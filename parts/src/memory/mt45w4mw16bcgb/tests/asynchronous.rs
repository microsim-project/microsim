//! Accesses without a clock.

use super::*;

/// Page 12.
#[test]
fn a_word_reads_as_it_was_written() {
    let mut rig = Rig::new();
    rig.write(0x12_3456, 0xBEEF);
    assert_eq!(rig.memory(0x12_3455, 3), [None, Some(0xBEEF), None]);
    assert_eq!(rig.read(0x12_3456), Some(0xBEEF));
    assert_eq!(rig.findings(), []);
}

/// The datasheet does not say what the memory holds at power-up.
#[test]
fn a_word_that_was_not_written_reads_as_unknown() {
    let mut rig = Rig::new();
    rig.address_set(0);
    rig.bytes_set([true; 2]);
    for driver in [rig.adv, rig.ce, rig.oe] {
        rig.set(driver, false);
    }
    rig.wait(ns(100));
    assert_eq!(rig.all(), Level::Unknown);
}

/// Table 16: tAA of 70 ns, tCO of 70 ns, and tLZ of 10 ns.
#[test]
fn a_read_shows_the_word_after_its_access_time() {
    let mut rig = Rig::new();
    rig.write(1, 0x5A5A);
    rig.address_set(1);
    rig.bytes_set([true; 2]);
    for driver in [rig.adv, rig.ce, rig.oe] {
        rig.set(driver, false);
    }
    rig.wait(ns(9));
    assert_eq!(rig.all(), Level::Floating);
    rig.wait(ns(1));
    assert_eq!(rig.all(), Level::Unknown);
    rig.wait(ns(59));
    assert_eq!(rig.all(), Level::Unknown);
    rig.wait(ns(1));
    assert_eq!(rig.data(), Some(0x5A5A));
}

/// Table 16: tOE of 20 ns, tOLZ of 3 ns and tOHZ of 8 ns.
#[test]
fn oe_enables_and_disables_the_outputs() {
    let mut rig = Rig::new();
    rig.write(1, 0x5A5A);
    rig.address_set(1);
    rig.bytes_set([true; 2]);
    rig.set(rig.adv, false);
    rig.set(rig.ce, false);
    rig.wait(ns(100));
    assert_eq!(rig.all(), Level::Floating);
    rig.set(rig.oe, false);
    rig.wait(ns(2));
    assert_eq!(rig.all(), Level::Floating);
    rig.wait(ns(17));
    assert_eq!(rig.all(), Level::Unknown);
    rig.wait(ns(1));
    assert_eq!(rig.data(), Some(0x5A5A));
    rig.set(rig.oe, true);
    rig.wait(ns(7));
    assert_eq!(rig.all(), Level::Unknown);
    rig.wait(ns(1));
    assert_eq!(rig.all(), Level::Floating);
}

/// Note 3 of table 2: "When only LB# is in select mode, DQ[7:0] are enabled."
#[test]
fn a_byte_is_read_alone() {
    let mut rig = Rig::new();
    rig.write(1, 0xA55A);
    rig.address_set(1);
    rig.bytes_set([true, false]);
    for driver in [rig.adv, rig.ce, rig.oe] {
        rig.set(driver, false);
    }
    rig.wait(ns(70));
    let levels = rig.pins.data.map(|net| rig.level(net));
    assert_eq!(levels[..3], [Level::Low, Level::High, Level::Low]);
    assert_eq!(levels[8..], [Level::Floating; 8]);
}

/// Page 16: "any disabled bytes will not be transferred to the RAM array".
#[test]
fn a_byte_is_written_alone() {
    let mut rig = Rig::new();
    rig.write(7, 0x1122);
    for (bytes, word) in [([false, true], 0xBB22), ([true, false], 0xBBAA)] {
        rig.write_start(7, 0xBBAA, bytes);
        rig.write_end();
        assert_eq!(rig.memory(7, 1), [Some(word)]);
    }
}

/// Page 11: "latched on the rising edge of CE#, WE#, or LB#/UB# (whichever
/// occurs first)".
#[test]
fn a_write_ends_with_the_first_of_ce_we_and_the_byte_enables() {
    for end in 0..3 {
        let mut rig = Rig::new();
        rig.write_start(7, 0xCAFE, [true; 2]);
        match end {
            0 => rig.set(rig.ce, true),
            1 => rig.set(rig.we, true),
            _ => rig.bytes_set([false; 2]),
        }
        rig.wait(ns(5));
        rig.data_set(Some(0));
        rig.wait(ns(25));
        rig.idle();
        assert_eq!(rig.memory(7, 1), [Some(0xCAFE)], "{end}");
    }
}

/// Figures 31 and 42: "ADV# can be used to latch the address".
#[test]
fn adv_latches_the_address() {
    let mut rig = Rig::new();
    rig.write(5, 0x1234);
    rig.address_set(5);
    rig.bytes_set([true; 2]);
    rig.set(rig.adv, false);
    rig.set(rig.ce, false);
    rig.wait(ns(10));
    rig.set(rig.adv, true);
    rig.wait(ns(2));
    rig.address_set(0x3F_FFFF);
    rig.set(rig.oe, false);
    rig.wait(ns(58));
    assert_eq!(rig.data(), Some(0x1234));
    rig.idle();

    rig.address_set(6);
    rig.bytes_set([true; 2]);
    rig.set(rig.adv, false);
    rig.set(rig.ce, false);
    rig.wait(ns(10));
    rig.set(rig.adv, true);
    rig.wait(ns(2));
    rig.address_set(0);
    rig.set(rig.we, false);
    rig.data_set(Some(0x4321));
    rig.wait(ns(60));
    rig.write_end();
    assert_eq!(rig.memory(6, 1), [Some(0x4321)]);
    assert_eq!(rig.findings(), []);
}

/// Table 16: tOH of 5 ns, and tAA again after a change of the address. Without
/// page mode that is so within a page too.
#[test]
fn a_change_of_the_address_reads_another_word() {
    let mut rig = Rig::new();
    rig.write(0, 0x1111);
    rig.write(1, 0x2222);
    rig.address_set(0);
    rig.bytes_set([true; 2]);
    for driver in [rig.adv, rig.ce, rig.oe] {
        rig.set(driver, false);
    }
    rig.wait(ns(70));
    rig.address_set(1);
    rig.wait(ns(4));
    assert_eq!(rig.data(), Some(0x1111));
    rig.wait(ns(65));
    assert_eq!(rig.all(), Level::Unknown);
    rig.wait(ns(1));
    assert_eq!(rig.data(), Some(0x2222));
}

/// Page 13: with RCR\[7\], an address that changes in A\[3:0\] alone takes
/// tAPA, 20 ns. "Any change in addresses A\[4\] or higher will initiate a new
/// tAA".
#[test]
fn page_mode_reads_words_of_a_page_faster() {
    let mut rig = Rig::new();
    rig.register_write(RCR, 0x0090);
    for (address, data) in [(0, 0x1111), (15, 0x2222), (16, 0x3333)] {
        rig.write(address, data);
    }
    rig.address_set(0);
    rig.bytes_set([true; 2]);
    for driver in [rig.adv, rig.ce, rig.oe] {
        rig.set(driver, false);
    }
    rig.wait(ns(70));
    assert_eq!(rig.data(), Some(0x1111));
    rig.address_set(15);
    rig.wait(ns(19));
    assert_eq!(rig.data(), None);
    rig.wait(ns(1));
    assert_eq!(rig.data(), Some(0x2222));
    rig.address_set(16);
    rig.wait(ns(69));
    assert_eq!(rig.data(), None);
    rig.wait(ns(1));
    assert_eq!(rig.data(), Some(0x3333));
    assert_eq!(rig.findings(), []);
}

/// Table 2 and page 16: WAIT is asserted, tCEW after CE# falls, and at high
/// impedance tHZ after it rises.
#[test]
fn wait_is_asserted_while_ce_is_low() {
    let mut rig = Rig::new();
    let wait = rig.pins.wait;
    assert_eq!(rig.level(wait), Level::Floating);
    rig.set(rig.ce, false);
    rig.wait(ns(5));
    assert_eq!(rig.level(wait), Level::Unknown);
    rig.wait(ns(3));
    assert_eq!(rig.level(wait), Level::High);
    rig.set(rig.ce, true);
    rig.wait(ns(7));
    assert_eq!(rig.level(wait), Level::Unknown);
    rig.wait(ns(1));
    assert_eq!(rig.level(wait), Level::Floating);
}

/// Table 18: each minimum, missed by 1 ns.
#[test]
fn a_write_reports_the_times_that_it_misses() {
    type Case = (&'static str, FindingKind, fn(&mut Rig));
    let cases: [Case; 6] = [
        ("WE# low (tWP)", FindingKind::PulseDuration, |rig| {
            rig.address_set(1);
            rig.bytes_set([true; 2]);
            rig.set(rig.adv, false);
            rig.set(rig.ce, false);
            rig.data_set(Some(0));
            rig.wait(ns(30));
            rig.set(rig.we, false);
            rig.wait(ns(44));
            rig.set(rig.we, true);
        }),
        ("the data before the end of a write (tDW)", FindingKind::SetupTime, |rig| {
            rig.write_start(1, 0, [true; 2]);
            rig.data_set(Some(1));
            rig.wait(ns(19));
            rig.set(rig.we, true);
        }),
        ("the address before the end of a write (tAW)", FindingKind::SetupTime, |rig| {
            rig.set(rig.adv, false);
            rig.set(rig.ce, false);
            rig.bytes_set([true; 2]);
            rig.data_set(Some(0));
            rig.wait(ns(20));
            rig.address_set(1);
            rig.set(rig.we, false);
            rig.wait(ns(69));
            rig.set(rig.we, true);
        }),
        ("CE# low before the end of a write (tCW)", FindingKind::PulseDuration, |rig| {
            rig.address_set(1);
            rig.bytes_set([true; 2]);
            rig.set(rig.adv, false);
            rig.set(rig.we, false);
            rig.data_set(Some(0));
            rig.wait(ns(20));
            rig.set(rig.ce, false);
            rig.wait(ns(69));
            rig.set(rig.ce, true);
        }),
        ("LB# or UB# low before the end of a write (tBW)", FindingKind::PulseDuration, |rig| {
            rig.write_start(1, 0, [false; 2]);
            rig.bytes_set([true, false]);
            rig.wait(ns(69));
            rig.set(rig.we, true);
        }),
        ("the address during a write", FindingKind::HoldTime, |rig| {
            rig.write_start(1, 0, [true; 2]);
            rig.address_set(3);
            rig.wait(ns(70));
            rig.set(rig.we, true);
        }),
    ];
    for (by, kind, access) in cases {
        let mut rig = Rig::new().lenient();
        access(&mut rig);
        rig.wait(ns(1));
        rig.idle();
        assert_eq!(rig.findings()[0], (kind, by));
        assert!(rig.findings().iter().all(|&found| found == (kind, by)), "{:?}", rig.findings());
    }
}

/// Table 18: tWPH of 10 ns.
#[test]
fn we_has_to_be_high_between_writes() {
    for (gap, findings) in
        [(10, vec![]), (9, vec![(FindingKind::PulseDuration, "WE# high (tWPH)")])]
    {
        let mut rig = Rig::new().lenient();
        rig.write_start(1, 0, [true; 2]);
        rig.set(rig.we, true);
        rig.wait(ns(gap));
        rig.set(rig.we, false);
        rig.wait(ns(70));
        rig.write_end();
        assert_eq!(rig.findings(), findings);
    }
}

/// Table 16: tVP of 5 ns, tAVS of 5 ns, tCVS of 7 ns and tAVH of 2 ns.
#[test]
fn a_pulse_of_adv_reports_the_times_that_it_misses() {
    // The address, CE# and ADV# before ADV# rises, and the address after.
    let cases = [
        ([5, 7, 5, 2], vec![]),
        ([5, 7, 4, 2], vec![(FindingKind::PulseDuration, "ADV# low (tVP)")]),
        ([4, 7, 5, 2], vec![(FindingKind::SetupTime, "the address before ADV# rises (tAVS)")]),
        ([5, 6, 5, 2], vec![(FindingKind::SetupTime, "CE# before ADV# rises (tCVS)")]),
        ([5, 7, 5, 1], vec![(FindingKind::HoldTime, "the address after ADV# rises (tAVH)")]),
    ];
    for ([address, ce, adv, hold], findings) in cases {
        let mut rig = Rig::new().lenient();
        for before in (0..=10).rev() {
            if before == address {
                rig.address_set(1);
            }
            if before == ce {
                rig.set(rig.ce, false);
            }
            if before == adv {
                rig.set(rig.adv, false);
            }
            if before > 0 {
                rig.wait(ns(1));
            }
        }
        rig.set(rig.adv, true);
        rig.wait(ns(hold));
        rig.address_set(0);
        rig.wait(ns(20));
        rig.idle();
        assert_eq!(rig.findings(), findings);
    }
}

/// Table 18: tCPH of 5 ns.
#[test]
fn ce_has_to_be_high_between_accesses() {
    let by = "CE# high between accesses (tCPH, tCBPH)";
    for (gap, findings) in [(5, vec![]), (4, vec![(FindingKind::PulseDuration, by)])] {
        let mut rig = Rig::new().lenient();
        for span in [gap, 50] {
            rig.set(rig.ce, false);
            rig.wait(ns(70));
            rig.set(rig.ce, true);
            rig.wait(ns(span));
        }
        assert_eq!(rig.findings(), findings);
    }
}

/// Page 11: "WE# LOW time must be limited to tCEM", 4 µs. Page 13: "CE# must
/// not remain LOW longer than tCEM" in page mode. Without it, a read may.
#[test]
fn the_chip_needs_to_refresh_every_tcem() {
    let by = "a PSRAM without an opportunity to refresh for longer than tCEM";
    let found = vec![(FindingKind::Protocol, by)];
    for (rcr, we, findings) in
        [(0x10, true, vec![]), (0x10, false, found.clone()), (0x90, true, found)]
    {
        let mut rig = Rig::new().lenient();
        rig.register_write(RCR, rcr);
        rig.address_set(0);
        rig.set(rig.ce, false);
        rig.set(rig.we, we);
        rig.wait(ns(4_000));
        assert_eq!(rig.findings(), []);
        rig.wait(ns(100));
        assert_eq!(rig.findings(), findings);
    }
}

/// Page 11: "During asynchronous operation, the CLK input must be held static
/// LOW."
#[test]
fn clk_has_to_be_low_without_bursts() {
    let by = "CLK not low in an asynchronous access of a PSRAM";
    let mut rig = Rig::new().lenient();
    rig.set(rig.clk, true);
    rig.wait(ns(10));
    assert_eq!(rig.findings(), []);
    rig.set(rig.ce, false);
    rig.wait(ns(20));
    rig.set(rig.clk, false);
    rig.wait(ns(20));
    rig.set(rig.clk, true);
    rig.wait(ns(20));
    assert_eq!(rig.findings(), [(FindingKind::Protocol, by); 2]);
}

/// The address is latched while ADV# is low, so without that there is none.
#[test]
fn a_write_without_adv_is_undefined() {
    let mut rig = Rig::new();
    rig.bytes_set([true; 2]);
    rig.data_set(Some(0));
    rig.set(rig.ce, false);
    rig.set(rig.we, false);
    // ADV# has never been low for tVS either.
    rig.wait(ns(75));
    rig.set(rig.we, true);
    assert_eq!(rig.fault(ns(1)), undefined("a write to a PSRAM before ADV# was low"));
}

/// Table 2 has CE# at a plain level. Without one, nobody knows whether WAIT is
/// driven.
#[test]
fn an_open_ce_is_a_finding_in_an_access() {
    let mut rig = Rig::new();
    rig.sim.allow(FindingKind::FloatingInput);
    rig.sim.drive(rig.ce, Drive::HighZ);
    rig.wait(ns(20));
    assert_eq!(rig.level(rig.pins.wait), Level::Unknown);
    assert_eq!(rig.findings(), []);
    rig.set(rig.ce, true);
    rig.wait(ns(20));
    assert_eq!(rig.level(rig.pins.wait), Level::Floating);
    rig.set(rig.oe, false);
    rig.sim.drive(rig.ce, Drive::HighZ);
    rig.wait(ns(20));
    assert_eq!(rig.findings(), [(FindingKind::FloatingInput, "CE#")]);
}
