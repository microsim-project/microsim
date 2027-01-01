//! Tests of the synchronous accesses: RM0456 rev 7 section 27.6.5, and figures
//! 57 to 60 of DS13086 rev 10.

use microsim_core::pin::In;
use microsim_parts::memory::mt45w4mw16bcgb::{self, Psram, Refresh, Timing};

use super::*;
use crate::rcc::u5::pll_tests::to_160_mhz;

/// A PSRAM that is read and written with a clock, without NWAIT.
const SYNC: u32 = bcr(PSRAM) | BURSTEN | CBURSTRW;

/// FMC_BTRx with an FMC_CLK of `period` cycles.
const fn clocked(datlat: u32, period: u32, busturn: u32) -> u32 {
    datlat << 24 | (period - 1) << 20 | busturn << 16
}

const HALF_READ: Op = Read(Size::Half, WINDOW + 0x2468);

/// The bench with bank 1 set up.
fn with_bank(bcr: u32, btr: u32) -> Bench {
    let mut b = bench();
    b.answer = Some(0x1234);
    b.bank(1, bcr, btr, TIMES_RESET);
    b
}

/// Have the core make `op`, and return when it starts.
fn start(b: &mut Bench, op: Op) -> Time {
    let from = b.now();
    b.run(&[op]);
    b.start(1, from)
}

/// Figure 59, for CLKDIV at 1 and DATLAT at 0: NADV is low for a period, and
/// NOE falls after the second edge. The first data comes with the third edge
/// after the one that has the address. ES0499 rev 12 section 2.5.1: "two dummy
/// read accesses are performed at the end of the burst cycle".
#[test]
fn a_read_is_as_in_the_datasheet() {
    for (op, data) in [(HALF_READ, 1), (Read(Size::Word, WINDOW + 0x2468), 2)] {
        let mut b = with_bank(SYNC, clocked(0, 2, 0));
        let from = start(&mut b, op);
        let low = 2 * (3 + data + 2);
        let wave = |pad| b.wave(pad, from, low as u64 + 2);
        assert_eq!(wave(CLK), "01".repeat(3 + data + 2) + "00");
        assert_eq!(wave(NE[0]), "0".repeat(low) + "11");
        assert_eq!(wave(NL), "00".to_owned() + &"1".repeat(low));
        assert_eq!(wave(NOE), "1111".to_owned() + &"0".repeat(low - 4) + "11");
        assert_eq!(wave(NWE), "1".repeat(low + 2));
        assert_eq!(wave(NBL[0]), "0".repeat(low) + "11");
        assert_eq!(b.bus(&ADDRESS, from, 1), "1234");
        assert_eq!(b.findings(), []);
    }
}

/// Figure 60, for the same times. NWE falls with NE, and NBL a period later.
#[test]
fn a_write_is_as_in_the_datasheet() {
    let mut b = with_bank(SYNC, clocked(0, 2, 0));
    b.answer = None;
    let from = start(&mut b, Write(Size::Word, WINDOW + 0x2468, 0xBEEF_CAFE));
    let wave = |pad| b.wave(pad, from, 12);
    assert_eq!(wave(CLK), "010101010100");
    assert_eq!(wave(NE[0]), "000000000011");
    assert_eq!(wave(NL), "001111111111");
    assert_eq!(wave(NOE), "111111111111");
    assert_eq!(wave(NWE), "000000000011");
    assert_eq!(wave(NBL[0]), "110000000011");
    assert_eq!(b.bus(&DATA, from, 12), "z z z z z z cafe cafe beef beef z z");
}

/// Figures 57 and 58: with MUXEN, AD has the address for two periods.
#[test]
fn a_multiplexed_access_has_its_address_on_the_data_lines() {
    let mut b = with_bank(SYNC | MUXEN, clocked(0, 2, 0));
    b.answer = None;
    let from = start(&mut b, Write(Size::Half, WINDOW + 0x2468, 0xCAFE));
    assert_eq!(b.bus(&DATA, from, 9), "1234 1234 1234 1234 z z cafe cafe z");
    assert_eq!(b.bus(&ADDRESS[..16], from, 1), "?");
    b.answer = Some(0x5678);
    let from = start(&mut b, HALF_READ);
    assert_eq!(b.bus(&DATA, from, 4), "1234 1234 1234 1234");
    assert_eq!(b.peek(MAILBOX + 24), 0x5678);
    assert_eq!(b.findings(), []);
}

/// RM0456 rev 7 section 27.6.6: CLKDIV gives the period, and DATLAT "the number
/// of memory clock cycles (+2) to issue to the memory before reading/writing
/// the first data".
#[test]
fn clkdiv_and_datlat_set_the_times() {
    for (datlat, period) in [(0, 2), (1, 2), (15, 2), (0, 3), (2, 4), (0, 16)] {
        let mut b = with_bank(SYNC, clocked(datlat, period, 0));
        b.answer = None;
        let from = start(&mut b, Write(Size::Half, WINDOW, 1));
        let clocks = (datlat + 4) as usize;
        let high = (period / 2) as usize;
        let clock = "0".repeat(period as usize - high) + &"1".repeat(high);
        let cycles = clocks * period as usize;
        assert_eq!(b.wave(CLK, from, cycles as u64 + 1), clock.repeat(clocks) + "0");
        assert_eq!(b.wave(NE[0], from, cycles as u64 + 1), "0".repeat(cycles) + "1");
    }
}

/// Section 27.6.6: "(BUSTURN + 1)HCLK period ≥ max(tEHEL min, tEHQZ max)".
#[test]
fn busturn_keeps_ne_high_between_accesses() {
    for busturn in [0, 3] {
        let mut b = with_bank(SYNC, clocked(0, 16, busturn));
        b.answer = None;
        let from = b.now();
        b.run(&[Write(Size::Half, WINDOW, 1), Write(Size::Half, WINDOW, 1)]);
        let from = b.start(1, from);
        let turn = busturn as usize + 1;
        let wave = b.wave(NE[0], from, 65 + turn as u64);
        assert_eq!(wave, "0".repeat(64) + &"1".repeat(turn) + "0");
    }
}

/// Drive `pad` with each of `drives` at its time after the next fall of NE1.
fn drive_after(b: &mut Bench, pad: &str, drives: [(Time, Drive); 2]) {
    let (net, ne, rails) = (b.net(pad), b.net(NE[0]), b.mcu.rails);
    let mut part = b.mcu.sim.component_build("timer", None).on(rails);
    let driver = part.driver_add(net, INTERNAL);
    let ne = In::new(&part, ne);
    part.spawn(move |cx| async move {
        ne.falling().await;
        let falls = cx.now();
        for (time, drive) in drives {
            cx.until(falls + time).await;
            cx.drive(driver, drive);
        }
    });
}

/// Have NWAIT low from half a cycle before the edge `from` of FMC_CLK until
/// half a cycle before the edge `to` in the next access, and return what it
/// read and how many cycles NE was low.
fn with_wait(b: &mut Bench, op: Op, edges: [u64; 2]) -> (u32, u64) {
    b.mcu.sim.drive(b.nwait, Drive::PullUp);
    let [from, to] = edges.map(|edge| CYCLE * (2 * edge) + HALF);
    drive_after(b, NWAIT, [(from, Drive::Low), (to, Drive::HighZ)]);
    let falls = start(b, op);
    let rises = b.mcu.nets().history(b.net(NE[0])).last().unwrap().0;
    (b.peek(MAILBOX + 24), (rises - falls).as_ps() / CYCLE.as_ps())
}

/// Section 27.6.5: "NWAIT is evaluated after the programmed latency period,
/// which corresponds to (DATLAT+2) CLK clock cycles", and the data is valid
/// "either immediately (bit WAITCFG = 1) or on the next clock edge (bit WAITCFG
/// = 0)". WAITPOL is its level.
#[test]
fn nwait_puts_off_the_data() {
    let without = 2 * (3 + 1 + 2);
    for (settings, edges, waits) in [
        // It is not looked at before the second edge, or the third.
        (0, [0, 2], 0),
        (WAITCFG, [0, 3], 0),
        (0, [0, 3], 1),
        (0, [2, 3], 1),
        (0, [2, 6], 4),
        (WAITCFG, [3, 4], 1),
        (WAITCFG, [0, 6], 3),
        // The data was taken.
        (0, [3, 6], 0),
    ] {
        let mut b = with_bank(SYNC | WAITEN | settings, clocked(0, 2, 0));
        let result = with_wait(&mut b, HALF_READ, edges);
        assert_eq!(result, (0x1234, without + 2 * waits), "{settings:#x} {edges:?}");
        assert_eq!(b.findings(), []);
    }
    let mut b = with_bank(SYNC, clocked(0, 2, 0));
    assert_eq!(with_wait(&mut b, HALF_READ, [0, 20]).1, without);
    // Low is inactive.
    let mut b = with_bank(SYNC | WAITEN | WAITPOL, clocked(0, 2, 0));
    assert_eq!(with_wait(&mut b, HALF_READ, [3, 5]).1, without + 2);
}

/// Figure 60: NWAIT is low at the third edge, so the fourth is a wait state, in
/// which the first data stays.
#[test]
fn nwait_holds_the_data_of_a_write() {
    let mut b = with_bank(SYNC | WAITEN, clocked(0, 2, 0));
    b.answer = None;
    let from = b.now();
    with_wait(&mut b, Write(Size::Word, WINDOW, 0xBEEF_CAFE), [3, 4]);
    let from = b.start(1, from);
    assert_eq!(b.bus(&DATA, from, 13), "z z z z z z cafe cafe cafe cafe beef beef z");
}

/// Tables 138 and 139: tsu(DV-CLKH) of 3 ns, and tsu(NWAIT-CLKH) of 1 ns in a
/// read. DS13633 rev 3 has 4 ns for the former.
#[test]
fn inputs_have_to_be_there_before_the_clock() {
    let (u585, u595) = (device(), crate::stm32u595::device());
    for (chip, is_data, early, is_late) in [
        (u585, true, 4, false),
        (u585, true, 3, false),
        (u585, true, 2, true),
        (u585, false, 2, false),
        (u585, false, 0, true),
        (u595, true, 4, false),
        (u595, true, 3, true),
        (u595, false, 2, false),
    ] {
        let mut b = board(Config::new(chip).params(Param::Typical).skip_start_up());
        b.answer = Some(0x1234);
        b.bank(1, SYNC | WAITEN, clocked(0, 2, 0), TIMES_RESET);
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.mcu.sim.drive(b.nwait, Drive::PullUp);
        // The data is taken with edge 3, and NWAIT before it with edge 2.
        let edge = CYCLE * if is_data { 7 } else { 5 };
        let changes = edge - Time::from_ns(early) - Time::from_ps(500);
        let pad = if is_data { DATA[3] } else { NWAIT };
        if is_data {
            b.answer = None;
            for bit in b.data {
                b.mcu.sim.drive(bit, Drive::PullUp);
            }
        }
        drive_after(&mut b, pad, [(changes, Drive::Low), (edge + CYCLE, Drive::HighZ)]);
        b.run(&[HALF_READ]);
        let by = if is_data { BY } else { "FMC_NWAIT" };
        let expected = if is_late { vec![(FindingKind::SetupTime, by)] } else { vec![] };
        assert_eq!(b.findings(), expected, "{is_data} {early}");
    }
}

/// CCLKEN: "The FMC_CLK is generated continuously during asynchronous and
/// synchronous access", with the CLKDIV of bank 1, also for a synchronous
/// access to another one.
#[test]
fn the_continuous_clock_runs_by_itself() {
    let mut b = with_bank(SYNC | CCLKEN, clocked(0, 4, 0));
    b.pass(CYCLE * 20);
    let idle = b.wave(CLK, b.now() - CYCLE * 16, 16);
    assert!("0011".repeat(5).contains(&idle), "{idle}");
    let second = WINDOW + BANK_SIZE;
    b.bank(2, SYNC, clocked(0, 2, 0), TIMES_RESET);
    b.bank(3, bcr(SRAM), times([1, 15, 9, 0], 0), TIMES_RESET);
    for (bank, cycles) in [(1, 6 * 4), (2, 6 * 4), (3, 10)] {
        // At any phase of the clock, NE falls with it.
        for phase in 0..4 {
            b.pass(CYCLE * phase);
            let before = b.now();
            b.run(&[Read(Size::Half, WINDOW + (bank - 1) * (second - WINDOW))]);
            let from = b.start(bank as usize, before);
            assert_eq!(b.peek(MAILBOX + 24), 0x1234);
            let ne = b.wave(NE[bank as usize - 1], from, cycles + 1);
            assert_eq!(ne, "0".repeat(cycles as usize) + "1", "{bank}");
            let clock = b.wave(CLK, from, 20);
            if bank == 3 {
                assert!("0011".repeat(6).contains(&clock), "{clock}");
            } else {
                assert_eq!(clock, "0011".repeat(5));
            }
        }
    }
    let old = b.peek(FMC + reg::BCR1);
    b.poke(FMC + reg::BCR1, old & !CCLKEN).pass(CYCLE * 20);
    assert_eq!(b.wave(CLK, b.now() - CYCLE * 16, 16), "0".repeat(16));
    assert_eq!(b.findings(), []);
}

/// Section 27.6.6, FMC_PCSCNTR: "When the timer reaches 0, the PSRAM controller
/// splits the current access, toggles NE to allow PSRAM device refresh, and
/// restarts a new access", "both to asynchronous and synchronous modes". Each
/// bank has an enable.
#[test]
fn the_chip_select_counter_splits_an_access() {
    let asynchronous = (bcr(PSRAM), times([1, 15, 5, 0], 0), 6);
    let synchronous = (SYNC, clocked(0, 2, 0), 2 * 6);
    for ((bcr, btr, half), is_synchronous) in [(asynchronous, false), (synchronous, true)] {
        let word = if is_synchronous { half + 2 } else { 2 * half };
        for (counter, splits) in [
            (0, false),
            (CNTB1EN | 1, true),
            (CNTB1EN | 1000, false),
            (CNTB1EN << 1 | 1, false),
            (CNTB1EN, false),
            (1, false),
        ] {
            let mut b = with_bank(bcr, btr);
            b.poke(FMC + reg::PCSCNTR, counter);
            let from = start(&mut b, Read(Size::Word, WINDOW));
            let expected = if splits {
                let half = "0".repeat(half);
                half.clone() + "1" + &half + "1"
            } else {
                "0".repeat(word) + "1"
            };
            assert_eq!(b.wave(NE[0], from, expected.len() as u64), expected, "{counter:#x}");
            assert_eq!(b.peek(MAILBOX + 24), 0x1234_1234);
        }
    }
}

/// The counter does not change under a write.
#[test]
fn the_chip_select_counter_does_not_change_during_an_access() {
    let mut b = with_bank(SYNC, clocked(15, 16, 0));
    b.answer = None;
    b.ops_write(&[Write(Size::Half, WINDOW, 1)]);
    b.pass(CYCLE * 100);
    let fault = b.mcu.write(FMC + reg::PCSCNTR, Size::Word, CNTB1EN | 1).unwrap_err();
    assert!(fault.to_string().contains("FMC_PCSCNTR during an access"), "{fault}");
}

/// ES0499 rev 12 section 2.5.3, on revision X: the byte at the place in the
/// FIFO that the first write of a burst had, and another write while it is
/// sent.
#[test]
fn a_write_during_that_of_a_byte_is_an_erratum() {
    let writes = |last: Size| {
        let mut ops: Vec<Op> = (0..2).map(|n| Write(Size::Word, WINDOW + 4 * n, n)).collect();
        ops.extend((0..14).map(|n| Write(Size::Half, WINDOW + 0x100 + 16 * n, n)));
        ops.push(Write(last, WINDOW + 0x80, 1));
        ops.push(Write(Size::Half, WINDOW + 0x90, 2));
        ops
    };
    let by =
        "a write while the FSMC sends a byte to a synchronous PSRAM (ES0499 rev 12 section 2.5.3)";
    let found = vec![(FindingKind::Erratum, by)];
    for (revision, settings, last, findings) in [
        ("X", 0, Size::Byte, found),
        ("X", 0, Size::Half, vec![]),
        ("X", WFDIS, Size::Byte, vec![]),
        ("U", 0, Size::Byte, vec![]),
    ] {
        let mut b = board(config(revision));
        b.mcu.sim.allow(FindingKind::Erratum);
        b.bank(1, SYNC | settings, clocked(15, 2, 0), TIMES_RESET);
        let ops = writes(last);
        // The writes before are through by the time of the byte.
        b.run(&ops[..16]);
        b.pass(CYCLE * 1000);
        b.run(&ops[16..]);
        assert_eq!(b.findings(), findings, "{revision} {settings:#x}");
    }
}

/// The line that is CRE of the PSRAM: A22.
const CRE: u32 = 1 << 23;
/// Its BCR, by its datasheet (Micron, revision F, figure 18): at A\[19:18\] of
/// 10b, and synchronous, with half the drive strength, no wrap, and continuous
/// bursts. WAIT is low one clock before a delay.
const PSRAM_BCR: u32 = 0b10 << 18 | 1 << 8 | 0b01 << 4 | 1 << 3 | 0b111;
const PSRAM_FIXED: u32 = 1 << 14;

/// The chip at 160 MHz with an MT45W4MW16BCGB-7013 on NE1, whose BCR is `bus`,
/// and after that the bank set to `bcr` and `btr`.
fn with_psram(refresh: Refresh, bus: u32, bcr: u32, btr: u32) -> (Bench, Psram) {
    let mut b = bench();
    b.mcu = to_160_mhz(b.mcu);
    b.mcu.sim.drive(b.nwait, Drive::PullUp);
    let pins = mt45w4mw16bcgb::Pins {
        address: std::array::from_fn(|bit| b.net(ADDRESS[bit])),
        data: std::array::from_fn(|bit| b.net(DATA[bit])),
        clk: b.net(CLK),
        adv: b.net(NL),
        cre: b.net(ADDRESS[22]),
        ce: b.net(NE[0]),
        oe: b.net(NOE),
        we: b.net(NWE),
        bytes: NBL.map(|pad| b.net(pad)),
        wait: b.net(NWAIT),
    };
    let rails = b.mcu.rails;
    let mut part = b.mcu.sim.component_build("U2", Some("MT45W4MW16BCGB-7013")).on(rails);
    let timing = Timing { refresh, ..Timing::MT45W4MW16BCGB_7013 };
    let ram = mt45w4mw16bcgb::add(&mut part, pins, timing);
    drop(part);
    b.pass(Time::from_us(151));
    // Without a clock: 75 ns from the address to the end of NWE, in mode D for
    // NADV.
    b.bank(1, super::bcr(PSRAM) | EXTMOD, SLOW, SLOW);
    b.run(&[Write(Size::Half, WINDOW + CRE + 2 * bus, 0)]);
    b.bank(1, bcr, btr, TIMES_RESET);
    (b, ram)
}

const SLOW: u32 = times([3, 2, 10, 0], 3) | 3 << 28;

/// Micron's tables 6 and 7, at 80 MHz: a variable latency of 3 with NWAIT, and
/// a fixed one of 6 without, for a DATLAT 2 below it. A refresh in the way is
/// only for NWAIT to see.
#[test]
fn a_psram_keeps_what_is_written_to_it() {
    let sync = SYNC | WAITEN | 0b010 << 16;
    for (refresh, bus, bcr, datlat) in [
        (Refresh::Never, PSRAM_BCR | 3 << 11, sync, 0),
        (Refresh::Never, PSRAM_BCR | 3 << 11, sync, 1),
        (Refresh::Always, PSRAM_BCR | 3 << 11, sync, 0),
        (Refresh::Random, PSRAM_BCR | 4 << 11, sync, 0),
        (Refresh::Always, PSRAM_BCR | PSRAM_FIXED | 6 << 11, sync & !WAITEN, 4),
    ] {
        let (mut b, ram) = with_psram(refresh, bus, bcr, clocked(datlat, 2, 2));
        let read = b.run(&[
            Write(Size::Word, WINDOW, 0x7654_3210),
            Write(Size::Half, WINDOW + 0x7F_FFFE, 0xBEEF),
            Write(Size::Byte, WINDOW + 1, 0x5A),
            // The end of a row.
            Write(Size::Word, WINDOW + 0xFC, 0x0123_4567),
            Read(Size::Word, WINDOW),
            Read(Size::Half, WINDOW + 0x7F_FFFE),
            Read(Size::Byte, WINDOW + 3),
            Read(Size::Word, WINDOW + 0xFC),
        ]);
        assert_eq!(read[4..], [0x7654_5A10, 0xBEEF, 0x76, 0x0123_4567]);
        assert_eq!(ram.memory(&mut b.mcu.sim, 0, 3), [Some(0x5A10), Some(0x7654), None]);
        assert_eq!(b.findings(), []);
    }
}

/// Without NWAIT, a read in the way of a refresh takes what is not there yet.
#[test]
fn a_refresh_that_nobody_waits_for_is_a_finding() {
    for (wait, is_found) in [(WAITEN, false), (0, true)] {
        let bus = PSRAM_BCR | 3 << 11;
        let (mut b, _) = with_psram(Refresh::Always, bus, SYNC | wait, clocked(1, 2, 2));
        for kind in [FindingKind::UnknownInput, FindingKind::FloatingInput, FindingKind::Protocol] {
            b.mcu.sim.allow(kind);
        }
        b.run(&[Write(Size::Half, WINDOW, 1), Read(Size::Half, WINDOW)]);
        let is_unknown = b.findings().iter().any(|finding| finding.0 == FindingKind::UnknownInput);
        assert_eq!(is_unknown, is_found);
    }
}

/// Section 27.6.6, CPSIZE: "the FMC controller splits automatically the burst
/// access when the memory page size is reached". The core has split a word that
/// crosses a page already, as that is not aligned.
#[test]
fn no_access_crosses_a_page() {
    for cpsize in [0, 1 << 16] {
        let mut b = with_bank(SYNC | cpsize, clocked(0, 2, 0));
        assert_eq!(b.run(&[Read(Size::Word, WINDOW + 0x7E)]), [0x1234_1234]);
        let history = b.mcu.nets().history(b.net(NE[0]));
        assert_eq!(history.iter().filter(|edge| edge.1 == Level::Low).count(), 2);
    }
}
