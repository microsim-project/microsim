//! Tests of SDMMC_CK, its timing, and the kernel clock.

use microsim_core::FindingKind;

use super::*;
use crate::dlyb::LNGF;
use crate::octospi::tests::line_measure;
use crate::rcc::u5::hse_tests::range_set;
use crate::rcc::u5::pll::{FROM_MSIS, PEN, QEN};
use crate::rcc::u5::tests::of;
use crate::rcc::u5::{HSI48ON, PLL1ON, PLL2ON, reg as rcc};
use crate::stm32u545::{Config, Param};
use crate::u5::Line;
use crate::{stm32u585, stm32u595};

fn finding(fault: &Fault) -> FindingKind {
    match fault {
        Fault::Component { fault: microsim_core::ComponentFault::Finding { kind, .. }, .. } => {
            *kind
        }
        fault => panic!("{fault:?}"),
    }
}

/// Section 31.10.2: "SDMMC_CK = sdmmc_ker_ck/[2 * CLKDIV]", half of it high.
#[test]
fn clkdiv_divides_the_kernel_clock() {
    for clkdiv in [1, 2, 5, 0x3FF] {
        let mut b = bare();
        b.set(reg::CLKCR, clkdiv).set(reg::POWER, POWER_ON);
        let from = b.now();
        let period = Time::from_ns(500) * u64::from(clkdiv);
        b.pass(period * 5);
        let edges: Vec<_> =
            b.mcu.nets().history(b.ck).iter().filter(|edge| edge.0 > from).collect();
        assert!(edges.len() > 6);
        assert!(edges.windows(2).all(|pair| (pair[1].0 - pair[0].0) * 2 == period), "{clkdiv}");
        b.clean();
    }
}

/// A new CLKDIV takes effect while SDMMC_CK runs, without a short pulse.
#[test]
fn clkdiv_changes_between_two_edges() {
    let mut b = bench();
    let from = b.now();
    b.set(reg::CLKCR, 4).pass(Time::from_us(10));
    let history = b.mcu.nets().history(b.ck).iter().filter(|edge| edge.0 > from);
    let times: Vec<_> = history.map(|edge| edge.0).collect();
    let halves: Vec<_> = times.windows(2).map(|pair| (pair[1] - pair[0]).as_ps() / 1_000).collect();
    assert!(halves.iter().all(|half| [250, 1_000].contains(half)), "{halves:?}");
    assert_eq!(halves.last(), Some(&1_000));
}

/// Section 31.5.4: with PWRSAV "The clock is stopped eight cycles after both
/// the command/response CPSM and data path DPSM subunits have enter the Idle
/// phase", and "is restarted when the command/response CPSM or data path DPSM
/// is activated".
#[test]
fn power_saving_stops_an_idle_clock() {
    let mut b = bench_with(PWRSAV);
    let from = b.now();
    b.cycles(50);
    assert_eq!(b.rises(from), []);
    assert_eq!(b.mcu.nets().level(b.ck), Level::Low);
    let from = b.now();
    b.command(13 | SHORT, short(13, 0)).until(CMDREND);
    let end = b.rises(from).len();
    b.cycles(100);
    // The path is active for eight cycles after a response.
    let count = b.rises(from).len() - end;
    assert_eq!(b.star(), CMDREND);
    assert!((8..=10).contains(&count), "{count}");
    b.set(reg::CLKCR, 1).cycles(10);
    assert!(b.rises(from).len() > end + count + 8);
    b.clean();
}

/// Section 31.10.2: with NEGEDGE set, the command and data change on the
/// falling edge of SDMMC_CK, and otherwise half a cycle of the kernel clock
/// after the rising one. DS14216 rev 5 tables 131 and 132: they are valid 2 ns
/// later at most, and hold for 0 ns, or in the high-speed modes until 2 ns
/// before. DS13086 rev 10 table 146 has them valid after 13 ns below 2.7 V in
/// the high-speed modes, and hold for 7 ns, with half a cycle of 84 MHz in
/// them. DS13633 rev 3 table 144 has 7.5 and 3 ns with half a cycle of 100 MHz,
/// and 3 and 0.5 ns with NEGEDGE, and table 145 has 14 and 6 ns below 2.7 V.
#[test]
fn negedge_moves_the_outputs() {
    let of_chip = |device| of(Config::new(device).params(Param::Typical).skip_start_up());
    for (line, volts, negedge, hold, valid) in [
        (Line::U545, 3.3, 0, 123_000, 127_000),
        (Line::U545, 3.3, NEGEDGE, 500_000, 502_000),
        (Line::U545, 2.6, 0, 123_000, 127_000),
        (Line::U585, 3.3, 0, 123_000, 127_000),
        (Line::U585, 2.6, 0, 126_000, 132_000),
        (Line::U585, 2.6, NEGEDGE, 501_000, 507_000),
        (Line::U595, 3.3, 0, 123_000, 127_500),
        (Line::U595, 3.3, NEGEDGE, 500_500, 503_000),
        (Line::U595, 2.6, 0, 125_000, 133_000),
    ] {
        let mut b = match line {
            Line::U545 => bench(),
            Line::U585 => bench_of(of_chip(stm32u585::device()), 0),
            Line::U595 => bench_of(of_chip(stm32u595::device()), 0),
        };
        b.mcu.volts_set(volts);
        // Two cycles of the kernel clock high, and two low.
        b.set(reg::CLKCR, 2 | negedge).cycles(4);
        let from = b.now();
        b.command(0, Reply::default()).until(CMDSENT);
        let rises = b.rises(from);
        let edges = b.mcu.nets().history(b.cmd).iter().filter(|edge| edge.0 > from);
        let edges: Vec<_> = edges.collect();
        assert!(edges.len() > 6);
        for &(at, level) in edges {
            let rise = rises.iter().rev().find(|&&rise| rise < at).unwrap();
            // Nobody knows the level from the hold time on.
            let expected = if level == Level::Unknown { hold } else { valid };
            assert_eq!(at - *rise, Time::from_ps(expected), "{line:?} {volts} V");
        }
        b.clean();
    }
}

/// DS14216 rev 5 table 131: SDMMC_CK runs at up to 100 MHz from 2.7 V on, and
/// by table 132 at up to 84 MHz below.
#[test]
fn the_frequency_has_a_limit() {
    let at = |n: u32, clkdiv: u32, volts: f64| {
        let mut b = bare();
        b.mcu.volts_set(volts);
        b.pll1_start(n);
        b.set(reg::CLKCR, clkdiv).set(reg::POWER, POWER_ON);
        let until = b.now() + Time::from_us(1);
        b.mcu.advance_to(until).map(|_| ()).map_err(|fault| finding(&fault))
    };
    // PLL1's output Q at 4 MHz * n / 2.
    assert!(at(84, 1, 3.3).is_ok());
    assert!(at(100, 1, 3.3).is_ok());
    assert!(at(84, 1, 2.6).is_ok());
    assert_eq!(at(86, 1, 2.6), Err(FindingKind::ClockFrequency));
    assert!(at(86, 2, 2.6).is_ok());
}

impl Bench {
    /// Have PLL1 make its output Q of 4 MHz × `n` / 2 from MSIS, as the kernel
    /// clock. The output P runs at up to 160 MHz.
    pub(super) fn pll1_start(&mut self, n: u32) -> &mut Self {
        self.clocked(false);
        self.or(RCC + 0x94, 1 << 2);
        range_set(&mut self.mcu, 1);
        self.poke(RCC + rcc::PLL1CFGR, FROM_MSIS | QEN);
        self.poke(RCC + rcc::PLL1DIVR, 1 << 24 | 1 << 16 | 1 << 9 | (n - 1));
        self.or(RCC + rcc::CR, PLL1ON).pass(Time::from_us(100));
        self.poke(RCC + rcc::CCIPR1, 0b10 << 26).clocked(true)
    }
}

/// DS14216 rev 5 table 131: tISU is 3.5 ns and tIH 1.5 ns from 2.7 V on, and by
/// table 132 2.5 and 2 ns below. The response changes `to` ps from the rising
/// edge.
#[test]
fn inputs_need_their_setup_and_hold_times() {
    let changing = |volts: f64, to: i64| {
        let mut b = bench();
        b.mcu.volts_set(volts);
        b.command(13 | SHORT, Reply::default()).cycles(52);
        let ck = b.now();
        b.cycles(2);
        let rise = b.rises(ck)[0] + CYCLE * 4;
        let at = Time::from_ps(rise.as_ps().checked_add_signed(to).unwrap());
        // The start bit, at an edge that samples CMD.
        let pull = b.pulls[0];
        let tester = b.mcu.sim.component_add("tester", None);
        b.mcu.sim.build(tester).spawn(move |cx| async move {
            cx.until(at).await;
            cx.drive(pull, Drive::PullDown);
        });
        b.mcu.advance_to(rise + Time::from_ns(400)).map(|_| ()).map_err(|fault| finding(&fault))
    };
    for (volts, setup, hold) in [(3.3, 3_500, 1_500), (2.6, 2_500, 2_000)] {
        assert_eq!(changing(volts, -setup), Ok(()));
        assert_eq!(changing(volts, 1 - setup), Err(FindingKind::SetupTime));
        assert_eq!(changing(volts, 0), Err(FindingKind::HoldTime));
        assert_eq!(changing(volts, hold), Err(FindingKind::HoldTime));
        assert_eq!(changing(volts, hold + 1), Ok(()));
    }
}

/// Section 11.8.47: SDMMCSEL selects ICLK or the output P of PLL1, and ICLKSEL
/// in RCC_CCIPR1 the HSI48, the output Q of PLL2 or PLL1, or MSIK for ICLK.
#[test]
fn rcc_selects_the_kernel_clock() {
    let period = |b: &mut Bench| {
        let from = b.now();
        b.set(reg::CLKCR, 10).set(reg::POWER, POWER_ON).pass(Time::from_us(16));
        let rises = b.rises(from);
        (rises[2] - rises[0]).as_ps() / 40
    };
    let iclk = |value: u32| {
        let mut b = bare();
        b.clocked(false).or(RCC + 0x94, 1 << 2);
        range_set(&mut b.mcu, 1);
        for (cfgr, divr, n, q) in
            [(rcc::PLL1CFGR, rcc::PLL1DIVR, 40, 8), (rcc::PLL2CFGR, rcc::PLL2DIVR, 40, 4)]
        {
            b.poke(RCC + cfgr, FROM_MSIS | PEN | QEN);
            b.poke(RCC + divr, 1 << 24 | (q - 1) << 16 | 4 << 9 | (n - 1));
        }
        b.or(RCC + rcc::CR, PLL1ON | PLL2ON | HSI48ON).pass(Time::from_us(100));
        b.poke(RCC + rcc::CCIPR1, value << 26).clocked(true);
        b
    };
    // In picoseconds: 48 MHz, 40 MHz, 20 MHz and 4 MHz.
    for (value, expected) in [(0b00, 20_833), (0b01, 25_000), (0b10, 50_000), (0b11, 250_000)] {
        let mut b = iclk(value);
        assert!(period(&mut b).abs_diff(expected) <= 100, "{value}");
    }
    // The output P at 32 MHz.
    let mut b = iclk(0b11);
    b.clocked(false).or(RCC + rcc::CCIPR2, 1 << 14).clocked(true);
    assert!(period(&mut b).abs_diff(31_250) <= 100);
    // The clock stays as it is while it clocks the SDMMC.
    let mut b = iclk(0);
    let cr = b.peek(RCC + rcc::CR);
    let off = b.mcu.write(RCC + rcc::CR, Size::Word, cr & !HSI48ON).unwrap_err();
    assert!(what(off).contains("HSI48"));
    let change = b.mcu.write(RCC + rcc::CCIPR1, Size::Word, 0b11 << 26).unwrap_err();
    assert!(what(change).contains("change of a kernel clock"));
    b.clocked(false).poke(RCC + rcc::CR, cr & !HSI48ON);
}

/// RM0456 rev 7 section 31.5.3 has SDMMC_CK at the input of the delay block,
/// whose length sampler works while it runs. At 25 MHz twelve units of
/// tinit + 64 × t∆ are longer than its period.
#[test]
fn the_delay_block_measures_sdmmc_ck() {
    let mut b = bare();
    b.pll1_start(50).set(reg::CLKCR, 2).set(reg::POWER, POWER_ON).pass(Time::from_us(10));
    assert_eq!(line_measure(&mut b.mcu, DLYBSD1), (64, 10));
    b.set(reg::CLKCR, 2 | PWRSAV).pass(Time::from_us(10));
    assert_eq!(b.peek(DLYBSD1 + 4) & LNGF, 0, "it has stopped");
    b.set(reg::CLKCR, 2).pass(Time::from_us(1));
    assert_eq!(b.peek(DLYBSD1 + 4) & LNGF, LNGF);
}
