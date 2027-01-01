//! Tests of MCLK, and of what SCK and FS are made from.

use microsim_core::sim::net::Wave;

use super::*;
use crate::rcc::u5::hse_tests::range_set;
use crate::rcc::u5::{PLL1ON, pll};
use crate::u5::Line;

/// The periods of MCLK, SCK and FS of block A with `cr1` as a master receiver,
/// in nanoseconds.
fn periods(cr1: u32, frame: u32) -> [u64; 3] {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.setup(A, cr1 | MCKEN | RECEIVE | BITS_16, frame - 1, 0).enable(A).pass(50);
    let [_, sck, fs, _] = PADS[A];
    let mclk = match b.mcu.nets().wave(b.mcu.pad("PA3").unwrap()) {
        Wave::Clock { clock, .. } => {
            1_000_000_000 * u64::from(clock.divider()) / clock.frequency().as_hz()
        }
        wave => panic!("{wave:?}"),
    };
    // Whole frames, as SCK may be uneven.
    [mclk, b.period(sck, 2_000).as_ps() / 1_000, b.period(fs, 2_000).as_ps() / 1_000]
}

/// RM0456 rev 7 section 69.4.8: with NODIV, SCK and MCLK are the kernel clock
/// over MCKDIV, and FS is that over the frame length, which "can take any
/// values".
#[test]
fn nodiv_divides_the_kernel_clock_by_mckdiv() {
    for (divider, frame) in [(8, 48), (16, 32), (63, 16)] {
        let sck = divider * 1_000 / 16;
        let [mclk, measured, fs] = periods(NODIV | (divider as u32) << 20, frame);
        assert_eq!(mclk, sck);
        assert!(measured.abs_diff(sck) <= 1, "{measured} {sck}");
        assert!(fs.abs_diff(u64::from(frame) * divider * 1_000 / 16) <= 1, "{fs}");
    }
}

/// RM0456 rev 7 section 69.4.8: without NODIV, MCLK is the kernel clock over
/// MCKDIV, a frame has 256 of its cycles, or 512 with OSR, and SCK as many
/// as the frame has bits. "MCKDIV = 0 gives the same result as MCKDIV = 1."
#[test]
fn a_frame_has_256_or_512_cycles_of_mclk() {
    for (divider, osr, frame) in [(0, 0, 32), (1, 0, 32), (1, OSR, 64), (2, OSR, 16), (3, 0, 64)] {
        let [mclk, sck, fs] = periods(osr | divider << 20, frame);
        let cycles = u64::from(divider.max(1));
        let ratio = if osr == 0 { 256 } else { 512 };
        assert_eq!(mclk, cycles * 1_000 / 16);
        assert!(fs.abs_diff(cycles * ratio * 1_000 / 16) <= 1, "{fs}");
        assert!(sck.abs_diff(cycles * ratio * 1_000 / 16 / u64::from(frame)) <= 1, "{sck}");
    }
}

fn has_mclk(b: &mut Bench) -> bool {
    b.pass(2);
    matches!(b.mcu.nets().wave(b.mcu.pad("PA3").unwrap()), Wave::Clock { .. })
}

/// RM0456 rev 7 section 69.4.8 table 708: MCKEN, NODIV and SAIEN.
#[test]
fn mclk_runs_as_table_708_has_it() {
    for (mcken, nodiv, saien, expected) in [
        (0, 0, 0, false),
        (0, NODIV, 0, false),
        (MCKEN, 0, 0, true),
        (MCKEN, NODIV, 0, true),
        (0, NODIV, SAIEN, false),
        (MCKEN, NODIV, SAIEN, true),
        (0, 0, SAIEN, true),
        (MCKEN, 0, SAIEN, true),
    ] {
        let mut b = bench();
        b.setup(A, mcken | nodiv | 16 << 20 | BITS_16, 15, 0);
        b.set(A, reg::CR1, mcken | nodiv | 16 << 20 | BITS_16 | saien);
        assert_eq!(has_mclk(&mut b), expected, "{mcken:#x} {nodiv:#x} {saien:#x}");
    }
}

/// The same for a slave, of which section 69.4.8 has that "the value of NODIV"
/// is ignored.
#[test]
fn a_slave_has_mclk_with_mcken() {
    let mut b = bench();
    b.setup(A, SLAVE | RECEIVE | BITS_16 | 16 << 20, 15, 0);
    b.controller(A, i2s::Format::i2s(16, 16), |_| async {});
    b.enable(A);
    assert!(!has_mclk(&mut b));
    b.disable(A).set(A, reg::CR1, MCKEN | SLAVE | BITS_16 | 16 << 20);
    assert!(has_mclk(&mut b));
}

/// RM0456 rev 7 section 69.4.8: "there are no spurs on MCLK_x output when the
/// MCLK_x is switched ON and OFF via the MCKEN bit".
#[test]
fn mclk_ends_after_a_whole_period() {
    let mut b = bench();
    let pad = b.mcu.pad("PA3").unwrap();
    spurs_refuse(b.part(), pad);
    for wait in [0, 200, 400, 700, 900] {
        b.set(A, reg::CR1, MCKEN | MHZ | BITS_16);
        pass(&mut b.mcu, Time::from_ns(5_000 + wait));
        b.set(A, reg::CR1, MHZ | BITS_16).pass(3);
    }
    let edges = b.edges("PA3", Time::ZERO);
    let highs = edges.windows(2).filter(|pair| pair[0].1 == Level::High);
    for pair in highs {
        let width = pair[1].0 - pair[0].0;
        assert!(width.as_ps().abs_diff(500_000) <= 1, "{width:?}");
    }
    assert!(edges.len() > 40);
    assert_eq!(b.pad_level("PA3"), Level::Low);
}

/// Have PLL1 make its output P of 4 MHz × `n` / `p`.
pub(super) fn pll1_start(b: &mut Bench, n: u32, p: u32) {
    let ahb3enr = read(&mut b.mcu, rcc::AHB3ENR);
    write(&mut b.mcu, rcc::AHB3ENR, ahb3enr | 1 << 2).unwrap();
    range_set(&mut b.mcu, 1);
    write(&mut b.mcu, rcc::PLL1CFGR, pll::FROM_MSIS | pll::PEN).unwrap();
    write(&mut b.mcu, rcc::PLL1DIVR, (p - 1) << 9 | (n - 1)).unwrap();
    let cr = read(&mut b.mcu, rcc::CR);
    write(&mut b.mcu, rcc::CR, cr | PLL1ON).unwrap();
    b.pass(100);
}

/// DS14216 rev 5 table 137: MCLK has 50 MHz at most, and the SCK of a master
/// that receives 21.5 MHz, for which PLL1 makes the kernel clock here.
#[test]
fn clocks_above_the_limits_are_findings() {
    let fast = |n: u32, p: u32| {
        let mut b = bench();
        write(&mut b.mcu, APB2ENR, 0).unwrap();
        pll1_start(&mut b, n, p);
        write(&mut b.mcu, rcc::CCIPR2, 0b010 << 5).unwrap();
        write(&mut b.mcu, APB2ENR, SAI1EN).unwrap();
        b
    };
    // 240 MHz over 4, and 200 MHz over 4.
    let mut b = fast(60, 4);
    let fault = b.write(A, reg::CR1, MCKEN | BITS_16).unwrap_err();
    assert_eq!(finding(fault), (FindingKind::ClockFrequency, "an SAI".into()));
    let mut b = fast(50, 4);
    b.set(A, reg::CR1, MCKEN | BITS_16).pass(1);
}

/// RM0456 rev 7 section 69.4.4: "PCLK APB frequency must be higher than twice
/// the bit rate clock frequency". PCLK2 is 4 MHz.
#[test]
fn sck_has_half_of_the_apb_clock_at_most() {
    let mut b = bench();
    let cr1 = NODIV | BITS_16;
    b.setup(A, cr1 | 7 << 20, 15, 0);
    let what = b.refused(A, reg::CR1, cr1 | 7 << 20 | SAIEN);
    assert_eq!(what, "an SAI with an SCK above half of its APB clock");
    let mut b = bench();
    b.setup(A, cr1 | 8 << 20, 15, 0).enable(A).pass(10);
    // With PPRE2 at 2, PCLK2 is 2 MHz.
    let mut b = bench();
    write(&mut b.mcu, rcc::CFGR2, 0b100 << 8).unwrap();
    b.setup(A, cr1 | 15 << 20, 15, 0);
    let what = b.refused(A, reg::CR1, cr1 | 15 << 20 | SAIEN);
    assert_eq!(what, "an SAI with an SCK above half of its APB clock");
    let mut b = bench();
    write(&mut b.mcu, rcc::CFGR2, 0b100 << 8).unwrap();
    b.setup(A, cr1 | 16 << 20, 15, 0).enable(A).pass(10);
}

/// DS14216 rev 5 table 137 has limits for "2.7 V <= VDD <= 3.6 V" and for lower
/// voltages.
#[test]
fn the_limits_depend_on_vdd() {
    assert_eq!([Some(2_699_999), Some(2_700_000), None].map(is_low), [true, false, false]);
}

/// DS14216 rev 5 table 137, DS13086 rev 10 table 151 and DS13633 rev 3 table
/// 150: the fastest SCK, which differs for a slave that sends.
#[test]
fn sck_has_a_limit_for_each_direction() {
    let limits = |cr1: u32| {
        [Line::U545, Line::U585, Line::U595]
            .map(|line| [false, true].map(|is_low| fastest(cr1, is_low, line)))
    };
    assert_eq!(limits(0), [[26_000_000, 18_000_000]; 3]);
    assert_eq!(limits(RECEIVE), [[21_500_000; 2]; 3]);
    assert_eq!(
        limits(SLAVE),
        [[27_500_000, 18_000_000], [30_000_000, 20_500_000], [27_500_000, 18_000_000]]
    );
    assert_eq!(limits(SLAVE | RECEIVE), [[50_000_000; 2]; 3]);
}

/// RM0456 rev 7 figure 865: SCK comes from MCLK, and so has its edges, also if
/// the block is enabled long after MCLK has started.
#[test]
fn sck_has_the_edges_of_mclk() {
    for wait in [0, 130, 370, 510, 940] {
        let mut b = bench();
        b.setup(A, SENDS | MCKEN, PCM, MONAURAL).fill(A, &[1, 2]);
        pass(&mut b.mcu, Time::from_ns(5_000 + wait));
        b.enable(A).pass(10);
        let sck: Vec<_> = b.edges("PA8", Time::from_ns(1));
        let mclk: Vec<_> = b.edges("PA3", Time::from_ns(1));
        assert!(sck.len() > 15);
        let clocked = sck
            .iter()
            .filter(|edge| mclk.iter().any(|other| other.0.as_ps().abs_diff(edge.0.as_ps()) <= 1));
        // The first change is that to the level between two frames.
        assert!(clocked.count() >= sck.len() - 1, "{wait}");
    }
}
