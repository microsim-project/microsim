//! PLL0 and PLL1 of the LPC55S69, against the user manual, UM11126 rev 2.8, and
//! the errata sheet, ES_LPC55S6x rev 2.9.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;

use crate::bench::{ANACTRL, Bench, PMC, SYSCON, config};

const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const MAINCLKSELB: u32 = SYSCON + 0x284;
/// CMD of the flash controller.
const FLASH_CMD: u32 = 0x4003_4000;
const DATAW0: u32 = 0x4003_4080;
const FMCCR: u32 = SYSCON + 0x400;
const CLOCK_CTRL: u32 = SYSCON + 0xA18;
const XO32M_CTRL: u32 = ANACTRL + 0x20;
const PDRUNCFGSET0: u32 = PMC + 0xC0;
const PDRUNCFGCLR0: u32 = PMC + 0xC8;

const BYPASSPLL: u32 = 1 << 15;
const BYPASSPOSTDIV2: u32 = 1 << 16;
const LIMUPOFF: u32 = 1 << 17;
const BYPASSPREDIV: u32 = 1 << 19;
const BYPASSPOSTDIV: u32 = 1 << 20;
pub const CLKEN: u32 = 1 << 21;
const SEL_EXT: u32 = 1 << 28;

/// The registers of a PLL, its value in MAINCLKSELB and its bits in PDRUNCFG0.
#[derive(Clone, Copy)]
pub struct Pll {
    source: u32,
    ctrl: u32,
    stat: u32,
    ndec: u32,
    pdec: u32,
    main: u32,
    pub power: u32,
}

/// Tables 74, 121 to 126 and 311.
pub const PLL0: Pll = Pll {
    source: SYSCON + 0x290,
    ctrl: SYSCON + 0x580,
    stat: SYSCON + 0x584,
    ndec: SYSCON + 0x588,
    pdec: SYSCON + 0x58C,
    main: 1,
    power: 1 << 9 | 1 << 23,
};
const PLL0SSCG0: u32 = SYSCON + 0x590;
const PLL0SSCG1: u32 = SYSCON + 0x594;
/// Tables 75, 130 to 134 and 311.
pub const PLL1: Pll = Pll {
    source: SYSCON + 0x294,
    ctrl: SYSCON + 0x560,
    stat: SYSCON + 0x564,
    ndec: SYSCON + 0x568,
    pdec: SYSCON + 0x570,
    main: 2,
    power: 1 << 10,
};
const PLL1MDEC: u32 = SYSCON + 0x56C;

/// SELI and SELP by section 4.6.6.3.2, worked out by hand.
pub const fn bandwidth(seli: u32, selp: u32) -> u32 {
    seli << 4 | selp << 10
}

/// Set `pll` up on source `source` with the dividers and `ctrl`, powered down.
pub fn configure(b: &mut Bench, pll: Pll, source: u32, (n, m, p): (u32, u32, u32), ctrl: u32) {
    b.write(pll.source, source);
    b.write(pll.ctrl, ctrl);
    b.write(pll.ndec, n);
    b.write(pll.ndec, n | 1 << 8);
    b.write(pll.pdec, p);
    b.write(pll.pdec, p | 1 << 5);
    if pll.main == PLL0.main {
        b.write(PLL0SSCG0, 0);
        b.write(PLL0SSCG1, m << 10 | SEL_EXT);
        b.write(PLL0SSCG1, m << 10 | SEL_EXT | 1 << 26 | 1 << 1);
    } else {
        b.write(PLL1MDEC, m);
        b.write(PLL1MDEC, m | 1 << 16);
    }
}

/// A chip whose flash is ready for 150 MHz, on a crystal of `hz` that runs.
fn on_crystal(hz: u64) -> Bench {
    let mut b = Bench::new();
    b.crystal_add("XTAL32M", hz, Some(Time::from_us(300)));
    b.write(AHBCLKCTRLSET2, 1 << 27);
    b.write(FMCCR, 11 << 12 | 0x1A);
    b.write(PDRUNCFGCLR0, 1 << 20 | 1 << 8);
    b.write(XO32M_CTRL, 0x0021_428A | 1 << 24);
    b.write(CLOCK_CTRL, 1 << 5);
    b.wait(Time::from_us(301)).unwrap();
    b
}

/// A chip on its FRO, whose flash is ready for 150 MHz.
fn on_fro() -> Bench {
    let mut b = Bench::new();
    b.write(FMCCR, 11 << 12 | 0x1A);
    b
}

/// A chip at 150 MHz.
pub fn at_150_mhz() -> Bench {
    let mut b = on_crystal(16_000_000);
    configure(&mut b, PLL0, 1, (8, 150, 1), CLKEN | bandwidth(53, 31));
    b.write(PDRUNCFGCLR0, PLL0.power);
    b.wait(Time::from_us(701)).unwrap();
    b.write(MAINCLKSELB, PLL0.main);
    b
}

/// What powering `pll` up stops the run with, on the 12 MHz FRO.
fn refusal(pll: Pll, dividers: (u32, u32, u32), ctrl: u32) -> String {
    let mut b = on_fro();
    configure(&mut b, pll, 0, dividers, ctrl);
    b.refusal(PDRUNCFGCLR0, pll.power)
}

/// Section 4.6.6.3.1, mode 1d: Fout = M / (N x 2 x P) x Fin. ES 3.29: the PLL
/// is stable after 500 us and 400 periods of the reference, here of 2 MHz.
#[test]
fn a_pll_gives_150_mhz_from_a_crystal_of_16_mhz_once_it_locks() {
    for pll in [PLL0, PLL1] {
        let mut b = on_crystal(16_000_000);
        configure(&mut b, pll, 1, (8, 150, 1), CLKEN | bandwidth(53, 31));
        b.write(PDRUNCFGCLR0, pll.power);
        b.wait(Time::from_us(698)).unwrap();
        assert_eq!(b.read(pll.stat), 0);
        assert!(b.refusal(MAINCLKSELB, pll.main).contains("not stable yet"));
        b.wait(Time::from_us(3)).unwrap();
        assert_eq!(b.read(pll.stat), 1);
        b.write(MAINCLKSELB, pll.main);
        assert_eq!(b.hz(), 150_000_000);
        assert_eq!(b.findings(), []);
    }
}

/// Data sheet, LPC55S6x rev 2.5 table 26: "Flash operations (erase, blank
/// check, program) and reading single word can only be performed for CPU
/// frequencies of up to 100 MHz."
#[test]
fn a_flash_command_with_a_clock_above_100_mhz_is_a_fault() {
    let mut b = on_crystal(16_000_000);
    configure(&mut b, PLL0, 1, (8, 150, 1), CLKEN | bandwidth(53, 31));
    b.write(PDRUNCFGCLR0, PLL0.power);
    b.wait(Time::from_us(701)).unwrap();
    b.write(MAINCLKSELB, PLL0.main);
    for command in [3, 4, 5, 6, 10, 12] {
        let fault = b.refusal(FLASH_CMD, command);
        assert!(fault.contains("a system clock above 100 MHz"), "{command}: {fault}");
    }
    // The others are for any clock.
    for command in [2, 8, 13] {
        b.write(FLASH_CMD, command);
        b.wait(Time::from_us(1)).unwrap();
        b.write(DATAW0, 0);
    }
}

/// Section 4.6.6.3.1, mode 1b, and tables 121 and 130: BYPASSPREDIV and
/// BYPASSPOSTDIV2.
#[test]
fn the_pre_divider_and_the_divide_by_two_can_be_bypassed() {
    for (ctrl, n, p, hz) in [
        (0, 1, 3, 50_000_000),
        (0, 2, 1, 75_000_000 * 2),
        (BYPASSPREDIV, 7, 3, 50_000_000),
        (BYPASSPOSTDIV2, 1, 3, 100_000_000),
    ] {
        for pll in [PLL0, PLL1] {
            // 12 MHz x 25 or x 50 / 2 = 300 MHz.
            let (m, band) = if n == 2 { (50, bandwidth(27, 13)) } else { (25, bandwidth(15, 7)) };
            let mut b = on_fro();
            configure(&mut b, pll, 0, (n, m, p), CLKEN | ctrl | band);
            b.write(PDRUNCFGCLR0, pll.power);
            b.wait(Time::from_us(600)).unwrap();
            b.write(MAINCLKSELB, pll.main);
            assert_eq!(b.hz(), hz, "{ctrl:#x} {n} {p}");
        }
    }
}

/// Section 4.6.6.1: "Output clock (clkout) range ... max limited to 150 MHz",
/// which an oscillator of at least 275 MHz never keeps without the
/// post-divider.
#[test]
fn an_output_above_150_mhz_is_a_fault() {
    let band = bandwidth(15, 7);
    for (m, p, ctrl) in [(25, 1, BYPASSPOSTDIV | band), (26, 1, band)] {
        let fault = refusal(PLL1, (1, m, p), ctrl);
        assert!(fault.contains("PMC") && fault.contains("above 150 MHz"), "{fault}");
    }
}

/// Section 4.6.6.1: "CCO frequency: 275 MHz - 550 MHz".
#[test]
fn an_oscillator_outside_275_to_550_mhz_is_a_fault() {
    let mut b = on_fro();
    for (m, seli, selp) in [(23, 13, 6), (45, 25, 12)] {
        configure(&mut b, PLL1, 0, (1, m, 2), bandwidth(seli, selp));
        b.write(PDRUNCFGCLR0, PLL1.power);
        b.write(PDRUNCFGSET0, PLL1.power);
    }
    for (m, seli, selp) in [(22, 13, 6), (46, 25, 12)] {
        let fault = refusal(PLL1, (1, m, 2), bandwidth(seli, selp));
        assert!(fault.contains("outside 275 to 550 MHz"), "{fault}");
    }
}

/// Section 4.6.6.3.2: seli is 1 from an M of 8000, floor(8000 / M) from 122 and
/// 2 x floor(M / 4) + 3 below that, of at most 63. selp is floor(M / 4) + 1, of
/// at most 31.
#[test]
fn the_bandwidth_follows_from_the_multiplier() {
    // The reference is 12 MHz / N.
    for (n, m, seli, selp) in [
        (1, 24, 15, 7),
        (4, 119, 61, 30),
        (4, 120, 63, 31),
        (4, 121, 63, 31),
        (4, 122, 63, 31),
        (6, 160, 50, 31),
        (240, 7_999, 1, 31),
        (240, 8_000, 1, 31),
    ] {
        let mut b = on_fro();
        configure(&mut b, PLL1, 0, (n, m, 2), bandwidth(seli, selp));
        b.write(PDRUNCFGCLR0, PLL1.power);
        for wrong in [bandwidth(seli - 1, selp), bandwidth(seli, selp - 1)] {
            let fault = refusal(PLL1, (n, m, 2), wrong);
            assert!(fault.contains("a bandwidth of a PLL"), "{m}: {fault}");
        }
    }
}

#[test]
fn a_mode_or_a_divider_that_the_manual_does_not_have_is_a_fault() {
    let band = bandwidth(15, 7);
    for (dividers, ctrl, why) in [
        ((0, 25, 1), band, "a divider of a PLL that is 0"),
        ((1, 0, 1), band, "a divider of a PLL that is 0"),
        ((1, 25, 0), band, "a divider of a PLL that is 0"),
        ((1, 25, 1), band | BYPASSPLL, "the bypass"),
        ((1, 25, 1), band | 1 << 22, "the free running mode"),
        ((1, 25, 1), band | 1 << 24, "the skew mode"),
        ((1, 25, 1), band | 1 << 18, "a bandwidth"),
        ((1, 25, 1), band | LIMUPOFF, "LIMUPOFF"),
        // 12 MHz / 250.
        ((250, 6_000, 1), bandwidth(1, 31), "below 50 kHz"),
    ] {
        for pll in [PLL0, PLL1] {
            let fault = refusal(pll, dividers, ctrl);
            assert!(fault.contains(why), "{why}: {fault}");
        }
    }
    for pll in [PLL0, PLL1] {
        assert!(on_fro().refusal(pll.ctrl, 1 << 25).contains("a reserved bit"));
        assert!(on_fro().refusal(pll.stat, 0).contains("only read"));
        assert!(on_fro().refusal(PDRUNCFGCLR0, pll.power).contains("without an input"));
    }
}

/// Table 128: Fcco = (md[32:25] + md[24:0] x 2^-25) x Fref. Table 126: SEL_EXT
/// of 0 selects md. Section 4.6.6.2.1: "the PLL will generally not lock,
/// software should use a 6 ms time interval".
#[test]
fn pll0_multiplies_by_a_fraction_and_does_not_show_that_it_locks() {
    let mut b = on_fro();
    // 12 MHz / 3 x 70.5 / 2 = 141 MHz.
    configure(&mut b, PLL0, 0, (3, 0, 1), CLKEN | LIMUPOFF | bandwidth(37, 18));
    let md = 141_u64 << 24;
    b.write(PLL0SSCG0, md as u32);
    b.write(PLL0SSCG1, (md >> 32) as u32 | 1 << 1);
    b.write(PDRUNCFGCLR0, PLL0.power);
    b.wait(Time::from_us(5_998)).unwrap();
    assert!(b.refusal(MAINCLKSELB, 1).contains("not stable yet"));
    b.wait(Time::from_us(3)).unwrap();
    assert_eq!(b.read(PLL0.stat), 0);
    b.write(MAINCLKSELB, 1);
    assert_eq!(b.hz(), 141_000_000);
}

/// Section 4.5.69.1.5: "choose N to ensure 3 MHz < Fin/N < 5 MHz".
#[test]
fn what_pll0_cannot_do_with_a_fraction_is_a_fault() {
    let fault = |n, md: u64, sscg1: u32, limupoff| {
        let mut b = on_fro();
        configure(&mut b, PLL0, 0, (n, 0, 1), limupoff | bandwidth(37, 18));
        b.write(PLL0SSCG0, md as u32);
        b.write(PLL0SSCG1, (md >> 32) as u32 | sscg1);
        b.refusal(PDRUNCFGCLR0, PLL0.power)
    };
    let md = 141 << 24;
    assert!(fault(4, md, 0, LIMUPOFF).contains("outside 3 to 5 MHz"));
    assert!(fault(2, md, 0, LIMUPOFF).contains("outside 3 to 5 MHz"));
    assert!(fault(3, md, 0, 0).contains("without LIMUPOFF"));
    assert!(fault(3, (4 << 25) - 1, 0, LIMUPOFF).contains("outside 4 to 251"));
    assert!(fault(3, (251 << 25) + 1, 0, LIMUPOFF).contains("outside 4 to 251"));
    for spread in [1 << 5, 1 << 8, 1 << 27] {
        assert!(fault(3, md, spread, LIMUPOFF).contains("the spread spectrum of PLL0"));
    }
}

/// ES 3.29: "For Fref ≥ 20 MHz: Software must wait at least (500us +
/// 400/Fref)". Table 131: "The lock signal is only reliable between fref: 100
/// kHz to 20 MHz."
#[test]
fn lock_stays_0_with_a_reference_outside_100_khz_to_20_mhz() {
    let mut b = on_crystal(24_000_000);
    configure(&mut b, PLL1, 1, (1, 12, 1), CLKEN | bandwidth(9, 4));
    b.write(PDRUNCFGCLR0, PLL1.power);
    b.wait(Time::from_us(517)).unwrap();
    assert_eq!(b.read(PLL1.stat), 0);
    b.write(MAINCLKSELB, 2);
    assert_eq!(b.hz(), 144_000_000);
    // 12 MHz / 125 = 96 kHz, and / 120 = 100 kHz.
    for (n, lock) in [(125, 0), (120, 1)] {
        let mut b = on_fro();
        configure(&mut b, PLL1, 0, (n, 3_000, 2), bandwidth(2, 31));
        b.write(PDRUNCFGCLR0, PLL1.power);
        b.wait(Time::from_us(5_000)).unwrap();
        assert_eq!(b.read(PLL1.stat), lock);
    }
}

/// ES 3.29: "If the PLL lock detector status bit is 0 but the wait time
/// duration ... is completed, the PLL is stable."
#[test]
fn a_pll_whose_lock_bit_fails_is_stable_after_the_same_time() {
    for pll in [PLL0, PLL1] {
        let mut b = Bench::with(config().pll_lock_fails(true));
        b.write(FMCCR, 11 << 12 | 0x1A);
        configure(&mut b, pll, 0, (1, 25, 1), CLKEN | bandwidth(15, 7));
        b.write(PDRUNCFGCLR0, pll.power);
        b.wait(Time::from_us(534)).unwrap();
        assert_eq!(b.read(pll.stat), 0);
        b.write(MAINCLKSELB, pll.main);
        assert_eq!(b.hz(), 150_000_000);
    }
}

/// Table 67: PLL0 is a source of a CTIMER, without PLL0CLKDIV, which is halted
/// here, and up to the 150 MHz of the system clock.
#[test]
fn pll0_clocks_a_timer() {
    const CTIMER0: u32 = 0x4000_8000;
    let mut b = on_fro();
    b.write(SYSCON + 0x224, 1 << 26);
    b.write(SYSCON + 0x26C, 1);
    // 12 MHz x 25 / 2.
    configure(&mut b, PLL0, 0, (1, 25, 1), CLKEN | bandwidth(15, 7));
    b.write(PDRUNCFGCLR0, PLL0.power);
    b.wait(Time::from_us(600)).unwrap();
    b.write(CTIMER0 + 0x04, 1);
    b.wait(Time::from_us(100)).unwrap();
    assert!(b.read(CTIMER0 + 0x08).abs_diff(15_000) < 30);
    assert_eq!(b.findings(), []);
}

/// Section 4.6.6.2.2: "While in PLL power-down mode, the lock output will be
/// low", and new divider values "will be used when the PLL power-down state is
/// exited". Table 311: PDEN_PLL0_SSCG is PLL0's too.
#[test]
fn a_pll_takes_new_dividers_when_it_is_powered_up_again() {
    let mut b = on_fro();
    configure(&mut b, PLL0, 0, (1, 25, 1), CLKEN | bandwidth(15, 7));
    b.write(PDRUNCFGCLR0, PLL0.power);
    b.wait(Time::from_us(600)).unwrap();
    assert_eq!(b.read(PLL0.stat), 1);
    assert!(b.refusal(PLL0.pdec, 2).contains("a change of a PLL"));
    b.write(PDRUNCFGSET0, PLL0.power);
    assert_eq!(b.read(PLL0.stat), 0);
    assert!(b.refusal(MAINCLKSELB, 1).contains("powered down"));
    b.write(PLL0.pdec, 2);
    b.write(PDRUNCFGCLR0, 1 << 9);
    b.wait(Time::from_us(600)).unwrap();
    assert_eq!(b.read(PLL0.stat), 0);
    b.write(PDRUNCFGCLR0, 1 << 23);
    b.wait(Time::from_us(600)).unwrap();
    assert_eq!(b.read(PLL0.stat), 1);
    b.write(MAINCLKSELB, 1);
    assert_eq!(b.hz(), 75_000_000);
}

/// Tables 121 and 130: CLKEN.
#[test]
fn a_pll_that_the_system_runs_from_has_to_go_on() {
    let mut b = on_crystal(16_000_000);
    configure(&mut b, PLL1, 1, (8, 150, 1), bandwidth(53, 31));
    b.write(PDRUNCFGCLR0, PLL1.power);
    b.wait(Time::from_us(701)).unwrap();
    assert!(b.refusal(MAINCLKSELB, 2).contains("without CLKEN"));
    b.write(PLL1.ctrl, CLKEN | bandwidth(53, 31));
    b.write(MAINCLKSELB, 2);
    for (addr, value) in [
        (PLL1.ctrl, bandwidth(53, 31)),
        (PLL1.source, 0),
        (PDRUNCFGSET0, PLL1.power),
        // Its input, the crystal.
        (PDRUNCFGSET0, 1 << 8),
        (CLOCK_CTRL, 0),
    ] {
        b.refusal(addr, value);
    }
    assert_eq!(b.hz(), 150_000_000);
}

#[test]
fn a_reset_powers_the_plls_down_and_clears_their_registers() {
    let mut b = on_fro();
    for pll in [PLL0, PLL1] {
        configure(&mut b, pll, 0, (1, 25, 1), CLKEN | bandwidth(15, 7));
        b.write(PDRUNCFGCLR0, pll.power);
    }
    b.wait(Time::from_us(600)).unwrap();
    b.write(MAINCLKSELB, 1);
    b.0.reset(Reset::Software).unwrap();
    for pll in [PLL0, PLL1] {
        assert_eq!(
            [pll.source, pll.ctrl, pll.stat, pll.ndec].map(|addr| b.read(addr)),
            [7, 0, 0, 0]
        );
    }
    assert_eq!(b.hz(), 12_000_000);
}
