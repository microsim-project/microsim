//! Tests of the clock security system of the HSE on the STM32U545, on the whole
//! chip: RM0456 rev 7 sections 11.4.11 and 11.8.1.

use microsim_arm::nvic::NMI_LINE;
use microsim_asm::thumb_asm;
use microsim_core::Lines;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Wave};
use microsim_loader::{EM_ARM, elf_parse};

use super::hse_tests::{CR, MHZ, clock, range_set, with_clock, with_crystal};
use super::kernels::tests::{APB1ENR2, FDCAN1EN};
use super::pll::{PEN, REN};
use super::tests::{one_wait_state, pass, read, refusal, write};
use super::*;
use crate::stm32u545::Standalone;
use crate::timer::{BIE, BIF, BKE, MOE, SBIF, reg as tim};

const RCC: u32 = 0x4602_0C00;
const FLASH_ACR: u32 = 0x4002_2000;
const PWR_VOSR: u32 = 0x4602_080C;
const GPIOA: u32 = 0x4202_0000;
/// PWR_VOSR's BOOSTRDY and BOOSTEN.
const BOOSTRDY: u32 = 1 << 14;
const BOOSTEN: u32 = 1 << 18;

/// Does nothing, for ever. The NMI's handler counts in r7, and writes r5 to
/// where r6 points, if anywhere.
const FIRMWARE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main, nmi
        .thumb_func
    main:
        nop
        b main
        .thumb_func
    nmi:
        adds r7, #1
        cbz r6, 1f
        str r5, [r6]
        dsb
    1:
        bx lr
    "
);

/// The chip with a crystal on the HSE, and U2, which can short OSC_IN to
/// ground, or whose clock on OSC_IN can stop.
struct Failing {
    mcu: Standalone,
    driver: DriverId,
}

impl Failing {
    /// With a crystal of `hz`, which is on and ready, with `cr` in RCC_CR.
    #[track_caller]
    fn crystal(hz: u64, cr: u32) -> Failing {
        let mut s = Failing::off(hz);
        s.start(cr);
        s
    }

    /// With a crystal of `hz`, and the HSE off.
    fn off(hz: u64) -> Failing {
        let mut mcu = with_crystal(hz);
        mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
        let (rails, net) = (mcu.rails, mcu.pad("PH0").unwrap());
        let mut u2 = mcu.sim.component_build("U2", None).on(rails);
        let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
        Failing { mcu, driver }
    }

    /// Switch the HSE on, with `cr` in RCC_CR, and wait until it is ready.
    #[track_caller]
    fn start(&mut self, cr: u32) {
        write(&mut self.mcu, reg::CR, CR | HSEON | cr).unwrap();
        self.pass(1100);
        assert_ne!(self.read(reg::CR) & HSERDY, 0);
    }

    /// Have the HSE be SYSCLK.
    #[track_caller]
    fn on_hse(mut self) -> Failing {
        let old = self.read(reg::CFGR1);
        write(&mut self.mcu, reg::CFGR1, old | HSE).unwrap();
        assert_eq!(self.read(reg::CFGR1), old | HSE << 2 | HSE);
        self
    }

    /// Let `us` microseconds pass.
    #[track_caller]
    fn pass(&mut self, us: u64) {
        pass(&mut self.mcu, Time::from_us(us));
    }

    fn read(&mut self, offset: u32) -> u32 {
        read(&mut self.mcu, offset)
    }

    /// Short OSC_IN to ground, and let 10 µs pass.
    #[track_caller]
    fn fail(&mut self) {
        self.mcu.sim.drive(self.driver, Drive::Low);
        self.pass(10);
    }

    /// The fault as OSC_IN is shorted to ground.
    #[track_caller]
    fn fault(&mut self) -> String {
        self.mcu.sim.drive(self.driver, Drive::Low);
        let until = self.mcu.sim.now() + Time::from_us(1);
        self.mcu.advance_to(until).unwrap_err().to_string()
    }

    fn requests(&mut self) -> Lines {
        *self.mcu.chip.io.interrupts(self.mcu.cycles())
    }
}

/// RM0456 rev 7 section 11.8.1: CSSON "is set only and is cleared by reset".
#[test]
fn csson_stays_set_until_a_reset() {
    let mut s = Failing::off(8 * MHZ);
    write(&mut s.mcu, reg::CR, CR | CSSON).unwrap();
    write(&mut s.mcu, reg::CR, CR).unwrap();
    assert_eq!(s.read(reg::CR), CR | CSSON);
    s.mcu.reset(Reset::Software).unwrap();
    assert_eq!(s.read(reg::CR), CR);
}

/// RM0456 rev 7 section 11.4.11: "the HSE oscillator is automatically
/// disabled", and if it is the system clock, "a detected failure causes a
/// switch of the system clock to the MSIS". Section 11.8.6: the hardware
/// configures SW too.
#[test]
fn a_failed_hse_leaves_the_chip_on_the_msis() {
    let mut s = Failing::crystal(12 * MHZ, CSSON).on_hse();
    assert_eq!(s.mcu.chip.clock().hz(), 12 * MHZ);
    s.fail();
    assert_eq!((s.read(reg::CFGR1), s.read(reg::CR)), (0, CR | CSSON));
    assert_eq!(s.read(reg::CIFR), CSSF);
    assert_eq!(s.mcu.chip.clock().hz(), 4 * MHZ);
}

/// RM0456 rev 7 section 11.8.6: with STOPWUCK the HSI16 is the "CSS backup
/// clock", and STOPKERWUCK keeps MSIK from starting too. Section 11.8.1: HSION
/// is set by hardware "in case of failure of the HSE crystal oscillator". The
/// chip runs once the HSI16 is ready.
#[test]
fn a_failed_hse_starts_the_hsi16_with_stopwuck() {
    for (kernel, msik) in [(0, MSIKON | MSIKRDY), (STOPKERWUCK, 0)] {
        let mut s = Failing::crystal(16 * MHZ, CSSON);
        range_set(&mut s.mcu, 3);
        write(&mut s.mcu, reg::CFGR1, STOPWUCK | kernel).unwrap();
        let mut s = s.on_hse();
        write(&mut s.mcu, reg::CR, HSEON).unwrap();
        s.pass(10);
        assert_eq!(s.read(reg::CR), HSEON | HSERDY | CSSON);
        let (cycles, failed) = (s.mcu.cycles(), s.mcu.now());
        s.fail();
        assert_eq!(s.read(reg::CR), HSION | HSIRDY | CSSON | msik);
        assert_eq!(s.read(reg::CFGR1), STOPWUCK | kernel | HSI16 << 2 | HSI16);
        assert_eq!(s.mcu.chip.clock().hz(), 16 * MHZ);
        // DS14216 rev 5 table 82: tsu(HSI16) is 2.5 µs, typical.
        let ran = Time::from_ps(62_500 * (s.mcu.cycles() - cycles));
        let stood = s.mcu.now() - failed - ran;
        let expected = Time::from_ns(2400)..=Time::from_ns(2700);
        assert!(expected.contains(&stood), "it stood still for {stood}");
    }
}

/// RM0456 rev 7 section 11.4.11: "If the HSE clock (divided or not) is the
/// clock entry of the PLL used as system clock when the failure occurs, the PLL
/// is disabled too."
#[test]
fn a_failed_hse_takes_pll1_with_it() {
    let mut s = Failing::crystal(16 * MHZ, CSSON);
    range_set(&mut s.mcu, 1);
    write(&mut s.mcu, reg::PLL1CFGR, FROM_HSE | 1 << 8 | 1 << 12 | REN).unwrap();
    write(&mut s.mcu, reg::PLL1DIVR, 1 << 24 | 1 << 16 | 1 << 9 | 19).unwrap();
    s.mcu.write(PWR_VOSR, Size::Word, 0b11 << 16 | BOOSTEN).unwrap();
    s.mcu.write(FLASH_ACR, Size::Word, 4).unwrap();
    s.pass(100);
    write(&mut s.mcu, reg::CR, CR | HSEON | PLL1ON).unwrap();
    write(&mut s.mcu, reg::CFGR1, PLL1).unwrap();
    s.pass(100);
    assert_eq!(s.read(reg::CFGR1), PLL1 << 2 | PLL1);
    let ready = |s: &mut Failing| s.mcu.read(PWR_VOSR, Size::Word).unwrap() & (BOOSTEN | BOOSTRDY);
    assert_eq!(ready(&mut s), BOOSTEN | BOOSTRDY);
    s.fail();
    assert_eq!((s.read(reg::CFGR1), s.read(reg::CR)), (0, CR | CSSON));
    assert_eq!(s.mcu.chip.clock().hz(), 4 * MHZ);
    // The booster has lost its clock.
    assert_eq!(ready(&mut s), BOOSTEN);
}

/// RM0456 rev 7 section 11.4.11 has SYSCLK switch only if it depends on the
/// HSE. PLL1 on the MSIS runs on.
#[test]
fn an_hse_that_clocks_nothing_fails_alone() {
    for sysclk in [0, PLL1] {
        let mut s = Failing::crystal(16 * MHZ, CSSON);
        one_wait_state(&mut s.mcu);
        range_set(&mut s.mcu, 3);
        write(&mut s.mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
        write(&mut s.mcu, reg::PLL1DIVR, 3 << 24 | 1 << 16 | 1 << 9 | 39).unwrap();
        write(&mut s.mcu, reg::CR, CR | HSEON | PLL1ON).unwrap();
        s.pass(100);
        write(&mut s.mcu, reg::CFGR1, sysclk).unwrap();
        s.pass(10);
        let hz = s.mcu.chip.clock().hz();
        s.fail();
        assert_eq!(s.read(reg::CR), CR | CSSON | PLL1ON | PLL1RDY);
        assert_eq!((s.read(reg::CFGR1), s.read(reg::CIFR)), (sysclk << 2 | sysclk, CSSF));
        assert_eq!(s.mcu.chip.clock().hz(), hz);
    }
}

/// RM0456 rev 7 section 11.4.11: "the HSE oscillator is automatically
/// disabled". HSERDY does not wait for six cycles, 1.5 µs, of a clock that has
/// stopped.
#[test]
fn hserdy_drops_with_the_failure() {
    let mut s = Failing::crystal(4 * MHZ, CSSON);
    s.mcu.sim.drive(s.driver, Drive::Low);
    s.pass(1);
    assert_eq!(s.read(reg::CR) & (HSEON | HSERDY), 0);
}

/// RM0456 rev 7 does not say what a PLL does that loses its input and is not
/// SYSCLK.
#[test]
fn a_failure_of_an_hse_that_clocks_another_pll_is_a_fault() {
    let mut s = Failing::crystal(16 * MHZ, CSSON);
    range_set(&mut s.mcu, 3);
    write(&mut s.mcu, reg::PLL2CFGR, FROM_HSE | 1 << 8 | PEN).unwrap();
    write(&mut s.mcu, reg::PLL2DIVR, 3 << 24 | 1 << 16 | 3 << 9 | 19).unwrap();
    write(&mut s.mcu, reg::CR, CR | HSEON | PLL2ON).unwrap();
    assert!(s.fault().contains("the HSE while it clocks a PLL that is not SYSCLK"));
}

/// Nor does it say what the FDCAN does that loses its kernel clock.
#[test]
fn a_failure_of_an_hse_that_clocks_the_fdcan_is_a_fault() {
    let mut s = Failing::crystal(16 * MHZ, CSSON);
    write(&mut s.mcu, APB1ENR2, FDCAN1EN).unwrap();
    assert!(s.fault().contains("the HSE while it is the kernel clock of the FDCAN"));
}

/// RM0456 rev 7 does not say what MCO does as the HSE that it carries fails, so
/// nobody knows its level then.
#[test]
fn mco_loses_an_hse_that_fails() {
    let mut s = Failing::crystal(16 * MHZ, CSSON);
    write(&mut s.mcu, reg::CFGR1, outputs::HSE_OUT << 24).unwrap();
    // PA8 on AF0.
    let clocks = s.read(reg::AHB2ENR1);
    write(&mut s.mcu, reg::AHB2ENR1, clocks | 1).unwrap();
    let moder = s.mcu.read(GPIOA, Size::Word).unwrap();
    s.mcu.write(GPIOA, Size::Word, moder & !(0b11 << 16) | 0b10 << 16).unwrap();
    s.pass(1);
    let wave = |s: &Failing| s.mcu.nets().wave(s.mcu.pad("PA8").unwrap());
    assert!(wave(&s).clock().is_some());
    s.fail();
    assert_eq!(wave(&s), Wave::Steady(Level::Unknown));
}

/// RM0456 rev 7 section 11.4.11: the CSSI "is linked to the Cortex-M33 NMI",
/// which "is executed indefinitely unless CSSI bit is cleared", by CSSC.
#[test]
fn a_failed_hse_requests_the_nmi_until_cssc() {
    let mut s = Failing::crystal(8 * MHZ, CSSON);
    assert_eq!((s.requests(), s.mcu.cpu.r[7]), (Lines::NONE, 0));
    s.fail();
    assert_eq!(s.requests(), Lines::line(NMI_LINE));
    let entries = s.mcu.cpu.r[7];
    assert!(entries > 0);
    s.pass(10);
    assert!(s.mcu.cpu.r[7] > entries);
    write(&mut s.mcu, reg::CICR, READY_FLAGS).unwrap();
    s.pass(1);
    assert_eq!((s.read(reg::CIFR), s.requests()), (CSSF, Lines::line(NMI_LINE)));
    // Now the handler clears it.
    (s.mcu.cpu.r[5], s.mcu.cpu.r[6]) = (CSSF, RCC + reg::CICR);
    s.pass(10);
    let entries = s.mcu.cpu.r[7];
    assert_eq!((s.read(reg::CIFR), s.requests()), (0, Lines::NONE));
    s.pass(10);
    assert_eq!(s.mcu.cpu.r[7], entries);
}

/// RM0456 rev 7 tables 543 and 582: the clock security system is a system break
/// of TIM1, TIM8 and TIM15 to TIM17, "always enabled". Figures 556 and 711: it
/// joins the other breaks before BKE, after which BIF is, and sets SBIF before
/// that. Only TIM1 and TIM8 have SBIF in TIMx_SR (section 54.6.5).
#[test]
fn a_failed_hse_is_a_break_of_the_timers() {
    for (timer, enable, flag) in [
        (0x4001_2C00, 11, SBIF),
        (0x4001_3400, 13, SBIF),
        (0x4001_4000, 16, 0),
        (0x4001_4400, 17, 0),
        (0x4001_4800, 18, 0),
    ] {
        for (bke, sr, moe) in [(BKE, BIF, 0), (0, 0, MOE)] {
            let mut s = Failing::crystal(8 * MHZ, CSSON);
            write(&mut s.mcu, reg::APB2ENR, 1 << enable).unwrap();
            // No BKIN.
            for (offset, value) in [(tim::AF1, 0), (tim::DIER, BIE), (tim::BDTR, bke | MOE)] {
                s.mcu.write(timer + offset, Size::Word, value).unwrap();
            }
            s.pass(5);
            let state = |s: &mut Failing| {
                let [sr, bdtr] =
                    [tim::SR, tim::BDTR].map(|reg| s.mcu.read(timer + reg, Size::Word).unwrap());
                (sr & (SBIF | BIF), bdtr & MOE)
            };
            assert_eq!(state(&mut s), (0, MOE), "{timer:#x}");
            s.fail();
            assert_eq!(state(&mut s), (sr | flag, moe), "{timer:#x}");
            // SBIF keeps MOE from being set, but does not clear it.
            s.mcu.write(timer + tim::BDTR, Size::Word, bke | MOE).unwrap();
            assert_eq!(state(&mut s), (sr | flag, moe), "{timer:#x}");
            let has_interrupt = s.requests() != Lines::line(NMI_LINE);
            assert_eq!(has_interrupt, sr | flag != 0, "{timer:#x}");
        }
    }
}

/// RM0456 rev 7 section 54.3.17: "The break inputs are active on level", so
/// that MOE stays clear until CSSC. Section 54.6.5: SBIF "must be reset to
/// re-start PWM operation", and can be cleared "if the system break input is
/// not active".
#[test]
fn the_break_ends_with_cssc_and_sbif() {
    const TIM1: u32 = 0x4001_2C00;
    let mut s = Failing::crystal(8 * MHZ, CSSON);
    write(&mut s.mcu, reg::APB2ENR, 1 << 11).unwrap();
    s.mcu.write(TIM1 + tim::AF1, Size::Word, 0).unwrap();
    s.mcu.write(TIM1 + tim::BDTR, Size::Word, BKE | MOE).unwrap();
    s.pass(5);
    s.fail();
    for (cssc, sr, flags, moe) in
        [(0, 0, SBIF | BIF, 0), (CSSF, !0, SBIF | BIF, 0), (0, !SBIF, BIF, MOE), (0, 0, 0, MOE)]
    {
        write(&mut s.mcu, reg::CICR, cssc).unwrap();
        s.pass(5);
        s.mcu.write(TIM1 + tim::SR, Size::Word, sr).unwrap();
        s.mcu.write(TIM1 + tim::BDTR, Size::Word, BKE | MOE).unwrap();
        s.pass(5);
        let sr = s.mcu.read(TIM1 + tim::SR, Size::Word).unwrap();
        let bdtr = s.mcu.read(TIM1 + tim::BDTR, Size::Word).unwrap();
        assert_eq!((sr & (SBIF | BIF), bdtr & MOE), (flags, moe));
    }
}

/// RM0456 rev 7 section 11.8.1: "the clock detector is enabled by hardware when
/// the HSE oscillator is ready". Firmware can switch it on again once the short
/// is gone.
#[test]
fn an_hse_that_is_switched_on_again_is_watched_again() {
    let mut s = Failing::crystal(8 * MHZ, CSSON);
    for _ in 0..2 {
        s.fail();
        assert_eq!(s.read(reg::CIFR), CSSF);
        write(&mut s.mcu, reg::CICR, CSSF).unwrap();
        s.mcu.sim.drive(s.driver, Drive::HighZ);
        s.start(0);
        assert_eq!(s.read(reg::CIFR), 0);
    }
}

/// RM0456 rev 7 section 11.4.11: "the clock detector is enabled after the HSE
/// oscillator wake-up time". What a crystal that stops does to the chip without
/// it, no document says.
#[test]
fn a_crystal_that_stops_unwatched_is_a_fault() {
    let what = "an HSE crystal that something stops, without the clock security system";
    assert!(Failing::crystal(8 * MHZ, 0).fault().contains(what));
    let mut s = Failing::off(8 * MHZ);
    write(&mut s.mcu, reg::CR, CR | HSEON | CSSON).unwrap();
    s.pass(900);
    assert!(s.fault().contains(what));
}

/// RM0456 rev 7 section 11.4.11: the detector is "disabled when this oscillator
/// is stopped".
#[test]
fn a_short_on_an_hse_that_is_off_is_nothing() {
    let mut s = Failing::crystal(8 * MHZ, CSSON);
    write(&mut s.mcu, reg::CR, CR).unwrap();
    s.fail();
    assert_eq!(s.read(reg::CIFR), 0);
}

/// RM0456 rev 7 section 11.4.1: a clock on OSC_IN is the HSE too. One that
/// stops is a failure, and one that changes is refused, as nothing says what is
/// detected then.
#[test]
fn a_bypassed_hse_fails_as_its_clock_stops() {
    let bypassed = || {
        let (mut mcu, driver) = with_clock(8 * MHZ);
        mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
        write(&mut mcu, reg::CR, CR | HSEBYP | HSEON | CSSON).unwrap();
        pass(&mut mcu, Time::from_us(1));
        Failing { mcu, driver }.on_hse()
    };
    let mut s = bypassed();
    s.fail();
    assert_eq!((s.read(reg::CIFR), s.read(reg::CFGR1)), (CSSF, 0));
    assert_eq!(s.read(reg::CR), CR | HSEBYP | CSSON);
    assert_eq!(s.mcu.chip.clock().hz(), 4 * MHZ);
    let mut s = bypassed();
    s.mcu.sim.drive(s.driver, clock(9 * MHZ));
    let until = s.mcu.sim.now() + Time::from_us(1);
    let fault = s.mcu.advance_to(until).unwrap_err().to_string();
    assert!(fault.contains("a change of the clock on the HSE's pin"), "{fault}");
}

/// RM0456 rev 7 section 11.8.6: STOPWUCK "must not be modified when the CSS is
/// enabled by CSSON in RCC_CR, and the system clock is HSE (SWS = 10) or a
/// switch on HSE is requested (SW = 10)".
#[test]
fn stopwuck_stays_while_the_css_watches_sysclk() {
    let what = "a change of RCC_CFGR1's STOPWUCK with RCC_CR's CSSON set and the HSE as SYSCLK";
    let mut s = Failing::crystal(8 * MHZ, CSSON);
    write(&mut s.mcu, reg::CFGR1, STOPWUCK).unwrap();
    assert_eq!(write(&mut s.mcu, reg::CFGR1, HSE), refusal(what));
    let mut s = s.on_hse();
    assert_eq!(write(&mut s.mcu, reg::CFGR1, HSE), refusal(what));
    assert_eq!(write(&mut s.mcu, reg::CFGR1, 0), refusal(what));
    let mut s = Failing::crystal(8 * MHZ, 0).on_hse();
    write(&mut s.mcu, reg::CFGR1, STOPWUCK | HSE).unwrap();
}
