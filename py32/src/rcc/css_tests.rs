//! Tests of the clock security system, on whole chips.
//!
//! RM is the PY32F030 Reference Manual V1.6, and RM040 the PY32F040's V0.2.

use microsim_arm::mcu::NMI_LINE;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Square};
use microsim_core::units::Frequency;
use microsim_loader::Segment;

use super::*;
use crate::testing::{Bench, HSE_PADS, crystal_add};
use crate::{py32f030, py32f040};

const BASE: u32 = 0x4002_1000;
const MHZ: u64 = 1_000_000;
const CSSF: u32 = CSSC;
/// RCC's interrupt line: RM table 12-1.
const RCC_IRQ: u32 = 4;
const TIM1: u32 = 0x4001_2C00;
/// TIM1_SR's BIF, and TIM1_BDTR's BKE and MOE.
const BIF: u32 = 1 << 7;
const BKE: u32 = 1 << 12;
const MOE: u32 = 1 << 15;

/// The stack's top, the reset vector and the NMI's, both of which run `wfi` and
/// `b` back to it.
const SLEEPS: [u32; 4] = [0x2000_1000, 0x0800_000D, 0x0800_000D, 0xE7FD_BF30];
/// Sets SLEEPDEEP in the SCR and sleeps: `ldr r0, =0xE000ED10`, `movs r1, #4`,
/// `str r1, [r0]`, `wfi`, `b .`.
const STOPS: [u32; 6] =
    [0x2000_1000, 0x0800_0009, 0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];

fn load(b: &mut Bench, words: &[u32]) {
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
}

/// A chip with a crystal of 24 MHz on the HSE, ports A, B and F clocked, and
/// U2, which can short OSC_IN to ground.
struct Shorted {
    b: Bench,
    short: DriverId,
}

impl Shorted {
    fn new(config: py32f030::Config, ecscr: u32) -> Shorted {
        let mut b = Bench::with(config, BASE);
        load(&mut b, &SLEEPS);
        b.set(0x34, 1 << 5 | 0b11);
        let ends = HSE_PADS.map(|pad| b.mcu.pad(pad).unwrap());
        crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 24 * MHZ, Some(Time::from_us(500)));
        b.set(ECSCR, ecscr);
        let mut u2 = b.mcu.sim.component_build("U2", None).on(b.mcu.rails);
        let short = u2.driver_add(ends[0], Electrical::PLACEHOLDER);
        Shorted { b, short }
    }

    /// The HSE on and ready, with `cr` and the HSI.
    #[track_caller]
    fn on(mut self, cr: u32) -> Shorted {
        self.b.set(CR, HSION | HSEON | cr);
        self.run(600);
        assert_ne!(self.b.read(CR) & HSERDY, 0);
        self
    }

    /// Let `us` microseconds pass.
    #[track_caller]
    fn run(&mut self, us: u64) {
        let until = self.b.mcu.now() + Time::from_us(us);
        assert_eq!(self.b.mcu.advance_to(until), Ok(Stop::Deadline));
    }

    /// Clock a timer by bit `enable` of RCC_APBENR2, with a high BKIN on the
    /// `pin` that alternate function `af` gives it, and set MOE and BKE.
    #[track_caller]
    fn break_start(&mut self, (timer, enable, pad, af): (u32, u32, &str, u32)) {
        let pin: u32 = pad[2..].parse().unwrap();
        let port = if pad.starts_with("PA") { 0x5000_0000 } else { 0x5000_0400 };
        let (afr, lane) = (port + 0x20 + pin / 8 * 4, pin % 8 * 4);
        self.b.mcu.write(afr, Size::Word, af << lane).unwrap();
        let moder = self.b.mcu.read(port, Size::Word).unwrap();
        self.b.mcu.write(port, Size::Word, moder & !(1 << (2 * pin))).unwrap();
        let (net, rails) = (self.b.mcu.pad(pad).unwrap(), self.b.mcu.rails);
        let mut u3 = self.b.mcu.sim.component_build("U3", None).on(rails);
        let bkin = u3.driver_add(net, Electrical::PLACEHOLDER);
        self.b.mcu.sim.drive(bkin, Drive::High);
        self.b.or(BASE + 0x40, 1 << enable);
        self.b.mcu.write(timer + 0x44, Size::Word, BKE | MOE).unwrap();
        self.run(5);
    }

    fn fail(&mut self) {
        self.b.mcu.sim.drive(self.short, Drive::Low);
    }

    /// The fault as the crystal is shorted.
    #[track_caller]
    fn faults(&mut self) -> String {
        self.fail();
        let until = self.b.mcu.now() + Time::from_us(1);
        self.b.mcu.advance_to(until).unwrap_err().to_string()
    }

    fn hz(&self) -> u64 {
        self.b.mcu.chip.clock().hz()
    }
}

fn f030() -> Shorted {
    Shorted::new(py32f030::Config::new(py32f030::device()), ECSCR_RESET | 0b11 << 2)
}

/// RM section 8.6.1: HSE_CSSON is "RS", and "can only be set and cleared by
/// reset".
#[test]
fn csson_stays_set_until_a_reset() {
    let mut b = Bench::new(BASE);
    b.set(CR, HSION | CSSON).set(CR, HSION);
    assert_eq!(b.read(CR), HSION | HSIRDY | CSSON);
    b.system_reset();
    assert_eq!(b.read(CR), HSION | HSIRDY);
}

/// RM section 8.3: "the HSE oscillator is automatically disable", and "a
/// detected failure cause a switch of the system clock to the HSI oscillator".
/// Section 8.6.3: the hardware sets SW to HSISYS on a failure of the HSE.
#[test]
fn a_failed_hse_leaves_the_chip_on_the_hsi() {
    let mut s = f030().on(CSSON);
    s.b.set(CFGR, HSE);
    s.run(1);
    assert_eq!((s.b.read(CFGR), s.hz()), (HSE << 3 | HSE, 24 * MHZ));
    s.fail();
    s.run(1);
    assert_eq!((s.b.read(CFGR), s.hz()), (0, 8 * MHZ));
    assert_eq!(s.b.read(CR), HSION | HSIRDY | CSSON);
    assert_eq!(s.b.read(CIFR), CSSF);
}

/// RM section 8.3: with the PLL as the system clock and the HSE as its input,
/// "the PLL will also disabled".
#[test]
fn a_failed_hse_takes_the_pll_with_it() {
    let mut s = f030().on(CSSON);
    // One wait state: RM section 4.8.1.
    s.b.mcu.write(0x4002_2000, Size::Word, 1).unwrap();
    s.b.set(PLLCFGR, PLLSRC).or(BASE + CR, PLLON);
    s.run(1000);
    s.b.set(CFGR, PLL);
    s.run(1);
    assert_eq!((s.b.read(CFGR), s.hz()), (PLL << 3 | PLL, 48 * MHZ));
    s.fail();
    s.run(1);
    assert_eq!((s.b.read(CFGR), s.hz()), (0, 8 * MHZ));
    assert_eq!(s.b.read(CR), HSION | HSIRDY | CSSON);
}

/// RM section 8.3 switches the system clock "if the HSE oscillator is used
/// directly or indirectly" as it. The PLL on the HSI runs on.
#[test]
fn an_hse_that_clocks_nothing_fails_alone() {
    let mut s = f030().on(CSSON);
    let hsi_24_mhz = s.b.mcu.read(0x1FFF_0F10, Size::Word).unwrap() & 0xFFFF;
    let lsi_trim = s.b.read(ICSCR) & ICSCR_FIELDS.lsi_trim;
    s.b.set(ICSCR, hsi_24_mhz | lsi_trim);
    s.b.or(BASE + CR, PLLON);
    s.run(1000);
    s.fail();
    s.run(1);
    assert_eq!(s.b.read(CR), HSION | HSIRDY | CSSON | PLLON | PLLRDY);
    assert_eq!(s.b.read(CIFR), CSSF);
}

/// RM section 8.6.1: HSION is set by hardware "when the HSE is used as the
/// system clock and fails". The chip runs once the HSI is ready.
#[test]
fn a_failed_hse_starts_the_hsi() {
    let mut s = f030().on(CSSON);
    s.b.set(CFGR, HSE);
    s.run(1);
    s.b.set(CR, HSEON | CSSON);
    s.run(10);
    assert_eq!(s.b.read(CR) & (HSION | HSIRDY), 0);
    let cycle = s.b.mcu.cycles();
    let failed = s.b.mcu.now();
    s.fail();
    s.run(20);
    assert_eq!((s.b.read(CR), s.hz()), (HSION | HSIRDY | CSSON, 8 * MHZ));
    let ran = Time::from_ns(125 * (s.b.mcu.cycles() - cycle));
    let stood = s.b.mcu.now() - failed - ran;
    assert!((Time::from_us(1)..=Time::from_us(5)).contains(&stood), "it stood still for {stood}");
}

/// RM section 8.3: "CSSI is linked to the Cortex-M0+ NMI", which is "executed
/// indefinitely unless the CSS interrupt pending bit is cleared" with CSSC.
#[test]
fn a_failed_hse_requests_the_nmi_until_cssc() {
    let mut s = f030().on(CSSON);
    let requests = |s: &Shorted| (s.b.requests(NMI_LINE), s.b.requests(RCC_IRQ));
    s.fail();
    assert_eq!(requests(&s), (false, false));
    s.run(1);
    assert_eq!(requests(&s), (true, false));
    s.b.set(CICR, READY_FLAGS | LSECSSC);
    s.run(1);
    assert_eq!((s.b.read(CIFR), requests(&s)), (CSSF, (true, false)));
    s.b.set(CICR, CSSC);
    s.run(1);
    assert_eq!((s.b.read(CIFR), requests(&s)), (0, (false, false)));
}

/// RM section 8.3: "a clock failure event is sent to the break input of" TIM1,
/// TIM16 and TIM17. RM040 section 8.3.1.1 adds TIM15. No bit of SYSCFG_CFGR2
/// connects it.
#[test]
fn a_failed_hse_is_a_break_of_the_timers() {
    let f040 = || Shorted::new(py32f030::Config::new(py32f040::device()), F040_ECSCR_RESET);
    let timers = [
        (TIM1, 11, "PA6", 2),
        (0x4001_4400, 17, "PB5", 2),
        (0x4001_4800, 18, "PB4", 5),
        (0x4001_4000, 16, "PA9", 0),
    ];
    for (chip, count) in [(f030 as fn() -> Shorted, 3), (f040, 4)] {
        for break_of in &timers[..count] {
            let timer = break_of.0;
            let mut s = chip().on(CSSON);
            let state = |s: &mut Shorted| {
                let sr = s.b.mcu.read(timer + 0x10, Size::Word).unwrap() & BIF;
                (sr, s.b.mcu.read(timer + 0x44, Size::Word).unwrap() & MOE)
            };
            s.break_start(*break_of);
            assert_eq!(state(&mut s), (0, MOE), "{timer:#x}");
            s.fail();
            s.run(5);
            assert_eq!(state(&mut s), (BIF, 0), "{timer:#x}");
        }
    }
}

/// The break is a level that ends with CSSC, so that MOE can be set again: RM
/// section 17.3.12, "The break inputs is acting on level".
#[test]
fn the_break_ends_with_cssc() {
    let mut s = f030().on(CSSON);
    s.break_start((TIM1, 11, "PA6", 2));
    s.fail();
    s.run(5);
    for (clear, moe) in [(0, 0), (CSSC, MOE)] {
        s.b.set(CICR, clear);
        s.run(5);
        s.b.mcu.write(TIM1 + 0x44, Size::Word, BKE | MOE).unwrap();
        s.run(5);
        assert_eq!(s.b.mcu.read(TIM1 + 0x44, Size::Word).unwrap() & MOE, moe);
    }
}

/// RM section 8.6.1: with CSSON the hardware detects failures "if HSE is
/// ready". Firmware can switch it on again once the short is gone.
#[test]
fn an_hse_that_is_switched_on_again_is_watched_again() {
    let mut s = f030().on(CSSON);
    for _ in 0..2 {
        s.fail();
        s.run(1);
        assert_eq!(s.b.read(CIFR), CSSF);
        s.b.set(CICR, CSSC);
        s.b.mcu.sim.drive(s.short, Drive::HighZ);
        s = s.on(0);
        assert_eq!(s.b.read(CIFR), 0);
    }
}

/// RM section 8.3: "the clock detection is enable after the HSE oscillator
/// startup delay". What a crystal that stops does to the chip without it, no
/// document says.
#[test]
fn a_crystal_that_stops_unwatched_is_a_fault() {
    let what = "an HSE crystal that something stops, without the clock security system";
    assert!(f030().on(0).faults().contains(what));
    let mut s = f030();
    s.b.set(CR, HSION | HSEON | CSSON);
    s.run(400);
    assert!(s.faults().contains(what));
}

/// With HSEON clear, the pins are the board's.
#[test]
fn a_short_on_an_hse_that_is_off_is_nothing() {
    let mut s = f030().on(CSSON);
    s.b.set(CR, HSION);
    s.fail();
    s.run(5);
    assert_eq!(s.b.read(CIFR), 0);
}

/// RM section 8.6.1: the hardware stops the HSE in Stop mode, so that nothing
/// is detected then. CSSON is only cleared by a reset.
#[test]
fn stop_mode_takes_the_hse_from_the_clock_security_system() {
    let mut s = f030().on(CSSON);
    load(&mut s.b, &STOPS);
    s.b.set(CR, HSION | HSEON);
    s.run(50);
    s.fail();
    s.run(50);
    assert_eq!(s.b.read(CR) & (HSEON | HSERDY | CSSON), CSSON);
    assert_eq!(s.b.read(CIFR), 0);
}

/// RM section 8.1.1: a clock on PF0 is the HSE too. One that stops is a
/// failure, and one that changes is refused, as nothing says what is detected
/// then.
#[test]
fn a_bypassed_hse_fails_as_its_clock_stops() {
    let clock = |hz| Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO));
    let bench = || {
        let mut b = Bench::new(BASE);
        load(&mut b, &SLEEPS);
        b.set(0x34, 1 << 5).set(ECSCR, ECSCR_RESET | 0b01 << 2);
        let net = b.mcu.pad("PF0").unwrap();
        let mut u2 = b.mcu.sim.component_build("U2", None).on(b.mcu.rails);
        let short = u2.driver_add(net, Electrical::PLACEHOLDER);
        b.mcu.sim.drive(short, clock(12 * MHZ));
        Shorted { b, short }
    };
    let mut s = bench().on(HSEBYP | CSSON);
    s.b.set(CFGR, HSE);
    s.run(1);
    assert_eq!(s.hz(), 12 * MHZ);
    s.fail();
    s.run(1);
    assert_eq!((s.b.read(CIFR), s.b.read(CFGR), s.hz()), (CSSF, 0, 8 * MHZ));
    let mut s = bench().on(HSEBYP | CSSON);
    s.b.mcu.sim.drive(s.short, clock(8 * MHZ));
    let until = s.b.mcu.now() + Time::from_us(1);
    let fault = s.b.mcu.advance_to(until).unwrap_err().to_string();
    assert!(fault.contains("a change of the clock on the HSE's pin"), "{fault}");
}
