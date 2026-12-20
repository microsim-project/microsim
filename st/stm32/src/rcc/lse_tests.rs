//! Tests of the LSE, on a whole STM32C031 whose core sleeps while the test
//! reads and writes registers at chosen cycles, as a debugger would.
//!
//! The board's crystal starts in 1 ms, 12 000 cycles at the 12 MHz HCLK after
//! reset. One LSE cycle is 30 517.578 ns, 366.2 HCLK cycles.

use microsim_arm::mcu::{Mcu, Standalone};
use microsim_asm::thumb_asm;
use microsim_core::chip::BuildError;
use microsim_core::sim::{Sim, Stop};
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::lse::Lse;
use crate::stm32c031::{Config, StartUp, device};
use crate::testing::in_u1;

const RCC: u32 = 0x4002_1000;
const IOPENR: u32 = 0x4002_1034;
const GPIOC_MODER: u32 = 0x5000_0800;
const EXTI: u32 = 0x4002_1800;
/// The crystal's start-up, in cycles at 12 MHz.
const START_UP: u64 = 12_000;

/// `peripheral` refusing something it does not model.
fn refused_by<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: peripheral.into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

fn refused<T>(what: &'static str) -> Result<T, Fault> {
    refused_by("RCC", what)
}

/// Sleeps in a WFI loop.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

/// A board with an LSE crystal that starts in 1 ms.
fn crystal() -> Config {
    Config::new(device()).start_up(StartUp::Skip).lse(Lse { start_up: Time::from_ms(1) })
}

struct Bench {
    mcu: Standalone,
}

fn bench(config: Config) -> Bench {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    Bench { mcu }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.run_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn csr1(&mut self) -> u32 {
        self.mcu.read(RCC + CSR1, Size::Word).unwrap()
    }

    fn write(&mut self, value: u32) -> Result<(), Fault> {
        self.mcu.write(RCC + CSR1, Size::Word, value)
    }

    fn lserdy(&mut self) -> bool {
        self.csr1() & LSERDY != 0
    }
}

/// A board without a crystal has no LSE to run, nor to clock the RTC with.
///
/// RM0490 rev 6 section 6.2.4: "The LSE crystal is a 32.768 kHz crystal or
/// ceramic resonator."
#[test]
fn the_lse_is_refused_on_a_board_without_a_crystal() {
    let mut b = bench(Config::new(device()).start_up(StartUp::Skip));
    let refusal = refused("the LSE on a board without an LSE crystal (RCC_CSR1 LSEON)");
    assert_eq!(b.write(LSEON), refusal);
    assert_eq!(
        b.write(RTCSEL_LSE | RTCEN),
        refused("the LSE as the RTC clock on a board without an LSE crystal (RCC_CSR1 RTCSEL)")
    );
    assert_eq!(b.csr1(), 0);
}

/// LSERDY rises at the crystal's start-up time after LSEON is set.
///
/// RM0490 rev 6 section 6.4.22, LSERDY: "Set and cleared by hardware to
/// indicate when the external 32 kHz oscillator is ready (stable)". DS13867
/// rev 4 table 40 note 3: tSU(LSE) "is the startup time measured from the
/// moment it is enabled (by software) to a stabilized 32.768 kHz oscillation
/// is reached".
#[test]
fn lserdy_rises_at_the_crystals_start_up_time_after_lseon() {
    let mut b = bench(crystal());
    b.at(100).write(LSEON).unwrap();
    b.at(100 + START_UP - 1);
    assert_eq!(b.csr1(), LSEON);
    b.at(100 + START_UP);
    assert_eq!(b.csr1(), LSEON | LSERDY);
}

/// LSERDY drops 6 LSE cycles, 183.1 µs or 2197.3 HCLK cycles, after LSEON is
/// cleared.
///
/// RM0490 rev 6 section 6.4.22: "After the LSEON bit is cleared, LSERDY goes
/// low after 6 external low-speed oscillator clock cycles."
#[test]
fn lserdy_drops_six_lse_cycles_after_lseon_is_cleared() {
    let mut b = bench(crystal());
    b.write(LSEON).unwrap();
    let stop = START_UP + 1000;
    b.at(stop).write(0).unwrap();
    b.at(stop + 2197);
    assert_eq!(b.csr1(), LSERDY);
    b.at(stop + 2198);
    assert_eq!(b.csr1(), 0);
}

/// Not settled: whether the oscillator starts again from the beginning when
/// LSEON is set before LSERDY drops. The model refuses it.
#[test]
fn setting_lseon_before_lserdy_drops_is_refused() {
    let mut b = bench(crystal());
    b.write(LSEON).unwrap();
    b.at(START_UP).write(0).unwrap();
    b.at(START_UP + 100);
    assert_eq!(b.write(LSEON), refused("setting RCC_CSR1's LSEON again before LSERDY drops"));
    b.at(START_UP + 2200).write(LSEON).unwrap();
}

/// LSEDRV is kept. It may be lowered while LSEON is set, but not raised.
///
/// RM0490 rev 6 section 6.2.4: "The LSE drive can be decreased to the lower
/// drive capability (LSEDRV cleared) when the LSE is ON. However, once
/// LSEDRV is selected, the drive capability can not be increased if LSEON is
/// set."
#[test]
fn lsedrv_may_be_lowered_but_not_raised_while_lseon_is_set() {
    let mut b = bench(crystal());
    b.write(LSEON | LSEDRV).unwrap();
    assert_eq!(b.csr1(), LSEON | LSEDRV);
    b.write(LSEON).unwrap();
    assert_eq!(b.csr1(), LSEON);
    let refusal =
        refused("raising RCC_CSR1's LSEDRV while LSEON is set, which section 6.2.4 rules out");
    assert_eq!(b.write(LSEON | LSEDRV), refusal);
    assert_eq!(b.csr1(), LSEON);
}

/// The LSE bypass needs a clock on OSCX_IN, which the model does not have.
///
/// RM0490 rev 6 section 6.2.4: "an external clock source must be provided".
#[test]
fn the_lse_bypass_is_refused() {
    let mut b = bench(crystal());
    let refusal = refused("the LSE bypass, a clock on OSCX_IN (RCC_CSR1 LSEBYP)");
    assert_eq!(b.write(LSEBYP), refusal);
    assert_eq!(b.write(LSEON | LSEBYP), refusal);
}

/// The LSE is in the RTC domain, so it runs on through a system reset, and a
/// power-on reset stops it.
///
/// RM0490 rev 6 section 6.1.3: "RTC domain reset only affects the LSE
/// oscillator, the RTC, and the RCC control/status register 1", and section
/// 6.4.22: "Any internal or external reset has no effect on these bits."
#[test]
fn the_lse_runs_on_through_a_system_reset_and_stops_at_power_on() {
    for cause in [Reset::External, Reset::Software, Reset::Watchdog] {
        let mut b = bench(crystal());
        b.at(100).write(LSEON).unwrap();
        b.at(500);
        b.mcu.reset(cause).unwrap();
        assert_eq!(b.csr1(), LSEON, "{cause:?}: still starting");
        b.at(100 + START_UP);
        assert!(b.lserdy(), "{cause:?}: started at 100, not again at the reset");
        b.mcu.reset(cause).unwrap();
        assert_eq!(b.csr1(), LSEON | LSERDY, "{cause:?}: runs on through the reset");
        b.mcu.reset(Reset::PowerOn).unwrap();
        assert_eq!(b.csr1(), 0, "{cause:?}");
    }
}

/// Not settled: what an RTC domain reset does to a running LSE, and to
/// LSERDY. The model refuses it.
///
/// RM0490 rev 6 section 6.1.3: the RTC domain reset "affects the LSE
/// oscillator".
#[test]
fn an_rtc_domain_reset_while_the_lse_runs_is_refused() {
    let mut b = bench(crystal());
    b.write(LSEON).unwrap();
    let refusal = refused("an RTC domain reset while the LSE runs or LSERDY is set");
    assert_eq!(b.write(RTCRST), refusal);
    b.at(START_UP).write(0).unwrap();
    assert_eq!(b.write(RTCRST), refusal, "LSERDY is still set");
    b.at(START_UP + 2200).write(RTCRST).unwrap();
    let refusal = refused("a write to RCC_CSR1's RTC domain bits while RTCRST holds it in reset");
    assert_eq!(b.write(RTCRST | LSEON), refusal);
}

/// RTCSEL selects the LSE as RTCCLK, and the RTC sees it.
///
/// RM0490 rev 6 section 6.4.22, RTCSEL: "01: LSE".
#[test]
fn rtcsel_selects_the_lse() {
    let mut b = bench(crystal());
    b.write(LSEON | RTCSEL_LSE | RTCEN).unwrap();
    assert_eq!(b.csr1(), LSEON | RTCSEL_LSE | RTCEN);
    let domain = b.mcu.chip.shared::<Shared>().rtc;
    assert_eq!((domain.source, domain.enabled), (Some(RtcClock::Lse), true));
}

/// The crystal takes OSCX_IN and OSCX_OUT, PC14 and PC15, so the board cannot
/// put them on its nets.
///
/// DS13867 rev 4 table 12 and figure 17. RM0490 rev 6 section 8.3.13: "the
/// oscillator takes control of its associated pins".
#[test]
fn a_board_net_on_a_crystal_pin_is_refused() {
    for pin in ["PC14", "PC15"] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let wire = sim.add_net("WIRE");
        let chip = Mcu::builder("U1", crystal()).connect(pin, wire).rails(rails);
        let Err(BuildError::Config { chip, why }) = chip.build(&mut sim) else {
            panic!("the chip was built with a net on {pin}");
        };
        assert_eq!(chip, "STM32C031C6T");
        assert_eq!(why, format!("a board net on {pin}, which the LSE crystal takes"));
    }
}

/// The C031's HSE and LSE share OSCX_IN and OSCX_OUT, so a board has at
/// most one of their crystals. An HSE crystal alone takes the pins too.
///
/// DS13867 rev 4 table 12: PC14-OSCX_IN and PC15-OSCX_OUT carry both
/// oscillators.
#[test]
fn the_hse_and_the_lse_crystal_share_the_c031s_pins() {
    let both = crystal().hse(crate::hse::Hse::TYPICAL);
    let Err(BuildError::Config { why, .. }) = Standalone::new(both) else {
        panic!("the chip was built with two crystals on PC14");
    };
    assert_eq!(why, "an LSE and an HSE crystal both on PC14");
    assert_eq!(device().hse_pins, Some(["PC14".into(), "PC15".into()]));
    let hse = Config::new(device()).start_up(StartUp::Skip).hse(crate::hse::Hse::TYPICAL);
    let mut b = bench(hse);
    b.mcu.write(IOPENR, Size::Word, 1 << 2).unwrap();
    let moder = b.mcu.read(GPIOC_MODER, Size::Word).unwrap();
    let write = b.mcu.write(GPIOC_MODER, Size::Word, moder & !(0b11 << 28));
    assert_eq!(write, refused_by("GPIOC", "a GPIO pin that the HSE crystal takes"));
}

/// The crystal's pins are no GPIO pins: setting them up in GPIOC, or an EXTI
/// line on them, is a fault. PC13 stays a GPIO pin.
///
/// RM0490 rev 6 section 8.3.13: while the LSE runs, "the GPIO configuration
/// of these pins has no effect". When it is off "the related oscillator pins
/// can be used as GPIOs", which with a crystal on them reads the crystal.
#[test]
fn the_crystal_pins_are_no_gpio_pins() {
    let mut b = bench(crystal());
    b.mcu.write(IOPENR, Size::Word, 1 << 2).unwrap();
    let moder = b.mcu.read(GPIOC_MODER, Size::Word).unwrap();
    b.mcu.write(GPIOC_MODER, Size::Word, moder & !(0b11 << 26)).unwrap();
    let what = "a GPIO pin that the LSE crystal takes";
    for pin in [14, 15] {
        let write = b.mcu.write(GPIOC_MODER, Size::Word, moder & !(0b11 << (2 * pin)));
        assert_eq!(write, refused_by("GPIOC", what), "PC{pin}");
    }
    // EXTI_EXTICR4 puts line 14 on port C, EXTI_RTSR1 has it take rising
    // edges, and EXTI_IMR1 unmasks it.
    b.mcu.write(EXTI + 0x6C, Size::Word, 0x02 << 16).unwrap();
    b.mcu.write(EXTI, Size::Word, 1 << 14).unwrap();
    let imr = b.mcu.read(EXTI + 0x80, Size::Word).unwrap();
    let what = "an EXTI line on a pin that the LSE crystal takes";
    assert_eq!(b.mcu.write(EXTI + 0x80, Size::Word, imr | 1 << 14), refused_by("EXTI", what));
}
