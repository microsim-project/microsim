//! Tests of the LSE, on a whole STM32C031 whose core sleeps while the test
//! reads and writes registers at chosen cycles, as a debugger would.
//!
//! The board's crystal starts in 1 ms, 12 000 cycles at the 12 MHz HCLK after
//! reset. One LSE cycle is 30 517.578 ns, 366.2 HCLK cycles.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::{Config, device};
use crate::testing::{in_u1, place_crystal};

const RCC: u32 = 0x4002_1000;
/// The crystal's start-up, in cycles at 12 MHz.
const START_UP: u64 = 12_000;

/// RCC refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    let fault = PeripheralFault::Unmodelled { what };
    Err(in_u1(ComponentFault::Peripheral { peripheral: "RCC".into(), fault }))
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

struct Bench {
    mcu: Standalone,
}

/// A board without a crystal.
fn bare() -> Bench {
    let mut mcu =
        Standalone::new(Config::new(device()).params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    Bench { mcu }
}

/// A board with an LSE crystal that starts in 1 ms.
fn bench() -> Bench {
    let mut b = bare();
    place_crystal(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    b
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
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

/// A board without a crystal has no LSE to run. RCC_CSR1 still selects it as
/// RTCCLK, which then has no edges.
///
/// RM0490 rev 6 section 6.2.4: "The LSE crystal is a 32.768 kHz crystal or
/// ceramic resonator."
#[test]
fn the_lse_is_refused_on_a_board_without_a_crystal() {
    let mut b = bare();
    let refusal = refused("the LSE on a board without an LSE crystal (RCC_CSR1 LSEON)");
    assert_eq!(b.write(LSEON), refusal);
    assert_eq!(b.csr1(), 0);
    b.write(RTCSEL_LSE | RTCEN).unwrap();
    assert_eq!(b.csr1(), RTCSEL_LSE | RTCEN);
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
    let mut b = bench();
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
    let mut b = bench();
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
    let mut b = bench();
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
    let mut b = bench();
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
    let mut b = bench();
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
        let mut b = bench();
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
    let mut b = bench();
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
    let mut b = bench();
    b.write(LSEON | RTCSEL_LSE | RTCEN).unwrap();
    assert_eq!(b.csr1(), LSEON | RTCSEL_LSE | RTCEN);
    let domain = b.mcu.chip.shared::<Shared>().rtc;
    assert_eq!((domain.source, domain.enabled), (Some(RtcClock::Lse), true));
}
