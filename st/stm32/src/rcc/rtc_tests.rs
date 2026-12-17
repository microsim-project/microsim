//! Tests of RCC_CSR1 and the RTC domain, on a whole STM32C031 whose core
//! sleeps while the test reads and writes registers at chosen cycles, as a
//! debugger would.
//!
//! The LSI runs at its typical 32 kHz, and starts in its typical 80 µs (DS13867
//! rev 4 table 42): 960 cycles at the 12 MHz HCLK after reset.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::{Config, StartUp, device};
use crate::testing::in_u1;

const RCC: u32 = 0x4002_1000;
/// The LSI's start-up, in cycles at 12 MHz.
const START_UP: u64 = 960;

/// RCC refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "RCC".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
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

fn bench() -> Bench {
    let config = Config::new(device()).start_up(StartUp::Skip);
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

    fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(RCC + offset, Size::Word)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(RCC + offset, Size::Word, value)
    }

    fn lsirdy(&mut self) -> bool {
        self.read(CSR2).unwrap() & LSIRDY != 0
    }

    /// The RTC domain, as the RTC sees it.
    fn domain(&self) -> RtcDomain {
        self.mcu.chip.shared::<Shared>().rtc
    }

    fn now(&self) -> Time {
        self.mcu.time_of_cycle(self.mcu.cycles())
    }
}

/// RM0490 rev 6 section 6.4.22: "Reset value: 0x0000 0000".
#[test]
fn csr1_reads_0_after_power_on() {
    let mut b = bench();
    assert_eq!(b.read(CSR1), Ok(0));
    let domain = b.domain();
    assert_eq!((domain.source, domain.enabled, domain.held), (None, false, false));
}

/// RTCSEL selects the LSI as RTCCLK and RTCEN enables it, and the RTC sees
/// both.
///
/// RM0490 rev 6 sections 6.2.10 and 6.4.22.
#[test]
fn rtcsel_selects_the_lsi_and_rtcen_enables_it() {
    let mut b = bench();
    b.write(CSR1, RTCSEL_LSI).unwrap();
    assert_eq!(b.read(CSR1), Ok(RTCSEL_LSI));
    assert_eq!((b.domain().source, b.domain().enabled), (Some(RtcClock::Lsi), false));
    b.write(CSR1, RTCSEL_LSI | RTCEN).unwrap();
    assert_eq!(b.read(CSR1), Ok(RTCSEL_LSI | RTCEN));
    assert_eq!((b.domain().source, b.domain().enabled), (Some(RtcClock::Lsi), true));
}

/// The RTC asks for the LSI while it clocks the RTC, which RCC_CSR2's LSIRDY
/// shows although LSION is clear.
///
/// RM0490 rev 6 section 6.4.23, LSIRDY: "This bit can be set even if LSION =
/// 0 if the LSI is requested by [...] the RTC". Not settled: whether the RTC
/// asks for it with RTCSEL alone, which the model does not.
#[test]
fn the_rtc_asks_for_the_lsi_while_it_clocks_the_rtc() {
    let mut b = bench();
    b.at(100).write(CSR1, RTCSEL_LSI).unwrap();
    b.at(100 + START_UP);
    assert!(!b.lsirdy(), "RTCSEL alone");
    b.write(CSR1, RTCSEL_LSI | RTCEN).unwrap();
    let start = b.mcu.cycles();
    b.at(start + START_UP - 1);
    assert!(!b.lsirdy());
    b.at(start + START_UP);
    assert!(b.lsirdy());
}

/// RTCSEL "cannot be changed anymore unless the RTC domain is reset".
///
/// RM0490 rev 6 section 6.4.22. Not settled: what a write that would change
/// it does on hardware. The model refuses it.
#[test]
fn rtcsel_stays_until_the_rtc_domain_is_reset() {
    let mut b = bench();
    b.write(CSR1, RTCSEL_LSI | RTCEN).unwrap();
    let refusal =
        refused("a change of RCC_CSR1's RTCSEL once set, which only an RTC domain reset allows");
    assert_eq!(b.write(CSR1, RTCEN), refusal);
    assert_eq!(b.write(CSR1, 0), refusal);
    b.write(CSR1, RTCSEL_LSI).unwrap();
    b.write(CSR1, RTCRST).unwrap();
    b.write(CSR1, 0).unwrap();
    assert_eq!(b.read(CSR1), Ok(0));
}

/// RTCRST resets the RTC domain, and holds it in reset until it is cleared.
///
/// RM0490 rev 6 sections 6.1.3 and 6.4.22.
#[test]
fn rtcrst_resets_the_rtc_domain() {
    let mut b = bench();
    b.at(100).write(CSR1, RTCSEL_LSI | RTCEN | LSEDRV).unwrap();
    b.at(200).write(CSR1, RTCRST).unwrap();
    let reset_at = b.now();
    assert_eq!(b.read(CSR1), Ok(RTCRST));
    let domain = b.domain();
    assert_eq!((domain.source, domain.enabled, domain.held), (None, false, true));
    assert_eq!(domain.reset_at, reset_at);
    b.at(300).write(CSR1, RTCRST).unwrap();
    assert_eq!(b.domain().reset_at, reset_at, "still held, not reset again");
    b.write(CSR1, 0).unwrap();
    assert!(!b.domain().held);
    let refusal = refused("a write to RCC_CSR1's RTC domain bits while RTCRST holds it in reset");
    assert_eq!(b.write(CSR1, RTCRST | RTCSEL_LSI), refusal);
}

/// RCC_CSR1 survives a system reset, and the LSI runs on through it while it
/// clocks the RTC.
///
/// RM0490 rev 6 section 6.4.22: "Any internal or external reset has no effect
/// on these bits." Section 6.2.10: "When the RTC clock is LSE or LSI, the RTC
/// remains clocked and functional under system reset."
#[test]
fn a_system_reset_keeps_csr1_and_the_rtcs_lsi() {
    for cause in [Reset::External, Reset::Software, Reset::Watchdog] {
        let mut b = bench();
        b.at(100).write(CSR1, RTCSEL_LSI | RTCEN | LSCOSEL).unwrap();
        b.at(500);
        b.mcu.reset(cause).unwrap();
        assert_eq!(b.read(CSR1), Ok(RTCSEL_LSI | RTCEN | LSCOSEL), "{cause:?}");
        assert_eq!(b.domain().source, Some(RtcClock::Lsi), "{cause:?}");
        assert!(b.domain().enabled, "{cause:?}");
        assert!(!b.lsirdy(), "{cause:?}: still starting");
        b.at(100 + START_UP);
        assert!(b.lsirdy(), "{cause:?}: started at 100, not again at the reset");
        b.mcu.reset(cause).unwrap();
        assert!(b.lsirdy(), "{cause:?}: runs on through the reset");
    }
}

/// A power-on reset resets the RTC domain.
///
/// RM0490 rev 6 section 6.1.3.
#[test]
fn a_power_on_reset_resets_the_rtc_domain() {
    let mut b = bench();
    b.at(100).write(CSR1, RTCSEL_LSI | RTCEN).unwrap();
    b.at(100 + START_UP);
    b.mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!(b.read(CSR1), Ok(0));
    assert!(!b.lsirdy());
    assert_eq!(b.domain().source, None);
}

/// The LSE and HSE are not modelled, nor are the clock output LSCO and the
/// clock security system on LSE.
///
/// RM0490 rev 6 section 6.4.22.
#[test]
fn the_lse_hse_and_lsco_are_refused() {
    let mut b = bench();
    let lse = refused("the LSE oscillator (RCC_CSR1 LSEON, LSEBYP)");
    assert_eq!(b.write(CSR1, LSEON), lse);
    assert_eq!(b.write(CSR1, LSEBYP), lse);
    assert_eq!(
        b.write(CSR1, LSECSSON),
        refused("the clock security system on LSE (RCC_CSR1 LSECSSON)")
    );
    assert_eq!(b.write(CSR1, LSCOEN), refused("the clock output LSCO (RCC_CSR1 LSCOEN)"));
    assert_eq!(b.write(CSR1, RTCSEL_LSE), refused("the LSE as the RTC clock (RCC_CSR1 RTCSEL)"));
    assert_eq!(b.write(CSR1, RTCSEL), refused("HSE/32 as the RTC clock (RCC_CSR1 RTCSEL)"));
    assert_eq!(b.read(CSR1), Ok(0));
}

/// LSERDY and LSECSSD are read-only, and read 0 as the LSE never runs. The
/// reserved bits are refused.
///
/// RM0490 rev 6 section 6.4.22.
#[test]
fn csr1_flags_are_read_only_and_reserved_bits_refused() {
    let mut b = bench();
    b.write(CSR1, LSERDY | LSECSSD | LSEDRV).unwrap();
    assert_eq!(b.read(CSR1), Ok(LSEDRV));
    for bit in [4, 7, 10, 14, 17, 23, 26, 31] {
        let refusal = refused("setting a reserved bit in an RCC register");
        assert_eq!(b.write(CSR1, 1 << bit), refusal, "bit {bit}");
    }
}

/// A byte write keeps the other bytes of RCC_CSR1.
///
/// RM0490 rev 6 section 6.4: "the RCC registers support word, half-word, and
/// byte access".
#[test]
fn a_byte_write_keeps_the_other_bytes_of_csr1() {
    let mut b = bench();
    b.write(CSR1, LSEDRV).unwrap();
    b.mcu.write(RCC + CSR1 + 1, Size::Byte, (RTCSEL_LSI | RTCEN) >> 8).unwrap();
    assert_eq!(b.read(CSR1), Ok(LSEDRV | RTCSEL_LSI | RTCEN));
    assert_eq!(b.mcu.read(RCC + CSR1 + 1, Size::Byte), Ok((RTCSEL_LSI | RTCEN) >> 8));
}
