//! RTC tests, on a whole STM32G071, of what it has beyond the STM32C031's, with
//! the bench of its tests.
//!
//! RCC_BDCR gives the RTC the LSI at cycle 0, at its typical 32 kHz: its edges
//! are 500 cycles of the 16 MHz HCLK apart.

use microsim_core::param::Param;
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, parse_elf};

use super::tests::{Bench, FAST, RCC_APBENR1, SLEEP, dr, tr};
use super::*;
use crate::crystal::LSE_HZ;
use crate::pwr::{CR1_RESET, DBP, reg::CR1 as PWR_CR1};
use crate::stm32g071::{Config, PART, Standalone, device};
use crate::testing::place_crystal;

const PWR: u32 = 0x4000_7000;
const RCC_BDCR: u32 = 0x4002_105C;
/// RCC_APBENR1's PWREN and RTCAPBEN. RM0444 rev 6 section 5.4.15.
const CLOCKS: u32 = 1 << 28 | 1 << 10;
/// RCC_BDCR's RTCEN with RTCSEL at the LSI, or at the LSE with LSEON, and
/// BDRST. RM0444 rev 6 section 5.4.23.
const FROM_LSI: u32 = 1 << 15 | 0b10 << 8;
const FROM_LSE: u32 = 1 << 15 | 0b01 << 8 | 1;
const BDRST: u32 = 1 << 16;
/// Every field of an alarm masked: it matches at each second.
const EACH_SECOND: u32 = MSK4 | MSK3 | MSK2 | MSK1;

/// The LSI's first edge: 80 µs after it is asked for (DS12232 rev 5 table 42).
const READY: u64 = 1280;

fn refused<T>(what: &'static str) -> Result<T, Fault> {
    refused_by("RTC", what)
}

fn refused_by<T>(peripheral: &'static str, what: &'static str) -> Result<T, Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: peripheral.into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    })
}

/// A G071 sleeping in a WFI loop, with DBP set and, from cycle 0, the LSI as
/// RTCCLK.
fn bench() -> Bench {
    let mut b = unclocked();
    b.mcu.write(RCC_BDCR, Size::Word, FROM_LSI).unwrap();
    b
}

/// As [`bench`], but without RTCCLK.
fn unclocked() -> Bench {
    let mut mcu =
        Standalone::new(Config::new(device()).params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu, ready: READY, period: 500 };
    enable(&mut b);
    b
}

/// The LSE's edge `k`, after its start-up of 1 ms, in cycles: the first at or
/// after it.
fn lse_edge(k: u64) -> u64 {
    let ps = 1_000_000_000 + k * 1_000_000_000_000 / LSE_HZ;
    // A cycle at 16 MHz is 62 500 ps.
    ps.div_ceil(62_500)
}

/// Enable the clocks of the RTC and PWR, and set DBP, all of which a system
/// reset undoes.
fn enable(b: &mut Bench) {
    b.mcu.write(RCC_APBENR1, Size::Word, CLOCKS).unwrap();
    b.mcu.write(PWR + PWR_CR1, Size::Word, CR1_RESET | DBP).unwrap();
}

/// After an RTC domain reset, the registers read their reset values.
///
/// RM0444 rev 6 sections 30.6.1 to 30.6.20.
#[test]
fn registers_read_their_reset_values_after_an_rtc_domain_reset() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMBR, MSK4).set(reg::ALRMBSSR, 1 << 24).set(reg::CR, ALRBE | ALRBIE);
    b.at(b.mcu.cycles() + 10);
    b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    for register in G0_REGISTERS {
        assert_eq!(b.read(register.offset).ok(), register.reset, "{}", register.name);
    }
    assert_eq!(b.read(reg::WUTR), Ok(0xFFFF));
    assert_eq!(b.icsr(), 0b111, "WUTWF, ALRBWF and ALRAWF");
}

/// A write is refused while PWR_CR1's DBP is clear, and a read is not.
///
/// RM0444 rev 6 section 30.3.8: "After system reset, the RTC registers are
/// protected against parasitic write access by the DBP bit". What becomes of
/// the write, it does not say.
#[test]
fn a_write_needs_dbp() {
    let mut b = bench();
    b.mcu.write(PWR + PWR_CR1, Size::Word, CR1_RESET).unwrap();
    let refusal = refused("a write to the RTC while PWR_CR1's DBP is clear");
    assert_eq!(b.write(reg::WPR, KEY1), refusal);
    assert_eq!(b.write(reg::SCR, 1), refusal);
    assert_eq!(b.read(reg::PRER), Ok(PRER_RESET));
    b.mcu.write(PWR + PWR_CR1, Size::Word, CR1_RESET | DBP).unwrap();
    b.set(reg::WPR, KEY1);
}

/// Alarm B matches at its own time, sets ALRBF alone and, with ALRBIE, requests
/// the interrupt.
///
/// RM0444 rev 6 sections 30.3.6 and 30.6.16 to 30.6.20.
#[test]
fn alarm_b_matches_beside_alarm_a() {
    let mut b = bench();
    let from = b.start(FAST, 0, tr(0x12, 0x34, 0x56), dr(0x24, 5, 0x03, 0x15));
    b.set(reg::ALRMAR, MSK4 | tr(0x12, 0x34, 0x59)).set(reg::ALRMBR, MSK4 | tr(0x12, 0x34, 0x58));
    b.set(reg::CR, ALRAE | ALRBE | ALRBIE);
    b.at(b.edge(from + 8) - 1);
    assert_eq!((b.read(reg::SR), b.requested()), (Ok(0), false));
    b.at(b.edge(from + 8));
    assert!(b.requested());
    assert_eq!((b.read(reg::SR), b.read(reg::MISR)), (Ok(ALRBF), Ok(ALRBF)));
    b.at(b.edge(from + 12));
    assert_eq!((b.read(reg::SR), b.read(reg::MISR)), (Ok(ALRAF | ALRBF), Ok(ALRBF)));
    b.set(reg::SCR, ALRBF);
    assert_eq!(b.read(reg::SR), Ok(ALRAF), "CALRBF clears ALRBF alone");
    assert!(!b.requested());
}

/// An alarm B that is on matches a calendar that is set later.
///
/// RM0444 rev 6 section 30.3.8.
#[test]
fn alarm_b_matches_a_calendar_set_later() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMBR, MSK4 | tr(0x01, 0, 0x01)).set(reg::CR, ALRBE);
    b.at(b.edge(20));
    let from = b.start(FAST, ALRBE, tr(0x01, 0, 0), DR_RESET);
    b.at(b.edge(from + 4) - 1);
    assert_eq!(b.read(reg::SR), Ok(0));
    b.at(b.edge(from + 4));
    assert_eq!(b.read(reg::SR), Ok(ALRBF));
}

/// Alarm B compares SS's low MASKSS bits, as alarm A does.
///
/// RM0444 rev 6 section 30.6.17.
#[test]
fn alarm_b_compares_the_low_bits_of_ss() {
    let mut b = bench();
    let from = b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMBR, EACH_SECOND).set(reg::ALRMBSSR, 2 << 24 | 1).set(reg::CR, ALRBE);
    // SS: 3 at edge `from`, 2, 1 at `from` + 2.
    b.at(b.edge(from + 2) - 1);
    assert_eq!(b.read(reg::SR), Ok(0));
    b.at(b.edge(from + 2));
    assert_eq!(b.read(reg::SR), Ok(ALRBF));
}

/// Alarm B's registers take writes while ALRBWF is set: from the second RTCCLK
/// edge after ALRBE is cleared, whatever alarm A does.
///
/// RM0444 rev 6 sections 30.3.8 and 30.6.4.
#[test]
fn alarm_bs_registers_take_writes_only_while_alrbwf_is_set() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMBR, EACH_SECOND).set(reg::ALRMAR, EACH_SECOND);
    b.set(reg::CR, ALRAE | ALRBE);
    assert_eq!(b.icsr() & (ALRAWF | ALRBWF), 0);
    let refusal = refused(
        "a write to an alarm's registers while its write flag in RTC_ICSR is clear, outside \
         initialisation mode",
    );
    assert_eq!(b.write(reg::ALRMBR, 0), refusal);
    assert_eq!(b.write(reg::ALRMBSSR, 0), refusal);
    b.at(b.edge(20) + 10).set(reg::CR, ALRAE);
    b.at(b.edge(22) - 1);
    assert_eq!(b.icsr() & (ALRAWF | ALRBWF), 0);
    b.at(b.edge(22));
    assert_eq!(b.icsr() & (ALRAWF | ALRBWF), ALRBWF);
    b.set(reg::ALRMBR, MSK4).set(reg::ALRMBSSR, 1 << 24);
    assert_eq!((b.read(reg::ALRMBR), b.read(reg::ALRMBSSR)), (Ok(MSK4), Ok(1 << 24)));
    assert_eq!(b.write(reg::ALRMAR, 0), refusal);
}

/// WUTWF, ALRBWF and ALRAWF are "cleared by hardware in initialization mode".
///
/// RM0444 rev 6 section 30.6.4.
#[test]
fn the_write_flags_are_clear_in_initialisation_mode() {
    let mut b = bench();
    b.enter_init();
    assert_eq!(b.icsr() & (WUTWF | ALRBWF | ALRAWF), 0);
    b.set(reg::ALRMBR, MSK4);
    b.set(reg::ICSR, 0);
    assert_eq!(b.icsr() & (WUTWF | ALRBWF | ALRAWF), WUTWF | ALRBWF | ALRAWF);
}

/// A system reset leaves the calendar counting, and the registers but for the
/// shadow registers, INIT, INITF and RSF, which a copy sets again at the next
/// RTCCLK edge.
///
/// RM0444 rev 6 section 30.3.10, and sections 30.6.1 to 30.6.4: "System reset
/// value: 0x0000 0000 (when BYPSHAD = 0 ...)".
#[test]
fn a_system_reset_leaves_the_calendar_counting() {
    let mut b = bench();
    let date = dr(0x24, 1, 0x01, 0x01);
    let from = b.start(FAST, 0, tr(0x10, 0, 0), date);
    b.set(reg::ALRMAR, MSK4 | tr(0x10, 0, 0x02)).set(reg::ALRMBR, MSK4 | tr(0x10, 0, 0x03));
    b.set(reg::CR, ALRAE | ALRBE);
    b.at(b.edge(from + 4) + 10);
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    assert_eq!(b.icsr() & (INIT | INITF | RSF), 0);
    assert_eq!(b.time(), (0, DR_RESET), "the shadow registers are reset");
    assert_eq!((b.read(reg::CR), b.read(reg::PRER)), (Ok(ALRAE | ALRBE), Ok(FAST)));
    b.at(b.edge(from + 5));
    assert_eq!(b.icsr() & RSF, RSF);
    assert_eq!(b.time(), (tr(0x10, 0, 1), date));
    b.at(b.edge(from + 8));
    assert_eq!((b.time(), b.read(reg::SR)), ((tr(0x10, 0, 2), date), Ok(ALRAF)));
    b.at(b.edge(from + 12));
    assert_eq!((b.time(), b.read(reg::SR)), ((tr(0x10, 0, 3), date), Ok(ALRAF | ALRBF)));
}

/// With the LSE as RTCCLK, a system reset leaves the calendar counting from it
/// too.
///
/// RM0444 rev 6 section 30.3.10: "when clocked by LSE, the RTC keeps on running
/// under system reset".
#[test]
fn a_system_reset_leaves_the_calendar_counting_from_the_lse() {
    let mut b = unclocked();
    place_crystal(&mut b.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
    b.mcu.write(RCC_BDCR, Size::Word, FROM_LSE).unwrap();
    b.at(lse_edge(3) + 10).unlock().set(reg::ICSR, INIT);
    b.at(lse_edge(5)).set(reg::PRER, FAST).set(reg::TR, tr(0x10, 0, 0));
    b.set(reg::DR, DR_RESET).set(reg::ICSR, 0);
    // Counting from edge 9, so seconds at edges 13 and 17.
    b.at(lse_edge(14));
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    b.at(lse_edge(17) - 1);
    assert_eq!(b.time(), (tr(0x10, 0, 1), DR_RESET));
    b.at(lse_edge(17));
    assert_eq!(b.time(), (tr(0x10, 0, 2), DR_RESET));
}

/// A system reset in initialisation mode is refused: the manual does not say
/// whether the calendar then counts again.
#[test]
fn a_system_reset_in_initialisation_mode_is_refused() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    b.enter_init();
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    assert_eq!(b.read(reg::TR), refused("a system reset while the RTC is in initialisation mode"));
}

/// RCC still refuses to stop RTCCLK after a system reset, as the calendar
/// counts on.
#[test]
fn rcc_refuses_to_stop_rtcclk_after_a_system_reset() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    let stop = b.mcu.write(RCC_BDCR, Size::Word, FROM_LSI & !(1 << 15));
    let what = "a change of RTCCLK in RCC_BDCR while the RTC needs its edges";
    assert_eq!(stop, refused_by("RCC", what));
}

/// Setting INIT again one to two RTCCLK cycles after clearing it is an erratum.
///
/// ES0418 rev 6 section 2.10.1.
#[test]
fn init_set_again_too_soon_is_an_erratum() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::Erratum);
    b.start(FAST, 0, 0, DR_RESET);
    b.at(b.mcu.cycles() + 750).set(reg::ICSR, INIT);
    assert_eq!(b.icsr() & INITF, INITF, "at once");
    let found: Vec<_> = b.mcu.sim.findings().iter().map(|finding| finding.by).collect();
    assert_eq!(found, [G0.init_erratum]);
}

/// What the model leaves out of the G071's RTC is refused.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    b.unlock();
    let wakeup = "the RTC's wakeup timer (RTC_CR WUTE, WUTIE, WUCKSEL)";
    let timestamp = "the RTC's timestamp (RTC_CR TSE, ITSE, TAMPTS)";
    let outputs = "the RTC's outputs (RTC_CR OSEL, COE, OUT2EN, TAMPOE)";
    for (cr, what) in [
        (WUTE, wakeup),
        (WUTIE, wakeup),
        (1, wakeup),
        (ITSE, timestamp),
        (TAMPTS, timestamp),
        (TAMPOE, outputs),
        (1 << 7, "a reserved bit of RTC_CR"),
        (1 << 27, "a reserved bit of RTC_CR"),
    ] {
        assert_eq!(b.write(reg::CR, cr), refused(what), "{cr:#x}");
    }
    assert_eq!(b.write(reg::WUTR, 1), refused("the RTC's wakeup timer (RTC_WUTR)"));
    assert_eq!(b.write(reg::SCR, 1 << 6), refused("a reserved bit of RTC_SCR"));
}
