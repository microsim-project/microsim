//! RTC tests, on a whole STM32G071, of what it has beyond the STM32C031's, with
//! the bench of its tests.
//!
//! RCC_BDCR gives the RTC the LSI at cycle 0, at its typical 32 kHz: its edges
//! are 500 cycles of the 16 MHz HCLK apart.

use microsim_core::param::Param;
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::testing::{Bench, FAST, RCC_APBENR1, SLEEP, dr, tr};
use super::*;
use crate::crystal::LSE_HZ;
use crate::pwr::reg::{CR1 as PWR_CR1, CR3, SR1};
use crate::pwr::{CR1_RESET, DBP, WUFI};
use crate::stm32g071::{Config, PART, Standalone, device};
use crate::testing::crystal_place;

pub(crate) const PWR: u32 = 0x4000_7000;
pub(crate) const RCC_BDCR: u32 = 0x4002_105C;
/// RCC_APBENR1's PWREN and RTCAPBEN. RM0444 rev 6 section 5.4.15.
const CLOCKS: u32 = 1 << 28 | 1 << 10;
/// RCC_BDCR's RTCEN with RTCSEL at the LSI, or at the LSE with LSEON, and
/// BDRST. RM0444 rev 6 section 5.4.23.
pub(crate) const FROM_LSI: u32 = 1 << 15 | 0b10 << 8;
const FROM_LSE: u32 = 1 << 15 | 0b01 << 8 | 1;
pub(crate) const BDRST: u32 = 1 << 16;
/// Every field of an alarm masked: it matches at each second.
const EACH_SECOND: u32 = MSK4 | MSK3 | MSK2 | MSK1;
/// RTC_CR's WUCKSEL for RTCCLK / 2, for ck_spre, and for ck_spre with 2^16
/// added to WUT. RM0444 rev 6 section 30.6.7.
const HALVED: u32 = 0b011;
const CK_SPRE: u32 = 0b100;
const CK_SPRE_17_BITS: u32 = 0b110;

/// The LSI's first edge: 80 µs after it is asked for (DS12232 rev 5 table 42).
const READY: u64 = 1280;

fn refused<T>(what: &'static str) -> Result<T, Fault> {
    refused_by("RTC", what)
}

pub(crate) fn refused_by<T>(peripheral: &'static str, what: &'static str) -> Result<T, Fault> {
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
pub(crate) fn bench() -> Bench {
    let mut b = unclocked();
    b.mcu.write(RCC_BDCR, Size::Word, FROM_LSI).unwrap();
    b
}

/// As [`bench`], but without RTCCLK.
pub(crate) fn unclocked() -> Bench {
    unclocked_part(device())
}

/// As [`unclocked`], on `part`.
pub(crate) fn unclocked_part(part: &'static Description) -> Bench {
    let mut mcu =
        Standalone::new(Config::new(part).params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu, ready: READY, period: 500, counts_after: 1 };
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
pub(crate) fn enable(b: &mut Bench) {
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
    b.set(reg::ALRMBR, MSK4).set(reg::ALRMBSSR, 1 << 24).set(reg::WUTR, 1);
    b.set(reg::CR, ALRBE | ALRBIE | WUTE | WUTIE | HALVED);
    b.at(b.mcu.cycles() + 7 * b.period);
    assert_eq!(b.read(reg::SR), Ok(ALRBF | WUTF));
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

/// ALRAWF and ALRBWF are "cleared by hardware in initialization mode" and set
/// "after the ALRxE bit has been set to 0" (RM0444 rev 6 section 30.6.4). A
/// revision B STM32G071 on a NUCLEO-G071RB read both as 1 throughout: after
/// the RTC domain's reset, in initialisation mode, after it, and with ALRAE
/// and ALRBE set and cleared, sampled eight times per RTCCLK period.
#[test]
fn alrawf_and_alrbwf_read_1_whatever_the_alarms_do() {
    let mut b = bench();
    assert_eq!(b.icsr() & (ALRAWF | ALRBWF), ALRAWF | ALRBWF);
    b.init_enter();
    assert_eq!(b.icsr() & (ALRAWF | ALRBWF), ALRAWF | ALRBWF);
    b.set(reg::ICSR, 0);
    b.set(reg::ALRMBR, EACH_SECOND).set(reg::ALRMAR, EACH_SECOND);
    b.set(reg::CR, ALRAE | ALRBE);
    assert_eq!(b.icsr() & (ALRAWF | ALRBWF), ALRAWF | ALRBWF);
    b.set(reg::CR, 0);
    assert_eq!(b.icsr() & (ALRAWF | ALRBWF), ALRAWF | ALRBWF);
}

/// The alarm registers "can be written only when ALRxWF is set to 1 in
/// RTC_ICSR, or in initialization mode" (RM0444 rev 6 sections 30.6.12 and
/// 30.6.14). On a revision B STM32G071 on a NUCLEO-G071RB, whose ALRxWF read
/// 1, RTC_ALRMAR and RTC_ALRMBR ignored a write while their alarm was
/// enabled, and took one four RTCCLK periods after it was disabled. As
/// firmware cannot wait for ALRxWF, the model takes it at once. Not measured:
/// RTC_ALRMxSSR while the alarm is enabled, which the model refuses.
#[test]
fn an_alarms_register_ignores_writes_while_the_alarm_is_enabled() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMBR, EACH_SECOND).set(reg::ALRMAR, EACH_SECOND);
    b.set(reg::CR, ALRAE | ALRBE);
    b.set(reg::ALRMBR, 0).set(reg::ALRMAR, 0);
    assert_eq!((b.read(reg::ALRMAR), b.read(reg::ALRMBR)), (Ok(EACH_SECOND), Ok(EACH_SECOND)));
    let refusal = refused(
        "a write to RTC_ALRMASSR or RTC_ALRMBSSR while its alarm is enabled, outside \
         initialisation mode",
    );
    assert_eq!(b.write(reg::ALRMBSSR, 0), refusal);
    b.set(reg::CR, ALRAE);
    b.set(reg::ALRMBR, MSK4).set(reg::ALRMBSSR, 1 << 24).set(reg::ALRMAR, 0);
    assert_eq!((b.read(reg::ALRMBR), b.read(reg::ALRMBSSR)), (Ok(MSK4), Ok(1 << 24)));
    assert_eq!(b.read(reg::ALRMAR), Ok(EACH_SECOND));
}

/// The alarm registers take writes in initialisation mode, whether or not
/// their alarm is enabled.
///
/// RM0444 rev 6 sections 30.6.12 and 30.6.14.
#[test]
fn an_alarms_registers_take_writes_in_initialisation_mode() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMAR, EACH_SECOND).set(reg::CR, ALRAE);
    b.init_enter();
    b.set(reg::ALRMAR, MSK4).set(reg::ALRMASSR, 1 << 24);
    assert_eq!((b.read(reg::ALRMAR), b.read(reg::ALRMASSR)), (Ok(MSK4), Ok(1 << 24)));
}

/// WUTWF is "cleared by hardware in initialization mode" (RM0444 rev 6
/// section 30.6.4). On a revision B STM32G071 on a NUCLEO-G071RB it read 1
/// there, sampled eight times per RTCCLK period.
#[test]
fn wutwf_stays_set_in_initialisation_mode() {
    let mut b = bench();
    b.init_enter();
    assert_eq!(b.icsr() & WUTWF, WUTWF);
    b.set(reg::ICSR, 0);
    assert_eq!(b.icsr() & WUTWF, WUTWF);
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
    crystal_place(&mut b.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
    b.mcu.write(RCC_BDCR, Size::Word, FROM_LSE).unwrap();
    b.at(lse_edge(3) + 10).unlock().set(reg::ICSR, INIT);
    b.at(lse_edge(5)).set(reg::PRER, FAST).set(reg::TR, tr(0x10, 0, 0));
    b.set(reg::DR, DR_RESET).set(reg::ICSR, 0);
    // Counting from edge 7, so seconds half a period, 244 cycles, before
    // edges 11 and 15.
    b.at(lse_edge(12));
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    b.at(lse_edge(15) - 260);
    assert_eq!(b.time(), (tr(0x10, 0, 1), DR_RESET));
    b.at(lse_edge(15) - 230);
    assert_eq!(b.time(), (tr(0x10, 0, 2), DR_RESET));
}

/// A system reset in initialisation mode is refused: the manual does not say
/// whether the calendar then counts again.
#[test]
fn a_system_reset_in_initialisation_mode_is_refused() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    b.init_enter();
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
    assert_eq!(found, [G0.init_erratum.unwrap()]);
}

/// RM0444 rev 6 section 30.3.8 has a write of RTC_CR take effect "after
/// around 2 RTCCLK clock cycles". On a revision B STM32G071 on a
/// NUCLEO-G071RB, at HCLK and PCLK of 16 MHz and of 4 MHz, a write of INIT,
/// ALRAE or WUTE was taken at the first RTCCLK edge at least about 15 cycles
/// after it, and INITF read 1 at the edge after that one.
#[test]
fn init_is_taken_at_the_first_edge_at_least_15_cycles_after_the_write() {
    for (before, initf) in [(15, 11), (14, 12)] {
        let mut b = bench();
        b.unlock();
        b.at(b.edge(10) - before).set(reg::ICSR, INIT);
        b.at(b.edge(initf) - 1);
        assert_eq!(b.icsr() & INITF, 0, "{before} cycles before the edge");
        b.at(b.edge(initf));
        assert_eq!(b.icsr() & INITF, INITF, "{before} cycles before the edge");
    }
}

/// On a revision B STM32G071 on a NUCLEO-G071RB, an alarm enabled at least
/// about 15 cycles before the RTCCLK edge that precedes a matching tick of
/// ck_apre catches that tick, and ALRAF rises at the edge after it. Enabled
/// later, it waits for the next match.
#[test]
fn alrae_is_taken_at_the_first_edge_at_least_15_cycles_after_the_write() {
    for (before, alraf) in [(15, 2), (14, 6)] {
        let mut b = bench();
        let from = b.start(FAST, 0, 0, DR_RESET);
        // SS: 3 at edge `from`, 2, 1 at `from` + 2, and again at `from` + 6.
        b.set(reg::ALRMASSR, 2 << 24 | 1).set(reg::ALRMAR, EACH_SECOND);
        b.at(b.edge(from + 1) - before).set(reg::CR, ALRAE);
        b.at(b.edge(from + alraf) - 1);
        assert_eq!(b.read(reg::SR), Ok(0), "{before} cycles before the edge");
        b.at(b.edge(from + alraf));
        assert_eq!(b.read(reg::SR), Ok(ALRAF), "{before} cycles before the edge");
    }
}

/// RM0444 rev 6 section 30.3.10 has the calendar count again "after 4 RTCCLK
/// clock cycles" once INIT is cleared. On a revision B STM32G071 on a
/// NUCLEO-G071RB, with the edge s taking the write, ck_apre ticked at
/// s + 0.5 + j (PREDIV_A + 1) for j from 1: on falling edges, the first after
/// PREDIV_A + 1 periods. Measured for PREDIV_A 0, 1 and 3. The shadow
/// registers changed in the same read as the calendar did with BYPSHAD.
#[test]
fn the_calendar_ticks_on_falling_edges_from_the_edge_after_init_is_cleared() {
    for cr in [0, BYPSHAD] {
        let mut b = bench();
        b.init_enter().set(reg::PRER, 0x0001_0003).set(reg::CR, cr);
        b.set(reg::TR, 0).set(reg::DR, DR_RESET);
        let s = b.next_edge();
        b.set(reg::ICSR, 0);
        for (j, ss) in [(1, 2), (2, 1), (3, 0)] {
            let tick = b.edge(s + 2 * j) + b.period / 2;
            b.at(tick - 1);
            assert_eq!(b.read(reg::SSR), Ok(ss + 1), "before tick {j}, CR {cr:#x}");
            b.at(tick);
            assert_eq!(b.read(reg::SSR), Ok(ss), "at tick {j}, CR {cr:#x}");
        }
    }
}

/// On a revision B STM32G071 on a NUCLEO-G071RB, with the edge s taking the
/// setting of INIT, the calendar's last tick was at s + 0.5, and INITF read 1
/// at s + 1. Read with BYPSHAD.
#[test]
fn the_calendar_stops_after_the_falling_edge_after_init_is_set() {
    let mut b = bench();
    b.start(FAST, BYPSHAD, 0, DR_RESET);
    b.at(b.edge(20) + 10);
    let ss = b.read(reg::SSR).unwrap();
    // Edge 21 takes the write. SS steps at 20.5 and 21.5.
    b.set(reg::ICSR, INIT);
    b.at(b.edge(21) + b.period / 2 - 1);
    assert_eq!(b.read(reg::SSR), Ok((ss + 3) % 4));
    b.at(b.edge(21) + b.period / 2);
    assert_eq!(b.read(reg::SSR), Ok((ss + 2) % 4), "the tick at s + 0.5");
    assert_eq!(b.icsr() & INITF, 0);
    b.at(b.edge(22));
    assert_eq!(b.icsr() & INITF, INITF);
    b.at(b.edge(24));
    assert_eq!(b.read(reg::SSR), Ok((ss + 2) % 4), "no tick after it");
}

/// Run to the edges `edges` in turn, and check that WUTF rises at each. Clear
/// it after each.
fn wutf_rises_at(b: &mut Bench, edges: &[u64]) {
    for &edge in edges {
        b.at(b.edge(edge) - 1);
        assert_eq!(b.read(reg::SR), Ok(0), "before edge {edge}");
        b.at(b.edge(edge));
        assert_eq!(b.read(reg::SR), Ok(WUTF), "at edge {edge}");
        b.set(reg::SCR, WUTF);
    }
}

/// Run to the falling RTCCLK edges half a period before the edges `edges` in
/// turn, and check that WUTF rises at each. Clear it after each.
fn wutf_rises_before(b: &mut Bench, edges: &[u64]) {
    for &edge in edges {
        let falling = b.edge(edge) - b.period / 2;
        b.at(falling - 1);
        assert_eq!(b.read(reg::SR), Ok(0), "before edge {edge} - 0.5");
        b.at(falling);
        assert_eq!(b.read(reg::SR), Ok(WUTF), "at edge {edge} - 0.5");
        b.set(reg::SCR, WUTF);
    }
}

/// WUTF rises every WUT + 1 cycles of RTCCLK divided by 16, 8, 4 or 2.
///
/// RM0444 rev 6 sections 30.6.6 and 30.6.7 have the first "between WUT and
/// (WUT + 1) ck_wut cycles after WUTE is set". On a revision B STM32G071 on a
/// NUCLEO-G071RB, with the edge s taking the write, the divider restarted at
/// s, and WUTF rose at the falling edge s + (WUT + 1) div + 1.5, and every
/// (WUT + 1) div from there on. Measured for each divider, with WUT from 0 to
/// 5. Here s is 34.
#[test]
fn the_wakeup_timer_counts_rtcclk_divided() {
    for (wucksel, wut, edges) in [
        (0b000, 2, [84, 132, 180]),
        (0b001, 2, [60, 84, 108]),
        (0b010, 2, [48, 60, 72]),
        (0b011, 2, [42, 48, 54]),
        (0b000, 0, [52, 68, 84]),
        (0b011, 1, [40, 44, 48]),
    ] {
        let mut b = bench();
        b.unlock().set(reg::WUTR, wut);
        b.at(b.edge(33) + 10).set(reg::CR, WUTE | wucksel);
        wutf_rises_before(&mut b, &edges);
    }
}

/// On a revision B STM32G071 on a NUCLEO-G071RB, WUTE was taken at the first
/// RTCCLK edge at least about 15 cycles after the write, as INIT and ALRAE
/// were.
#[test]
fn wute_is_taken_at_the_first_edge_at_least_15_cycles_after_the_write() {
    for (before, first) in [(15, 16), (14, 17)] {
        let mut b = bench();
        b.unlock().set(reg::WUTR, 1);
        b.at(b.edge(10) - before).set(reg::CR, WUTE | HALVED);
        wutf_rises_before(&mut b, &[first, first + 4]);
    }
}

/// With WUCKSEL at 10x the wakeup timer counts the calendar's seconds.
///
/// RM0444 rev 6 sections 30.3.7 and 30.6.7. On a revision B STM32G071 on a
/// NUCLEO-G071RB, with the edge s taking the write, it counted the seconds
/// that rolled over from s + 1.5 on, and WUTF rose at the rising edge after
/// the (WUT + 1)th, then every WUT + 1 seconds.
#[test]
fn the_wakeup_timer_counts_seconds() {
    for wucksel in [CK_SPRE, CK_SPRE | 1] {
        let mut b = bench();
        let from = b.start(FAST, 0, 0, DR_RESET);
        b.set(reg::WUTR, 1).set(reg::CR, WUTE | wucksel);
        wutf_rises_at(&mut b, &[from + 8, from + 16]);
        let mut b = bench();
        // PREDIV_A = 1 and PREDIV_S = 3: a second every eight edges.
        let from = b.start(0x0001_0003, 0, 0, DR_RESET);
        b.set(reg::WUTR, 1);
        b.at(b.edge(from + 9)).set(reg::CR, WUTE | wucksel);
        wutf_rises_at(&mut b, &[from + 24, from + 40]);
    }
}

/// On a revision B STM32G071 on a NUCLEO-G071RB, with the edge s taking WUTE,
/// the wakeup timer counted ck_spre's seconds that rolled over at s + 1.5 or
/// later, that one included.
#[test]
fn ck_spre_counts_the_seconds_from_one_and_a_half_periods_after_wute() {
    // A second every eight edges, rolling over at `from` + 7.5 and 15.5. With
    // s at `from` + 6 the first counts, with s at `from` + 7 it does not.
    for (taken, wutf) in [(6, 8), (7, 16)] {
        let mut b = bench();
        let from = b.start(0x0001_0003, 0, 0, DR_RESET);
        b.set(reg::WUTR, 0);
        b.at(b.edge(from + taken - 1) + 10).set(reg::CR, WUTE | CK_SPRE);
        wutf_rises_at(&mut b, &[from + wutf, from + wutf + 8]);
    }
}

/// With WUCKSEL at 11x, 2^16 is added to WUT.
///
/// RM0444 rev 6 sections 30.6.6 and 30.6.7.
#[test]
fn the_wakeup_timer_counts_seconds_with_17_bits() {
    for wucksel in [CK_SPRE_17_BITS, CK_SPRE_17_BITS | 1] {
        let mut b = bench();
        // A second at each edge.
        let from = b.start(0, 0, 0, DR_RESET);
        b.set(reg::WUTR, 1);
        // s is `from` + 6, and the first second counted rolls over at
        // `from` + 7.5.
        b.at(b.edge(from + 5)).set(reg::CR, WUTE | wucksel);
        wutf_rises_at(&mut b, &[from + 7 + 0x1_0002, from + 7 + 2 * 0x1_0002]);
    }
}

/// WUTF with WUTIE requests the interrupt, and CWUTF ends the request.
///
/// RM0444 rev 6 section 30.5 and sections 30.6.18 to 30.6.20.
#[test]
fn wutf_requests_the_interrupt_with_wutie() {
    let mut b = bench();
    b.unlock().set(reg::WUTR, 9);
    // Edge 2 takes WUTE: WUTF at edges 2 + 160 + 1.5 and 2 + 320 + 1.5.
    b.at(b.edge(1)).set(reg::CR, WUTE);
    b.at(b.edge(164));
    assert_eq!((b.read(reg::SR), b.read(reg::MISR), b.requested()), (Ok(WUTF), Ok(0), false));
    b.set(reg::CR, WUTE | WUTIE);
    assert_eq!((b.read(reg::MISR), b.requested()), (Ok(WUTF), true));
    b.set(reg::SCR, WUTF);
    assert_eq!((b.read(reg::SR), b.read(reg::MISR), b.requested()), (Ok(0), Ok(0), false));
    b.at(b.edge(324) - b.period / 2 - 1);
    assert!(!b.requested());
    b.at(b.edge(324) - b.period / 2);
    assert!(b.requested());
}

/// RTC_WUTR and WUCKSEL take writes while WUTWF is set: from the second RTCCLK
/// edge after WUTE is cleared.
///
/// RM0444 rev 6 sections 30.3.8, 30.6.4, 30.6.6 and 30.6.7: "When the wake-up
/// timer is disabled, wait for WUTWF=1 before enabling it again." On a
/// revision B STM32G071 on a NUCLEO-G071RB, with the edge s taking the write,
/// WUTWF fell at s + 1 after WUTE was set and rose at s + 1 after it was
/// cleared, and RTC_WUTR ignored a write while WUTE was set. Not measured: a
/// write of it while WUTE is set and WUTWF still reads 1, which the model
/// refuses.
#[test]
fn the_wakeup_timer_takes_a_setting_only_while_wutwf_is_set() {
    let wutr = refused("a write to RTC_WUTR while WUTE is set or WUTWF clear");
    let wucksel = refused("a change of RTC_CR's WUCKSEL while WUTE is set or WUTWF clear");
    let mut b = bench();
    b.unlock();
    b.at(b.edge(10) + 10).set(reg::WUTR, 100).set(reg::CR, WUTE);
    assert_eq!(b.icsr() & WUTWF, WUTWF, "until edge 12");
    let early = refused("a write to RTC_WUTR after WUTE is set, while WUTWF still reads 1");
    assert_eq!(b.write(reg::WUTR, 5), early);
    b.at(b.edge(12));
    assert_eq!(b.icsr() & WUTWF, 0);
    b.set(reg::WUTR, 5);
    assert_eq!(b.read(reg::WUTR), Ok(100), "ignored");
    assert_eq!(b.write(reg::CR, WUTE | 1), wucksel);
    assert_eq!(b.write(reg::CR, 1), wucksel);
    b.at(b.edge(20) + 10).set(reg::CR, 0);
    b.at(b.edge(22) - 1);
    assert_eq!(b.icsr() & WUTWF, 0);
    assert_eq!(b.write(reg::WUTR, 5), wutr);
    assert_eq!(b.write(reg::CR, 1), wucksel);
    let again = refused("setting RTC_CR's WUTE again while WUTWF is clear");
    assert_eq!(b.write(reg::CR, WUTE), again);
    b.at(b.edge(22));
    assert_eq!(b.icsr() & WUTWF, WUTWF);
    // Edge 23 takes WUTE. The former count is gone.
    b.set(reg::WUTR, 0).set(reg::CR, WUTE | 1);
    wutf_rises_before(&mut b, &[33, 41]);
}

/// In initialisation mode the wakeup timer takes a setting whatever WUTWF is,
/// once WUTE is clear, and counts RTCCLK there.
///
/// RM0444 rev 6 section 30.3.8: "This step must be skipped in calendar
/// initialization mode." RTC_WUTR ignores a write while WUTE is set, as on a
/// revision B STM32G071.
#[test]
fn the_wakeup_timer_takes_a_setting_in_initialisation_mode() {
    let mut b = bench();
    b.unlock().set(reg::CR, WUTE);
    b.init_enter();
    b.set(reg::WUTR, 0);
    assert_eq!(b.read(reg::WUTR), Ok(WUTR_RESET));
    // Edge 11 takes WUTE.
    b.at(b.edge(10)).set(reg::CR, 0).set(reg::WUTR, 1).set(reg::CR, WUTE | HALVED);
    wutf_rises_before(&mut b, &[17, 21]);
}

/// The wakeup timer counts RTCCLK on through initialisation mode.
///
/// RM0444 rev 6 section 30.6.4: INIT stops the "Counters" of the calendar.
#[test]
fn the_wakeup_timer_counts_through_initialisation_mode() {
    let mut b = bench();
    b.unlock().set(reg::WUTR, 1);
    // Edge 2 takes WUTE.
    b.at(b.edge(1)).set(reg::CR, WUTE);
    b.init_enter();
    wutf_rises_before(&mut b, &[36, 68]);
    b.set(reg::ICSR, 0);
    wutf_rises_before(&mut b, &[100]);
}

/// The settings that the manual rules out, and those whose edges the model does
/// not know, are refused.
///
/// RM0444 rev 6 section 30.6.6: "Setting WUT\[15:0\] to 0x0000 with
/// WUCKSEL\[2:0\] = 011 (RTCCLK/2) is forbidden."
#[test]
fn a_wakeup_timer_the_model_cannot_follow_is_refused() {
    let mut b = bench();
    b.unlock().set(reg::WUTR, 0);
    assert_eq!(
        b.write(reg::CR, WUTE | HALVED),
        refused("the RTC's wakeup timer with WUT 0 and WUCKSEL 011, which is forbidden")
    );
    assert_eq!(b.read(reg::CR), Ok(0));
    let stopped =
        refused("the RTC's wakeup timer counting ck_spre while the calendar does not count");
    assert_eq!(b.write(reg::CR, WUTE | CK_SPRE), stopped);
    b.start(FAST, 0, 0, DR_RESET);
    b.init_enter();
    assert_eq!(b.write(reg::CR, WUTE | CK_SPRE), stopped);
    b.set(reg::ICSR, 0).set(reg::CR, WUTE | CK_SPRE);
    assert_eq!(
        b.write(reg::ICSR, INIT),
        refused("the RTC's initialisation mode while its wakeup timer counts ck_spre")
    );
    let mut b = unclocked();
    b.unlock();
    assert_eq!(b.write(reg::CR, WUTE), refused("the RTC's wakeup timer without RTCCLK"));
}

/// Clearing WUTF less than 1.5 RTCCLK periods before it rises again is refused.
/// A WUTF that is not cleared stays set.
///
/// RM0444 rev 6 section 30.6.18: "This flag must be cleared by software at
/// least 1.5 RTCCLK periods before WUTF is set to 1 again."
#[test]
fn wutf_is_not_to_be_cleared_as_it_rises_again() {
    let mut b = bench();
    // Edge 0 takes WUTE: WUTF rises half a period before edges 18, 34 and on.
    b.unlock().set(reg::WUTR, 0).set(reg::CR, WUTE);
    let rise = |b: &Bench, k| b.edge(k) - b.period / 2;
    b.at(rise(&b, 66) - 751).set(reg::SCR, WUTF);
    b.at(rise(&b, 66) - 10).set(reg::SCR, WUTF);
    b.at(b.edge(82));
    assert_eq!(b.read(reg::SR), Ok(WUTF));
    b.at(rise(&b, 98) - 749);
    let refusal =
        refused("clearing the RTC's WUTF less than 1.5 RTCCLK periods before it rises again");
    assert_eq!(b.write(reg::SCR, WUTF), refusal);
    b.set(reg::SCR, ALRAF).set(reg::CR, 0).set(reg::SCR, WUTF);
    assert_eq!(b.read(reg::SR), Ok(0));
}

/// A system reset leaves the wakeup timer counting.
///
/// RM0444 rev 6 section 30.3.7: "System reset, as well as low-power modes
/// (Sleep, Stop and Standby) have no influence on the wake-up timer."
#[test]
fn a_system_reset_leaves_the_wakeup_timer_counting() {
    let mut b = bench();
    b.unlock().set(reg::WUTR, 2);
    b.at(b.edge(1)).set(reg::CR, WUTE | WUTIE);
    b.at(b.edge(20));
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    assert_eq!((b.read(reg::WUTR), b.read(reg::CR)), (Ok(2), Ok(WUTE | WUTIE)));
    // Edge 2 took WUTE.
    wutf_rises_before(&mut b, &[52, 100]);
}

/// RCC refuses to stop RTCCLK while the wakeup timer counts, and until WUTWF is
/// set once it is disabled.
#[test]
fn rcc_refuses_to_stop_rtcclk_while_the_wakeup_timer_counts() {
    let what = "a change of RTCCLK in RCC_BDCR while the RTC needs its edges";
    let stop = FROM_LSI & !(1 << 15);
    let mut b = bench();
    b.unlock().set(reg::CR, WUTE);
    assert_eq!(b.mcu.write(RCC_BDCR, Size::Word, stop), refused_by("RCC", what));
    b.at(b.edge(5) + 10).set(reg::CR, 0);
    b.at(b.edge(7) - 1);
    assert_eq!(b.mcu.write(RCC_BDCR, Size::Word, stop), refused_by("RCC", what));
    b.at(b.edge(7));
    b.mcu.write(RCC_BDCR, Size::Word, stop).unwrap();
}

/// PWR_SR1's WUFI is set while the RTC requests its interrupt and EIWUL is set.
/// A reset of the RTC clears it, as writing RTC_SCR or RTC_CR does, but a
/// system reset, which leaves the request, does not.
///
/// RM0444 rev 6 section 4.4.5: "It is cleared when all internal wake-up sources
/// are cleared."
#[test]
fn wufi_is_set_while_the_rtc_requests_its_interrupt() {
    let wufi = |b: &mut Bench| b.mcu.read(PWR + SR1, Size::Word).unwrap() & WUFI != 0;
    let raise = |b: &mut Bench| {
        enable(b);
        b.mcu.write(RCC_BDCR, Size::Word, FROM_LSI).unwrap();
        b.unlock().set(reg::WUTR, 7).set(reg::CR, WUTE | HALVED);
        b.at(b.mcu.cycles() + READY + 18 * b.period);
        assert!(!wufi(b), "without WUTIE");
        b.set(reg::CR, WUTE | WUTIE | HALVED);
        assert!(wufi(b));
    };
    let mut b = unclocked();
    raise(&mut b);
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    assert!(wufi(&mut b), "after a system reset");
    let eiwul = b.mcu.read(PWR + CR3, Size::Word).unwrap();
    b.mcu.write(PWR + CR3, Size::Word, 0).unwrap();
    assert!(!wufi(&mut b), "without EIWUL");
    b.mcu.write(PWR + CR3, Size::Word, eiwul).unwrap();
    b.set(reg::CR, WUTE | HALVED);
    assert!(!wufi(&mut b));
    b.set(reg::CR, WUTE | WUTIE | HALVED).set(reg::SCR, WUTF);
    assert!(!wufi(&mut b));
    for cause in [Some(Reset::PowerOn), None] {
        let mut b = unclocked();
        raise(&mut b);
        if let Some(cause) = cause {
            b.mcu.reset(cause).unwrap();
        } else {
            b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
            b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
        }
        enable(&mut b);
        b.at(b.mcu.cycles() + 10);
        assert!(!wufi(&mut b), "{cause:?}");
        raise(&mut b);
    }
}

/// What the model leaves out of the G071's RTC is refused.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    b.unlock();
    for (cr, what) in [
        (ITSE, "the RTC's timestamp of the switch to VBAT (RTC_CR ITSE)"),
        (TAMPTS, "the RTC's timestamp while the calendar does not count"),
        (COE, "the RTC's calibration output CALIB while the calendar does not count"),
        (1 << 7, "a reserved bit of RTC_CR"),
        (1 << 27, "a reserved bit of RTC_CR"),
    ] {
        assert_eq!(b.write(reg::CR, cr), refused(what), "{cr:#x}");
    }
    assert_eq!(b.write(reg::WUTR, 1 << 16), refused("a reserved bit of RTC_WUTR"));
    assert_eq!(b.write(reg::SCR, 1 << 6), refused("a reserved bit of RTC_SCR"));
}
