//! RTC tests, on a whole STM32F411RE whose core sleeps at the HSI's 16 MHz
//! while the test reads and writes registers at chosen cycles, as a debugger
//! would.
//!
//! PWR's clock and DBP are on. RCC_BDCR gives the RTC the LSE from cycle 0, on
//! a crystal that starts in 1 ms: its edges are about 488 cycles apart.

use f3_reg as reg;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::testing::{FAST, dr, tr};
use super::*;
use crate::crystal::LSE_HZ;
use crate::stm32f411::{Config, PART, Standalone, device};
use crate::testing::{boot0_low, crystal_place};

/// RM0383 rev 4 table 1.
const RTC: u32 = 0x4000_2800;
const EXTI: u32 = 0x4001_3C00;
const PWR_CR: u32 = 0x4000_7000;
/// PWR_CR's reset value with DBP. RM0383 rev 4 section 5.4.1.
const PWR_DBP: u32 = 0x8000 | 1 << 8;
/// RCC_CFGR, and RCC_APB1ENR and its PWREN. RM0383 rev 4 sections 6.3.3 and
/// 6.3.11.
const RCC_CFGR: u32 = 0x4002_3808;
const RCC_APB1ENR: u32 = 0x4002_3840;
const PWREN: u32 = 1 << 28;
/// RCC_BDCR with LSEON, RTCSEL for the LSE and RTCEN, and its BDRST. RM0383 rev
/// 4 section 6.3.17.
pub const RCC_BDCR: u32 = 0x4002_3870;
const FROM_LSE: u32 = 1 << 15 | 0b01 << 8 | 1;
pub const BDRST: u32 = 1 << 16;

/// The flags of RTC_ISR. RM0383 rev 4 section 17.6.4.
pub const ISR_ALRAF: u32 = 1 << 8;
const ISR_ALRBF: u32 = 1 << 9;
const ISR_WUTF: u32 = 1 << 10;
pub const ISR_TSF: u32 = 1 << 11;
pub const ISR_TSOVF: u32 = 1 << 12;

/// EXTI's lines of the RTC and its registers. RM0383 rev 4 sections 10.2.5 and
/// 10.3.
const ALARM_LINE: u32 = 1 << 17;
pub const TAMP_STAMP_LINE: u32 = 1 << 21;
const WKUP_LINE: u32 = 1 << 22;
const EXTI_IMR: u32 = 0x00;
const EXTI_RTSR: u32 = 0x08;
const EXTI_PR: u32 = 0x14;

/// The vectors TAMP_STAMP, RTC_WKUP and RTC_Alarm. RM0383 rev 4 table 37.
pub const TAMP_STAMP: u32 = 2;
const RTC_WKUP: u32 = 3;
const RTC_ALARM: u32 = 41;

/// RTC_PRER as it resets: ck_spre at 1 Hz from the LSE. RM0383 rev 4 section
/// 17.3.1.
pub const ONE_HZ: u32 = PRER_RESET;
/// An alarm with every field masked, which matches at each second.
pub const EACH_SECOND: u32 = MSK4 | MSK3 | MSK2 | MSK1;

/// The LSE's start-up, in picoseconds.
const LSE_READY: u64 = 1_000_000_000;
/// A cycle of the 16 MHz HCLK, in picoseconds.
const CYCLE: u64 = 62_500;

/// The RTC refusing something it does not model.
pub fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: "RTC".into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    })
}

pub struct Bench {
    pub mcu: Standalone,
}

/// An F411 sleeping in a WFI loop, with PWR's clock and DBP on, and the LSE as
/// RTCCLK from cycle 0.
pub fn bench() -> Bench {
    let mut b = unclocked();
    crystal_place(&mut b.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
    b.mcu.write(RCC_BDCR, Size::Word, FROM_LSE).unwrap();
    b
}

/// As [`bench`], but without RTCCLK.
pub fn unclocked() -> Bench {
    let elf = microsim_asm::thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = boot0_low(config).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.enable();
    b
}

impl Bench {
    /// Enable PWR's clock and set DBP, which a system reset undoes.
    pub fn enable(&mut self) {
        self.mcu.write(RCC_APB1ENR, Size::Word, PWREN).unwrap();
        self.mcu.write(PWR_CR, Size::Word, PWR_DBP).unwrap();
    }

    /// Let the chip run up to `cycle`.
    pub fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    pub fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(RTC + offset, Size::Word)
    }

    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(RTC + offset, Size::Word, value)
    }

    pub fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    /// The flags of RTC_ISR that `mask` selects.
    pub fn isr(&mut self, mask: u32) -> u32 {
        self.read(reg::ISR).unwrap() & mask
    }

    /// RTC_TR and RTC_DR, read as firmware does: RTC_TR first, which keeps
    /// RTC_DR until it is read.
    pub fn time(&mut self) -> (u32, u32) {
        (self.read(reg::TR).unwrap(), self.read(reg::DR).unwrap())
    }

    pub fn unlock(&mut self) -> &mut Self {
        self.set(reg::WPR, KEY1).set(reg::WPR, KEY2)
    }

    /// The first cycle at or after the LSE's edge `k`.
    pub fn edge(&self, k: u64) -> u64 {
        let ps = LSE_READY + k * 1_000_000_000_000 / LSE_HZ;
        ps.div_ceil(CYCLE)
    }

    /// The first cycle at or after the falling edge of the LSE before its edge
    /// `k`, at which the calendar's tick for `k` comes.
    pub fn tick(&self, k: u64) -> u64 {
        let ps = LSE_READY + (2 * k - 1) * 1_000_000_000_000 / (2 * LSE_HZ);
        ps.div_ceil(CYCLE)
    }

    /// Run to the LSE's edge `k`.
    pub fn at_edge(&mut self, k: u64) -> &mut Self {
        self.at(self.edge(k))
    }

    /// The first LSE edge after the cycle the chip is at.
    pub fn next_edge(&self) -> u64 {
        (0..).find(|&k| self.edge(k) > self.mcu.cycles()).unwrap()
    }

    /// Unlock the registers, set INIT, and run to INITF, at the second RTCCLK
    /// edge after the write.
    pub fn init_enter(&mut self) -> &mut Self {
        self.unlock().set(reg::ISR, INIT);
        self.at_edge(self.next_edge() + 1)
    }

    /// Set the calendar with RTC_PRER `prer` in initialisation mode, and leave
    /// it. The edge from which the calendar counts: the second after INIT is
    /// cleared. Its ticks come half a period before their edges.
    pub fn start(&mut self, prer: u32, time: u32, date: u32) -> u64 {
        self.init_enter().set(reg::PRER, prer).set(reg::TR, time).set(reg::DR, date);
        let from = self.next_edge() + 1;
        self.set(reg::ISR, 0);
        from
    }

    /// Unmask EXTI's `line` and select its rising edge.
    pub fn route(&mut self, line: u32) -> &mut Self {
        self.mcu.write(EXTI + EXTI_IMR, Size::Word, line).unwrap();
        self.mcu.write(EXTI + EXTI_RTSR, Size::Word, line).unwrap();
        self
    }

    /// Whether the core sees interrupt `irq` requested.
    pub fn requests(&self, irq: u32) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).low() >> irq & 1 != 0
    }

    /// A driver of a part outside the chip on PC13, at `drive`.
    pub fn pc13(&mut self, drive: Drive) -> DriverId {
        let part = self.mcu.sim.component_add("bench", None);
        self.mcu.sim.rails_set(part, self.mcu.rails);
        let net = self.mcu.pad("PC13").unwrap();
        let driver = self.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
        self.mcu.drive(driver, drive);
        driver
    }

    /// What the findings of errata say.
    pub fn errata(&self) -> Vec<&'static str> {
        self.mcu.sim.findings().iter().map(|finding| finding.by).collect()
    }
}

/// After a backup domain reset, the registers read their reset values, and
/// there are 20 backup registers.
///
/// RM0383 rev 4 sections 17.6.1 to 17.6.20.
#[test]
fn registers_read_their_reset_values_after_power_on() {
    let mut b = unclocked();
    for register in F4_REGISTERS.iter().chain(BACKUP_REGISTERS) {
        assert_eq!(b.read(register.offset).ok(), register.reset, "{}", register.name);
    }
    assert_eq!(b.read(reg::ISR), Ok(0b111), "WUTWF, ALRBWF and ALRAWF");
    assert_eq!((b.read(reg::DR), b.read(reg::PRER)), (Ok(0x2101), Ok(0x007F_00FF)));
    assert_eq!(b.read(0x9C), Ok(0), "RTC_BKP19R");
}

/// A write is refused while PWR_CR's DBP is clear.
///
/// RM0383 rev 4 section 17.3.5: "The DBP bit must be set to enable RTC
/// registers write access." What becomes of the write, it does not say.
#[test]
fn a_write_needs_dbp() {
    let mut b = bench();
    b.mcu.write(PWR_CR, Size::Word, 0x8000).unwrap();
    let refusal = refused("a write to the RTC while PWR_CR's DBP is clear");
    assert_eq!(b.write(reg::WPR, KEY1), refusal);
    assert_eq!(b.write(reg::BKP0R, 1), refusal);
}

/// Without the keys, the calendar's registers ignore writes, and the backup
/// registers take them.
///
/// RM0383 rev 4 section 17.3.5: the keys unlock "all the RTC registers except
/// for RTC_ISR\[13:8\], RTC_TAFCR, and RTC_BKPxR", and "Writing a wrong key
/// reactivates the write protection."
#[test]
fn the_keys_unlock_all_but_the_backup_registers() {
    let mut b = bench();
    b.set(reg::WUTR, 5).set(reg::BKP0R + 4 * 19, 0x1234_5678);
    assert_eq!((b.read(reg::WUTR), b.read(0x9C)), (Ok(0xFFFF), Ok(0x1234_5678)));
    b.unlock().set(reg::WUTR, 5);
    assert_eq!(b.read(reg::WUTR), Ok(5));
    b.set(reg::WPR, 0xFF).set(reg::WUTR, 6);
    assert_eq!(b.read(reg::WUTR), Ok(5));
}

/// The calendar counts from the falling edge of RTCCLK after the first rising
/// one after INIT is cleared, a second every 32 768 edges with the prescalers
/// at their reset values, over the end of a leap February.
///
/// RM0383 rev 4 section 17.3.5 has "the counting restarts after 4 RTCCLK clock
/// cycles". On an STM32F411RET6 the first tick of ck_apre came 129.4 RTCCLK
/// cycles after the write with PREDIV_A at 127, and the first second of 256
/// cycles 257.3 after it. Section 17.1: "Compensations for 28-, 29- (leap
/// year), 30-, and 31-day months are performed automatically."
#[test]
fn the_calendar_counts_seconds_from_the_lse() {
    let mut b = bench();
    let from = b.start(ONE_HZ, tr(0x23, 0x59, 0x59), dr(0x24, 4, 0x02, 0x29));
    b.at(b.tick(from + 32_768) - 2);
    assert_eq!(b.time(), (tr(0x23, 0x59, 0x59), dr(0x24, 4, 0x02, 0x29)));
    b.at(b.tick(from + 32_768));
    assert_eq!(b.time(), (0, dr(0x24, 5, 0x03, 0x01)));
}

/// Alarms A and B set their flags at their second, and through EXTI line 17
/// request RTC_Alarm. The line sets its pending bit at the cycle after the
/// flag, which requests the interrupt from the cycle after that.
///
/// RM0383 rev 4 sections 17.3.3 and 17.5, and tables 37 and 66.
#[test]
fn the_alarms_request_rtc_alarm_through_exti_line_17() {
    for (alarm, on, flag) in [
        (reg::ALRMAR, ALRAE | ALRAIE, ISR_ALRAF), //
        (reg::ALRMBR, ALRBE | ALRBIE, ISR_ALRBF),
    ] {
        let mut b = bench();
        let from = b.route(ALARM_LINE).start(FAST, tr(1, 0, 0), DR_RESET);
        b.set(alarm, MSK4 | tr(1, 0, 2)).set(reg::CR, on);
        let second = b.edge(from + 8);
        b.at(second - 1);
        assert_eq!(b.isr(ISR_ALRAF | ISR_ALRBF), 0);
        b.at(second);
        assert_eq!(b.isr(ISR_ALRAF | ISR_ALRBF), flag);
        b.at(second + 1);
        assert_eq!(b.mcu.read(EXTI + EXTI_PR, Size::Word), Ok(ALARM_LINE));
        assert!(!b.requests(RTC_ALARM));
        b.at(second + 2);
        assert!(b.requests(RTC_ALARM));
    }
}

/// An alarm that comes while the other's flag is set makes no edge on their
/// line, so that EXTI sees nothing of it.
///
/// ES0287 rev 6 section 2.8.3: "One RTC interrupt request can mask another RTC
/// interrupt request if they share the same EXTI configurable line."
#[test]
fn an_alarm_while_the_others_flag_is_set_requests_nothing() {
    let mut b = bench();
    let from = b.route(ALARM_LINE).start(FAST, tr(1, 0, 0), DR_RESET);
    b.set(reg::ALRMAR, MSK4 | tr(1, 0, 1)).set(reg::ALRMBR, MSK4 | tr(1, 0, 2));
    b.set(reg::CR, ALRAE | ALRAIE | ALRBE | ALRBIE);
    b.at(b.edge(from + 4) + 5);
    b.mcu.write(EXTI + EXTI_PR, Size::Word, ALARM_LINE).unwrap();
    b.at(b.edge(from + 8) + 5);
    assert_eq!(b.isr(ISR_ALRAF | ISR_ALRBF), ISR_ALRAF | ISR_ALRBF);
    assert_eq!(b.mcu.read(EXTI + EXTI_PR, Size::Word), Ok(0));
}

/// The wake-up timer, on RTCCLK / 16, sets WUTF every WUT + 1 periods of
/// ck_wut, and through EXTI line 22 requests RTC_WKUP.
///
/// RM0383 rev 4 section 17.6.6: "The first assertion of WUTF occurs (WUT+1)
/// ck_wut cycles after WUTE is set." On an STM32F411RET6 it came 1.5 to 2.3
/// RTCCLK cycles later than that, and the next ones WUT + 1 cycles of ck_wut
/// apart. That is the falling edge s + 16 (WUT + 1) + 1.5, with s the first
/// edge after the write.
#[test]
fn the_wakeup_timer_requests_rtc_wkup_through_exti_line_22() {
    let mut b = bench();
    b.route(WKUP_LINE);
    b.at(b.edge(10) + 5).unlock().set(reg::WUTR, 63);
    let first = b.next_edge() + 16 * 64 + 2;
    b.set(reg::CR, WUTE | WUTIE);
    b.at(b.tick(first) - 1);
    assert_eq!((b.isr(ISR_WUTF), b.requests(RTC_WKUP)), (0, false));
    b.at(b.tick(first) + 2);
    assert_eq!((b.isr(ISR_WUTF), b.requests(RTC_WKUP)), (ISR_WUTF, true));
    b.set(reg::ISR, !(ISR_WUTF | INIT));
    b.at(b.tick(first + 16 * 64) - 1);
    assert_eq!(b.isr(ISR_WUTF), 0);
    b.at(b.tick(first + 16 * 64));
    assert_eq!(b.isr(ISR_WUTF), ISR_WUTF);
}

/// A rising edge on PC13 with TSE saves the calendar and sets TSF at the
/// second tick of ck_apre after it, and through EXTI line 21 requests
/// TAMP_STAMP.
///
/// RM0383 rev 4 section 17.3.12: "TSF is set 2 ck_apre cycles after the
/// timestamp event occurs", sections 17.5, 17.6.13 to 17.6.15, and table 37.
#[test]
fn a_timestamp_saves_the_calendar_and_requests_tamp_stamp_through_exti_line_21() {
    let mut b = bench();
    let pc13 = b.pc13(Drive::Low);
    let from = b.route(TAMP_STAMP_LINE).start(FAST, tr(1, 2, 3), dr(0x24, 3, 0x12, 0x25));
    b.set(reg::CR, TSE | TSIE);
    b.at(b.edge(from) + 10);
    b.mcu.drive(pc13, Drive::High);
    b.at(b.edge(from + 2) - 1);
    assert_eq!(b.isr(ISR_TSF), 0);
    b.at(b.edge(from + 2) + 2);
    assert_eq!((b.isr(ISR_TSF), b.requests(TAMP_STAMP)), (ISR_TSF, true));
    let stamp = [reg::TSTR, reg::TSDR, reg::TSSSR].map(|offset| b.read(offset).unwrap());
    assert_eq!(stamp, [tr(1, 2, 3), dr(0, 3, 0x12, 0x25), 1]);
    b.set(reg::ISR, !(ISR_TSF | INIT));
    assert_eq!((b.isr(ISR_TSF), b.read(reg::TSTR)), (0, Ok(0)), "cleared with TSF");
}

/// With TSEDGE a falling edge is the event, and another while TSF is set or due
/// sets TSOVF at once and keeps the first.
///
/// RM0383 rev 4 section 17.3.12: "There is no delay in the setting of TSOVF.
/// This means that if two timestamp events are close together, TSOVF can be
/// seen as '1' while TSF is still '0'."
#[test]
fn a_second_timestamp_event_sets_tsovf_at_once() {
    let mut b = bench();
    let pc13 = b.pc13(Drive::High);
    let from = b.start(FAST, 0, DR_RESET);
    b.set(reg::CR, TSEDGE).set(reg::CR, TSEDGE | TSE);
    b.at(b.edge(from) + 10);
    for (drive, wait) in [(Drive::Low, 10), (Drive::High, 20), (Drive::Low, 30)] {
        assert_eq!(b.isr(ISR_TSF | ISR_TSOVF), 0);
        b.mcu.drive(pc13, drive);
        b.at(b.edge(from) + 10 + wait);
    }
    assert_eq!(b.isr(ISR_TSF | ISR_TSOVF), ISR_TSOVF);
    b.at_edge(from + 2);
    assert_eq!(b.isr(ISR_TSF | ISR_TSOVF), ISR_TSF | ISR_TSOVF);
}

/// Reading RTC_SSR in the APB cycle before a copy to the shadow registers does
/// not keep RTC_TR and RTC_DR, which is a finding if the copy changes them.
/// Any earlier, it keeps them.
///
/// ES0287 rev 6 section 2.8.2, and RM0383 rev 4 section 17.3.6: "reading either
/// RTC_SSR or RTC_TR locks the values in the higher-order calendar shadow
/// registers until RTC_DR is read".
#[test]
fn reading_rtc_ssr_an_apb_cycle_before_a_copy_does_not_keep_the_time() {
    for (before, second, errata) in [(2, 0, vec![]), (1, 1, vec![F4.lock_erratum.unwrap()])] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Erratum);
        let from = b.start(FAST, 0, DR_RESET);
        b.at(b.tick(from + 4) - before);
        assert_eq!(b.read(reg::SSR), Ok(0));
        b.at(b.tick(from + 4) + 1);
        assert_eq!(b.time(), (tr(0, 0, second), DR_RESET), "{before} cycles before");
        assert_eq!(b.errata(), errata);
    }
}

/// The same for RTC_TR, whose RTC_DR changes at midnight, with an APB cycle of
/// two of HCLK. A copy that changes nothing is no finding.
///
/// ES0287 rev 6 section 2.8.2: "Similarly, the RTC_DR register can be updated
/// after reading the RTC_TR register instead of being locked."
#[test]
fn reading_rtc_tr_an_apb_cycle_before_a_copy_does_not_keep_the_date() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::Erratum);
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 10).unwrap();
    let from = b.start(FAST, tr(0x23, 0x59, 0x58), DR_RESET);
    b.at(b.tick(from + 4) - 2);
    assert_eq!(b.read(reg::TR), Ok(tr(0x23, 0x59, 0x58)));
    assert_eq!((b.errata(), b.read(reg::DR)), (vec![], Ok(DR_RESET)));
    b.at(b.tick(from + 8) - 2);
    assert_eq!(b.read(reg::TR), Ok(tr(0x23, 0x59, 0x59)));
    b.at(b.tick(from + 8) + 1);
    assert_eq!(b.read(reg::DR), Ok(dr(0, 2, 1, 2)));
    assert_eq!(b.errata(), [F4.lock_erratum.unwrap()]);
}

/// Setting INIT again one to two RTCCLK cycles after clearing it is an erratum.
///
/// ES0287 rev 6 section 2.8.4: "the INITF flag is set immediately instead of
/// waiting for synchronization delay".
#[test]
fn init_set_again_too_soon_is_an_erratum() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::Erratum);
    b.start(FAST, 0, DR_RESET);
    b.at(b.mcu.cycles() + 730).set(reg::ISR, INIT);
    assert_eq!(b.isr(INITF), INITF, "at once");
    assert_eq!(b.errata(), [F4.init_erratum.unwrap()]);
}

/// A system reset leaves the calendar counting and the backup registers, and
/// clears the shadow registers, INIT, INITF and RSF. A backup domain reset
/// clears the backup registers.
///
/// RM0383 rev 4 sections 17.3.7, 17.3.13 and 17.6.4.
#[test]
fn only_a_backup_domain_reset_clears_the_backup_registers() {
    let mut b = bench();
    let from = b.start(FAST, tr(0x10, 0, 0), DR_RESET);
    b.set(reg::BKP0R, 0xDEAD_BEEF);
    b.at(b.edge(from + 5) + 10);
    b.mcu.reset(Reset::External).unwrap();
    assert_eq!((b.isr(INIT | INITF | RSF), b.time()), (0, (0, DR_RESET)));
    assert_eq!(b.read(reg::BKP0R), Ok(0xDEAD_BEEF));
    b.at_edge(from + 9);
    assert_eq!((b.isr(RSF), b.time()), (RSF, (tr(0x10, 0, 2), DR_RESET)));

    let mut b = unclocked();
    b.at(100).set(reg::BKP0R, 1);
    b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    assert_eq!(b.read(reg::BKP0R), Ok(0));
}

/// The backup registers take bytes and half-words. A write is repeated over the
/// word, and a read gives the bits at its address. The other registers take
/// words only.
///
/// RM0383 rev 4 section 2.1.7 has a narrow write made a word that repeats it.
/// An STM32F411RET6 does so with the backup registers.
#[test]
fn a_narrow_write_of_a_backup_register_is_repeated_over_the_word() {
    let mut b = bench();
    b.set(reg::BKP0R, 0x1122_3344);
    let bkp0r = RTC + reg::BKP0R;
    b.mcu.write(bkp0r + 1, Size::Byte, 0xAA).unwrap();
    assert_eq!(b.read(reg::BKP0R), Ok(0xAAAA_AAAA));
    b.mcu.write(bkp0r + 2, Size::Half, 0xBEEF).unwrap();
    assert_eq!(b.read(reg::BKP0R), Ok(0xBEEF_BEEF));
    assert_eq!(b.mcu.read(bkp0r + 3, Size::Byte), Ok(0xBE));
    assert_eq!(b.mcu.read(bkp0r, Size::Half), Ok(0xBEEF));
    let narrow = refused("an access to the RTC narrower than a word");
    assert_eq!(b.mcu.write(RTC + reg::WPR, Size::Byte, KEY1), narrow);
}

/// CALM masks cycles of RTCCLK for the calendar and its alarms, and a cycle
/// masked delays each tick after it.
///
/// RM0383 rev 4 section 17.3.11. On an STM32F411RET6 with CALM at 0x100, the
/// tick after the 2048th cycle is the first that is a cycle longer.
#[test]
fn calm_delays_the_calendar_and_its_alarms() {
    let mut b = bench();
    let from = b.start(ONE_HZ, 0, DR_RESET);
    b.set(reg::ALRMAR, EACH_SECOND).set(reg::CR, BYPSHAD | ALRAE).set(reg::CALR, 0x100);
    assert_eq!(b.read(reg::CALR), Ok(0x100));
    for (tick, late) in [(16, 0), (17, 1), (47, 1), (48, 2)] {
        let at = b.tick(from + 128 * tick + late);
        b.at(at - 1);
        assert_eq!(b.read(reg::SSR), Ok(256 - tick as u32), "tick {tick}");
        b.at(at);
        assert_eq!(b.read(reg::SSR), Ok(255 - tick as u32), "tick {tick}");
    }
    // Eight cycles are masked in the first second.
    b.at_edge(from + 32_768 + 7);
    assert_eq!((b.read(reg::TR), b.isr(ISR_ALRAF)), (Ok(0), 0));
    b.at_edge(from + 32_768 + 8);
    assert_eq!((b.read(reg::TR), b.isr(ISR_ALRAF)), (Ok(1), ISR_ALRAF));
}

/// Section 17.3.11: CALP adds a cycle for every 2048. The calendar gains 16
/// cycles a second.
#[test]
fn calp_hastens_the_calendar() {
    let mut b = bench();
    let from = b.start(ONE_HZ, 0, DR_RESET);
    b.set(reg::CR, BYPSHAD).set(reg::CALR, CALP);
    b.at(b.tick(from + 32_768 - 16) - 1);
    assert_eq!(b.read(reg::TR), Ok(0));
    b.at(b.tick(from + 32_768 - 16));
    assert_eq!(b.read(reg::TR), Ok(1));
}

/// The value of RTC_CALR stays through initialisation mode, and its cycle
/// starts again with the calendar.
///
/// On an STM32F411RET6, the masked cycle came as long after INIT was cleared
/// whenever RTC_CALR had been written.
#[test]
fn the_calibration_cycle_starts_as_init_is_cleared() {
    let mut b = bench();
    let from = b.start(ONE_HZ, 0, DR_RESET);
    b.set(reg::CR, BYPSHAD).set(reg::CALR, 0x100).at_edge(from + 3000);
    let from = b.start(ONE_HZ, 0, DR_RESET);
    b.at(b.tick(from + 128 * 17));
    assert_eq!(b.read(reg::SSR), Ok(255 - 16));
    b.at(b.tick(from + 128 * 17 + 1));
    assert_eq!(b.read(reg::SSR), Ok(255 - 17));
}

/// Section 17.3.11: "Within three ck_apre cycles after the write operation to
/// RTC_CALR, the new calibration settings take effect." On an STM32F411RET6
/// with PREDIV_A at 95, whose ticks are at 1920 and 2016 cycles, a write 1900
/// cycles after the start masked the cycle at 2048, and one after 1935 did not.
/// RECALPF fell at the fourth tick after a write.
#[test]
fn a_write_of_calr_counts_from_the_second_tick_and_clears_recalpf_at_the_fourth() {
    for (written, late) in [(1900, 1), (1935, 0)] {
        let mut b = bench();
        let from = b.start(95 << 16 | 0xFF, 0, DR_RESET);
        b.set(reg::CR, BYPSHAD).at_edge(from + written).set(reg::CALR, 0x100);
        assert_eq!(b.isr(RECALPF), RECALPF);
        b.at(b.tick(from + 96 * 22 + late) - 1);
        assert_eq!(b.read(reg::SSR), Ok(255 - 21));
        b.at(b.tick(from + 96 * 22 + late));
        assert_eq!(b.read(reg::SSR), Ok(255 - 22));
        let fourth = written / 96 + 4;
        b.at(b.tick(from + 96 * fourth + late) - 1);
        assert_eq!(b.isr(RECALPF), RECALPF);
        b.at(b.tick(from + 96 * fourth + late));
        assert_eq!(b.isr(RECALPF), 0);
    }
}

/// The wakeup timer counts RTCCLK uncalibrated, and ck_spre with the calendar.
///
/// On an STM32F411RET6 with CALM at 0x1FF, the calendar counted 8188 cycles
/// from one WUTF to the next 8192 cycles of RTCCLK later, where RM0383 rev 4
/// figure 159 has the calibration before the wakeup timer's prescaler.
#[test]
fn the_smooth_calibration_leaves_the_wakeup_timer_of_rtcclk_alone() {
    for (cr, count, from_start, late) in [(0, 511, false, 0), (0b100, 0, true, 16)] {
        let mut b = bench();
        let from = b.start(ONE_HZ, 0, DR_RESET);
        b.set(reg::CALR, 0x1FF).at_edge(from + 1000).set(reg::WUTR, count);
        let first = match from_start {
            true => from + 32_768 + late,
            false => b.next_edge() + 8192 + 2,
        };
        b.set(reg::CR, cr | WUTE);
        b.at(b.tick(first) - 1);
        assert_eq!(b.isr(ISR_WUTF), 0);
        b.at_edge(first);
        assert_eq!(b.isr(ISR_WUTF), ISR_WUTF);
    }
}

/// What was not measured of the smooth calibration, and what sections 17.3.11
/// and 17.6.16 rule out, is refused.
#[test]
fn what_is_not_modelled_of_the_smooth_calibration_is_refused() {
    let mut b = bench();
    let stopped = refused("a write to RTC_CALR while the calendar does not count");
    b.unlock();
    assert_eq!(b.write(reg::CALR, 1), stopped);
    let from = b.start(ONE_HZ, 0, DR_RESET);
    for (value, what) in [
        (1 << 9, "a reserved bit of RTC_CALR"),
        (CALW8 | CALW16, "RTC_CALR with both CALW8 and CALW16, which the manual rules out"),
        (CALP | CALW8, "smooth calibration with CALP and CALW8 or CALW16 (RTC_CALR)"),
        (CALP | CALW16, "smooth calibration with CALP and CALW8 or CALW16 (RTC_CALR)"),
    ] {
        assert_eq!(b.write(reg::CALR, value), refused(what));
    }
    b.set(reg::CALR, 1);
    assert_eq!(
        b.write(reg::CALR, 2),
        refused("a write to RTC_CALR while RTC_ISR's RECALPF is set")
    );
    assert_eq!(
        b.write(reg::ISR, INIT),
        refused("the RTC's initialisation mode while RTC_ISR's RECALPF is set")
    );
    assert_eq!(
        b.write(reg::CR, COE),
        refused("CALIB with the smooth calibration (RTC_CR COE, RTC_CALR)")
    );
    b.at_edge(from + 1000).set(reg::CALR, 0);
    b.at_edge(from + 2000).set(reg::CR, COE);
    assert_eq!(
        b.write(reg::CALR, 1),
        refused("smooth calibration while CALIB is on (RTC_CALR, RTC_CR COE)")
    );
}

/// The coarse calibration, the shift and RTC_CR's reserved bits are refused.
///
/// RM0383 rev 4 sections 17.6.3, 17.6.7 and 17.6.12.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    b.start(FAST, 0, DR_RESET);
    b.set(reg::ALRMAR, EACH_SECOND);
    for (offset, value, what) in [
        (reg::CR, DCE, "coarse calibration (RTC_CR DCE)"),
        (reg::CR, 1 << 24, "a reserved bit of RTC_CR"),
        (reg::CALIBR, 1, "coarse calibration (RTC_CALIBR)"),
        (reg::SHIFTR, 1, "a shift of the RTC's calendar (RTC_SHIFTR)"),
    ] {
        assert_eq!(b.write(offset, value), refused(what));
    }
}
