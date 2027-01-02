//! RTC tests, on a whole STM32F303RE whose core sleeps at the HSI's 8 MHz
//! while the test reads and writes registers at chosen cycles, as a debugger
//! would.
//!
//! PWR's clock and DBP are on. RCC_BDCR gives the RTC the LSE from cycle 0,
//! on a crystal that starts in 1 ms: its edges are about 244 cycles apart.

use f3_reg as reg;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::{Component, ComponentFault, Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::testing::{FAST, dr, tr};
use super::*;
use crate::crystal::LSE_HZ;
use crate::stm32f303::{Config, PART, Standalone, device};
use crate::testing::{boot0_low, crystal_place};

const RTC: u32 = 0x4000_2800;
const EXTI: u32 = 0x4001_0400;
const PWR_CR: u32 = 0x4000_7000;
/// PWR_CR's DBP. RM0316 rev 10 section 7.4.1.
const PWR_DBP: u32 = 1 << 8;
/// RCC_APB1ENR and its PWREN. RM0316 rev 10 section 9.4.8.
const RCC_APB1ENR: u32 = 0x4002_101C;
const PWREN: u32 = 1 << 28;
/// RCC_BDCR, with LSEDRV at its reset value, and its LSEON, RTCSEL for the
/// LSE, RTCEN and BDRST. RM0316 rev 10 section 9.4.9.
const RCC_BDCR: u32 = 0x4002_1020;
const LSEDRV: u32 = 0b11 << 3;
const FROM_LSE: u32 = LSEDRV | 1 << 15 | 0b01 << 8 | 1;
const BDRST: u32 = 1 << 16;

/// The flags of RTC_ISR. RM0316 rev 10 section 27.6.4.
const ISR_ALRAF: u32 = 1 << 8;
const ISR_ALRBF: u32 = 1 << 9;
const ISR_WUTF: u32 = 1 << 10;

/// EXTI's lines of the RTC and its registers. RM0316 rev 10 sections 14.2.6
/// and 14.3.
const ALARM_LINE: u32 = 1 << 17;
const TAMP_STAMP_LINE: u32 = 1 << 19;
const WKUP_LINE: u32 = 1 << 20;
const EXTI_IMR1: u32 = 0x00;
const EXTI_RTSR1: u32 = 0x08;
const EXTI_PR1: u32 = 0x14;
/// EXTI_IMR1's reset value. RM0316 rev 10 section 14.3.1.
const IMR1_RESET: u32 = 0x1F80_0000;

/// The vectors RTC_Alarm, TAMP_STAMP and RTC_WKUP. RM0316 rev 10 table 82.
const RTC_ALARM: u32 = 41;
const TAMP_STAMP: u32 = 2;
const RTC_WKUP: u32 = 3;

/// RCC_AHBENR, with its reset value and IOPCEN, and port C's MODER. RM0316 rev
/// 10 sections 9.4.6 and 11.4.1.
const RCC_AHBENR: u32 = 0x4002_1014;
const IOPCEN: u32 = 0x14 | 1 << 19;
const GPIOC_MODER: u32 = 0x4800_0800;

/// RTC_PRER as it resets: ck_spre at 1 Hz from the LSE. RM0316 rev 10 section
/// 27.3.3.
const ONE_HZ: u32 = PRER_RESET;

/// The LSE's start-up, in picoseconds.
const LSE_READY: u64 = 1_000_000_000;
/// A cycle of the 8 MHz HCLK, in picoseconds.
const CYCLE: u64 = 125_000;

/// The RTC refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: "RTC".into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    })
}

struct Bench {
    mcu: Standalone,
}

/// An F303 sleeping in a WFI loop, with PWR's clock and DBP on, and the LSE as
/// RTCCLK from cycle 0.
fn bench() -> Bench {
    let mut b = unclocked();
    crystal_place(&mut b.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
    b.mcu.write(RCC_BDCR, Size::Word, FROM_LSE).unwrap();
    b
}

/// As [`bench`], but without RTCCLK.
fn unclocked() -> Bench {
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
    fn enable(&mut self) {
        self.mcu.write(RCC_APB1ENR, Size::Word, PWREN).unwrap();
        self.mcu.write(PWR_CR, Size::Word, PWR_DBP).unwrap();
    }

    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(RTC + offset, Size::Word)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(RTC + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn isr(&mut self) -> u32 {
        self.read(reg::ISR).unwrap()
    }

    /// RTC_TR and RTC_DR, read as firmware does: RTC_TR first, which keeps
    /// RTC_DR until it is read.
    fn time(&mut self) -> (u32, u32) {
        (self.read(reg::TR).unwrap(), self.read(reg::DR).unwrap())
    }

    fn unlock(&mut self) -> &mut Self {
        self.set(reg::WPR, KEY1).set(reg::WPR, KEY2)
    }

    /// The first cycle at or after the LSE's edge `k`.
    fn edge(&self, k: u64) -> u64 {
        let ps = LSE_READY + k * 1_000_000_000_000 / LSE_HZ;
        ps.div_ceil(CYCLE)
    }

    /// The first LSE edge after the cycle the chip is at.
    fn next_edge(&self) -> u64 {
        let ps = self.mcu.cycles() * CYCLE;
        let mut k = ps.saturating_sub(LSE_READY) * LSE_HZ / 1_000_000_000_000;
        while self.edge(k) <= self.mcu.cycles() {
            k += 1;
        }
        k
    }

    /// A driver of a part outside the chip on `pad`, at low.
    fn outside(&mut self, pad: &str) -> DriverId {
        let part = self.mcu.sim.component_add("bench", None);
        self.mcu.sim.rails_set(part, self.mcu.rails);
        let net = self.mcu.pad(pad).unwrap();
        let driver = self.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
        self.mcu.drive(driver, Drive::Low);
        driver
    }

    /// Unlock the registers, set INIT, and run to INITF: the second RTCCLK
    /// edge after the write.
    fn init_enter(&mut self) -> &mut Self {
        self.unlock().set(reg::ISR, INIT);
        let initf = self.next_edge() + 1;
        self.at(self.edge(initf))
    }

    /// Set the calendar with RTC_PRER `prer` and RTC_CR `cr` in initialisation
    /// mode, and leave it. The edge from which the calendar counts: the fourth
    /// after INIT is cleared (RM0316 rev 10 section 27.3.7).
    fn start(&mut self, prer: u32, cr: u32, time: u32, date: u32) -> u64 {
        self.init_enter().set(reg::PRER, prer).set(reg::CR, cr);
        self.set(reg::TR, time).set(reg::DR, date);
        let from = self.next_edge() + 3;
        self.set(reg::ISR, 0);
        from
    }

    /// Unmask EXTI's `lines` and select their rising edges.
    fn route(&mut self, lines: u32) -> &mut Self {
        self.mcu.write(EXTI + EXTI_IMR1, Size::Word, IMR1_RESET | lines).unwrap();
        self.mcu.write(EXTI + EXTI_RTSR1, Size::Word, lines).unwrap();
        self
    }

    /// Whether the core sees interrupt `irq` requested.
    fn requests(&self, irq: u32) -> bool {
        let lines = self.mcu.chip.io.interrupts(self.mcu.cycles());
        lines.low() >> irq & 1 != 0
    }
}

/// After power-on, the registers read their reset values.
///
/// RM0316 rev 10 sections 27.6.1 to 27.6.19.
#[test]
fn registers_read_their_reset_values_after_power_on() {
    let mut b = unclocked();
    for register in F3_REGISTERS.iter().chain(&BACKUP_REGISTERS[..16]) {
        assert_eq!(b.read(register.offset).ok(), register.reset, "{}", register.name);
    }
    assert_eq!(b.read(reg::ISR), Ok(0b111), "WUTWF, ALRBWF and ALRAWF");
    assert_eq!((b.read(reg::DR), b.read(reg::PRER)), (Ok(0x2101), Ok(0x007F_00FF)));
}

/// A write is refused while PWR_CR's DBP is clear, and a read is not.
///
/// RM0316 rev 10 section 27.3.7: "DBP bit must be set in order to enable RTC
/// registers write access". What becomes of the write, it does not say.
#[test]
fn a_write_needs_dbp() {
    let mut b = bench();
    b.mcu.write(PWR_CR, Size::Word, 0).unwrap();
    let refusal = refused("a write to the RTC while PWR_CR's DBP is clear");
    assert_eq!(b.write(reg::WPR, KEY1), refusal);
    assert_eq!(b.write(reg::BKP0R, 1), refusal);
    assert_eq!(b.read(reg::PRER), Ok(PRER_RESET));
}

/// Alarm A matches a second after the calendar starts, 32 768 edges of the
/// LSE with the prescalers at their reset values, and sets ALRAF. Through EXTI
/// line 17 that requests RTC_Alarm: the line sets its pending bit at the cycle
/// after the flag, which requests the interrupt from the cycle after that.
///
/// RM0316 rev 10 sections 27.3.3, 27.3.5 and 27.5, and table 82.
#[test]
fn alarm_a_requests_rtc_alarm_through_exti_line_17_on_time_from_the_lse() {
    let mut b = bench();
    b.route(ALARM_LINE);
    let from = b.start(ONE_HZ, 0, tr(0x12, 0x34, 0x56), dr(0x24, 2, 0x12, 0x24));
    b.set(reg::ALRMAR, MSK4 | tr(0x12, 0x34, 0x57)).set(reg::CR, ALRAE | ALRAIE);
    let second = b.edge(from + 32_768);
    b.at(second - 1);
    assert_eq!((b.isr() & ISR_ALRAF, b.requests(RTC_ALARM)), (0, false));
    b.at(second);
    assert_eq!(b.isr() & ISR_ALRAF, ISR_ALRAF);
    b.at(second + 1);
    let pr = b.mcu.read(EXTI + EXTI_PR1, Size::Word).unwrap();
    assert_eq!((pr, b.requests(RTC_ALARM)), (ALARM_LINE, false));
    b.at(second + 2);
    assert!(b.requests(RTC_ALARM));
    assert_eq!(b.time(), (tr(0x12, 0x34, 0x57), dr(0x24, 2, 0x12, 0x24)));
}

/// Alarm B requests RTC_Alarm on the same line as alarm A.
///
/// RM0316 rev 10 sections 27.3.5 and 27.6.8, and table 140.
#[test]
fn alarm_b_requests_rtc_alarm_too() {
    let mut b = bench();
    b.route(ALARM_LINE);
    let from = b.start(FAST, 0, tr(0x01, 0, 0), DR_RESET);
    b.set(reg::ALRMBR, MSK4 | tr(0x01, 0, 0x02)).set(reg::CR, ALRBE | ALRBIE);
    b.at(b.edge(from + 8) - 1);
    assert_eq!(b.isr() & (ISR_ALRAF | ISR_ALRBF), 0);
    b.at(b.edge(from + 8) + 2);
    assert_eq!(b.isr() & (ISR_ALRAF | ISR_ALRBF), ISR_ALRBF);
    assert!(b.requests(RTC_ALARM));
}

/// Without its interrupt enable, or with its EXTI line masked, an alarm sets
/// its flag and requests no interrupt.
///
/// RM0316 rev 10 section 27.5: the EXTI line has to be enabled "in interrupt
/// mode", and table 140.
#[test]
fn an_alarm_requests_rtc_alarm_only_with_alraie_and_its_exti_line() {
    let mut b = bench();
    let from = b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2 | MSK1).set(reg::CR, ALRAE | ALRAIE);
    b.at(b.edge(from + 4) + 2);
    assert_eq!((b.isr() & ISR_ALRAF, b.requests(RTC_ALARM)), (ISR_ALRAF, false), "masked");
    let mut b = bench();
    b.route(ALARM_LINE);
    let from = b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2 | MSK1).set(reg::CR, ALRAE);
    b.at(b.edge(from + 4) + 2);
    assert_eq!((b.isr() & ISR_ALRAF, b.requests(RTC_ALARM)), (ISR_ALRAF, false), "no ALRAIE");
}

/// The wakeup timer, on RTCCLK / 16, sets WUTF every WUT + 1 periods of
/// ck_wut, and through EXTI line 20 requests RTC_WKUP.
///
/// RM0316 rev 10 sections 27.3.6 and 27.6.6: "The first assertion of WUTF
/// occurs (WUT+1) ck_wut cycles after WUTE is set", and section 27.3.7, as
/// "Each change of the RTC_CR register is taken into account after around 2
/// RTCCLK clock cycles": the model sets WUTF at the edge s + 16 (WUT + 1) + 2,
/// with s the first edge after the write.
// TODO: measure on hardware: the edge of the first WUTF after WUTE is set.
#[test]
fn the_wakeup_timer_requests_rtc_wkup_through_exti_line_20_on_time_from_the_lse() {
    let mut b = bench();
    b.route(WKUP_LINE);
    b.at(b.edge(10) + 5).unlock().set(reg::WUTR, 63);
    let s = b.next_edge();
    b.set(reg::CR, WUTE | WUTIE);
    let first = s + 16 * 64 + 2;
    b.at(b.edge(first) - 1);
    assert_eq!((b.isr() & ISR_WUTF, b.requests(RTC_WKUP)), (0, false));
    b.at(b.edge(first) + 2);
    assert_eq!(b.isr() & ISR_WUTF, ISR_WUTF);
    assert!(b.requests(RTC_WKUP));
    b.set(reg::ISR, !(ISR_WUTF | INIT));
    b.mcu.write(EXTI + EXTI_PR1, Size::Word, WKUP_LINE).unwrap();
    assert!(!b.requests(RTC_WKUP));
    b.at(b.edge(first + 16 * 64) - 1);
    assert_eq!(b.isr() & ISR_WUTF, 0);
    b.at(b.edge(first + 16 * 64) + 2);
    assert_eq!(b.isr() & ISR_WUTF, ISR_WUTF);
    assert!(b.requests(RTC_WKUP));
}

/// The wakeup timer on ck_spre with WUT 0 sets WUTF at each new second.
///
/// RM0316 rev 10 sections 27.3.6 and 27.6.3: WUCKSEL "10x: ck_spre (usually 1
/// Hz) clock is selected".
#[test]
fn the_wakeup_timer_counts_the_seconds_of_ck_spre() {
    let mut b = bench();
    let from = b.start(ONE_HZ, 0, 0, DR_RESET);
    b.set(reg::WUTR, 0).set(reg::CR, 0b100 | WUTE);
    b.at(b.edge(from + 32_768) - 1);
    assert_eq!(b.isr() & ISR_WUTF, 0);
    b.at(b.edge(from + 32_768));
    assert_eq!(b.isr() & ISR_WUTF, ISR_WUTF);
}

/// Writing 0 to a flag of RTC_ISR clears it and 1 leaves it, without the
/// keys, and INIT and RSF take writes only with them.
///
/// RM0316 rev 10 section 27.6.4, where the flags are "cleared by software by
/// writing 0", and section 27.3.7: the keys unlock every register "except for
/// RTC_TAFCR, RTC_BKPxR and RTC_ISR\[31:8\]".
#[test]
fn rtc_isr_flags_clear_on_0_without_the_keys() {
    let mut b = bench();
    let from = b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2 | MSK1).set(reg::ALRMBR, MSK4 | MSK3 | MSK2 | MSK1);
    b.set(reg::CR, ALRAE | ALRBE);
    b.at(b.edge(from + 4) + 2);
    assert_eq!(b.isr() & (ISR_ALRAF | ISR_ALRBF), ISR_ALRAF | ISR_ALRBF);
    b.set(reg::WPR, 0xFF);
    b.set(reg::ISR, !ISR_ALRAF);
    assert_eq!(b.isr() & (ISR_ALRAF | ISR_ALRBF | INIT), ISR_ALRBF, "INIT stays clear");
    b.set(reg::ISR, INIT | RSF);
    assert_eq!(b.isr() & (ISR_ALRBF | INIT | RSF), RSF, "ALRBF cleared, INIT locked");
}

/// The backup registers take writes without the keys, keep them over a system
/// reset, and an RTC domain reset clears them.
///
/// RM0316 rev 10 sections 27.3.7 and 27.6.19: "they are not reset by System
/// reset".
#[test]
fn backup_registers_keep_their_values_until_an_rtc_domain_reset() {
    let mut b = unclocked();
    b.at(100).set(reg::BKP0R, 0xDEAD_BEEF).set(reg::BKP0R + 4 * 15, 0x0102_0304);
    assert_eq!(b.read(reg::BKP0R), Ok(0xDEAD_BEEF));
    b.mcu.reset(Reset::External).unwrap();
    assert_eq!(b.read(reg::BKP0R), Ok(0xDEAD_BEEF));
    assert_eq!(b.read(reg::BKP0R + 4 * 15), Ok(0x0102_0304));
    b.enable();
    b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    b.mcu.write(RCC_BDCR, Size::Word, LSEDRV).unwrap();
    assert_eq!(b.read(reg::BKP0R), Ok(0));
}

/// A system reset leaves the calendar counting from the LSE, and clears the
/// shadow registers, INIT, INITF and RSF.
///
/// RM0316 rev 10 sections 27.3.9 and 27.6.4: "System reset: not affected
/// except INIT, INITF, and RSF bits which are cleared to '0'".
#[test]
fn a_system_reset_leaves_the_calendar_counting() {
    let mut b = bench();
    let from = b.start(FAST, 0, tr(0x10, 0, 0), DR_RESET);
    b.at(b.edge(from + 5) + 10);
    b.mcu.reset(Reset::External).unwrap();
    assert_eq!(b.isr() & (INIT | INITF | RSF), 0);
    assert_eq!(b.time(), (0, DR_RESET), "the shadow registers are reset");
    b.at(b.edge(from + 9));
    assert_eq!(b.isr() & RSF, RSF);
    assert_eq!(b.time(), (tr(0x10, 0, 2), DR_RESET));
}

/// The tamper inputs 1 and 2 are on PC13 and PA0, and an edge sets TAMP1F or
/// TAMP2F. RTC_TAMP3, on PE6, has no pin on an LQFP64. Through EXTI's line 19
/// they request TAMP_STAMP.
///
/// RM0316 rev 10 sections 27.3.14, 27.5, 27.6.4 and 27.6.16, and DocID026415
/// rev 5 table 13.
#[test]
fn tamper_inputs_1_and_2_are_on_pc13_and_pa0() {
    for (pad, tafcr, flag) in [("PC13", 1, 1 << 13), ("PA0", 1 << 3, 1 << 14)] {
        let mut b = unclocked();
        let driver = b.outside(pad);
        b.mcu.write(EXTI + EXTI_IMR1, Size::Word, TAMP_STAMP_LINE).unwrap();
        b.mcu.write(EXTI + EXTI_RTSR1, Size::Word, TAMP_STAMP_LINE).unwrap();
        b.at(100).set(reg::BKP0R, 1).set(reg::TAFCR, tafcr | TAMPIE);
        assert_eq!(b.isr() & TAMPERS << ISR_FLAGS, 0, "{pad}");
        b.mcu.drive(driver, Drive::High);
        b.at(200);
        assert_eq!(b.isr() & TAMPERS << ISR_FLAGS, flag, "{pad}");
        assert_eq!(b.read(reg::BKP0R), Ok(0), "{pad}");
        let requested = b.mcu.chip.io.interrupts(200).low() >> TAMP_STAMP & 1;
        assert_eq!(requested, 1, "{pad}");
    }
    let mut b = unclocked();
    let what = "a tamper input without a pin on the part's package (RTC_TAFCR TAMPxE)";
    assert_eq!(b.write(reg::TAFCR, 1 << 5), refused(what));
}

/// TAMP2TRG selects input 2's falling edge.
///
/// RM0316 rev 10 section 27.6.16.
#[test]
fn tamp2trg_selects_the_falling_edge_of_pa0() {
    let mut b = unclocked();
    let driver = b.outside("PA0");
    b.mcu.drive(driver, Drive::High);
    b.at(100).set(reg::TAFCR, 0b11 << 3);
    assert_eq!(b.isr() & 1 << 14, 0);
    b.mcu.drive(driver, Drive::Low);
    b.at(200);
    assert_eq!(b.isr() & 1 << 14, 1 << 14);
}

/// The control of PC13 to PC15 is not modelled.
///
/// RM0316 rev 10 section 27.6.16.
#[test]
fn the_control_of_pc13_to_pc15_is_refused() {
    let mut b = bench();
    let what = "the RTC's control of PC13 to PC15 (RTC_TAFCR PC13MODE to PC15MODE)";
    for bit in 19..24 {
        assert_eq!(b.write(reg::TAFCR, 1 << bit), refused(what));
    }
    assert_eq!(b.write(reg::TAFCR, 1 << 24), refused("a reserved bit of RTC_TAFCR"));
}

/// A rising edge of RTC_TS, PC13, takes a timestamp, and sets TSF at the second
/// tick of ck_apre.
///
/// RM0316 rev 10 section 27.3.13: "TSF is set 2 ck_apre cycles after the
/// time-stamp event occurs".
#[test]
fn rtc_ts_takes_a_timestamp() {
    let mut b = bench();
    let driver = b.outside("PC13");
    let from = b.start(FAST, 0, tr(1, 2, 3), DR_RESET);
    b.set(reg::CR, TSE);
    b.at(b.edge(from) + 10);
    b.mcu.drive(driver, Drive::High);
    b.at(b.edge(from + 2) - 1);
    assert_eq!(b.isr() & 1 << 11, 0);
    b.at(b.edge(from + 2) + 1);
    assert_eq!((b.isr() & 1 << 11, b.read(reg::TSTR)), (1 << 11, Ok(tr(1, 2, 3))));
}

/// RTC_ALARM on PC13 is push-pull with PC13VALUE set, and otherwise open drain,
/// for which PC13 has to be in input mode.
///
/// RM0316 rev 10 section 27.3.2, "In this particular case, the GPIO must be
/// configured as input", and table 136.
#[test]
fn rtc_alarm_in_open_drain_mode_needs_pc13_as_an_input() {
    let (output, osel) = (1 << 26, 0b01 << 21);
    let mut b = bench();
    let pc13 = b.mcu.pad("PC13").unwrap();
    b.unlock();
    b.mcu.write(RCC_AHBENR, Size::Word, IOPCEN).unwrap();
    b.mcu.write(GPIOC_MODER, Size::Word, output).unwrap();
    let what = "the RTC_ALARM output in open-drain mode on a pin whose GPIO is not in input mode, \
                which the manual rules out";
    assert_eq!(b.write(reg::CR, osel), refused(what));
    b.set(reg::TAFCR, ALARMOUTTYPE).set(reg::CR, osel | POL);
    b.at(b.mcu.cycles() + 4);
    assert_eq!(b.mcu.nets().level(pc13), Level::High, "push-pull, whatever the GPIO");
    assert_eq!(b.write(reg::TAFCR, 0), refused(what));
    b.mcu.write(GPIOC_MODER, Size::Word, 0).unwrap();
    b.set(reg::TAFCR, 0);
    b.at(b.mcu.cycles() + 4);
    assert_eq!(b.mcu.nets().level(pc13), Level::Floating, "open drain");
    assert!(b.mcu.write(GPIOC_MODER, Size::Word, output).is_err());
}

/// RTC_CR's bits that the G0's has past COE are reserved.
///
/// RM0316 rev 10 section 27.6.3: "Bits 31:24 Reserved".
#[test]
fn rtc_cr_refuses_its_reserved_bits() {
    let mut b = bench();
    b.unlock();
    assert_eq!(b.write(reg::CR, 1 << 24), refused("a reserved bit of RTC_CR"));
    assert_eq!(b.write(reg::CR, 1 << 7), refused("a reserved bit of RTC_CR"));
}

/// The RTC drives no line of the core's NVIC itself: EXTI has its vectors.
///
/// RM0316 rev 10 section 27.5: "All RTC interrupts are connected to the EXTI
/// controller."
#[test]
fn the_rtc_requests_its_interrupts_only_through_exti() {
    let mut b = bench();
    let from = b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::WUTR, 0).set(reg::CR, WUTE | WUTIE | 0b001);
    b.at(b.edge(from + 40));
    assert_eq!(b.isr() & ISR_WUTF, ISR_WUTF);
    assert_eq!(*b.mcu.chip.io.interrupts(b.mcu.cycles()), Lines::NONE);
    assert!(!b.requests(RTC_WKUP));
}

/// RTC_WUTR takes writes only while WUTE is clear and WUTWF set.
///
/// RM0316 rev 10 section 27.3.7: "Clear WUTE in RTC_CR to disable the wake-up
/// timer", then "Poll WUTWF until it is set", before programming WUT.
#[test]
fn rtc_wutr_is_refused_while_the_wakeup_timer_is_on() {
    let mut b = bench();
    b.at(b.edge(10) + 5).unlock().set(reg::CR, WUTE);
    let refusal = refused("a write to RTC_WUTR while WUTE is set or WUTWF clear");
    assert_eq!(b.write(reg::WUTR, 1), refusal);
    b.set(reg::CR, 0);
    assert_eq!(b.write(reg::WUTR, 1), refusal, "WUTWF still clear");
    b.at(b.edge(14));
    assert_eq!(b.isr() & WUTWF, WUTWF);
    b.set(reg::WUTR, 1);
    assert_eq!(b.read(reg::WUTR), Ok(1));
}
