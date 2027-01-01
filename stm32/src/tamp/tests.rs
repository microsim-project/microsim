//! TAMP tests, on a whole STM32G071, with the bench of its RTC's tests: the RTC
//! on the LSI, and DBP set.

use microsim_core::sim::Stop;
use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::*;
use crate::pwr::reg::{CR1 as PWR_CR1, SR1 as PWR_SR1};
use crate::pwr::{CR1_RESET as PWR_CR1_RESET, DBP, WUFI};
use crate::rtc::g0_tests::{BDRST, FROM_LSI, PWR, RCC_BDCR, bench, enable, refused_by, unclocked};
use crate::rtc::testing::{Bench, FAST, RCC_APBENR1, dr, tr};
use crate::rtc::{self, DR_RESET, reg as rtc_reg};

const TAMP_BASE: u32 = 0x4000_B000;
/// The bits of internal tampers 3 to 6. RM0444 rev 6 section 31.6.1.
const ITAMP: u32 = G0.internal;
/// The offsets of the backup registers.
const BACKUP: [u32; 5] = [0x100, 0x104, 0x108, 0x10C, 0x110];

fn refused<T>(what: &'static str) -> Result<T, Fault> {
    refused_by("TAMP", what)
}

fn read(b: &mut Bench, offset: u32) -> Result<u32, Fault> {
    b.mcu.read(TAMP_BASE + offset, Size::Word)
}

fn write(b: &mut Bench, offset: u32, value: u32) -> Result<(), Fault> {
    b.mcu.write(TAMP_BASE + offset, Size::Word, value)
}

fn set(b: &mut Bench, offset: u32, value: u32) {
    write(b, offset, value).unwrap();
}

fn backup(b: &mut Bench) -> [u32; 5] {
    BACKUP.map(|offset| read(b, offset).unwrap())
}

/// Fill the backup registers.
fn fill(b: &mut Bench) {
    for offset in BACKUP {
        set(b, offset, 0xCAFE_0000 | offset);
    }
}

fn filled() -> [u32; 5] {
    BACKUP.map(|offset| 0xCAFE_0000 | offset)
}

const RCC_IOPENR: u32 = 0x4002_1034;
const GPIOA: u32 = 0x5000_0000;
const GPIOC: u32 = 0x5000_0800;
/// The offsets of MODER, IDR and BSRR. RM0444 rev 6 section 6.4.
const MODER: u32 = 0x00;
const IDR: u32 = 0x10;
const BSRR: u32 = 0x18;
/// TAMP_CR1 with TAMP1E or TAMP2E.
const IN1: u32 = CR1_RESET | 1;
const IN2: u32 = CR1_RESET | 1 << 1;
/// TAMP_CR2's TAMP1TRG, TAMP2TRG and TAMP2NOER.
const TRG1: u32 = 1 << 24;
const TRG2: u32 = 1 << 25;
const NOER2: u32 = 1 << 1;

/// [`unclocked`], without RTCCLK, with PC13 and PA0, TAMP_IN1 and TAMP_IN2,
/// driven from outside to `pc13` and `pa0`, and the backup registers filled.
struct Pins {
    b: Bench,
    drivers: [DriverId; 2],
}

fn pins(pc13: Drive, pa0: Drive) -> Pins {
    pins_on(unclocked(), pc13, pa0)
}

/// [`pins`], with the LSI as RTCCLK from cycle 0, whose edge `k` is at cycle
/// `1280 + 500 * k`.
fn sampled(pc13: Drive, pa0: Drive) -> Pins {
    let mut p = pins_on(bench(), pc13, pa0);
    p.after_edge(1);
    p
}

fn pins_on(mut b: Bench, pc13: Drive, pa0: Drive) -> Pins {
    let part = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let drivers = ["PC13", "PA0"].map(|pin| {
        let net = b.mcu.pad(pin).unwrap();
        b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
    });
    let mut pins = Pins { b, drivers };
    pins.drive(0, pc13).drive(1, pa0);
    fill(&mut pins.b);
    pins
}

impl Pins {
    /// Drive TAMP_INx, x from 1, from outside, and let a few cycles pass.
    fn drive(&mut self, input: usize, drive: Drive) -> &mut Self {
        self.b.mcu.drive(self.drivers[input], drive);
        self.run()
    }

    fn run(&mut self) -> &mut Self {
        let cycle = self.b.mcu.cycles() + 4;
        self.b.at(cycle);
        self
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        set(&mut self.b, offset, value);
        self.run()
    }

    fn sr(&mut self) -> u32 {
        read(&mut self.b, reg::SR).unwrap()
    }

    /// Run to just after RTCCLK edge `k`.
    fn after_edge(&mut self, k: u64) -> &mut Self {
        let cycle = self.b.edge(k) + 1;
        self.b.at(cycle);
        self
    }

    /// TAMP_SR just before RTCCLK edge `k`, and at it.
    fn rises_at(&mut self, k: u64) -> (u32, u32) {
        let cycle = self.b.edge(k) - 1;
        let before = self.b.at(cycle).mcu.read(TAMP_BASE + reg::SR, Size::Word).unwrap();
        let cycle = self.b.edge(k);
        let at = self.b.at(cycle).mcu.read(TAMP_BASE + reg::SR, Size::Word).unwrap();
        (before, at)
    }
}

/// TAMP_FLTCR with TAMPFREQ `freq`, TAMPFLT `flt` and TAMPPUDIS, without
/// precharge.
fn without_precharge(freq: u32, flt: u32) -> u32 {
    freq | flt << 3 | TAMPPUDIS
}

/// The calendar one second before its largest value, 99-12-31 23:59:59, with a
/// second every four edges. The edge at which it reaches it.
fn before_the_overflow(b: &mut Bench) -> u64 {
    b.start(FAST, 0, tr(0x23, 0x59, 0x58), dr(0x99, 4, 0x12, 0x31)) + 4
}

/// After an RTC domain reset, the registers read their reset values, whatever
/// was in them.
///
/// RM0444 rev 6 sections 31.6.1 to 31.6.8.
#[test]
fn registers_read_their_reset_values_after_an_rtc_domain_reset() {
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    fill(&mut b);
    b.at(b.edge(overflow));
    set(&mut b, reg::CR1, CR1_RESET & !ITAMP);
    set(&mut b, reg::CR2, 0x0707_0007);
    set(&mut b, reg::FLTCR, 0xFF);
    set(&mut b, reg::IER, ITAMP5);
    // The flag stays as the calendar is set back.
    b.start(FAST, 0, 0, DR_RESET);
    assert!(b.requested());
    b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    b.at(b.mcu.cycles() + 2);
    assert!(!b.requested(), "at once");
    assert_eq!(
        read(&mut b, reg::CR1),
        refused("an access to TAMP while RCC_BDCR's BDRST holds it in reset")
    );
    b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    for register in REGISTERS {
        assert_eq!(read(&mut b, register.offset).ok(), register.reset, "{}", register.name);
    }
}

/// The backup registers keep what is written to them, through a system reset
/// too, and lose it with the RTC domain's reset and at power-on.
///
/// RM0444 rev 6 sections 31.3.4 and 31.6.8.
#[test]
fn the_backup_registers_survive_a_system_reset() {
    let mut b = unclocked();
    fill(&mut b);
    assert_eq!(backup(&mut b), filled());
    for cause in [Reset::External, Reset::Software, Reset::Watchdog] {
        b.mcu.reset(cause).unwrap();
        enable(&mut b);
        assert_eq!(backup(&mut b), filled(), "{cause:?}");
    }
    b.at(b.mcu.cycles() + 10);
    b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    assert_eq!(backup(&mut b), [0; 5]);
    fill(&mut b);
    b.mcu.reset(Reset::PowerOn).unwrap();
    enable(&mut b);
    assert_eq!(backup(&mut b), [0; 5]);
}

/// The registers keep their settings, through a system reset too.
///
/// RM0444 rev 6 sections 31.6.1 to 31.6.4: "System reset: not affected".
#[test]
fn the_settings_survive_a_system_reset() {
    let mut b = unclocked();
    let settings = [
        (reg::CR1, 0xFFEB_0000),
        (reg::CR2, 0x0503_0005),
        (reg::FLTCR, 0xA5),
        (reg::IER, 0x0034_0004),
    ];
    for (offset, value) in settings {
        set(&mut b, offset, value);
    }
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    for (offset, value) in settings {
        assert_eq!(read(&mut b, offset), Ok(value), "{offset:#x}");
    }
}

/// ITAMP5F rises as the calendar reaches its largest value, and erases the
/// backup registers. They read 0 and take no writes until it is cleared.
///
/// RM0444 rev 6 section 31.6.1, ITAMP5E: "a tamper is generated when the RTC
/// calendar reaches its maximum value, on the 31st of December 99, at
/// 23:59:59." Section 31.6.8: "It is forced to reset value as long as there is
/// at least one internal or external tamper flag being set."
#[test]
fn the_calendars_overflow_erases_the_backup_registers() {
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    fill(&mut b);
    // It ticks on a falling edge, half a period before the rising one.
    let tick = b.edge(overflow) - b.period / 2;
    b.at(tick - 1);
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(0), filled()));
    b.at(tick + 1);
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(ITAMP5), [0; 5]));
    fill(&mut b);
    assert_eq!(backup(&mut b), [0; 5]);
    set(&mut b, reg::SCR, ITAMP & !ITAMP5);
    assert_eq!(read(&mut b, reg::SR), Ok(ITAMP5), "CITAMP5F alone clears it");
    set(&mut b, reg::SCR, ITAMP5);
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(0), [0; 5]));
    fill(&mut b);
    // The calendar stands still, and a system reset does not repeat the tamper.
    b.at(b.edge(overflow + 20));
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    b.at(b.edge(overflow + 40));
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(0), filled()));
}

/// The overflow is a tamper at whatever pace the calendar counts, and again
/// once it is set back.
///
/// RM0444 rev 6 sections 30.3.4 and 31.6.1.
#[test]
fn the_calendar_can_overflow_again() {
    let mut b = bench();
    for _ in 0..2 {
        // PREDIV_A = 1 and PREDIV_S = 4: a second every ten edges, the first
        // with SS at 4.
        let time = tr(0x23, 0x59, 0x56);
        let overflow = b.start(0x0001_0004, 0, time, dr(0x99, 4, 0x12, 0x31)) + 30;
        let tick = b.edge(overflow) - b.period / 2;
        b.at(tick - 1);
        assert_eq!(read(&mut b, reg::SR), Ok(0));
        b.at(tick + 1);
        assert_eq!(read(&mut b, reg::SR), Ok(ITAMP5));
        set(&mut b, reg::SCR, ITAMP5);
    }
}

/// A calendar that initialisation mode stops, or that firmware sets back, does
/// not overflow.
#[test]
fn a_calendar_stopped_before_its_end_does_not_overflow() {
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    b.at(b.edge(overflow - 3) + 10).init_enter();
    b.at(b.edge(overflow + 10));
    assert_eq!(read(&mut b, reg::SR), Ok(0));
    b.set(rtc_reg::TR, 0).set(rtc_reg::DR, DR_RESET).set(rtc_reg::ICSR, 0);
    b.at(b.edge(overflow + 40));
    assert_eq!(read(&mut b, reg::SR), Ok(0));
}

/// Without ITAMP5E the calendar's overflow is no tamper.
///
/// RM0444 rev 6 section 31.6.1: "0: Internal tamper 5 disabled."
#[test]
fn the_overflow_needs_itamp5e() {
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    fill(&mut b);
    set(&mut b, reg::CR1, CR1_RESET & !ITAMP5);
    b.at(b.edge(overflow + 10));
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(0), filled()));
}

/// ITAMP5F with ITAMP5IE sets ITAMP5MF and requests the interrupt, on the RTC's
/// vector, and drives PWR's internal wake-up line, through a system reset too.
///
/// RM0444 rev 6 table 61, sections 4.4.5 and 31.5.
#[test]
fn itamp5f_requests_the_interrupt_with_itamp5ie() {
    let wufi = |b: &mut Bench| b.mcu.read(PWR + PWR_SR1, Size::Word).unwrap() & WUFI != 0;
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    b.at(b.edge(overflow) + 1);
    assert_eq!(read(&mut b, reg::SR), Ok(ITAMP5));
    assert_eq!((read(&mut b, reg::MISR), b.requested(), wufi(&mut b)), (Ok(0), false, false));
    set(&mut b, reg::IER, ITAMP5);
    b.at(b.mcu.cycles() + 2);
    assert_eq!((read(&mut b, reg::MISR), b.requested(), wufi(&mut b)), (Ok(ITAMP5), true, true));
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    b.at(b.mcu.cycles() + 2);
    assert_eq!((b.requested(), wufi(&mut b)), (true, true));
    set(&mut b, reg::SCR, ITAMP5);
    b.at(b.mcu.cycles() + 2);
    assert_eq!((read(&mut b, reg::MISR), b.requested(), wufi(&mut b)), (Ok(0), false, false));
}

/// A write is refused while PWR_CR1's DBP is clear, and a read is not.
///
/// RM0444 rev 6 section 31.3.3: "DBP bit must be set in order to enable TAMP
/// registers write access." What becomes of the write, it does not say.
#[test]
fn a_write_needs_dbp() {
    let mut b = unclocked();
    fill(&mut b);
    b.mcu.write(PWR + PWR_CR1, Size::Word, PWR_CR1_RESET).unwrap();
    let refusal = refused("a write to TAMP while PWR_CR1's DBP is clear");
    assert_eq!(write(&mut b, reg::BKP0R, 0), refusal);
    assert_eq!(write(&mut b, reg::SCR, ITAMP5), refusal);
    assert_eq!(backup(&mut b), filled());
    b.mcu.write(PWR + PWR_CR1, Size::Word, PWR_CR1_RESET | DBP).unwrap();
    set(&mut b, reg::BKP0R, 0);
}

/// An access without RTCAPBEN, or narrower than a word, is refused.
///
/// RM0444 rev 6 sections 5.4.15 and 31.6.
#[test]
fn an_access_the_manual_rules_out_is_refused() {
    let mut b = unclocked();
    for size in [Size::Byte, Size::Half] {
        let read = b.mcu.read(TAMP_BASE + reg::BKP0R, size);
        assert_eq!(read, refused("an access to TAMP narrower than a word"));
    }
    b.mcu.write(RCC_APBENR1, Size::Word, 1 << 28).unwrap();
    let what = "TAMP with its clock disabled in RCC_APBENR1 (RTCAPBEN)";
    assert_eq!(read(&mut b, reg::CR1), refused(what));
}

/// What the model leaves out, and what the manual rules out, is refused.
///
/// RM0444 rev 6 sections 31.3.4 and 31.6.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = unclocked();
    let unpinned = "a tamper input without a pin on the part's package (TAMP_CR1 TAMPxE)";
    for (offset, value, what) in [
        (reg::CR1, CR1_RESET | 1 << 2, unpinned),
        (reg::CR1, CR1_RESET | 1 << 3, "a reserved bit of TAMP_CR1"),
        (reg::CR1, CR1_RESET & !(1 << 22), "a reserved bit of TAMP_CR1"),
        (reg::CR2, 1 << 3, "a reserved bit of TAMP_CR2"),
        (reg::FLTCR, 1 << 8, "a reserved bit of TAMP_FLTCR"),
        (reg::IER, 1 << 17, "a reserved bit of TAMP_IER"),
        (reg::SCR, 1 << 22, "a reserved bit of TAMP_SCR"),
    ] {
        assert_eq!(write(&mut b, offset, value), refused(what), "{offset:#x} {value:#x}");
    }
    set(&mut b, reg::CR2, 1 << 17);
    let what = "TAMP_IER's TAMPxIE with TAMP_CR2's TAMPxMSK set, which is not allowed";
    set(&mut b, reg::IER, 1);
    assert_eq!(write(&mut b, reg::IER, 1 << 1), refused(what));
}

/// A rising edge of TAMP_IN2 sets TAMP2F at once, without RTCCLK, and erases
/// the backup registers, which then take no writes.
///
/// RM0444 rev 6 sections 31.3.4 and 31.6.8: with TAMPFLT 0, "No latency". A
/// revision B STM32G071 on a NUCLEO-G071RB has the flag by the second read of
/// TAMP_SR after the write that enables the input.
#[test]
fn a_rising_edge_of_tamp_in2_sets_its_flag_and_erases_the_backup_registers() {
    let mut p = pins(Drive::Low, Drive::Low);
    p.set(reg::CR1, IN2);
    assert_eq!((p.sr(), backup(&mut p.b)), (0, filled()));
    p.drive(1, Drive::High);
    assert_eq!((p.sr(), backup(&mut p.b)), (1 << 1, [0; 5]));
    set(&mut p.b, BACKUP[0], 1);
    assert_eq!(backup(&mut p.b), [0; 5]);
    p.set(reg::SCR, 1 << 1);
    set(&mut p.b, BACKUP[0], 1);
    assert_eq!(read(&mut p.b, BACKUP[0]), Ok(1));
}

/// A rising edge of TAMP_IN1 sets TAMP1F, as TAMP_IN2's does TAMP2F.
///
/// RM0444 rev 6 section 31.3.4.
#[test]
fn a_rising_edge_of_tamp_in1_sets_its_flag() {
    let mut p = pins(Drive::Low, Drive::Low);
    p.set(reg::CR1, IN1 | 1 << 1).drive(1, Drive::High).set(reg::SCR, 1 << 1);
    p.drive(0, Drive::High);
    assert_eq!(p.sr(), 1);
}

/// With TAMPxTRG set, a falling edge sets the flag, and a rising one does not.
///
/// RM0444 rev 6 section 31.6.2, TAMP2TRG: "Tamper 2 input falling edge and low
/// level triggers a tamper detection event."
#[test]
fn a_falling_edge_sets_the_flag_with_tampxtrg() {
    let mut p = pins(Drive::Low, Drive::High);
    p.set(reg::CR2, TRG2).set(reg::CR1, IN2);
    p.drive(1, Drive::Low);
    assert_eq!(p.sr(), 1 << 1);
    p.set(reg::SCR, 1 << 1).drive(1, Drive::High);
    assert_eq!(p.sr(), 0);
}

/// An input enabled at its active level sets its flag if that is high, and
/// not if it is low.
///
/// RM0444 rev 6 section 31.3.4: "When TAMPFLT = 00 and TAMPxTRG = 0 (rising
/// edge detection), a tamper event may be detected by hardware if the tamper
/// input is already at high level before enabling the tamper detection." A
/// revision B STM32G071 on a NUCLEO-G071RB sets TAMP2F so every time, and
/// never with TAMP2TRG set and the pin low.
#[test]
fn an_input_enabled_at_high_sets_its_flag_and_one_enabled_at_low_does_not() {
    for (trg, level, set) in [(0, Drive::High, true), (TRG2, Drive::Low, false)] {
        let mut p = pins(Drive::Low, level);
        p.set(reg::CR2, trg).set(reg::CR1, IN2);
        assert_eq!(p.sr(), if set { 1 << 1 } else { 0 }, "{trg:#x}");
    }
}

/// An input on a pad in the RTC domain, such as PC13, sees its pin while it is
/// disabled too, so that enabling it at its active level sets nothing. The next
/// edge sets the flag.
///
/// RM0444 rev 6 section 4.1.2 has PC13 in the RTC domain. A revision B
/// STM32G071 on a NUCLEO-G071RB, whose button B1 pulls PC13 up, never sets
/// TAMP1F as TAMP1E is set with TAMP1TRG 0, but does as TAMP1TRG then goes
/// from 1 to 0, or as the pin rises.
#[test]
fn an_input_in_the_rtc_domain_enabled_at_its_active_level_sets_no_flag() {
    for trg in [0, TRG1] {
        let level = if trg == 0 { Drive::High } else { Drive::Low };
        let mut p = pins(level, Drive::Low);
        p.set(reg::CR2, trg).set(reg::CR1, IN1);
        assert_eq!(p.sr(), 0, "{trg:#x}");
    }
    let mut p = pins(Drive::High, Drive::Low);
    p.set(reg::CR2, TRG1).set(reg::CR1, IN1).set(reg::CR2, 0);
    assert_eq!(p.sr(), 1);
    let mut p = pins(Drive::High, Drive::Low);
    p.set(reg::CR1, IN1).drive(0, Drive::Low).drive(0, Drive::High);
    assert_eq!(p.sr(), 1);
}

/// A change of TAMPxTRG while the input is on sets the flag if the pin is at
/// the level it makes active.
///
/// A revision B STM32G071 on a NUCLEO-G071RB sets TAMP2F as TAMP2TRG goes from
/// 0 to 1 with the pin low and from 1 to 0 with it high, and not as it goes
/// from 0 to 1 with it high.
#[test]
fn a_change_of_tampxtrg_to_the_pins_level_sets_the_flag() {
    for (level, from, to, set) in
        [(Drive::Low, 0, TRG2, true), (Drive::High, TRG2, 0, true), (Drive::High, 0, TRG2, false)]
    {
        let mut p = pins(Drive::Low, level);
        p.set(reg::CR2, from).set(reg::CR1, IN2).set(reg::SCR, 1 << 1);
        p.set(reg::CR2, to);
        assert_eq!(p.sr(), if set { 1 << 1 } else { 0 }, "{level:?} {from:#x}");
    }
}

/// The detection is of edges: a flag cleared while the pin stays at its active
/// level is not set again, and the next edge sets it. Clearing TAMPxE never
/// sets it.
///
/// RM0444 rev 6 section 31.3.4. A revision B STM32G071 on a NUCLEO-G071RB has
/// it so.
#[test]
fn a_flag_is_set_by_edges_and_not_by_levels() {
    let mut p = pins(Drive::Low, Drive::Low);
    p.set(reg::CR1, IN2).drive(1, Drive::High).set(reg::SCR, 1 << 1);
    assert_eq!(p.sr(), 0);
    p.drive(1, Drive::Low).drive(1, Drive::High);
    assert_eq!(p.sr(), 1 << 1);
    for trg in [0, TRG2] {
        p.set(reg::SCR, 1 << 1).set(reg::CR2, trg).set(reg::CR1, CR1_RESET);
        assert_eq!(p.sr(), 0, "{trg:#x}");
        p.set(reg::CR1, IN2);
    }
}

/// With TAMPxNOER, the flag leaves the backup registers alone, and they take
/// writes.
///
/// RM0444 rev 6 section 31.6.2, TAMP2NOER: "Tamper 2 event does not erase the
/// backup registers." Section 31.6.8 has them forced to their reset value
/// while any flag is set, but a revision B STM32G071 on a NUCLEO-G071RB takes a
/// write to TAMP_BKP0R with TAMP2F set and TAMP2NOER.
#[test]
fn tampxnoer_keeps_the_backup_registers() {
    let mut p = pins(Drive::Low, Drive::Low);
    p.set(reg::CR2, NOER2).set(reg::CR1, IN2).drive(1, Drive::High);
    assert_eq!((p.sr(), backup(&mut p.b)), (1 << 1, filled()));
    set(&mut p.b, BACKUP[0], 1);
    assert_eq!(read(&mut p.b, BACKUP[0]), Ok(1));
}

/// TAMP2F with TAMP2IE sets TAMP2MF and requests the interrupt.
///
/// RM0444 rev 6 sections 31.5 and 31.6.6.
#[test]
fn tamp2f_requests_the_interrupt_with_tamp2ie() {
    let mut p = pins(Drive::Low, Drive::Low);
    p.set(reg::IER, 1 << 1).set(reg::CR1, IN2).drive(1, Drive::High);
    assert_eq!((read(&mut p.b, reg::MISR), p.b.requested()), (Ok(1 << 1), true));
    p.set(reg::SCR, 1 << 1);
    assert_eq!((read(&mut p.b, reg::MISR), p.b.requested()), (Ok(0), false));
}

/// While TAMPxE is set, TAMP has the pin: the port's output does not drive it,
/// and IDR still reads it. Clearing TAMPxE gives it back.
///
/// RM0444 rev 6 section 30.3.3 and table 153 give PC13 "TAMP_IN1 input
/// floating", "whatever the GPIO configuration". A revision B STM32G071 on a
/// NUCLEO-G071RB has it so on PA0 too, and lets go of PC13, driven low by its
/// GPIO, as TAMP1E is set.
#[test]
fn tamp_has_the_pin_of_an_enabled_input() {
    let mut p = pins(Drive::Low, Drive::HighZ);
    p.b.mcu.sim.allow(FindingKind::FloatingInput);
    write_at(&mut p.b, RCC_IOPENR, 1 << 2 | 1);
    let moder = read_at(&mut p.b, GPIOA + MODER);
    write_at(&mut p.b, GPIOA + MODER, moder & !0b11 | 0b01);
    write_at(&mut p.b, GPIOA + BSRR, 1);
    p.run();
    let pa0 = p.b.mcu.pad("PA0").unwrap();
    assert_eq!(p.b.mcu.nets().level(pa0), Level::High);
    p.set(reg::CR1, IN2);
    assert_eq!(p.b.mcu.nets().level(pa0), Level::Floating);
    p.drive(1, Drive::High);
    assert_eq!(read_at(&mut p.b, GPIOA + IDR) & 1, 1);
    p.drive(1, Drive::HighZ).set(reg::CR1, CR1_RESET);
    assert_eq!(p.b.mcu.nets().level(pa0), Level::High);
    let moder = read_at(&mut p.b, GPIOC + MODER);
    write_at(&mut p.b, GPIOC + MODER, moder & !(0b11 << 26) | 0b01 << 26);
    p.drive(0, Drive::HighZ).set(reg::CR1, IN1);
    let pc13 = p.b.mcu.pad("PC13").unwrap();
    assert_eq!(p.b.mcu.nets().level(pc13), Level::Floating);
}

/// A floating tamper input is a finding.
#[test]
fn a_floating_tamper_input_is_a_finding() {
    let mut p = pins(Drive::Low, Drive::HighZ);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, .. }, .. }) =
        write(&mut p.b, reg::CR1, IN2)
    else {
        panic!("no finding")
    };
    assert_eq!(kind, FindingKind::FloatingInput);
}

/// TAMPxMSK is refused in edge detection, which does not have it.
///
/// RM0444 rev 6 section 31.3.4: the mask "is available only when the tamper is
/// configured in the Level detection with filtering".
#[test]
fn tampxmsk_is_refused_in_edge_detection() {
    let mut p = pins(Drive::Low, Drive::Low);
    p.set(reg::CR2, 1 << 17);
    let masked = "TAMP_CR2's TAMPxMSK in edge detection, which only level detection with \
                  filtering has";
    assert_eq!(write(&mut p.b, reg::CR1, IN2), refused(masked));
    p.set(reg::CR2, 0).set(reg::CR1, IN2);
    assert_eq!(write(&mut p.b, reg::CR2, 1 << 17), refused(masked));
}

/// With filtering, the flag rises at the third tick of ck_apre after the last
/// of TAMPFLT's samples in a row at the active level, the first of which comes
/// 30 RTCCLK edges after the write that enables the input and the others every
/// RTCCLK / 256 with TAMPFREQ 7.
///
/// RM0444 rev 6 sections 31.3.4 and 31.6.3: "Tamper event is activated after 2
/// consecutive samples at the active level", and the flag follows "3 ck_apre
/// cycles" after. With PREDIV_A at its reset value 127 and no calendar, ck_apre
/// ticks every 128 edges here from RTCEN. A revision B STM32G071 on a
/// NUCLEO-G071RB has the flag 542 to 670 LSE edges after the write, by the
/// phase of ck_apre.
#[test]
fn a_filtered_input_flags_after_its_samples_and_three_ticks_of_ck_apre() {
    let mut p = sampled(Drive::High, Drive::Low);
    p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, TRG1);
    p.after_edge(10).set(reg::CR1, IN1);
    // Samples at edges 40 and 296, and ticks at 384, 512 and 640.
    assert_eq!(p.rises_at(640), (0, 1));
}

/// Each sample further that TAMPFLT asks for takes one period of TAMPFREQ.
///
/// RM0444 rev 6 section 31.6.3. With PREDIV_A 0, the three ticks of ck_apre are
/// three edges. A revision B STM32G071 on a NUCLEO-G071RB has the flag 289 LSE
/// edges after the write with 2 samples at RTCCLK / 256, 801 with 4, 1825 with
/// 8, and 545 with 2 at RTCCLK / 512.
#[test]
fn the_samples_take_periods_of_tampfreq() {
    for (freq, flt, edges) in [(7, 1, 289), (7, 2, 801), (7, 3, 1825), (6, 1, 545)] {
        let mut p = sampled(Drive::High, Drive::Low);
        p.b.start(FAST, 0, 0, DR_RESET);
        p.set(reg::FLTCR, without_precharge(freq, flt)).set(reg::CR2, TRG1);
        let from = p.b.next_edge() + 1;
        p.after_edge(from).set(reg::CR1, IN1);
        assert_eq!(p.rises_at(from + edges), (0, 1), "{freq} {flt}");
    }
}

/// A sample at the inactive level starts the count again.
///
/// RM0444 rev 6 section 31.3.4: "consecutive samples".
#[test]
fn a_sample_at_the_inactive_level_starts_the_count_again() {
    let mut p = sampled(Drive::Low, Drive::Low);
    p.b.start(FAST, 0, 0, DR_RESET);
    p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, TRG1);
    let from = p.b.next_edge() + 1;
    // Samples at from + 30, + 286 and + 542.
    p.after_edge(from).set(reg::CR1, IN1).after_edge(from + 100).drive(0, Drive::High);
    assert_eq!(p.rises_at(from + 545), (0, 1));
}

/// TAMPxTRG 0 makes the low level the active one, and 1 the high one.
///
/// RM0444 rev 6 section 31.6.2: "If TAMPFLT ≠ 00 Tamper 1 input staying low
/// triggers a tamper detection event." A revision B STM32G071 on a
/// NUCLEO-G071RB does not set the flag with PC13 high and TAMP1TRG 0.
#[test]
fn tampxtrg_selects_the_active_level_with_filtering() {
    for (level, trg, set) in
        [(Drive::High, 0, false), (Drive::Low, 0, true), (Drive::Low, TRG1, false)]
    {
        let mut p = sampled(level, Drive::Low);
        p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, trg).set(reg::CR1, IN1);
        p.after_edge(1000);
        assert_eq!(p.sr(), u32::from(set), "{level:?} {trg:#x}");
    }
}

/// After the flag, the count starts again from the next sample: those up to
/// the flag and while it is set do not count.
///
/// RM0444 rev 6 section 31.3.4: "A new tamper occurring on the same pin during
/// this period and as long as TAMPxF is set cannot be detected." A revision B
/// STM32G071 on a NUCLEO-G071RB has the flag again 512 edges after it is
/// cleared, with PREDIV_A 0 and 2 samples at RTCCLK / 256.
#[test]
fn a_cleared_flag_rises_again_after_new_samples() {
    let mut p = sampled(Drive::High, Drive::Low);
    p.b.start(FAST, 0, 0, DR_RESET);
    p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, TRG1);
    let from = p.b.next_edge() + 1;
    p.after_edge(from).set(reg::CR1, IN1).after_edge(from + 289);
    assert_eq!(p.sr(), 1);
    p.after_edge(from + 1000).set(reg::SCR, 1);
    // The samples at from + 1054 and 1310.
    assert_eq!(p.rises_at(from + 1313), (0, 1));
}

/// The precharge pulls a floating pin up before each sample, for TAMPPRCH
/// edges, so that it reads high. Without it, TAMPPUDIS, the pin floats, which
/// reads low and is a finding.
///
/// RM0444 rev 6 sections 31.3.4 and 31.6.3. A revision B STM32G071 on a
/// NUCLEO-G071RB flags PA0, floating, at its high level with the precharge, and
/// at its low level without it.
#[test]
fn the_precharge_pulls_the_pin_up_before_each_sample() {
    let mut p = sampled(Drive::Low, Drive::HighZ);
    p.b.start(FAST, 0, 0, DR_RESET);
    p.b.mcu.sim.allow(FindingKind::FloatingInput);
    // TAMPPRCH 2: four edges.
    p.set(reg::FLTCR, 7 | 1 << 3 | 2 << 5).set(reg::CR2, TRG2);
    let from = p.b.next_edge() + 1;
    p.after_edge(from).set(reg::CR1, IN2);
    let pa0 = p.b.mcu.pad("PA0").unwrap();
    for (edge, level) in
        [(from + 25, Level::Floating), (from + 27, Level::High), (from + 31, Level::Floating)]
    {
        p.after_edge(edge);
        assert_eq!(p.b.mcu.nets().level(pa0), level, "{edge}");
    }
    assert_eq!(p.rises_at(from + 289), (0, 1 << 1));
    let mut p = sampled(Drive::Low, Drive::HighZ);
    p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, TRG2).set(reg::CR1, IN2);
    let cycle = p.b.edge(1000);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, .. }, .. }) =
        p.b.mcu.advance_to(p.b.mcu.time_of_cycle(cycle))
    else {
        panic!("no finding")
    };
    assert_eq!(kind, FindingKind::FloatingInput);
}

/// With TAMPxMSK, a tamper event sets no flag and erases nothing.
///
/// RM0444 rev 6 section 31.6.2, TAMP1MSK: "TAMP1F is masked and internally
/// cleared by hardware. The backup registers are not erased."
#[test]
fn tampxmsk_masks_the_flag() {
    let mut p = sampled(Drive::High, Drive::Low);
    p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, TRG1 | 1 << 16).set(reg::CR1, IN1);
    p.after_edge(2000);
    assert_eq!((p.sr(), backup(&mut p.b)), (0, filled()));
}

/// What filtering does not have in the model is refused: filtering without
/// RTCCLK, a change of its setup while an input is enabled, a flag while the
/// RTC's prescaler stands, and a change of RTCCLK while TAMP samples.
///
/// RM0444 rev 6 section 31.6.1: the detection "must be configured before
/// enabling the tamper detection".
#[test]
fn what_filtering_does_not_have_is_refused() {
    let mut p = pins(Drive::High, Drive::Low);
    p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, TRG1);
    let unclocked = "level detection with filtering of the tamper inputs without RTCCLK";
    assert_eq!(write(&mut p.b, reg::CR1, IN1), refused(unclocked));
    let mut p = sampled(Drive::High, Drive::Low);
    p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, TRG1).set(reg::CR1, IN1);
    let change = "a change of TAMP_FLTCR, or of TAMP_CR2 for an input with filtering, while a \
                  tamper input is enabled";
    assert_eq!(write(&mut p.b, reg::FLTCR, without_precharge(6, 1)), refused(change));
    assert_eq!(write(&mut p.b, reg::CR2, 0), refused(change));
    p.set(reg::CR2, TRG1 | 1 << 1);
    let what = "a change of RTCCLK in RCC_BDCR while TAMP samples a tamper input on it";
    let stop = p.b.mcu.write(RCC_BDCR, Size::Word, FROM_LSI & !(1 << 15));
    assert_eq!(stop, refused_by("RCC", what));
    for key in [rtc::KEY1, rtc::KEY2] {
        p.b.set(rtc_reg::WPR, key);
    }
    p.b.set(rtc_reg::ICSR, rtc::INIT);
    let what = "level detection with filtering of a tamper input while the RTC's prescaler \
                stands, in initialisation mode";
    let cycle = p.b.edge(1000);
    assert_eq!(
        p.b.mcu.advance_to(p.b.mcu.time_of_cycle(cycle)),
        refused(what).map(|()| Stop::Deadline)
    );
}

fn read_at(b: &mut Bench, addr: u32) -> u32 {
    b.mcu.read(addr, Size::Word).unwrap()
}

fn write_at(b: &mut Bench, addr: u32, value: u32) {
    b.mcu.write(addr, Size::Word, value).unwrap();
}

/// [`sampled`], with the calendar at 12:34:56 on Wednesday 24-12-25, counting
/// with ck_apre at every RTCCLK edge from edge `from`, which is returned, and
/// RTC_CR's TAMPTS.
fn stamping(pc13: Drive, pa0: Drive) -> (Pins, u64) {
    let mut p = sampled(pc13, pa0);
    let from = p.b.start(FAST, 0, tr(0x12, 0x34, 0x56), dr(0x24, 3, 0x12, 0x25));
    p.b.set(rtc_reg::CR, rtc::TAMPTS);
    (p, from)
}

impl Pins {
    /// RTC_SR.
    fn rtc_sr(&mut self) -> u32 {
        self.b.read(rtc_reg::SR).unwrap()
    }

    /// RTC_TSTR, RTC_TSDR and RTC_TSSSR.
    fn stamp(&mut self) -> (u32, u32, u32) {
        let mut read = |offset| self.b.read(offset).unwrap();
        (read(rtc_reg::TSTR), read(rtc_reg::TSDR), read(rtc_reg::TSSSR))
    }
}

/// With RTC_CR's TAMPTS, a tamper event in edge detection sets its flag at the
/// third tick of ck_apre, together with TSF, and the stamp is the calendar
/// after the second.
///
/// RM0444 rev 6 section 31.3.4: the latency is "3 ck_apre cycles when TAMPTS =
/// 1", and TAMPxF "is set in the TAMP_SR at the same time that TSF or TSOVF is
/// set in the RTC_SR". A revision B STM32G071 on a NUCLEO-G071RB has TAMP1F
/// and TSF together at the third tick, and RTC_TSSSR two less than the SS read
/// before the event.
#[test]
fn with_tampts_a_tamper_event_sets_tsf_with_its_flag_at_the_third_tick() {
    let (mut p, from) = stamping(Drive::Low, Drive::Low);
    p.set(reg::CR1, IN2).after_edge(from);
    p.drive(1, Drive::High);
    assert_eq!(p.rises_at(from + 3), (0, 1 << 1));
    assert_eq!(p.rtc_sr(), rtc::TSF);
    assert_eq!(p.stamp(), (tr(0x12, 0x34, 0x56), dr(0, 3, 0x12, 0x25), 1));
    assert_eq!(backup(&mut p.b), [0; 5]);
}

/// With TAMPTS, TSF is clear until the tamper's flag rises.
#[test]
fn with_tampts_tsf_rises_with_the_tampers_flag() {
    let (mut p, from) = stamping(Drive::Low, Drive::Low);
    p.set(reg::CR1, IN2).after_edge(from);
    p.drive(1, Drive::High);
    let cycle = p.b.edge(from + 3) - 1;
    p.b.at(cycle);
    assert_eq!((p.sr(), p.rtc_sr()), (0, 0));
}

/// A tamper event while TSF is set sets TSOVF with the tamper's flag at the
/// third tick, and not at once, and keeps the stamp.
///
/// Sources disagree. RM0444 rev 6 section 30.3.14: "There is no delay in the
/// setting of TSOVF." A revision B STM32G071 on a NUCLEO-G071RB sets TSOVF of a
/// tamper event with TAMP1F, at the third tick.
#[test]
fn with_tampts_an_event_while_tsf_is_set_sets_tsovf_at_the_third_tick() {
    let (mut p, from) = stamping(Drive::Low, Drive::Low);
    p.set(reg::CR1, IN2).after_edge(from);
    p.drive(1, Drive::High);
    p.after_edge(from + 4);
    p.set(reg::SCR, 1 << 1).drive(1, Drive::Low).drive(1, Drive::High);
    assert_eq!(p.rtc_sr(), rtc::TSF);
    assert_eq!(p.rises_at(from + 7), (0, 1 << 1));
    assert_eq!(p.rtc_sr(), rtc::TSF | rtc::TSOVF);
    assert_eq!(p.stamp().2, 1);
}

/// With TAMPTS, an event on an input whose flag is due is not detected.
///
/// RM0444 rev 6 section 31.3.4: "A new tamper occurring on the same pin during
/// this period and as long as TAMPxF is set cannot be detected."
#[test]
fn with_tampts_an_event_during_the_latency_is_not_detected() {
    let (mut p, from) = stamping(Drive::Low, Drive::Low);
    p.set(reg::CR1, IN2).after_edge(from);
    p.drive(1, Drive::High).drive(1, Drive::Low).drive(1, Drive::High);
    p.after_edge(from + 8);
    assert_eq!((p.sr(), p.rtc_sr()), (1 << 1, rtc::TSF));
}

/// With TAMPTS, a tamper event of level detection with filtering takes a
/// timestamp too, with TSF at the flag's third tick of ck_apre after the last
/// sample.
///
/// RM0444 rev 6 section 31.3.4.
#[test]
fn with_tampts_a_filtered_tamper_event_sets_tsf_with_its_flag() {
    let (mut p, from) = stamping(Drive::High, Drive::Low);
    p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, TRG1);
    p.after_edge(from + 4).set(reg::CR1, IN1);
    // Samples at from + 34 and from + 290, and the stamp at the tick of from +
    // 292, 292 ticks or 73 seconds on.
    assert_eq!(p.rises_at(from + 293), (0, 1));
    assert_eq!(p.rtc_sr(), rtc::TSF);
    assert_eq!(p.stamp(), (tr(0x12, 0x36, 0x09), dr(0, 3, 0x12, 0x25), 3));
}

/// What the model of TAMPTS does not have is refused: the timestamp of a
/// masked input, and of the calendar's overflow, internal tamper 5, which
/// ES0418 rev 6 section 2.10.2 has fail for internal tamper 3.
#[test]
fn what_tampts_does_not_have_is_refused() {
    let (mut p, _) = stamping(Drive::Low, Drive::Low);
    p.set(reg::FLTCR, without_precharge(7, 1)).set(reg::CR2, 1 << 17);
    let what = "the timestamp, with RTC_CR's TAMPTS, of a tamper input with TAMPxMSK set";
    assert_eq!(write(&mut p.b, reg::CR1, IN2), refused(what));
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    b.set(rtc_reg::CR, rtc::TAMPTS);
    let cycle = b.edge(overflow) + 1;
    let time = b.mcu.time_of_cycle(cycle);
    let what = "the timestamp of internal tamper 5, the calendar's overflow, with RTC_CR's TAMPTS";
    assert_eq!(b.mcu.advance_to(time), refused(what));
}

/// TAMP and the RTC share line 2, which SYSCFG_ITLINE2 shows at bit 0 for TAMP
/// and bit 1 for the RTC: here TAMP2F with TAMP2IE, and alarm A with ALRAIE,
/// matching at each second.
///
/// RM0444 rev 6 sections 8.1.5 and 30.6.7.
#[test]
fn itline2_shows_tamp_at_bit_0_and_the_rtc_at_bit_1() {
    // SYSCFGEN in RCC_APBENR2 (RM0444 rev 6 section 5.4.16), and
    // SYSCFG_ITLINE2.
    const RCC_APBENR2: u32 = 0x4002_1040;
    const ITLINE2: u32 = 0x4001_0088;
    let itline2 = |p: &mut Pins| p.b.mcu.read(ITLINE2, Size::Word).unwrap();
    let mut p = sampled(Drive::Low, Drive::Low);
    write_at(&mut p.b, RCC_APBENR2, 1);
    assert_eq!(itline2(&mut p), 0);
    p.set(reg::IER, 1 << 1).set(reg::CR1, IN2).drive(1, Drive::High);
    assert_eq!(itline2(&mut p), 1);
    let from = p.b.start(FAST, 0, 0, DR_RESET);
    let each_second = rtc::MSK4 | rtc::MSK3 | rtc::MSK2 | rtc::MSK1;
    p.b.set(rtc_reg::ALRMAR, each_second).set(rtc_reg::CR, rtc::ALRAE | rtc::ALRAIE);
    let cycle = p.b.edge(from + 4) + 20;
    p.b.at(cycle);
    assert_eq!(itline2(&mut p), 0b11);
    p.set(reg::SCR, 1 << 1);
    assert_eq!(itline2(&mut p), 1 << 1);
}
