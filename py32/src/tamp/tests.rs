//! Tests of the PY32L090's TAMP against its Reference Manual (Chinese) V0.2
//! ("RM").

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_stm32::rtc::{self, INIT, KEY1, KEY2, TAMPTS, TSF};

use super::*;
use crate::pwr::l090::testing::{Asleep, EXTI, PWR, RCC_BDCR, bench};
use crate::testing::RCC_APBENR1;
use crate::{Config, py32l090, testing};

const BASE: u32 = 0x4000_B000;
const RTC: u32 = 0x4000_2800;
/// PWR_CR1's DBP, and LPMS for Standby mode: RM section 5.4.1.
const DBP: u32 = 1 << 8;
const LPMS_STANDBY: u32 = 0b101;
/// RCC_BDCR after reset with the LSI on, and RTCEN and RTCSEL for it: RM
/// section 6.4.18.
const FROM_LSI: u32 = 0x0200_2800 | 1 << 26;
const RTC_ON: u32 = 1 << 15 | 0b10 << 8;
const BDRST: u32 = 1 << 16;
/// RM section 10.1.3.
const IRQ: u32 = 2;
/// TAMP_CR2's fields, RM section 28.6.2.
const TRG: u32 = 1 << 24;
const MSK: u32 = 1 << 16;
const NOER: u32 = 1 << 0;
const FILLED: u32 = 0xCAFE_F00D;

struct Bench {
    b: testing::Bench,
    pa8: DriverId,
}

/// The chip with PA8 driven low from outside, and the backup registers filled.
fn tamp() -> Bench {
    let config = Config::new(py32l090::device());
    let mut b = testing::Bench::with(config, BASE).enable(RCC_APBENR1, 1 << 28).enable(PWR, DBP);
    let part = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad("PA8").unwrap();
    let pa8 = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    let mut b = Bench { b, pa8 };
    b.drive(Drive::Low).fill();
    b
}

/// The same with the RTC on the LSI.
fn clocked() -> Bench {
    let mut b = tamp();
    b.b.mcu.write(RCC_BDCR, Size::Word, FROM_LSI).unwrap();
    b.after(Time::from_ms(1)).b.or(RCC_BDCR, RTC_ON);
    b
}

impl Bench {
    fn after(&mut self, time: Time) -> &mut Self {
        let end = self.b.mcu.now() + time;
        self.b.mcu.advance_to(end).unwrap();
        self
    }

    /// Drive PA8, and let a microsecond pass.
    fn drive(&mut self, drive: Drive) -> &mut Self {
        self.b.mcu.drive(self.pa8, drive);
        self.after(Time::from_us(1))
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.b.set(offset, value);
        self.after(Time::from_us(1))
    }

    fn fill(&mut self) -> &mut Self {
        (0..8).for_each(|i| _ = self.b.set(reg::BKP0R + 4 * i, FILLED + i));
        self
    }

    /// Whether all backup registers hold what [`Bench::fill`] wrote, or none.
    #[track_caller]
    fn kept(&mut self) -> bool {
        let held = (0..8).map(|i| self.b.read(reg::BKP0R + 4 * i)).collect::<Vec<_>>();
        let kept = held == (0..8).map(|i| FILLED + i).collect::<Vec<_>>();
        assert!(kept || held == [0; 8], "{held:x?}");
        kept
    }

    fn sr(&mut self) -> u32 {
        self.b.read(reg::SR)
    }
}

/// RM sections 28.3.4.5 and 28.6.2: with TAMPFLT 0, the edge that TAMP1TRG
/// selects sets TAMP1F, and an input already at that level does as TAMP1E is
/// set. Section 28.6.8: the flag erases the backup registers and holds them.
#[test]
fn an_edge_on_pa8_erases_the_backup_registers() {
    let (low, high) = (Drive::Low, Drive::High);
    for (trg, [idle, active]) in [(0, [low, high]), (TRG, [high, low])] {
        let mut b = tamp();
        b.drive(idle).set(reg::CR2, trg).set(reg::CR1, TAMP1);
        assert_eq!((b.sr(), b.kept()), (0, true));
        b.drive(active);
        assert_eq!((b.sr(), b.kept()), (TAMP1, false));
        b.fill();
        assert!(!b.kept());
        b.set(reg::SCR, TAMP1).fill();
        assert_eq!((b.sr(), b.kept()), (0, true));
        b.set(reg::CR1, 0).set(reg::CR1, TAMP1);
        assert_eq!((b.sr(), b.kept()), (TAMP1, false));
    }
}

/// RM section 28.6.2: with TAMP1NOER the registers stay. Section 28.5: TAMP1IE
/// requests the interrupt that the RTC has too.
#[test]
fn tamp1noer_keeps_the_registers_and_tamp1ie_requests_the_interrupt() {
    let mut b = tamp();
    b.set(reg::CR2, NOER).set(reg::CR1, TAMP1).drive(Drive::High);
    assert_eq!((b.sr(), b.kept(), b.b.requests(IRQ)), (TAMP1, true, false));
    b.set(reg::IER, TAMP1);
    assert_eq!((b.b.read(reg::MISR), b.b.requests(IRQ)), (TAMP1, true));
    b.set(reg::SCR, TAMP1);
    assert_eq!((b.b.read(reg::MISR), b.b.requests(IRQ)), (0, false));
}

/// RM sections 28.3.4.2 and 28.6.3: with filtering, TAMP1F is set by 2, 4 or 8
/// samples in a row at the level of TAMP1TRG, one every RTCCLK / 256 with
/// TAMPFREQ at 7. With TAMP1MSK nothing is set or erased.
#[test]
fn a_filtered_level_takes_as_many_samples_as_tampflt_says() {
    for (flt, samples) in [(1, 2), (2, 4), (3, 8)] {
        let mut b = clocked();
        b.drive(Drive::High).set(reg::CR2, TRG).set(reg::FLTCR, flt << 3 | 7);
        let enabled = b.b.mcu.now();
        b.set(reg::CR1, TAMP1);
        while b.sr() == 0 {
            b.after(Time::from_us(30));
        }
        let took = (b.b.mcu.now() - enabled).as_ps() / 1_000_000;
        // The model has the first sample 30 cycles after TAMP1E.
        let expected = (30 + (samples - 1) * 256) * 1_000_000 / 32_768;
        assert!((expected - 31..=expected + 62).contains(&took), "{took} us for {samples}");
        assert!(!b.kept());
    }
    let mut b = clocked();
    b.drive(Drive::High).set(reg::CR2, TRG | MSK).set(reg::FLTCR, 1 << 3 | 7);
    b.set(reg::CR1, TAMP1).after(Time::from_ms(50));
    assert_eq!((b.sr(), b.kept()), (0, true));
    assert!(b.b.refused(reg::IER, TAMP1).contains("TAMPxMSK"));
}

/// Have the calendar start at the last second but one of 2099, with a second of
/// four cycles of RTCCLK.
fn century_end(b: &mut testing::Bench) {
    let mut set = |offset: u32, value: u32| b.mcu.write(RTC + offset, Size::Word, value).unwrap();
    for (offset, value) in [(rtc::reg::WPR, KEY1), (rtc::reg::WPR, KEY2), (rtc::reg::ICSR, INIT)] {
        set(offset, value);
    }
    let ready = b.mcu.now() + Time::from_us(100);
    b.mcu.advance_to(ready).unwrap();
    let mut set = |offset: u32, value: u32| b.mcu.write(RTC + offset, Size::Word, value).unwrap();
    set(rtc::reg::PRER, 3);
    set(rtc::reg::TR, 0x23_59_58);
    set(rtc::reg::DR, 0x99_92_31);
    set(rtc::reg::ICSR, 0);
}

/// RM section 28.6.1: the overflow of the calendar is internal tamper 1, which
/// is off after reset.
#[test]
fn the_calendars_overflow_is_a_tamper_event_with_itamp1e() {
    for on in [false, true] {
        let mut b = clocked();
        b.set(reg::CR1, if on { ITAMP1 } else { 0 });
        century_end(&mut b.b);
        assert_eq!(b.sr(), 0);
        b.after(Time::from_ms(1));
        assert_eq!((b.sr(), b.kept()), (if on { ITAMP1 } else { 0 }, !on));
        b.set(reg::SCR, ITAMP1);
        assert_eq!(b.sr(), 0);
    }
}

/// RM section 28.3.4.4: with RTC_CR's TAMPTS a tamper event takes a timestamp,
/// and TAMP1F is set together with TSF.
#[test]
fn a_tamper_event_takes_a_timestamp_with_tampts() {
    let mut b = clocked();
    century_end(&mut b.b);
    b.b.mcu.write(RTC + rtc::reg::CR, Size::Word, TAMPTS).unwrap();
    b.after(Time::from_ms(1)).set(reg::CR1, TAMP1).drive(Drive::High);
    let flags = |b: &mut Bench| {
        let tsf = b.b.mcu.read(RTC + rtc::reg::SR, Size::Word).unwrap() & TSF != 0;
        (b.sr() == TAMP1, tsf)
    };
    assert_eq!(flags(&mut b), (false, false));
    while flags(&mut b) == (false, false) {
        b.after(Time::from_us(5));
    }
    assert_eq!(flags(&mut b), (true, true));
    let stamp = b.b.mcu.read(RTC + rtc::reg::TSTR, Size::Word).unwrap();
    assert_eq!(stamp, 0x23_59_59);
}

/// RM sections 28.3.3, 28.3.4.1 and 6.4.18: the registers take writes with DBP
/// only, and a system reset leaves them alone, which BDRST does not.
#[test]
fn a_backup_domain_reset_alone_resets_the_backup_registers() {
    let mut b = tamp();
    b.set(reg::CR2, NOER).b.system_reset();
    b.b.or(RCC_APBENR1, 1 << 28);
    assert_eq!((b.kept(), b.b.read(reg::CR2)), (true, NOER));
    assert!(b.b.refused(reg::BKP0R, 1).contains("DBP"));
    b.b.or(PWR, DBP).or(RCC_BDCR, BDRST);
    b.b.mcu.write(RCC_BDCR, Size::Word, FROM_LSI).unwrap();
    assert_eq!((b.kept(), b.b.read(reg::CR2)), (false, 0));
}

/// RM sections 28.6.1 to 28.6.4: one input, one internal tamper, and no
/// precharge.
#[test]
fn reserved_bits_are_refused() {
    let mut b = tamp();
    let bits = [(reg::CR1, 1 << 1), (reg::CR2, 1 << 25), (reg::FLTCR, 1 << 7), (reg::IER, 1 << 20)];
    for (offset, bit) in bits {
        assert!(b.b.refused(offset, bit).contains("a reserved bit"));
    }
}

/// The chip of the tests of deep sleep with PA8 driven low, TAMP1E and TAMP1IE.
/// EXTI sees no edge of PA1.
fn guarded() -> (Asleep, DriverId) {
    let mut b = bench();
    let part = b.mcu.sim.component_add("tamper", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad("PA8").unwrap();
    let pa8 = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(pa8, Drive::Low);
    b.after(Time::from_us(1)).set(EXTI, 0).cr1(0, DBP);
    b.set(BASE + reg::BKP0R, FILLED).set(BASE + reg::IER, TAMP1).set(BASE + reg::CR1, TAMP1);
    (b, pa8)
}

/// RM table 28-2: a tamper event wakes the chip from the Stop modes, through
/// EXTI's line 21, and from Standby mode, where the backup registers keep their
/// values.
#[test]
fn a_tamper_event_wakes_the_chip() {
    for (mode, asleep) in [
        (1, Level::Low),
        (2, Level::Low),
        (3, Level::Low),
        (4, Level::Low),
        (LPMS_STANDBY, Level::Floating),
    ] {
        let (mut b, pa8) = guarded();
        b.cr1(0, DBP | mode).sleep().after(Time::from_ms(1));
        assert_eq!(b.level("PB5"), asleep, "{mode}");
        assert_eq!(b.mcu.read(BASE + reg::BKP0R, Size::Word), Ok(FILLED));
        b.mcu.drive(pa8, Drive::High);
        b.after(Time::from_us(60));
        assert_eq!(b.level("PB5"), Level::High, "{mode}");
        assert_eq!(b.read(BASE + reg::SR), TAMP1);
    }
    let (mut b, _) = guarded();
    // EXTI_IMR and EXTI_EMR.
    b.modify(EXTI + 0x18, 1 << 21, 0).modify(EXTI + 0x1C, 1 << 21, 0).cr1(0, DBP | 1);
    assert!(b.refused().contains("line 21 masked in EXTI_IMR"));
}
