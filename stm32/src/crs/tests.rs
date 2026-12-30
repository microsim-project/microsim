//! Tests of the CRS on a whole STM32U545: RM0456 rev 7 chapter 12.
//!
//! The test reads and writes registers as a debugger would, while the core
//! sleeps.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::units::Frequency;
use microsim_core::{Fault, Finding as Reported, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::rcc::u5::kernels::tests::lse_start;
use crate::rcc::u5::outputs::tests::{clock_on, mco, set_up};
use crate::rcc::u5::tests::refusal_of;
use crate::rcc::u5::{HSI48ON, HSI48RDY, outputs, reg as rcc};
use crate::stm32u545::{Config, Param, Standalone, device};

/// RM0456 rev 7 table 6.
const CRS: u32 = 0x4000_6000;
const RCC: u32 = 0x4602_0C00;
const GPIOA: u32 = 0x4202_0000;
/// RCC_APB1ENR1 and RCC_APB1RSTR1, sections 11.8.33 and 11.8.24.
const APB1ENR1: u32 = 0x9C;
const APB1RSTR1: u32 = 0x74;
const CRS_BIT: u32 = 1 << 24;
/// Table 186.
const IRQ: u32 = 74;

/// CRS_CFGR's SYNCSRC for the pin and the LSE.
const PIN: u32 = 0b00 << 28;
const LSE: u32 = 0b01 << 28;
/// CRS_CFGR's FELIM and RELOAD after reset, 34 and 47999.
const LIMITS: u32 = CFGR_RESET & (FELIM | RELOAD);
/// Those cycles of the HSI48.
const MILLISECOND: i64 = 48_000;

/// The core sleeps.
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
    /// The driver of PA10, CRS_SYNC.
    sync: DriverId,
}

fn config() -> Config {
    Config::new(device()).params(Param::Typical).skip_start_up()
}

/// The chip of `config` with the CRS clocked, the HSI48 on, MCO on PA8 and PA10
/// as CRS_SYNC, which is low.
fn bench_of(config: Config) -> Bench {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut mcu = set_up(mcu);
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let net = mcu.pad("PA10").unwrap();
    let sync = mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    mcu.drive(sync, Drive::Low);
    let mut b = Bench { mcu, sync };
    b.modify(GPIOA, 0b11 << 20, 0b10 << 20);
    b.modify(RCC + rcc::CR, 0, HSI48ON).modify(RCC + APB1ENR1, 0, CRS_BIT);
    b.pass(Time::from_us(10));
    b
}

fn bench() -> Bench {
    bench_of(config())
}

fn hsi48_at(hz: u64) -> Config {
    config().param("fHSI48", Frequency::from_hz(hz)).unwrap()
}

impl Bench {
    fn modify(&mut self, addr: u32, clear: u32, set: u32) -> &mut Self {
        let value = self.mcu.read(addr, Size::Word).unwrap() & !clear | set;
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(CRS + offset, Size::Word).unwrap()
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(CRS + offset, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn run_to(&mut self, time: Time) -> &mut Self {
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    fn pass(&mut self, time: Time) -> &mut Self {
        let end = self.mcu.sim.now() + time;
        self.run_to(end)
    }

    fn drive(&mut self, level: Level) -> &mut Self {
        self.mcu.drive(self.sync, if level == Level::High { Drive::High } else { Drive::Low });
        self
    }

    /// The time `cycles` of the HSI48 and a half after its next rising edge.
    fn cycle(&self, cycles: i64) -> Time {
        let nets = self.mcu.nets();
        let hsi48 = nets.wave(nets.find(mco::HSI48).unwrap()).clock().unwrap();
        let rise = rise(hsi48, self.mcu.sim.now(), 1 + cycles as u64).unwrap();
        rise + hsi48.half_period()
    }

    /// A pulse on CRS_SYNC, which starts a SYNC event, and another `cycles` of
    /// the HSI48 later.
    fn pulses(&mut self, cycles: i64) -> &mut Self {
        let second = self.cycle(100 + cycles);
        for start in [self.cycle(100), second] {
            self.run_to(start).drive(Level::High);
            self.run_to(start + Time::from_us(1)).drive(Level::Low);
        }
        self
    }

    /// The same, with what the first left in the registers put back.
    fn second_of_pulses(&mut self, trim: u32, cycles: i64) -> &mut Self {
        let second = self.cycle(100 + cycles);
        let first = self.cycle(100);
        self.run_to(first).drive(Level::High).pass(Time::from_us(1)).drive(Level::Low);
        self.set(reg::CR, trim << 8 | CEN).set(reg::ICR, FLAGS);
        self.set(reg::CR, trim << 8 | CEN | AUTOTRIMEN);
        self.run_to(second).drive(Level::High).pass(Time::from_us(1)).drive(Level::Low)
    }

    /// The HSI48's frequency, on MCO.
    fn hz(&mut self) -> u64 {
        self.modify(RCC + rcc::CFGR1, 0xF << 24, mco(outputs::HSI48, 0)).pass(Time::from_us(5));
        clock_on(&self.mcu, "PA8").unwrap().0
    }

    fn interrupts(&mut self) -> bool {
        let cycle = self.mcu.cycles();
        self.mcu.chip.io.interrupts(cycle).contains(IRQ)
    }

    fn trim(&mut self) -> u32 {
        (self.read(reg::CR) & TRIM) >> 8
    }
}

fn refusal(what: &'static str) -> Result<(), Fault> {
    refusal_of("CRS", what)
}

/// Section 12.4.5 and figure 44, for errors around each limit, with FELIM at
/// 34: the flag, and the steps that TRIM takes. A SYNC event that is late, by
/// the HSI48, is one of an HSI48 that is too fast.
#[test]
fn the_frequency_error_sets_the_flags_and_the_trimming() {
    for (error, flag, step) in [
        (0, SYNCOKF, 0),
        (33, SYNCOKF, 0),
        (34, SYNCOKF, 1),
        (101, SYNCOKF, 1),
        (102, SYNCWARNF, 2),
        (4351, SYNCWARNF, 2),
        (4352, SYNCMISS | ERRF, 0),
        (5000, SYNCMISS | ERRF, 0),
    ] {
        let mut b = bench();
        b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, CR_RESET | CEN);
        b.second_of_pulses(64, MILLISECOND + error);
        let captured = (error as u32).min(4352) << 16;
        assert_eq!(b.read(reg::ISR), captured | flag | ESYNCF, "{error} late");
        assert_eq!(b.trim(), 64 - step, "{error} late");
    }
    for (error, flag, step) in [
        (1, SYNCOKF, 0),
        (33, SYNCOKF, 0),
        (34, SYNCOKF, 1),
        (101, SYNCOKF, 1),
        (102, SYNCWARNF, 2),
        (4351, SYNCWARNF, 2),
        (4352, SYNCERR | ERRF, 0),
        (40_000, SYNCERR | ERRF, 0),
    ] {
        let mut b = bench();
        b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, CR_RESET | CEN);
        b.second_of_pulses(64, MILLISECOND - error);
        assert_eq!(b.read(reg::ISR), (error as u32) << 16 | FEDIR | flag, "{error} early");
        assert_eq!(b.trim(), 64 + step, "{error} early");
    }
}

/// Section 12.4.5: "the TRIM value is set to the limit, and the TRIMOVF status
/// is indicated."
#[test]
fn the_trimming_stops_at_its_limits() {
    for (trim, error, after, overflows) in [
        (126, -50, 127, false),
        (127, -50, 127, true),
        (125, -500, 127, false),
        (126, -500, 127, true),
        (1, 50, 0, false),
        (0, 50, 0, true),
        (2, 500, 0, false),
        (1, 500, 0, true),
        (127, 0, 127, false),
        (0, 0, 0, false),
    ] {
        let mut b = bench();
        b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, trim << 8);
        b.pass(Time::from_us(1)).set(reg::CR, trim << 8 | CEN);
        b.second_of_pulses(trim, MILLISECOND + error);
        assert_eq!(b.trim(), after, "{trim} by {error}");
        let flags = if overflows { TRIMOVF | ERRF } else { 0 };
        assert_eq!(b.read(reg::ISR) & (TRIMOVF | ERRF), flags, "{trim} by {error}");
    }
}

/// Section 12.4.5: without AUTOTRIMEN, only the status is indicated.
#[test]
fn without_autotrimen_the_trimming_is_firmware_s() {
    let mut b = bench();
    b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, CR_RESET | CEN);
    b.pulses(MILLISECOND + 500);
    assert_eq!(b.read(reg::ISR) & (SYNCWARNF | 0xFFFF_8000), 500 << 16 | SYNCWARNF);
    assert_eq!(b.read(reg::CR), CR_RESET | CEN);
}

/// Sections 12.4.4 and 12.4.6: the counter reaches zero after (RELOAD + 1)
/// cycles, and stops 128 × FELIM later, "waiting for a next SYNC".
#[test]
fn a_missing_sync_is_expected_and_then_missed() {
    let mut b = bench();
    b.set(reg::CFGR, PIN | 3 << 16 | 999).set(reg::CR, CR_RESET | CEN);
    b.pass(Time::from_us(1));
    // The filter takes two samples, and two cycles of 4 MHz have to pass for
    // the registers to show it.
    let start = b.cycle(0);
    b.drive(Level::Low).run_to(start).drive(Level::High).set(reg::ICR, FLAGS);
    let after = |cycles: u64| start + Time::from_ps(cycles * 1_000_000 / 48);
    b.run_to(after(980));
    assert_eq!(b.read(reg::ISR) & (ESYNCF | SYNCMISS), 0);
    b.run_to(after(1020));
    assert_eq!(b.read(reg::ISR) & (ESYNCF | SYNCMISS), ESYNCF);
    b.run_to(after(1370));
    assert_eq!(b.read(reg::ISR) & (ESYNCF | SYNCMISS), ESYNCF);
    b.run_to(after(1410));
    assert_eq!(b.read(reg::ISR) & (ESYNCF | SYNCMISS), ESYNCF | SYNCMISS);
    b.set(reg::ICR, FLAGS).pass(Time::from_ms(5));
    assert_eq!(b.read(reg::ISR) & (FLAGS | ERRORS), 0, "it has stopped");
    b.drive(Level::Low).pass(Time::from_us(1)).drive(Level::High).pass(Time::from_us(1));
    assert_eq!(b.read(reg::ISR), 384 << 16, "at its limit");
    b.pass(Time::from_us(30));
    assert_eq!(b.read(reg::ISR), 384 << 16 | ESYNCF | SYNCMISS | ERRF, "it starts again");
}

/// Section 12.3: "Automatic oscillator trimming capability with no need of CPU
/// action". Over the range of DS14216 rev 5 table 84, the HSI48 ends within a
/// step of 48 MHz.
#[test]
fn the_hsi48_is_trimmed_to_the_synchronisation_signal() {
    for (hz, trim) in [(47_500_000, 73), (48_000_000, 64), (48_500_000, 55)] {
        let mut b = bench_of(hsi48_at(hz));
        let start = b.mcu.sim.now();
        b.mcu.drive(b.sync, Drive::Clock(Square::new(Frequency::from_hz(1_000), start)));
        b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, CR_RESET | AUTOTRIMEN | CEN);
        b.pass(Time::from_ms(20));
        assert!(b.trim().abs_diff(trim) <= 1, "{} from {hz} Hz", b.trim());
        assert!(b.hz().abs_diff(48_000_000) <= 57_600, "{} Hz", b.hz());
        assert_eq!(b.read(reg::ISR) & SYNCOKF, SYNCOKF);
    }
}

/// DS14216 rev 5 table 84: a step is 0.12 % typically and 0.18 % at most.
/// Section 12.7.1: "A higher TRIM value corresponds to a higher output
/// frequency."
#[test]
fn trim_trims_the_hsi48_by_steps() {
    for (step, per) in [(Param::Typical, 57_600), (Param::Maximum, 87_300)] {
        let mut b = bench_of(config().params(step));
        let untrimmed = b.hz().cast_signed();
        for trim in [65, 63, 127, 0, 64] {
            b.set(reg::CR, trim << 8).pass(Time::from_us(1));
            let expected = untrimmed + (i64::from(trim) - 64) * per;
            assert_eq!(b.hz().cast_signed(), expected, "{trim}");
        }
    }
}

/// An HSI48 that starts after it was trimmed is so from the start, and takes
/// its time to.
#[test]
fn the_hsi48_starts_trimmed() {
    let mut b = bench();
    b.modify(RCC + rcc::CR, HSI48ON, 0).set(reg::CR, 74 << 8);
    b.modify(RCC + rcc::CR, 0, HSI48ON);
    let ready = |b: &mut Bench| {
        let cr = b.mcu.read(RCC + rcc::CR, Size::Word).unwrap();
        cr & HSI48RDY != 0
    };
    assert!(!ready(&mut b));
    b.pass(Time::from_us(3));
    assert!(ready(&mut b));
    assert_eq!(b.hz(), 48_576_000);
    // One that is trimmed as it starts is ready no sooner, and trimming one
    // that runs does not make it start faster.
    b.modify(RCC + rcc::CFGR1, 0xF << 24, 0);
    b.modify(RCC + rcc::CR, HSI48ON, 0).modify(RCC + rcc::CR, 0, HSI48ON);
    b.set(reg::CR, 64 << 8);
    assert!(!ready(&mut b));
    b.pass(Time::from_us(3));
    assert!(ready(&mut b));
    assert_eq!(b.hz(), 48_000_000);
    b.modify(RCC + rcc::CFGR1, 0xF << 24, 0);
    b.modify(RCC + rcc::CR, HSI48ON, 0).modify(RCC + rcc::CR, 0, HSI48ON);
    assert!(!ready(&mut b));
}

/// Section 12.7.1: "If this bit is set, the TRIM bits are read-only."
#[test]
fn trim_is_read_only_with_autotrimen() {
    let mut b = bench();
    b.set(reg::CR, 70 << 8 | AUTOTRIMEN);
    assert_eq!(b.read(reg::CR), 70 << 8 | AUTOTRIMEN, "set with it");
    b.set(reg::CR, 60 << 8 | AUTOTRIMEN);
    assert_eq!(b.trim(), 70);
    b.set(reg::CR, 60 << 8);
    assert_eq!(b.read(reg::CR), 70 << 8);
    b.set(reg::CR, 60 << 8);
    assert_eq!(b.read(reg::CR), 60 << 8);
}

/// Section 12.7.2: "When the counter is enabled, this register is
/// write-protected."
#[test]
fn cfgr_is_protected_while_cen_is_set() {
    let mut b = bench();
    b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, CR_RESET | CEN).set(reg::CFGR, LSE | 1);
    assert_eq!(b.read(reg::CFGR), PIN | LIMITS);
    b.set(reg::CR, CR_RESET).set(reg::CFGR, LSE | 1);
    assert_eq!(b.read(reg::CFGR), LSE | 1);
}

/// Section 12.7.2: SYNCPOL selects the falling edge.
#[test]
fn syncpol_selects_the_edge() {
    for (polarity, steady) in [(0, false), (0, true), (SYNCPOL, false), (SYNCPOL, true)] {
        let mut b = bench();
        b.set(reg::CFGR, PIN | polarity | LIMITS);
        if steady {
            b.set(reg::CR, CR_RESET | CEN).pass(Time::from_us(10));
            b.drive(Level::High).pass(Time::from_us(100)).drive(Level::Low);
        } else {
            // High from now on for 100 us.
            let start = b.mcu.sim.now() + Time::from_us(10);
            let clock = Square::new(Frequency::from_hz(5_000), start);
            b.mcu.drive(b.sync, Drive::Clock(clock));
            b.set(reg::CR, CR_RESET | CEN).pass(Time::from_us(110));
        }
        b.pass(Time::from_us(1));
        // The last SYNC event was the rising edge 100 us ago or the falling
        // one just now.
        b.set(reg::CR, CR_RESET | CEN | SWSYNC);
        let left = 48_000 - (b.read(reg::ISR) >> 16);
        let expected = if polarity == 0 { 4_800 } else { 0 };
        assert!((expected..expected + 100).contains(&left), "{left} cycles, {polarity:#x}");
    }
}

/// Section 12.7.2: SYNCDIV divides the signal by 1 to 128, and section 12.4.6
/// has RELOAD for each: 48 MHz over 64 kHz and its divider.
#[test]
fn syncdiv_divides_the_signal() {
    for syncdiv in 0..8 {
        let mut b = bench();
        let start = b.mcu.sim.now();
        b.mcu.drive(b.sync, Drive::Clock(Square::new(Frequency::from_hz(64_000), start)));
        b.set(reg::CFGR, PIN | syncdiv << 24 | 1 << 16 | ((750 << syncdiv) - 1) & RELOAD);
        b.set(reg::CR, CR_RESET | CEN).pass(Time::from_ms(5));
        b.set(reg::ICR, FLAGS).pass(Time::from_ms(4));
        let status = b.read(reg::ISR);
        if syncdiv < 7 {
            assert_eq!(status & (FLAGS | ERRORS), SYNCOKF | ESYNCF, "{syncdiv}");
            assert_eq!(status >> 16, 0, "{syncdiv}");
        } else {
            // 96000 cycles are more than the counter has.
            assert_eq!(status & (SYNCOKF | SYNCMISS), SYNCMISS);
        }
    }
    // Pulses that are levels are divided too.
    let mut b = bench();
    b.set(reg::CFGR, PIN | 0b001 << 24 | LIMITS).set(reg::CR, CR_RESET | CEN);
    b.pulses(20_000);
    // The second pulse is 20100 cycles after CEN was set, and a few that the
    // bench takes.
    let status = b.read(reg::ISR);
    assert!((status >> 16).abs_diff(27_900) < 20 && status & SYNCERR != 0, "{status:#x}");
}

/// Table 122: the LSE. 48 MHz over 32.768 kHz over 32 are 46875 cycles.
#[test]
fn the_lse_is_a_synchronisation_signal() {
    let mut b = bench_of(hsi48_at(48_300_000));
    lse_start(&mut b.mcu);
    b.set(reg::CFGR, LSE | 0b101 << 24 | 0x22 << 16 | 46_874);
    b.set(reg::CR, CR_RESET | AUTOTRIMEN | CEN).pass(Time::from_ms(20));
    assert_eq!(b.trim(), 59);
    assert_eq!(b.read(reg::ISR) & (SYNCOKF | ERRF), SYNCOKF);
}

/// Table 122: the USB's SOF is the signal after reset, and without a host there
/// is none. The tests of the USB and its firmware have it.
#[test]
fn without_a_usb_host_its_sof_is_missed() {
    let mut b = bench();
    b.set(reg::CR, CR_RESET | AUTOTRIMEN | CEN).pass(Time::from_ms(2));
    assert_eq!(b.read(reg::ISR), SYNCMISS | ERRF | ESYNCF);
    assert_eq!(b.mcu.sim.findings(), []);
}

/// Section 12.4.3: "2 out of 3 majority votes, sampled by the 48 MHz clock".
#[test]
fn the_filter_takes_two_samples_of_three() {
    for (samples, passes) in [
        (&[true, false, false][..], None),
        (&[true, true], Some(1)),
        (&[true, false, true], Some(2)),
        (&[true, false, false, true, false], None),
    ] {
        let mut filter = Filter::default();
        let changes = samples.iter().position(|&sample| {
            let expected = filter.samples_to(sample);
            filter.sample(sample, 1);
            assert_eq!(expected == Some(1), filter.is_active, "{samples:?}");
            filter.is_active
        });
        assert_eq!(changes, passes, "{samples:?}");
    }
    let mut filter = Filter::steady(true);
    assert_eq!((filter.samples_to(true), filter.samples_to(false)), (None, Some(2)));
    filter.sample(false, 5);
    assert_eq!((filter.is_active, filter.samples), (false, [false; 2]));
}

/// The same with a pulse on the pin that one or two samples find.
#[test]
fn a_glitch_on_crs_sync_is_no_sync_event() {
    for (samples, width, passes) in [(1, 30, false), (2, 50, true)] {
        let mut b = bench_of(hsi48_at(47_900_000));
        b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, CR_RESET | CEN).pass(Time::from_us(5));
        // The test can only change the pin again at an edge of the chip's
        // clock.
        let nets = b.mcu.nets();
        let hsi48 = nets.wave(nets.find(mco::HSI48).unwrap()).clock().unwrap().rises();
        let (width, margin) = (Time::from_ns(width), Time::from_ns(2));
        let edges = (100..).map(|cycle| b.mcu.time_of_cycle(cycle));
        let mut edges = edges.filter(|&edge| edge > b.mcu.sim.now() + Time::from_us(1));
        let fits = |edge| {
            let sampled = hsi48.between(edge - width + margin, edge - margin);
            sampled == samples && sampled == hsi48.between(edge - width, edge)
        };
        let edge = edges.find(|&edge| fits(edge)).unwrap();
        b.run_to(edge - width).drive(Level::High).run_to(edge).drive(Level::Low);
        b.pass(Time::from_us(10));
        let flags = if passes { SYNCERR | ERRF } else { 0 };
        assert_eq!(b.read(reg::ISR) & (SYNCERR | ERRF), flags, "{samples} samples");
    }
}

/// A pin that floats is a finding while the CRS listens to it.
#[test]
fn a_floating_crs_sync_is_a_finding() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.mcu.drive(b.sync, Drive::HighZ);
    b.set(reg::CFGR, PIN | LIMITS).pass(Time::from_us(1));
    assert_eq!(b.mcu.sim.findings(), []);
    b.set(reg::CR, CR_RESET | CEN).pass(Time::from_ms(3));
    let findings: Vec<&Reported> = b.mcu.sim.findings().iter().collect();
    let [finding] = findings[..] else { panic!("{findings:?}") };
    assert_eq!((finding.kind, finding.by), (FindingKind::FloatingInput, "CRS_SYNC"));
}

/// Section 12.7.1: SWSYNC "is automatically cleared by hardware".
#[test]
fn swsync_is_a_sync_event() {
    let mut b = bench();
    b.set(reg::CR, CR_RESET | CEN).pass(Time::from_us(500));
    b.set(reg::CR, CR_RESET | CEN | SWSYNC);
    assert_eq!(b.read(reg::CR), CR_RESET | CEN);
    let status = b.read(reg::ISR);
    assert!((status >> 16).abs_diff(24_000) < 100, "{status:#x}");
    assert_eq!(status & 0xFFFF, SYNCERR | ERRF | FEDIR);
    let what = "a SYNC event by SWSYNC of CRS_CR with CEN clear";
    assert_eq!(b.write(reg::CR, CR_RESET | SWSYNC), refusal(what));
    b.modify(RCC + rcc::CR, HSI48ON, 0);
    let off = "a SYNC event by SWSYNC of CRS_CR with the HSI48 off";
    assert_eq!(b.write(reg::CR, CR_RESET | CEN | SWSYNC), refusal(off));
    b.modify(RCC + rcc::CR, 0, HSI48ON);
    assert_eq!(b.write(reg::CR, CR_RESET | CEN | SWSYNC), refusal(off), "it starts");
}

/// The counter starts with the HSI48, whenever that is.
#[test]
fn the_counter_starts_with_the_hsi48() {
    let mut b = bench();
    b.modify(RCC + rcc::CR, HSI48ON, 0).set(reg::CR, CR_RESET | CEN | ESYNCF);
    b.pass(Time::from_ms(2));
    assert!(!b.interrupts());
    b.modify(RCC + rcc::CR, 0, HSI48ON).pass(Time::from_us(1_010));
    assert!(b.interrupts());
}

/// Setting CEN starts the counter and the filter over, whatever was before.
#[test]
fn cen_starts_the_counter_over() {
    let mut b = bench();
    b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, CR_RESET | CEN).pass(Time::from_us(500));
    b.set(reg::CR, CR_RESET).drive(Level::High).pass(Time::from_us(1));
    b.set(reg::CR, CR_RESET | CEN).pass(Time::from_us(10));
    assert_eq!(b.read(reg::ISR), 0, "a pin that is high already has no edge");
    b.set(reg::CR, CR_RESET | CEN | SWSYNC);
    let left = b.read(reg::ISR) >> 16;
    assert!((47_500..48_000).contains(&left), "{left}");
}

/// A SYNC event before the counter is reloaded finds it at RELOAD.
#[test]
fn a_sync_event_right_after_another_captures_reload() {
    let mut b = bench();
    b.set(reg::CFGR, PIN | RELOAD).set(reg::CR, CR_RESET | CEN | SWSYNC);
    assert_eq!(b.read(reg::ISR), 0xFFFF << 16 | FEDIR | SYNCERR | ERRF);
}

/// The counter stands still while the HSI48 is off, and goes on after.
#[test]
fn the_counter_stands_still_without_the_hsi48() {
    let mut b = bench();
    b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, CR_RESET | CEN).pass(Time::from_us(500));
    b.modify(RCC + rcc::CR, HSI48ON, 0);
    b.pass(Time::from_ms(5)).drive(Level::High).pass(Time::from_us(5)).drive(Level::Low);
    b.pass(Time::from_us(5));
    assert_eq!(b.read(reg::ISR), 0);
    b.modify(RCC + rcc::CR, 0, HSI48ON).pass(Time::from_us(5));
    b.set(reg::CR, CR_RESET | CEN | SWSYNC);
    let left = b.read(reg::ISR) >> 16;
    assert!(left.abs_diff(24_000) < 300, "{left}");
}

/// Table 125: each flag has its enable and its clear.
#[test]
fn each_flag_requests_the_interrupt() {
    for (flag, cycles) in [
        (SYNCOKF, MILLISECOND),
        (SYNCWARNF, MILLISECOND + 500),
        (ERRF, 40_000),
        (ESYNCF, MILLISECOND + 1_000),
    ] {
        let mut b = bench();
        b.set(reg::CFGR, PIN | LIMITS).set(reg::CR, CR_RESET | CEN | flag);
        assert!(!b.interrupts());
        // No access brings the CRS up to date.
        assert!(b.pulses(cycles).interrupts(), "{flag}");
        b.set(reg::CR, CR_RESET | FLAGS & !flag).set(reg::ICR, FLAGS & !flag);
        assert_eq!(b.read(reg::ISR) & FLAGS, flag);
        assert!(!b.interrupts(), "{flag}");
        b.set(reg::CR, CR_RESET | flag);
        assert!(b.interrupts(), "{flag}");
        b.set(reg::ICR, flag);
        assert_eq!(b.read(reg::ISR) & (FLAGS | ERRORS), 0);
        assert!(!b.interrupts(), "{flag}");
    }
}

/// A reset by RCC_APB1RSTR1, and one of the chip, put the HSI48 back.
#[test]
fn a_reset_ends_the_trimming() {
    let mut b = bench();
    b.set(reg::CR, 100 << 8 | CEN).pass(Time::from_us(1));
    assert_ne!(b.hz(), 48_000_000);
    b.modify(RCC + APB1RSTR1, 0, CRS_BIT).modify(RCC + APB1RSTR1, CRS_BIT, 0);
    assert_eq!(b.read(reg::CR), CR_RESET);
    assert_eq!(b.hz(), 48_000_000);
    b.modify(RCC + APB1ENR1, CRS_BIT, 0).modify(RCC + APB1ENR1, 0, CRS_BIT);
    b.set(reg::CR, 100 << 8).pass(Time::from_us(1));
    b.mcu.reset(Reset::Software).unwrap();
    b.pass(Time::from_us(10));
    b.modify(RCC + 0x8C, 0, 1).modify(GPIOA, 0b11 << 16, 0b10 << 16);
    b.modify(RCC + rcc::CR, 0, HSI48ON).pass(Time::from_us(10));
    assert_eq!(b.hz(), 48_000_000);
}

#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    for (offset, value) in [
        (reg::CR, 1 << 4),
        (reg::CR, 1 << 15),
        (reg::CFGR, 1 << 30),
        (reg::CFGR, 1 << 27),
        (reg::CFGR, SYNCSRC),
        (reg::ICR, 1 << 4),
    ] {
        assert_eq!(b.write(offset, value), refusal(RESERVED), "{offset:#x} {value:#x}");
    }
    let what = "an access to a register of the CRS that is not of a word";
    assert_eq!(b.mcu.write(CRS, Size::Half, 0), refusal(what));
    assert_eq!(b.mcu.read(CRS, Size::Byte).map(|_| ()), refusal(what));
    b.set(reg::CR, CR_RESET | CEN);
    let addr = RCC + APB1ENR1;
    let others = b.mcu.read(addr, Size::Word).unwrap() & !CRS_BIT;
    let what = "stopping the clock of the CRS while CEN is set";
    assert_eq!(b.mcu.write(addr, Size::Word, others), refusal_of("RCC", what));
}
