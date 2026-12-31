//! Tests of the LSE's clock security system and its bypass, on whole chips.
//!
//! RM is the PY32F030 Reference Manual V1.6, RM040 the PY32F040's V0.2, RM002
//! the PY32F002B's V1.0, RM032 the PY32F032's (Chinese) V0.3, and DS the
//! PY32F030 Datasheet V1.8.

use microsim_arm::mcu::NMI_LINE;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Square};
use microsim_core::units::Frequency;
use microsim_loader::Segment;
use microsim_stm32::crystal::LSE_HZ;

use super::*;
use crate::testing::{Bench, crystal_add};
use crate::{py32f002b, py32f002b_c, py32f030, py32f031, py32f032, py32f040, py32f071, py32l020};

const BASE: u32 = 0x4002_1000;
const RTC: u32 = 0x4000_2800;
const PWR_CR1: u32 = 0x4000_7000;
const LPTIM_CR: u32 = 0x4000_7C10;
/// RCC_APBENR1's PWREN and RTCAPBEN, and LPTIMEN.
const PWR_AND_RTC: u32 = 1 << 28 | 1 << 10;
const LPTIMEN: u32 = 1 << 31;
const LSECSSF: u32 = LSECSSC;
const FAILED: &str = "a failure of the LSE while it clocks";

/// The stack's top, the reset vector and the NMI's. The NMI's handler adds 1 to
/// r5 and clears LSECSSF. The other sets SLEEPDEEP in the SCR, or not, and
/// sleeps for good.
const fn program(stops: bool) -> [u32; 12] {
    // str r1, [r0], or nop
    let store = if stops { 0x6001 } else { 0xBF00 };
    [
        0x2000_0800,
        0x0800_000D,
        0x0800_001D,
        // ldr r0, =0xE000ED10; movs r1, #4
        0x2104_4806,
        // The store; nop
        0xBF00_0000 | store,
        // nop; wfi
        0xBF30_BF00,
        // b .-2; nop
        0xBF00_E7FD,
        // The handler: adds r5, #1; movs r1, #2
        0x2102_3501,
        // lsls r1, #8; ldr r0, =RCC_CICR
        0x4802_0209,
        // str r1, [r0]; bx lr
        0x4770_6001,
        0xE000_ED10,
        BASE + CICR,
    ]
}

fn clock(hz: u64) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO))
}

fn load(b: &mut Bench, addr: u32, words: &[u32]) {
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    b.mcu.load(&[Segment { addr, data }]).unwrap();
}

/// A chip with DBP set, all ports clocked, and U2, which can drive OSC32_IN.
struct Lse {
    b: Bench,
    u2: DriverId,
}

impl Lse {
    fn new(device: &'static Description) -> Lse {
        let mut b = Bench::with(py32f030::Config::new(device), BASE);
        load(&mut b, 0x0800_0000, &program(false));
        let gates = device.gates.iter().filter(|gate| gate.register == 0x34);
        b.set(0x34, gates.fold(0, |all, gate| all | 1 << gate.bit));
        if device.peripheral("RTC").is_some() {
            b.or(BASE + 0x3C, PWR_AND_RTC).or(PWR_CR1, 1 << 8);
        }
        let input = b.mcu.pad(&device.lse_pins.as_ref().unwrap()[0]).unwrap();
        let mut u2 = b.mcu.sim.component_build("U2", None).on(b.mcu.rails);
        let u2 = u2.driver_add(input, Electrical::PLACEHOLDER);
        Lse { b, u2 }
    }

    /// With a crystal on the LSE that starts in 2 ms.
    fn with_crystal(device: &'static Description) -> Lse {
        let mut s = Lse::new(device);
        let ends = device.lse_pins.clone().unwrap().map(|pad| s.b.mcu.pad(&pad).unwrap());
        let ground = s.b.mcu.rails.gnd;
        crystal_add(&mut s.b.mcu.sim, ends, ground, LSE_HZ, Some(Time::from_ms(2)));
        s
    }

    /// With a clock of `hz` on OSC32_IN.
    fn with_clock(device: &'static Description, hz: u64) -> Lse {
        let mut s = Lse::new(device);
        s.b.mcu.sim.drive(s.u2, clock(hz));
        s
    }

    /// The LSE on and ready, with `bdcr` set after that.
    #[track_caller]
    fn on(mut self, bdcr: u32) -> Lse {
        self.b.or(BASE + BDCR, LSEON);
        self.run(3000);
        assert_ne!(self.b.read(BDCR) & LSERDY, 0);
        self.b.or(BASE + BDCR, bdcr);
        self
    }

    /// Let `us` microseconds pass.
    #[track_caller]
    fn run(&mut self, us: u64) {
        let until = self.b.mcu.now() + Time::from_us(us);
        assert_eq!(self.b.mcu.advance_to(until), Ok(Stop::Deadline));
    }

    fn fail(&mut self) {
        self.b.mcu.sim.drive(self.u2, Drive::Low);
    }

    /// The fault as OSC32_IN is shorted.
    #[track_caller]
    fn faults(&mut self) -> String {
        self.fail();
        let until = self.b.mcu.now() + Time::from_us(100);
        self.b.mcu.advance_to(until).unwrap_err().to_string()
    }

    fn hz(&self) -> u64 {
        self.b.mcu.chip.clock().hz()
    }

    /// How often the NMI's handler ran.
    fn failures(&self) -> u32 {
        self.b.mcu.cpu.r[5]
    }

    /// Start the RTC on the LSE, with a second of 32 cycles.
    #[track_caller]
    fn rtc_start(&mut self) {
        self.b.or(BASE + BDCR, RTCSEL_LSE | RTCEN);
        self.run(200);
        let mut write = |offset, value| self.b.mcu.write(RTC + offset, Size::Word, value).unwrap();
        write(0x04, 1 << 4);
        write(0x0C, 31);
        write(0x04, 0);
        self.run(200);
    }

    /// The cycles that the RTC has counted, from RTC_CNT and RTC_DIV.
    #[track_caller]
    fn counted(&mut self) -> u64 {
        let mut read = |offset| u64::from(self.b.mcu.read(RTC + offset, Size::Word).unwrap());
        read(0x1C) * 32 + 31 - read(0x14)
    }
}

/// RM section 8.6.18: "LSECSSON must be enabled after LSEON = 1 and LSERDY =
/// 1", and "Once this bit is enabled, it cannot be disabled unless LSECSSD =
/// 1".
#[test]
fn lsecsson_is_set_after_lserdy_and_stays_set() {
    let mut s = Lse::with_crystal(py32f030::device());
    let what = "setting RCC_BDCR's LSECSSON before LSERDY";
    assert!(s.b.refused(BDCR, LSECSSON).contains(what));
    s.b.set(BDCR, LSEON);
    assert!(s.b.refused(BDCR, LSEON | LSECSSON).contains(what));
    let mut s = s.on(LSECSSON);
    s.b.set(BDCR, LSEON);
    assert_eq!(s.b.read(BDCR), LSEON | LSERDY | LSECSSON);
}

/// RM section 8.6.19: LSION "is set by hardware when IWDG is enabled by
/// hardware (via option byte) and LSECSS is enabled by software", and is
/// "cleared by software". RM002 has the same, as have those of the PY32F002B-C
/// and the PY32L020, and RM032 section 8.7.19.
#[test]
fn lsecsson_sets_lsion_until_firmware_clears_it() {
    let chips = [
        py32f030::device(),
        py32f002b::device(),
        py32f002b_c::device(),
        py32l020::device(),
        py32f031::device(),
        py32f032::device(),
    ];
    for device in chips {
        let mut s = Lse::with_crystal(device).on(0);
        assert_eq!(s.b.read(CSR) & (LSION | LSIRDY), 0);
        s.b.or(BASE + BDCR, LSECSSON);
        assert_eq!(s.b.read(CSR) & LSION, LSION);
        s.run(1000);
        assert_eq!(s.b.read(CSR) & (LSION | LSIRDY), LSION | LSIRDY);
        s.b.set(CSR, 0);
        assert_eq!(s.b.read(CSR) & (LSION | LSIRDY), 0);
    }
}

/// RM040 section 8.5.19: "Hardware enable for analog LSI", at "LSECSS enable".
/// The PY32F07X Reference Manual V0.2 has the same.
#[test]
fn lsecsson_runs_the_lsi_without_lsion_where_the_manual_has_the_analogue_lsi() {
    for device in [py32f040::device(), py32f071::device()] {
        let mut s = Lse::with_crystal(device).on(LSECSSON);
        s.run(1000);
        assert_eq!(s.b.read(CSR) & (LSION | LSIRDY), LSIRDY);
        s.b.set(CSR, LSION).set(CSR, 0);
        assert_eq!(s.b.read(CSR) & (LSION | LSIRDY), LSIRDY);
        s.b.mcu.reset(Reset::Software).unwrap();
        s.run(10);
        assert_eq!(s.b.read(CSR) & (LSION | LSIRDY), LSIRDY);
        s.fail();
        s.run(1);
        s.b.or(BASE + 0x3C, PWR_AND_RTC).or(PWR_CR1, 1 << 8).set(BDCR, 0);
        assert_eq!(s.b.read(CSR) & (LSION | LSIRDY), 0);
    }
}

/// RM section 8.6.18 has only a power reset clear LSECSSON, with which the
/// hardware has the LSI run (section 8.6.19).
#[test]
fn lsecsson_has_the_lsi_run_on_through_a_system_reset() {
    let mut s = Lse::with_crystal(py32f030::device()).on(LSECSSON);
    s.run(1000);
    s.b.mcu.reset(Reset::Software).unwrap();
    s.run(10);
    assert_eq!(s.b.read(BDCR) & LSECSSON, LSECSSON);
    assert_eq!(s.b.read(CSR) & (LSION | LSIRDY), LSION | LSIRDY);
}

/// RM032 section 8.7.19: "Reset by POR (flag bit and LSION)". RM section
/// 8.6.19: "LSION: system reset".
#[test]
fn only_the_py32f032_keeps_lsion_through_a_system_reset() {
    for (device, kept) in [(py32f032::device(), LSION | LSIRDY), (py32f030::device(), 0)] {
        let mut b = Bench::with(py32f030::Config::new(device), BASE);
        b.set(CSR, LSION);
        b.mcu.advance_to(Time::from_ms(1)).unwrap();
        b.mcu.reset(Reset::Software).unwrap();
        b.mcu.advance_to(b.mcu.now() + Time::from_us(10)).unwrap();
        assert_eq!(b.read(CSR) & (LSION | LSIRDY), kept);
        b.mcu.reset(Reset::PowerOn).unwrap();
        b.mcu.advance_to(b.mcu.now() + Time::from_ms(5)).unwrap();
        assert_eq!(b.read(CSR) & (LSION | LSIRDY), 0);
    }
}

/// RM040 section 8.3.1.2: "If a clock FAILURE is detected on the LSE, the LSE
/// is automatically turned off". RM section 8.6.18: LSECSSD tells the failure,
/// and lets LSECSSON be cleared.
#[test]
fn a_failed_lse_is_switched_off() {
    let mut s = Lse::with_crystal(py32f030::device()).on(LSECSSON);
    s.fail();
    s.run(1);
    assert_eq!(s.b.read(BDCR), LSECSSON | LSECSSD);
    let fault = s.b.refused(BDCR, LSECSSON | LSEON);
    assert!(fault.contains("before RCC_BDCR's LSECSSON is cleared"), "{fault}");
    s.b.set(BDCR, 0);
    assert_eq!(s.b.read(BDCR), 0);
    s.b.mcu.sim.drive(s.u2, Drive::HighZ);
    let mut s = s.on(LSECSSON);
    s.fail();
    s.run(1);
    assert_eq!(s.b.read(BDCR), LSECSSON | LSECSSD);
}

/// RM040 section 8.3.1.2: a failure is "linked to the NMI", which "is executed
/// continuously until the CSS interrupt pending bit is cleared". Section 8.5.9:
/// LSECSSC clears LSECSSF.
#[test]
fn a_failed_lse_requests_the_nmi_until_lsecssc() {
    let mut s = Lse::with_crystal(py32f030::device()).on(LSECSSON);
    // Endless loops, in place of the handler that clears the flag.
    load(&mut s.b, 0x0800_001C, &[0xE7FE_E7FE; 3]);
    s.fail();
    assert!(!s.b.requests(NMI_LINE));
    s.run(1);
    assert_eq!((s.b.read(CIFR) & LSECSSF, s.b.requests(NMI_LINE)), (LSECSSF, true));
    s.b.set(CICR, CSSC);
    s.run(1);
    assert!(s.b.requests(NMI_LINE));
    s.b.set(CICR, LSECSSC);
    s.run(1);
    assert_eq!((s.b.read(CIFR) & LSECSSF, s.b.requests(NMI_LINE)), (0, false));
}

/// RM040 section 8.3.1.2: "Clock Failure will cause the system clock to
/// automatically switch to LSI while turning off LSE". RM002 section 8.3 and
/// that of the PY32F002B-C say so too.
#[test]
fn a_failed_lse_leaves_the_chip_on_the_lsi() {
    for device in [py32f040::device(), py32f002b::device(), py32f002b_c::device()] {
        for lsion in [0, LSION] {
            let mut s = Lse::with_crystal(device).on(LSECSSON);
            s.b.set(CSR, lsion);
            s.run(300);
            s.b.set(CFGR, LSE);
            s.run(200);
            assert_eq!(s.b.read(CFGR), LSE << 3 | LSE);
            s.fail();
            s.run(2000);
            assert_eq!(s.b.read(CFGR), LSI << 3 | LSI);
            assert_eq!(s.b.read(CSR) & (LSION | LSIRDY), LSION | LSIRDY);
            assert_eq!(s.b.read(BDCR), LSECSSON | LSECSSD);
            assert_eq!((s.hz(), s.failures()), (32_768, 1));
        }
    }
}

/// RM section 8.3 is only about the HSE.
#[test]
fn what_the_lse_clocks_as_it_fails_is_refused_where_no_manual_says() {
    let mut s = Lse::with_crystal(py32f030::device()).on(LSECSSON);
    s.rtc_start();
    let fault = s.faults();
    assert!(fault.contains(FAILED) && fault.contains("the RTC"), "{fault}");
    let mut s = Lse::with_crystal(py32f030::device()).on(LSECSSON);
    s.b.set(CFGR, LSE);
    s.run(200);
    let fault = s.faults();
    assert!(fault.contains(FAILED) && fault.contains("SYSCLK"), "{fault}");
}

/// RM040 section 8.3.1.2 has the LPTIM go on with the LSI, which has no model.
#[test]
fn an_lse_that_clocks_the_lptim_as_it_fails_is_refused() {
    let mut s = Lse::with_crystal(py32f040::device()).on(LSECSSON);
    s.b.or(BASE + 0x3C, LPTIMEN).or(BASE + CCIPR, LPTIM_LSE);
    s.b.mcu.write(LPTIM_CR, Size::Word, 1).unwrap();
    let fault = s.faults();
    assert!(fault.contains(FAILED) && fault.contains("the LPTIM"), "{fault}");
}

/// RM040 section 8.3.1.2: "if LPTIM and RTC count clocks select LSE, they will
/// automatically switch to LSI as well". LSECSSON has the LSI run already.
/// Where firmware can switch it off again, the RTC misses its start-up time,
/// which is 150 us or 5 cycles.
#[test]
fn the_rtc_goes_on_with_the_lsi_as_the_lse_fails() {
    let (f031, f040) = (py32f031::device(), py32f040::device());
    for (device, lsion, missed) in [(f031, 0, 4..=6), (f031, LSION, 0..=1), (f040, 0, 0..=1)] {
        let mut s = Lse::with_crystal(device).on(LSECSSON);
        s.b.set(CSR, lsion);
        s.rtc_start();
        s.run(10_000);
        let before = s.counted();
        s.fail();
        s.run(1);
        let clock = LSECSSON | LSECSSD | RTCSEL_LSI | RTCEN;
        assert_eq!(s.b.read(BDCR), clock);
        assert!((before..=before + 1).contains(&s.counted()));
        // 100 ms are 3276.8 cycles.
        s.run(99_999);
        let counted = s.counted() - before;
        assert!((3276 - missed.end()..=3277 - missed.start()).contains(&counted), "{counted}");
        s.run(100_000);
        assert!((3276..=3277).contains(&(s.counted() - before - counted)));
    }
}

/// The RTC's alarm comes after as many cycles of either clock.
#[test]
fn an_alarm_of_the_rtc_outlives_the_lse() {
    let mut s = Lse::with_crystal(py32f040::device()).on(LSECSSON);
    s.b.or(BASE + CSR, LSION);
    s.rtc_start();
    let mut write = |offset, value| s.b.mcu.write(RTC + offset, Size::Word, value).unwrap();
    // The alarm after 100 seconds of 32 cycles, as RTC_DIV gets to 0.
    write(0x04, 1 << 4);
    write(0x20, 0);
    write(0x24, 100);
    write(0x04, 0);
    s.run(20_000);
    s.fail();
    let left = 100 * 32 + 31 - s.counted();
    let alarm = |s: &mut Lse| s.b.mcu.read(RTC + 0x04, Size::Word).unwrap() & 2;
    s.run(left * 1_000_000 / 32_768 - 100);
    assert_eq!(alarm(&mut s), 0);
    s.run(200);
    assert_eq!(alarm(&mut s), 2);
}

/// RM040 section 8.3.1.2: "a clock FAILURE event is sent to the brake inputs of
/// TIM1", among others. RM002 section 8.3 says so of TIM1 too.
#[test]
fn a_failed_lse_is_a_break_of_tim1() {
    let (tim1, bif, moe) = (0x4001_2C00, 1 << 7, 1 << 15);
    let chips = [
        (py32f040::device(), "PA6", 0x5000_0000),
        (py32f002b::device(), "PB4", 0x5000_0400),
        (py32f002b_c::device(), "PB4", 0x5000_0400),
    ];
    for (device, pad, port) in chips {
        let pin: u32 = pad[2..].parse().unwrap();
        let mut s = Lse::with_crystal(device).on(LSECSSON);
        // A high TIM1_BKIN, AF2, is no break.
        s.b.or(port + 0x20, 2 << (4 * pin));
        let moder = s.b.mcu.read(port, Size::Word).unwrap();
        s.b.mcu.write(port, Size::Word, moder & !(1 << (2 * pin))).unwrap();
        let (net, rails) = (s.b.mcu.pad(pad).unwrap(), s.b.mcu.rails);
        let mut u3 = s.b.mcu.sim.component_build("U3", None).on(rails);
        let bkin = u3.driver_add(net, Electrical::PLACEHOLDER);
        s.b.mcu.sim.drive(bkin, Drive::High);
        s.b.or(BASE + 0x40, 1 << 11);
        s.b.mcu.write(tim1 + 0x44, Size::Word, moe | 1 << 12).unwrap();
        s.run(5);
        assert_eq!(s.b.mcu.read(tim1 + 0x44, Size::Word).unwrap() & moe, moe);
        s.fail();
        s.run(5);
        assert_ne!(s.b.mcu.read(tim1 + 0x10, Size::Word).unwrap() & bif, 0);
        assert_eq!(s.b.mcu.read(tim1 + 0x44, Size::Word).unwrap() & moe, 0);
    }
}

/// RM table 6-1, note 5: "Before entering stop mode, if LSE CSS is enabled,
/// when a problem with LSE CSS, it will wake up the system" and enter the NMI.
#[test]
fn a_failed_lse_wakes_the_chip_from_stop_mode() {
    for device in [py32f030::device(), py32f040::device(), py32f002b::device()] {
        let mut s = Lse::with_crystal(device).on(LSECSSON);
        load(&mut s.b, 0x0800_0000, &program(true));
        s.run(5000);
        assert_eq!(s.failures(), 0);
        s.fail();
        s.run(100);
        assert_eq!(s.failures(), 1, "{}", device.name);
    }
}

/// What a crystal that stops does to the chip without LSECSSON, no document
/// says. With LSEON clear, the pins are the board's.
#[test]
fn an_lse_crystal_that_stops_unwatched_is_a_fault() {
    let what = "an LSE crystal that something stops, without its clock security system";
    assert!(Lse::with_crystal(py32f030::device()).on(0).faults().contains(what));
    let mut s = Lse::with_crystal(py32f030::device());
    s.b.set(BDCR, LSEON);
    s.run(100);
    assert!(s.faults().contains(what));
    let mut s = Lse::with_crystal(py32f030::device()).on(LSECSSON);
    s.b.set(BDCR, 0);
    s.fail();
    s.run(100);
    assert_eq!(s.b.read(CIFR) & LSECSSF, 0);
}

/// RM section 8.1.2: with LSEBYP and LSEON, "the external clock source is input
/// into the chip through PA10, and PA9 is used as GPIO". DS table 5-12: up to
/// 1000 kHz.
#[test]
fn the_chip_runs_at_the_edges_of_the_clock_on_osc32_in() {
    let mut s = Lse::with_clock(py32f030::device(), 500_000).on_bypassed();
    s.b.set(CFGR, LSE);
    s.run(100);
    assert_eq!((s.b.read(CFGR), s.hz()), (LSE << 3 | LSE, 500_000));
    let cycle = s.b.mcu.chip.clock().edge_at_or_after(s.b.mcu.now());
    for edge in cycle..cycle + 10 {
        assert_eq!(s.b.mcu.time_of_cycle(edge).as_ps() % 2_000_000, 0);
    }
    let (moder, pa9, pa10) = (0x5000_0000, 0b11 << 18, 0b11 << 20);
    let old = s.b.mcu.read(moder, Size::Word).unwrap();
    s.b.mcu.write(moder, Size::Word, old & !pa9).unwrap();
    let fault = s.b.mcu.write(moder, Size::Word, old & !pa10).unwrap_err().to_string();
    assert!(fault.contains("a change of a GPIO pin that the LSE has"), "{fault}");
}

impl Lse {
    /// The LSE on and ready with LSEBYP, which is set before LSEON.
    #[track_caller]
    fn on_bypassed(mut self) -> Lse {
        self.b.or(BASE + BDCR, LSEBYP);
        self.b.or(BASE + BDCR, LSEON);
        self.run(100_000);
        assert_eq!(self.b.read(BDCR) & (LSEON | LSERDY | LSEBYP), LSEON | LSERDY | LSEBYP);
        self
    }
}

/// RM040 section 8.5.5: LSE_STARTUP at 00 is 2048 cycles with LSEBYP set, which
/// are 62.5 ms at 32.768 kHz. RM002 section 8.6.4 says so too.
#[test]
fn a_bypassed_lse_is_ready_after_2048_cycles() {
    for device in [py32f040::device(), py32f002b::device()] {
        let mut s = Lse::with_clock(device, LSE_HZ);
        s.b.set(BDCR, LSEBYP).set(BDCR, LSEBYP | LSEON);
        s.run(62_400);
        assert_eq!(s.b.read(BDCR) & LSERDY, 0);
        s.run(200);
        assert_eq!(s.b.read(BDCR) & LSERDY, LSERDY);
    }
}

/// The RTC counts the clock on the pin, whatever its frequency, and goes on
/// through a system reset (RM section 24.3.2).
#[test]
fn the_rtc_counts_a_bypassed_lse() {
    let mut s = Lse::with_clock(py32f030::device(), 100_000).on_bypassed();
    s.rtc_start();
    let before = s.counted();
    s.run(10_000);
    assert_eq!(s.counted() - before, 1000);
    s.b.system_reset();
    s.b.or(BASE + 0x3C, PWR_AND_RTC);
    assert_eq!(s.b.read(BDCR), LSEON | LSERDY | LSEBYP | RTCSEL_LSE | RTCEN);
    s.b.mcu.write(RTC + 0x04, Size::Word, 0).unwrap();
    s.run(100);
    let counted = s.counted() - before;
    s.run(10_000);
    assert_eq!(s.counted() - before - counted, 1000);
    let what = "a change of the clock on the LSE's pin while LSEON is set";
    assert!(s.faults().contains(what));
}

/// A clock that stops is a failure too, and one that changes is refused, as
/// nothing says what is detected then.
#[test]
fn a_bypassed_lse_fails_as_its_clock_stops() {
    let mut s = Lse::with_clock(py32f040::device(), LSE_HZ).on_bypassed();
    s.b.or(BASE + BDCR, LSECSSON);
    s.fail();
    s.run(10);
    assert_eq!((s.b.read(BDCR), s.failures()), (LSEBYP | LSECSSON | LSECSSD, 1));
    let mut s = Lse::with_clock(py32f040::device(), LSE_HZ).on_bypassed();
    s.b.or(BASE + BDCR, LSECSSON);
    s.b.mcu.sim.drive(s.u2, clock(50_000));
    let until = s.b.mcu.now() + Time::from_us(10);
    let fault = s.b.mcu.advance_to(until).unwrap_err().to_string();
    assert!(fault.contains("a change of the clock on the LSE's pin"), "{fault}");
}

/// RM section 8.6.18: LSEBYP "can only be written when the external 32.768 kHz
/// OSC is disabled". Section 9.3.13 wants its port in analog mode.
#[test]
fn what_a_bypassed_lse_needs_is_checked() {
    let mut s = Lse::with_crystal(py32f030::device()).on(0);
    let fault = s.b.refused(BDCR, LSEON | LSEBYP);
    assert!(fault.contains("a change of RCC_BDCR's LSEBYP while LSEON is set"), "{fault}");
    let mut s = Lse::new(py32f030::device());
    let fault = s.b.refused(BDCR, LSEON | LSEBYP);
    assert!(fault.contains("the LSE bypass without a clock on its pin"), "{fault}");
    let mut s = Lse::with_clock(py32f030::device(), 1_000_001);
    let fault = s.b.refused(BDCR, LSEON | LSEBYP);
    assert!(fault.contains("a clock on the LSE's pin outside the datasheet's range"), "{fault}");
    let mut s = Lse::with_clock(py32f030::device(), LSE_HZ);
    let old = s.b.mcu.read(0x5000_0000, Size::Word).unwrap();
    s.b.mcu.write(0x5000_0000, Size::Word, old & !(0b11 << 20)).unwrap();
    let fault = s.b.refused(BDCR, LSEON | LSEBYP);
    assert!(fault.contains("the LSE bypass with its pin not in analog mode"), "{fault}");
}
