//! TIM3 tests, on a whole STM32C031 whose core sleeps while the test reads
//! and writes registers at chosen cycles, as a debugger would.
//!
//! HCLK is 12 MHz and the APB prescaler 1, so a CK_PSC cycle is an HCLK cycle.
//! CH1 to CH4 are on PA6, PA7, PB0 and PB1 (AF1). Expected cycle numbers are
//! worked out by hand from the timing model in `timer.rs`: a counter enabled
//! at cycle 100 with PSC = 0 steps at 101, 102 and so on. What TIM3 shares
//! with TIM14 is tested in `tim14_tests.rs`.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::device;
use crate::testing::in_u1;

const TIM3: u32 = 0x4000_0400;
/// RM0490 rev 6 table 56.
const IRQ_TIM3: u32 = 16;

/// TIM3 refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "TIM3".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

struct Bench {
    mcu: Standalone,
    /// PA6, PA7, PB0 and PB1: CH1 to CH4.
    pins: [NetId; 4],
    /// Drivers on the four pins from outside, undriven until a test drives
    /// them.
    drivers: [DriverId; 4],
}

/// A C031 sleeping in a WFI loop, with GPIOA, GPIOB and TIM3 clocked and the
/// four channels on their pins.
fn bench() -> Bench {
    let mut mcu = Standalone::new(device()).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    let w =
        |mcu: &mut Standalone, addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    w(&mut mcu, 0x4002_1034, 0b11); // IOPENR: GPIOA, GPIOB
    w(&mut mcu, 0x4002_103C, 1 << 1); // APBENR1: TIM3
    w(&mut mcu, 0x5000_0020, 1 << 24 | 1 << 28); // GPIOA_AFRL: PA6, PA7 AF1
    w(&mut mcu, 0x5000_0420, 1 | 1 << 4); // GPIOB_AFRL: PB0, PB1 AF1
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    w(&mut mcu, 0x5000_0000, moder & !(0xF << 12) | 0b1010 << 12);
    let moder = mcu.read(0x5000_0400, Size::Word).unwrap();
    w(&mut mcu, 0x5000_0400, moder & !0xF | 0b1010);
    let pins = ["PA6", "PA7", "PB0", "PB1"].map(|pin| mcu.pin(pin).unwrap());
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let drivers = pins.map(|pin| mcu.nets_mut().add_driver(pin, bench, Electrical::PLACEHOLDER));
    Bench { mcu, pins, drivers }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.run_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(TIM3 + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(TIM3 + offset, Size::Word).unwrap()
    }

    fn cnt(&mut self) -> u32 {
        self.read(reg::CNT)
    }

    fn sr(&mut self) -> u32 {
        self.read(reg::SR)
    }

    /// UIF alone. The channels with CCRx = 0 match whenever CNT is 0.
    fn uif(&mut self) -> u32 {
        self.sr() & UIF
    }

    /// The counter and whether DIR reads as counting down.
    fn counter(&mut self) -> (u32, bool) {
        (self.cnt(), self.read(reg::CR1) & DIR != 0)
    }

    /// Whether TIM3's interrupt is requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle) >> IRQ_TIM3 & 1 != 0
    }

    /// The changes on channel n's pin after reset, in cycles.
    fn history(&self, n: usize) -> Vec<(u64, Level)> {
        history(&self.mcu, self.pins[n - 1])
    }

    /// Drive channel n's pin from outside at the edge of `cycle`.
    fn drive(&mut self, n: usize, drive: Drive, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.schedule_drive(self.drivers[n - 1], drive, time);
        self
    }

    /// Channel n's pin driven low from outside from cycle 40 on, and the
    /// channel capturing from it with `ccmr`, its bits of TIMx_CCMRx, and
    /// `ccer`, its CCxP and CCxNP, from cycle 50 on. The counter starts at
    /// cycle 100.
    fn capture(&mut self, n: usize, ccmr: u32, ccer: u32) -> &mut Self {
        self.drive(n, Drive::Low, 40).at(50);
        let old = self.read(reg::ccmr(n));
        self.set(reg::ccmr(n), old | ccmr_bit(n, ccmr));
        let old = self.read(reg::CCER);
        self.set(reg::CCER, old | (ccer | CC1E) << (4 * (n - 1))).at(100).set(reg::CR1, CEN)
    }

    /// Channel n's CCRx.
    fn ccr(&mut self, n: usize) -> u32 {
        self.read(reg::ccr(n))
    }

    /// Channel n in `mode` with CCRn and the pin enabled at cycle 50.
    fn channel(&mut self, n: usize, mode: u32, ccr: u32) -> &mut Self {
        self.at(50).set(reg::ccr(n), ccr);
        let ccmr = self.read(reg::ccmr(n));
        self.set(reg::ccmr(n), ccmr | ocm(n, mode));
        let ccer = self.read(reg::CCER);
        self.set(reg::CCER, ccer | cce(n))
    }
}

/// The changes on `net` after reset, in cycles.
fn history(mcu: &Standalone, net: NetId) -> Vec<(u64, Level)> {
    let clock = mcu.chip.clock();
    mcu.nets()
        .history(net)
        .iter()
        .skip(1)
        .map(|&(time, level)| (clock.edge_at_or_after(time), level))
        .collect()
}

/// RM0490 rev 6 section 18.3.2 and figure 126: counting down, the counter
/// "counts from the auto-reload value (content of the TIMx_ARR register) down
/// to 0, then restarts from the auto-reload value and generates a counter
/// underflow event", which sets UIF (section 18.4.5).
#[test]
fn counting_down_the_counter_underflows_after_0_and_sets_uif() {
    let mut b = bench();
    b.set(reg::ARR, 9).set(reg::CR1, DIR).set(reg::EGR, UG).set(reg::SR, 0);
    b.at(100).set(reg::CR1, DIR | CEN);
    assert_eq!((b.at(101).cnt(), b.uif()), (8, 0));
    assert_eq!((b.at(109).cnt(), b.uif()), (0, 0));
    assert_eq!((b.at(110).cnt(), b.uif()), (9, UIF));
}

/// RM0490 rev 6 section 18.4.6: UG sets the counter to "the auto-reload value
/// (TIMx_ARR) if DIR=1 (downcounting)".
#[test]
fn counting_down_ug_sets_the_counter_to_arr() {
    let mut b = bench();
    b.set(reg::ARR, 9).set(reg::CR1, DIR).set(reg::EGR, UG);
    assert_eq!(b.cnt(), 9);
}

/// RM0490 rev 6 section 18.3.2: counting down, "the auto-reload is updated
/// before the counter is reloaded, so that the next period is the expected
/// one".
#[test]
fn counting_down_a_preloaded_arr_applies_at_the_underflow() {
    let mut b = bench();
    b.set(reg::ARR, 9).set(reg::CR1, DIR | ARPE).set(reg::EGR, UG);
    b.at(100).set(reg::CR1, DIR | ARPE | CEN);
    b.at(103).set(reg::ARR, 5);
    assert_eq!(b.at(109).cnt(), 0);
    assert_eq!(b.at(110).cnt(), 5);
    assert_eq!(b.at(115).cnt(), 0);
    assert_eq!(b.at(116).cnt(), 5);
}

/// RM0490 rev 6 section 18.3.2: with UDIS set, counting down, "the counter
/// restarts from the current auto-reload value" without an update event.
#[test]
fn counting_down_with_udis_the_counter_restarts_from_the_active_arr() {
    let mut b = bench();
    b.set(reg::ARR, 9).set(reg::CR1, DIR | ARPE).set(reg::EGR, UG).set(reg::SR, 0);
    b.set(reg::ARR, 5).at(100).set(reg::CR1, DIR | ARPE | UDIS | CEN);
    assert_eq!((b.at(110).cnt(), b.uif()), (9, 0));
}

/// RM0490 rev 6 section 18.3.2 and figure 131: centre-aligned, the counter
/// "counts from 0 to the auto-reload value (content of the TIMx_ARR register)
/// – 1, generates a counter overflow event, then counts from the auto-reload
/// value down to 1 and generates a counter underflow event". Both are update
/// events, and DIR "gives the current direction of the counter".
#[test]
fn centre_aligned_the_counter_turns_at_arr_and_at_0() {
    let mut b = bench();
    b.set(reg::ARR, 6).set(reg::CR1, cms::CENTRE_1).at(100).set(reg::CR1, cms::CENTRE_1 | CEN);
    assert_eq!(b.at(105).counter(), (5, false));
    assert_eq!(b.sr(), 0);
    assert_eq!(b.at(106).counter(), (6, true));
    assert_eq!(b.sr(), UIF, "the overflow");
    b.set(reg::SR, 0);
    assert_eq!(b.at(111).counter(), (1, true));
    assert_eq!(b.at(112).counter(), (0, false));
    assert_eq!(b.uif(), UIF, "the underflow");
    assert_eq!(b.at(113).counter(), (1, false));
}

/// RM0490 rev 6 section 18.3.2: UG centre-aligned "the counter restarts
/// counting from 0, as well as the counter of the prescaler".
#[test]
fn centre_aligned_ug_restarts_the_counter_from_0_counting_up() {
    let mut b = bench();
    b.set(reg::ARR, 6).set(reg::CR1, cms::CENTRE_3).at(100).set(reg::CR1, cms::CENTRE_3 | CEN);
    assert_eq!(b.at(108).counter(), (4, true));
    b.set(reg::EGR, UG);
    assert_eq!(b.counter(), (0, false));
    assert_eq!(b.at(109).counter(), (1, false));
}

/// RM0490 rev 6, the hints under figure 148: "The direction is updated if 0 or
/// the TIMx_ARR value is written in the counter".
#[test]
fn centre_aligned_writing_0_or_arr_to_the_stopped_counter_sets_the_direction() {
    let mut b = bench();
    b.set(reg::ARR, 6).set(reg::CR1, cms::CENTRE_1);
    b.set(reg::CNT, 6);
    assert_eq!(b.counter(), (6, true));
    b.set(reg::CNT, 3);
    assert_eq!(b.counter(), (3, true));
    b.set(reg::CNT, 0);
    assert_eq!(b.counter(), (0, false));
}

/// RM0490 rev 6 section 18.4.1 and figure 148: centre-aligned, CMS = 01 sets
/// CCxIF at a match counting down, 10 counting up and 11 both.
#[test]
fn cms_chooses_the_direction_in_which_a_match_sets_ccxif() {
    for (cms, cycles) in [
        (cms::CENTRE_1, [112].as_slice()),
        (cms::CENTRE_2, &[104, 120]),
        (cms::CENTRE_3, &[104, 112, 120]),
    ] {
        let mut b = bench();
        b.set(reg::ARR, 8).set(reg::CCR1, 4).set(reg::CR1, cms).at(100).set(reg::CR1, cms | CEN);
        let mut flagged = Vec::new();
        for cycle in 101..=122 {
            if b.at(cycle).sr() & CC1IF != 0 {
                flagged.push(cycle);
                b.set(reg::SR, !CC1IF);
            }
        }
        assert_eq!(flagged, cycles, "CMS {cms:#b}");
    }
}

/// RM0490 rev 6 figure 148: centre-aligned, a match where the counter turns
/// sets CCxIF whatever CMS is, as do CCRx = ARR and CCRx above ARR at the
/// overflow and CCRx = 0 at the underflow.
#[test]
fn centre_aligned_a_match_where_the_counter_turns_sets_ccxif() {
    for ccr in [0, 8, 9] {
        for cms in [cms::CENTRE_1, cms::CENTRE_2, cms::CENTRE_3] {
            let mut b = bench();
            b.set(reg::ARR, 8).set(reg::CCR1, ccr).set(reg::CR1, cms);
            b.at(100).set(reg::CR1, cms | CEN);
            let cycle = if ccr == 0 { 116 } else { 108 };
            assert_eq!(b.at(cycle - 1).sr() & CC1IF, 0, "CCR1 {ccr}, CMS {cms:#b}");
            assert_eq!(b.at(cycle).sr() & CC1IF, CC1IF, "CCR1 {ccr}, CMS {cms:#b}");
        }
    }
}

/// RM0490 rev 6 section 18.4.5: "When the content of TIMx_CCR1 is greater than
/// the content of TIMx_ARR, the CC1IF bit goes high on the counter ...
/// underflow (in down-counting mode)".
#[test]
fn counting_down_with_ccrx_above_arr_ccxif_rises_at_the_underflow() {
    let mut b = bench();
    b.set(reg::ARR, 8).set(reg::CCR2, 9).set(reg::CR1, DIR).set(reg::EGR, UG).set(reg::SR, 0);
    b.at(100).set(reg::CR1, DIR | CEN);
    let (watched, other) = (ccif(2) | UIF, ccif(1));
    assert_eq!(b.at(108).sr() & watched, 0);
    assert_eq!(b.sr() & other, other, "CCR1 = 0 matches at 0");
    assert_eq!(b.at(109).sr() & watched, watched);
}

/// RM0490 rev 6 section 18.3.9 and figure 148: centre-aligned in PWM mode 1,
/// OCxREF is high while the counter is below CCRx counting up and while it is
/// not above CCRx counting down.
#[test]
fn centre_aligned_pwm_mode_1_is_symmetric() {
    let mut b = bench();
    b.set(reg::ARR, 8).set(reg::CR1, cms::CENTRE_1);
    b.channel(1, mode::PWM1, 4).channel(2, mode::PWM1, 7);
    b.at(100).set(reg::CR1, cms::CENTRE_1 | CEN).at(124);
    assert_eq!(
        b.history(1),
        [(50, Level::High), (104, Level::Low), (112, Level::High), (120, Level::Low)]
    );
    assert_eq!(
        b.history(2),
        [(50, Level::High), (107, Level::Low), (109, Level::High), (123, Level::Low)]
    );
}

/// RM0490 rev 6 figure 148: centre-aligned in PWM mode 1, OCxREF is held at
/// '1' with CCRx = ARR or above it, and at '0' with CCRx = 0.
#[test]
fn centre_aligned_pwm_mode_1_holds_its_level_at_the_ends() {
    let mut b = bench();
    b.set(reg::ARR, 8).set(reg::CR1, cms::CENTRE_1);
    b.channel(1, mode::PWM1, 8).channel(2, mode::PWM1, 9).channel(3, mode::PWM1, 0);
    b.at(100).set(reg::CR1, cms::CENTRE_1 | CEN).at(140);
    assert_eq!(b.history(1), [(50, Level::High)]);
    assert_eq!(b.history(2), [(50, Level::High)]);
    assert_eq!(b.history(3), [(50, Level::Low)]);
}

/// RM0490 rev 6 section 18.3.9: counting down in PWM mode 1, "the reference
/// signal ocxref is low as long as TIMx_CNT>TIMx_CCRx else it becomes high",
/// and with CCRx above ARR "ocxref is held at 100%".
#[test]
fn counting_down_pwm_mode_1_is_low_while_the_counter_is_above_ccrx() {
    let mut b = bench();
    b.set(reg::ARR, 8).set(reg::CR1, DIR).set(reg::EGR, UG);
    b.channel(1, mode::PWM1, 4).channel(2, mode::PWM1, 9);
    b.at(100).set(reg::CR1, DIR | CEN).at(115);
    assert_eq!(
        b.history(1),
        [(50, Level::Low), (104, Level::High), (109, Level::Low), (113, Level::High)]
    );
    assert_eq!(b.history(2), [(50, Level::High)]);
}

/// RM0490 rev 6 section 18.4.8: PWM mode 2 "In downcounting, channel 1 is
/// active as long as TIMx_CNT>TIMx_CCR1 else inactive".
#[test]
fn counting_down_pwm_mode_2_is_high_while_the_counter_is_above_ccrx() {
    let mut b = bench();
    b.set(reg::ARR, 8).set(reg::CR1, DIR).set(reg::EGR, UG);
    b.channel(3, mode::PWM2, 4).at(100).set(reg::CR1, DIR | CEN).at(110);
    assert_eq!(b.history(3), [(50, Level::High), (104, Level::Low), (109, Level::High)]);
}

/// RM0490 rev 6 figure 117 and section 18.4.11: each channel compares with
/// its own CCRx and drives its own pin, with its own polarity, while the
/// counter counts up from 0 to ARR.
#[test]
fn the_four_channels_drive_their_own_pins() {
    let mut b = bench();
    b.set(reg::ARR, 9).at(50).set(reg::CCER, ccp(4));
    for n in 1..=4 {
        b.channel(n, mode::PWM1, 2 * n as u32);
    }
    b.at(100).set(reg::CR1, CEN).at(119);
    for n in 1..=3 {
        let fall = 100 + 2 * n as u64;
        assert_eq!(
            b.history(n),
            [(50, Level::High), (fall, Level::Low), (110, Level::High), (fall + 10, Level::Low)],
            "CH{n}"
        );
    }
    assert_eq!(
        b.history(4),
        [(50, Level::Low), (108, Level::High), (110, Level::Low), (118, Level::High)]
    );
}

/// RM0490 rev 6 section 18.4.5: each channel sets its own CCxIF, and section
/// 18.4.4 enables its interrupt with CCxIE. TIM3's interrupt is 16 (table
/// 56).
#[test]
fn each_channel_sets_its_own_flag_and_interrupt() {
    let mut b = bench();
    b.set(reg::ARR, 9).set(reg::CCR3, 3).set(reg::CCR4, 5).set(reg::DIER, ccie(4));
    b.at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(103).sr(), ccif(3));
    assert!(!b.at(104).requested(104));
    assert_eq!(b.at(105).sr(), ccif(3) | ccif(4));
    assert!(b.at(106).requested(106));
    b.set(reg::SR, !ccif(4));
    assert_eq!(b.sr(), ccif(3));
    assert!(!b.requested(107));
}

/// RM0490 rev 6 section 18.4.6: CCxG sets CCxIF on an output channel, and TG
/// "The TIF flag is set", whose interrupt TIE enables (section 18.4.4).
#[test]
fn ccxg_and_tg_set_their_flags() {
    let mut b = bench();
    b.set(reg::DIER, TIE).at(100).set(reg::EGR, ccg(2) | ccg(4) | TG);
    assert_eq!(b.sr(), ccif(2) | ccif(4) | TIF);
    assert!(b.at(101).requested(101));
    b.set(reg::SR, !TIF);
    assert!(!b.requested(102));
}

/// RM0490 rev 6 section 18.4: "The peripheral registers can be accessed by
/// half-words (16-bit) or words (32-bit)."
#[test]
fn registers_are_accessed_by_halfword_or_word() {
    let mut b = bench();
    b.mcu.write(TIM3 + reg::CCMR2, Size::Half, ocm(3, mode::PWM1)).unwrap();
    b.mcu.write(TIM3 + reg::CCMR2 + 2, Size::Half, 0).unwrap();
    assert_eq!(b.read(reg::CCMR2), ocm(3, mode::PWM1), "the other half stays");
    assert_eq!(b.mcu.read(TIM3 + reg::CCMR2, Size::Half), Ok(ocm(3, mode::PWM1)));
    let refusal = "a byte access to a timer register";
    assert_eq!(b.mcu.read(TIM3 + reg::PSC, Size::Byte), refused(refusal));
    assert_eq!(b.mcu.write(TIM3 + reg::PSC, Size::Byte, 1), refused(refusal));
}

/// RM0490 rev 6 section 18.2 gives TIM3 a 16-bit counter, and table 87 gives
/// ARR[31:16] to TIM2 only, but section 18.4.15 gives ARR the reset value
/// 0xFFFF_FFFF. The model reads the upper half as 0, as other reserved bits.
#[test]
fn arr_is_16_bits() {
    let mut b = bench();
    assert_eq!(b.read(reg::ARR), 0xFFFF);
    assert_eq!(b.write(reg::ARR, 0x1_0000), refused("a reserved bit of TIMx_ARR"));
}

// ---- the trigger output ----

/// TRGO's changes after reset, in cycles, with `mms` set and TIM3 counting to
/// 9 from cycle 100 on, until cycle 125.
fn trigger(mms: u32, set_up: impl FnOnce(&mut Bench)) -> Vec<(u64, Level)> {
    let mut b = bench();
    b.set(reg::ARR, 9);
    set_up(&mut b);
    b.at(90).set(reg::CR2, mms << 4).at(100).set(reg::CR1, CEN).at(125);
    let trgo = b.mcu.nets().find("TIM3_TRGO").unwrap();
    let mut changes = history(&b.mcu, trgo);
    changes.retain(|&(cycle, _)| cycle >= 90);
    changes
}

/// RM0490 rev 6 section 18.4.2, MMS 010: "The update event is selected as
/// trigger output". The counter goes from 9 to 0 at cycles 110 and 120.
#[test]
fn trgo_gives_a_pulse_at_each_update_event() {
    use Level::{High, Low};
    let expected = [(110, High), (111, Low), (120, High), (121, Low)];
    assert_eq!(trigger(0b010, |_| ()), expected);
}

/// RM0490 rev 6 section 18.4.2, MMS 011: "The trigger output sends a positive
/// pulse when the CC1IF flag is to be set (even if it was already high)". The
/// counter is 4 at cycles 104, 114 and 124.
#[test]
fn trgo_gives_a_pulse_at_each_match_of_channel_1() {
    let changes = trigger(0b011, |b| _ = b.set(reg::CCR1, 4));
    let rises = changes.iter().filter(|(_, level)| *level == Level::High);
    assert_eq!(rises.map(|&(cycle, _)| cycle).collect::<Vec<_>>(), [104, 114, 124]);
}

/// RM0490 rev 6 section 18.4.2, MMS 100 to 111: OC1REFC to OC4REFC, here in PWM
/// mode 1, high while the counter is below CCRx.
#[test]
fn trgo_carries_the_ocxref_of_any_channel() {
    for n in 1..=4 {
        let changes = trigger(0b011 + n as u32, |b| {
            b.set(reg::ccmr(n), ocm(n, 0b0110)).set(reg::ccr(n), 3);
        });
        let during: Vec<_> = changes.into_iter().filter(|&(cycle, _)| cycle > 100).collect();
        use Level::{High, Low};
        let expected = [(103, Low), (110, High), (113, Low), (120, High), (123, Low)];
        assert_eq!(during, expected, "OC{n}REF");
    }
}

/// RM0490 rev 6 section 18.4.2, MMS 001: "The Counter enable signal, CNT_EN, is
/// used as trigger output". MMS 000: "the UG bit from the TIMx_EGR register",
/// also with UDIS, which keeps the update event of MMS 010 away.
#[test]
fn trgo_follows_cen_or_ug() {
    use Level::{High, Low};
    for (mms, expected) in [
        (0b000, vec![(110, High), (111, Low)]),
        (0b001, vec![(100, High), (120, Low)]),
        (0b010, vec![]),
    ] {
        let mut b = bench();
        b.at(90).set(reg::CR2, mms << 4).at(100).set(reg::CR1, CEN | UDIS);
        b.at(110).set(reg::EGR, UG).at(120).set(reg::CR1, UDIS).at(125);
        let trgo = b.mcu.nets().find("TIM3_TRGO").unwrap();
        let mut changes = history(&b.mcu, trgo);
        changes.retain(|&(cycle, _)| cycle >= 90);
        assert_eq!(changes, expected, "MMS {mms:03b}");
    }
}

/// RM0490 rev 6 section 6.2.11: with the APB prescaler at 4 the timer clock is
/// twice PCLK, HCLK / 2, of which a pulse lasts one cycle.
#[test]
fn a_pulse_on_trgo_lasts_a_cycle_of_the_timer_clock() {
    let mut b = bench();
    let cfgr = b.mcu.read(0x4002_1008, Size::Word).unwrap();
    b.mcu.write(0x4002_1008, Size::Word, cfgr | 0b101 << 12).unwrap(); // RCC_CFGR: PPRE
    b.at(100).set(reg::EGR, UG).at(120);
    let trgo = b.mcu.nets().find("TIM3_TRGO").unwrap();
    let changes = history(&b.mcu, trgo);
    assert_eq!(changes[changes.len() - 2..], [(100, Level::High), (102, Level::Low)]);
}

#[test]
fn unmodelled_settings_and_misuse_are_faults() {
    let mut b = bench();
    assert_eq!(b.write(reg::SMCR, 0b001), refused("timer encoder mode (SMS)"));
    assert_eq!(b.write(reg::SMCR, 0b100), refused("the timer slave modes (SMS)"));
    assert_eq!(b.write(reg::SMCR, SMS_3), refused("the timer slave modes (SMS)"));
    assert_eq!(b.write(reg::SMCR, ECE), refused("timer external clock mode 2 (ECE)"));
    assert_eq!(
        b.write(reg::SMCR, 0b101 << 4),
        refused("the timer trigger and ETR settings in TIMx_SMCR")
    );
    assert_eq!(b.write(reg::CR2, TI1S), refused("the timer input XOR (TI1S)"));
    assert_eq!(
        b.write(reg::DIER, TDE),
        refused("timer DMA requests on the trigger and commutation events (TDE, COMDE)")
    );
    assert_eq!(b.write(reg::DCR, 18 << 8), refused("a reserved DBL value in TIMx_DCR"));
    assert_eq!(b.write(reg::DCR, 1 << 5), refused("a reserved bit of TIMx_DCR"));
    assert_eq!(b.write(reg::AF1, 1 << 14), refused("a reserved TIMx_AF1 value"));
    assert_eq!(b.write(reg::TISEL, 1 << 8), refused("a reserved TIMx_TISEL value"));
    assert_eq!(b.write(reg::CCMR2, OC1CE), refused("timer OCREF clear (OCxCE)"));
    assert_eq!(
        b.write(reg::CCMR1, ocm(2, 0b1000)),
        refused("timer retriggerable one-pulse mode (OCxM)")
    );
    assert_eq!(b.write(reg::CCMR2, ocm(4, 0b1110)), refused("timer asymmetric PWM (OCxM)"));
    assert_eq!(b.write(reg::CCMR2, ocm(4, 0b1100)), refused("timer combined PWM (OCxM)"));
    assert_eq!(b.write(reg::CCMR2, ocm(3, 0b1010)), refused("a reserved TIMx_CCMRx OCxM value"));
    assert_eq!(b.read(reg::CCMR2), 0, "a refused mode is not taken");
    assert_eq!(
        b.write(reg::CCER, ccnp(4)),
        refused("TIMx_CCER CCxNP, which only input capture uses")
    );
    assert_eq!(b.write(reg::CR1, OPM), refused("timer one-pulse mode (OPM)"));
    assert_eq!(b.write(reg::CR1, 1 << 10), refused("a reserved bit of TIMx_CR1"));

    // Section 18.3.9: "the DIR and CMS bits must not be changed at the same
    // time by the software".
    assert_eq!(
        b.write(reg::CR1, DIR | cms::CENTRE_1),
        refused("changing TIMx_CR1 DIR and CMS at once")
    );
    b.set(reg::ARR, 9).set(reg::CR1, CEN);
    // Section 18.4.1: "It is not allowed to switch from edge-aligned mode to
    // center-aligned mode as long as the counter is enabled".
    assert_eq!(
        b.write(reg::CR1, CEN | cms::CENTRE_1),
        refused("changing TIMx_CR1 CMS while the counter runs")
    );
    assert_eq!(
        b.write(reg::CR1, CEN | DIR),
        refused("changing TIMx_CR1 DIR while the counter runs")
    );
    b.set(reg::CR1, 0)
        .set(reg::CNT, 0)
        .set(reg::CR1, cms::CENTRE_2)
        .set(reg::CR1, cms::CENTRE_2 | CEN);
    // The hints under figure 148: "Writing to the counter while running in
    // center-aligned mode is not recommended".
    assert_eq!(
        b.write(reg::CNT, 0),
        refused("writing TIMx_CNT while centre-aligned counting runs")
    );
    // Counting up from ARR, the counter would never turn.
    b.set(reg::CR1, cms::CENTRE_2).set(reg::CNT, 0).set(reg::CR1, 0).set(reg::CNT, 9);
    b.set(reg::CR1, cms::CENTRE_2);
    assert_eq!(b.counter(), (9, false));
    assert_eq!(
        b.write(reg::CR1, cms::CENTRE_2 | CEN),
        refused("starting centre-aligned counting where the counter turns")
    );
}

/// Firmware sets up centre-aligned PWM at 500 Hz on CH1 (PA6) with a duty
/// cycle of 25 % and on CH2 (PA7) with 50 %, and an update interrupt whose
/// handler toggles PA5 and clears UIF.
const CENTRE_ALIGNED_PWM: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .fill 30, 4, 0
        .word tim3 @ IRQ 16
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x4002103C @ RCC_APBENR1: TIM3
        movs r1, #2
        str r1, [r0]
        ldr r0, =0x50000020 @ GPIOA_AFRL: PA6, PA7 AF1
        ldr r1, =0x11000000
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA5 an output, PA6, PA7 AF
        ldr r1, =0xEBFFA7FF
        str r1, [r0]
        ldr r0, =0x40000400 @ TIM3
        movs r1, #11 @ PSC: 12 MHz / 12
        str r1, [r0, #0x28]
        ldr r1, =1000 @ ARR: 1000 steps up, 1000 down
        str r1, [r0, #0x2C]
        movs r1, #250 @ CCR1
        str r1, [r0, #0x34]
        ldr r1, =500 @ CCR2
        str r1, [r0, #0x38]
        ldr r1, =0x6868 @ CCMR1: PWM mode 1, OC1PE, OC2PE
        str r1, [r0, #0x18]
        movs r1, #0x11 @ CCER: CC1E, CC2E
        str r1, [r0, #0x20]
        movs r1, #0x20 @ CR1: centre-aligned mode 1
        str r1, [r0]
        movs r1, #1 @ EGR: UG
        str r1, [r0, #0x14]
        movs r1, #0 @ SR
        str r1, [r0, #0x10]
        movs r1, #1 @ DIER: UIE
        str r1, [r0, #0x0C]
        ldr r2, =0xE000E100 @ NVIC_ISER
        ldr r1, =0x10000
        str r1, [r2]
        movs r1, #0xA1 @ CR1: ARPE, centre-aligned mode 1, CEN
        str r1, [r0]
    spin:
        wfi
        b spin
        .thumb_func
    tim3:
        ldr r0, =0x40000410 @ TIM3_SR
        movs r1, #0
        str r1, [r0]
        ldr r0, =0x50000014 @ GPIOA_ODR
        ldr r1, [r0]
        movs r2, #0x20
        eors r1, r2
        str r1, [r0]
        bx lr
    "
);

/// Firmware's centre-aligned PWM on PA6 and PA7 is centred on the underflow:
/// each pin is high for 2 CCRx steps of the 2 ARR steps of a period, CCRx
/// either side of the counter's 0. The update interrupt comes twice a period,
/// at the overflow and the underflow, and toggles PA5 a fixed time after each.
///
/// RM0490 rev 6 section 18.3.2 for the counter, 18.3.9 for centre-aligned PWM,
/// and table 56 for the interrupt.
#[test]
fn firmware_drives_centre_aligned_pwm_and_takes_the_update_interrupt() {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(CENTRE_ALIGNED_PWM, EM_ARM).unwrap()).unwrap();
    let pins = ["PA5", "PA6", "PA7"].map(|pin| mcu.pin(pin).unwrap());
    assert!(mcu.run_until(Time::from_ms(8)).is_ok());
    let [pa5, pa6, pa7] = pins.map(|net| history(&mcu, net));
    // A step is 12 cycles, a period 2000 steps. The first change on each
    // channel is PWM mode 1 taking over, before the counter runs, and the
    // first fall is CCRx steps after it starts.
    let step = 12;
    let start = pa6[1].0 - 250 * step;
    assert_eq!(pa7[1].0, start + 500 * step);
    for (pins, ccr) in [(&pa6, 250), (&pa7, 500)] {
        for (index, &(cycle, level)) in pins[1..].iter().enumerate() {
            let period = index as u64 / 2 * 2000 * step;
            let (offset, expected) =
                if index % 2 == 0 { (ccr, Level::Low) } else { (2000 - ccr, Level::High) };
            assert_eq!((cycle, level), (start + period + offset * step, expected), "{index}");
        }
        assert!(pins.len() > 6, "{pins:?}");
    }
    let toggles: Vec<u64> = pa5[1..].iter().map(|&(cycle, _)| cycle).collect();
    let latency = toggles[0] - (start + 1000 * step);
    assert!(latency < 50, "{latency}");
    for (index, toggle) in toggles.iter().enumerate() {
        assert_eq!(*toggle, start + (index as u64 + 1) * 1000 * step + latency, "{index}");
    }
    assert!(toggles.len() > 6, "{toggles:?}");
}

// ---- input capture ----

/// CC1S = 01: channel 1 captures from TI1, its own pin (RM0490 rev 6 section
/// 18.4.7).
const TI_OWN: u32 = 0b01;
/// CCxS = 10: channel 1 captures from TI2, channel 2's pin.
const TI_NEIGHBOUR: u32 = 0b10;
/// ICxPSC in a channel's byte of TIMx_CCMRx: capture once every 2, 4 or 8
/// events.
const fn icpsc(log2: u32) -> u32 {
    log2 << 2
}

/// RM0490 rev 6 section 18.3.5: on a rising edge with CCxP and CCxNP clear,
/// "The TIMx_CCR1 register gets the value of the counter on the active
/// transition" and "CC1IF flag is set".
#[test]
fn a_rising_edge_captures_the_counter() {
    let mut b = bench();
    b.capture(1, TI_OWN, 0).drive(1, Drive::High, 150).drive(1, Drive::Low, 170);
    assert_eq!(b.at(149).sr() & CC1IF, 0);
    assert_eq!(b.at(150).sr() & CC1IF, CC1IF);
    assert_eq!(b.at(180).ccr(1), 50, "the counter at cycle 150, the falling edge ignored");
}

/// RM0490 rev 6 section 18.4.11: CCxP alone selects the falling edge, and
/// "CC1NP=1, CC1P=1: non-inverted/both edges".
#[test]
fn ccxp_and_ccxnp_choose_the_edges() {
    let mut b = bench();
    b.capture(2, TI_OWN, CC1P).drive(2, Drive::High, 150).drive(2, Drive::Low, 170);
    assert_eq!(b.at(160).sr() & ccif(2), 0);
    assert_eq!(b.at(180).ccr(2), 70);

    let mut b = bench();
    b.capture(3, TI_OWN, CC1P | CC1NP).drive(3, Drive::High, 150).drive(3, Drive::Low, 170);
    assert_eq!(b.at(160).ccr(3), 50);
    assert_eq!(b.at(180).ccr(3), 70);
}

/// RM0490 rev 6 section 18.4.7: CC2S = 10 maps IC2 on TI1, and section 18.3.6
/// measures a pulse with channel 1 on the rising edge of TI1 and channel 2 on
/// the falling one.
#[test]
fn a_channel_captures_from_its_neighbours_input() {
    let mut b = bench();
    b.drive(1, Drive::Low, 40).at(50).set(reg::CCMR1, TI_OWN | TI_NEIGHBOUR << 8);
    b.set(reg::CCER, cce(1) | ccp(2) | cce(2)).at(100).set(reg::CR1, CEN);
    b.drive(1, Drive::High, 150).drive(1, Drive::Low, 175).at(200);
    assert_eq!((b.ccr(1), b.ccr(2)), (50, 75));

    let mut b = bench();
    b.drive(4, Drive::Low, 40).capture(3, TI_NEIGHBOUR, 0).drive(4, Drive::High, 150).at(200);
    assert_eq!(b.ccr(3), 50, "channel 3 from TI4");
}

/// RM0490 rev 6 section 18.4.7: with IC1PSC = 01 "capture is done once every
/// 2 events", and "The prescaler is reset as soon as CC1E=0".
#[test]
fn the_capture_prescaler_captures_every_nth_edge() {
    let mut b = bench();
    b.capture(1, TI_OWN | icpsc(1), 0);
    for (cycle, captured) in [(110, 0), (120, 20), (130, 20), (140, 40)] {
        b.drive(1, Drive::High, cycle).drive(1, Drive::Low, cycle + 5);
        assert_eq!(b.at(cycle + 6).ccr(1), captured, "the edge at {cycle}");
    }
    // Clearing CC1E clears the prescaler's count of one edge.
    b.drive(1, Drive::High, 150).drive(1, Drive::Low, 155).at(156);
    b.set(reg::CCER, 0).set(reg::CCER, CC1E);
    b.drive(1, Drive::High, 160).drive(1, Drive::Low, 165).at(166);
    assert_eq!(b.ccr(1), 40, "one edge since");
    b.drive(1, Drive::High, 170).at(171);
    assert_eq!(b.ccr(1), 70);
}

/// RM0490 rev 6 section 18.3.5: "If a capture occurs while the CCxIF flag was
/// already high, then the over-capture flag CCxOF (TIMx_SR register) is set.
/// CCxIF can be cleared by software by writing it to 0 or by reading the
/// captured data stored in the TIMx_CCRx register. CCxOF is cleared when it
/// is written with 0."
#[test]
fn a_capture_over_an_unread_one_sets_ccxof() {
    let mut b = bench();
    b.capture(4, TI_OWN, CC1P | CC1NP).drive(4, Drive::High, 110).drive(4, Drive::Low, 120);
    assert_eq!(b.at(115).sr(), ccif(4));
    assert_eq!(b.at(125).sr(), ccif(4) | ccof(4));
    assert_eq!(b.ccr(4), 20);
    assert_eq!(b.sr(), ccof(4), "reading CCR4 cleared CC4IF");
    b.set(reg::SR, !ccof(4));
    assert_eq!(b.sr(), 0);
}

/// RM0490 rev 6 section 18.4.4: CCxIE enables the capture's interrupt, TIM3's
/// 16 (table 56), from the cycle after the capture.
#[test]
fn a_capture_requests_the_interrupt() {
    let mut b = bench();
    b.set(reg::DIER, ccie(1)).capture(1, TI_OWN, 0).drive(1, Drive::High, 150);
    assert!(!b.at(150).requested(150));
    assert!(b.at(151).requested(151));
    b.ccr(1);
    assert!(!b.requested(152));
}

/// RM0490 rev 6 section 18.4.6: CCxG on an input channel: "The current value of
/// the counter is captured in TIMx_CCR1 register. The CC1IF flag is set ...
/// The CC1OF flag is set if the CC1IF flag was already high."
#[test]
fn ccxg_captures_the_counter_on_an_input_channel() {
    let mut b = bench();
    b.capture(2, TI_OWN, 0).at(120).set(reg::EGR, ccg(2));
    assert_eq!((b.sr(), b.read(reg::CCR2)), (ccif(2), 20));
    b.at(130).set(reg::EGR, ccg(2)).set(reg::EGR, ccg(2));
    assert_eq!(b.sr(), ccif(2) | ccof(2));
}

/// RM0490 rev 6 table 86: a channel drives its pin only as an output. As an
/// input, the pin is left to the GPIO port's pull and to the board.
#[test]
fn an_input_channel_does_not_drive_its_pin() {
    let mut b = bench();
    b.mcu.write(0x5000_000C, Size::Word, 1 << 12).unwrap(); // GPIOA_PUPDR: PA6 up
    b.set(reg::CCMR1, TI_OWN).set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN).at(150);
    assert_eq!(b.mcu.nets().level(b.pins[0]), Level::High);
    assert_eq!(b.history(1), [], "the pull alone, since before the pin was set up");
}

// ---- the consecutive compare erratum ----

/// ES0568 rev 4 section 2.6.2 (ES0418 rev 6 section 2.8.2 for the G071):
/// in edge-aligned mode, a match at CNT = CCRx = 0 is missed right after one
/// at CNT = CCRx = ARR, with CCRx changed from ARR to 0 by the update event
/// between them. In toggle mode the output toggles once instead of twice, and
/// CC1IF does not rise. The next match at 0, with no match before it, toggles.
#[test]
fn a_match_at_0_right_after_one_at_arr_is_missed() {
    let mut b = bench();
    b.at(50).set(reg::ARR, 9).set(reg::CCR1, 9).set(reg::CCMR1, ocm(1, mode::TOGGLE) | OC1PE);
    b.set(reg::EGR, UG).set(reg::SR, 0).set(reg::CCR1, 0).set(reg::CCER, CC1E);
    b.at(100).set(reg::CR1, CEN).at(109).set(reg::SR, 0).at(115);
    assert_eq!(b.sr() & CC1IF, 0);
    b.at(125);
    assert_eq!(b.history(1), [(50, Level::Low), (109, Level::High), (120, Level::Low)]);
    assert_eq!(b.sr() & CC1IF, CC1IF);
}

/// ES0568 rev 4 section 2.6.2 (ES0418 rev 6 section 2.8.2): centre-aligned,
/// with TIMx_RCR = 0, a match at the crest, CNT = CCRx = ARR, is missed right
/// after one at ARR - 1, with CCRx changed by the update event at the crest.
#[test]
fn a_match_at_the_crest_right_after_one_below_is_missed() {
    let mut b = bench();
    b.at(50).set(reg::ARR, 9).set(reg::CCR1, 8).set(reg::CCMR1, ocm(1, mode::TOGGLE) | OC1PE);
    b.set(reg::CR1, cms::CENTRE_3).set(reg::EGR, UG).set(reg::SR, 0).set(reg::CCR1, 9);
    b.set(reg::CCER, CC1E).at(100).set(reg::CR1, cms::CENTRE_3 | CEN);
    b.at(108).set(reg::SR, 0).at(112);
    assert_eq!(b.sr() & CC1IF, 0);
    b.at(130);
    assert_eq!(b.history(1), [(50, Level::Low), (108, Level::High), (127, Level::Low)]);
}

/// ES0568 rev 4 section 2.6.2 (ES0418 rev 6 section 2.8.2): centre-aligned,
/// with TIMx_RCR = 0, a match at the valley, CNT = CCRx = 0, is missed right
/// after one at 1, with CCRx changed by the update event at the valley.
#[test]
fn a_match_at_the_valley_right_after_one_at_1_is_missed() {
    let mut b = bench();
    b.at(50).set(reg::ARR, 9).set(reg::CCR1, 1).set(reg::CCMR1, ocm(1, mode::TOGGLE) | OC1PE);
    b.set(reg::CR1, cms::CENTRE_3).set(reg::EGR, UG).set(reg::SR, 0).set(reg::CCER, CC1E);
    b.at(100).set(reg::CR1, cms::CENTRE_3 | CEN).at(110).set(reg::CCR1, 0);
    b.at(117).set(reg::SR, 0).at(120);
    assert_eq!(b.sr() & CC1IF, 0);
    b.at(140);
    let history = [(50, Level::Low), (101, Level::High), (117, Level::Low), (136, Level::High)];
    assert_eq!(b.history(1), history);
}

/// An input that floats while a channel captures from it is a finding: on
/// hardware, it could capture at any time.
#[test]
fn a_floating_input_is_a_finding() {
    let mut b = bench();
    b.set(reg::CCMR1, TI_OWN);
    let finding = ComponentFault::Finding {
        kind: FindingKind::FloatingInput,
        net: Some("TIM3_CH1_IN".into()),
        time: b.mcu.time_of_cycle(b.mcu.cycles()),
        by: "a timer's input capture",
    };
    assert_eq!(b.write(reg::CCER, CC1E), Err(in_u1(finding)));
}

/// A capture writes CCRx, which section 18.4.16 makes read-only on an input
/// channel, and settings the model does not cover are faults.
#[test]
fn unmodelled_capture_settings_and_misuse_are_faults() {
    let mut b = bench();
    assert_eq!(b.write(reg::CCMR1, 0b11), refused("timer input capture from TRC (CCxS = 11)"));
    assert_eq!(b.write(reg::CCMR2, 0b0001_0001), refused("timer input filters (ICxF)"));
    b.set(reg::CCMR1, TI_OWN | TI_NEIGHBOUR << 8);
    assert_eq!(b.write(reg::CCER, ccnp(2)), refused("the reserved TIMx_CCER CCxNP, CCxP value 10"));
    assert_eq!(
        b.write(reg::CCMR1, TI_OWN << 8 | 1 << 24),
        refused("a reserved bit of TIMx_CCMRx"),
        "OC1M[3] is reserved in input mode"
    );
    b.drive(1, Drive::Low, b.mcu.cycles()).at(10).set(reg::CCER, CC1E);
    // Section 18.4.7: "CC1S bits are writable only when the channel is OFF".
    assert_eq!(
        b.write(reg::CCMR1, TI_NEIGHBOUR | TI_NEIGHBOUR << 8),
        refused("changing TIMx_CCMRx CCxS while CCxE is set")
    );
    assert_eq!(
        b.write(reg::CR1, 0b01 << 8),
        refused("timer input capture with TIMx_CR1 CKD other than 00")
    );
    assert_eq!(b.write(reg::CCR1, 5), refused("writing TIMx_CCRx of a channel that captures"));
    assert_eq!(b.write(reg::CCR1, 0), Ok(()), "the value it has");
}

/// Firmware captures the rising edges on PA6 with channel 1 and, in the
/// capture interrupt, shows the cycles between the last two on PB0 to PB15.
const PERIOD_ON_PORT_B: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .fill 30, 4, 0
        .word tim3 @ IRQ 16
        .thumb_func
    main:
        ldr r0, =0x20000000 @ the last capture
        movs r1, #0
        str r1, [r0]
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA, GPIOB
        movs r1, #3
        str r1, [r0]
        ldr r0, =0x4002103C @ RCC_APBENR1: TIM3
        movs r1, #2
        str r1, [r0]
        ldr r0, =0x50000020 @ GPIOA_AFRL: PA6 AF1
        ldr r1, =0x01000000
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA6 AF
        ldr r1, =0xEBFFEFFF
        str r1, [r0]
        ldr r0, =0x50000400 @ GPIOB_MODER: outputs
        ldr r1, =0x55555555
        str r1, [r0]
        ldr r0, =0x40000400 @ TIM3
        movs r1, #1 @ CCMR1: CC1S = 01, IC1 on TI1
        str r1, [r0, #0x18]
        movs r1, #1 @ CCER: CC1E, rising edges
        str r1, [r0, #0x20]
        movs r1, #2 @ DIER: CC1IE
        str r1, [r0, #0x0C]
        ldr r2, =0xE000E100 @ NVIC_ISER
        ldr r1, =0x10000
        str r1, [r2]
        movs r1, #1 @ CR1: CEN
        str r1, [r0]
    spin:
        wfi
        b spin
        .thumb_func
    tim3:
        ldr r0, =0x40000400
        ldr r1, [r0, #0x34] @ CCR1, which clears CC1IF
        ldr r2, =0x20000000
        ldr r3, [r2]
        str r1, [r2]
        subs r3, r1, r3
        uxth r3, r3
        ldr r0, =0x50000414 @ GPIOB_ODR
        str r3, [r0]
        bx lr
    "
);

/// Firmware measures the period of a square wave on PA6 by input capture, and
/// shows it on port B: 300 cycles, the counter counting HCLK.
///
/// RM0490 rev 6 section 18.3.5 for the capture, 18.4.5 for CC1IF cleared by
/// reading CCR1, and table 56 for the interrupt.
#[test]
fn firmware_measures_a_period_by_input_capture() {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(PERIOD_ON_PORT_B, EM_ARM).unwrap()).unwrap();
    let pa6 = mcu.pin("PA6").unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let wave = mcu.nets_mut().add_driver(pa6, bench, Electrical::PLACEHOLDER);
    mcu.schedule_drive(wave, Drive::Low, Time::ZERO);
    for period in 0..20 {
        let rise = 2000 + 300 * period;
        mcu.schedule_drive(wave, Drive::High, mcu.time_of_cycle(rise));
        mcu.schedule_drive(wave, Drive::Low, mcu.time_of_cycle(rise + 100));
    }
    assert_eq!(mcu.run_to(mcu.time_of_cycle(8000)), Ok(Stop::Deadline));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    let shown = (0..16).fold(0u32, |word, bit| {
        let pin = mcu.pin(&format!("PB{bit}")).unwrap();
        match mcu.nets().level(pin) {
            Level::High => word | 1 << bit,
            Level::Low => word,
            level => panic!("PB{bit} is {level:?}"),
        }
    });
    assert_eq!(shown, 300);
}
