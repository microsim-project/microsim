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
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::device;

const TIM3: u32 = 0x4000_0400;
/// RM0490 rev 6 table 56.
const IRQ_TIM3: u32 = 16;

/// TIM3 refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(Fault::UnmodelledIn { peripheral: "TIM3".into(), what })
}

struct Bench {
    mcu: Standalone,
    /// PA6, PA7, PB0 and PB1: CH1 to CH4.
    pins: [NetId; 4],
}

/// A C031 sleeping in a WFI loop, with GPIOA, GPIOB and TIM3 clocked and the
/// four channels on their pins.
fn bench() -> Bench {
    let mut mcu = crate::Standalone::new(device()).unwrap();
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
    Bench { mcu, pins }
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
    assert_eq!(b.write(reg::CR2, 0b010 << 4), refused("timer master mode (MMS)"));
    assert_eq!(b.write(reg::CR2, TI1S), refused("the timer input XOR (TI1S)"));
    assert_eq!(b.write(reg::DIER, ccde(3)), refused("timer DMA requests"));
    assert_eq!(b.write(reg::DIER, UDE), refused("timer DMA requests"));
    assert_eq!(b.write(reg::DCR, 1), refused("timer DMA bursts (TIMx_DCR)"));
    assert_eq!(b.write(reg::DMAR, 0), refused("timer DMA bursts (TIMx_DMAR)"));
    assert_eq!(b.mcu.read(TIM3 + reg::DMAR, Size::Half), refused("timer DMA bursts (TIMx_DMAR)"));
    assert_eq!(b.write(reg::AF1, 1 << 14), refused("a reserved TIMx_AF1 value"));
    assert_eq!(b.write(reg::TISEL, 1 << 8), refused("a reserved TIMx_TISEL value"));
    assert_eq!(b.write(reg::CCMR1, 0b01 << 8), refused("timer input capture (CCxS)"));
    assert_eq!(b.write(reg::CCMR2, OC1CE), refused("timer OCREF clear (OCxCE)"));
    assert_eq!(
        b.write(reg::CCMR1, ocm(2, 0b1000)),
        refused("timer retriggerable one-pulse mode (OCxM)")
    );
    assert_eq!(
        b.write(reg::CCMR2, ocm(4, 0b1110)),
        refused("timer combined and asymmetric PWM (OCxM)")
    );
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
    let mut mcu = crate::Standalone::new(device()).unwrap();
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
