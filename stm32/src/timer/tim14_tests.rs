//! TIM14 tests, on a whole STM32C031 whose core sleeps while the test reads
//! and writes registers at chosen cycles, as a debugger would.
//!
//! HCLK is 12 MHz and the APB prescaler 1, so a CK_PSC cycle is an HCLK cycle
//! unless a test says otherwise. CH1 is on PA7 (AF4). Expected cycle numbers
//! are worked out by hand from the timing model in `timer.rs`: a counter
//! enabled at cycle 100 with PSC = 0 steps at 101, 102 and so on.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::device;
use crate::testing::in_u1;

const TIM14: u32 = 0x4000_2000;
/// RM0490 rev 6 table 56.
const IRQ_TIM14: u32 = 19;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_APBENR2: u32 = 0x4002_1040;

/// TIM14 refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "TIM14".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

struct Bench {
    mcu: Standalone,
    /// PA7, TIM14_CH1.
    ch1: NetId,
}

/// A C031 sleeping in a WFI loop, with GPIOA and TIM14 clocked and PA7 on
/// TIM14_CH1.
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
    w(&mut mcu, 0x4002_1034, 1); // IOPENR: GPIOA
    w(&mut mcu, RCC_APBENR2, 1 << 15); // TIM14
    w(&mut mcu, 0x5000_0020, 4 << 28); // AFRL: PA7 AF4
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    w(&mut mcu, 0x5000_0000, moder & !(3 << 14) | 2 << 14);
    let ch1 = mcu.pin("PA7").unwrap();
    Bench { mcu, ch1 }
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
        self.mcu.write(TIM14 + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(TIM14 + offset, Size::Word).unwrap()
    }

    fn cnt(&mut self) -> u32 {
        self.read(reg::CNT)
    }

    fn sr(&mut self) -> u32 {
        self.read(reg::SR)
    }

    /// UIF alone. CCR1 = 0 matches at each overflow too.
    fn uif(&mut self) -> u32 {
        self.sr() & UIF
    }

    /// Whether TIM14's interrupt is requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle) >> IRQ_TIM14 & 1 != 0
    }

    /// The changes on PA7 after reset, in cycles.
    fn history(&self) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        self.mcu
            .nets()
            .history(self.ch1)
            .iter()
            .skip(1)
            .map(|&(time, level)| (clock.edge_at_or_after(time), level))
            .collect()
    }

    /// Channel 1 in `mode` with CCR1 and ARR and the pin enabled at cycle 50,
    /// and the counter enabled at cycle 100.
    fn channel(&mut self, mode: u32, ccr1: u32, arr: u32) -> &mut Self {
        self.at(50).set(reg::ARR, arr).set(reg::CCR1, ccr1).set(reg::CCMR1, oc1m(mode));
        self.set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN)
    }
}

/// RM0490 rev 6 figure 168: the counter steps one CK_PSC cycle after CEN is
/// set, and with the prescaler dividing by 1 at every CK_PSC cycle after that.
#[test]
fn the_counter_starts_one_clock_after_cen() {
    let mut b = bench();
    b.at(100).set(reg::CR1, CEN);
    assert_eq!(b.cnt(), 0);
    assert_eq!(b.at(101).cnt(), 1);
    assert_eq!(b.at(110).cnt(), 10);
}

/// RM0490 rev 6 section 19.4.9: "The counter clock frequency CK_CNT is equal
/// to fCK_PSC / (PSC[15:0] + 1)." UG loads PSC.
#[test]
fn the_prescaler_divides_the_counter_clock() {
    let mut b = bench();
    b.set(reg::PSC, 3).set(reg::EGR, UG).at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(103).cnt(), 0);
    assert_eq!(b.at(104).cnt(), 1);
    assert_eq!(b.at(112).cnt(), 3);
}

/// RM0490 rev 6 section 19.4.9: "PSC contains the value to be loaded in the
/// active prescaler register at each update event", and figure 169 shows the
/// new ratio from the overflow on.
#[test]
fn a_new_prescaler_takes_effect_at_the_update_event() {
    let mut b = bench();
    b.set(reg::ARR, 9).at(100).set(reg::CR1, CEN);
    b.at(103).set(reg::PSC, 1);
    assert_eq!(b.at(109).cnt(), 9, "still at the old ratio");
    assert_eq!(b.at(110).cnt(), 0);
    assert_eq!(b.at(111).cnt(), 0);
    assert_eq!(b.at(112).cnt(), 1);
    assert_eq!(b.at(114).cnt(), 2);
}

/// RM0490 rev 6 section 19.3.2: the counter counts from 0 to the auto-reload
/// value, then restarts from 0 with a counter overflow event, and section
/// 19.4.3 sets UIF at overflow.
#[test]
fn the_counter_overflows_after_arr_and_sets_uif() {
    let mut b = bench();
    b.set(reg::ARR, 9).at(100).set(reg::CR1, CEN);
    assert_eq!((b.at(109).cnt(), b.uif()), (9, 0));
    assert_eq!((b.at(110).cnt(), b.uif()), (0, UIF));
    b.set(reg::SR, !UIF);
    assert_eq!((b.at(119).cnt(), b.uif()), (9, 0));
    assert_eq!((b.at(120).cnt(), b.uif()), (0, UIF));
}

/// RM0490 rev 6 figure 172: with ARPE clear, a new ARR applies at once.
#[test]
fn arr_without_preload_applies_at_once() {
    let mut b = bench();
    b.set(reg::ARR, 9).at(100).set(reg::CR1, CEN);
    b.at(103).set(reg::ARR, 5);
    assert_eq!((b.at(105).cnt(), b.uif()), (5, 0));
    assert_eq!((b.at(106).cnt(), b.uif()), (0, UIF));
}

/// RM0490 rev 6 figure 173: with ARPE set, a new ARR applies from the next
/// update event.
#[test]
fn arr_with_preload_applies_at_the_update_event() {
    let mut b = bench();
    b.set(reg::ARR, 9).set(reg::EGR, UG).set(reg::SR, 0);
    b.at(100).set(reg::CR1, CEN | ARPE);
    b.at(103).set(reg::ARR, 5);
    assert_eq!(b.at(106).cnt(), 6);
    assert_eq!(b.at(110).cnt(), 0);
    assert_eq!(b.at(115).cnt(), 5);
    assert_eq!(b.at(116).cnt(), 0);
    assert_eq!(b.read(reg::ARR), 5);
}

/// RM0490 rev 6 section 19.4.4: UG re-initialises the counter, "the prescaler
/// counter is cleared too", and section 19.4.3 sets UIF.
#[test]
fn ug_clears_the_counter_and_the_prescaler() {
    let mut b = bench();
    b.set(reg::PSC, 3).set(reg::EGR, UG).set(reg::SR, 0);
    b.at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(110).cnt(), 2, "steps at 104 and 108");
    b.set(reg::EGR, UG);
    assert_eq!((b.cnt(), b.uif()), (0, UIF));
    assert_eq!(b.at(113).cnt(), 0);
    assert_eq!(b.at(114).cnt(), 1);
}

/// RM0490 rev 6 section 19.4.1: with URS set "only counter overflow generates
/// an UEV", and section 19.4.3 sets UIF on UG only "if URS='0'".
#[test]
fn urs_keeps_ug_from_setting_uif() {
    let mut b = bench();
    b.set(reg::CR1, URS).set(reg::EGR, UG);
    assert_eq!(b.uif(), 0);
    b.set(reg::ARR, 9).at(100).set(reg::CR1, URS | CEN);
    assert_eq!(b.at(110).uif(), UIF, "the overflow still sets it");
}

/// RM0490 rev 6 section 19.4.1: with UDIS set "No UEV is generated, shadow
/// registers keep their value", and "The counter and the prescaler are
/// reinitialized if the UG bit is set."
#[test]
fn udis_stops_update_events() {
    let mut b = bench();
    b.set(reg::ARR, 9).set(reg::PSC, 1).at(100).set(reg::CR1, UDIS | CEN);
    assert_eq!((b.at(110).cnt(), b.uif()), (0, 0));
    assert_eq!(b.at(111).cnt(), 1, "PSC was not loaded");
    b.at(115).set(reg::EGR, UG);
    assert_eq!((b.cnt(), b.uif()), (0, 0));
    assert_eq!(b.at(116).cnt(), 1);
}

/// RM0490 rev 6 section 19.4.2: UIE enables the update interrupt, which is
/// TIM14's global interrupt, 19 (table 56). The flag requests it from the
/// edge after the one that set it.
#[test]
fn uif_requests_the_interrupt() {
    let mut b = bench();
    b.set(reg::DIER, UIE).set(reg::ARR, 9).at(100).set(reg::CR1, CEN);
    assert!(!b.at(110).requested(110));
    assert!(b.at(111).requested(111));
    b.set(reg::SR, 0);
    assert!(!b.requested(112));
}

/// RM0490 rev 6 section 19.3.10: UIFREMAP copies UIF into bit 31 of
/// TIM14_CNT.
#[test]
fn uifremap_copies_uif_into_cnt() {
    let mut b = bench();
    b.set(reg::ARR, 9).at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(110).cnt(), 0);
    b.set(reg::CR1, CEN | UIFREMAP);
    assert_eq!(b.cnt(), UIFCPY);
    assert_eq!(b.at(112).cnt(), UIFCPY | 2);
}

/// RM0490 rev 6 section 19.4.3: CC1IF "is set when the content of the counter
/// TIMx_CNT matches the content of the TIMx_CCR1 register", at the step to
/// CCR1 in figure 181. CC1IE enables its interrupt (section 19.4.2).
#[test]
fn cc1if_rises_when_the_counter_reaches_ccr1() {
    let mut b = bench();
    b.set(reg::DIER, CC1IE).set(reg::ARR, 8).set(reg::CCR1, 4).at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(103).sr(), 0);
    assert_eq!(b.at(104).sr(), CC1IF);
    assert!(!b.requested(104));
    assert!(b.at(105).requested(105));
    b.set(reg::SR, !CC1IF);
    assert_eq!(b.at(113).sr() & CC1IF, CC1IF, "and again the next time round");
}

/// RM0490 rev 6 section 19.4.3: "When the content of TIMx_CCR1 is greater than
/// the content of TIMx_ARR, the CC1IF bit goes high on the counter overflow".
#[test]
fn with_ccr1_above_arr_cc1if_rises_at_the_overflow() {
    let mut b = bench();
    b.set(reg::ARR, 8).set(reg::CCR1, 9).at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(108).sr(), 0);
    assert_eq!(b.at(109).sr(), CC1IF | UIF);
}

/// RM0490 rev 6 section 19.4.4: CC1G with the channel an output sets CC1IF.
#[test]
fn cc1g_sets_cc1if() {
    let mut b = bench();
    b.set(reg::EGR, CC1G);
    assert_eq!(b.sr(), CC1IF);
}

/// RM0490 rev 6 section 19.3.8 and figure 181: in PWM mode 1, OC1REF is high
/// while CNT < CCR1, and the counter runs from 0 to ARR, ARR + 1 steps a
/// period. Switching from frozen to PWM mode sets OC1REF from the comparison
/// (section 19.4.6).
#[test]
fn pwm_mode_1_is_high_while_the_counter_is_below_ccr1() {
    let mut b = bench();
    b.channel(mode::PWM1, 4, 8).at(120);
    let expected = [
        (50, Level::High),
        (104, Level::Low),
        (109, Level::High),
        (113, Level::Low),
        (118, Level::High),
    ];
    assert_eq!(b.history(), expected);
}

/// RM0490 rev 6 section 19.4.6: PWM mode 2 is "inactive as long as
/// TIMx_CNT<TIMx_CCR1 else active".
#[test]
fn pwm_mode_2_is_low_while_the_counter_is_below_ccr1() {
    let mut b = bench();
    b.channel(mode::PWM2, 4, 8).at(115);
    assert_eq!(
        b.history(),
        [(50, Level::Low), (104, Level::High), (109, Level::Low), (113, Level::High)]
    );
}

/// RM0490 rev 6 section 19.3.8: "If the compare value in TIMx_CCRx is greater
/// than the auto-reload value (in TIMx_ARR) then OCxREF is held at '1'. If the
/// compare value is 0 then OCxRef is held at '0'."
#[test]
fn pwm_mode_1_holds_its_level_with_ccr1_above_arr_or_at_0() {
    let mut b = bench();
    b.channel(mode::PWM1, 9, 8).at(130);
    assert_eq!(b.history(), [(50, Level::High)]);
    let mut b = bench();
    b.channel(mode::PWM1, 0, 8).at(130);
    assert_eq!(b.history(), [(50, Level::Low)]);
}

/// RM0490 rev 6 section 19.4.7: CC1P set makes OC1 active low.
#[test]
fn cc1p_inverts_the_pin() {
    let mut b = bench();
    b.at(50).set(reg::CCER, CC1P);
    b.set(reg::ARR, 8).set(reg::CCR1, 4).set(reg::CCMR1, oc1m(mode::PWM1));
    b.set(reg::CCER, CC1E | CC1P).at(100).set(reg::CR1, CEN).at(110);
    assert_eq!(b.history(), [(50, Level::Low), (104, Level::High), (109, Level::Low)]);
}

/// RM0490 rev 6 table 88: with CC1E clear the output is "not driven by the
/// timer: Hi-Z".
#[test]
fn the_pin_is_not_driven_while_cc1e_is_clear() {
    let mut b = bench();
    b.channel(mode::PWM1, 4, 8).at(102).set(reg::CCER, 0).at(110);
    assert_eq!(b.history(), [(50, Level::High), (102, Level::Floating)]);
}

/// RM0490 rev 6 section 19.3.7 and figure 180: in toggle mode OC1REF toggles
/// at each match, and "the update event UEV has no effect on OCxREF".
#[test]
fn toggle_mode_toggles_at_each_match() {
    let mut b = bench();
    b.channel(mode::TOGGLE, 3, 9).at(125);
    assert_eq!(
        b.history(),
        [(50, Level::Low), (103, Level::High), (113, Level::Low), (123, Level::High)]
    );
}

/// RM0490 rev 6 section 19.4.6: OC1M 0001 forces OC1REF high and 0010 low
/// when the counter matches CCR1.
#[test]
fn a_match_sets_or_clears_oc1ref() {
    let mut b = bench();
    b.channel(mode::ACTIVE_ON_MATCH, 3, 9);
    b.at(105).set(reg::CCMR1, oc1m(mode::INACTIVE_ON_MATCH)).at(125);
    assert_eq!(b.history(), [(50, Level::Low), (103, Level::High), (113, Level::Low)]);
}

/// RM0490 rev 6 section 19.3.6: OC1M 0101 forces OC1REF high and 0100 low,
/// "independently of any comparison", while the comparison still sets CC1IF.
#[test]
fn the_forced_modes_set_oc1ref_at_once() {
    let mut b = bench();
    b.at(50).set(reg::CCER, CC1E);
    b.at(60).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE));
    b.at(70).set(reg::CCMR1, oc1m(mode::FORCE_INACTIVE));
    b.set(reg::ARR, 9).set(reg::CCR1, 3).at(100).set(reg::CR1, CEN).at(125);
    assert_eq!(b.history(), [(50, Level::Low), (60, Level::High), (70, Level::Low)]);
    assert_eq!(b.sr() & CC1IF, CC1IF);
}

/// RM0490 rev 6 section 19.4.6: "When the frozen mode is enabled during timer
/// operation, the output keeps the state (active or inactive) it had before
/// entering the frozen state."
#[test]
fn frozen_mode_keeps_the_level() {
    let mut b = bench();
    b.channel(mode::PWM1, 4, 8).at(102).set(reg::CCMR1, oc1m(mode::FROZEN)).at(130);
    assert_eq!(b.history(), [(50, Level::High)]);
}

/// RM0490 rev 6 section 19.4.6: with OC1PE set, CCR1 "is loaded in the active
/// register at each update event", and with it clear "the new value is taken
/// in account immediately".
#[test]
fn ccr1_with_preload_applies_at_the_update_event() {
    let mut b = bench();
    b.channel(mode::PWM1, 4, 9).set(reg::CCMR1, oc1m(mode::PWM1) | OC1PE);
    b.at(102).set(reg::CCR1, 6).at(119);
    assert_eq!(
        b.history(),
        [(50, Level::High), (104, Level::Low), (110, Level::High), (116, Level::Low)]
    );

    let mut b = bench();
    b.channel(mode::PWM1, 4, 9).at(102).set(reg::CCR1, 6).at(119);
    assert_eq!(
        b.history(),
        [(50, Level::High), (106, Level::Low), (110, Level::High), (116, Level::Low)]
    );
}

/// Stopping the counter keeps the count and where the prescaler was, so that
/// it carries on from there. Only UG clears the prescaler (RM0490 rev 6
/// section 19.4.4).
#[test]
fn stopping_keeps_the_count_and_the_prescaler() {
    let mut b = bench();
    b.set(reg::PSC, 3).set(reg::EGR, UG).at(100).set(reg::CR1, CEN);
    b.at(110).set(reg::CR1, 0);
    assert_eq!(b.cnt(), 2, "steps at 104 and 108, and two CK_PSC cycles since");
    b.at(200).set(reg::CR1, CEN);
    assert_eq!(b.at(201).cnt(), 2);
    assert_eq!(b.at(202).cnt(), 3);
    assert_eq!(b.at(206).cnt(), 4);
}

/// RM0490 rev 6 section 6.2.11: the timer clock is twice PCLK when the APB
/// prescaler divides, so with HCLK / 4 a CK_PSC cycle lasts two HCLK cycles,
/// and with HCLK / 2 one.
#[test]
fn with_the_apb_prescaler_dividing_the_timer_clock_is_twice_pclk() {
    for (ppre, cycles) in [(0b100, 1), (0b101, 2), (0b111, 8)] {
        let mut b = bench();
        b.mcu.write(RCC_CFGR, Size::Word, ppre << 12).unwrap();
        b.at(100).set(reg::CR1, CEN);
        assert_eq!(b.at(100 + cycles - 1).cnt(), 0, "PPRE {ppre:#b}");
        assert_eq!(b.at(100 + 5 * cycles).cnt(), 5, "PPRE {ppre:#b}");
    }
}

/// While the counter runs, the APB prescaler and TIM14's clock stay: the
/// model works out its timing from them when CEN is set.
#[test]
fn the_clock_stays_while_the_counter_runs() {
    let mut b = bench();
    b.set(reg::CR1, CEN);
    let refused_by_rcc = |what| {
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "RCC".into(),
            fault: PeripheralFault::Unmodelled { what },
        }))
    };
    assert_eq!(
        b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12),
        refused_by_rcc("changing the APB prescaler while a peripheral counts PCLK cycles")
    );
    assert_eq!(
        b.mcu.write(RCC_APBENR2, Size::Word, 0),
        refused_by_rcc("stopping the clock of a peripheral that is running")
    );
    b.set(reg::CR1, 0);
    assert_eq!(b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12), Ok(()));
    assert_eq!(b.mcu.write(RCC_APBENR2, Size::Word, 0), Ok(()));
    assert_eq!(b.write(reg::CR1, CEN), refused("a timer with its clock disabled in RCC"));
}

/// RM0490 rev 6 section 19.4: "Read accesses can be done by bytes (8 bits),
/// half-words (16 bits) or words (32 bits)", and writes by halfwords or words.
/// Section 2.1: the APB bridge copies a halfword into both halves of the word.
#[test]
fn registers_read_by_byte_and_written_by_halfword() {
    let mut b = bench();
    assert_eq!(b.mcu.read(TIM14 + reg::ARR + 1, Size::Byte), Ok(0xFF));
    assert_eq!(b.mcu.read(TIM14 + reg::ARR + 2, Size::Half), Ok(0));
    b.set(reg::PSC, 7);
    b.mcu.write(TIM14 + reg::PSC + 2, Size::Half, 0).unwrap();
    assert_eq!(b.read(reg::PSC), 0, "the copy in the low half");
    let half = "a halfword write to a 32-bit timer register, which the APB bridge copies into \
                both halves";
    assert_eq!(b.mcu.write(TIM14 + reg::CCMR1, Size::Half, oc1m(mode::PWM1)), refused(half));
    assert_eq!(
        b.mcu.write(TIM14 + reg::PSC, Size::Byte, 1),
        refused("a byte access to a timer register")
    );
}

/// RM0490 rev 6 section 19.3.5: the counter is latched "after a transition
/// detected by the corresponding ICx signal". Section 19.4.7: CC1NP and CC1P 00
/// select rising edges, 01 falling ones and 11 both. Section 19.4.3: CC1IF is
/// "cleared by software or by reading the TIMx_CCR1 register", and CC1OF is set
/// if the next capture comes before.
#[test]
fn the_channel_captures_its_pin() {
    for (polarity, captures) in
        [(0, [(150, 50)].as_slice()), (CC1P, &[(170, 70)]), (CC1P | CC1NP, &[(150, 50), (170, 70)])]
    {
        let mut b = bench();
        let outside = b.mcu.sim.add_component("outside", None);
        b.mcu.sim.set_rails(outside, b.mcu.rails);
        let ch1 = b.ch1;
        let driver = b.mcu.nets_mut().add_driver(ch1, outside, Electrical::PLACEHOLDER);
        b.mcu.drive(driver, Drive::Low);
        for (cycle, drive) in [(150, Drive::High), (170, Drive::Low)] {
            let time = b.mcu.time_of_cycle(cycle);
            b.mcu.schedule_drive(driver, drive, time);
        }
        b.at(50).set(reg::CCMR1, 0b01).set(reg::CCER, CC1E | polarity);
        b.set(reg::DIER, CC1IE).at(100).set(reg::CR1, CEN);
        for &(cycle, count) in captures {
            assert_eq!(b.at(cycle - 1).sr() & CC1IF, 0);
            assert_eq!(b.at(cycle).sr() & (CC1IF | ccof(1)), CC1IF);
            assert!(b.at(cycle + 2).requested(cycle + 2));
            assert_eq!(b.read(reg::CCR1), count);
            assert_eq!(b.sr() & CC1IF, 0);
        }
        assert_eq!(b.at(300).sr() & CC1IF, 0);
    }
}

/// RM0490 rev 6 section 19.4.12: TI1SEL selects the RTC's clock (0001), HSE/32
/// (0010), MCO (0011) or MCO2 (0100), and the others are reserved. The clocks
/// have no model.
#[test]
fn tisel_names_the_clocks() {
    let mut b = bench();
    b.set(reg::TISEL, 0);
    for (value, what) in [
        (0b0001, "the RTC's clock as TIM14's TI1 input (TIM14_TISEL TI1SEL)"),
        (0b0010, "HSE/32 as TIM14's TI1 input (TIM14_TISEL TI1SEL)"),
        (0b0011, "MCO as TIM14's TI1 input (TIM14_TISEL TI1SEL)"),
        (0b0100, "MCO2 as TIM14's TI1 input (TIM14_TISEL TI1SEL)"),
        (0b0101, "a reserved TIMx_TISEL value"),
    ] {
        assert_eq!(b.write(reg::TISEL, value), refused(what), "{value}");
    }
}

#[test]
fn unmodelled_settings_and_misuse_are_faults() {
    let mut b = bench();
    assert_eq!(b.write(reg::CR1, CKD), refused("the reserved TIMx_CR1 CKD value 11"));
    assert_eq!(b.write(reg::CR1, 1 << 4), refused("a reserved bit of TIMx_CR1"));
    assert_eq!(b.write(reg::DIER, 1 << 2), refused("a reserved bit of TIMx_DIER"));
    assert_eq!(b.write(reg::CCMR1, 0b10), refused("a reserved TIMx_CCMR1 CC1S value"));
    assert_eq!(b.write(reg::CCMR1, oc1m(0b1000)), refused("a reserved TIMx_CCMRx OCxM value"));
    assert_eq!(b.read(reg::CCMR1), 0, "a refused mode is not taken");
    assert_eq!(
        b.write(reg::CCER, CC1NP),
        refused("TIMx_CCER CCxNP, which only input capture uses")
    );
    assert_eq!(
        b.write(reg::ARR, 0),
        refused("a timer auto-reload value of 0, which blocks the counter")
    );
    b.set(reg::ARR, 9);
    assert_eq!(b.write(reg::CNT, 10), refused("TIMx_CNT set above TIMx_ARR"));
    b.set(reg::CNT, 5);
    assert_eq!(b.write(reg::ARR, 4), refused("TIMx_ARR set below TIMx_CNT without preload"));
}

/// Firmware sets up PWM at 1 kHz with a duty cycle of 25 % on PA7, and an
/// update interrupt whose handler toggles PA5 and clears UIF.
const PWM_AND_UPDATE_INTERRUPT: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .fill 33, 4, 0
        .word tim14 @ IRQ 19
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x40021040 @ RCC_APBENR2: TIM14
        ldr r1, =0x8000
        str r1, [r0]
        ldr r0, =0x50000020 @ GPIOA_AFRL: PA7 AF4
        ldr r1, =0x40000000
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA5 an output, PA7 AF
        ldr r1, =0xEBFFB7FF
        str r1, [r0]
        ldr r0, =0x40002000 @ TIM14
        movs r1, #11 @ PSC: 12 MHz / 12
        str r1, [r0, #0x28]
        ldr r1, =999 @ ARR: 1000 steps
        str r1, [r0, #0x2C]
        movs r1, #250 @ CCR1
        str r1, [r0, #0x34]
        movs r1, #0x68 @ CCMR1: PWM mode 1, OC1PE
        str r1, [r0, #0x18]
        movs r1, #1 @ CCER: CC1E
        str r1, [r0, #0x20]
        movs r1, #1 @ EGR: UG
        str r1, [r0, #0x14]
        movs r1, #0 @ SR
        str r1, [r0, #0x10]
        movs r1, #1 @ DIER: UIE
        str r1, [r0, #0x0C]
        ldr r2, =0xE000E100 @ NVIC_ISER
        ldr r1, =0x80000
        str r1, [r2]
        movs r1, #0x81 @ CR1: ARPE, CEN
        str r1, [r0]
    spin:
        wfi
        b spin
        .thumb_func
    tim14:
        ldr r0, =0x40002010 @ TIM14_SR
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

/// Firmware's PWM on PA7 has the period and duty cycle it set up, and its
/// update interrupt toggles PA5 once a period, a fixed time after the
/// overflow, which is the rising edge on PA7.
///
/// RM0490 rev 6 section 19.4.9 for the prescaler, 19.3.8 for PWM mode 1, and
/// table 56 for the interrupt.
#[test]
fn firmware_drives_pwm_and_takes_the_update_interrupt() {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(PWM_AND_UPDATE_INTERRUPT, EM_ARM).unwrap()).unwrap();
    let (pa5, pa7) = (mcu.pin("PA5").unwrap(), mcu.pin("PA7").unwrap());
    assert!(mcu.run_until(Time::from_ms(5)).is_ok());
    let clock = mcu.chip.clock();
    let changes = |mcu: &Standalone, net: NetId| -> Vec<(u64, Level)> {
        mcu.nets()
            .history(net)
            .iter()
            .skip(1)
            .map(|&(time, level)| (clock.edge_at_or_after(time), level))
            .collect()
    };
    let (pa7, pa5) = (changes(&mcu, pa7), changes(&mcu, pa5));
    // The first change is PWM mode 1 taking over, before the counter runs.
    let start = pa7[1].0 - 3000;
    for (index, &(cycle, level)) in pa7[1..].iter().enumerate() {
        let period = index as u64 / 2;
        let (offset, expected) =
            if index % 2 == 0 { (3000, Level::Low) } else { (12_000, Level::High) };
        assert_eq!((cycle, level), (start + 12_000 * period + offset, expected), "{index}");
    }
    assert!(pa7.len() > 8, "{pa7:?}");
    let rises: Vec<u64> = pa7[1..]
        .iter()
        .filter(|(_, level)| *level == Level::High)
        .map(|&(cycle, _)| cycle)
        .collect();
    let latency = pa5[1].0 - rises[0];
    assert!(latency < 50, "{latency}");
    for (rise, toggle) in rises.iter().zip(&pa5[1..]) {
        assert_eq!(toggle.0 - rise, latency);
    }
}
