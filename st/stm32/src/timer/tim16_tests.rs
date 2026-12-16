//! TIM16 and TIM17 tests, on a whole STM32C031 whose core sleeps while the
//! test reads and writes registers at chosen cycles, as a debugger would.
//!
//! HCLK is 12 MHz and the APB prescaler 1, so a CK_PSC cycle is an HCLK cycle.
//! TIM16's CH1 is on PA6 and TIM17's on PA7 (AF5), and their CH1N on PA2 (AF2)
//! and PA4 (AF5). Expected cycle numbers are
//! worked out by hand from the timing model in `timer.rs`: a counter enabled
//! at cycle 100 with PSC = 0 steps at 101, 102 and so on. What TIM16 shares
//! with TIM14 and TIM3 is tested in `tim14_tests.rs` and `tim3_tests.rs`.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::device;

const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;
/// RM0490 rev 6 table 56.
const IRQ_TIM16: u32 = 21;

/// TIM16 refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(Fault::UnmodelledIn { peripheral: "TIM16".into(), what })
}

struct Bench {
    mcu: Standalone,
    base: u32,
    /// The channel's pin.
    pin: NetId,
    /// The pin of the channel's complementary output.
    complement: NetId,
    /// A driver on the pin from outside, undriven until a test drives it.
    driver: DriverId,
}

/// A C031 sleeping in a WFI loop, with GPIOA and TIM16 clocked, its CH1 on
/// PA6 and its CH1N on PA2.
fn bench() -> Bench {
    bench_of(TIM16)
}

/// The bench with TIM16, or TIM17 with its CH1 on PA7 and its CH1N on PA4.
fn bench_of(base: u32) -> Bench {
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
    let (gate, pin, complement, af_n) = if base == TIM16 { (17, 6, 2, 2) } else { (18, 7, 4, 5) };
    w(&mut mcu, 0x4002_1034, 1); // IOPENR: GPIOA
    w(&mut mcu, 0x4002_1040, 1 << gate); // APBENR2: TIM16 or TIM17
    w(&mut mcu, 0x5000_0020, 5 << (4 * pin) | af_n << (4 * complement)); // GPIOA_AFRL
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    let mask = 0b11 << (2 * pin) | 0b11 << (2 * complement);
    w(&mut mcu, 0x5000_0000, moder & !mask | 0b10 << (2 * pin) | 0b10 << (2 * complement));
    let pin = mcu.pin(&format!("PA{pin}")).unwrap();
    let complement = mcu.pin(&format!("PA{complement}")).unwrap();
    let driver = mcu.nets_mut().add_driver(pin);
    Bench { mcu, base, pin, complement, driver }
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
        self.mcu.write(self.base + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn try_read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(self.base + offset, Size::Word)
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.try_read(offset).unwrap()
    }

    /// UIF alone. A channel with CCR1 = 0 matches whenever CNT is 0.
    fn uif(&mut self) -> u32 {
        self.read(reg::SR) & UIF
    }

    /// Whether TIM16's interrupt is requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle) >> IRQ_TIM16 & 1 != 0
    }

    /// The level on the channel's pin.
    fn level(&self) -> Level {
        self.mcu.nets().level(self.pin)
    }

    /// The levels on the channel's pin and its complementary output's pin.
    fn levels(&self) -> (Level, Level) {
        (self.level(), self.mcu.nets().level(self.complement))
    }

    /// The changes on the channel's pin after reset, in cycles.
    fn history(&self) -> Vec<(u64, Level)> {
        history(&self.mcu, self.pin)
    }

    /// The changes on the complementary output's pin after reset, in cycles.
    fn history_n(&self) -> Vec<(u64, Level)> {
        history(&self.mcu, self.complement)
    }

    /// Drive the pin from outside at the edge of `cycle`.
    fn drive(&mut self, drive: Drive, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.schedule_drive(self.driver, drive, time);
        self
    }

    /// ARR = 9 and the repetition count `rcr`, loaded by UG, with UIF
    /// cleared after it.
    fn counting(&mut self, rcr: u32) -> &mut Self {
        self.set(reg::ARR, 9).set(reg::RCR, rcr).set(reg::EGR, UG).set(reg::SR, 0)
    }

    /// The channel in PWM mode 1 with CCR1 = `ccr` and preload, enabled
    /// with CC1E and `bdtr` at cycle 50.
    fn pwm(&mut self, ccr: u32, bdtr: u32) -> &mut Self {
        self.at(50).set(reg::CCR1, ccr).set(reg::CCMR1, oc1m(mode::PWM1) | OC1PE);
        self.set(reg::CCER, CC1E).set(reg::BDTR, bdtr)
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

// ---- the repetition counter ----

/// RM0490 rev 6 section 20.4.3: the update event "is actually generated only
/// when the repetition counter has reached zero", and section 20.6.12: "(REP+1)
/// corresponds to the number of PWM periods".
#[test]
fn the_repetition_counter_makes_an_update_event_every_rep_plus_one_overflows() {
    let mut b = bench();
    b.counting(2).at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(110).uif(), 0, "the first overflow");
    assert_eq!(b.at(129).uif(), 0);
    assert_eq!(b.at(130).uif(), UIF, "the third");
    b.set(reg::SR, 0);
    assert_eq!(b.at(159).uif(), 0);
    assert_eq!(b.at(160).uif(), UIF, "three more");
}

/// RM0490 rev 6 section 20.6.12: "any write to the TIMx_RCR register is not
/// taken in account until the next repetition update event".
#[test]
fn a_new_repetition_count_applies_after_the_next_update_event() {
    let mut b = bench();
    b.counting(0).at(100).set(reg::CR1, CEN).at(105).set(reg::RCR, 1);
    assert_eq!(b.at(110).uif(), UIF, "the old count, 0");
    b.set(reg::SR, 0);
    assert_eq!(b.at(120).uif(), 0);
    assert_eq!(b.at(130).uif(), UIF);
    assert_eq!(b.read(reg::RCR), 1);
}

/// RM0490 rev 6 section 20.4.3: an update event by UG "occurs immediately
/// whatever the value of the repetition counter is and the repetition counter
/// is reloaded with the content of the TIMx_RCR register."
#[test]
fn ug_makes_an_update_event_at_once_and_reloads_the_repetition_counter() {
    let mut b = bench();
    b.counting(3).at(100).set(reg::CR1, CEN);
    b.at(115).set(reg::EGR, UG);
    assert_eq!((b.read(reg::CNT), b.uif()), (0, UIF), "one overflow in, at 110");
    b.set(reg::SR, 0);
    assert_eq!(b.at(154).uif(), 0, "overflows at 125, 135 and 145");
    assert_eq!(b.at(155).uif(), UIF);
}

/// RM0490 rev 6 section 20.4.3: the preload registers, "TIMx_CCRx
/// capture/compare registers in compare mode" too, are transferred "every N
/// counter overflows".
#[test]
fn a_preloaded_ccr1_applies_at_the_repetition_update_event() {
    let mut b = bench();
    b.counting(1).pwm(5, MOE).at(100).set(reg::CR1, CEN).at(103).set(reg::CCR1, 2);
    b.at(135);
    assert_eq!(
        b.history(),
        [
            (50, Level::High),
            (105, Level::Low),
            (110, Level::High),
            (115, Level::Low),
            (120, Level::High),
            (122, Level::Low),
            (130, Level::High),
            (132, Level::Low),
        ]
    );
}

// ---- the outputs ----

/// RM0490 rev 6 table 94: with MOE and OSSI clear, the output is "not driven
/// by the timer: Hi-Z", and with MOE set it is OCxREF inverted by CCxP. MOE is
/// clear after reset (section 20.4.13).
#[test]
fn the_channel_drives_its_pin_only_with_moe_set() {
    let mut b = bench();
    b.pwm(5, 0).at(100).set(reg::CR1, CEN).at(103).set(reg::BDTR, MOE).at(112);
    assert_eq!(b.history(), [(103, Level::High), (105, Level::Low)]);
}

/// RM0490 rev 6 table 94: with MOE and OSSR set and only one of CCxE and
/// CCxNE set, the other output is "Off-State (output enabled with inactive
/// state)", OCx=CCxP or OCxN=CCxNP, and with OSSR clear "Output Disabled".
/// With both clear, both are "Output Disabled" whatever OSSR is.
#[test]
fn ossr_holds_the_disabled_output_of_a_pair_at_its_inactive_level() {
    let mut b = bench();
    b.at(50).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE)).set(reg::BDTR, MOE | OSSR);
    b.set(reg::CCER, CC1P | CC1NE);
    assert_eq!(b.levels(), (Level::High, Level::High), "OC1 at CC1P, OC1N at OC1REF");
    b.set(reg::CCER, CC1E | CC1NP);
    assert_eq!(b.levels(), (Level::High, Level::High), "OC1 at OC1REF, OC1N at CC1NP");
    b.set(reg::CCER, CC1P | CC1NP);
    assert_eq!(b.levels(), (Level::Floating, Level::Floating), "both disabled");
    b.set(reg::BDTR, MOE).set(reg::CCER, CC1P | CC1NE);
    assert_eq!(b.levels(), (Level::Floating, Level::High));
    b.set(reg::CCER, CC1E | CC1NP);
    assert_eq!(b.levels(), (Level::High, Level::Floating));
}

/// RM0490 rev 6 section 20.4.12: "When only OCxN is enabled (CCxE=0,
/// CCxNE=1), it is not complemented and becomes active as soon as OCxREF is
/// high. For example, if CCxNP=0 then OCxN=OCxRef." It is not delayed by the
/// dead-time either, which needs "both CCxE and CCxNE bits" set.
#[test]
fn ch1n_alone_is_oc1ref_not_complemented() {
    let mut b = bench();
    b.at(50).set(reg::BDTR, MOE | 100).set(reg::CCER, CC1NE);
    assert_eq!(b.levels(), (Level::Floating, Level::Low));
    b.set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE));
    assert_eq!(b.levels(), (Level::Floating, Level::High));
    b.set(reg::CCER, CC1NE | CC1NP);
    assert_eq!(b.levels(), (Level::Floating, Level::Low), "inverted by CC1NP");
}

// ---- dead-time ----

/// RM0490 rev 6 section 20.4.12: with both outputs enabled, "The OCx output
/// signal is the same as the reference signal except for the rising edge,
/// which is delayed relative to the reference rising edge", and "The OCxN
/// output signal is the opposite of the reference signal except for the
/// rising edge, which is delayed relative to the reference falling edge"
/// (figure 207). DTG = 3 is three tDTS, here three HCLK cycles (section
/// 20.6.14).
#[test]
fn the_dead_time_delays_the_rising_edge_of_each_output() {
    let mut b = bench();
    b.counting(0).at(50).set(reg::CCR1, 5).set(reg::CCMR1, oc1m(mode::PWM1) | OC1PE);
    b.set(reg::BDTR, MOE | 3).set(reg::CCER, CC1E | CC1NE);
    b.at(100).set(reg::CR1, CEN).at(124);
    let expected = [(50, Level::Low), (53, Level::High), (105, Level::Low), (113, Level::High)];
    assert_eq!(b.history()[..4], expected, "OC1REF rises at 50, 110 and 120");
    assert_eq!(b.history()[4..], [(115, Level::Low), (123, Level::High)]);
    assert_eq!(
        b.history_n(),
        [
            (50, Level::Low),
            (108, Level::High),
            (110, Level::Low),
            (118, Level::High),
            (120, Level::Low)
        ],
        "OC1REF falls at 105 and 115"
    );
}

/// RM0490 rev 6 section 20.4.12: "If the delay is greater than the width of
/// the active output (OCx or OCxN) then the corresponding pulse is not
/// generated" (figures 208 and 209).
#[test]
fn a_pulse_shorter_than_the_dead_time_is_lost() {
    let mut b = bench();
    b.counting(0).at(50).set(reg::CCR1, 3).set(reg::CCMR1, oc1m(mode::PWM1) | OC1PE);
    b.set(reg::BDTR, MOE | 5).set(reg::CCER, CC1E | CC1NE);
    b.at(100).set(reg::CR1, CEN).at(135);
    assert_eq!(
        b.history(),
        [(50, Level::Low), (55, Level::High), (103, Level::Low)],
        "OC1REF is high for 3 cycles of every 10"
    );
    assert_eq!(
        b.history_n(),
        [
            (50, Level::Low),
            (108, Level::High),
            (110, Level::Low),
            (118, Level::High),
            (120, Level::Low),
            (128, Level::High),
            (130, Level::Low)
        ]
    );
}

/// RM0490 rev 6 section 20.6.14: "DTG[7:5] = 0xx => DT = DTG[7:0] x tDTG
/// with tDTG = tDTS", "10x => DT = (64 + DTG[5:0]) x tDTG with tDTG = 2 x
/// tDTS", "110 => DT = (32 + DTG[4:0]) x tDTG with tDTG = 8 x tDTS" and "111
/// => DT = (32 + DTG[4:0]) x tDTG with tDTG = 16 x tDTS". Section 20.6.1: CKD
/// makes tDTS one, two or four timer clock cycles. Section 6.2.11: the timer
/// clock is twice PCLK when the APB prescaler divides, so with HCLK / 4 a
/// timer clock cycle lasts two HCLK cycles.
#[test]
fn the_dead_time_follows_dtg_ckd_and_the_timer_clock() {
    let cases = [
        // (DTG, CKD, PPRE, the dead-time in HCLK cycles)
        (0x7F, 0b00, 0b000, 127),
        (0xA5, 0b00, 0b000, 202),
        (0xC3, 0b00, 0b000, 280),
        (0xE1, 0b00, 0b000, 528),
        (0x0A, 0b01, 0b000, 20),
        (0x0A, 0b10, 0b000, 40),
        (0x0A, 0b00, 0b101, 20),
        (0x0A, 0b10, 0b101, 80),
    ];
    for (dtg, ckd, ppre, cycles) in cases {
        let mut b = bench();
        b.mcu.write(0x4002_1008, Size::Word, ppre << 12).unwrap(); // RCC_CFGR
        b.at(50).set(reg::CR1, ckd << 8).set(reg::BDTR, MOE | dtg);
        b.set(reg::CCER, CC1E | CC1NE).at(1000).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE));
        let case = format!("DTG {dtg:#x} CKD {ckd:#b} PPRE {ppre:#b}");
        assert_eq!(b.levels(), (Level::Low, Level::Low), "{case}");
        assert_eq!(b.at(1000 + cycles - 1).level(), Level::Low, "{case}");
        assert_eq!(b.at(1000 + cycles).level(), Level::High, "{case}");
        b.set(reg::CCMR1, oc1m(mode::FORCE_INACTIVE));
        assert_eq!(b.levels(), (Level::Low, Level::Low), "{case}");
        assert_eq!(b.at(1000 + 2 * cycles - 1).levels().1, Level::Low, "{case}");
        assert_eq!(b.at(1000 + 2 * cycles).levels().1, Level::High, "{case}");
    }
}

/// RM0490 rev 6 table 94: with MOE clear and OSSI set, both outputs are at
/// their idle levels OISx and OISxN while either of CCxE and CCxNE is set,
/// and with OSSI clear "Output disabled". With MOE set they follow OCxREF.
#[test]
fn ossi_holds_both_outputs_at_their_idle_levels_while_moe_is_clear() {
    let mut b = bench();
    b.at(50).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE)).set(reg::CR2, OIS1);
    b.set(reg::CCER, CC1E | CC1P).set(reg::BDTR, OSSI);
    assert_eq!(b.levels(), (Level::High, Level::Low), "OIS1 and OIS1N");
    b.set(reg::BDTR, OSSI | MOE);
    assert_eq!(b.level(), Level::Low, "OC1REF, active, inverted by CC1P");
    b.set(reg::CR2, OIS1 | OIS1N).set(reg::CCER, CC1NE | CC1NP | CC1P).set(reg::BDTR, OSSI);
    assert_eq!(b.levels(), (Level::High, Level::High), "CC1NE alone");
    b.set(reg::BDTR, 0);
    assert_eq!(b.levels(), (Level::Floating, Level::Floating));
}

/// RM0490 rev 6 section 20.6.5: BG makes a break event: "MOE bit is cleared
/// and BIF flag is set. Related interrupt or DMA transfer can occur if
/// enabled." BIE enables the interrupt (section 20.6.3).
#[test]
fn bg_clears_moe_and_sets_bif() {
    let mut b = bench();
    b.pwm(5, MOE).set(reg::DIER, BIE).at(100).set(reg::CR1, CEN).at(103).set(reg::EGR, BG);
    assert_eq!((b.read(reg::BDTR), b.read(reg::SR) & BIF), (0, BIF));
    assert!(!b.requested(103));
    assert!(b.requested(104));
    b.at(112);
    assert_eq!(b.history(), [(50, Level::High), (103, Level::Floating)]);
    assert_eq!(b.history_n(), [], "CC1NE is clear");
    b.set(reg::SR, !BIF);
    assert!(!b.requested(113), "the break input, not modelled, is not active");
}

/// RM0490 rev 6 section 20.6.14: with AOE set, "MOE can be set by software or
/// automatically at the next update event".
#[test]
fn aoe_sets_moe_at_the_next_update_event() {
    let mut b = bench();
    b.counting(0).pwm(5, AOE).at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(109).read(reg::BDTR), AOE);
    assert_eq!(b.at(110).read(reg::BDTR), AOE | MOE);
    b.at(116);
    assert_eq!(b.history(), [(110, Level::High), (115, Level::Low)]);
}

/// RM0490 rev 6 section 20.4.13: "When the BKE and BKP bits are written, a
/// delay of 1 APB clock cycle is applied before the writing is effective", and
/// "if MOE is set to 1 whereas it was low, a delay must be inserted (dummy
/// instruction) before reading it correctly." The model refuses a read in
/// that APB clock cycle.
#[test]
fn reading_bdtr_right_after_setting_moe_or_changing_bkp_is_refused() {
    let mut b = bench();
    let refusal = "reading TIMx_BDTR before a write that sets MOE or changes BKP shows";
    b.at(50).set(reg::BDTR, MOE);
    assert_eq!(b.at(51).try_read(reg::BDTR), refused(refusal));
    assert_eq!(b.at(52).try_read(reg::BDTR), Ok(MOE));
    b.at(60).set(reg::BDTR, MOE | BKP);
    assert_eq!(b.at(61).try_read(reg::BDTR), refused(refusal));
    assert_eq!(b.at(62).try_read(reg::BDTR), Ok(MOE | BKP));
    b.at(70).set(reg::BDTR, MOE | BKP | OSSR | 0x40);
    assert_eq!(b.try_read(reg::BDTR), Ok(MOE | BKP | OSSR | 0x40), "OSSR and DTG at once");
}

// ---- input capture ----

/// RM0490 rev 6 section 20.4.6: on the active edge "The TIMx_CCR1 register
/// gets the value of the counter", and section 20.6.14: MOE "is acting only on
/// the channels which are configured in output".
#[test]
fn the_channel_captures_its_pin_without_moe() {
    let mut b = bench();
    b.drive(Drive::Low, 40).at(50).set(reg::CCMR1, 0b01).set(reg::CCER, CC1E);
    b.at(100).set(reg::CR1, CEN).drive(Drive::High, 150);
    assert_eq!(b.at(149).read(reg::SR) & CC1IF, 0);
    assert_eq!(b.at(150).read(reg::SR) & CC1IF, CC1IF);
    assert_eq!(b.read(reg::CCR1), 50);
}

// ---- TIM17 and the registers ----

/// RM0490 rev 6 chapter 20 describes TIM16 and TIM17 as one: TIM17 drives its
/// own CH1, here on PA7 (DS13867 rev 4 table 13).
#[test]
fn tim17_is_the_same_timer_on_its_own_pins() {
    let mut b = bench_of(TIM17);
    b.counting(1).pwm(5, MOE).at(100).set(reg::CR1, CEN).at(121);
    assert_eq!(
        b.history(),
        [
            (50, Level::High),
            (105, Level::Low),
            (110, Level::High),
            (115, Level::Low),
            (120, Level::High)
        ]
    );
    assert_eq!(b.read(reg::SR) & UIF, UIF, "the update event at 120");
    b.set(reg::CCER, CC1E | CC1NE);
    assert_eq!(b.levels(), (Level::High, Level::Low), "CH1N on PA4, and the dead-time is 0");
    assert_eq!(b.at(125).levels(), (Level::Low, Level::High));
}

/// RM0490 rev 6 section 20.6: "The peripheral registers can be accessed by
/// half-words (16-bit) or words (32-bit)."
#[test]
fn registers_are_accessed_by_halfword_or_word() {
    let mut b = bench();
    b.mcu.write(TIM16 + reg::BDTR + 2, Size::Half, 0).unwrap();
    b.mcu.write(TIM16 + reg::BDTR, Size::Half, OSSR).unwrap();
    assert_eq!(b.read(reg::BDTR), OSSR);
    let refusal = "a byte access to a timer register";
    assert_eq!(b.mcu.read(TIM16 + reg::RCR, Size::Byte), refused(refusal));
    assert_eq!(b.mcu.write(TIM16 + reg::RCR, Size::Byte, 1), refused(refusal));
}

/// RM0490 rev 6 sections 20.6.17 and 20.6.19: TIMx_AF1 resets to 0x0000_0001,
/// BKINE set.
#[test]
fn af1_resets_with_bkine_set() {
    let mut b = bench();
    assert_eq!(b.read(reg::AF1), BKINE);
    b.set(reg::AF1, BKINP);
    assert_eq!(b.read(reg::AF1), BKINP);
}

#[test]
fn unmodelled_settings_and_misuse_are_faults() {
    let mut b = bench();
    b.set(reg::CCMR1, 0b01);
    assert_eq!(b.write(reg::CCER, CC1NE), refused("TIMx_CCER CCxNE on a channel that captures"));
    b.set(reg::CCMR1, 0);
    assert_eq!(b.write(reg::BDTR, BKE), refused("the timer break input (BKE, BKF, BKDSRM, BKBID)"));
    assert_eq!(
        b.write(reg::BDTR, 0b0001 << 16),
        refused("the timer break input (BKE, BKF, BKDSRM, BKBID)")
    );
    assert_eq!(b.write(reg::BDTR, 1 << 8), refused("timer register locking (LOCK)"));
    assert_eq!(b.write(reg::BDTR, 1 << 20), refused("a reserved bit of TIMx_BDTR"));
    assert_eq!(b.write(reg::EGR, COMG), refused("the timer commutation event (COMG)"));
    assert_eq!(b.write(reg::EGR, TG), refused("a reserved bit of TIMx_EGR"));
    assert_eq!(b.write(reg::CR2, CCPC), refused("timer preloaded capture/compare control (CCPC)"));
    assert_eq!(b.write(reg::CR2, 1 << 4), refused("a reserved bit of TIMx_CR2"));
    assert_eq!(b.write(reg::DIER, UDE), refused("timer DMA requests"));
    assert_eq!(b.write(reg::DIER, ccde(1)), refused("timer DMA requests"));
    assert_eq!(b.write(reg::DIER, TIE), refused("a reserved bit of TIMx_DIER"));
    assert_eq!(b.write(reg::DCR, 1), refused("timer DMA bursts (TIMx_DCR)"));
    assert_eq!(b.write(reg::RCR, 0x100), refused("a reserved bit of TIMx_RCR"));
    assert_eq!(b.write(reg::AF1, 1 << 1), refused("a reserved bit of TIMx_AF1"));
    assert_eq!(b.write(reg::TISEL, 0b0001), refused("timer inputs other than the pin (TISEL)"));
    assert_eq!(b.write(reg::CR1, DIR), refused("a reserved bit of TIMx_CR1"));
    assert_eq!(b.write(reg::CCMR1, 0b10), refused("a reserved TIMx_CCMR1 CC1S value"));
    assert_eq!(b.write(reg::CCMR1, oc1m(0b1000)), refused("a reserved TIMx_CCMRx OCxM value"));
    assert_eq!(b.write(reg::CCMR1, OC1CE), refused("a reserved bit of TIMx_CCMRx"));

    // Table 94: with MOE clear, the outputs go to CCxP and CCxNP and then,
    // after a dead-time, to OISx and OISxN.
    let idle = "a timer output idle level (OISx, OISxN) other than the inactive level";
    b.set(reg::CCER, CC1E).set(reg::BDTR, OSSI);
    assert_eq!(b.write(reg::CR2, OIS1), refused(idle));
    assert_eq!(b.write(reg::CR2, OIS1N), refused(idle));
    b.set(reg::CCER, CC1NE).set(reg::CR2, 0);
    assert_eq!(b.write(reg::CR2, OIS1N), refused(idle), "CC1NE alone");
    assert_eq!(b.write(reg::CCER, CC1NE | CC1P), refused(idle), "OIS1 follows CC1NE too");
    b.set(reg::BDTR, OSSI | MOE).set(reg::CCER, CC1E | CC1P);
    assert_eq!(b.write(reg::EGR, BG), refused(idle));
    assert_eq!(b.write(reg::BDTR, OSSI), refused(idle));
}

/// Firmware sets up PWM at 60 kHz on TIM16's CH1 (PA6) with a duty cycle of
/// 25 %, the main output enabled and a break polarity set as code generators
/// do, and an update interrupt every third period, whose handler toggles PA5
/// and clears UIF.
const PWM_WITH_REPETITIONS: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .fill 35, 4, 0
        .word tim16 @ IRQ 21
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x40021040 @ RCC_APBENR2: TIM16
        ldr r1, =0x20000
        str r1, [r0]
        ldr r0, =0x50000020 @ GPIOA_AFRL: PA6 AF5
        ldr r1, =0x05000000
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA5 output, PA6 AF
        ldr r1, =0xEBFFE7FF
        str r1, [r0]
        ldr r0, =0x40014400 @ TIM16
        movs r1, #199 @ ARR
        str r1, [r0, #0x2C]
        movs r1, #50 @ CCR1
        str r1, [r0, #0x34]
        movs r1, #2 @ RCR: an update event every third overflow
        str r1, [r0, #0x30]
        movs r1, #0x68 @ CCMR1: PWM mode 1, OC1PE
        str r1, [r0, #0x18]
        movs r1, #1 @ CCER: CC1E
        str r1, [r0, #0x20]
        ldr r1, =0xA000 @ BDTR: MOE, BKP
        str r1, [r0, #0x44]
        movs r1, #1 @ EGR: UG
        str r1, [r0, #0x14]
        movs r1, #0 @ SR
        str r1, [r0, #0x10]
        movs r1, #1 @ DIER: UIE
        str r1, [r0, #0x0C]
        ldr r2, =0xE000E100 @ NVIC_ISER
        ldr r1, =0x200000
        str r1, [r2]
        movs r1, #0x81 @ CR1: ARPE, CEN
        str r1, [r0]
    spin:
        wfi
        b spin
        .thumb_func
    tim16:
        ldr r0, =0x40014400
        movs r1, #0
        str r1, [r0, #0x10] @ SR
        ldr r0, =0x50000014 @ GPIOA_ODR
        ldr r1, [r0]
        movs r2, #0x20
        eors r1, r2
        str r1, [r0]
        bx lr
    "
);

/// RM0490 rev 6 section 20.4.10 for PWM, 20.4.3 for the repetition counter,
/// 20.4.13 for MOE, and table 56 for the interrupt.
#[test]
fn firmware_drives_pwm_and_takes_every_third_update_interrupt() {
    let mut mcu = crate::Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(PWM_WITH_REPETITIONS, EM_ARM).unwrap()).unwrap();
    let pins = ["PA5", "PA6"].map(|pin| mcu.pin(pin).unwrap());
    assert_eq!(mcu.run_to(mcu.time_of_cycle(12_000)), Ok(Stop::Deadline));
    let [pa5, pa6] = pins.map(|net| history(&mcu, net));
    // The pin goes high as MOE is set and falls first 50 cycles after the
    // counter starts.
    assert_eq!(pa6[0].1, Level::High);
    let start = pa6[1].0 - 50;
    for (index, &(cycle, level)) in pa6[1..].iter().enumerate() {
        let period = index as u64 / 2 * 200;
        let (offset, expected) = if index % 2 == 0 { (50, Level::Low) } else { (200, Level::High) };
        assert_eq!((cycle, level), (start + period + offset, expected), "{index}");
    }
    assert!(pa6.len() > 20, "{pa6:?}");
    let toggles: Vec<u64> = pa5[1..].iter().map(|&(cycle, _)| cycle).collect();
    let latency = toggles[0] - (start + 600);
    assert!(latency < 50, "{latency}");
    for (index, toggle) in toggles.iter().enumerate() {
        assert_eq!(*toggle, start + (index as u64 + 1) * 600 + latency, "{index}");
    }
    assert!(toggles.len() >= 6, "{toggles:?}");
}
