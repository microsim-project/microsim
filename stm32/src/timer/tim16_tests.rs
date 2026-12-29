//! TIM16 and TIM17 tests, on a whole STM32C031 whose core sleeps while the
//! test reads and writes registers at chosen cycles, as a debugger would.
//!
//! HCLK is 12 MHz and the APB prescaler 1, so a CK_PSC cycle is an HCLK cycle.
//! TIM16's CH1 is on PA6 and TIM17's on PA7 (AF5), their CH1N on PA2 (AF2)
//! and PA4 (AF5), and their BKIN on PB5 (AF2) and PA10 (AF5). Expected cycle
//! numbers are worked out by hand from the timing model in `timer.rs`: a
//! counter enabled at cycle 100 with PSC = 0 steps at 101, 102 and so on. What
//! TIM16 shares with TIM14 and TIM3 is tested in `tim14_tests.rs` and
//! `tim3_tests.rs`.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32c031::device;
use crate::testing::in_u1;

const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;
/// RM0490 rev 6 table 56.
const IRQ_TIM16: u32 = 21;

/// TIM16 refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "TIM16".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

pub(super) struct Bench {
    pub(super) mcu: Standalone,
    base: u32,
    /// The channel's pin.
    pin: NetId,
    /// The pin of the channel's complementary output.
    complement: NetId,
    /// A driver on the pin from outside, undriven until a test drives it.
    driver: DriverId,
    /// A driver on the break input's pin from outside, undriven until a test
    /// drives it.
    brk_driver: DriverId,
}

/// A C031 sleeping in a WFI loop, with GPIOA, GPIOB and TIM16 clocked, its
/// CH1 on PA6, its CH1N on PA2 and its BKIN on PB5.
pub(super) fn bench() -> Bench {
    bench_of(TIM16)
}

/// The bench with TIM16, or TIM17 with its CH1 on PA7, its CH1N on PA4 and its
/// BKIN on PA10.
fn bench_of(base: u32) -> Bench {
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
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let w =
        |mcu: &mut Standalone, addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    let (gate, pin, complement, af_n) = if base == TIM16 { (17, 6, 2, 2) } else { (18, 7, 4, 5) };
    w(&mut mcu, 0x4002_1034, 0b11); // IOPENR: GPIOA, GPIOB
    w(&mut mcu, 0x4002_1040, 1 << gate); // APBENR2: TIM16 or TIM17
    w(&mut mcu, 0x5000_0020, 5 << (4 * pin) | af_n << (4 * complement)); // GPIOA_AFRL
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    let mut mask = 0b11 << (2 * pin) | 0b11 << (2 * complement);
    let mut af = 0b10 << (2 * pin) | 0b10 << (2 * complement);
    let brk = if base == TIM16 {
        w(&mut mcu, 0x5000_0420, 2 << 20); // GPIOB_AFRL: PB5 AF2
        let moder = mcu.read(0x5000_0400, Size::Word).unwrap();
        w(&mut mcu, 0x5000_0400, moder & !(0b11 << 10) | 0b10 << 10);
        "PB5"
    } else {
        w(&mut mcu, 0x5000_0024, 5 << 8); // GPIOA_AFRH: PA10 AF5
        (mask, af) = (mask | 0b11 << 20, af | 0b10 << 20);
        "PA10"
    };
    w(&mut mcu, 0x5000_0000, moder & !mask | af);
    let pin = mcu.pad(&format!("PA{pin}")).unwrap();
    let complement = mcu.pad(&format!("PA{complement}")).unwrap();
    let brk = mcu.pad(brk).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(pin, bench, Electrical::PLACEHOLDER);
    let brk_driver = mcu.nets_mut().driver_add(brk, bench, Electrical::PLACEHOLDER);
    Bench { mcu, base, pin, complement, driver, brk_driver }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    pub(super) fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    pub(super) fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(self.base + offset, Size::Word, value)
    }

    pub(super) fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn try_read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(self.base + offset, Size::Word)
    }

    pub(super) fn read(&mut self, offset: u32) -> u32 {
        self.try_read(offset).unwrap()
    }

    /// UIF alone. A channel with CCR1 = 0 matches whenever CNT is 0.
    fn uif(&mut self) -> u32 {
        self.read(reg::SR) & UIF
    }

    /// Whether TIM16's interrupt is requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() >> IRQ_TIM16 & 1 != 0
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
        self.mcu.driver_schedule(self.driver, drive, time);
        self
    }

    /// Drive the break input's pin from outside at the edge of `cycle`.
    pub(super) fn break_drive(&mut self, drive: Drive, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.driver_schedule(self.brk_driver, drive, time);
        self
    }

    /// Drive the break input's pin from outside at `time`.
    fn drive_break_at(&mut self, drive: Drive, time: Time) -> &mut Self {
        self.mcu.driver_schedule(self.brk_driver, drive, time);
        self
    }

    /// Let the chip run up to `time`, which can be between two edges.
    fn run_to(&mut self, time: Time) {
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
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
    let refusal = "reading TIMx_BDTR before a write that sets MOE or changes a break bit shows";
    b.at(50).set(reg::BDTR, MOE);
    assert_eq!(b.at(51).try_read(reg::BDTR), refused(refusal));
    assert_eq!(b.at(52).try_read(reg::BDTR), Ok(MOE));
    b.at(60).set(reg::BDTR, MOE | BKP);
    assert_eq!(b.at(61).try_read(reg::BDTR), refused(refusal));
    assert_eq!(b.at(62).try_read(reg::BDTR), Ok(MOE | BKP));
    b.at(70).set(reg::BDTR, MOE | BKP | OSSR | 0x40);
    assert_eq!(b.try_read(reg::BDTR), Ok(MOE | BKP | OSSR | 0x40), "OSSR and DTG at once");
}

// ---- the break ----

/// RM0490 rev 6 section 20.4.13: when "a break occurs (selected level on the
/// break input): The MOE bit is cleared asynchronously", and "The break status
/// flag (SBIF, BIF and B2IF bits in the TIMx_SR register) is set. An interrupt
/// is generated if the BIE bit in the TIMx_DIER register is set." BKP clear
/// makes the input active low (section 20.6.14), and BKINE, set after reset,
/// connects the pin (section 20.6.17).
#[test]
fn a_break_input_at_its_active_level_clears_moe_and_sets_bif() {
    let mut b = bench();
    b.break_drive(Drive::High, 40).pwm(5, MOE | BKE).set(reg::DIER, BIE);
    b.at(100).set(reg::CR1, CEN).break_drive(Drive::Low, 103).at(103);
    assert_eq!((b.read(reg::BDTR), b.read(reg::SR)), (BKE, BIF));
    assert!(!b.requested(103));
    assert!(b.requested(104));
    b.at(112);
    assert_eq!(b.history(), [(50, Level::High), (103, Level::Floating)], "OSSI is clear");
}

/// RM0490 rev 6 section 20.4.13: "The break inputs are active on level. Thus,
/// the MOE cannot be set while the break input is active (neither
/// automatically nor by software). In the meantime, the status flag BIF and
/// B2IF cannot be cleared." Section 20.6.5: BIF "can be cleared by software
/// if the break input is not active".
#[test]
fn moe_cannot_be_set_nor_bif_cleared_while_the_break_is_requested() {
    let mut b = bench();
    b.break_drive(Drive::Low, 40).at(50).set(reg::BDTR, BKE).at(60);
    assert_eq!(b.read(reg::SR), BIF, "requested since BKE took effect");
    b.set(reg::BDTR, BKE | MOE).set(reg::SR, 0).set(reg::DIER, BIE);
    assert_eq!(b.at(70).read(reg::BDTR), BKE);
    assert_eq!(b.read(reg::SR), BIF);
    b.set(reg::AF1, BKINE);
    assert!(b.requested(70), "BIF stays set, not set again");
    b.break_drive(Drive::High, 80).at(80).set(reg::SR, 0).set(reg::BDTR, BKE | MOE);
    assert_eq!(b.read(reg::SR), 0);
    assert_eq!(b.at(90).read(reg::BDTR), BKE | MOE);
}

/// RM0490 rev 6 section 20.6.14: with AOE set, MOE is set "automatically at
/// the next update event (if the break input is not be active)".
#[test]
fn aoe_sets_moe_again_at_the_first_update_event_after_the_break_ends() {
    let mut b = bench();
    b.break_drive(Drive::High, 40).counting(0).pwm(5, MOE | AOE | BKE);
    b.at(100).set(reg::CR1, CEN).break_drive(Drive::Low, 112).break_drive(Drive::High, 125);
    b.at(136);
    assert_eq!(
        b.history(),
        [
            (50, Level::High),
            (105, Level::Low),
            (110, Level::High),
            (112, Level::Floating),
            (130, Level::High),
            (135, Level::Low)
        ],
        "the update event at 120 finds the break requested, the one at 130 not"
    );
}

/// RM0490 rev 6 figure 207: the BKIN input goes through BKINP and then BKP, so
/// BKINP inverts the level that BKP selects, as section 17.4.26 says for TIM1:
/// "BKIN input polarity is inverted (active high if BKP=0, active low if
/// BKP=1)". Section 20.6.17 instead says of TIM16's BKINP "0: BKIN input is
/// active low, 1: BKIN input is active high", without BKP. The two agree with
/// BKP clear. RM0444 rev 6 has the same for the G0's TIM16 (figure 261 and
/// section 25.6.17), and a revision B STM32G071 on a NUCLEO-G071RB follows
/// figure 207 on TIM16 as on TIM1, also for BKCMP1P (ENG-1147, 2026-12-22).
#[test]
fn bkinp_inverts_the_break_input_before_bkp_selects_its_active_level() {
    for (bkinp, bkp, active) in [(0, 0, Drive::Low), (0, BKP, Drive::High)]
        .into_iter()
        .chain([(BKINP, 0, Drive::High), (BKINP, BKP, Drive::Low)])
    {
        let inactive = if active == Drive::High { Drive::Low } else { Drive::High };
        let mut b = bench();
        b.break_drive(inactive, 40).at(50).set(reg::AF1, BKINE | bkinp);
        b.set(reg::BDTR, BKE | bkp).break_drive(active, 100);
        assert_eq!(b.at(99).read(reg::SR), 0, "BKINP {bkinp:#x} BKP {bkp:#x}");
        assert_eq!(b.at(100).read(reg::SR), BIF, "BKINP {bkinp:#x} BKP {bkp:#x}");
    }
}

/// RM0490 rev 6 section 20.6.14: with BKF at 0001 the filter samples at CK_INT
/// with N = 2, and at 0100 at fDTS / 2 with N = 6: "N consecutive events are
/// needed to validate a transition on the output". A shorter pulse is no break.
/// The sample at a cycle has the level from before it.
#[test]
fn bkf_filters_the_break_input() {
    for (bkf, first, last) in [(0b0000, 100, 100), (0b0001, 101, 102), (0b0100, 102, 112)] {
        let mut b = bench();
        b.break_drive(Drive::High, 40).at(50).set(reg::BDTR, MOE | BKE | bkf << 16);
        b.break_drive(Drive::Low, 80);
        b.break_drive(Drive::High, 80 + (last - first).max(1)).at(99);
        let flag = if bkf == 0 { BIF } else { 0 };
        assert_eq!(b.read(reg::SR), flag, "BKF {bkf:04b} and a pulse too short for it");
        if bkf == 0 {
            continue;
        }
        b.break_drive(Drive::Low, 100);
        assert_eq!(b.at(last - 1).read(reg::SR), 0, "BKF {bkf:04b}");
        assert_eq!(b.at(last).read(reg::SR), BIF, "BKF {bkf:04b}");
        assert_eq!(b.read(reg::BDTR) & MOE, 0);
    }
}

/// RM0490 rev 6 section 20.6.14, BKF 0000: "No filter, BRK acts
/// asynchronously", also with CKD dividing fDTS, unlike TIx.
#[test]
fn a_break_without_a_filter_is_immediate_whatever_ckd() {
    let mut b = bench();
    b.set(reg::CR1, 0b10 << 8).break_drive(Drive::High, 40).at(50).set(reg::BDTR, MOE | BKE);
    b.break_drive(Drive::Low, 101);
    assert_eq!(b.at(101).read(reg::SR), BIF);
}

/// RM0490 rev 6 section 20.4.13: the outputs are put in inactive state
/// "asynchronously so that it works even if no clock is provided to the timer",
/// and the "synchronous control bit" in TIMx_BDTR follows after a
/// "resynchronization". Here a break comes 30 ns before an edge of HCLK.
#[test]
fn a_break_between_two_edges_turns_the_outputs_off_at_once() {
    let mut b = breaking_at_60(MOE | BKE | OSSI | 4);
    let time = b.mcu.time_of_cycle(100) - Time::from_ns(30);
    b.drive_break_at(Drive::Low, time).run_to(time - Time::from_ns(1));
    assert_eq!(b.levels(), (Level::High, Level::Low), "before the break");
    b.run_to(time);
    assert_eq!(b.levels(), (Level::Low, Level::Low), "both inactive");
    assert_eq!(b.mcu.nets().history(b.pin).last(), Some(&(time, Level::Low)));
    assert_eq!((b.at(100).read(reg::SR), b.read(reg::BDTR) & MOE), (BIF, 0));
    // OIS1N follows the dead-time of 4 and 2 cycles, which needs the clock.
    assert_eq!(b.at(105).levels(), (Level::Low, Level::Low));
    assert_eq!(b.at(106).levels(), (Level::Low, Level::High));
}

/// RM0490 rev 6 section 20.4.13: a break turns the outputs off "even if no
/// clock is provided to the timer", as while RCC_APBENR2 stops it. The idle
/// levels follow the dead-time of 4 and 2 cycles, which needs the clock.
#[test]
fn a_break_turns_the_outputs_off_without_the_timers_clock() {
    const RCC_APBENR2: u32 = 0x4002_1040;
    let mut b = breaking_at_60(MOE | BKE | OSSI | 4);
    b.at(70).mcu.write(RCC_APBENR2, Size::Word, 0).unwrap();
    let time = b.mcu.time_of_cycle(100) - Time::from_ns(30);
    b.drive_break_at(Drive::Low, time).run_to(time);
    assert_eq!(b.levels(), (Level::Low, Level::Low), "both inactive");
    assert_eq!(b.at(200).levels(), (Level::Low, Level::Low));
    b.mcu.write(RCC_APBENR2, Size::Word, 1 << 17).unwrap();
    assert_eq!(b.at(206).levels(), (Level::Low, Level::Low));
    assert_eq!(b.at(207).levels(), (Level::Low, Level::High));
    assert_eq!((b.read(reg::SR), b.read(reg::BDTR) & MOE), (BIF, 0));
}

/// The filter of a break input needs the clock, so that a break would not come
/// through without it while the outputs are on.
#[test]
fn a_timer_with_a_filtered_break_keeps_its_clock_while_its_outputs_are_on() {
    const RCC_APBENR2: u32 = 0x4002_1040;
    let mut b = breaking_at_60(MOE | BKE | OSSI | 1 << 16);
    let what = "stopping the clock of a timer with a filter on its break input";
    let refusal = in_u1(ComponentFault::Peripheral {
        peripheral: "RCC".into(),
        fault: PeripheralFault::Unmodelled { what },
    });
    assert_eq!(b.at(70).mcu.write(RCC_APBENR2, Size::Word, 0), Err(refusal));
    b.set(reg::BDTR, BKE | OSSI | 1 << 16);
    assert_eq!(b.at(80).mcu.write(RCC_APBENR2, Size::Word, 0), Ok(()));
}

/// RM0444 rev 6 section 21.3.16: "An asynchronous (clockless) operation is only
/// guaranteed when the programmable filter is disabled." BKF at 0001 needs two
/// samples, at the edges 100 and 101 here.
#[test]
fn a_filtered_break_waits_for_its_samples() {
    let mut b = breaking_at_60(MOE | BKE | OSSI | 1 << 16);
    let time = b.mcu.time_of_cycle(99) - Time::from_ns(30);
    b.drive_break_at(Drive::Low, time);
    assert_eq!(b.at(100).levels(), (Level::High, Level::Low));
    assert_eq!(b.at(101).level(), Level::Low);
    assert_eq!(b.read(reg::SR), BIF);
}

/// RM0490 rev 6 section 20.6.14, BKF 0000: "No filter, BRK acts
/// asynchronously". So a pulse that no edge of the clock sees is a break too.
#[test]
fn a_break_shorter_than_a_cycle_clears_moe() {
    let mut b = breaking_at_60(MOE | BKE | OSSI);
    let time = b.mcu.time_of_cycle(100) - Time::from_ns(30);
    b.drive_break_at(Drive::Low, time).drive_break_at(Drive::High, time + Time::from_ns(10));
    b.run_to(time + Time::from_ns(20));
    assert_eq!(b.level(), Level::Low, "off, though the input is high again");
    assert_eq!((b.at(100).read(reg::SR), b.read(reg::BDTR) & MOE), (BIF, 0));
    assert_eq!(b.at(120).level(), Level::Low);
}

/// RM0490 rev 6 section 20.4.13: a write of BKE is effective after "a delay of
/// 1 APB clock cycle", which is cycle 72 for a write at 70, as below. A pulse
/// that is over by then is no break.
#[test]
fn a_break_input_acts_only_once_bke_is_effective() {
    for (end, expected) in [(72, (0, MOE)), (73, (BIF, 0))] {
        let mut b = breaking_at_60(MOE | OSSI);
        b.at(70).set(reg::BDTR, MOE | OSSI | BKE);
        let time = b.mcu.time_of_cycle(end) - Time::from_ns(30);
        b.drive_break_at(Drive::Low, time).drive_break_at(Drive::High, time + Time::from_ns(10));
        assert_eq!((b.at(80).read(reg::SR), b.read(reg::BDTR) & MOE), expected, "{end}");
    }
}

/// The bench at cycle 60 with OC1REF high, both outputs enabled, an active idle
/// level of CH1N, BKIN high and `bdtr` in TIM16_BDTR.
fn breaking_at_60(bdtr: u32) -> Bench {
    let mut b = bench();
    b.break_drive(Drive::High, 40).at(50).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE));
    b.set(reg::CR2, OIS1N).set(reg::CCER, CC1E | CC1NE).set(reg::BDTR, bdtr).at(60);
    b
}

/// RM0490 rev 6 section 20.6.17: with BKINE clear, "BKIN input disabled".
#[test]
fn bkine_clear_disconnects_the_break_input() {
    let mut b = bench();
    b.break_drive(Drive::Low, 40).at(50).set(reg::AF1, 0).set(reg::BDTR, BKE | MOE);
    assert_eq!(b.at(60).read(reg::SR), 0);
    b.set(reg::AF1, BKINE);
    assert_eq!(b.read(reg::SR), BIF, "at once");
    assert_eq!(b.read(reg::BDTR), BKE);
}

/// RM0490 rev 6 section 20.4.13: "When the BKE and BKP bits are written, a
/// delay of 1 APB clock cycle is applied before the writing is effective." The
/// model has the write take effect where a read shows it, as reading TIMx_BDTR
/// in the APB clock cycle after the write is refused. With HCLK / 4 on APB, an
/// APB clock cycle is four HCLK cycles.
#[test]
fn a_write_of_bke_takes_effect_one_apb_clock_cycle_later() {
    for (ppre, apb) in [(0b000, 1), (0b101, 4)] {
        // The input is active before the write, and then from within the
        // APB clock cycle after it.
        for (low, high) in [(40, 1000), (61, 40)] {
            let case = format!("PPRE {ppre:#b}, the input low from {low}");
            let mut b = bench();
            b.mcu.write(0x4002_1008, Size::Word, ppre << 12).unwrap(); // RCC_CFGR
            b.break_drive(Drive::High, high).break_drive(Drive::Low, low);
            b.at(50).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE)).set(reg::CCER, CC1E);
            b.set(reg::BDTR, MOE).at(60).set(reg::BDTR, MOE | BKE);
            assert_eq!(b.at(60 + apb).level(), Level::High, "{case}");
            assert_eq!(b.at(61 + apb).level(), Level::Floating, "{case}");
            assert_eq!(b.read(reg::SR), BIF, "{case}");
        }
    }
}

/// RM0490 rev 6 table 94: with MOE clear and OSSI set, OCx and OCxN go to
/// their inactive levels, CCxP and CCxNP, "Asynchronously" when the break is
/// triggered. The model keeps OISx and OISxN, which follow after a dead-time,
/// at the same levels.
#[test]
fn a_break_holds_both_outputs_of_a_pair_at_their_inactive_levels_with_ossi() {
    let mut b = bench();
    b.break_drive(Drive::High, 40).at(50).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE));
    b.set(reg::CR2, OIS1N).set(reg::CCER, CC1E | CC1NE | CC1NP);
    b.set(reg::BDTR, MOE | OSSI | BKE).at(60);
    assert_eq!(b.levels(), (Level::High, Level::High), "OC1 active, OC1N inactive");
    b.break_drive(Drive::Low, 70).at(70);
    assert_eq!(b.levels(), (Level::Low, Level::High), "both inactive");
}

/// A break input that floats while the break is enabled is a finding: on
/// hardware, it could break at any time.
#[test]
fn a_floating_break_input_is_a_finding() {
    let mut b = bench();
    b.at(50).set(reg::BDTR, BKE);
    let finding = ComponentFault::Finding {
        kind: FindingKind::FloatingInput,
        net: Some("TIM16_BKIN_IN".into()),
        time: b.mcu.time_of_cycle(52),
        by: "a timer break",
    };
    assert_eq!(b.mcu.advance_to(b.mcu.time_of_cycle(60)), Err(in_u1(finding)));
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
/// own CH1 and CH1N, here on PA7 and PA4, and reads its own BKIN, here on PA10
/// (DS13867 rev 4 table 13).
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
    b.break_drive(Drive::High, 125).set(reg::BDTR, MOE | BKE).break_drive(Drive::Low, 130);
    assert_eq!(b.at(130).levels(), (Level::Floating, Level::Floating), "BKIN on PA10");
}

/// RM0490 rev 6 section 20.6: "The peripheral registers can be accessed by
/// half-words (16-bit) or words (32-bit)." Section 2.1: the APB bridge
/// copies a halfword into both halves of the word, and in the reserved half
/// of a 16-bit register the copy has no effect.
#[test]
fn registers_are_accessed_by_halfword_or_word() {
    let mut b = bench();
    b.mcu.write(TIM16 + reg::RCR, Size::Half, 3).unwrap();
    assert_eq!(b.mcu.read(TIM16 + reg::RCR, Size::Word), Ok(3));
    let half = "a halfword write to a 32-bit timer register, which the APB bridge copies into \
                both halves";
    assert_eq!(b.mcu.write(TIM16 + reg::BDTR, Size::Half, OSSR), refused(half));
    assert_eq!(b.read(reg::BDTR), 0);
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

/// RM0490 rev 6 sections 20.6.2 and 20.6.5: with CCPC, CCxE, CCxNE and OCxM act
/// once COMG is set, which sets COMIF.
#[test]
fn comg_has_the_preloaded_bits_act() {
    let mut b = bench();
    b.set(reg::BDTR, MOE).set(reg::CR2, CCPC);
    b.set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE)).set(reg::CCER, CC1E | CC1NE);
    assert_eq!((b.levels(), b.read(reg::SR) & COMIF), ((Level::Floating, Level::Floating), 0));
    b.set(reg::EGR, COMG);
    assert_eq!((b.levels(), b.read(reg::SR) & COMIF), ((Level::High, Level::Low), COMIF));
}

#[test]
fn unmodelled_settings_and_misuse_are_faults() {
    let mut b = bench();
    b.set(reg::CCMR1, 0b01);
    assert_eq!(b.write(reg::CCER, CC1NE), refused("TIMx_CCER CCxNE on a channel that captures"));
    b.set(reg::CCMR1, 0);
    assert_eq!(b.write(reg::BDTR, 1 << 24), refused("a reserved bit of TIMx_BDTR"), "BK2E");
    assert_eq!(b.write(reg::BDTR, 1 << 20), refused("a reserved bit of TIMx_BDTR"));
    assert_eq!(
        b.write(reg::EGR, COMG),
        refused("the timer commutation event (COMG) without CCPC set")
    );
    assert_eq!(b.write(reg::EGR, TG), refused("a reserved bit of TIMx_EGR"));
    let trigger = "timer commutation by the trigger input (CCUS) on a timer without one";
    assert_eq!(b.write(reg::CR2, CCPC | CCUS), refused(trigger));
    assert_eq!(b.write(reg::CR2, 1 << 4), refused("a reserved bit of TIMx_CR2"));
    assert_eq!(b.write(reg::DIER, TIE), refused("a reserved bit of TIMx_DIER"));
    assert_eq!(b.write(reg::DCR, 18 << 8), refused("a reserved DBL value in TIMx_DCR"));
    assert_eq!(b.write(reg::RCR, 0x100), refused("a reserved bit of TIMx_RCR"));
    assert_eq!(b.write(reg::AF1, 1 << 1), refused("a reserved bit of TIMx_AF1"));
    assert_eq!(b.write(reg::TISEL, 0b0101), refused("a reserved TIMx_TISEL value"));
    assert_eq!(b.write(reg::CR1, DIR), refused("a reserved bit of TIMx_CR1"));
    assert_eq!(b.write(reg::CCMR1, 0b10), refused("a reserved TIMx_CCMR1 CC1S value"));
    assert_eq!(b.write(reg::CCMR1, oc1m(0b1000)), refused("a reserved TIMx_CCMRx OCxM value"));
    assert_eq!(b.write(reg::CCMR1, OC1CE), refused("a reserved bit of TIMx_CCMRx"));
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
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&elf_parse(PWM_WITH_REPETITIONS, EM_ARM).unwrap()).unwrap();
    let pins = ["PA5", "PA6"].map(|pin| mcu.pad(pin).unwrap());
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(12_000)), Ok(Stop::Deadline));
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

/// Firmware sets up PWM at 60 kHz on TIM16's CH1 (PA6) with a duty cycle of
/// 25 %, the break on BKIN (PB5), active low, and automatic output enable. Its
/// break interrupt toggles PA5 and masks itself, as BIF cannot be cleared
/// while the break input is active.
const PWM_WITH_A_BREAK: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .fill 35, 4, 0
        .word tim16 @ IRQ 21
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA, GPIOB
        movs r1, #3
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
        ldr r0, =0x50000420 @ GPIOB_AFRL: PB5 AF2
        ldr r1, =0x00200000
        str r1, [r0]
        ldr r0, =0x50000400 @ GPIOB_MODER: PB5 AF
        ldr r1, [r0]
        ldr r2, =0x400
        bics r1, r2
        str r1, [r0]
        ldr r0, =0x40014400 @ TIM16
        movs r1, #199 @ ARR
        str r1, [r0, #0x2C]
        movs r1, #50 @ CCR1
        str r1, [r0, #0x34]
        movs r1, #0x68 @ CCMR1: PWM mode 1, OC1PE
        str r1, [r0, #0x18]
        movs r1, #1 @ CCER: CC1E
        str r1, [r0, #0x20]
        ldr r1, =0xD000 @ BDTR: MOE, AOE, BKE
        str r1, [r0, #0x44]
        movs r1, #1 @ EGR: UG
        str r1, [r0, #0x14]
        movs r1, #0 @ SR
        str r1, [r0, #0x10]
        movs r1, #0x80 @ DIER: BIE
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
        str r1, [r0, #0x0C] @ DIER
        ldr r0, =0x50000014 @ GPIOA_ODR
        ldr r1, [r0]
        movs r2, #0x20
        eors r1, r2
        str r1, [r0]
        bx lr
    "
);

/// RM0490 rev 6 section 20.4.13: a break clears MOE at once and sets BIF,
/// which requests the interrupt (table 56). With AOE set, MOE is set again at
/// the first update event after the break input is no longer active.
#[test]
fn firmware_takes_a_break_and_resumes_after_it() {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&elf_parse(PWM_WITH_A_BREAK, EM_ARM).unwrap()).unwrap();
    let pb5 = mcu.pad("PB5").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let fault = mcu.nets_mut().driver_add(pb5, bench, Electrical::PLACEHOLDER);
    mcu.driver_schedule(fault, Drive::High, mcu.time_of_cycle(0));
    mcu.driver_schedule(fault, Drive::Low, mcu.time_of_cycle(6_000));
    mcu.driver_schedule(fault, Drive::High, mcu.time_of_cycle(7_000));
    let pins = ["PA5", "PA6"].map(|pin| mcu.pad(pin).unwrap());
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(12_000)), Ok(Stop::Deadline));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    let [pa5, pa6] = pins.map(|net| history(&mcu, net));
    // PA6 falls first 50 cycles after the counter starts, and the period is
    // 200 cycles.
    let start = pa6[1].0 - 50;
    let resume = start + (7_000 - start) / 200 * 200 + 200;
    let mut expected = vec![(pa6[0].0, Level::High)];
    for period in (start..resume).step_by(200) {
        expected.extend([(period + 50, Level::Low), (period + 200, Level::High)]);
    }
    expected.retain(|&(cycle, _)| cycle < 6_000);
    expected.push((6_000, Level::Floating));
    for period in (resume..12_000).step_by(200) {
        expected.extend([(period, Level::High), (period + 50, Level::Low)]);
    }
    expected.retain(|&(cycle, _)| cycle <= 12_000);
    assert_eq!(pa6, expected);
    assert_eq!(pa5.len(), 2, "one toggle: {pa5:?}");
    assert!((6_001..6_050).contains(&pa5[1].0), "{pa5:?}");
}
