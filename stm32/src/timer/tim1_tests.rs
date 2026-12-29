//! TIM1 tests, on a whole STM32C031 whose core sleeps while the test reads
//! and writes registers at chosen cycles, as a debugger would.
//!
//! HCLK is 12 MHz and the APB prescaler 1, so a CK_PSC cycle is an HCLK cycle.
//! CH1 to CH4 are on PA8 to PA11 (AF2), CH1N to CH3N on PA7, PB0 and PB1
//! (AF2), BKIN on PA6 (AF2) and BKIN2 on PB12 (AF1). Expected cycle numbers are
//! worked out by hand from the timing model in `timer.rs`: a counter enabled at
//! cycle 100 with PSC = 0 steps at 101, 102 and so on. What TIM1 shares with
//! TIM3 and TIM16 is tested in `tim3_tests.rs` and `tim16_tests.rs`.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32c031::{Config, Param, device};
use crate::testing::in_u1;

const TIM1: u32 = 0x4001_2C00;
/// RM0490 rev 6 table 56.
pub(super) const IRQ_TIM1_BRK_UP_TRG_COM: u32 = 13;
const IRQ_TIM1_CC: u32 = 14;

/// TIM1 refusing something it does not model.
pub(super) fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "TIM1".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

pub(super) struct Bench {
    pub(super) mcu: Standalone,
    /// PA8 to PA11: CH1 to CH4.
    pins: [NetId; 4],
    /// PA7, PB0 and PB1: CH1N to CH3N.
    complements: [NetId; 3],
    /// Drivers on the four pins from outside, undriven until a test drives
    /// them.
    drivers: [DriverId; 4],
    /// Drivers on PA6 and PB12, BKIN and BKIN2, undriven until a test drives
    /// them.
    breaks: [DriverId; 2],
}

/// A C031 sleeping in a WFI loop, with GPIOA, GPIOB and TIM1 clocked and the
/// four channels, three complementary outputs and two break inputs on their
/// pins.
pub(super) fn bench() -> Bench {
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
    w(&mut mcu, 0x4002_1034, 0b11); // IOPENR: GPIOA, GPIOB
    w(&mut mcu, 0x4002_1040, 1 << 11); // APBENR2: TIM1
    w(&mut mcu, 0x5000_0020, 2 << 28 | 2 << 24); // GPIOA_AFRL: PA6 and PA7 AF2
    w(&mut mcu, 0x5000_0024, 0x2222); // GPIOA_AFRH: PA8 to PA11 AF2
    w(&mut mcu, 0x5000_0420, 0x22); // GPIOB_AFRL: PB0 and PB1 AF2
    w(&mut mcu, 0x5000_0424, 1 << 16); // GPIOB_AFRH: PB12 AF1
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    w(&mut mcu, 0x5000_0000, moder & !(0xFFF << 12) | 0b1010_1010_1010 << 12);
    let moder = mcu.read(0x5000_0400, Size::Word).unwrap();
    w(&mut mcu, 0x5000_0400, moder & !(0b11 << 24 | 0xF) | 0b10 << 24 | 0b1010);
    let pins = ["PA8", "PA9", "PA10", "PA11"].map(|pin| mcu.pad(pin).unwrap());
    let complements = ["PA7", "PB0", "PB1"].map(|pin| mcu.pad(pin).unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let drivers = pins.map(|pin| mcu.nets_mut().driver_add(pin, bench, Electrical::PLACEHOLDER));
    let breaks = ["PA6", "PB12"].map(|pin| {
        let net = mcu.pad(pin).unwrap();
        mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
    });
    Bench { mcu, pins, complements, drivers, breaks }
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
        self.mcu.write(TIM1 + offset, Size::Word, value)
    }

    pub(super) fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    pub(super) fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(TIM1 + offset, Size::Word).unwrap()
    }

    /// UIF alone. The channels with CCRx = 0 match whenever CNT is 0.
    fn uif(&mut self) -> u32 {
        self.read(reg::SR) & UIF
    }

    /// Whether interrupt line `irq` is requested at `cycle`.
    pub(super) fn requested(&self, irq: u32, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() >> irq & 1 != 0
    }

    /// The level on channel n's pin.
    pub(super) fn level(&self, n: usize) -> Level {
        self.mcu.nets().level(self.pins[n - 1])
    }

    /// The levels on the pins of channels 1 to 3 and of their complementary
    /// outputs.
    pub(super) fn levels(&self) -> ([Level; 3], [Level; 3]) {
        let nets = self.mcu.nets();
        (
            [1, 2, 3].map(|n| self.level(n)),
            self.complements.map(|complement| nets.level(complement)),
        )
    }

    /// The changes on channel n's pin after reset, in cycles.
    pub(super) fn history(&self, n: usize) -> Vec<(u64, Level)> {
        history(&self.mcu, self.pins[n - 1])
    }

    /// Drive channel n's pin from outside at the edge of `cycle`.
    fn drive(&mut self, n: usize, drive: Drive, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.driver_schedule(self.drivers[n - 1], drive, time);
        self
    }

    /// Drive BKIN (`which` = 0) or BKIN2 (1) from outside at the edge of
    /// `cycle`.
    pub(super) fn break_drive(&mut self, which: usize, drive: Drive, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        self.mcu.driver_schedule(self.breaks[which], drive, time);
        self
    }

    /// Drive channel n's pin from outside at `time`.
    pub(super) fn drive_at(&mut self, n: usize, drive: Drive, time: Time) {
        self.mcu.driver_schedule(self.drivers[n - 1], drive, time);
    }

    /// Drive BKIN (`which` = 0) or BKIN2 (1) from outside at `time`.
    pub(super) fn drive_break_at(&mut self, which: usize, drive: Drive, time: Time) {
        self.mcu.driver_schedule(self.breaks[which], drive, time);
    }

    /// ARR = 9, CR1 = `cr1` without CEN, and the repetition count `rcr`,
    /// loaded by UG, with UIF cleared after it.
    fn counting(&mut self, cr1: u32, rcr: u32) -> &mut Self {
        self.set(reg::ARR, 9).set(reg::CR1, cr1).set(reg::RCR, rcr);
        self.set(reg::EGR, UG).set(reg::SR, 0)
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

/// RM0490 rev 6 section 17.3.3: the repetition counter is decremented "At each
/// counter overflow and at each counter underflow in center-aligned mode", and
/// "if the RCR was written before launching the counter, the UEV occurs on the
/// underflow. If the RCR was written after launching the counter, the UEV
/// occurs on the overflow."
#[test]
fn centre_aligned_an_odd_rcr_updates_at_the_underflow_or_the_overflow() {
    let mut b = bench();
    b.counting(cms::CENTRE_1, 1).at(100).set(reg::CR1, cms::CENTRE_1 | CEN);
    assert_eq!(b.at(109).uif(), 0, "the overflow");
    assert_eq!(b.at(117).uif(), 0);
    assert_eq!(b.at(118).uif(), UIF, "the underflow");

    let mut b = bench();
    b.counting(cms::CENTRE_1, 0).at(100).set(reg::CR1, cms::CENTRE_1 | CEN);
    b.at(105).set(reg::RCR, 1);
    assert_eq!(b.at(109).uif(), UIF, "the overflow");
    b.set(reg::SR, 0);
    assert_eq!(b.at(118).uif(), 0, "the underflow");
    assert_eq!(b.at(127).uif(), UIF, "the overflow");
}

/// RM0490 rev 6 section 17.4.15: REP is bits 15:0, 16 bits rather than
/// TIM16's 8.
#[test]
fn rcr_is_16_bits() {
    let mut b = bench();
    b.set(reg::RCR, 0x1234);
    assert_eq!(b.read(reg::RCR), 0x1234);
    assert_eq!(b.write(reg::RCR, 0x1_0000), refused("a reserved bit of TIMx_RCR"));
}

// ---- the channels ----

/// RM0490 rev 6 section 17.4.5: CC5IF and CC6IF, at bits 16 and 17, are set as
/// CC1IF is: "when the content of the counter TIMx_CNT matches the content of
/// the TIMx_CCR1 register". Channels 5 and 6 "can only be configured as
/// output" and have no pin.
#[test]
fn channels_5_and_6_compare_and_set_their_flags() {
    let mut b = bench();
    b.counting(0, 0).set(reg::CCR5, 3).set(reg::CCR6, 7).at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(102).read(reg::SR) & (ccif(5) | ccif(6)), 0);
    assert_eq!(b.at(103).read(reg::SR) & (ccif(5) | ccif(6)), 1 << 16);
    assert_eq!(b.at(107).read(reg::SR) & (ccif(5) | ccif(6)), 1 << 16 | 1 << 17);
    assert_eq!((b.read(reg::CCR5), b.read(reg::CCR6)), (3, 7));
}

/// RM0490 rev 6 section 17.3.11 and table 82: the four channels drive PWM on
/// their own pins once MOE is set.
#[test]
fn the_four_channels_drive_pwm_on_their_pins_with_moe_set() {
    let mut b = bench();
    b.counting(0, 0);
    for n in 1..=4 {
        b.set(reg::ccr(n), 2 * n as u32);
    }
    b.set(reg::CCMR1, ocm(1, mode::PWM1) | ocm(2, mode::PWM1));
    b.set(reg::CCMR2, ocm(3, mode::PWM1) | ocm(4, mode::PWM1));
    b.set(reg::CCER, cce(1) | cce(2) | cce(3) | cce(4));
    assert_eq!(b.at(50).level(1), Level::Floating, "MOE is clear after reset");
    b.set(reg::BDTR, MOE).at(100).set(reg::CR1, CEN).at(111);
    for n in 1..=4 {
        let fall = 100 + 2 * n as u64;
        assert_eq!(
            b.history(n),
            [(50, Level::High), (fall, Level::Low), (110, Level::High)],
            "{n}"
        );
    }
}

/// RM0490 rev 6 table 82 and section 17.4.2: with MOE clear and OSSI set,
/// each channel holds its own idle level, OIS1 at bit 8, OIS2 at bit 10.
#[test]
fn ossi_holds_each_channel_at_its_own_idle_level() {
    let mut b = bench();
    b.set(reg::CR2, 1 << 10).set(reg::CCER, cce(2) | ccp(2)).set(reg::BDTR, OSSI);
    assert_eq!((b.level(1), b.level(2)), (Level::Floating, Level::High));
}

/// RM0490 rev 6 section 17.3.15 and table 82: CH1N to CH3N are the
/// complementary outputs of channels 1 to 3, inverted from OCxREF while CCxE
/// is set too, and OCxREF itself otherwise. Section 17.4.9: CC1NE is bit 2,
/// CC2NE bit 6 and CC3NE bit 10.
#[test]
fn ch1n_to_ch3n_are_the_complementary_outputs_of_channels_1_to_3() {
    use Level::{Floating, High, Low};
    let mut b = bench();
    let active = oc1m(mode::FORCE_ACTIVE);
    b.set(reg::CCMR1, active | oc1m(mode::FORCE_INACTIVE) << 8).set(reg::CCMR2, active);
    b.set(reg::BDTR, MOE).set(reg::CCER, 0b0101_0101_0101);
    assert_eq!(b.levels(), ([High, Low, High], [Low, High, Low]));
    b.set(reg::CCER, 0b0100_0100_0100);
    assert_eq!(b.levels(), ([Floating; 3], [High, Low, High]));
}

/// RM0490 rev 6 section 17.3.15: "The dead-time delay is the same for each of
/// the channels". DTG = 4 is four HCLK cycles here (section 17.4.20).
#[test]
fn each_channel_has_the_dead_time() {
    use Level::{High, Low};
    let mut b = bench();
    b.set(reg::BDTR, MOE | 4).set(reg::CCER, 0b0101_0101_0101).at(50);
    let active = oc1m(mode::FORCE_ACTIVE);
    b.set(reg::CCMR1, active | active << 8).set(reg::CCMR2, active);
    assert_eq!(b.at(53).levels(), ([Low; 3], [Low; 3]));
    assert_eq!(b.at(54).levels(), ([High; 3], [Low; 3]));
}

/// RM0490 rev 6 table 82 and section 17.4.2: with MOE clear and OSSI set,
/// each complementary output holds its own idle level, OIS1N at bit 9, OIS2N
/// at bit 11 and OIS3N at bit 13.
#[test]
fn ossi_holds_each_complementary_output_at_its_own_idle_level() {
    use Level::{High, Low};
    let mut b = bench();
    b.set(reg::CR2, 1 << 9 | 1 << 13).set(reg::CCER, 0b1100_0100_1100).set(reg::BDTR, OSSI);
    assert_eq!(b.levels(), ([Low; 3], [High, Low, High]));
}

/// RM0490 rev 6 sections 17.3.16 and 17.4.20: BKE, bit 12 of TIM1_BDTR,
/// enables the break, whose input is active low with BKP clear. A break
/// clears MOE and sets BIF, and BIE requests TIM1_BRK_UP_TRG_COM (table 56).
#[test]
fn bkin_breaks_and_requests_the_first_interrupt_line() {
    let mut b = bench();
    b.break_drive(0, Drive::High, 40).at(50).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE));
    b.set(reg::CCER, cce(1)).set(reg::DIER, BIE).set(reg::BDTR, MOE | 1 << 12);
    b.break_drive(0, Drive::Low, 100).at(100);
    assert_eq!((b.level(1), b.read(reg::SR)), (Level::Floating, BIF));
    assert!(b.at(101).requested(IRQ_TIM1_BRK_UP_TRG_COM, 101));
    assert!(!b.requested(IRQ_TIM1_CC, 101));
}

/// RM0490 rev 6 sections 17.3.16, 17.4.5 and 17.4.20: break 2, enabled by
/// BK2E at bit 24, clears MOE and sets B2IF, bit 8 of TIM1_SR, which BIE
/// enables. With OSSI set the output goes to its inactive level, as BRK2 "can
/// only disable (inactive state) the PWM outputs" (table 78).
#[test]
fn bkin2_clears_moe_and_sets_b2if() {
    let mut b = bench();
    b.break_drive(1, Drive::High, 40).at(50).set(reg::CCMR1, oc1m(mode::FORCE_ACTIVE));
    b.set(reg::CCER, cce(1)).set(reg::DIER, BIE).set(reg::BDTR, MOE | OSSI | OSSR | 1 << 24);
    b.break_drive(1, Drive::Low, 100).at(100);
    assert_eq!((b.level(1), b.read(reg::SR)), (Level::Low, 1 << 8));
    assert_eq!(b.read(reg::BDTR), OSSI | OSSR | 1 << 24);
    assert!(!b.requested(IRQ_TIM1_BRK_UP_TRG_COM, 100));
    assert!(b.at(101).requested(IRQ_TIM1_BRK_UP_TRG_COM, 101));
    b.set(reg::SR, 0);
    assert_eq!(b.read(reg::SR), 1 << 8, "B2IF cannot be cleared while BKIN2 is active");
}

/// RM0490 rev 6 sections 17.4.20 and 17.4.27: BK2P, bit 25 of TIM1_BDTR, makes
/// break 2 active high, and BK2INP, bit 9 of TIM1_AF2, inverts BKIN2 before
/// it (figure 100).
#[test]
fn bk2inp_and_bk2p_select_the_active_level_of_bkin2() {
    for (bk2inp, bk2p, active) in [(0, 0, Drive::Low), (0, 1 << 25, Drive::High)]
        .into_iter()
        .chain([(1 << 9, 0, Drive::High), (1 << 9, 1 << 25, Drive::Low)])
    {
        let inactive = if active == Drive::High { Drive::Low } else { Drive::High };
        let mut b = bench();
        b.break_drive(1, inactive, 40).at(50).set(reg::AF2, 1 | bk2inp);
        b.set(reg::BDTR, OSSI | OSSR | 1 << 24 | bk2p).break_drive(1, active, 100);
        let case = format!("BK2INP {bk2inp:#x} BK2P {bk2p:#x}");
        assert_eq!(b.at(99).read(reg::SR), 0, "{case}");
        assert_eq!(b.at(100).read(reg::SR), 1 << 8, "{case}");
    }
}

/// RM0490 rev 6 section 17.4.20: BK2F filters BKIN2 and BKF BKIN, each on its
/// own. 0010 is 4 samples at CK_INT.
#[test]
fn each_break_input_has_its_filter() {
    for (which, field, flag) in [(0, 16, BIF), (1, 20, B2IF)] {
        for (filtered, at) in [(field, 104), (36 - field, 100)] {
            let mut b = bench();
            b.break_drive(0, Drive::High, 40).break_drive(1, Drive::High, 40).at(50);
            b.set(reg::BDTR, MOE | OSSI | OSSR | BKE | BK2E | 0b0010 << filtered);
            b.break_drive(which, Drive::Low, 100);
            assert_eq!(b.at(at - 1).read(reg::SR), 0, "BKIN{which} and bit {filtered}");
            assert_eq!(b.at(at).read(reg::SR), flag, "BKIN{which} and bit {filtered}");
        }
    }
}

/// RM0490 rev 6 section 17.4.6: B2G, bit 8 of TIM1_EGR: "A break 2 event is
/// generated. MOE bit is cleared and B2IF flag is set."
#[test]
fn b2g_makes_a_break_2_event() {
    let mut b = bench();
    b.set(reg::BDTR, MOE | OSSI | OSSR).at(10).set(reg::EGR, 1 << 8);
    assert_eq!((b.read(reg::BDTR), b.read(reg::SR)), (OSSI | OSSR, 1 << 8));
    assert!(!b.at(12).requested(IRQ_TIM1_BRK_UP_TRG_COM, 12), "BIE is clear");
    b.set(reg::DIER, BIE);
    assert!(b.requested(IRQ_TIM1_BRK_UP_TRG_COM, 12));
    b.set(reg::SR, 0).set(reg::BDTR, MOE | OSSI | OSSR);
    assert_eq!((b.at(20).read(reg::BDTR), b.read(reg::SR)), (MOE | OSSI | OSSR, 0), "a pulse");
}

/// RM0490 rev 6 section 17.3.7: a channel captures the counter on an active
/// edge of its input, and table 56: the capture/compare flags request TIM1_CC.
#[test]
fn a_channel_captures_its_pin_and_requests_the_cc_interrupt() {
    let mut b = bench();
    b.drive(2, Drive::Low, 40).at(50).set(reg::CCMR1, 0b01 << 8).set(reg::CCER, cce(2));
    b.set(reg::DIER, ccie(2)).at(100).set(reg::CR1, CEN).drive(2, Drive::High, 150);
    assert!(!b.at(150).requested(IRQ_TIM1_CC, 150));
    assert!(b.at(151).requested(IRQ_TIM1_CC, 151));
    assert!(!b.requested(IRQ_TIM1_BRK_UP_TRG_COM, 151));
    assert_eq!(b.read(reg::CCR2), 50);
}

/// RM0490 rev 6 table 56: TIM1 has two interrupt lines, TIM1_BRK_UP_TRG_COM
/// for the break, update, trigger and commutation, and TIM1_CC for the
/// captures and compares.
#[test]
fn the_update_and_the_compares_request_their_own_interrupt_lines() {
    let mut b = bench();
    b.counting(0, 0).set(reg::CCR1, 5).set(reg::DIER, UIE | CC1IE).at(100).set(reg::CR1, CEN);
    assert!(b.at(106).requested(IRQ_TIM1_CC, 106));
    assert!(!b.requested(IRQ_TIM1_BRK_UP_TRG_COM, 106));
    b.set(reg::SR, !CC1IF);
    assert!(b.at(111).requested(IRQ_TIM1_BRK_UP_TRG_COM, 111));
    assert!(!b.requested(IRQ_TIM1_CC, 111), "CC1IF is clear until the next match, at 115");
}

/// RM0490 rev 6 sections 17.4.26 and 17.4.27: TIM1_AF1 and TIM1_AF2 reset to
/// 0x0000_0001, BKINE and BK2INE set.
#[test]
fn af1_and_af2_reset_with_the_break_inputs_enabled() {
    let mut b = bench();
    assert_eq!((b.read(reg::AF1), b.read(reg::AF2)), (BKINE, BK2INE));
}

// ---- the second trigger output ----

/// TRGO2's changes from cycle 100 on, with MMS2 at `mms2` and channels 1, 4, 5
/// and 6 in PWM mode 1 with CCRx = 2, 4, 5 and 7, counting to ARR = 9 from
/// cycle 100 on for one period.
fn second_trigger(mms2: u32) -> Vec<(u64, Level)> {
    let mut b = bench();
    b.set(reg::ARR, 9).set(reg::CCR1, 2).set(reg::CCR4, 4).set(reg::CCR5, 5).set(reg::CCR6, 7);
    b.set(reg::CCMR1, ocm(1, mode::PWM1)).set(reg::CCMR2, ocm(4, mode::PWM1));
    b.set(reg::CCMR3, ocm(5, mode::PWM1) | ocm(6, mode::PWM1));
    b.set(reg::CR2, mms2 << 20).at(100).set(reg::CR1, CEN).at(111);
    let trgo2 = b.mcu.nets().find("TIM1_TRGO2").unwrap();
    let changes = history(&b.mcu, trgo2).into_iter();
    changes.filter(|&(cycle, _)| cycle > 100).collect()
}

/// RM0490 rev 6 section 17.4.2, MMS2 0010 to 1001: the update event, the event
/// that sets CC1IF, and OC1REFC to OC6REFC.
#[test]
fn trgo2_carries_what_trgo_does_and_channels_5_and_6() {
    let pulse = |at| vec![(at, Level::High), (at + 1, Level::Low)];
    let level = |falls| vec![(falls, Level::Low), (110, Level::High)];
    assert_eq!(second_trigger(0b0000), [], "UG alone");
    assert_eq!(second_trigger(0b0010), pulse(110), "update");
    assert_eq!(second_trigger(0b0011), pulse(102), "compare pulse");
    for (mms2, falls) in [(0b0100, 102), (0b0111, 104), (0b1000, 105), (0b1001, 107)] {
        assert_eq!(second_trigger(mms2), level(falls), "{mms2:04b}");
    }
}

/// RM0490 rev 6 section 17.4.2, MMS2 1010 to 1111: pulses on the rising edges,
/// the falling edges or both of OC4REFC to OC6REFC, which here fall at 104, 105
/// and 107 and rise at 110.
#[test]
fn trgo2_gives_pulses_at_edges_of_channels_4_to_6() {
    for (mms2, expected) in [
        (0b1010, vec![104, 110]),
        (0b1011, vec![107, 110]),
        (0b1100, vec![110]),
        (0b1101, vec![107, 110]),
        (0b1110, vec![110]),
        (0b1111, vec![107, 110]),
    ] {
        let changes = second_trigger(mms2).into_iter();
        let rises: Vec<_> = changes.filter(|&(_, level)| level == Level::High).collect();
        let expected: Vec<_> = expected.into_iter().map(|cycle| (cycle, Level::High)).collect();
        assert_eq!(rises, expected, "{mms2:04b}");
    }
}

/// RM0490 rev 6 section 17.4.2: MMS2 0000 is "the UG bit", and 0001 the counter
/// enable. MMS and MMS2 select on their own.
#[test]
fn trgo_and_trgo2_are_independent() {
    let mut b = bench();
    b.set(reg::CR2, 0b0001 << 20).at(100).set(reg::CR1, CEN).at(110).set(reg::EGR, UG).at(120);
    let changes = |name| history(&b.mcu, b.mcu.nets().find(name).unwrap());
    assert_eq!(changes("TIM1_TRGO2").last(), Some(&(100, Level::High)));
    let ug = [(110, Level::High), (111, Level::Low)];
    assert_eq!(changes("TIM1_TRGO")[changes("TIM1_TRGO").len() - 2..], ug);
}

#[test]
fn unmodelled_settings_and_misuse_are_faults() {
    let mut b = bench();
    assert_eq!(b.write(reg::CCER, 1 << 14), refused("a reserved bit of TIMx_CCER"), "CC4NE");
    b.set(reg::CCMR1, 0b01 << 8);
    assert_eq!(b.write(reg::CCER, 1 << 6), refused("TIMx_CCER CCxNE on a channel that captures"));
    b.set(reg::CCMR1, 0);
    assert_eq!(
        b.write(reg::CCER, ccnp(4)),
        refused("TIMx_CCER CCxNP, which only input capture uses")
    );
    assert_eq!(b.write(reg::CCER, cce(5) | ccp(6)), Ok(()));
    assert_eq!(b.write(reg::CCMR3, 0b01), refused("a reserved bit of TIMx_CCMRx"));
    assert_eq!(b.write(reg::CR2, 1 << 16 | 1 << 18 | 1 << 13), Ok(()), "OIS5, OIS6, OIS3N");
    assert_eq!(b.write(reg::CR2, 1 << 15), refused("a reserved bit of TIMx_CR2"));
    // Table 82: "BRK2 can only be used if OSSI = OSSR = 1."
    let without = "the timer break 2 input (BK2E) without OSSI and OSSR set";
    assert_eq!(b.write(reg::BDTR, BK2E), refused(without));
    assert_eq!(b.write(reg::BDTR, BK2E | OSSI), refused(without));
    assert_eq!(b.write(reg::BDTR, BK2E | OSSR), refused(without));
    b.set(reg::BDTR, OSSI);
    assert_eq!(
        b.write(reg::EGR, B2G),
        refused("the timer break 2 event (B2G) without OSSI and OSSR set")
    );
    // RM0490 rev 6 section 17.4.26: ETRSEL 0011 to 0101 are the ADC's
    // analog watchdogs, and the others but 0000 reserved.
    let watchdog = "an ADC analog watchdog as the timer's ETR source (TIMx_AF1 ETRSEL)";
    assert_eq!(b.write(reg::AF1, 0b0011 << 14), refused(watchdog));
    assert_eq!(b.write(reg::AF1, 0b0001 << 14), refused("a reserved TIMx_AF1 ETRSEL value"));
    assert_eq!(b.write(reg::AF2, 1 << 1), refused("a reserved bit of TIMx_AF2"));
    assert_eq!(b.write(reg::TISEL, 1 << 8), refused("a reserved TIMx_TISEL value"));
}

/// Firmware drives centre-aligned PWM at 30 kHz on CH1 (PA8) with a duty
/// cycle of 25 %. An update interrupt every period, as RCR = 1 counts the
/// overflow and the underflow, toggles PA5 on TIM1_BRK_UP_TRG_COM, and channel
/// 4's compare, counting down, toggles PA6 on TIM1_CC.
const CENTRE_ALIGNED_WITH_TWO_INTERRUPTS: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .fill 27, 4, 0
        .word up @ IRQ 13
        .word cc @ IRQ 14
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x40021040 @ RCC_APBENR2: TIM1
        ldr r1, =0x800
        str r1, [r0]
        ldr r0, =0x50000024 @ GPIOA_AFRH: PA8 AF2
        movs r1, #2
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA5 and PA6 outputs, PA8 AF
        ldr r1, =0xEBFED7FF
        str r1, [r0]
        ldr r0, =0x40012C00 @ TIM1
        movs r1, #199 @ ARR
        str r1, [r0, #0x2C]
        movs r1, #50 @ CCR1
        str r1, [r0, #0x34]
        movs r1, #100 @ CCR4
        str r1, [r0, #0x40]
        movs r1, #1 @ RCR: an update event every second overflow or underflow
        str r1, [r0, #0x30]
        movs r1, #0x68 @ CCMR1: PWM mode 1, OC1PE
        str r1, [r0, #0x18]
        movs r1, #1 @ CCER: CC1E
        str r1, [r0, #0x20]
        ldr r1, =0x8000 @ BDTR: MOE
        str r1, [r0, #0x44]
        movs r1, #0xA0 @ CR1: CMS = 01, ARPE
        str r1, [r0]
        movs r1, #1 @ EGR: UG
        str r1, [r0, #0x14]
        movs r1, #0 @ SR
        str r1, [r0, #0x10]
        movs r1, #0x11 @ DIER: UIE, CC4IE
        str r1, [r0, #0x0C]
        ldr r2, =0xE000E100 @ NVIC_ISER
        ldr r1, =0x6000
        str r1, [r2]
        movs r1, #0xA1 @ CR1: CMS = 01, ARPE, CEN
        str r1, [r0]
    spin:
        wfi
        b spin
        .thumb_func
    up:
        ldr r0, =0x40012C00
        ldr r1, =0xFFFFFFFE @ SR: clear UIF
        str r1, [r0, #0x10]
        movs r2, #0x20 @ PA5
        b toggle
        .thumb_func
    cc:
        ldr r0, =0x40012C00
        ldr r1, =0xFFFFFFEF @ SR: clear CC4IF
        str r1, [r0, #0x10]
        movs r2, #0x40 @ PA6
    toggle:
        ldr r0, =0x50000014 @ GPIOA_ODR
        ldr r1, [r0]
        eors r1, r2
        str r1, [r0]
        bx lr
    "
);

/// RM0490 rev 6 section 17.3.11 for centre-aligned PWM, 17.3.3 for the
/// repetition counter, 17.4.1 for CMS = 01, which sets the compare flags
/// counting down, and table 56 for the two interrupt lines.
#[test]
fn firmware_drives_centre_aligned_pwm_and_takes_both_interrupts() {
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    mcu.load(&elf_parse(CENTRE_ALIGNED_WITH_TWO_INTERRUPTS, EM_ARM).unwrap()).unwrap();
    let pins = ["PA5", "PA6", "PA8"].map(|pin| mcu.pad(pin).unwrap());
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(12_000)), Ok(Stop::Deadline));
    let [pa5, pa6, pa8] = pins.map(|net| history(&mcu, net));
    // PA8 goes high as MOE is set, and falls first 50 steps after the counter
    // starts. A period is 398 steps.
    assert_eq!(pa8[0].1, Level::High);
    let start = pa8[1].0 - 50;
    for (index, &(cycle, level)) in pa8[1..].iter().enumerate() {
        let period = index as u64 / 2 * 398;
        let (offset, expected) = if index % 2 == 0 { (50, Level::Low) } else { (348, Level::High) };
        assert_eq!((cycle, level), (start + period + offset, expected), "{index}");
    }
    assert!(pa8.len() > 40, "{}", pa8.len());
    // The update event is at each underflow, and CC4IF at CNT = 100 counting
    // down, 99 steps after the overflow at 199.
    for (pin, first) in [(&pa5, 398), (&pa6, 298)] {
        let toggles: Vec<u64> = pin[1..].iter().map(|&(cycle, _)| cycle).collect();
        let latency = toggles[0] - (start + first);
        assert!(latency < 50, "{latency}");
        for (index, toggle) in toggles.iter().enumerate() {
            assert_eq!(*toggle, start + first + index as u64 * 398 + latency, "{index}");
        }
        assert!(toggles.len() > 20, "{toggles:?}");
    }
}

/// Firmware drives complementary PWM at 120 kHz on CH1 (PA8) and CH1N (PA7)
/// with a duty cycle of 30 % and a dead-time of five cycles.
const COMPLEMENTARY_PWM_WITH_DEAD_TIME: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x40021040 @ RCC_APBENR2: TIM1
        ldr r1, =0x800
        str r1, [r0]
        ldr r0, =0x50000020 @ GPIOA_AFRL: PA7 AF2
        ldr r1, =0x20000000
        str r1, [r0]
        ldr r0, =0x50000024 @ GPIOA_AFRH: PA8 AF2
        movs r1, #2
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA7 and PA8 AF
        ldr r1, =0xEBFEBFFF
        str r1, [r0]
        ldr r0, =0x40012C00 @ TIM1
        movs r1, #99 @ ARR
        str r1, [r0, #0x2C]
        movs r1, #30 @ CCR1
        str r1, [r0, #0x34]
        movs r1, #0x68 @ CCMR1: PWM mode 1, OC1PE
        str r1, [r0, #0x18]
        ldr r1, =0x8005 @ BDTR: MOE, DTG = 5
        str r1, [r0, #0x44]
        movs r1, #5 @ CCER: CC1E, CC1NE
        str r1, [r0, #0x20]
        movs r1, #1 @ EGR: UG
        str r1, [r0, #0x14]
        movs r1, #0x81 @ CR1: ARPE, CEN
        str r1, [r0]
    spin:
        wfi
        b spin
    "
);

/// RM0490 rev 6 section 17.3.15: OCx is OCxREF with its rising edge delayed by
/// the dead-time, and OCxN the inverse of OCxREF with its rising edge delayed
/// by the dead-time after OCxREF's falling edge (figure 97). Section 17.4.20:
/// DTG = 5 is five tDTS, here five HCLK cycles.
#[test]
fn firmware_drives_complementary_pwm_with_a_dead_time() {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&elf_parse(COMPLEMENTARY_PWM_WITH_DEAD_TIME, EM_ARM).unwrap()).unwrap();
    let pins = ["PA8", "PA7"].map(|pin| mcu.pad(pin).unwrap());
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(12_000)), Ok(Stop::Deadline));
    let [pa8, pa7] = pins.map(|net| history(&mcu, net));
    // OC1REF falls at CNT = 30 and rises at the overflow, 100 steps apart.
    let falls: Vec<u64> =
        pa8.iter().filter(|&&(_, level)| level == Level::Low).map(|&(cycle, _)| cycle).collect();
    assert!(falls.len() > 50, "{falls:?}");
    for pair in falls.windows(2) {
        let fall = pair[0];
        assert_eq!(pair[1], fall + 100, "{falls:?}");
        assert!(pa7.contains(&(fall + 5, Level::High)), "CH1N rises 5 cycles after {fall}");
        assert!(pa7.contains(&(fall + 70, Level::Low)), "CH1N falls as OC1REF rises");
        assert!(pa8.contains(&(fall + 75, Level::High)), "CH1 rises 5 cycles later");
    }
}

/// RM0490 rev 6 section 2.1: the APB bridge copies a halfword into both halves
/// of the word. Bits 16 and 20 of TIM1_CCER are CC5E and CC6E (section
/// 17.4.11), so CC1E and CC2E land there too.
#[test]
fn a_halfword_written_to_ccer_enables_channels_5_and_6_with_1_and_2() {
    let mut b = bench();
    b.mcu.write(TIM1 + reg::CCER, Size::Half, CC1E).unwrap();
    assert_eq!(b.read(reg::CCER), CC1E | CC1E << 16);
    b.mcu.write(TIM1 + reg::CCER, Size::Half, CC1E << 4).unwrap();
    assert_eq!(b.read(reg::CCER), CC1E << 4 | CC1E << 20);
}

/// RM0490 rev 6 sections 2.1 and 17.4.5: bits 16 and 17 of TIM1_SR are CC5IF
/// and CC6IF, so a halfword that clears UIF with a 0 in bit 0 clears CC5IF too.
#[test]
fn a_halfword_that_clears_uif_clears_cc5if_too() {
    let mut b = bench();
    b.set(reg::ARR, 9).at(100).set(reg::CR1, CEN).at(150);
    let flags = UIF | ccif(5) | ccif(6);
    assert_eq!(b.read(reg::SR) & flags, flags);
    b.set(reg::CR1, 0);
    b.mcu.write(TIM1 + reg::SR, Size::Half, !UIF & 0xFFFF).unwrap();
    assert_eq!(b.read(reg::SR) & flags, ccif(6));
}

/// RM0490 rev 6 sections 2.1 and 17.4.24: bits 31 to 29 of TIM1_CCR5 are GC5C3
/// to GC5C1, and bits 28 to 16 are reserved, where the copy has no effect.
#[test]
fn a_halfword_written_to_ccr5_groups_channels_with_its_upper_bits() {
    let mut b = bench();
    b.mcu.write(TIM1 + reg::CCR5, Size::Half, 0x2005).unwrap();
    assert_eq!(b.read(reg::CCR5), 1 << 29 | 0x2005);
}
