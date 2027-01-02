//! Tests of the STM32F411's timers, TIM1 to TIM5 and TIM9 to TIM11, for what
//! they do not share with those of the other series.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::testing::boot0_low;

/// RM0383 rev 4 table 1.
const TIM1: u32 = 0x4001_0000;
const TIM2: u32 = 0x4000_0000;
const TIM3: u32 = 0x4000_0400;
const TIM4: u32 = 0x4000_0800;
const TIM5: u32 = 0x4000_0C00;
const TIM9: u32 = 0x4001_4000;
const TIM10: u32 = 0x4001_4400;
const TIM11: u32 = 0x4001_4800;
const RCC: u32 = 0x4002_3800;
const GPIOA: u32 = 0x4002_0000;

/// The offsets of a timer's registers, RM0383 rev 4 section 13.4.
const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const SMCR: u32 = 0x08;
const DIER: u32 = 0x0C;
const SR: u32 = 0x10;
const EGR: u32 = 0x14;
const CCMR1: u32 = 0x18;
const CCER: u32 = 0x20;
const CNT: u32 = 0x24;
const PSC: u32 = 0x28;
const ARR: u32 = 0x2C;
const CCR1: u32 = 0x34;
const OR: u32 = 0x50;

/// TIMx_CR1's CEN.
const CEN: u32 = 1 << 0;
/// OC1M 110 in TIMx_CCMR1: PWM mode 1.
const PWM1: u32 = 0b110 << 4;
/// SMS 111 in TIMx_SMCR: external clock mode 1.
const EXTERNAL_CLOCK: u32 = 0b111;

/// Each timer with its name, the pin of its channel 1 and the alternate
/// function that selects it there: DS10314 rev 8 table 9.
const TIMERS: [(u32, &str, &str, u32); 7] = [
    (TIM2, "TIM2", "PA0", 1),
    (TIM3, "TIM3", "PA6", 2),
    (TIM4, "TIM4", "PB6", 2),
    (TIM5, "TIM5", "PA0", 2),
    (TIM9, "TIM9", "PA2", 3),
    (TIM10, "TIM10", "PB8", 3),
    (TIM11, "TIM11", "PB9", 3),
];

/// The chip with its core asleep, and GPIOA to GPIOD and the timers clocked:
/// RM0383 rev 4 sections 6.3.9, 6.3.11 and 6.3.12.
fn sleeping() -> Standalone {
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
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
    write(&mut mcu, RCC + 0x30, 0xF);
    write(&mut mcu, RCC + 0x40, 0xF);
    write(&mut mcu, RCC + 0x44, 0b111 << 16 | 1);
    mcu
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Word, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Word).unwrap()
}

/// Let `cycles` of HCLK pass.
fn wait(mcu: &mut Standalone, cycles: u64) {
    let time = mcu.time_of_cycle(mcu.cycles() + cycles);
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
}

/// Put `pin`, such as "PA6", in alternate-function mode with `af`.
fn alternate(mcu: &mut Standalone, pin: &str, af: u32) {
    let port = GPIOA + 0x400 * u32::from(pin.as_bytes()[1] - b'A');
    let index = pin[2..].parse::<u32>().unwrap();
    let afr = port + 0x20 + index / 8 * 4;
    let value = read(mcu, afr) & !(0xF << (4 * (index % 8))) | af << (4 * (index % 8));
    write(mcu, afr, value);
    let moder = read(mcu, port) & !(0b11 << (2 * index)) | 0b10 << (2 * index);
    write(mcu, port, moder);
}

/// `peripheral` refusing what it does not model.
fn refused(peripheral: &str, what: &'static str) -> Result<(), Fault> {
    faulted(peripheral, PeripheralFault::Unmodelled { what })
}

fn faulted(peripheral: &str, fault: PeripheralFault) -> Result<(), Fault> {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
    Err(Fault::Component { component, fault })
}

/// RM0383 rev 4 sections 13.3.9 and 14.3.8: PWM mode 1 is active "as long as
/// TIMx_CNT < TIMx_CCRx", so with ARR = 71 and CCR1 = 18 a pin is high for 18
/// of every 72 cycles.
#[test]
fn the_timers_make_pwm_on_their_pins() {
    for (timer, name, pin, af) in TIMERS {
        let mut mcu = sleeping();
        alternate(&mut mcu, pin, af);
        write(&mut mcu, timer + ARR, 71);
        write(&mut mcu, timer + CCR1, 18);
        write(&mut mcu, timer + CCMR1, PWM1 | 1 << 3);
        write(&mut mcu, timer + CCER, 1);
        write(&mut mcu, timer + EGR, 1);
        write(&mut mcu, timer + CR1, 1 << 7 | CEN);
        let from = mcu.now();
        wait(&mut mcu, 200);
        let clock = mcu.chip.clock();
        let history = mcu.nets().history(mcu.pad(pin).unwrap()).iter();
        let edges: Vec<_> = history
            .filter(|&&(time, _)| time > from)
            .map(|&(time, level)| (clock.edge_at_or_after(time), level))
            .collect();
        let levels: Vec<_> = edges.iter().map(|&(_, level)| level).collect();
        let (low, high) = (Level::Low, Level::High);
        assert_eq!(levels, [low, high, low, high, low], "{name}");
        let widths: Vec<_> = edges.windows(2).map(|pair| pair[1].0 - pair[0].0).collect();
        assert_eq!(widths, [54, 18, 54, 18], "{name}");
    }
}

/// RM0383 rev 4 section 6.2: with TIMPRE clear, a timer runs on HCLK with its
/// APB's prescaler at 1, "Otherwise, the timer clock frequencies are twice the
/// frequency of the APB domain". With it set, on HCLK at 1 or 2, else at "four
/// times the frequency of the APB domain". PPRE1 is bits 12:10 of RCC_CFGR and
/// PPRE2 bits 15:13 (section 6.3.3), and TIMPRE bit 24 of RCC_DCKCFGR (section
/// 6.3.21).
#[test]
fn the_timer_clock_follows_the_apb_prescaler_and_timpre() {
    let prescalers = [(0b000, 1, 1), (0b100, 1, 1), (0b101, 2, 1), (0b110, 4, 2), (0b111, 8, 4)];
    for (timer, shift) in [(TIM2, 10), (TIM10, 13)] {
        for (ppre, twice, four_times) in prescalers {
            for (timpre, divider) in [(0, twice), (1 << 24, four_times)] {
                let mut mcu = sleeping();
                write(&mut mcu, RCC + 0x08, ppre << shift);
                write(&mut mcu, RCC + 0x8C, timpre);
                write(&mut mcu, timer + CR1, CEN);
                let before = read(&mut mcu, timer + CNT);
                wait(&mut mcu, 800);
                let counted = read(&mut mcu, timer + CNT) - before;
                assert_eq!(counted, 800 / divider, "{timer:#x} {ppre:#b} {timpre:#x}");
            }
        }
    }
}

/// The model works out a timer's clock as it starts, so RCC refuses to change
/// TIMPRE under it.
#[test]
fn timpre_stays_while_a_timer_runs() {
    let mut mcu = sleeping();
    write(&mut mcu, TIM3 + CR1, CEN);
    let fault = refused("RCC", "changing RCC_DCKCFGR TIMPRE while a peripheral counts PCLK cycles");
    assert_eq!(mcu.write(RCC + 0x8C, Size::Word, 1 << 24), fault);
    write(&mut mcu, TIM3 + CR1, 0);
    write(&mut mcu, RCC + 0x8C, 1 << 24);
    assert_eq!(read(&mut mcu, RCC + 0x8C), 1 << 24);
}

/// RM0383 rev 4 section 13.4.10: CNT[31:16] are "on TIM2 and TIM5". Section
/// 13.4.12: ARR resets to 0xFFFF_FFFF on a 32-bit timer and 0xFFFF on a 16-bit
/// one, as sections 14.4.10 and 14.5.9 have it for TIM9 to TIM11.
#[test]
fn tim2_and_tim5_count_32_bits_and_the_others_16() {
    let mut mcu = sleeping();
    for (timer, name, ..) in TIMERS {
        let written = mcu.write(timer + CNT, Size::Word, 0x1_2345);
        if matches!(timer, TIM2 | TIM5) {
            assert_eq!(read(&mut mcu, timer + ARR), 0xFFFF_FFFF, "{name}");
            assert_eq!(written, Ok(()), "{name}");
            assert_eq!(read(&mut mcu, timer + CNT), 0x1_2345, "{name}");
        } else {
            assert_eq!(read(&mut mcu, timer + ARR), 0xFFFF, "{name}");
            assert_eq!(written, refused(name, "a reserved bit of TIMx_CNT"), "{name}");
        }
    }
}

/// RM0383 rev 4 table 37: TIM2 28, TIM3 29, TIM4 30, TIM5 50, TIM9 24, TIM10 25
/// and TIM11 26. UIE is bit 0 of TIMx_DIER (section 13.4.4).
#[test]
fn an_update_requests_the_timers_vector() {
    let irqs = [28, 29, 30, 50, 24, 25, 26];
    for ((timer, name, ..), irq) in TIMERS.into_iter().zip(irqs) {
        let mut mcu = sleeping();
        write(&mut mcu, timer + DIER, 1);
        write(&mut mcu, timer + EGR, 1);
        wait(&mut mcu, 10);
        assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low(), 1 << irq, "{name}");
    }
}

/// RM0383 rev 4 tables 53 and 56: the masters of ITR0 to ITR3 of each slave.
/// The reserved ones are left out, and TIM1's are in table 49. A master's
/// update is TRGO with MMS 010 (section 13.4.2), and TIM10_OC and TIM11_OC are
/// their OC1. The slave counts them in external clock mode 1, with TS as the
/// number of the trigger (section 13.4.3).
#[test]
fn a_slave_counts_the_updates_of_the_master_on_each_internal_trigger() {
    let connections = [
        (TIM1, 0, TIM5),
        (TIM1, 1, TIM2),
        (TIM1, 2, TIM3),
        (TIM1, 3, TIM4),
        (TIM2, 0, TIM1),
        (TIM3, 0, TIM1),
        (TIM4, 0, TIM1),
        (TIM2, 2, TIM3),
        (TIM2, 3, TIM4),
        (TIM3, 1, TIM2),
        (TIM3, 2, TIM5),
        (TIM3, 3, TIM4),
        (TIM4, 1, TIM2),
        (TIM4, 2, TIM3),
        (TIM5, 0, TIM2),
        (TIM5, 1, TIM3),
        (TIM5, 2, TIM4),
        (TIM9, 0, TIM2),
        (TIM9, 1, TIM3),
        (TIM9, 2, TIM10),
        (TIM9, 3, TIM11),
    ];
    for (slave, trigger, master) in connections {
        let mut mcu = sleeping();
        write(&mut mcu, master + ARR, 9);
        if matches!(master, TIM10 | TIM11) {
            write(&mut mcu, master + CCR1, 5);
            write(&mut mcu, master + CCMR1, PWM1);
            write(&mut mcu, master + CCER, 1);
        } else {
            write(&mut mcu, master + CR2, 0b010 << 4);
        }
        write(&mut mcu, slave + SMCR, trigger << 4 | EXTERNAL_CLOCK);
        write(&mut mcu, slave + CR1, CEN);
        write(&mut mcu, master + CR1, CEN);
        wait(&mut mcu, 85);
        assert_eq!(read(&mut mcu, slave + CNT), 8, "{slave:#x} ITR{trigger}");
    }
}

/// RM0383 rev 4 table 53: ITR1 of TIM2 and ITR3 of TIM4 and TIM5 are reserved.
#[test]
fn a_reserved_internal_trigger_is_refused() {
    let mut mcu = sleeping();
    for (timer, name, trigger) in [(TIM2, "TIM2", 1), (TIM4, "TIM4", 3), (TIM5, "TIM5", 3)] {
        let written = mcu.write(timer + SMCR, Size::Word, trigger << 4 | EXTERNAL_CLOCK);
        let what = "an internal trigger that the timer does not have (TIMx_SMCR TS)";
        assert_eq!(written, refused(name, what));
    }
}

/// RM0383 rev 4 section 13.3.11: "The OCxREF signal for a given channel can be
/// driven Low by applying a High level to the ETRF input (OCxCE enable bit of
/// the corresponding TIMx_CCMRx register set to '1')." There is no OCCS to
/// select it. DS10314 rev 8 table 9: TIM3_ETR is PD2's AF2.
#[test]
fn a_high_etr_clears_an_output_with_ocxce_alone() {
    for (ocxce, cleared) in [(0, Level::High), (1 << 7, Level::Low)] {
        let mut mcu = sleeping();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let etr = mcu.pad("PD2").unwrap();
        let etr = mcu.nets_mut().driver_add(etr, bench, Electrical::PLACEHOLDER);
        mcu.drive(etr, Drive::Low);
        alternate(&mut mcu, "PA6", 2);
        alternate(&mut mcu, "PD2", 2);
        write(&mut mcu, TIM3 + ARR, 999);
        write(&mut mcu, TIM3 + CCR1, 500);
        write(&mut mcu, TIM3 + CCMR1, PWM1 | ocxce);
        write(&mut mcu, TIM3 + CCER, 1);
        write(&mut mcu, TIM3 + CR1, CEN);
        wait(&mut mcu, 100);
        let pin = mcu.pad("PA6").unwrap();
        assert_eq!(mcu.nets().level(pin), Level::High);
        mcu.drive(etr, Drive::High);
        wait(&mut mcu, 100);
        assert_eq!(mcu.nets().level(pin), cleared, "OCxCE {ocxce:#x}");
    }
}

/// What later timers have and these do not is reserved: UIFREMAP, bit 11 of
/// TIMx_CR1 (RM0383 rev 4 section 13.4.1), OCCS and SMS[3], bits 3 and 16 of
/// TIMx_SMCR (section 13.4.3), and OC1M[3], bit 16 of TIMx_CCMR1 (section
/// 13.4.7).
#[test]
fn the_fourth_mode_bits_occs_and_uifremap_are_reserved() {
    let mut mcu = sleeping();
    let cases = [
        (CR1, 1 << 11, "a reserved bit of TIMx_CR1"),
        (SMCR, 1 << 3, "a reserved bit of TIMx_SMCR"),
        (SMCR, 1 << 16, "a reserved bit of TIMx_SMCR"),
        (CCMR1, 1 << 16, "a reserved bit of TIMx_CCMRx"),
        (CCMR1, 1 << 16 | PWM1, "a reserved bit of TIMx_CCMRx"),
    ];
    for (offset, value, what) in cases {
        let written = mcu.write(TIM3 + offset, Size::Word, value);
        assert_eq!(written, refused("TIM3", what), "{offset:#x} {value:#x}");
    }
}

/// RM0383 rev 4 section 14.4.2: TIM9 has bits 7:4 and 2:0 of TIMx_SMCR, with
/// SMS 001 to 011, the encoder modes, and TS 111, ETRF, reserved. Table 58 has
/// no TIM9_CR2.
#[test]
fn tim9_has_no_encoder_mode_no_etr_and_no_cr2() {
    let mut mcu = sleeping();
    let cases = [
        (0b011, "a reserved TIMx_SMCR SMS value"),
        (0b111 << 4 | EXTERNAL_CLOCK, "a reserved TIMx_SMCR TS value"),
        (1 << 14, "a reserved bit of TIMx_SMCR"),
    ];
    for (value, what) in cases {
        assert_eq!(mcu.write(TIM9 + SMCR, Size::Word, value), refused("TIM9", what), "{value:#x}");
    }
    let fault = PeripheralFault::NoModel { register: None, offset: CR2 };
    assert_eq!(mcu.write(TIM9 + CR2, Size::Word, 0), faulted("TIM9", fault));
}

/// RM0383 rev 4 sections 13.4.19, 13.4.20 and 14.5.11: ITR1_RMP is bits 11:10
/// of TIM2_OR, TI4_RMP bits 7:6 of TIM5_OR and TI1_RMP bits 1:0 of TIM11_OR,
/// whose 01 and 11 are the GPIO as 00 is. The model has none of the sources on
/// the chip.
#[test]
fn the_option_registers_refuse_the_sources_without_a_model() {
    let mut mcu = sleeping();
    let itr1 = "a source of TIM2's internal trigger ITR1 (TIM2_OR ITR1_RMP)";
    let ti4 = "the LSI, the LSE or the RTC's wake-up as TIM5's TI4 input (TIM5_OR TI4_RMP)";
    let ti1 = "HSE_RTC as TIM11's TI1 input (TIM11_OR TI1_RMP)";
    for value in 1..4 {
        assert_eq!(mcu.write(TIM2 + OR, Size::Word, value << 10), refused("TIM2", itr1));
        assert_eq!(mcu.write(TIM5 + OR, Size::Word, value << 6), refused("TIM5", ti4));
    }
    let reserved = "a reserved bit of TIMx_OR";
    assert_eq!(mcu.write(TIM2 + OR, Size::Word, 1), refused("TIM2", reserved));
    assert_eq!(mcu.write(TIM11 + OR, Size::Word, 1 << 2), refused("TIM11", reserved));
    assert_eq!(mcu.write(TIM11 + OR, Size::Word, 0b10), refused("TIM11", ti1));
    for value in [0b01, 0b11, 0b00] {
        write(&mut mcu, TIM11 + OR, value);
        assert_eq!(read(&mut mcu, TIM11 + OR), value);
    }
}

/// RM0383 rev 4 section 14.5.11: with TI1_RMP at 01 or 11, "TIM11 Channel1 is
/// connected to the GPIO". CC1S 01 makes channel 1 an input (section 14.5.5).
#[test]
fn tim11_captures_from_its_pin_with_ti1_rmp_at_01_and_11() {
    for ti1_rmp in [0b00, 0b01, 0b11] {
        let mut mcu = sleeping();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let input = mcu.pad("PB9").unwrap();
        let input = mcu.nets_mut().driver_add(input, bench, Electrical::PLACEHOLDER);
        mcu.drive(input, Drive::Low);
        alternate(&mut mcu, "PB9", 3);
        write(&mut mcu, TIM11 + OR, ti1_rmp);
        write(&mut mcu, TIM11 + CCMR1, 0b01);
        write(&mut mcu, TIM11 + CCER, 1);
        write(&mut mcu, TIM11 + CR1, CEN);
        wait(&mut mcu, 50);
        assert_eq!(read(&mut mcu, TIM11 + SR) & 1 << 1, 0);
        mcu.drive(input, Drive::High);
        wait(&mut mcu, 50);
        assert_ne!(read(&mut mcu, TIM11 + SR) & 1 << 1, 0, "TI1_RMP {ti1_rmp:#b}");
    }
}

/// ES0287 rev 6 section 2.6.3: "if such matches occur in two consecutive
/// counter clock cycles (as consequence of the CCR value change between the two
/// cycles), the second compare event is missed", as "in edge-aligned mode, from
/// ARR to 0".
#[test]
fn a_compare_event_right_after_another_is_missed() {
    for (ccr1, missed) in [(19, true), (18, false)] {
        let mut mcu = sleeping();
        write(&mut mcu, TIM3 + ARR, 19);
        write(&mut mcu, TIM3 + CCR1, ccr1);
        // OC1PE, so that CCR1 changes with the overflow.
        write(&mut mcu, TIM3 + CCMR1, 1 << 3);
        write(&mut mcu, TIM3 + EGR, 1);
        write(&mut mcu, TIM3 + CCR1, 0);
        write(&mut mcu, TIM3 + CR1, CEN);
        while read(&mut mcu, TIM3 + CNT) != 19 {
            wait(&mut mcu, 1);
        }
        write(&mut mcu, TIM3 + SR, 0);
        wait(&mut mcu, 1);
        assert_eq!(read(&mut mcu, TIM3 + CNT), 0);
        let flag = read(&mut mcu, TIM3 + SR) & 1 << 1;
        assert_eq!(flag == 0, missed, "CCR1 {ccr1}, then 0");
    }
}

/// RM0383 rev 4 section 13.4.5 has CC1IF "set by hardware when the counter
/// matches the compare value". On an STM32F411RET6, a write of TIM3_CNT that
/// makes it equal TIM3_CCR1 is such a match, with the counter stopped or
/// running.
#[test]
fn a_write_of_cnt_that_makes_it_equal_ccr1_is_a_compare_match() {
    for cr1 in [0, CEN] {
        let mut mcu = sleeping();
        write(&mut mcu, TIM3 + PSC, 999);
        write(&mut mcu, TIM3 + EGR, 1);
        write(&mut mcu, TIM3 + CCR1, 100);
        write(&mut mcu, TIM3 + CNT, 50);
        write(&mut mcu, TIM3 + SR, 0);
        write(&mut mcu, TIM3 + CR1, cr1);
        wait(&mut mcu, 50);
        assert_eq!(read(&mut mcu, TIM3 + SR), 0);
        write(&mut mcu, TIM3 + CNT, 100);
        wait(&mut mcu, 50);
        assert_eq!((read(&mut mcu, TIM3 + CNT), read(&mut mcu, TIM3 + SR)), (100, 1 << 1));
        // It is one event: the flag stays clear.
        write(&mut mcu, TIM3 + SR, 0);
        wait(&mut mcu, 50);
        assert_eq!(read(&mut mcu, TIM3 + SR), 0);
    }
}

/// RM0383 rev 4 sections 13.4, 14.4 and 14.5: "The peripheral registers have to
/// be written by half-words (16 bits) or words (32 bits). Read accesses can be
/// done by bytes (8 bits), half-words (16 bits) or words (32 bits)."
#[test]
fn the_timers_are_read_by_bytes_but_not_written() {
    let mut mcu = sleeping();
    for (timer, name, ..) in TIMERS {
        write(&mut mcu, timer + PSC, 0x1234);
        assert_eq!(mcu.read(timer + PSC, Size::Byte), Ok(0x34), "{name}");
        assert_eq!(mcu.read(timer + PSC + 1, Size::Byte), Ok(0x12), "{name}");
        let written = mcu.write(timer + PSC, Size::Byte, 1);
        assert_eq!(written, refused(name, "a byte access to a timer register"));
    }
}

const RCR: u32 = 0x30;
const BDTR: u32 = 0x44;
/// TIM1_BDTR's BKE, BKP and MOE, RM0383 rev 4 section 12.4.18.
const BKE: u32 = 1 << 12;
const BKP: u32 = 1 << 13;
const MOE: u32 = 1 << 15;

/// The chip with TIM1 making PWM of 18 in 72 cycles on PA8, with its inverse on
/// PA7, and TIM1_BDTR at `bdtr`. DS10314 rev 8 table 9: they are TIM1_CH1 and
/// TIM1_CH1N at AF1.
fn complementary(bdtr: u32) -> Standalone {
    let mut mcu = sleeping();
    alternate(&mut mcu, "PA8", 1);
    alternate(&mut mcu, "PA7", 1);
    write(&mut mcu, TIM1 + ARR, 71);
    write(&mut mcu, TIM1 + CCR1, 18);
    write(&mut mcu, TIM1 + CCMR1, PWM1 | 1 << 3);
    // CC1E and CC1NE.
    write(&mut mcu, TIM1 + CCER, 1 | 1 << 2);
    write(&mut mcu, TIM1 + BDTR, bdtr);
    write(&mut mcu, TIM1 + EGR, 1);
    write(&mut mcu, TIM1 + CR1, 1 << 7 | CEN);
    mcu
}

/// RM0383 rev 4 section 12.3.11: OC1 is OC1REF and OC1N its inverse, each
/// rising a dead-time later than OC1REF changes. With DTG = 9 that is 9 tDTS
/// (section 12.4.18), so of every 72 cycles OC1 is high for 9 and OC1N for 45.
#[test]
fn tim1_makes_complementary_pwm_with_a_dead_time() {
    let mut mcu = complementary(MOE | 9);
    wait(&mut mcu, 100);
    let from = mcu.now();
    wait(&mut mcu, 72 * 10);
    for (pin, high) in [("PA8", 9), ("PA7", 45)] {
        let clock = mcu.chip.clock();
        let history = mcu.nets().history(mcu.pad(pin).unwrap()).iter();
        let edges = history.filter(|&&(time, _)| time > from);
        let edges: Vec<_> =
            edges.map(|&(time, level)| (clock.edge_at_or_after(time), level)).collect();
        let rise = edges.iter().position(|&(_, level)| level == Level::High).unwrap();
        assert_eq!(edges[rise + 1].0 - edges[rise].0, high, "{pin}: the time high");
        assert_eq!(edges[rise + 2].0 - edges[rise].0, 72, "{pin}: the period");
    }
}

/// RM0383 rev 4 section 12.3.12: as the break input is at its level, high with
/// BKP set, "The MOE bit is cleared asynchronously", the outputs go inactive,
/// and "The break status flag (BIF bit in the TIMx_SR register) is set".
/// Without AOE "MOE remains low until it is written to '1' again". DS10314 rev
/// 8 table 9: TIM1_BKIN is PA6's AF1.
#[test]
fn a_break_on_bkin_turns_the_outputs_of_tim1_off() {
    let mut mcu = complementary(0);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let bkin = mcu.pad("PA6").unwrap();
    let bkin = mcu.nets_mut().driver_add(bkin, bench, Electrical::PLACEHOLDER);
    mcu.drive(bkin, Drive::Low);
    alternate(&mut mcu, "PA6", 1);
    // OSSI, so that the outputs are driven with MOE clear.
    write(&mut mcu, TIM1 + BDTR, MOE | BKE | BKP | 1 << 10);
    wait(&mut mcu, 10);
    assert_ne!(read(&mut mcu, TIM1 + BDTR) & MOE, 0);
    mcu.drive(bkin, Drive::High);
    wait(&mut mcu, 200);
    assert_eq!(read(&mut mcu, TIM1 + BDTR) & MOE, 0);
    assert_ne!(read(&mut mcu, TIM1 + SR) & 1 << 7, 0, "BIF");
    mcu.drive(bkin, Drive::Low);
    wait(&mut mcu, 200);
    assert_eq!(read(&mut mcu, TIM1 + BDTR) & MOE, 0);
    for pin in ["PA8", "PA7"] {
        assert_eq!(mcu.nets().level(mcu.pad(pin).unwrap()), Level::Low, "{pin}");
    }
}

/// RM0383 rev 4 table 37: TIM1's break has the vector 24, its update 25, its
/// trigger and commutation 26, and its captures and compares 27. BG, UG, TG,
/// COMG and CC1G of TIM1_EGR (section 12.4.6) make the events that the same
/// bits of TIM1_DIER enable (section 12.4.4). COMG needs CCPC (section 12.4.2).
#[test]
fn the_events_of_tim1_request_its_four_vectors() {
    let events = [(1 << 7, 24), (1 << 0, 25), (1 << 6, 26), (1 << 5, 26), (1 << 1, 27)];
    for (event, irq) in events {
        let mut mcu = sleeping();
        write(&mut mcu, TIM1 + CR2, 1);
        write(&mut mcu, TIM1 + DIER, event);
        write(&mut mcu, TIM1 + EGR, event);
        wait(&mut mcu, 10);
        assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low(), 1 << irq, "{event:#x}");
    }
}

/// RM0383 rev 4 table 37: "TIM1 Update interrupt and TIM10 global interrupt" is
/// one vector, which goes on being requested until neither timer does.
#[test]
fn tim1_and_tim10_share_a_vector() {
    let mut mcu = sleeping();
    let requested = |mcu: &Standalone| mcu.chip.io.interrupts(mcu.cycles()).low() == 1 << 25;
    for timer in [TIM1, TIM10] {
        write(&mut mcu, timer + DIER, 1);
        write(&mut mcu, timer + EGR, 1);
    }
    wait(&mut mcu, 10);
    assert!(requested(&mcu));
    write(&mut mcu, TIM1 + SR, 0);
    wait(&mut mcu, 10);
    assert!(requested(&mcu), "TIM10 still requests it");
    write(&mut mcu, TIM10 + SR, 0);
    wait(&mut mcu, 10);
    assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low(), 0);
}

/// RM0383 rev 4 section 12.4.18: LOCK level 1 freezes DTG, BKE, BKP and AOE,
/// and level 2 OSSR and OSSI too.
#[test]
fn lock_level_1_of_tim1_leaves_ossi_and_ossr_free() {
    const OFF_STATES: u32 = 0b11 << 10;
    for (level, after) in [(1, OFF_STATES), (2, 0)] {
        let mut mcu = sleeping();
        write(&mut mcu, TIM1 + BDTR, level << 8);
        write(&mut mcu, TIM1 + BDTR, level << 8 | OFF_STATES | 0x55);
        assert_eq!(read(&mut mcu, TIM1 + BDTR), level << 8 | after, "level {level}");
    }
}

/// RM0383 rev 4 section 12.4.13: REP is 8 bits. Section 12.4.2: OIS4, bit 14,
/// is the last of TIM1_CR2, without MMS2. Section 12.4.18: TIM1_BDTR ends at
/// MOE, bit 15, without a break filter nor a second break. Table 51 has no
/// TIM1_CCMR3, which is at 0x54 on other series.
#[test]
fn tim1_has_no_second_break_no_trgo2_and_no_channels_5_and_6() {
    let mut mcu = sleeping();
    write(&mut mcu, TIM1 + RCR, 0xFF);
    let cases = [
        (RCR, 1 << 8, "a reserved bit of TIMx_RCR"),
        (CR2, 1 << 20, "a reserved bit of TIMx_CR2"),
        (BDTR, 1 << 16, "a reserved bit of TIMx_BDTR"),
        (BDTR, 1 << 24, "a reserved bit of TIMx_BDTR"),
        (SMCR, 1 << 3, "a reserved bit of TIMx_SMCR"),
    ];
    for (offset, value, what) in cases {
        let written = mcu.write(TIM1 + offset, Size::Word, value);
        assert_eq!(written, refused("TIM1", what), "{offset:#x} {value:#x}");
    }
    let fault = PeripheralFault::NoModel { register: None, offset: 0x54 };
    assert_eq!(mcu.write(TIM1 + 0x54, Size::Word, 0), faulted("TIM1", fault));
}

/// Every request of the timers in RM0383 rev 4 tables 27 and 28 rises with its
/// event, on the signal that the DMA serves.
///
/// Sections 12.4.4 and 13.4.4: UDE, CC1DE to CC4DE, COMDE and TDE in TIMx_DIER.
/// Sections 12.4.6 and 13.4.6: the bits of TIMx_EGR that make the events.
#[test]
fn the_events_of_the_timers_request_the_dma() {
    let mut mcu = sleeping();
    for (base, requests) in [
        (0x4001_0000, "TIM1_CH1 TIM1_CH2 TIM1_CH3 TIM1_CH4 TIM1_UP TIM1_TRGI TIM1_COM"),
        (0x4000_0000, "TIM2_CH1 TIM2_CH2 TIM2_CH3 TIM2_CH4 TIM2_UP"),
        (0x4000_0400, "TIM3_CH1 TIM3_CH2 TIM3_CH3 TIM3_CH4 TIM3_UP TIM3_TRGI"),
        (0x4000_0800, "TIM4_CH1 TIM4_CH2 TIM4_CH3 TIM4_UP"),
        (0x4000_0C00, "TIM5_CH1 TIM5_CH2 TIM5_CH3 TIM5_CH4 TIM5_UP TIM5_TRGI"),
    ] {
        let tim1 = base == 0x4001_0000;
        if tim1 {
            // CCPC, without which COMG does nothing.
            write(&mut mcu, base + 0x04, 1);
        }
        write(&mut mcu, base + 0x0C, if tim1 { 0x7F00 } else { 0x5F00 });
        let level = |mcu: &Standalone, request: &str| {
            let net = mcu.nets().find(&format!("{request}_DMA")).unwrap();
            mcu.nets().level(net)
        };
        for request in requests.split(' ') {
            assert_eq!(level(&mcu, request), Level::Low, "{request}");
        }
        write(&mut mcu, base + 0x14, if tim1 { 0x7F } else { 0x5F });
        wait(&mut mcu, 2);
        for request in requests.split(' ') {
            assert_eq!(level(&mcu, request), Level::High, "{request}");
        }
    }
}

/// An update of TIM1 has DMA2's stream 5 write a burst through TIM1_DMAR, one
/// item for each of CCR1 to CCR3, and the next update the next three.
///
/// RM0383 rev 4 section 12.4.20 and its example. DBL is 2, for three transfers,
/// and DBA 13, for TIM1_CCR1 at 34h (section 12.4.19).
#[test]
fn the_dma_writes_the_compare_registers_through_tim1_dmar() {
    let (tim1, stream) = (0x4001_0000, 0x4002_6400 + 0x10 + 0x18 * 5);
    let mut mcu = sleeping();
    write(&mut mcu, RCC + 0x30, 0x1F | 1 << 22);
    for i in 0..6 {
        write(&mut mcu, 0x2000_0400 + 4 * i, 100 + i);
    }
    write(&mut mcu, tim1 + 0x48, 2 << 8 | 13);
    write(&mut mcu, tim1 + 0x0C, 1 << 8);
    write(&mut mcu, stream + 4, 6);
    write(&mut mcu, stream + 8, tim1 + 0x4C);
    write(&mut mcu, stream + 12, 0x2000_0400);
    // Channel 6, words, MINC and memory to peripheral.
    write(&mut mcu, stream, 6 << 25 | 0b10 << 13 | 0b10 << 11 | 1 << 10 | 1 << 6 | 1);
    for first in [100, 103] {
        write(&mut mcu, tim1 + 0x14, 1);
        wait(&mut mcu, 60);
        let compare = [0x34, 0x38, 0x3C, 0x40].map(|offset| read(&mut mcu, tim1 + offset));
        assert_eq!(compare, [first, first + 1, first + 2, 0]);
    }
    assert_eq!(read(&mut mcu, stream) & 1, 0, "the block is over");
}
