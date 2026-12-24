//! Tests of the STM32F411's timers TIM2 to TIM5 and TIM9 to TIM11, for what
//! they do not share with those of the other series.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;

/// RM0383 rev 4 table 1.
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
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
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
    write(&mut mcu, RCC + 0x30, 0xF);
    write(&mut mcu, RCC + 0x40, 0xF);
    write(&mut mcu, RCC + 0x44, 0b111 << 16);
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
/// TIM1 and the reserved ones are left out. A master's update is TRGO with MMS
/// 010 (section 13.4.2), and TIM10_OC and TIM11_OC are their OC1. The slave
/// counts them in external clock mode 1, with TS as the number of the trigger
/// (section 13.4.3).
#[test]
fn a_slave_counts_the_updates_of_the_master_on_each_internal_trigger() {
    let connections = [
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
        let bench = mcu.sim.add_component("bench", None);
        mcu.sim.set_rails(bench, mcu.rails);
        let etr = mcu.pad("PD2").unwrap();
        let etr = mcu.nets_mut().add_driver(etr, bench, Electrical::PLACEHOLDER);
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
        (CCMR1, 1 << 16, "a reserved TIMx_CCMRx OCxM value"),
        (CCMR1, 1 << 16 | PWM1, "a reserved TIMx_CCMRx OCxM value"),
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
        let bench = mcu.sim.add_component("bench", None);
        mcu.sim.set_rails(bench, mcu.rails);
        let input = mcu.pad("PB9").unwrap();
        let input = mcu.nets_mut().add_driver(input, bench, Electrical::PLACEHOLDER);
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
