//! The STM32G071's TIM1, TIM3, TIM16 and TIM17, where they differ from the
//! C031's: RM0444 rev 6 chapters 21, 22 and 25.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_ARM, parse_elf};

use super::{CC1E, CEN, DIR, MOE, OC1PE, TI1S, UG, ccif, cms, mode, ocm, reg};
use crate::stm32g071::{Config, device};

const TIM1: u32 = 0x4001_2C00;
const TIM2: u32 = 0x4000_0000;
const TIM3: u32 = 0x4000_0400;
const TIM6: u32 = 0x4000_1000;
const TIM7: u32 = 0x4000_1400;
const TIM15: u32 = 0x4001_4000;
const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;

/// RCC_IOPENR, RCC_APBENR1 and RCC_APBENR2, RM0444 rev 6 sections 5.4.13,
/// 5.4.15 and 5.4.16.
const IOPENR: u32 = 0x4002_1034;
const APBENR1: u32 = 0x4002_103C;
const APBENR2: u32 = 0x4002_1040;

/// A G071 with TIM1, TIM2, TIM3, TIM6, TIM7, TIM15, TIM16 and TIM17
/// clocked, APBENR1's bits 0, 1, 4 and 5 and APBENR2's bits 11 and 16 to 18,
/// sleeping in a WFI loop.
fn chip() -> Standalone {
    chip_as(Config::new(device()).params(Param::Typical))
}

/// [`chip`] with the chip that `config` describes.
pub(super) fn chip_as(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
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
    mcu.write(APBENR1, Size::Word, 0b11_0011).unwrap();
    mcu.write(APBENR2, Size::Word, 1 << 11 | 0b111 << 16).unwrap();
    mcu
}

/// `peripheral` refusing what `what` names.
fn refused(peripheral: &str, what: &'static str) -> Result<(), Fault> {
    let fault = PeripheralFault::Unmodelled { what };
    let component = Component { reference: "U1".into(), value: Some("STM32G071RBT".into()) };
    let fault = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
    Err(Fault::Component { component, fault })
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) -> Result<(), Fault> {
    mcu.write(addr, Size::Word, value)
}

/// RM0444 rev 6 sections 21.4.23 and 22.4.23: TIMx_OR1's OCREF_CLR selects
/// COMP1 (00) or COMP2 (01) for OCREF clear. 10, COMP3, is on the G0B1 and
/// G0C1 only, and 11 is reserved.
#[test]
fn or1_selects_comp1_or_comp2_for_ocref_clear() {
    let mut mcu = chip();
    for (name, base) in [("TIM1", TIM1), ("TIM3", TIM3)] {
        assert_eq!(write(&mut mcu, base + 0x50, 0b01), Ok(()), "{name}");
        assert_eq!(mcu.read(base + 0x50, Size::Word), Ok(0b01), "{name}");
        let reserved = refused(name, "a reserved TIMx_OR1 OCREF_CLR value");
        assert_eq!(write(&mut mcu, base + 0x50, 0b10), reserved, "{name}");
        let reserved = refused(name, "a reserved bit of TIMx_OR1");
        assert_eq!(write(&mut mcu, base + 0x50, 1 << 2), reserved, "{name}");
    }
}

/// RM0444 rev 6 section 21.4.27: TIM1_AF1's ETRSEL selects COMP1 (0001),
/// COMP2 (0010) or one of the ADC's analog watchdogs (0011 to 0101). Section
/// 22.4.26: TIM3's selects COMP1 or COMP2. COMP3, 0110, is on the G0B1 and
/// G0C1 only, and the other values are reserved.
#[test]
fn etrsel_names_the_comparators_and_the_adc_watchdogs() {
    let mut mcu = chip();
    for (name, base) in [("TIM1", TIM1), ("TIM3", TIM3)] {
        let comp1 = refused(name, "COMP1 as the timer's ETR source (TIMx_AF1 ETRSEL)");
        assert_eq!(write(&mut mcu, base + 0x60, 0b0001 << 14), comp1, "{name}");
        let comp2 = refused(name, "COMP2 as the timer's ETR source (TIMx_AF1 ETRSEL)");
        assert_eq!(write(&mut mcu, base + 0x60, 0b0010 << 14), comp2, "{name}");
        let reserved = refused(name, "a reserved TIMx_AF1 ETRSEL value");
        assert_eq!(write(&mut mcu, base + 0x60, 0b0110 << 14), reserved, "{name}");
    }
    let watchdog =
        refused("TIM1", "an ADC analog watchdog as the timer's ETR source (TIMx_AF1 ETRSEL)");
    assert_eq!(write(&mut mcu, TIM1 + 0x60, 1 | 0b0101 << 14), watchdog);
    let reserved = refused("TIM3", "a reserved TIMx_AF1 ETRSEL value");
    assert_eq!(write(&mut mcu, TIM3 + 0x60, 0b0011 << 14), reserved);
}

/// RM0444 rev 6 sections 21.4.27, 21.4.28 and 25.6.17: BKCMP1E and BKCMP2E
/// in TIM1_AF1 and TIMx_AF1, and BK2CMP1E and BK2CMP2E in TIM1_AF2, let
/// COMP1 and COMP2 break the outputs. Their polarity bits are kept.
/// BKCMP3E and BKCMP3P are on the G0B1 and G0C1 only.
#[test]
fn the_comparators_as_break_inputs_are_refused() {
    let mut mcu = chip();
    let comparators = "COMP1 or COMP2 as a timer break input (BKCMPxE, BK2CMPxE)";
    for (name, base) in [("TIM1", TIM1), ("TIM16", TIM16), ("TIM17", TIM17)] {
        assert_eq!(write(&mut mcu, base + 0x60, 1 | 1 << 1), refused(name, comparators), "{name}");
        assert_eq!(write(&mut mcu, base + 0x60, 1 | 1 << 2), refused(name, comparators), "{name}");
        assert_eq!(write(&mut mcu, base + 0x60, 1 | 0b11 << 10), Ok(()), "{name}");
        assert_eq!(mcu.read(base + 0x60, Size::Word), Ok(1 | 0b11 << 10), "{name}");
        let reserved = refused(name, "a reserved bit of TIMx_AF1");
        assert_eq!(write(&mut mcu, base + 0x60, 1 | 1 << 3), reserved, "{name}");
    }
    assert_eq!(write(&mut mcu, TIM1 + 0x64, 1 | 1 << 2), refused("TIM1", comparators));
    assert_eq!(write(&mut mcu, TIM1 + 0x64, 1 | 0b11 << 10), Ok(()));
    let reserved = refused("TIM1", "a reserved bit of TIMx_AF2");
    assert_eq!(write(&mut mcu, TIM1 + 0x64, 1 | 1 << 12), reserved);
}

/// RM0444 rev 6 sections 21.4.29 and 22.4.29: TI1SEL's 0001 selects COMP1
/// and TI2SEL's COMP2. TI3SEL's 0001, COMP3, is on the G0B1 and G0C1 only,
/// and the other values are reserved.
#[test]
fn tisel_names_the_comparators_on_tim1_and_tim3() {
    let mut mcu = chip();
    for (name, base) in [("TIM1", TIM1), ("TIM3", TIM3)] {
        let comp1 = refused(name, "COMP1 as the timer's TI1 input (TIMx_TISEL TI1SEL)");
        assert_eq!(write(&mut mcu, base + 0x68, 0b0001), comp1, "{name}");
        let comp2 = refused(name, "COMP2 as the timer's TI2 input (TIMx_TISEL TI2SEL)");
        assert_eq!(write(&mut mcu, base + 0x68, 0b0001 << 8), comp2, "{name}");
        let reserved = refused(name, "a reserved TIMx_TISEL value");
        assert_eq!(write(&mut mcu, base + 0x68, 0b0001 << 16), reserved, "{name}");
        assert_eq!(write(&mut mcu, base + 0x68, 0b0010), reserved, "{name}");
    }
}

/// The G071's TIM3 drives PWM on its pin as the C031's does.
///
/// RM0444 rev 6 section 22.3.9: in PWM mode 1 (OC1M = 0110, section
/// 22.4.8) the channel is high while the counter is below CCR1, in a period
/// of ARR + 1 counts. DS12232 rev 5 table 13: PA6's AF1 is TIM3_CH1.
#[test]
fn tim3_drives_pwm_on_its_pin() {
    let mut mcu = chip();
    let pa6 = mcu.pad("PA6").unwrap();
    mcu.write(IOPENR, Size::Word, 1).unwrap();
    // GPIOA_AFRL's AF1 on PA6, and MODER's alternate function mode.
    mcu.write(0x5000_0020, Size::Word, 1 << 24).unwrap();
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_EFFF).unwrap();
    mcu.write(TIM3 + 0x18, Size::Word, 0b110 << 4).unwrap();
    mcu.write(TIM3 + 0x20, Size::Half, 1).unwrap();
    mcu.write(TIM3 + 0x2C, Size::Half, 15).unwrap();
    mcu.write(TIM3 + 0x34, Size::Half, 4).unwrap();
    mcu.write(TIM3, Size::Half, 1).unwrap();
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_us(3)), Ok(Stop::Deadline));
    let edges: Vec<_> =
        mcu.nets().history(pa6).iter().filter(|&&(t, _)| t > start).copied().collect();
    let rises: Vec<_> = edges.iter().filter(|&&(_, level)| level == Level::High).collect();
    let fall = edges.iter().find(|&&(t, level)| level == Level::Low && t > rises[0].0).unwrap();
    // 16 counts of 62.5 ns at 16 MHz: high for 4 of them.
    assert_eq!(rises[1].0 - rises[0].0, Time::from_us(1));
    assert_eq!(fall.0 - rises[0].0, Time::from_ns(250));
}

// ---- TIM2 ----

/// RM0444 rev 6 sections 22.4.12, 22.4.15 and 22.4.16: TIM2's CNT, ARR and
/// CCRx are 32 bits, and ARR resets to 0xFFFF_FFFF.
#[test]
fn tim2_counts_compares_and_overflows_across_32_bits() {
    let mut mcu = chip();
    assert_eq!(mcu.read(TIM2 + 0x2C, Size::Word), Ok(0xFFFF_FFFF));
    write(&mut mcu, TIM2 + 0x24, 0xFFFF_FFF0).unwrap();
    write(&mut mcu, TIM2 + 0x34, 0xFFFF_FFF8).unwrap();
    write(&mut mcu, TIM2, 1).unwrap();
    let start = mcu.now();
    // At 16 MHz, 1 µs is 16 ticks: the counter matches CCR1 after 8 and
    // overflows to 0 after 16, which sets UIF (section 22.4.5), and matches
    // CCR2 to CCR4, which are 0.
    assert_eq!(mcu.advance_to(start + Time::from_ns(750)), Ok(Stop::Deadline));
    let cnt = mcu.read(TIM2 + 0x24, Size::Word).unwrap();
    assert!((0xFFFF_FFF8..0xFFFF_FFFF).contains(&cnt), "{cnt:#x}");
    assert_eq!(mcu.read(TIM2 + 0x10, Size::Word), Ok(1 << 1));
    assert_eq!(mcu.advance_to(start + Time::from_ns(1250)), Ok(Stop::Deadline));
    let cnt = mcu.read(TIM2 + 0x24, Size::Word).unwrap();
    assert!(cnt < 0x10, "{cnt:#x}");
    assert_eq!(mcu.read(TIM2 + 0x10, Size::Word), Ok(0b1_1111));
}

/// RM0444 rev 6 sections 22.3.5 and 22.4.16: a capture copies the counter
/// into CCR1, all 32 bits of it on TIM2. DS12232 rev 5 table 13: PA5's AF2 is
/// TIM2_CH1_ETR.
#[test]
fn tim2_captures_all_32_bits() {
    let mut mcu = chip();
    let pa5 = mcu.pad("PA5").unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let driver = mcu.nets_mut().add_driver(pa5, bench, Electrical::PLACEHOLDER);
    mcu.schedule_drive(driver, Drive::Low, mcu.now());
    mcu.write(IOPENR, Size::Word, 1).unwrap();
    mcu.write(0x5000_0020, Size::Word, 2 << 20).unwrap();
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_FBFF).unwrap();
    // CC1S = 01: channel 1 captures TI1 (section 22.4.7), on rising edges.
    write(&mut mcu, TIM2 + 0x18, 0b01).unwrap();
    write(&mut mcu, TIM2 + 0x20, 1).unwrap();
    write(&mut mcu, TIM2 + 0x24, 0x1234_0000).unwrap();
    write(&mut mcu, TIM2, 1).unwrap();
    let start = mcu.now();
    mcu.schedule_drive(driver, Drive::High, start + Time::from_us(1));
    assert_eq!(mcu.advance_to(start + Time::from_us(2)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(TIM2 + 0x10, Size::Word).unwrap() & 1 << 1, 1 << 1);
    // 16 ticks in the microsecond before the edge, and a few more to pass
    // the GPIO port.
    let ccr1 = mcu.read(TIM2 + 0x34, Size::Word).unwrap();
    assert!((0x1234_0010..0x1234_0018).contains(&ccr1), "{ccr1:#x}");
}

/// RM0444 rev 6 section 2.1: the APB bridge copies a halfword into both
/// halves of the word. A revision B STM32G071 on a NUCLEO-G071RB does so for
/// TIM2 (ENG-1147, 2026-12-22): a halfword write of 0x1234 to TIM2_ARR reads
/// back as 0x1234_1234.
#[test]
fn a_halfword_written_to_tim2_arr_lands_in_both_halves() {
    let mut mcu = chip();
    mcu.write(TIM2 + 0x2C, Size::Half, 0x1234).unwrap();
    assert_eq!(mcu.read(TIM2 + 0x2C, Size::Word), Ok(0x1234_1234));
    mcu.write(TIM2 + 0x2E, Size::Half, 0x5678).unwrap();
    assert_eq!(mcu.read(TIM2 + 0x2C, Size::Word), Ok(0x5678_5678), "from the upper half too");
}

/// RM0444 rev 6 sections 22.4.12 and 22.4.13: bit 31 of TIM2_CNT reads as
/// CNT[31], or UIFCPY, a read-only copy of UIF, with UIFREMAP set in
/// TIMx_CR1 (section 22.4.1).
///
/// The manual leaves open what a write does to CNT[31] while UIFCPY hides it.
/// A revision B STM32G071 on a NUCLEO-G071RB takes bit 31 of the written
/// value as CNT[31] either way (ENG-1147, 2026-12-22). With CNT 0x8000_0005
/// and UIFREMAP set, a write of 7 makes it 7. With UIF set, a write of
/// 0x8000_0009 makes it 0x8000_0009.
#[test]
fn bit_31_of_tim2_cnt_is_uifcpy_with_uifremap() {
    let mut mcu = chip();
    let uifremap = 1 << 11;
    write(&mut mcu, TIM2 + 0x24, 0x8000_0005).unwrap();
    assert_eq!(mcu.read(TIM2 + 0x24, Size::Word), Ok(0x8000_0005));
    write(&mut mcu, TIM2, uifremap).unwrap();
    assert_eq!(mcu.read(TIM2 + 0x24, Size::Word), Ok(0x0000_0005));
    write(&mut mcu, TIM2 + 0x24, 7).unwrap();
    write(&mut mcu, TIM2, 0).unwrap();
    assert_eq!(mcu.read(TIM2 + 0x24, Size::Word), Ok(7), "the write cleared CNT[31]");
    write(&mut mcu, TIM2, uifremap).unwrap();
    // UG sets UIF and clears the counter (section 22.4.6).
    write(&mut mcu, TIM2 + 0x14, 1).unwrap();
    assert_eq!(mcu.read(TIM2 + 0x24, Size::Word), Ok(0x8000_0000));
    write(&mut mcu, TIM2 + 0x24, 0x8000_0009).unwrap();
    assert_eq!(mcu.read(TIM2 + 0x24, Size::Word), Ok(0x8000_0009));
    write(&mut mcu, TIM2, 0).unwrap();
    assert_eq!(mcu.read(TIM2 + 0x24, Size::Word), Ok(0x8000_0009), "the write set CNT[31]");
}

/// RM0444 rev 6 section 22.4.25: TIM2_AF1's ETRSEL 0011 selects the LSE,
/// which the model refuses by name, as it does the comparators.
#[test]
fn tim2_etrsel_names_the_lse() {
    let mut mcu = chip();
    let lse = refused("TIM2", "the LSE as the timer's ETR source (TIMx_AF1 ETRSEL)");
    assert_eq!(write(&mut mcu, TIM2 + 0x60, 0b0011 << 14), lse);
    let comp1 = refused("TIM2", "COMP1 as the timer's ETR source (TIMx_AF1 ETRSEL)");
    assert_eq!(write(&mut mcu, TIM2 + 0x60, 0b0001 << 14), comp1);
    let reserved = refused("TIM2", "a reserved TIMx_AF1 ETRSEL value");
    assert_eq!(write(&mut mcu, TIM2 + 0x60, 0b0100 << 14), reserved);
}

/// RM0444 rev 6 section 22.4.21 draws TIMx_DMAR 16 bits wide, also for
/// TIM2, but on a revision B STM32G071 on a NUCLEO-G071RB a burst's word
/// moves all 32 bits of TIM2's ARR and CCRx, a halfword written lands in both
/// halves, and a halfword read is the low half. The bench's accesses stand in
/// for the DMA's. Section 22.4.20: DBA counts words from TIMx_CR1.
#[test]
fn a_tim2_burst_moves_all_32_bits_of_a_register() {
    let mut mcu = chip();
    write(&mut mcu, TIM2 + reg::DCR, reg::ARR / 4).unwrap();
    write(&mut mcu, TIM2 + reg::DMAR, 0x1234_5678).unwrap();
    assert_eq!(mcu.read(TIM2 + reg::ARR, Size::Word), Ok(0x1234_5678));
    mcu.write(TIM2 + reg::DMAR, Size::Half, 0xBEEF).unwrap();
    assert_eq!(mcu.read(TIM2 + reg::ARR, Size::Word), Ok(0xBEEF_BEEF));
    write(&mut mcu, TIM2 + reg::CCR1, 0xAABB_CCDD).unwrap();
    write(&mut mcu, TIM2 + reg::DCR, reg::CCR1 / 4).unwrap();
    assert_eq!(mcu.read(TIM2 + reg::DMAR, Size::Word), Ok(0xAABB_CCDD));
    assert_eq!(mcu.read(TIM2 + reg::DMAR, Size::Half), Ok(0xCCDD));
}

/// A G071 running `elf`, with the timers clocked as [`chip`] has them.
fn running(elf: &[u8]) -> Standalone {
    let mut mcu =
        Standalone::new(Config::new(device()).params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    mcu.write(APBENR1, Size::Word, 0b11_0011).unwrap();
    mcu.write(APBENR2, Size::Word, 1 << 11 | 0b111 << 16).unwrap();
    mcu
}

/// RM0444 rev 6 section 22.4.21 describes TIMx_DMAR for the DMA. A revision B
/// STM32G071 on a NUCLEO-G071RB lets the core use it as well, on TIM1, TIM2
/// and TIM3: its accesses reach the registers from DBA on and move the index,
/// which goes back to 0 after DBL.
#[test]
fn the_core_may_use_tim2_dmar() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000 @ TIM2
            ldr r1, =(1 << 8) | 13 @ DBL 1, DBA CCR1
            str r1, [r0, #0x48]
            movs r1, #0x55
            str r1, [r0, #0x4C]
            movs r1, #0x66
            str r1, [r0, #0x4C]
            ldr r1, [r0, #0x4C]
            ldr r2, =0x20000800
            str r1, [r2]
            b .
        "
    );
    let mut mcu = running(elf);
    assert_eq!(mcu.advance_to(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(TIM2 + reg::CCR1, Size::Word), Ok(0x55));
    assert_eq!(mcu.read(TIM2 + reg::CCR2, Size::Word), Ok(0x66));
    assert_eq!(mcu.read(0x2000_0800, Size::Word), Ok(0x55));
}

/// The core's accesses to TIM15_DMAR, which were not measured, are refused.
#[test]
fn the_core_may_not_use_tim15_dmar() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x4001404C @ TIM15_DMAR
            ldr r1, [r0]
            b .
        "
    );
    let mut mcu = running(elf);
    let what = "an access to TIMx_DMAR from the core, which the manual describes for DMA bursts \
                only";
    assert_eq!(mcu.advance_to(Time::from_us(10)).map(|_| ()), refused("TIM15", what));
}

/// The core's access to TIMx_DMAR in the middle of a burst that the DMA
/// serves, whose index both move, is refused. The bench's access stands in
/// for the DMA's.
#[test]
fn the_core_may_not_use_dmar_in_the_middle_of_a_dma_burst() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x4000004C @ TIM2_DMAR
            movs r1, #0x22
            str r1, [r0]
            b .
        "
    );
    let mut mcu = running(elf);
    write(&mut mcu, TIM2 + reg::DCR, (1 << 8) | (reg::CCR1 / 4)).unwrap();
    write(&mut mcu, TIM2 + reg::DMAR, 0x11).unwrap();
    let what = "an access to TIMx_DMAR from the core in the middle of a DMA burst";
    assert_eq!(mcu.advance_to(Time::from_us(10)).map(|_| ()), refused("TIM2", what));
}

/// TIM2 drives PWM with a period of more than 16 bits on its pin.
///
/// RM0444 rev 6 section 22.3.9: in PWM mode 1 the channel is high while the
/// counter is below CCR1, in a period of ARR + 1 counts. DS12232 rev 5 table
/// 13: PA5's AF2 is TIM2_CH1_ETR.
#[test]
fn tim2_drives_pwm_with_a_32_bit_period() {
    let mut mcu = chip();
    let pa5 = mcu.pad("PA5").unwrap();
    mcu.write(IOPENR, Size::Word, 1).unwrap();
    // GPIOA_AFRL's AF2 on PA5, and MODER's alternate function mode.
    mcu.write(0x5000_0020, Size::Word, 2 << 20).unwrap();
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_FBFF).unwrap();
    mcu.write(TIM2 + 0x18, Size::Word, 0b110 << 4).unwrap();
    mcu.write(TIM2 + 0x20, Size::Half, 1).unwrap();
    mcu.write(TIM2 + 0x2C, Size::Word, 99_999).unwrap();
    mcu.write(TIM2 + 0x34, Size::Word, 70_000).unwrap();
    mcu.write(TIM2, Size::Half, 1).unwrap();
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_ms(13)), Ok(Stop::Deadline));
    let edges: Vec<_> =
        mcu.nets().history(pa5).iter().filter(|&&(t, _)| t > start).copied().collect();
    let rises: Vec<_> = edges.iter().filter(|&&(_, level)| level == Level::High).collect();
    let fall = edges.iter().find(|&&(t, level)| level == Level::Low && t > rises[0].0).unwrap();
    // 100 000 counts of 62.5 ns at 16 MHz: high for 70 000 of them.
    assert_eq!(rises[1].0 - rises[0].0, Time::from_us(6250));
    assert_eq!(fall.0 - rises[0].0, Time::from_us(4375));
}

// ---- TIM6 and TIM7 ----

/// RM0444 rev 6 section 23.3.2: the basic timers count up from 0 to ARR,
/// and the overflow is an update event, which sets UIF (section 23.4.4).
/// With UIE (section 23.4.3) it requests the interrupt, on vector 17 for TIM6
/// and 18 for TIM7 (table 61).
#[test]
fn the_basic_timers_count_and_request_their_interrupts() {
    for (name, base, line) in [("TIM6", TIM6, 17), ("TIM7", TIM7, 18)] {
        let mut mcu = chip();
        // PSC = 15: a count per microsecond at 16 MHz. ARR = 9: an update
        // every 10 µs.
        write(&mut mcu, base + 0x28, 15).unwrap();
        write(&mut mcu, base + 0x2C, 9).unwrap();
        write(&mut mcu, base + 0x14, 1).unwrap();
        write(&mut mcu, base + 0x10, 0).unwrap();
        write(&mut mcu, base + 0x0C, 1).unwrap();
        write(&mut mcu, base, 1).unwrap();
        let start = mcu.now();
        assert_eq!(mcu.advance_to(start + Time::from_ns(4500)), Ok(Stop::Deadline));
        assert_eq!(mcu.read(base + 0x24, Size::Word), Ok(4), "{name}");
        assert_eq!(mcu.read(base + 0x10, Size::Word), Ok(0), "{name}");
        assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low() >> line & 1, 0, "{name}");
        assert_eq!(mcu.advance_to(start + Time::from_ns(10_500)), Ok(Stop::Deadline));
        assert_eq!(mcu.read(base + 0x24, Size::Word), Ok(0), "{name}");
        assert_eq!(mcu.read(base + 0x10, Size::Word), Ok(1), "{name}");
        assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low() >> line & 1, 1, "{name}");
    }
}

/// RM0444 rev 6 section 23.4.3: UDE makes the update event request the DMA,
/// on TIM6_UP and TIM7_UP (table 55).
#[test]
fn the_basic_timers_request_the_dma_at_the_update() {
    for (name, base) in [("TIM6", TIM6), ("TIM7", TIM7)] {
        let mut mcu = chip();
        let request = mcu.nets().find(&format!("{name}_UP_DMA")).unwrap();
        write(&mut mcu, base + 0x2C, 9).unwrap();
        write(&mut mcu, base + 0x0C, 1 << 8).unwrap();
        write(&mut mcu, base, 1).unwrap();
        assert_eq!(mcu.nets().level(request), Level::Low, "{name}");
        let start = mcu.now();
        assert_eq!(mcu.advance_to(start + Time::from_ns(1000)), Ok(Stop::Deadline));
        assert_eq!(mcu.nets().level(request), Level::High, "{name}");
    }
}

/// RM0444 rev 6 section 23.4 and table 126: the basic timers have no
/// channels, so no TIMx_CCMRx, TIMx_CCER or TIMx_CCRx, no TIMx_DCR or
/// TIMx_DMAR, and no TIMx_TISEL. Section 23.4.1: TIMx_CR1 has no CKD, DIR or
/// CMS.
#[test]
fn the_basic_timers_have_no_channels() {
    let mut mcu = chip();
    for offset in [0x18, 0x20, 0x34, 0x48, 0x4C, 0x68] {
        let result = mcu.read(TIM6 + offset, Size::Word);
        let fault = ComponentFault::Peripheral {
            peripheral: "TIM6".into(),
            fault: PeripheralFault::NoModel { register: None, offset },
        };
        let component = Component { reference: "U1".into(), value: Some("STM32G071RBT".into()) };
        assert_eq!(result, Err(Fault::Component { component, fault }), "{offset:#x}");
    }
    for value in [1 << 4, 0b11 << 5, 1 << 8] {
        let reserved = refused("TIM6", "a reserved bit of TIMx_CR1");
        assert_eq!(write(&mut mcu, TIM6, value), reserved, "{value:#x}");
    }
}

/// RM0444 rev 6 section 23.4.2: MMS has reset, enable and update alone on the
/// basic timers, which have no channels.
#[test]
fn the_basic_timers_have_no_channel_to_put_on_trgo() {
    let mut mcu = chip();
    for mms in 0b000..=0b111 {
        let refusal = refused("TIM6", "a reserved TIMx_CR2 MMS value");
        let expected = if mms <= 0b010 { Ok(()) } else { refusal };
        assert_eq!(write(&mut mcu, TIM6 + 0x04, mms << 4), expected, "MMS {mms:03b}");
    }
    let reserved = refused("TIM6", "a reserved bit of TIMx_CR2");
    assert_eq!(write(&mut mcu, TIM6 + 0x04, 1 << 7), reserved);
}

// ---- TIM15 ----

/// The times after `start` at which `net` went high, and low.
fn edges(mcu: &Standalone, net: NetId, start: Time) -> (Vec<Time>, Vec<Time>) {
    let after = mcu.nets().history(net).iter().filter(|&&(t, _)| t > start);
    let (high, low): (Vec<_>, Vec<_>) = after.partition(|&&(_, level)| level == Level::High);
    (high.iter().map(|&&(t, _)| t).collect(), low.iter().map(|&&(t, _)| t).collect())
}

/// TIM15 drives PWM on its two channels and the complementary output of the
/// first.
///
/// RM0444 rev 6 section 25.4.10: in PWM mode 1 a channel is high while the
/// counter is below CCRx. Section 25.4.12 and table 131: with CC1E, CC1NE
/// and MOE set and no dead-time, OC1N is the inverse of OC1. DS12232 rev 5
/// table 13: PA1's, PA2's and PA3's AF5 are TIM15_CH1N, TIM15_CH1 and
/// TIM15_CH2.
#[test]
fn tim15_drives_pwm_on_both_channels_and_the_complementary_output() {
    let mut mcu = chip();
    let [ch1n, ch1, ch2] = ["PA1", "PA2", "PA3"].map(|pin| mcu.pad(pin).unwrap());
    mcu.write(IOPENR, Size::Word, 1).unwrap();
    // GPIOA_AFRL's AF5 on PA1 to PA3, and MODER's alternate function mode.
    mcu.write(0x5000_0020, Size::Word, 0x5550).unwrap();
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_FFAB).unwrap();
    // OC1M and OC2M 0110, PWM mode 1 (section 25.5.8).
    write(&mut mcu, TIM15 + 0x18, 0b110 << 4 | 0b110 << 12).unwrap();
    // CC1E, CC1NE and CC2E (section 25.5.9), and MOE (section 25.5.16).
    write(&mut mcu, TIM15 + 0x20, 1 | 1 << 2 | 1 << 4).unwrap();
    write(&mut mcu, TIM15 + 0x44, 1 << 15).unwrap();
    write(&mut mcu, TIM15 + 0x2C, 15).unwrap();
    write(&mut mcu, TIM15 + 0x34, 4).unwrap();
    write(&mut mcu, TIM15 + 0x38, 8).unwrap();
    write(&mut mcu, TIM15, 1).unwrap();
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_us(3)), Ok(Stop::Deadline));
    // 16 counts of 62.5 ns at 16 MHz: CH1 high for 4 of them, CH2 for 8.
    let (rises, falls) = edges(&mcu, ch1, start);
    assert_eq!(rises[1] - rises[0], Time::from_us(1));
    let fall = falls.iter().find(|&&t| t > rises[0]).unwrap();
    assert_eq!(*fall - rises[0], Time::from_ns(250));
    let (n_rises, n_falls) = edges(&mcu, ch1n, start);
    assert!(n_falls.contains(&rises[0]), "{n_falls:?}");
    assert!(n_rises.contains(fall), "{n_rises:?}");
    let (rises, falls) = edges(&mcu, ch2, start);
    assert_eq!(rises[1] - rises[0], Time::from_us(1));
    let fall = falls.iter().find(|&&t| t > rises[0]).unwrap();
    assert_eq!(*fall - rises[0], Time::from_ns(500));
}

/// RM0444 rev 6 section 25.5.8: TIM15's OCxM has the combined PWM modes,
/// 1100 and 1101, and no asymmetric ones: 1110 and
/// 1111 are reserved. Nor has it OCxCE: bit 7 is reserved.
#[test]
fn tim15_has_combined_but_not_asymmetric_pwm() {
    let mut mcu = chip();
    let ocm = |mode: u32| (mode & 0b111) << 4 | (mode >> 3) << 16;
    assert_eq!(write(&mut mcu, TIM15 + 0x18, ocm(0b1100)), Ok(()));
    let reserved = refused("TIM15", "a reserved TIMx_CCMRx OCxM value");
    assert_eq!(write(&mut mcu, TIM15 + 0x18, ocm(0b1110)), reserved);
    let reserved = refused("TIM15", "a reserved bit of TIMx_CCMRx");
    assert_eq!(write(&mut mcu, TIM15 + 0x18, 1 << 7), reserved);
}

/// A compare on TIM15's channel 2 requests the DMA on TIM15_CH2 with CC2DE.
///
/// Sources disagree. RM0444 rev 6 section 25.5.4 gives TIM15_DIER CC1DE but
/// no CC2DE, and table 55 has a TIM15_CH2 request. A revision B STM32G071 on
/// a NUCLEO-G071RB takes a write of CC2DE, bit 10, as of CC1DE (ENG-1147,
/// 2026-12-22). The model has the request, as the hardware has its enable.
#[test]
fn tim15_requests_the_dma_at_a_compare_on_channel_2() {
    let mut mcu = chip();
    let request = mcu.nets().find("TIM15_CH2_DMA").unwrap();
    write(&mut mcu, TIM15 + 0x2C, 9).unwrap(); // ARR
    write(&mut mcu, TIM15 + 0x38, 5).unwrap(); // CCR2
    write(&mut mcu, TIM15 + 0x0C, 1 << 10).unwrap(); // DIER: CC2DE
    write(&mut mcu, TIM15, 1).unwrap(); // CR1: CEN
    assert_eq!(mcu.nets().level(request), Level::Low);
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_ns(1000)), Ok(Stop::Deadline));
    assert_eq!(mcu.nets().level(request), Level::High);
}

/// RM0444 rev 6 section 25.5.3: TIM15_SMCR has SMS, TS and MSM, but no ETR
/// settings.
#[test]
fn tim15_has_no_etr() {
    let mut mcu = chip();
    let reserved = refused("TIM15", "a reserved bit of TIMx_SMCR");
    for bit in [3, 8, 14, 15] {
        assert_eq!(write(&mut mcu, TIM15 + 0x08, 1 << bit), reserved, "{bit}");
    }
}

/// RM0444 rev 6 section 25.5.3: TIM15's SMS has the reset, gated, trigger,
/// external clock and combined modes, and 0001 to 0011, the encoder modes of
/// other timers, are reserved. Table 130 names its triggers: TIM2, TIM3 and OC1
/// of TIM16 and TIM17.
#[test]
fn tim15_follows_the_triggers_of_table_130_without_encoder_modes() {
    for (trigger, name, value) in [(0, TIM2, 0x10), (1, TIM3, 0x10)] {
        let mut mcu = chip();
        write(&mut mcu, name + 0x04, value).unwrap(); // CR2: MMS = 001, CEN
        write(&mut mcu, TIM15 + 0x08, trigger << 4 | 0b110).unwrap(); // SMCR
        assert_eq!(mcu.read(TIM15, Size::Word), Ok(0));
        write(&mut mcu, name, 1).unwrap(); // CR1: CEN
        mcu.advance_to(Time::from_us(100)).unwrap();
        assert_eq!(mcu.read(TIM15, Size::Word), Ok(1), "ITR{trigger} starts TIM15");
    }
    let mut mcu = chip();
    let reserved = refused("TIM15", "a reserved TIMx_SMCR SMS value");
    assert_eq!(write(&mut mcu, TIM15 + 0x08, 0b011), reserved);
}

/// RM0444 rev 6 tables 119, 123 and 130 name every internal trigger of the
/// STM32G071's timers.
#[test]
fn the_g0s_timers_have_all_four_internal_triggers() {
    let mut mcu = chip();
    for base in [TIM1, TIM2, TIM3, TIM15] {
        for trigger in 0..4 {
            assert_eq!(write(&mut mcu, base + 0x08, trigger << 4 | 0b100), Ok(()));
            assert_eq!(write(&mut mcu, base + 0x08, 0), Ok(()));
        }
    }
}

/// RM0444 rev 6 section 25.5.20: TIM15's TI1SEL selects TIM2's or TIM3's
/// IC1, and TI2SEL their IC2. Section 25.5.19: BKCMP1E and BKCMP2E let the
/// comparators break the outputs.
#[test]
fn tim15_names_its_other_inputs() {
    let mut mcu = chip();
    let tim2 = refused("TIM15", "TIM2's IC1 as TIM15's TI1 input (TIM15_TISEL TI1SEL)");
    assert_eq!(write(&mut mcu, TIM15 + 0x68, 0b0001), tim2);
    let tim3 = refused("TIM15", "TIM3's IC2 as TIM15's TI2 input (TIM15_TISEL TI2SEL)");
    assert_eq!(write(&mut mcu, TIM15 + 0x68, 0b0010 << 8), tim3);
    let reserved = refused("TIM15", "a reserved TIMx_TISEL value");
    assert_eq!(write(&mut mcu, TIM15 + 0x68, 0b0011), reserved);
    let comparators = refused("TIM15", "COMP1 or COMP2 as a timer break input (BKCMPxE, BK2CMPxE)");
    assert_eq!(write(&mut mcu, TIM15 + 0x60, 1 | 1 << 1), comparators);
}

/// RCC_CFGR, RM0444 rev 6 section 5.4.3: HPRE is bits 11:8 and PPRE bits 14:12.
const CFGR: u32 = 0x4002_1008;
const HPRE_2: u32 = 0b1000 << 8;
const PPRE_4: u32 = 0b101 << 12;
const PPRE_8: u32 = 0b110 << 12;

/// A G071 of `revision`.
fn revision(revision: &str) -> Standalone {
    chip_as(Config::new(device()).revision(revision).unwrap())
}

/// What the counter of `timer` counts in 10 µs, with the APB prescaler at 4.
fn counted(mcu: &mut Standalone, timer: u32) -> u32 {
    write(mcu, CFGR, PPRE_4).unwrap();
    write(mcu, timer, 1).unwrap();
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_us(10)), Ok(Stop::Deadline));
    mcu.read(timer + 0x24, Size::Word).unwrap()
}

/// On revision B, TIM16 and TIM17 count SYSCLK whatever the APB prescaler. The
/// other timers and revisions count TIMPCLK, twice PCLK.
///
/// ES0418 rev 6 section 2.8.6 and table 3. RM0444 rev 6 section 5.2.
#[test]
fn tim16_and_tim17_count_sysclk_on_revision_b_only() {
    // 10 µs of SYSCLK at 16 MHz, and of TIMPCLK at 8 MHz, but for a few cycles
    // of the accesses.
    let (sysclk, timpclk) = (155..=165, 75..=85);
    for (name, timer, expected) in [
        ("B", TIM16, &sysclk),
        ("B", TIM17, &sysclk),
        ("B", TIM15, &timpclk),
        ("Y", TIM16, &timpclk),
        ("X", TIM16, &timpclk),
        ("X", TIM17, &timpclk),
    ] {
        let count = counted(&mut revision(name), timer);
        assert!(expected.contains(&count), "revision {name}, {timer:#x}: {count}");
    }
}

/// ES0418 rev 6 section 2.8.6: "fully functional as long as the
/// SYSCLK-to-PCLK frequency ratio remains smaller than or equal to four".
#[test]
fn a_ratio_of_sysclk_to_pclk_above_4_is_a_finding_for_tim16_on_revision_b() {
    let start = |name: &str, cfgr: u32| {
        let mut mcu = revision(name);
        write(&mut mcu, CFGR, cfgr).unwrap();
        write(&mut mcu, TIM16, 1)?;
        let end = mcu.now() + Time::from_us(1);
        mcu.advance_to(end)
    };
    // SYSCLK at 8 times PCLK, by the APB prescaler alone or by both.
    for cfgr in [PPRE_8, HPRE_2 | PPRE_4] {
        let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
            start("B", cfgr)
        else {
            panic!("no finding with {cfgr:#x}")
        };
        assert_eq!(kind, FindingKind::Erratum);
        assert!(by.contains("ES0418 rev 6 section 2.8.6"), "{by}");
        assert_eq!(start("Y", cfgr), Ok(Stop::Deadline));
    }
    assert_eq!(start("B", HPRE_2 | 0b100 << 12), Ok(Stop::Deadline), "4 times PCLK");
}

/// What the counters of TIM15 and TIM16 count in 10 µs after RCC_CFGR is
/// written with `cfgr`.
fn counted_with(mcu: &mut Standalone, cfgr: u32) -> [u32; 2] {
    write(mcu, CFGR, cfgr).unwrap();
    for timer in [TIM15, TIM16] {
        write(mcu, timer + 0x24, 0).unwrap();
        write(mcu, timer, 1).unwrap();
    }
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_us(10)), Ok(Stop::Deadline));
    [TIM15, TIM16].map(|timer| mcu.read(timer + 0x24, Size::Word).unwrap())
}

/// On revision B, TIM16 and TIM17 count SYSCLK with the AHB prescaler above
/// 1 too, where TIM15 counts TIMPCLK. On revision Y all count TIMPCLK.
///
/// ES0418 rev 6 section 2.8.6. A revision B STM32G071 on a NUCLEO-G071RB,
/// with SYSCLK at 16 MHz, counted 0x7DF on TIM2 and 0xFBE on TIM16 with HPRE
/// 2, 0x1F7C on TIM16 with HPRE 4, and 0x7E2 and 0xFC4 with HPRE 2 and PPRE 2
/// (ENG-1147, 2026-12-24).
#[test]
fn tim16_counts_sysclk_with_an_ahb_prescaler_on_revision_b() {
    const HPRE_4: u32 = 0b1001 << 8;
    const PPRE_2: u32 = 0b100 << 12;
    // 10 µs, but for a cycle or two of the accesses.
    let near = |[tim15, tim16]: [u32; 2], [hz15, hz16]: [u32; 2]| {
        tim15.abs_diff(hz15 / 100_000) <= 2 && tim16.abs_diff(hz16 / 100_000) <= 2
    };
    for (cfgr, b, y) in [
        (HPRE_2, [8_000_000, 16_000_000], [8_000_000; 2]),
        (HPRE_4, [4_000_000, 16_000_000], [4_000_000; 2]),
        (HPRE_2 | PPRE_2, [8_000_000, 16_000_000], [8_000_000; 2]),
        (0, [16_000_000; 2], [16_000_000; 2]),
    ] {
        let found = counted_with(&mut revision("B"), cfgr);
        assert!(near(found, b), "revision B, {cfgr:#x}: {found:?}");
        let found = counted_with(&mut revision("Y"), cfgr);
        assert!(near(found, y), "revision Y, {cfgr:#x}: {found:?}");
    }
}

/// On revision B, TIM16 counts on at SYSCLK as the AHB prescaler changes
/// under it, and stands still while its clock is off.
#[test]
fn tim16_follows_sysclk_as_hpre_changes_and_holds_without_its_clock() {
    let mut mcu = revision("B");
    write(&mut mcu, TIM16, 1).unwrap();
    let start = mcu.now();
    mcu.advance_to(start + Time::from_us(10)).unwrap();
    write(&mut mcu, CFGR, HPRE_2).unwrap();
    mcu.advance_to(start + Time::from_us(20)).unwrap();
    let count = mcu.read(TIM16 + 0x24, Size::Word).unwrap();
    assert!(count.abs_diff(320) <= 2, "{count}");
    // TIM16EN cleared, with the counter stopped first.
    write(&mut mcu, TIM16, 0).unwrap();
    let held = mcu.read(TIM16 + 0x24, Size::Word).unwrap();
    write(&mut mcu, APBENR2, 1 << 11 | 1 << 16 | 1 << 18).unwrap();
    mcu.advance_to(start + Time::from_us(30)).unwrap();
    write(&mut mcu, APBENR2, 1 << 11 | 0b111 << 16).unwrap();
    assert_eq!(mcu.read(TIM16 + 0x24, Size::Word), Ok(held));
}

// ---- PLLQCLK ----

const PLLCFGR: u32 = 0x4002_100C;
const CCIPR: u32 = 0x4002_1054;
const TIM1SEL: u32 = 1 << 22;
const TIM15SEL: u32 = 1 << 24;
/// RCC_PLLCFGR with HSI16 as the input, N = 16, PLLQCLK at 128 MHz (Q = 2)
/// and PLLRCLK at 64 MHz (R = 4), both enabled.
const PLL_128_64: u32 = 0b10 | 16 << 8 | 1 << 24 | 1 << 25 | 1 << 28 | 3 << 29;

/// A G071 with TIM1 and TIM15 clocked, and SYSCLK at PLLRCLK from `pllcfgr`
/// with an APB prescaler of `ppre`, RCC_CFGR's bits.
fn on_the_pll(pllcfgr: u32, ppre: u32) -> Standalone {
    let mut mcu = chip();
    let acr = mcu.read(0x4002_2000, Size::Word).unwrap();
    write(&mut mcu, 0x4002_2000, acr | 2).unwrap(); // FLASH_ACR LATENCY
    write(&mut mcu, PLLCFGR, pllcfgr).unwrap();
    write(&mut mcu, 0x4002_1000, 0x0100_0500).unwrap(); // RCC_CR PLLON
    let end = mcu.now() + Time::from_us(50);
    mcu.advance_to(end).unwrap();
    write(&mut mcu, CFGR, ppre | 0b010).unwrap();
    mcu
}

/// What the counters of TIM1 and TIM15 count in 10 µs.
fn counted_by_tim1_and_tim15(mcu: &mut Standalone) -> [u32; 2] {
    for timer in [TIM1, TIM15] {
        write(mcu, timer + 0x24, 0).unwrap();
        write(mcu, timer, CEN).unwrap();
    }
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_us(10)), Ok(Stop::Deadline));
    [TIM1, TIM15].map(|timer| mcu.read(timer + 0x24, Size::Word).unwrap())
}

/// TIM1 and TIM15 count PLLQCLK where RCC_CCIPR's TIM1SEL and TIM15SEL select
/// it, else TIMPCLK, whatever the APB prescaler.
///
/// RM0444 rev 6 sections 5.2.13 and 5.4.21. A revision B STM32G071 on a
/// NUCLEO-G071RB, with SYSCLK at 64 MHz from PLLRCLK and PLLQCLK at 128 MHz,
/// counted 0xFCC on TIM1 on PLLQCLK where TIM2 counted 0x7E4, the same on
/// TIM15, and with PPRE 4 0xFF0 where TIM2 counted 0x3FC (ENG-1179,
/// 2026-12-24).
#[test]
fn tim1_and_tim15_count_pllqclk_as_rcc_ccipr_selects() {
    const PPRE_2: u32 = 0b100 << 12;
    // 10 µs, but for a cycle or two of the accesses.
    let near = |found: [u32; 2], [hz1, hz15]: [u32; 2]| {
        found[0].abs_diff(hz1 / 100_000) <= 3 && found[1].abs_diff(hz15 / 100_000) <= 3
    };
    for (ppre, ccipr, expected) in [
        (0, 0, [64_000_000, 64_000_000]),
        (0, TIM1SEL | TIM15SEL, [128_000_000, 128_000_000]),
        (0, TIM1SEL, [128_000_000, 64_000_000]),
        (0, TIM15SEL, [64_000_000, 128_000_000]),
        (PPRE_2, TIM1SEL, [128_000_000, 64_000_000]),
        (PPRE_4, TIM1SEL | TIM15SEL, [128_000_000, 128_000_000]),
        (PPRE_4, 0, [32_000_000, 32_000_000]),
    ] {
        let mut mcu = on_the_pll(PLL_128_64, ppre);
        write(&mut mcu, CCIPR, ccipr).unwrap();
        let found = counted_by_tim1_and_tim15(&mut mcu);
        assert!(near(found, expected), "PPRE {ppre:#x}, CCIPR {ccipr:#x}: {found:?}");
    }
}

/// TIM1 counts on at PLLQCLK as its clock is stopped and started again, and
/// takes TIMPCLK again as TIM1SEL is cleared while it stands still.
#[test]
fn tim1_holds_on_pllqclk_without_its_clock_and_returns_to_timpclk() {
    let mut mcu = on_the_pll(PLL_128_64, PPRE_4);
    write(&mut mcu, CCIPR, TIM1SEL).unwrap();
    write(&mut mcu, TIM1, CEN).unwrap();
    let start = mcu.now();
    mcu.advance_to(start + Time::from_us(5)).unwrap();
    write(&mut mcu, TIM1, 0).unwrap();
    let held = mcu.read(TIM1 + 0x24, Size::Word).unwrap();
    assert!(held.abs_diff(640) <= 3, "{held}");
    // TIM1EN cleared and set again.
    write(&mut mcu, APBENR2, 0b111 << 16).unwrap();
    mcu.advance_to(start + Time::from_us(10)).unwrap();
    write(&mut mcu, APBENR2, 1 << 11 | 0b111 << 16).unwrap();
    assert_eq!(mcu.read(TIM1 + 0x24, Size::Word), Ok(held));
    write(&mut mcu, TIM1, CEN).unwrap();
    mcu.advance_to(start + Time::from_us(15)).unwrap();
    let count = mcu.read(TIM1 + 0x24, Size::Word).unwrap() - held;
    assert!(count.abs_diff(640) <= 3, "{count}");
    write(&mut mcu, TIM1, 0).unwrap();
    write(&mut mcu, CCIPR, 0).unwrap();
    let [tim1, _] = counted_by_tim1_and_tim15(&mut mcu);
    assert!(tim1.abs_diff(320) <= 3, "TIMPCLK at 32 MHz: {tim1}");
}

/// RM0444 rev 6 section 5.2.13: PLLQCLK can clock TIM1 and TIM15 "if PCLK is
/// derived from PLLRCLK, and PLLQCLK frequency is an integer multiplication
/// by 2 or more of the PCLK frequency". While one runs from it, what would
/// break that is refused, as is a change of its clock while it counts.
#[test]
fn pllqclk_for_tim1_and_tim15_outside_the_manuals_conditions_is_refused() {
    let what = "TIM1 or TIM15 on PLLQCLK without PCLK from PLLRCLK and PLLQCLK a whole multiple \
                of 2 or more of it (RM0444 rev 6 section 5.2.13)";
    // SYSCLK from HSISYS, with TIM1 clocked or as its clock starts.
    let mut mcu = chip();
    assert_eq!(write(&mut mcu, CCIPR, TIM1SEL), refused("RCC", what));
    write(&mut mcu, APBENR2, 0b111 << 16).unwrap();
    write(&mut mcu, CCIPR, TIM1SEL).unwrap();
    assert_eq!(write(&mut mcu, APBENR2, 1 << 11 | 0b111 << 16), refused("RCC", what));
    // PLLQCLK at 1.33 times PCLK, with Q = 3, and at PCLK, with Q = 4.
    for q in [2, 3] {
        let mut mcu = on_the_pll(PLL_128_64 | q << 25, 0);
        assert_eq!(write(&mut mcu, CCIPR, TIM15SEL), refused("RCC", what), "Q = {}", q + 1);
    }
    // Once it runs from PLLQCLK: SYSCLK from HSISYS, and PLLQEN cleared.
    let mut mcu = on_the_pll(PLL_128_64, 0);
    write(&mut mcu, CCIPR, TIM15SEL).unwrap();
    assert_eq!(write(&mut mcu, CFGR, 0), refused("RCC", what));
    assert_eq!(write(&mut mcu, PLLCFGR, PLL_128_64 & !(1 << 24)), refused("RCC", what));
    // HPRE 2 leaves PLLQCLK at 4 times PCLK.
    assert_eq!(write(&mut mcu, CFGR, HPRE_2 | 0b010), Ok(()));
    write(&mut mcu, CFGR, 0b010).unwrap();
    // Changing TIM15SEL while TIM15 counts, but not while it stands still.
    write(&mut mcu, TIM15, CEN).unwrap();
    let what = "a change of the clock of TIM1 or TIM15 while it runs (RCC_CCIPR TIM1SEL or \
                TIM15SEL)";
    assert_eq!(write(&mut mcu, CCIPR, 0), refused("RCC", what));
    write(&mut mcu, TIM15, 0).unwrap();
    assert_eq!(write(&mut mcu, CCIPR, 0), Ok(()));
    assert_eq!(write(&mut mcu, CFGR, 0), Ok(()));
}

/// RM0444 rev 6 section 22.4.3: with OCCS clear, OCREF clear is by the
/// comparator that TIMx_OR1 selects, which has no model.
#[test]
fn ocref_clear_by_a_comparator_is_refused() {
    let mut mcu = chip();
    for (name, base) in [("TIM1", TIM1), ("TIM2", TIM2), ("TIM3", TIM3)] {
        let what = "a comparator as the source of the timer's OCREF clear (TIMx_OR1 OCREF_CLR)";
        assert_eq!(write(&mut mcu, base + 0x18, 1 << 7), refused(name, what));
    }
}

/// RM0444 rev 6 section 25.5.2: with TI1S "The TIMx_CH1, CH2 pins are connected
/// to the TI1 input (XOR combination)" of TIM15, on PA2 and PA3 (AF5, DS12232
/// rev 5 table 13).
#[test]
fn ti1_of_tim15_is_the_xor_of_two_pins() {
    let mut mcu = chip();
    write(&mut mcu, IOPENR, 1).unwrap();
    write(&mut mcu, 0x5000_0020, 0x5500).unwrap(); // GPIOA_AFRL
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    write(&mut mcu, 0x5000_0000, moder & !0xF0 | 0xA0).unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let [first, second] = ["PA2", "PA3"].map(|pin| {
        let net = mcu.pad(pin).unwrap();
        let driver = mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER);
        mcu.schedule_drive(driver, Drive::Low, Time::from_us(1));
        driver
    });
    mcu.advance_to(Time::from_us(2)).unwrap();
    write(&mut mcu, TIM15 + reg::CR2, TI1S).unwrap();
    write(&mut mcu, TIM15 + reg::CCMR1, 0b01).unwrap();
    write(&mut mcu, TIM15 + reg::CCER, CC1E).unwrap();
    mcu.schedule_drive(first, Drive::High, Time::from_us(3));
    mcu.schedule_drive(second, Drive::High, Time::from_us(4));
    mcu.schedule_drive(first, Drive::Low, Time::from_us(5));
    let mut edges = 0;
    for us in [3, 4, 5] {
        mcu.advance_to(Time::from_us(us) + Time::from_ns(500)).unwrap();
        if mcu.read(TIM15 + reg::SR, Size::Word).unwrap() & ccif(1) != 0 {
            edges |= 1 << us;
            write(&mut mcu, TIM15 + reg::SR, 0).unwrap();
        }
    }
    assert_eq!(edges, 1 << 3 | 1 << 5, "rising at 3 and 5 µs, falling at 4 µs");
}

// ---- the comparator ----

/// A G071 with TIM3's channel 1 on PA6 (DS12232 rev 5 table 13: AF1) in
/// toggle mode, with `ccmr1` added to TIM3_CCMR1, set to count to ARR = 9
/// every 100 cycles (PSC = 99), stopped.
fn toggling(ccmr1: u32) -> (Standalone, NetId) {
    let mut mcu = chip();
    let pa6 = mcu.pad("PA6").unwrap();
    write(&mut mcu, IOPENR, 1).unwrap();
    write(&mut mcu, 0x5000_0020, 1 << 24).unwrap(); // GPIOA_AFRL
    write(&mut mcu, 0x5000_0000, 0xEBFF_EFFF).unwrap(); // GPIOA_MODER
    write(&mut mcu, TIM3 + reg::PSC, 99).unwrap();
    write(&mut mcu, TIM3 + reg::ARR, 9).unwrap();
    write(&mut mcu, TIM3 + reg::CCMR1, ocm(1, mode::TOGGLE) | ccmr1).unwrap();
    write(&mut mcu, TIM3 + reg::CCER, CC1E).unwrap();
    // PSC takes effect at an update.
    write(&mut mcu, TIM3 + reg::EGR, UG).unwrap();
    write(&mut mcu, TIM3 + reg::SR, 0).unwrap();
    (mcu, pa6)
}

/// Run until `timer`'s CNT reads `cnt`, counting down if `down`.
fn wait_for(mcu: &mut Standalone, timer: u32, cnt: u32, down: bool) {
    for _ in 0..1000 {
        let at = mcu.read(timer + reg::CNT, Size::Word).unwrap();
        let cr1 = mcu.read(timer + reg::CR1, Size::Word).unwrap();
        if at == cnt && (cr1 & DIR != 0) == down {
            return;
        }
        let now = mcu.now();
        mcu.advance_to(now + Time::from_ns(500)).unwrap();
    }
    panic!("CNT never read {cnt}");
}

/// CC1IF of `timer`, and whether `pin` is high.
fn matched(mcu: &mut Standalone, timer: u32, pin: NetId) -> (bool, bool) {
    let sr = mcu.read(timer + reg::SR, Size::Word).unwrap();
    (sr & ccif(1) != 0, mcu.nets().level(pin) == Level::High)
}

/// RM0444 rev 6 section 22.3.10: in output compare mode, "When a match is
/// found between the capture/compare register and the counter", CC1IF is
/// set and toggle mode toggles OC1REF. A revision B STM32G071 on a
/// NUCLEO-G071RB finds the match when CCR1 is written equal to CNT, with the
/// counter stopped, and not when the value written already matched.
#[test]
fn writing_ccr1_equal_to_cnt_makes_a_compare_event() {
    let (mut mcu, pa6) = toggling(0);
    write(&mut mcu, TIM3 + reg::CNT, 5).unwrap();
    write(&mut mcu, TIM3 + reg::CCR1, 9).unwrap();
    assert_eq!(matched(&mut mcu, TIM3, pa6), (false, false));
    write(&mut mcu, TIM3 + reg::CCR1, 5).unwrap();
    assert_eq!(matched(&mut mcu, TIM3, pa6), (true, true));
    write(&mut mcu, TIM3 + reg::SR, 0).unwrap();
    write(&mut mcu, TIM3 + reg::CCR1, 5).unwrap();
    assert_eq!(matched(&mut mcu, TIM3, pa6), (false, true));
}

/// RM0444 rev 6 section 22.3.10. A revision B STM32G071 on a NUCLEO-G071RB
/// finds the match when CNT is written equal to CCR1, and when UG brings CNT
/// to it.
#[test]
fn writing_cnt_or_ug_to_ccr1_makes_a_compare_event() {
    let (mut mcu, pa6) = toggling(0);
    write(&mut mcu, TIM3 + reg::CCR1, 9).unwrap();
    write(&mut mcu, TIM3 + reg::CNT, 9).unwrap();
    assert_eq!(matched(&mut mcu, TIM3, pa6), (true, true));
    write(&mut mcu, TIM3 + reg::CNT, 5).unwrap();
    write(&mut mcu, TIM3 + reg::CCR1, 0).unwrap();
    write(&mut mcu, TIM3 + reg::SR, 0).unwrap();
    write(&mut mcu, TIM3 + reg::EGR, UG).unwrap();
    assert_eq!(matched(&mut mcu, TIM3, pa6), (true, false));
}

/// ES0418 rev 6 section 2.8.2 names two matches at consecutive ticks "as
/// consequence of the CCR value change between the two cycles". A revision B
/// STM32G071 on a NUCLEO-G071RB misses none when software changes CCR1
/// between them, from ARR to 0, as CNT and CCR1 stop matching meanwhile.
#[test]
fn ccr1_written_between_two_matches_misses_neither() {
    let (mut mcu, pa6) = toggling(0);
    write(&mut mcu, TIM3 + reg::CCR1, 9).unwrap();
    write(&mut mcu, TIM3 + reg::CR1, CEN).unwrap();
    wait_for(&mut mcu, TIM3, 9, false);
    assert_eq!(matched(&mut mcu, TIM3, pa6), (true, true));
    write(&mut mcu, TIM3 + reg::SR, 0).unwrap();
    write(&mut mcu, TIM3 + reg::CCR1, 0).unwrap();
    wait_for(&mut mcu, TIM3, 1, false);
    assert_eq!(matched(&mut mcu, TIM3, pa6), (true, false));
}

/// ES0418 rev 6 section 2.8.2 names edge-aligned counting up, from ARR to 0.
/// A revision B STM32G071 on a NUCLEO-G071RB misses the match counting down
/// too, with CCR1 moved from 0 to ARR by the update at the underflow: CC1IF
/// stays clear and the output does not toggle.
#[test]
fn a_match_at_arr_right_after_one_at_0_counting_down_is_missed() {
    let (mut mcu, pa6) = toggling(OC1PE);
    write(&mut mcu, TIM3 + reg::CR1, DIR).unwrap();
    write(&mut mcu, TIM3 + reg::EGR, UG).unwrap();
    write(&mut mcu, TIM3 + reg::CR1, DIR | CEN).unwrap();
    wait_for(&mut mcu, TIM3, 0, true);
    assert_eq!(matched(&mut mcu, TIM3, pa6), (true, true));
    write(&mut mcu, TIM3 + reg::SR, 0).unwrap();
    write(&mut mcu, TIM3 + reg::CCR1, 9).unwrap();
    wait_for(&mut mcu, TIM3, 8, true);
    assert_eq!(matched(&mut mcu, TIM3, pa6), (false, true));
}

/// ES0418 rev 6 section 2.8.2 names the valley "when TIMx_RCR = 0". A
/// revision B STM32G071 on a NUCLEO-G071RB misses the match there with
/// TIM1_RCR = 1 too, at each valley that makes an update. RM0444 rev 6
/// section 21.3.3: the repetition counter counts both turns. DS12232 rev 5
/// table 13: PA8's AF2 is TIM1_CH1.
#[test]
fn a_match_at_the_valley_is_missed_with_rcr_1_too() {
    let mut mcu = chip();
    let pa8 = mcu.pad("PA8").unwrap();
    write(&mut mcu, IOPENR, 1).unwrap();
    write(&mut mcu, 0x5000_0024, 2).unwrap(); // GPIOA_AFRH
    write(&mut mcu, 0x5000_0000, 0xEBFE_FFFF).unwrap(); // GPIOA_MODER
    write(&mut mcu, TIM1 + reg::PSC, 99).unwrap();
    write(&mut mcu, TIM1 + reg::ARR, 9).unwrap();
    write(&mut mcu, TIM1 + reg::RCR, 1).unwrap();
    write(&mut mcu, TIM1 + reg::CCR1, 1).unwrap();
    write(&mut mcu, TIM1 + reg::CCMR1, ocm(1, mode::TOGGLE) | OC1PE).unwrap();
    write(&mut mcu, TIM1 + reg::CCER, CC1E).unwrap();
    write(&mut mcu, TIM1 + reg::BDTR, MOE).unwrap();
    write(&mut mcu, TIM1 + reg::CR1, cms::CENTRE_3).unwrap();
    write(&mut mcu, TIM1 + reg::EGR, UG).unwrap();
    write(&mut mcu, TIM1 + reg::CR1, cms::CENTRE_3 | CEN).unwrap();
    // A match at 1 up and one at 1 down toggle twice.
    wait_for(&mut mcu, TIM1, 2, true);
    wait_for(&mut mcu, TIM1, 1, true);
    assert_eq!(matched(&mut mcu, TIM1, pa8), (true, false));
    write(&mut mcu, TIM1 + reg::SR, 0).unwrap();
    write(&mut mcu, TIM1 + reg::CCR1, 0).unwrap();
    wait_for(&mut mcu, TIM1, 2, false);
    let sr = mcu.read(TIM1 + reg::SR, Size::Word).unwrap();
    assert_eq!(sr & 1, 1, "an update at the valley");
    assert_eq!(matched(&mut mcu, TIM1, pa8), (false, false));
}
