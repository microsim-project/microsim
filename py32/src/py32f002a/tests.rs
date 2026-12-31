use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::units::Frequency;
use microsim_desc::Limits;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::*;
use crate::testing::{HSE_PADS, crystal_add};

const RCC: u32 = 0x4002_1000;
const CR: u32 = RCC;
const ICSCR: u32 = RCC + 0x04;
const CFGR: u32 = RCC + 0x08;
const PWR: u32 = 0x4000_7000;
const SYSCFG: u32 = 0x4001_0000;
const EXTI: u32 = 0x4002_1800;
const TIM16: u32 = 0x4001_4400;

/// The PY32F002A with an HSE crystal of `hse` hertz, every peripheral's clock
/// on, and PWR_CR1's DBP set. It runs a loop.
fn chip_with(hse: u64) -> Standalone {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    let ends = HSE_PADS.map(|pad| mcu.pad(pad).unwrap());
    crystal_add(&mut mcu.sim, ends, mcu.rails.gnd, hse, None);
    let looping = [0x2000_0400_u32, 0x0800_0009, 0xE7FE_E7FE]; // b .
    let data = looping.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    mcu.write(RCC + 0x3C, Size::Word, 1 << 31 | 1 << 28 | 1 << 27 | 1 << 21).unwrap();
    mcu.write(RCC + 0x40, Size::Word, 0b111 << 20 | 1 << 17 | 1 << 14 | 0b11 << 11 | 1).unwrap();
    let cr1 = mcu.read(PWR, Size::Word).unwrap();
    mcu.write(PWR, Size::Word, cr1 | 1 << 8).unwrap();
    mcu
}

fn chip() -> Standalone {
    chip_with(24_000_000)
}

/// What a write that sets `bits` in the register at `address` faults with.
#[track_caller]
fn refusal(address: u32, bits: u32) -> String {
    let mut mcu = chip();
    let old = mcu.read(address, Size::Word).unwrap();
    match mcu.write(address, Size::Word, old | bits) {
        Err(fault) => fault.to_string(),
        Ok(()) => panic!("{address:#x} takes {bits:#x}"),
    }
}

/// PY32F002A Datasheet V0.2 table 1-1: every part has 20 KB of flash and 3 KB
/// of SRAM. Table 4-1: they are at 0x0800_0000 and 0x2000_0000.
#[test]
fn every_part_can_be_built_and_has_20_kb_of_flash_and_3_kb_of_sram() {
    for listed in f0::py32f002a().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let expected = ((0x0800_0000, 20 << 10), (0x2000_0000, 3 << 10));
        assert_eq!((part.flash, part.ram), expected, "{}", listed.name);
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}", listed.name);
    }
}

/// PY32F002A Datasheet V0.2 figure 3-1: the SOP8 has two pads on each of pins
/// 2, 4 and 6.
#[test]
fn pads_that_share_a_pin_are_on_one_net() {
    let part = part("PY32F002AL15S6").unwrap();
    assert_eq!(part.bonds, [["PA4", "PA10"], ["PB3", "PA14"], ["PA2", "PF2"]]);
}

/// PY32F002A Datasheet V0.2 table 5-14: fLSI is within 1% of 32.768 kHz at 25
/// °C, and drifts by up to 20% over temperature.
#[test]
fn the_lsi_is_as_table_5_14_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let expected = Limits { minimum: hz(25_952), typical: hz(32_768), maximum: hz(39_715) };
    assert_eq!(device().lsi_frequency, expected);
}

/// PY32F002A Reference Manual V1.4 section 7.1.3: "NRST must meet the minimum
/// width of 40 us".
#[test]
fn the_reset_pin_filters_pulses_up_to_40_us() {
    let expected = Limits { minimum: Some(Time::from_us(40)), typical: None, maximum: None };
    assert_eq!(device().nrst_pulse, Some(expected));
}

/// PY32F002A Reference Manual V1.4 sections 8.5.13 to 8.5.15 have no clock for
/// the DMA, TIM3, the RTC, the WWDG, USART2, TIM14 or TIM17.
#[test]
fn the_clocks_of_missing_peripherals_are_refused() {
    let missing = ["DMA", "TIM3", "RTC", "WWDG", "USART2", "SPI2", "TIM14", "TIM17", "LED"];
    assert!(missing.iter().all(|name| device().peripheral(name).is_none()));
    for (register, bit) in
        [(0x38, 0), (0x3C, 1), (0x3C, 10), (0x3C, 11), (0x3C, 17), (0x40, 15), (0x40, 18)]
    {
        let fault = refusal(RCC + register, 1 << bit);
        assert!(fault.contains("reserved bit"), "{register:#x} {bit}: {fault}");
    }
}

/// PY32F002A Reference Manual V1.4 sections 8.5.1 to 8.5.17: the bits of the
/// PLL, the LSE, HSIDIV, the RTC and the voltage detector are reserved, and so
/// are the PLL and the LSE as the system clock, and the LSE as the LPTIM's.
#[test]
fn the_clocks_that_rcc_lacks_are_refused() {
    for (register, bits) in [
        (0x00, 1 << 24),    // PLLON
        (0x00, 1 << 11),    // HSIDIV
        (0x08, 0b010),      // SW: PLL
        (0x08, 0b100),      // SW: LSE
        (0x10, 0b11 << 16), // LSE_DRIVER
        (0x18, 1 << 1),     // LSERDYIE
        (0x18, 1 << 5),     // PLLRDYIE
        (0x54, 0b11 << 18), // LPTIMSEL: LSE
        (0x54, 1 << 7),     // PVDSEL
        (0x5C, 1 << 0),     // LSEON
        (0x5C, 0b10 << 8),  // RTCSEL: LSI
        (0x5C, 1 << 15),    // RTCEN
        (0x5C, 1 << 16),    // BDRST
        (0x5C, 1 << 25),    // LSCOSEL
    ] {
        let fault = refusal(RCC + register, bits);
        assert!(fault.contains("PY32F030"), "{register:#x} {bits:#x}: {fault}");
    }
    // RCC_PLLCFGR's place.
    assert!(chip().read(RCC + 0x0C, Size::Word).is_err());
}

/// PY32F002A Reference Manual V1.4 section 8.5.3: HSI_FS is 001 for 8 MHz and
/// 100 for 24 MHz, "others: reserved". Table 4-6 has the factory's trims for
/// these two.
#[test]
fn the_hsi_runs_at_8_and_24_mhz_alone() {
    let mut mcu = chip();
    let icscr = mcu.read(ICSCR, Size::Word).unwrap() & !0xFFFF;
    let mut run = |address| {
        let trim = mcu.read(address, Size::Word).unwrap();
        mcu.write(ICSCR, Size::Word, icscr | trim).unwrap();
        mcu.chip.clock().hz()
    };
    assert_eq!([run(0x1FFF_0F10), run(0x1FFF_0F04)], [24_000_000, 8_000_000]);
    for (fs, address) in [(0b000, 0x1FFF_0F00), (0b010, 0x1FFF_0F08), (0b011, 0x1FFF_0F0C)] {
        assert!(mcu.read(address, Size::Word).is_err(), "{address:#x} is reserved");
        assert!(mcu.write(ICSCR, Size::Word, icscr | fs << 13 | 0x10FF).is_err(), "{fs:03b}");
    }
}

/// PY32F002A Reference Manual V1.4 table 4-6: the timing of the flash for the
/// HSI at 8 MHz is at 0x1FFF_0F30 to 0x1FFF_0F40, and at 24 MHz at 0x1FFF_0F6C
/// to 0x1FFF_0F7C.
#[test]
fn the_factory_words_are_those_of_table_4_6() {
    let mut addresses: Vec<_> = device().family.factory.iter().map(|&(at, _)| at).collect();
    addresses.sort_unstable();
    let timings = |first| (0..5_u32).map(move |word| first + 4 * word);
    // The voltage of VREFINT, from Puya's application note AN1065 V1.6 section
    // 4.3, the trims, and TS_CAL1 and TS_CAL2. Section 8.6.2 has the trim of
    // the LSI at 0x1FFF_0FA4, which table 4-6 lacks.
    let single = [0x1FFF_0E20, 0x1FFF_0F04, 0x1FFF_0F10, 0x1FFF_0F14, 0x1FFF_0F18];
    let expected = single
        .into_iter()
        .chain(timings(0x1FFF_0F30))
        .chain(timings(0x1FFF_0F6C))
        .chain([0x1FFF_0FA4]);
    assert_eq!(addresses, expected.collect::<Vec<_>>());
}

/// PY32F002A Datasheet V0.2 table 5-4: fHCLK is 24 MHz at most, whatever
/// LATENCY is.
#[test]
fn hclk_ends_at_24_mhz() {
    for (hse, runs) in [(24_000_000, true), (32_000_000, false)] {
        let mut mcu = chip_with(hse);
        mcu.write(0x4002_2000, Size::Word, 1).unwrap(); // FLASH_ACR: LATENCY
        mcu.write(RCC + 0x10, Size::Word, 0x0001_000C).unwrap();
        mcu.write(CR, Size::Word, 1 << 16 | 1 << 8).unwrap();
        mcu.advance_to(Time::from_ms(20)).unwrap();
        assert_eq!(mcu.write(CFGR, Size::Word, 1).is_ok(), runs, "{hse} Hz");
    }
}

/// The bits that the PY32F002A Reference Manual V1.4 leaves out, all of them
/// for what the chip does not have.
#[test]
fn bits_for_the_dma_and_other_missing_parts_are_refused() {
    for (what, address, bits) in [
        ("13.10.4 ADC_CFGR1 DMAEN", 0x4001_240C, 1 << 0),
        ("13.10.4 ADC_CFGR1 DMACFG", 0x4001_240C, 1 << 1),
        ("22.9.3 DBG_APB_FZ1 DBG_TIM3_STOP", 0x4001_5808, 1 << 1),
        ("22.9.3 DBG_APB_FZ1 DBG_RTC_STOP", 0x4001_5808, 1 << 10),
        ("22.9.3 DBG_APB_FZ1 DBG_WWDG_STOP", 0x4001_5808, 1 << 11),
        ("22.9.4 DBG_APB_FZ2 DBG_TIM14_STOP", 0x4001_580C, 1 << 15),
        ("22.9.4 DBG_APB_FZ2 DBG_TIM17_STOP", 0x4001_580C, 1 << 18),
        ("11.2.6 EXTI_RTSR line 16", EXTI, 1 << 16),
        ("11.2.6 EXTI_FTSR line 16", EXTI + 0x04, 1 << 16),
        ("11.2.6 EXTI_SWIER line 16", EXTI + 0x08, 1 << 16),
        ("11.2.6 EXTI_IMR line 16", EXTI + 0x80, 1 << 16),
        ("11.2.6 EXTI_EMR line 16", EXTI + 0x84, 1 << 16),
        ("19.5.2 I2C_CR2 DMAEN", 0x4000_5404, 1 << 11),
        ("19.5.2 I2C_CR2 LAST", 0x4000_5404, 1 << 12),
        ("21.4.2 SPI_CR2 RXDMAEN", 0x4001_3004, 1 << 0),
        ("21.4.2 SPI_CR2 TXDMAEN", 0x4001_3004, 1 << 1),
        ("21.4.2 SPI_CR2 LDMA_RX", 0x4001_3004, 1 << 13),
        ("21.4.2 SPI_CR2 LDMA_TX", 0x4001_3004, 1 << 14),
        ("10.1.2 SYSCFG_CFGR2 PVD_LOCK", SYSCFG + 0x18, 1 << 2),
        ("10.1.2 SYSCFG_CFGR2 COMP1_BRK_TIM17", SYSCFG + 0x18, 1 << 7),
        ("10.1.2 SYSCFG_CFGR2 COMP2_BRK_TIM17", SYSCFG + 0x18, 1 << 8),
        ("14.4.2 TIM1_CR2 CCDS", 0x4001_2C04, 1 << 3),
        ("14.4.4 TIM1_DIER UDE", 0x4001_2C0C, 1 << 8),
        ("14.4.4 TIM1_DIER TDE", 0x4001_2C0C, 1 << 14),
        ("16.3.2 TIM16_DIER CC1IE", TIM16 + 0x0C, 1 << 1),
        ("16.3.2 TIM16_DIER BIE", TIM16 + 0x0C, 1 << 7),
        ("16.3.2 TIM16_DIER UDE", TIM16 + 0x0C, 1 << 8),
        ("16.3.4 TIM16_EGR CC1G", TIM16 + 0x14, 1 << 1),
        ("20.5.6 USART_CR3 DMAR", 0x4001_3814, 1 << 6),
        ("20.5.6 USART_CR3 DMAT", 0x4001_3814, 1 << 7),
    ] {
        let fault = refusal(address, bits);
        assert!(fault.contains("this chip lacks"), "section {what}: {fault}");
    }
}

/// PY32F002A Reference Manual V1.4: PWR_CR2 and PWR_SR (section 6.6.2),
/// SYSCFG_CFGR3 (10.1.3), TIM1_DCR and TIM1_DMAR (14.4) and the registers of
/// TIM16's channel and break (16.3) are not there.
#[test]
fn registers_that_are_missing_are_faults() {
    let tim16 = [0x04, 0x18, 0x20, 0x34, 0x44, 0x48, 0x4C].map(|offset| TIM16 + offset);
    let others = [PWR + 0x04, PWR + 0x14, SYSCFG + 0x1C, 0x4001_2C48, 0x4001_2C4C];
    for address in tim16.into_iter().chain(others) {
        assert!(chip().read(address, Size::Word).is_err(), "{address:#x}");
        assert!(chip().write(address, Size::Word, 0).is_err(), "{address:#x}");
    }
}

/// PY32F002A Reference Manual V1.4 section 16.2: TIM16 counts up to TIM16_ARR,
/// starts over and sets UIF.
#[test]
fn tim16_is_a_basic_timer() {
    let mut mcu = chip();
    mcu.write(TIM16 + 0x28, Size::Word, 7).unwrap(); // PSC: 1 MHz
    mcu.write(TIM16 + 0x2C, Size::Word, 99).unwrap(); // ARR
    mcu.write(TIM16 + 0x14, Size::Word, 1).unwrap(); // EGR: UG
    mcu.write(TIM16 + 0x10, Size::Word, 0).unwrap();
    mcu.write(TIM16, Size::Word, 1).unwrap(); // CR1: CEN
    let start = mcu.now();
    mcu.advance_to(start + Time::from_us(95)).unwrap();
    assert_eq!(mcu.read(TIM16 + 0x10, Size::Word), Ok(0));
    mcu.advance_to(start + Time::from_us(105)).unwrap();
    assert_eq!(mcu.read(TIM16 + 0x10, Size::Word), Ok(1));
}

/// PY32F002A Reference Manual V1.4 section 11.1.3: EXTI's interrupts are at
/// positions 5, 6 and 7 for the pins, and at 12 for the comparators' lines.
/// Position 1, the voltage detector's on the PY32F030, is reserved.
#[test]
fn exti_has_no_interrupt_for_the_voltage_detector() {
    for (line, irq) in [(0, 5), (1, 5), (2, 6), (3, 6), (4, 7), (15, 7), (17, 12), (18, 12)] {
        let mut mcu = chip();
        let masked = mcu.read(EXTI + 0x80, Size::Word).unwrap();
        mcu.write(EXTI + 0x80, Size::Word, masked | 1 << line).unwrap();
        mcu.write(EXTI + 0x08, Size::Word, 1 << line).unwrap();
        let cycle = mcu.cycles() + 2;
        assert_eq!(mcu.chip.io.interrupts(cycle).low(), 1 << irq, "line {line}");
    }
}

/// PY32F002A Reference Manual V1.4 table 14-2: all of TIM1's internal triggers
/// are reserved.
#[test]
fn tim1_has_no_internal_triggers() {
    for trigger in 0..4 {
        let text = refusal(0x4001_2C08, trigger << 4 | 0b110);
        assert!(text.contains("internal trigger that the timer does not have"), "{text}");
    }
}

/// PY32F002A Reference Manual V1.4 section 6.3: with SLEEPDEEP, WFI enters
/// Stop mode, which turns off the HSI, and an EXTI line ends it. HCLK and PCLK
/// stop in it, and TIM16 with them (table 6-2).
#[test]
fn an_exti_line_wakes_the_chip_from_stop_mode() {
    let program = thumb_asm!(
        "
            .word 0x20000400, main
            .thumb_func
        main:
            cpsid i
            ldr r0, =0xE000E100   @ NVIC_ISER
            movs r1, #0x20        @ EXTI0_1
            str r1, [r0]
            ldr r0, =0xE000ED10   @ SCR
            movs r1, #4           @ SLEEPDEEP
            str r1, [r0]
            ldr r0, =0x40014400   @ TIM16_CR1: CEN
            movs r1, #1
            str r1, [r0]
            wfi
            movs r7, #1
            b .
            .ltorg
        "
    );
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    mcu.write(RCC + 0x34, Size::Word, 1).unwrap(); // IOPENR: GPIOA
    mcu.write(RCC + 0x40, Size::Word, 1 << 17).unwrap(); // APBENR2: TIM16
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_FFFC).unwrap(); // PA0: input
    let button = mcu.sim.component_add("SW1", None);
    mcu.sim.rails_set(button, mcu.rails);
    let pa0 = mcu.pad("PA0").unwrap();
    let pa0 = mcu.nets_mut().driver_add(pa0, button, Electrical::PLACEHOLDER);
    mcu.drive(pa0, Drive::Low);
    mcu.write(EXTI, Size::Word, 1).unwrap(); // RTSR
    mcu.write(EXTI + 0x80, Size::Word, 1 << 29 | 1).unwrap(); // IMR
    mcu.advance_to(Time::from_ms(1)).unwrap();
    assert_eq!(mcu.cpu.r[7], 0);
    mcu.drive(pa0, Drive::High);
    mcu.advance_to(Time::from_ms(2)).unwrap();
    assert_eq!(mcu.cpu.r[7], 1);
    // It counts at 8 MHz, for some of the first and all of the second
    // millisecond.
    let counted = mcu.read(TIM16 + 0x24, Size::Word).unwrap();
    assert!((7_900..8_100).contains(&counted), "{counted}");
}
