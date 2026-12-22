//! Tests of the PY32F002B against its Reference Manual V1.0 ("RM") and its
//! Datasheet V1.8 ("DS").

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::units::Frequency;
use microsim_desc::Limits;
use microsim_loader::{EM_ARM, Segment, parse_elf};

use super::*;
use crate::testing::add_crystal;

const RCC: u32 = 0x4002_1000;
const CR: u32 = RCC;
const ICSCR: u32 = RCC + 0x04;
const CFGR: u32 = RCC + 0x08;
const ECSCR: u32 = RCC + 0x10;
const CCIPR: u32 = RCC + 0x54;
const BDCR: u32 = RCC + 0x5C;
const CSR: u32 = RCC + 0x60;
const PWR: u32 = 0x4000_7000;
const SYSCFG: u32 = 0x4001_0000;
const EXTI: u32 = 0x4002_1800;
const IWDG: u32 = 0x4000_3000;
const GPIOA: u32 = 0x5000_0000;
const GPIOB: u32 = 0x5000_0400;
const GPIOC: u32 = 0x5000_0800;

const HSION: u32 = 1 << 8;
const HSIRDY: u32 = 1 << 10;
const HSEEN: u32 = 1 << 18;

const MHZ: u64 = 1_000_000;

/// The PY32F002B with typical parameters, and the clocks of its ports, SYSCFG
/// and PWR on. It runs a loop.
fn chip() -> Standalone {
    chip_of(Config::new(device()))
}

fn chip_of(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    let looping = [0x2000_0400_u32, 0x0800_0009, 0xE7FE_E7FE]; // b .
    let data = looping.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    set(&mut mcu, RCC + 0x34, 0b111);
    set(&mut mcu, RCC + 0x3C, 1 << 28);
    set(&mut mcu, RCC + 0x40, 1);
    mcu
}

#[track_caller]
fn read(mcu: &mut Standalone, address: u32) -> u32 {
    mcu.read(address, Size::Word).unwrap()
}

#[track_caller]
fn set(mcu: &mut Standalone, address: u32, value: u32) {
    mcu.write(address, Size::Word, value).unwrap();
}

/// What a write of `value` to `address` faults with.
#[track_caller]
fn refused(mcu: &mut Standalone, address: u32, value: u32) -> String {
    match mcu.write(address, Size::Word, value) {
        Err(fault) => fault.to_string(),
        Ok(()) => panic!("{address:#x} takes {value:#x}"),
    }
}

/// What a write that sets `bits` in the register at `address` faults with.
#[track_caller]
fn refusal(address: u32, bits: u32) -> String {
    let mut mcu = chip();
    let old = read(&mut mcu, address);
    refused(&mut mcu, address, old | bits)
}

#[track_caller]
fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.run_to(until).unwrap();
}

/// The board's driver on `pin`.
fn bench(mcu: &mut Standalone, pin: &str) -> DriverId {
    let net = mcu.pin(pin).unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER)
}

/// DS tables 1-1 and 1-2: every part has 24 KB of flash and 3 KB of SRAM. DS
/// table 4-1: they are at 0x0800_0000 and 0x2000_0000.
#[test]
fn every_part_can_be_built_and_has_24_kb_of_flash_and_3_kb_of_sram() {
    for listed in f0::py32f002b().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let expected = ((0x0800_0000, 24 << 10), (0x2000_0000, 3 << 10));
        assert_eq!((part.flash, part.ram), expected, "{}", listed.name);
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}: {:?}", listed.name, built.err());
    }
}

/// DS table 5-15: fLSI is within 3% of 32.768 kHz at 25 °C. Table 5-6: the
/// reset takes 4 ms typically.
#[test]
fn the_lsi_and_the_reset_time_are_typically_those_of_the_datasheet() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let expected = Limits { minimum: hz(25_280), typical: hz(32_768), maximum: hz(40_320) };
    assert_eq!(device().lsi_frequency, expected);
    let typical = Some(Time::from_us(4_000));
    assert_eq!(
        device().temporization,
        Limits { minimum: None, typical, maximum: Some(Time::from_us(7_500)) }
    );
}

/// RM section 7.1.3: "NRST must meet the minimum width of 20 us".
#[test]
fn the_reset_pin_filters_pulses_up_to_20_us() {
    let expected = Limits { minimum: Some(Time::from_us(20)), typical: None, maximum: None };
    assert_eq!(device().nrst_pulse, expected);
}

/// RM section 8.6.2: "After power-on,24 MHz is selected by default." Sections
/// 4.5.1 and 4.5.8 have the factory's trims of the HSI and the LSI.
#[test]
fn the_chip_starts_at_24_mhz_with_the_factorys_trims() {
    let mut mcu = chip();
    assert_eq!(mcu.chip.clock().hz(), 24 * MHZ);
    let (hsi, lsi) = (read(&mut mcu, 0x1FFF_0100), read(&mut mcu, 0x1FFF_0144));
    assert_eq!(hsi >> 16, 0b100);
    assert_eq!(read(&mut mcu, ICSCR), lsi << 16 | 0b100 << 13 | hsi & 0x1FFF);
}

/// RM section 8.6.2: HSI_FS has 100 for 24 MHz, and "Others: Reserved".
#[test]
fn the_hsi_runs_at_24_mhz_alone() {
    let mut mcu = chip();
    let icscr = read(&mut mcu, ICSCR) & !(0b111 << 13);
    for fs in [0b000, 0b001, 0b010, 0b011, 0b101, 0b110, 0b111] {
        refused(&mut mcu, ICSCR, icscr | fs << 13);
    }
}

/// RM section 8.6.1: HSIDIV divides the HSI by up to 128 for HSISYS.
#[test]
fn hsidiv_divides_the_hsi() {
    let mut mcu = chip();
    for divider in 0..8 {
        set(&mut mcu, CR, HSION | divider << 11);
        assert_eq!(mcu.chip.clock().hz(), (24 * MHZ) >> divider);
    }
}

/// A chip with a clock of `hz` on PA6 from outside.
fn with_clock(hz: u64) -> Standalone {
    let mut mcu = chip();
    let driver = bench(&mut mcu, "PA6");
    mcu.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO)));
    mcu
}

/// RM section 8.1.1: with HSEEN set, the clock comes in on PA6. RM section
/// 8.6.1: RCC_CR has neither HSEON nor HSERDY.
#[test]
fn hseen_brings_the_clock_on_pa6_in() {
    let mut mcu = with_clock(12 * MHZ);
    set(&mut mcu, CR, HSION | HSEEN);
    assert_eq!(read(&mut mcu, CR), HSION | HSIRDY | HSEEN);
    set(&mut mcu, CFGR, 0b001);
    wait(&mut mcu, Time::from_us(10));
    assert_eq!((read(&mut mcu, CFGR), mcu.chip.clock().hz()), (0b001_001, 12 * MHZ));
    // Back to the HSI, HSEEN can be cleared.
    set(&mut mcu, CFGR, 0);
    wait(&mut mcu, Time::from_us(10));
    set(&mut mcu, CR, HSION);
    assert_eq!(read(&mut mcu, CR), HSION | HSIRDY);
}

/// DS table 5-11: fHSE_ext is 1 to 32 MHz. DS table 5-4: fHCLK is 24 MHz at
/// most.
#[test]
fn the_external_clock_has_1_to_32_mhz_and_hclk_24_at_most() {
    for (hz, taken) in [(MHZ - 1, false), (MHZ, true), (32 * MHZ, true), (32 * MHZ + 1, false)] {
        let mut mcu = with_clock(hz);
        assert_eq!(mcu.write(CR, Size::Word, HSION | HSEEN).is_ok(), taken, "{hz}");
    }
    for (hz, runs) in [(24 * MHZ, true), (32 * MHZ, false)] {
        let mut mcu = with_clock(hz);
        set(&mut mcu, CR, HSION | HSEEN);
        assert_eq!(mcu.write(CFGR, Size::Word, 0b001).is_ok(), runs, "{hz}");
    }
}

/// DS table 5-13: the LSE starts in 0.28 s with LSE_DRIVER at 01, in 0.42 s at
/// 10 and in 0.3 s at 11, and 00 is "Reserved". DS table 3-2: it is on PC1 and
/// PB7.
///
/// RM section 8.6.17 asks for PWR_CR1's DBP before a write to RCC_BDCR, but RM
/// section 6.6.1 has no such bit.
#[test]
fn the_lse_starts_as_fast_as_its_drive_says_and_needs_no_dbp() {
    for (driver, ms) in [(0b01, 280), (0b10, 420), (0b11, 300)] {
        let mut mcu = chip();
        let ends = ["PC1", "PB7"].map(|pad| mcu.pin(pad).unwrap());
        add_crystal(&mut mcu.sim, ends, mcu.rails.gnd, 32_768, None);
        set(&mut mcu, CR, HSION | 7 << 11); // The core need not run fast.
        set(&mut mcu, ECSCR, driver << 16);
        set(&mut mcu, BDCR, 1);
        wait(&mut mcu, Time::from_ms(ms - 1));
        assert_eq!(read(&mut mcu, BDCR), 1, "{driver:02b}");
        wait(&mut mcu, Time::from_ms(2));
        assert_eq!(read(&mut mcu, BDCR), 0b11, "{driver:02b}");
    }
    let mut mcu = chip();
    set(&mut mcu, ECSCR, 0);
    let fault = refused(&mut mcu, BDCR, 1);
    assert!(fault.contains("LSE_DRIVER at 00"), "{fault}");
}

/// RM section 8.6.4: LSE_STARTUP selects how long the LSE stabilises. The model
/// has the datasheet's start-up time alone.
#[test]
fn another_stabilisation_time_of_the_lse_is_refused() {
    let fault = refusal(ECSCR, 0b01 << 20);
    assert!(fault.contains("LSE_STARTUP"), "{fault}");
}

/// RM section 8.6.16: RCC_CCIPR has LPTIMSEL at bits 19 and 18, and COMP2SEL
/// and COMP1SEL at bits 11 and 10.
#[test]
fn ccipr_keeps_the_kernel_clocks_of_the_lptim_and_the_comparators() {
    let mut mcu = chip();
    for value in [0b11 << 18, 1 << 10, 1 << 11, 0b11 << 18 | 0b11 << 10] {
        set(&mut mcu, CCIPR, value);
        assert_eq!(read(&mut mcu, CCIPR), value);
    }
}

/// RM sections 8.6.1 to 8.6.17: what is reserved.
#[test]
fn the_clocks_that_rcc_lacks_are_refused() {
    for (register, bits) in [
        (0x00, 1 << 16),     // HSEON
        (0x00, 1 << 19),     // CSSON
        (0x00, 1 << 24),     // PLLON
        (0x08, 0b010),       // SW: PLL
        (0x08, 0b010 << 24), // MCOSEL: reserved
        (0x08, 0b101 << 24), // MCOSEL: PLL
        (0x10, 0b01 << 2),   // HSE_FREQ
        (0x18, 1 << 4),      // HSERDYIE
        (0x18, 1 << 5),      // PLLRDYIE
        (0x54, 1 << 7),      // PVDSEL
        (0x54, 1 << 8),      // The PY32F030's COMP1SEL
        (0x54, 1 << 9),      // The PY32F030's COMP2SEL
        (0x5C, 0b10 << 8),   // RTCSEL: LSI
        (0x5C, 1 << 15),     // RTCEN
        (0x5C, 1 << 16),     // BDRST
    ] {
        refusal(RCC + register, bits);
    }
    // RCC_PLLCFGR's place.
    assert!(chip().read(RCC + 0x0C, Size::Word).is_err());
}

/// RM sections 8.6.12 to 8.6.15 against DS table 1-1: the chip has no DMA, RTC,
/// WWDG or TIM3, whose clocks are reserved bits.
#[test]
fn the_clocks_of_missing_peripherals_are_refused() {
    let missing = ["DMA", "TIM3", "RTC", "WWDG", "USART2", "SPI2", "TIM16", "TIM17", "LED"];
    assert!(missing.iter().all(|name| device().peripheral(name).is_none()));
    for (register, bit) in [(0x38, 0), (0x3C, 1), (0x3C, 10), (0x3C, 11), (0x40, 17), (0x40, 18)] {
        let fault = refusal(RCC + register, 1 << bit);
        assert!(fault.contains("reserved bit"), "{register:#x} {bit}: {fault}");
    }
}

/// RM section 8.6.3: MCOSEL 001 is SYSCLK, and MCOPRE 111 divides it by 128. DS
/// table 3-4: MCO is PA7's alternate function 4.
#[test]
fn mco_puts_the_system_clock_on_pa7() {
    let mut mcu = chip();
    set(&mut mcu, CFGR, 0b111 << 28 | 0b001 << 24);
    let afrl = read(&mut mcu, GPIOA + 0x20);
    set(&mut mcu, GPIOA + 0x20, afrl | 4 << 28);
    let moder = read(&mut mcu, GPIOA);
    set(&mut mcu, GPIOA, moder & !(0b11 << 14) | 0b10 << 14);
    let start = mcu.now();
    wait(&mut mcu, Time::from_us(128));
    let changes = mcu.nets().changes_in(mcu.pin("PA7").unwrap(), start..=mcu.now());
    let rises = changes.filter(|change| change.to == Level::High).count();
    assert!((23..=25).contains(&rises), "{rises}");
}

/// RM sections 9.4.1, 9.4.3 and 9.4.4, with the option bytes as shipped: SWCLK
/// is on PA2 with its pull-down, SWDIO on PB6 with its pull-up, and NRST on
/// PC0.
#[test]
fn the_ports_start_with_the_debug_port_on_pa2_and_pb6() {
    let mut mcu = chip();
    let mut modes = |port| [0x00, 0x08, 0x0C].map(|offset| read(&mut mcu, port + offset));
    assert_eq!(modes(GPIOA), [0xFFEF, 0, 0x20]);
    assert_eq!(modes(GPIOB), [0xEFFF, 0x3000, 0x1000]);
    assert_eq!(modes(GPIOC), [0xF, 0, 0]);
    let level = |pin| mcu.nets().level(mcu.pin(pin).unwrap());
    let levels = ["PA2", "PB6", "PC0", "PB3"].map(level);
    assert_eq!(levels, [Level::Low, Level::High, Level::High, Level::Floating]);
}

/// RM section 4.8.6: with NRST_MODE and SWD_MODE at 1, PC0 is SWDIO and PB6 a
/// GPIO. RM sections 9.4.1, 9.4.3 and 9.4.4 give the ports' values for it.
#[test]
fn the_option_bytes_move_swdio_to_pc0() {
    let config = Config::new(device()).option("NRST_MODE", 1);
    let mut mcu = chip_of(config.option("SWD_MODE", 1));
    let mut modes = |port| [0x00, 0x08, 0x0C].map(|offset| read(&mut mcu, port + offset));
    assert_eq!(modes(GPIOB), [0xFFFF, 0, 0]);
    assert_eq!(modes(GPIOC), [0xE, 0b11, 0b01]);
}

/// DS table 3-2: ports A and B have pins 0 to 7, and port C 0 and 1. RM section
/// 9.4.9: the alternate functions above 7 are reserved.
#[test]
fn bits_of_pins_that_are_not_there_are_refused() {
    for (port, pins) in [(GPIOA, 8), (GPIOB, 8), (GPIOC, 2)] {
        for (offset, bit) in [
            (0x04, pins),
            (0x08, 2 * pins),
            (0x0C, 2 * pins),
            (0x14, pins),
            (0x18, pins),
            (0x18, 16 + pins),
            (0x20, 3),
            (0x24, 0),
            (0x28, pins),
        ] {
            let mut mcu = chip();
            let fault = refused(&mut mcu, port + offset, 1 << bit);
            assert!(fault.contains("this chip lacks"), "{port:#x} {offset:#x}: {fault}");
        }
    }
}

/// RM section 11.1.3: EXTI's interrupts are at positions 5, 6 and 7 for the
/// pins, and at 12 for the comparators' lines. RM section 11.2.6: the pins have
/// lines 0 to 7.
#[test]
fn exti_has_lines_for_eight_pins_and_the_comparators() {
    for (line, irq) in [(0, 5), (1, 5), (2, 6), (3, 6), (4, 7), (7, 7), (17, 12), (18, 12)] {
        let mut mcu = chip();
        let masked = read(&mut mcu, EXTI + 0x80);
        assert_eq!(masked, 1 << 29);
        set(&mut mcu, EXTI + 0x80, masked | 1 << line);
        set(&mut mcu, EXTI + 0x08, 1 << line);
        let cycle = mcu.cycles() + 2;
        assert_eq!(mcu.chip.io.interrupts(cycle), 1 << irq, "line {line}");
    }
    for line in [8, 15, 16, 19] {
        for offset in [0x00, 0x04, 0x08, 0x0C, 0x80] {
            refusal(EXTI + offset, 1 << line);
        }
    }
}

/// RM sections 11.3.5 and 11.3.6: EXTI_EXTICR1 has 2 for port C on lines 0 and
/// 1, and the others have ports A and B alone.
#[test]
fn exticr_selects_port_c_for_its_two_pins() {
    let mut mcu = chip();
    let pin = bench(&mut mcu, "PC1");
    mcu.drive(pin, Drive::Low);
    set(&mut mcu, GPIOC, 0b0011); // PC1: input
    set(&mut mcu, EXTI + 0x60, 2 << 8);
    set(&mut mcu, EXTI, 1 << 1);
    set(&mut mcu, EXTI + 0x80, 1 << 29 | 1 << 1);
    wait(&mut mcu, Time::from_us(1));
    mcu.drive(pin, Drive::High);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, EXTI + 0x0C), 1 << 1);
    for (offset, value) in [(0x60, 3), (0x60, 2 << 16), (0x64, 2)] {
        refusal(EXTI + offset, value);
    }
}

/// RM section 10.1.3: GPIO_ENS has a bit for each of the 18 pins.
#[test]
fn gpio_ens_keeps_the_noise_filters_of_the_pins() {
    let mut mcu = chip();
    set(&mut mcu, SYSCFG + 0x1C, 0x3_FFFF);
    assert_eq!(read(&mut mcu, SYSCFG + 0x1C), 0x3_FFFF);
    refusal(SYSCFG + 0x1C, 1 << 18);
}

/// RM section 10.1.1: SYSCFG_CFGR1 has the Fast-mode Plus drive of four pins.
/// No document says what they drive with it.
#[test]
fn fast_mode_plus_is_refused() {
    for bit in 16..20 {
        let fault = refusal(SYSCFG, 1 << bit);
        assert!(fault.contains("Fast-mode Plus"), "{fault}");
    }
}

/// RM section 10.1.2: SYSCFG_CFGR2 has no PVD_LOCK, and no break inputs of
/// TIM16 and TIM17. RM section 6.6: PWR has no PWR_CR2 and PWR_SR, and RM
/// section 11.3 no EXTI_EXTICR3 and EXTI_EXTICR4.
#[test]
fn what_the_chip_lacks_is_a_fault() {
    for bit in [2, 5, 6, 7, 8] {
        let fault = refusal(SYSCFG + 0x18, 1 << bit);
        assert!(fault.contains("this chip lacks"), "{bit}: {fault}");
    }
    for address in [PWR + 0x04, PWR + 0x14, EXTI + 0x68, EXTI + 0x6C] {
        assert!(chip().read(address, Size::Word).is_err(), "{address:#x}");
        assert!(chip().write(address, Size::Word, 0).is_err(), "{address:#x}");
    }
}

/// RM section 6.6.1: PWR_CR1 resets to 0x0007_0000, and DBP, VOS and MRRDY_TIME
/// are reserved.
#[test]
fn pwr_cr1_has_no_dbp_vos_and_mrrdy_time() {
    assert_eq!(read(&mut chip(), PWR), 0x0007_0000);
    for bit in [8, 9, 10, 11] {
        refusal(PWR, 1 << bit);
    }
}

/// RM chapter 18: the watchdog counts IWDG_RLR of the LSI's periods, divided by
/// 4, and then resets the chip. RM section 8.6.18: RCC_CSR has IWDGRSTF at bit
/// 29.
#[test]
fn the_watchdog_resets_the_chip() {
    let mut mcu = chip();
    set(&mut mcu, IWDG, 0xCCCC);
    set(&mut mcu, IWDG, 0x5555);
    wait(&mut mcu, Time::from_ms(1));
    set(&mut mcu, IWDG + 0x08, 15);
    wait(&mut mcu, Time::from_ms(1));
    set(&mut mcu, IWDG, 0xAAAA);
    assert_eq!(read(&mut mcu, CSR) & 1 << 29, 0);
    wait(&mut mcu, Time::from_ms(10));
    assert_ne!(read(&mut mcu, CSR) & 1 << 29, 0);
}

/// Goes into Stop mode, and drives PA5 high once it is awake.
const STOP: &[u8] = thumb_asm!(
    "
        .word 0x20000400, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0xE000E100   @ NVIC_ISER
        ldr r1, =0x21020      @ EXTI0_1, ADC_COMP and LPTIM
        str r1, [r0]
        ldr r0, =0xE000ED10   @ SCR
        movs r1, #4           @ SLEEPDEEP
        str r1, [r0]
        ldr r0, =0x50000018   @ GPIOA_BSRR
        movs r1, #0x20        @ PA5
        wfi
        str r1, [r0]
        b .
        .ltorg
    "
);

/// DS table 5-10: the chip wakes from Stop mode in 7.4 us with the main
/// regulator (LPR 00), and in 11 us with the low-power one (LPR 01).
#[test]
fn an_exti_line_wakes_the_chip_from_stop_mode_in_the_datasheets_time() {
    for (lpr, us) in [(0b00, 7.4), (0b01, 11.0)] {
        let mut mcu = chip();
        mcu.load(&parse_elf(STOP, EM_ARM).unwrap()).unwrap();
        let button = bench(&mut mcu, "PA0");
        mcu.drive(button, Drive::Low);
        set(&mut mcu, GPIOA, 0xFFEF & !(0b11 << 10 | 0b11) | 0b01 << 10);
        set(&mut mcu, EXTI, 1);
        set(&mut mcu, EXTI + 0x80, 1 << 29 | 1);
        set(&mut mcu, PWR, 0x0007_0000 | lpr << 14);
        wait(&mut mcu, Time::from_ms(1));
        let pressed = mcu.now();
        mcu.drive(button, Drive::High);
        wait(&mut mcu, Time::from_us(20));
        let history = mcu.nets().history(mcu.pin("PA5").unwrap());
        let &(woken, level) = history.iter().next_back().unwrap();
        assert_eq!(level, Level::High);
        let took = (woken - pressed).as_ps() as f64 / 1e6;
        // The edge goes through EXTI, and the core has instructions to run.
        assert!((us..us + 0.5).contains(&took), "LPR {lpr:02b}: {took} us");
    }
}

/// RM section 14.3.5: Stop mode has "no impact on COMP", whose interrupt wakes
/// the chip through EXTI line 17. RM section 14.3.3: "When you need to work in
/// stop mode, choose LSE or LSI". Neither says that the regulator matters.
#[test]
fn a_comparator_wakes_the_chip_from_stop_mode_on_either_regulator() {
    for lpr in [0b00, 0b01] {
        let mut mcu = chip();
        mcu.load(&parse_elf(STOP, EM_ARM).unwrap()).unwrap();
        let [plus, minus] = ["PB1", "PB0"].map(|pin| mcu.pin(pin).unwrap());
        let gnd = mcu.rails.gnd;
        let input = mcu.sim.add_source(plus, gnd, 1.0);
        mcu.sim.add_source(minus, gnd, 2.0);
        let moder = read(&mut mcu, GPIOA);
        set(&mut mcu, GPIOA, moder & !(0b11 << 10) | 0b01 << 10);
        set(&mut mcu, CSR, 1);
        set(&mut mcu, CCIPR, 1 << 10);
        set(&mut mcu, RCC + 0x40, 0b11 << 21 | 1);
        set(&mut mcu, 0x4001_0200, 1);
        set(&mut mcu, EXTI, 1 << 17);
        set(&mut mcu, EXTI + 0x80, 1 << 29 | 1 << 17);
        set(&mut mcu, PWR, 0x0007_0000 | lpr << 14);
        wait(&mut mcu, Time::from_ms(1));
        let led = mcu.pin("PA5").unwrap();
        assert_eq!(mcu.nets().level(led), Level::Low, "LPR {lpr:02b}: asleep");
        mcu.sim.set_source(input, 3.0);
        wait(&mut mcu, Time::from_us(100));
        assert_eq!(mcu.nets().level(led), Level::High, "LPR {lpr:02b}: awake");
    }
}

/// RM table 17-3: "No effect when LPTIM is clocked by LSE or LSI. LPTIM
/// interrupts cause the device to exit Stop." A write of LPTIM_ARR that is
/// still on its way arrives there too, and ARROK (section 17.6.1) wakes the
/// chip.
#[test]
fn the_lptim_wakes_the_chip_from_stop_mode() {
    const LPTIM: u32 = 0x4000_7C00;
    // ARRM comes 50 periods after the start, and ARROK within the first few.
    for (flag, from, to) in [(1 << 1, 50, 60), (1 << 4, 2, 7)] {
        let mut mcu = chip();
        mcu.load(&parse_elf(STOP, EM_ARM).unwrap()).unwrap();
        let moder = read(&mut mcu, GPIOA);
        set(&mut mcu, GPIOA, moder & !(0b11 << 10) | 0b01 << 10);
        set(&mut mcu, CSR, 1);
        set(&mut mcu, CCIPR, 0b01 << 18);
        set(&mut mcu, RCC + 0x3C, 1 << 31 | 1 << 28);
        set(&mut mcu, EXTI + 0x80, 1 << 29);
        wait(&mut mcu, Time::from_us(1));
        for (offset, value) in [(0x08, flag), (0x10, 1), (0x18, 50), (0x10, 0b11)] {
            set(&mut mcu, LPTIM + offset, value);
        }
        // The core has not run far enough to sleep yet.
        let period = |count: u64| Time::from_ps(count * 1_000_000_000_000 / 32_768);
        // The LSI takes up to 150 us to start.
        let led = mcu.pin("PA5").unwrap();
        wait(&mut mcu, period(from));
        assert_eq!(mcu.nets().level(led), Level::Low, "{flag:#x}: asleep");
        wait(&mut mcu, period(to - from) + Time::from_us(200));
        assert_eq!(mcu.nets().level(led), Level::High, "{flag:#x}: awake");
        assert_ne!(read(&mut mcu, LPTIM) & flag, 0);
    }
}

/// RM sections 19.5.2, 20.5.4, 20.5.6, 22.9.3 and 22.9.4: what the I2C, USART1
/// and DBG lack of the PY32F030's.
#[test]
fn the_serial_interfaces_and_dbg_refuse_the_bits_that_they_lack() {
    const DBG: u32 = 0x4001_5800;
    let mut mcu = chip();
    set(&mut mcu, RCC + 0x3C, 1 << 28 | 1 << 27 | 1 << 21);
    set(&mut mcu, RCC + 0x40, 1 << 14 | 1);
    for (address, value) in [(DBG + 0x04, 1 << 1), (DBG + 0x08, 1 << 31)] {
        set(&mut mcu, address, value);
        assert_eq!(read(&mut mcu, address), value);
    }
    set(&mut mcu, DBG + 0x0C, 1 << 15 | 1 << 11);
    assert_eq!(read(&mut mcu, 0x4001_3800), 0xC0, "USART_SR");
    for (address, bits) in [
        (0x4000_5404, 0b11 << 11),      // I2C_CR2: DMAEN and LAST
        (0x4001_380C, 1),               // USART_CR1: SBK
        (0x4001_3814, 0b11 << 6),       // USART_CR3: DMAR and DMAT
        (DBG + 0x08, 1 << 1 | 7 << 10), // TIM3, RTC, WWDG and IWDG
        (DBG + 0x0C, 0b11 << 17),       // TIM16 and TIM17
    ] {
        for bit in (0..32).map(|bit| 1 << bit).filter(|bit| bits & bit != 0) {
            let fault = refused(&mut mcu, address, bit);
            assert!(fault.contains("this chip lacks"), "{address:#x} {bit:#x}: {fault}");
        }
    }
}

/// USART1 sends on PA3 (AF1): DS table 3-4. RM section 20.3.2: a frame is a
/// start bit, 8 bits from the lowest, and a stop bit.
#[test]
fn usart1_sends_a_frame_on_pa3() {
    let mut mcu = chip();
    set(&mut mcu, RCC + 0x40, 1 << 14 | 1);
    let moder = read(&mut mcu, GPIOA);
    set(&mut mcu, GPIOA, moder & !(0b11 << 6) | 0b10 << 6);
    set(&mut mcu, GPIOA + 0x20, 1 << 12);
    set(&mut mcu, 0x4001_3808, 24 << 4); // BRR: 24 MHz / 16 / 24, 62.5 kbaud
    set(&mut mcu, 0x4001_380C, 1 << 13 | 1 << 3); // CR1: UE and TE
    wait(&mut mcu, Time::from_us(200)); // The idle frame.
    let start = mcu.now();
    set(&mut mcu, 0x4001_3804, 0x53);
    wait(&mut mcu, Time::from_us(200));
    let tx = mcu.pin("PA3").unwrap();
    let bits: Vec<bool> = (0..10)
        .map(|bit| mcu.nets().level_at(tx, start + Time::from_us(16 * bit + 9)) == Level::High)
        .collect();
    let expected = [false, true, true, false, false, true, false, true, false, true];
    assert_eq!(bits, expected);
}

/// The registers of the peripherals without a model are faults that name them.
#[test]
fn a_peripheral_without_a_model_is_a_fault() {
    for (name, address) in [("TIM1", 0x4001_2C00), ("TIM14", 0x4000_2000)] {
        let fault = chip().read(address, Size::Word).unwrap_err().to_string();
        assert!(fault.contains(name), "{fault}");
    }
}
