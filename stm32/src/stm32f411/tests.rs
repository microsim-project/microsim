use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::{Frequency, Resistance};
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_desc::{Limits, Parameter};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::CoreConfig;
use crate::testing::{boot0_low, crystal_place};

/// RM0383 rev 4 table 3: flash memory from 0x0800_0000, and section 2.3.1: 128
/// Kbytes of SRAM from 0x2000_0000. DS10314 rev 8 table 2: 512 Kbytes of flash
/// on the xE parts.
#[test]
fn the_part_has_the_flash_and_sram_of_its_size() {
    assert_eq!(device().flash, (0x0800_0000, 0x8_0000));
    assert_eq!(device().ram, (0x2000_0000, 0x2_0000));
}

#[test]
fn a_part_the_chip_does_not_have_is_refused() {
    let error = part("STM32F411RCT").unwrap_err();
    assert_eq!(error.message, "STM32F411xE has no part STM32F411RCT");
}

/// RM0383 rev 4 section 6.2.6: "After a system reset, the HSI oscillator is
/// selected as the system clock", and section 6.2.2: the HSI is 16 MHz.
#[test]
fn the_core_starts_at_16_mhz() {
    assert_eq!(device().reset_hz, 16_000_000);
}

/// RM0383 rev 4 section 10.1.1: "4 bits of interrupt priority are used", and
/// table 37 numbers the vectors up to 85, SPI5's. DS10314 rev 8 sections 3.1
/// and 3.4: the core has the FPU and the MPU. RM0383 section 2.3.3: it has the
/// bit-band aliases.
#[test]
fn the_core_is_a_cortex_m4_with_86_interrupts_and_16_priorities() {
    let CoreConfig::Armv7m(core) = device().core else { panic!("not an ARMv7-M core") };
    assert_eq!((core.irq_count, core.priority_bits), (86, 4));
    assert_eq!((core.dsp, core.fpu, core.mpu, core.bit_band), (true, true, true, true));
    assert_eq!(device().peripheral("SPI5").unwrap().interrupts, [85]);
}

/// RM0383 rev 4 section 10.1.2: "The SysTick calibration value is fixed to
/// 10500", and section 6.2: SysTick can run on "the AHB clock (HCLK) divided by
/// 8".
#[test]
fn systick_has_the_calibration_value_10500_and_hclk_divided_by_8() {
    let CoreConfig::Armv7m(core) = device().core else { panic!("not an ARMv7-M core") };
    assert_eq!((core.systick_calib, core.systick_divider), (10_500, Some(8)));
}

/// RM0383 rev 4 section 23.13: "The DWT unit consists of four comparators", and
/// it has a counter of clock cycles. DDI 0403E.e section C1.8.7: DWT_CTRL has
/// their number in its top bits, and a 1 for each counter that is missing.
#[test]
fn the_dwt_has_four_comparators_and_the_cycle_counter() {
    let CoreConfig::Armv7m(core) = device().core else { panic!("not an ARMv7-M core") };
    assert_eq!(core.dwt_ctrl, Some(0x4000_0000));
}

/// RM0383 rev 4 section 3.8.6: FLASH_OPTCR resets to 0x0FFF_AAED. By table 9,
/// that is read protection level 0, no reset in Stop or Standby mode, the
/// software watchdog, BOR off, and every sector without protection.
#[test]
fn the_option_bytes_are_shipped_without_protection() {
    let config = Config::new(device());
    for (option, value) in [
        ("RDP", 0xAA),
        ("nRST_STDBY", 1),
        ("nRST_STOP", 1),
        ("WDG_SW", 1),
        ("BOR_LEV", 3),
        ("nWRP", 0xFF),
        ("SPRMOD", 0),
    ] {
        assert_eq!(config.option_value(option), value, "{option}");
    }
}

/// DS10314 rev 8 table 2: the STM32F411Rx have 50 GPIOs. Table 8: PA5 on pin 21
/// and PB9 on pin 62, but no PB11, whose place VCAP_1 has.
#[test]
fn the_lqfp64_has_50_gpio_pins() {
    let ports = device().pins.iter().filter(|pin| pin.starts_with('P'));
    assert_eq!(ports.count(), 50);
    let pins = &device().pins;
    assert!(["PA5", "PB9"].iter().all(|pad| pins.iter().any(|pin| pin == pad)));
    assert!(!pins.iter().any(|pin| pin == "PB11"));
}

/// DS10314 rev 8 table 8: PC14-OSC32_IN, PC15-OSC32_OUT, PH0-OSC_IN and
/// PH1-OSC_OUT.
#[test]
fn the_crystals_go_on_pc14_and_pc15_and_ph0_and_ph1() {
    assert_eq!(device().lse_pins, Some(["PC14".into(), "PC15".into()]));
    assert_eq!(device().hse_pins, Some(["PH0".into(), "PH1".into()]));
}

/// DS10314 rev 8 table 8: NRST is pin 7, a pin of its own and no port's, which
/// nothing models.
#[test]
fn no_port_pin_carries_nrst() {
    assert_eq!(device().nrst, None);
}

/// DS10314 rev 8 table 14: VBAT may be a battery's, from 1.65 V.
#[test]
fn the_chip_runs_with_vbat_on_a_net_of_its_own() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VDD", "GND", 3.3);
    let battery = sim.net_add("BAT");
    let chip = Mcu::builder("U1", Config::new(device())).pad("BOOT0", rails.gnd);
    let id = chip.supply("1", battery).rails(rails).build(&mut sim).expect("the chip builds");
    sim.source_add(battery, rails.gnd, 2.8);
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
    assert!(sim.run_until(Time::from_us(100)).is_ok());
}

/// DS10314 rev 8 table 19: 0.5 ms at least, 1.5 ms typical and 3 ms at most.
#[test]
fn the_temporization_is_that_of_table_19() {
    let us = |us| Some(Time::from_us(us));
    let expected = Limits { minimum: us(500), typical: us(1500), maximum: us(3000) };
    assert_eq!(device().temporization, expected);
}

/// DS10314 rev 8 table 56: a pulse on NRST is not filtered from 300 ns.
#[test]
fn a_pulse_on_nrst_of_300_ns_is_not_filtered() {
    let expected = Limits { minimum: Some(Time::from_ns(300)), typical: None, maximum: None };
    assert_eq!(device().nrst_pulse, Some(expected));
}

/// DS10314 rev 8 table 39: fHSI is 16 MHz, off by -8 to 5.5 % from -40 to 125
/// °C. tsu(HSI) is 2.2 µs typical and 4 µs at most.
#[test]
fn the_hsi_is_as_table_39_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let limits =
        Limits { minimum: hz(14_720_000), typical: hz(16_000_000), maximum: hz(16_880_000) };
    assert_eq!(device().hsi_frequency, limits);
    let ns = |ns| Some(Time::from_ns(ns));
    let limits = Limits { minimum: None, typical: ns(2_200), maximum: ns(4_000) };
    assert_eq!(device().hsi_start_up, limits);
}

/// DS10314 rev 8 table 40: fLSI is 17 to 47 kHz, and 32 kHz typical. tsu(LSI)
/// is 15 µs typical and 40 µs at most.
#[test]
fn the_lsi_is_as_table_40_has_it() {
    let khz = |khz| Some(Frequency::from_khz(khz));
    let limits = Limits { minimum: khz(17), typical: khz(32), maximum: khz(47) };
    assert_eq!(device().lsi_frequency, limits);
    let us = |us| Some(Time::from_us(us));
    assert_eq!(device().lsi_start_up, Limits { minimum: None, typical: us(15), maximum: us(40) });
}

/// DS10314 rev 8 tables 53 and 56: every pull is 30 to 50 kΩ, and 40 kΩ
/// typical.
#[test]
fn the_pulls_are_those_of_tables_53_and_56() {
    let kohm = |kohm: u64| Some(Resistance::from_ohms(1_000 * kohm));
    let limits = Limits { minimum: kohm(30), typical: kohm(40), maximum: kohm(50) };
    for symbol in ["RPU", "RPD", "RPU(NRST)"] {
        let parameter = device().parameters.iter().find(|other| other.symbol == symbol);
        assert_eq!(parameter.and_then(Parameter::resistance), Some(limits), "{symbol}");
    }
}

/// DS10314 rev 8 table 54: 0.4 V with 8 mA from 2.7 V, with 6 mA from 1.8 V and
/// with 4 mA from 1.7 V. Table 12: 25 mA for any pin, and table 8 note 2: 3 mA
/// for PC13 to PC15, which the power switch supplies.
#[test]
fn the_outputs_are_those_of_table_54() {
    for (pad, source) in [("PA0", "25 mA"), ("PC13", "3 mA"), ("PC15", "3 mA")] {
        let output = device().outputs.of(pad).unwrap();
        let rows = output.levels.iter();
        let rows = rows.map(|row| (row.vcc, row.low_ohms().round(), row.high_ohms().unwrap()));
        let rows: Vec<_> = rows.map(|(vcc, low, high)| (vcc, low, high.round())).collect();
        assert_eq!(rows, [(1.7, 100.0, 100.0), (1.8, 67.0, 67.0), (2.7, 50.0, 50.0)], "{pad}");
        assert_eq!(output.max_sink, Some("25 mA".parse().unwrap()), "{pad}");
        assert_eq!(output.max_source, Some(source.parse().unwrap()), "{pad}");
    }
}

/// RM0383 rev 4 sections 24.1 and 24.2: the unique ID from 0x1FFF_7A10 and the
/// flash's size in Kbytes at 0x1FFF_7A22.
#[test]
fn the_chip_has_a_unique_id_and_the_size_of_its_flash() {
    let config = Config::new(device()).unique_id(&[7; 12]).unwrap();
    let mut mcu = boot0_low(config).unwrap();
    for offset in [0, 4, 8] {
        assert_eq!(mcu.read(0x1FFF_7A10 + offset, Size::Word), Ok(0x0707_0707));
    }
    assert_eq!(mcu.read(0x1FFF_7A22, Size::Half), Ok(512));
}

/// The fault that the chip stops with as its program loads a word from `addr`.
fn load_from(addr: u32) -> Result<(), Fault> {
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r1, [r0]
            b .
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0] = addr;
    mcu.step()
}

/// The fault of `peripheral`, which has no model, at `register`.
fn no_model(peripheral: &str, register: &str, offset: u32) -> Result<(), Fault> {
    let fault = PeripheralFault::NoModel { register: Some(register.into()), offset };
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
    Err(Fault::Component { component, fault })
}

/// RM0383 rev 4 section 22.16.4: OTG_FS's OTG_FS_DCTL is at 0x804. Section
/// 21.9.1: SDIO_POWER is at offset 0.
#[test]
fn a_peripheral_without_a_model_names_the_register() {
    assert_eq!(load_from(0x5000_0804), no_model("OTG_FS", "DCTL", 0x804));
    assert_eq!(load_from(0x4001_2C00), no_model("SDIO", "POWER", 0));
}

/// RCC_CR, RCC_CFGR and RCC_AHB1ENR.
const RCC_CR: u32 = 0x4002_3800;
const RCC_CFGR: u32 = 0x4002_3808;
const RCC_AHB1ENR: u32 = 0x4002_3830;
const GPIOA: u32 = 0x4002_0000;
const GPIOC: u32 = 0x4002_0800;
const GPIOH: u32 = 0x4002_1C00;

/// A chip in reset's state, with every port clocked.
fn with_ports() -> Standalone {
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
    mcu.write(RCC_AHB1ENR, Size::Word, 0x9F).unwrap();
    mcu
}

/// A driver of a part outside the chip on `pin`.
fn driver_on(mcu: &mut Standalone, pin: &str) -> DriverId {
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let net = mcu.pad(pin).unwrap();
    mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
}

/// The text of the fault of a word `value` written to `addr`.
#[track_caller]
fn refusal(mcu: &mut Standalone, addr: u32, value: u32) -> String {
    mcu.write(addr, Size::Word, value).unwrap_err().to_string()
}

/// RM0383 rev 4 sections 8.4.1, 8.4.3 and 8.4.4: ports A and B, which have the
/// debug port's pins, reset with values of their own, and the others to 0.
#[test]
fn ports_a_and_b_reset_with_the_debug_ports_pins_set_up() {
    let mut mcu = with_ports();
    let mut setup = |port: u32| {
        [0x00, 0x08, 0x0C].map(|offset| mcu.read(0x4002_0000 + port + offset, Size::Word).unwrap())
    };
    assert_eq!(setup(0x000), [0xA800_0000, 0x0C00_0000, 0x6400_0000], "A");
    assert_eq!(setup(0x400), [0x0000_0280, 0x0000_00C0, 0x0000_0100], "B");
    for port in [0x800, 0xC00, 0x1000, 0x1C00] {
        assert_eq!(setup(port), [0; 3], "{port:#x}");
    }
}

/// RM0383 rev 4 sections 8.4.1 and 8.4.7: MODER's 01 makes a pin an output, and
/// BSRR sets and resets it. PA5 is the LED of the NUCLEO-F411RE.
#[test]
fn a_port_drives_its_pins() {
    let mut mcu = with_ports();
    let pa5 = mcu.pad("PA5").unwrap();
    mcu.write(GPIOA, Size::Word, 0xA800_0400).unwrap();
    for (bsrr, level) in [(1 << 5, Level::High), (1 << 21, Level::Low)] {
        mcu.write(GPIOA + 0x18, Size::Word, bsrr).unwrap();
        assert_eq!(mcu.nets().level(pa5), level);
    }
}

/// RM0383 rev 4 sections 8.4.1 and 8.4.5: a pin resets as an input, and IDR
/// reads its level. PC13 is the button of the NUCLEO-F411RE.
#[test]
fn a_port_reads_its_pins() {
    let mut mcu = with_ports();
    let button = driver_on(&mut mcu, "PC13");
    for (drive, idr) in [(Drive::High, 1 << 13), (Drive::Low, 0)] {
        mcu.drive(button, drive);
        assert_eq!(mcu.read(GPIOC + 0x10, Size::Word), Ok(idr));
    }
}

/// RM0383 rev 4 table 26: the last register of a port is AFRH at 0x24. Other
/// series have BRR at 0x28.
#[test]
fn a_port_has_no_brr() {
    let mut mcu = with_ports();
    let fault = PeripheralFault::NoModel { register: None, offset: 0x28 };
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Peripheral { peripheral: "GPIOA".into(), fault };
    let fault = Fault::Component { component, fault };
    assert_eq!(mcu.write(GPIOA + 0x28, Size::Word, 1 << 5), Err(fault.clone()));
    assert_eq!(mcu.read(GPIOA + 0x28, Size::Word), Err(fault));
}

/// The chip with PA8 on MCO1 and PC9 on MCO2, an HSE of 8 MHz and an LSE, both
/// on and ready.
fn with_clock_outputs() -> Standalone {
    let mut mcu = with_ports();
    crystal_place(&mut mcu, ["PH0", "PH1"], 8_000_000, Time::from_us(100));
    crystal_place(&mut mcu, ["PC14", "PC15"], 32_768, Time::from_us(100));
    mcu.write(GPIOA, Size::Word, 0xA800_0000 | 0b10 << 16).unwrap();
    mcu.write(GPIOC, Size::Word, 0b10 << 18).unwrap();
    mcu.write(RCC_CR, Size::Word, CR_RESET | HSEON).unwrap();
    // PWREN and DBP, for LSEON.
    mcu.write(0x4002_3840, Size::Word, 1 << 28).unwrap();
    mcu.write(0x4000_7000, Size::Word, 0x8000 | 1 << 8).unwrap();
    mcu.write(0x4002_3870, Size::Word, 1).unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    mcu.run_until(Time::from_us(300)).unwrap();
    mcu
}

/// A program that spins.
const SPIN: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        b .
    "
);

/// The clock on `pad`, if it carries one, in hertz.
fn clock_on(mcu: &Standalone, pad: &str) -> Option<f64> {
    let clock = mcu.nets().wave(mcu.pad(pad).unwrap()).clock()?;
    Some(clock.frequency().as_hz() as f64 / f64::from(clock.divider()))
}

/// Write `cfgr` to RCC_CFGR, and give the outputs time to change.
fn outputs_select(mcu: &mut Standalone, cfgr: u32) {
    mcu.write(RCC_CFGR, Size::Word, cfgr).unwrap();
    let until = mcu.now() + Time::from_us(100);
    mcu.run_until(until).unwrap();
}

/// DS10314 rev 8 table 9: AF0 is MCO_1 on PA8 and MCO_2 on PC9. RM0383 rev 4
/// section 6.3.3: MCO1 and MCO2 reset to 00, the HSI and SYSCLK, so either pin
/// carries a clock as soon as its port selects it.
#[test]
fn a_pin_that_selects_a_clock_output_carries_the_16_mhz_of_reset() {
    let mut mcu = with_ports();
    for (pin, moder, value) in
        [("PA8", GPIOA, 0xA800_0000 | 0b10 << 16), ("PC9", GPIOC, 0b10 << 18)]
    {
        assert_eq!(mcu.nets().level(mcu.pad(pin).unwrap()), Level::Floating);
        mcu.write(moder, Size::Word, value).unwrap();
        let hz = mcu.chip.clock().hz() as f64;
        assert_eq!(clock_on(&mcu, pin), Some(hz), "{pin}");
    }
}

/// RM0383 rev 4 section 6.3.3: MCO1's 00 is the HSI, 01 the LSE, 10 the HSE and
/// 11 the PLL, here 8 MHz over 8 times 100 over 2.
#[test]
fn mco1_carries_the_clock_it_selects() {
    let mut mcu = with_clock_outputs();
    let hsi = mcu.chip.clock().hz() as f64;
    mcu.write(RCC_CR + 4, Size::Word, 0x2440_1908).unwrap();
    mcu.write(RCC_CR, Size::Word, CR_RESET | HSEON | 1 << 24).unwrap();
    let until = mcu.now() + Time::from_us(400);
    mcu.run_until(until).unwrap();
    for (select, hz) in [(0b01, 32_768.0), (0b10, 8e6), (0b11, 50e6), (0b00, hsi)] {
        outputs_select(&mut mcu, select << 21);
        assert_eq!(clock_on(&mcu, "PA8"), Some(hz), "{select:#04b}");
    }
}

/// RM0383 rev 4 section 6.3.3: MCO2's 00 is SYSCLK, whatever clocks it, 10 the
/// HSE and 11 the PLL.
#[test]
fn mco2_carries_the_clock_it_selects() {
    let mut mcu = with_clock_outputs();
    let hsi = mcu.chip.clock().hz() as f64;
    mcu.write(RCC_CR + 4, Size::Word, 0x2440_1908).unwrap();
    mcu.write(RCC_CR, Size::Word, CR_RESET | HSEON | 1 << 24).unwrap();
    let until = mcu.now() + Time::from_us(400);
    mcu.run_until(until).unwrap();
    // The HSI over 2 is HCLK in the first, and SYSCLK the HSE in the second.
    for (cfgr, hz) in [(0b1000 << 4, hsi), (0b01, 8e6), (0b10 << 30, 8e6), (0b11 << 30, 50e6)] {
        outputs_select(&mut mcu, cfgr);
        assert_eq!(clock_on(&mcu, "PC9"), Some(hz), "{cfgr:#x}");
    }
}

/// RM0383 rev 4 section 6.3.3: MCO1PRE and MCO2PRE divide by 1 for 0xx, and by
/// 2 to 5 for 100 to 111.
#[test]
fn the_prescalers_divide_the_clock_outputs_by_1_to_5() {
    let mut mcu = with_clock_outputs();
    for (pre, divider) in [(0, 1.0), (3, 1.0), (4, 2.0), (5, 3.0), (6, 4.0), (7, 5.0)] {
        outputs_select(&mut mcu, 0b10 << 21 | pre << 24);
        assert_eq!(clock_on(&mcu, "PA8"), Some(8e6 / divider), "MCO1PRE {pre:#05b}");
        outputs_select(&mut mcu, 0b10 << 30 | pre << 27);
        assert_eq!(clock_on(&mcu, "PC9"), Some(8e6 / divider), "MCO2PRE {pre:#05b}");
    }
}

/// RM0383 rev 4 does not say what an output of a clock that is off does, so its
/// level is one that nobody knows.
#[test]
fn an_output_of_a_clock_that_is_off_is_at_an_unknown_level() {
    let mut mcu = with_clock_outputs();
    outputs_select(&mut mcu, 0b10 << 21);
    mcu.write(RCC_CR, Size::Word, CR_RESET).unwrap();
    let until = mcu.now() + Time::from_us(100);
    mcu.run_until(until).unwrap();
    let pa8 = mcu.pad("PA8").unwrap();
    assert_eq!(mcu.nets().level(pa8), Level::Unknown);
    outputs_select(&mut mcu, 0);
    assert!(clock_on(&mcu, "PA8").is_some());
}

/// RCC_CR's HSEON and HSEBYP, RM0383 rev 4 section 6.3.1.
const HSEON: u32 = 1 << 16;
const HSEBYP: u32 = 1 << 18;
/// RCC_CR after reset, with HSICAL at 0.
const CR_RESET: u32 = 0x83;

/// A chip with a clock of `hz` on OSC_IN, PH0.
fn with_clock_on_ph0(hz: u64) -> Standalone {
    let mut mcu = with_ports();
    let driver = driver_on(&mut mcu, "PH0");
    mcu.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO)));
    mcu
}

/// RM0383 rev 4 section 6.2.1: with HSEBYP and HSEON set, the HSE is a clock
/// that "has to drive the OSC_IN pin".
#[test]
fn the_chip_runs_from_a_clock_on_ph0() {
    let mut mcu = with_clock_on_ph0(8_000_000);
    mcu.write(RCC_CR, Size::Word, CR_RESET | HSEBYP | HSEON).unwrap();
    mcu.write(RCC_CFGR, Size::Word, 0b01).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r1, [r0]
            b .
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0] = RCC_CFGR;
    mcu.run_until(Time::from_us(10)).unwrap();
    assert_eq!(mcu.read(RCC_CFGR, Size::Word), Ok(0b0101), "SWS reads the HSE");
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
}

/// DS10314 rev 8 table 35: fHSE_ext is 1 to 50 MHz.
#[test]
fn the_bypassed_hse_takes_1_to_50_mhz() {
    for (hz, allowed) in
        [(999_999, false), (1_000_000, true), (50_000_000, true), (50_000_001, false)]
    {
        let mut mcu = with_clock_on_ph0(hz);
        let result = mcu.write(RCC_CR, Size::Word, CR_RESET | HSEBYP | HSEON);
        assert_eq!(result.is_ok(), allowed, "{hz} Hz: {result:?}");
    }
}

/// ES0287 rev 6 section 2.2.15: "When an external clock is used and the HSE is
/// bypassed, PH1 cannot be used as GPIO." RM0383 rev 4 section 6.2.1 has
/// OSC_OUT "left HI-Z".
#[test]
fn ph1_is_no_gpio_while_the_hse_is_bypassed() {
    let bypassed = CR_RESET | HSEBYP | HSEON;
    let mut mcu = with_clock_on_ph0(8_000_000);
    mcu.write(RCC_CR, Size::Word, bypassed).unwrap();
    let fault = refusal(&mut mcu, GPIOH, 0b01 << 2);
    assert!(fault.contains("a change of a GPIO pin that the HSE has while it runs"), "{fault}");
    let mut mcu = with_clock_on_ph0(8_000_000);
    mcu.write(GPIOH, Size::Word, 0b01 << 2).unwrap();
    let fault = refusal(&mut mcu, RCC_CR, bypassed);
    assert!(fault.contains("the HSE bypass while a GPIO port drives or pulls OSC_OUT"), "{fault}");
}

/// Run the chip at 100 MHz from the HSI's PLL, 16 MHz over 8 times 100 over 2,
/// with PWR_CR at `pwr_cr`, 3 wait states and PCLK1 at 50 MHz.
fn run_at_100_mhz(pwr_cr: u32) -> (Standalone, Result<Stop, Fault>) {
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            mov r4, #0x10000000     @ PWREN
            str r4, [r0, #0x40]     @ RCC_APB1ENR
            str r3, [r2]            @ PWR_CR
            movw r4, #0x703
            str r4, [r1]            @ FLASH_ACR
            ldr r4, =0x24001908
            str r4, [r0, #4]        @ RCC_PLLCFGR
            ldr r4, [r0]
            orr r4, r4, #0x01000000 @ PLLON
            str r4, [r0]
        wait:
            ldr r4, [r0]
            tst r4, #0x02000000     @ PLLRDY
            beq wait
        vosrdy:
            ldr r4, [r2, #4]
            tst r4, #0x4000
            beq vosrdy
            movw r4, #0x1002        @ PPRE1 2, SW the PLL
            str r4, [r0, #8]        @ RCC_CFGR
            b .
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0..4].copy_from_slice(&[0x4002_3800, 0x4002_3C00, 0x4000_7000, pwr_cr]);
    let stop = mcu.run_until(Time::from_us(400));
    (mcu, stop)
}

/// RM0383 rev 4 section 5.4.1: scale 1 is good for 100 MHz, and table 5: so are
/// 3 wait states from 2.7 V. RCC_CFGR's SWS reads the PLL (section 6.3.3).
#[test]
fn the_chip_runs_at_100_mhz_in_voltage_scale_1() {
    let (mut mcu, stop) = run_at_100_mhz(0b11 << 14);
    assert_eq!(stop, Ok(Stop::Halted), "the program ends in a loop");
    assert_eq!(mcu.read(0x4002_3808, Size::Word), Ok(0x100A));
}

/// RM0383 rev 4 section 5.4.1: "Scale 2 mode (reset value) <= 84 MHz".
#[test]
fn the_chip_refuses_100_mhz_in_the_voltage_scale_of_reset() {
    let what = "an HCLK above what the regulator's voltage scale allows, 64 MHz in scale 3 or 84 \
                MHz in scale 2 (PWR_CR VOS, RM0383 rev 4 section 5.4.1)";
    let fault = PeripheralFault::Unmodelled { what };
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Peripheral { peripheral: "RCC".into(), fault };
    assert_eq!(run_at_100_mhz(0b10 << 14).1, Err(Fault::Component { component, fault }));
}

/// RM0383 rev 4 section 2.3.3: a write to a word of the alias is "a
/// read-modify-write operation on the targeted bit". Bit 24 of RCC_CR, at
/// 0x4002_3800, is PLLON (section 6.3.1), which has its alias at 0x4247_0060.
/// RCC takes it as a word, and sets PLLRDY once the PLL has locked.
#[test]
fn firmware_starts_the_pll_through_its_bit_band_alias() {
    let mut mcu = boot0_low(Config::new(device())).unwrap();
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20020000, main
            .thumb_func
        main:
            movw r0, #0x0060
            movt r0, #0x4247
            movs r1, #1
            str r1, [r0]
            ldr r2, [r0]
        wait:
            ldr r3, [r0, #4] // PLLRDY
            cmp r3, #0
            beq wait
            b .
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (1, 1));
}
