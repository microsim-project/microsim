use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::{Sim, Time};
use microsim_core::units::{Frequency, Resistance};
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_desc::{Limits, Parameter};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::CoreConfig;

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
/// and 3.4: the core has the FPU and the MPU.
#[test]
fn the_core_is_a_cortex_m4_with_86_interrupts_and_16_priorities() {
    let CoreConfig::Armv7m(core) = device().core else { panic!("not an ARMv7-M core") };
    assert_eq!((core.irq_count, core.priority_bits), (86, 4));
    assert_eq!((core.dsp, core.fpu, core.mpu), (true, true, true));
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
    let rails = sim.add_supply("VDD", "GND", 3.3);
    let battery = sim.add_net("BAT");
    let chip = Mcu::builder("U1", Config::new(device()));
    let id = chip.supply("1", battery).rails(rails).build(&mut sim).expect("the chip builds");
    sim.add_source(battery, rails.gnd, 2.8);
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
    assert_eq!(device().nrst_pulse, expected);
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
    let mut mcu = Standalone::new(config).unwrap();
    for offset in [0, 4, 8] {
        assert_eq!(mcu.read(0x1FFF_7A10 + offset, Size::Word), Ok(0x0707_0707));
    }
    assert_eq!(mcu.read(0x1FFF_7A22, Size::Half), Ok(512));
}

/// The fault that the chip stops with as its program loads a word from `addr`.
fn load_from(addr: u32) -> Result<(), Fault> {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r1, [r0]
            b .
        "
    );
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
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

/// RM0383 rev 4 section 4.4.1: CRC_DR is at offset 0. Section 22.16.4: OTG_FS's
/// OTG_FS_DCTL is at 0x804. Section 20.5.1: SPI_CR1 is at offset 0, and table
/// 37 gives SPI5 vector 85, past the lines a chip reaches.
#[test]
fn a_peripheral_without_a_model_names_the_register() {
    assert_eq!(load_from(0x4002_3000), no_model("CRC", "DR", 0));
    assert_eq!(load_from(0x5000_0804), no_model("OTG_FS", "DCTL", 0x804));
    assert_eq!(load_from(0x4001_5000), no_model("SPI5", "CR1", 0));
}

/// Run the chip at 100 MHz from the HSI's PLL, 16 MHz over 8 times 100 over 2,
/// with PWR_CR at `pwr_cr`, 3 wait states and PCLK1 at 50 MHz.
fn run_at_100_mhz(pwr_cr: u32) -> (Standalone, Result<Stop, Fault>) {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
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
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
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
