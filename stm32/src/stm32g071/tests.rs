use microsim_asm::thumb_asm;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::Size;
use microsim_core::sim::{Sim, Time};
use microsim_core::units::{Frequency, Voltage};
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_desc::Limits;
use microsim_loader::{EM_ARM, Segment, elf_parse};

use super::*;
use crate::testing::crystal_place;

/// DS12232 rev 5 table 2: 64 Kbytes of flash on the x8 parts and 128 on the
/// xB. RM0444 rev 6 table 7: 36 Kbytes of SRAM with the parity check off.
#[test]
fn a_part_has_the_flash_of_its_size() {
    let x8 = part("STM32G071G8U").unwrap();
    assert_eq!((x8.flash, x8.ram), ((0x0800_0000, 0x1_0000), (0x2000_0000, 0x9000)));
    assert_eq!(device().flash, (0x0800_0000, 0x2_0000));
}

/// DS12232 rev 5 section 4: the 28-pin and 32-pin packages come in a GP and
/// an N variant, and table 2 gives every combination of size and package,
/// the WLCSP25 with 128 Kbytes only. Section 7: E is 25 pins, I a UFBGA and
/// Y a WLCSP.
#[test]
fn every_part_is_described() {
    let parts = [
        "EBY", "G8U", "GBU", "G8UN", "GBUN", "K8T", "KBT", "K8TN", "KBTN", "K8U", "KBU", "K8UN",
        "KBUN", "C8T", "CBT", "C8U", "CBU", "R8T", "RBT", "R8I", "RBI",
    ];
    for name in parts.map(|part| format!("STM32G071{part}")) {
        assert!(part(&name).is_ok(), "{name}");
    }
    assert!(part("STM32G071E8Y").is_err());
}

/// DS12232 rev 5 table 23: tRSTTEMPO, the "POR temporization when VDD
/// crosses VPOR", is 250 µs typical and 400 µs at most.
#[test]
fn the_temporization_is_250_us_typical_and_400_us_at_most() {
    let tempo = device().temporization;
    let (typical, maximum) = (Some(Time::from_us(250)), Some(Time::from_us(400)));
    assert_eq!(tempo, Limits { minimum: None, typical, maximum });
}

/// RM0444 rev 6 section 4.1.2: PC13, PC14 and PC15 are in the RTC domain,
/// which the power switch supplies.
#[test]
fn pc13_to_pc15_are_in_the_rtc_domain() {
    let chip = device();
    let mut pads: Vec<&str> =
        chip.pins.iter().map(String::as_str).filter(|pad| chip.in_rtc_domain(pad)).collect();
    pads.sort_unstable();
    assert_eq!(pads, ["PC13", "PC14", "PC15"]);
}

/// DS12232 rev 5 table 41: fHSI16 is 15.88 to 16.08 MHz at 3 V and 30 °C, and
/// drifts by -2 to 1.5 % over temperature and by -0.1 to 0.05 % over VDD.
/// tsu(HSI16) is 0.8 µs typical and 1.2 µs at most.
#[test]
fn the_hsi_is_as_table_41_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let limits =
        Limits { minimum: hz(15_547_000), typical: hz(16_000_000), maximum: hz(16_329_000) };
    assert_eq!(device().hsi_frequency, limits);
    let ns = |ns| Some(Time::from_ns(ns));
    let limits = Limits { minimum: None, typical: ns(800), maximum: ns(1_200) };
    assert_eq!(device().hsi_start_up, limits);
}

/// DS12232 rev 5 table 42: fLSI is 29.5 to 34 kHz, and section 3.19 has it
/// typically 32 kHz. tSU(LSI) is 80 µs typical and 130 µs at most.
#[test]
fn the_lsi_is_as_table_42_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let limits = Limits { minimum: hz(29_500), typical: hz(32_000), maximum: hz(34_000) };
    assert_eq!(device().lsi_frequency, limits);
    let (typical, maximum) = (Some(Time::from_us(80)), Some(Time::from_us(130)));
    assert_eq!(device().lsi_start_up, Limits { minimum: None, typical, maximum });
}

#[test]
fn a_part_the_chip_does_not_have_is_refused() {
    let error = part("STM32G071RCT").unwrap_err();
    assert_eq!(error.message, "STM32G071 has no part STM32G071RCT");
}

/// RM0444 rev 6 section 3.7.8: FLASH_OPTR reads 1 in its reserved bits 31,
/// 30 and 23. Table 17: the factory value of the others, bits 29 to 0, is
/// 1 1 1 1 1 1 X 1 1 1 1 1 1 1 1 1 1 1 1 1 1 0 1 0 1 0 1 0 1 0.
#[test]
fn the_option_bytes_are_as_shipped() {
    let [optr] = &device().options[..] else { panic!("one word of options") };
    assert_eq!(optr.shipped, 0xFFFF_FEAA);
}

/// RM0444 rev 6 section 5.4.1: RCC_CR resets to 0x0000_0500, HSI16 on and
/// undivided.
#[test]
fn the_core_starts_at_16_mhz() {
    assert_eq!(device().reset_hz, 16_000_000);
}

/// Run a program that loads a word from `addr`.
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

/// RM0444 rev 6 section 38.8.1: UCPD_CFGR1 is at offset 0. The SVD names it
/// CFG1.
#[test]
fn a_peripheral_without_a_model_names_the_register() {
    assert_eq!(load_from(0x4000_A000), no_model("UCPD1", "CFG1", 0));
}

/// RM0444 rev 6 table 6: SYSCFG, VREFBUF and COMP share a block, SYSCFG's
/// ITLINE registers from 0x4001_0080 and COMP from 0x4001_0200. Section
/// 8.1.35: ITLINE0 at offset 0x80. Sections 17.3.1 and 18.6.1: VREFBUF_CSR
/// and COMP1_CSR at offset 0. SYSCFG's model has its registers, and wants
/// its clock.
#[test]
fn peripherals_that_share_a_block_each_name_their_registers() {
    let what = "SYSCFG with its clock disabled in RCC_APBENR2";
    let fault = ComponentFault::Peripheral {
        peripheral: "SYSCFG".into(),
        fault: PeripheralFault::Unmodelled { what },
    };
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    assert_eq!(load_from(0x4001_0080), Err(Fault::Component { component, fault }));
    assert_eq!(load_from(0x4001_0030), no_model("VREFBUF", "CSR", 0));
    assert_eq!(load_from(0x4001_0200), no_model("COMP", "COMP1_CSR", 0));
}

/// RM0444 rev 6 section 8.1.35: SYSCFG has no register from offset 0x04 to
/// 0x17. Without a block of its own, it answers only at its registers, and
/// an access between them reaches nothing.
#[test]
fn a_peripheral_without_a_block_answers_only_at_its_registers() {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::BadDataAddress { addr: 0x4001_0004 };
    assert_eq!(load_from(0x4001_0004), Err(Fault::Component { component, fault }));
}

/// SPI1 has I2S, with SPIx_I2SCFGR and SPIx_I2SPR, and SPI2 has neither: its
/// two read as 0 and ignore a write of 0.
///
/// RM0444 rev 6 table 205 gives I2S on SPI2 to the STM32G0B1 and G0C1 only,
/// and section 35.9.9 SPIx_I2SPR the reset value 0x0002. A revision B
/// STM32G071 on a NUCLEO-G071RB reads SPI1_I2SPR as 0x0002, and reads SPI2's
/// two registers as 0 and ignores writes to them (ENG-1147, 2026-12-22). A
/// write of anything else asks for I2S, and is a fault.
#[test]
fn spi2_has_no_i2s_registers() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    // RM0444 rev 6 sections 5.4.15 and 5.4.16: APBENR1's SPI2EN and
    // APBENR2's SPI1EN.
    mcu.write(0x4002_103C, Size::Word, 1 << 14).unwrap();
    mcu.write(0x4002_1040, Size::Word, 1 << 12).unwrap();
    assert_eq!(mcu.read(0x4001_3020, Size::Word), Ok(0x0002));
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let what = "a write other than 0 to SPIx_I2SCFGR or SPIx_I2SPR of an SPI without I2S, which \
                ignores it";
    for offset in [0x1C, 0x20] {
        assert_eq!(mcu.read(0x4000_3800 + offset, Size::Word), Ok(0));
        assert_eq!(mcu.write(0x4000_3800 + offset, Size::Word, 0), Ok(()));
        assert_eq!(mcu.read(0x4000_3800 + offset, Size::Word), Ok(0));
        let fault = PeripheralFault::Unmodelled { what };
        let fault = ComponentFault::Peripheral { peripheral: "SPI2".into(), fault };
        let fault = Fault::Component { component: component.clone(), fault };
        assert_eq!(mcu.write(0x4000_3800 + offset, Size::Word, 1 << 11), Err(fault));
    }
}

/// RM0444 rev 6 table 7: 36 Kbytes of SRAM with the parity check off, as
/// shipped, and 32 Kbytes with it on. The smaller RAM is not modelled, so
/// RAM_PARITY_CHECK at 0, parity on (section 3.7.8), is refused.
#[test]
fn the_ram_parity_check_is_refused() {
    let error = Standalone::new(Config::new(device()).option("RAM_PARITY_CHECK", 0)).err();
    let why =
        "option RAM_PARITY_CHECK is 0b0, not 0b1 as shipped, and what it does is not modelled";
    let refused = BuildError::Config { chip: PART.into(), why: why.into() };
    assert_eq!(error, Some(refused));
}

/// DS12232 rev 5 table 2: 23 GPIOs on the 25-pin part, 26 on the 28-pin
/// parts, 30 on the 32-pin, 44 on the 48-pin and 60 on the 64-pin. Table 12: a
/// pin carries at most one GPIO, but for the pins that carry two pads'
/// functions.
#[test]
fn a_package_has_the_gpio_pins_of_its_pin_count() {
    let chip = crate::g0::stm32g071().unwrap();
    let gpios = |name: &str| {
        let package = chip.packages.iter().find(|package| package.name == name).unwrap();
        package.pins.len()
    };
    for (package, count) in [
        ("WLCSP25", 23),
        ("UFQFPN28", 26),
        ("UFQFPN28N", 26),
        ("LQFP32", 30),
        ("LQFP32N", 30),
        ("UFQFPN32", 30),
        ("UFQFPN32N", 30),
        ("LQFP48", 44),
        ("UFQFPN48", 44),
        ("LQFP64", 60),
        ("UFBGA64", 60),
    ] {
        assert_eq!(gpios(package), count, "{package}");
    }
}

/// DS12232 rev 5 table 21, with VDDA for the ADC.
#[test]
fn the_supplies_are_in_the_ranges_of_table_21() {
    let chip = crate::g0::stm32g071().unwrap();
    let ranges: Vec<_> = chip
        .supplies
        .iter()
        .filter_map(|supply| {
            let mv = |volts: Option<Voltage>| volts.map(|volts| volts.as_uv() / 1000);
            let range = supply.range?;
            Some((&supply.name[..], mv(range.minimum), mv(range.typical), mv(range.maximum)))
        })
        .collect();
    let given = [
        ("VBAT", Some(1550), None, Some(3600)),
        ("VDD", Some(1700), None, Some(3600)),
        ("VDDA", Some(1620), None, Some(3600)),
    ];
    assert_eq!(ranges, given);
}

/// DS12232 rev 5 table 12: VDD/VDDA and VSS/VSSA are on pins 3 and 4 of the
/// 28-pin packages, 4 and 5 of the 32-pin ones, 6 and 7 of the 48-pin ones
/// and 8 and 9 of the LQFP64. The 48-pin and 64-pin packages alone have VBAT
/// and VREF+, on the two pins before these. Figures 3 and 10: the WLCSP25
/// has VDD/VDDA and VSS/VSSA on balls C5 and D5, and the UFBGA64 VDD/VDDA,
/// VREF+ and VBAT on D1 to D3 and VSS/VSSA on E1. Every pin carries a pad or
/// a supply.
#[test]
fn the_supply_pins_are_those_of_table_12() {
    let chip = crate::g0::stm32g071().unwrap();
    let package = |name: &str| chip.packages.iter().find(|p| p.name == name).unwrap();
    let supplies = |name: &str| -> Vec<(String, String)> {
        let pins = package(name).supplies.iter();
        pins.map(|(pin, names)| (pin.clone(), names.join("/"))).collect()
    };
    let pair = |pin: u32, name: &str| (pin.to_string(), name.to_owned());
    for (name, count, vdd) in [
        ("UFQFPN28", 28, 3),
        ("UFQFPN28N", 28, 3),
        ("LQFP32", 32, 4),
        ("LQFP32N", 32, 4),
        ("UFQFPN32", 32, 4),
        ("UFQFPN32N", 32, 4),
    ] {
        let pins = [pair(vdd, "VDD/VDDA"), pair(vdd + 1, "VSS/VSSA")];
        assert_eq!(supplies(name), pins, "{name}");
        assert_eq!(package(name).count, count, "{name}");
    }
    for (name, count, vbat) in [("LQFP48", 48, 4), ("UFQFPN48", 48, 4), ("LQFP64", 64, 6)] {
        let pins = [
            pair(vbat, "VBAT"),
            pair(vbat + 1, "VREF+"),
            pair(vbat + 2, "VDD/VDDA"),
            pair(vbat + 3, "VSS/VSSA"),
        ];
        assert_eq!(supplies(name), pins, "{name}");
        assert_eq!(package(name).count, count, "{name}");
    }
    let balls = |pins: &[(&str, &str)]| -> Vec<(String, String)> {
        pins.iter().map(|&(pin, name)| (pin.to_owned(), name.to_owned())).collect()
    };
    assert_eq!(supplies("WLCSP25"), balls(&[("C5", "VDD/VDDA"), ("D5", "VSS/VSSA")]));
    assert_eq!(package("WLCSP25").count, 25);
    let ufbga = [("D1", "VDD/VDDA"), ("D2", "VREF+"), ("D3", "VBAT"), ("E1", "VSS/VSSA")];
    assert_eq!(supplies("UFBGA64"), balls(&ufbga));
    assert_eq!(package("UFBGA64").count, 64);
    assert_eq!(chip.packages.len(), 11);
    assert!(chip.packages.iter().all(|package| package.unconnected.is_empty()));
    assert!(chip.supplies.iter().all(|supply| supply.checked));
}

/// VBAT may be a battery's, at another voltage than VDD: DS12232 rev 5
/// section 3.7.1 gives it 1.55 to 3.6 V. The pads are on VDD. Table 12 has VBAT
/// on pin 6 of the LQFP64.
#[test]
fn the_chip_runs_with_vbat_on_a_battery() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VDD", "GND", 3.3);
    let battery = sim.net_add("BAT");
    let chip = Mcu::builder("U1", Config::new(device())).supply("6", battery);
    let id = chip.rails(rails).build(&mut sim).expect("the chip builds");
    sim.source_add(battery, rails.gnd, 3.0);
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
    assert!(sim.run_until(Time::from_us(100)).is_ok());
}

/// RM0444 rev 6 section 4.1.2: VBAT allows "the RTC and TAMP to operate even
/// when the main power supply is turned off", which is not modelled. With VBAT
/// on VDD, both go off.
#[test]
fn a_battery_on_vbat_while_vdd_is_off_is_not_modelled() {
    let run = |own_net| {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VDD", "GND", 3.3);
        let battery = sim.net_add("BAT");
        sim.source_add(battery, rails.gnd, 3.0);
        let mut chip = Mcu::builder("U1", Config::new(device())).rails(rails);
        if own_net {
            chip = chip.supply("6", battery);
        }
        chip.build(&mut sim).expect("the chip builds");
        sim.allow(FindingKind::Unpowered);
        sim.advance_to(Time::from_us(100)).unwrap();
        let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
        sim.source_set(source, 0.0);
        sim.advance_to(Time::from_us(200)).map(drop).map_err(|fault| fault.to_string())
    };
    assert_eq!(run(false), Ok(()));
    let fault = run(true).unwrap_err();
    assert!(fault.contains("a backup supply that is on while the chip's supply is off"), "{fault}");
}

/// DS12232 rev 5 table 12: the LQFP64 has every pad, PC14-OSC32_IN on pin
/// 4. The UFQFPN28 has no PB9, the GP variant PB1 on pin 15 and the N
/// variant PB15 there instead.
#[test]
fn a_part_has_only_the_pins_of_its_package() {
    assert_eq!(device().pins.len(), 60);
    assert!(device().pins.iter().any(|pad| pad == "PC10"));
    assert!(device().bonds.is_empty());
    let gp = part("STM32G071GBU").unwrap();
    let n = part("STM32G071GBUN").unwrap();
    for part in [&gp, &n] {
        assert!(!part.pins.iter().any(|pad| pad == "PB9"), "{}", part.name);
    }
    assert!(gp.pins.iter().any(|pad| pad == "PB1") && !gp.pins.iter().any(|pad| pad == "PB15"));
    assert!(n.pins.iter().any(|pad| pad == "PB15") && !n.pins.iter().any(|pad| pad == "PB1"));
}

/// DS12232 rev 5 table 12: the UFBGA64 carries the LQFP64's pads, each on
/// one ball. Figure 10, a sample: PC11 on A1, PA5 on G4, PB11 on H8, PF0 on
/// F1 and PA12 on B8.
#[test]
fn the_ufbga64_carries_the_pads_of_the_lqfp64_by_ball() {
    let chip = crate::g0::stm32g071().unwrap();
    let package = |name: &str| chip.packages.iter().find(|p| p.name == name).unwrap();
    let pads = |name: &str| {
        let mut pads: Vec<String> =
            package(name).pins.iter().flat_map(|(_, p)| p.clone()).collect();
        pads.sort();
        pads
    };
    assert_eq!(pads("UFBGA64"), pads("LQFP64"));
    let ufbga = package("UFBGA64");
    for (ball, pad) in
        [("A1", "PC11"), ("G4", "PA5"), ("H8", "PB11"), ("F1", "PF0"), ("B8", "PA12")]
    {
        assert_eq!(ufbga.pin(ball), Some(&[pad.to_owned()][..]), "{ball}");
    }
    let mut rbi = part("STM32G071RBI").unwrap().pins;
    rbi.sort();
    let mut rbt = device().pins.clone();
    rbt.sort();
    assert_eq!(rbi, rbt);
}

/// DS12232 rev 5 table 12: on the WLCSP25 and the 28-pin and 32-pin
/// packages, one pin carries PC14's functions and PF0's OSC_IN, and another
/// PA4's and PC13's TAMP_IN1, RTC_TS, RTC_OUT1 and WKUP2. Each pin has both
/// pads. On the WLCSP25 they are balls A5 and D3.
#[test]
fn the_small_packages_bond_two_pads_to_a_pin() {
    let chip = crate::g0::stm32g071().unwrap();
    let wlcsp = chip.packages.iter().find(|package| package.name == "WLCSP25").unwrap();
    assert_eq!(wlcsp.pin("A5"), Some(&["PC14".to_owned(), "PF0".to_owned()][..]));
    assert_eq!(wlcsp.pin("D3"), Some(&["PA4".to_owned(), "PC13".to_owned()][..]));
    let small = ["STM32G071EBY", "STM32G071GBU", "STM32G071GBUN", "STM32G071KBT", "STM32G071KBUN"];
    for name in small {
        let part = part(name).unwrap();
        assert_eq!(part.bonds, [["PC14", "PF0"], ["PA4", "PC13"]], "{name}");
    }
}

/// DS12232 rev 5 tables 13 to 17, a sample of each port: the Nucleo-64's
/// USART2 on PA2 and PA3, TIM2_CH1_ETR as both signals, SPI1 with its I2S
/// names, and the oscillators' additional functions.
#[test]
fn pads_carry_the_alternate_functions_of_the_tables() {
    let chip = crate::g0::stm32g071().unwrap();
    let carries = |pad: &str, af: Option<u8>, peripheral: Option<&str>, signal: &str| {
        let pad = chip.pads.iter().find(|candidate| candidate.name == pad).unwrap();
        pad.functions.iter().any(|function| {
            function.af == af
                && function.peripheral.as_deref() == peripheral
                && function.signal == signal
        })
    };
    let cases = [
        ("PA2", Some(1), Some("USART2"), "TX"),
        ("PA3", Some(1), Some("USART2"), "RX"),
        ("PA5", Some(2), Some("TIM2"), "CH1"),
        ("PA5", Some(2), Some("TIM2"), "ETR"),
        ("PB3", Some(0), Some("SPI1"), "SCK"),
        ("PB3", Some(0), Some("SPI1"), "I2S_CK"),
        ("PB7", Some(6), Some("I2C1"), "SDA"),
        ("PC4", Some(1), Some("USART1"), "TX"),
        ("PC15", Some(0), None, "OSC32_EN"),
        ("PD0", Some(0), None, "EVENTOUT"),
        ("PF0", Some(2), Some("TIM14"), "CH1"),
        ("PF2", Some(0), Some("RCC"), "MCO"),
        ("PC14", None, None, "OSC32_IN"),
        ("PF0", None, None, "OSC_IN"),
        ("PF2", None, None, "NRST"),
    ];
    for (pad, af, peripheral, signal) in cases {
        assert!(carries(pad, af, peripheral, signal), "{pad} AF{af:?} {peripheral:?} {signal}");
    }
}

/// DS12232 rev 5 table 12: PF2-NRST is on every package, and PC14-OSC32_IN
/// and PC15-OSC32_OUT, the LSE's pins, too.
#[test]
fn every_part_has_nrst_and_the_lse_pins() {
    let parts = ["STM32G071EBY", "STM32G071GBU", "STM32G071KBTN", "STM32G071CBU", "STM32G071RBI"];
    for name in parts {
        let part = part(name).unwrap();
        assert_eq!(part.nrst.as_deref(), Some("PF2"), "{name}");
        assert_eq!(part.lse_pins, Some(["PC14".into(), "PC15".into()]), "{name}");
    }
}

/// RCC_IOPENR, RM0444 rev 6 section 5.4.13.
const IOPENR: u32 = 0x4002_1034;

/// A GPIO port drives its pins. RM0444 rev 6 section 5.4.13: IOPENR's bit 0
/// clocks port A. Sections 7.5.1 and 7.5.6: MODER's 01 makes a pin an output
/// and ODR sets its level. Section 7.5.1: port A's MODER resets to
/// 0xEBFF_FFFF.
#[test]
fn a_port_drives_its_pins() {
    use microsim_core::sim::net::Level;
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let pa5 = mcu.pad("PA5").unwrap();
    mcu.write(IOPENR, Size::Word, 1).unwrap();
    mcu.write(0x5000_0014, Size::Word, 1 << 5).unwrap();
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_F7FF).unwrap();
    assert_eq!(mcu.nets().level(pa5), Level::High);
}

/// DS12232 rev 5 table 12: on the UFQFPN28, pin 10 carries PA4 and PC13,
/// whose pads are bonded to it. What PC13 drives, PA4's pin carries.
/// RM0444 rev 6 section 5.4.13: IOPENR's bit 2 clocks port C.
#[test]
fn bonded_pads_drive_one_pin() {
    use microsim_core::sim::net::Level;
    let ufqfpn28: &'static Description = Box::leak(Box::new(part("STM32G071GBU").unwrap()));
    let mut mcu = Standalone::new(Config::new(ufqfpn28).skip_start_up()).unwrap();
    let pin = mcu.pad("PA4").unwrap();
    assert_eq!(mcu.pad("PC13"), Ok(pin));
    mcu.write(IOPENR, Size::Word, 1 << 2).unwrap();
    mcu.write(0x5000_0814, Size::Word, 1 << 13).unwrap();
    mcu.write(0x5000_0800, Size::Word, 0xF7FF_FFFF).unwrap();
    assert_eq!(mcu.nets().level(pin), Level::High);
}

/// The PLL on an HSI16 at the highest frequency of DS12232 rev 5 table 41
/// clocks the chip at nominally 64 MHz, for which RM0444 rev 6 table 13 has two
/// wait states and section 5.4.4 the limits of the PLL.
#[test]
fn the_pll_multiplies_an_hsi16_that_is_fast() {
    const RCC: u32 = 0x4002_1000;
    let config = Config::new(device()).param("fHSI16", Param::Maximum).unwrap();
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 16_329_000);
    // FLASH_ACR's LATENCY, then M = 1, N = 8, R = 2 and PLLREN, and PLLON.
    let acr = mcu.read(0x4002_2000, Size::Word).unwrap();
    mcu.write(0x4002_2000, Size::Word, acr | 2).unwrap();
    mcu.write(RCC + 0x0C, Size::Word, 0b10 | 8 << 8 | 1 << 28 | 1 << 29).unwrap();
    mcu.write(RCC, Size::Word, 0x0100_0500).unwrap();
    let words = [0x2000_0400_u32, 0x0800_0009, 0xE7FE_E7FE]; // b .
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    mcu.advance_to(Time::from_us(50)).unwrap();
    mcu.write(RCC + 0x08, Size::Word, 0b010).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 65_316_000);
    assert_eq!(mcu.chip.clock().nominal_hz(), 64_000_000);
}

/// RCC_CSR, RM0444 rev 6 section 5.4.24, and its IWDGRSTF and WWDGRSTF.
const RCC_CSR: u32 = 0x4002_1060;
const IWDGRSTF: u32 = 1 << 29;
const WWDGRSTF: u32 = 1 << 30;

/// A G071 that sleeps in a WFI loop.
fn sleeping() -> Standalone {
    sleeping_as(Config::new(device()).params(Param::Typical))
}

/// The chip `config` describes, sleeping in a WFI loop from the end of its
/// reset.
fn sleeping_as(config: Config) -> Standalone {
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
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// RM0444 rev 6 section 14.2: the CRC unit computes CRC-32 with the
/// polynomial 0x04C1_1DB7 from the initial value 0xFFFF_FFFF, its reset
/// values (sections 14.4.4 and 14.4.5). Section 5.4.14: AHBENR's bit 12
/// clocks it, bit 8 the flash memory.
#[test]
fn crc_computes_the_crc_32_of_a_word() {
    let mut mcu = sleeping();
    mcu.write(0x4002_1038, Size::Word, 1 << 12 | 1 << 8).unwrap();
    mcu.write(0x4002_3000, Size::Word, 0x1234_5678).unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(0x4002_3000, Size::Word), Ok(0xDF8A_8A2B));
}

/// RM0444 rev 6 section 28.3.1: started, the watchdog counts down from
/// 0xFFF, and at 0 resets the chip. Section 28.4.1: 0xCCCC starts it.
/// DS12232 rev 5 table 69: PR = 0 (/4) and RL = 0xFFF give 512 ms at 32 kHz.
/// RM0444 section 5.4.24: IWDGRSTF shows the reset.
#[test]
fn the_independent_watchdog_resets_the_chip() {
    let mut mcu = sleeping();
    mcu.write(0x4000_3000, Size::Word, 0xCCCC).unwrap();
    assert_eq!(mcu.advance_to(Time::from_ms(500)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & IWDGRSTF, 0);
    assert_eq!(mcu.advance_to(Time::from_ms(520)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & IWDGRSTF, IWDGRSTF);
}

/// RM0444 rev 6 section 29.3.4: with T = 0x40 the window watchdog resets
/// the chip after one step of 4096 PCLK cycles, 256 µs at 16 MHz. Section
/// 29.5.1: WDGA starts it. Section 5.4.15: APBENR1's bit 11 clocks it.
/// Section 5.4.24: WWDGRSTF shows the reset.
#[test]
fn the_window_watchdog_resets_the_chip() {
    let mut mcu = sleeping();
    mcu.write(0x4002_103C, Size::Word, 1 << 11).unwrap();
    mcu.write(0x4000_2C00, Size::Word, 0xC0).unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(250)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & WWDGRSTF, 0);
    assert_eq!(mcu.advance_to(Time::from_us(300)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & WWDGRSTF, WWDGRSTF);
}

/// RCC_APBENR1 and RCC_APBENR2, RM0444 rev 6 sections 5.4.15 and 5.4.16.
const APBENR1: u32 = 0x4002_103C;
const APBENR2: u32 = 0x4002_1040;

/// RM0444 rev 6 section 24.3.8: in PWM mode 1, OC1M = 0110 (section
/// 24.4.6), the channel is high while the counter is below CCR1, in a period
/// of ARR + 1 counts. Section 5.4.16: APBENR2's bit 15 clocks TIM14. DS12232
/// rev 5 table 13: PA4's AF4 is TIM14_CH1.
#[test]
fn tim14_drives_pwm_on_its_pin() {
    use microsim_core::sim::net::Level;
    const TIM14: u32 = 0x4000_2000;
    let mut mcu = sleeping();
    let pa4 = mcu.pad("PA4").unwrap();
    mcu.write(IOPENR, Size::Word, 1).unwrap();
    mcu.write(APBENR2, Size::Word, 1 << 15).unwrap();
    mcu.write(0x5000_0020, Size::Word, 4 << 16).unwrap();
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_FEFF).unwrap();
    mcu.write(TIM14 + 0x18, Size::Word, 0b110 << 4).unwrap();
    mcu.write(TIM14 + 0x20, Size::Half, 1).unwrap();
    mcu.write(TIM14 + 0x2C, Size::Half, 15).unwrap();
    mcu.write(TIM14 + 0x34, Size::Half, 4).unwrap();
    mcu.write(TIM14, Size::Half, 1).unwrap();
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_us(3)), Ok(Stop::Deadline));
    let edges: Vec<_> =
        mcu.nets().history(pa4).iter().filter(|&&(t, _)| t > start).copied().collect();
    let rises: Vec<_> = edges.iter().filter(|&&(_, level)| level == Level::High).collect();
    let falls: Vec<_> = edges.iter().filter(|&&(_, level)| level == Level::Low).collect();
    // 16 counts of 62.5 ns at 16 MHz: high for 4 of them.
    assert_eq!(rises[1].0 - rises[0].0, Time::from_us(1));
    let fall = falls.iter().find(|&&&(t, _)| t > rises[0].0).unwrap();
    assert_eq!(fall.0 - rises[0].0, Time::from_ns(250));
}

/// RM0444 rev 6 section 35.5.6: SCK idles at the level that CPOL gives, and
/// with CPHA = 0 its first edge captures each bit, MSB first (LSBFIRST = 0,
/// section 35.9.1), one bit a period of SCK, PCLK / 2 with BR = 000 (section
/// 35.9.1). Section 5.4.16: APBENR2's bit 12 clocks SPI1. DS12232 rev 5 table
/// 13: PA5's AF0 is SPI1_SCK, PA6's SPI1_MISO and PA7's SPI1_MOSI.
#[test]
fn spi1_sends_a_byte_on_its_pins() {
    use microsim_core::sim::net::Level;
    const SPI1: u32 = 0x4001_3000;
    let mut mcu = sleeping();
    let (sck, mosi) = (mcu.pad("PA5").unwrap(), mcu.pad("PA7").unwrap());
    mcu.write(IOPENR, Size::Word, 1).unwrap();
    mcu.write(APBENR2, Size::Word, 1 << 12).unwrap();
    // PA5 to PA7 in alternate-function mode, AF0, and MISO pulled down.
    mcu.write(0x5000_000C, Size::Word, 0x2400_0000 | 0b10 << 12).unwrap();
    mcu.write(0x5000_0000, Size::Word, 0xEBFF_ABFF).unwrap();
    // CPOL, master, SSM and SSI, then SPE.
    let cr1 = 1 << 9 | 1 << 8 | 1 << 2 | 1 << 1;
    mcu.write(SPI1, Size::Half, cr1).unwrap();
    mcu.write(SPI1, Size::Half, cr1 | 1 << 6).unwrap();
    assert_eq!(mcu.nets().level(sck), Level::High);
    mcu.write(SPI1 + 0x0C, Size::Byte, 0xA5).unwrap();
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_us(2)), Ok(Stop::Deadline));
    let mut bits = 0u8;
    // CPHA = 0: the data is valid on the first, falling, edge of each bit.
    let history = mcu.nets().history(sck).to_vec();
    let falls = history.iter().filter(|&&(t, level)| t > start && level == Level::Low);
    for &(t, _) in falls {
        let level = mcu.nets().level_at(mosi, t);
        bits = bits << 1 | u8::from(level == Level::High);
    }
    assert_eq!(bits, 0xA5);
    assert_eq!(mcu.nets().level(sck), Level::High);
}

/// RM0444 rev 6 section 32.4.9: a controller sends the START and the
/// address, and with no target to answer, sets NACKF (section 32.9.7) and
/// sends a STOP. Section 5.4.15: APBENR1's bit 21 clocks I2C1. DS12232 rev
/// 5 table 14: PB8's AF6 is I2C1_SCL and PB9's I2C1_SDA. Table 173 gives
/// TIMINGR for 100 kHz from 16 MHz.
#[test]
fn i2c1_sees_a_nack_when_no_target_answers() {
    const I2C1: u32 = 0x4000_5400;
    let mut mcu = sleeping();
    mcu.write(IOPENR, Size::Word, 1 << 1).unwrap();
    mcu.write(APBENR1, Size::Word, 1 << 21).unwrap();
    // PB8 and PB9 open-drain, pulled up, in alternate-function mode, AF6.
    mcu.write(0x5000_0424, Size::Word, 0x66).unwrap();
    mcu.write(0x5000_0404, Size::Word, 0b11 << 8).unwrap();
    mcu.write(0x5000_040C, Size::Word, 0b0101 << 16).unwrap();
    mcu.write(0x5000_0400, Size::Word, 0xFFFA_FFFF).unwrap();
    mcu.write(I2C1 + 0x10, Size::Word, 0x3042_0F13).unwrap();
    mcu.write(I2C1, Size::Word, 1).unwrap();
    // AUTOEND, START, and the address 0x50 to write.
    mcu.write(I2C1 + 0x04, Size::Word, 1 << 25 | 1 << 13 | 0x50 << 1).unwrap();
    assert_eq!(mcu.advance_to(mcu.now() + Time::from_us(200)), Ok(Stop::Deadline));
    let isr = mcu.read(I2C1 + 0x18, Size::Word).unwrap();
    // NACKF and STOPF.
    assert_eq!(isr & (1 << 4 | 1 << 5), 1 << 4 | 1 << 5);
}

/// DBG, RM0444 rev 6 section 40.10, clocked by APBENR1's bit 27 (section
/// 5.4.15).
const DBG: u32 = 0x4001_5800;

/// DBG_IDCODE gives the G071's DEV_ID, 0x460, revision X's REV_ID, 0x2003,
/// and 0b0110 in its reserved bits 15:12.
///
/// RM0444 rev 6 section 40.10.1 and table 265, and ES0418 rev 6 table 2.
/// Not settled: RM0444 table 265 lists revisions up to Y, REV_ID 0x2001, and
/// not X, which ES0418 table 2 gives as the latest.
#[test]
fn idcode_gives_the_device_and_its_revision() {
    let idcode = |config: Config| {
        let mut mcu = sleeping_as(config.params(Param::Typical));
        mcu.write(APBENR1, Size::Word, 1 << 27).unwrap();
        mcu.read(DBG, Size::Word).unwrap()
    };
    let config = || Config::new(device());
    assert_eq!(idcode(config()), 0x2003_6460, "revision X unless a test chooses another");
    assert_eq!(idcode(config().revision("X").unwrap()), 0x2003_6460);
    assert_eq!(idcode(config().revision("B").unwrap()), 0x2000_6460);
    assert_eq!(idcode(config().revision("Y").unwrap()), 0x2001_6460);
}

#[cfg(feature = "stm32c0")]
#[test]
fn a_revision_that_the_description_does_not_list_is_refused() {
    let refused = |device, name| Config::new(device).revision(name).unwrap_err();
    assert_eq!(refused(device(), "Q").to_string(), "the STM32G071 has no revision Q, only B, Y, X");
    assert_eq!(
        refused(crate::stm32c031::device(), "Z").to_string(),
        "the description of the STM32C031 lists no silicon revisions"
    );
}

/// DBG_APB_FZ1 has the freeze bits of TIM6, TIM7, I2C2, LPTIM1 and LPTIM2,
/// besides the C0's, and DBG_APB_FZ2 those of TIM1, TIM14, TIM15, TIM16 and
/// TIM17. TIM4's, bit 2, is reserved: the G071 has no TIM4.
///
/// RM0444 rev 6 sections 40.10.3 and 40.10.4, and table 1 for TIM4.
#[test]
fn dbg_has_the_freeze_bits_of_the_g071s_peripherals() {
    let mut mcu = sleeping();
    mcu.write(APBENR1, Size::Word, 1 << 27).unwrap();
    let fz1 = 1 << 31 | 1 << 30 | 1 << 22 | 1 << 21 | 0b111 << 10 | 0b11 << 4 | 0b11;
    mcu.write(DBG + 0x08, Size::Word, fz1).unwrap();
    assert_eq!(mcu.read(DBG + 0x08, Size::Word), Ok(fz1));
    let fz2 = 0b1111 << 15 | 1 << 11;
    mcu.write(DBG + 0x0C, Size::Word, fz2).unwrap();
    assert_eq!(mcu.read(DBG + 0x0C, Size::Word), Ok(fz2));
    let fault = mcu.write(DBG + 0x08, Size::Word, 1 << 2).unwrap_err();
    assert!(format!("{fault:?}").contains("a reserved bit of DBG_APB_FZ1"), "{fault:?}");
}

/// FLASH_ACR, RM0444 rev 6 section 3.7.1.
const FLASH_ACR: u32 = 0x4002_2000;

/// FLASH_ACR LATENCY takes 0, 1 and 2 wait states, and the other values are
/// reserved.
///
/// RM0444 rev 6 section 3.7.1: "010: Two wait states", "Others: Reserved".
#[test]
fn flash_latency_takes_up_to_two_wait_states() {
    let mut mcu = sleeping();
    assert_eq!(mcu.read(FLASH_ACR, Size::Word), Ok(0x0004_0600));
    mcu.write(FLASH_ACR, Size::Word, 0x0004_0602).unwrap();
    assert_eq!(mcu.read(FLASH_ACR, Size::Word), Ok(0x0004_0602));
    let fault = mcu.write(FLASH_ACR, Size::Word, 0x0004_0603).unwrap_err();
    assert!(format!("{fault:?}").contains("a reserved FLASH_ACR LATENCY value"), "{fault:?}");
}

/// RCC_CR, RCC_CFGR and RCC_PLLCFGR, RM0444 rev 6 sections 5.4.1, 5.4.3 and
/// 5.4.4.
const RCC_CR: u32 = 0x4002_1000;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_PLLCFGR: u32 = 0x4002_100C;

/// A switch to PLLRCLK asked for before the PLL locks happens once it
/// does, and from then on the chip runs at 64 MHz: HSI16 × 8 / 2.
///
/// RM0444 rev 6 section 5.2.7: "If a clock source which is not yet ready is
/// selected, the switch occurs when the clock source becomes ready."
/// Section 5.4.4 for M, N and R, table 13 for the two wait states that
/// 64 MHz needs, and DS12232 rev 5 table 43 for tLOCK, 15 µs typical and 40 µs
/// at most.
#[test]
fn the_system_clock_switches_to_the_pll_once_it_locks() {
    for (lock, param) in [(15, Param::Typical), (40, Param::Maximum)] {
        switches_after(lock, Config::new(device()).param("tLOCK", param).unwrap());
    }
}

/// `config`'s chip switches to its PLL `lock` microseconds after PLLON.
#[track_caller]
fn switches_after(lock: u64, config: Config) {
    let mut mcu = sleeping_as(config.params(Param::Typical));
    mcu.write(FLASH_ACR, Size::Word, 0x0004_0602).unwrap();
    mcu.write(RCC_PLLCFGR, Size::Word, 0b10 | 8 << 8 | 1 << 29 | 1 << 28).unwrap();
    let start = mcu.now();
    mcu.write(RCC_CR, Size::Word, 0x0100_0500).unwrap();
    mcu.write(RCC_CFGR, Size::Word, 0b010).unwrap();
    assert_eq!(mcu.read(RCC_CFGR, Size::Word), Ok(0b000_010), "SWS is still HSISYS");
    assert_eq!(mcu.advance_to(start + Time::from_us(lock - 1)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CFGR, Size::Word), Ok(0b000_010));
    assert_eq!(mcu.advance_to(start + Time::from_us(lock + 1)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CFGR, Size::Word), Ok(0b010_010));
    assert_eq!(mcu.read(RCC_CR, Size::Word).unwrap() >> 24 & 0b11, 0b11, "PLLON, PLLRDY");
    let now = mcu.now();
    let cycle = mcu.chip.clock().edge_at_or_after(now);
    let period = mcu.time_of_cycle(cycle + 64) - mcu.time_of_cycle(cycle);
    assert_eq!(period, Time::from_us(1));
}

/// A G071 with an 8 MHz HSE crystal that starts in 1 ms, sleeping in a WFI
/// loop.
fn with_hse() -> Standalone {
    let mut mcu = sleeping_as(Config::new(device()));
    crystal_place(&mut mcu, ["PF0", "PF1"], 8_000_000, Time::from_ms(1));
    mcu
}

/// The HSE crystal goes on OSC_IN and OSC_OUT, PF0 and PF1, on the parts
/// that have both. The 25-pin, 28-pin and 32-pin parts have OSC_IN alone,
/// which can take an external clock but no crystal.
///
/// DS12232 rev 5 table 12: PF0-OSC_IN and PF1-OSC_OUT on the 48-pin and
/// 64-pin packages, and no PF1 on the smaller ones.
#[test]
fn the_hse_crystal_goes_on_osc_in_and_osc_out() {
    assert_eq!(device().hse_pins, Some(["PF0".into(), "PF1".into()]));
    for name in ["STM32G071CBU", "STM32G071RBI"] {
        assert_eq!(part(name).unwrap().hse_pins, Some(["PF0".into(), "PF1".into()]), "{name}");
    }
    for name in ["STM32G071EBY", "STM32G071GBU", "STM32G071KBTN"] {
        let part: &'static Description = Box::leak(Box::new(part(name).unwrap()));
        assert_eq!(part.hse_pins, None, "{name}");
        let mut mcu = Standalone::new(Config::new(part).skip_start_up()).unwrap();
        let fault = mcu.write(RCC_CR, Size::Word, 0x0001_0500).unwrap_err().to_string();
        assert!(fault.contains("without an HSE crystal (RCC_CR HSEON)"), "{name}: {fault}");
    }
}

/// A switch to the HSE asked for before it is ready happens once it is,
/// and from then on the chip runs at 8 MHz. The PLL from the HSE then
/// gives 64 MHz: 8 MHz × 16 / 2.
///
/// RM0444 rev 6 section 5.2.7: "If a clock source which is not yet ready is
/// selected, the switch occurs when the clock source becomes ready."
/// Section 5.4.4: PLLSRC 11 selects the HSE. Table 13 for the two wait
/// states that 64 MHz needs, and DS12232 rev 5 table 43 for tLOCK, 40 µs at
/// most.
#[test]
fn the_system_clock_switches_to_the_hse_once_it_is_ready() {
    let mut mcu = with_hse();
    let start = mcu.now();
    mcu.write(RCC_CR, Size::Word, 0x0001_0500).unwrap();
    mcu.write(RCC_CFGR, Size::Word, 0b001).unwrap();
    assert_eq!(mcu.advance_to(start + Time::from_us(999)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CFGR, Size::Word), Ok(0b000_001), "SWS is still HSISYS");
    assert_eq!(mcu.advance_to(start + Time::from_us(1_001)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CFGR, Size::Word), Ok(0b001_001));
    assert_eq!(mcu.read(RCC_CR, Size::Word).unwrap() >> 16 & 0b11, 0b11, "HSEON, HSERDY");
    let cycle = mcu.chip.clock().edge_at_or_after(mcu.now());
    let period = mcu.time_of_cycle(cycle + 8) - mcu.time_of_cycle(cycle);
    assert_eq!(period, Time::from_us(1));
    mcu.write(FLASH_ACR, Size::Word, 0x0004_0602).unwrap();
    mcu.write(RCC_PLLCFGR, Size::Word, 0b11 | 16 << 8 | 1 << 29 | 1 << 28).unwrap();
    let start = mcu.now();
    mcu.write(RCC_CR, Size::Word, 0x0101_0500).unwrap();
    mcu.write(RCC_CFGR, Size::Word, 0b010).unwrap();
    assert_eq!(mcu.advance_to(start + Time::from_us(41)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CFGR, Size::Word), Ok(0b010_010));
    let cycle = mcu.chip.clock().edge_at_or_after(mcu.now());
    let period = mcu.time_of_cycle(cycle + 64) - mcu.time_of_cycle(cycle);
    assert_eq!(period, Time::from_us(1));
}

/// With the LSI as the system clock the chip runs at 32 kHz, the LSI's
/// typical frequency.
///
/// RM0444 rev 6 section 5.4.3: SW = 011 selects the LSI. Section 5.4.24:
/// RCC_CSR's LSION starts it.
#[test]
fn the_chip_runs_from_the_lsi() {
    let mut mcu = sleeping();
    mcu.write(RCC_CSR, Size::Word, 1).unwrap();
    mcu.write(RCC_CFGR, Size::Word, 0b011).unwrap();
    let start = mcu.now();
    assert_eq!(mcu.advance_to(start + Time::from_us(100)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CFGR, Size::Word), Ok(0b011_011));
    let cycle = mcu.chip.clock().edge_at_or_after(mcu.now());
    let period = mcu.time_of_cycle(cycle + 32) - mcu.time_of_cycle(cycle);
    assert_eq!(period, Time::from_ms(1));
}

/// RCC_CIER, RCC_CIFR and RCC_CICR, RM0444 rev 6 sections 5.4.6 to 5.4.8.
const RCC_CIER: u32 = 0x4002_1018;
const RCC_CICR: u32 = 0x4002_1020;

/// RCC requests its interrupt, at position 4, as the LSI becomes ready
/// while LSIRDYIE is set, though nothing reads RCC then.
///
/// RM0444 rev 6 table 61 position 4, and section 5.4.7. DS12232 rev 5 table
/// 42: tSU(LSI) is 80 µs typical.
#[test]
fn rcc_requests_its_interrupt_as_a_clock_becomes_ready() {
    let mut mcu = sleeping();
    mcu.write(RCC_CIER, Size::Word, 1).unwrap();
    mcu.write(RCC_CSR, Size::Word, 1).unwrap();
    let start = mcu.now();
    let requests = |mcu: &Standalone| mcu.chip.io.interrupts(mcu.cycles()).low() >> 4 & 1 != 0;
    assert_eq!(mcu.advance_to(start + Time::from_us(79)), Ok(Stop::Deadline));
    assert!(!requests(&mcu));
    assert_eq!(mcu.advance_to(start + Time::from_us(81)), Ok(Stop::Deadline));
    assert!(requests(&mcu));
    mcu.write(RCC_CICR, Size::Word, 1).unwrap();
    assert!(!requests(&mcu));
}

/// Each interrupt that shares its line with another starts at the line's bit of
/// its first source in SYSCFG_ITLINEx, and every other interrupt at bit 0.
///
/// RM0444 rev 6 sections 8.1.5, 8.1.6, 8.1.11, 8.1.14, 8.1.15, 8.1.20, 8.1.21
/// and 8.1.32.
#[test]
fn shared_interrupts_start_at_the_bit_of_their_first_source() {
    let shared = [
        ("RTC", "global", 2, 1),
        ("FLASH", "global", 3, 1),
        ("UCPD2", "global", 8, 1),
        ("DMA1", "Channel4_5_6_7", 11, 1),
        ("EXTI", "COMP", 12, 1),
        ("DAC", "global", 17, 1),
        ("LPTIM1", "global", 17, 2),
        ("LPTIM2", "global", 18, 1),
        ("USART4", "global", 29, 1),
        ("LPUART1", "global", 29, 2),
    ];
    let mut found = 0;
    for peripheral in &device().peripherals {
        let interrupts = peripheral.interrupt_names.iter().zip(&peripheral.interrupts);
        for ((name, &line), &source) in interrupts.zip(&peripheral.interrupt_sources) {
            let row = shared.iter().find(|row| (row.0, row.1) == (&*peripheral.name, &**name));
            let expected = row.map_or(0, |row| {
                found += 1;
                assert_eq!(line, row.2, "{} {name}", peripheral.name);
                row.3
            });
            assert_eq!(source, expected, "{} {name}", peripheral.name);
        }
    }
    assert_eq!(found, shared.len());
}
