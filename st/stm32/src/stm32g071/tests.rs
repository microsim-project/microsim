use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;

/// DS12232 rev 5 table 2: 64 Kbytes of flash on the x8 parts and 128 on the
/// xB. RM0444 rev 6 table 7: 36 Kbytes of SRAM with the parity check off.
#[test]
fn a_part_has_the_flash_of_its_size() {
    let x8 = part("STM32G071G8U").unwrap();
    assert_eq!((x8.flash, x8.ram), ((0x0800_0000, 0x1_0000), (0x2000_0000, 0x9000)));
    assert_eq!(device().flash, (0x0800_0000, 0x2_0000));
}

/// DS12232 rev 5 section 4: the 28-pin and 32-pin packages come in a GP and
/// an N variant, and table 2 gives every combination of size and package.
/// The WLCSP25 and UFBGA64 parts are left out, as their pins are named by
/// ball.
#[test]
fn every_part_with_numbered_pins_is_described() {
    let parts = [
        "G8U", "GBU", "G8UN", "GBUN", "K8T", "KBT", "K8TN", "KBTN", "K8U", "KBU", "K8UN", "KBUN",
        "C8T", "CBT", "C8U", "CBU", "R8T", "RBT",
    ];
    for name in parts.map(|part| format!("STM32G071{part}")) {
        assert!(part(&name).is_ok(), "{name}");
    }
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
    let mut mcu = Standalone::new(Config::new(device()).start_up(StartUp::Skip)).unwrap();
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

/// RM0444 rev 6 section 4.4.1: PWR_CR1 is at offset 0.
#[test]
fn a_peripheral_without_a_model_names_the_register() {
    assert_eq!(load_from(0x4000_7000), no_model("PWR", "CR1", 0));
}

/// RM0444 rev 6 table 6: SYSCFG, VREFBUF and COMP share a block, SYSCFG's
/// ITLINE registers from 0x4001_0080 and COMP from 0x4001_0200. Section
/// 8.1.35: ITLINE0 at offset 0x80. Sections 17.3.1 and 18.6.1: VREFBUF_CSR
/// and COMP1_CSR at offset 0.
#[test]
fn peripherals_that_share_a_block_each_name_their_registers() {
    assert_eq!(load_from(0x4001_0080), no_model("SYSCFG", "ITLINE0", 0x80));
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

/// RM0444 rev 6 table 7: 36 Kbytes of SRAM with the parity check off, as
/// shipped, and 32 Kbytes with it on. The smaller RAM is not modelled, so
/// RAM_PARITY_CHECK at 0, parity on (section 3.7.8), is refused.
#[test]
fn the_ram_parity_check_is_refused() {
    let error = Standalone::new(Config::new(device()).option("RAM_PARITY_CHECK", 0)).err();
    let why =
        "option RAM_PARITY_CHECK is 0b0, not 0b1 as shipped, and what it does is not modelled";
    let refused = microsim_core::chip::BuildError::Config { chip: PART.into(), why: why.into() };
    assert_eq!(error, Some(refused));
}

/// DS12232 rev 5 table 2: 26 GPIOs on the 28-pin parts, 30 on the 32-pin,
/// 44 on the 48-pin and 60 on the 64-pin. Table 12: a pin carries at most
/// one GPIO, but for the pins that carry two pads' functions.
#[test]
fn a_package_has_the_gpio_pins_of_its_pin_count() {
    let chip = crate::g0::stm32g071().unwrap();
    let gpios = |name: &str| {
        let package = chip.packages.iter().find(|package| package.name == name).unwrap();
        package.pins.len()
    };
    for (package, count) in [
        ("UFQFPN28", 26),
        ("UFQFPN28N", 26),
        ("LQFP32", 30),
        ("LQFP32N", 30),
        ("UFQFPN32", 30),
        ("UFQFPN32N", 30),
        ("LQFP48", 44),
        ("UFQFPN48", 44),
        ("LQFP64", 60),
    ] {
        assert_eq!(gpios(package), count, "{package}");
    }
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

/// DS12232 rev 5 table 12: on the 28-pin and 32-pin packages, one pin
/// carries PC14's functions and PF0's OSC_IN, and another PA4's and PC13's
/// TAMP_IN1, RTC_TS, RTC_OUT1 and WKUP2. Each pin has both pads.
#[test]
fn the_small_packages_bond_two_pads_to_a_pin() {
    for name in ["STM32G071GBU", "STM32G071GBUN", "STM32G071KBT", "STM32G071KBUN"] {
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
    for name in ["STM32G071GBU", "STM32G071KBTN", "STM32G071CBU", "STM32G071RBT"] {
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
    let mut mcu = Standalone::new(Config::new(device()).start_up(StartUp::Skip)).unwrap();
    let pa5 = mcu.pin("PA5").unwrap();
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
    let mut mcu = Standalone::new(Config::new(ufqfpn28).start_up(StartUp::Skip)).unwrap();
    let pin = mcu.pin("PA4").unwrap();
    assert_eq!(mcu.pin("PC13"), Ok(pin));
    mcu.write(IOPENR, Size::Word, 1 << 2).unwrap();
    mcu.write(0x5000_0814, Size::Word, 1 << 13).unwrap();
    mcu.write(0x5000_0800, Size::Word, 0xF7FF_FFFF).unwrap();
    assert_eq!(mcu.nets().level(pin), Level::High);
}

/// RCC_CSR, RM0444 rev 6 section 5.4.24, and its IWDGRSTF and WWDGRSTF.
const RCC_CSR: u32 = 0x4002_1060;
const IWDGRSTF: u32 = 1 << 29;
const WWDGRSTF: u32 = 1 << 30;

/// A G071 that sleeps in a WFI loop.
fn sleeping() -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).start_up(StartUp::Skip)).unwrap();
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
    assert_eq!(mcu.run_to(Time::from_us(1)), Ok(Stop::Deadline));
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
    assert_eq!(mcu.run_to(Time::from_ms(500)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & IWDGRSTF, 0);
    assert_eq!(mcu.run_to(Time::from_ms(520)), Ok(Stop::Deadline));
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
    assert_eq!(mcu.run_to(Time::from_us(250)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & WWDGRSTF, 0);
    assert_eq!(mcu.run_to(Time::from_us(300)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & WWDGRSTF, WWDGRSTF);
}
