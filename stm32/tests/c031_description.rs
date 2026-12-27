//! The STM32C031's description against ST's SVD of it, the witness. Every
//! difference is a mistake in one of the two, and is listed here with the
//! section of RM0490 rev 6 or DS13867 rev 4 that decides which.

use std::path::Path;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Reset};
use microsim_stm32::stm32c031::device;
use microsim_stm32::{Direction, Family};

/// The C031's description, as the crate's files give it.
fn description() -> Chip {
    microsim_stm32::c0::stm32c031().unwrap_or_else(|error| panic!("{error}"))
}

/// ST's SVD of the C031. Panics, saying how to fetch it, if the submodule is
/// missing: a test that skips would pass without checking anything.
fn svd() -> microsim_svd::Device {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../resources/stm/stm32c0/svd/STM32C031.svd");
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    microsim_svd::parse(&xml).unwrap()
}

/// The SVD's name for a peripheral, where it differs from RM0490's.
fn svd_name(name: &str) -> &str {
    match name {
        "DMA1" => "DMA",
        "I2C1" => "I2C",
        name => name,
    }
}

fn show(reset: Reset) -> String {
    format!("{:#010X}/{:#010X}", reset.value, reset.defined)
}

/// Every way the description and the SVD differ, one line each.
fn differences(chip: &Chip, svd: &microsim_svd::Device) -> Vec<String> {
    let mut differences = Vec::new();
    for theirs in &svd.peripherals {
        if !chip.peripherals.iter().any(|ours| svd_name(&ours.name) == theirs.name) {
            differences.push(format!("{}: only in the SVD", theirs.name));
        }
    }
    for ours in &chip.peripherals {
        let Some(theirs) = svd.peripherals.iter().find(|p| p.name == svd_name(&ours.name)) else {
            differences.push(format!("{}: not in the SVD", ours.name));
            continue;
        };
        let name = &ours.name;
        if ours.base != Some(theirs.base_address) {
            differences
                .push(format!("{name}: base {:X?}, SVD {:#X}", ours.base, theirs.base_address));
        }
        let size = theirs.address_blocks.iter().map(|b| b.offset + b.size).max();
        if ours.size != size {
            differences.push(format!("{name}: size {:X?}, SVD {size:X?}", ours.size));
        }
        let mut our_interrupts: Vec<_> = ours.interrupts.iter().map(|i| i.number).collect();
        let mut their_interrupts: Vec<_> = theirs.interrupts.iter().map(|i| i.value).collect();
        our_interrupts.sort();
        their_interrupts.sort();
        if our_interrupts != their_interrupts {
            differences
                .push(format!("{name}: interrupts {our_interrupts:?}, SVD {their_interrupts:?}"));
        }
        let their_registers: Vec<_> =
            theirs.registers.iter().filter(|r| r.alternate_register.is_none()).collect();
        for register in &ours.registers {
            let offset = register.address - theirs.base_address;
            let Some(their) = their_registers.iter().find(|r| r.offset == offset) else {
                differences.push(format!("{name}.{}: not in the SVD", register.name));
                continue;
            };
            let their_reset =
                Reset { value: their.reset_value & their.reset_mask, defined: their.reset_mask };
            let our_reset =
                Reset { value: register.reset.value & register.reset.defined, ..register.reset };
            if our_reset != their_reset {
                differences.push(format!(
                    "{name}.{}: reset {}, SVD {}",
                    register.name,
                    show(our_reset),
                    show(their_reset)
                ));
            }
            if register.size != their.size {
                differences.push(format!(
                    "{name}.{}: {} bits, SVD {}",
                    register.name, register.size, their.size
                ));
            }
        }
        for their in &their_registers {
            if !ours.registers.iter().any(|r| r.address - theirs.base_address == their.offset) {
                differences.push(format!("{name}: SVD has {} at {:#X}", their.name, their.offset));
            }
        }
    }
    differences
}

/// Where the description and the SVD differ, and why the description is
/// right.
const DIFFERENCES: &[&str] = &[
    // RM0490 rev 6 section 30.10.1: bits 15:12 "return 0b0110". ES0568 rev 4
    // table 2: REV_ID 0x1001 for revision Z, 0x1000 for revision A.
    "DBG.IDCODE: reset 0x10016453/0xFFFFFFFF, SVD 0x10000453/0xFFFFFFFF",
    // RM0490 rev 6 table 7: 1 KB.
    "DMAMUX: size Some(400), SVD Some(800)",
    // RM0490 rev 6 table 56: PVM is the VDDIO2 monitor, and the C031 has no
    // VDDIO2, DS13867 rev 4 figure 1.
    "EXTI: interrupts [5, 6, 7], SVD [1, 5, 6, 7]",
    // RM0490 rev 6 sections 4.7.7 to 4.7.13: the bits loaded from the option
    // bytes.
    "FLASH.PCROP1ASR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFF00",
    "FLASH.PCROP1AER: reset 0x00000000/0x7FFFFE00, SVD 0x00000000/0x7FFFFF00",
    "FLASH.WRP1AR: reset 0x00000000/0xFF80FF80, SVD 0x00000000/0xFFC0FFC0",
    "FLASH.WRP1BR: reset 0x00000000/0xFF80FF80, SVD 0x00000000/0xFFC0FFC0",
    "FLASH.PCROP1BSR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFF00",
    "FLASH.PCROP1BER: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFF00",
    "FLASH.SECR: reset 0x00000000/0xFFFEFF80, SVD 0x00000000/0xFFFEFF00",
    // RM0490 rev 6 sections 8.5.1, 8.5.3 and 8.5.4: the SVD gives every port
    // the reset values of port A.
    "GPIOB.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOB.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOB.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOC.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOC.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOC.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOD.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOD.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOD.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOF.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOF.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOF.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    // RM0490 rev 6 section 5.4.6 gives the reset value 0, as the SVD does, but
    // its FLASH_RDY set means "Flash memory ready to be accessed".
    "PWR.SR2: reset 0x00000080/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM0490 rev 6 section 5.4.18.
    "PWR.BKP0R: not in the SVD",
    "PWR.BKP1R: not in the SVD",
    "PWR.BKP2R: not in the SVD",
    "PWR.BKP3R: not in the SVD",
    // RM0490 rev 6 section 6.4.1: "Power-on reset value: 0x0000 1540".
    "RCC.CR: reset 0x00001540/0xFFFFFFFF, SVD 0x00000500/0xFFFFFFFF",
    // RM0490 rev 6 sections 6.4.16 to 6.4.18.
    "RCC.IOPSMENR: reset 0x0000002F/0xFFFFFFFF, SVD 0x0000003F/0xFFFFFFFF",
    "RCC.AHBSMENR: reset 0x00001301/0xFFFFFFFF, SVD 0x00051303/0xFFFFFFFF",
    "RCC.APBSMENR1: reset 0x186F7C03/0xFFFFFFFF, SVD 0x18EF7F36/0xFFFFFFFF",
    // RM0490 rev 6 section 18.2: TIM3's counter is 16 bits, and table 87 gives
    // the upper halves of ARR and CCR1 to CCR4 to TIM2 only. Section 18.4.15
    // gives ARR the reset value 0xFFFF_FFFF, TIM2's. What TIM3 reads in the
    // upper half is not settled. The model reads 0, as in other reserved bits.
    "TIM3.ARR: reset 0x0000FFFF/0x0000FFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "TIM3.ARR: 16 bits, SVD 32",
    "TIM3.CCR1: reset 0x00000000/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM3.CCR1: 16 bits, SVD 32",
    "TIM3.CCR2: reset 0x00000000/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM3.CCR2: 16 bits, SVD 32",
    "TIM3.CCR3: reset 0x00000000/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM3.CCR3: 16 bits, SVD 32",
    "TIM3.CCR4: reset 0x00000000/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM3.CCR4: 16 bits, SVD 32",
    // Not settled: RM0490 rev 6 section 26.8.9 gives 0x0X80_00C0 with the FIFO
    // on, and 26.8.10 0x0000_00C0 with it off. The description leaves the bits
    // on which they differ undefined, unchecked.
    "USART1.ISR: reset 0x000000C0/0xF07FFFFF, SVD 0x008000C0/0xF0FFFFFF",
    "USART2.ISR: reset 0x000000C0/0xF07FFFFF, SVD 0x008000C0/0xF0FFFFFF",
];

#[test]
fn the_description_differs_from_the_svd_only_where_the_manual_says_so() {
    assert_eq!(differences(&description(), &svd()), DIFFERENCES);
}

/// What is unchecked, and why: the core for want of a document, the rest left
/// to hardware, or not modelled.
#[test]
fn what_is_unchecked_is_known() {
    let chip = description();
    let unchecked: Vec<_> = chip
        .unchecked()
        .into_iter()
        .filter(|entry| !entry.starts_with("register ") || modelled(&chip, entry))
        .collect();
    assert_eq!(
        unchecked,
        [
            // No document at hand gives the core's revision or VTOR.
            "core",
            // RM0490 rev 6 sections 26.8.9 and 26.8.10 give two reset values.
            "register USART1.ISR",
            // RM0490 rev 6 table 125 gives full USARTs a prescaler, but section
            // 26.8.14 does not say whether basic ones have the register.
            "register USART1.PRESC",
            "register USART2.ISR",
            "register USART2.PRESC",
        ]
    );
}

/// Whether an unchecked register belongs to a peripheral that Microsim
/// models. Others' registers only name the register in a fault.
fn modelled(chip: &Chip, entry: &str) -> bool {
    let (name, _) = entry["register ".len()..].split_once('.').unwrap();
    let peripheral = chip.peripherals.iter().find(|peripheral| peripheral.name == name).unwrap();
    microsim_stm32::model(Family::C0, &peripheral.kind).is_some()
}

/// The pads route only the signals that models use: USART TX, RX, CTS and RTS,
/// TIM1 and TIM3 CH1 to CH4, TIM1 CH1N to CH3N, TIM14 CH1, TIM16 and TIM17 CH1
/// and CH1N, the break inputs of TIM1, TIM16 and TIM17, ETR of TIM1 and TIM3,
/// I2C1 SCL and SDA, SPI1 SCK, MOSI, MISO and NSS, the IRTIM's IR_OUT, and
/// RCC's MCO and MCO2, which DS13867 rev 4 tables 13 to 20 give these pads.
#[test]
#[expect(clippy::too_many_lines, reason = "a table of every expected route")]
fn the_chip_routes_the_signals_that_models_use() {
    let mut routes: Vec<_> = device()
        .routes
        .iter()
        .filter(|route| route.direction != Direction::Unmodelled)
        .map(|route| format!("{} AF{} {} {:?}", route.pin, route.af, route.signal, route.direction))
        .collect();
    routes.sort();
    let mut expected = [
        "PA0 AF4 USART1_TX Out",
        "PA9 AF1 USART1_TX Out",
        "PB6 AF0 USART1_TX Out",
        "PC14 AF0 USART1_TX Out",
        "PA1 AF4 USART1_RX In",
        "PA8 AF14 USART1_RX In",
        "PA10 AF1 USART1_RX In",
        "PB2 AF0 USART1_RX In",
        "PB7 AF0 USART1_RX In",
        "PA2 AF1 USART2_TX Out",
        "PA4 AF1 USART2_TX Out",
        "PA8 AF1 USART2_TX Out",
        "PA14 AF1 USART2_TX Out",
        "PA3 AF1 USART2_RX In",
        "PA5 AF1 USART2_RX In",
        "PA13 AF4 USART2_RX In",
        "PA14 AF9 USART2_RX In",
        "PA15 AF1 USART2_RX In",
        "PA0 AF5 TIM1_CH1 Both",
        "PA5 AF5 TIM1_CH1 Both",
        "PA8 AF2 TIM1_CH1 Both",
        "PA14 AF10 TIM1_CH1 Both",
        "PA15 AF2 TIM1_CH1 Both",
        "PA1 AF5 TIM1_CH2 Both",
        "PA9 AF2 TIM1_CH2 Both",
        "PB3 AF1 TIM1_CH2 Both",
        "PB6 AF11 TIM1_CH2 Both",
        "PA2 AF5 TIM1_CH3 Both",
        "PA10 AF2 TIM1_CH3 Both",
        "PB6 AF1 TIM1_CH3 Both",
        "PA3 AF5 TIM1_CH4 Both",
        "PA11 AF2 TIM1_CH4 Both",
        "PB7 AF1 TIM1_CH4 Both",
        "PF2 AF1 TIM1_CH4 Both",
        "PA3 AF2 TIM1_CH1N Out",
        "PA7 AF2 TIM1_CH1N Out",
        "PB13 AF2 TIM1_CH1N Out",
        "PD2 AF2 TIM1_CH1N Out",
        "PA4 AF2 TIM1_CH2N Out",
        "PA8 AF9 TIM1_CH2N Out",
        "PB0 AF2 TIM1_CH2N Out",
        "PB1 AF5 TIM1_CH2N Out",
        "PB14 AF2 TIM1_CH2N Out",
        "PD3 AF2 TIM1_CH2N Out",
        "PA5 AF2 TIM1_CH3N Out",
        "PA8 AF10 TIM1_CH3N Out",
        "PB1 AF2 TIM1_CH3N Out",
        "PB15 AF2 TIM1_CH3N Out",
        "PA6 AF2 TIM1_BKIN Both",
        "PB12 AF2 TIM1_BKIN Both",
        "PC13 AF2 TIM1_BKIN Both",
        "PA11 AF5 TIM1_BKIN2 Both",
        "PB12 AF1 TIM1_BKIN2 Both",
        "PC14 AF2 TIM1_BKIN2 Both",
        "PA6 AF1 TIM3_CH1 Both",
        "PB4 AF1 TIM3_CH1 Both",
        "PB6 AF12 TIM3_CH1 Both",
        "PB7 AF11 TIM3_CH1 Both",
        "PB8 AF3 TIM3_CH1 Both",
        "PC6 AF1 TIM3_CH1 Both",
        "PA7 AF1 TIM3_CH2 Both",
        "PB3 AF3 TIM3_CH2 Both",
        "PB5 AF1 TIM3_CH2 Both",
        "PB6 AF13 TIM3_CH2 Both",
        "PB9 AF3 TIM3_CH2 Both",
        "PC7 AF1 TIM3_CH2 Both",
        "PC14 AF11 TIM3_CH2 Both",
        "PA8 AF11 TIM3_CH3 Both",
        "PB0 AF1 TIM3_CH3 Both",
        "PB5 AF3 TIM3_CH3 Both",
        "PB6 AF3 TIM3_CH3 Both",
        "PC15 AF3 TIM3_CH3 Both",
        "PA8 AF12 TIM3_CH4 Both",
        "PB1 AF1 TIM3_CH4 Both",
        "PB7 AF3 TIM3_CH4 Both",
        "PA4 AF4 TIM14_CH1 Both",
        "PA7 AF4 TIM14_CH1 Both",
        "PA8 AF13 TIM14_CH1 Both",
        "PB1 AF0 TIM14_CH1 Both",
        "PF0 AF2 TIM14_CH1 Both",
        "PA0 AF2 TIM16_CH1 Both",
        "PA6 AF5 TIM16_CH1 Both",
        "PB7 AF10 TIM16_CH1 Both",
        "PB8 AF2 TIM16_CH1 Both",
        "PD0 AF2 TIM16_CH1 Both",
        "PA1 AF2 TIM17_CH1 Both",
        "PA7 AF5 TIM17_CH1 Both",
        "PB9 AF2 TIM17_CH1 Both",
        "PC14 AF10 TIM17_CH1 Both",
        "PD1 AF2 TIM17_CH1 Both",
        "PA2 AF2 TIM16_CH1N Out",
        "PB6 AF2 TIM16_CH1N Out",
        "PA4 AF5 TIM17_CH1N Out",
        "PB7 AF2 TIM17_CH1N Out",
        "PB5 AF2 TIM16_BKIN Both",
        "PB6 AF14 TIM16_BKIN Both",
        "PA10 AF5 TIM17_BKIN Both",
        "PB4 AF5 TIM17_BKIN Both",
        "PB6 AF15 TIM17_BKIN Both",
        "PA9 AF6 I2C1_SCL Both",
        "PB6 AF6 I2C1_SCL Both",
        "PB7 AF14 I2C1_SCL Both",
        "PB8 AF6 I2C1_SCL Both",
        "PA10 AF6 I2C1_SDA Both",
        "PB7 AF6 I2C1_SDA Both",
        "PB9 AF6 I2C1_SDA Both",
        "PC14 AF14 I2C1_SDA Both",
        "PA1 AF0 SPI1_SCK Both",
        "PA5 AF0 SPI1_SCK Both",
        "PB3 AF0 SPI1_SCK Both",
        "PB6 AF10 SPI1_SCK Both",
        "PA2 AF0 SPI1_MOSI Both",
        "PA7 AF0 SPI1_MOSI Both",
        "PA12 AF0 SPI1_MOSI Both",
        "PB5 AF0 SPI1_MOSI Both",
        "PB6 AF8 SPI1_MOSI Both",
        "PA6 AF0 SPI1_MISO Both",
        "PA11 AF0 SPI1_MISO Both",
        "PB4 AF0 SPI1_MISO Both",
        "PB6 AF9 SPI1_MISO Both",
        "PA4 AF0 SPI1_NSS Both",
        "PA8 AF8 SPI1_NSS Both",
        "PA14 AF8 SPI1_NSS Both",
        "PA15 AF0 SPI1_NSS Both",
        "PB0 AF0 SPI1_NSS Both",
        "PA12 AF2 TIM1_ETR In",
        "PC13 AF1 TIM1_ETR In",
        "PC14 AF1 TIM1_ETR In",
        "PC15 AF2 TIM1_ETR In",
        "PA2 AF3 TIM3_ETR In",
        "PA9 AF3 TIM3_ETR In",
        "PA13 AF3 TIM3_ETR In",
        "PD2 AF1 TIM3_ETR In",
        "PA13 AF1 IR_OUT Out",
        "PB9 AF0 IR_OUT Out",
        "PC14 AF8 IR_OUT Out",
        "PA8 AF0 RCC_MCO Out",
        "PA9 AF0 RCC_MCO Out",
        "PF2 AF0 RCC_MCO Out",
        "PA8 AF15 RCC_MCO2 Out",
        "PA10 AF3 RCC_MCO2 Out",
        "PA14 AF11 RCC_MCO2 Out",
        "PA15 AF3 RCC_MCO2 Out",
        "PB2 AF3 RCC_MCO2 Out",
        "PA0 AF1 USART2_CTS In",
        "PA1 AF1 USART2_RTS_DE_CK Out",
        "PA11 AF1 USART1_CTS In",
        "PA12 AF1 USART1_RTS_DE_CK Out",
        "PA14 AF12 USART1_RTS_DE_CK Out",
        "PA15 AF4 USART1_RTS_DE_CK Out",
        "PB3 AF4 USART1_RTS_DE_CK Out",
        "PB4 AF4 USART1_CTS In",
        "PB6 AF4 USART1_RTS_DE_CK Out",
        "PB6 AF5 USART1_CTS In",
        "PB7 AF9 USART2_CTS In",
        "PB8 AF1 USART2_CTS In",
        "PB9 AF1 USART2_RTS_DE_CK Out",
        "PC14 AF9 USART2_RTS_DE_CK Out",
        "PD3 AF0 USART2_CTS In",
    ];
    expected.sort();
    assert_eq!(routes, expected);
}

/// The pads route the outputs of no peripheral that have no model, as such:
/// OSC32_EN and EVENTOUT, which DS13867 rev 4 tables 13 to 20 give these
/// pads. The debug port's SWDIO and SWCLK are not routed.
#[test]
fn the_chip_routes_the_outputs_without_a_model() {
    let chip = device();
    let routes = |signal: &str| -> Vec<_> {
        let routes = chip.routes.iter().filter(|route| route.signal == signal);
        let routes = routes.inspect(|route| assert_eq!(route.direction, Direction::Unmodelled));
        routes.map(|route| format!("{} AF{}", route.pin, route.af)).collect()
    };
    assert_eq!(routes("OSC32_EN"), ["PC15 AF0"]);
    let mut eventout = routes("EVENTOUT");
    eventout.sort();
    let mut expected = [
        "PA1 AF7",
        "PA3 AF7",
        "PA4 AF7",
        "PA5 AF7",
        "PA8 AF7",
        "PA9 AF7",
        "PA10 AF7",
        "PA13 AF7",
        "PA14 AF7",
        "PA15 AF7",
        "PB1 AF7",
        "PB2 AF7",
        "PB3 AF7",
        "PB4 AF7",
        "PB7 AF7",
        "PB8 AF7",
        "PB9 AF7",
        "PB12 AF7",
        "PB13 AF7",
        "PB14 AF7",
        "PB15 AF7",
        "PC14 AF15",
        "PD0 AF0",
        "PD1 AF0",
    ];
    expected.sort_unstable();
    assert_eq!(eventout, expected);
    assert_eq!(routes("SWDIO"), [] as [String; 0]);
    assert_eq!(routes("SWCLK"), [] as [String; 0]);
}

/// DS13867 rev 4 tables 13 to 20 give 45 pads: PA0 to PA15, PB0 to PB15, PC6,
/// PC7, PC13 to PC15, PD0 to PD3 and PF0 to PF3.
#[test]
fn the_chip_has_the_pads_of_the_alternate_function_tables() {
    let chip = description();
    let mut pads: Vec<_> = (0..16).map(|bit| format!("PA{bit}")).collect();
    pads.extend((0..16).map(|bit| format!("PB{bit}")));
    pads.extend([6, 7, 13, 14, 15].map(|bit| format!("PC{bit}")));
    pads.extend((0..4).map(|bit| format!("PD{bit}")));
    pads.extend((0..4).map(|bit| format!("PF{bit}")));
    let mut names: Vec<_> = chip.pads.iter().map(|pad| pad.name.clone()).collect();
    names.sort_by_key(|name| (name[1..2].to_string(), name[2..].parse::<u32>().unwrap()));
    assert_eq!(names, pads);
}

/// DS13867 rev 4 table 16: PB6's AF8 carries two names, and table 18 gives
/// PC14 EVENTOUT, a signal of no peripheral, at AF15.
#[test]
fn pads_carry_functions_by_alternate_function_number() {
    let chip = description();
    let pb6 = chip.pad("PB6").unwrap();
    let af8: Vec<_> = pb6
        .functions
        .iter()
        .filter(|function| function.af == Some(8))
        .map(|function| format!("{}.{}", function.peripheral.as_deref().unwrap(), function.signal))
        .collect();
    assert_eq!(af8, ["SPI1.MOSI", "SPI1.I2S_SD"]);
    let pc14 = chip.pad("PC14").unwrap();
    let af15: Vec<_> = pc14.functions.iter().filter(|function| function.af == Some(15)).collect();
    assert_eq!(af15.len(), 1);
    assert_eq!(af15[0].peripheral, None);
    assert_eq!(af15[0].signal, "EVENTOUT");
}

/// The pads on a package's pins.
fn pads_of(chip: &Chip, package: &str) -> Vec<String> {
    let package = chip.packages.iter().find(|candidate| candidate.name == package).unwrap();
    package.pins.iter().flat_map(|(_, pads)| pads.clone()).collect()
}

/// DS13867 rev 4 table 12: the 48-pin packages carry every pad, and every
/// pin of the smaller ones carries a pad of the chip's.
#[test]
fn the_48_pin_packages_carry_every_pad() {
    let chip = description();
    let mut pads: Vec<_> = chip.pads.iter().map(|pad| pad.name.clone()).collect();
    pads.sort();
    for package in ["LQFP48", "UFQFPN48"] {
        let mut carried = pads_of(&chip, package);
        carried.sort();
        assert_eq!(carried, pads, "{package}");
    }
    for package in &chip.packages {
        for (pin, carried) in &package.pins {
            assert_eq!(carried.len(), 1, "{} pin {pin}", package.name);
            assert!(pads.contains(&carried[0]), "{} pin {pin}", package.name);
        }
    }
}

/// DS13867 rev 4 table 12: how many pads each package carries, besides two
/// supply pins, or three with VREF+ on the 48-pin packages.
#[test]
fn each_package_carries_its_pins_less_its_supplies() {
    let chip = description();
    let counts: Vec<_> =
        chip.packages.iter().map(|package| (package.name.as_str(), package.pins.len())).collect();
    assert_eq!(
        counts,
        [
            ("LQFP32", 30),
            ("LQFP48", 45),
            ("TSSOP20", 18),
            ("UFQFPN28", 26),
            ("UFQFPN32", 30),
            ("UFQFPN48", 45)
        ]
    );
}

/// DS13867 rev 4 table 12: the TSSOP20 has PB7 on pin 1, PA11 by default on
/// pin 16 and PB6 on pin 20, and the 32-pin packages PB9 on pin 1.
#[test]
fn pins_carry_the_pads_table_12_gives_them() {
    let chip = description();
    let pin = |package: &str, number: u32| {
        let package = chip.packages.iter().find(|candidate| candidate.name == package).unwrap();
        package.pin(&number.to_string()).unwrap().join(",")
    };
    assert_eq!(pin("TSSOP20", 1), "PB7");
    assert_eq!(pin("TSSOP20", 16), "PA11");
    assert_eq!(pin("TSSOP20", 20), "PB6");
    assert_eq!(pin("LQFP32", 1), "PB9");
    assert_eq!(pin("UFQFPN32", 1), "PB9");
}

/// DS13867 rev 4 table 24.
#[test]
fn vdd_is_in_the_range_of_table_24() {
    let chip = description();
    let ranges: Vec<_> = chip
        .supplies
        .iter()
        .filter_map(|supply| {
            let mv = |volts: Option<Voltage>| volts.map(|volts| volts.as_uv() / 1000);
            let range = supply.range?;
            Some((&supply.name[..], mv(range.minimum), mv(range.typical), mv(range.maximum)))
        })
        .collect();
    let given = [("VDD", Some(2000), None, Some(3600))];
    assert_eq!(ranges, given);
}

/// DS13867 rev 4 table 12: VDD/VDDA and VSS/VSSA are on pins 4 and 5 of the
/// 20-pin and 32-pin packages, 3 and 4 of the UFQFPN28, and 6 and 7 of the
/// 48-pin ones, which alone have VREF+, on pin 5. Every pin carries a pad or
/// a supply.
#[test]
fn the_supply_pins_are_those_of_table_12() {
    let chip = description();
    let package = |name: &str| chip.packages.iter().find(|p| p.name == name).unwrap();
    let supplies = |name: &str| -> Vec<(String, String)> {
        let pins = package(name).supplies.iter();
        pins.map(|(pin, names)| (pin.clone(), names.join("/"))).collect()
    };
    let pair = |pin: u32, name: &str| (pin.to_string(), name.to_owned());
    for (name, count, vdd) in
        [("TSSOP20", 20, 4), ("UFQFPN28", 28, 3), ("LQFP32", 32, 4), ("UFQFPN32", 32, 4)]
    {
        let pins = [pair(vdd, "VDD/VDDA"), pair(vdd + 1, "VSS/VSSA")];
        assert_eq!(supplies(name), pins, "{name}");
        assert_eq!(package(name).count, count, "{name}");
    }
    for name in ["LQFP48", "UFQFPN48"] {
        let pins = [pair(5, "VREF+"), pair(6, "VDD/VDDA"), pair(7, "VSS/VSSA")];
        assert_eq!(supplies(name), pins, "{name}");
        assert_eq!(package(name).count, 48, "{name}");
    }
    assert!(chip.packages.iter().all(|package| package.unconnected.is_empty()));
    assert!(chip.supplies.iter().all(|supply| supply.checked));
}
