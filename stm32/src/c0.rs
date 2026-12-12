//! The STM32C0 family.
//!
//! Addresses from RM0490 table 7, interrupt numbers from RM0490 table 56,
//! clock enable bits from RM0490 section 6.4, alternate functions from
//! the STM32C031 datasheet (DS13867) tables 13 to 20. RM0490 covers the
//! whole series; only what the C031 has is listed.

use microsim_arm::Config;

use crate::Direction::{In, Out};
use crate::{Description, Family, GateDescription, Kind, PeripheralDescription, Route};

const fn peripheral(
    name: &'static str,
    block: &'static str,
    base: u32,
    interrupts: &'static [u32],
) -> PeripheralDescription {
    PeripheralDescription {
        name,
        kind: Kind { family: Family::C0, block },
        base,
        size: 0x400,
        interrupts,
    }
}

const IOPENR: u32 = 0x34;
const AHBENR: u32 = 0x38;
const APBENR1: u32 = 0x3C;
const APBENR2: u32 = 0x40;

const fn gate(register: u32, bit: u8, peripheral: &'static str) -> GateDescription {
    GateDescription { register, bit, peripheral, reset: false }
}

const fn route(
    pin: &'static str,
    af: u8,
    signal: &'static str,
    direction: crate::Direction,
) -> Route {
    Route { pin, af, signal, direction }
}

/// The STM32C031: 32 KiB of flash, 12 KiB of RAM.
pub static STM32C031: Description = Description {
    name: "STM32C031",
    core: Config {
        // DS13867 rev 4 section 3.1: "a single-cycle multiplier".
        multiply_cycles: 1,
        irq_count: 32,
        priority_bits: 2,
        vtor: true,
        cpuid: 0x410C_C601,
        // SysTick's reference clock is HCLK / 8 (RM0490 section 6.2).
        systick_divider: Some(8),
        // RM0490 section 13.2: "The SysTick calibration value is set to
        // 1000", which is TENMS.
        // TODO: whether NOREF or SKEW are set, on hardware.
        systick_calib: 1000,
        stop_on_hard_fault: false,
    },
    reset_hz: 12_000_000,
    flash: (0x0800_0000, 32 * 1024),
    ram: (0x2000_0000, 12 * 1024),
    peripherals: &[
        peripheral("TIM3", "TIM3", 0x4000_0400, &[16]),
        peripheral("TIM14", "TIM14", 0x4000_2000, &[19]),
        peripheral("RTC", "RTC", 0x4000_2800, &[2]),
        peripheral("WWDG", "WWDG", 0x4000_2C00, &[0]),
        peripheral("IWDG", "IWDG", 0x4000_3000, &[]),
        peripheral("USART2", "USART basic", 0x4000_4400, &[28]),
        peripheral("I2C1", "I2C", 0x4000_5400, &[23]),
        peripheral("PWR", "PWR", 0x4000_7000, &[]),
        peripheral("SYSCFG", "SYSCFG", 0x4001_0000, &[]),
        peripheral("ADC", "ADC", 0x4001_2400, &[12]),
        peripheral("TIM1", "TIM1", 0x4001_2C00, &[13, 14]),
        peripheral("SPI1", "SPI", 0x4001_3000, &[25]),
        peripheral("USART1", "USART", 0x4001_3800, &[27]),
        peripheral("TIM16", "TIM16", 0x4001_4400, &[21]),
        peripheral("TIM17", "TIM17", 0x4001_4800, &[22]),
        peripheral("DBG", "DBG", 0x4001_5800, &[]),
        peripheral("DMA1", "DMA", 0x4002_0000, &[9, 10, 11]),
        peripheral("DMAMUX", "DMAMUX", 0x4002_0800, &[]),
        peripheral("RCC", "RCC", 0x4002_1000, &[4]),
        peripheral("EXTI", "EXTI", 0x4002_1800, &[5, 6, 7]),
        peripheral("FLASH", "FLASH", 0x4002_2000, &[3]),
        peripheral("CRC", "CRC", 0x4002_3000, &[]),
        peripheral("GPIOA", "GPIO", 0x5000_0000, &[]),
        peripheral("GPIOB", "GPIO", 0x5000_0400, &[]),
        peripheral("GPIOC", "GPIO", 0x5000_0800, &[]),
        peripheral("GPIOD", "GPIO", 0x5000_0C00, &[]),
        peripheral("GPIOF", "GPIO", 0x5000_1400, &[]),
    ],
    gates: &[
        gate(IOPENR, 0, "GPIOA"),
        gate(IOPENR, 1, "GPIOB"),
        gate(IOPENR, 2, "GPIOC"),
        gate(IOPENR, 3, "GPIOD"),
        gate(IOPENR, 5, "GPIOF"),
        gate(AHBENR, 0, "DMA1"),
        GateDescription { register: AHBENR, bit: 8, peripheral: "FLASH", reset: true },
        gate(AHBENR, 12, "CRC"),
        gate(APBENR1, 1, "TIM3"),
        gate(APBENR1, 10, "RTC"),
        gate(APBENR1, 11, "WWDG"),
        gate(APBENR1, 17, "USART2"),
        gate(APBENR1, 21, "I2C1"),
        gate(APBENR1, 27, "DBG"),
        gate(APBENR1, 28, "PWR"),
        gate(APBENR2, 0, "SYSCFG"),
        gate(APBENR2, 11, "TIM1"),
        gate(APBENR2, 12, "SPI1"),
        gate(APBENR2, 14, "USART1"),
        gate(APBENR2, 15, "TIM14"),
        gate(APBENR2, 17, "TIM16"),
        gate(APBENR2, 18, "TIM17"),
        gate(APBENR2, 20, "ADC"),
    ],
    routes: &[
        route("PA0", 4, "USART1_TX", Out),
        route("PA9", 1, "USART1_TX", Out),
        route("PB6", 0, "USART1_TX", Out),
        route("PC14", 0, "USART1_TX", Out),
        route("PA1", 4, "USART1_RX", In),
        route("PA8", 14, "USART1_RX", In),
        route("PA10", 1, "USART1_RX", In),
        route("PB2", 0, "USART1_RX", In),
        route("PB7", 0, "USART1_RX", In),
        route("PA2", 1, "USART2_TX", Out),
        route("PA4", 1, "USART2_TX", Out),
        route("PA8", 1, "USART2_TX", Out),
        route("PA14", 1, "USART2_TX", Out),
        route("PA3", 1, "USART2_RX", In),
        route("PA5", 1, "USART2_RX", In),
        route("PA13", 4, "USART2_RX", In),
        route("PA14", 9, "USART2_RX", In),
        route("PA15", 1, "USART2_RX", In),
    ],
};
