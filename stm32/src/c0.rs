//! The STM32C0 family.
//!
//! Addresses from the memory map in RM0490. They were written from memory
//! and need checking against the manual or ST's SVD file.

use microsim_arm::Config;

use crate::{Description, Family, Kind, PeripheralDescription};

const fn peripheral(name: &'static str, block: &'static str, base: u32) -> PeripheralDescription {
    PeripheralDescription { name, kind: Kind { family: Family::C0, block }, base, size: 0x400 }
}

const IOPENR: u32 = 0x34;

/// The STM32C031: 32 KiB of flash, 12 KiB of RAM.
pub static STM32C031: Description = Description {
    name: "STM32C031",
    core: Config {
        multiply_cycles: 1,
        irq_count: 32,
        priority_bits: 2,
        vtor: true,
        cpuid: 0x410C_C601,
        // SysTick's reference clock is HCLK / 8.
        systick_divider: Some(8),
        // TODO: what ST puts in SYST_CALIB.
        systick_calib: 0x4000_0000,
        stop_on_hard_fault: false,
    },
    reset_hz: 12_000_000,
    flash: (0x0800_0000, 32 * 1024),
    ram: (0x2000_0000, 12 * 1024),
    peripherals: &[
        peripheral("TIM3", "TIM3", 0x4000_0400),
        peripheral("TIM14", "TIM14", 0x4000_2000),
        peripheral("RTC", "RTC", 0x4000_2800),
        peripheral("WWDG", "WWDG", 0x4000_2C00),
        peripheral("IWDG", "IWDG", 0x4000_3000),
        peripheral("USART2", "USART", 0x4000_4400),
        peripheral("I2C1", "I2C", 0x4000_5400),
        peripheral("PWR", "PWR", 0x4000_7000),
        peripheral("SYSCFG", "SYSCFG", 0x4001_0000),
        peripheral("ADC", "ADC", 0x4001_2400),
        peripheral("TIM1", "TIM1", 0x4001_2C00),
        peripheral("SPI1", "SPI", 0x4001_3000),
        peripheral("USART1", "USART", 0x4001_3800),
        peripheral("TIM16", "TIM16", 0x4001_4400),
        peripheral("TIM17", "TIM17", 0x4001_4800),
        peripheral("DBG", "DBG", 0x4001_5800),
        peripheral("DMA1", "DMA", 0x4002_0000),
        peripheral("DMAMUX", "DMAMUX", 0x4002_0800),
        peripheral("RCC", "RCC", 0x4002_1000),
        peripheral("EXTI", "EXTI", 0x4002_1800),
        peripheral("FLASH", "FLASH", 0x4002_2000),
        peripheral("CRC", "CRC", 0x4002_3000),
        peripheral("GPIOA", "GPIO", 0x5000_0000),
        peripheral("GPIOB", "GPIO", 0x5000_0400),
        peripheral("GPIOC", "GPIO", 0x5000_0800),
        peripheral("GPIOD", "GPIO", 0x5000_0C00),
        peripheral("GPIOF", "GPIO", 0x5000_1400),
    ],
    gates: &[
        (IOPENR, 0, "GPIOA"),
        (IOPENR, 1, "GPIOB"),
        (IOPENR, 2, "GPIOC"),
        (IOPENR, 3, "GPIOD"),
        (IOPENR, 5, "GPIOF"),
    ],
};
