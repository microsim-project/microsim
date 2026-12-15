//! The RP2040, from its description files in `chips/rp2040`.
//!
//! The files cite their source, the RP2040 datasheet. Most of them are a
//! draft from Raspberry Pi's SVD that nobody has compared with the
//! datasheet yet: [`Chip::unchecked`] lists what is.

use microsim_chipdesc::{Chip, Error};

/// The family file.
const FAMILY: &str = include_str!("../chips/rp2040/family.toml");

/// Every kind of peripheral on the chip, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/rp2040/adc.toml")),
    ("busctrl", include_str!("../chips/rp2040/busctrl.toml")),
    ("clocks", include_str!("../chips/rp2040/clocks.toml")),
    ("dma", include_str!("../chips/rp2040/dma.toml")),
    ("i2c", include_str!("../chips/rp2040/i2c.toml")),
    ("io_bank0", include_str!("../chips/rp2040/io_bank0.toml")),
    ("io_qspi", include_str!("../chips/rp2040/io_qspi.toml")),
    ("pads_bank0", include_str!("../chips/rp2040/pads_bank0.toml")),
    ("pads_qspi", include_str!("../chips/rp2040/pads_qspi.toml")),
    ("pio", include_str!("../chips/rp2040/pio.toml")),
    ("pll", include_str!("../chips/rp2040/pll.toml")),
    ("psm", include_str!("../chips/rp2040/psm.toml")),
    ("pwm", include_str!("../chips/rp2040/pwm.toml")),
    ("resets", include_str!("../chips/rp2040/resets.toml")),
    ("rosc", include_str!("../chips/rp2040/rosc.toml")),
    ("rtc", include_str!("../chips/rp2040/rtc.toml")),
    ("sio", include_str!("../chips/rp2040/sio.toml")),
    ("spi", include_str!("../chips/rp2040/spi.toml")),
    ("syscfg", include_str!("../chips/rp2040/syscfg.toml")),
    ("sysinfo", include_str!("../chips/rp2040/sysinfo.toml")),
    ("tbman", include_str!("../chips/rp2040/tbman.toml")),
    ("timer", include_str!("../chips/rp2040/timer.toml")),
    ("uart", include_str!("../chips/rp2040/uart.toml")),
    ("usbctrl_regs", include_str!("../chips/rp2040/usbctrl_regs.toml")),
    ("vreg_and_chip_reset", include_str!("../chips/rp2040/vreg_and_chip_reset.toml")),
    ("watchdog", include_str!("../chips/rp2040/watchdog.toml")),
    ("xip_ctrl", include_str!("../chips/rp2040/xip_ctrl.toml")),
    ("xip_ssi", include_str!("../chips/rp2040/xip_ssi.toml")),
    ("xosc", include_str!("../chips/rp2040/xosc.toml")),
];

const CHIP: &str = include_str!("../chips/rp2040/rp2040.toml");

/// The RP2040, as its description files give it.
pub fn rp2040() -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, KINDS, CHIP)
}

#[cfg(test)]
mod tests {
    use microsim_chipdesc::Core;

    use super::*;

    /// The interrupts of a peripheral, by number.
    fn interrupts(chip: &Chip, name: &str) -> Vec<u32> {
        let peripheral = chip.peripheral(name).unwrap();
        peripheral.interrupts.iter().map(|interrupt| interrupt.number).collect()
    }

    /// RP2040-datasheet build 4c5ccacb2c2f sections 2.6.1 and 2.6.2: "A 16
    /// kB read-only memory (ROM) is at address 0x00000000" and "264 kB of
    /// on-chip SRAM", "mapped to system addresses starting at 0x20000000".
    #[test]
    fn the_rom_is_16_kb_at_zero_and_the_sram_264_kb_at_0x2000_0000() {
        let chip = rp2040().unwrap();
        let memory = |name: &str| {
            let memory = chip.memories.iter().find(|memory| memory.name == name).unwrap();
            (memory.start, memory.size, memory.checked)
        };
        assert_eq!(memory("rom"), (0, Some(16 * 1024), true));
        assert_eq!(memory("sram"), (0x2000_0000, Some(264 * 1024), true));
    }

    /// RP2040-datasheet build 4c5ccacb2c2f table 105: CPUID has implementer
    /// 0x41, variant 0, architecture 0xC, part number 0xC60 and revision 1.
    /// Section 2.4.1.2: "26 interrupts", "Fast multiplier (MULS 32x32 single
    /// cycle)" and "Vector Table Offset Register (VTOR)".
    #[test]
    fn the_core_is_a_cortex_m0_plus_with_26_interrupts_and_a_fast_multiplier() {
        let Core::Arm(core) = rp2040().unwrap().core else { panic!("not an ARM core") };
        assert_eq!(core.cpuid, 0x41 << 24 | 0xC << 16 | 0xC60 << 4 | 1);
        assert_eq!(core.interrupts, 26);
        assert_eq!(core.multiply_cycles, 1);
        assert!(core.vtor);
    }

    /// RP2040-datasheet build 4c5ccacb2c2f section 2.2.2 lists the base
    /// address of each peripheral.
    #[test]
    fn the_peripherals_are_at_the_bases_of_the_address_map() {
        let chip = rp2040().unwrap();
        let bases = [
            ("XIP_CTRL", 0x1400_0000),
            ("XIP_SSI", 0x1800_0000),
            ("SYSINFO", 0x4000_0000),
            ("SYSCFG", 0x4000_4000),
            ("CLOCKS", 0x4000_8000),
            ("RESETS", 0x4000_c000),
            ("PSM", 0x4001_0000),
            ("IO_BANK0", 0x4001_4000),
            ("IO_QSPI", 0x4001_8000),
            ("PADS_BANK0", 0x4001_c000),
            ("PADS_QSPI", 0x4002_0000),
            ("XOSC", 0x4002_4000),
            ("PLL_SYS", 0x4002_8000),
            ("PLL_USB", 0x4002_c000),
            ("BUSCTRL", 0x4003_0000),
            ("UART0", 0x4003_4000),
            ("UART1", 0x4003_8000),
            ("SPI0", 0x4003_c000),
            ("SPI1", 0x4004_0000),
            ("I2C0", 0x4004_4000),
            ("I2C1", 0x4004_8000),
            ("ADC", 0x4004_c000),
            ("PWM", 0x4005_0000),
            ("TIMER", 0x4005_4000),
            ("WATCHDOG", 0x4005_8000),
            ("RTC", 0x4005_c000),
            ("ROSC", 0x4006_0000),
            ("VREG_AND_CHIP_RESET", 0x4006_4000),
            ("TBMAN", 0x4006_c000),
            ("DMA", 0x5000_0000),
            ("USBCTRL_REGS", 0x5011_0000),
            ("PIO0", 0x5020_0000),
            ("PIO1", 0x5030_0000),
            ("SIO", 0xd000_0000),
        ];
        for (name, base) in bases {
            assert_eq!(chip.peripheral(name).unwrap().base, Some(base), "{name}");
        }
        assert_eq!(chip.peripherals.len(), bases.len());
    }

    /// RP2040-datasheet build 4c5ccacb2c2f table 81 gives each of the 26
    /// interrupts its source.
    #[test]
    fn each_interrupt_belongs_to_the_peripheral_of_the_interrupt_table() {
        let chip = rp2040().unwrap();
        let sources = [
            ("TIMER", vec![0, 1, 2, 3]),
            ("PWM", vec![4]),
            ("USBCTRL_REGS", vec![5]),
            ("XIP_CTRL", vec![6]),
            ("PIO0", vec![7, 8]),
            ("PIO1", vec![9, 10]),
            ("DMA", vec![11, 12]),
            ("IO_BANK0", vec![13]),
            ("IO_QSPI", vec![14]),
            ("SIO", vec![15, 16]),
            ("CLOCKS", vec![17]),
            ("SPI0", vec![18]),
            ("SPI1", vec![19]),
            ("UART0", vec![20]),
            ("UART1", vec![21]),
            ("ADC", vec![22]),
            ("I2C0", vec![23]),
            ("I2C1", vec![24]),
            ("RTC", vec![25]),
        ];
        for (name, numbers) in &sources {
            assert_eq!(&interrupts(&chip, name), numbers, "{name}");
        }
        let connected: usize =
            chip.peripherals.iter().map(|peripheral| peripheral.interrupts.len()).sum();
        assert_eq!(connected, 26);
    }

    /// The registers are a draft from the SVD. No model may use one until
    /// it is checked against the datasheet.
    #[test]
    fn no_peripheral_is_checked_yet() {
        let chip = rp2040().unwrap();
        assert!(chip.peripherals.iter().all(|peripheral| !peripheral.checked));
    }
}
