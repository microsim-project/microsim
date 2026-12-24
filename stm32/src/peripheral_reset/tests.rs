//! Tests of the peripheral reset registers, on a whole STM32C031 or STM32G071
//! whose core sleeps while the test reads and writes registers, as a debugger
//! would.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::{Config, stm32c031, stm32g071};

const RCC: u32 = 0x4002_1000;

struct Bench {
    mcu: Standalone,
}

/// `device`, sleeping in a WFI loop, with the clock of every peripheral on.
fn bench(device: &'static Description) -> Bench {
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    let mut mcu = Standalone::new(Config::new(device).skip_start_up()).unwrap();
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    for gate in &device.gates {
        let enables = b.get(RCC + gate.register);
        b.put(RCC + gate.register, enables | 1 << gate.bit);
    }
    b
}

impl Bench {
    #[track_caller]
    fn put(&mut self, address: u32, value: u32) -> &mut Self {
        self.mcu.write(address, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    fn get(&mut self, address: u32) -> u32 {
        self.mcu.read(address, Size::Word).unwrap()
    }

    /// Set `bits` of the reset register at `offset`, and clear them.
    #[track_caller]
    fn pulse(&mut self, offset: u32, bits: u32) -> &mut Self {
        self.put(RCC + offset, bits).put(RCC + offset, 0)
    }

    #[track_caller]
    fn run(&mut self, time: Time) -> &mut Self {
        let end = self.mcu.now() + time;
        self.mcu.advance_to(end).unwrap();
        self
    }
}

/// A reset bit, a register of its peripheral's, and a value other than the
/// register's reset value.
type Case = (u32, u32, u32, u32);

/// The peripherals with a model that the C031 and the G071 both have.
const BOTH: [Case; 17] = [
    (IOPRSTR, 0, 0x5000_0014, 1),        // GPIOA_ODR
    (IOPRSTR, 1, 0x5000_0414, 1),        // GPIOB_ODR
    (IOPRSTR, 2, 0x5000_0814, 1 << 13),  // GPIOC_ODR
    (IOPRSTR, 3, 0x5000_0C14, 1),        // GPIOD_ODR
    (IOPRSTR, 5, 0x5000_1414, 1),        // GPIOF_ODR
    (AHBRSTR, 12, 0x4002_3004, 0x5A),    // CRC_IDR
    (APBRSTR1, 1, 0x4000_0428, 7),       // TIM3_PSC
    (APBRSTR1, 17, 0x4000_440C, 0x45),   // USART2_BRR
    (APBRSTR1, 21, 0x4000_5410, 0x10),   // I2C1_TIMINGR
    (APBRSTR1, 27, 0x4001_5808, 1 << 1), // DBG_APB_FZ1: TIM3
    (APBRSTR1, 28, 0x4000_7000, 0x20B),  // PWR_CR1: LPMS
    (APBRSTR2, 11, 0x4001_2C28, 7),      // TIM1_PSC
    (APBRSTR2, 12, 0x4001_3004, 0x0740), // SPI1_CR2: RXNEIE
    (APBRSTR2, 14, 0x4001_380C, 0x45),   // USART1_BRR
    (APBRSTR2, 15, 0x4000_2028, 7),      // TIM14_PSC
    (APBRSTR2, 17, 0x4001_4428, 7),      // TIM16_PSC
    (APBRSTR2, 18, 0x4001_4828, 7),      // TIM17_PSC
];

/// Those that only the C031 has a model of.
const C031: [Case; 3] = [
    (AHBRSTR, 0, 0x4002_0010, 0x2000_0000), // DMA_CPAR1
    (APBRSTR2, 0, 0x4001_0000, 1 << 16),    // SYSCFG_CFGR1: I2C_PB6_FMP
    (AHBRSTR, 0, 0x4002_0800, 5),           // DMAMUX_C0CR
];

/// Those that only the G071 has.
const G071: [Case; 10] = [
    (APBRSTR1, 0, 0x4000_0028, 7),          // TIM2_PSC
    (APBRSTR1, 14, 0x4000_3804, 0x0740),    // SPI2_CR2: RXNEIE
    (APBRSTR1, 18, 0x4000_480C, 0x45),      // USART3_BRR
    (APBRSTR1, 19, 0x4000_4C0C, 0x45),      // USART4_BRR
    (APBRSTR1, 20, 0x4000_800C, 0x400),     // LPUART1_BRR
    (APBRSTR1, 22, 0x4000_5810, 0x10),      // I2C2_TIMINGR
    (APBRSTR1, 30, 0x4000_940C, 0b10 << 9), // LPTIM2_CFGR: PRESC
    (APBRSTR1, 31, 0x4000_7C0C, 0b10 << 9), // LPTIM1_CFGR: PRESC
    (APBRSTR2, 16, 0x4001_4028, 7),         // TIM15_PSC
    (APBRSTR1, 4, 0x4000_1028, 7),          // TIM6_PSC
];

/// Each bit puts the registers of its peripheral at their reset values and
/// leaves the others alone.
#[track_caller]
fn resets_one_at_a_time(device: &'static Description, cases: &[Case]) {
    let mut b = bench(device);
    let reset: Vec<u32> = cases.iter().map(|&(.., register, _)| b.get(register)).collect();
    for &(offset, bit, ..) in cases {
        for &(.., register, value) in cases {
            b.put(register, value);
        }
        b.pulse(offset, 1 << bit);
        for (&(other_offset, other_bit, register, value), &reset) in cases.iter().zip(&reset) {
            assert_ne!(reset, value, "{register:#x} shows a reset");
            let its = (other_offset, other_bit) == (offset, bit);
            let expected = if its { reset } else { value };
            assert_eq!(b.get(register), expected, "{register:#x} after {offset:#x} bit {bit}");
        }
    }
}

/// RM0490 rev 6 sections 6.4.8 to 6.4.11, such as "1: Reset I/O port A" and
/// "1: Reset DMA1 and DMAMUX".
#[test]
fn each_bit_resets_its_peripheral_on_the_c031() {
    let cases: Vec<Case> = BOTH.into_iter().chain(C031).collect();
    resets_one_at_a_time(stm32c031::device(), &cases);
}

/// RM0444 rev 6 sections 5.4.9 to 5.4.12.
#[test]
fn each_bit_resets_its_peripheral_on_the_g071() {
    let cases: Vec<Case> = BOTH.into_iter().chain(G071).collect();
    resets_one_at_a_time(stm32g071::device(), &cases);
}

/// The manuals do not say what an access to a peripheral in reset does.
#[test]
fn a_peripheral_is_in_reset_while_its_bit_is_set() {
    let mut b = bench(stm32c031::device());
    b.put(RCC + APBRSTR1, 1 << 1);
    assert_eq!(b.get(RCC + APBRSTR1), 1 << 1);
    let text = b.mcu.read(0x4000_0428, Size::Word).unwrap_err().to_string();
    assert!(text.contains("TIM3") && text.contains("held in reset"), "{text}");
    b.put(RCC + APBRSTR1, 0);
    assert_eq!(b.get(0x4000_0428), 0);
}

/// RM0490 rev 6 section 6.4.9, FLASHRST: "This bit can only be set when the
/// flash memory is in power down mode."
#[test]
fn flashrst_cannot_be_set_while_the_flash_is_on() {
    let mut b = bench(stm32c031::device());
    b.put(RCC + AHBRSTR, 1 << 8);
    assert_eq!(b.get(RCC + AHBRSTR), 0);
}

/// A write of all 32 bits resets every peripheral, and the reserved bits stay
/// 0. RM0490 rev 6 sections 6.4.8 to 6.4.11 for the bits of the STM32C031.
#[test]
fn every_bit_can_be_set_at_once() {
    let mut b = bench(stm32c031::device());
    for (offset, bits) in [
        (APBRSTR1, 0x1822_0002),
        (APBRSTR2, 0x0016_D801),
        (AHBRSTR, 0x0000_1001),
        (IOPRSTR, 0x0000_002F),
    ] {
        b.put(RCC + offset, u32::MAX);
        assert_eq!(b.get(RCC + offset), bits, "{offset:#x}");
        b.put(RCC + offset, 0);
    }
}

/// RM0490 rev 6 section 6.4.10: RCC_APBRSTR1 has no bit for the WWDG or the
/// RTC, whose clocks RCC_APBENR1 enables with bits 11 and 10.
#[test]
fn a_reserved_reset_bit_is_refused() {
    let mut b = bench(stm32c031::device());
    for (offset, bit) in [(IOPRSTR, 4), (AHBRSTR, 1), (APBRSTR1, 11), (APBRSTR1, 10)] {
        let refused = b.mcu.write(RCC + offset, Size::Word, 1 << bit).unwrap_err().to_string();
        assert!(refused.contains("a reserved bit"), "{refused}");
    }
}

/// RM0490 rev 6 section 9.1.1: PA11_RMP is 0 after reset, so GPIO PA9 is back
/// on its own pin.
#[test]
fn a_reset_of_syscfg_ends_the_remaps() {
    let mut b = bench(stm32c031::device());
    let moder = b.get(0x5000_0000) & !(0b11 << 18) | 0b01 << 18;
    b.put(0x5000_0014, 1 << 9).put(0x5000_0000, moder); // PA9, high
    b.put(0x4001_0000, 1 << 3).run(Time::from_us(1)); // PA11_RMP
    let levels = |b: &Bench| ["PA9", "PA11"].map(|pin| b.mcu.nets().level(b.mcu.pin(pin).unwrap()));
    assert_eq!(levels(&b), [Level::Floating, Level::High]);
    b.pulse(APBRSTR2, 1).run(Time::from_us(1));
    assert_eq!(levels(&b), [Level::High, Level::Floating]);
}

/// RM0444 rev 6 section 4.4.1: VOS is range 1 after reset. The regulator takes
/// its time to get there, and VOSF of PWR_SR2 says so.
#[test]
fn a_reset_of_pwr_takes_the_regulator_back_to_range_1() {
    const PWR_CR1: u32 = 0x4000_7000;
    const PWR_SR2: u32 = 0x4000_7014;
    const VOSF: u32 = 1 << 10;
    const FLASH_ACR: u32 = 0x4002_2000;
    let mut b = bench(stm32g071::device());
    // Range 2 takes up to 16 MHz with a wait state.
    let acr = b.get(FLASH_ACR);
    b.put(FLASH_ACR, acr | 1);
    let cr1 = b.get(PWR_CR1);
    b.put(PWR_CR1, cr1 & !(0b11 << 9) | 0b10 << 9).run(Time::from_us(100));
    b.pulse(APBRSTR1, 1 << 28);
    assert_eq!((b.get(PWR_CR1), b.get(PWR_SR2) & VOSF), (cr1, VOSF));
    b.run(Time::from_us(100));
    assert_eq!(b.get(PWR_SR2) & VOSF, 0);
}
