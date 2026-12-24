//! Tests of the peripheral reset registers against the PY32F030 Reference
//! Manual V1.6 ("RM") sections 8.6.9 to 8.6.12, on [`crate::testing`]'s bench.

use microsim_core::sim::net::Level;
use microsim_stm32::dma::{EN, reg as dma_reg};

use super::*;
use crate::testing::{Bench, RCC_AHBENR, RCC_APBENR1, RCC_CFGR};

const RCC: u32 = 0x4002_1000;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR2: u32 = 0x4002_1040;

/// A chip with the clock of every peripheral on that has a reset bit.
fn bench() -> Bench {
    Bench::new(RCC)
        .enable(RCC_IOPENR, 0x23)
        .enable(RCC_AHBENR, 0x1001)
        .enable(RCC_APBENR1, 0x9822_4002)
        .enable(RCC_APBENR2, 0x00F6_D801)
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
        self.set(offset, bits).set(offset, 0)
    }
}

/// Each reset bit of a peripheral with a model, with a register of the
/// peripheral's that is not at its reset value once written so.
const BITS: [(u32, u32, u32, u32); 22] = [
    (IOPRSTR, 0, 0x5000_0014, 1),           // GPIOA_ODR
    (IOPRSTR, 1, 0x5000_0414, 1),           // GPIOB_ODR
    (IOPRSTR, 5, 0x5000_1414, 1),           // GPIOF_ODR
    (AHBRSTR, 0, 0x4002_0010, 0x2000_0000), // DMA_CPAR1
    (AHBRSTR, 12, 0x4002_3004, 0x5A),       // CRC_IDR
    (APBRSTR1, 1, 0x4000_0428, 7),          // TIM3_PSC
    (APBRSTR1, 14, 0x4000_3804, 1 << 6),    // SPI2_CR2: RXNEIE
    (APBRSTR1, 17, 0x4000_4408, 0x45),      // USART2_BRR
    (APBRSTR1, 21, 0x4000_5404, 8),         // I2C_CR2: FREQ
    (APBRSTR1, 27, 0x4001_5808, 1 << 1),    // DBG_APB_FZ1: TIM3
    (APBRSTR1, 28, 0x4000_7004, 0),         // PWR_CR2
    (APBRSTR1, 31, 0x4000_7C0C, 0b10 << 9), // LPTIM_CFGR: PRESC
    (APBRSTR2, 0, 0x4001_001C, 5),          // SYSCFG_CFGR3
    (APBRSTR2, 11, 0x4001_2C28, 7),         // TIM1_PSC
    (APBRSTR2, 12, 0x4001_3004, 1 << 6),    // SPI1_CR2: RXNEIE
    (APBRSTR2, 14, 0x4001_3808, 0x45),      // USART1_BRR
    (APBRSTR2, 15, 0x4000_2028, 7),         // TIM14_PSC
    (APBRSTR2, 17, 0x4001_4428, 7),         // TIM16_PSC
    (APBRSTR2, 18, 0x4001_4828, 7),         // TIM17_PSC
    (APBRSTR2, 21, 0x4001_0204, 7 << 16),   // COMP1_FR
    (APBRSTR2, 22, 0x4001_0214, 7 << 16),   // COMP2_FR
    (APBRSTR2, 23, 0x4000_2404, 7),         // LED_PR
];

/// "1: The module is reset": the bit puts its peripheral's registers at their
/// reset values, and leaves the others alone.
#[test]
fn each_bit_resets_its_peripheral_and_no_other() {
    let adc_smpr = (APBRSTR2, 20, 0x4001_2414, 0b101);
    let all = || BITS.into_iter().chain([adc_smpr]);
    let mut b = bench();
    let reset: Vec<u32> = all().map(|(.., register, _)| b.get(register)).collect();
    for (index, (offset, bit, ..)) in all().enumerate() {
        for (.., register, value) in all() {
            b.put(register, value);
        }
        b.pulse(offset, 1 << bit);
        for (other, (.., register, value)) in all().enumerate() {
            let expected = if other == index { reset[index] } else { value };
            assert_ne!(reset[other], value, "{register:#x} shows a reset");
            assert_eq!(b.get(register), expected, "{register:#x} after {offset:#x} bit {bit}");
        }
    }
}

/// The bits read back, and an access to a peripheral in reset, of which the
/// manual says nothing, is a fault.
#[test]
fn a_peripheral_is_in_reset_while_its_bit_is_set() {
    const TIM3_PSC: u32 = 0x4000_0428;
    let mut b = bench();
    b.set(APBRSTR1, 1 << 1);
    assert_eq!(b.read(APBRSTR1), 1 << 1);
    let text = b.mcu.read(TIM3_PSC, Size::Word).unwrap_err().to_string();
    assert!(text.contains("TIM3") && text.contains("held in reset"), "{text}");
    b.set(APBRSTR1, 1 << 17);
    assert_eq!(b.get(TIM3_PSC), 0);
}

/// Puya's HAL_DeInit sets all 32 bits of each register. The reserved ones read
/// as 0.
#[test]
fn every_bit_can_be_set_at_once() {
    let mut b = bench();
    for (offset, bits) in [
        (APBRSTR1, 0x9822_4002),
        (APBRSTR2, 0x00F6_D801),
        (AHBRSTR, 0x0000_1001),
        (IOPRSTR, 0x0000_0023),
    ] {
        b.set(offset, u32::MAX);
        assert_eq!(b.read(offset), bits, "{offset:#x}");
        b.set(offset, 0);
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
}

/// "Reserved": the HAL's write of every bit is the only one that sets such a
/// bit.
#[test]
fn a_reserved_reset_bit_is_refused() {
    for (offset, bit) in [(IOPRSTR, 2), (AHBRSTR, 8), (APBRSTR1, 11), (APBRSTR2, 19)] {
        let text = bench().refused(offset, 1 << bit);
        assert!(text.contains("reserved bit"), "{text}");
    }
}

/// A register and the value to write.
type Write = (u32, u32);

/// A peripheral that is reset no longer runs, so nothing keeps firmware from
/// stopping its clock or changing the APB prescaler.
#[test]
fn a_reset_stops_a_running_peripheral() {
    // The reset bit, and the writes that start the peripheral.
    let start: [(u32, u32, &[Write]); 8] = [
        (AHBRSTR, 0, &[(0x4002_000C, 1), (0x4002_0010, 0x4001_3804), (0x4002_0008, EN)]),
        (APBRSTR1, 1, &[(0x4000_042C, 999), (0x4000_0400, 1)]), // TIM3
        (APBRSTR1, 17, &[(0x4000_4408, 0x45), (0x4000_440C, 0x2008)]), // USART2
        (
            APBRSTR1,
            21,
            &[(0x4000_5404, 8), (0x4000_541C, 40), (0x4000_5420, 9), (0x4000_5400, 0x101)],
        ),
        (APBRSTR1, 31, &[(0x4000_7C0C, 1 << 9), (0x4000_7C10, 1), (0x4000_7C10, 3)]), // LPTIM
        (APBRSTR2, 11, &[(0x4001_2C2C, 999), (0x4001_2C00, 1)]),                      // TIM1
        (APBRSTR2, 12, &[(0x4001_3000, 0x0344), (0x4001_300C, 0x55)]),                // SPI1
        (APBRSTR2, 20, &[(0x4001_2408, 1 << 31)]), // ADC, calibrating
    ];
    for (offset, bit, writes) in start {
        let mut b = bench();
        for &(register, value) in writes {
            b.put(register, value);
        }
        let enables = offset + 0x10;
        let on = b.read(enables);
        let text = b.refused(enables, on & !(1 << bit));
        let kept = text.contains("a peripheral that is running");
        // One that stands still without its clock is a finding.
        let stands = text.contains("had its clock stopped while at work");
        assert!(kept || stands, "{offset:#x} bit {bit}: {text}");
        b.pulse(offset, 1 << bit);
        b.put(RCC_CFGR, 0b100 << 12); // PPRE: by 2
        b.set(enables, on & !(1 << bit));
        let later = b.mcu.cycles() + 10_000;
        b.at(later);
    }
}

/// RM section 9.3.1: after reset the pins are analog, but for the debug port's.
/// The pin lets go of its net as the port is reset.
#[test]
fn a_port_lets_go_of_its_pins() {
    let mut b = bench();
    let pa4 = b.mcu.pin("PA4").unwrap();
    let moder = b.get(0x5000_0000);
    b.put(0x5000_0014, 1 << 4).put(0x5000_0000, moder & !(0b11 << 8) | 0b01 << 8);
    b.at(b.mcu.cycles() + 10);
    assert_eq!(b.mcu.nets().level(pa4), Level::High);
    b.pulse(IOPRSTR, 1);
    b.at(b.mcu.cycles() + 10);
    assert_eq!(b.mcu.nets().level(pa4), Level::Floating);
    assert_eq!(b.get(0x5000_0000), moder);
}

/// The DMA acknowledges a request by a change of a signal inside the chip. A
/// reset of the DMA is no acknowledge, so a request that a timer has raised
/// stays and is served once a channel is enabled again.
#[test]
fn a_reset_of_the_dma_acknowledges_no_request() {
    const DMA: u32 = 0x4002_0000;
    const TIM3: u32 = 0x4000_0400;
    let source = 0x2000_0100;
    let mut b = bench();
    // One item for TIM3_UP, into TIM3_CCR1, at an update by software.
    let channel = |b: &mut Bench| {
        b.put(DMA + dma_reg::CNDTR, 1)
            .put(DMA + dma_reg::CPAR, TIM3 + 0x34)
            .put(DMA + dma_reg::CMAR, source)
            .put(DMA + dma_reg::CCR, 0b10 << 10 | 0b01 << 8 | 1 << 4 | EN);
    };
    b.put(0x4001_001C, crate::dma::request("TIM3", "UP"));
    b.put(TIM3 + 0x0C, 1 << 8); // TIM3_DIER: UDE
    b.put(source, 0x1234);
    channel(&mut b);
    b.put(TIM3 + 0x14, 1); // TIM3_EGR: UG
    b.at(b.mcu.cycles() + 100);
    assert_eq!((b.get(TIM3 + 0x34), b.get(DMA + dma_reg::CNDTR)), (0x1234, 0));

    // The next request finds no item left, and the DMA is reset.
    b.put(TIM3 + 0x14, 1);
    b.at(b.mcu.cycles() + 100);
    b.pulse(AHBRSTR, 1);
    b.at(b.mcu.cycles() + 100);
    b.put(source, 0x5678);
    channel(&mut b);
    b.at(b.mcu.cycles() + 100);
    assert_eq!((b.get(TIM3 + 0x34), b.get(DMA + dma_reg::CNDTR)), (0x5678, 0));
}

/// A reset of the timer takes back the request it raised.
#[test]
fn a_reset_of_a_timer_takes_its_request_back() {
    const DMA: u32 = 0x4002_0000;
    const TIM3: u32 = 0x4000_0400;
    let mut b = bench();
    b.put(0x4001_001C, crate::dma::request("TIM3", "UP"));
    b.put(TIM3 + 0x0C, 1 << 8).put(TIM3 + 0x14, 1);
    b.pulse(APBRSTR1, 1 << 1);
    b.put(DMA + dma_reg::CNDTR, 1)
        .put(DMA + dma_reg::CPAR, TIM3 + 0x34)
        .put(DMA + dma_reg::CMAR, 0x2000_0100)
        .put(DMA + dma_reg::CCR, 0b10 << 10 | 0b01 << 8 | 1 << 4 | EN);
    b.at(b.mcu.cycles() + 100);
    assert_eq!(b.get(DMA + dma_reg::CNDTR), 1);
}

/// A reset of SYSCFG routes the ADC's request to every DMA channel, which the
/// model refuses for one that is enabled, as a write of SYSCFG_CFGR3 is.
#[test]
fn a_reset_of_syscfg_under_an_enabled_dma_channel_is_refused() {
    let mut b = bench();
    b.put(0x4001_001C, crate::dma::request("TIM3", "UP"));
    b.put(0x4002_000C, 1).put(0x4002_0010, 0x4000_0434).put(0x4002_0008, EN);
    b.set(APBRSTR2, 1);
    let later = b.mcu.now() + Time::from_us(1);
    let text = b.mcu.advance_to(later).unwrap_err().to_string();
    assert!(text.contains("SYSCFG_CFGR3 while it is enabled"), "{text}");
}

/// RM section 6.6.1: DBP is 0 after reset, so RCC_BDCR is closed again.
#[test]
fn a_reset_of_pwr_closes_the_rtcs_registers() {
    let mut b = bench();
    b.put(0x4000_7000, 0x0003_0100); // PWR_CR1: DBP
    b.set(BDCR, BDRST);
    assert_eq!(b.read(BDCR), BDRST);
    b.pulse(APBRSTR1, 1 << 28);
    b.set(BDCR, 0);
    assert_eq!(b.read(BDCR), BDRST);
}

/// A system reset clears the bits and lets the peripherals go.
#[test]
fn a_system_reset_ends_a_peripherals() {
    let mut b = bench();
    b.set(APBRSTR1, 1 << 1);
    b.system_reset();
    let mut b = b.enable(RCC_APBENR1, 1 << 1);
    assert_eq!((b.read(APBRSTR1), b.get(0x4000_0428)), (0, 0));
}
