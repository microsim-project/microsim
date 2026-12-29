//! What the PY32F002A lacks of the PY32F030's peripherals: PY32F002A Reference
//! Manual V1.4.
//!
//! It has no DMA, and its peripherals have none of the bits for one. TIM16 is a
//! basic timer. There is no voltage detector either. What is missing is a fault
//! (see [`lacking`]). What RCC lacks is in [`crate::rcc`].

use microsim_stm32::lacking::{self, Lack};
use microsim_stm32::timer::reg as tim;
use microsim_stm32::{Context, ModelledRegister, PeripheralDescription};

use crate::{Description, adc, dbg, exti, i2c, pwr, spi, syscfg, timer, usart};

/// Add the ADC. Section 13.10.4: ADC_CFGR1 has no DMAEN and DMACFG.
pub fn adc_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    adc::add(description, chip, cx);
    lacking::add(description, &[(0x0C, Lack::Bits(0b11))], cx);
}

/// Add DBG. Sections 22.9.3 and 22.9.4: DBG_APB_FZ1 has only the bits of the
/// LPTIM and the IWDG, and DBG_APB_FZ2 those of TIM1 and TIM16.
pub fn dbg_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    dbg::add(description, chip, cx);
    lacking::add(
        description,
        &[(0x08, Lack::Bits(1 << 1 | 0b11 << 10)), (0x0C, Lack::Bits(1 << 15 | 1 << 18))],
        cx,
    );
}

/// Add EXTI. Section 11.2.6: line 16, the voltage detector's, is reserved.
///
/// Sections 11.3.1 to 11.3.9 still have its bits.
pub fn exti_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    const LINE: u32 = 1 << 16;
    exti::add(description, chip, cx);
    let registers = &[
        (0x00, Lack::Bits(LINE)),
        (0x04, Lack::Bits(LINE)),
        (0x08, Lack::Bits(LINE)),
        (0x80, Lack::Bits(LINE)),
        (0x84, Lack::Bits(LINE)),
    ];
    lacking::add(description, registers, cx);
}

/// Add the I2C. Section 19.5.2: I2C_CR2 has no DMAEN and LAST.
pub fn i2c_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    i2c::add(description, chip, cx);
    lacking::add(description, &[(0x04, Lack::Bits(0b11 << 11))], cx);
}

/// The registers of PWR. Section 6.6.2 has no PWR_CR2 and PWR_SR.
pub const PWR_REGISTERS: &[ModelledRegister] = pwr::REGISTERS.split_at(1).0;

/// Add PWR.
///
/// Section 6.6.1 gives bit 8 of PWR_CR1 as DBP in its figure and as reserved in
/// its table, and section 8.5.17 needs it to write RCC_BDCR. The model has it.
pub fn pwr_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    pwr::add(description, chip, cx);
    lacking::add(description, &[(0x04, Lack::Register), (0x14, Lack::Register)], cx);
}

/// Add the SPI. Section 21.4.2: SPI_CR2 has no RXDMAEN, TXDMAEN, LDMA_RX and
/// LDMA_TX.
pub fn spi_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    spi::add(description, chip, cx);
    lacking::add(description, &[(0x04, Lack::Bits(0b11 << 13 | 0b11))], cx);
}

/// The registers of SYSCFG. Section 10.1.3 has no SYSCFG_CFGR3.
pub const SYSCFG_REGISTERS: &[ModelledRegister] = syscfg::REGISTERS.split_at(2).0;

/// Add SYSCFG. Section 10.1.2: SYSCFG_CFGR2 has no PVD_LOCK, and no comparators
/// as TIM17's break inputs.
pub fn syscfg_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    syscfg::add(description, chip, cx);
    lacking::add(
        description,
        &[(0x18, Lack::Bits(1 << 2 | 0b11 << 7)), (0x1C, Lack::Register)],
        cx,
    );
}

/// The registers of TIM1. Section 14.4 has no TIM1_DCR and TIM1_DMAR.
pub const TIM1_REGISTERS: &[ModelledRegister] = timer::TIM1_REGISTERS.split_at(18).0;

/// Add TIM1. Sections 14.4.2 and 14.4.4: TIM1_CR2 has no CCDS, and TIM1_DIER no
/// DMA requests.
pub fn tim1_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    microsim_stm32::timer::add(&timer::TIM1_F002A, description, cx);
    lacking::add(description, TIM1_LACKS, cx);
}

/// What TIM1 lacks without a DMA.
pub(crate) const TIM1_LACKS: &[(u32, Lack)] = &[
    (tim::CR2, Lack::Bits(1 << 3)),
    (tim::DIER, Lack::Bits(0x7F << 8)),
    (tim::DCR, Lack::Register),
    (tim::DMAR, Lack::Register),
];

/// The registers of TIM16, with the reset values of section 16.3.
pub const TIM16_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: tim::CR1, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: tim::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: tim::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: tim::EGR, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: tim::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: tim::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: tim::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: tim::RCR, reset: Some(0) },
];

/// Add TIM16. Sections 16.3.2 to 16.3.4: TIM16_DIER has only UIE, TIM16_SR only
/// UIF and TIM16_EGR only UG.
// TODO: whether the die sets TIM16_SR's CC1IF.
pub fn tim16_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    microsim_stm32::timer::add(&timer::TIM16_F002A, description, cx);
    let lacks = &[
        (tim::CR2, Lack::Register),
        (tim::DIER, Lack::Bits(0xFFFE)),
        (tim::SR, Lack::Flags(0xFFFE)),
        (tim::EGR, Lack::Bits(0xFFFE)),
        (tim::CCMR1, Lack::Register),
        (tim::CCER, Lack::Register),
        (tim::CCR1, Lack::Register),
        (tim::BDTR, Lack::Register),
        (tim::DCR, Lack::Register),
        (tim::DMAR, Lack::Register),
    ];
    lacking::add(description, lacks, cx);
}

/// Add USART1. Section 20.5.6: USART_CR3 has no DMAR and DMAT.
pub fn usart_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    usart::add(description, chip, cx);
    lacking::add(description, &[(0x14, Lack::Bits(0b11 << 6))], cx);
}
