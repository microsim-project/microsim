//! What the PY32F002B-C has of its own in the peripherals that it shares with
//! the PY32F002B: PY32F002B-C Reference Manual V1.0.
//!
//! It is the wafer version C of that chip, with manuals of its own. A kind of
//! peripheral that does not differ is the PY32F002B's (see [`crate::f002b`]).
//! Where one has something else, the peripheral's own module has that.
//!
//! The PY32L020 has these peripherals too, but for the four whose functions
//! start with `l020` here and for its RCC: PY32L020 Reference Manual V1.3.

use microsim_stm32::lacking::{self, Lack};
use microsim_stm32::{Context, PeripheralDescription};

use crate::f002a::TIM1_LACKS;
use crate::f002b::{ADC_LACKS, PWR_LACKS, SYSCFG_LACKS, TIM14_LACKS, boot_add};
use crate::{Description, adc, dbg, flash, pwr, spi, syscfg, timer};

/// Add the ADC. Section 13.4.4: ADC_CFGR1 has no DMAEN and DMACFG either.
pub fn adc_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    adc::f002b_c_add(description, chip, cx);
    lacking::add(description, ADC_LACKS, cx);
}

/// Add the PY32L020's ADC, without the same bits of ADC_CFGR1.
pub fn l020_adc_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    adc::l020_add(description, chip, cx);
    lacking::add(description, ADC_LACKS, cx);
}

/// Add DBG, whose DBG_IDCODE is known.
pub fn dbg_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    dbg::f002b_c_add(description, cx);
}

/// Add the flash memory interface, and what boots the chip by its options.
pub fn flash_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    flash::f002b_c_add(description, chip, cx);
    boot_add(chip, cx);
}

/// Add the PY32L020's flash memory interface, the same way.
pub fn l020_flash_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    flash::l020_add(description, chip, cx);
    boot_add(chip, cx);
}

/// Add PWR. Section 6.6 has no PWR_CR2 and PWR_SR either.
pub fn pwr_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    pwr::f002b_c_add(description, chip, cx);
    lacking::add(description, PWR_LACKS, cx);
}

/// Add the PY32L020's PWR, without the same registers.
pub fn l020_pwr_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    pwr::l020_add(description, chip, cx);
    lacking::add(description, PWR_LACKS, cx);
}

/// Add the SPI. Section 21.4.2: SPI_CR2 has only TXEIE, RXNEIE, ERRIE,
/// CLRTXFIFO and SSOE.
///
/// Section 21.3.7 has "the DS bit" of SPI_CR2 select the size of a frame, but
/// sections 21.3.6.2, 21.4.1 and 21.4.2 have DFF in SPI_CR1 alone.
pub fn spi_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    const BITS: u32 = spi::TXEIE | spi::RXNEIE | spi::ERRIE | spi::CLRTXFIFO | spi::SSOE;
    spi::f002b_c_add(description, cx);
    lacking::add(description, &[(spi::reg::CR2, Lack::Bits(0xFFFF & !BITS))], cx);
}

/// Add SYSCFG. Section 10.1.2: SYSCFG_CFGR2 lacks the same bits as the
/// PY32F002B's.
pub fn syscfg_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    syscfg::f002b_c_add(description, chip, cx);
    lacking::add(description, SYSCFG_LACKS, cx);
}

/// Add TIM1. Sections 15.4.2 and 15.4.4: TIM1_CR2 and TIM1_DIER have nothing
/// for a DMA either.
pub fn tim1_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    microsim_stm32::timer::add(&timer::TIM1_F002B_C, description, cx);
    lacking::add(description, TIM1_LACKS, cx);
}

/// Add TIM14. Section 16.4.5: TIM14_CCMR1 has no OC1FE either.
pub fn tim14_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    microsim_stm32::timer::add(&timer::TIM14_F002B_C, description, cx);
    lacking::add(description, TIM14_LACKS, cx);
}
