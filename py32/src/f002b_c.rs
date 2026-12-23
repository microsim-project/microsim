//! What the PY32F002B-C has of its own in the peripherals that it shares with
//! the PY32F002B: PY32F002B-C Reference Manual V1.0.
//!
//! It is the wafer version C of that chip, with manuals of its own. A kind of
//! peripheral that does not differ is the PY32F002B's (see [`crate::f002b`]).
//! Where one has something else, the peripheral's own module has that.

use microsim_stm32::lacking::{self, Lack};
use microsim_stm32::{Context, PeripheralDescription};

use crate::f002a::TIM1_LACKS;
use crate::f002b::{ADC_LACKS, PWR_LACKS, SYSCFG_LACKS, TIM14_LACKS, add_boot};
use crate::{Description, adc, dbg, flash, pwr, spi, syscfg, timer};

/// Add the ADC. Section 13.4.4: ADC_CFGR1 has no DMAEN and DMACFG either.
pub fn add_adc(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    adc::add_f002b_c(description, chip, cx);
    lacking::add(description, ADC_LACKS, cx);
}

/// Add DBG, whose DBG_IDCODE is known.
pub fn add_dbg(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    dbg::add_f002b_c(description, cx);
}

/// Add the flash memory interface, and what boots the chip by its options.
pub fn add_flash(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    flash::add_f002b_c(description, chip, cx);
    add_boot(chip, cx);
}

/// Add PWR. Section 6.6 has no PWR_CR2 and PWR_SR either.
pub fn add_pwr(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    pwr::add_f002b_c(description, cx);
    lacking::add(description, PWR_LACKS, cx);
}

/// Add the SPI. Section 21.4.2: SPI_CR2 has only TXEIE, RXNEIE, ERRIE,
/// CLRTXFIFO and SSOE.
///
/// Section 21.3.7 has "the DS bit" of SPI_CR2 select the size of a frame, but
/// sections 21.3.6.2, 21.4.1 and 21.4.2 have DFF in SPI_CR1 alone.
pub fn add_spi(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    const BITS: u32 = spi::TXEIE | spi::RXNEIE | spi::ERRIE | spi::CLRTXFIFO | spi::SSOE;
    spi::add_f002b_c(description, cx);
    lacking::add(description, &[(spi::reg::CR2, Lack::Bits(0xFFFF & !BITS))], cx);
}

/// Add SYSCFG. Section 10.1.2: SYSCFG_CFGR2 lacks the same bits as the
/// PY32F002B's.
pub fn add_syscfg(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    syscfg::add_f002b_c(description, chip, cx);
    lacking::add(description, SYSCFG_LACKS, cx);
}

/// Add TIM1. Sections 15.4.2 and 15.4.4: TIM1_CR2 and TIM1_DIER have nothing
/// for a DMA either.
pub fn add_tim1(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    microsim_stm32::timer::add(&timer::TIM1_F002B_C, description, cx);
    lacking::add(description, TIM1_LACKS, cx);
}

/// Add TIM14. Section 16.4.5: TIM14_CCMR1 has no OC1FE either.
pub fn add_tim14(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    microsim_stm32::timer::add(&timer::TIM14_F002B_C, description, cx);
    lacking::add(description, TIM14_LACKS, cx);
}
