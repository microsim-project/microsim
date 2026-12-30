//! What the PY32F002B has of its own in the peripherals that it shares with the
//! PY32F030: PY32F002B Reference Manual V1.0.
//!
//! What it lacks of them is a fault (see [`lacking`]). Where it has something
//! else, the peripheral's own module has that: see [`crate::rcc`],
//! [`crate::pwr`], [`crate::exti`], [`crate::syscfg`], [`crate::flash`],
//! [`crate::adc`], [`crate::comp`], [`crate::spi`], [`crate::lptim`] and
//! [`crate::timer`].
//!
//! The option bytes alone say what the chip boots from, as it has no boot pin
//! (section 3.6). The memory shows at address 0 after each reset, until SYSCFG
//! selects another. The SRAM holds what it did before the reset, or as the test
//! loaded it.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_stm32::lacking::{self, Lack};
use microsim_stm32::timer::reg as tim;
use microsim_stm32::{BootMemory, Context, PeripheralDescription, Shared, gpio};

use crate::flash::SWDIO_ON_PC0;
use crate::{Description, adc, dbg, exti, f002a, flash, pwr, spi, syscfg, timer, usart};

/// What ADC_CFGR1 lacks: DMAEN and DMACFG. Section 13.10.4.
pub(crate) const ADC_LACKS: &[(u32, Lack)] = &[(adc::reg::CFGR1, Lack::Bits(0b11))];

/// Add the ADC.
pub fn adc_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    adc::f002b_add(description, chip, cx);
    lacking::add(description, ADC_LACKS, cx);
}

/// Add DBG. Section 22.9.3: DBG_APB_FZ1 has only the bit of the LPTIM. Section
/// 22.9.4: DBG_APB_FZ2 has those of TIM1 and TIM14.
// TODO: check on hardware whether DBG_APB_FZ1 has bits for the IWDG, 12, and
// the I2C, 21, which Puya's header has.
pub fn dbg_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    dbg::add(description, chip, cx);
    let lacks = &[(0x08, Lack::Bits(1 << 1 | 0b111 << 10)), (0x0C, Lack::Bits(0b11 << 17))];
    lacking::add(description, lacks, cx);
}

/// Add EXTI. Section 11.3.6: EXTI_EXTICR2 is the last of its kind, as there are
/// eight lines on pins.
pub fn exti_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    exti::f002b_add(description, cx);
    let lacks = &[(exti::reg::EXTICR3, Lack::Register), (exti::reg::EXTICR4, Lack::Register)];
    lacking::add(description, lacks, cx);
}

/// Add the flash memory interface, and what boots the chip by its options.
pub fn flash_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    flash::f002b_add(description, chip, cx);
    boot_add(chip, cx);
}

/// Add what boots the chip by its options.
pub(crate) fn boot_add(chip: &Description, cx: &mut Context) {
    let boot = Boot { flash: chip.flash.0, ram: chip.ram.0 };
    cx.builder.unmapped("BOOT", Async::new(boot, behaviour));
}

/// What boots the chip: where the main flash and the SRAM are.
#[derive(Clone)]
struct Boot {
    flash: u32,
    ram: u32,
}

/// It has no registers, so the chip never maps an address to it.
impl MemoryMapped for Boot {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the boot logic has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the boot logic has no registers")
    }
}

impl Registers for Boot {}

/// Table 3-3: have address 0 show the memory that the chip boots from, before
/// the core reads its vector.
async fn behaviour(cx: Cx<Boot>) {
    let Boot { flash, ram } = cx.regs(|boot| boot.clone());
    cx.running().await;
    let memory = cx.access(|_, bus| {
        let shared = bus.shared_mut::<Shared>();
        let memory = shared.loaded.boot;
        (shared.booted_from, shared.at_zero) = (memory, memory);
        let addr = match memory {
            BootMemory::Flash => flash,
            BootMemory::FlashFrom(addr) => addr,
            BootMemory::Sram => ram,
        };
        bus.memory(MemoryRequest::Show { at: 0, addr });
        memory
    });
    // A chip that skips its start-up has its reset vector from the main flash,
    // from when it is built.
    if memory != BootMemory::Flash && cx.last_reset().is_none() {
        cx.clocks(1).await;
        cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
    }
}

/// Add the I2C. Section 19.5.2: I2C_CR2 has no DMAEN and LAST, as on the
/// PY32F002A.
pub fn i2c_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    f002a::i2c_add(description, chip, cx);
}

/// Add PWR. Section 6.6.2 has no PWR_CR2 and PWR_SR.
pub fn pwr_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    pwr::f002b_add(description, chip, cx);
    lacking::add(description, PWR_LACKS, cx);
}

/// What PWR lacks without a voltage detector.
pub(crate) const PWR_LACKS: &[(u32, Lack)] =
    &[(pwr::reg::CR2, Lack::Register), (pwr::reg::SR, Lack::Register)];

/// Add the SPI. Section 21.4.2: SPI_CR2 has only SLVFM, TXEIE, RXNEIE, ERRIE
/// and SSOE.
///
/// The section has DS too, at bit 11, but the register map of section 21.4.5
/// reserves it, and Puya's header has only DFF, in SPI_CR1.
pub fn spi_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    const BITS: u32 = spi::SLVFM | spi::TXEIE | spi::RXNEIE | spi::ERRIE | spi::SSOE;
    spi::f002b_add(description, cx);
    lacking::add(description, &[(spi::reg::CR2, Lack::Bits(0xFFFF & !BITS))], cx);
}

/// Add SYSCFG. Section 10.1.2: SYSCFG_CFGR2 has no PVD_LOCK, and the
/// comparators only as TIM1's break inputs.
pub fn syscfg_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    syscfg::f002b_add(description, chip, cx);
    lacking::add(description, SYSCFG_LACKS, cx);
}

/// What SYSCFG lacks without a voltage detector, TIM16 and TIM17.
pub(crate) const SYSCFG_LACKS: &[(u32, Lack)] =
    &[(syscfg::reg::CFGR2, Lack::Bits(1 << 2 | 0xF << 5))];

/// Add TIM1. Sections 15.4.2 and 15.4.4: TIM1_CR2 has no CCDS, and TIM1_DIER no
/// DMA requests. Section 15.4 has no TIM1_DCR and TIM1_DMAR.
pub fn tim1_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    microsim_stm32::timer::add(&timer::TIM1_F002B, description, cx);
    lacking::add(description, f002a::TIM1_LACKS, cx);
}

/// Add TIM14. Section 16.4.5: TIM14_CCMR1 has no OC1FE.
pub fn tim14_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    microsim_stm32::timer::add(&timer::TIM14_F002B, description, cx);
    lacking::add(description, TIM14_LACKS, cx);
}

/// What TIM14 lacks: OC1FE.
pub(crate) const TIM14_LACKS: &[(u32, Lack)] = &[(tim::CCMR1, Lack::Bits(1 << 2))];

/// Add USART1. Section 20.5.4: USART_CR1 has no SBK. Section 20.5.6: USART_CR3
/// has no DMAR and DMAT.
pub fn usart_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    usart::add(description, chip, cx);
    let lacks =
        &[(usart::reg::CR1, Lack::Bits(usart::SBK)), (usart::reg::CR3, Lack::Bits(0b11 << 6))];
    lacking::add(description, lacks, cx);
}

/// The registers that reset to something else with SWDIO on PC0, by port:
/// sections 9.4.1, 9.4.3 and 9.4.4. The description has the values with SWDIO
/// on PB6.
///
/// The manual gives these for a "Flash option byte configured with SWD", which
/// can only mean PC0: with them, it is PC0 that has the pull-up of SWDIO.
const WITH_SWDIO_ON_PC0: [(char, &str, u32); 6] = [
    ('B', "MODER", 0xFFFF),
    ('B', "OSPEEDR", 0),
    ('B', "PUPDR", 0),
    ('C', "MODER", 0xE),
    ('C', "OSPEEDR", 0b11),
    ('C', "PUPDR", 0b01),
];

/// Add a port, with what it lacks of one with sixteen pins.
///
/// Ports A and B have eight pins, and port C two (PY32F002B
/// Datasheet V1.8 table 3-2). Section 9.4 describes the registers for sixteen.
/// The bits of the pins that are not there are a fault to set, and so are those
/// of alternate functions above 7 (section 9.4.9).
pub fn gpio_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    const EIGHT: [(u32, Lack); 9] = lacks_of_port(8, 7);
    const TWO: [(u32, Lack); 9] = lacks_of_port(2, 7);
    let letter = description.name.chars().last().expect("a port's name ends in its letter");
    let mut port = description.clone();
    let &[options, ..] = cx.options.as_slice() else { panic!("the chip has user options") };
    if options & SWDIO_ON_PC0 == SWDIO_ON_PC0 {
        for (_, name, value) in WITH_SWDIO_ON_PC0.into_iter().filter(|&(of, ..)| of == letter) {
            let register = port.registers.iter_mut().find(|register| register.name == name);
            register.expect("a port has the register").reset.value = value;
        }
    }
    gpio::add(&port, chip, cx);
    lacking::add(description, if letter == 'C' { &TWO } else { &EIGHT }, cx);
}

/// What a port of `pins` pins, with the alternate functions up to `last`, lacks
/// of one with sixteen.
pub(crate) const fn lacks_of_port(pins: u32, last: u64) -> [(u32, Lack); 9] {
    let one = (1 << pins) - 1;
    let two = (1 << (2 * pins)) - 1;
    let functions = (last * 0x1111_1111_1111_1111) & ((1 << (4 * pins)) - 1);
    [
        (0x00, Lack::Bits(!two)),                      // MODER
        (0x04, Lack::Bits(!one)),                      // OTYPER
        (0x08, Lack::Bits(!two)),                      // OSPEEDR
        (0x0C, Lack::Bits(!two)),                      // PUPDR
        (0x14, Lack::Bits(!one)),                      // ODR
        (0x18, Lack::Bits(!(one << 16 | one))),        // BSRR
        (0x20, Lack::Bits(!functions as u32)),         // AFRL
        (0x24, Lack::Bits(!(functions >> 32) as u32)), // AFRH
        (0x28, Lack::Bits(!one)),                      // BRR
    ]
}
