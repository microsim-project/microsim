//! The DMA: PY32F030 Reference Manual V1.6 chapter 11.
//!
//! Its registers are the STM32C0's, and so is the model (see
//! [`microsim_stm32::dma`], also for what is not modelled). What differs:
//!
//! - There is no DMAMUX. SYSCFG_CFGR3 picks the request that each channel
//!   serves (section 10.1.3, see [`crate::syscfg`]), and any channel can serve
//!   any. After reset that is the ADC's for all of them.
//! - HTIF does not rise for a block of one item (section 11.3.6).
//! - The arbiter goes by priority alone (section 11.3.2), so a memory-to-memory
//!   transfer holds back the channels below it until its end.
//! - A transfer error disables the channel (section 11.3.5), and nothing keeps
//!   firmware from enabling it again with TEIF still set.
//!
//! The PY32F040's (PY32F040 Reference Manual V0.2 chapter 11) has seven
//! channels, whose requests are in SYSCFG_CFGR3 and SYSCFG_CFGR4 (section
//! 10.1.3, see [`crate::syscfg::f040`]), none of them after reset. It
//! arbitrates as the PY32F030's, but a channel stays disabled until firmware
//! clears its TEIF (section 11.3.5), and HTIF rises after half of the items,
//! rounded down (section 11.3.6).
//!
//! The PY32F031's (PY32F031 Reference Manual V0.6 chapter 11) is the
//! PY32F030's, with none of the requests after reset.
//!
//! The PY32F032's (PY32F032 Reference Manual (Chinese) V0.3 chapter 11) has
//! three channels as well, none with a request after reset. They transfer in
//! blocks: DMA_CCCFGRx has the number of blocks in circular mode and the items
//! of a last one, TCIF rises after the last block and BTCIF after each, and EN
//! clears itself then. An address can go down, and can go on from block to
//! block. With TRANST a request is for a whole block, and with BTCSUSP the
//! channel waits after each block until BTCIF is cleared. A memory-to-memory
//! transfer holds back the other channels until its end without M2MARB, and
//! with it goes by priority after each item.
//!
//! The PY32L090's (PY32L090 Reference Manual (Chinese) V0.2 chapter 9) is the
//! PY32F032's with seven channels and as many priorities.
// TODO: check on hardware: whether BTCSUSP waits without BTCIE, as the model
// has it, though section 11.3.5.6 has the channel stop "after entering the
// block transfer complete interrupt", what DMA_CNDTRx reads in the last block
// of NDTL items (the model: its value from before), what DMA_CCCFGRx reads
// after the end (the model: 0), and the reset value of PL.
// TODO: measure on hardware: the cycles of a transfer, for which the manual has
// no numbers and the model takes the STM32's, whether a memory-to-memory
// transfer really holds back other channels, and whether a stopped channel can
// resume without a new DMA_CNDTRx, which the model refuses.

pub use microsim_stm32::dma::{
    BLOCK_REGISTERS as F032_REGISTERS, REGISTERS, SEVEN_BLOCK_CHANNELS as L090_REGISTERS,
    SEVEN_CHANNELS as F040_REGISTERS,
};
use microsim_stm32::dma::{Traits, add_with};
use microsim_stm32::dmamux::request_of;
use microsim_stm32::{Context, Description, PeripheralDescription};

const TRAITS: Traits = Traits {
    blocks: false,
    half: |items| if items == 1 { 0 } else { items.div_ceil(2) },
    alternates: false,
    error_locks: false,
    // The manual does not say. The Rust crate py32-hal stops a channel so, and
    // writes the whole register again before it enables it.
    // TODO: measure on hardware: what the other bits read then.
    rewrites_disabled: true,
    clears_all: false,
    extra_pwr_cycles: |_, _| 0,
};

/// PY32F040 Reference Manual V0.2 sections 11.3.2, 11.3.5 and 11.3.6. Section
/// 11.3.6 has HTIF "generated when (NDT - (NDT/2 (rounded) - 1))" items are
/// left, 6 of 10 and 4 of 5, and TCIF at 1. That is while the last item of each
/// half moves, so HTIF is up after the fifth of ten and the second of five.
const F040_TRAITS: Traits = Traits { half: |items| items / 2, error_locks: true, ..TRAITS };

/// PY32F032 Reference Manual (Chinese) V0.3 section 11.3.
const F032_TRAITS: Traits = Traits { blocks: true, ..TRAITS };

/// PY32L090 Reference Manual (Chinese) V0.2 section 9.3.
const L090_TRAITS: Traits = F032_TRAITS;

/// The requests by their numbers in SYSCFG_CFGR3 (section 10.1.3): the
/// peripheral, and which of its requests. None is reserved.
///
/// Table 11-3 also lists TIM3_CH2, which has no number. Puya's HAL has none
/// either.
const REQUESTS: [Option<(&str, &str)>; 28] = [
    Some(("ADC", "")),
    Some(("SPI1", "TX")),
    Some(("SPI1", "RX")),
    Some(("SPI2", "TX")),
    Some(("SPI2", "RX")),
    Some(("USART1", "TX")),
    Some(("USART1", "RX")),
    Some(("USART2", "TX")),
    Some(("USART2", "RX")),
    Some(("I2C", "TX")),
    Some(("I2C", "RX")),
    Some(("TIM1", "CH1")),
    Some(("TIM1", "CH2")),
    Some(("TIM1", "CH3")),
    Some(("TIM1", "CH4")),
    Some(("TIM1", "COM")),
    Some(("TIM1", "UP")),
    Some(("TIM1", "TRGI")),
    Some(("TIM3", "CH1")),
    Some(("TIM3", "CH3")),
    Some(("TIM3", "CH4")),
    Some(("TIM3", "TRGI")),
    Some(("TIM3", "UP")),
    None,
    Some(("TIM16", "CH1")),
    Some(("TIM16", "UP")),
    Some(("TIM17", "CH1")),
    Some(("TIM17", "UP")),
];

/// The PY32F031's: PY32F031 Reference Manual V0.6 section 10.1.3.
const F031_REQUESTS: [Option<(&str, &str)>; 33] = [
    Some(("ADC", "")),
    Some(("SPI1", "TX")),
    Some(("SPI1", "RX")),
    Some(("SPI2", "TX")),
    Some(("SPI2", "RX")),
    Some(("USART1", "TX")),
    Some(("USART1", "RX")),
    Some(("USART2", "TX")),
    Some(("USART2", "RX")),
    Some(("I2C1", "TX")),
    Some(("I2C1", "RX")),
    Some(("TIM1", "CH1")),
    Some(("TIM1", "CH2")),
    Some(("TIM1", "CH3")),
    Some(("TIM1", "CH4")),
    Some(("TIM1", "COM")),
    Some(("TIM1", "UP")),
    Some(("TIM1", "TRGI")),
    Some(("TIM2", "CH1")),
    Some(("TIM2", "CH3")),
    Some(("TIM2", "CH4")),
    Some(("TIM2", "TRGI")),
    Some(("TIM2", "UP")),
    Some(("TIM2", "CH2")),
    Some(("TIM16", "CH1")),
    Some(("TIM16", "UP")),
    Some(("TIM17", "CH1")),
    Some(("TIM17", "UP")),
    Some(("USART3", "TX")),
    Some(("USART3", "RX")),
    Some(("I2C2", "TX")),
    Some(("I2C2", "RX")),
    Some(("LCD", "")),
];

/// The request that the number `number` in the PY32F031's SYSCFG_CFGR3 selects:
/// None for the 0x3F after reset. The others are reserved, and an error.
pub(crate) fn f031_request(number: u32) -> Result<Option<u32>, ()> {
    match number {
        0x3F => Ok(None),
        number if (number as usize) < F031_REQUESTS.len() => Ok(Some(number)),
        _ => Err(()),
    }
}

/// The same on the PY32F021, which has none above 0x1B: PY32F021 Reference
/// Manual (Chinese) V0.5 section 10.1.3.
pub(crate) fn f021_request(number: u32) -> Result<Option<u32>, ()> {
    match number {
        0x1C..0x3F => Err(()),
        _ => f031_request(number),
    }
}

/// The PY32F032's by number: PY32F032 Reference Manual (Chinese) V0.3 section
/// 10.1.3. The others are reserved.
const F032_REQUESTS: [(u32, &str, &str); 30] = [
    (0x00, "ADC", ""),
    (0x03, "SPI1", "RX"),
    (0x04, "SPI1", "TX"),
    (0x05, "SPI2", "RX"),
    (0x06, "SPI2", "TX"),
    (0x07, "USART1", "RX"),
    (0x08, "USART1", "TX"),
    (0x0B, "UART1", "RX"),
    (0x0C, "UART1", "TX"),
    (0x0D, "LPUART1", "RX"),
    (0x0E, "LPUART1", "TX"),
    (0x0F, "I2C1", "RX"),
    (0x10, "I2C1", "TX"),
    (0x13, "TIM1", "CH1"),
    (0x14, "TIM1", "CH2"),
    (0x15, "TIM1", "CH3"),
    (0x16, "TIM1", "CH4"),
    (0x17, "TIM1", "COM"),
    (0x18, "TIM1", "TRGI"),
    (0x19, "TIM1", "UP"),
    (0x20, "TIM3", "CH1"),
    (0x21, "TIM3", "CH2"),
    (0x22, "TIM3", "CH3"),
    (0x23, "TIM3", "CH4"),
    (0x24, "TIM3", "UP"),
    (0x25, "TIM3", "TRGI"),
    (0x2D, "TIM16", "CH1"),
    (0x2E, "TIM16", "UP"),
    (0x2F, "TIM17", "CH1"),
    (0x30, "TIM17", "UP"),
];

/// The request that the number `number` in the PY32F032's SYSCFG_CFGR3 selects:
/// None for the 0x3F after reset. The others are reserved, and an error.
pub(crate) fn f032_request(number: u32) -> Result<Option<u32>, ()> {
    match number {
        0x3F => Ok(None),
        number if F032_REQUESTS.iter().any(|&(known, ..)| known == number) => Ok(Some(number)),
        _ => Err(()),
    }
}

/// The same for the PY32F032.
pub(crate) fn f032_request_number(peripheral: &str, request: &str) -> u32 {
    let known = F032_REQUESTS.iter().find(|&&(_, p, r)| (p, r) == (peripheral, request));
    known.expect("the peripheral has the request").0
}

/// The PY32L090's by number, for SYSCFG_CFGR3 and SYSCFG_CFGR4: PY32L090
/// Reference Manual (Chinese) V0.2 section 8.1.3, whose TRG is TRGI here. The
/// others are reserved.
const L090_REQUESTS: [(u32, &str, &str); 57] = [
    (0x00, "ADC", ""),
    (0x01, "DAC", ""),
    (0x03, "SPI1", "RX"),
    (0x04, "SPI1", "TX"),
    (0x05, "SPI2", "RX"),
    (0x06, "SPI2", "TX"),
    (0x07, "USART1", "RX"),
    (0x08, "USART1", "TX"),
    (0x09, "USART2", "RX"),
    (0x0A, "USART2", "TX"),
    (0x0B, "UART1", "RX"),
    (0x0C, "UART1", "TX"),
    (0x0D, "LPUART1", "RX"),
    (0x0E, "LPUART1", "TX"),
    (0x0F, "I2C1", "RX"),
    (0x10, "I2C1", "TX"),
    (0x11, "I2C2", "RX"),
    (0x12, "I2C2", "TX"),
    (0x13, "TIM1", "CH1"),
    (0x14, "TIM1", "CH2"),
    (0x15, "TIM1", "CH3"),
    (0x16, "TIM1", "CH4"),
    (0x17, "TIM1", "COM"),
    (0x18, "TIM1", "TRGI"),
    (0x19, "TIM1", "UP"),
    (0x1A, "TIM2", "CH1"),
    (0x1B, "TIM2", "CH2"),
    (0x1C, "TIM2", "CH3"),
    (0x1D, "TIM2", "CH4"),
    (0x1E, "TIM2", "UP"),
    (0x1F, "TIM2", "TRGI"),
    (0x20, "TIM3", "CH1"),
    (0x21, "TIM3", "CH2"),
    (0x22, "TIM3", "CH3"),
    (0x23, "TIM3", "CH4"),
    (0x24, "TIM3", "UP"),
    (0x25, "TIM3", "TRGI"),
    (0x26, "TIM6", "UP"),
    (0x27, "TIM7", "UP"),
    (0x28, "TIM15", "CH1"),
    (0x29, "TIM15", "CH2"),
    (0x2A, "TIM15", "UP"),
    (0x2B, "TIM15", "TRGI"),
    (0x2C, "TIM15", "COM"),
    (0x2D, "TIM16", "CH1"),
    (0x2E, "TIM16", "UP"),
    (0x2F, "TIM17", "CH1"),
    (0x30, "TIM17", "UP"),
    (0x32, "LPUART2", "RX"),
    (0x33, "LPUART2", "TX"),
    (0x34, "PWM", "CH1"),
    (0x35, "PWM", "CH2"),
    (0x36, "PWM", "CH3"),
    (0x37, "PWM", "CH4"),
    (0x38, "PWM", "UP"),
    (0x39, "UART2", "RX"),
    (0x3A, "UART2", "TX"),
];

/// The request that the number `number` in the PY32L090's SYSCFG_CFGR3 and
/// SYSCFG_CFGR4 selects: None for the 0x3F after reset. The others are
/// reserved, and an error.
pub(crate) fn l090_request(number: u32) -> Result<Option<u32>, ()> {
    match number {
        0x3F => Ok(None),
        number if L090_REQUESTS.iter().any(|&(known, ..)| known == number) => Ok(Some(number)),
        _ => Err(()),
    }
}

/// The number of a request of the PY32L090's.
pub(crate) fn l090_request_number(peripheral: &str, request: &str) -> u32 {
    let known = L090_REQUESTS.iter().find(|&&(_, p, r)| (p, r) == (peripheral, request));
    known.expect("the peripheral has the request").0
}

/// The PY32F040's, for SYSCFG_CFGR3 and SYSCFG_CFGR4: PY32F040 Reference Manual
/// V0.2 section 10.1.3, whose RD and WR are RX and TX here. The DAC's and the
/// USB device's are the PY32F07x's: PY32F07X Reference Manual V0.2 section
/// 11.1.3.
const F040_REQUESTS: [Option<(&str, &str)>; 51] = [
    Some(("ADC", "")),
    Some(("DAC1", "")),
    Some(("DAC2", "")),
    Some(("SPI1", "RX")),
    Some(("SPI1", "TX")),
    Some(("SPI2", "RX")),
    Some(("SPI2", "TX")),
    Some(("USART1", "RX")),
    Some(("USART1", "TX")),
    Some(("USART2", "RX")),
    Some(("USART2", "TX")),
    Some(("USART3", "RX")),
    Some(("USART3", "TX")),
    Some(("USART4", "RX")),
    Some(("USART4", "TX")),
    Some(("I2C1", "RX")),
    Some(("I2C1", "TX")),
    Some(("I2C2", "RX")),
    Some(("I2C2", "TX")),
    Some(("TIM1", "CH1")),
    Some(("TIM1", "CH2")),
    Some(("TIM1", "CH3")),
    Some(("TIM1", "CH4")),
    Some(("TIM1", "COM")),
    Some(("TIM1", "TRGI")),
    Some(("TIM1", "UP")),
    Some(("TIM2", "CH1")),
    Some(("TIM2", "CH2")),
    Some(("TIM2", "CH3")),
    Some(("TIM2", "CH4")),
    Some(("TIM2", "UP")),
    Some(("TIM2", "TRGI")),
    Some(("TIM3", "CH1")),
    Some(("TIM3", "CH2")),
    Some(("TIM3", "CH3")),
    Some(("TIM3", "CH4")),
    Some(("TIM3", "UP")),
    Some(("TIM3", "TRGI")),
    Some(("TIM6", "UP")),
    Some(("TIM7", "UP")),
    Some(("TIM15", "CH1")),
    Some(("TIM15", "CH2")),
    Some(("TIM15", "UP")),
    Some(("TIM15", "TRGI")),
    Some(("TIM15", "COM")),
    Some(("TIM16", "CH1")),
    Some(("TIM16", "UP")),
    Some(("TIM17", "CH1")),
    Some(("TIM17", "UP")),
    Some(("USB", "")),
    Some(("LCD", "")),
];

/// The request that the number `number` in the PY32F040's SYSCFG_CFGR3 and
/// SYSCFG_CFGR4 selects: None for the 0x3F after reset, which selects none.
/// Other numbers without a request are an error, and so are those of the DAC
/// and the USB device without `has_dac` and `has_usb`.
pub(crate) fn f040_request(number: u32, has_dac: bool, has_usb: bool) -> Result<Option<u32>, ()> {
    match F040_REQUESTS.get(number as usize) {
        Some(Some(("DAC1" | "DAC2", _))) if !has_dac => Err(()),
        Some(Some(("USB", _))) if !has_usb => Err(()),
        Some(Some(_)) => Ok(Some(number)),
        None if number == 0x3F => Ok(None),
        _ => Err(()),
    }
}

/// The number in SYSCFG_CFGR3 of a peripheral's request.
pub(crate) fn request(peripheral: &str, request: &str) -> u32 {
    let number = REQUESTS.iter().position(|&known| known == Some((peripheral, request)));
    number.expect("the peripheral has the request") as u32
}

/// The same for the PY32F040.
pub(crate) fn f040_request_number(peripheral: &str, request: &str) -> u32 {
    let number = F040_REQUESTS.iter().position(|&known| known == Some((peripheral, request)));
    number.expect("the peripheral has the request") as u32
}

/// The same for the PY32F031.
pub(crate) fn f031_request_number(peripheral: &str, request: &str) -> u32 {
    let number = F031_REQUESTS.iter().position(|&known| known == Some((peripheral, request)));
    number.expect("the peripheral has the request") as u32
}

/// The requests that SYSCFG_CFGR3 has on `chip`, one bit each. The numbers of
/// peripherals that it lacks are reserved.
pub(crate) fn requests(chip: &Description) -> u32 {
    let has = |peripheral| chip.peripheral(peripheral).is_some();
    std::iter::zip(0.., REQUESTS)
        .filter(|(_, request)| request.is_some_and(|(peripheral, _)| has(peripheral)))
        .fold(0, |requests, (number, _)| requests | 1 << number)
}

/// Add the DMA.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    cx.shared.dma.lines = vec![Some(0); 3];
    add_with(description, chip, cx, lines(&REQUESTS), TRAITS);
}

/// Add the PY32F040's DMA.
pub fn f040_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    cx.shared.dma.lines = vec![None; 7];
    add_with(description, chip, cx, lines(&F040_REQUESTS), F040_TRAITS);
}

/// Add the PY32F031's DMA.
pub fn f031_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    cx.shared.dma.lines = vec![None; 3];
    add_with(description, chip, cx, lines(&F031_REQUESTS), TRAITS);
}

/// Add the PY32F032's DMA.
pub fn f032_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    cx.shared.dma.lines = vec![None; 3];
    add_with(description, chip, cx, lines(&by_number(&F032_REQUESTS)), F032_TRAITS);
}

/// Add the PY32L090's DMA.
pub fn l090_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    cx.shared.dma.lines = vec![None; 7];
    add_with(description, chip, cx, lines(&by_number(&L090_REQUESTS)), L090_TRAITS);
}

/// The requests of a list with numbers, each in its place.
fn by_number(
    numbered: &[(u32, &'static str, &'static str)],
) -> [Option<(&'static str, &'static str)>; 64] {
    let mut requests = [None; 64];
    for &(number, peripheral, request) in numbered {
        requests[number as usize] = Some((peripheral, request));
    }
    requests
}

/// The requests with their numbers and signals.
fn lines(requests: &[Option<(&str, &str)>]) -> impl Iterator<Item = (u32, String)> {
    let signals = requests.iter().map(|request| {
        request.map(|(peripheral, request)| match request {
            "" => format!("{peripheral}_DMA"),
            request => request_of(peripheral, request),
        })
    });
    (0..).zip(signals).filter_map(|(number, signal)| Some((number, signal?)))
}

#[cfg(test)]
mod tests;
