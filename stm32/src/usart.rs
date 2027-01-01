//! USART and LPUART, as on the STM32C0, the STM32G0, the STM32F3 and the
//! STM32U5.
//!
//! The STM32F4's and the PY32's, with one status register, is [`f4`].
//!
//! The USART is RM0490 rev 6 section 26, RM0444 rev 6 chapter 33 and RM0316 rev
//! 10 chapter 29, the LPUART RM0444 rev 6 chapter 34, and both RM0456 rev 7
//! chapters 66 and 67. Asynchronous mode, 8 data bits, no parity, one or two
//! stop bits, with or without the FIFOs.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and what happens over time is a transmitter and
//! a receiver side by side. Its pins are the signals `<name>_TX` and
//! `<name>_RX`, which the GPIO ports route to pins in alternate-function
//! mode.
//!
//! RM0490 rev 6 table 124 gives each instance the full or the basic feature
//! set. What the model covers is the same in both, except that only the full
//! set has the prescaler (USART_PRESC). RM0444 rev 6 table 195 gives the LPUART
//! the low-power feature set, which has it too. Its registers are the USART's
//! without GTPR and RTOR, and faults name them as the USART's.
//!
//! # Timing model
//!
//! The kernel clock is PCLK: HCLK, the chip's clock, divided by the APB
//! prescaler (see [`crate::clocks`]). A bit lasts USARTDIV × prescaler
//! kernel cycles (RM0490 rev 6 section 26.5.7: with oversampling by 16, baud =
//! clock / USARTDIV), which the model counts in HCLK cycles. When HCLK
//! changes, the bits stretch or shrink with it; the APB prescaler cannot
//! change while the USART is enabled. A USART whose kernel clock RCC_CCIPR
//! sets to SYSCLK counts in a clock domain that runs at SYSCLK, one cycle a
//! kernel cycle (see [`crate::gate`]). It takes its kernel clock as UE is set,
//! and RCC refuses a change of it while the USART is clocked.
//!
//! Transmitter (section 26.5.5): enabling it (UE and TE) drives TX high
//! and sends an idle frame, ten (or eleven) bits of high. A byte written
//! to TDR while nothing is being sent goes straight into the shift
//! register: its start bit begins at the edge of the write, and TXE stays
//! set. A byte written while a frame (or the idle frame) is going out
//! waits in TDR, with TXE clear, until that frame ends. At the end of a
//! data frame with nothing waiting, TC is set. Disabling the transmitter
//! hands the pin back to the port's configuration (section 26.5.2).
//!
//! Receiver (section 26.5.6): RX is sampled at kernel edges, each sample
//! seeing the level RX had just before the edge, as an input register
//! does. Sample 1 of a start bit is the first edge that sees RX low after
//! high. Samples are 1/16 of a bit apart, counted from there, rounded down
//! to kernel edges, which are every APB-prescaler HCLK edges from sample
//! 1 on. The start bit
//! needs at least two of samples 3, 5 and 7 low and two of 8, 9 and 10
//! low, or the receiver goes back to waiting; a bit is the majority of
//! its samples 8, 9 and 10. Any sample out of step with its bit's value
//! sets NE. The stop bit voting low sets FE. The byte moves to RDR, and
//! RXNE is set, at sample 10 of the stop bit with one stop bit, and at the
//! end of the first stop bit with two. If RXNE is still set then, the byte
//! is lost and ORE is set.
//!
//! A frame has a start bit, a word of 7, 8 or 9 bits as USART_CR1's M
//! selects, and the stop bits (section 26.5.3). The idle frame is as long.
//! With PCE, the word's highest bit is its parity bit (section 26.5.12): the
//! transmitter puts it in place of TDR's, so that the word's ones are even,
//! or odd with PS, and the receiver checks it and sets PE with RXNE. RDR
//! holds the word with its parity bit. M, PCE and PS may change only while UE
//! is clear, or with the write that clears it, as `HAL_UART_DeInit` does.
// TODO: measure on hardware: whether PE rises with RXNE or at the parity
// bit's sample (the model: with RXNE, as the manuals tie PE to RDR's word).
//!
//! Flow control (section 26.5.20): with CTSE, a data frame starts only at a
//! kernel edge that sees CTS low, and a change of CTS between levels sets
//! CTSIF. The idle frame of enabling the transmitter does not wait. ISR's CTS
//! is the inverse of the pin with CTSE, and 0 without. With RTSE and UE, RTS
//! is low while the receiver is on and RDR is empty, and high otherwise, so
//! that it rises with RXNE. Without, the port has the pin. RTSE and CTSE may
//! change only while UE is clear.
// TODO: measure on hardware: how long before a frame's start CTS has to be low
// (the manual: "at least 3 USART clock source periods before the end of the
// current character"), what RTS does with RTSE while UE or RE is clear, and
// what ISR's CTS reads without CTSE.
//!
//! An idle frame, a frame's time of RX high, is received as a frame would be
//! (section 26.5.6, "handled in the same way as a data character
//! reception"): it sets IDLE where RXNE would rise for a frame that followed
//! the last one at once, if RX is high there and no start bit came since.
//! IDLE "is not set again until the RXNE bit has been set", so only a frame
//! that sets RXNE, or would with an overrun, is followed by one.
// TODO: measure on hardware: when IDLE rises after a frame, and whether it
// rises after the receiver is enabled on a line that is high.
//!
//! A flag raised at one kernel edge requests the interrupt from the next
//! edge on. The interrupt is TXE & TXEIE, TC & TCIE, RXNE & RXNEIE, ORE &
//! (RXNEIE | EIE), FE & EIE, PE & PEIE, or IDLE & IDLEIE.
//!
//! DMA (section 26.5.19): TXE with DMAT requests a write of TDR on the signal
//! `<name>_TX_DMA`, and RXNE with DMAR a read of RDR on `<name>_RX_DMA`,
//! which the DMAMUX routes to the DMA (see [`crate::dmamux`]). The write or
//! read clears the flag, and so the request. With DMAR, a frame with noise,
//! a framing error or a parity error sets its flag but not RXNE, so the DMA
//! does not take it (USART_CR3 DDRE = 0).
//!
//! # The FIFOs
//!
//! With FIFOEN, eight written words wait for the shift register, and eight
//! received ones for USART_RDR, which holds a ninth (section 26.5.4). TXFNF
//! and RXFNE are in the places of TXE and RXNE, and request the interrupt and
//! the DMA as these do. A word has its errors with it, and PE, FE and NE rise
//! as it reaches RDR, "associated with the character in the USART_RDR"
//! (section 26.8.10). The tenth word is lost and sets ORE. RTS rises with
//! RXFF, "only when RXFIFO is full" (section 26.5.20).
//!
//! TXFT is set while at least as many places of the TXFIFO are empty as
//! TXFTCFG selects, 1, 2, 4, 6, 7 or 8, and RXFT while as many words as
//! RXFTCFG selects wait, RDR's among them. The STM32C0's and STM32G0's basic
//! instances have no FIFOs (tables 124 and 195), and the U5's have them (RM0456
//! rev 7 table 674).
//!
//! In the U5's Stop mode RDR has no clock, so RXFFIE's interrupt comes with the
//! eighth word, without RXFF (RM0456 rev 7 table 683, note 3).
// Sources disagree on TXFT with exactly the threshold's number of empty places:
// RM0456 rev 7 section 66.8.10 sets it when the number "is greater than the
// threshold", while its table 683 has a write clear it "only if the number of
// empty locations is less". RM0444 rev 6 section 33.8.10 sets it when "the
// TXFIFO contains TXFTCFG empty locations". The model sets it, as with 101,
// "TXFIFO becomes empty", it could not rise otherwise.
// TODO: measure on hardware: what TXFT reads as before UE is set (the model: 0,
// as ISR's reset value has it) and with TE clear, what TXFECF does to TC, and
// how long the interrupt of a full RXFIFO in Stop mode stays (the model: until
// the next access).
//!
//! The registers take words (section 26.8), and a byte or half-word access is
//! the word that the APB bridge makes of it (see [`crate::apb`]).
//!
//! # The STM32F3
//!
//! The USART of RM0316 rev 10 chapter 29 is that of the others without the
//! FIFOs and the prescaler: there is no USART_PRESC, and CR1's FIFO bits are
//! reserved (section 29.8). Its kernel clock is the PCLK of the APB it is on,
//! PCLK2 for USART1 and PCLK1 for the others (section 9.2). Table 160 gives the
//! STM32F303xD/E's UART4 and UART5 no flow control and no smartcard mode, so
//! USART_ICR has no CTSCF and EOBCF on them, and UART5 no DMA either.
//!
//! # The STM32U5
//!
//! RM0456 rev 7 table 674 gives both feature sets the prescaler. The U5's have
//! a register more, USART_AUTOCR, for the triggers that start the transmitter.
//! They have no model, so the register keeps its reset value. RCC selects the
//! kernel clock, which is the PCLK of the instance's APB after a reset: PCLK2
//! for USART1, PCLK3 for LPUART1 and PCLK1 for the others (sections 11.8.46 and
//! 11.8.48).
//!
//! # The LPUART
//!
//! A bit lasts LPUARTDIV × prescaler / 256 kernel cycles (RM0444 rev 6 section
//! 34.4.7: baud = 256 × clock / LPUARTDIV), which is seldom a whole number.
//! The transmitter ends the n-th bit of a run of frames sent back to back
//! ⌊(2n - 1) × LPUARTDIV / 512⌋ + ⌈⌊LPUARTDIV / 256⌋ / 2⌉ cycles of the
//! prescaled clock after the run's first start bit begins, as a revision B
//! STM32G071 on a NUCLEO-G071RB does: ⌈I / 2⌉ cycles after the bit's middle,
//! rounded down, with I the whole cycles of a bit. ES0418 rev 6 erratum 2.13.1
//! says as much: "The LPUART transmitter bit length sequence is not reset
//! between consecutive bytes". A frame sent after the line was idle, however
//! briefly, starts afresh.
//!
//! The receiver takes one sample per bit, "as close as possible to the middle
//! of the bit-period" (section 34.4.6): bit n's is ⌊(2n + 1) × LPUARTDIV ×
//! prescaler / 512⌋ kernel cycles after the first edge that sees the start
//! bit low. A start bit that reads high there sets NE, and the receiver goes
//! back to waiting. There is no noise detection on the data. With one stop
//! bit, RXNE and FE are set at its sample. With two, only the second is
//! sampled, and RXNE and FE are set there. Section 34.4.6 also says "sampling
//! for 1 stop bit is done on the 8th, 9th and 10th samples", but a revision B
//! STM32G071 on a NUCLEO-G071RB samples data bits and the stop bit once, at
//! these cycles, without the prescaler.
//!
//! LPUART_BRR takes 20 bits, and values below 0x300 are forbidden (section
//! 34.7.5): enabling the transmitter or receiver with one is a fault. So is
//! enabling the transmitter with LPUART_BRR between 0x300 and 0x400 and not a
//! multiple of 0x100, as ES0418 rev 6 erratum 2.13.1, and ES0587 rev 6 erratum
//! 2.17.1 on the U5, say the bits then come out with a jitter that they do not
//! describe.
// TODO: measure on hardware: the phase of the transmitter's bit clock
// against a TDR write or TE being set; when TEACK and REACK follow TE and
// RE (the model: at once); whether RXNE rises at sample 10 or at the end
// of a single stop bit; the receiver's sample phase against the falling
// edge, and which HCLK edges the PCLK edges are when the APB prescaler
// divides; whether FE raises the interrupt with EIE outside DMA mode (the
// register description says it does, table 133 says "in multibuffer
// communication"). For the LPUART: its bits with LPUART_BRR from 0x300 to
// 0x400, and whether its samples round in the prescaled clock with the
// prescaler, as the transmitter's bits do (within a cycle, both fit a revision
// B STM32G071).
// TODO: a low glitch shorter than half a bit in the second half of the stop bit
// may corrupt the data (ES0587 rev 6 section 2.16.1, ES0418 rev 6 section
// 2.12.2). It is no finding yet.
//!
//! # Puya's LPUART
//!
//! The LPUART of the PY32F032 is that of the STM32G0 without the FIFOs
//! (PY32F032 Reference Manual (Chinese) V0.3 chapter 29). LPUART_BRR is 0x300
//! after a reset, and there is no RXFRQ. Its transmitter takes values below
//! 0x400. RCC gives it PCLK, SYSCLK, the LSI or the LSE. With UESM, on the LSI
//! or the LSE, it receives in Stop mode,
//! where RXNE wakes the chip, or WUF, through a direct line of EXTI (table
//! 29-5). Its half-duplex mode, inverted and swapped pins, MSB first, mute
//! mode, character match, break characters, driver enable, OVRDIS and DDRE are
//! in [`puya`], and are not modelled for the others.
//!
//! Not modelled, and a fault when selected: oversampling by 8, one-bit
//! sampling, the receiver timeout, character match, mute mode, break
//! characters, auto baud rate, LIN, IrDA, smartcard, synchronous, half-duplex
//! and RS-485 modes, disabling DMA on a reception error (DDRE), inverted or
//! swapped pins, MSB first, wake-up from Stop but on the U5 and on
//! Puya's, the triggers of
//! USART_AUTOCR, the kernel clocks that RCC refuses, and disabling the
//! transmitter or the USART while it is sending.
//!
//! Stop mode stops the USART's clock. A USART that cannot wake the chip "must
//! be disabled before entering this Stop mode" (section 26.6, and RM0444 rev 6
//! sections 33.6 and 34.5), so Stop mode with the receiver on is a fault, as
//! is Stop mode with CTSE. With
//! only the transmitter on it freezes, and TX holds its level until the chip
//! wakes, in the middle of a frame too.
//!
//! With UESM, one of the U5 works in Stop mode (RM0456 rev 7 section 66.5.22).
//! It asks for its kernel clock while it sends, and from RX's falling edge to
//! the end of the frame, so on an oscillator that has to start then, it samples
//! the frame late. RCC says which clocks it can have: see
//! [`crate::rcc::u5::kernels`]. A flag whose interrupt is enabled wakes the
//! chip.
// TODO: measure on hardware: the wake-up time from a USART's interrupt while its
// oscillator, or the one of SYSCLK, runs already. The model takes that from a
// pin.
//!
//! RCC may stop the clock of a USART. One that sends, or has its receiver on,
//! stands still until the clock is back, which is a finding, and then goes on
//! where it was. What RX does meanwhile is lost, but for a level that is there
//! when the clock is back. With an APB prescaler above 1 that is a
//! fault, as the kernel clock need not have an edge where the USART goes on,
//! and so it is with CTSE set, which watches CTS.

use std::collections::VecDeque;
use std::ops::Bound;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets};
use microsim_core::sim::{self, Clock, Time, join};
use microsim_core::{Finding, PeripheralFault};

use crate::apb::Word;
use crate::clocks::{Apb, apb_of};
use crate::dmamux::Requests;
use crate::exti::DirectLine;
use crate::gate::{self, Gate, Hold, InStop, Kernel, is_unclocked};
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, input_signal,
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

#[cfg(feature = "stm32f4")]
pub mod f4;
mod fifo;
pub mod puya;

use fifo::Received;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const CR3: u32 = 0x08;
    pub const BRR: u32 = 0x0C;
    pub const GTPR: u32 = 0x10;
    pub const RTOR: u32 = 0x14;
    pub const RQR: u32 = 0x18;
    pub const ISR: u32 = 0x1C;
    pub const ICR: u32 = 0x20;
    pub const RDR: u32 = 0x24;
    pub const TDR: u32 = 0x28;
    pub const PRESC: u32 = 0x2C;
    pub const AUTOCR: u32 = 0x30;
}

// USART_CR1. With FIFOEN, RXNEIE is RXFNEIE and TXEIE is TXFNFIE.
pub const UE: u32 = 1 << 0;
pub const UESM: u32 = 1 << 1;
pub const RE: u32 = 1 << 2;
pub const TE: u32 = 1 << 3;
pub const IDLEIE: u32 = 1 << 4;
pub const RXNEIE: u32 = 1 << 5;
pub const TCIE: u32 = 1 << 6;
pub const TXEIE: u32 = 1 << 7;
pub const PEIE: u32 = 1 << 8;
pub const PS: u32 = 1 << 9;
pub const PCE: u32 = 1 << 10;
pub const WAKE: u32 = 1 << 11;
pub const M0: u32 = 1 << 12;
pub const M1: u32 = 1 << 28;
pub const FIFOEN: u32 = 1 << 29;
pub const TXFEIE: u32 = 1 << 30;
pub const RXFFIE: u32 = 1 << 31;
/// The bits of CR1 that set the frame's format, which "can only be written
/// when the USART is disabled (UE = 0)" (RM0444 rev 6 section 33.8.1).
const FORMAT: u32 = M1 | M0 | PCE | PS;
/// The bits of CR1 that are for the FIFOs.
const CR1_FIFO: u32 = FIFOEN | TXFEIE | RXFFIE;
/// What the model supports in CR1: the enables and interrupt enables
/// above, the frame's format, and WAKE, which does nothing without mute mode.
/// UESM only on the STM32U5.
const CR1_MODELLED: u32 =
    UE | UESM | RE | TE | IDLEIE | RXNEIE | TCIE | TXEIE | PEIE | FORMAT | WAKE | CR1_FIFO;
/// What the rest of CR1 is, for the fault.
const CR1_UNMODELLED: &[(u32, &str)] = &[
    (1 << 13, "USART mute mode (MME)"),
    (1 << 14, "USART character match (CMIE)"),
    (1 << 15, "USART oversampling by 8 (OVER8)"),
    (0x3FF << 16, "USART driver enable timing (DEAT, DEDT)"),
    (1 << 26, "USART receiver timeout (RTOIE)"),
    (1 << 27, "USART end of block (EOBIE)"),
];

// USART_CR2: STOP.
const STOP: u32 = 0b11 << 12;
const STOP_1: u32 = 0b00 << 12;
const STOP_2: u32 = 0b10 << 12;

// USART_CR3.
pub const EIE: u32 = 1 << 0;
pub const DMAR: u32 = 1 << 6;
pub const DMAT: u32 = 1 << 7;
pub const RTSE: u32 = 1 << 8;
pub const CTSE: u32 = 1 << 9;
pub const CTSIE: u32 = 1 << 10;
pub const TXFTIE: u32 = 1 << 23;
pub const RXFTCFG: u32 = 0b111 << 25;
pub const RXFTIE: u32 = 1 << 28;
pub const TXFTCFG: u32 = 0b111 << 29;
/// The bits of CR3 that are for the FIFOs.
const CR3_FIFO: u32 = TXFTIE | RXFTCFG | RXFTIE | TXFTCFG;
/// What the model supports in CR3.
const CR3_MODELLED: u32 = EIE | DMAR | DMAT | RTSE | CTSE | CTSIE | CR3_FIFO;

/// The place of WUS in CR3, bits that are reserved on the U5 (RM0456 rev 7
/// section 66.8.4). Embassy sets them there too, as it does on the chips that
/// have WUS. The model takes them to stay 0.
// TODO: measure on hardware what they read as.
const U5_WUS: u32 = 0b11 << 20;

// USART_ISR. With FIFOEN, RXNE is RXFNE and TXE is TXFNF.
pub const PE: u32 = 1 << 0;
pub const FE: u32 = 1 << 1;
pub const NE: u32 = 1 << 2;
pub const ORE: u32 = 1 << 3;
pub const IDLE: u32 = 1 << 4;
pub const RXNE: u32 = 1 << 5;
pub const TC: u32 = 1 << 6;
pub const TXE: u32 = 1 << 7;
pub const CTSIF: u32 = 1 << 9;
pub const CTS: u32 = 1 << 10;
pub const BUSY: u32 = 1 << 16;
pub const TEACK: u32 = 1 << 21;
pub const REACK: u32 = 1 << 22;
pub const TXFE: u32 = 1 << 23;
pub const RXFF: u32 = 1 << 24;
pub const RXFT: u32 = 1 << 26;
pub const TXFT: u32 = 1 << 27;
/// The flags that no bit of USART_ICR clears. Embassy clears flags by writing
/// there what it read from USART_ISR, so these are no fault.
const NOT_CLEARED: u32 = CTS | BUSY | TEACK | REACK | LEVELS;
/// The flags that follow what waits in USART_TDR, USART_RDR and the FIFOs.
const LEVELS: u32 = RXNE | TXE | TXFE | RXFF | RXFT | TXFT;

// USART_RQR.
const RXFRQ: u32 = 1 << 3;
const TXFRQ: u32 = 1 << 4;

// USART_ICR: the clear bits that exist on some instance. Those of
// features the model lacks have nothing to clear.
const ICR_BITS: u32 = 0x0012_3BFF;
/// USART_ICR's on the STM32F3's USART1 to USART3 (RM0316 rev 10 section
/// 29.8.9).
const F3_ICR_BITS: u32 = 0x0012_1B5F;
/// USART_ICR's on its UART4 and UART5, without CTSCF and EOBCF, as they
/// lack flow control and smartcard mode (table 160).
const F3_UART_ICR_BITS: u32 = 0x0012_095F;
/// LPUART_ICR's (RM0444 rev 6 section 34.7.9).
const LPUART_ICR_BITS: u32 = 0x0012_025F;
/// WUCF, which USART_ICR and LPUART_ICR lack on the STM32U5 (RM0456 rev 7
/// sections 66.8.12 and 67.7.10).
const WUCF: u32 = 1 << 20;
/// TXFECF in USART_ICR, which LPUART_ICR lacks.
const TXFECF: u32 = 1 << 5;

/// USART_AUTOCR after reset, bit 31 of which is reserved (RM0456 rev 7 section
/// 66.8.16).
const AUTOCR_RESET: u32 = 0x8000_0000;

/// LPUART_CR1's reserved bits, which are OVER8, RTOIE and EOBIE in USART_CR1
/// (RM0444 rev 6 sections 34.7.1 and 34.7.2).
const LPUART_CR1_RESERVED: u32 = 1 << 15 | 1 << 26 | 1 << 27;

/// Bit 23 of Puya's LPUART_ISR, which is reserved and reads 1 (PY32F032
/// Reference Manual (Chinese) V0.3 section 29.4.6).
const PUYA_ISR_RESERVED: u32 = 1 << 23;

/// The fault of stopping the clock of a USART at work on a divided PCLK.
const USART_ON_DIVIDED_PCLK: &str =
    "stopping the clock of a USART at work with an APB prescaler above 1";

/// The smallest LPUART_BRR allowed (RM0444 rev 6 section 34.7.5).
const LPUART_BRR_MIN: u32 = 0x300;

/// The feature set of an instance (RM0490 rev 6 table 124, RM0444 rev 6 table
/// 195, RM0316 rev 10 table 160).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Variant {
    Full,
    Basic,
    /// The LPUART.
    LowPower,
    /// The STM32F3's USART1 to USART3.
    F3Usart,
    /// The STM32F3's UART4, without flow control.
    F3Uart4,
    /// The STM32F3's UART5, without flow control and DMA.
    F3Uart5,
}

impl Variant {
    fn f3(self) -> bool {
        matches!(self, Variant::F3Usart | Variant::F3Uart4 | Variant::F3Uart5)
    }
}

/// What the instances of a series have of their own, besides [`Variant`].
#[derive(Clone, Copy)]
enum Series {
    Plain,
    U5,
    /// Puya's LPUART, the line of EXTI that it wakes the chip through, and the
    /// cycles that LPUART_CR3 needs after a write.
    Puya(DirectLine, u64),
}

/// Index into `Regs::raised_at`.
#[derive(Clone, Copy)]
enum Flag {
    Txe,
    Tc,
    Rxne,
    Ore,
    Fe,
    Pe,
    Idle,
    Cts,
    Txfe,
    Rxff,
    Rxft,
    Txft,
    Cmf,
    Wuf,
}

/// The registers of a USART. ISR resets to TXE and TC, as with the FIFO off.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "GTPR", offset: reg::GTPR, reset: Some(0) },
    ModelledRegister { name: "RTOR", offset: reg::RTOR, reset: Some(0) },
    ModelledRegister { name: "RQR", offset: reg::RQR, reset: Some(0) },
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0x0000_00C0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "RDR", offset: reg::RDR, reset: Some(0) },
    ModelledRegister { name: "TDR", offset: reg::TDR, reset: Some(0) },
    ModelledRegister { name: "PRESC", offset: reg::PRESC, reset: Some(0) },
];

/// USART_AUTOCR and LPUART_AUTOCR, which the STM32U5 has besides the others.
pub const U5_REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "AUTOCR", offset: reg::AUTOCR, reset: Some(AUTOCR_RESET) }];

/// The registers of a USART of the STM32F3: those of the others without PRESC
/// (RM0316 rev 10 section 29.8.12).
pub const F3_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "GTPR", offset: reg::GTPR, reset: Some(0) },
    ModelledRegister { name: "RTOR", offset: reg::RTOR, reset: Some(0) },
    ModelledRegister { name: "RQR", offset: reg::RQR, reset: Some(0) },
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0x0000_00C0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "RDR", offset: reg::RDR, reset: Some(0) },
    ModelledRegister { name: "TDR", offset: reg::TDR, reset: Some(0) },
];

/// The registers of an LPUART: a USART's without GTPR and RTOR (RM0444 rev 6
/// section 34.7.13).
pub const LPUART_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "RQR", offset: reg::RQR, reset: Some(0) },
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0x0000_00C0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "RDR", offset: reg::RDR, reset: Some(0) },
    ModelledRegister { name: "TDR", offset: reg::TDR, reset: Some(0) },
    ModelledRegister { name: "PRESC", offset: reg::PRESC, reset: Some(0) },
];

/// Add a USART, with its TX and RX signals.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let variant = match description.variant.as_deref() {
        Some("full") => Variant::Full,
        Some("basic") => Variant::Basic,
        other => panic!("{name} is neither a full nor a basic USART: {other:?}"),
    };
    variant_add(description, variant, Apb::One, Series::Plain, cx);
}

/// Add an LPUART, with its TX and RX signals.
pub fn lpuart_add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    variant_add(description, Variant::LowPower, Apb::One, Series::Plain, cx);
}

/// Add an LPUART of Puya's, which wakes the chip through line `line` of EXTI:
/// see the section "Puya's LPUART" above. Two writes of LPUART_CR3 need
/// `cr3_settles` cycles of its kernel clock between them, and are a finding
/// with less.
#[doc(hidden)]
pub fn puya_lpuart_add(
    line: u32,
    cr3_settles: u64,
    description: &PeripheralDescription,
    cx: &mut Context,
) {
    let series = Series::Puya(DirectLine::new(line), cr3_settles);
    variant_add(description, Variant::LowPower, Apb::One, series, cx);
}

/// Add a USART or an LPUART of the STM32U5, with its TX and RX signals. Its
/// kernel clock is the PCLK of its APB, or another that RCC selects.
pub fn u5_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let variant = match description.variant.as_deref() {
        Some("full") => Variant::Full,
        Some("basic") => Variant::Basic,
        _ => Variant::LowPower,
    };
    let apb = apb_of(chip, name).expect("a USART is on an APB");
    variant_add(description, variant, apb, Series::U5, cx);
}

/// Add a USART of the STM32F3, with its TX and RX signals. Its kernel clock is
/// the PCLK of its APB, PCLK2 for USART1 and PCLK1 for the others (RM0316 rev
/// 10 section 9.2).
pub fn f3_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let variant = match description.variant.as_deref() {
        Some("usart") => Variant::F3Usart,
        Some("uart4") => Variant::F3Uart4,
        Some("uart5") => Variant::F3Uart5,
        other => panic!("{name} is no USART of the STM32F3: {other:?}"),
    };
    let apb = apb_of(chip, name).expect("a USART is on an APB");
    variant_add(description, variant, apb, Series::Plain, cx);
}

fn variant_add(
    description: &PeripheralDescription,
    variant: Variant,
    apb: Apb,
    series: Series,
    cx: &mut Context,
) {
    let name = &description.name;
    let tx_signal = cx.signal(&format!("{name}_TX"));
    let tx = cx.sim.driver_add(tx_signal, INTERNAL);
    let rx = cx.signal(&format!("{name}_RX"));
    let (rx, across) = if matches!(series, Series::Puya(..)) {
        let [tx_in, rx_in] =
            ["TX", "RX"].map(|pin| cx.signal(&input_signal(&format!("{name}_{pin}"))));
        (rx_in, Some((cx.sim.driver_add(rx, INTERNAL), tx_in)))
    } else {
        (rx, None)
    };
    let cts = cx.signal(&format!("{name}_CTS"));
    // The descriptions name the pin that RTS shares with DE, and CK.
    let is_u5 = matches!(series, Series::U5);
    let rts = match variant {
        _ if matches!(series, Series::Puya(..)) => "RTS",
        Variant::LowPower => "RTS_DE",
        _ if variant.f3() => "RTS",
        _ if is_u5 => "RTS_DE",
        _ => "RTS_DE_CK",
    };
    let rts_signal = cx.signal(&format!("{name}_{rts}"));
    let rts = cx.sim.driver_add(rts_signal, INTERNAL);
    let pins = Pins { tx, rx, across, cts, rts };
    let requests = Requests::add(name, cx);
    let &[irq] = description.interrupts.as_slice() else { panic!("a USART has one interrupt") };
    let mut regs = Regs::new(description, variant, cx.gate(name), irq, pins, requests);
    (regs.apb, regs.is_u5) = (apb, is_u5);
    if let Series::Puya(line, cr3_settles) = series {
        (regs.puya, regs.brr) = (Some(line), LPUART_BRR_MIN);
        regs.cr3_settles = cr3_settles;
    }
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

async fn behaviour(cx: Cx<Regs>) {
    join(join(transmit(&cx), receive(&cx)), cts_watch(&cx)).await;
}

/// Wait while data waits that CTS holds back: until a kernel edge sees CTS
/// low.
async fn clear_to_send(cx: &Cx<Regs>) {
    let (cts, tx) = cx.regs(|regs| (regs.pins.cts, regs.pins.tx));
    while cx.regs(|regs| regs.cr3 & CTSE != 0 && !regs.tx.is_empty()) {
        let (time, level) = cx.nets(|nets, clock| {
            let now = clock.time_of_edge(cx.now());
            (now, nets.level_before(cts, now))
        });
        if level == Level::Low {
            break;
        }
        if let Some(finding) = Finding::unclear_input(level, cts, time, "a USART's CTS") {
            cx.report(finding);
        }
        cx.drive(tx, cx.regs(|regs| regs.tx_at_rest()));
        sim::first([cx.changed(cts), cx.written()]).await;
        // The first edge after the change sees it.
        cx.clocks(1).await;
    }
}

/// Set CTSIF when CTS changes between known levels with CTSE.
async fn cts_watch(cx: &Cx<Regs>) {
    let cts = cx.regs(|regs| regs.pins.cts);
    loop {
        cx.changed(cts).await;
        let now = cx.now();
        cx.nets(|nets, clock| cx.regs(|regs| regs.cts_changes(nets, clock, now)));
    }
}

/// Wait for `cycles`. Returns `None` if UE is cleared before they are over,
/// which stops the transmitter that began in `epoch`.
async fn sending(cx: &Cx<Regs>, epoch: u64, cycles: u64) -> Option<()> {
    let end = cx.now() + cycles;
    while cx.now() < end {
        sim::first([cx.until(end), cx.written()]).await;
        still_sending(cx, epoch)?;
    }
    Some(())
}

/// `None` if UE was cleared since the transmitter began in `epoch`.
fn still_sending(cx: &Cx<Regs>, epoch: u64) -> Option<()> {
    cx.regs(|regs| regs.tx_epoch == epoch).then_some(())
}

/// Send the idle frame, if one is due, and the frames that are written.
/// Returns whether any was sent, or `None` if UE was cleared meanwhile.
async fn frames_send(cx: &Cx<Regs>, epoch: u64) -> Option<bool> {
    let tx = cx.regs(|regs| regs.pins.tx);
    // The bits sent so far in a run of frames, which an LPUART's bit
    // lengths follow.
    let mut sent_bits = 0;
    if cx.regs(|regs| std::mem::take(&mut regs.idle_frame)) {
        let timing = cx.regs(|regs| regs.bit_timing());
        let bits = 1 + timing.data_bits + timing.stop_bits;
        sending(cx, epoch, timing.advance(&mut sent_bits, bits)).await?;
    }
    let mut sent = false;
    loop {
        if cx.regs(|regs| regs.modes.sbkf) {
            let now = cx.now();
            sent = cx.regs(|regs| regs.data_sent(sent, now));
            puya::driver_enable(cx, epoch).await?;
            puya::break_send(cx, epoch, &mut sent_bits).await?;
            continue;
        }
        clear_to_send(cx).await;
        still_sending(cx, epoch)?;
        if cx.regs(|regs| !regs.tx.is_empty()) {
            puya::driver_enable(cx, epoch).await?;
        }
        let Some((byte, timing)) = cx.regs(Regs::load_shifter) else {
            cx.drive(tx, cx.regs(|regs| regs.tx_at_rest()));
            if cx.regs(|regs| regs.modes.is_driving) {
                let now = cx.now();
                sent = cx.regs(|regs| regs.data_sent(sent, now));
                puya::driver_disable(cx, epoch).await?;
                sent_bits = 0;
                continue;
            }
            return Some(sent);
        };
        cx.access(Regs::drive_requests);
        sent = true;
        let drive = |high| cx.drive(tx, cx.regs(|regs| regs.tx_drive(high)));
        drive(false);
        sending(cx, epoch, timing.advance(&mut sent_bits, 1)).await?;
        for index in 0..timing.data_bits {
            drive(byte >> index & 1 != 0);
            sending(cx, epoch, timing.advance(&mut sent_bits, 1)).await?;
        }
        drive(true);
        sending(cx, epoch, timing.advance(&mut sent_bits, timing.stop_bits)).await?;
    }
}

async fn transmit(cx: &Cx<Regs>) {
    loop {
        while cx.regs(|regs| !regs.idle_frame && regs.tx.is_empty() && !regs.modes.sbkf) {
            cx.written().await;
        }
        let epoch = cx.regs(|regs| regs.tx_epoch);
        clock_await(cx).await;
        if still_sending(cx, epoch).is_none() {
            continue;
        }
        let Some(sent) = frames_send(cx, epoch).await else { continue };
        let now = cx.now();
        let lingers = cx.access(|regs, bus| {
            regs.transmitter_idle(sent, now);
            regs.lingers = regs.works_in_stop();
            regs.tell_gate(bus);
            regs.lingers
        });
        if lingers {
            sim::first([cx.written(), cx.clocks(1)]).await;
            cx.access(|regs, bus| {
                regs.lingers = false;
                regs.tell_gate(bus);
            });
        }
    }
}

/// Wait for a start bit since the receiver started looking. Returns the pin
/// that it is on and its sample 1.
///
/// `idle` is when an idle frame after the last frame is decided, and the epoch
/// of the receiver that took that frame: see [`Samples::idle`].
async fn start_await(cx: &Cx<Regs>, mut idle: Option<(u64, u64)>) -> (NetId, u64) {
    loop {
        let (rx, now) = (cx.regs(|regs| regs.rx_pin()), cx.now());
        let found = cx.nets(|nets, clock| {
            cx.regs(|regs| regs.start_edge(nets, clock, clock.time_of_edge(now)))
        });
        if let Some(first) = found {
            return (rx, first);
        }
        let unclear = cx.nets(|nets, clock| cx.regs(|regs| regs.unclear_start(nets, clock, now)));
        if let Some(finding) = unclear {
            cx.report(finding);
        }
        if cx.regs(|regs| regs.puya.is_some()) {
            let due = cx.nets(|nets, clock| cx.regs(|regs| regs.idle_due(nets, clock, now)));
            frame_await(cx, rx, due).await;
            continue;
        }
        match idle {
            Some((epoch, _)) if cx.regs(|regs| regs.rx_epoch != epoch) => idle = None,
            Some((_, at)) if now >= at => {
                idle = None;
                if level_at(cx, rx, at) {
                    cx.regs(|regs| regs.idle_line(now));
                }
            }
            _ => frame_await(cx, rx, idle.map(|idle| idle.1)).await,
        }
    }
}

async fn receive(cx: &Cx<Regs>) {
    // When an idle frame after the last frame is decided, while the receiver
    // that took that frame is on: see [`Samples::idle`].
    let mut idle: Option<(u64, u64)> = None;
    loop {
        let (rx, first) = start_await(cx, idle.take()).await;
        cx.access(Regs::frame_begin);
        let (epoch, timing, low_power) =
            cx.regs(|regs| (regs.rx_epoch, regs.bit_timing(), regs.variant == Variant::LowPower));
        let samples = Samples { first, timing, low_power };
        let still_on = || cx.regs(|regs| regs.rx_epoch == epoch);

        cx.until(samples.at(0, 10)).await;
        if !still_on() {
            continue;
        }
        let Some(mut noise) = check_start(cx, rx, &samples) else { continue };
        cx.regs(|regs| {
            regs.busy = true;
            regs.modes.line_begins();
        });
        puya::start_wakes(cx, first + timing.bit / 256 * timing.kernel).await;

        let votes = samples.votes();
        let stop_bit = samples.stop_bit();
        let data_bits = timing.data_bits;
        let mut byte = 0u16;
        let mut stop = true;
        let mut aborted = false;
        for bit in (1..=data_bits).chain([stop_bit]) {
            cx.until(samples.at(bit, 10)).await;
            if !still_on() {
                aborted = true;
                break;
            }
            let highs = votes.iter().filter(|&&k| level_at(cx, rx, samples.at(bit, k))).count();
            noise |= highs != 0 && highs != votes.len();
            let high = 2 * highs > votes.len();
            if bit <= data_bits {
                byte |= u16::from(high) << (bit - 1);
            } else {
                stop = high;
            }
        }
        if aborted {
            continue;
        }
        let decided = samples.at(stop_bit, 10);
        cx.until(samples.delivery()).await;
        if !still_on() {
            continue;
        }
        let now = cx.now();
        let delivered = cx.access(|regs, bus| {
            regs.search_from = decided;
            regs.in_stop_mode = bus.shared::<Shared>().oscillators_stopped;
            regs.modes.quiet_from = Some(samples.end());
            regs.receive(byte, noise, !stop, now)
        });
        if delivered {
            idle = Some((epoch, samples.idle()));
        }
        cx.access(Regs::drive_requests);
    }
}

/// Wait for RX to change, or until the cycle `end`. If the receiver works in
/// Stop mode, let go of its clock until RX falls, and wait for the clock's next
/// edge then if it had stopped.
async fn frame_await(cx: &Cx<Regs>, rx: NetId, end: Option<u64>) {
    let (releases, is_puya) = cx.regs(|regs| (regs.receives_since.is_some(), regs.puya.is_some()));
    // What the last frame raised is requested from the next edge on.
    let end = if releases { Some(cx.now() + 1) } else { end };
    let changed = cx.changed(rx);
    // A write may select another pin.
    let written = is_puya.then(|| cx.written());
    let waits = [Some(changed), end.map(|end| cx.until(end)), written];
    if sim::first(waits.into_iter().flatten()).await.0 != 0 {
        if releases && end.is_some_and(|end| cx.now() >= end) {
            cx.access(|regs, bus| {
                regs.receives_since = None;
                regs.tell_gate(bus);
            });
        }
        return;
    }
    if cx.access(|_, bus| is_unclocked(bus)) {
        cx.access(Regs::frame_begin);
        cx.clocks(1).await;
    }
}

/// Wait for the clock's next edge if it is off, or starts, as a DMA writes
/// USART_TDR in Stop mode.
async fn clock_await(cx: &Cx<Regs>) {
    if cx.access(|_, bus| is_unclocked(bus)) {
        cx.clocks(1).await;
    }
}

/// Where a frame's samples are.
#[derive(Clone, Copy)]
struct Samples {
    /// Sample 1 of the start bit: the first edge that saw it low.
    first: u64,
    timing: BitTiming,
    low_power: bool,
}

impl Samples {
    /// The HCLK cycle of sample k of a bit, 1 to 16 with oversampling by 16.
    /// An LPUART's one sample is in the middle of the bit, whatever k.
    fn at(&self, bit: u64, k: u64) -> u64 {
        let kernel = if self.low_power {
            (2 * bit + 1) * self.timing.bit / 512
        } else {
            (16 * bit + k - 1) * self.timing.bit / 256 / 16
        };
        self.first + kernel * self.timing.kernel
    }

    /// The samples that vote on a bit's value.
    fn votes(&self) -> &'static [u64] {
        if self.low_power { &[10] } else { &[8, 9, 10] }
    }

    /// The cycle at which the frame reaches RDR: sample 10 of the stop bit,
    /// or the end of the first of two stop bits. An LPUART's comes at its
    /// stop bit's sample.
    fn delivery(&self) -> u64 {
        let timing = self.timing;
        if !self.low_power && timing.stop_bits == 2 {
            self.first + (timing.data_bits + 2) * timing.bit / 256 * timing.kernel
        } else {
            self.at(self.stop_bit(), 10)
        }
    }

    /// The cycle at which an idle frame that follows this frame at once would
    /// reach RDR, were it a frame.
    fn idle(&self) -> u64 {
        Samples { first: self.end(), ..*self }.delivery()
    }

    /// The cycle at which the frame ends.
    fn end(&self) -> u64 {
        let timing = self.timing;
        let bits = 1 + timing.data_bits + timing.stop_bits;
        self.first + bits * timing.bit / 256 * timing.kernel
    }

    /// The stop bit that is sampled. An LPUART with two stop bits samples
    /// only the second (RM0444 rev 6 section 34.4.6).
    fn stop_bit(&self) -> u64 {
        let first = self.timing.data_bits + 1;
        if self.low_power && self.timing.stop_bits == 2 { first + 1 } else { first }
    }
}

/// Check the start bit. Returns whether its samples disagreed, or None if
/// it is no start bit, and the receiver goes back to waiting.
fn check_start(cx: &Cx<Regs>, rx: NetId, samples: &Samples) -> Option<bool> {
    let decided = samples.at(0, 10);
    if samples.low_power {
        // RM0444 rev 6 section 34.4.6: "If the start sample is at '1', then
        // the noise error flag (NE) is set, then the start bit is discarded".
        if level_at(cx, rx, decided) {
            cx.regs(|regs| {
                regs.ne |= !regs.modes.rwu;
                regs.search_from = decided;
            });
            return None;
        }
        return Some(false);
    }
    let lows = |ks: [u64; 3]| ks.iter().filter(|&&k| !level_at(cx, rx, samples.at(0, k))).count();
    let (early, late) = (lows([3, 5, 7]), lows([8, 9, 10]));
    if early < 2 || late < 2 {
        cx.regs(|regs| regs.search_from = decided);
        return None;
    }
    Some(early < 3 || late < 3)
}

/// Whether RX was high just before `cycle`.
///
/// A floating line reads as low, but on hardware it would be noise. A line
/// nobody knows the level of reads as low too.
fn level_at(cx: &Cx<Regs>, rx: NetId, cycle: u64) -> bool {
    let (time, level) = cx.nets(|nets, clock| {
        let time = clock.time_of_edge(cycle);
        (time, nets.level_before(rx, time))
    });
    if let Some(finding) = Finding::unclear_input(level, rx, time, "a USART receiver") {
        cx.report(finding);
    }
    cx.regs(|regs| regs.received_level(level)) == Level::High
}

/// The pins of a USART, as the signals that the ports route.
#[derive(Clone, Copy)]
struct Pins {
    tx: DriverId,
    rx: NetId,
    /// Puya's: the driver on RX's pin and the level of TX's, which SWAP
    /// exchanges with `tx` and `rx`.
    across: Option<(DriverId, NetId)>,
    cts: NetId,
    /// RTS, which shares its pin with DE, and on some with CK.
    rts: DriverId,
}

/// How long a frame's bits are.
#[derive(Clone, Copy)]
struct BitTiming {
    /// The length of a bit in 1/256 kernel cycles.
    bit: u64,
    /// The prescaler's division factor.
    prescaler: u64,
    /// HCLK cycles per kernel cycle.
    kernel: u64,
    /// The bits of a word: 7, 8 or 9, the parity bit among them.
    data_bits: u64,
    stop_bits: u64,
}

impl BitTiming {
    /// The HCLK cycles that `bits` more bits take, after the `sent` bits of
    /// the run before them, which it counts on.
    fn advance(self, sent: &mut u64, bits: u64) -> u64 {
        let before = self.end(*sent);
        *sent += bits;
        (self.end(*sent) - before) * self.kernel
    }

    /// The kernel cycles from a run's first start bit to the end of its
    /// `n`-th bit: ⌊(2n - 1) × DIV / 512⌋ + ⌈⌊DIV / 256⌋ / 2⌉ prescaled
    /// cycles, with DIV the bit in 1/256 of them. Whole bits are n × DIV / 256.
    fn end(self, n: u64) -> u64 {
        if n == 0 {
            return 0;
        }
        let div = self.bit / self.prescaler;
        self.prescaler * ((2 * n - 1) * div / 512 + (div / 256).div_ceil(2))
    }
}

/// The registers and flags.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    variant: Variant,
    /// The STM32U5's, with USART_AUTOCR.
    is_u5: bool,
    /// Puya's LPUART: the line of EXTI that it wakes the chip through.
    puya: Option<DirectLine>,
    /// The cycles that LPUART_CR3 needs after a write, on Puya's, and the cycle
    /// at which the last write is over.
    cr3_settles: u64,
    cr3_settled_at: u64,
    modes: puya::Modes,
    /// Stop mode has stopped the chip, on Puya's.
    is_asleep: bool,
    apb: Apb,
    gate: Gate,
    /// What the gate was last told: see [`Regs::tell_gate`].
    told: Hold,
    /// Cycles of the USART's clock domain per kernel clock cycle, read from
    /// the clock tree when UE is set: HCLK cycles per PCLK cycle, or 1 on
    /// SYSCLK. The clock tree keeps it while UE is.
    apb_divider: u64,
    irq: u32,
    pins: Pins,
    /// Since when the receiver has needed its clock for a frame.
    receives_since: Option<Time>,
    /// The transmitter needs its clock for the edge from which it requests
    /// what it raised last.
    lingers: bool,
    /// What it does in Stop mode, as the gate was last told.
    in_stop: InStop,
    /// What RTS was last driven to.
    rts_driven: Drive,
    /// Up to which cycle CTS's changes have been seen.
    cts_seen: u64,
    requests: Requests,
    cr1: u32,
    cr2: u32,
    cr3: u32,
    brr: u32,
    presc: u32,
    tc: bool,
    ore: bool,
    ne: bool,
    fe: bool,
    pe: bool,
    idle: bool,
    ctsif: bool,
    busy: bool,
    /// The words that wait to be sent, in TDR or the TXFIFO.
    tx: VecDeque<u16>,
    /// The words that wait to be read, the first of them in RDR.
    rx: VecDeque<Received>,
    /// The [`LEVELS`] when they were last looked at.
    levels: u32,
    /// TXFECF has cleared TXFE since the TXFIFO was emptied.
    txfe_cleared: bool,
    /// The chip was in Stop mode as the last frame came.
    in_stop_mode: bool,
    /// The RXFIFO was filled in Stop mode, and no register accessed since.
    full_in_stop: bool,
    /// What was last written to TDR, for reading back.
    tdr_value: u32,
    /// What RDR holds, or held last.
    rdr: u32,
    /// The transmitter is sending an idle frame or a data frame.
    tx_busy: bool,
    /// An idle frame is due: the transmitter was just enabled.
    idle_frame: bool,
    /// Counts the times the receiver was disabled, so that a frame being
    /// received then is dropped.
    rx_epoch: u64,
    /// Counts the times that clearing UE stopped the transmitter.
    tx_epoch: u64,
    /// The receiver looks for a falling edge from this cycle on.
    search_from: u64,
    /// The cycle at which each flag was last set.
    raised_at: [u64; 14],
}

impl Regs {
    fn new(
        description: &PeripheralDescription,
        variant: Variant,
        gate: Gate,
        irq: u32,
        pins: Pins,
        requests: Requests,
    ) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            variant,
            is_u5: false,
            puya: None,
            cr3_settles: 0,
            cr3_settled_at: 0,
            modes: puya::Modes::default(),
            is_asleep: false,
            apb: Apb::One,
            gate,
            told: Hold::Idle,
            receives_since: None,
            lingers: false,
            in_stop: InStop::default(),
            apb_divider: 1,
            irq,
            pins,
            rts_driven: Drive::HighZ,
            cts_seen: 0,
            requests,
            cr1: 0,
            cr2: 0,
            cr3: 0,
            brr: 0,
            presc: 0,
            // ISR reset value 0x0000_00C0: TXE and TC.
            levels: TXE,
            tc: true,
            ore: false,
            ne: false,
            fe: false,
            pe: false,
            idle: false,
            ctsif: false,
            busy: false,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            txfe_cleared: false,
            in_stop_mode: false,
            full_in_stop: false,
            tdr_value: 0,
            rdr: 0,
            tx_busy: false,
            idle_frame: false,
            rx_epoch: 0,
            tx_epoch: 0,
            search_from: 0,
            raised_at: [0; 14],
        }
    }

    fn transmitter_on(&self) -> bool {
        self.cr1 & (UE | TE) == UE | TE
    }

    fn receiver_on(&self) -> bool {
        self.cr1 & (UE | RE) == UE | RE
    }

    fn raise(&mut self, flag: Flag, cycle: u64) {
        self.raised_at[flag as usize] = cycle;
    }

    fn stop_bits(&self) -> u64 {
        if self.cr2 & STOP == STOP_2 { 2 } else { 1 }
    }

    /// The prescaler's division factor (RM0490 rev 6 section 26.8.14).
    fn prescaler(&self) -> u64 {
        match self.presc & 0xF {
            0 => 1,
            n @ 1..=6 => 2 * u64::from(n),
            7 => 16,
            n @ 8..=11 => 1 << (n - 3),
            // "Remaining combinations: Reserved": divided by 256.
            _ => 256,
        }
    }

    /// The length of a bit in 1/256 kernel cycles: USARTDIV × prescaler
    /// kernel cycles for a USART with oversampling by 16 (RM0490 rev 6
    /// section 26.5.7), LPUARTDIV × prescaler / 256 for an LPUART (RM0444
    /// rev 6 section 34.4.7).
    fn bit_256ths(&self) -> u64 {
        let div = u64::from(self.brr) * self.prescaler();
        if self.variant == Variant::LowPower { div } else { 256 * div }
    }

    fn bit_timing(&self) -> BitTiming {
        BitTiming {
            bit: self.bit_256ths(),
            prescaler: self.prescaler(),
            kernel: self.apb_divider,
            data_bits: self.data_bits(),
            stop_bits: self.stop_bits(),
        }
    }

    /// The bits of a word, as M selects them (RM0444 rev 6 section 33.8.1).
    fn data_bits(&self) -> u64 {
        match self.cr1 & (M1 | M0) {
            M0 => 9,
            M1 => 7,
            _ => 8,
        }
    }

    /// The word that a frame carries for `value`, written to TDR: its data
    /// bits, with the parity bit in the highest of them if PCE is set.
    ///
    /// RM0444 rev 6 section 33.5.12: "the MSB bit of the data written in the
    /// data register is transmitted but is changed by the parity bit", which
    /// makes the ones of the word even, or odd with PS.
    fn frame_word(&self, value: u16) -> u16 {
        let bits = self.data_bits();
        let word = value & ((1 << bits) - 1);
        if self.cr1 & PCE == 0 {
            return word;
        }
        let msb = 1 << (bits - 1);
        let data = word & !msb;
        let odd = data.count_ones() % 2 == 1;
        if odd != (self.cr1 & PS != 0) { data | msb } else { data }
    }

    /// Whether `word`, received, fails its parity check with PCE set.
    fn parity_error(&self, word: u16) -> bool {
        let odd = word.count_ones() % 2 == 1;
        self.cr1 & PCE != 0 && odd != (self.cr1 & PS != 0)
    }

    // ---- what the transmitter and receiver do ----

    /// Move the next word in TDR or the TXFIFO to the shift register, which
    /// sets TXE. Returns it with the frame's timing.
    fn load_shifter(&mut self) -> Option<(u16, BitTiming)> {
        let value = self.tx.pop_front()?;
        let byte = self.in_line_order(self.frame_word(value));
        self.tx_busy = true;
        Some((byte, self.bit_timing()))
    }

    /// The transmitter has nothing more to send.
    fn transmitter_idle(&mut self, sent: bool, cycle: u64) {
        self.tx_busy = false;
        if sent {
            self.tc = true;
            self.raise(Flag::Tc, cycle);
        }
    }

    /// Sample 1 of a start bit: the first edge after RX fell, if it fell
    /// since the receiver started looking, by `now`, and the receiver is on.
    /// The edge before has to see it high.
    fn start_edge(&self, nets: &Nets, clock: &Clock, now: Time) -> Option<u64> {
        if !self.receiver_on() {
            return None;
        }
        let rx = self.rx_pin();
        let level = |level| self.received_level(level);
        let last = nets.changes_in(rx, ..=now).next_back()?;
        let edge = clock.edge_at_or_after(last.time + Time::from_ps(1));
        let fell = (level(last.from), level(last.to)) == (Level::High, Level::Low);
        // While the clock is stopped, RX can rise and fall between two edges,
        // which both see it low.
        let before = || nets.level_before(rx, clock.time_of_edge(edge.saturating_sub(1)));
        (fell && edge >= self.search_from && level(before()) == Level::High).then_some(edge)
    }

    /// Take a frame's word, with its errors, at `cycle`. Returns whether RXNE
    /// is set after it, as it stays with an overrun.
    fn receive(&mut self, word: u16, noise: bool, frame_error: bool, cycle: u64) -> bool {
        self.busy = false;
        let word = self.in_line_order(word);
        if self.puya.is_some() && !self.word_taken(word, cycle) {
            return false;
        }
        if self.rx.len() == self.rx_capacity() && self.cr3 & puya::OVRDIS != 0 {
            // PY32F032 Reference Manual (Chinese) V0.3 section 29.4.3: "The new
            // data overwrites the contents of LPUART_RDR".
            self.rx.clear();
        }
        if self.rx.len() == self.rx_capacity() {
            self.ore = true;
            self.raise(Flag::Ore, cycle);
            return true;
        }
        let parity_error = self.parity_error(word);
        self.rx.push_back(Received { word, noise, frame_error, parity_error });
        if self.rx.len() == 1 {
            self.rdr_load(cycle);
        }
        if self.in_stop_mode && self.fills_in_stop() {
            self.full_in_stop = true;
            self.raise(Flag::Rxff, cycle);
        }
        if !self.rx.is_empty() {
            self.wake_event(puya::WUS_RXNE, cycle);
        }
        !self.rx.is_empty()
    }

    /// The first word that waits reaches RDR at `cycle`, with its errors.
    fn rdr_load(&mut self, cycle: u64) {
        while let Some(&received) = self.rx.front() {
            self.ne |= received.noise;
            if received.frame_error {
                self.fe = true;
                self.raise(Flag::Fe, cycle);
            }
            if received.parity_error {
                self.pe = true;
                self.raise(Flag::Pe, cycle);
            }
            // Section 26.8.3, DDRE = 0: "The corresponding error flag is set
            // but RXNE is kept 0 preventing from overrun. As a consequence, the
            // DMA request is not asserted, so the erroneous data is not
            // transferred".
            if self.cr3 & DMAR == 0 || self.cr3 & puya::DDRE != 0 || !received.is_erroneous() {
                // RM0444 rev 6 section 33.8.12: "When receiving with the parity
                // enabled, the value read in the MSB bit is the received parity
                // bit."
                self.rdr = u32::from(received.word);
                return;
            }
            self.rx.pop_front();
        }
    }

    /// An idle frame was received at `cycle`.
    fn idle_line(&mut self, cycle: u64) {
        self.idle = true;
        self.raise(Flag::Idle, cycle);
    }

    /// The DMA requests whose level changed since they were last driven,
    /// with their new drives: TXE with DMAT, and RXNE with DMAR.
    fn request_changes(&mut self) -> Vec<(DriverId, Drive)> {
        let (txe, rxne) = (self.levels & TXE != 0, self.levels & RXNE != 0);
        let rxne = rxne && !self.is_dma_masked();
        self.requests.changes([txe && self.cr3 & DMAT != 0, rxne && self.cr3 & DMAR != 0])
    }

    // ---- registers ----

    /// What USART_ISR reads as.
    ///
    /// Sources disagree on REACK of a USART with the basic feature set. RM0490
    /// rev 6 section 26.8.10 has it reserved where wake-up from Stop is not
    /// supported. ST's HAL waits for it on every USART in HAL_UART_Init, which
    /// would never return on USART2 without it. The model sets it.
    // TODO: measure on hardware: REACK of a basic USART.
    fn isr(&self) -> u32 {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        bit(self.pe, PE)
            | bit(self.idle, IDLE)
            | bit(self.fe, FE)
            | bit(self.ne, NE)
            | bit(self.ore, ORE)
            | bit(self.tc, TC)
            | self.levels_now()
            | bit(self.ctsif, CTSIF)
            | bit(self.busy && !self.modes.rwu, BUSY)
            | self.modes.flags()
            | bit(self.transmitter_on(), TEACK)
            | bit(self.receiver_on(), REACK)
            | bit(self.puya.is_some(), PUYA_ISR_RESERVED)
    }

    /// The flags after UE is cleared: "all the USART_ISR status flags are
    /// reset" (RM0490 rev 6 section 26.8.1), to their reset values.
    fn flags_reset(&mut self) {
        (self.tc, self.ore, self.ne, self.fe, self.busy) = (true, false, false, false, false);
        (self.pe, self.idle, self.ctsif) = (false, false, false);
        (self.txfe_cleared, self.full_in_stop) = (false, false);
        self.modes = puya::Modes::default();
        self.tx.clear();
        self.rx.clear();
    }

    /// Check that CR1 may be set to `value`.
    fn cr1_check(&self, value: u32) -> Result<(), PeripheralFault> {
        if self.variant == Variant::LowPower && value & LPUART_CR1_RESERVED != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of LPUART_CR1" });
        }
        if !self.has_fifos() && value & CR1_FIFO != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "a reserved bit of USART_CR1 (this instance has no FIFOs)",
            });
        }
        if value & UESM != 0 && !self.is_u5 && self.puya.is_none() {
            return Err(PeripheralFault::Unmodelled {
                what: "USART wake-up from Stop mode (UESM)",
            });
        }
        let others = value & !if self.puya.is_some() { puya::CR1_PUYA } else { 0 };
        if let Some(&(_, what)) = CR1_UNMODELLED.iter().find(|&&(bits, _)| others & bits != 0) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        debug_assert_eq!(others & !CR1_MODELLED, 0);
        if value & (M1 | M0) == M1 | M0 {
            // RM0444 rev 6 section 33.8.1 gives M[1:0] = 11 no meaning.
            return Err(PeripheralFault::Unmodelled {
                what: "a reserved USART word length (M1 and M0 set)",
            });
        }
        self.puya_enable_check(value)?;
        // TODO: measure on hardware: whether a write that clears UE and these
        // together changes them (the model: yes. The manuals: they "can only be
        // written when the USART is disabled"). The next write settles it.
        if value & UE == 0 {
            return Ok(());
        }
        self.while_disabled(
            self.cr1 & FORMAT,
            value & FORMAT,
            "changing USART_CR1's M, PCE or PS while UE is set",
        )?;
        self.while_disabled(
            self.cr1 & FIFOEN,
            value & FIFOEN,
            "changing USART_CR1's FIFOEN while UE is set",
        )
    }

    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr1_check(value)?;
        let (was_sending, was_receiving) = (self.transmitter_on(), self.receiver_on());
        let old = std::mem::replace(&mut self.cr1, value);
        let (sending, receiving) = (self.transmitter_on(), self.receiver_on());
        if let Err(fault) = self.brr_check(sending && !was_sending, sending || receiving) {
            self.cr1 = old;
            return Err(fault);
        }
        if was_sending && !sending {
            // RM0456 rev 7 section 66.8.1: with UE cleared, "the USART
            // prescalers and outputs are stopped immediately, and all current
            // operations are discarded".
            let is_discarded = value & UE == 0;
            if !is_discarded && self.is_sending() {
                self.cr1 = old;
                return Err(PeripheralFault::Unmodelled {
                    what: "disabling the USART transmitter while it is sending",
                });
            }
            if is_discarded {
                self.tx_epoch += 1;
                (self.tx_busy, self.idle_frame, self.lingers) = (false, false, false);
            }
            // The pin goes back to the port's configuration, and "if TE
            // bit is reset and no transmission is on going, the TC bit is
            // set immediately".
            cx.drive(self.pins.tx, Drive::HighZ);
            if !self.tc {
                self.tc = true;
                self.raise(Flag::Tc, cx.cycle);
            }
        }
        if !was_sending && sending {
            cx.drive(self.pins.tx, self.tx_at_rest());
            self.idle_frame = true;
            self.tx_busy = true;
        }
        if was_receiving && !receiving {
            self.rx_epoch += 1;
            self.busy = false;
        }
        if receiving && !was_receiving {
            // "Receiver is enabled and begins searching for a start bit".
            self.search_from = cx.cycle;
            self.modes.receiver_starts(cx.cycle);
        }
        if old & UE != 0 && value & UE == 0 {
            self.flags_reset();
        }
        if value & puya::MME == 0 {
            // Section 29.4.1, MME: "0: the receiver is in active mode".
            self.modes.rwu = false;
        }
        if value & UESM == 0 {
            // Section 29.4.6, WUF: "cleared too as UESM is cleared".
            self.modes.wuf = false;
        }
        if (old ^ value) & UE != 0 {
            let shared = cx.shared_mut::<Shared>();
            shared.clocks.pclk_hold(value & UE != 0);
            // A USART on SYSCLK counts each cycle of its clock domain.
            self.apb_divider = match shared.gates.on_own_clock(self.gate) {
                true => 1,
                false => shared.clocks.divider(self.apb),
            };
        }
        Ok(())
    }

    /// Whether BRR allows the transmitter or receiver to be on, and the
    /// transmitter to start.
    fn brr_check(&self, starting: bool, on: bool) -> Result<(), PeripheralFault> {
        if self.variant != Variant::LowPower {
            if on && self.brr < 16 {
                return Err(PeripheralFault::Unmodelled {
                    what: "a USART with USARTDIV below 16 (RM0490 rev 6 section 26.5.7)",
                });
            }
            return Ok(());
        }
        if on && self.brr < LPUART_BRR_MIN {
            // RM0444 rev 6 section 34.7.5: "It is forbidden to write values
            // lower than 0x300 in the LPUART_BRR register."
            return Err(PeripheralFault::Unmodelled {
                what: "an LPUART with LPUART_BRR below 0x300 (RM0444 rev 6 section 34.7.5)",
            });
        }
        // Puya names no such erratum, and has 9600 baud from the LSE at 0x369
        // (PY32F032 Reference Manual (Chinese) V0.3 table 29-1).
        let has_erratum = self.puya.is_none();
        if has_erratum && starting && (0x300..0x400).contains(&self.brr) && self.brr & 0xFF != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "an LPUART transmitter with LPUART_BRR between 0x300 and 0x400 and not a \
                       multiple of 0x100 (errata ES0418 rev 6 2.13.1 and ES0587 rev 6 2.17.1)",
            });
        }
        Ok(())
    }

    /// LPUART_ICR's bits, those of USART_ICR on an STM32F3 instance, or those
    /// that USART_ICR has on some instance of the others.
    fn icr_bits(&self) -> u32 {
        let bits = match self.variant {
            Variant::LowPower => LPUART_ICR_BITS,
            Variant::F3Usart => F3_ICR_BITS,
            Variant::F3Uart4 | Variant::F3Uart5 => F3_UART_ICR_BITS,
            Variant::Full | Variant::Basic => ICR_BITS,
        };
        if self.is_u5 { bits & !WUCF } else { bits }
    }

    /// Whether the instance has the FIFOs. Puya's LPUART has their bits
    /// reserved (PY32F032 Reference Manual (Chinese) V0.3 section 29.4.1).
    fn has_fifos(&self) -> bool {
        match self.variant {
            Variant::Full => true,
            Variant::LowPower => self.puya.is_none(),
            Variant::Basic => self.is_u5,
            Variant::F3Usart | Variant::F3Uart4 | Variant::F3Uart5 => false,
        }
    }

    /// Whether the instance has USART_PRESC, which the STM32F3's lack.
    fn has_presc(&self) -> bool {
        !self.variant.f3()
    }

    /// Whether the instance has GTPR and RTOR, which the LPUART lacks.
    fn has_gtpr(&self) -> bool {
        self.variant != Variant::LowPower
    }

    /// Check that STOP is one of the lengths modelled in `cr2`.
    fn stop_check(&self, cr2: u32) -> Result<(), PeripheralFault> {
        let what = if matches!(cr2 & STOP, STOP_1 | STOP_2) {
            return Ok(());
        } else if self.puya.is_some() {
            "a reserved number of stop bits in LPUART_CR2"
        } else {
            "USART 0.5 or 1.5 stop bits (smartcard mode)"
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// Registers and fields that can only be written while UE is clear.
    fn while_disabled(
        &self,
        old: u32,
        new: u32,
        what: &'static str,
    ) -> Result<(), PeripheralFault> {
        if self.cr1 & UE != 0 && old != new {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    fn access_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a USART with its clock disabled in RCC",
            });
        }
        Ok(())
    }

    /// Tell the gate what closing it would do to the USART now, if that
    /// changed.
    fn tell_gate(&mut self, cx: &mut BusCx) {
        let sending = self.is_sending();
        let hold = if self.cr1 & UE != 0 && self.cr3 & CTSE != 0 {
            Hold::Unstoppable("stopping the clock of a USART with CTSE set")
        } else if !sending && !self.receiver_on() {
            Hold::Idle
        } else if self.apb_divider > 1 {
            Hold::Unstoppable(USART_ON_DIVIDED_PCLK)
        } else {
            Hold::Working(if self.variant == Variant::LowPower { "an LPUART" } else { "a USART" })
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
        self.clock_ask(cx);
    }

    /// Whether it works in Stop mode: with UESM (RM0456 rev 7 section 66.5.22).
    fn works_in_stop(&self) -> bool {
        self.cr1 & (UE | UESM) == UE | UESM
    }

    /// Whether the transmitter is at work, or has something to send.
    fn is_sending(&self) -> bool {
        self.tx_busy || !self.tx.is_empty() || self.modes.sbkf
    }

    /// Whether the transmitter or the receiver is at work on a frame.
    fn is_busy(&self) -> bool {
        self.is_sending() || self.lingers || self.receives_since.is_some()
    }

    /// RX fell, so the receiver needs its clock until it knows what follows.
    fn frame_begin(&mut self, cx: &mut BusCx) {
        if self.receives_since.is_none() && self.works_in_stop() {
            self.receives_since = Some(cx.time());
            self.tell_gate(cx);
        }
    }

    /// Tell the gate whether the USART works in Stop mode, and needs its clock.
    fn clock_ask(&mut self, cx: &mut BusCx) {
        let works = self.works_in_stop();
        let since = self.in_stop.asks.or(self.receives_since).unwrap_or(cx.time());
        let told = InStop {
            works,
            counts: works && self.receiver_on() && self.cr1 & IDLEIE != 0,
            asks: (works && self.is_busy()).then_some(since),
            asks_bus: None,
        };
        gate::in_stop_tell(self.gate, &mut self.in_stop, told, cx);
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let on = |set: bool, enabled: bool, flag: Flag| {
            set && enabled && self.raised_at[flag as usize] < cycle
        };
        let cr1 = |bits: u32| self.cr1 & bits != 0;
        if self.is_asleep {
            let wakes = on(self.levels & RXNE != 0, cr1(RXNEIE), Flag::Rxne);
            let wakes = wakes || on(self.modes.wuf, self.cr3 & puya::WUFIE != 0, Flag::Wuf);
            return if wakes { 1 << self.irq } else { 0 };
        }
        let eie = self.cr3 & EIE != 0;
        let cr3 = |bits: u32| self.cr3 & bits != 0;
        let level = |bit: u32| self.levels & bit != 0;
        let requested = on(level(TXE), cr1(TXEIE), Flag::Txe)
            || on(level(TXFE), cr1(TXFEIE), Flag::Txfe)
            || on(level(TXFT), cr3(TXFTIE), Flag::Txft)
            || on(level(RXFT), cr3(RXFTIE), Flag::Rxft)
            || on(level(RXFF) || self.full_in_stop, cr1(RXFFIE), Flag::Rxff)
            || on(self.tc, cr1(TCIE), Flag::Tc)
            || on(level(RXNE), cr1(RXNEIE), Flag::Rxne)
            || on(self.ore, cr1(RXNEIE) || eie, Flag::Ore)
            || on(self.fe, eie, Flag::Fe)
            || on(self.pe, cr1(PEIE), Flag::Pe)
            || on(self.idle, cr1(IDLEIE), Flag::Idle)
            || on(self.ctsif, cr3(CTSIE), Flag::Cts)
            || on(self.modes.cmf, cr1(puya::CMIE), Flag::Cmf)
            || on(self.modes.wuf, cr3(puya::WUFIE), Flag::Wuf);
        if requested { 1 << self.irq } else { 0 }
    }
}

impl Regs {
    fn register_read(&mut self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.access_check(cx)?;
        self.full_in_stop = false;
        Ok(match addr - self.base {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::CR3 => self.cr3,
            reg::BRR => self.brr,
            reg::GTPR | reg::RTOR if self.has_gtpr() => 0,
            reg::RQR | reg::ICR => 0,
            reg::ISR => {
                // CTS, an inverted copy of the pin, as CTSE reads it.
                let time = cx.clock.time_of_edge(cx.cycle);
                let low = cx.nets.level_before(self.pins.cts, time) == Level::Low;
                self.isr() | if self.cr3 & CTSE != 0 && low { CTS } else { 0 }
            }
            reg::RDR => {
                let word = self.rdr;
                if self.rx.pop_front().is_some() {
                    self.rdr_load(cx.cycle);
                }
                word
            }
            reg::TDR => self.tdr_value,
            reg::PRESC if self.has_presc() => self.presc,
            reg::AUTOCR if self.is_u5 => AUTOCR_RESET,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    #[expect(clippy::too_many_lines, reason = "one match over the USART's registers")]
    fn register_write(
        &mut self,
        addr: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.access_check(cx)?;
        self.full_in_stop = false;
        match addr - self.base {
            reg::CR1 => self.cr1_write(value, cx)?,
            reg::CR2 if self.puya.is_some() => self.puya_cr2_write(value, cx)?,
            reg::CR2 => {
                if value & !STOP != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "this USART_CR2 setting (only STOP is modelled)",
                    });
                }
                self.stop_check(value)?;
                self.while_disabled(self.cr2, value, "changing USART_CR2 while UE is set")?;
                self.cr2 = value;
            }
            reg::CR3 => {
                let value = if self.is_u5 { value & !U5_WUS } else { value };
                let puya = if self.puya.is_some() { puya::CR3_PUYA } else { 0 };
                if value & puya & puya::WUS == puya::WUS_RESERVED {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved wake-up source of an LPUART (WUS)",
                    });
                }
                if value & !(CR3_MODELLED | puya) != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "this USART_CR3 setting (only EIE, DMAR, DMAT, RTSE, CTSE, CTSIE \
                               and the FIFOs' are modelled)",
                    });
                }
                self.cr3_fifo_check(value)?;
                let flow = RTSE | CTSE | CTSIE;
                if matches!(self.variant, Variant::F3Uart4 | Variant::F3Uart5) && value & flow != 0
                {
                    // RM0316 rev 10 table 160: UART4 and UART5 have no flow
                    // control.
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of USART_CR3 (UART4 and UART5 have no flow control)",
                    });
                }
                self.while_disabled(
                    self.cr3 & (RTSE | CTSE),
                    value & (RTSE | CTSE),
                    "changing USART_CR3's RTSE or CTSE while UE is set",
                )?;
                self.while_disabled(
                    self.cr3 & puya & !puya::WUFIE,
                    value & puya & !puya::WUFIE,
                    "changing a bit of LPUART_CR3 while UE is set that needs it clear",
                )?;
                if cx.cycle < self.cr3_settled_at {
                    let by = "a write of LPUART_CR3 too soon after the last";
                    cx.report(Finding::busy(cx.time(), by));
                }
                self.cr3_settled_at = cx.cycle + self.cr3_settles;
                if value & !self.cr3 & CTSE != 0 {
                    self.cts_seen = cx.cycle;
                }
                if self.variant == Variant::F3Uart5 && value & (DMAR | DMAT) != 0 {
                    // RM0316 rev 10 table 160: UART5 has no DMA.
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of USART_CR3 (UART5 has no DMA)",
                    });
                }
                self.cr3 = value;
            }
            reg::BRR => {
                let value =
                    value & if self.variant == Variant::LowPower { 0xF_FFFF } else { 0xFFFF };
                self.while_disabled(self.brr, value, "changing USART_BRR while UE is set")?;
                self.brr = value;
            }
            reg::GTPR | reg::RTOR if self.has_gtpr() => {
                if value != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "USART guard time, IrDA prescaler or receiver timeout",
                    });
                }
            }
            reg::RQR if self.puya.is_some() => self.puya_request(value)?,
            reg::RQR => {
                let modelled = if self.cr1 & FIFOEN != 0 { RXFRQ | TXFRQ } else { RXFRQ };
                if value & !modelled != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "this USART_RQR request (only RXFRQ, and TXFRQ with the FIFOs, are \
                               modelled)",
                    });
                }
                if value & RXFRQ != 0 {
                    self.rx.clear();
                }
                if value & TXFRQ != 0 {
                    self.tx.clear();
                    self.txfe_cleared = false;
                }
            }
            // Read-only.
            reg::ISR | reg::RDR => {}
            reg::ICR => {
                let ignored = if self.puya.is_some() { 0 } else { NOT_CLEARED };
                if value & !(self.icr_bits() | ignored) != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of USART_ICR",
                    });
                }
                let value = value & self.icr_bits();
                self.txfe_cleared |= value & TXFECF != 0 && self.tx.is_empty();
                self.pe &= value & PE == 0;
                self.idle &= value & IDLE == 0;
                self.ctsif &= value & CTSIF == 0;
                self.fe &= value & FE == 0;
                self.ne &= value & NE == 0;
                self.ore &= value & ORE == 0;
                self.tc &= value & TC == 0;
                self.modes.clear(value);
            }
            reg::TDR => {
                if !self.transmitter_on() {
                    return Err(PeripheralFault::Unmodelled {
                        what: "writing USART_TDR while the transmitter is disabled",
                    });
                }
                if self.levels_now() & TXE == 0 {
                    // "This register must be written only when TXE/TXFNF = 1."
                    return Err(PeripheralFault::Unmodelled {
                        what: "writing USART_TDR while TXE is clear",
                    });
                }
                self.tdr_value = value & 0x1FF;
                self.tx.push_back(value as u16 & 0x1FF);
                self.txfe_cleared = false;
                self.tc = false;
            }
            reg::PRESC if self.has_presc() => {
                if self.variant == Variant::Basic && !self.is_u5 && value != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the prescaler of a USART with the basic feature set",
                    });
                }
                let value = value & 0xF;
                self.while_disabled(self.presc, value, "changing USART_PRESC while UE is set")?;
                self.presc = value;
            }
            reg::AUTOCR if self.is_u5 => {
                if value != AUTOCR_RESET {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the autonomous mode of a USART (USART_AUTOCR)",
                    });
                }
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Regs {
    /// Raise the flags that follow what waits, drive the DMA requests and RTS
    /// that changed, and tell the gate.
    fn drive_requests(&mut self, cx: &mut BusCx) {
        self.levels_raise(cx.cycle);
        for (driver, drive) in self.request_changes() {
            cx.drive(driver, drive);
        }
        let rts = self.rts();
        if rts != self.rts_driven {
            self.rts_driven = rts;
            cx.drive(self.pins.rts, rts);
        }
        if let Some(mut line) = self.puya {
            line.follow(self.interrupts(u64::MAX) != 0, cx);
            self.puya = Some(line);
        }
        self.tell_gate(cx);
    }

    /// What Stop mode does to Puya's LPUART: PY32F032 Reference Manual
    /// (Chinese) V0.3 section 29.2.13.
    fn puya_stop_check(&self, line: DirectLine, cx: &BusCx) -> Result<(), PeripheralFault> {
        let kernel = cx.shared::<Shared>().gates.kernel(self.gate);
        let has_interrupt = self.cr1 & RXNEIE != 0 || self.cr3 & puya::WUFIE != 0;
        let what = if !self.works_in_stop() {
            return Ok(());
        } else if !matches!(kernel, Some(Kernel::Own(_))) {
            "Stop mode with an LPUART's UESM set and PCLK or SYSCLK as its clock"
        } else if self.is_sending() || self.busy {
            "Stop mode with an LPUART's UESM set during a frame"
        } else if let Some(what) = self.stop_in_mute_mode() {
            what
        } else if self.cr3 & DMAR != 0 {
            "Stop mode with an LPUART's UESM and DMAR set"
        } else if self.receiver_on() && has_interrupt && !line.wakes(cx) {
            "Stop mode with an LPUART's interrupt on and its line of EXTI masked in EXTI_IMR and \
             EXTI_EMR, so that it does not wake the chip"
        } else {
            return Ok(());
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// What RTS is: with RTSE and UE, low while the receiver is on and has
    /// room for a word, and high otherwise. Without, the port has the pin.
    fn rts(&self) -> Drive {
        if self.cr3 & puya::DEM != 0 {
            return self.driver_enable_level();
        }
        let is_ready = self.receiver_on() && self.rx.len() < self.rx_capacity();
        match (self.cr1 & UE != 0 && self.cr3 & RTSE != 0, is_ready) {
            (false, _) => Drive::HighZ,
            (true, true) => Drive::Low,
            (true, false) => Drive::High,
        }
    }

    /// Set CTSIF if CTS has changed between known levels since the last call,
    /// with UE and CTSE.
    fn cts_changes(&mut self, nets: &Nets, clock: &Clock, now: u64) {
        let [from, to] = [self.cts_seen, now].map(|cycle| clock.time_of_edge(cycle));
        let known = |level: Level| matches!(level, Level::Low | Level::High);
        let mut changes =
            nets.changes_in(self.pins.cts, (Bound::Excluded(from), Bound::Included(to)));
        let changed = changes.any(|change| known(change.from) && known(change.to));
        self.cts_seen = now;
        if changed && self.cr1 & UE != 0 && self.cr3 & CTSE != 0 {
            self.ctsif = true;
            self.raise(Flag::Cts, now);
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let word = Word::of(addr, size);
        let value = self.register_read(word.addr, cx).map(|value| word.read(value));
        self.drive_requests(cx);
        value
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate.kernel_check(cx)?;
        let word = Word::of(addr, size);
        let reserved = if word.addr - self.base == reg::ICR { !self.icr_bits() } else { 0 };
        let written = self.register_write(word.addr, word.written_but(value, reserved), cx);
        self.drive_requests(cx);
        written
    }
}

/// Each access drives the DMA requests that it changes. A byte or half-word
/// access is the word that the APB bridge makes of it.
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let works = self.works_in_stop();
        if let Some(line) = self.puya {
            self.is_asleep = mode.is_some();
            // "An idle frame is not detected in low-power mode" (section
            // 29.2.13.2).
            self.modes.quiet_from = None;
            if self.is_asleep {
                self.puya_stop_check(line, cx)?;
            }
        }
        if mode.is_some() && cx.shared::<Shared>().standby.is_none() && self.receiver_on() && !works
        {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with the receiver on, whose clock it stops",
            });
        }
        let watching = self.cr1 & UE != 0 && self.cr3 & CTSE != 0;
        if mode.is_some() && cx.shared::<Shared>().standby.is_none() && watching {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with CTSE set, which watches CTS with the clock that it stops",
            });
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        if self.is_u5 {
            shared.gates.in_stop_set(self.gate, InStop::default());
        }
        if self.cr1 & UE != 0 {
            shared.clocks.pclk_hold(false);
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32c0"))]
mod fifo_tests;
#[cfg(all(test, feature = "stm32g0"))]
mod g0_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod gate_tests;
#[cfg(all(test, feature = "stm32g0"))]
mod lpuart_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod tests;
#[cfg(all(test, feature = "stm32u5"))]
mod u5_tests;
