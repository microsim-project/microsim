//! The USART with one status register, as on the STM32F4 and Puya's PY32F0.
//!
//! The sections cited are those of the PY32F030 Reference Manual V1.6, unless
//! they name RM0383, the STM32F411's manual. Its chapter 19, in rev 4, says the
//! same but for what follows. What a series has of its own is in [`Traits`].
//!
//! # The STM32F4
//!
//! - Its USARTs are on two buses, and each counts the PCLK of its own: from
//!   0x4001_0000 on PCLK2 (RM0383 table 1).
//! - "When TE is set, there is a 1 bit-time delay before the transmission
//!   starts" (section 19.6.4), which goes before the idle frame.
//! - OVER8 is in USART_CR1. With it, USARTDIV has its fraction in the low three
//!   bits of USART_BRR (section 19.3.4).
//! - With ONEBIT, NE is never set. Section 19.3.3 also has a bit be "a single
//!   sample in the center" then, but on an STM32F411RET6 it is the majority of
//!   its three samples all the same.
//! - RXNE and the errors rise at the end of the stop bit, and not at its 10th
//!   sample: 10.0 to 10.07 bits after the edge of the start bit on that chip,
//!   with OVER8 too. RTS rises before that, and so does ORE, both as the last
//!   data bit ends in the model: 8.1 to 9.1 and 8.3 to 9.2 bits after that edge
//!   on the chip. RTS falls again after an overrun as the stop bit ends, 9.2 to
//!   10.2 bits after it there.
//! - With OVER8, a start bit takes one of its samples 2 to 6 high, which sets
//!   NE, and with samples 5 and 6 high it is none. Others with noise stay a
//!   fault.
//! - A break does not wait for CTS (section 19.3.14 and ES0287 rev 6 section
//!   2.10.4). If one is due as a data frame ends with CTS high, the frame sets
//!   no TC (ES0287 section 2.10.7).
//! - Reading USART_SR and then writing USART_DR clears PE too (section 19.6.1
//!   and ES0287 section 2.10.2).
//! - An address that ends mute mode sets no PE (section 19.3.7 and ES0287
//!   section 2.10.3).
//! - RTS is low from RTSE on, whatever UE and RE are (ES0287 section 2.10.9),
//!   and low again after an overrun (ES0287 section 2.10.5).
//! - It has no automatic baud rate detection.
//! - LIN, smartcard and IrDA mode are not modelled, and a fault. USART_GTPR,
//!   which only they use, keeps what is written.
//! - It takes half-words and words only (section 19.6), and nothing without its
//!   clock.
//!
//! The registers are laid out as the STM32F1's, with one status register whose
//! flags are cleared by reading it and then using the data register.
//! Asynchronous and synchronous mode, 8 or 9 bits with or without parity, one
//! or two stop bits.
//!
//! LIN mode (PY32F040 Reference Manual V0.2 section 30.3.8), on a series whose
//! [`Traits`] have `modes`: with LINEN, SBK sends 13 bits of low and one of
//! high. While the receiver is on, LBD is set at the end of a run of low of 10
//! bits, or 11 with LBDL, or more. The receiver makes a character with a
//! framing error of it, as it does without LINEN.
//!
//! IrDA mode (section 30.3.12 of that manual), likewise: with IREN, TX is low,
//! but for a pulse in each bit that is 0. It lasts 3/16 of the bit, or three
//! periods of PCLK / PSC with IRLP. RX is high, and a pulse of low that is
//! longer than two of those periods makes the receiver's input low for a bit.
//! TX and RX work in turns: pulses on RX during a transmission are not heard.
//!
//! Smartcard mode (section 30.3.11 of that manual), likewise: with SCEN, a
//! frame has 8 bits with a parity bit and 1.5 stop bits, and starts half a bit
//! later than in the other modes. The receiver listens to the pin of TX, which
//! the transmitter releases in the stop bits. A receiver with NACK pulls it low
//! in the last bit of a frame with a parity error, and a transmitter that hears
//! that sets FE. TC comes GT bits after the frame. With CLKEN, CK has a clock
//! of PCLK / (2 * PSC).
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and what happens over time is a transmitter, a
//! receiver and a watch on CTS side by side. Its pins are the signals
//! `<name>_TX`, `<name>_RX`, `<name>_CTS`, `<name>_RTS` and `<name>_CK`, which
//! the GPIO ports route to pins in alternate-function mode.
//!
//! # Timing
//!
//! The clock is PCLK. A bit lasts USART_BRR of its cycles, as the baud rate is
//! "fCK /(16*USARTDIV)" and USART_BRR has USARTDIV in sixteenths (section
//! 26.3.4). The model counts them in HCLK cycles, the chip's clock, so the bits
//! stretch and shrink with it. The APB prescaler cannot change while UE is set.
//!
//! Transmitter (section 26.3.2): enabling it (UE and TE) drives TX high and
//! sends an idle frame, a whole frame of high. Data written to USART_DR while
//! nothing is being sent goes straight into the shift register: its start bit
//! begins at the edge of the write, and TXE stays set. Data written while a
//! frame or the idle frame is going out waits, with TXE clear, until that frame
//! ends. Data written over data that waits replaces it. At the end of a data
//! frame with nothing waiting, TC is set. Disabling the transmitter hands the
//! pin back to the port (section 26.3). It can be disabled during an idle
//! frame, and sends a whole one when it is enabled again. Puya's HAL does so as
//! it starts to send by DMA.
//!
//! Break (section 26.3.2.4): with SBK set, a frame of low, its stop bits too,
//! and then stop bits follow the frame that is being sent. The hardware clears
//! SBK after them. A break goes before data that waits, as ST's manual implies:
//! to send it after the data, software "must wait for the TXE flag assertion
//! before setting the SBKRQ bit" (RM0490 rev 6 section 26.8.8). It sets no TC.
//!
//! Receiver (section 26.3.3): RX is sampled at PCLK edges, each sample seeing
//! the level just before the edge. Sample 1 of a start bit is the first edge
//! that sees RX low after high. Samples are 1/16 of a bit apart, counted from
//! there and rounded down to PCLK edges. The start bit needs at least two of
//! samples 3, 5 and 7 low and two of 8, 9 and 10, or the receiver goes back to
//! waiting. A bit is the majority of its samples 8, 9 and 10 (table 26-1). Any
//! sample out of step sets NE, and a stop bit that reads low sets FE. The data
//! moves to USART_DR and RXNE is set at sample 10 of the stop bit with one stop
//! bit, and at the end of the first with two (section 26.3.3.8). If RXNE is
//! still set then, the frame is lost and only ORE is set.
//!
//! Idle line (section 26.3.3.4): once RX has stayed high for a whole frame
//! after the end of a character, IDLE is set. It is not set again until the
//! receiver has seen another character. The manual does not say so, but Puya's
//! USART has the flags of ST's, whose manual does: "The IDLE bit is not set
//! again until the RXFNE bit has been set (i.e. a new idle line occurs)"
//! (RM0490 rev 6 section 26.8.9).
//!
//! Flow control (section 26.3.11): with CTSE, a data frame starts only while
//! CTS is low, and a change of CTS sets the flag CTS. The idle frame of
//! enabling the transmitter does not wait. With RTSE, RTS is low while the
//! receiver is on and RXNE clear, and high otherwise. The port has the pin
//! while UE is clear.
//!
//! Mute mode (section 26.3.7): while RWU is set, frames set no flags. With WAKE
//! clear, an idle line clears RWU, without setting IDLE. With WAKE set, a frame
//! whose most significant data bit is 1 has an address in its low four bits.
//! The one in ADD clears RWU, and is received as any other frame. Another sets
//! RWU.
//!
//! Half-duplex mode (section 26.3.9): with HDSEL, the receiver listens to the
//! pin of TX, and the transmitter drives the pin only during a data frame. So
//! the receiver hears what the transmitter sends, unless RE is clear. The line
//! needs a pull-up: a start bit on one that floated is a finding, and no frame.
//!
//! Oversampling by 8 (OVER8): the manual has the bit, and neither the baud rate
//! nor the samples. Puya's HAL has a baud rate of fCK / (8 * USARTDIV), with
//! the fraction of USARTDIV in the low three bits of USART_BRR
//! (`UART_BRR_SAMPLING8`), as ST's USART has. A bit is the majority of its
//! samples 4, 5 and 6 of 8, as ST's is (RM0490 rev 6 section 26.5.6). ST has
//! the same samples of a start bit for both, which cannot be with 8 of them. So
//! a start bit is one with samples 2 to 6 low, none with all of them high, and
//! a fault otherwise.
//!
//! Synchronous mode (section 26.3.8, figures 26-10 and 26-11): with CLKEN, CK
//! has a clock pulse in each data bit of a frame that is sent, but for the last
//! one with LBCL clear, and is at CPOL otherwise. It has an edge in the middle
//! of the bit, and the other at its start with CPHA set or at its end without.
//! The receiver works with the transmitter: it takes the level of RX in the
//! middle of each data bit of the frame that is sent, the last one whatever
//! LBCL is, as the figures' capture strobe has it. The frame is in USART_DR
//! when an asynchronous one would be, and it has no noise and no framing error.
//! A receiver that is enabled during a frame starts with the next. The model
//! never sets IDLE.
//!
//! Automatic baud rate detection (section 26.3.6): with ABREN and ABRF clear,
//! the next character sets USART_BRR. The receiver counts the PCLK cycles that
//! see the start bit low (ABRMOD 0), or the start bit and the first data bit,
//! from falling edge to falling edge, of which it takes half, rounded down
//! (ABRMOD 1). It then receives the character at that rate, and ABRF is set
//! with RXNE. The manual has an error if RX is not "sufficiently synchronized",
//! and no limit. The edge between the two bits may be 1/16 of a bit off. From
//! 5/16 on, as in a character that starts with 11 or 010, it is an error,
//! and a fault between the two. A bit that is not 16 to 65535 cycles long is an
//! error as well. An error sets ABRE, ABRF, RXNE and FE as it is found, and
//! leaves USART_BRR and USART_DR as they are. Writing 1 to ABRRQ clears ABRF
//! and ABRE.
//!
//! # The PY32F032's
//!
//! Its USART has more (PY32F032 Reference Manual (Chinese) V0.3 chapter 27,
//! cited as "F032 RM"), with [`Traits::extended`].
//!
//! SWAP exchanges the pins of TX and RX. MSBFIRST has the most significant bit
//! of the data follow the start bit, and DATAINV inverts the data bits and the
//! parity bit (section 27.4.4). They change with UE clear only, and so do M,
//! WAKE, PCE and PS. MSBFIRST with PCE is a fault, as the manual does not say
//! where the parity bit goes.
//!
//! Receiver timeout: with RTOEN, RTOF is set once no start bit has come for the
//! RTO bits of USART_RTOR and two samples after the end of a character
//! (section 27.4.1). That needs RE, but the time also passes without it. The
//! manual does not say what mute mode and synchronous mode do with it, so they
//! are faults with RTOEN.
//!
//! Two more characters set the baud rate (section 27.3.7): 7Fh with ABRMOD 2,
//! and 55h with ABRMOD 3. The model takes an eighth of the time from the start
//! bit to the fall of the last data bit, and holds the edges between to the
//! limits above.
//!
//! TXBUSY is set while a frame goes out that is not an idle one, and RXBUSY
//! while one comes in. EIE needs no DMAR (figure 27-20).
// TODO: measure on hardware: the unit of USART_RTOR, for which the manual has
// none, and from when it counts, what TXBUSY does in an idle frame and a break,
// how the baud rate comes from the edges with ABRMOD 2 and 3, and bit 31 of
// USART_SR, which is reserved and 1 in the reset value.
//!
//! # The PY32L090's
//!
//! Its USARTs have all of that and the modes above, and more for smartcards
//! (PY32L090 Reference Manual (Chinese) V0.2 section 30.3.15), with
//! [`Traits::card_extended`].
//!
//! - TXLSEF is set while the shift register is empty, from the end of a frame's
//!   stop bits on, before the guard time. Writing USART_DR clears it (section
//!   30.5.1).
//! - The guard time passes between two characters as well, whatever data waits.
//! - A NACK lasts as long as ERSW has it, half a bit into the stop bits on. The
//!   character is in USART_DR as it ends. From its start until the next start
//!   bit or transmission, WAIT_RPT is set.
//! - TXPE is set with FE for a character that is answered with a NACK. Both
//!   need RE.
//! - EOBF is set with each character from the one on that makes BLEN + 4 of
//!   them. In smartcard mode a write of USART_DR starts the count anew, and the
//!   characters that the USART itself sends do not count. In the other modes RE
//!   at 0 and writing 0 to EOBF do (section 30.5.8).
//! - With MSBFIRST, the most significant of the eight data bits comes first and
//!   the parity bit last, for the inverse convention. That is for smartcard
//!   mode alone, and DATAINV inverts the parity bit too (section 30.3.15.2).
//! - The receiver timeout with SCEN is a fault, as the manual has it count from
//!   characters that are sent, and not how.
// TODO: measure on hardware: when RXNE and PE rise with a NACK of more than a
// bit, whether TXLSEF is set in an idle frame and while CTS holds data back,
// and whether a character that is answered with a NACK or lost counts for EOBF.
//!
//! # Flags
//!
//! Reading USART_SR and then USART_DR clears PE, FE, NE, ORE and IDLE, and
//! reading USART_SR and then writing USART_DR clears TC. The model clears those
//! that USART_SR showed when it was last read. So an ORE raised between the two
//! reads stays, with RXNE clear, as section 26.3.3.5 describes. It also means
//! that TC stays set through a transmission whose first write had no read of
//! USART_SR before it.
//!
//! The interrupt is TXE & TXEIE, TC & TCIE, RXNE & RXNEIE, ORE & RXNEIE, IDLE &
//! IDLEIE, CTS & CTSIE, LBD & LBDIE, PE & PEIE, or one of FE, NE and ORE with
//! both EIE and DMAR, from the edge after the flag (figure 26-17).
//!
//! TXE with DMAT requests a write of USART_DR from the DMA, on the signal
//! `<name>_TX_DMA`, and RXNE with DMAR a read of it, on `<name>_RX_DMA`
//! (section 26.3.10). The access clears the flag, and so the request. A frame
//! with an error requests a read as any other does.
//!
//! A byte or half-word access is the word that the AHB-to-APB bridge makes of
//! it (section 11.3.4, see [`crate::apb`]).
//!
//! # Without the clock
//!
//! No document says what a register does with the clock off in RCC. Puya's HAL
//! writes 0 to USART_CR1, USART_CR2 and USART_CR3 as it deinitialises a USART,
//! before it has ever enabled the clock. The model has that work while they are
//! 0: they read as 0, and writing 0 does nothing. Any other access with the
//! clock off is a fault.
//!
//! RCC may stop the clock of a USART. One that sends stands still until the
//! clock is back, which is a finding, and then goes on where it was. With an
//! APB prescaler above 1 that is a fault, as PCLK need not have an edge where
//! the USART goes on. So it is while the USART watches RX or CTS, whose changes
//! it would miss.
//!
//! # Stop mode
//!
//! The clock stops in Stop mode. A frame that is being sent stands still, and
//! goes on as the chip runs again. The receiver sees nothing of RX meanwhile,
//! so Stop mode in a frame that it receives is a fault, and so is a change of
//! RX in Stop mode with the receiver on, or of CTS with CTSE.
//!
//! # Not modelled
//!
//! A fault when selected: disabling the transmitter while it is sending data,
//! changing HDSEL while UE is set, a break with CTSE set, which may or may not
//! wait for CTS, mute mode until an idle line before a first character, as the
//! USART would not wake, synchronous mode with half-duplex mode, mute mode,
//! IDLEIE or automatic baud rate detection, and that with mute mode or
//! oversampling by 8.
// TODO: measure on hardware: the phase of the transmitter's bit clock against
// a write to USART_DR or TE being set, whether clearing and setting TE during
// an idle frame starts it anew, whether RXNE rises at sample 10 or at
// the end of a single stop bit, the phase of the receiver's samples against the
// falling edge, how long before a frame CTS has to be low, when RTS rises
// against RXNE and what it is with RE clear, when IDLE rises, and whether it
// does before the first character, or again without one, whether a break goes
// before data that waits, whether it waits for CTS, and when SBK clears.
// TODO: measure on hardware: the samples with OVER8 and what bit 3 of USART_BRR
// does with it. When RXNE and TC rise in synchronous mode, and whether IDLE
// does. How automatic baud rate detection rounds, how far off an edge may be,
// what it leaves in USART_BRR and USART_DR after an error, and whether writing
// 0 to ABRF clears it.
// TODO: check on hardware whether clearing UE resets the flags. The manual does
// not say, and the model keeps them.

use std::ops::Bound;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time, first, join};
use microsim_core::{Finding, PeripheralFault};

use self::auto_baud::{Detected, detect};
use self::irda::{Pulse, decode};
use self::lin::breaks_detect;
use self::sync::Sync;
use crate::apb::Word;
use crate::dmamux::Requests;
use crate::gate::{Gate, Hold};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

mod auto_baud;
mod irda;
mod lin;
mod smartcard;
mod sync;

/// The electrical characteristics of the model's driver on the TX signal
/// inside the chip.
///
/// Nothing outside the chip loads that net, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const SR: u32 = 0x00;
    pub const DR: u32 = 0x04;
    pub const BRR: u32 = 0x08;
    pub const CR1: u32 = 0x0C;
    pub const CR2: u32 = 0x10;
    pub const CR3: u32 = 0x14;
    /// The STM32F4's.
    pub const GTPR: u32 = 0x18;
    /// Only on a series with [`Traits::extended`](super::Traits::extended).
    pub const RTOR: u32 = 0x1C;
}

// USART_SR.
pub const PE: u32 = 1 << 0;
pub const FE: u32 = 1 << 1;
pub const NE: u32 = 1 << 2;
pub const ORE: u32 = 1 << 3;
pub const IDLE: u32 = 1 << 4;
pub const RXNE: u32 = 1 << 5;
pub const TC: u32 = 1 << 6;
pub const TXE: u32 = 1 << 7;
/// Of LIN mode.
pub const LBD: u32 = 1 << 8;
pub const CTS: u32 = 1 << 9;
pub const ABRF: u32 = 1 << 10;
pub const ABRE: u32 = 1 << 11;
pub const ABRRQ: u32 = 1 << 12;
/// Only on a series with [`Traits::card_extended`], as are TXPE, WAIT_RPT and
/// TXLSEF.
pub const EOBF: u32 = 1 << 18;
/// These are only on a series with [`Traits::extended`].
pub const RTOF: u32 = 1 << 19;
pub const TXPE: u32 = 1 << 20;
pub const RXBUSY: u32 = 1 << 21;
pub const TXBUSY: u32 = 1 << 22;
pub const WAIT_RPT: u32 = 1 << 23;
pub const TXLSEF: u32 = 1 << 31;
/// The flags of what is wrong with a frame.
pub const ERRORS: u32 = PE | FE | NE | ORE;
/// Bit 31 of USART_SR, reserved and 1 in the reset value of F032 RM section
/// 27.4.1.
const SR_RESERVED: u32 = 1 << 31;
/// The flags that reading USART_SR and then USART_DR clears.
const READ_CLEARS: u32 = ERRORS | IDLE;

// USART_CR1.
pub const SBK: u32 = 1 << 0;
pub const RWU: u32 = 1 << 1;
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
pub const M: u32 = 1 << 12;
pub const UE: u32 = 1 << 13;
/// The STM32F4's. The PY32 has it in USART_CR3.
pub const OVER8: u32 = 1 << 15;
/// These are only on a series with [`Traits::extended`].
pub const MSBFIRST: u32 = 1 << 15;
pub const SWAP: u32 = 1 << 18;
pub const DATAINV: u32 = 1 << 27;
/// The bits of CR1 that a frame's format depends on.
const FORMAT: u32 = M | PCE | PS;
const CR1_REFUSED: &[(u32, &str)] = &[(!0xBFFF, "a reserved bit of USART_CR1")];

// USART_CR2.
const ADD: u32 = 0xF;
pub const LBDL: u32 = 1 << 5;
pub const LBDIE: u32 = 1 << 6;
pub const LBCL: u32 = 1 << 8;
pub const CPHA: u32 = 1 << 9;
pub const CPOL: u32 = 1 << 10;
pub const CLKEN: u32 = 1 << 11;
/// The low bit of STOP, for 0.5 bits, or 1.5 with the high one.
pub const STOP_HALF: u32 = 1 << 12;
pub const STOP: u32 = 1 << 13;
pub const LINEN: u32 = 1 << 14;
/// Only on a series with [`Traits::extended`].
pub const RTOEN: u32 = 1 << 25;
/// The length of a NACK, only on a series with [`Traits::card_extended`].
pub const ERSW: u32 = 0b11 << 26;
const CR2_REFUSED: &[(u32, &str)] = &[
    (LINEN, "USART LIN mode (USART_CR2 LINEN)"),
    (LBDL | LBDIE, "USART LIN break detection (USART_CR2 LBDL and LBDIE)"),
    (STOP_HALF, "a smartcard's 0.5 or 1.5 stop bits (USART_CR2 STOP)"),
    (!0x7FFF | 1 << 7 | 1 << 4, "a reserved bit of USART_CR2"),
];

// USART_CR3.
pub const EIE: u32 = 1 << 0;
pub const IREN: u32 = 1 << 1;
pub const IRLP: u32 = 1 << 2;
/// This and SCEN are the PY32F040's alone.
pub const NACK: u32 = 1 << 4;
pub const SCEN: u32 = 1 << 5;
pub const HDSEL: u32 = 1 << 3;
pub const DMAR: u32 = 1 << 6;
pub const DMAT: u32 = 1 << 7;
pub const RTSE: u32 = 1 << 8;
pub const CTSE: u32 = 1 << 9;
pub const CTSIE: u32 = 1 << 10;
/// The STM32F4's.
pub const ONEBIT: u32 = 1 << 11;
/// The PY32's.
pub const ABREN: u32 = 1 << 12;
/// The low bit of the PY32's ABRMOD: measure two bits rather than one.
pub const ABRMOD: u32 = 1 << 13;
/// The high bit of ABRMOD, on a series with [`Traits::extended`]: measure eight
/// bits.
pub const ABRMOD_LONG: u32 = 1 << 14;
/// Only on such a series.
pub const RTOIE: u32 = 1 << 29;
/// These are only on a series with [`Traits::card_extended`].
pub const EOBIE: u32 = 1 << 30;
pub const TXLSEIE: u32 = 1 << 31;
const CR3_REFUSED: &[(u32, &str)] = &[
    (SCEN | NACK, "USART smartcard mode (USART_CR3 SCEN and NACK)"),
    (IREN | IRLP, "USART IrDA mode (USART_CR3 IREN and IRLP)"),
    (!0x0FFF, "a reserved bit of USART_CR3"),
];

// USART_RTOR.
pub const RTO: u32 = 0xFF_FFFF;
/// Only on a series with [`Traits::card_extended`].
pub const BLEN: u32 = 0xFF << 24;

// USART_GTPR.
const PSC: u32 = 0xFF;
const GT: u32 = 0xFF << 8;

/// Bits of a register, and the fault of setting one.
pub type Refused = &'static [(u32, &'static str)];

/// What the USART of a series has of its own.
#[derive(Clone, Copy, Debug)]
pub struct Traits {
    /// OVER8 in USART_CR1 and in USART_CR3, 0 in the one without it.
    pub over8: [u32; 2],
    /// ONEBIT in USART_CR3, or 0 without it. It keeps NE clear.
    pub one_bit: u32,
    /// Whether RXNE rises at the end of the stop bit, and not at its last
    /// sample, with RTS and ORE before it as the last data bit ends.
    pub whole_stop_bit: bool,
    /// Whether the model has the start bits with noise that were measured with
    /// OVER8. Without it each is a fault.
    pub over8_noise: bool,
    /// Whether it has USART_GTPR.
    pub gtpr: bool,
    /// The bits of USART_CR1 that are refused.
    pub cr1: Refused,
    pub cr2: Refused,
    pub cr3: Refused,
    /// The address from which on a USART is on APB2, on a chip with two APBs.
    pub apb2: Option<u32>,
    /// The bits that pass from enabling the transmitter to its idle frame.
    pub start_delay: u64,
    /// Whether a break goes out whatever CTS is. Without it, one with CTSE set
    /// is refused.
    pub break_without_cts: bool,
    /// Whether PE is among the flags that reading USART_SR and then writing
    /// USART_DR clears.
    pub write_clears_pe: bool,
    /// Whether an address that ends mute mode can set PE.
    pub address_parity: bool,
    /// Whether RTS is high while the receiver is off or has lost a frame.
    pub rts_checks_receiver: bool,
    /// Whether the control registers read as 0 without the clock while they are
    /// 0, and take 0.
    pub without_clock: bool,
    /// Whether an access to a byte is one of a word. Otherwise only USART_DR
    /// takes one, for a frame without a ninth bit, which the byte leaves open.
    pub bytes: bool,
    /// Whether its LIN, IrDA and smartcard mode have a model. The bits of modes
    /// without one belong in `cr2` and `cr3`.
    pub modes: bool,
    /// Whether it has what the PY32F032's has more: USART_RTOR and the receiver
    /// timeout, SWAP, MSBFIRST, DATAINV, the long modes of automatic baud rate
    /// detection, and TXBUSY and RXBUSY.
    pub extended: bool,
    /// Whether it has what the PY32L090's has more, which is for smartcards:
    /// the length of a NACK, the count of a block's characters, the guard time
    /// between characters, MSBFIRST with parity, and TXLSEF, TXPE and WAIT_RPT.
    pub card_extended: bool,
    /// The bits of USART_CR1 that change with UE clear only.
    pub cr1_locked: Refused,
}

/// The STM32F4's.
const TRAITS: Traits = Traits {
    over8: [OVER8, 0],
    one_bit: ONEBIT,
    whole_stop_bit: true,
    over8_noise: true,
    gtpr: true,
    cr1: CR1_REFUSED,
    cr2: CR2_REFUSED,
    cr3: CR3_REFUSED,
    apb2: Some(0x4001_0000),
    start_delay: 1,
    break_without_cts: true,
    write_clears_pe: true,
    address_parity: false,
    rts_checks_receiver: false,
    without_clock: false,
    bytes: true,
    modes: false,
    extended: false,
    card_extended: false,
    cr1_locked: &[],
};

/// The registers of the STM32F4's USART.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE | TC) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: None },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "GTPR", offset: reg::GTPR, reset: Some(0) },
];

/// The signals of a USART that the model has.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("TX", Direction::Both),
    ("RX", Direction::In),
    ("CTS", Direction::In),
    ("RTS", Direction::Out),
    ("CK", Direction::Out),
];

/// The signals of one on a series with [`Traits::extended`].
pub const SWAP_SIGNALS: &[(&str, Direction)] = &[
    ("TX", Direction::Both),
    ("RX", Direction::Both),
    ("CTS", Direction::In),
    ("RTS", Direction::Out),
    ("CK", Direction::Out),
];

/// Add a USART of the STM32F4, with its signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&TRAITS, description, cx);
}

/// Add a USART of the series with `traits`, with its signals.
pub fn add_with(traits: &'static Traits, description: &PeripheralDescription, cx: &mut Context) {
    let name = &description.name;
    let [tx, rx, cts, rts, ck] =
        ["TX", "RX", "CTS", "RTS", "CK"].map(|signal| cx.signal(&format!("{name}_{signal}")));
    let tx_in = cx.signal(&input_signal(&format!("{name}_TX")));
    let [tx, rts, ck] = [tx, rts, ck].map(|signal| cx.sim.driver_add(signal, INTERNAL));
    let &[irq] = description.interrupts.as_slice() else { panic!("a USART has one interrupt") };
    let requests = Requests::add(name, cx);
    // With SWAP, RX is an output as well.
    let (rx, rx_out) = if traits.extended {
        let input = cx.signal(&input_signal(&format!("{name}_RX")));
        (input, Some(cx.sim.driver_add(rx, INTERNAL)))
    } else {
        (rx, None)
    };
    let decoded = traits.modes.then(|| {
        let net = cx.signal(&format!("{name}_IR"));
        (cx.sim.driver_add(net, INTERNAL), net)
    });
    let pins = Pins { tx, tx_in, rx, rx_out, decoded, cts, rts, ck };
    let regs = Regs::new(traits, description, cx.gate(name), irq, pins, requests);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

async fn behaviour(cx: Cx<Regs>) {
    let usart = join(join(transmit(&cx), receive(&cx)), cts_watch(&cx));
    match cx.regs(|regs| regs.pins.decoded) {
        Some((decoded, _)) => {
            let modes = join(breaks_detect(&cx), decode(&cx, decoded));
            join(usart, join(modes, smartcard::clock(&cx))).await;
        }
        None => {
            usart.await;
        }
    }
}

async fn transmit(cx: &Cx<Regs>) {
    loop {
        while cx.regs(|regs| !regs.idle_frame && !regs.break_due() && regs.tdr.is_none()) {
            cx.written().await;
        }
        let tx = cx.regs(|regs| regs.pins.tx);
        idle_frames_send(cx).await;
        loop {
            if cx.regs(|regs| regs.break_due()) {
                break_send(cx, tx).await;
                continue;
            }
            clear_to_send(cx).await;
            if cx.regs(|regs| regs.break_due()) {
                continue;
            }
            let now = cx.now();
            let Some((data, frame)) = cx.regs(|regs| regs.load_shifter(now)) else { break };
            outputs_drive(cx);
            if cx.regs(|regs| regs.cr3 & IREN != 0 && regs.receiving) {
                // PY32F040 Reference Manual V0.2 section 30.3.12.1: such data
                // "will not be encoded by the IrDA".
                cx.fault(unmodelled("a USART's IrDA transmission during a frame it receives"));
                return std::future::pending().await;
            }
            if frame.is_card() {
                smartcard::wait_for_line(cx, frame).await;
            }
            bit_send(cx, tx, false, frame).await;
            if let Some(sync) = cx.regs(|regs| Sync::of(regs)) {
                sync.exchange(cx, tx, data, frame).await;
            } else {
                for index in 0..frame.data_bits {
                    bit_send(cx, tx, data >> index & 1 != 0, frame).await;
                }
                cx.drive(tx, cx.regs(|regs| regs.tx_in_stop_bits()));
                cx.clocks(frame.stop()).await;
            }
            let now = cx.now();
            cx.regs(|regs| regs.shifter_empties(now));
            if frame.is_card() {
                smartcard::guard(cx, frame).await;
            }
            let now = cx.now();
            cx.nets(|nets, clock| cx.regs(|regs| regs.frame_sent(nets, clock, now)));
        }
        cx.drive(tx, cx.regs(|regs| regs.tx_at_rest()));
        cx.access(|regs, bus| {
            regs.sending = false;
            regs.tell_gate(bus);
        });
    }
}

/// Send the idle frame that is due. Clearing TE ends it, and setting TE again
/// starts another.
async fn idle_frames_send(cx: &Cx<Regs>) {
    while cx.regs(|regs| std::mem::take(&mut regs.idle_frame)) {
        let length = cx.regs(|regs| {
            regs.idling = true;
            let frame = regs.frame();
            regs.traits.start_delay * frame.bit() + frame.length()
        });
        let end = cx.now() + length;
        while cx.now() < end && cx.regs(|regs| regs.idling && !regs.idle_frame) {
            first([cx.until(end), cx.written()]).await;
        }
    }
    cx.regs(|regs| regs.idling = false);
}

/// Send one bit of a frame.
async fn bit_send(cx: &Cx<Regs>, tx: DriverId, high: bool, frame: Frame) {
    if let Some(pulse) = frame.pulse {
        pulse.send(cx, tx, high, frame.bit()).await;
    } else {
        cx.drive(tx, if high { Drive::High } else { Drive::Low });
        cx.clocks(frame.bit()).await;
    }
}

/// Send a break character.
async fn break_send(cx: &Cx<Regs>, tx: DriverId) {
    let (frame, length) = cx.regs(|regs| {
        regs.sending = true;
        regs.shifting = true;
        regs.clear(TXLSEF);
        let frame = regs.frame();
        (frame, if regs.cr2 & LINEN != 0 { lin::BREAK * frame.bit() } else { frame.length() })
    });
    cx.drive(tx, Drive::Low);
    cx.clocks(length).await;
    cx.drive(tx, Drive::High);
    cx.clocks(frame.stop()).await;
    // Section 26.3.2.4 has SBK reset "during the stop bits after the break
    // character", and section 26.5.4 "after the stop bit of the break frame is
    // sent".
    let now = cx.now();
    cx.regs(|regs| {
        regs.cr1 &= !SBK;
        regs.shifter_empties(now);
    });
}

/// Wait while data waits that CTS holds back, and no break is due.
async fn clear_to_send(cx: &Cx<Regs>) {
    let cts = cx.regs(|regs| regs.pins.cts);
    while cx.regs(|regs| regs.cr3 & CTSE != 0 && regs.tdr.is_some() && !regs.break_due()) {
        let (time, level) = cx.nets(|nets, clock| {
            let now = clock.time_of_edge(cx.now());
            (now, nets.level_at(cts, now))
        });
        if level == Level::Low {
            break;
        }
        if let Some(finding) = Finding::unclear_input(level, cts, time, "a USART's CTS") {
            cx.report(finding);
        }
        first([cx.changed(cts), cx.written()]).await;
    }
}

/// Set the flag CTS when the pin changes.
async fn cts_watch(cx: &Cx<Regs>) {
    let cts = cx.regs(|regs| regs.pins.cts);
    loop {
        cx.changed(cts).await;
        let now = cx.now();
        let missed = cx.nets(|nets, clock| cx.regs(|regs| regs.missed(nets, clock, now)));
        if let Some(fault) = missed {
            cx.fault(fault);
            return;
        }
        cx.nets(|nets, clock| cx.regs(|regs| regs.cts_changes(nets, clock, now)));
    }
}

async fn receive(cx: &Cx<Regs>) {
    loop {
        // Find a falling edge since the receiver started looking.
        let (rx, start) = loop {
            let rx = cx.regs(|regs| regs.rx());
            let now = cx.now();
            let missed = cx.nets(|nets, clock| cx.regs(|regs| regs.missed(nets, clock, now)));
            if let Some(fault) = missed {
                cx.fault(fault);
                return std::future::pending().await;
            }
            let idle = cx.nets(|nets, clock| cx.regs(|regs| regs.idle_line(nets, clock, now)));
            let timeout =
                cx.nets(|nets, clock| cx.regs(|regs| regs.receiver_timeout(nets, clock, now)));
            let found = cx.nets(|nets, clock| {
                cx.regs(|regs| regs.start_edge(nets, clock, clock.time_of_edge(now)))
            });
            if let Some(start) = found {
                break (rx, start);
            }
            let unclear =
                cx.nets(|nets, clock| cx.regs(|regs| regs.unclear_start(nets, clock, now)));
            if let Some(finding) = unclear {
                cx.report(finding);
            }
            let waits = [cx.changed(rx), cx.written()].into_iter();
            let dues = [idle, timeout].into_iter().flatten();
            first(waits.chain(dues.map(|cycle| cx.until(cycle)))).await;
        };
        let (epoch, detects, silent_from) = cx.regs(|regs| {
            regs.receiving = true;
            regs.clear(WAIT_RPT);
            regs.measuring = regs.detects_baud_rate();
            (regs.rx_epoch, regs.measuring, regs.silent_from.take())
        });
        if detects && !measure(cx, rx, start).await {
            outputs_drive(cx);
            continue;
        }
        let frame = cx.regs(|regs| regs.frame());
        let received = frame_receive(cx, rx, start, epoch, frame).await;
        let now = cx.now();
        cx.regs(|regs| {
            // Disabling the receiver drops the frame.
            if regs.rx_epoch != epoch {
                return;
            }
            regs.receiving = false;
            regs.search_from =
                start + frame.last_sample(if received.is_some() { frame.stop_bit() } else { 0 });
            if let Some(received) = received {
                regs.receive(&received, now);
                if detects {
                    regs.raise(ABRF, now);
                }
                // RX fell a cycle before sample 1.
                regs.character_end = Some(start - 1 + frame.length());
                regs.silent_from = regs.character_end;
            } else {
                regs.silent_from = silent_from;
            }
        });
        outputs_drive(cx);
    }
}

/// Set USART_BRR by the character whose start bit's sample 1 is cycle `start`.
/// Returns whether that worked.
async fn measure(cx: &Cx<Regs>, rx: NetId, start: u64) -> bool {
    let detected = detect(cx, rx, start).await;
    let now = cx.now();
    cx.regs(|regs| regs.measuring = false);
    match detected {
        Detected::Bit(length) => {
            cx.regs(|regs| regs.brr = u32::try_from(length).expect("it is in range"));
            return true;
        }
        Detected::Error => cx.regs(|regs| {
            regs.receiving = false;
            regs.search_from = now;
            regs.baud_rate_error(now);
        }),
        Detected::Fault(fault) => {
            cx.fault(fault);
            std::future::pending::<()>().await;
        }
    }
    false
}

/// Drive RTS and the DMA requests, if they changed, and tell the gate.
fn outputs_drive(cx: &Cx<Regs>) {
    cx.access(Regs::outputs_drive);
}

/// What the receiver made of a frame.
struct Received {
    /// The data bits, the parity bit among them.
    data: u16,
    noise: bool,
    /// The stop bit read low.
    framing_error: bool,
    /// The transmitter sent it, in smartcard mode.
    own: bool,
}

/// How many of the samples `samples` of a bit are high, in the frame whose
/// start bit's sample 1 is cycle `first`.
fn highs(cx: &Cx<Regs>, rx: NetId, first: u64, frame: Frame, bit: u64, samples: &[u64]) -> usize {
    samples.iter().filter(|&&k| level_at(cx, rx, first + frame.sample(bit, k))).count()
}

/// Sample the start bit whose sample 1 is cycle `first`: whether it has noise,
/// or None if it is none.
async fn start_bit(cx: &Cx<Regs>, rx: NetId, first: u64, frame: Frame) -> Option<bool> {
    let highs = |samples: &[u64]| highs(cx, rx, first, frame, 0, samples);
    cx.until(first + frame.last_sample(0)).await;
    if frame.over8 {
        match highs(&[2, 3, 4, 5, 6]) {
            0 => Some(false),
            5 => None,
            1 if frame.over8_noise => Some(true),
            2 if frame.over8_noise && highs(&[5, 6]) == 2 => None,
            _ => {
                let what = "a start bit with noise in it, with USART oversampling by 8 (OVER8)";
                cx.fault(unmodelled(what));
                std::future::pending().await
            }
        }
    } else {
        let (early, late) = (highs(&[3, 5, 7]), highs(&[8, 9, 10]));
        (early <= 1 && late <= 1).then_some(early + late > 0)
    }
}

/// Receive the frame whose start bit's sample 1 is cycle `first`, or None if
/// that was no start bit, or once the receiver is disabled.
async fn frame_receive(
    cx: &Cx<Regs>,
    rx: NetId,
    first: u64,
    epoch: u64,
    frame: Frame,
) -> Option<Received> {
    let still_on = || cx.regs(|regs| regs.rx_epoch == epoch);
    let noise = start_bit(cx, rx, first, frame).await?;
    if !still_on() {
        return None;
    }
    let mut received = Received {
        data: 0,
        noise: noise && !frame.one_bit,
        framing_error: false,
        own: frame.is_card() && cx.regs(|regs| regs.shifting),
    };
    let sampled = if frame.is_card() { frame.data_bits } else { frame.stop_bit() };
    for bit in 1..=sampled {
        if bit == frame.stop_bit() && frame.whole_stop_bit {
            cx.until(first + bit * frame.bit()).await;
            if !still_on() {
                return None;
            }
            let now = cx.now();
            cx.regs(|regs| regs.arrive(received.data, now));
            outputs_drive(cx);
        }
        cx.until(first + frame.last_sample(bit)).await;
        if !still_on() {
            return None;
        }
        let samples = frame.middle();
        let highs = highs(cx, rx, first, frame, bit, samples);
        let high = 2 * highs > samples.len();
        received.noise |= !frame.one_bit && (1..samples.len()).contains(&highs);
        if bit == frame.stop_bit() {
            received.framing_error = !high;
        } else {
            received.data |= u16::from(high) << (bit - 1);
        }
    }
    if frame.is_card() {
        received.framing_error =
            smartcard::stop_receive(cx, rx, first, epoch, frame, received.data).await?;
    } else if frame.stop_halves == 4 || frame.whole_stop_bit {
        // The end of the first stop bit.
        cx.until(first + (frame.stop_bit() + 1) * frame.bit()).await;
        if !still_on() {
            return None;
        }
    }
    Some(received)
}

/// Whether RX was high just before `cycle`.
///
/// A line that floats or whose level nobody knows reads as low, and is a
/// finding.
fn level_at(cx: &Cx<Regs>, rx: NetId, cycle: u64) -> bool {
    let (time, level) = cx.nets(|nets, clock| {
        let time = clock.time_of_edge(cycle);
        // Without a change at the edge itself, so that a sample does not
        // depend on what else happens at the same instant.
        (time, nets.level_before(rx, time))
    });
    if let Some(finding) = Finding::unclear_input(level, rx, time, "a USART receiver") {
        cx.report(finding);
    }
    level == Level::High
}

/// A frame's format and timing.
#[derive(Clone, Copy)]
struct Frame {
    /// The length of a bit in PCLK cycles.
    period: u64,
    over8: bool,
    /// NE stays clear.
    one_bit: bool,
    whole_stop_bit: bool,
    over8_noise: bool,
    /// HCLK cycles per PCLK cycle.
    pclk: u64,
    /// The bits between the start and the stop bit, 8 or 9.
    data_bits: u64,
    /// The length of the stop bits in half bits: 2, 4, or 3 in smartcard mode.
    stop_halves: u64,
    /// What the transmitter makes of a 0 in IrDA mode.
    pulse: Option<Pulse>,
}

impl Frame {
    /// The length of a bit in HCLK cycles.
    fn bit(self) -> u64 {
        self.period * self.pclk
    }

    /// The HCLK cycles to the middle of a bit.
    fn half(self) -> u64 {
        self.period / 2 * self.pclk
    }

    /// The HCLK cycles from sample 1 of the start bit to sample `k`, 1 to 16 or
    /// 8, of a bit.
    fn sample(self, bit: u64, k: u64) -> u64 {
        let samples = if self.over8 { 8 } else { 16 };
        (samples * bit + k - 1) * self.period / samples * self.pclk
    }

    /// The samples that give a bit's value.
    fn middle(self) -> &'static [u64] {
        if self.over8 { &[4, 5, 6] } else { &[8, 9, 10] }
    }

    /// The HCLK cycles from sample 1 of the start bit to the last sample that
    /// counts of a bit.
    fn last_sample(self, bit: u64) -> u64 {
        self.sample(bit, if self.over8 { 6 } else { 10 })
    }

    /// The HCLK cycles from the start of the first stop bit until the frame is
    /// in USART_DR.
    fn taken(self) -> u64 {
        if self.stop_halves == 4 { self.bit() } else { self.last_sample(0) }
    }

    /// The length of the frame in HCLK cycles.
    fn length(self) -> u64 {
        self.stop_bit() * self.bit() + self.stop()
    }

    /// The length of the stop bits in HCLK cycles.
    fn stop(self) -> u64 {
        self.stop_halves * self.bit() / 2
    }

    /// Whether it is one of smartcard mode.
    fn is_card(self) -> bool {
        self.stop_halves == 3
    }

    /// The number of the first stop bit, where the start bit is 0.
    fn stop_bit(self) -> u64 {
        self.data_bits + 1
    }
}

/// The signals of a USART: its drivers on the outputs, and the inputs.
#[derive(Clone, Copy)]
struct Pins {
    tx: DriverId,
    /// The level of TX's pin.
    tx_in: NetId,
    rx: NetId,
    /// The driver on RX, which SWAP exchanges with `tx`.
    rx_out: Option<DriverId>,
    /// What the IrDA decoder makes of RX, on a USART that has one.
    decoded: Option<(DriverId, NetId)>,
    cts: NetId,
    rts: DriverId,
    ck: DriverId,
}

/// What becomes of a frame, as its last data bit ends.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Arrival {
    /// It goes to USART_DR.
    Taken,
    /// It is lost, as USART_DR was full.
    Lost,
}

/// The registers and flags.
#[derive(Clone)]
pub struct Regs {
    traits: &'static Traits,
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was last told: see [`Regs::tell_gate`].
    told: Hold,
    /// HCLK cycles per PCLK cycle, read from the clock tree when UE is set. The
    /// clock tree keeps it while UE is.
    apb_divider: u64,
    irq: u32,
    pins: Pins,
    requests: Requests,
    /// What RTS was last driven with.
    rts_driven: Drive,
    sr: u32,
    brr: u32,
    cr1: u32,
    cr2: u32,
    cr3: u32,
    gtpr: u32,
    rtor: u32,
    /// The flags that USART_SR showed when it was last read and that have not
    /// been cleared since.
    seen: u32,
    /// The data that waits for the shift register while TXE is clear.
    tdr: Option<u16>,
    rdr: u16,
    /// A frame was lost since RXNE was set.
    lost: bool,
    /// The characters received of a block: see [`Traits::card_extended`].
    block: u32,
    /// What becomes of the frame whose stop bit is coming in: see
    /// [`Traits::whole_stop_bit`].
    arrival: Option<Arrival>,
    /// The transmitter is sending an idle frame or a data frame.
    sending: bool,
    /// The shift register has a data frame or a break.
    shifting: bool,
    /// An idle frame is due: the transmitter was just enabled.
    idle_frame: bool,
    /// An idle frame is going out.
    idling: bool,
    /// The receiver is in a frame.
    receiving: bool,
    /// The receiver measures the baud rate.
    measuring: bool,
    /// The break detector of LIN mode is in a run of low.
    in_break: bool,
    /// It looks for a falling edge from this cycle on.
    break_from: u64,
    /// Counts the times the receiver was disabled, so that a frame being
    /// received then is dropped.
    rx_epoch: u64,
    /// The receiver looks for a falling edge from this cycle on.
    search_from: u64,
    /// The receiver has had a character since it was enabled.
    heard: bool,
    /// The cycle at which the last character's frame ended, until the line has
    /// been idle after it.
    character_end: Option<u64>,
    /// The same, until the receiver timeout after it or the next character.
    silent_from: Option<u64>,
    /// The cycle at which the chip went into Stop mode, until the receiver has
    /// seen what RX did in it.
    slept_at: Option<u64>,
    /// The cycle at which each flag of USART_SR was last set, by bit number.
    raised_at: [u64; 32],
    /// The cycle up to which changes of CTS are in the flag.
    cts_seen: u64,
}

/// What the transmitter and the receiver do with the registers.
impl Regs {
    /// What the receiver listens to.
    fn rx(&self) -> NetId {
        match self.pins.decoded {
            Some((_, decoded)) if self.cr3 & IREN != 0 => decoded,
            _ => self.rx_pin(),
        }
    }

    /// The pin that the receiver's input comes from.
    fn rx_pin(&self) -> NetId {
        if self.cr3 & (HDSEL | SCEN) != 0 { self.pins.tx_in } else { self.pins.rx }
    }

    /// What the transmitter drives TX with between frames.
    fn tx_at_rest(&self) -> Drive {
        if !self.transmitter_on() || self.cr3 & (HDSEL | SCEN) != 0 {
            Drive::HighZ
        } else if self.cr3 & IREN != 0 {
            Drive::Low
        } else {
            Drive::High
        }
    }

    /// What it drives TX with in the stop bits.
    fn tx_in_stop_bits(&self) -> Drive {
        if self.cr3 & HDSEL != 0 { Drive::High } else { self.tx_at_rest() }
    }

    /// What CK is driven with between frames.
    fn ck_at_rest(&self) -> Drive {
        let sync = Sync::of(self).filter(|_| self.transmitter_on());
        sync.map_or(Drive::HighZ, Sync::at_rest)
    }

    /// Whether the receiver runs on its own, rather than with the transmitter
    /// in synchronous mode.
    fn listens(&self) -> bool {
        self.receiver_on() && !self.is_synchronous()
    }

    fn is_synchronous(&self) -> bool {
        self.cr2 & CLKEN != 0 && self.cr3 & SCEN == 0
    }

    fn new(
        traits: &'static Traits,
        description: &PeripheralDescription,
        gate: Gate,
        irq: u32,
        pins: Pins,
        requests: Requests,
    ) -> Self {
        Regs {
            traits,
            base: description.base,
            names: Names::new(description),
            gate,
            told: Hold::Idle,
            apb_divider: 1,
            irq,
            pins,
            requests,
            rts_driven: Drive::HighZ,
            sr: if traits.card_extended { TXLSEF } else { 0 } | TXE | TC,
            brr: 0,
            cr1: 0,
            cr2: 0,
            cr3: 0,
            gtpr: 0,
            rtor: 0,
            seen: 0,
            tdr: None,
            // Undefined after reset (section 26.5.2). Firmware reads it to
            // clear flags, so reading it is no fault.
            rdr: 0,
            lost: false,
            block: 0,
            arrival: None,
            sending: false,
            shifting: false,
            idle_frame: false,
            idling: false,
            receiving: false,
            measuring: false,
            in_break: false,
            break_from: 0,
            rx_epoch: 0,
            search_from: 0,
            heard: false,
            character_end: None,
            silent_from: None,
            slept_at: None,
            raised_at: [0; 32],
            cts_seen: 0,
        }
    }

    fn transmitter_on(&self) -> bool {
        self.cr1 & (UE | TE) == UE | TE
    }

    fn receiver_on(&self) -> bool {
        self.cr1 & (UE | RE) == UE | RE
    }

    fn raise(&mut self, flag: u32, cycle: u64) {
        self.sr |= flag;
        self.raised_at[flag.trailing_zeros() as usize] = cycle;
    }

    fn clear(&mut self, flags: u32) {
        self.sr &= !flags;
        self.seen &= !flags;
    }

    fn over8(&self) -> bool {
        let [cr1, cr3] = self.traits.over8;
        self.cr1 & cr1 != 0 || self.cr3 & cr3 != 0
    }

    fn frame(&self) -> Frame {
        let brr = u64::from(self.brr);
        let over8 = self.over8();
        Frame {
            pulse: Pulse::of(self),
            period: if over8 { (brr >> 4) * 8 + (brr & 0x7) } else { brr },
            over8,
            one_bit: self.cr3 & self.traits.one_bit != 0,
            whole_stop_bit: self.traits.whole_stop_bit,
            over8_noise: self.traits.over8_noise,
            pclk: self.apb_divider,
            data_bits: if self.cr1 & M != 0 { 9 } else { 8 },
            stop_halves: match (self.cr2 & STOP != 0, self.cr2 & STOP_HALF != 0) {
                (false, false) => 2,
                (false, true) => 1,
                (true, false) => 4,
                (true, true) => 3,
            },
        }
    }

    /// Whether `data` has the parity that PS selects, its parity bit included:
    /// an even or an odd number of ones (sections 26.3.7.4 and 26.3.7.5).
    fn parity_holds(&self, data: u16) -> bool {
        (data.count_ones() & 1 != 0) == (self.cr1 & PS != 0)
    }

    /// Move the data that waits to the shift register, which sets TXE. Returns
    /// the bits to send, with the frame's format.
    ///
    /// With parity, the parity bit takes the place of the most significant bit
    /// (section 26.3.7.6).
    fn load_shifter(&mut self, cycle: u64) -> Option<(u16, Frame)> {
        let data = self.tdr.take()?;
        self.raise(TXE, cycle);
        self.clear(TXLSEF | WAIT_RPT);
        (self.sending, self.shifting) = (true, true);
        let frame = self.frame();
        let mut data = data & ((1 << frame.data_bits) - 1);
        if self.cr1 & PCE != 0 {
            let parity = 1 << (frame.data_bits - 1);
            data &= !parity;
            if !self.parity_holds(data) {
                data |= parity;
            }
        }
        Some((self.in_line_order(data), frame))
    }

    /// The stop bits of a data frame or a break are over, which sets TXLSEF on
    /// a series that has it.
    fn shifter_empties(&mut self, cycle: u64) {
        self.shifting = false;
        if self.traits.card_extended {
            self.raise(TXLSEF, cycle);
        }
    }

    /// The data bits of a frame as the line has them, the first one lowest,
    /// from those of USART_DR, or the other way round: DATAINV and MSBFIRST of
    /// USART_CR1. The parity bit is the last one either way.
    fn in_line_order(&self, data: u16) -> u16 {
        let bits = if self.cr1 & M != 0 { 9_u32 } else { 8 };
        let set = |bit| self.traits.extended && self.cr1 & bit != 0;
        let data = if set(DATAINV) { !data & ((1 << bits) - 1) } else { data };
        if !set(MSBFIRST) {
            return data;
        }
        let bits = bits - u32::from(self.cr1 & PCE != 0);
        let reversed = data & ((1 << bits) - 1);
        data >> bits << bits | reversed.reverse_bits() >> (16 - bits)
    }

    /// A data frame has been sent, which sets TC if no data waits.
    ///
    /// ES0287 rev 6 section 2.10.7: "the transmission complete (TC) flag is not
    /// set" with CTSE, if a break is requested and CTS goes high before the
    /// frame ends.
    fn frame_sent(&mut self, nets: &Nets, clock: &Clock, cycle: u64) {
        let held = self.cr3 & CTSE != 0
            && self.break_due()
            && nets.level_at(self.pins.cts, clock.time_of_edge(cycle)) != Level::Low;
        if self.tdr.is_none() && !held {
            self.raise(TC, cycle);
        }
    }

    /// Whether all that the transmitter sends is an idle frame.
    fn idle(&self) -> bool {
        self.idle_frame || self.idling
    }

    /// Whether the transmitter has a break to send.
    fn break_due(&self) -> bool {
        self.cr1 & SBK != 0
    }

    /// The outputs that changed since they were last driven, with their new
    /// drives: the DMA requests, which are TXE with DMAT and RXNE with DMAR,
    /// and RTS.
    fn output_changes(&mut self) -> Vec<(DriverId, Drive)> {
        let requested = |flag: u32, enable: u32| self.sr & flag != 0 && self.cr3 & enable != 0;
        let levels = [requested(TXE, DMAT), requested(RXNE, DMAR)];
        let mut changes = self.requests.changes(levels);
        let full = self.sr & RXNE != 0 || self.arrival == Some(Arrival::Taken);
        let (driven, ready) = if self.traits.rts_checks_receiver {
            (self.cr1 & UE != 0, self.receiver_on() && !full)
        } else {
            (true, !full || self.lost)
        };
        let rts = match (driven && self.cr3 & RTSE != 0, ready) {
            (false, _) => Drive::HighZ,
            (true, true) => Drive::Low,
            (true, false) => Drive::High,
        };
        if rts != self.rts_driven {
            self.rts_driven = rts;
            changes.push((self.pins.rts, rts));
        }
        changes
    }

    /// Drive the outputs that changed, and tell the gate.
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        for (driver, drive) in self.output_changes() {
            cx.drive(driver, drive);
        }
        self.tell_gate(cx);
    }

    /// Tell the gate what closing it would do to the USART now, if that
    /// changed.
    fn tell_gate(&mut self, cx: &mut BusCx) {
        let sending = self.sending || self.tdr.is_some() || self.break_due();
        let hold = if self.listens() {
            Hold::Unstoppable("stopping the clock of a USART with its receiver on")
        } else if smartcard::is_clocked(self) {
            Hold::Unstoppable("stopping the clock of a USART that clocks a smartcard")
        } else if self.cr1 & UE != 0 && self.cr3 & CTSE != 0 {
            Hold::Unstoppable("stopping the clock of a USART with CTSE set")
        } else if !sending {
            Hold::Idle
        } else if self.apb_divider > 1 {
            Hold::Unstoppable("stopping the clock of a USART at work with an APB prescaler above 1")
        } else {
            Hold::Working("a USART")
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    /// Set the flag CTS if the pin has changed since the last call.
    fn cts_changes(&mut self, nets: &Nets, clock: &Clock, now: u64) {
        let [from, to] = [self.cts_seen, now].map(|cycle| clock.time_of_edge(cycle));
        let range = (Bound::Excluded(from), Bound::Included(to));
        let known = |level: Level| matches!(level, Level::Low | Level::High);
        let mut changes = nets.changes_in(self.pins.cts, range);
        let changed = changes.any(|change| known(change.from) && known(change.to));
        self.cts_seen = now;
        if changed && self.cr1 & UE != 0 && self.cr3 & CTSE != 0 {
            self.raise(CTS, now);
        }
    }

    /// The fault of an input that the USART watches and that changed in Stop
    /// mode, which stops its clock, if the chip is in Stop mode or has been
    /// since the last call.
    fn missed(&mut self, nets: &Nets, clock: &Clock, now: u64) -> Option<PeripheralFault> {
        let last = self.slept_at?;
        // The clock stops within a cycle, so the next but one is after Stop
        // mode.
        let end = if last + 1 < now {
            self.slept_at = None;
            Bound::Excluded(clock.time_of_edge(last + 2))
        } else {
            Bound::Unbounded
        };
        let stop = (Bound::Excluded(clock.time_of_edge(last)), end);
        let changed = |net| nets.changes_in(net, stop).next().is_some();
        if self.listens() && changed(self.rx_pin()) {
            return Some(unmodelled("a change of RX in Stop mode with a USART's receiver on"));
        }
        if self.cr1 & UE != 0 && self.cr3 & CTSE != 0 && changed(self.pins.cts) {
            return Some(unmodelled("a change of CTS in Stop mode with a USART's CTSE set"));
        }
        None
    }

    /// Sample 1 of a start bit: the first edge after RX fell, if it fell since
    /// the receiver started looking, by `now`, and the receiver is on.
    fn start_edge(&self, nets: &Nets, clock: &Clock, now: Time) -> Option<u64> {
        self.listens().then(|| self.falling_edge(nets, clock, now, self.search_from))?
    }

    /// The first edge after RX fell, if it did from the cycle `from` on, by
    /// `now`.
    fn falling_edge(&self, nets: &Nets, clock: &Clock, now: Time, from: u64) -> Option<u64> {
        let last = nets.changes_in(self.rx(), ..=now).next_back()?;
        let edge = clock.edge_at_or_after(last.time + Time::from_ps(1));
        let fell = (last.from, last.to) == (Level::High, Level::Low);
        (fell && edge >= from).then_some(edge)
    }

    /// The finding of a line that went low from a level nobody knows, with the
    /// receiver on: whether that starts a frame depends on luck.
    fn unclear_start(&mut self, nets: &Nets, clock: &Clock, now: u64) -> Option<Finding<()>> {
        if self.cr3 & (HDSEL | SCEN) == 0 || !self.receiver_on() {
            return None;
        }
        let last = nets.changes_in(self.rx(), ..=clock.time_of_edge(now)).next_back()?;
        let edge = clock.edge_at_or_after(last.time + Time::from_ps(1));
        if last.to != Level::Low || edge < self.search_from {
            return None;
        }
        self.search_from = edge + 1;
        Finding::unclear_input(last.from, self.rx(), last.time, "a USART receiver")
    }

    /// Set IDLE, or leave mute mode, if RX has been high for a frame since the
    /// last character. If it has not yet, but is high, returns the cycle at
    /// which it will have been.
    ///
    /// A frame that starts right at that cycle comes after an idle one.
    fn idle_line(&mut self, nets: &Nets, clock: &Clock, now: u64) -> Option<u64> {
        let end = self.character_end.filter(|_| self.receiver_on())?;
        let mut changes = nets.changes_in(self.rx(), ..=clock.time_of_edge(now)).rev();
        let last = changes.next()?;
        let (rose, fell) = match (last.from, last.to) {
            (_, Level::High) => (Some(last), None),
            (Level::High, _) => (changes.next(), Some(clock.edge_at_or_after(last.time))),
            _ => return None,
        };
        let high_since = rose.map_or(end, |rose| end.max(clock.edge_at_or_after(rose.time)));
        let due = high_since + self.frame().length();
        if due <= fell.unwrap_or(now).min(now) {
            self.character_end = None;
            if self.cr1 & RWU == 0 {
                self.raise(IDLE, now);
            } else if self.cr1 & WAKE == 0 {
                self.cr1 &= !RWU;
            }
            return None;
        }
        fell.is_none().then_some(due)
    }

    /// Set RTOF if no start bit has come for the time in USART_RTOR since the
    /// last character. If that time is not over yet, returns the cycle at which
    /// it is.
    ///
    /// F032 RM section 27.4.1, RTOF: it is not set if a character comes within
    /// the time, and it is if that takes "2 sampling times (2/16 or 2/8,
    /// depending on the oversampling)" longer. "The counter runs even with RE
    /// at 0, but RTOF is only set with RE at 1."
    fn receiver_timeout(&mut self, nets: &Nets, clock: &Clock, now: u64) -> Option<u64> {
        let on = self.cr2 & RTOEN != 0 && self.receiver_on();
        let from = self.silent_from.filter(|_| on)?;
        let frame = self.frame();
        let due = from + u64::from(self.rtor) * frame.bit() + frame.sample(0, 3);
        // One that began before is about to be received.
        let start = self.start_edge(nets, clock, clock.time_of_edge(now));
        if start.is_some_and(|start| start <= due) {
            return None;
        }
        if now < due {
            return Some(due);
        }
        self.silent_from = None;
        self.raise(RTOF, now);
        None
    }

    /// The address in a frame's data, if it is one to look for: with WAKE, one
    /// whose most significant bit is 1. Section 26.3.7.3: that is the last bit
    /// before the parity bit, if there is one.
    fn address(&self, data: u16) -> Option<u32> {
        let bits = self.frame().data_bits - u64::from(self.cr1 & PCE != 0);
        let marked = self.cr1 & WAKE != 0 && data >> (bits - 1) & 1 != 0;
        marked.then_some(u32::from(data) & ADD)
    }

    /// Take the end of the last data bit of a frame with `data`: RTS rises if
    /// the frame goes to USART_DR, and ORE if that is full.
    fn arrive(&mut self, data: u16, cycle: u64) {
        let data = self.in_line_order(data);
        let muted = match self.address(data) {
            Some(address) => address != self.cr2 & ADD,
            None => self.cr1 & RWU != 0,
        };
        if muted {
            return;
        }
        self.arrival = Some(if self.sr & RXNE == 0 { Arrival::Taken } else { Arrival::Lost });
        if self.arrival == Some(Arrival::Lost) {
            self.raise(ORE, cycle);
        }
    }

    /// Count a character of a block, or set TXPE for one of its own that a NACK
    /// answers.
    fn block_count(&mut self, received: &Received, cycle: u64) {
        if received.own {
            if received.framing_error {
                self.raise(TXPE, cycle);
            }
            return;
        }
        self.block = self.block.saturating_add(1);
        if self.block >= (self.rtor >> BLEN.trailing_zeros()) + 4 {
            self.raise(EOBF, cycle);
        }
    }

    /// Take a received frame into USART_DR, or lose it to an overrun.
    ///
    /// Section 26.5.1, FE: with an overrun as well, the hardware "will ... only
    /// set the ORE flag".
    fn receive(&mut self, received: &Received, cycle: u64) {
        self.heard = true;
        let data = self.in_line_order(received.data);
        let arrival = self.arrival.take();
        let muted = self.cr1 & RWU != 0;
        if let Some(address) = self.address(data) {
            if address == self.cr2 & ADD {
                self.cr1 &= !RWU;
            } else {
                self.cr1 |= RWU;
            }
        }
        // Section 26.3.7: in mute mode, "None of the reception status bits can
        // be set".
        if self.cr1 & RWU != 0 {
            return;
        }
        if self.traits.card_extended {
            self.block_count(received, cycle);
        }
        if arrival == Some(Arrival::Lost) {
            self.lost = true;
            return;
        }
        if self.sr & RXNE != 0 {
            self.lost = true;
            self.raise(ORE, cycle);
            return;
        }
        if received.noise {
            self.raise(NE, cycle);
        }
        if received.framing_error {
            self.raise(FE, cycle);
        }
        let checked = !muted || self.traits.address_parity;
        if checked && self.cr1 & PCE != 0 && !self.parity_holds(data) {
            self.raise(PE, cycle);
        }
        self.lost = false;
        self.rdr = data;
        self.raise(RXNE, cycle);
    }
}

fn unmodelled(what: &'static str) -> PeripheralFault {
    PeripheralFault::Unmodelled { what }
}

/// A fault if `value` sets one of the bits in `table`.
fn check(value: u32, table: &[(u32, &'static str)]) -> Result<(), PeripheralFault> {
    match table.iter().find(|&&(bits, _)| value & bits != 0) {
        Some(&(_, what)) => Err(unmodelled(what)),
        None => Ok(()),
    }
}

/// Accesses to the registers.
impl Regs {
    /// A fault if a frame is under way, as its format or timing would change.
    ///
    /// Section 26.3.4: "do not change the value of the baud rate register while
    /// communication is in progress".
    fn between_frames(&self) -> Result<(), PeripheralFault> {
        if self.sending || self.receiving {
            return Err(unmodelled(
                "changing a USART's frames or baud rate while one is under way",
            ));
        }
        Ok(())
    }

    /// A fault if the USART is on with settings that the manual does not have
    /// together.
    fn settings_check(&self) -> Result<(), PeripheralFault> {
        let [cr1, cr2, cr3] =
            [self.cr1, self.cr2, self.cr3].map(|cr| move |bits: u32| cr & bits != 0);
        let refused = [
            // Sections 26.3.8 and 26.3.9.
            (cr2(CLKEN) && cr3(HDSEL), "USART synchronous mode (CLKEN) with HDSEL set"),
            (cr2(CLKEN) && cr3(ABREN), "USART synchronous mode (CLKEN) with ABREN set"),
            (
                self.is_synchronous() && cr1(RWU | WAKE | IDLEIE),
                "USART synchronous mode (CLKEN) with RWU, WAKE or IDLEIE set",
            ),
            (cr3(ABREN) && cr1(RWU), "USART automatic baud rate detection with RWU set"),
            // Section 26.3.6: "oversampling by 16 must be selected", though it
            // goes on to give limits for oversampling by 8.
            (cr3(ABREN) && self.over8(), "USART automatic baud rate detection with OVER8 set"),
            // RM0383 rev 4 section 19.6.3: it "must be kept cleared".
            (self.over8() && self.brr & 1 << 3 != 0, "bit 3 of USART_BRR with OVER8 set"),
            // PY32F040 Reference Manual V0.2 section 30.3.8.
            (
                cr2(LINEN) && (cr2(CLKEN | STOP) || cr3(HDSEL | IREN)),
                "USART LIN mode (LINEN) with CLKEN, STOP, HDSEL or IREN set",
            ),
            (cr2(LINEN) && cr1(M), "USART LIN mode (LINEN) with M set"),
            (
                self.traits.extended
                    && cr1(MSBFIRST)
                    && cr1(PCE)
                    && !(self.traits.card_extended && cr3(SCEN)),
                "a USART's MSBFIRST with PCE set",
            ),
            (
                cr2(RTOEN) && (cr2(CLKEN) || cr1(RWU)),
                "a USART's receiver timeout (RTOEN) with CLKEN or RWU set",
            ),
            (
                cr2(LINEN) && (cr1(RWU) || cr3(ABREN)),
                "USART LIN mode (LINEN) with RWU or ABREN set",
            ),
        ];
        match refused.iter().find(|&&(is_so, _)| is_so && self.cr1 & UE != 0) {
            Some(&(_, what)) => Err(unmodelled(what)),
            None if self.cr1 & UE != 0 => {
                irda::settings_check(self)?;
                smartcard::settings_check(self)
            }
            None => Ok(()),
        }
    }

    /// A fault if `value` changes what USART_CR1 only takes with UE clear.
    fn locked_check(&self, value: u32) -> Result<(), PeripheralFault> {
        if self.cr1 & value & UE == 0 {
            return Ok(());
        }
        check(self.cr1 ^ value, self.traits.cr1_locked)
    }

    /// Exchange the pins of TX and RX if SWAP is not what it was in `old`.
    fn pins_swap(&mut self, old: u32, cx: &mut BusCx) {
        if (old ^ self.cr1) & SWAP == 0 {
            return;
        }
        let Some(rx_out) = &mut self.pins.rx_out else { return };
        // The write may clear UE too, and TX is on the pin of before then.
        cx.drive(self.pins.tx, Drive::HighZ);
        std::mem::swap(&mut self.pins.tx, rx_out);
        std::mem::swap(&mut self.pins.tx_in, &mut self.pins.rx);
    }

    /// Drop the frame that comes in, as the receiver is disabled.
    fn receiver_stops(&mut self) {
        self.rx_epoch += 1;
        self.arrival = None;
        self.heard = false;
        self.character_end = None;
        self.receiving = false;
        self.in_break = false;
    }

    fn cr1_write(&mut self, mut value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        check(value, self.traits.cr1)?;
        // Section 26.5.4: "the RWU bit cannot be modified by software when RXNE
        // is set" with WAKE set.
        if value & WAKE != 0 && self.sr & RXNE != 0 {
            value = value & !RWU | self.cr1 & RWU;
        }
        // The same section: before setting RWU, "the USART must have received a
        // data byte", or an idle line does not wake it.
        if value & !self.cr1 & RWU != 0 && value & WAKE == 0 && !self.heard {
            return Err(unmodelled(
                "USART mute mode until an idle line (RWU) before the first character",
            ));
        }
        if value & SBK != 0 && self.cr3 & CTSE != 0 && !self.traits.break_without_cts {
            return Err(unmodelled("a USART break character (SBK) with CTSE set"));
        }
        let [over8, _] = self.traits.over8;
        if (self.cr1 ^ value) & over8 != 0 && self.cr1 & value & UE != 0 {
            return Err(unmodelled("changing USART_CR1's OVER8 while UE is set"));
        }
        self.locked_check(value)?;
        if (self.cr1 ^ value) & FORMAT != 0 {
            self.between_frames()?;
        }
        let (was_sending, was_receiving) = (self.transmitter_on(), self.receiver_on());
        let old = std::mem::replace(&mut self.cr1, value);
        let (sending, receiving) = (self.transmitter_on(), self.receiver_on());
        let refused = if (sending || receiving) && self.brr < 16 {
            Some("a USART with USARTDIV below 1")
        } else if was_sending
            && !sending
            && (self.sending && !self.idle() || self.tdr.is_some() || old & SBK != 0)
        {
            // Section 26.3.2.1: it "will corrupt the data on the TX pin".
            Some("disabling the USART transmitter while it is sending")
        } else if value & SBK != 0 && !sending {
            Some("a USART break character (SBK) while the transmitter is disabled")
        } else if self.measuring && !receiving {
            // Section 26.3.6: "the BRR value may be corrupted".
            Some("disabling a USART's receiver during automatic baud rate detection")
        } else {
            None
        };
        if let Some(what) = refused {
            self.cr1 = old;
            return Err(unmodelled(what));
        }
        self.pins_swap(old, cx);
        if was_sending && !sending {
            (self.idle_frame, self.idling, self.sending) = (false, false, false);
        }
        if was_sending != sending {
            cx.drive(self.pins.tx, self.tx_at_rest());
            if self.cr3 & SCEN == 0 {
                cx.drive(self.pins.ck, self.ck_at_rest());
            }
        }
        // PY32F040 Reference Manual V0.2 section 30.3.11: in smartcard mode "No
        // IDLE frames are sent when the TE bit is toggled".
        if !was_sending && sending && self.cr3 & SCEN == 0 {
            self.idle_frame = true;
            self.sending = true;
        }
        if value & RE == 0 && self.cr3 & SCEN == 0 {
            self.block = 0;
        }
        if was_receiving && !receiving {
            self.receiver_stops();
        }
        if value & UE == 0 {
            self.silent_from = None;
        }
        if !was_receiving && receiving {
            self.search_from = cx.cycle;
            self.break_from = cx.cycle;
        }
        if (old ^ value) & UE != 0 {
            let shared = cx.shared_mut::<Shared>();
            shared.clocks.pclk_hold(value & UE != 0);
            self.apb_divider = if self.traits.apb2.is_some_and(|apb2| self.base >= apb2) {
                shared.clocks.apb2_divider()
            } else {
                shared.clocks.apb_divider()
            };
        }
        Ok(())
    }

    fn cr2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        check(value, self.traits.cr2)?;
        let changed = self.cr2 ^ value;
        if changed & (STOP | STOP_HALF | LINEN) != 0 {
            self.between_frames()?;
        }
        if changed & (LINEN | LBDL) != 0 && self.in_break {
            return Err(unmodelled("changing USART_CR2's LINEN or LBDL during a break"));
        }
        if changed & LINEN != 0 {
            self.break_from = cx.cycle;
        }
        if changed & ERSW != 0 && self.cr3 & SCEN == 0 {
            return Err(unmodelled("changing USART_CR2's ERSW without SCEN"));
        }
        let clock = |cr2: u32| match cr2 & CLKEN {
            0 => 0,
            _ => cr2 & (CLKEN | CPOL | CPHA | LBCL),
        };
        // Section 26.3.8: "these bits cannot be changed when the
        // transmitter or receiver is enabled".
        if clock(self.cr2) != clock(value) && (self.transmitter_on() || self.receiver_on()) {
            return Err(unmodelled(
                "changing a USART's CLKEN, CPOL, CPHA or LBCL while it is enabled",
            ));
        }
        self.cr2 = value;
        self.settings_check()
    }

    /// A fault if the bits `changed` of USART_CR3 cannot change now.
    fn cr3_change_check(&self, changed: u32) -> Result<(), PeripheralFault> {
        let on = self.cr1 & UE != 0;
        let [_, over8] = self.traits.over8;
        let refused = [
            (
                self.receiving && changed & self.traits.one_bit != 0,
                "changing USART_CR3's ONEBIT during a frame",
            ),
            (on && changed & HDSEL != 0, "changing USART_CR3's HDSEL while UE is set"),
            (
                on && changed & (IREN | IRLP | SCEN | NACK) != 0,
                "changing USART_CR3's IREN, IRLP, SCEN or NACK while UE is set",
            ),
            // Section 26.5.6: it "can only be written when UE = 0".
            (on && changed & over8 != 0, "changing USART_CR3's OVER8 while UE is set"),
            // The same section has ABRMOD writable with ABREN or UE at 0.
            (
                on && self.cr3 & ABREN != 0 && changed & (ABRMOD | ABRMOD_LONG) != 0,
                "changing USART_CR3's ABRMOD while ABREN and UE are set",
            ),
            (
                self.receiving && changed & (ABREN | ABRMOD | ABRMOD_LONG) != 0,
                "changing USART_CR3's ABREN or ABRMOD during a frame",
            ),
        ];
        match refused.iter().find(|&&(is_so, _)| is_so) {
            Some(&(_, what)) => Err(unmodelled(what)),
            None => Ok(()),
        }
    }

    /// Whether an access with the clock off has no effect in any case, as the
    /// register is 0 and `value`, which is written, is too.
    fn is_idle(&self, addr: u32, value: u32, cx: &mut BusCx) -> bool {
        if !self.traits.without_clock {
            return false;
        }
        let register = match addr - self.base {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::CR3 => self.cr3,
            reg::GTPR if self.traits.gtpr => self.gtpr,
            reg::RTOR if self.traits.extended => self.rtor,
            _ => return false,
        };
        !self.gate.is_on(cx) && register == 0 && value == 0
    }

    fn size_check(&self, addr: u32, size: Size, write: bool) -> Result<(), PeripheralFault> {
        if size != Size::Byte || self.traits.bytes {
            return Ok(());
        }
        if addr - self.base != reg::DR {
            return Err(unmodelled("an access to a byte of a USART's register"));
        }
        if write && self.cr1 & M != 0 {
            return Err(unmodelled("a byte written to a USART's data register with M set"));
        }
        Ok(())
    }

    fn clock_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.gate.is_on(cx) {
            Ok(())
        } else {
            Err(unmodelled("a USART with its clock disabled in RCC"))
        }
    }

    fn register_read(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::SR => {
                self.seen = self.sr & (READ_CLEARS | TC);
                self.sr | self.busy_flags()
            }
            reg::DR => {
                self.clear(RXNE | self.seen & READ_CLEARS);
                u32::from(self.rdr)
            }
            reg::BRR => self.brr,
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::CR3 => self.cr3,
            reg::GTPR if self.traits.gtpr => self.gtpr,
            reg::RTOR if self.traits.extended => self.rtor,
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// TXBUSY and RXBUSY, and bit 31 where it is no flag, on a series that has
    /// them.
    fn busy_flags(&self) -> u32 {
        if !self.traits.extended {
            return 0;
        }
        let sending = if self.shifting { TXBUSY } else { 0 };
        let receiving = if self.receiving { RXBUSY } else { 0 };
        let reserved = if self.traits.card_extended { 0 } else { SR_RESERVED };
        reserved | sending | receiving
    }

    /// The bits of a register above bit 15 that a narrow write reaches with a
    /// copy of its data.
    fn upper(&self, offset: u32) -> u32 {
        let card = self.traits.card_extended;
        match offset {
            _ if !self.traits.extended => 0,
            reg::SR if card => RTOF | TXPE | EOBF,
            reg::CR2 if card => RTOEN | ERSW,
            reg::CR3 if card => RTOIE | EOBIE | TXLSEIE,
            reg::RTOR if card => RTO | BLEN,
            reg::SR => RTOF,
            reg::CR1 => SWAP | DATAINV,
            reg::CR2 => RTOEN,
            reg::CR3 => RTOIE,
            reg::RTOR => RTO,
            _ => 0,
        }
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            // TC, RXNE, LBD and CTS are cleared by writing 0. Puya's HAL sets
            // ABRRQ along the way, as it clears a flag by writing the
            // complement.
            reg::SR => {
                if self.sr & ABRF != 0 && value & (ABRF | ABRRQ) == 0 {
                    // Section 26.3.6 has that clear it, and section 26.5.1 has
                    // the bit read-only.
                    return Err(unmodelled("writing 0 to USART_SR's ABRF without ABRRQ"));
                }
                let requested = if value & ABRRQ != 0 { ABRF | ABRE } else { 0 };
                let cleared = TC | RXNE | LBD | CTS | RTOF | TXPE | EOBF;
                self.clear(!value & cleared | requested);
                if value & EOBF == 0 && self.cr3 & SCEN == 0 {
                    self.block = 0;
                }
            }
            reg::DR => {
                if !self.transmitter_on() {
                    return Err(unmodelled("writing USART_DR while the transmitter is disabled"));
                }
                let pe = if self.traits.write_clears_pe { PE } else { 0 };
                self.clear(TXE | TXLSEF | self.seen & (TC | pe));
                if self.cr3 & SCEN != 0 {
                    self.block = 0;
                }
                self.tdr = Some((value & 0x1FF) as u16);
            }
            reg::BRR => {
                let value = value & 0xFFFF;
                if value != self.brr {
                    self.between_frames()?;
                }
                if (self.transmitter_on() || self.receiver_on()) && value < 16 {
                    return Err(unmodelled("a USART with USARTDIV below 1"));
                }
                self.brr = value;
                self.settings_check()?;
            }
            reg::CR1 => {
                self.cr1_write(value, cx)?;
                self.settings_check()?;
            }
            reg::CR2 => self.cr2_write(value, cx)?,
            reg::CR3 => {
                check(value, self.traits.cr3)?;
                self.cr3_change_check(self.cr3 ^ value)?;
                if value & !self.cr3 & CTSE != 0 {
                    self.cts_seen = cx.cycle;
                }
                self.cr3 = value;
                self.settings_check()?;
            }
            reg::GTPR if self.traits.gtpr => {
                let value = value & 0xFFFF;
                if self.traits.modes && value != self.gtpr && self.cr1 & UE != 0 {
                    return Err(unmodelled("changing USART_GTPR while UE is set"));
                }
                self.gtpr = value;
            }
            reg::RTOR if self.traits.extended => {
                let blen = if self.traits.card_extended { BLEN } else { 0 };
                check(value, &[(!(RTO | blen), "a reserved bit of USART_RTOR")])?;
                self.rtor = value;
            }
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

/// Each access drives RTS and the DMA requests if it changes them.
///
/// The bridge makes a narrower access one of a word (RM0383 rev 4 section
/// 2.1.7), so a byte is written to all of a register. The manual has the
/// USART's registers "accessed by half-words (16 bits) or words (32 bits)"
/// (section 19.6), but an STM32F411RET6 takes a byte so. The registers have 16
/// bits, and the copies above them have no effect.
impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let word = Word::of(addr, size);
        if self.is_idle(word.addr, 0, cx) {
            return Ok(0);
        }
        self.clock_check(cx)?;
        self.size_check(addr, size, false)?;
        let value = self.register_read(word.addr - self.base)?;
        self.outputs_drive(cx);
        Ok(word.read(value))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let word = Word::of(addr, size);
        if self.is_idle(word.addr, value, cx) {
            return Ok(());
        }
        self.clock_check(cx)?;
        self.size_check(addr, size, true)?;
        let offset = word.addr - self.base;
        let reserved = 0xFFFF_0000 & !self.upper(offset);
        self.register_write(offset, word.written_but(value, reserved), cx)?;
        self.outputs_drive(cx);
        Ok(())
    }
}

impl Registers for Regs {
    /// The interrupt, as figure 26-17 has it.
    fn interrupts(&self, cycle: u64) -> u64 {
        // F032 RM figure 27-20 has EIE alone.
        let by_dma = self.cr3 & EIE != 0 && (self.cr3 & DMAR != 0 || self.traits.extended);
        let requested = [
            (TXE, self.cr1 & TXEIE != 0),
            (TC, self.cr1 & TCIE != 0),
            (RXNE, self.cr1 & RXNEIE != 0),
            (IDLE, self.cr1 & IDLEIE != 0),
            (LBD, self.cr2 & LBDIE != 0),
            (CTS, self.cr3 & CTSIE != 0),
            (RTOF, self.cr3 & RTOIE != 0),
            (EOBF, self.cr3 & EOBIE != 0),
            (TXLSEF, self.cr3 & TXLSEIE != 0),
            (PE | TXPE, self.cr1 & PEIE != 0),
            (ORE, self.cr1 & RXNEIE != 0 || by_dma),
            (FE, by_dma),
            (NE, by_dma),
        ]
        .iter()
        .any(|&(flag, enabled)| {
            let set = self.sr & flag;
            enabled
                && (0..32).any(|bit| set >> bit & 1 != 0 && self.raised_at[bit as usize] < cycle)
        });
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() {
            return Ok(false);
        }
        if self.receiving || self.in_break {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode during a frame that the USART receives, whose clock it stops",
            });
        }
        if let Some(fault) = self.missed(cx.nets, cx.clock, cx.cycle) {
            return Err(fault);
        }
        self.slept_at = Some(cx.cycle);
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        if self.cr1 & UE != 0 {
            shared.clocks.pclk_hold(false);
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
