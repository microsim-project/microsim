//! The I2C with two status registers, as on the STM32F4 and Puya's PY32F0. Its
//! registers are laid out as the STM32F1's, not as the STM32G0's.
//!
//! The sections cited are those of the PY32F030 Reference Manual V1.6 ("RM"),
//! unless they name another document. RM0383, the STM32F411's manual, says the
//! same in chapter 18 of rev 4, but for what follows. What a series has of its
//! own is in [`Traits`].
//!
//! # The STM32F4
//!
//! - It has interrupts of its own for the events and for the errors (RM0383
//!   table 70).
//! - It has I2C_OAR2 and 10-bit addresses, as the PY32F040's below.
//! - With POS, a controller acknowledges the first byte whatever ACK is, and
//!   takes ACK for the second at the end of the first. To receive two bytes,
//!   software may clear ACK before the address, before it clears ADDR (section
//!   18.3.3) or after, as Puya's manual has it. An STM32F411RET6 refused the
//!   second byte alone in all three cases, and as late as 6.8 bits into the
//!   first.
//! - I2C_OAR1 is 0 after reset, though its bit 14 "should always be kept at 1
//!   by software" (section 18.6.3). The bit does nothing, as on that chip.
//! - FREQ is 2 to 50 MHz (section 18.6.2), and 4 MHz at least in fast mode
//!   (section 18.3.3).
//! - I2C_FLTR has the noise filters (section 18.6.10). The analogue one can be
//!   turned off, and adds no delay in the model either way. The digital one is
//!   not modelled, and a fault.
//! - It takes half-words and words only (section 18.6), and nothing without its
//!   clock.
//! - A STOP that another device sends in the middle of a byte while START waits
//!   for the bus is a finding: "the Start condition is not properly generated"
//!   (ES0287 rev 6 section 2.9.3). The model sends it.
//! - BERR never rises spuriously in the model, as it may on a chip (ES0287
//!   section 2.9.1). SCL and SDA rise at once, so the set-up time of a repeated
//!   START is never short (sections 2.9.4 and 2.9.6). With NOSTRETCH, a byte
//!   that comes to I2C_DR while SCL is low goes out late without a finding
//!   (section 2.9.5).
//! - Packet error checking and SMBus mode are not modelled, and a fault.
// TODO: measure on an STM32F411 what the checks below ask for.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function drives the signals `<name>_SCL` and
//! `<name>_SDA`, which the GPIO ports route to pins in open-drain
//! alternate-function mode. It reads the lines back through `<name>_SCL_IN` and
//! `<name>_SDA_IN` (see [`crate::input_signal`]).
//!
//! The PY32F040's has more: see below.
//!
//! A line that is low sets BUSY, and a STOP clears it, with PE clear too
//! (section 25.5.6). With PE set the I2C is a target to other controllers, and
//! START makes it a controller from an idle bus to its STOP (section 25.3.2).
//!
//! # As a target
//!
//! The target answers its address in I2C_OAR1 and with ENGC the general call,
//! and sends or receives bytes until a STOP or a repeated START, holding SCL
//! low for software unless NOSTRETCH is set. `target.rs` has the details.
//!
//! # As a controller
//!
//! Setting START sends a START once the bus is idle, or a repeated START after
//! the byte under way, and sets SB (section 25.3.5.2). A read of I2C_SR1 and
//! then a write of the address to I2C_DR clears SB and sends the address. An
//! ACK sets ADDR, which a read of I2C_SR1 and then of I2C_SR2 clears, and a
//! NACK sets AF.
//!
//! Sending (section 25.3.5.4): once ADDR is clear, TxE is set while I2C_DR is
//! empty. The controller takes its byte as the last one has been acknowledged.
//! If there is none by then it sets BTF and holds SCL low. A NACK sets AF.
//!
//! Receiving (section 25.3.5.5): once ADDR is clear the controller reads a
//! byte, answers it with an ACK if ACK is set, and puts it in I2C_DR with RxNE
//! set. If the byte before is still there the new one stays in the shift
//! register, and the controller sets BTF and holds SCL low until I2C_DR is
//! read. With POS, ACK is for the byte after the one being received: the
//! controller takes ACK as ADDR is cleared for the first byte, and as it
//! answers a byte for the next.
//!
//! STOP and START act after the byte under way. After a NACK, received or sent,
//! the controller holds SCL low until one is set. A STOP clears MSL, BUSY and
//! STOP itself.
// TODO: check on hardware: that TxE rises as ADDR is cleared, that a controller
// that has sent a NACK waits for STOP or START, as its use with LAST suggests,
// instead of reading a byte more, and that RxNE rises after the ninth clock.
//!
//! Another controller's 0 where this one sends a 1 sets ARLO and clears MSL
//! (section 25.3.6.3). The controller lets go of the bus, and does not answer
//! the winner as a target before its next START. A START or STOP of another
//! device in the middle of a byte sets BERR and nothing else (section
//! 25.3.6.1).
//!
//! # Timing
//!
//! SCL is low for tLOW from its fall, and high for tHIGH from its release, both
//! from I2C_CCR in periods of PCLK (section 25.5.7). TRISE cycles after the
//! release the controller looks at SCL. If it is still low, as when a target
//! stretches the clock, the high time stops counting until SCL rises (section
//! 25.3.5.1). It reads SDA then. Another controller that pulls SCL low ends the
//! high time, and starts the low time. After SCL falls, SDA changes 300 ns
//! later, by I2C_CR2's FREQ. tHIGH is also the hold time of a START and the
//! set-up time of a repeated START and of a STOP, and tLOW is the bus free
//! time. When the controller has held SCL low for software, SDA changes as it
//! goes on, and SCL rises as long after that as it does without a wait.
// TODO: measure on hardware what the manual does not say: when SDA changes after
// SCL falls, when it is read, and the times around START and STOP. 300 ns is
// the longest fall time of SCL in the I²C specification, which wants SDA to
// change after it (UM10204 rev 7.0, table 11, note 2). Not in the model: the
// delay of the analogue filters, 50 to 260 ns (Datasheet V1.8 table 5-34), and
// what the synchronisation of SCL adds.
//!
//! # Interrupts and DMA
//!
//! The event interrupt is SB, ADDR, STOPF or BTF with ITEVTEN, TxE or RxNE with
//! ITEVTEN and ITBUFEN, and the error interrupt BERR, ARLO, AF or OVR with
//! ITERREN (table 25-1), from the edge after the flag rises. The PY32's are one
//! interrupt.
//!
//! With DMAEN, TxE requests a write of I2C_DR on the signal `<name>_TX_DMA`,
//! and RxNE a read on `<name>_RX_DMA`, which the chip routes to the DMA. With
//! LAST too, a controller answers a byte that comes while the DMA channel has
//! one item left with a NACK (section 25.3.8). So does the STM32F4's with its
//! DMA's streams (RM0383 rev 4 section 18.3.8).
//!
//! # Findings
//!
//! Writing I2C_CR1 while START or STOP is still set is a finding: the bit may
//! be set again (section 25.5.1, note). So is writing I2C_DR while TxE is
//! clear, which overwrites the byte in it (section 25.5.4, note 2).
//!
//! Puya's HAL_I2C_Mem_Read_IT does the first: it sets START again at each TxE
//! interrupt until the repeated START begins. The interrupt that this happens
//! in then sets START for a second time, which breaks the transfer.
//!
//! # The PY32F040's
//!
//! The PY32F040's I2Cs do the same, and the differences are those of the
//! PY32F040 Reference Manual V0.2 chapter 28, cited as "F040 RM". With ENDUAL
//! in I2C_OAR2 the target answers the address there too, and sets DUALF for it
//! (sections 28.5.4 and 28.5.7).
//!
//! A 10-bit address goes out as the header 11110xx0 with its two highest bits
//! and then a byte with the rest (section 28.3.5.3). An ACK of the header that
//! software writes for SB sets ADD10. A read of I2C_SR1 and then a write of the
//! second byte to I2C_DR clears it, and an ACK of that byte sets ADDR. To read,
//! software sends a repeated START and the header 11110xx1. A target with
//! ADDMODE in I2C_OAR1 answers both bytes, and the second header after them,
//! and sets ADDR after the second byte and after the second header (figure
//! 28-3). It does not answer 7-bit addresses then, I2C_OAR2's included.
//!
//! Not modelled there, and a fault: OA2MSK in I2C_OAR2, which that manual
//! names without saying what it does.
// TODO: check on hardware why Puya's application note AN1034E V1.7 section 8 has
// a target clear PE after each STOP, and set it and ACK again. It does not say
// what fails otherwise. The model works either way.
// TODO: check on hardware whether ADDMODE has a say in a controller's ADD10. The
// manual has it for the "slave mode" only.
//!
//! # The PY32F031's
//!
//! The PY32F031's I2Cs have fast mode plus as well, with F+ in I2C_CCR
//! (PY32F031 Reference Manual V0.6 section 27.5.8). SDA changes there 120 ns
//! after SCL falls, unless THOLDDATA_SEL in I2C_TRISE has it change THLDDATA
//! periods of PCLK after it (section 27.5.9).
//!
//! # The PY32F032's
//!
//! The PY32F032's I2C is the PY32F031's with 10-bit addresses, and with more
//! of its own (PY32F032 Reference Manual (Chinese) V0.3 chapter 26). Each flag
//! that requests the event interrupt has an enable in I2C_CR2 (table 26-1). A
//! target also answers the address in I2C_OAR3 with ENTRIPLE, and sets TRIPLEF
//! for it. OA2MSK leaves as many of the low bits of I2C_OAR2's address out of
//! the comparison, which then does not match the reserved addresses 0000xxx and
//! 1111xxx (section 26.3.4).
//!
//! SBUSY in I2C_SR2 is set from a START of another controller to an address
//! that does not match, or to the STOP (section 26.4.7).
// TODO: measure on hardware what the "default hardware calculation data
// retention time" of section 27.5.9 is. The model takes the longest fall time of
// SCL in the I²C specification, as Puya's HAL does for THLDDATA.
//!
//! # Packet error checking
//!
//! The PY32F040's has it. With ENPEC the I2C computes a CRC-8 of all the bytes
//! of a message, addresses included, from its first START over repeated ones to
//! its STOP, with the polynomial x^8 + x^2 + x + 1 (System Management Bus
//! Specification 2.0, "SMBus", section 5.4). I2C_SR2 has it.
//!
//! When to set PEC in I2C_CR1 is in RM0383 rev 4 section 18.3.9, as Puya's
//! manual does not say. A sender sends the CRC once I2C_DR is empty. A receiver
//! takes the byte under way, or with POS the next, for the other's CRC. If it
//! is wrong it sets PECERR and answers with a NACK, whatever ACK says. The CRC
//! goes to I2C_DR as other bytes do.
//!
//! With DMAEN it is a fault: RM0383 has the DMA's last item set PEC, and Puya's
//! manual says nothing.
// TODO: check on hardware when the calculation starts anew: at each START but a
// repeated one in the model.
//!
//! # SMBus mode
//!
//! The PY32F040's I2C1 has it (F040 RM section 28.3.9). With ENARP the target
//! also answers the default address of an SMBus device, 1100001, or with
//! SMBTYPE that of the host, 0001000, and sets SMBDEFAULT or SMBHOST.
//!
//! ALERT pulls SMBA low, and has the target answer the alert response address
//! 0001100, for which it sets SMBALERT. A host sets SMBALERT as SMBA falls.
//!
//! TIMEOUT is set, and the transfer given up, once SCL has been low for 25 ms,
//! once the controller has held it low for software for 10 ms in a byte, or the
//! target for 25 ms in a message (SMBus table 1 and its notes 2, 4 and 5). A
//! controller counts any longer low time than its own as the target's. It then
//! sends a STOP, as soon as SCL is let go. A target lets go of the bus.
// TODO: check on hardware whether TIMEOUT and SMBALERT request the interrupt.
// The model: no, as table 28-2 and ITERREN in section 28.5.2 list neither, where
// RM0383 has both. Check also whether TIMEOUT changes ACK, which section 28.5.1
// says in unclear words (the model: no), whether a host sets SMBALERT for an
// SMBA that is low already (the model: no), and whether the target clears ALERT
// once it has answered (the model: no).
//!
//! # The PY32L090's
//!
//! Its I2Cs have fast mode plus and OA2MSK as the ones above, and SMBus mode
//! with more (PY32L090 Reference Manual (Chinese) V0.2 chapter 29).
//!
//! I2C_TIMEOUTR has the time limits, in periods of PCLK (section 29.3.10.4):
//! with TIMOUTEN, SCL low for (TIMEOUTA + 1) * 2048 of them sets TIMEOUT, or
//! with TIDLE both lines high for (TIMEOUTA + 1) * 4, which it does once for
//! each time that they are. With TEXTEN, so does holding SCL low for software
//! for (TIMEOUTB + 1) * 2048, a controller in a byte and a target in a message.
//! Without the enables there is no limit. A controller does not count what
//! others hold SCL low for. An idle time that the controller would reach
//! itself as it sends a 1 is a fault.
//!
//! TIMEOUT and SMBALERT request the interrupt with ITERREN (table 29-2).
//!
//! Packet error checking works with the DMA (section 29.3.9): the code follows
//! the last byte that the DMA writes, and is the last that it reads. A
//! controller answers the code with a NACK, right or wrong.
// TODO: check on hardware whether an idle time-out does more than set TIMEOUT,
// such as clear BUSY, and from when the limits count if they are turned on with
// the lines as they are to be.
//!
//! # Without the clock
//!
//! RCC may stop the I2C's clock. In a transfer that it takes part in, or with
//! START set, that is a finding. It holds the lines as they were until the
//! clock is back, and then goes on. It sees nothing of what happens on the bus
//! meanwhile. With an APB prescaler above 1 that is a fault, as PCLK need not
//! have an edge where the I2C goes on.
//!
//! No document says what a register does with the clock off in RCC. Puya's HAL
//! clears PE in I2C_CR1 as it deinitialises an I2C, before it has ever enabled
//! the clock. The model of the PY32's has that work while the register is 0: it
//! reads as 0, and writing 0 does nothing. Any other access with the clock off
//! is a fault.
//!
//! # Not modelled
//!
//! A fault when selected: packet error checking but on the PY32F040 and the
//! PY32L090, setting START and STOP together, STOP or a repeated START with a
//! byte in I2C_DR that is still to go out, STOP as a target, clearing PE during
//! a transfer that the I2C takes part in, and an I2C_CR2 whose FREQ is not
//! PCLK's frequency.
//!
//! So is another device that pulls SCL or SDA low as the controller sends a
//! repeated START or a STOP.
// TODO: check on hardware whether the I2C has packet error checking. Section
// 25.2, PECERR in section 25.5.5 and Puya's SVD tell of it. Section 25.5.1 has
// its bits as reserved, Puya's header leaves them out, section 25.5.6 has no
// field for the PEC, and Puya's drivers do not use it. Check also what START
// and STOP do together: the manual does not say which comes first.
// TODO: Puya's application note AN1065 V1.6 section 5 says that BUSY gets stuck
// after PF0 and PF1 are set up as SCL and SDA, until the module is reset. The
// model's BUSY is set then only if a line is low. The note also has the DMA's
// addresses set before DMAEN, without saying what fails otherwise. The model
// works either way.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::dmamux::{Requests, request_of};
use crate::gate::{self, Gate, Hold};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

mod bus;
mod controller;
mod target;

use bus::{Bus, Event, Stopped};
use controller::Controller;
use target::Target;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const OAR1: u32 = 0x08;
    /// Not on the PY32F030.
    pub const OAR2: u32 = 0x0C;
    pub const DR: u32 = 0x10;
    pub const SR1: u32 = 0x14;
    pub const SR2: u32 = 0x18;
    pub const CCR: u32 = 0x1C;
    pub const TRISE: u32 = 0x20;
    /// Only on the STM32F4.
    pub const FLTR: u32 = 0x24;
    /// Only on a series with
    /// [`Traits::smbus_extended`](super::Traits::smbus_extended).
    pub const TIMEOUTR: u32 = 0x24;
    /// Only on a series with [`Traits::extended`](super::Traits::extended).
    pub const OAR3: u32 = 0x28;
}

// I2C_CR1, section 25.5.1.
pub const PE: u32 = 1 << 0;
/// SMBus mode, not on the PY32F030.
pub const SMBUS: u32 = 1 << 1;
pub const SMBTYPE: u32 = 1 << 3;
pub const ENARP: u32 = 1 << 4;
pub const ENPEC: u32 = 1 << 5;
pub const ENGC: u32 = 1 << 6;
pub const NOSTRETCH: u32 = 1 << 7;
pub const START: u32 = 1 << 8;
pub const STOP: u32 = 1 << 9;
pub const ACK: u32 = 1 << 10;
pub const POS: u32 = 1 << 11;
pub const PEC: u32 = 1 << 12;
pub const ALERT: u32 = 1 << 13;
pub const SWRST: u32 = 1 << 15;

// I2C_CR2, section 25.5.2.
pub const FREQ: u32 = 0x3F;
pub const ITERREN: u32 = 1 << 8;
pub const ITEVTEN: u32 = 1 << 9;
pub const ITBUFEN: u32 = 1 << 10;
pub const DMAEN: u32 = 1 << 11;
pub const LAST: u32 = 1 << 12;
/// The enables of the flags on a series with [`Traits::extended`], which are in
/// the places of the flags in I2C_SR1 and this far above them.
const FLAG_ENABLES: u32 = 16;
/// The flags that request the event interrupt.
const EVENTS: u32 = SB | ADDR | BTF | ADD10 | STOPF | RXNE | TXE;

// I2C_OAR1 and I2C_OAR2, F040 RM sections 28.5.3 and 28.5.4.
pub const ADDMODE: u32 = 1 << 15;
/// The address in I2C_OAR1 with ADDMODE.
pub const ADD: u32 = 0x3FF;
pub const ENDUAL: u32 = 1 << 0;
/// The address mask in I2C_OAR2.
pub const OA2MSK: u32 = 0b111 << 8;
/// In I2C_OAR3, PY32F032 Reference Manual (Chinese) V0.3 section 26.4.10.
pub const ENTRIPLE: u32 = 1 << 0;

// I2C_SR1, section 25.5.5.
pub const SB: u32 = 1 << 0;
pub const ADDR: u32 = 1 << 1;
pub const BTF: u32 = 1 << 2;
/// Not on the PY32F030.
pub const ADD10: u32 = 1 << 3;
pub const STOPF: u32 = 1 << 4;
pub const RXNE: u32 = 1 << 6;
pub const TXE: u32 = 1 << 7;
pub const BERR: u32 = 1 << 8;
pub const ARLO: u32 = 1 << 9;
pub const AF: u32 = 1 << 10;
pub const OVR: u32 = 1 << 11;
/// These are not on the PY32F030.
pub const PECERR: u32 = 1 << 12;
pub const TIMEOUT: u32 = 1 << 14;
pub const SMBALERT: u32 = 1 << 15;

// I2C_SR2, section 25.5.6.
pub const MSL: u32 = 1 << 0;
pub const BUSY: u32 = 1 << 1;
pub const TRA: u32 = 1 << 2;
/// Only on a series with [`Traits::extended`].
pub const TRIPLEF: u32 = 1 << 3;
pub const SBUSY: u32 = 1 << 16;
pub const GENCALL: u32 = 1 << 4;
pub const SMBDEFAULT: u32 = 1 << 5;
pub const SMBHOST: u32 = 1 << 6;
pub const DUALF: u32 = 1 << 7;
/// The place of the packet error code.
const PEC_CODE: u32 = 8;

// I2C_CCR, section 25.5.7.
pub const CCR: u32 = 0xFFF;
/// F+ on the PY32F031, whose I2C_TRISE has the two after it.
pub const FP: u32 = 1 << 13;
pub const DUTY: u32 = 1 << 14;
pub const FS: u32 = 1 << 15;

// I2C_TRISE, PY32F031 Reference Manual V0.6 section 27.5.9.
pub const THLDDATA: u32 = 0x1F << 7;
pub const THOLDDATA_SEL: u32 = 1 << 12;

// I2C_TIMEOUTR, PY32L090 Reference Manual (Chinese) V0.2 section 29.8.10.
pub const TIMEOUTA: u32 = 0xFFF;
pub const TIDLE: u32 = 1 << 12;
pub const TIMOUTEN: u32 = 1 << 15;
pub const TIMEOUTB: u32 = 0xFFF << 16;
pub const TEXTEN: u32 = 1 << 31;

// I2C_FLTR, RM0383 section 18.6.10.
pub const DNF: u32 = 0xF;
pub const ANOFF: u32 = 1 << 4;

/// The flags of I2C_SR1 that ITERREN lets request the interrupt.
const ERRORS: u32 = BERR | ARLO | AF | OVR | PECERR;

/// The flags of I2C_SR1 that software clears by writing 0. The rest is
/// read-only.
const CLEARED: u32 = ERRORS | TIMEOUT | SMBALERT;

/// The bits of I2C_CR1 that every series has a model of.
pub const CR1: u32 = PE | ENGC | NOSTRETCH | START | STOP | ACK | POS | SWRST;

/// The registers of the STM32F4's I2C, with the reset values of RM0383 section
/// 18.6.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "OAR1", offset: reg::OAR1, reset: Some(0) },
    ModelledRegister { name: "OAR2", offset: reg::OAR2, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
    ModelledRegister { name: "TRISE", offset: reg::TRISE, reset: Some(2) },
    ModelledRegister { name: "FLTR", offset: reg::FLTR, reset: Some(0) },
];

/// Bits of a register, by its offset, that a series refuses to have set, and
/// what the fault calls them. The first that match name it.
pub type Refused = &'static [(u32, u32, &'static str)];

/// What every series refuses.
const REFUSED: Refused = &[
    (reg::CR2, !(FREQ | ITERREN | ITEVTEN | ITBUFEN | DMAEN | LAST), "a reserved bit of I2C_CR2"),
    (reg::DR, !0xFF, "a reserved bit of I2C_DR"),
    (reg::CCR, !(CCR | DUTY | FS), "a reserved bit of I2C_CCR"),
    (reg::TRISE, !0x3F, "a reserved bit of I2C_TRISE"),
];

/// What I2C_CR2, I2C_CCR and I2C_TRISE have besides on a series with
/// [`Traits::fast_plus`].
const FAST_PLUS: &[(u32, u32)] = &[(reg::CR2, 1 << 6), (reg::CCR, FP), (reg::TRISE, 0x1FC0)];

/// The bits of packet error checking in I2C_CR1.
pub const PACKET_ERROR_CHECKING: (u32, u32, &str) =
    (reg::CR1, ENPEC | PEC, "the I2C's packet error checking (ENPEC, PEC)");

/// The bits of SMBus mode in I2C_CR1, on a series that has it.
pub const SMBUS_MODE: (u32, u32, &str) = (
    reg::CR1,
    SMBUS | SMBTYPE | ENARP | ALERT,
    "the I2C's SMBus mode (SMBUS, SMBTYPE, ENARP, ALERT)",
);

/// What sets the I2C of one series apart from that of another.
pub struct Traits {
    /// What it refuses beside what every series does.
    pub refused: Refused,
    /// What is wrong with a value for I2C_OAR1, if anything beside that is.
    pub check_oar1: fn(u32) -> Option<&'static str>,
    /// It has I2C_OAR2, and 10-bit addresses with ADD10 and ADDMODE.
    pub addresses: bool,
    /// It has I2C_FLTR.
    pub filter: bool,
    /// It has I2C_TRISE. Without it a controller looks at SCL as it lets go of
    /// it.
    pub has_trise: bool,
    /// It has SMBus mode, with the pin SMBA. What [`Traits::refused`] has of it
    /// stays a fault.
    pub smbus: bool,
    /// It has what the PY32L090's has more for SMBus: the time limits of
    /// I2C_TIMEOUTR, packet error checking with the DMA, and TIMEOUT and
    /// SMBALERT among the errors that request the interrupt.
    pub smbus_extended: bool,
    /// With POS, a controller acknowledges its first byte whatever ACK is, and
    /// does not take ACK for it as ADDR is cleared.
    pub acks_first: bool,
    /// I2C_OAR1 and I2C_TRISE after reset.
    pub oar1: u32,
    pub trise: u32,
    /// The least FREQ, and the least in fast mode, if the model checks it.
    pub least_freq: Option<(u32, u32)>,
    /// A FREQ that is not PCLK's frequency is a finding, and not a fault: it
    /// only gives SDA another hold time.
    pub takes_wrong_freq: bool,
    /// The shortest low and high times of SCL in standard and in fast mode, in
    /// nanoseconds, if the model checks them. Less is a finding.
    pub least_times: Option<[(u64, u64); 2]>,
    /// TxE rises together with ADDR, and not as ADDR is cleared.
    pub txe_with_addr: bool,
    /// Writing 0 to ADDR while it is set does nothing, as the manual has it as
    /// read-only. Otherwise that is a fault.
    pub addr_is_read_only: bool,
    /// A controller answers the other's packet error code with a NACK, though
    /// it is right.
    pub nacks_code: bool,
    /// An enable in I2C_CR2 for each flag that requests the event interrupt, in
    /// place of ITEVTEN and ITBUFEN, a third address in I2C_OAR3, and SBUSY in
    /// I2C_SR2: PY32F032 Reference Manual (Chinese) V0.3 chapter 26.
    pub extended: bool,
    /// It has fast mode plus, FREQ and TRISE with 7 bits, and SDA's hold time
    /// in I2C_TRISE.
    pub fast_plus: bool,
    /// Whether I2C_CR1 works as 0 without the clock.
    pub without_clock: bool,
    /// The number of a request of a peripheral at the DMA's router, if the chip
    /// has one.
    pub request: fn(&str, &str) -> Option<u32>,
    /// The erratum of a misplaced STOP while START is set, if it has one.
    pub misplaced_stop: Option<&'static str>,
    /// What losing the bus to another controller is reported as, if the vendor
    /// rules that out.
    pub lost_bus: Option<&'static str>,
}

/// The STM32F4's. RM0383 rev 4 chapter 18.
const TRAITS: Traits = Traits {
    refused: &[
        PACKET_ERROR_CHECKING,
        SMBUS_MODE,
        (reg::CR1, !CR1, "a reserved bit of I2C_CR1"),
        (reg::OAR1, !(ADDMODE | 1 << 14 | ADD), "a reserved bit of I2C_OAR1"),
        (reg::OAR2, !0xFF, "a reserved bit of I2C_OAR2"),
        (reg::FLTR, DNF, "the I2C's digital noise filter (DNF)"),
        (reg::FLTR, !ANOFF, "a reserved bit of I2C_FLTR"),
    ],
    check_oar1: |_| None,
    addresses: true,
    filter: true,
    has_trise: true,
    smbus: false,
    smbus_extended: false,
    acks_first: true,
    oar1: 0,
    trise: 2,
    least_freq: Some((2, 4)),
    takes_wrong_freq: false,
    least_times: None,
    // Section 18.6.6: "TxE is not set during address phase." ST's standard
    // library waits for both flags in one read of I2C_SR1 (its
    // I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED), before it clears ADDR.
    // TODO: measure on an STM32F411 when TxE rises.
    txe_with_addr: false,
    addr_is_read_only: true,
    nacks_code: false,
    extended: false,
    fast_plus: false,
    without_clock: false,
    // The DMA's streams each serve fixed requests.
    request: |_, _| None,
    misplaced_stop: Some(
        "a START may not be sent properly if another controller sends a STOP in the middle of a \
         byte while START is set (ES0287 rev 6 section 2.9.3)",
    ),
    lost_bus: None,
};

/// The signals of the I2C.
pub const SIGNALS: &[(&str, Direction)] = &[("SCL", Direction::Both), ("SDA", Direction::Both)];

/// The signals of an I2C with SMBus mode.
pub const SMBUS_SIGNALS: &[(&str, Direction)] =
    &[("SCL", Direction::Both), ("SDA", Direction::Both), ("SMBA", Direction::Both)];

/// A line of the bus: the I2C's driver on its signal, and the signal
/// that reads the pin back.
#[derive(Clone, Copy)]
struct Line {
    driver: DriverId,
    input: NetId,
}

/// Add an I2C interface, with its SCL and SDA signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&TRAITS, description, cx);
}

/// Add an I2C interface with the `traits` of its series.
pub fn add_with(traits: &'static Traits, description: &PeripheralDescription, cx: &mut Context) {
    let name = &description.name;
    let mut line = |signal: &str| {
        let signal = format!("{name}_{signal}");
        let output = cx.signal(&signal);
        let driver = cx.sim.driver_add(output, INTERNAL);
        Line { driver, input: cx.signal(&input_signal(&signal)) }
    };
    let (scl, sda) = (line("SCL"), line("SDA"));
    let smba = traits.smbus.then(|| line("SMBA"));
    let irqs = match *description.interrupts.as_slice() {
        [irq] => [irq, irq],
        [events, errors] => [events, errors],
        _ => panic!("the I2C has one interrupt or two"),
    };
    let regs = Regs {
        traits,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irqs,
        scl,
        sda,
        smba,
        alert: Drive::HighZ,
        dma: ["RX", "TX"].map(|dir| (request_of(name, dir), (traits.request)(name, dir))),
        requests: Requests::add(name, cx),
        state: State::new(traits),
        pclk: 1,
        enabled: 0,
        free_at: 0,
        timed_from: 0,
        requested_before: 0,
        changed_at: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

async fn behaviour(cx: Cx<Regs>) {
    match cx.regs(|regs| regs.smba) {
        None => bus_follow(cx).await,
        Some(smba) => {
            type Endless = std::pin::Pin<Box<dyn Future<Output = ()> + Send>>;
            let both: [Endless; 2] =
                [Box::pin(bus_follow(cx)), Box::pin(alert_follow(cx, smba.input))];
            first(both).await;
        }
    }
}

/// Set SMBALERT each time SMBA falls, as an SMBus host.
async fn alert_follow(cx: Cx<Regs>, smba: NetId) {
    const HOST: u32 = PE | SMBUS | SMBTYPE;
    let mut was_low = false;
    loop {
        let is_low = cx.level(smba) == Level::Low;
        if is_low && !was_low && cx.regs(|regs| regs.state.cr1 & HOST == HOST) {
            bus::change(&cx, |state| state.sr1 |= SMBALERT);
        }
        was_low = is_low;
        cx.changed(smba).await;
    }
}

/// Follow the bus, and run the transfers of both roles: the controller's from
/// START to STOP, and the target's from another controller's START.
async fn bus_follow(cx: Cx<Regs>) {
    let mut bus = Bus::new(&cx);
    loop {
        let event = bus.look();
        bus.time_out_if_idle();
        let result = if event == Event::Start && cx.regs(|regs| regs.state.cr1 & PE != 0) {
            Target::new(&mut bus).run().await
        } else {
            match cx.regs(|regs| regs.may_start()) {
                Some(cycle) if cycle <= cx.now() => {
                    let result = Controller::new(&mut bus).run().await;
                    bus.resume();
                    result
                }
                cycle => {
                    let limits = [bus.low_limit(), bus.idle_limit()];
                    bus.wait(limits.into_iter().chain([cycle]).flatten().min()).await;
                    Ok(())
                }
            }
        };
        // A reset released the lines. A fault stops the machine.
        if let Err(Stopped::Faulted) = result {
            std::future::pending::<()>().await;
        }
    }
}

/// What a reset clears.
#[derive(Clone, Debug, Default)]
struct State {
    cr1: u32,
    cr2: u32,
    oar1: u32,
    oar2: u32,
    oar3: u32,
    ccr: u32,
    trise: u32,
    fltr: u32,
    timeoutr: u32,
    /// I2C_SR1, but for TxE: see [`State::sr1`].
    sr1: u32,
    sr2: u32,
    /// The packet error code.
    pec: u8,
    /// The address byte written to I2C_DR for SB or ADD10.
    address: Option<u8>,
    /// The byte in I2C_DR that is to be sent.
    tx: Option<u8>,
    /// The last byte received into I2C_DR.
    rx: u8,
    /// A byte received while RxNE was set, still in the shift register.
    shift: Option<u8>,
    /// The last byte that went from I2C_DR to a controller.
    sent: u8,
    /// The I2C sends the bytes of the transfer under way, as I2C_DR gets them.
    sending: bool,
    /// The DMA has written its last byte to I2C_DR, which the packet error code
    /// follows.
    code_due: bool,
    /// The transfer under way is the controller's own.
    controlling: bool,
    /// The transfer under way is to this target, which has not had or sent a
    /// NACK.
    addressed: bool,
    /// I2C_SR1 was read since SB or ADD10 was set: a write to I2C_DR clears it.
    seen_sb: bool,
    /// I2C_SR1 was read with ADDR set: a read of I2C_SR2 clears ADDR.
    seen_addr: bool,
    /// I2C_SR1 was read with STOPF set: a write to I2C_CR1 clears STOPF.
    seen_stopf: bool,
    /// The access before this one was a read of I2C_SR1, which has a read of
    /// I2C_SR2 clear ADDR too.
    after_sr1: bool,
}

impl State {
    fn new(traits: &Traits) -> State {
        State { oar1: traits.oar1, trise: traits.trise, ..State::default() }
    }

    fn sr1(&self) -> u32 {
        self.sr1 | if self.sending && self.tx.is_none() { TXE } else { 0 }
    }

    fn busy(&self) -> bool {
        self.sr2 & BUSY != 0
    }

    /// Whether the I2C takes part in a transfer, as a controller or a target.
    fn transferring(&self) -> bool {
        self.controlling || self.addressed
    }

    /// Whether ACK and POS ask for an ACK of the byte that has come in, where
    /// `before` is ACK as the byte before was answered.
    fn acknowledges(&self, before: &mut bool) -> bool {
        let now = self.cr1 & ACK != 0;
        let before = std::mem::replace(before, now);
        if self.cr1 & POS != 0 { before } else { now }
    }

    /// Whether there is a byte to send: one in I2C_DR, or the packet error
    /// code.
    fn has_byte(&self) -> bool {
        self.tx.is_some() || self.sending && (self.cr1 & PEC != 0 || self.code_due)
    }

    /// Take that byte.
    fn next_byte(&mut self) -> Option<u8> {
        if !self.has_byte() {
            return None;
        }
        let byte = self.tx.take().unwrap_or_else(|| {
            self.cr1 &= !PEC;
            self.code_due = false;
            self.pec
        });
        self.count(byte);
        Some(byte)
    }

    /// Take a byte of the message into the packet error code.
    fn count(&mut self, byte: u8) {
        if self.cr1 & ENPEC != 0 {
            self.pec = (0..8).fold(self.pec ^ byte, |code, _| {
                code << 1 ^ if code & 0x80 != 0 { 0b111 } else { 0 }
            });
        }
    }

    /// Take a received byte into the packet error code, and check it if PEC
    /// says that it is the other's. With POS that is the byte after the one for
    /// which PEC was set, which `before` tells. With `by_dma` it is the code
    /// without PEC. Returns whether it is right, if it is the code.
    fn check(&mut self, byte: u8, before: &mut bool, by_dma: bool) -> Option<bool> {
        let now = self.cr1 & PEC != 0;
        let before = std::mem::replace(before, now);
        let is_code = by_dma || if self.cr1 & POS != 0 { before } else { now };
        let is_right = !is_code || byte == self.pec;
        if is_code {
            self.cr1 &= !PEC;
        }
        if !is_right {
            self.sr1 |= PECERR;
        }
        self.count(byte);
        is_code.then_some(is_right)
    }

    /// Whether I2C_DR has a byte that was not read.
    fn is_full(&self) -> bool {
        self.sr1 & RXNE != 0
    }

    /// Put a byte that has come in into I2C_DR. If that is full the byte stays
    /// in the shift register, with BTF set. Returns whether it does.
    fn store(&mut self, byte: u8) -> bool {
        if self.is_full() {
            self.shift = Some(byte);
            self.sr1 |= BTF;
            return true;
        }
        self.rx = byte;
        self.sr1 |= RXNE;
        false
    }

    /// What a START or a STOP clears.
    fn transfer_end(&mut self) {
        self.sr1 &= !BTF;
        self.sr2 &= !(TRA | GENCALL | DUALF | TRIPLEF | SMBHOST | SMBDEFAULT);
        self.cr1 &= !PEC;
        self.code_due = false;
        self.sending = false;
        self.addressed = false;
        self.tx = None;
        self.seen_sb = false;
    }
}

/// The registers, and what the model needs beside them.
#[derive(Clone)]
pub struct Regs {
    traits: &'static Traits,
    base: u32,
    names: Names,
    gate: Gate,
    /// The interrupts of the events and of the errors, which may be one.
    irqs: [u32; 2],
    scl: Line,
    sda: Line,
    /// SMBA, in SMBus mode, and what the I2C last drove on it.
    smba: Option<Line>,
    alert: Drive,
    /// The signals of the RX and the TX request, and their numbers at the DMA's
    /// router.
    dma: [(String, Option<u32>); 2],
    requests: Requests,
    state: State,
    /// HCLK cycles per PCLK period, from when PE was set.
    pclk: u64,
    /// Counts PE being cleared and resets, so that a run of the controller can
    /// tell that one happened since it began.
    enabled: u64,
    /// When the last STOP came.
    free_at: u64,
    /// From when the limit of TIMEOUTA counts at the earliest.
    timed_from: u64,
    /// The interrupt requests before their last change, and the cycle of that
    /// change.
    requested_before: u64,
    changed_at: u64,
}

impl Regs {
    /// SCL's low and high times, in periods of PCLK (section 25.5.7).
    fn clock(&self) -> (u64, u64) {
        let ccr = u64::from(self.state.ccr & CCR);
        match (self.state.ccr & FS != 0, self.state.ccr & DUTY != 0) {
            // PY32F031 Reference Manual V0.6 section 27.5.8, where FS does not
            // matter.
            (_, duty) if self.state.ccr & FP != 0 => {
                if duty {
                    (3 * ccr, 2 * ccr)
                } else {
                    (5 * ccr, 3 * ccr)
                }
            }
            (false, _) => (ccr, ccr),
            (true, false) => (2 * ccr, ccr),
            (true, true) => (16 * ccr, 9 * ccr),
        }
    }

    /// FREQ in I2C_CR2.
    fn freq(&self) -> u32 {
        self.state.cr2 & self.freq_mask()
    }

    fn freq_mask(&self) -> u32 {
        if self.traits.fast_plus { FREQ | 1 << 6 } else { FREQ }
    }

    /// The periods of PCLK from SCL's fall to a change of SDA: 300 ns by FREQ,
    /// or 120 ns in fast mode plus, unless THLDDATA has them.
    fn hold(&self) -> u64 {
        if self.state.trise & THOLDDATA_SEL != 0 {
            return u64::from((self.state.trise & THLDDATA) / (THLDDATA & THLDDATA.wrapping_neg()));
        }
        let ns = if self.state.ccr & FP != 0 { 120 } else { 300 };
        (u64::from(self.freq()) * ns).div_ceil(1000)
    }

    /// TRISE in I2C_TRISE, in periods of PCLK.
    fn rise(&self) -> u32 {
        self.state.trise & if self.traits.fast_plus { 0x7F } else { 0x3F }
    }

    /// If START is set and the bus is idle, the cycle at which the START can
    /// come.
    fn may_start(&self) -> Option<u64> {
        let start = self.state.cr1 & START != 0 && !self.state.busy();
        start.then(|| self.free_at + self.clock().0 * self.pclk)
    }

    /// What is wrong with FREQ, if anything is. Section 25.5.2: it "must be
    /// configured with the value of the APB clock frequency". Puya's HAL rounds
    /// it down.
    // Not checked on the PY32: the least FREQ, which is 4 MHz, or 12 MHz in
    // fast mode, in section 25.5.2, 2 or 4 MHz in sections 25.3.4 and 25.3.5,
    // and 2 or 9 MHz in table 5-33 of the Datasheet V1.8.
    fn wrong_frequency(&self, cx: &BusCx) -> Option<&'static str> {
        let pclk = cx.shared::<Shared>().clocks.hclk() / self.pclk;
        let freq = self.freq();
        // RM0383 section 18.3.3: "at least: 2 MHz in Sm mode, 4 MHz in Fm
        // mode". That PCLK does not exceed 50 MHz is RCC's to check.
        if let Some((standard, fast)) = self.traits.least_freq
            && freq < if self.state.ccr & FS != 0 { fast } else { standard }
        {
            return Some("an I2C_CR2 FREQ below the least that the manual allows");
        }
        // PY32F031 Reference Manual V0.6 section 27.3.4: 16 MHz "in Fast mode
        // plus".
        if self.state.ccr & FP != 0 && freq < 16 {
            return Some("an I2C_CR2 FREQ below the 16 MHz of fast mode plus");
        }
        (!self.traits.takes_wrong_freq && self.is_off(pclk))
            .then_some("an I2C_CR2 FREQ that is not PCLK's frequency in MHz")
    }

    /// Whether FREQ is not `pclk`, in hertz.
    fn is_off(&self, pclk: u64) -> bool {
        pclk.abs_diff(u64::from(self.freq()) * 1_000_000) >= 1_000_000
    }

    /// What works by luck in a transfer with these settings, as a controller or
    /// a target.
    fn risks(&self, is_controller: bool, cx: &BusCx) -> [Option<Finding<()>>; 2] {
        const FREQUENCY: &str = "SDA's hold time, from an I2C_CR2 FREQ that is not PCLK's";
        let pclk = cx.shared::<Shared>().clocks.hclk() / self.pclk;
        let is_off = self.traits.takes_wrong_freq && self.is_off(pclk);
        let is_fast = self.state.ccr & FS != 0;
        let is_short = self.traits.least_times.is_some_and(|times| {
            let (low, high) = self.clock();
            let (least_low, least_high) = times[usize::from(is_fast)];
            let lasts = |periods: u64, ns: u64| periods * 1_000_000_000 >= ns * pclk;
            is_controller && !(lasts(low, least_low) && lasts(high, least_high))
        });
        let time = cx.time();
        [
            is_off.then(|| Finding::unknown_frequency(time, FREQUENCY)),
            is_short.then(|| Finding::clock_frequency(self.scl.input, time, "an I2C controller")),
        ]
    }

    /// What keeps the controller from sending a START with these settings, if
    /// anything does.
    fn unusable(&self, cx: &BusCx) -> Option<&'static str> {
        let ccr = self.state.ccr;
        let wrong = self.wrong_frequency(cx);
        if wrong.is_some() {
            return wrong;
        }
        // Section 25.5.7, note 1.
        let least = if ccr & (FS | FP) != 0 && ccr & DUTY != 0 { 1 } else { 4 };
        if ccr & CCR < least {
            return Some("an I2C_CCR below the least that the manual allows");
        }
        // The high time could end before the controller looks at SCL.
        let (low, high) = self.clock();
        if u64::from(self.rise()) >= high {
            return Some("an I2C_TRISE that is not below SCL's high time");
        }
        if self.state.trise & THOLDDATA_SEL != 0 && self.hold() >= low {
            return Some("an I2C_TRISE THLDDATA that is not below SCL's low time");
        }
        // Each 1 that the controller sends would be an idle bus.
        if self.idle_limit().is_some_and(|limit| limit <= high * self.pclk) {
            return Some("an I2C_TIMEOUTR TIMEOUTA that is not above SCL's high time, with TIDLE");
        }
        None
    }

    /// Whether LAST asks for a NACK for the byte being received: the DMA
    /// channel that reads I2C_DR has one item left.
    ///
    /// Section 25.3.8: "the DMA controller sends a hardware signal EOT_1, which
    /// corresponds to DMA transmission (byte number - 1). If the LAST bit is
    /// set in the I2C_CR2 register, the hardware will automatically send a NACK
    /// after sending the next byte after EOT_1."
    fn last_by_dma(&self, cx: &BusCx) -> bool {
        self.state.cr2 & LAST != 0 && self.last_item_left(cx)
    }

    /// Whether the DMA channel that reads I2C_DR has one item left.
    fn last_item_left(&self, cx: &BusCx) -> bool {
        let (signal, line) = &self.dma[0];
        let progress = || cx.shared::<Shared>().dma.progress(signal, *line);
        self.state.cr2 & DMAEN != 0 && progress().is_some_and(|progress| progress.left == 1)
    }

    /// Whether the byte being received is the packet error code as it is the
    /// DMA's last.
    ///
    /// PY32L090 Reference Manual (Chinese) V0.2 section 29.3.9: when the I2C
    /// "receives an EOT_1 signal" from the DMA, it takes the next byte for the
    /// code.
    fn code_by_dma(&self, cx: &BusCx) -> bool {
        self.state.cr1 & ENPEC != 0 && self.last_item_left(cx)
    }

    /// Whether the DMA is writing its last item to I2C_DR, which the packet
    /// error code follows: the EOT signal of the same section.
    fn last_item_comes(&self, cx: &BusCx) -> bool {
        let (signal, line) = &self.dma[1];
        let progress = || cx.shared::<Shared>().dma.progress(signal, *line)?.serving;
        self.state.cr1 & ENPEC != 0
            && self.state.cr2 & DMAEN != 0
            && progress().is_some_and(|serving| serving.last)
    }

    /// Whether the limit of TIMEOUTA is on.
    fn is_timed(&self) -> bool {
        self.state.cr1 & (PE | SMBUS) == PE | SMBUS && self.state.timeoutr & TIMOUTEN != 0
    }

    /// For how many cycles SCL may be low, with TIDLE clear. PY32L090 Reference
    /// Manual (Chinese) V0.2 section 29.3.10.4.
    fn low_limit(&self) -> Option<u64> {
        let periods = (u64::from(self.state.timeoutr & TIMEOUTA) + 1) * 2048;
        (self.is_timed() && self.state.timeoutr & TIDLE == 0).then_some(periods * self.pclk)
    }

    /// For how many cycles both lines may be high, with TIDLE set.
    fn idle_limit(&self) -> Option<u64> {
        let periods = (u64::from(self.state.timeoutr & TIMEOUTA) + 1) * 4;
        (self.is_timed() && self.state.timeoutr & TIDLE != 0).then_some(periods * self.pclk)
    }

    /// For how many cycles the I2C may hold SCL low for software.
    fn extension_limit(&self) -> Option<u64> {
        let periods = (u64::from((self.state.timeoutr & TIMEOUTB) >> 16) + 1) * 2048;
        let on = self.state.cr1 & (PE | SMBUS) == PE | SMBUS && self.state.timeoutr & TEXTEN != 0;
        on.then_some(periods * self.pclk)
    }

    /// Drive the DMA requests that changed (section 25.3.8) and SMBA, and tell
    /// the gate what closing it does from now on.
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        if let Some(smba) = self.smba {
            let alert = match self.state.cr1 & (SMBUS | ALERT) {
                0 => Drive::HighZ,
                SMBUS => Drive::High,
                _ => Drive::Low,
            };
            if std::mem::replace(&mut self.alert, alert) != alert {
                cx.drive(smba.driver, alert);
            }
        }
        let sr1 = if self.state.cr2 & DMAEN != 0 { self.state.sr1() } else { 0 };
        for (driver, drive) in self.requests.changes([sr1 & TXE != 0, sr1 & RXNE != 0]) {
            cx.drive(driver, drive);
        }
        let hold = self.hold_of_gate();
        gate::hold_tell(self.gate, hold, cx);
    }

    /// What closing the gate does to the I2C.
    fn hold_of_gate(&self) -> Hold {
        if self.state.cr1 & START == 0 && !self.state.transferring() {
            Hold::Idle
        } else if self.pclk > 1 {
            Hold::Unstoppable("stopping the clock of a busy I2C with an APB prescaler above 1")
        } else {
            Hold::Working("an I2C interface")
        }
    }

    // ---- interrupts ----

    /// The lines of the interrupts requested. Table 25-1.
    fn request(&self) -> u64 {
        let (sr1, cr2) = (self.state.sr1(), self.state.cr2);
        let enabled = if self.traits.extended {
            cr2 >> FLAG_ENABLES
        } else if cr2 & ITEVTEN == 0 {
            0
        } else if cr2 & ITBUFEN == 0 {
            !(TXE | RXNE)
        } else {
            !0
        };
        let event = sr1 & EVENTS & enabled != 0;
        let more = if self.traits.smbus_extended { TIMEOUT | SMBALERT } else { 0 };
        let error = cr2 & ITERREN != 0 && sr1 & (ERRORS | more) != 0;
        u64::from(event) << self.irqs[0] | u64::from(error) << self.irqs[1]
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.request();
        let result = change(self);
        if self.request() != before && self.changed_at != cycle {
            self.requested_before = before;
            self.changed_at = cycle;
        }
        result
    }

    // ---- registers ----

    fn register_read(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        let state = &mut self.state;
        let after_sr1 = std::mem::replace(&mut state.after_sr1, offset == reg::SR1);
        Ok(match offset {
            reg::CR1 => state.cr1,
            reg::CR2 => state.cr2,
            reg::OAR1 => state.oar1,
            reg::OAR2 if self.traits.addresses => state.oar2,
            reg::OAR3 if self.traits.extended => state.oar3,
            reg::DR => {
                let byte = state.rx;
                // Section 25.5.5, RxNE: "When BTF is set, reading data does not
                // clear the RxNE bit because the data register is still full."
                match state.shift.take() {
                    Some(next) => state.rx = next,
                    None => state.sr1 &= !RXNE,
                }
                if !state.sending {
                    state.sr1 &= !BTF;
                }
                u32::from(byte)
            }
            reg::SR1 => {
                state.seen_addr |= state.sr1 & ADDR != 0;
                state.seen_sb |= state.sr1 & (SB | ADD10) != 0;
                state.seen_stopf |= state.sr1 & STOPF != 0;
                state.sr1()
            }
            reg::SR2 => {
                // Section 25.5.6: "Even if the ADDR flag is set after reading
                // the I2C_SR1 register, reading the I2C_SR2 register after
                // reading I2C_SR1 will clear the ADDR flag." That cannot be so
                // for any read of I2C_SR1 before: the interrupt handler of
                // Puya's HAL reads I2C_SR2 before I2C_SR1, and finds ADDR set
                // although it has read I2C_SR1 for SB.
                // TODO: check on hardware which accesses between the two reads
                // keep ADDR from being cleared.
                if state.seen_addr || after_sr1 {
                    // A target sends from here on. A controller has yet to go
                    // on with the transfer.
                    let sends = state.sr1 & ADDR != 0 && state.addressed;
                    state.sending |= sends && state.sr2 & TRA != 0;
                    state.sr1 &= !ADDR;
                    state.seen_addr = false;
                }
                state.sr2 | u32::from(state.pec) << PEC_CODE
            }
            reg::CCR => state.ccr,
            reg::TRISE if self.traits.has_trise => state.trise,
            reg::FLTR if self.traits.filter => state.fltr,
            reg::TIMEOUTR if self.traits.smbus_extended => state.timeoutr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if value & SWRST != 0 {
            self.enable(false, cx);
            self.state = State { cr1: SWRST, ..State::new(self.traits) };
            return Ok(());
        }
        let old = self.state.cr1;
        if value & (START | STOP) == START | STOP {
            return refuse("setting the I2C's START and STOP together");
        }
        if value & STOP != 0 && !self.state.controlling {
            // Section 25.5.1, STOP: "In Slave Mode", "Release the SCL and SDA
            // lines after the current byte transfer".
            return refuse(if self.state.addressed {
                "setting STOP as an I2C target"
            } else {
                "setting STOP outside an I2C transfer"
            });
        }
        if let Some(what) = self.wrong_mode(value, self.state.cr2) {
            return refuse(what);
        }
        if value & PE == 0 && self.state.transferring() {
            // Section 25.5.1, PE: "In master mode, this bit must never be
            // cleared until the communication has ended." A target is disabled
            // "after the current communication ends".
            return refuse("clearing PE during an I2C transfer");
        }
        if old & (START | STOP) != 0 {
            cx.report(Finding::busy(cx.time(), "I2C_CR1, written with START or STOP still set"));
        }
        if (old ^ value) & PE != 0 {
            self.enable(value & PE != 0, cx);
        }
        self.state.cr1 = value;
        if value & ENPEC == 0 {
            self.state.pec = 0;
        }
        if std::mem::take(&mut self.state.seen_stopf) {
            self.state.sr1 &= !STOPF;
        }
        if value & PE == 0 {
            // Section 25.5.1 and the flags of section 25.5.5: "cleared by
            // hardware when PE = 0".
            let State { cr1, cr2, oar1, oar2, oar3, ccr, trise, fltr, timeoutr, sr2, .. } =
                self.state;
            let cr1 = cr1 & !(START | STOP | ACK | POS | PEC | ALERT);
            let sr2 = sr2 & BUSY;
            let rest = State { timeoutr, ..State::default() };
            self.state = State { cr1, cr2, oar1, oar2, oar3, ccr, trise, fltr, sr2, ..rest };
        }
        Ok(())
    }

    /// PE set, or cleared by software or a reset: hold PCLK while it is set,
    /// and release the lines once it is not.
    fn enable(&mut self, on: bool, cx: &mut BusCx) {
        if on == (self.state.cr1 & PE != 0) {
            return;
        }
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.pclk_hold(on);
        self.pclk = shared.clocks.apb_divider();
        if !on {
            self.enabled += 1;
            cx.drive(self.scl.driver, Drive::HighZ);
            cx.drive(self.sda.driver, Drive::HighZ);
        }
    }

    fn dr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let state = &mut self.state;
        if state.sr1 & (SB | ADD10) != 0 {
            if !std::mem::take(&mut state.seen_sb) {
                return Err(PeripheralFault::Unmodelled {
                    what: "writing the address to I2C_DR without reading I2C_SR1 after SB or \
                           ADD10 was set",
                });
            }
            state.sr1 &= !(SB | ADD10);
            state.address = Some(value);
        } else if state.sending {
            if state.tx.is_some() {
                cx.report(Finding::busy(cx.time(), "I2C_DR, written with TxE clear"));
            }
            state.tx = Some(value);
            self.state.code_due = self.traits.smbus_extended && self.last_item_comes(cx);
        } else {
            return Err(PeripheralFault::Unmodelled {
                what: "writing I2C_DR other than for SB or TxE",
            });
        }
        Ok(())
    }

    /// What the series refuses about a write, if anything.
    fn refused(&self, offset: u32, value: u32) -> Option<&'static str> {
        let known = FAST_PLUS.iter().filter(|&&(at, _)| self.traits.fast_plus && at == offset);
        let known = known.fold(0, |known, &(_, bits)| known | bits);
        // The two that the enables take the place of are among the reserved.
        let known = if self.traits.extended && offset == reg::CR2 {
            known | EVENTS << FLAG_ENABLES
        } else {
            known
        };
        let mut refused = REFUSED.iter().chain(self.traits.refused);
        let bits = refused.find(|&&(at, bits, _)| at == offset && value & bits & !known != 0);
        let oar1 = || (offset == reg::OAR1).then(|| (self.traits.check_oar1)(value)).flatten();
        bits.map(|&(.., what)| what).or_else(oar1)
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if let Some(what) = self.refused(offset, value) {
            return refuse(what);
        }
        if self.state.cr1 & SWRST != 0 && offset != reg::CR1 {
            return refuse("writing an I2C register while SWRST is set");
        }
        let enabled = self.state.cr1 & PE != 0;
        let freq = self.freq_mask();
        let was_timed = self.is_timed();
        if offset == reg::CR2
            && let Some(what) = self.wrong_mode(self.state.cr1, value)
        {
            return refuse(what);
        }
        let state = &mut self.state;
        state.after_sr1 = false;
        match offset {
            reg::CR1 => self.cr1_write(value, cx)?,
            reg::CR2 => {
                if enabled && (state.cr2 ^ value) & freq != 0 {
                    return refuse("changing I2C_CR2's FREQ while PE is set");
                }
                state.cr2 = value;
            }
            reg::OAR1 => state.oar1 = value,
            reg::OAR2 if self.traits.addresses => state.oar2 = value,
            reg::OAR3 if self.traits.extended => state.oar3 = value,
            reg::DR => self.dr_write(value as u8, cx)?,
            // Section 25.5.5: the errors are cleared by writing 0, and the rest
            // is read-only.
            reg::SR1 => {
                if !self.traits.addr_is_read_only && state.sr1 & !value & ADDR != 0 {
                    return refuse("writing 0 to I2C_SR1's ADDR while it is set");
                }
                state.sr1 &= value | !CLEARED;
            }
            reg::SR2 => {}
            // Sections 25.5.7 and 25.5.8: only "when PE = 0".
            reg::CCR if enabled && state.ccr != value => {
                return refuse("changing I2C_CCR while PE is set");
            }
            reg::TRISE if !self.traits.has_trise => return Err(self.names.no_model(offset)),
            reg::TRISE if enabled && state.trise != value => {
                return refuse("changing I2C_TRISE while PE is set");
            }
            reg::TRISE if value & THOLDDATA_SEL != 0 && value & THLDDATA == 0 => {
                return refuse("an I2C_TRISE with THOLDDATA_SEL set and THLDDATA at 0");
            }
            reg::CCR => state.ccr = value,
            reg::TRISE => state.trise = value,
            // RM0383 section 18.6.10: "only when the I2C is disabled (PE = 0)".
            reg::FLTR if self.traits.filter => {
                if enabled && state.fltr != value {
                    return refuse("changing I2C_FLTR while PE is set");
                }
                state.fltr = value;
            }
            // PY32L090 Reference Manual (Chinese) V0.2 section 29.8.10:
            // TIMEOUTA and TIDLE are writable with TIMOUTEN at 0 only, and
            // TIMEOUTB with TEXTEN at 0.
            reg::TIMEOUTR if self.traits.smbus_extended => {
                let changed = state.timeoutr ^ value;
                if state.timeoutr & TIMOUTEN != 0 && changed & (TIMEOUTA | TIDLE) != 0 {
                    return refuse("changing I2C_TIMEOUTR's TIMEOUTA or TIDLE with TIMOUTEN set");
                }
                if state.timeoutr & TEXTEN != 0 && changed & TIMEOUTB != 0 {
                    return refuse("changing I2C_TIMEOUTR's TIMEOUTB with TEXTEN set");
                }
                state.timeoutr = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        if !was_timed && self.is_timed() {
            self.timed_from = cx.cycle;
        }
        Ok(())
    }

    /// What the model does not have of packet error checking and SMBus mode
    /// with these registers, if anything.
    fn wrong_mode(&self, cr1: u32, cr2: u32) -> Option<&'static str> {
        if cr1 & SMBUS == 0 && cr1 & (SMBTYPE | ENARP | ALERT) != 0 {
            Some("SMBTYPE, ENARP or ALERT of an I2C without SMBUS")
        } else if cr1 & (SMBTYPE | ALERT) == SMBTYPE | ALERT {
            Some("ALERT of an I2C that is an SMBus host (SMBTYPE)")
        } else if cr1 & (ENPEC | PEC) == PEC {
            Some("PEC of an I2C without ENPEC")
        } else if cr1 & ENPEC != 0 && cr2 & DMAEN != 0 && !self.traits.smbus_extended {
            Some("an I2C's packet error checking with DMA")
        } else {
            None
        }
    }

    /// Whether an access with the clock off has no effect in any case, as
    /// I2C_CR1 is 0 and `value`, which is written, is too.
    fn is_idle(&self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> bool {
        let cr1 = addr - self.base == reg::CR1 && size != Size::Byte;
        self.traits.without_clock
            && !self.gate.is_on(cx)
            && cr1
            && (self.state.cr1, value) == (0, 0)
    }

    /// The offset of the register an access is to.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "an I2C interface with its clock disabled in RCC",
            });
        }
        let offset = addr - self.base;
        // Section 25.5: "Registers can be accessed half-word or word." The DMA
        // reaches I2C_DR with the size of its channel's PSIZE, which ST's and
        // Puya's HAL set to a byte.
        // TODO: check on hardware what a byte access to another register does.
        if size == Size::Byte && offset != reg::DR {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte access to an I2C register other than I2C_DR",
            });
        }
        if offset & 3 != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to a reserved half of an I2C register",
            });
        }
        Ok(offset)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_idle(addr, size, 0, cx) {
            return Ok(0);
        }
        let result = self.access_check(addr, size, cx).and_then(|offset| {
            let cycle = cx.cycle;
            if matches!(offset, reg::DR | reg::SR2) {
                // The controller may be holding SCL low for this read.
                cx.wake();
            }
            self.noting(cycle, |regs| regs.register_read(offset))
        });
        self.outputs_drive(cx);
        result
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_idle(addr, size, value, cx) {
            return Ok(());
        }
        let result = self.access_check(addr, size, cx).and_then(|offset| {
            let cycle = cx.cycle;
            self.noting(cycle, |regs| regs.register_write(offset, value, cx))
        });
        self.outputs_drive(cx);
        result
    }
}

/// Each access drives the DMA requests that it changes.
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        if cycle > self.changed_at { self.request() } else { self.requested_before }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && (self.state.cr1 & START != 0 || self.state.transferring()) {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode during an I2C transfer, whose clock it stops",
            });
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        if self.state.cr1 & PE != 0 {
            shared.clocks.pclk_hold(false);
        }
        self.clone_from(initial);
        Ok(())
    }
}
