//! SPI, the serial peripheral interface of the PY32F030, as a controller and as
//! a target: the PY32F030 Reference Manual V1.6 ("RM") chapter 27.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function shifts frames over the
//! signals `<name>_SCK`, `<name>_MOSI`, `<name>_MISO` and `<name>_NSS`, which
//! the GPIO ports route to pins in alternate-function mode. It drives those,
//! and reads the pins from the same names with `_IN` (see
//! [`microsim_stm32::input_signal`]). What follows has it as a controller, and
//! the module `target` as a target, with MSTR clear. It is the STM32G0's
//! interface with frames of 8 or 16 bits only, and without CRC, I2S, TI mode
//! and NSS pulses.
//!
//! Frames (sections 27.3.6 and 27.3.9): a frame has 8 bits, or 16 with DS,
//! shifted MSB first, or LSB first with LSBFIRST. Its bits come from
//! TXFIFO, one byte for a frame of 8 bits and two, the low one first, for one
//! of 16. SPI_DR takes a byte, or a half-word that holds two frames of 8 bits
//! ("data packing"). A word access to a register covers it and the 16 bits
//! after it, so it acts as a half-word one. RXFIFO holds four bytes. TXFIFO
//! takes data while TXE is set, which is while it holds two bytes or fewer, so
//! it holds up to three frames of 8 bits, or two of 16. The controller starts a
//! frame once TXFIFO holds one, with SPE and MSTR set, and frames follow each
//! other while TXFIFO has more. Each received frame goes to RXFIFO, or is lost
//! with OVR set if it does not fit. RXNE is set while RXFIFO holds a byte with
//! FRXTH, or two bytes without. BSY is set from when TXFIFO takes data until
//! the last frame ends. FTLVL and FRLVL give the FIFOs' levels, in quarters.
//!
//! Timing: SCK runs at fPCLK / 2^(BR + 1), so each half of its period is
//! 2^BR PCLK periods. A frame starts the cycle after its data is in
//! TXFIFO, or as the frame before it ends. With CPHA clear, MOSI has the
//! first bit from the start, and each bit lasts a period, captured at the
//! leading edge of SCK and shifted at the trailing one. With CPHA set, the
//! first half period is idle, and each bit is shifted at a leading edge and
//! captured at the trailing edge that follows. The controller reads MISO
//! as it was at the capture edge, with the changes that reached it at that
//! edge, and has the bit a cycle later. A frame goes to RXFIFO once its
//! last bit is in: at the frame's last edge, or the cycle after with CPHA,
//! as that edge captures it. A floating MISO, or one at a level nobody
//! knows, is a finding, and the bit reads as 0 if it is allowed.
//! MOSI is at a level nobody knows from SPE until the first frame, and
//! keeps the last bit of a frame until the next one.
// TODO: measure on hardware how many cycles pass from the write of SPI_DR to
// the first edge of SCK, what MOSI does between frames and before the first,
// and when the controller samples MISO. The model does as the STM32's: the
// cycle after the write, a half period of SCK later with CPHA set; the last
// bit, and unknown before the first; at the capture edge. Table 5-35 of the
// PY32F030 Datasheet V1.8 says in note 1 that "the Master generates 1 pclk to
// receive control signal before the receive edge", which could put the sample a
// period of PCLK earlier.
// Not checked: tsu(MI) and th(MI) of table 5-35, as MISO comes through the GPIO,
// which passes signals on at clock edges.
//! An SCK above the 12 MHz of table 5-35, which BR = 0 gives with PCLK above 24
//! MHz, is a finding.
//!
//! Directions (section 27.3.2): with RXONLY a controller only receives, and
//! releases MOSI. With BIDIMODE it uses MOSI alone, to send with BIDIOE and
//! to receive without. When it sends there, nothing goes to RXFIFO. When it
//! only receives, it does not use TXFIFO: frames follow each other from SPE on,
//! until SPE or RXONLY is cleared, and the frame that is under way then still
//! comes in, with the pins held and BSY set until the cycle after its end. BSY
//! stays clear while BIDIMODE receives (section 27.3.10.3).
// TODO: check on hardware until when in a frame clearing SPE still keeps the
// next from starting. Section 27.3.9.3 has "the specific time window while the
// last data frame is ongoing". The model takes the whole frame.
//!
//! NSS (section 27.3.5): with SSM, SSI gives the internal NSS, and the
//! NSS pin is free. A controller whose internal NSS is low sets MODF,
//! which clears SPE and MSTR (section 27.3.11.1). Without SSM, and with SSOE,
//! the controller drives NSS low while SPE is set. Without either, NSS is an
//! input, and low is a mode fault as with SSI. An NSS that floats is a finding.
//!
//! The interrupt is TXE & TXEIE, RXNE & RXNEIE, or OVR or MODF with ERRIE,
//! from the edge after the flag rises (table 27-1).
//!
//! DMA (section 27.3.9.5): TXE with TXDMAEN requests a write of SPI_DR on the
//! signal `<name>_TX_DMA`, and RXNE with RXDMAEN a read on `<name>_RX_DMA`,
//! which SYSCFG routes to the DMA (see [`crate::dma`]). The DMA's access has
//! the size of its channel's PSIZE, so a half-word packs two frames of 8 bits,
//! as it does from the CPU. For an odd number of those, LDMA_TX has the last
//! half-word that the DMA writes send its low byte alone, and LDMA_RX has RXNE
//! rise with one byte for the last that it reads (section 27.3.9.6). The model
//! looks at what the channel has left as the SPI's registers or FIFOs change,
//! so the channel has to be enabled before SPE, as section 27.3.9.5 has it.
//!
//! A read of SPI_DR that RXFIFO has too little for is a finding, as no document
//! says what it gives. Allowed, the missing bytes read as 0. Puya's HAL makes
//! such a read after each HAL_SPI_Transmit, to clear OVR, and ignores its
//! value, so firmware that uses it has to allow
//! [`FindingKind::UndefinedRegister`](microsim_core::FindingKind).
// TODO: check on hardware what a read of an empty RXFIFO gives.
// TODO: check on hardware two things of Puya's application note AN1065 V1.6
// section 8. It has firmware enable the SPI before its DMA, but section 27.3.9.5
// has SPE set last. And it asks for four NOPs after a write of SPI_DR "to make
// sure that it is sent", without saying what fails. The model works either way.
//!
//! The same section has a target with CPHA clear send wrong data "from the
//! second frame on": the first data of a frame is the last of the frame before,
//! unless SPE is cleared and set in between. A frame of several data is a whole
//! transfer. The model takes one to end as TXFIFO is empty at the end of a data
//! frame, and reports what is sent after it without SPE toggled. It still sends
//! the right data.
// TODO: check on hardware when a target sends the last data again.
//!
//! SLVFM is for target mode, so it does nothing in a controller.
//!
//! The PY32F002B's interface (PY32F002B Reference Manual V1.0 chapter 21) has
//! no DMA. Its frames have 16 bits with DFF, in SPI_CR1, and it has no FRXTH:
//! RXNE is set while RXFIFO holds a frame. The manual still speaks of a
//! threshold, but names no bit for one. Puya's driver reads a byte for each
//! RXNE without setting anything.
// TODO: check on hardware the PY32F002B's RXNE with frames of 8 bits, SLVFM,
// which its manual has and Puya's header has not, and bit 4 of SPI_CR2, which
// the header calls CLRTXFIFO and the manual reserves. The model has SLVFM and
// refuses bit 4.
//!
//! The PY32F002B-C's (PY32F002B-C Reference Manual V1.0 chapter 21) is that
//! one's but for this:
//!
//! - SPI_CR2 has CLRTXFIFO, which empties TXFIFO while SPE is clear, and not
//!   SLVFM. SCK can be as fast as fPCLK / 8 for a target (section 21.4.1).
//! - Each FIFO holds two frames, of 8 bits too (sections 21.2 and 21.3.9.1).
//!   TXE is set while TXFIFO holds one or none, so a half-word with two frames
//!   of 8 bits needs it empty, and is a fault otherwise.
//! - FTLVL and FRLVL have one bit each, 0 for an empty FIFO (section 21.4.3).
//!   The model has 1 for any other.
// TODO: check on hardware on the PY32F002B-C: how many frames of 8 bits a FIFO
// holds, as section 21.3.9.1 speaks of FIFOs of 32 bits too, and what FTLVL and
// FRLVL have with one frame, as section 21.4.3 calls their 1 "FIFO full" and
// figure 21-10 still has two bits for each.
//!
//! The PY32F040's (PY32F040 Reference Manual V0.2 chapter 29) is that one's but
//! for this:
//!
//! - It makes DMA requests.
//! - Each FIFO holds four frames, of 16 bits too: "a depth of 4 and a width of
//!   16 bits (8 bits when the data frame is set to 8 bits)" (section 29.2.1).
//!   FTLVL and FRLVL have two bits, and count them in quarters. Section
//!   29.3.9.1 has FIFOs of 32 bits, but its Chinese V0.4 has the four frames.
//! - With frames of 8 bits a half-word access to SPI_DR is a fault. Figure 29-9
//!   has it pack two frames, section 29.5.4 has "Unused bits" ignored, and the
//!   Chinese V0.4 has accesses match the frame. The exception is a read with
//!   one frame in RXFIFO, which gives that frame in any case, or with none,
//!   which is the same finding as a byte's. Puya's LL library reads bytes so,
//!   and its HAL clears OVR so.
//! - SCK can be as fast as 24 MHz, and fPCLK / 4 for a target.
//! - Puya's application note AN1034E V1.7 section 12 has BSY clear "during the
//!   last clock period". The model has that at the period's start. It has a
//!   target clear SPE and set it again "before sending each frame", without
//!   saying what fails, so a second frame without is a finding.
//! - It has a CRC, which the module `crc` describes.
//! - It has an I2S mode, which the module `i2s` describes.
// TODO: check on hardware on the PY32F040: how many frames of 16 bits a FIFO
// holds, what a half-word access does with frames of 8 bits, when in the last
// period of SCK BSY clears, and what a target sends without SPE toggled.
//!
//! No document says what a register does with the clock off in RCC. Puya's HAL
//! clears bits in SPI_CR1 or SPI_I2SCFGR, as it deinitialises an SPI or I2S,
//! before it has ever enabled the clock. The model has that work while the
//! register is 0: it reads as 0, and writing 0 does nothing. Any other access
//! with the clock off is a fault.
//!
//! RCC may stop the clock of an SPI. A controller with frames to shift stands
//! still until the clock is back, which is a finding, and then goes on where it
//! was. With an APB prescaler above 1 that is a fault, as PCLK need not have an
//! edge where the controller goes on. So it is for a target with SPE set, as no
//! document says what one does with an SCK that runs meanwhile.
//!
//! Not modelled, and a fault: changes that sections 27.3.6 and 27.4 rule out
//! while SPE is set or a frame is under way, a change of the direction then,
//! except to end RXONLY, clearing SPE before a frame that is sent, or that a
//! target receives, ends, setting it before the last frame of a receive-only
//! mode has, a write to SPI_DR with TXE clear or in a receive-only mode, and a
//! byte access to SPI_DR with frames of 16 bits or to another register (section
//! 27.4).

mod crc;
mod i2s;
mod target;

use std::cmp::Ordering;
use std::collections::VecDeque;

use crc::Crc;
use i2s::I2s;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::dmamux::{Requests, Serving};
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};
use target::Target;

use crate::dma;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const SR: u32 = 0x08;
    pub const DR: u32 = 0x0C;
    /// This and the next two are the PY32F040's alone.
    pub const CRCPR: u32 = 0x10;
    pub const RXCRCR: u32 = 0x14;
    pub const TXCRCR: u32 = 0x18;
    /// And so are these.
    pub const I2SCFGR: u32 = 0x1C;
    pub const I2SPR: u32 = 0x20;
}

// SPI_CR1, section 27.4.1.
pub const CPHA: u32 = 1 << 0;
pub const CPOL: u32 = 1 << 1;
pub const MSTR: u32 = 1 << 2;
pub const BR: u32 = 0b111 << 3;
pub const SPE: u32 = 1 << 6;
pub const LSBFIRST: u32 = 1 << 7;
pub const SSI: u32 = 1 << 8;
pub const SSM: u32 = 1 << 9;
pub const RXONLY: u32 = 1 << 10;
/// Frames of 16 bits, on the PY32F002B: its reference manual V1.0 section
/// 21.4.1. The others have DS.
pub const DFF: u32 = 1 << 11;
/// This and CRCEN are the PY32F040's alone: its reference manual V0.2 section
/// 29.5.1.
pub const CRCNEXT: u32 = 1 << 12;
pub const CRCEN: u32 = 1 << 13;
pub const BIDIOE: u32 = 1 << 14;
pub const BIDIMODE: u32 = 1 << 15;

// SPI_CR2, section 27.4.2.
pub const RXDMAEN: u32 = 1 << 0;
pub const TXDMAEN: u32 = 1 << 1;
pub const SSOE: u32 = 1 << 2;
/// Of the PY32F002B-C and the PY32F040: section 21.4.2 of the PY32F002B-C
/// Reference Manual V1.0.
pub const CLRTXFIFO: u32 = 1 << 4;
pub const ERRIE: u32 = 1 << 5;
pub const RXNEIE: u32 = 1 << 6;
pub const TXEIE: u32 = 1 << 7;
pub const DS: u32 = 1 << 11;
pub const FRXTH: u32 = 1 << 12;
pub const LDMA_RX: u32 = 1 << 13;
pub const LDMA_TX: u32 = 1 << 14;
/// Slave fast mode.
pub const SLVFM: u32 = 1 << 15;

// SPI_SR, section 27.4.3.
pub const RXNE: u32 = 1 << 0;
pub const TXE: u32 = 1 << 1;
/// The PY32F040's alone.
pub const CRCERR: u32 = 1 << 4;
pub const MODF: u32 = 1 << 5;
pub const OVR: u32 = 1 << 6;
pub const BSY: u32 = 1 << 7;
#[cfg(test)]
pub const FRLVL: u32 = 0b11 << 9;
#[cfg(test)]
pub const FTLVL: u32 = 0b11 << 11;

/// Reserved bits of SPI_CR2 that ignore writes: section 27.4.2 marks them as
/// read-only. Puya's HAL sets them with every data size, as it takes DS from
/// the STM32's four bits: SPI_DATASIZE_8BIT is 0700h, and SPI_DATASIZE_16BIT
/// 0F00h.
// TODO: check on hardware that they read as zero after such a write.
const CR2_READ_ONLY: u32 = 0b111 << 8;

/// The bytes each FIFO holds: 32 bits (section 27.3.9.1).
const FIFO: usize = 4;

/// The reserved bits of SPI_CR1.
const CR1_RESERVED: u32 = 0b111 << 11;

/// What reads of the inputs are reported as.
const BY: &str = "an SPI controller";

/// The registers of an SPI interface, with the reset values of section 27.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
];

/// Those of the PY32F040: its reference manual V0.2 section 29.5.
pub const F040_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "CRCPR", offset: reg::CRCPR, reset: Some(7) },
    ModelledRegister { name: "RXCRCR", offset: reg::RXCRCR, reset: Some(0) },
    ModelledRegister { name: "TXCRCR", offset: reg::TXCRCR, reset: Some(0) },
    ModelledRegister { name: "I2SCFGR", offset: reg::I2SCFGR, reset: Some(0) },
    ModelledRegister { name: "I2SPR", offset: reg::I2SPR, reset: Some(2) },
];

/// The signals of an SPI interface that the model has.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("SCK", Direction::Both),
    ("MOSI", Direction::Both),
    ("MISO", Direction::Both),
    ("NSS", Direction::Both),
];

/// Add an SPI interface, with its SCK, MOSI, MISO and NSS signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, &F030, cx);
}

/// Add the PY32F002B's SPI interface, but for the bits that [`crate::f002b`]
/// takes away.
pub(crate) fn add_f002b(description: &PeripheralDescription, cx: &mut Context) {
    add_with(description, &F002B, cx);
}

/// Add the PY32F002B-C's SPI interface, but for the bits that
/// [`crate::f002b_c`] takes away.
pub(crate) fn add_f002b_c(description: &PeripheralDescription, cx: &mut Context) {
    add_with(description, &F002B_C, cx);
}

/// Add the PY32F040's SPI interface.
pub fn add_f040(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, &F040, cx);
}

/// What the interfaces of the chips differ in.
struct Traits {
    /// DFF in SPI_CR1 gives the size of a frame, and of what sets RXNE, in
    /// place of DS and FRXTH in SPI_CR2.
    has_dff: bool,
    /// The frames of either size that a FIFO holds, if not 32 bits. SPI_CR2 has
    /// CLRTXFIFO then.
    frames: Option<usize>,
    /// What FTLVL and FRLVL have for a full FIFO.
    full: u32,
    /// An access to SPI_DR may have two frames of 8 bits.
    packs: bool,
    /// The bits of SPI_CR2 that are refused.
    cr2_reserved: u32,
    /// The fastest SCK of a controller, in hertz.
    fastest: u64,
    /// What fPCLK is divided by for the fastest SCK of a target, without SLVFM,
    /// and whether SCK can be as fast as that.
    target_limit: (u64, bool),
    /// The periods of PCLK that NSS has to be low before SCK, tsu(NSS).
    nss_setup: u64,
    /// It has the CRC.
    has_crc: bool,
    /// It has I2S mode.
    has_i2s: bool,
    /// The number of a request in SYSCFG_CFGR3.
    request: fn(&str, &str) -> u32,
    /// The warnings of Puya's application note AN1034E V1.7 section 12 hold.
    has_an1034: bool,
    /// What Puya's application note AN1065 V1.6 section 8 says of a target with
    /// CPHA clear holds.
    has_an1065: bool,
}

/// Table 5-35 of the datasheets of the PY32F030 (V1.8), the PY32F003 (V1.9) and
/// the PY32F002A (V0.2) has the limits.
const F030: Traits = Traits {
    has_dff: false,
    frames: None,
    full: 3,
    packs: true,
    cr2_reserved: 0b11 << 3,
    fastest: 12_000_000,
    target_limit: (4, false),
    nss_setup: 4,
    has_crc: false,
    has_i2s: false,
    request: dma::request,
    has_an1034: false,
    has_an1065: true,
};
/// AN1065 is about the PY32F030, PY32F003 and PY32F002A.
const F002B: Traits = Traits { has_dff: true, has_an1065: false, ..F030 };
const F002B_C: Traits = Traits { frames: Some(2), full: 1, target_limit: (8, true), ..F002B };
/// PY32F040 Datasheet V1.1 table 5-39 has the limits: 24 MHz for a controller,
/// and for a target 18 MHz, a quarter of the fastest PCLK.
const F040: Traits = Traits {
    frames: Some(4),
    full: 3,
    packs: false,
    cr2_reserved: 0xFF << 8 | 1 << 3,
    fastest: 24_000_000,
    target_limit: (4, true),
    nss_setup: 2,
    has_crc: true,
    has_i2s: true,
    request: dma::f040_request_number,
    has_an1034: true,
    ..F002B
};

fn add_with(description: &PeripheralDescription, traits: &'static Traits, cx: &mut Context) {
    let name = &description.name;
    let output = |signal: &str| {
        let net = cx.signal(&format!("{name}_{signal}"));
        cx.sim.add_driver(net, INTERNAL)
    };
    let [sck, mosi, miso, nss] = ["SCK", "MOSI", "MISO", "NSS"].map(output);
    let mut input = |signal: &str| cx.signal(&format!("{name}_{signal}"));
    let sck_net = input("SCK");
    let [sck_in, mosi_in, miso_in, nss_in] =
        ["SCK", "MOSI", "MISO", "NSS"].map(|signal| input(&input_signal(signal)));
    let &[irq] = description.interrupts.as_slice() else {
        panic!("an SPI interface has one interrupt")
    };
    let pins = Pins { sck, mosi, miso, nss, sck_net, sck_in, mosi_in, miso_in, nss_in };
    let requests = Requests::add(name, cx);
    let regs = Regs {
        traits,
        lines: ["TX", "RX"].map(|of| (traits.request)(name, of)),
        ..Regs::new(description, cx.gate(name), irq, pins, requests)
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Wait for a frame to shift, and shift it and those that follow it.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        if cx.regs(|regs| regs.i2s.is_on()) {
            i2s::run(&cx).await;
            continue;
        }
        if cx.regs(|regs| regs.has_frame()) {
            // Clearing SPE, or MODF, stops the frames, and the pins with them.
            let _: Result<(), Disabled> = Shifter::new(&cx).run().await;
            continue;
        }
        if cx.regs(|regs| regs.is_target()) {
            target::follow(&cx).await;
            continue;
        }
        let nss = cx.regs(|regs| regs.watched_nss());
        if nss.is_some_and(|net| cx.level(net) == Level::Low) {
            cx.access(Regs::check_nss);
            continue;
        }
        let nss_changed = nss.map(|net| cx.changed(net));
        if first(nss_changed.into_iter().chain([cx.written()])).await.0 == 0 && nss.is_some() {
            cx.access(Regs::check_nss);
        }
    }
}

/// SPE was cleared, so the frames stopped short.
struct Disabled;

/// The controller during a run of frames, with the settings of SPI_CR1
/// and SPI_CR2 that do not change while it is busy.
struct Shifter<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the run began.
    enabled: u64,
    pins: Pins,
    /// Half a period of SCK, in cycles of HCLK.
    half: u64,
    /// SCK's idle level, CPOL.
    idle: bool,
    cpha: bool,
    lsb_first: bool,
    bits: u32,
    /// The NSS signal, if a low level on it is a mode fault.
    nss: Option<NetId>,
}

impl<'a> Shifter<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        let (cr1, bits, pclk, enabled) =
            cx.regs(|regs| (regs.cr1, regs.bits(), regs.pclk, regs.enabled));
        let (pins, nss) = cx.regs(|regs| (regs.pins, regs.watched_nss()));
        Shifter {
            cx,
            enabled,
            pins,
            nss,
            half: pclk << ((cr1 & BR) >> 3),
            idle: cr1 & CPOL != 0,
            cpha: cr1 & CPHA != 0,
            lsb_first: cr1 & LSBFIRST != 0,
            bits,
        }
    }

    /// Whether SPE is still set, as when the run began.
    fn check(&self) -> Result<(), Disabled> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) { Ok(()) } else { Err(Disabled) }
    }

    /// Wait until `cycle`.
    async fn until(&self, cycle: u64) -> Result<(), Disabled> {
        loop {
            self.check()?;
            if self.cx.now() >= cycle {
                return Ok(());
            }
            // First, as a change of NSS at `cycle` counts.
            let nss = self.nss.map(|net| self.cx.changed(net));
            let others = [self.cx.until(cycle), self.cx.written()];
            if first(nss.into_iter().chain(others)).await.0 == 0 && self.nss.is_some() {
                self.cx.access(Regs::check_nss);
            }
        }
    }

    fn drive(&self, driver: DriverId, high: bool) {
        self.cx.drive(driver, if high { Drive::High } else { Drive::Low });
    }

    /// `input` as it was at the edge of `cycle`, which has passed, as a bit:
    /// with every change that reached it at that edge. One that floats, or
    /// is at a level nobody knows, is a finding, and reads as 0 if the
    /// finding is allowed.
    fn bit_at(&self, input: NetId, cycle: u64) -> bool {
        let (level, time) = self.cx.nets(|nets, clock| {
            let time = clock.time_of_edge(cycle);
            (nets.level_at(input, time), time)
        });
        let finding = Finding::unclear_input(level, input, time, BY);
        if let Some(finding) = finding {
            self.cx.report(finding);
        }
        level == Level::High
    }

    /// Report an SCK that is faster than the datasheet allows.
    fn check_frequency(&self) {
        let fastest = self.cx.regs(|regs| regs.traits.fastest);
        let too_fast = self.cx.nets(|_, clock| clock.hz() / (2 * self.half) > fastest);
        if too_fast {
            let time = self.cx.nets(|_, clock| clock.time_of_edge(self.cx.now()));
            self.cx.report(Finding::clock_frequency(self.pins.sck_net, time, BY));
        }
    }

    /// Shift frames while there are any, from the cycle after now: while
    /// TXFIFO has them, or until a receive-only mode ends.
    async fn run(&self) -> Result<(), Disabled> {
        self.check_frequency();
        let mut start = self.cx.now() + 1;
        loop {
            self.until(start).await?;
            let Some(frame) = self.cx.access(|regs, bus| {
                let frame = regs.noting(bus, |regs, _| regs.take_frame());
                regs.drive_requests(bus);
                frame
            }) else {
                break;
            };
            let received = self.frame(start, frame).await?;
            if frame.input.is_some() {
                self.cx.access(|regs, bus| {
                    regs.noting(bus, |regs, _| regs.receive(received));
                    regs.drive_requests(bus);
                });
            }
            start += 2 * u64::from(self.bits) * self.half;
        }
        if self.cx.regs(|regs| regs.stopping) {
            // The pins are released after the last edge of SCK, not with it.
            self.until(start + 1).await?;
        }
        self.cx.access(|regs, bus| {
            regs.noting(bus, |regs, _| regs.shifting = false);
            if regs.stopping {
                regs.switch(false, bus);
            }
            regs.tell_gate(bus);
        });
        Ok(())
    }

    /// Shift one frame, starting at `start`, which is now, and return what
    /// came in. Returns once the last bit is in: at the
    /// last edge of the frame, or the cycle after with CPHA, as that edge
    /// captures it.
    async fn frame(&self, start: u64, Frame { out, input }: Frame) -> Result<u16, Disabled> {
        let mut received = 0;
        // The last capture, whose bit is read once its cycle has passed.
        let mut captured: Option<(u32, u64)> = None;
        let mut read = |captured: &mut Option<(u32, u64)>| {
            if let Some((shift, cycle)) = captured.take()
                && input.is_some_and(|input| self.bit_at(input, cycle))
            {
                received |= 1 << shift;
            }
        };
        for index in 0..self.bits {
            let shift = if self.lsb_first { index } else { self.bits - 1 - index };
            let shift_out = || {
                if let Some(out) = out {
                    self.drive(self.pins.mosi, out >> shift & 1 != 0);
                }
            };
            let leading = start + (2 * u64::from(index) + 1) * self.half;
            let trailing = leading + self.half;
            if !self.cpha {
                // The trailing edge of the bit before shifted this one.
                shift_out();
            }
            if index == self.bits - 1 {
                self.cx.regs(|regs| regs.last_bit = true);
            }
            self.until(leading).await?;
            read(&mut captured);
            self.drive(self.pins.sck, !self.idle);
            if self.cpha {
                shift_out();
            } else {
                captured = Some((shift, leading));
            }
            self.until(trailing).await?;
            read(&mut captured);
            self.drive(self.pins.sck, self.idle);
            if self.cpha {
                captured = Some((shift, trailing));
            }
        }
        if let Some((_, cycle)) = captured {
            self.until(cycle + 1).await?;
            read(&mut captured);
        }
        Ok(received)
    }
}

/// A frame to shift.
#[derive(Clone, Copy)]
struct Frame {
    /// What goes out on MOSI, or None in a receive-only mode.
    out: Option<u16>,
    /// The signal that comes in, or None if none does: MISO, or MOSI in
    /// half-duplex mode.
    input: Option<NetId>,
}

/// The drivers on the pins, and the signals that read them.
#[derive(Clone, Copy)]
struct Pins {
    sck: DriverId,
    mosi: DriverId,
    miso: DriverId,
    nss: DriverId,
    /// What `sck` drives.
    sck_net: NetId,
    sck_in: NetId,
    mosi_in: NetId,
    miso_in: NetId,
    nss_in: NetId,
}

/// The registers, the FIFOs and the flags.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was last told: see [`Regs::tell_gate`].
    told: Hold,
    irq: u32,
    pins: Pins,
    requests: Requests,
    /// The numbers of its DMA requests in SYSCFG_CFGR3, TX first.
    lines: [u32; 2],
    traits: &'static Traits,
    cr1: u32,
    cr2: u32,
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    /// A frame is under way, or the next one is about to start.
    shifting: bool,
    /// The last bit of a controller's frame is under way.
    last_bit: bool,
    /// SPE was cleared in a receive-only mode, whose last frame is still
    /// under way.
    stopping: bool,
    /// The DMA channel that reads SPI_DR has one item left.
    last_received: bool,
    target: Target,
    /// The cycle at which the chip last went into Stop mode, which stops the
    /// SPI's clock.
    slept_at: Option<u64>,
    ovr: bool,
    /// SPI_DR was read since OVR was set: a read of SPI_SR clears it.
    ovr_read: bool,
    modf: bool,
    /// SPI_SR was accessed since MODF was set: a write to SPI_CR1 clears
    /// it.
    modf_seen: bool,
    crc: Crc,
    i2s: I2s,
    /// HCLK cycles per PCLK period, from when SPE was set.
    pclk: u64,
    /// Counts SPE being set or cleared, so that a run of frames can tell
    /// that SPE was cleared since it began.
    enabled: u64,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    requested_before: bool,
    changed_at: u64,
}

impl Regs {
    fn new(
        description: &PeripheralDescription,
        gate: Gate,
        irq: u32,
        pins: Pins,
        requests: Requests,
    ) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            told: Hold::Idle,
            irq,
            pins,
            requests,
            lines: [0; 2],
            traits: &F030,
            cr1: 0,
            cr2: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            shifting: false,
            last_bit: false,
            stopping: false,
            last_received: false,
            target: Target::IDLE,
            slept_at: None,
            ovr: false,
            ovr_read: false,
            modf: false,
            modf_seen: false,
            crc: Crc::RESET,
            i2s: I2s::RESET,
            pclk: 1,
            enabled: 0,
            requested_before: false,
            changed_at: 0,
        }
    }

    /// The bits of a frame, from DS or DFF.
    fn bits(&self) -> u32 {
        let sixteen = if self.traits.has_dff { self.cr1 & DFF } else { self.cr2 & DS };
        if sixteen != 0 { 16 } else { 8 }
    }

    /// The bytes a frame takes in the FIFOs.
    fn frame_bytes(&self) -> usize {
        self.bits() as usize / 8
    }

    /// The bytes that each FIFO holds.
    fn capacity(&self) -> usize {
        self.traits.frames.map_or(FIFO, |frames| frames * self.frame_bytes())
    }

    fn running(&self) -> bool {
        self.cr1 & (SPE | MSTR) == SPE | MSTR
    }

    /// Whether the settings have the SPI send: not in either receive-only
    /// mode, RXONLY or BIDIMODE without BIDIOE.
    fn sends(&self) -> bool {
        self.cr1 & RXONLY == 0 && self.cr1 & (BIDIMODE | BIDIOE) != BIDIMODE
    }

    /// The signal that comes in: MISO, MOSI in half-duplex mode, and none
    /// while that sends (section 27.4.1, BIDIOE: "transmit-only mode").
    fn input(&self) -> Option<NetId> {
        match (self.cr1 & BIDIMODE != 0, self.cr1 & BIDIOE != 0) {
            (false, _) => Some(self.pins.miso_in),
            (true, false) => Some(self.pins.mosi_in),
            (true, true) => None,
        }
    }

    /// Whether the controller has a frame to shift: one in TXFIFO, or in a
    /// receive-only mode always.
    fn has_frame(&self) -> bool {
        self.running() && (!self.sends() || self.has_out())
    }

    /// Whether there is a frame to send: one in TXFIFO, or the CRC.
    fn has_out(&self) -> bool {
        self.tx.len() >= self.frame_bytes() || self.crc_waits()
    }

    /// Whether the CRC is to go out after the frames in TXFIFO.
    fn crc_waits(&self) -> bool {
        self.cr1 & CRCNEXT != 0 || self.crc.after_dma
    }

    /// Take the next frame that goes out, of which there is one, from TXFIFO or
    /// the CRC.
    fn next_out(&mut self) -> u16 {
        self.crc.in_frame = self.tx.is_empty();
        if self.crc.in_frame {
            self.cr1 &= !CRCNEXT;
            self.crc.after_dma = false;
            return self.crc.sent;
        }
        let frame = self.pop_frame();
        if self.cr1 & CRCEN != 0 {
            self.crc.send(frame, self.bits());
        }
        frame
    }

    /// Take the next frame, if there is one, from TXFIFO to the shift
    /// register if it sends.
    fn take_frame(&mut self) -> Option<Frame> {
        self.last_bit = false;
        if !self.has_frame() {
            return None;
        }
        self.shifting = true;
        let out = self.sends().then(|| self.next_out());
        Some(Frame { out, input: self.input() })
    }

    /// Take a frame from TXFIFO, which has one.
    fn pop_frame(&mut self) -> u16 {
        let low = self.tx.pop_front().expect("a frame is there");
        let two = self.frame_bytes() == 2;
        let high = if two { self.tx.pop_front().expect("a frame") } else { 0 };
        u16::from_le_bytes([low, high])
    }

    /// Put a received frame in RXFIFO, or lose it with OVR set (section
    /// 27.3.11.2).
    fn receive(&mut self, frame: u16) {
        if self.cr1 & CRCEN != 0 {
            self.crc.receive(frame, self.bits());
        }
        let bytes = frame.to_le_bytes();
        let bytes = &bytes[..self.frame_bytes()];
        if self.ovr || self.rx.len() + bytes.len() > self.capacity() {
            self.ovr = true;
            return;
        }
        self.rx.extend(bytes);
    }

    fn txe(&self) -> bool {
        if self.i2s.is_selected() {
            return self.i2s.txe();
        }
        self.tx.len() <= self.capacity() / 2
    }

    fn rxne(&self) -> bool {
        if self.i2s.is_selected() {
            return self.i2s.rxne();
        }
        // Section 27.3.9.7, note 7: LDMA_RX changes the threshold to 8 bits
        // "when the last data frame is processed".
        let last = self.last_received && self.packs_odd(LDMA_RX | RXDMAEN);
        let threshold = match self.traits.has_dff {
            true => self.frame_bytes(),
            false if self.cr2 & FRXTH != 0 || last => 1,
            false => 2,
        };
        self.rx.len() >= threshold
    }

    /// Whether a frame is under way or about to be.
    fn busy(&self) -> bool {
        self.shifting
            || self.target.in_frame()
            || (self.running() && (!self.sends() || !self.tx.is_empty() || self.crc_waits()))
    }

    /// BSY, which is low "in the bidirectional receive mode of master mode"
    /// (section 27.3.10.3).
    fn bsy(&self) -> bool {
        if self.is_target() {
            return self.target_busy();
        }
        let ends = if self.sends() { !self.has_out() } else { self.stopping };
        if self.traits.has_an1034 && self.last_bit && ends {
            return false;
        }
        self.busy() && self.cr1 & (MSTR | BIDIMODE | BIDIOE) != MSTR | BIDIMODE
    }

    /// A FIFO's level as FTLVL and FRLVL give it: empty, a quarter, a
    /// half, or full, which section 27.4.3 says FTLVL is above a half.
    fn level(&self, fifo: &VecDeque<u8>) -> u32 {
        let units = if self.traits.frames.is_some() { self.frame_bytes() } else { 1 };
        (fifo.len().div_ceil(units) as u32).min(self.traits.full)
    }

    fn sr(&self) -> u32 {
        if self.i2s.is_selected() {
            return self.i2s.sr();
        }
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        bit(self.rxne(), RXNE)
            | bit(self.txe(), TXE)
            | bit(self.crc.error, CRCERR)
            | bit(self.modf, MODF)
            | bit(self.ovr, OVR)
            | bit(self.bsy(), BSY)
            | self.level(&self.rx) << 9
            | self.level(&self.tx) << 11
    }

    // ---- interrupts ----

    fn request(&self) -> bool {
        if self.i2s.is_selected() {
            return self.i2s.request(self.cr2);
        }
        let on = |bits: u32| self.cr2 & bits != 0;
        (self.txe() && on(TXEIE))
            || (self.rxne() && on(RXNEIE))
            || ((self.ovr || self.modf || self.crc.error) && on(ERRIE))
    }

    /// Change something at `cx.cycle`, keeping the interrupt request from
    /// before for that cycle: a flag requests the interrupt from the next.
    /// See how far the DMA is, too.
    fn noting<T>(&mut self, cx: &mut BusCx, change: impl FnOnce(&mut Self, &mut BusCx) -> T) -> T {
        let before = self.request();
        self.last_received = self.last_to_receive(cx);
        let result = change(self, cx);
        if self.request() != before && self.changed_at != cx.cycle {
            self.requested_before = before;
            self.changed_at = cx.cycle;
        }
        result
    }

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.request() } else { self.requested_before };
        if requested { 1 << self.irq } else { 0 }
    }

    /// Drive the DMA requests that changed: TXE with TXDMAEN, and RXNE with
    /// RXDMAEN (section 27.3.9.5). Tell the gate, too.
    fn drive_requests(&mut self, cx: &mut BusCx) {
        let on = |bit: u32| self.cr2 & bit != 0;
        let levels = [self.txe() && on(TXDMAEN), self.rxne() && on(RXDMAEN)];
        for (driver, drive) in self.requests.changes(levels) {
            cx.drive(driver, drive);
        }
        self.tell_gate(cx);
    }

    /// Tell the gate what closing it would do to the SPI now, if that changed.
    fn tell_gate(&mut self, cx: &mut BusCx) {
        let hold = if self.i2s.is_on() {
            Hold::Unstoppable("stopping the clock of an I2S interface with I2SE set")
        } else if self.is_target() {
            Hold::Unstoppable("stopping the clock of an SPI target with SPE set")
        } else if !self.busy() {
            Hold::Idle
        } else if self.pclk > 1 {
            Hold::Unstoppable("stopping the clock of a busy SPI with an APB prescaler above 1")
        } else {
            Hold::Working(BY)
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.set_hold(self.gate, hold);
        }
    }

    /// Whether SPI_CR2 has `bits`, LDMA_TX or LDMA_RX with the DMA enable that
    /// belongs to it, and frames of 8 bits, without which section 27.4.2 has
    /// them do nothing.
    fn packs_odd(&self, bits: u32) -> bool {
        self.cr2 & (bits | DS) == bits
    }

    /// Whether the DMA channel that reads SPI_DR has one item left, besides
    /// one that it is moving.
    fn last_to_receive(&self, cx: &BusCx) -> bool {
        let routes = &cx.shared::<Shared>().dma;
        let Some(channel) = routes.channel(self.lines[1]) else { return false };
        match routes.serving {
            Some(serving) if serving.channel == channel => serving.left == 1,
            _ => routes.left.get(channel) == Some(&1),
        }
    }

    /// The bytes of an access to SPI_DR: one for a half-word that is the last
    /// of the DMA channel that serves the request `line`, if `bits` say that it
    /// moves an odd number of frames (section 27.3.9.6).
    fn access_bytes(&self, size: Size, line: u32, bits: u32, cx: &BusCx) -> usize {
        let routes = &cx.shared::<Shared>().dma;
        let last = |Serving { channel, last, .. }| last && routes.channel(line) == Some(channel);
        let odd = self.packs_odd(bits) && routes.serving.is_some_and(last);
        if size == Size::Byte || odd { 1 } else { 2 }
    }

    /// A fault if an access to SPI_DR of `bytes` bytes does not go with the
    /// size of a frame.
    fn check_size(&self, bytes: usize) -> Result<(), PeripheralFault> {
        let what = match bytes.cmp(&self.frame_bytes()) {
            Ordering::Less => "a byte access to SPI_DR with frames of 16 bits",
            Ordering::Greater if !self.traits.packs => {
                "a half-word access to SPI_DR with frames of 8 bits"
            }
            _ => return Ok(()),
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    // ---- pins ----

    /// Drive a controller's pins as NSS's settings ask, outside a frame: SCK
    /// idle, MOSI unknown if it sends, and NSS low with SSOE and without
    /// SSM, while SPE is set.
    /// Otherwise the pins are released (section 27.3.9.7, note 1).
    fn enable_pins(&mut self, on: bool, cx: &mut BusCx) {
        let (sck, mosi, nss) = if on {
            let level = |high: bool| if high { Drive::High } else { Drive::Low };
            let managed = self.cr2 & SSOE != 0 && self.cr1 & SSM == 0;
            let nss = if managed { Drive::Low } else { Drive::HighZ };
            (level(self.cr1 & CPOL != 0), self.idle_mosi(), nss)
        } else {
            (Drive::HighZ, Drive::HighZ, Drive::HighZ)
        };
        cx.drive(self.pins.sck, sck);
        cx.drive(self.pins.mosi, mosi);
        cx.drive(self.pins.nss, nss);
    }

    /// What MOSI has outside a frame, before the first or as the direction
    /// changes.
    fn idle_mosi(&self) -> Drive {
        if self.sends() { Drive::Unknown } else { Drive::HighZ }
    }

    /// The NSS signal, while a low level on it is a mode fault: with SPE and
    /// MSTR, and without SSM and SSOE (section 27.3.5).
    fn watched_nss(&self) -> Option<NetId> {
        let watched = self.running() && self.cr1 & SSM == 0 && self.cr2 & SSOE == 0;
        watched.then_some(self.pins.nss_in)
    }

    /// Take a mode fault if NSS is low and must not be. A floating NSS, or
    /// one at a level nobody knows, is a finding, and high if it is allowed.
    fn check_nss(&mut self, cx: &mut BusCx) {
        let Some(nss) = self.watched_nss() else { return };
        let level = cx.nets.level(nss);
        if let Some(finding) = Finding::unclear_input(level, nss, cx.time(), BY) {
            cx.report(finding);
        }
        if level == Level::Low {
            self.noting(cx, |regs, _| regs.mode_fault());
            self.switch(false, cx);
        }
    }

    // ---- registers ----

    fn read_register(
        &mut self,
        offset: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::SR => {
                if self.ovr_read {
                    // Section 27.3.11.2: "Clearing the OVR bit is done by a
                    // read access to the SPI_DR register followed by a read
                    // access to the SPI_SR register."
                    self.ovr = false;
                    self.ovr_read = false;
                }
                let sr = self.sr();
                if self.i2s.is_selected() {
                    self.i2s.read_sr();
                }
                self.modf_seen |= self.modf;
                sr
            }
            reg::DR => self.read_dr(size, cx)?,
            reg::CRCPR if self.traits.has_crc => u32::from(self.crc.polynomial),
            reg::RXCRCR | reg::TXCRCR if self.traits.has_crc => {
                if self.bsy() {
                    let by = "SPI_RXCRCR or SPI_TXCRCR with BSY set";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                let received = offset == reg::RXCRCR;
                u32::from(if received { self.crc.received } else { self.crc.sent })
            }
            reg::I2SCFGR if self.traits.has_i2s => self.i2s.cfgr,
            reg::I2SPR if self.traits.has_i2s => self.i2s.pr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Take a byte from RXFIFO, or two for a half-word. What RXFIFO does not
    /// have is a finding, and reads as 0.
    // TODO: check on hardware what the high byte of the last half-word has with
    // LDMA_RX. The model gives 0.
    fn read_dr(&mut self, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.i2s.is_selected() {
            Self::check_i2s_size(size)?;
            // Section 29.5.4: it resets to 0.
            return Ok(u32::from(self.i2s.read_dr().unwrap_or(0)));
        }
        let mut bytes = self.access_bytes(size, self.lines[1], LDMA_RX | RXDMAEN, cx);
        if !self.traits.packs && self.frame_bytes() == 1 && self.rx.len() <= 1 {
            bytes = 1;
        }
        self.check_size(bytes)?;
        if self.rx.len() < bytes {
            cx.report(Finding::undefined_register(cx.time(), "SPI_DR with too little in RXFIFO"));
        }
        let low = self.rx.pop_front().unwrap_or(0);
        let high = if bytes == 2 { self.rx.pop_front().unwrap_or(0) } else { 0 };
        self.ovr_read |= self.ovr;
        Ok(u32::from(u16::from_le_bytes([low, high])))
    }

    /// Section 29.4.1 of the PY32F040 Reference Manual V0.2: I2S uses SPI_DR
    /// "for 16-bit wide mode data transfer".
    fn check_i2s_size(size: Size) -> Result<(), PeripheralFault> {
        if size == Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte access to SPI_DR in I2S mode",
            });
        }
        Ok(())
    }

    /// Put a byte in TXFIFO, or two for a half-word.
    fn write_dr(&mut self, value: u32, size: Size, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.i2s.is_selected() {
            Self::check_i2s_size(size)?;
            return self.i2s.write_dr(value as u16);
        }
        let bytes = self.access_bytes(size, self.lines[0], LDMA_TX | TXDMAEN, cx);
        self.check_size(bytes)?;
        if !self.sends() {
            // Section 27.3.9.1: the FIFOs are used "in all SPI modes except for
            // receiver-only mode".
            return Err(PeripheralFault::Unmodelled {
                what: "writing SPI_DR in a receive-only mode",
            });
        }
        if !self.txe() {
            // Section 27.3.9.1: with TXE clear "the TXFIFO is considered as
            // full", so it "can only store up to three" frames of 8 bits.
            return Err(PeripheralFault::Unmodelled { what: "writing SPI_DR with TXFIFO full" });
        }
        if self.tx.len() + bytes > self.capacity() {
            return Err(PeripheralFault::Unmodelled {
                what: "writing two frames to SPI_DR with room for one in TXFIFO",
            });
        }
        self.tx.extend(&(value as u16).to_le_bytes()[..bytes]);
        let routes = &cx.shared::<Shared>().dma;
        let channel = routes.channel(self.lines[0]);
        if self.cr1 & CRCEN != 0
            && routes
                .serving
                .is_some_and(|serving| serving.last && Some(serving.channel) == channel)
        {
            self.crc.after_dma = true;
        }
        Ok(())
    }

    /// A change that section 27.4 allows only while SPE is clear.
    fn while_disabled(&self, changed: u32, what: &'static str) -> Result<(), PeripheralFault> {
        if (self.cr1 & SPE != 0 || self.stopping) && changed != 0 {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    /// A change that section 27.4 allows only while no frame is under way.
    fn while_idle(&self, changed: u32, what: &'static str) -> Result<(), PeripheralFault> {
        if self.busy() && changed != 0 {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    /// A fault if SPI_CR1 cannot have `value` whatever the interface does.
    fn check_cr1(&self, value: u32) -> Result<(), PeripheralFault> {
        let dff = if self.traits.has_dff { DFF } else { 0 };
        let crc = if self.traits.has_crc { CRCEN | CRCNEXT } else { 0 };
        let what = if value & CR1_RESERVED & !(dff | crc) != 0 {
            "a reserved bit of SPI_CR1"
        } else if value & (CRCNEXT | CRCEN) == CRCNEXT {
            "CRCNEXT without CRCEN"
        } else if value & CRCEN != 0 && value & (BIDIMODE | RXONLY) != 0 {
            // PY32F040 Reference Manual V0.2 section 29.5.1: "This bit can only
            // be used in full duplex mode."
            "an SPI's CRC (CRCEN) with BIDIMODE or RXONLY set"
        } else if value & (CRCEN | LSBFIRST) == CRCEN | LSBFIRST {
            "an SPI's CRC (CRCEN) with LSBFIRST set"
        } else {
            return Ok(());
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    fn write_cr1(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.check_cr1(value)?;
        if self.i2s.is_selected() && value & SPE != 0 {
            // PY32F040 Reference Manual V0.2 section 29.4.1: SPI_CR1 is "not
            // used in I2S mode".
            return Err(PeripheralFault::Unmodelled { what: "setting SPE in I2S mode" });
        }
        if value & (RXONLY | BIDIMODE) == RXONLY | BIDIMODE {
            // Section 27.3.7: they "cannot be active at the same time".
            return Err(PeripheralFault::Unmodelled { what: "RXONLY together with BIDIMODE" });
        }
        let changed = self.cr1 ^ value;
        // PY32F002B Reference Manual V1.0 section 21.4.1: "This bit can only be
        // written if SPI disables (SPE=0), otherwise an error occurs."
        self.while_disabled(changed & DFF, "changing DFF while SPE is set")?;
        // PY32F040 Reference Manual V0.2 section 29.5.1 has the same of CRCEN.
        self.while_disabled(changed & CRCEN, "changing CRCEN while SPE is set")?;
        // Section 27.3.6.1: "SPI must be disabled (SPE = 0) before CPOL/CPHA
        // is changed."
        self.while_disabled(changed & (CPOL | CPHA), "changing CPOL or CPHA while SPE is set")?;
        self.while_idle(
            changed & (BR | MSTR | LSBFIRST),
            "changing BR, MSTR or LSBFIRST while SPI is busy",
        )?;
        // Clearing RXONLY ends receive-only mode with the frame (section
        // 27.3.2.3), but no document says what the others do to one.
        self.while_idle(
            changed & (BIDIMODE | BIDIOE) | value & !self.cr1 & RXONLY,
            "changing the direction of the transfer (BIDIMODE, BIDIOE, RXONLY) while SPI is busy",
        )?;
        if value & SPE != 0 && self.stopping {
            return Err(PeripheralFault::Unmodelled {
                what: "setting SPE before the last frame of a receive-only mode has ended",
            });
        }
        let unfinished = match self.is_target() {
            true => self.target_busy() || !self.tx.is_empty() || self.crc_waits(),
            false => self.sends() && self.busy(),
        };
        if changed & SPE != 0 && value & SPE == 0 && unfinished {
            // Section 27.3.9.3: "When the SPI is disabled at the master
            // transmitter while a frame transaction is ongoing or next data
            // frame is stored in TXFIFO, the SPI behavior is not guaranteed."
            // It says nothing of a target.
            return Err(PeripheralFault::Unmodelled {
                what: "clearing SPE while a frame is under way or waits in TXFIFO",
            });
        }
        let mut value = value;
        if self.modf {
            if self.modf_seen {
                self.modf = false;
                self.modf_seen = false;
            } else {
                // Section 27.3.11.1: "hardware does not allow the SPE and MSTR
                // bits to be set while the MODF bit is set".
                value &= !(SPE | MSTR);
            }
        }
        let was_on = self.cr1 & SPE != 0;
        self.cr1 = value;
        if changed & value & CRCEN != 0 {
            self.crc.restart();
        }
        if value & (SPE | MSTR | SSM) == SPE | MSTR | SSM && value & SSI == 0 {
            self.mode_fault();
        }
        let on = self.cr1 & SPE != 0;
        if on && was_on && changed & MSTR != 0 {
            // As section 27.3.4 has a node take over the bus.
            self.switch(false, cx);
            self.switch(true, cx);
        } else if on == was_on {
            if self.running() && changed & (BIDIMODE | BIDIOE | RXONLY) != 0 {
                cx.drive(self.pins.mosi, self.idle_mosi());
            }
        } else if value & SPE == 0 && self.shifting {
            // Section 27.3.9.3: in a receive-only mode SPE is cleared "while
            // the last data frame is ongoing", which still comes in.
            self.stopping = true;
        } else {
            self.switch(on, cx);
        }
        self.check_nss(cx);
        Ok(())
    }

    /// A controller whose internal NSS is low: MODF, and SPE and MSTR
    /// cleared (section 27.3.11.1).
    fn mode_fault(&mut self) {
        self.modf = true;
        self.modf_seen = false;
        self.cr1 &= !(SPE | MSTR);
    }

    /// SPE set or cleared: hold PCLK for the shifter, and drive or release
    /// the pins.
    fn switch(&mut self, on: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.hold_pclk(on);
        self.pclk = shared.clocks.apb_divider();
        self.enabled += 1;
        self.shifting = false;
        self.last_bit = false;
        self.stopping = false;
        self.enable_pins(on && self.running(), cx);
        self.switch_target(cx);
        self.tell_gate(cx);
    }

    fn write_cr2(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let mut value = value;
        if self.traits.frames.is_some() && value & CLRTXFIFO != 0 {
            // PY32F002B-C Reference Manual V1.0 section 21.4.2: "Set by
            // software and reset by hardware", and "written only when SPI is
            // disabled (SPE = '0') for valid operation".
            self.while_disabled(CLRTXFIFO, "setting CLRTXFIFO while SPE is set")?;
            self.tx.clear();
            value &= !CLRTXFIFO;
        }
        if value & self.traits.cr2_reserved != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of SPI_CR2" });
        }
        let value = value & !CR2_READ_ONLY;
        let changed = self.cr2 ^ value;
        self.while_disabled(changed & SSOE, "changing SSOE while SPE is set")?;
        let odd = changed & (LDMA_TX | LDMA_RX);
        self.while_disabled(odd, "changing LDMA_TX or LDMA_RX while SPE is set")?;
        self.while_idle(changed & DS, "changing DS while SPI is busy")?;
        self.cr2 = value;
        Ok(())
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CR1 => self.write_cr1(value, cx)?,
            reg::CR2 => self.write_cr2(value)?,
            // The flags are read-only, but for CRCERR, which writing 0 clears.
            reg::SR => {
                self.modf_seen |= self.modf;
                self.crc.error &= value & CRCERR != 0;
            }
            reg::DR => self.write_dr(value, size, cx)?,
            reg::CRCPR if self.traits.has_crc => {
                let changed = value ^ u32::from(self.crc.polynomial);
                self.while_disabled(changed, "changing SPI_CRCPR while SPE is set")?;
                if value & 1 == 0 {
                    // PY32F040 Reference Manual V0.2 section 29.5.5.
                    return Err(PeripheralFault::Unmodelled { what: "an even SPI_CRCPR" });
                }
                self.crc.polynomial = value as u16;
            }
            reg::RXCRCR | reg::TXCRCR if self.traits.has_crc => {
                let what = "writing SPI_RXCRCR or SPI_TXCRCR, which are read-only";
                return Err(PeripheralFault::Unmodelled { what });
            }
            reg::I2SCFGR if self.traits.has_i2s => self.write_i2scfgr(value, cx)?,
            reg::I2SPR if self.traits.has_i2s => self.write_i2spr(value)?,
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// Whether an access with the clock off has no effect in any case, as the
    /// register is 0 and `value`, which is written, is too.
    fn is_idle(&self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> bool {
        let register = match addr - self.base {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::I2SCFGR if self.traits.has_i2s => self.i2s.cfgr,
            _ => return false,
        };
        !self.gate.is_on(cx) && size != Size::Byte && register == 0 && value == 0
    }

    /// The offset of the register an access is to. A word covers a 16-bit
    /// register and the 16 bits after it, which section 27.4's accesses by
    /// words take.
    fn check_access(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "an SPI interface with its clock disabled in RCC",
            });
        }
        let offset = addr - self.base;
        if offset & 3 != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to a reserved half of an SPI register",
            });
        }
        if size == Size::Byte && offset != reg::DR {
            // Section 27.4: "The SPI registers have to be accessed by 16 bits
            // and 32 bits, and the DR registers support 32 bits, 16 bits and 8
            // bits."
            return Err(PeripheralFault::Unmodelled {
                what: "a byte access to an SPI register other than DR",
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
        let result = self
            .check_access(addr, size, cx)
            .and_then(|offset| self.noting(cx, |regs, cx| regs.read_register(offset, size, cx)));
        self.drive_requests(cx);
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
        let result = self.check_access(addr, size, cx).and_then(|offset| {
            if size == Size::Word && value >> 16 != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved bit of an SPI register",
                });
            }
            self.noting(cx, |regs, cx| regs.write_register(offset, value, size, cx))
        });
        self.drive_requests(cx);
        result
    }
}

/// Each access drives the DMA requests that it changes.
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.i2s.is_on() {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with I2SE set, whose clock it stops",
            });
        }
        if mode.is_some() {
            self.slept_at = Some(cx.cycle);
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.set_hold(self.gate, Hold::Idle);
        if self.cr1 & SPE != 0 || self.stopping || self.i2s.is_on() {
            shared.clocks.hold_pclk(false);
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
