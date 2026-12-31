//! USART0 of the ATmega328P, in asynchronous, synchronous and master SPI mode.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and what happens over time is the function `behaviour`, a
//! transmitter, a receiver and the synchronous mode side by side.
//!
//! # Timing model
//!
//! The baud-rate generator restarts when UBRR0L is written. From then on:
//! - the receiver samples every `UBRR0 + 1` cycles, 16 times per bit (8 with
//!   U2X0 set);
//! - the transmitter's bit clock ticks every 16 (or 8) of those.
//!
//! Transmitter: a byte written to UDR0 starts at the next bit-clock tick
//! after the write. The start bit, the data bits (least significant first),
//! the parity bit if there is one and the stop bits each last one tick. UDRE0
//! is raised when the byte moves from the buffer to the shifter, at the start
//! of its start bit. At the end of the last stop bit the next byte starts if
//! one is waiting, otherwise TXC0 is raised. A transmitter that is disabled
//! goes on until then, and lets go of TXD.
//!
//! Receiver: a falling edge on RXD while idle makes the next sample "sample
//! 1" of a start bit. Each bit is decided by the majority of samples 8, 9
//! and 10 (4, 5 and 6 with U2X0). A start bit that votes high is dropped as
//! noise. The byte is delivered, and RXC0 raised, at the last voting sample
//! of the first stop bit. A stop bit that votes low sets FE0, and a parity bit
//! that does not match the data sets UPE0. A byte that arrives
//! while two are already waiting stays in the shift register until a read of
//! UDR0 makes room for it. A new start bit before that loses it and sets DOR0.
//! Disabling the receiver loses the frame that is coming in. With MPCM0 set as
//! a frame arrives, one that is not an address is dropped.
//!
//! A frame format takes effect with the receiver or the transmitter on. A new
//! one "will corrupt all ongoing communication" (DS40002061B section 20.4), so
//! it faults in the middle of a frame. The ninth data bit to send is taken
//! from TXB80 as UDR0 is written.
//!
//! # Flow control
//!
//! The USART1 of the ATmega16U2 (Atmel-7799E sections 18.10 and 18.11.5) and of
//! the ATmega32U4 (Atmel-7766J sections 18.9 and 18.11.5) has hardware flow
//! control, which UCSR1D switches on:
//! - With RTSEN set, RTS is high while two bytes are waiting to be read. It
//!   rises as the second is delivered. The datasheets have that "at 2/3 of the
//!   last received stop bit", which the last voting sample is closest to.
//! - With CTSEN set, a byte is sent only if CTS was low when it was last looked
//!   at: when UDR1 is written, in the middle of a stop bit, and as CTSEN is
//!   set. A byte held back goes out at the first tick of the bit clock after
//!   CTS falls, and TXC1 waits for it.
//!
//! As for the timers, a flag raised at one clock edge requests its interrupt
//! from the next edge on.
// TODO: measure on hardware: the phase of the bit clock relative to a UDR0
// write, and whether TXC0 is raised at the end of the stop bit. With flow
// control: when RTS rises within the stop bit, and how long after CTS falls a
// byte held back starts.
//!
//! # Synchronous mode
//!
//! In synchronous mode (DS40002061B section 20.3.4) a bit lasts a period of
//! XCKn. TXD changes at one edge and RXD is sampled once at the other, as
//! UCPOL0 selects. The frames are those of the asynchronous mode. A frame
//! starts at the first edge that changes TXD after the write of UDR0, and TXC0
//! is raised at the one that ends its last stop bit. A start bit is a low
//! sample after RXD was high, at the last sample or as the receiver was turned
//! on. RXC0 is raised with the sample of the first
//! stop bit.
//!
//! DDRx makes XCKn an output on a master and an input on a slave (section
//! 20.3). A master's edges are ticks of the baud-rate generator, two to a bit
//! (table 20-1). They go on while the transmitter or the receiver is on, as
//! figure 20-2 has the clock come from the generator, whatever is sent.
//!
//! A slave sees an edge 2 cycles after the first clock edge that finds it
//! (section 20.3.3), and changes TXD then. RXD is as it was at the edge. XCKn
//! high or low for less than 2 cycles, faster than fosc/4, is a finding. In the
//! sleep modes that stop clkI/O a slave does not see the edges, and one it
//! misses is a finding.
// TODO: measure on hardware whether a master's XCK runs between frames, when a
// slave's TXD changes after an edge, and which sample of RXD it takes.
//!
//! # Master SPI mode
//!
//! In master SPI mode (DS40002061B chapter 21) XCKn is the clock, while DDRx
//! makes it an output, TXD is MOSI and RXD is MISO. A bit lasts two ticks of
//! the baud-rate generator (table 21-1), and a byte starts at the next tick of
//! that bit clock after the write of UDR0. The first edge of XCKn comes half a
//! bit later and the byte ends, with TXC0 raised, after 8 bits: the "Master
//! mode timing diagram" is the SPI's (section 21.7, see [`crate::spi`]). RXD is
//! sampled at the time of each sampling edge, and a byte received at the last.
//! TXD goes back to high after a byte that no other follows. With UCPHA0 set,
//! whose last bit is sampled at the end of the byte, it does so half a bit
//! later.
//!
//! XCKn takes its idle level as the mode is selected. Section 21.5.1 has that
//! wait for the baud-rate generator if UBRR0 is not 0, which firmware avoids.
// TODO: measure on hardware when the first edge of XCKn follows the write of
// UDR0, and when RXC0 and TXC0 rise against its edges.
//!
//! # Start frame detection
//!
//! The USARTs of the ATtiny441 and 841 can wake the chip as a frame comes in
//! (doc8495H section 18.9.4). With SFDE in UCSRnD set, a falling edge on RXD
//! while no frame comes in sets RXS, which requests an interrupt of its own
//! with RXSIE. In a sleep mode that stops clkI/O the edge has the calibrated
//! oscillator clock the USART, which receives the frame while the CPU goes on
//! sleeping or wakes: with RXS if RXSIE is set, and with RXC if RXCIE is (table
//! 18-15). SFDE with neither is reserved, and faults as a frame comes in. With
//! SFDE clear the detector is off, and RXS stays as it is.
//!
//! The model has the oscillator start at once. The datasheet has it take a time
//! that "varies with supply voltage and temperature", which it does not give,
//! but for how it narrows the receiver's margin in tables 18-4 and 18-5. They
//! end at 115.2 kbps, and a frame that is faster while the chip sleeps is a
//! fault. So is one with a clock source that is not the calibrated oscillator,
//! as the datasheet does not say what the USART runs from after the wake.
// TODO: measure on hardware how long the oscillator takes to start, and whether
// RXS is set with SFDE clear.
//!
//! In those sleep modes the detector is modelled in asynchronous mode, and
//! faults in synchronous mode, or if the USART sends or receives as the chip
//! goes to sleep.
//!
//! Not modelled, and a fault: flow control in the modes other than
//! asynchronous, and turning a synchronous master into a slave, or a slave into
//! a master, during a frame.

use std::collections::VecDeque;
use std::ops::Bound;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time, first, join};
use microsim_core::{Finding, PeripheralFault};

use crate::layout::{Layout, ModelledRegister};
use crate::{Shared, didr, power, remap, sleep};

#[cfg(test)]
mod tests;

// Data-space addresses.
pub const UCSR0A: u16 = 0xC0;
pub const UCSR0B: u16 = 0xC1;
pub const UCSR0C: u16 = 0xC2;
/// UCSRnD, which the ATmega328P does not have. Others have it after UCSRnC.
pub const UCSR0D: u16 = 0xC3;
pub const UBRR0L: u16 = 0xC4;
pub const UBRR0H: u16 = 0xC5;
pub const UDR0: u16 = 0xC6;

/// The registers the model implements, by their names with `{n}` for the
/// USART's number. The description has UBRRn as one register of two bytes.
pub const REGISTERS: [ModelledRegister; 5] = [
    ModelledRegister { name: "UCSR{n}A", bytes: &[UCSR0A], reset: Some(UDRE as u32) },
    ModelledRegister { name: "UCSR{n}B", bytes: &[UCSR0B], reset: Some(0) },
    ModelledRegister { name: "UCSR{n}C", bytes: &[UCSR0C], reset: Some(FRAME_8N1 as u32) },
    ModelledRegister { name: "UBRR{n}", bytes: &[UBRR0L, UBRR0H], reset: Some(0) },
    ModelledRegister { name: "UDR{n}", bytes: &[UDR0], reset: Some(0) },
];

/// The same of a USART without a number, whose UBRRL and UBRRH may be apart
/// (doc8246B section 14.10).
pub const UNNUMBERED: [ModelledRegister; 6] = [
    ModelledRegister { name: "UCSRA", bytes: &[UCSR0A], reset: Some(UDRE as u32) },
    ModelledRegister { name: "UCSRB", bytes: &[UCSR0B], reset: Some(0) },
    ModelledRegister { name: "UCSRC", bytes: &[UCSR0C], reset: Some(FRAME_8N1 as u32) },
    ModelledRegister { name: "UBRRL", bytes: &[UBRR0L], reset: Some(0) },
    ModelledRegister { name: "UBRRH", bytes: &[UBRR0H], reset: Some(0) },
    ModelledRegister { name: "UDR", bytes: &[UDR0], reset: Some(0) },
];

/// The register of a USART with flow control or start frame detection, besides
/// [`REGISTERS`].
pub const CONTROL_D: ModelledRegister =
    ModelledRegister { name: "UCSR{n}D", bytes: &[UCSR0D], reset: Some(0) };

/// UBRR of a USART without a number that has it as one register, where
/// [`UNNUMBERED`] has its two bytes.
pub const UNNUMBERED_UBRR: ModelledRegister =
    ModelledRegister { name: "UBRR", bytes: &[UBRR0L, UBRR0H], reset: Some(0) };

/// [`CONTROL_D`] of a USART without a number.
pub const UNNUMBERED_CONTROL_D: ModelledRegister = ModelledRegister { name: "UCSRD", ..CONTROL_D };

// UCSR0A
pub const RXC: u8 = 1 << 7;
pub const TXC: u8 = 1 << 6;
pub const UDRE: u8 = 1 << 5;
pub const FE: u8 = 1 << 4;
pub const DOR: u8 = 1 << 3;
pub const UPE: u8 = 1 << 2;
pub const U2X: u8 = 1 << 1;
const MPCM: u8 = 1 << 0;

// UCSR0B
pub const RXCIE: u8 = 1 << 7;
pub const TXCIE: u8 = 1 << 6;
pub const UDRIE: u8 = 1 << 5;
pub const RXEN: u8 = 1 << 4;
pub const TXEN: u8 = 1 << 3;
const UCSZ02: u8 = 1 << 2;
const RXB8: u8 = 1 << 1;
const TXB8: u8 = 1 << 0;

// UCSRnD with start frame detection, doc8495H section 18.12.5. The other bits
// are reserved, and read as 0.
const RXSIE: u8 = 1 << 7;
const RXS: u8 = 1 << 6;
const SFDE: u8 = 1 << 5;

/// The shortest bit of a frame that comes in during a sleep mode: that of
/// 115.2 kbps, the last row of doc8495H tables 18-4 and 18-5, less the 4% that
/// a value of UBRRn may be off by.
const SHORTEST_BIT_ASLEEP: Time = Time::from_ns(8_333);

// UCSRnD with flow control.
pub const CTSEN: u8 = 1 << 1;
pub const RTSEN: u8 = 1 << 0;

/// UCSR0C for asynchronous 8N1, which is also its reset value.
const FRAME_8N1: u8 = 0x06;

// UCSRnC
const UMSEL: u8 = 0b11 << 6;
const UPM: u8 = 0b11 << 4;
const USBS: u8 = 1 << 3;
const UCSZ: u8 = 0b11 << 1;
const UCPOL: u8 = 1 << 0;
// UCSRnC in master SPI mode, DS40002061B section 21.8.4.
const UDORD: u8 = 1 << 2;
const UCPHA: u8 = 1 << 1;

// UMSELn, table 20-8.
const ASYNCHRONOUS: u8 = 0b00 << 6;
const SYNCHRONOUS: u8 = 0b01 << 6;
const RESERVED_MODE: u8 = 0b10 << 6;
const MASTER_SPI: u8 = 0b11 << 6;

/// What a new frame format faults with while a frame is on its way.
const FORMAT_CHANGED: PeripheralFault = PeripheralFault::Undefined {
    what: "changing the USART's mode or format while it sends or receives (UCSRnB, UCSRnC)",
};

// Interrupt vector numbers on the ATmega328P.
pub const VECTOR_RX: u32 = 18;
pub const VECTOR_UDRE: u32 = 19;
pub const VECTOR_TX: u32 = 20;

/// The interrupt vector numbers of the USART on a device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub rx: u32,
    pub udre: u32,
    pub tx: u32,
}

impl Vectors {
    /// The vectors by their names in the description's usart kind.
    pub const NAMES: [&str; 3] = ["RX", "UDRE", "TX"];
}

impl Default for Vectors {
    /// The vectors on the ATmega328P.
    fn default() -> Self {
        Vectors { rx: VECTOR_RX, udre: VECTOR_UDRE, tx: VECTOR_TX }
    }
}

/// What flow control faults with in the other modes, which the datasheets do
/// not tell of.
const FLOW_CONTROL_MODE: PeripheralFault = PeripheralFault::Unmodelled {
    what: "the USART's flow control in a mode other than asynchronous (UCSRnD)",
};

/// What start frame detection faults with in master SPI mode, which has no
/// frames.
const DETECTION_MODE: PeripheralFault = PeripheralFault::Undefined {
    what: "the USART's start frame detection in master SPI mode (UCSRnD SFDEn)",
};

/// The bits of a frame besides its start bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Format {
    /// How many data bits there are, 5 to 9.
    pub(crate) data: u8,
    pub(crate) parity: Option<Parity>,
    /// How many stop bits the transmitter sends. The receiver looks at the
    /// first only.
    pub(crate) stop: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Parity {
    Even,
    Odd,
}

impl Format {
    /// The format that UCSRnB and UCSRnC select, DS40002061B tables 20-9 to
    /// 20-11.
    fn of(ucsrb: u8, ucsrc: u8) -> Result<Format, PeripheralFault> {
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        let data = match (ucsrb & UCSZ02 != 0, (ucsrc & UCSZ) >> 1) {
            (false, size) => 5 + size,
            (true, 0b11) => 9,
            (true, _) => return undefined("a reserved USART character size (UCSZn2:0)"),
        };
        let parity = match (ucsrc & UPM) >> 4 {
            0b00 => None,
            0b10 => Some(Parity::Even),
            0b11 => Some(Parity::Odd),
            _ => return undefined("a reserved USART parity mode (UPMn1:0)"),
        };
        if ucsrc & (UMSEL | UCPOL) == ASYNCHRONOUS | UCPOL {
            return undefined("a USART clock polarity in asynchronous mode (UCPOLn)");
        }
        Ok(Format { data, parity, stop: if ucsrc & USBS != 0 { 2 } else { 1 } })
    }

    /// The parity bit that goes with `data`: DS40002061B section 20.4.1, the
    /// exclusive-or of all data bits, inverted for odd parity.
    fn parity(self, data: u16) -> Option<bool> {
        self.parity.map(|parity| data.count_ones().is_multiple_of(2) == (parity == Parity::Odd))
    }

    /// The number of the first stop bit in a frame, whose start bit is 0.
    pub(crate) fn stop_bit(self) -> u64 {
        1 + u64::from(self.data) + u64::from(self.parity.is_some())
    }

    /// The frame whose bits, from its start bit on, `bit` gives by number.
    pub(crate) fn received(self, bit: impl Fn(u64) -> bool) -> Received {
        let bits = u64::from(self.data);
        let data = (0..bits).fold(0, |data, n| data | u16::from(bit(n + 1)) << n);
        Received {
            data,
            frame_error: !bit(self.stop_bit()),
            parity_error: self.parity(data).is_some_and(|parity| bit(bits + 1) != parity),
        }
    }

    /// The bits of a frame in the order they are sent.
    pub(crate) fn frame(self, data: u16) -> impl Iterator<Item = bool> {
        std::iter::once(false)
            .chain((0..self.data).map(move |bit| data >> bit & 1 != 0))
            .chain(self.parity(data & ((1 << self.data) - 1)))
            .chain((0..self.stop).map(|_| true))
    }
}

/// How master SPI mode clocks and orders the bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Spi {
    lsb_first: bool,
    /// Whether the trailing edge of a bit samples, rather than the leading one.
    cpha: bool,
    /// XCKn's idle level.
    cpol: bool,
}

impl Spi {
    /// What UCSRnB and UCSRnC select in master SPI mode.
    fn of(ucsrb: u8, ucsrc: u8) -> Result<Spi, PeripheralFault> {
        // Sections 21.8.3 and 21.8.4: "these bits must be written to zero".
        if ucsrb & (UCSZ02 | TXB8) != 0 || ucsrc & (UPM | USBS) != 0 {
            return Err(PeripheralFault::Undefined {
                what: "setting a reserved bit of UCSRnB or UCSRnC in master SPI mode",
            });
        }
        let set = |bit| ucsrc & bit != 0;
        Ok(Spi { lsb_first: set(UDORD), cpha: set(UCPHA), cpol: set(UCPOL) })
    }
}

/// What the USART sends and receives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Setup {
    Asynchronous(Format),
    Synchronous {
        format: Format,
        /// UCPOLn: TXD changes at the falling edge of XCKn, not at the rising
        /// one.
        cpol: bool,
    },
    Spi(Spi),
}

impl Setup {
    fn of(ucsrb: u8, ucsrc: u8) -> Result<Setup, PeripheralFault> {
        match ucsrc & UMSEL {
            ASYNCHRONOUS => Format::of(ucsrb, ucsrc).map(Setup::Asynchronous),
            MASTER_SPI => Spi::of(ucsrb, ucsrc).map(Setup::Spi),
            RESERVED_MODE => {
                Err(PeripheralFault::Undefined { what: "a reserved USART mode (UMSELn1:0)" })
            }
            _ => {
                let format = Format::of(ucsrb, ucsrc)?;
                Ok(Setup::Synchronous { format, cpol: ucsrc & UCPOL != 0 })
            }
        }
    }
}

/// A frame in the receive buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Received {
    pub(crate) data: u16,
    pub(crate) frame_error: bool,
    pub(crate) parity_error: bool,
}

/// Index into `Regs::raised_at`.
const RX: usize = 0;
const EMPTY: usize = 1;
const DONE: usize = 2;
const START: usize = 3;

/// USART0 as a peripheral of the chip.
pub type Usart0 = Async<Regs>;

/// How a USART reaches its pins.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// A driver on a net that the port passes on to the TXD pin while the
    /// USART drives it.
    pub txd: DriverId,
    /// High while the receiver is on, which makes the port turn the RXD pin
    /// into an input.
    pub rxen: DriverId,
    /// The input that reads the RXD pin.
    pub rxd: InputId,
    /// The port value of the XCK pin.
    pub xck: DriverId,
    /// High while DDRx makes XCK an output, as the port reports it.
    pub xck_output: NetId,
    /// The input that reads the XCK pin.
    pub xck_in: InputId,
    /// On a USART with hardware flow control.
    pub flow: Option<FlowWires>,
}

/// How a USART reaches the pins of its flow control.
#[derive(Clone, Copy, Debug)]
pub struct FlowWires {
    /// A driver on a net that the port passes on to the RTS pin while the
    /// USART drives it.
    pub rts: DriverId,
    /// High while CTSEN is set, for a port that turns the CTS pin into an
    /// input then.
    pub ctsen: DriverId,
    /// The input that reads the CTS pin.
    pub cts: InputId,
}

/// Create a USART, with the registers and vectors where a device has them, on
/// the first wires, or on those that REMAP selects where there are two
/// (`remap.rs`).
///
/// One with a `start` vector has start frame detection, and gates the clock
/// domain it is in itself.
pub fn placed(
    (wires, other): (Wires, Option<Wires>),
    layout: Layout,
    vectors: Vectors,
    start: Option<u32>,
) -> Usart0 {
    let sets = other.map(|other| [wires, other]);
    let detector = start.map(Detector::new);
    Async::new(Regs { sets, detector, ..Regs::new(wires, layout, vectors) }, behaviour)
}

/// Everything USART0 does over time.
async fn behaviour(cx: Cx<Regs>) {
    let (rxd, other) =
        cx.regs(|regs| (regs.wires.rxd, regs.sets.map(|[_, Wires { rxd, .. }]| rxd)));
    let elsewhere = async {
        if let Some(rxd) = other {
            receive(&cx, rxd).await;
        }
    };
    let receive = join(receive(&cx, rxd), elsewhere);
    join(join(transmit(&cx), receive), synchronous(&cx)).await;
}

async fn transmit(cx: &Cx<Regs>) {
    loop {
        // Wait for a byte, then for the next tick of the bit clock.
        while cx.regs(|regs| regs.tx_buffer.is_none() || regs.synchronous().is_some()) {
            cx.written().await;
        }
        let released = clear_to_send(cx).await;
        cx.until(cx.regs(|regs| regs.bit_tick_after(released.unwrap_or(regs.tx_written_at)))).await;

        // Send frames back to back for as long as bytes keep coming and may
        // be sent.
        while cx.regs(|regs| regs.tx_buffer.is_some() && !regs.held_back()) {
            let now = cx.now();
            let (data, setup, bit) =
                cx.regs(|regs| (regs.tx_data_take(now), regs.setup, regs.bit_cycles()));
            match setup {
                Setup::Asynchronous(format) => frame_send(cx, format, data, bit).await,
                Setup::Spi(spi) => byte_transfer(cx, spi, data as u8, bit / 2).await,
                Setup::Synchronous { .. } => unreachable!("`synchronous` sends these"),
            }
        }
        let now = cx.now();
        cx.regs(|regs| regs.end_of_frames(now));
        if let (Setup::Spi(Spi { cpha: true, .. }), bit) =
            cx.regs(|regs| (regs.setup, regs.bit_cycles()))
        {
            cx.clocks(bit / 2).await;
        }
        cx.access(Regs::txd_idle);
    }
}

async fn frame_send(cx: &Cx<Regs>, format: Format, data: u16, bit: u64) {
    let txd = cx.regs(|regs| regs.wires.txd);
    let mut bits = format.frame(data).peekable();
    while let Some(high) = bits.next() {
        cx.drive(txd, drive_of(high));
        if bits.peek().is_some() {
            cx.clocks(bit).await;
        } else {
            cx.clocks(bit / 2).await;
            cx.access(Regs::cts_sample);
            cx.clocks(bit - bit / 2).await;
        }
    }
}

/// Send and receive a byte in master SPI mode, with half a period of XCK of
/// `half` cycles.
async fn byte_transfer(cx: &Cx<Regs>, spi: Spi, data: u8, half: u64) {
    let wires = cx.regs(|regs| regs.wires);
    cx.access(Regs::transfer_start);
    let order = |index: u8| if spi.lsb_first { index } else { 7 - index };
    let mut received = 0;
    for bit in (0..8).map(order) {
        let out = drive_of(data >> bit & 1 != 0);
        if !spi.cpha {
            cx.drive(wires.txd, out);
        }
        for leading in [true, false] {
            cx.clocks(half).await;
            if leading != spi.cpha {
                received |= u8::from(cx.access(Regs::miso_sample)) << bit;
            } else if leading {
                cx.drive(wires.txd, out);
            }
            cx.drive(wires.xck, drive_of(leading != spi.cpol));
            if leading != spi.cpha && bit == order(7) {
                let now = cx.now();
                cx.regs(|regs| regs.transfer_received(received, now));
            }
        }
    }
}

/// A bit as a drive.
fn drive_of(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Wait while CTS holds the transmitter back: the cycle it was released at,
/// or `None` if it was not held back.
async fn clear_to_send(cx: &Cx<Regs>) -> Option<u64> {
    let cts = cx.regs(|regs| regs.wires.flow)?.cts;
    let net = cx.nets(|nets, _| nets.input_net(cts));
    let mut released = None;
    while cx.regs(|regs| regs.held_back()) {
        first([cx.written(), cx.changed(net)]).await;
        cx.access(Regs::cts_sample);
        released = Some(cx.now());
    }
    released
}

/// Run the synchronous mode, edge by edge of XCK.
async fn synchronous(cx: &Cx<Regs>) {
    let wires = cx.regs(|regs| regs.wires);
    let xck = cx.nets(|nets, _| nets.input_net(wires.xck_in));
    let mut was_master = None;
    loop {
        if !cx.regs(|regs| regs.synchronous().is_some() && regs.slept.is_none()) {
            if was_master.take() == Some(true) {
                cx.drive(wires.xck, cx.regs(|regs| regs.xck_idle()));
            }
            cx.written().await;
            continue;
        }
        let is_master = cx.level(wires.xck_output) == Level::High;
        if was_master != Some(is_master) {
            if was_master.is_some() && cx.regs(|regs| regs.sending() || regs.receiving) {
                cx.fault(PeripheralFault::Undefined {
                    what: "changing XCKn's direction during a frame of the USART (DDR_XCKn)",
                });
            }
            was_master = Some(is_master);
            cx.access(Regs::slave_start);
        }
        // The next edge, as the cycle it takes effect at, its time and level.
        let now = cx.now();
        let next = cx.nets(|nets, clock| {
            cx.regs(|regs| {
                if is_master {
                    let (cycle, level) = regs.xck_next(now)?;
                    Some((cycle, clock.time_of_edge(cycle), level))
                } else {
                    let edge = regs.xck_seen_next(nets, clock.time_of_edge(now))?;
                    let cycle = clock.edge_at_or_after(edge.0) + SYNCHRONISER_CYCLES;
                    Some((cycle, edge.0, edge.1))
                }
            })
        });
        let Some((cycle, time, level)) = next else {
            first([cx.changed(xck), cx.changed(wires.xck_output), cx.written()]).await;
            continue;
        };
        if now < cycle {
            let waits = [cx.until(cycle), cx.changed(wires.xck_output), cx.written()];
            if first(waits).await.0 != 0 || !is_master {
                continue;
            }
        }
        cx.access(|regs, bus| {
            if is_master {
                bus.drive(wires.xck, drive_of(level == Level::High));
            } else {
                regs.xck_check(time, level, bus);
            }
            regs.xck_edge(time, level, bus);
        });
    }
}

/// Receive frames on `rxd`, while that is the pin.
async fn receive(cx: &Cx<Regs>, rxd: InputId) {
    let net = cx.nets(|nets, _| nets.input_net(rxd));
    loop {
        // Wait for a falling edge while enabled.
        cx.changed(net).await;
        let low = cx.nets(|nets, _| nets.reading(rxd)) == Level::Low;
        // The transmitter receives in master SPI mode, with each byte it sends,
        // and `synchronous` in that mode.
        if low {
            cx.access(|regs, bus| regs.start_detect(rxd, bus));
        }
        let format = cx.regs(|regs| match regs.setup {
            Setup::Asynchronous(format) if regs.rx_enabled() && regs.wires.rxd == rxd => {
                Some(format)
            }
            _ => None,
        });
        let Some(format) = format.filter(|_| low) else { continue };
        let now = cx.now();
        let first_sample =
            cx.nets(|nets, clock| cx.regs(|regs| regs.first_sample(nets, clock, now)));
        cx.regs(|regs| regs.receiving = true);

        // A floating line reads as low, but on hardware it would be noise.
        // A line nobody knows the level of reads as low too.
        let report_floating = |bits| {
            let unclear = cx
                .nets(|nets, clock| cx.regs(|regs| regs.unclear(first_sample, bits, nets, clock)));
            if let Some((time, level)) = unclear {
                cx.report(
                    Finding::unclear_input(level, net, time, "a USART receiver")
                        .expect("not a plain bit"),
                );
            }
        };

        // A start bit that votes high was noise.
        if !bit_received(cx, first_sample, 0).await {
            continue;
        }
        report_floating(0..1);
        if cx.nets(|nets, clock| cx.regs(|regs| regs.vote(first_sample, 0, nets, clock))) {
            cx.regs(|regs| regs.receiving = false);
            continue;
        }
        cx.regs(Regs::start_bit);

        let stop_bit = format.stop_bit();
        if !bit_received(cx, first_sample, stop_bit).await {
            continue;
        }
        report_floating(1..stop_bit + 1);
        let now = cx.now();
        let frame =
            cx.nets(|nets, clock| cx.regs(|regs| regs.frame(format, first_sample, nets, clock)));
        cx.access(|regs, bus| {
            let rts = regs.rts();
            regs.frame_received(format, frame, now);
            regs.rts_drive(rts, bus);
        });
    }
}

/// Wait until a bit has been fully sampled. Returns whether the receiver has
/// stayed on.
async fn bit_received(cx: &Cx<Regs>, first_sample: u64, bit: u64) -> bool {
    let decided = cx.regs(|regs| regs.bit_decided_at(first_sample, bit));
    while cx.regs(|regs| regs.receiving) && cx.now() < decided {
        first([cx.until(decided), cx.written()]).await;
    }
    cx.regs(|regs| regs.receiving)
}

/// The cycles that the synchroniser and the edge detector of XCK take: "a two
/// CPU clock period delay", DS40002061B section 20.3.3.
const SYNCHRONISER_CYCLES: u64 = 2;

/// What a synchronous slave reports itself as, in findings.
const SLAVE: &str = "the USART as a synchronous slave";

/// The shift registers in synchronous mode.
#[derive(Clone, Copy, Debug, Default)]
struct Shifters {
    /// The bits of the frame that are still to be sent, the next one lowest,
    /// and how many they are.
    tx: (u16, u8),
    /// The bits of the frame that is coming in, the start bit lowest, and how
    /// many they are.
    rx: (u16, u8),
    /// Whether RXD was high at the last sample, or as the receiver was turned
    /// on.
    rx_high: bool,
}

/// The start frame detector, and the clock that it keeps running.
#[derive(Clone, Copy, Debug)]
struct Detector {
    vector: u32,
    /// RXSIE, RXS and SFDE of UCSRnD.
    control: u8,
    /// Whether the chip is in a sleep mode that stops clkI/O.
    asleep: bool,
    /// Whether PRR stops the USART's clock.
    reduced: bool,
    /// Whether the USART's clock runs.
    running: bool,
}

impl Detector {
    fn new(vector: u32) -> Detector {
        Detector { vector, control: 0, asleep: false, reduced: false, running: true }
    }

    fn is_enabled(&self) -> bool {
        self.control & SFDE != 0
    }
}

/// The registers and flags.
#[derive(Clone)]
pub struct Regs {
    wires: Wires,
    /// The pins that U0MAP in REMAP moves it from and to, on a chip that has
    /// it.
    sets: Option<[Wires; 2]>,
    ucsr0b: u8,
    ucsr0c: u8,
    /// The mode and format as of when the receiver or the transmitter was last
    /// on.
    setup: Setup,
    double_speed: bool,
    ubrr: u16,
    /// UCSRnD, with flow control.
    flow_control: u8,
    /// On a USART with start frame detection.
    detector: Option<Detector>,
    /// Whether CTS was high when it was last looked at.
    cts_high: bool,
    /// The transmit buffer is empty.
    udre: bool,
    txc: bool,
    /// The data waiting to be sent, and the cycle it was written.
    tx_buffer: Option<u16>,
    tx_written_at: u64,
    /// The transmitter is in the middle of a frame.
    tx_busy: bool,
    rx_fifo: VecDeque<Received>,
    /// The frame that waits in the shift register while the FIFO is full.
    rx_shifted: Option<Received>,
    /// The receiver is in the middle of a frame.
    receiving: bool,
    /// The transmitter has TXD. It keeps the pin after TXENn is cleared, until
    /// all frames are out.
    has_txd: bool,
    /// MPCMn.
    addresses_only: bool,
    shifters: Shifters,
    /// The time up to which a synchronous slave has taken XCK's edges.
    xck_seen: Time,
    /// The time of the last edge of XCK that a synchronous slave took.
    xck_last: Option<Time>,
    /// When the chip went into a sleep mode that stops clkI/O, while it is in
    /// one with the USART a synchronous slave.
    slept: Option<Time>,
    overrun: bool,
    /// The cycle at which each interrupt condition last became true.
    raised_at: [u64; 4],
    /// The cycle at which the baud-rate generator was last restarted.
    baud_origin: u64,
    layout: Layout,
    vectors: Vectors,
}

impl Regs {
    fn new(wires: Wires, layout: Layout, vectors: Vectors) -> Self {
        Regs {
            wires,
            sets: None,
            ucsr0b: 0,
            ucsr0c: FRAME_8N1,
            setup: Setup::Asynchronous(Format { data: 8, parity: None, stop: 1 }),
            double_speed: false,
            ubrr: 0,
            flow_control: 0,
            detector: None,
            cts_high: false,
            udre: true,
            txc: false,
            tx_buffer: None,
            tx_written_at: 0,
            tx_busy: false,
            rx_fifo: VecDeque::new(),
            rx_shifted: None,
            receiving: false,
            has_txd: false,
            addresses_only: false,
            shifters: Shifters::default(),
            xck_seen: Time::ZERO,
            xck_last: None,
            slept: None,
            overrun: false,
            raised_at: [0; 4],
            baud_origin: 0,
            layout,
            vectors,
        }
    }
}

impl Regs {
    pub fn tx_enabled(&self) -> bool {
        self.ucsr0b & TXEN != 0
    }

    pub fn rx_enabled(&self) -> bool {
        self.ucsr0b & RXEN != 0
    }

    /// Whether a frame is on its way out or waits to be.
    fn sending(&self) -> bool {
        self.tx_busy || self.tx_buffer.is_some()
    }

    // ---- register access ----

    fn read(&mut self, addr: u16) -> u8 {
        match self.layout.model(addr) {
            UCSR0A => {
                let front = self.rx_fifo.front();
                (if front.is_some() { RXC } else { 0 })
                    | (if self.txc { TXC } else { 0 })
                    | (if self.udre { UDRE } else { 0 })
                    | (if front.is_some_and(|frame| frame.frame_error) { FE } else { 0 })
                    | (if self.overrun { DOR } else { 0 })
                    | (if front.is_some_and(|frame| frame.parity_error) { UPE } else { 0 })
                    | (if self.double_speed { U2X } else { 0 })
                    | (if self.addresses_only { MPCM } else { 0 })
            }
            UCSR0B => {
                let ninth = self.rx_fifo.front().is_some_and(|frame| frame.data >> 8 != 0);
                self.ucsr0b | (if ninth { RXB8 } else { 0 })
            }
            UCSR0C => self.ucsr0c,
            UCSR0D => self.detector.map_or(self.flow_control, |detector| detector.control),
            UBRR0L => self.ubrr as u8,
            UBRR0H => (self.ubrr >> 8) as u8,
            UDR0 => {
                // Reading takes the oldest byte and clears the overrun flag.
                self.overrun = false;
                let oldest = self.rx_fifo.pop_front();
                self.rx_fifo.extend(self.rx_shifted.take());
                oldest.map_or(0, |frame| frame.data as u8)
            }
            _ => unreachable!("not a USART register: {addr:#x}"),
        }
    }

    fn write(&mut self, addr: u16, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        match self.layout.model(addr) {
            UCSR0A => {
                if value & MPCM != 0 && self.ucsr0c & UMSEL == MASTER_SPI {
                    return Err(PeripheralFault::Undefined {
                        what: "multi-processor mode in the USART's master SPI mode (MPCMn)",
                    });
                }
                if value & TXC != 0 {
                    self.txc = false;
                }
                self.double_speed = value & U2X != 0;
                self.addresses_only = value & MPCM != 0;
            }
            UCSR0B => {
                if value & RXEN == 0 {
                    self.receiving = false;
                    self.shifters.rx = (0, 0);
                    self.rx_fifo.clear();
                    self.rx_shifted = None;
                    self.overrun = false;
                }
                self.format_set(value & !RXB8, self.ucsr0c)?;
            }
            UCSR0C => self.format_set(self.ucsr0b, value)?,
            UCSR0D if self.detector.is_some() => {
                if value & SFDE != 0 && self.ucsr0c & UMSEL == MASTER_SPI {
                    return Err(DETECTION_MODE);
                }
                self.detector = self.detector.map(|detector| Detector {
                    // "The flag can only be cleared by writing a logical one".
                    control: value & (RXSIE | SFDE) | detector.control & !value & RXS,
                    ..detector
                });
            }
            // "Do not set these bits": Atmel-7766J section 18.11.5.
            UCSR0D if value & !(CTSEN | RTSEN) != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "setting a reserved bit of the USART's UCSRnD",
                });
            }
            UCSR0D if value != 0 && self.ucsr0c & UMSEL != ASYNCHRONOUS => {
                return Err(FLOW_CONTROL_MODE);
            }
            UCSR0D => self.flow_control = value,
            UBRR0H => self.ubrr = (self.ubrr & 0x00FF) | (u16::from(value & 0x0F) << 8),
            UBRR0L => {
                self.ubrr = (self.ubrr & 0x0F00) | u16::from(value);
                self.baud_origin = cycle;
            }
            UDR0 => {
                if !self.tx_enabled() {
                    return Err(PeripheralFault::Unmodelled {
                        what: "writing UDR0 while the transmitter is disabled",
                    });
                }
                // A write while the buffer is full is ignored.
                if self.udre {
                    self.udre = false;
                    let ninth = u16::from(self.ucsr0b & TXB8) << 8;
                    self.tx_buffer = Some(ninth | u16::from(value));
                    self.tx_written_at = cycle;
                }
            }
            _ => unreachable!("not a USART register: {addr:#x}"),
        }
        Ok(())
    }

    /// Set UCSRnB and UCSRnC.
    ///
    /// DS40002061B section 20.4: the format is that of the frames that the
    /// receiver and transmitter use, so it does nothing while both are off.
    /// LUFA's drivers write 0 before the format.
    fn format_set(&mut self, ucsrb: u8, ucsrc: u8) -> Result<(), PeripheralFault> {
        let mode = ucsrc & UMSEL;
        if self.flow_control != 0 && mode != ASYNCHRONOUS {
            return Err(FLOW_CONTROL_MODE);
        }
        if mode == MASTER_SPI && self.detector.is_some_and(|detector| detector.is_enabled()) {
            return Err(DETECTION_MODE);
        }
        let busy = self.sending() || self.receiving;
        if busy || ucsrb & (TXEN | RXEN) != 0 {
            let setup = Setup::of(ucsrb, ucsrc)?;
            if busy && setup != self.setup {
                return Err(FORMAT_CHANGED);
            }
            self.setup = setup;
        } else if mode != ASYNCHRONOUS {
            // The mode takes XCKn while both are off: table 14-10.
            Setup::of(0, mode)?;
        }
        (self.ucsr0b, self.ucsr0c) = (ucsrb, ucsrc);
        Ok(())
    }

    // ---- flags and interrupts ----

    /// Move the waiting data into the shifter, which empties the buffer.
    fn tx_data_take(&mut self, cycle: u64) -> u16 {
        self.udre = true;
        self.raised_at[EMPTY] = cycle;
        self.tx_busy = true;
        self.tx_buffer.take().expect("no data waiting")
    }

    /// The transmitter has sent its last frame for now. TXC0 is raised if
    /// no byte is held back.
    fn end_of_frames(&mut self, cycle: u64) {
        self.tx_busy = false;
        if self.tx_buffer.is_none() {
            self.txc = true;
            self.raised_at[DONE] = cycle;
        }
    }

    /// What the USART has on XCKn while nothing is on its way.
    fn xck_idle(&self) -> Drive {
        match self.ucsr0c & UMSEL {
            MASTER_SPI | SYNCHRONOUS => drive_of(self.ucsr0c & UCPOL != 0),
            _ => Drive::HighZ,
        }
    }

    /// The transmitter has nothing more to send: TXD goes high, or back to the
    /// port if the transmitter is disabled.
    fn txd_idle(&mut self, cx: &mut BusCx) {
        self.txd_release(cx);
        if self.has_txd {
            cx.drive(self.wires.txd, Drive::High);
        }
    }

    // ---- synchronous mode ----

    /// The frame format and UCPOLn, while the USART is on in synchronous mode.
    fn synchronous(&self) -> Option<(Format, bool)> {
        match self.setup {
            Setup::Synchronous { format, cpol } if self.has_txd || self.rx_enabled() => {
                Some((format, cpol))
            }
            _ => None,
        }
    }

    /// The next edge of XCK after `cycle` as a master makes it: its cycle, and
    /// XCK's level after it. TXD changes at every second tick of the baud-rate
    /// generator.
    fn xck_next(&self, cycle: u64) -> Option<(u64, Level)> {
        let (_, cpol) = self.synchronous()?;
        let period = self.sample_cycles();
        let tick = cycle.saturating_sub(self.baud_origin) / period + 1;
        let changes = tick.is_multiple_of(2);
        let level = if changes != cpol { Level::High } else { Level::Low };
        Some((self.baud_origin + tick * period, level))
    }

    /// The first edge of XCK up to `now` that a slave has not taken.
    fn xck_seen_next(&self, nets: &Nets, now: Time) -> Option<(Time, Level)> {
        let unseen = (Bound::Excluded(self.xck_seen), Bound::Included(now));
        let change = nets.reading_changes_in(self.wires.xck_in, unseen).next()?;
        Some((change.time, change.to))
    }

    /// The USART becomes a synchronous slave, or a master, which has no use for
    /// this. An XCK that floats is a finding.
    fn slave_start(&mut self, cx: &mut BusCx) {
        self.xck_seen = cx.time();
        self.xck_last = None;
        self.shifters = Shifters::default();
        self.shifters.rx_high = cx.nets.reading(self.wires.rxd) == Level::High;
        if cx.nets.level(self.wires.xck_output) != Level::High {
            let level = cx.nets.reading(self.wires.xck_in);
            self.xck_unclear(cx.time(), level, cx);
        }
    }

    fn xck_unclear(&self, time: Time, level: Level, cx: &mut BusCx) {
        let net = cx.nets.input_net(self.wires.xck_in);
        if let Some(finding) = Finding::unclear_input(level, net, time, SLAVE) {
            cx.report(finding);
        }
    }

    /// A slave takes an edge of XCK, which comes too soon after the one before
    /// if XCK is faster than fosc/4 (DS40002061B section 20.3.3).
    fn xck_check(&mut self, time: Time, level: Level, cx: &mut BusCx) {
        self.xck_seen = time;
        self.xck_unclear(time, level, cx);
        let cycle = cx.clock.time_of_edge(cx.cycle + 1) - cx.clock.time_of_edge(cx.cycle);
        if self.xck_last.replace(time).is_some_and(|last| time - last < cycle * 2) {
            let net = cx.nets.input_net(self.wires.xck_in);
            cx.report(Finding::clock_frequency(net, time, SLAVE));
        }
    }

    /// Whether the USART is on as a synchronous slave.
    fn is_slave(&self, cx: &BusCx) -> bool {
        self.synchronous().is_some() && cx.nets.level(self.wires.xck_output) != Level::High
    }

    /// An edge of XCK at `time` to `level`.
    fn xck_edge(&mut self, time: Time, level: Level, cx: &mut BusCx) {
        let Some((format, cpol)) = self.synchronous() else { return };
        // Table 20-12.
        if (level == Level::High) != cpol {
            self.txd_change(format, cx);
        } else if self.rx_enabled() {
            self.rxd_sample(format, time, cx);
        }
    }

    /// Put the next bit on TXD.
    fn txd_change(&mut self, format: Format, cx: &mut BusCx) {
        if self.shifters.tx.1 == 0 {
            if self.tx_buffer.is_some() && self.tx_written_at < cx.cycle {
                let data = self.tx_data_take(cx.cycle);
                self.shifters.tx = format
                    .frame(data)
                    .fold((0, 0), |(bits, n), bit| (bits | u16::from(bit) << n, n + 1));
            } else {
                if self.tx_busy {
                    self.end_of_frames(cx.cycle);
                    self.txd_idle(cx);
                }
                return;
            }
        }
        let (bits, n) = &mut self.shifters.tx;
        cx.drive(self.wires.txd, drive_of(*bits & 1 != 0));
        (*bits, *n) = (*bits >> 1, *n - 1);
    }

    /// Take a bit from RXD.
    fn rxd_sample(&mut self, format: Format, time: Time, cx: &mut BusCx) {
        let level = cx.nets.reading_at(self.wires.rxd, time);
        let net = cx.nets.input_net(self.wires.rxd);
        if let Some(finding) =
            Finding::unclear_input(level, net, time, "a USART in synchronous mode")
        {
            cx.report(finding);
        }
        let high = level == Level::High;
        let was_high = std::mem::replace(&mut self.shifters.rx_high, high);
        if self.shifters.rx.1 == 0 {
            if high || !was_high {
                return;
            }
            self.receiving = true;
            self.start_bit();
        }
        let (bits, n) = &mut self.shifters.rx;
        *bits |= u16::from(high) << *n;
        *n += 1;
        if u64::from(*n) > format.stop_bit() {
            let bits = std::mem::take(&mut self.shifters.rx).0;
            self.frame_received(format, format.received(|n| bits >> n & 1 != 0), cx.cycle);
        }
    }

    // ---- master SPI mode ----

    /// The transmitter starts a byte in master SPI mode. The receiver takes
    /// part if it is on.
    fn transfer_start(&mut self, cx: &mut BusCx) {
        // DS40002061B section 21.3: the pin's direction "must therefore be set
        // to one (i.e. as output)".
        if cx.nets.level(self.wires.xck_output) != Level::High {
            cx.fault(PeripheralFault::Undefined {
                what: "a byte in the USART's master SPI mode with XCKn as an input (DDR_XCKn)",
            });
        }
        self.receiving = self.rx_enabled();
        if self.receiving {
            // Section 21.6: "the character last received will be lost". DORn is
            // "not in use" (section 21.6.1).
            self.rx_shifted = None;
        }
    }

    /// Whether RXD is high, at a sampling edge of XCKn.
    fn miso_sample(&mut self, cx: &mut BusCx) -> bool {
        if !self.receiving {
            return false;
        }
        let (rxd, time) = (self.wires.rxd, cx.time());
        let level = cx.nets.reading(rxd);
        let net = cx.nets.input_net(rxd);
        if let Some(finding) =
            Finding::unclear_input(level, net, time, "a USART in master SPI mode")
        {
            cx.report(finding);
        }
        level == Level::High
    }

    /// The last bit of a byte has come in.
    fn transfer_received(&mut self, data: u8, cycle: u64) {
        if std::mem::take(&mut self.receiving) {
            let data = data.into();
            self.receive(Received { data, frame_error: false, parity_error: false }, cycle);
        }
    }

    /// Let go of TXD if the transmitter is disabled and has nothing more to
    /// send.
    fn txd_release(&mut self, cx: &mut BusCx) {
        if self.has_txd && !self.tx_enabled() && !self.sending() {
            self.has_txd = false;
            cx.drive(self.wires.txd, Drive::HighZ);
        }
    }

    // ---- start frame detection ----

    /// Whether the start frame detector watches RXD.
    fn is_detecting(&self) -> bool {
        self.rx_enabled() && self.detector.is_some_and(|detector| detector.is_enabled())
    }

    /// RXD fell, on the pin of `rxd`. That is a start condition if no frame is
    /// coming in.
    fn start_detect(&mut self, rxd: InputId, cx: &mut BusCx) {
        if self.receiving || self.wires.rxd != rxd || !self.is_detecting() {
            return;
        }
        let is_rc = cx.shared::<Shared>().rc_clock;
        let bit = cx.clock.longest_cycle(cx.cycle, cx.cycle + 1) * self.bit_cycles();
        let Some(detector) = &mut self.detector else { return };
        // Table 18-15.
        let what = if detector.control & RXSIE == 0 && self.ucsr0b & RXCIE == 0 {
            "the USART's start frame detection with neither RXSIEn nor RXCIEn set (UCSRnD SFDEn)"
        } else if detector.asleep && !is_rc {
            "a USART's start frame detection in a sleep mode with another clock source than the \
             calibrated oscillator (UCSRnD SFDEn)"
        } else if detector.asleep && bit < SHORTEST_BIT_ASLEEP {
            "a frame of more than 115.2 kbps in a sleep mode with the USART's start frame \
             detection (UCSRnD SFDEn)"
        } else {
            if detector.control & RXS == 0 {
                self.raised_at[START] = cx.cycle;
            }
            detector.control |= RXS;
            return;
        };
        cx.fault(PeripheralFault::Undefined { what });
    }

    /// The chip goes to sleep in `mode`, or wakes. The detector keeps the clock
    /// running, though on hardware it only starts with a frame.
    fn detector_sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (is_detecting, busy) = (self.is_detecting(), self.sending() || self.receiving);
        let is_synchronous = self.synchronous().is_some();
        let Some(detector) = &mut self.detector else { return Ok(()) };
        detector.asleep = sleep::stops_io(mode);
        if detector.asleep && is_detecting {
            let what = if busy {
                "a sleep mode that stops clkI/O with the USART at work and its start frame \
                 detection on (UCSRnD SFDEn)"
            } else if is_synchronous {
                "a USART's start frame detection in synchronous mode in a sleep mode that stops \
                 clkI/O (UCSRnD SFDEn)"
            } else {
                self.gate(cx);
                return Ok(());
            };
            return Err(PeripheralFault::Unmodelled { what });
        }
        self.gate(cx);
        Ok(())
    }

    /// Stop or start the clock of a USART with a start frame detector: PRR
    /// stops it, and so does a sleep mode that stops clkI/O if it does not
    /// detect.
    fn gate(&mut self, cx: &mut BusCx) {
        let is_detecting = self.is_detecting();
        let Some(detector) = &mut self.detector else { return };
        let runs = !detector.reduced && (!detector.asleep || is_detecting);
        if std::mem::replace(&mut detector.running, runs) != runs {
            cx.gate(cx.domain(), runs);
        }
    }

    // ---- flow control ----

    /// Whether CTS keeps the transmitter from starting a frame.
    fn held_back(&self) -> bool {
        self.flow_control & CTSEN != 0 && self.cts_high
    }

    /// Look at CTS, if it controls the transmitter.
    fn cts_sample(&mut self, cx: &mut BusCx) {
        let Some(FlowWires { cts, .. }) = self.wires.flow else { return };
        if self.flow_control & CTSEN == 0 {
            return;
        }
        let level = cx.nets.reading(cts);
        let (net, time) = (cx.nets.input_net(cts), cx.clock.time_of_edge(cx.cycle));
        if let Some(finding) = Finding::unclear_input(level, net, time, "a USART's CTS") {
            cx.report(finding);
        }
        self.cts_high = level == Level::High;
    }

    /// What the USART does with RTS.
    fn rts(&self) -> Drive {
        match (self.flow_control & RTSEN != 0, self.rx_fifo.len()) {
            (false, _) => Drive::HighZ,
            (true, 2) => Drive::High,
            (true, _) => Drive::Low,
        }
    }

    /// Drive RTS, if that is not as `before`.
    fn rts_drive(&self, before: Drive, cx: &mut BusCx) {
        let rts = self.rts();
        if let Some(flow) = self.wires.flow.filter(|_| rts != before) {
            cx.drive(flow.rts, rts);
        }
    }

    /// A start bit has been received, which a byte that still waits in the
    /// shift register is lost to.
    fn start_bit(&mut self) {
        self.overrun |= self.rx_shifted.take().is_some();
    }

    /// A frame has come in, up to its first stop bit.
    ///
    /// DS40002061B section 20.9: with MPCMn set only address frames get into
    /// the receive buffer. The ninth data bit is high in those, or the first
    /// stop bit if there are fewer data bits.
    fn frame_received(&mut self, format: Format, frame: Received, cycle: u64) {
        self.receiving = false;
        let is_address = if format.data == 9 { frame.data >> 8 != 0 } else { !frame.frame_error };
        if is_address || !self.addresses_only {
            self.receive(frame, cycle);
        }
    }

    /// Deliver a received frame.
    fn receive(&mut self, frame: Received, cycle: u64) {
        if self.rx_fifo.len() == 2 {
            self.rx_shifted = Some(frame);
            return;
        }
        if self.rx_fifo.is_empty() {
            self.raised_at[RX] = cycle;
        }
        self.rx_fifo.push_back(frame);
    }

    fn requests(&self) -> [(bool, u32); 4] {
        let start = self.detector.map_or((false, 0), |detector| {
            (detector.control & (RXS | RXSIE) == RXS | RXSIE, detector.vector)
        });
        [
            (!self.rx_fifo.is_empty() && self.ucsr0b & RXCIE != 0, self.vectors.rx),
            (self.udre && self.ucsr0b & UDRIE != 0, self.vectors.udre),
            (self.txc && self.ucsr0b & TXCIE != 0, self.vectors.tx),
            start,
        ]
    }

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let mut vectors = 0;
        for (index, (active, vector)) in self.requests().into_iter().enumerate() {
            if active && self.raised_at[index] < cycle {
                vectors |= 1 << vector;
            }
        }
        vectors
    }

    /// The CPU has entered the handler for `vector`. Returns whether that
    /// cleared a flag.
    pub fn acknowledge(&mut self, vector: u32) -> bool {
        // Only the transmit-complete flag is cleared by its handler. The
        // other two stay until their cause is dealt with.
        vector == self.vectors.tx && std::mem::take(&mut self.txc)
    }

    // ---- baud-rate generator ----

    /// Cycles between two receiver samples.
    fn sample_cycles(&self) -> u64 {
        u64::from(self.ubrr) + 1
    }

    fn samples_per_bit(&self) -> u64 {
        match self.setup {
            Setup::Spi(_) | Setup::Synchronous { .. } => 2,
            Setup::Asynchronous(_) if self.double_speed => 8,
            Setup::Asynchronous(_) => 16,
        }
    }

    /// Cycles per bit.
    pub fn bit_cycles(&self) -> u64 {
        self.sample_cycles() * self.samples_per_bit()
    }

    /// The first tick of the transmitter's bit clock after `cycle`.
    pub fn bit_tick_after(&self, cycle: u64) -> u64 {
        let bit = self.bit_cycles();
        self.baud_origin + (cycle.saturating_sub(self.baud_origin) / bit + 1) * bit
    }

    // ---- receiver sampling ----

    /// The first receiver sample at or after the last change of what RXD
    /// reads: "sample 1" of a possible start bit.
    fn first_sample(&self, nets: &Nets, clock: &Clock, now: u64) -> u64 {
        let (changed, _) = nets.reading_stretch_at(self.wires.rxd, clock.time_of_edge(now));
        let cycle = clock.edge_at_or_after(changed).max(self.baud_origin);
        let period = self.sample_cycles();
        self.baud_origin + (cycle - self.baud_origin).div_ceil(period) * period
    }

    /// The cycles of the three voting samples of a bit. Bit 0 is the start
    /// bit. See [`Format::stop_bit`] for the first stop bit.
    fn voting_samples(&self, first_sample: u64, bit: u64) -> [u64; 3] {
        let middle = self.samples_per_bit() / 2; // sample 8 of 16, or 4 of 8, counting from 1
        let start = first_sample + bit * self.bit_cycles();
        [middle - 1, middle, middle + 1].map(|sample| start + sample * self.sample_cycles())
    }

    /// The cycle at which a bit has been fully sampled.
    pub fn bit_decided_at(&self, first_sample: u64, bit: u64) -> u64 {
        self.voting_samples(first_sample, bit)[2]
    }

    /// The majority of a bit's three voting samples. Only a clean high
    /// counts as high.
    fn vote(&self, first_sample: u64, bit: u64, nets: &Nets, clock: &Clock) -> bool {
        let samples = self.voting_samples(first_sample, bit);
        let highs = samples.iter().filter(|&&cycle| {
            nets.reading_at(self.wires.rxd, clock.time_of_edge(cycle)) == Level::High
        });
        highs.count() >= 2
    }

    /// The first voting sample of the given bits that found the line
    /// floating, if any.
    fn unclear(
        &self,
        first_sample: u64,
        bits: std::ops::Range<u64>,
        nets: &Nets,
        clock: &Clock,
    ) -> Option<(Time, Level)> {
        bits.flat_map(|bit| self.voting_samples(first_sample, bit))
            .map(|cycle| clock.time_of_edge(cycle))
            .map(|time| (time, nets.reading_at(self.wires.rxd, time)))
            .find(|&(_, level)| level.bit().is_none())
    }

    /// Read a whole frame from what RXD read.
    fn frame(&self, format: Format, first_sample: u64, nets: &Nets, clock: &Clock) -> Received {
        format.received(|bit| self.vote(first_sample, bit, nets, clock))
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let rts = self.rts();
        let value = Regs::read(self, addr as u16);
        self.rts_drive(rts, cx);
        Ok(value.into())
    }

    /// Also makes the transmitter, the receiver and the flow control take or
    /// release their pins when their enable bits change.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let rx_enabled = self.rx_enabled();
        let (rts, flow_control, xck) = (self.rts(), self.flow_control, self.xck_idle());
        let is_detecting = self.is_detecting();
        Regs::write(self, addr as u16, value as u8, cx.cycle)?;
        if self.is_detecting() != is_detecting {
            // Doc8495H table 10-4: RXENn and SFDEn are in DIEOE and DIEOV.
            didr::receiver_enabled(self.wires.rxd, !is_detecting, cx)?;
        }
        if self.tx_enabled() && !self.has_txd {
            // An idle line is high.
            self.has_txd = true;
            cx.drive(self.wires.txd, Drive::High);
        }
        self.txd_release(cx);
        if self.rx_enabled() != rx_enabled {
            self.shifters.rx_high = cx.nets.reading(self.wires.rxd) == Level::High;
            let rxen = if self.rx_enabled() { Drive::High } else { Drive::HighZ };
            cx.drive(self.wires.rxen, rxen);
        }
        if self.xck_idle() != xck {
            cx.drive(self.wires.xck, self.xck_idle());
        }
        self.rts_drive(rts, cx);
        let ctsen = self.flow_control & CTSEN != 0;
        let changed = (self.flow_control ^ flow_control) & CTSEN != 0;
        if let Some(flow) = self.wires.flow.filter(|_| changed) {
            cx.drive(flow.ctsen, if ctsen { Drive::High } else { Drive::HighZ });
        }
        if self.layout.model(addr as u16) == UDR0 || changed {
            self.cts_sample(cx);
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        Regs::acknowledge(self, vector)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let woken = self.slept.take();
        if woken.is_some() {
            let now = cx.time();
            if let Some((time, _)) = self.xck_seen_next(cx.nets, now) {
                cx.report(Finding::clock_stopped(time, SLAVE));
            }
            (self.xck_seen, self.xck_last) = (now, None);
        }
        if sleep::stops_io(mode) && self.is_slave(cx) {
            self.slept = Some(cx.time());
        }
        self.detector_sleep(mode, cx)?;
        Ok(woken.is_some())
    }

    /// See `power.rs` and `remap.rs`.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some((sets, other)) = self.sets.zip(remap::moved(signal)) {
            if self.has_txd || self.rx_enabled() {
                return Err(PeripheralFault::Undefined {
                    what: "moving the pins of an enabled USART (REMAP U0MAP)",
                });
            }
            self.wires = sets[usize::from(other)];
        }
        if signal == power::STOP && self.is_slave(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "stopping the clock of the USART as a synchronous slave (PRR PRUSART)",
            });
        }
        if signal == power::STOP && (self.has_txd || self.rx_enabled()) {
            cx.report(Finding::clock_stopped(cx.time(), "an enabled USART"));
        }
        if let Some(detector) =
            self.detector.as_mut().filter(|_| [power::STOP, power::START].contains(&signal))
        {
            detector.reduced = signal == power::STOP;
            self.gate(cx);
        }
        Ok(())
    }
}
