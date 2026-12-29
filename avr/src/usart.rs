//! USART0 of the ATmega328P, in asynchronous mode and as an SPI master.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and what happens over time is the function `behaviour`, a
//! transmitter and a receiver side by side.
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
//! Not modelled, and a fault when selected: the synchronous mode, and flow
//! control in master SPI mode.

use std::collections::VecDeque;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time, first, join};
use microsim_core::{Finding, PeripheralFault};

use crate::layout::{Layout, ModelledRegister};
use crate::power;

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

/// The register of a USART with flow control, besides [`REGISTERS`].
pub const FLOW_CONTROL: ModelledRegister =
    ModelledRegister { name: "UCSR{n}D", bytes: &[UCSR0D], reset: Some(0) };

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

// UCSRnD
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

/// The bits of a frame besides its start bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Format {
    /// How many data bits there are, 5 to 9.
    data: u8,
    parity: Option<Parity>,
    /// How many stop bits the transmitter sends. The receiver looks at the
    /// first only.
    stop: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Parity {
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
        if ucsrc & UCPOL != 0 {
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
    fn stop_bit(self) -> u64 {
        1 + u64::from(self.data) + u64::from(self.parity.is_some())
    }

    /// The bits of a frame in the order they are sent.
    fn frame(self, data: u16) -> impl Iterator<Item = bool> {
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
            _ => Err(PeripheralFault::Unmodelled {
                what: "the USART's synchronous mode (UMSELn1:0)",
            }),
        }
    }
}

/// A frame in the receive buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Received {
    data: u16,
    frame_error: bool,
    parity_error: bool,
}

/// Index into `Regs::raised_at`.
const RX: usize = 0;
const EMPTY: usize = 1;
const DONE: usize = 2;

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

/// Create a USART, with the registers and vectors where a device has them.
pub fn placed(wires: Wires, layout: Layout, vectors: Vectors) -> Usart0 {
    Async::new(Regs::new(wires, layout, vectors), behaviour)
}

/// Everything USART0 does over time.
async fn behaviour(cx: Cx<Regs>) {
    join(transmit(&cx), receive(&cx)).await;
}

async fn transmit(cx: &Cx<Regs>) {
    loop {
        // Wait for a byte, then for the next tick of the bit clock.
        while cx.regs(|regs| regs.tx_buffer.is_none()) {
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

async fn receive(cx: &Cx<Regs>) {
    let rxd = cx.regs(|regs| regs.wires.rxd);
    let net = cx.nets(|nets, _| nets.input_net(rxd));
    loop {
        // Wait for a falling edge while enabled.
        cx.changed(net).await;
        let low = cx.nets(|nets, _| nets.reading(rxd)) == Level::Low;
        // The transmitter receives in master SPI mode, with each byte it sends.
        let format = cx.regs(|regs| match regs.setup {
            Setup::Asynchronous(format) if regs.rx_enabled() => Some(format),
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
            regs.receiving = false;
            // DS40002061B section 20.9: with MPCMn set only address frames get
            // into the receive buffer. The ninth data bit is high in those, or
            // the first stop bit if there are fewer data bits.
            let is_address =
                if format.data == 9 { frame.data >> 8 != 0 } else { !frame.frame_error };
            if is_address || !regs.addresses_only {
                regs.receive(frame, now);
            }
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

/// The registers and flags.
#[derive(Clone)]
pub struct Regs {
    wires: Wires,
    ucsr0b: u8,
    ucsr0c: u8,
    /// The mode and format as of when the receiver or the transmitter was last
    /// on.
    setup: Setup,
    double_speed: bool,
    ubrr: u16,
    /// UCSRnD.
    flow_control: u8,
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
    overrun: bool,
    /// The cycle at which each interrupt condition last became true.
    raised_at: [u64; 3],
    /// The cycle at which the baud-rate generator was last restarted.
    baud_origin: u64,
    layout: Layout,
    vectors: Vectors,
}

impl Regs {
    fn new(wires: Wires, layout: Layout, vectors: Vectors) -> Self {
        Regs {
            wires,
            ucsr0b: 0,
            ucsr0c: FRAME_8N1,
            setup: Setup::Asynchronous(Format { data: 8, parity: None, stop: 1 }),
            double_speed: false,
            ubrr: 0,
            flow_control: 0,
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
            overrun: false,
            raised_at: [0; 3],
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
            UCSR0D => self.flow_control,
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
                    self.rx_fifo.clear();
                    self.rx_shifted = None;
                    self.overrun = false;
                }
                self.format_set(value & !RXB8, self.ucsr0c)?;
            }
            UCSR0C => self.format_set(self.ucsr0b, value)?,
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
            MASTER_SPI => drive_of(self.ucsr0c & UCPOL != 0),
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

    fn requests(&self) -> [(bool, u32); 3] {
        [
            (!self.rx_fifo.is_empty() && self.ucsr0b & RXCIE != 0, self.vectors.rx),
            (self.udre && self.ucsr0b & UDRIE != 0, self.vectors.udre),
            (self.txc && self.ucsr0b & TXCIE != 0, self.vectors.tx),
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
            Setup::Spi(_) => 2,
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
        let vote = |bit| self.vote(first_sample, bit, nets, clock);
        let bits = u64::from(format.data);
        let data = (0..bits).fold(0, |data, bit| data | u16::from(vote(bit + 1)) << bit);
        let parity = format.parity(data);
        Received {
            data,
            frame_error: !vote(format.stop_bit()),
            parity_error: parity.is_some_and(|parity| vote(bits + 1) != parity),
        }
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
        Regs::write(self, addr as u16, value as u8, cx.cycle)?;
        if self.tx_enabled() && !self.has_txd {
            // An idle line is high.
            self.has_txd = true;
            cx.drive(self.wires.txd, Drive::High);
        }
        self.txd_release(cx);
        if self.rx_enabled() != rx_enabled {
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

    /// See `power.rs`.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == power::STOP && (self.has_txd || self.rx_enabled()) {
            cx.report(Finding::clock_stopped(cx.time(), "an enabled USART"));
        }
        Ok(())
    }
}
