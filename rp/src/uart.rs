//! A UART, an Arm PL011: RP2040 datasheet section 4.2, and RP2350 datasheet
//! section 12.1, which has the same. Sections and tables are the RP2040's.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Uart`], and what happens over time is a transmitter and
//! a receiver side by side. The transmit data is a net inside the chip,
//! which a pin with the UART as its function follows, and so is the
//! receive data, which IO_BANK0 drives from such a pin (see
//! [`crate::pad`] and [`crate::io_bank0`]).
//!
//! # What is modelled
//!
//! Characters of 8 bits without parity and with one stop bit, through the
//! FIFOs, and the transmit, receive, receive timeout, framing error and
//! overrun error interrupts, and the DREQs that pace the DMA (see
//! [`crate::dreq`]). Those carry how many characters the FIFOs have room
//! for or hold, which is what the single requests of section 4.2.5 ask for.
//!
//! A fault when selected: character mode, with the FIFOs disabled, other
//! word lengths, parity, two stop bits, breaks, sent or received,
//! hardware flow control, the modem status outputs and interrupts,
//! loopback and IrDA. A core's access to a FIFO while a busy DMA channel is
//! paced by its DREQ is a fault too, as "the user must not access a FIFO which
//! is currently being serviced by the DMA" (section 2.5.3.2). UARTRSR, UARTILPR
//! and the identification registers have no model. CTS, DSR, DCD and RI read as
//! 1 in UARTFR, as on an RP2040 B1 without a pin for CTS. That pin has no
//! model.
//!
//! # Timing model
//!
//! The UART is in the clock domain of `clk_peri` (see [`crate::clocks`]),
//! and counts its cycles. A bit lasts 16 periods of Baud16, which is
//! `clk_peri` divided by the baud rate divisor (section 4.2.3.2.1), and
//! ends at an edge of `clk_peri`: Baud16 is "a stream of one UARTCLK wide
//! pulses" (section 4.2.3.2.1). The divisor is the one that the last write
//! of UARTLCR_H latched. Baud16 runs freely from a cycle after that write. The
//! datasheet does not say so. On an RP2040 B1 six of eight characters start
//! when that gives, and the time that the two others were written at is not
//! known to the cycle.
//!
//! The system clock can change without a UART noticing. If `clk_peri`
//! changes or stops, what is left of a character on the line goes at the
//! new speed, or waits, and that is a finding. So is enabling a UART while
//! `clk_peri` is stopped, or giving it a character to send then: the
//! registers are on the system clock and hold it, and nothing is sent until
//! `clk_peri` runs. So is a start bit that comes then, as the receiver
//! misses it.
//!
//! Transmitter: a character written while nothing is being sent starts with a
//! period of Baud16, the first that is at least three cycles after the write.
//! On an RP2040 B1 with a divisor of 4, characters start 3 to 6 cycles after
//! the write, which the datasheet does not give. So does one that waits as the
//! UART is enabled, which is the model's choice. The characters behind it
//! follow without a gap.
//!
//! Receiver: a start bit is the receive data going low after it was high,
//! at the first edge of `clk_peri` at or after it does.
//! It is valid if the data is still low half a bit later, and the bits
//! that follow are sampled a bit apart from there, once each. The
//! character enters the FIFO at the sample of its stop bit. The timeout
//! is 32 bits from there, and a start bit ends it.
//!
//! An interrupt that is raised at an edge of `clk_peri` is requested from
//! its next.
//!
//! That the timeout begins at the stop bit's sample, and that a read of UARTDR
//! that leaves characters does not begin it again, is as on an RP2040 B1. So is
//! the transmit data's high level while the UART is disabled or in reset.
// TODO: measure on hardware: the phase of Baud16
// against the start bit's edge (the model: that begins a period), the two
// samples besides the middle one that the majority is taken of,
// whether a start bit needs the data to have been high after a framing
// error, and what the receive data is while no pin has the function (the
// model: nothing is received).

use std::collections::VecDeque;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{self, first, join};

use crate::bus::{Block, Bus, Modelled, Refused};
use crate::clocks::gates::To;
use crate::dreq::Dreq;
use crate::{Shared, clocks};

const UARTDR: u32 = 0x000;
const UARTFR: u32 = 0x018;
const UARTIBRD: u32 = 0x024;
const UARTFBRD: u32 = 0x028;
const UARTLCR_H: u32 = 0x02C;
const UARTCR: u32 = 0x030;
const UARTIFLS: u32 = 0x034;
const UARTIMSC: u32 = 0x038;
const UARTRIS: u32 = 0x03C;
const UARTMIS: u32 = 0x040;
const UARTICR: u32 = 0x044;
const UARTDMACR: u32 = 0x048;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "UARTDR", offset: UARTDR, reset: None },
    Modelled { name: "UARTFR", offset: UARTFR, reset: Some(TXFE | RXFE) },
    Modelled { name: "UARTIBRD", offset: UARTIBRD, reset: Some(0) },
    Modelled { name: "UARTFBRD", offset: UARTFBRD, reset: Some(0) },
    Modelled { name: "UARTLCR_H", offset: UARTLCR_H, reset: Some(0) },
    Modelled { name: "UARTCR", offset: UARTCR, reset: Some(CR_RESET) },
    Modelled { name: "UARTIFLS", offset: UARTIFLS, reset: Some(IFLS_RESET) },
    Modelled { name: "UARTIMSC", offset: UARTIMSC, reset: Some(0) },
    Modelled { name: "UARTRIS", offset: UARTRIS, reset: Some(0) },
    Modelled { name: "UARTMIS", offset: UARTMIS, reset: Some(0) },
    Modelled { name: "UARTICR", offset: UARTICR, reset: None },
    Modelled { name: "UARTDMACR", offset: UARTDMACR, reset: Some(0) },
];

/// The FIFOs' depth: "up to 32-bytes" each (section 4.2.1).
const DEPTH: usize = 32;

// UARTDR, and the receive FIFO (tables 443 and 447).
const DR_OE: u16 = 1 << 11;
const DR_FE: u16 = 1 << 8;

// UARTFR (table 449).
const TXFE: u32 = 1 << 7;
const RXFF: u32 = 1 << 6;
const TXFF: u32 = 1 << 5;
const RXFE: u32 = 1 << 4;
const BUSY: u32 = 1 << 3;
/// RI, DCD, DSR and CTS, each "the complement" of an input that is low.
const MODEM_LOW: u32 = 1 << 8 | 1 << 2 | 1 << 1 | 1 << 0;

/// The least cycles of `clk_peri` from a character's arrival in the empty
/// transmit FIFO to its start bit, for the "Synchronization registers and
/// handshaking logic" between the two clocks (section 4.2.2.10).
const TO_START: u64 = 3;

// UARTLCR_H (table 453).
const WLEN: u32 = 3 << 5;
const FEN: u32 = 1 << 4;
const STP2: u32 = 1 << 3;
const PEN: u32 = 1 << 1;
const BRK: u32 = 1 << 0;

// UARTCR (table 454).
const UARTEN: u32 = 1 << 0;
const TXE: u32 = 1 << 8;
const RXE: u32 = 1 << 9;
const CR_BITS: u32 = 0xFF87;
const CR_RESET: u32 = TXE | RXE;
/// What the rest of UARTCR is, for the fault.
const CR_UNMODELLED: [(u32, &str); 4] = [
    (3 << 14, "hardware flow control (CTSEN, RTSEN)"),
    (0xF << 10, "the modem status outputs (OUT2, OUT1, RTS, DTR)"),
    (1 << 7, "loopback (LBE)"),
    (3 << 1, "IrDA (SIREN, SIRLP)"),
];

/// UARTIFLS after reset (table 455): both interrupts at half full.
const IFLS_RESET: u32 = 0x12;

// The interrupts, as in UARTIMSC, UARTRIS, UARTMIS and UARTICR (tables
// 456 to 459). Bits 3 to 0 are the modem status interrupts.
const OE: u32 = 1 << 10;
const FE: u32 = 1 << 7;
const RT: u32 = 1 << 6;
const TX: u32 = 1 << 5;
const RX: u32 = 1 << 4;
const INTERRUPTS: u32 = 0x7F0;
const MODEM: u32 = 0xF;
/// The error interrupts, whose OR is UARTEINTR (section 4.2.6.5).
const ERRORS: u32 = 0xF << 7;

// UARTDMACR (table 460).
const DMAONERR: u32 = 1 << 2;
const TXDMAE: u32 = 1 << 1;
const RXDMAE: u32 = 1 << 0;

/// The electrical characteristics of the drivers on nets inside the chip,
/// which nothing outside it loads.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// A UART's transmit data, a net inside the chip with the UART's driver on
/// it, and its DREQs.
#[derive(Clone, Copy)]
pub(crate) struct Outputs {
    pub txd: (NetId, DriverId),
    /// DREQ_UARTn_TX and DREQ_UARTn_RX (table 120).
    pub dreqs: [Dreq; 2],
}

impl Outputs {
    /// The outputs of UART `index`, marking as after reset, and its DREQs,
    /// with no characters.
    pub(crate) fn new(sim: &mut sim::Builder, index: usize) -> Outputs {
        let net = sim.net_add(format!("UART{index}_TX"));
        let txd = (net, sim.driver_add(net, INTERNAL));
        // The marking state.
        sim.drive(txd.1, Drive::High);
        let dreqs = ["TX", "RX"].map(|fifo| Dreq::new(sim, &format!("DREQ_UART{index}_{fifo}"), 0));
        Outputs { txd, dreqs }
    }
}

/// How many characters a FIFO holds at the trigger point `select` of
/// UARTIFLS (table 455): an eighth, a quarter, a half, three quarters or
/// seven eighths of its 32.
fn trigger(select: u32) -> usize {
    [4, 8, 16, 24, 28][select as usize]
}

/// Whether a `clk_peri` of `peri` hertz is too fast for a UART with a system
/// clock of `sys`: "The frequency of UARTCLK must be no more than 5/3 times
/// faster than the frequency of PCLK" (section 4.2.3.1).
pub(crate) fn too_fast(peri: u64, sys: u64) -> bool {
    3 * peri > 5 * sys
}

/// Why a UART refuses clocks that are [`too_fast`].
pub(crate) const TOO_FAST: &str = "a clk_peri of more than 5/3 of clk_sys";

/// A character on the line, and what its bits are counted with.
#[derive(Clone, Copy)]
struct Frame {
    /// The cycle of `clk_peri` from which the periods of Baud16 are counted.
    start: u64,
    /// How many of them had passed as it began.
    periods: u64,
    /// The baud rate divisor, in 64ths.
    divisor: u32,
}

#[derive(Clone)]
pub(crate) struct Uart {
    /// 0 for UART0 and 1 for UART1.
    index: usize,
    /// The number of its interrupt.
    interrupt: u32,
    /// Its transmit data and its DREQs.
    outputs: Outputs,
    /// The net of the receive data.
    rxd: NetId,
    ibrd: u32,
    fbrd: u32,
    lcr_h: u32,
    /// The baud rate divisor that the last write of UARTLCR_H latched, in
    /// 64ths.
    divisor: u32,
    /// The cycle of `clk_peri` from which Baud16 counts with it.
    counted_from: u64,
    cr: u32,
    ifls: u32,
    imsc: u32,
    dmacr: u32,
    /// The raw interrupt status.
    ris: u32,
    /// The interrupts among them that were raised at the cycle
    /// `raised_at`.
    fresh: u32,
    raised_at: u64,
    tx: VecDeque<u8>,
    /// The cycle of `clk_peri` from which the UART sends what `tx` holds.
    ready_at: u64,
    /// The received characters, with their error bits as in UARTDR.
    rx: VecDeque<u16>,
    /// The characters the DREQs last carried, TX's and RX's.
    offered: [usize; 2],
    /// A character is on its way out, or in.
    sending: bool,
    receiving: bool,
    /// A character was lost to a full receive FIFO since the last one
    /// that entered it.
    overrun: bool,
    /// The cycle at which the receive timeout ends.
    timeout_at: Option<u64>,
    /// What the UART met on the line that has no model.
    failed: Option<&'static str>,
}

impl Uart {
    pub(crate) fn new(index: usize, interrupt: u32, outputs: Outputs, rxd: NetId) -> Uart {
        Uart {
            index,
            interrupt,
            outputs,
            rxd,
            ibrd: 0,
            fbrd: 0,
            lcr_h: 0,
            divisor: 0,
            counted_from: 0,
            cr: CR_RESET,
            ifls: IFLS_RESET,
            imsc: 0,
            dmacr: 0,
            ris: 0,
            fresh: 0,
            raised_at: 0,
            tx: VecDeque::new(),
            ready_at: 0,
            rx: VecDeque::new(),
            offered: [0; 2],
            sending: false,
            receiving: false,
            overrun: false,
            timeout_at: None,
            failed: None,
        }
    }

    /// Tell the clocks whether the UART is enabled.
    fn share(&self, cx: &mut BusCx) {
        let (bit, shared) = (1 << self.index, cx.shared::<Shared>());
        let enabled = if self.cr & UARTEN != 0 { bit } else { 0 };
        if shared.uarts_enabled & bit != enabled {
            cx.shared_mut::<Shared>().uarts_enabled ^= bit;
        }
    }

    /// Raise interrupts in the raw status at `cycle`.
    fn raise(&mut self, interrupts: u32, cycle: u64) {
        let new = interrupts & !self.ris;
        if self.raised_at != cycle {
            (self.fresh, self.raised_at) = (0, cycle);
        }
        self.fresh |= new;
        self.ris |= new;
    }

    /// Have the DREQs carry what the FIFOs have room for and hold.
    fn update(&mut self, cx: &mut BusCx) {
        // "All request signals are deasserted if the UART is disabled or the
        // relevant DMA enable bit, TXDMAE or RXDMAE, in the DMA Control
        // Register, UARTDMACR, is cleared" (section 4.2.5).
        let enabled = |dmae: u32| self.cr & UARTEN != 0 && self.dmacr & dmae != 0;
        // "If this bit is set to 1, the DMA receive request outputs [...]
        // are disabled when the UART error interrupt is asserted" (table
        // 460).
        let error = self.dmacr & DMAONERR != 0 && self.ris & self.imsc & ERRORS != 0;
        let words = [
            if enabled(TXDMAE) { DEPTH - self.tx.len() } else { 0 },
            if enabled(RXDMAE) && !error { self.rx.len() } else { 0 },
        ];
        for (index, dreq) in self.outputs.dreqs.iter().enumerate() {
            if words[index] != self.offered[index] {
                dreq.offer(words[index], cx);
            }
        }
        self.offered = words;
    }

    /// Refuse a core's access to the FIFO with the DREQ `dreq`, 0 for TX
    /// and 1 for RX, while a busy DMA channel is paced by it: "the user
    /// must not access a FIFO which is currently being serviced by the
    /// DMA" (section 2.5.3.2).
    fn check_served(&self, dreq: usize, cx: &BusCx) -> Result<(), Refused> {
        if !cx.outside() && self.outputs.dreqs[dreq].served(cx.nets) {
            return Err(Refused::Unmodelled("a core's access to a UART FIFO that the DMA serves"));
        }
        Ok(())
    }

    /// Whether the model has the UART as `cr`, `lcr_h` and `divisor` set
    /// it up.
    fn check(cr: u32, lcr_h: u32, divisor: u32, cx: &BusCx) -> Result<(), Refused> {
        if let Some((_, what)) = CR_UNMODELLED.iter().find(|(bits, _)| cr & bits != 0) {
            return Err(Refused::Unmodelled(what));
        }
        if lcr_h & BRK != 0 {
            return Err(Refused::Unmodelled("sending a break (BRK)"));
        }
        if cr & UARTEN == 0 {
            return Ok(());
        }
        let what = if lcr_h & WLEN != WLEN {
            "a word length other than 8 bits (WLEN)"
        } else if lcr_h & PEN != 0 {
            "parity (PEN)"
        } else if lcr_h & STP2 != 0 {
            "two stop bits (STP2)"
        } else if lcr_h & FEN == 0 {
            "character mode, with the FIFOs disabled (FEN)"
        } else if divisor < 64 {
            // "a maximum baud rate of UARTCLK / 16" (section 4.2.1).
            "a baud rate divisor of less than 1"
        } else {
            let (clocks, now) = (cx.shared::<Shared>().clocks, cx.time());
            let sys = clocks.sys_hz(now).expect("the system clock runs");
            if !clocks.peri_hz(now).is_some_and(|peri| too_fast(peri, sys)) {
                return Ok(());
            }
            TOO_FAST
        };
        Err(Refused::Unmodelled(what))
    }

    /// The name that findings know the UART by.
    fn name(&self) -> &'static str {
        ["UART0", "UART1"][self.index]
    }

    /// Report a UART that is enabled, or given work, while `clk_peri` is
    /// stopped.
    fn needs_clock(&self, cx: &mut BusCx) {
        if self.cr & UARTEN != 0 {
            clocks::needs_peri(cx, To::Uart(self.index), self.name());
        }
    }

    /// The character that begins on the line with the first period of Baud16 at
    /// or after the cycle `cycle`.
    fn frame_from(&self, cycle: u64) -> Frame {
        let cycles = cycle.saturating_sub(self.counted_from);
        // The fewest periods that last more than `cycles` - 1.
        let periods = match cycles {
            0 => 0,
            _ => (cycles - 1) * 64 / u64::from(self.divisor) + 1,
        };
        Frame { start: self.counted_from, periods, divisor: self.divisor }
    }

    /// The edge of `clk_peri` at which the next character of the transmit
    /// FIFO can begin, if the transmitter is enabled and has one.
    fn due(&mut self, cx: &BusCx) -> Option<u64> {
        self.sending = false;
        let enabled = self.cr & (UARTEN | TXE) == UARTEN | TXE;
        (enabled && !self.tx.is_empty())
            .then(|| edge(self.frame_from(cx.next_edge().max(self.ready_at)), 0))
    }

    /// Take the next character out of the transmit FIFO, if the
    /// transmitter is enabled and has one.
    fn send(&mut self, cx: &mut BusCx) -> Option<(u8, Frame)> {
        if self.cr & (UARTEN | TXE) != UARTEN | TXE {
            return None;
        }
        let character = self.tx.pop_front()?;
        // "The transmit interrupt is based on a transition through a
        // level, rather than on the level itself" (section 4.2.6.3).
        if self.tx.len() == trigger(self.ifls & 7) {
            self.raise(TX, cx.cycle);
        }
        self.sending = true;
        self.update(cx);
        Some((character, self.frame_from(cx.cycle)))
    }

    /// Whether the receiver is enabled, and the cycle its timeout ends
    /// at. A timeout that has ended raises its interrupt.
    fn listen(&mut self, cx: &BusCx) -> (bool, Option<u64>) {
        if self.timeout_at.is_some_and(|at| at <= cx.cycle) {
            self.timeout_at = None;
            if !self.rx.is_empty() {
                self.raise(RT, cx.cycle);
            }
        }
        (self.cr & (UARTEN | RXE) == UARTEN | RXE, self.timeout_at)
    }

    /// The character whose start bit begins at this cycle.
    fn begin(&mut self, cx: &BusCx) -> Frame {
        (self.receiving, self.timeout_at) = (true, None);
        Frame { start: cx.cycle, periods: 0, divisor: self.divisor }
    }

    /// Take in the character `data` of `frame`, at the sample of its stop
    /// bit, which was high or not.
    fn received(&mut self, frame: Frame, data: u8, stop: bool, cx: &mut BusCx) {
        self.receiving = false;
        if !stop && data == 0 {
            self.failed = Some("a break on the receive data");
            return;
        }
        if self.rx.len() == DEPTH {
            // "The overrun error is set when the FIFO is full, and the
            // next character is completely received in the shift
            // register", and it "is not written into the FIFO" (section
            // 4.2.3.2.4).
            self.overrun = true;
            self.raise(OE, cx.cycle);
        } else {
            // "the state of the overrun bit is copied into the receive
            // FIFO along with the received character. The overrun state
            // is then cleared."
            let errors = if stop { 0 } else { DR_FE } | if self.overrun { DR_OE } else { 0 };
            self.overrun = false;
            self.rx.push_back(u16::from(data) | errors);
            let level = if self.rx.len() >= trigger(self.ifls >> 3) { RX } else { 0 };
            self.raise(level | if stop { 0 } else { FE }, cx.cycle);
        }
        self.timeout_at = Some(edge(frame, STOP_SAMPLE + 32 * 16));
        self.update(cx);
    }
}

/// The sample of a start bit, in periods of Baud16 from its edge: "the
/// eighth cycle" (section 4.2.3.2.2). The bits after it are 16 apart.
const START_SAMPLE: u64 = 8;
const STOP_SAMPLE: u64 = START_SAMPLE + 9 * 16;

/// The cycle of `clk_peri` at or after `periods` periods of Baud16 from the
/// one that `frame` began with.
///
/// Baud16 has "a frequency of 16 times the baud rate" (section
/// 4.2.2.3), and the divisor is UARTCLK / (16 × baud rate) (section
/// 4.2.3.2.1). Worked out from where they count each time, so that a period
/// that is not a whole number of cycles does not add up to an error.
fn edge(frame: Frame, periods: u64) -> u64 {
    frame.start + ((frame.periods + periods) * u64::from(frame.divisor)).div_ceil(64)
}

/// Send and receive characters, for as long as the chip runs.
pub(crate) async fn run(cx: Cx<Bus<Uart>>) {
    // The clock first, to go by the characters that were on the line before.
    let watch = clocks::peri_watch(
        &cx,
        |uart| To::Uart(uart.index),
        |uart: &Uart| (uart.sending || uart.receiving).then(|| uart.name()),
    );
    join(watch, join(transmit(&cx), receive(&cx))).await;
}

/// Send the characters of the transmit FIFO: a start bit, the data "with
/// the Least Significant Bit (LSB) first", and the stop bit (section
/// 4.2.2.6).
async fn transmit(cx: &Cx<Bus<Uart>>) {
    let txd = cx.regs(|uart| uart.block.outputs.txd.1);
    loop {
        let Some(due) = cx.access(|uart, bus| uart.block.due(bus)) else {
            cx.written().await;
            continue;
        };
        if due > cx.now() {
            first([cx.until(due), cx.written()]).await;
            continue;
        }
        let Some((character, frame)) = cx.access(|uart, bus| uart.block.send(bus)) else {
            continue;
        };
        let bits = u32::from(character) << 1 | 1 << 9;
        for bit in 0..10 {
            cx.drive(txd, if bits >> bit & 1 != 0 { Drive::High } else { Drive::Low });
            cx.until(edge(frame, 16 * (bit + 1))).await;
        }
    }
}

/// Receive characters into the receive FIFO (section 4.2.3.2.2).
async fn receive(cx: &Cx<Bus<Uart>>) {
    let rxd = cx.regs(|uart| uart.block.rxd);
    // The receive data was high since the receiver was enabled or took
    // in a character.
    let mut marking = false;
    // A start bit that clk_peri did not run for was reported.
    let mut told = false;
    loop {
        let (enabled, timeout) = cx.access(|uart, bus| uart.block.listen(bus));
        let level = cx.level(rxd);
        if !(enabled && marking && level == Level::Low) {
            marking = enabled && (marking || level == Level::High);
            let mut waits = vec![cx.changed(rxd), cx.written()];
            waits.extend(timeout.map(|cycle| cx.until(cycle)));
            first(waits).await;
            continue;
        }
        // The UART takes the start bit in at an edge of its clock, if the
        // data is still low then.
        let taken = cx.access(|_, bus| bus.next_edge());
        if taken > cx.now() {
            if !told {
                cx.access(|uart, bus| uart.block.needs_clock(bus));
                told = true;
            }
            first([cx.until(taken), cx.changed(rxd), cx.written()]).await;
            continue;
        }
        (marking, told) = (false, false);
        let frame = cx.access(|uart, bus| uart.block.begin(bus));
        let sample = async |periods: u64| {
            cx.until(edge(frame, periods)).await;
            match cx.level(rxd) {
                Level::High => true,
                Level::Low => false,
                _ => {
                    let what = "receive data from a pin that lost the function";
                    cx.regs(|uart| uart.block.failed = Some(what));
                    false
                }
            }
        };
        // "The start bit is valid if UARTRXD is still LOW on the eighth
        // cycle of Baud16, otherwise a false start bit is detected and
        // it is ignored."
        if sample(START_SAMPLE).await {
            cx.regs(|uart| uart.block.receiving = false);
            continue;
        }
        let mut data = 0;
        for bit in 0..8 {
            data |= u8::from(sample(START_SAMPLE + 16 * (bit + 1)).await) << bit;
        }
        let stop = sample(STOP_SAMPLE).await;
        cx.access(|uart, bus| uart.block.received(frame, data, stop, bus));
    }
}

impl Block for Uart {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        match offset {
            UARTDR => {
                self.check_served(1, cx)?;
                // The reset value of the data is "undef" (table 447), and
                // nothing says what an empty FIFO reads as.
                let empty = "a read of UARTDR with the receive FIFO empty";
                let character = self.rx.pop_front().ok_or(Refused::Unmodelled(empty))?;
                // "The receive interrupt is cleared by reading data from
                // the receive FIFO until it becomes less than the trigger
                // level" (section 4.2.6.2).
                if self.rx.len() < trigger(self.ifls >> 3) {
                    self.ris &= !RX;
                }
                // "The receive timeout interrupt is cleared either when
                // the FIFO becomes empty through reading all the data"
                // (section 4.2.6.4).
                if self.rx.is_empty() {
                    self.ris &= !RT;
                }
                self.update(cx);
                Ok(u32::from(character))
            }
            UARTFR => {
                let flag = |set: bool, flag: u32| if set { flag } else { 0 };
                // "The BUSY signal goes HIGH as soon as data is written
                // to the transmit FIFO" and "is negated only when the
                // transmit FIFO is empty, and the last character has been
                // transmitted from the shift register, including the stop
                // bits" (section 4.2.3.2.2).
                Ok(MODEM_LOW
                    | flag(self.tx.is_empty(), TXFE)
                    | flag(self.rx.len() == DEPTH, RXFF)
                    | flag(self.tx.len() == DEPTH, TXFF)
                    | flag(self.rx.is_empty(), RXFE)
                    | flag(self.sending || !self.tx.is_empty(), BUSY))
            }
            UARTIBRD => Ok(self.ibrd),
            UARTFBRD => Ok(self.fbrd),
            UARTLCR_H => Ok(self.lcr_h),
            UARTCR => Ok(self.cr),
            UARTIFLS => Ok(self.ifls),
            UARTIMSC => Ok(self.imsc),
            UARTRIS => Ok(self.ris),
            UARTMIS => Ok(self.ris & self.imsc),
            // Write-only in table 459, which does not say what a read
            // returns.
            UARTICR => Err(Refused::Unmodelled("a read of the write-only UARTICR")),
            UARTDMACR => Ok(self.dmacr),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        match offset {
            UARTDR => {
                self.check_served(0, cx)?;
                if self.tx.len() == DEPTH {
                    let full = "a write to UARTDR with the transmit FIFO full";
                    return Err(Refused::Unmodelled(full));
                }
                if self.tx.is_empty() {
                    self.ready_at = cx.next_edge() + TO_START;
                    self.needs_clock(cx);
                }
                self.tx.push_back(value as u8);
                // "The transmit interrupt is cleared by writing data to
                // the transmit FIFO until it becomes greater than the
                // trigger level" (section 4.2.6.3).
                if self.tx.len() > trigger(self.ifls & 7) {
                    self.ris &= !TX;
                }
            }
            UARTIBRD => self.ibrd = value & 0xFFFF,
            UARTFBRD => self.fbrd = value & 0x3F,
            UARTLCR_H => {
                let (lcr_h, divisor) = (value & 0xFF, self.ibrd << 6 | self.fbrd);
                let changes = lcr_h != self.lcr_h || divisor != self.divisor;
                if changes && (self.sending || self.receiving) {
                    return Err(Refused::Unmodelled(
                        "a change of the line control or the baud rate while a character is on \
                         the line",
                    ));
                }
                Uart::check(self.cr, lcr_h, divisor, cx)?;
                if divisor != self.divisor {
                    self.counted_from = cx.next_edge() + 1;
                }
                (self.lcr_h, self.divisor) = (lcr_h, divisor);
            }
            UARTCR => {
                let cr = value & CR_BITS;
                Uart::check(cr, self.lcr_h, self.divisor, cx)?;
                let enables = cr & !self.cr & UARTEN != 0;
                self.cr = cr;
                self.share(cx);
                if enables {
                    self.ready_at = cx.next_edge() + TO_START;
                    self.needs_clock(cx);
                }
            }
            UARTIFLS => {
                if value & 7 > 4 || value >> 3 & 7 > 4 {
                    return Err(Refused::Unmodelled("a reserved trigger point of UARTIFLS"));
                }
                self.ifls = value & 0x3F;
            }
            UARTIMSC => {
                if value & MODEM != 0 {
                    return Err(Refused::Unmodelled("the modem status interrupts"));
                }
                self.imsc = value & INTERRUPTS;
            }
            // Read-only in tables 449, 457 and 458, which do not say what
            // a write does.
            UARTFR | UARTRIS | UARTMIS => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            UARTICR => self.ris &= !(value & INTERRUPTS),
            UARTDMACR => self.dmacr = value & (DMAONERR | TXDMAE | RXDMAE),
            _ => return Err(Refused::NoModel),
        }
        self.update(cx);
        Ok(())
    }

    fn reset(&mut self) {
        *self = Uart::new(self.index, self.interrupt, self.outputs, self.rxd);
    }

    /// An interrupt raised at one edge of `clk_peri` is requested from the
    /// next.
    ///
    /// "The combined UART interrupt is asserted if any of the individual
    /// interrupts are asserted and enabled" (section 4.2.6.6).
    fn interrupts(&self, cycle: u64) -> u64 {
        let fresh = if self.raised_at == cycle { self.fresh } else { 0 };
        if self.ris & self.imsc & !fresh != 0 { 1 << self.interrupt } else { 0 }
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use std::collections::BTreeSet;

    use microsim_arm::mcu::{Mcu, Standalone};
    use microsim_arm::scs::exception::IRQ0;
    use microsim_core::peripheral::Size;
    use microsim_core::sim::net::{Crystal, Drive, DriverId, Electrical, Level};
    use microsim_core::sim::{Sim, Time};
    use microsim_core::units::Frequency;
    use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

    use crate::tests::{config, crystal_add, in_u1, release, rom_with};

    const UART0: u32 = 0x4003_4000;
    const UART1: u32 = 0x4003_8000;
    const DR: u32 = 0x00;
    const FR: u32 = 0x18;
    const IBRD: u32 = 0x24;
    const FBRD: u32 = 0x28;
    const LCR_H: u32 = 0x2C;
    const CR: u32 = 0x30;
    const IFLS: u32 = 0x34;
    const IMSC: u32 = 0x38;
    const RIS: u32 = 0x3C;
    const MIS: u32 = 0x40;
    const ICR: u32 = 0x44;
    const DMACR: u32 = 0x48;

    const TXFE: u32 = 1 << 7;
    const RXFF: u32 = 1 << 6;
    const TXFF: u32 = 1 << 5;
    const RXFE: u32 = 1 << 4;
    const BUSY: u32 = 1 << 3;
    /// RI, DCD, DSR and CTS.
    const MODEM: u32 = 0x107;
    /// UARTLCR_H for 8 bits with the FIFOs enabled: WLEN of 3 and FEN.
    const FORMAT: u32 = 0x70;
    /// UARTCR with UARTEN, TXE and RXE.
    const ENABLED: u32 = 0x301;
    const OE: u32 = 1 << 10;
    const FE: u32 = 1 << 7;
    const RT: u32 = 1 << 6;
    const TX: u32 = 1 << 5;
    const RX: u32 = 1 << 4;

    const CLK_PERI_CTRL: u32 = 0x4000_8048;
    const CLK_SYS_DIV: u32 = 0x4000_8040;
    const IO_BANK0: u32 = 0x4001_4000;
    const PADS_BANK0: u32 = 0x4001_C000;
    /// The function of a UART (table 280).
    const F2: u32 = 2;

    /// The cycles of the 6.5 MHz system clock in a bit, with a divisor
    /// of 4.
    const BIT: u64 = 64;

    /// A chip with a crystal of 4 MHz whose ROM loops, so that time passes,
    /// with a host on GPIO1 that drives it high. `clk_peri` is the system
    /// clock, of 6.5 MHz, and UART0 and the pads are out of reset.
    fn chip() -> (Standalone, DriverId) {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let wire = sim.net_add("HOST");
        let host =
            sim.component_build("bench", None).on(rails).driver_add(wire, Electrical::PLACEHOLDER);
        sim.drive(host, Drive::High);
        // nop, and a branch back to it.
        let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
        let id = Mcu::builder("U1", config(&rom))
            .pad("GPIO1", wire)
            .rails(rails)
            .build(&mut sim)
            .unwrap();
        let mut chip = Standalone { sim, id, rails };
        crystal_add(&mut chip, Crystal::new(Frequency::from_mhz(4)));
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11).unwrap();
        for name in ["UART0", "UART1", "IO_BANK0", "PADS_BANK0"] {
            release(&mut chip, name);
        }
        // clk_peri has its first edge at the next of the system clock's.
        run(&mut chip, 1);
        (chip, host)
    }

    /// [`chip`] with UART0 enabled at a divisor of 4, on GPIO0 and GPIO1.
    fn enabled() -> (Standalone, DriverId) {
        let (mut chip, host) = chip();
        chip.write(UART0 + IBRD, Size::Word, 4).unwrap();
        chip.write(UART0 + LCR_H, Size::Word, FORMAT).unwrap();
        chip.write(UART0 + CR, Size::Word, ENABLED).unwrap();
        chip.write(IO_BANK0 + 0x04, Size::Word, F2).unwrap();
        chip.write(IO_BANK0 + 0x0C, Size::Word, F2).unwrap();
        // The line marks before the first character.
        run(&mut chip, 1);
        (chip, host)
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "UART0".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    fn read(chip: &mut Standalone, register: u32) -> u32 {
        chip.read(UART0 + register, Size::Word).unwrap()
    }

    fn write(chip: &mut Standalone, register: u32, value: u32) {
        chip.write(UART0 + register, Size::Word, value).unwrap();
    }

    fn run(chip: &mut Standalone, cycles: u64) {
        let to = chip.time_of_cycle(chip.cycles() + cycles);
        chip.advance_to(to).unwrap();
    }

    /// The levels a pin took from `cycle` on, with the cycles they began
    /// at, counted from `cycle`.
    fn levels_from(chip: &Standalone, pin: &str, cycle: u64) -> Vec<(u64, Level)> {
        let net = chip.pad(pin).unwrap();
        let since = |time: Time| (0..).find(|&ahead| chip.time_of_cycle(cycle + ahead) >= time);
        let history = chip.nets().history(net).iter();
        let later = history.filter(|&&(time, _)| time >= chip.time_of_cycle(cycle));
        later.map(|&(time, level)| (since(time).unwrap(), level)).collect()
    }

    /// [`levels_from`] with the cycles counted from the first of the levels,
    /// the start bit of the first character after `cycle`.
    fn bits_from(chip: &Standalone, pin: &str, cycle: u64) -> Vec<(u64, Level)> {
        let levels = levels_from(chip, pin, cycle);
        let start = levels[0].0;
        levels.into_iter().map(|(at, level)| (at - start, level)).collect()
    }

    /// Have the host send a frame with `data`, and a stop bit that is high
    /// or not, and run to the end of the stop bit.
    fn send(chip: &mut Standalone, host: DriverId, data: u8, stop: bool) {
        let start = chip.cycles() + 2;
        let bits = u32::from(data) << 1 | u32::from(stop) << 9;
        for bit in 0..10 {
            let drive = if bits >> bit & 1 != 0 { Drive::High } else { Drive::Low };
            chip.driver_schedule(host, drive, chip.time_of_cycle(start + BIT * bit));
        }
        chip.driver_schedule(host, Drive::High, chip.time_of_cycle(start + BIT * 10));
        let end = chip.time_of_cycle(start + BIT * 10 + 1);
        chip.advance_to(end).unwrap();
    }

    /// After reset the UART is disabled, with both FIFOs empty and no interrupt
    /// enabled.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 449: UARTFR resets with TXFE
    /// and RXFE set. Tables 451 to 453: the divisors and UARTLCR_H reset to 0.
    /// Table 454: UARTCR resets with RXE and TXE set and UARTEN clear. Table
    /// 455: both trigger points reset to 2. Tables 456 to 458 and 460: the
    /// interrupt registers and UARTDMACR reset to 0.
    #[test]
    fn after_reset_the_uart_is_disabled_with_empty_fifos() {
        let (mut chip, _) = chip();
        for uart in [UART0, UART1] {
            for (register, value) in [
                (FR, MODEM | TXFE | RXFE),
                (IBRD, 0),
                (FBRD, 0),
                (LCR_H, 0),
                (CR, 0x300),
                (IFLS, 0x12),
                (IMSC, 0),
                (RIS, 0),
                (MIS, 0),
                (DMACR, 0),
            ] {
                assert_eq!(chip.read(uart + register, Size::Word), Ok(value), "{register:#x}");
            }
        }
    }

    /// A character goes out as a start bit, its eight bits from the lowest on,
    /// and a stop bit.
    ///
    /// Section 4.2.2.6: "the serial bit stream beginning with a start bit, data
    /// bits with the Least Significant Bit (LSB) first, followed by the parity
    /// bit, and then the stop bits". Section 4.2.3.2.1: the divisor is UARTCLK
    /// / (16 × baud rate), so with a divisor of 4 a bit lasts 64 cycles of
    /// clk_peri. Section 4.2.3.2.2: "For transmission, data is written into the
    /// transmit FIFO. If the UART is enabled, it causes a data frame to start
    /// transmitting".
    #[test]
    fn a_character_is_sent_as_a_start_bit_eight_data_bits_and_a_stop_bit() {
        let (mut chip, _) = enabled();
        assert_eq!(chip.nets().level(chip.pad("GPIO0").unwrap()), Level::High, "marking");
        let start = chip.cycles();
        write(&mut chip, DR, 0x35);
        run(&mut chip, 11 * BIT);
        // 0x35 is 1, 0, 1, 0, 1, 1, 0, 0 from the lowest bit on.
        let expected = [
            (0, Level::Low),
            (BIT, Level::High),
            (2 * BIT, Level::Low),
            (3 * BIT, Level::High),
            (4 * BIT, Level::Low),
            (5 * BIT, Level::High),
            (7 * BIT, Level::Low),
            (9 * BIT, Level::High),
        ];
        assert_eq!(bits_from(&chip, "GPIO0", start), expected);
    }

    /// A character starts with a period of Baud16, which runs freely, three
    /// cycles or more after the write.
    ///
    /// Section 4.2.3.2.1: Baud16 is "a stream of one UARTCLK wide pulses with
    /// an average frequency of 16 times the desired baud rate". The datasheet
    /// does not give the delay. On an RP2040 B1 it was 3 to 6 cycles with a
    /// divisor of 4, as the write fell.
    #[test]
    fn a_character_starts_with_a_period_of_baud16() {
        let delays = [0, 1, 2, 3, 4, 5, 6, 7].map(|later| {
            let (mut chip, _) = enabled();
            run(&mut chip, 40 + later);
            let written = chip.cycles();
            write(&mut chip, DR, 0xFF);
            run(&mut chip, BIT);
            (written % 4, levels_from(&chip, "GPIO0", written)[0].0)
        });
        let starts = delays.map(|(written, delay)| (written + delay) % 4);
        assert_eq!(starts, [starts[0]; 8], "{delays:?}");
        let delays: BTreeSet<_> = delays.into_iter().map(|(_, delay)| delay).collect();
        assert_eq!(delays, BTreeSet::from([3, 4, 5, 6]));
    }

    /// CTS, DSR, DCD and RI read as 1 in UARTFR, and raise no interrupt.
    ///
    /// Table 449: each "is the complement of" its modem status input. What the
    /// inputs are without a pin, the datasheet does not say. Measured on an
    /// RP2040 B1, where UARTFR of an idle UART reads 0x197 and UARTRIS 0.
    #[test]
    fn the_modem_status_inputs_are_asserted() {
        let (mut chip, _) = enabled();
        assert_eq!(read(&mut chip, FR), 0x197);
        assert_eq!(read(&mut chip, RIS), 0);
    }

    /// The divisor has a fraction of 64ths.
    ///
    /// Section 4.2.3.2.1: "The baud rate divisor is a 22-bit number consisting
    /// of a 16-bit integer and a 6-bit fractional part", and the fraction is "m
    /// = integer(BRDF × 2^n + 0.5)" with n the 6 bits of UARTFBRD. A divisor of
    /// 3 and 34/64 makes a bit of 56.5 cycles of clk_peri, whose ends are at
    /// edges of clk_peri.
    #[test]
    fn the_baud_rate_divisor_has_a_fraction_of_64ths() {
        let (mut chip, _) = chip();
        write(&mut chip, IBRD, 3);
        write(&mut chip, FBRD, 34);
        write(&mut chip, LCR_H, FORMAT);
        write(&mut chip, CR, ENABLED);
        chip.write(IO_BANK0 + 0x04, Size::Word, F2).unwrap();
        run(&mut chip, 1);
        let start = chip.cycles();
        write(&mut chip, DR, 0x00);
        run(&mut chip, 600);
        let bits = bits_from(&chip, "GPIO0", start)[1].0;
        assert!(bits == 508 || bits == 509, "{bits}");
        let start = chip.cycles();
        write(&mut chip, DR, 0xFF);
        run(&mut chip, 600);
        let bit = bits_from(&chip, "GPIO0", start)[1].0;
        assert!(bit == 56 || bit == 57, "{bit}");
    }

    /// A write of the divisor takes effect with the next write of UARTLCR_H.
    ///
    /// Section 4.2.3.2: the line control register "is 30-bits wide internally,
    /// but is externally accessed through the APB interface by writes to"
    /// UARTLCR_H, UARTIBRD and UARTFBRD. Section 4.2.7.1, in the Pico SDK's
    /// uart_set_baudrate: "PL011 needs a (dummy) LCR_H write to latch in
    /// the divisors".
    #[test]
    fn the_divisor_takes_effect_with_a_write_of_the_line_control() {
        let (mut chip, _) = enabled();
        write(&mut chip, IBRD, 8);
        assert_eq!(read(&mut chip, IBRD), 8);
        let start = chip.cycles();
        write(&mut chip, DR, 0xFF);
        run(&mut chip, 11 * BIT);
        assert_eq!(bits_from(&chip, "GPIO0", start), [(0, Level::Low), (BIT, Level::High)]);
        write(&mut chip, LCR_H, FORMAT);
        let start = chip.cycles();
        write(&mut chip, DR, 0xFF);
        run(&mut chip, 22 * BIT);
        assert_eq!(bits_from(&chip, "GPIO0", start), [(0, Level::Low), (2 * BIT, Level::High)]);
    }

    /// Characters wait in the transmit FIFO of 32 and follow each other on the
    /// line.
    ///
    /// Section 4.2.2.4: "The transmit FIFO is an 8-bit wide, 32 location deep,
    /// FIFO memory buffer." Table 449: TXFE is set "when the transmit FIFO is
    /// empty" and "does not indicate if there is data in the transmit shift
    /// register", TXFF "when the transmit FIFO is full", and BUSY "remains set
    /// until the complete byte, including all the stop bits, has been sent from
    /// the shift register". Section 4.2.3.2.2: "Data continues to be
    /// transmitted until there is no data left in the transmit FIFO."
    #[test]
    fn characters_wait_in_the_transmit_fifo_of_32() {
        let (mut chip, _) = enabled();
        let start = chip.cycles();
        // The first is in the shift register within 6 cycles.
        write(&mut chip, DR, 0xFF);
        run(&mut chip, 6);
        assert_eq!(read(&mut chip, FR) & (TXFE | TXFF | BUSY), TXFE | BUSY);
        for _ in 0..31 {
            write(&mut chip, DR, 0xFF);
        }
        assert_eq!(read(&mut chip, FR) & (TXFE | TXFF | BUSY), BUSY);
        write(&mut chip, DR, 0xFF);
        assert_eq!(read(&mut chip, FR) & (TXFE | TXFF | BUSY), TXFF | BUSY);
        let full = "a write to UARTDR with the transmit FIFO full";
        assert_eq!(chip.write(UART0 + DR, Size::Word, 0), Err(unmodelled(full)));
        run(&mut chip, 33 * 10 * BIT - 8);
        assert_eq!(read(&mut chip, FR) & (TXFE | TXFF | BUSY), TXFE | BUSY);
        run(&mut chip, 16);
        assert_eq!(read(&mut chip, FR) & (TXFE | TXFF | BUSY), TXFE);
        // Each character is a start bit of 64 cycles, 10 bits after the one
        // before.
        let levels = bits_from(&chip, "GPIO0", start);
        assert_eq!(levels.len(), 66);
        for (character, edges) in levels.chunks(2).enumerate() {
            let at = character as u64 * 10 * BIT;
            assert_eq!(edges, [(at, Level::Low), (at + BIT, Level::High)]);
        }
    }

    /// A character written to a disabled UART waits in the FIFO, with BUSY set,
    /// until the UART is enabled.
    ///
    /// Table 449: BUSY "is set as soon as the transmit FIFO becomes non-empty,
    /// regardless of whether the UART is enabled or not". Table 454: TXE, bit
    /// 8, enables the transmit section, and UARTEN, bit 0, the UART.
    #[test]
    fn a_character_written_to_a_disabled_uart_waits() {
        let (mut chip, _) = enabled();
        for disabled in [0x300, 0x201] {
            run(&mut chip, 2);
            write(&mut chip, CR, disabled);
            let start = chip.cycles();
            write(&mut chip, DR, 0xFF);
            run(&mut chip, 20 * BIT);
            assert_eq!(read(&mut chip, FR) & (TXFE | BUSY), BUSY);
            assert_eq!(levels_from(&chip, "GPIO0", start), []);
            write(&mut chip, CR, ENABLED);
            run(&mut chip, 11 * BIT);
            assert_eq!(read(&mut chip, FR) & (TXFE | BUSY), TXFE);
            assert_eq!(levels_from(&chip, "GPIO0", start).len(), 2);
        }
    }

    /// A UART disabled while it sends completes the character, and sends no
    /// more.
    ///
    /// Table 454, UARTEN: "If the UART is disabled in the middle of
    /// transmission or reception, it completes the current character before
    /// stopping."
    #[test]
    fn a_uart_disabled_while_it_sends_completes_the_character() {
        let (mut chip, _) = enabled();
        let start = chip.cycles();
        write(&mut chip, DR, 0x7F);
        write(&mut chip, DR, 0x7F);
        run(&mut chip, 2 * BIT);
        write(&mut chip, CR, 0x300);
        run(&mut chip, 30 * BIT);
        let expected =
            [(0, Level::Low), (BIT, Level::High), (8 * BIT, Level::Low), (9 * BIT, Level::High)];
        assert_eq!(bits_from(&chip, "GPIO0", start), expected);
        assert_eq!(read(&mut chip, FR) & (TXFE | BUSY), BUSY);
    }

    /// The transmit interrupt is raised when the FIFO falls to its trigger
    /// level, not while it is at or below it.
    ///
    /// Section 4.2.6.3: "The transmit interrupt is based on a transition
    /// through a level, rather than on the level itself. When the interrupt and
    /// the UART is enabled before any data is written to the transmit FIFO the
    /// interrupt is not set." It "is cleared by writing data to the transmit
    /// FIFO until it becomes greater than the trigger level, or by clearing the
    /// interrupt". Table 455: TXIFLSEL of 0 is "Transmit FIFO becomes <= 1 / 8
    /// full", which is 4 characters of the 32. Table 459: TXIC is bit 5 of
    /// UARTICR.
    #[test]
    fn the_transmit_interrupt_is_raised_when_the_fifo_falls_to_its_trigger_level() {
        let (mut chip, _) = enabled();
        write(&mut chip, IFLS, 0);
        assert_eq!(read(&mut chip, RIS) & TX, 0, "an empty FIFO");
        // One character in the shift register and five in the FIFO.
        for _ in 0..6 {
            write(&mut chip, DR, 0xFF);
        }
        run(&mut chip, 10 * BIT - 8);
        assert_eq!(read(&mut chip, RIS) & TX, 0, "five in the FIFO");
        run(&mut chip, 16);
        assert_eq!(read(&mut chip, RIS) & TX, TX, "four in the FIFO");
        write(&mut chip, DR, 0xFF);
        assert_eq!(read(&mut chip, RIS) & TX, 0, "five again");
        run(&mut chip, 10 * BIT);
        assert_eq!(read(&mut chip, RIS) & TX, TX);
        write(&mut chip, ICR, TX);
        assert_eq!(read(&mut chip, RIS) & TX, 0);
        run(&mut chip, 10 * BIT);
        assert_eq!(read(&mut chip, RIS) & TX, 0, "three, below the level");
    }

    /// A character on the receive data enters the receive FIFO, and UARTDR
    /// reads it out.
    ///
    /// Section 4.2.3.2.2: after a valid start bit "successive data bits are
    /// sampled on every 16th cycle of Baud16 (that is, one bit period later)",
    /// and "When a full word is received, the data is stored in the receive
    /// FIFO". Table 449: RXFE is set "when the receive FIFO is empty". Table
    /// 447: bits 7 to 0 of UARTDR are the "Receive (read) data character", and
    /// its reset value is "undef", so a read of an empty FIFO has no model.
    #[test]
    fn a_received_character_enters_the_fifo() {
        let (mut chip, host) = enabled();
        send(&mut chip, host, 0xA5, true);
        send(&mut chip, host, 0x3C, true);
        assert_eq!(read(&mut chip, FR) & (RXFE | RXFF), 0);
        assert_eq!(read(&mut chip, DR), 0xA5);
        assert_eq!(read(&mut chip, DR), 0x3C);
        assert_eq!(read(&mut chip, FR) & (RXFE | RXFF), RXFE);
        let empty = "a read of UARTDR with the receive FIFO empty";
        assert_eq!(chip.read(UART0 + DR, Size::Word), Err(unmodelled(empty)));
    }

    /// A start bit that is over before its middle is ignored.
    ///
    /// Section 4.2.3.2.2: "The start bit is valid if UARTRXD is still LOW on
    /// the eighth cycle of Baud16, otherwise a false start bit is detected and
    /// it is ignored." The eighth cycle is half a bit, 32 cycles here.
    #[test]
    fn a_start_bit_that_is_over_before_its_middle_is_ignored() {
        let (mut chip, host) = enabled();
        let start = chip.cycles() + 2;
        chip.driver_schedule(host, Drive::Low, chip.time_of_cycle(start));
        chip.driver_schedule(host, Drive::High, chip.time_of_cycle(start + BIT / 4));
        run(&mut chip, 12 * BIT);
        assert_eq!(read(&mut chip, FR) & RXFE, RXFE);
        send(&mut chip, host, 0x5A, true);
        assert_eq!(read(&mut chip, DR), 0x5A);
    }

    /// A receiver that is enabled while its data is low takes that for no start
    /// bit.
    ///
    /// Section 4.2.3.2.2: a start bit is "a LOW" "detected on the data input"
    /// "When the receiver is idle (UARTRXD continuously 1, in the marking
    /// state)".
    #[test]
    fn a_start_bit_needs_the_receive_data_to_have_been_high() {
        let (mut chip, host) = enabled();
        write(&mut chip, CR, 0x300);
        chip.sim.drive(host, Drive::Low);
        run(&mut chip, 2);
        write(&mut chip, CR, ENABLED);
        run(&mut chip, 12 * BIT);
        assert_eq!(read(&mut chip, FR) & RXFE, RXFE);
        chip.sim.drive(host, Drive::High);
        run(&mut chip, 2);
        send(&mut chip, host, 0x5A, true);
        assert_eq!(read(&mut chip, DR), 0x5A);
    }

    /// A character without a stop bit enters the FIFO with a framing error,
    /// which raises its interrupt.
    ///
    /// Section 4.2.3.2.2: "a valid stop bit is confirmed if UARTRXD is HIGH,
    /// otherwise a framing error has occurred". Table 447: FE, bit 8 of UARTDR,
    /// says "that the received character did not have a valid stop bit".
    /// Section 4.2.6.5: "The error interrupt is asserted when an error
    /// occurs in the reception of data", and table 457 has FERIS as bit 7.
    #[test]
    fn a_character_without_a_stop_bit_has_a_framing_error() {
        let (mut chip, host) = enabled();
        send(&mut chip, host, 0x81, false);
        send(&mut chip, host, 0x42, true);
        assert_eq!(read(&mut chip, RIS) & FE, FE);
        assert_eq!(read(&mut chip, DR), 1 << 8 | 0x81);
        assert_eq!(read(&mut chip, DR), 0x42);
        write(&mut chip, ICR, FE);
        assert_eq!(read(&mut chip, RIS) & FE, 0);
    }

    /// A character received while the FIFO is full is lost, and the next one to
    /// enter the FIFO says so.
    ///
    /// Section 4.2.3.2.4: "The overrun error is set when the FIFO is full, and
    /// the next character is completely received in the shift register", and
    /// "it is not written into the FIFO. When an empty location is available in
    /// the receive FIFO, and another character is received, the state of the
    /// overrun bit is copied into the receive FIFO along with the received
    /// character. The overrun state is then cleared." Section 4.2.2.5: the
    /// receive FIFO is "32 location deep". Table 447: OE is bit 11 of UARTDR.
    /// Table 457: OERIS is bit 10. Table 449: RXFF is set "when the receive
    /// FIFO is full".
    #[test]
    fn a_character_received_into_a_full_fifo_is_lost() {
        let (mut chip, host) = enabled();
        for character in 0..32 {
            send(&mut chip, host, character, true);
        }
        assert_eq!(read(&mut chip, FR) & RXFF, RXFF);
        assert_eq!(read(&mut chip, RIS) & OE, 0);
        send(&mut chip, host, 0xEE, true);
        assert_eq!(read(&mut chip, RIS) & OE, OE);
        assert_eq!(read(&mut chip, DR), 0);
        send(&mut chip, host, 0x77, true);
        send(&mut chip, host, 0x78, true);
        for character in 1..32 {
            assert_eq!(read(&mut chip, DR), character);
        }
        assert_eq!(read(&mut chip, DR), 1 << 11 | 0x77);
        assert_eq!(read(&mut chip, FR) & RXFE, RXFE, "the second one after it was lost too");
        send(&mut chip, host, 0x79, true);
        assert_eq!(read(&mut chip, DR), 1 << 11 | 0x79);
        send(&mut chip, host, 0x7A, true);
        assert_eq!(read(&mut chip, DR), 0x7A);
    }

    /// The receive interrupt is raised when the FIFO reaches its trigger level,
    /// and cleared by reading it to below the level.
    ///
    /// Section 4.2.6.2: "If the FIFOs are enabled and the receive FIFO reaches
    /// the programmed trigger level", "the receive interrupt is asserted HIGH.
    /// The receive interrupt is cleared by reading data from the receive FIFO
    /// until it becomes less than the trigger level, or by clearing the
    /// interrupt." Table 455: RXIFLSEL of 0, in bits 5 to 3, is "Receive FIFO
    /// becomes >= 1 / 8 full", which is 4 characters of the 32.
    #[test]
    fn the_receive_interrupt_is_raised_at_the_trigger_level() {
        let (mut chip, host) = enabled();
        write(&mut chip, IFLS, 0);
        for _ in 0..3 {
            send(&mut chip, host, 0x11, true);
        }
        assert_eq!(read(&mut chip, RIS) & RX, 0);
        send(&mut chip, host, 0x11, true);
        send(&mut chip, host, 0x11, true);
        assert_eq!(read(&mut chip, RIS) & RX, RX);
        read(&mut chip, DR);
        assert_eq!(read(&mut chip, RIS) & RX, RX, "four are left");
        read(&mut chip, DR);
        assert_eq!(read(&mut chip, RIS) & RX, 0);
        send(&mut chip, host, 0x11, true);
        write(&mut chip, ICR, RX);
        assert_eq!(read(&mut chip, RIS) & RX, 0);
    }

    /// The receive timeout is raised when 32 bits have passed since the last
    /// character with the FIFO not empty, and cleared by emptying the FIFO.
    ///
    /// Section 4.2.6.4: "The receive timeout interrupt is asserted when the
    /// receive FIFO is not empty, and no more data is received during a 32-bit
    /// period. The receive timeout interrupt is cleared either when the FIFO
    /// becomes empty through reading all the data (or by reading the holding
    /// register), or when a 1 is written to the corresponding bit of the
    /// Interrupt Clear Register". Table 457: RTRIS is bit 6.
    #[test]
    fn the_receive_timeout_is_raised_32_bits_after_the_last_character() {
        let (mut chip, host) = enabled();
        send(&mut chip, host, 0x11, true);
        send(&mut chip, host, 0x22, true);
        // The stop bit was sampled half a bit before its end.
        run(&mut chip, 31 * BIT);
        assert_eq!(read(&mut chip, RIS) & RT, 0);
        run(&mut chip, BIT);
        assert_eq!(read(&mut chip, RIS) & RT, RT);
        read(&mut chip, DR);
        assert_eq!(read(&mut chip, RIS) & RT, RT, "one is left");
        read(&mut chip, DR);
        assert_eq!(read(&mut chip, RIS) & RT, 0);
        send(&mut chip, host, 0x33, true);
        run(&mut chip, 33 * BIT);
        write(&mut chip, ICR, RT);
        assert_eq!(read(&mut chip, RIS) & RT, 0);
        // A FIFO that was emptied in time raises nothing.
        read(&mut chip, DR);
        send(&mut chip, host, 0x44, true);
        read(&mut chip, DR);
        run(&mut chip, 40 * BIT);
        assert_eq!(read(&mut chip, RIS) & RT, 0);
    }

    /// The UART requests its interrupt while an interrupt that is raised is
    /// enabled.
    ///
    /// Section 4.2.6.6: "The combined UART interrupt is asserted if any of the
    /// individual interrupts are asserted and enabled." Table 456: a mask bit
    /// of 1 enables the interrupt. Table 458: UARTMIS "Returns the masked
    /// interrupt state". Table 81: UART0_IRQ is interrupt 20.
    #[test]
    fn the_uart_requests_its_interrupt_while_a_raised_interrupt_is_enabled() {
        let (mut chip, host) = enabled();
        send(&mut chip, host, 0x81, false);
        run(&mut chip, 2);
        assert_eq!(read(&mut chip, RIS), FE);
        assert_eq!(read(&mut chip, MIS), 0);
        assert!(!chip.cpu.scs.is_pending(IRQ0 + 20));
        write(&mut chip, IMSC, 0x7F0);
        assert_eq!(read(&mut chip, IMSC), 0x7F0);
        assert_eq!(read(&mut chip, MIS), FE);
        run(&mut chip, 2);
        assert!(chip.cpu.scs.is_pending(IRQ0 + 20));
        assert!(!chip.cpu.scs.is_pending(IRQ0 + 21));
    }

    /// UART1 is on its own pins, with its own interrupt.
    ///
    /// Table 280: function 2 of GPIO4 is UART1 TX and of GPIO5 UART1 RX, as of
    /// GPIO8 and GPIO9, GPIO20 and GPIO21, and GPIO24 and GPIO25. Of GPIO0,
    /// GPIO12, GPIO16 and GPIO28 it is UART0 TX. Table 81: UART1_IRQ is
    /// interrupt 21. Section 4.2.8: UART1 is at 0x40038000.
    #[test]
    fn uart1_is_on_its_own_pins() {
        let (mut chip, _) = chip();
        chip.write(UART1 + IBRD, Size::Word, 4).unwrap();
        chip.write(UART1 + LCR_H, Size::Word, FORMAT).unwrap();
        chip.write(UART1 + IFLS, Size::Word, 0).unwrap();
        chip.write(UART1 + IMSC, Size::Word, TX).unwrap();
        chip.write(UART1 + CR, Size::Word, ENABLED).unwrap();
        for pin in [0, 4, 8, 12, 16, 20, 24, 28] {
            chip.write(IO_BANK0 + 4 + 8 * pin, Size::Word, F2).unwrap();
        }
        run(&mut chip, 2);
        let start = chip.cycles();
        for _ in 0..6 {
            chip.write(UART1 + DR, Size::Word, 0xFF).unwrap();
        }
        run(&mut chip, 11 * BIT);
        for pin in ["GPIO4", "GPIO8", "GPIO20", "GPIO24"] {
            let levels = bits_from(&chip, pin, start);
            assert_eq!(levels[..2], [(0, Level::Low), (BIT, Level::High)], "{pin}");
        }
        for pin in ["GPIO0", "GPIO12", "GPIO16", "GPIO28"] {
            assert_eq!(levels_from(&chip, pin, start), [], "{pin}");
            assert_eq!(chip.nets().level(chip.pad(pin).unwrap()), Level::High, "{pin}");
        }
        assert!(chip.cpu.scs.is_pending(IRQ0 + 21));
        assert!(!chip.cpu.scs.is_pending(IRQ0 + 20));
    }

    /// A UART whose receive data is on two pins sees either of them high as
    /// high.
    ///
    /// Section 2.19.2: "If the same peripheral input is connected to multiple
    /// GPIOs, the peripheral sees the logical OR of these GPIO inputs." Table
    /// 280: GPIO1 and GPIO13 are UART0 RX. Table 346: PUE is bit 3 of a pad's
    /// control.
    #[test]
    fn receive_data_on_two_pins_is_high_while_either_is() {
        let (mut chip, host) = enabled();
        chip.write(IO_BANK0 + 4 + 8 * 13, Size::Word, F2).unwrap();
        // GPIO13 is pulled down, as after reset.
        send(&mut chip, host, 0x5A, true);
        assert_eq!(read(&mut chip, DR), 0x5A);
        chip.write(PADS_BANK0 + 4 + 4 * 13, Size::Word, 0x5A).unwrap();
        chip.write(IO_BANK0 + 4 + 8 * 13, Size::Word, F2).unwrap();
        send(&mut chip, host, 0x5A, true);
        assert_eq!(read(&mut chip, FR) & RXFE, RXFE);
    }

    /// What the model does not have faults when it is selected.
    ///
    /// Tables 453 and 454 have the bits of UARTLCR_H and UARTCR, table 455 the
    /// reserved trigger points, and table 456 the modem status interrupts in
    /// bits 3 to 0.
    #[test]
    fn what_the_model_lacks_is_a_fault() {
        let (mut chip, _) = enabled();
        for (register, value, what) in [
            (LCR_H, FORMAT | 1, "sending a break (BRK)"),
            (LCR_H, FORMAT | 1 << 1, "parity (PEN)"),
            (LCR_H, FORMAT | 1 << 3, "two stop bits (STP2)"),
            (LCR_H, 0x50, "a word length other than 8 bits (WLEN)"),
            (LCR_H, 0x60, "character mode, with the FIFOs disabled (FEN)"),
            (CR, ENABLED | 1 << 15, "hardware flow control (CTSEN, RTSEN)"),
            (CR, ENABLED | 1 << 14, "hardware flow control (CTSEN, RTSEN)"),
            (CR, ENABLED | 1 << 11, "the modem status outputs (OUT2, OUT1, RTS, DTR)"),
            (CR, ENABLED | 1 << 7, "loopback (LBE)"),
            (CR, ENABLED | 1 << 1, "IrDA (SIREN, SIRLP)"),
            (IFLS, 5, "a reserved trigger point of UARTIFLS"),
            (IFLS, 5 << 3, "a reserved trigger point of UARTIFLS"),
            (IMSC, 1 << 1, "the modem status interrupts"),
            (FR, 0, "a write to a read-only register"),
            (RIS, 0, "a write to a read-only register"),
        ] {
            let written = chip.write(UART0 + register, Size::Word, value);
            assert_eq!(written, Err(unmodelled(what)), "{register:#x} {value:#x}");
        }
        assert_eq!(read(&mut chip, LCR_H), FORMAT);
        assert_eq!(read(&mut chip, CR), ENABLED);
        let write_only = "a read of the write-only UARTICR";
        assert_eq!(chip.read(UART0 + ICR, Size::Word), Err(unmodelled(write_only)));
        // Section 2.1.2: the alias is a "read-modify-write" for the UART.
        let cleared = chip.write(UART0 + 0x3000 + ICR, Size::Word, TX);
        assert_eq!(cleared, Err(unmodelled(write_only)));
        for (offset, name) in [(0x04, "UARTRSR"), (0x20, "UARTILPR"), (0xFE0, "UARTPERIPHID0")] {
            let register = Some(name.into());
            assert_eq!(
                chip.read(UART0 + offset, Size::Word),
                Err(in_u1(ComponentFault::Peripheral {
                    peripheral: "UART0".into(),
                    fault: PeripheralFault::NoModel { register, offset }
                }))
            );
        }
    }

    /// A UART is enabled only with a divisor of 1 or more and with a peripheral
    /// clock that is not too fast for the system clock.
    ///
    /// Section 4.2.1: the UART "Supports a maximum baud rate of UARTCLK / 16",
    /// a divisor of 1. Section 4.2.3.1: "The frequency of UARTCLK must be no
    /// more than 5/3 times faster than the frequency of PCLK". The introduction
    /// of section 4.2: "The UARTCLK is driven from clk_peri, and PCLK is driven
    /// from the system clock". Table 227: AUXSRC of 3 in CLK_PERI_CTRL is the
    /// ring oscillator, and table 225: bits 31 to 8 of CLK_SYS_DIV divide the
    /// system clock.
    #[test]
    fn a_uart_is_enabled_only_with_clocks_and_a_divisor_that_work() {
        let (mut chip, _) = chip();
        write(&mut chip, LCR_H, FORMAT);
        let enable = |chip: &mut Standalone| chip.write(UART0 + CR, Size::Word, ENABLED);
        assert_eq!(enable(&mut chip), Err(unmodelled("a baud rate divisor of less than 1")));
        write(&mut chip, IBRD, 1);
        write(&mut chip, LCR_H, FORMAT);
        chip.write(CLK_PERI_CTRL, Size::Word, 0).unwrap();
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11 | 3 << 5).unwrap();
        chip.write(CLK_SYS_DIV, Size::Word, 2 << 8).unwrap();
        assert_eq!(enable(&mut chip), Err(unmodelled("a clk_peri of more than 5/3 of clk_sys")));
        chip.write(CLK_SYS_DIV, Size::Word, 1 << 8).unwrap();
        assert_eq!(enable(&mut chip), Ok(()));
    }

    /// The UARTs' findings so far, each with its kind and the UART.
    fn findings(chip: &Standalone) -> Vec<(FindingKind, &'static str)> {
        chip.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect()
    }

    /// [`enabled`] with a crystal of 4 MHz, which `clk_peri` runs from: it
    /// has an edge every 250 ns, and the system clock one every 153.8 ns.
    fn enabled_on_the_crystal() -> (Standalone, DriverId) {
        let (mut chip, host) = chip();
        write(&mut chip, IBRD, 4);
        write(&mut chip, LCR_H, FORMAT);
        chip.write(IO_BANK0 + 0x04, Size::Word, F2).unwrap();
        chip.write(IO_BANK0 + 0x0C, Size::Word, F2).unwrap();
        // XOSC's STARTUP and CTRL, tables 260 and 263.
        chip.write(0x4002_400C, Size::Word, 1).unwrap();
        chip.write(0x4002_4000, Size::Word, 0xFAB_AA0).unwrap();
        let stable = chip.now() + Time::from_us(65);
        chip.advance_to(stable).unwrap();
        // ENABLE, and AUXSRC 4, the crystal oscillator (table 227).
        chip.write(CLK_PERI_CTRL, Size::Word, 0).unwrap();
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11 | 4 << 5).unwrap();
        write(&mut chip, CR, ENABLED);
        // Off the edge that clk_peri started from.
        run(&mut chip, 5);
        (chip, host)
    }

    /// A bit of 64 cycles of the 4 MHz crystal.
    const CRYSTAL_BIT: Time = Time::from_us(16);

    /// The changes of GPIO0 from `from` on.
    fn changes(chip: &Standalone, from: Time) -> Vec<(Time, Level)> {
        let history = chip.nets().history(chip.pad("GPIO0").unwrap());
        history.iter().copied().filter(|&(time, _)| time >= from).collect()
    }

    /// Have the host send 0x55 from `start`, in bits of `bit`.
    fn send_at(chip: &mut Standalone, host: DriverId, start: Time, bit: Time) {
        for index in 0..10 {
            let drive = if index % 2 == 0 { Drive::Low } else { Drive::High };
            chip.driver_schedule(host, drive, start + Time::from_ps(index * bit.as_ps()));
        }
    }

    /// The bits on the pin are of `clk_peri`, whose edges need not fall on the
    /// system clock's.
    ///
    /// The introduction of section 4.2: "The UARTCLK is driven from clk_peri",
    /// and section 4.2.3.2.1: the divisor is UARTCLK / (16 × baud rate). At 4
    /// MHz and a divisor of 4 a bit is 16 µs. The character begins 3 to 6
    /// cycles of `clk_peri` after its first edge after the write.
    #[test]
    fn the_bits_on_the_pin_are_timed_by_clk_peri() {
        let (mut chip, _) = enabled_on_the_crystal();
        let written = chip.time_of_cycle(chip.cycles());
        write(&mut chip, DR, 0x55);
        chip.advance_to(written + Time::from_us(200)).unwrap();
        let changes = changes(&chip, written);
        let start = changes[0].0;
        let waited = start - written;
        assert!(waited > Time::from_ns(750) && waited <= Time::from_ns(1750), "{waited}");
        let expected: Vec<_> = (0..10)
            .map(|bit| {
                let level = if bit % 2 == 0 { Level::Low } else { Level::High };
                (start + Time::from_us(16 * bit), level)
            })
            .collect();
        assert_eq!(changes, expected);
        let (sys, off) = (chip.chip.clock(), start + CRYSTAL_BIT);
        assert_ne!(sys.time_of_edge(sys.edge_at_or_after(off)), off, "between two edges of it");
    }

    /// A change of the system clock does not touch a UART whose `clk_peri` has
    /// another source, with a character on its way out and one on its way in.
    ///
    /// Section 4.4.2.3: `clk_peri` "can be detached to maintain constant SPI
    /// frequency if the system clock is varied dynamically".
    #[test]
    fn a_change_of_the_system_clock_does_not_touch_the_bits() {
        let (mut chip, host) = enabled_on_the_crystal();
        let written = chip.time_of_cycle(chip.cycles());
        write(&mut chip, DR, 0x55);
        send_at(&mut chip, host, written + Time::from_us(3), CRYSTAL_BIT);
        chip.advance_to(written + Time::from_us(50)).unwrap();
        // 3.25 MHz, and then 6.5 MHz again.
        chip.write(CLK_SYS_DIV, Size::Word, 2 << 8).unwrap();
        chip.advance_to(written + Time::from_us(100)).unwrap();
        chip.write(CLK_SYS_DIV, Size::Word, 1 << 8).unwrap();
        chip.advance_to(written + Time::from_us(200)).unwrap();
        let changes = changes(&chip, written);
        assert_eq!(changes.len(), 10);
        let bits = changes.windows(2).map(|pair| pair[1].0 - pair[0].0);
        assert!(bits.into_iter().all(|bit| bit == CRYSTAL_BIT), "{changes:?}");
        assert_eq!(read(&mut chip, DR), 0x55);
        assert_eq!(findings(&chip), []);
    }

    /// The UART's clocks can change while it is enabled and idle, and the next
    /// character has the new bits.
    ///
    /// Table 227: CLK_PERI_CTRL "can be changed on-the-fly (except for
    /// auxsrc)".
    #[test]
    fn a_change_of_clk_peri_between_characters_gives_the_next_its_bits() {
        let (mut chip, _) = enabled();
        // clk_peri follows clk_sys, now of 3.25 MHz.
        chip.write(CLK_SYS_DIV, Size::Word, 2 << 8).unwrap();
        chip.write(CLK_PERI_CTRL, Size::Word, 0).unwrap();
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11).unwrap();
        run(&mut chip, 2);
        let start = chip.cycles();
        write(&mut chip, DR, 0xFF);
        run(&mut chip, 11 * BIT);
        assert_eq!(bits_from(&chip, "GPIO0", start), [(0, Level::Low), (BIT, Level::High)]);
        assert_eq!(chip.chip.clock().hz(), 3_250_000);
        assert_eq!(findings(&chip), []);
    }

    /// A change of `clk_peri` with a character on the line is a finding, and
    /// the rest of the character has the new bits.
    ///
    /// Section 4.2.2.3: the baud rate generator's Baud16 comes from UARTCLK, so
    /// the 64 cycles of a bit take twice as long at half the frequency.
    #[test]
    fn a_change_of_clk_peri_in_a_character_is_a_finding() {
        let (mut chip, _) = enabled();
        chip.sim.allow(FindingKind::ClockChanged);
        let written = chip.time_of_cycle(chip.cycles());
        write(&mut chip, DR, 0x55);
        run(&mut chip, BIT + BIT / 2);
        chip.write(CLK_SYS_DIV, Size::Word, 2 << 8).unwrap();
        run(&mut chip, 10 * BIT);
        assert_eq!(findings(&chip), [(FindingKind::ClockChanged, "UART0")]);
        let bits: Vec<_> = changes(&chip, written).into_iter().map(|(time, _)| time).collect();
        let bits: Vec<_> = bits.windows(2).map(|pair| (pair[1] - pair[0]).as_ps() / 1000).collect();
        // 64 cycles of 6.5 MHz are 9.846 µs, and of 3.25 MHz 19.692 µs.
        assert_eq!(bits.len(), 9);
        assert_eq!(bits[0], 9_846, "the start bit, before the change");
        assert!((14_000..16_000).contains(&bits[1]), "the bit it fell into: {bits:?}");
        assert!(bits[2..].iter().all(|bit| (19_691..=19_693).contains(bit)), "{bits:?}");
    }

    /// A character that a reset of the UART ended is none for a change of
    /// `clk_peri` to be a finding of.
    #[test]
    fn a_change_of_clk_peri_after_a_reset_ended_a_character_is_no_finding() {
        let (mut chip, _) = enabled();
        write(&mut chip, DR, 0x55);
        run(&mut chip, BIT);
        // RESETS' RESET, setting: UART0 is bit 22 (table 203).
        chip.write(0x4000_E000, Size::Word, 1 << 22).unwrap();
        chip.write(CLK_PERI_CTRL, Size::Word, 0).unwrap();
        run(&mut chip, BIT);
        assert_eq!(findings(&chip), []);
    }

    /// Put UART0 into reset and out of it.
    fn reset_quickly(chip: &mut Standalone) {
        // RESETS' RESET, setting: UART0 is bit 22 (table 203).
        chip.write(0x4000_E000, Size::Word, 1 << 22).unwrap();
        run(chip, 1);
        release(chip, "UART0");
    }

    /// A reset ends the character that the UART sends: the line marks from then
    /// on.
    ///
    /// Section 2.14.1: a peripheral in reset is as after reset, and the
    /// transmit data is high while the UART is idle (section 4.2.2.6).
    #[test]
    fn a_reset_ends_the_character_on_the_line() {
        let (mut chip, _) = enabled();
        write(&mut chip, DR, 0x55);
        // In the start bit.
        run(&mut chip, BIT / 2);
        let reset = chip.cycles();
        reset_quickly(&mut chip);
        run(&mut chip, 12 * BIT);
        let levels = levels_from(&chip, "GPIO0", reset);
        assert_eq!(levels, [(levels[0].0, Level::High)]);
        assert!(levels[0].0 <= 1, "{levels:?}");
    }

    /// A character that is written after a reset ended another is sent as the
    /// first one was, at once.
    #[test]
    fn a_character_after_a_reset_waits_for_none_before_it() {
        let (mut chip, _) = enabled();
        let sent = |chip: &mut Standalone| {
            let start = chip.cycles();
            write(chip, DR, 0x55);
            run(chip, 11 * BIT);
            levels_from(chip, "GPIO0", start)
        };
        let first = sent(&mut chip);
        write(&mut chip, DR, 0);
        run(&mut chip, BIT / 2);
        reset_quickly(&mut chip);
        for (register, value) in [(IBRD, 4), (LCR_H, FORMAT), (CR, ENABLED)] {
            write(&mut chip, register, value);
        }
        run(&mut chip, 1);
        assert_eq!(sent(&mut chip), first);
    }

    /// A character that the UART received while it was put into reset is lost,
    /// and one after the reset is not.
    #[test]
    fn a_reset_ends_the_character_that_is_received() {
        let (mut chip, host) = enabled();
        // A start bit, that is over before the next character.
        let start = chip.cycles() + 2;
        chip.driver_schedule(host, Drive::Low, chip.time_of_cycle(start));
        chip.driver_schedule(host, Drive::High, chip.time_of_cycle(start + BIT));
        run(&mut chip, BIT + 8);
        reset_quickly(&mut chip);
        for (register, value) in [(IBRD, 4), (LCR_H, FORMAT), (CR, ENABLED)] {
            write(&mut chip, register, value);
        }
        run(&mut chip, 2);
        send(&mut chip, host, 0x5A, true);
        assert_eq!(read(&mut chip, DR), 0x5A);
        assert_eq!(read(&mut chip, FR) & RXFE, RXFE);
    }

    /// Table 81: UART0_IRQ is 20.
    #[test]
    fn a_uart_in_reset_requests_no_interrupt() {
        let (mut chip, _) = enabled();
        write(&mut chip, IMSC, TX);
        // The transmit interrupt comes as the FIFO falls to 4 characters: with
        // the second, as the first left it at once.
        write(&mut chip, IFLS, 0);
        for _ in 0..6 {
            write(&mut chip, DR, 0x55);
        }
        run(&mut chip, 11 * BIT);
        crate::tests::assert_drops_its_interrupt(&mut chip, "UART0", 20);
    }

    /// A character waits while `clk_peri` is stopped, which is a finding, and
    /// goes on once it runs.
    ///
    /// Table 227: ENABLE "Starts and stops the clock generator cleanly".
    #[test]
    fn stopping_clk_peri_in_a_character_is_a_finding() {
        let (mut chip, _) = enabled();
        chip.sim.allow(FindingKind::ClockStopped);
        let start = chip.cycles();
        write(&mut chip, DR, 0xFF);
        run(&mut chip, 20);
        chip.write(CLK_PERI_CTRL, Size::Word, 0).unwrap();
        assert_eq!(findings(&chip), [(FindingKind::ClockStopped, "UART0")]);
        let stopped = chip.cycles();
        run(&mut chip, 1000);
        assert_eq!(read(&mut chip, FR) & BUSY, BUSY);
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11).unwrap();
        let held = chip.cycles() - stopped;
        run(&mut chip, 11 * BIT);
        let levels = bits_from(&chip, "GPIO0", start);
        assert_eq!(levels, [(0, Level::Low), (BIT + held, Level::High)]);
        assert_eq!(read(&mut chip, FR) & BUSY, 0);
        assert_eq!(findings(&chip).len(), 1);
    }

    /// Enabling a UART without `clk_peri` is a finding. Its registers work, and
    /// it sends once `clk_peri` runs.
    ///
    /// The introduction of section 4.2: the registers' clock, "PCLK is driven
    /// from the system clock clk_sys".
    #[test]
    fn a_uart_without_clk_peri_sends_nothing_until_it_runs() {
        let (mut chip, _) = chip();
        chip.sim.allow(FindingKind::ClockStopped);
        chip.write(CLK_PERI_CTRL, Size::Word, 0).unwrap();
        write(&mut chip, IBRD, 4);
        write(&mut chip, LCR_H, FORMAT);
        assert_eq!(findings(&chip), []);
        write(&mut chip, CR, ENABLED);
        assert_eq!(findings(&chip), [(FindingKind::ClockStopped, "UART0")]);
        chip.write(IO_BANK0 + 0x04, Size::Word, F2).unwrap();
        run(&mut chip, 2);
        let start = chip.cycles();
        write(&mut chip, DR, 0xFF);
        run(&mut chip, 1000);
        assert_eq!(read(&mut chip, FR) & (BUSY | TXFE), BUSY);
        assert_eq!(levels_from(&chip, "GPIO0", start), []);
        let runs = chip.cycles();
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11).unwrap();
        run(&mut chip, 11 * BIT);
        let levels = levels_from(&chip, "GPIO0", runs);
        let start = levels[0].0;
        assert!((4..=7).contains(&start), "{start}");
        assert_eq!(levels, [(start, Level::Low), (start + BIT, Level::High)]);
    }

    /// Giving an enabled UART a character to send after `clk_peri` was stopped
    /// is a finding. Stopping it while the UART was idle was none.
    #[test]
    fn a_character_for_a_uart_whose_clk_peri_was_stopped_is_a_finding() {
        let (mut chip, _) = enabled();
        chip.sim.allow(FindingKind::ClockStopped);
        chip.write(CLK_PERI_CTRL, Size::Word, 0).unwrap();
        run(&mut chip, 10);
        assert_eq!(findings(&chip), []);
        write(&mut chip, DR, 0xFF);
        assert_eq!(findings(&chip), [(FindingKind::ClockStopped, "UART0")]);
    }

    /// A character that comes in while `clk_peri` is stopped is lost, which is
    /// a finding, once until the UART takes in a start bit again.
    ///
    /// Section 4.2.3.2.2: the receiver finds a start bit when "the receive
    /// counter, with the clock enabled by Baud16, begins running", and Baud16
    /// comes from UARTCLK (section 4.2.2.3).
    #[test]
    fn a_character_that_comes_in_without_clk_peri_is_a_finding() {
        let (mut chip, host) = enabled();
        chip.sim.allow(FindingKind::ClockStopped);
        chip.write(CLK_PERI_CTRL, Size::Word, 0).unwrap();
        run(&mut chip, 10);
        let start = chip.now();
        send_at(&mut chip, host, start, CRYSTAL_BIT);
        chip.advance_to(start + Time::from_us(200)).unwrap();
        assert_eq!(findings(&chip), [(FindingKind::ClockStopped, "UART0")]);
        assert_eq!(read(&mut chip, FR) & RXFE, RXFE);
        // The next one, in bits of 64 cycles of 6.5 MHz, comes in.
        chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11).unwrap();
        run(&mut chip, 10);
        let start = chip.now();
        send_at(&mut chip, host, start, Time::from_ps(9_846_154));
        chip.advance_to(start + Time::from_us(120)).unwrap();
        assert_eq!(read(&mut chip, DR), 0x55);
        assert_eq!(findings(&chip).len(), 1);
    }

    /// The clocks cannot change to a `clk_peri` too fast for the system clock
    /// while a UART is enabled.
    ///
    /// Section 4.2.3.1: "The frequency of UARTCLK must be no more than 5/3
    /// times faster than the frequency of PCLK". 4 MHz is 2.46 times 1.625 MHz.
    #[test]
    fn a_system_clock_too_slow_for_an_enabled_uart_faults() {
        let (mut chip, _) = enabled_on_the_crystal();
        let fault = PeripheralFault::Unmodelled { what: "a clk_peri of more than 5/3 of clk_sys" };
        let fault = in_u1(ComponentFault::Peripheral { peripheral: "CLOCKS".into(), fault });
        assert_eq!(chip.write(CLK_SYS_DIV, Size::Word, 4 << 8), Err(fault));
        write(&mut chip, CR, 0x300);
        assert_eq!(chip.write(CLK_SYS_DIV, Size::Word, 4 << 8), Ok(()));
    }

    /// The line control and the divisor cannot change while a character is on
    /// the line.
    ///
    /// What the UART does then, the datasheet does not say.
    #[test]
    fn the_line_control_cannot_change_while_a_character_is_on_the_line() {
        let (mut chip, _) = enabled();
        write(&mut chip, DR, 0x55);
        run(&mut chip, 6);
        write(&mut chip, IBRD, 8);
        let what = "a change of the line control or the baud rate while a character is on the line";
        assert_eq!(chip.write(UART0 + LCR_H, Size::Word, FORMAT), Err(unmodelled(what)));
        run(&mut chip, 11 * BIT);
        assert_eq!(chip.write(UART0 + LCR_H, Size::Word, FORMAT), Ok(()));
    }

    /// A break on the receive data faults at the next access.
    ///
    /// Table 447: BE says that "the received data input was held LOW for longer
    /// than a full-word transmission time (defined as start, data, parity and
    /// stop bits)". Breaks have no model.
    #[test]
    fn a_break_on_the_receive_data_is_not_modelled() {
        let (mut chip, host) = enabled();
        send(&mut chip, host, 0, false);
        let what = "a break on the receive data";
        assert_eq!(chip.read(UART0 + FR, Size::Word), Err(unmodelled(what)));
    }

    /// Receive data from a pad with its input disabled is low, and so a break.
    ///
    /// Table 346: IE, bit 6 of a pad's control, is "Input enable". What a
    /// peripheral gets from a pad without it, the datasheet does not say. On an
    /// RP2040 B1 INTOPERI of GPIOx_STATUS is clear then.
    #[test]
    fn receive_data_from_a_pad_with_its_input_disabled_is_low() {
        let (mut chip, _) = enabled();
        chip.write(PADS_BANK0 + 8, Size::Word, 0x16).unwrap();
        run(&mut chip, 11 * BIT);
        let what = "a break on the receive data";
        assert_eq!(chip.read(UART0 + FR, Size::Word), Err(unmodelled(what)));
    }

    /// A UART put into reset stops, and comes out of it with its registers as
    /// after reset.
    ///
    /// Section 2.14.3, table 202: a set bit of RESET "means the peripheral is
    /// in reset". Table 203: UART0 is bit 22.
    #[test]
    fn a_uart_comes_out_of_reset_with_its_reset_values() {
        let (mut chip, host) = enabled();
        send(&mut chip, host, 0x11, true);
        write(&mut chip, IMSC, RT);
        chip.write(0x4000_C000 + 0x2000, Size::Word, 1 << 22).unwrap();
        release(&mut chip, "UART0");
        for (register, value) in
            [(FR, MODEM | TXFE | RXFE), (CR, 0x300), (LCR_H, 0), (IMSC, 0), (RIS, 0)]
        {
            assert_eq!(read(&mut chip, register), value, "{register:#x}");
        }
        // The clocks can change again.
        assert_eq!(chip.write(CLK_PERI_CTRL, Size::Word, 0), Ok(()));
    }

    const DMA: u32 = 0x5000_0000;
    const SRAM: u32 = 0x2000_0000;
    const FROM: u32 = SRAM + 0x1000;
    const TO: u32 = SRAM + 0x2000;
    /// The TRANS_COUNT of DMA channel 0 (table 119).
    const TRANS_COUNT: u32 = DMA + 0x08;
    /// CTRL: INCR_READ and INCR_WRITE (table 125).
    const INCR_READ: u32 = 1 << 4;
    const INCR_WRITE: u32 = 1 << 5;
    // UARTDMACR (table 460).
    const DMAONERR: u32 = 1 << 2;
    const TXDMAE: u32 = 1 << 1;
    const RXDMAE: u32 = 1 << 0;
    /// DREQ_UART0_TX and DREQ_UART0_RX (table 120).
    const DREQ_UART0_TX: u32 = 20;
    const DREQ_UART0_RX: u32 = 21;

    /// Start DMA channel `channel` to transfer `count` bytes from `from` to
    /// `to`, paced by `dreq` and with `incr` in CTRL, chaining to nothing.
    fn dma(
        chip: &mut Standalone,
        channel: u32,
        (from, to): (u32, u32),
        count: u32,
        (dreq, incr): (u32, u32),
    ) {
        let base = DMA + 0x40 * channel;
        let ctrl = 1 | incr | channel << 11 | dreq << 15;
        for (register, value) in [(0x00, from), (0x04, to), (0x08, count), (0x0C, ctrl)] {
            chip.write(base + register, Size::Word, value).unwrap();
        }
    }

    fn transfers_left(chip: &mut Standalone) -> u32 {
        chip.read(TRANS_COUNT, Size::Word).unwrap()
    }

    /// The DMA sends from SRAM and receives into it, more characters than the
    /// FIFOs hold, paced by the DREQs of each UART, here from a board that
    /// wires TX to RX.
    ///
    /// Table 120: DREQ_UART0_TX is 20, DREQ_UART0_RX 21, DREQ_UART1_TX 22 and
    /// DREQ_UART1_RX 23. Section 4.2.5: UARTTXDMASREQ "is asserted when there
    /// is at least one empty location in the transmit FIFO", and UARTRXDMASREQ
    /// "when the receive FIFO contains at least one character".
    #[test]
    fn the_dma_sends_and_receives_through_the_dreqs() {
        for (uart, tx, rx, dreq) in [(UART0, 0, 1, 20), (UART1, 4, 5, 22)] {
            let mut sim = Sim::new();
            let rails = sim.supply_add("VCC", "GND", 3.3);
            let wire = sim.net_add("LOOP");
            let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
            let id = Mcu::builder("U1", config(&rom))
                .pad(["GPIO0", "GPIO4"][tx / 4], wire)
                .pad(["GPIO1", "GPIO5"][tx / 4], wire)
                .rails(rails)
                .build(&mut sim)
                .unwrap();
            let mut chip = Standalone { sim, id, rails };
            chip.write(CLK_PERI_CTRL, Size::Word, 1 << 11).unwrap();
            for name in ["UART0", "UART1", "IO_BANK0", "PADS_BANK0", "DMA"] {
                release(&mut chip, name);
            }
            run(&mut chip, 1);
            for pin in [tx as u32, rx] {
                chip.write(IO_BANK0 + 8 * pin + 4, Size::Word, F2).unwrap();
            }
            let setup = [(IBRD, 4), (LCR_H, FORMAT), (DMACR, TXDMAE | RXDMAE), (CR, ENABLED)];
            for (register, value) in setup {
                chip.write(uart + register, Size::Word, value).unwrap();
            }
            run(&mut chip, 1);
            let data: Vec<u32> = (0..40).map(|index| (0x31 * index) & 0xFF).collect();
            for (addr, &byte) in (FROM..).zip(&data) {
                chip.write(addr, Size::Byte, byte).unwrap();
            }
            dma(&mut chip, 1, (uart + DR, TO), 40, (dreq + 1, INCR_WRITE));
            dma(&mut chip, 0, (FROM, uart + DR), 40, (dreq, INCR_READ));
            run(&mut chip, 40 * 10 * BIT + BIT);
            let received: Vec<u32> =
                (TO..).take(40).map(|addr| chip.read(addr, Size::Byte).unwrap()).collect();
            assert_eq!(received, data);
            assert_eq!(chip.read(uart + RIS, Size::Word).unwrap() & (OE | FE), 0);
        }
    }

    /// The DMA fills the transmit FIFO and no more: 32 characters, and the
    /// one that is being sent.
    ///
    /// Section 4.2.1: the FIFOs enable "up to 32-bytes to be stored
    /// independently in both transmit and receive modes". Section 2.5.3.2:
    /// "the DMA attempts to keep as many transfers in flight as the peripheral
    /// has capacity for".
    #[test]
    fn the_dma_fills_the_transmit_fifo_and_no_more() {
        let (mut chip, _) = enabled();
        release(&mut chip, "DMA");
        write(&mut chip, DMACR, TXDMAE);
        dma(&mut chip, 0, (FROM, UART0 + DR), 60, (DREQ_UART0_TX, INCR_READ));
        run(&mut chip, 5 * BIT);
        assert_eq!(transfers_left(&mut chip), 60 - 33);
        assert_eq!(read(&mut chip, FR) & TXFF, TXFF);
        run(&mut chip, 10 * BIT);
        assert_eq!(transfers_left(&mut chip), 60 - 34);
    }

    /// The DREQs request nothing while the UART is disabled or its DMA for the
    /// FIFO is.
    ///
    /// Section 4.2.5: "All request signals are deasserted if the UART is
    /// disabled or the relevant DMA enable bit, TXDMAE or RXDMAE, in the DMA
    /// Control Register, UARTDMACR, is cleared." Table 460: TXDMAE is bit 1.
    #[test]
    fn the_dreqs_request_only_with_the_uart_and_its_dma_enabled() {
        let (mut chip, _) = enabled();
        release(&mut chip, "DMA");
        dma(&mut chip, 0, (FROM, UART0 + DR), 4, (DREQ_UART0_TX, INCR_READ));
        write(&mut chip, DMACR, RXDMAE);
        run(&mut chip, 10);
        assert_eq!(transfers_left(&mut chip), 4, "its DMA disabled");
        write(&mut chip, CR, 0x300);
        write(&mut chip, DMACR, TXDMAE);
        run(&mut chip, 10);
        assert_eq!(transfers_left(&mut chip), 4, "the UART disabled");
        write(&mut chip, CR, ENABLED);
        run(&mut chip, 20);
        assert_eq!(transfers_left(&mut chip), 0, "both enabled");
    }

    /// With DMAONERR the receive DREQ requests nothing while the error
    /// interrupt is asserted, and without it the DMA goes on.
    ///
    /// Table 460, DMAONERR: "If this bit is set to 1, the DMA receive request
    /// outputs, UARTRXDMASREQ or UARTRXDMABREQ, are disabled when the UART
    /// error interrupt is asserted." Section 4.2.6: "Setting the appropriate
    /// mask bit HIGH enables the interrupt."
    #[test]
    fn dmaonerr_stops_the_receive_dreq_while_the_error_interrupt_is_asserted() {
        for (dmacr, imsc, left) in
            [(RXDMAE | DMAONERR, FE, 4), (RXDMAE | DMAONERR, 0, 3), (RXDMAE, FE, 3)]
        {
            let (mut chip, host) = enabled();
            release(&mut chip, "DMA");
            write(&mut chip, DMACR, dmacr);
            write(&mut chip, IMSC, imsc);
            dma(&mut chip, 0, (UART0 + DR, TO), 4, (DREQ_UART0_RX, INCR_WRITE));
            // A framing error.
            send(&mut chip, host, 0x55, false);
            run(&mut chip, 10);
            assert_eq!(transfers_left(&mut chip), left, "{dmacr:#x} {imsc:#x}");
            write(&mut chip, ICR, FE);
            run(&mut chip, 10);
            assert_eq!(transfers_left(&mut chip), 3, "the interrupt cleared");
        }
    }

    /// UARTDMACR reads as written, and as 0 after the UART was in reset, which
    /// ends its requests.
    ///
    /// Table 460: DMAONERR, TXDMAE and RXDMAE are bits 2 to 0, read-write, and
    /// the rest is reserved.
    #[test]
    fn uartdmacr_reads_as_written_until_a_reset() {
        let (mut chip, _) = enabled();
        release(&mut chip, "DMA");
        write(&mut chip, DMACR, 0xFFFF_FFFF);
        assert_eq!(read(&mut chip, DMACR), 7);
        chip.write(0x4000_C000 + 0x2000, Size::Word, 1 << 22).unwrap();
        dma(&mut chip, 0, (FROM, UART0 + DR), 4, (DREQ_UART0_TX, INCR_READ));
        run(&mut chip, 10);
        assert_eq!(transfers_left(&mut chip), 4, "no request while in reset");
        release(&mut chip, "UART0");
        assert_eq!(read(&mut chip, DMACR), 0);
    }

    /// A core's access to a FIFO whose DREQ paces a busy DMA channel faults.
    ///
    /// Section 2.5.3.2: "the user must not access a FIFO which is currently
    /// being serviced by the DMA."
    #[test]
    fn a_cores_access_to_a_fifo_the_dma_serves_is_not_modelled() {
        // Wait for a word at the start of SRAM, and write it to the address
        // it gives.
        let mut chip = crate::tests::chip_running(&crate::tests::code(microsim_asm::thumb_asm!(
            "
                ldr r0, 2f
            1:  ldr r1, [r0]
                cmp r1, #0
                beq 1b
                str r1, [r1]
                b .
                .p2align 2
            2:  .word 0x20000000
            "
        )));
        for name in ["DMA", "UART0"] {
            release(&mut chip, name);
        }
        dma(&mut chip, 0, (FROM, UART0 + DR), 4, (DREQ_UART0_TX, INCR_READ));
        chip.write(SRAM, Size::Word, UART0 + DR).unwrap();
        let at = chip.cycles();
        let stopped = chip.advance_to(chip.time_of_cycle(at + 20));
        let what = "a core's access to a UART FIFO that the DMA serves";
        assert_eq!(stopped, Err(unmodelled(what)));
    }
}
