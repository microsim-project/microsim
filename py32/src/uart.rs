//! The UART of the PY32F032: PY32F032 Reference Manual (Chinese) V0.3 ("RM")
//! chapter 28.
//!
//! The PY32L090's two are the same: PY32L090 Reference Manual (Chinese) V0.2
//! chapter 31, whose sections have the same numbers after the chapter's.
//!
//! It is no USART. Its registers, flags and formats are its own: 5 to 9 data
//! bits, a parity bit that may be fixed, and 1, 1.5 or 2 stop bits. It has no
//! enable bit either. With UART_BRR other than 0 it sends what UART_DR gets,
//! and receives.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and a transmitter and a receiver run side by side. Its pins
//! are the signals `<name>_TX` and `<name>_RX`, which SWAP exchanges.
//!
//! # Timing model
//!
//! A bit lasts 16 × UART_BRR + UART_BRRF cycles of PCLK (sections 28.4.3 and
//! 28.6.9).
//!
//! Transmitter: TX is high while there is nothing to send. A frame starts at
//! the edge that writes UART_DR if none is being sent, and TDRE stays set. Data
//! written during a frame waits, with TDRE clear, until that one ends. The next
//! frame follows at once. TXE is set at the end of the last stop bit with
//! nothing waiting. Data written while TDRE is clear takes the place of the
//! data that waits (section 28.6.1). SBK holds TX low, whatever is being sent.
//!
//! Receiver: it starts at the first edge that sees RX low after high, and
//! samples each bit once, in its middle (section 28.4.1). A start bit that is
//! high there is none. It only checks the first stop bit, at whose sample the
//! data reaches UART_DR and the flags rise. A frame that is low throughout, the
//! stop bit too, is a break, which sets BRI and FE. Data that was not read is
//! overwritten, and sets ORE.
// TODO: measure on hardware: how long after a write to UART_DR the start bit
// begins, and TDRE rises. How long the transmitter idles between frames "in
// some configurations" (section 28.4.1), and which those are. When BRI rises:
// the manual has RX low for longer than the whole frame, half a bit after the
// stop bit's sample. What the "debouncing" of a start bit filters out.
//!
//! With M_E a word has nine bits, the highest of which marks an address
//! (section 28.4.2). With TX_MODE clear the transmitter makes that bit itself:
//! UART_DR's data goes without it, and SEND_ADDR sends UART_TAR with it, ahead
//! of data that waits. With ADDR_MATCH the receiver drops what follows an
//! address other than UART_RAR's, and that address. An address with an error,
//! and a break, it takes in any case (figure 28-7).
//!
//! Writing UART_CR1 while BUSY is set leaves its M, STOP, PCE, PS and SP as
//! they are, and sets BUSY_ERR, whose interrupt is enabled after a reset.
//!
//! Stop mode stops the UART's clock. A frame that it sends then goes on after
//! it, and what RX does meanwhile is lost.
//!
//! Not modelled, and a fault:
//!
//! - DMA_SOFT_ACK. The manual does not say when the requests come back.
//! - sending within 8 cycles of PCLK after setting UART_BRR, which has to be
//!   waited for (section 28.6.2). The receiver starts to listen after them.
//! - changing UART_BRR, UART_BRRF, MSBFIRST, SWAP, M_E or ADDR_MATCH during a
//!   frame, and UART_RAR while one is received
//! - clearing SEND_ADDR before the address was sent
//! - Stop mode while a frame is received

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time, first, join};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::apb::Word;
use microsim_stm32::clocks::Apb;
use microsim_stm32::dmamux::Requests;
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

pub mod reg {
    pub const DR: u32 = 0x00;
    pub const BRR: u32 = 0x04;
    pub const SR: u32 = 0x10;
    pub const CR1: u32 = 0x14;
    pub const CR2: u32 = 0x18;
    pub const CR3: u32 = 0x1C;
    pub const RAR: u32 = 0x20;
    pub const TAR: u32 = 0x24;
    pub const BRRF: u32 = 0x28;
}

// UART_SR, section 28.6.3.
pub const RXNE: u32 = 1 << 0;
pub const ORE: u32 = 1 << 1;
pub const PE: u32 = 1 << 2;
pub const FE: u32 = 1 << 3;
pub const BRI: u32 = 1 << 4;
pub const TDRE: u32 = 1 << 5;
pub const TXE: u32 = 1 << 6;
pub const ADDR_RCVD: u32 = 1 << 8;
pub const BUSY: u32 = 1 << 9;
pub const BUSY_ERR: u32 = 1 << 10;
/// The flags that writing 1 clears.
const CLEARABLE: u32 = ORE | PE | FE | BRI | ADDR_RCVD | BUSY_ERR;

// UART_CR1, section 28.6.4.
pub const M: u32 = 0b11;
pub const STOP: u32 = 1 << 2;
pub const PCE: u32 = 1 << 3;
pub const PS: u32 = 1 << 4;
pub const SP: u32 = 1 << 5;
pub const SBK: u32 = 1 << 6;
pub const SWAP: u32 = 1 << 8;
pub const MSBFIRST: u32 = 1 << 9;
/// The bits that can only be written while BUSY is clear.
const FORMAT: u32 = M | STOP | PCE | PS | SP;

// UART_CR2, section 28.6.5.
pub const RXNEIE: u32 = 1 << 0;
pub const TDREIE: u32 = 1 << 1;
pub const LSIE: u32 = 1 << 2;
pub const BUSYERRIE: u32 = 1 << 3;
pub const TXEIE: u32 = 1 << 4;

// UART_CR3, section 28.6.6.
pub const M_E: u32 = 1 << 0;
pub const ADDR_MATCH: u32 = 1 << 1;
pub const SEND_ADDR: u32 = 1 << 2;
pub const TX_MODE: u32 = 1 << 3;
pub const DMAR: u32 = 1 << 4;
pub const DMAT: u32 = 1 << 5;
pub const DMA_SOFT_ACK: u32 = 1 << 6;

/// The ninth bit of a word, which marks an address.
const ADDRESS: u16 = 1 << 8;

/// Cycles of PCLK that UART_BRR takes: section 28.6.2.
const BRR_SETTLES: u64 = 8;

/// The characteristics of the drivers on nets inside the chip, whose values do
/// not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The registers of the UART.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE | TDRE) },
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(BUSYERRIE) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "RAR", offset: reg::RAR, reset: Some(0) },
    ModelledRegister { name: "TAR", offset: reg::TAR, reset: Some(0) },
    ModelledRegister { name: "BRRF", offset: reg::BRRF, reset: Some(0) },
];

/// Its signals, each of which SWAP makes the other.
pub const SIGNALS: &[(&str, Direction)] = &[("TX", Direction::Both), ("RX", Direction::Both)];

/// Add the UART, with its signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let pins = ["TX", "RX"].map(|signal| {
        let signal = format!("{name}_{signal}");
        let output = cx.signal(&signal);
        Pin {
            output: cx.sim.driver_add(output, INTERNAL),
            input: cx.signal(&input_signal(&signal)),
        }
    });
    let now = cx.sim.now();
    cx.sim.nets_mut().drive(pins[0].output, Drive::High, now);
    let &[irq] = description.interrupts.as_slice() else { panic!("a UART has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        told: Hold::Idle,
        irq,
        pins,
        requests: Requests::add(name, cx),
        apb_divider: 1,
        brr: 0,
        brrf: 0,
        sr: TXE | TDRE,
        cr1: 0,
        cr2: BUSYERRIE,
        cr3: 0,
        rar: 0,
        tar: 0,
        rdr: 0,
        tdr: None,
        line: true,
        sending: false,
        starting: false,
        receiving: false,
        matched: false,
        ready_at: 0,
        search_from: 0,
        raised_at: [0; 11],
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

async fn behaviour(cx: Cx<Regs>) {
    join(transmit(&cx), receive(&cx)).await;
}

async fn transmit(cx: &Cx<Regs>) {
    loop {
        while !cx.regs(|regs| regs.has_work()) {
            cx.written().await;
        }
        let now = cx.now();
        let (bits, frame) = cx.regs(|regs| regs.frame_load(now));
        cx.access(Regs::outputs_drive);
        let end = |halves: u64| cx.until(now + frame.halves(halves));
        for (index, high) in (0..).zip(bits) {
            cx.access(|regs, bus| regs.line_set(high, bus));
            end(2 * (index + 1)).await;
        }
        cx.access(|regs, bus| regs.line_set(true, bus));
        end(2 * frame.bits_before_stop() + frame.stop_halves).await;
        let now = cx.now();
        cx.regs(|regs| regs.frame_sent(now));
        cx.access(Regs::outputs_drive);
    }
}

async fn receive(cx: &Cx<Regs>) {
    loop {
        // Find a falling edge since the receiver started looking.
        let (rx, start) = loop {
            let rx = cx.regs(|regs| regs.rx());
            let now = cx.now();
            let found = cx.nets(|nets, clock| {
                cx.regs(|regs| regs.start_edge(nets, clock, clock.time_of_edge(now)))
            });
            if let Some(start) = found {
                break (rx, start);
            }
            first([cx.changed(rx), cx.written()]).await;
        };
        let frame = cx.regs(|regs| {
            regs.starting = true;
            regs.frame()
        });
        let at = |bit: u64| start + frame.halves(2 * bit + 1);
        cx.access(Regs::outputs_drive);
        cx.until(at(0)).await;
        let is_start = !level_at(cx, rx, at(0));
        // The format may have changed since the edge, but not the bits' length.
        let frame = cx.regs(|regs| {
            regs.starting = false;
            regs.receiving = is_start;
            regs.search_from = at(0);
            regs.frame()
        });
        cx.access(Regs::outputs_drive);
        if !is_start {
            continue;
        }
        let stop_bit = frame.bits_before_stop();
        let mut bits = Vec::new();
        for bit in 1..=stop_bit {
            cx.until(at(bit)).await;
            bits.push(level_at(cx, rx, at(bit)));
        }
        let now = cx.now();
        cx.regs(|regs| {
            regs.receiving = false;
            regs.search_from = at(stop_bit);
            regs.receive(&bits, frame, now);
        });
        cx.access(Regs::outputs_drive);
    }
}

/// Whether RX was high just before `cycle`. A line that floats, or whose level
/// nobody knows, reads as low, and is a finding.
fn level_at(cx: &Cx<Regs>, rx: NetId, cycle: u64) -> bool {
    let (time, level) = cx.nets(|nets, clock| {
        let time = clock.time_of_edge(cycle);
        (time, nets.level_before(rx, time))
    });
    if let Some(finding) = Finding::unclear_input(level, rx, time, "a UART receiver") {
        cx.report(finding);
    }
    level == Level::High
}

/// The format of a frame and its timing.
#[derive(Clone, Copy)]
struct Frame {
    /// Cycles of PCLK in a bit.
    bit: u64,
    /// Cycles of HCLK in one of PCLK.
    apb_divider: u64,
    data_bits: u64,
    has_parity: bool,
    /// Halves of a bit that the stop bits last.
    stop_halves: u64,
    msb_first: bool,
}

impl Frame {
    /// The cycles of HCLK that `count` halves of a bit take.
    fn halves(self, count: u64) -> u64 {
        count * self.bit / 2 * self.apb_divider
    }

    /// The bits before the stop bits, the start bit among them.
    fn bits_before_stop(self) -> u64 {
        1 + self.data_bits + u64::from(self.has_parity)
    }

    /// The place of a word's bit `index` on the line, or of the line's in the
    /// word: MSBFIRST turns the whole word round (section 28.4.2).
    fn place(self, index: u64) -> u64 {
        if self.msb_first { self.data_bits - 1 - index } else { index }
    }
}

/// A pin of the UART: what drives it, and what the port reads from it.
#[derive(Clone, Copy)]
struct Pin {
    output: DriverId,
    input: NetId,
}

/// The registers and flags.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was last told.
    told: Hold,
    irq: u32,
    /// TX and RX, as the ports know them.
    pins: [Pin; 2],
    requests: Requests,
    /// Cycles of HCLK in one of PCLK, which stays while UART_BRR is not 0.
    apb_divider: u64,
    brr: u32,
    brrf: u32,
    /// UART_SR without BUSY.
    sr: u32,
    cr1: u32,
    cr2: u32,
    cr3: u32,
    rar: u32,
    tar: u32,
    rdr: u16,
    /// The data that waits while TDRE is clear.
    tdr: Option<u16>,
    /// What the transmitter puts on TX, high or low, without SBK.
    line: bool,
    /// A frame is being sent.
    sending: bool,
    /// RX fell, less than half a bit ago.
    starting: bool,
    /// A frame is being received, from the middle of its start bit on.
    receiving: bool,
    /// The last address was UART_RAR's.
    matched: bool,
    /// The cycle from which UART_BRR has settled.
    ready_at: u64,
    /// The receiver looks for a falling edge from this cycle on.
    search_from: u64,
    /// The cycle at which each flag of UART_SR was last set.
    raised_at: [u64; 11],
}

fn unmodelled(what: &'static str) -> PeripheralFault {
    PeripheralFault::Unmodelled { what }
}

impl Regs {
    fn raise(&mut self, flag: u32, cycle: u64) {
        self.sr |= flag;
        self.raised_at[flag.trailing_zeros() as usize] = cycle;
    }

    /// The pins of TX and RX, as SWAP has them.
    fn lines(&self) -> [Pin; 2] {
        let [tx, rx] = self.pins;
        if self.cr1 & SWAP != 0 { [rx, tx] } else { [tx, rx] }
    }

    fn rx(&self) -> NetId {
        self.lines()[1].input
    }

    /// Put a level on TX, which SBK holds low.
    fn line_set(&mut self, high: bool, cx: &mut BusCx) {
        self.line = high;
        let is_high = high && self.cr1 & SBK == 0;
        cx.drive(self.lines()[0].output, if is_high { Drive::High } else { Drive::Low });
    }

    fn frame(&self) -> Frame {
        let data_bits = if self.cr3 & M_E != 0 { 9 } else { 5 + u64::from(self.cr1 & M) };
        Frame {
            bit: u64::from(16 * self.brr + self.brrf),
            apb_divider: self.apb_divider,
            data_bits,
            has_parity: self.cr1 & PCE != 0,
            stop_halves: match (self.cr1 & STOP != 0, data_bits) {
                (false, _) => 2,
                (true, 5) => 3,
                (true, _) => 4,
            },
            msb_first: self.cr1 & MSBFIRST != 0,
        }
    }

    /// The parity bit of `word`: that makes the ones even with PS, and odd
    /// without. With SP it is low with PS, and high without.
    fn parity_of(&self, word: u16) -> bool {
        let even = self.cr1 & PS != 0;
        if self.cr1 & SP != 0 { !even } else { (word.count_ones() % 2 == 1) == even }
    }

    // ---- the transmitter ----

    /// UART_TAR is to be sent: SEND_ADDR, where that applies.
    fn has_address(&self) -> bool {
        self.cr3 & (M_E | TX_MODE | SEND_ADDR) == M_E | SEND_ADDR
    }

    /// Whether there is a frame to send.
    fn has_work(&self) -> bool {
        self.brr != 0 && (self.has_address() || self.tdr.is_some())
    }

    /// Take the next frame to send, whose bits before the stop bits these are.
    fn frame_load(&mut self, cycle: u64) -> (Vec<bool>, Frame) {
        let frame = self.frame();
        let word = if self.has_address() {
            self.cr3 &= !SEND_ADDR;
            ADDRESS | self.tar as u16
        } else {
            let data = self.tdr.take().expect("there is a frame to send");
            self.raise(TDRE, cycle);
            // Table 28-1.
            if self.cr3 & (M_E | TX_MODE) == M_E { data & 0xFF } else { data }
        };
        let word = word & ((1 << frame.data_bits) - 1);
        self.sending = true;
        self.sr &= !TXE;
        let mut bits = vec![false];
        bits.extend((0..frame.data_bits).map(|index| word >> frame.place(index) & 1 != 0));
        bits.extend(frame.has_parity.then(|| self.parity_of(word)));
        (bits, frame)
    }

    /// The last stop bit of a frame has ended.
    fn frame_sent(&mut self, cycle: u64) {
        self.sending = false;
        if !self.has_work() {
            self.raise(TXE, cycle);
        }
    }

    // ---- the receiver ----

    /// The first edge that saw RX low after high, by `now`, if the receiver
    /// looked for one then.
    fn start_edge(&self, nets: &Nets, clock: &Clock, now: Time) -> Option<u64> {
        if self.brr == 0 {
            return None;
        }
        let last = nets.changes_in(self.rx(), ..=now).next_back()?;
        let edge = clock.edge_at_or_after(last.time + Time::from_ps(1));
        let fell = (last.from, last.to) == (Level::High, Level::Low);
        // While the clock is stopped, RX can rise and fall between two edges,
        // which both see it low.
        let before = || nets.level_before(self.rx(), clock.time_of_edge(edge.saturating_sub(1)));
        (fell && edge >= self.search_from && before() == Level::High).then_some(edge)
    }

    /// Take the bits of a frame after its start bit, up to the first stop bit.
    fn receive(&mut self, bits: &[bool], frame: Frame, cycle: u64) {
        let is_break = !bits.contains(&true);
        let word = (0..frame.data_bits)
            .zip(bits)
            .fold(0, |word, (index, &high)| word | u16::from(high) << frame.place(index));
        let parity = frame.has_parity.then(|| bits[frame.data_bits as usize]);
        let parity_error = parity.is_some_and(|parity| parity != self.parity_of(word));
        let frame_error = bits.last() == Some(&false);
        let is_address = self.cr3 & M_E != 0 && word & ADDRESS != 0;
        if self.cr3 & (M_E | ADDR_MATCH) == M_E | ADDR_MATCH && !is_break {
            // Figure 28-7.
            if is_address {
                self.matched = u32::from(word & 0xFF) == self.rar;
            }
            if !self.matched && !(is_address && (parity_error || frame_error)) {
                return;
            }
        }
        if self.sr & RXNE != 0 {
            self.raise(ORE, cycle);
        }
        self.rdr = word;
        for (flag, is_set) in [
            (RXNE, true),
            (PE, parity_error),
            (FE, frame_error),
            (BRI, is_break),
            (ADDR_RCVD, is_address),
        ] {
            if is_set {
                self.raise(flag, cycle);
            }
        }
    }

    // ---- registers ----

    /// Section 28.6.3: BUSY, for a frame on either line, data to send with a
    /// baud rate, and data to read.
    fn is_busy(&self) -> bool {
        self.sending || self.receiving || self.sr & RXNE != 0 || self.brr != 0 && self.tdr.is_some()
    }

    /// Refuse a change of what the frames on the lines depend on.
    fn between_frames(&self, changes: bool, what: &'static str) -> Result<(), PeripheralFault> {
        if changes && (self.sending || self.starting || self.receiving) {
            return Err(unmodelled(what));
        }
        Ok(())
    }

    /// Refuse to send before UART_BRR has settled.
    fn settled_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.brr != 0 && cx.cycle < self.ready_at {
            return Err(unmodelled(
                "sending within 8 cycles of PCLK after setting UART_BRR (RM section 28.6.2)",
            ));
        }
        Ok(())
    }

    fn brr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let old = std::mem::replace(&mut self.brr, value);
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        if (old != 0) != (value != 0) {
            clocks.pclk_hold(value != 0);
        }
        self.apb_divider = clocks.divider(Apb::One);
        self.ready_at = cx.cycle + BRR_SETTLES * self.apb_divider;
        self.search_from = self.search_from.max(self.ready_at);
        Ok(())
    }

    fn cr1_write(&mut self, mut value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(FORMAT | SBK | SWAP | MSBFIRST) != 0 {
            return Err(unmodelled("a reserved bit of UART_CR1"));
        }
        if self.is_busy() {
            self.raise(BUSY_ERR, cx.cycle);
            value = value & !FORMAT | self.cr1 & FORMAT;
        }
        let changed = self.cr1 ^ value;
        self.between_frames(
            changed & (MSBFIRST | SWAP) != 0,
            "changing UART_CR1's MSBFIRST or SWAP during a frame",
        )?;
        if changed & SWAP != 0 {
            cx.drive(self.lines()[0].output, Drive::HighZ);
            self.search_from = self.search_from.max(cx.cycle);
        }
        self.cr1 = value;
        self.line_set(self.line, cx);
        Ok(())
    }

    fn cr3_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if value & !0x7F != 0 {
            return Err(unmodelled("a reserved bit of UART_CR3"));
        }
        if value & DMA_SOFT_ACK != 0 {
            return Err(unmodelled("DMA_SOFT_ACK in UART_CR3"));
        }
        let changed = self.cr3 ^ value;
        self.between_frames(
            changed & (M_E | ADDR_MATCH) != 0,
            "changing UART_CR3's M_E or ADDR_MATCH during a frame",
        )?;
        if self.has_address() && value & SEND_ADDR == 0 {
            // Section 28.6.6: "The user should not program this bit to 0".
            return Err(unmodelled("clearing UART_CR3's SEND_ADDR before the address was sent"));
        }
        if changed & ADDR_MATCH != 0 {
            self.matched = false;
        }
        let old = std::mem::replace(&mut self.cr3, value);
        if self.has_address()
            && let Err(fault) = self.settled_check(cx)
        {
            self.cr3 = old;
            return Err(fault);
        }
        Ok(())
    }

    fn register_read(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::DR => {
                self.sr &= !RXNE;
                u32::from(self.rdr)
            }
            reg::BRR => self.brr,
            reg::SR => self.sr | if self.is_busy() { BUSY } else { 0 },
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::CR3 => self.cr3,
            reg::RAR => self.rar,
            reg::TAR => self.tar,
            reg::BRRF => self.brrf,
            _ => return Err(self.names.no_model(offset)),
        })
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::DR => {
                self.settled_check(cx)?;
                self.sr &= !(TDRE | TXE);
                self.tdr = Some(value as u16 & 0x1FF);
            }
            reg::BRR if value & 0xFFFF != self.brr => {
                self.between_frames(true, "changing UART_BRR during a frame")?;
                self.brr_write(value & 0xFFFF, cx)?;
            }
            reg::BRR => {}
            reg::BRRF => {
                let value = value & 0xF;
                self.between_frames(value != self.brrf, "changing UART_BRRF during a frame")?;
                self.brrf = value;
            }
            reg::SR => self.sr &= !(value & CLEARABLE),
            reg::CR1 => self.cr1_write(value, cx)?,
            reg::CR2 => {
                if value & !0x1F != 0 {
                    return Err(unmodelled("a reserved bit of UART_CR2"));
                }
                self.cr2 = value;
            }
            reg::CR3 => self.cr3_write(value, cx)?,
            reg::RAR => {
                let value = value & 0xFF;
                if value != self.rar && (self.starting || self.receiving) {
                    // Section 28.6.7: "the user must not change this register
                    // while any reception is in progress".
                    return Err(unmodelled("changing UART_RAR while a frame is received"));
                }
                self.rar = value;
            }
            reg::TAR => self.tar = value & 0xFF,
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// Drive the DMA requests that changed, TDRE with DMAT and RXNE with DMAR,
    /// and tell the gate what closing it would do now.
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        let requested = |flag: u32, enable: u32| self.sr & flag != 0 && self.cr3 & enable != 0;
        let levels = [requested(TDRE, DMAT), requested(RXNE, DMAR)];
        for (driver, drive) in self.requests.changes(levels) {
            cx.drive(driver, drive);
        }
        let hold = if !(self.sending || self.has_work() || self.starting || self.receiving) {
            Hold::Idle
        } else if self.apb_divider > 1 {
            Hold::Unstoppable("stopping the clock of a UART at work with an APB prescaler above 1")
        } else {
            Hold::Working("a UART")
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    fn clock_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.gate.is_on(cx) {
            Ok(())
        } else {
            Err(unmodelled("a UART with its clock disabled in RCC"))
        }
    }
}

/// Each access drives the DMA requests that it changes. A byte or half-word
/// access is the word that the APB bridge makes of it.
impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.clock_check(cx)?;
        let word = Word::of(addr, size);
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
        self.clock_check(cx)?;
        let word = Word::of(addr, size);
        let value = word.written_but(value, 0xFFFF_0000);
        self.register_write(word.addr - self.base, value, cx)?;
        self.outputs_drive(cx);
        Ok(())
    }
}

impl Registers for Regs {
    /// The interrupt, as figure 28-8 has it.
    fn interrupts(&self, cycle: u64) -> u64 {
        let line_status = self.cr2 & LSIE != 0;
        let requested = [
            (RXNE, self.cr2 & RXNEIE != 0),
            (TDRE, self.cr2 & TDREIE != 0),
            (TXE, self.cr2 & TXEIE != 0),
            (BUSY_ERR, self.cr2 & BUSYERRIE != 0),
            (ORE, line_status),
            (PE, line_status),
            (FE, line_status),
            (BRI, line_status),
            (ADDR_RCVD, line_status),
        ]
        .iter()
        .any(|&(flag, enabled)| {
            enabled && self.sr & flag != 0 && self.raised_at[flag.trailing_zeros() as usize] < cycle
        });
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && (self.starting || self.receiving) {
            return Err(unmodelled(
                "Stop mode during a frame that the UART receives, whose clock it stops",
            ));
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        if self.brr != 0 {
            shared.clocks.pclk_hold(false);
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
