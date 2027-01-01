//! The UARTs. TRM 1.4 chapter 26.
//!
//! The transmitter and the receiver are in [`mod@line`]. Both count the cycles
//! of the core clock, one of three sources behind a divider, and a bit is
//! CLKDIV of them and FRAG sixteenths (section 26.4.3.1). The pins follow at
//! the edges of the CPU's clock, without an error that adds up.
//!
//! A register that the core clock's side reads takes effect when software
//! writes UART_REG_UPDATE, or at once with UART_UPDATE_CTRL set (section
//! 26.5.1.1).
// TODO: measure on hardware how long a synchronisation takes, which is here
// until the next edge of the core clock, and whether UART_UPDATE_CTRL has the
// registers synchronised by themselves. Firmware that leaves it set after a
// reset relies on that.
//!
//! # Where the sources disagree
//!
//! - RXFIFO_FULL comes with as many bytes as RXFIFO_FULL_THRHD. Section 26.4.2
//!   has it with more. esp-hal's `read_exact_async` waits for it with the
//!   threshold at the number of bytes that it wants, and Espressif's QEMU has
//!   it that way.
//! - RXFIFO_TOUT only comes while there is something in the RX FIFO. The manual
//!   does not say so. ESP-IDF's driver leaves a byte there to have it come.
//! - TX_IDLE_NUM keeps the line idle after the last byte of the TX FIFO.
//!   ESP-IDF has that, as the "idle interval after tx FIFO is empty" of
//!   `uart_set_tx_idle_num`. Section 26.4.4 has "the minimum interval between
//!   data frames". The boot ROM leaves its reset value of 256 bits. Between all
//!   frames, that would have a boot log take most of a second, and the second
//!   stage's first line comes within some 30 ms on a chip.
//! - TX_BRK_NUM is in bits, as in ESP-IDF's `uart_write_bytes_with_break` and
//!   by "the number of 0 to be sent" (register 26.15). Section 26.4.4 has NULL
//!   characters.
//! - SCLK_DIV_A is the numerator by register 26.18, and the denominator by
//!   section 26.4.1. Neither has a model.
// TODO: measure these on hardware, and:
// - that a line that is low when the receiver starts is a start bit, as a note in esp-hal's
//   `with_rx` has it
// - whether a break sets FRM_ERR and stores a byte of 0
// - the time between a break and the next frame, here that of the stop bits
// - whether TXD_BRK, set while nothing is sent, sends a break
//!
//! # Not modelled
//!
//! A fault:
//!
//! - RS485, IrDA, the flow control by software, and the detection of the baud
//!   rate, with the registers of the pulses that it measures
//! - the filter of the input, and RX_TOUT_FLOW_DIS and DIS_RX_DAT_OVF
//! - the detection of AT_CMD characters, once its interrupt is enabled
//! - FIFOs of another size than 128 bytes, and their RAM without its power or
//!   its clock
//! - a fraction in the divider of the core clock
//! - the positions in the RAM, MEM_TX_STATUS and MEM_RX_STATUS
//!
//! UART_FSM_STATUS reads as 0 or 1 for each side, as the manual does not number
//! their states. ESP-IDF takes 0 for idle.

mod line;

use std::collections::VecDeque;

use line::{Ended, Format, Next, Receiver, Sampled, Transmitter};
use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Time, first};

use crate::Shared;
use crate::block::{Block, Model, READ_ONLY, Refused, WRITE_ONLY, cycle_of};
use crate::clocks::{Beat, Clocks, Counted};
use crate::pads::{Input, U0TXD, output_set, pins_drive};
use crate::system::UART_MEM;

const FIFO: u32 = 0x00;
const INT_RAW: u32 = 0x04;
const INT_ST: u32 = 0x08;
const INT_ENA: u32 = 0x0C;
const INT_CLR: u32 = 0x10;
const CLKDIV: u32 = 0x14;
const RX_FILT: u32 = 0x18;
const STATUS: u32 = 0x1C;
const CONF0: u32 = 0x20;
const CONF1: u32 = 0x24;
const FLOW_CONF: u32 = 0x34;
const SLEEP_CONF: u32 = 0x38;
const SWFC_CONF0: u32 = 0x3C;
const SWFC_CONF1: u32 = 0x40;
const TXBRK_CONF: u32 = 0x44;
const IDLE_CONF: u32 = 0x48;
const RS485_CONF: u32 = 0x4C;
const AT_CMD_PRECNT: u32 = 0x50;
const AT_CMD_CHAR: u32 = 0x5C;
const MEM_CONF: u32 = 0x60;
const FSM_STATUS: u32 = 0x6C;
const CLK_CONF: u32 = 0x78;
const DATE: u32 = 0x7C;
const ID: u32 = 0x80;

/// The interrupts, by their bits in UART_INT_RAW_REG (register 26.3).
const RXFIFO_FULL: u32 = 1 << 0;
const TXFIFO_EMPTY: u32 = 1 << 1;
const PARITY_ERR: u32 = 1 << 2;
const FRM_ERR: u32 = 1 << 3;
const RXFIFO_OVF: u32 = 1 << 4;
const DSR_CHG: u32 = 1 << 5;
const CTS_CHG: u32 = 1 << 6;
const BRK_DET: u32 = 1 << 7;
const RXFIFO_TOUT: u32 = 1 << 8;
const GLITCH_DET: u32 = 1 << 11;
const TX_BRK_DONE: u32 = 1 << 12;
const TX_BRK_IDLE_DONE: u32 = 1 << 13;
const TX_DONE: u32 = 1 << 14;
const AT_CMD_CHAR_DET: u32 = 1 << 18;
const INTERRUPTS: u32 = 0xF_FFFF;

/// The fields of UART_CLKDIV_REG (register 26.7).
const CLKDIV_INT: u32 = 0xFFF;
const CLKDIV_FRAG: u32 = 20;

/// The fields of UART_CONF0_REG (register 26.9).
const PARITY: u32 = 1 << 0;
const PARITY_EN: u32 = 1 << 1;
const BIT_NUM: u32 = 2;
const STOP_BIT_NUM: u32 = 4;
const SW_RTS: u32 = 1 << 6;
const SW_DTR: u32 = 1 << 7;
const TXD_BRK: u32 = 1 << 8;
const LOOPBACK: u32 = 1 << 14;
const TX_FLOW_EN: u32 = 1 << 15;
const IRDA_EN: u32 = 1 << 16;
const RXFIFO_RST: u32 = 1 << 17;
const TXFIFO_RST: u32 = 1 << 18;
const RXD_INV: u32 = 1 << 19;
const CTS_INV: u32 = 1 << 20;
const DSR_INV: u32 = 1 << 21;
const TXD_INV: u32 = 1 << 22;
const RTS_INV: u32 = 1 << 23;
const DTR_INV: u32 = 1 << 24;
const ERR_WR_MASK: u32 = 1 << 26;
const AUTOBAUD_EN: u32 = 1 << 27;
const CONF0_BITS: u32 = 0x1FFF_FFFF;

/// The fields of UART_CONF1_REG (register 26.10).
const THRESHOLD: u32 = 0x1FF;
const TXFIFO_EMPTY_THRHD: u32 = 9;
const DIS_RX_DAT_OVF: u32 = 1 << 18;
const RX_TOUT_FLOW_DIS: u32 = 1 << 19;
const RX_FLOW_EN: u32 = 1 << 20;
const RX_TOUT_EN: u32 = 1 << 21;

/// The fields of UART_MEM_CONF_REG (register 26.2).
const SIZES: u32 = 0x3F << 1;
const SIZES_RESET: u32 = 1 << 1 | 1 << 4;
const RX_FLOW_THRHD: u32 = 7;
const RX_TOUT_THRHD: u32 = 16;
const MEM_FORCE_PD: u32 = 1 << 26;

/// The fields of UART_CLK_CONF_REG (register 26.18).
const SCLK_DIV_A: u32 = 0x3F << 6;
const SCLK_DIV_NUM: u32 = 12;
const SCLK_SEL: u32 = 20;
const SCLK_EN: u32 = 1 << 22;
const RST_CORE: u32 = 1 << 23;
const TX_SCLK_EN: u32 = 1 << 24;
const RX_SCLK_EN: u32 = 1 << 25;
/// TX_RST_CORE and RX_RST_CORE, which the SVD has.
const TX_RST_CORE: u32 = 1 << 26;
const RX_RST_CORE: u32 = 1 << 27;

/// The fields of UART_ID_REG (register 26.33).
const UPDATE_CTRL: u32 = 1 << 30;
const REG_UPDATE: u32 = 1 << 31;

/// The size of a FIFO, a block of the RAM (section 26.4.2).
const DEPTH: usize = 128;

/// The registers with fields that are synchronised to the core clock (table
/// 26.5-1). Of the others of the table only 0 has a model.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Synchronous {
    clkdiv: u32,
    conf0: u32,
}

impl Synchronous {
    fn format(self) -> Format {
        let conf0 = self.conf0;
        Format {
            bit: u64::from((self.clkdiv & CLKDIV_INT) << 4 | self.clkdiv >> CLKDIV_FRAG),
            data_bits: 5 + (conf0 >> BIT_NUM & 3),
            // 0 is even and 1 odd, by ESP-IDF's `uart_parity_t`.
            parity_is_odd: (conf0 & PARITY_EN != 0).then_some(conf0 & PARITY != 0),
            // 1, 2 and 3 are 1, 1.5 and 2 bits, by ESP-IDF's
            // `uart_stop_bits_t`.
            stop_halves: u64::from(1 + (conf0 >> STOP_BIT_NUM & 3)),
        }
    }
}

/// The edges of the core clock that one side of the UART counts.
#[derive(Clone, Copy)]
struct Ticker {
    /// The clock, while it runs.
    clock: Option<Counted>,
    /// The count while it does not.
    held: u64,
}

impl Ticker {
    const NEW: Ticker = Ticker { clock: None, held: 0 };

    fn count(&self, now: Time) -> u64 {
        self.clock.map_or(self.held, |clock| self.held + clock.count(now))
    }

    /// Count `beat` from `now` on, or nothing.
    fn follow(&mut self, beat: Option<Beat>, now: Time) {
        if beat != self.clock.map(|clock| clock.beat()) {
            self.held = self.count(now);
            self.clock = beat.map(|beat| Counted::new(beat, now));
        }
    }

    /// When the count gets to `sixteenths` of a cycle.
    fn time_of(&self, sixteenths: u64) -> Option<Time> {
        Some(self.clock?.time_of((sixteenths / 16).saturating_sub(self.held)))
    }

    /// The next edge after `now`, in sixteenths of a cycle.
    fn next(&self, now: Time) -> u64 {
        16 * (self.count(now) + 1)
    }
}

#[derive(Clone)]
pub(crate) struct Uart {
    index: usize,
    /// The bit of its interrupt among the sources of the interrupt matrix.
    source: u32,
    int_raw: u32,
    int_ena: u32,
    registers: Synchronous,
    /// The registers as the side of the core clock has them.
    core: Synchronous,
    /// The edge of the core clock at which UART_REG_UPDATE is done.
    updates_at: Option<u64>,
    id: u32,
    conf1: u32,
    mem_conf: u32,
    idle_conf: u32,
    txbrk_conf: u32,
    clk_conf: u32,
    /// The registers that change nothing that has a model, by their number.
    kept: [u32; 33],
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    /// The clocks of the transmitter and of the receiver.
    tickers: [Ticker; 2],
    /// The clock that UART_REG_UPDATE takes.
    sclk: Ticker,
    transmitter: Transmitter,
    receiver: Receiver,
    /// A break is to be sent after the data.
    has_break: bool,
    /// The bytes of the TX FIFO were sent, and TX_DONE has not come.
    is_sending: bool,
    /// When the receiver took the last stop bit, until RXFIFO_TOUT.
    received_at: Option<u64>,
    /// The levels of RXD, CTS and DSR as they come in, once they were looked
    /// at.
    inputs: Option<[bool; 3]>,
    /// The levels of TXD, RTS and DTR as they go out.
    outputs: [bool; 3],
}

impl Uart {
    pub fn new(index: usize, source: u32) -> Uart {
        let registers = Synchronous { clkdiv: 0x2B6, conf0: 0x1000_001C };
        let mut kept = [0; 33];
        for (offset, value) in [
            (RX_FILT, 8),
            (SLEEP_CONF, 0xF0),
            (SWFC_CONF0, 0x26E0),
            (SWFC_CONF1, 0x2200),
            (AT_CMD_PRECNT, 0x901),
            (0x54, 0x901),
            (0x58, 0xB),
            (AT_CMD_CHAR, 0x32B),
            (DATE, 0x0200_8270),
        ] {
            kept[(offset / 4) as usize] = value;
        }
        Uart {
            index,
            source,
            int_raw: TXFIFO_EMPTY,
            int_ena: 0,
            registers,
            core: registers,
            updates_at: None,
            id: UPDATE_CTRL | 0x500,
            conf1: 0xC060,
            mem_conf: 0x000A_0012,
            idle_conf: 0x0004_0100,
            txbrk_conf: 0xA,
            clk_conf: 0x0370_1000,
            kept,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            tickers: [Ticker::NEW; 2],
            sclk: Ticker::NEW,
            transmitter: Transmitter::default(),
            receiver: Receiver::new(),
            has_break: false,
            is_sending: false,
            received_at: None,
            inputs: None,
            outputs: [true; 3],
        }
    }

    /// The number of the signal TXD, RTS or DTR among the outputs of the GPIO
    /// matrix, and that of RXD, CTS or DSR among its inputs.
    fn number(&self, n: usize) -> usize {
        U0TXD + 3 * self.index + n
    }

    /// The core clock, as `clk_conf` has it. Section 26.4.1.
    fn core_clock(clk_conf: u32, clocks: &Clocks) -> Option<Beat> {
        let source = match clk_conf >> SCLK_SEL & 3 {
            1 => Some(clocks.apb.beat()),
            2 => clocks.rc_fast,
            3 => Some(Beat::XTAL),
            // The manual has no such source. The boot ROM passes through it as
            // it chooses another.
            _ => None,
        };
        let source = source.filter(|_| clk_conf & SCLK_EN != 0)?;
        Some(source.divided(u64::from(clk_conf >> SCLK_DIV_NUM & 0xFF) + 1))
    }

    fn clocks_follow(&mut self, bus: &BusCx) {
        let (clock, now) =
            (Uart::core_clock(self.clk_conf, &bus.shared::<Shared>().clocks), bus.time());
        self.sclk.follow(clock, now);
        for (ticker, enable) in self.tickers.iter_mut().zip([TX_SCLK_EN, RX_SCLK_EN]) {
            ticker.follow(clock.filter(|_| self.clk_conf & enable != 0), now);
        }
    }

    /// The level of the input signal `n`, before the UART inverts it.
    fn input(&self, n: usize, bus: &mut BusCx) -> bool {
        let (net, input, is_inverted) = match bus.shared::<Shared>().pads.input(self.number(n)) {
            Input::Constant(level) => return level,
            Input::Pin { net, input, is_inverted } => (net, input, is_inverted),
        };
        let (time, by) = (bus.time(), ["a UART's RXD", "a UART's CTS", "a UART's DSR"][n]);
        let level = bus.nets.reading_at(input, time);
        // A pin with nothing connected to it may well float.
        if (level != Level::Floating || bus.nets.component_count(net) > 1)
            && let Some(finding) = Finding::unclear_input(level, net, time, by)
        {
            bus.report(finding);
        }
        (level == Level::High) != is_inverted
    }

    /// The nets of the pins that its inputs come from.
    fn nets(&self, bus: &BusCx) -> Vec<NetId> {
        let pads = &bus.shared::<Shared>().pads;
        let inputs = (0..3).map(|n| pads.input(self.number(n)));
        inputs
            .filter_map(|input| match input {
                Input::Constant(_) => None,
                Input::Pin { net, .. } => Some(net),
            })
            .collect()
    }

    /// Whether the other side takes data. CTS is low for "allowed to send data"
    /// (section 26.4.9.1).
    fn may_send(&self) -> bool {
        self.core.conf0 & TX_FLOW_EN == 0 || !self.levels()[1]
    }

    /// What the transmitter is to send next.
    fn next(&mut self) -> Next {
        if self.may_send()
            && let Some(byte) = self.tx.pop_front()
        {
            self.is_sending = true;
            return Next::Byte(byte);
        }
        if self.tx.is_empty() && !self.is_sending && std::mem::take(&mut self.has_break) {
            return Next::Break(self.txbrk_conf & 0xFF);
        }
        Next::Nothing
    }

    /// The levels of RXD, CTS and DSR as the UART takes them: after the
    /// inversion, and with the loopback (figure 26.4-9).
    fn levels(&self) -> [bool; 3] {
        let conf0 = self.registers.conf0;
        let levels = match self.core.conf0 & LOOPBACK {
            0 => self.inputs.unwrap_or([true, true, false]),
            _ => self.outputs,
        };
        [
            levels[0] != (self.core.conf0 & RXD_INV != 0),
            levels[1] != (conf0 & CTS_INV != 0),
            levels[2] != (conf0 & DSR_INV != 0),
        ]
    }

    /// Have the transmitter do what it did up to now.
    fn transmit(&mut self, now: Time) {
        let (ticker, format) = (self.tickers[0], self.core.format());
        loop {
            if self.transmitter.is_idle() {
                if ticker.clock.is_none() {
                    return;
                }
                let next = self.next();
                if next == Next::Nothing {
                    return;
                }
                self.transmitter.start(next, ticker.next(now), format);
            }
            let Some(due) = self.transmitter.due().filter(|due| due / 16 <= ticker.count(now))
            else {
                return;
            };
            let space = match self.tx.is_empty() || !self.may_send() {
                true => u64::from(self.idle_conf >> 10 & 0x3FF),
                false => 0,
            };
            match self.transmitter.step(format, space) {
                Some(Ended::Frame) if self.tx.is_empty() => {
                    self.int_raw |= TX_DONE;
                    self.is_sending = false;
                }
                Some(Ended::Break) => self.int_raw |= TX_BRK_DONE,
                Some(Ended::Space) => {
                    let next = self.next();
                    if next == Next::Nothing {
                        self.int_raw |= TX_BRK_IDLE_DONE;
                    }
                    // Without a gap.
                    self.transmitter.start(next, due, format);
                }
                _ => {}
            }
        }
    }

    /// Take the samples of the line that were due.
    fn receive(&mut self, now: Time) {
        let (count, format) = (self.tickers[1].count(now), self.core.format());
        while let Some(due) = self.receiver.due().filter(|due| due / 16 <= count) {
            let frame = match self.receiver.sample(format) {
                Sampled::Bit => continue,
                Sampled::Glitch => {
                    self.int_raw |= GLITCH_DET;
                    continue;
                }
                Sampled::Frame(frame) => frame,
            };
            self.received_at = Some(due);
            for (is, interrupt) in [
                (frame.parity_is_wrong, PARITY_ERR),
                (frame.has_no_stop, FRM_ERR),
                (frame.is_break, BRK_DET),
            ] {
                self.int_raw |= if is { interrupt } else { 0 };
            }
            let is_wrong = frame.parity_is_wrong || frame.has_no_stop;
            if is_wrong && self.core.conf0 & ERR_WR_MASK != 0
                || self.registers.conf0 & RXFIFO_RST != 0
            {
                continue;
            }
            if self.rx.len() < DEPTH {
                self.rx.push_back(frame.byte);
            } else {
                self.int_raw |= RXFIFO_OVF;
            }
        }
        if self.timeout().is_some_and(|due| due / 16 <= count) {
            self.int_raw |= RXFIFO_TOUT;
            self.received_at = None;
        }
    }

    /// When the line has been idle for RX_TOUT_THRHD bits. Section 26.4.4.
    fn timeout(&self) -> Option<u64> {
        let is_on = self.conf1 & RX_TOUT_EN != 0 && !self.rx.is_empty();
        let bits = u64::from(self.mem_conf >> RX_TOUT_THRHD & 0x3FF);
        Some(self.received_at.filter(|_| is_on)? + bits * self.core.format().bit)
    }

    /// Have the registers and the lines as they are now.
    fn advance(&mut self, bus: &mut BusCx) {
        let now = bus.time();
        let sclk = self.sclk.clock.map(|_| self.sclk.count(now));
        if self.updates_at.is_some_and(|edge| sclk.is_some_and(|count| edge <= count)) {
            self.updates_at = None;
            self.core = self.registers;
        }
        if self.clk_conf & (RST_CORE | RX_RST_CORE) == 0 {
            self.receive(now);
        }
        if self.clk_conf & (RST_CORE | TX_RST_CORE) == 0 {
            self.transmit(now);
        }
        self.update(bus);
        // CTS may just have let it start.
        if self.transmitter.is_idle() && !self.tx.is_empty() {
            self.transmit(now);
            self.update(bus);
        }
        self.clocks_follow(bus);
    }

    /// Have the outputs, the inputs and the interrupts follow what has changed.
    fn update(&mut self, bus: &mut BusCx) {
        let conf0 = self.registers.conf0;
        // Section 26.4.9.1 and figure 26.4-9: RTS is high to stop the other
        // side.
        let rts = match self.conf1 & RX_FLOW_EN {
            0 => conf0 & SW_RTS == 0,
            _ => self.rx.len() > (self.mem_conf >> RX_FLOW_THRHD & THRESHOLD) as usize,
        };
        let outputs = [
            self.transmitter.level() != (self.core.conf0 & TXD_INV != 0),
            rts != (conf0 & RTS_INV != 0),
            (conf0 & SW_DTR == 0) != (conf0 & DTR_INV != 0),
        ];
        for (n, level) in outputs.into_iter().enumerate() {
            if self.outputs[n] != level {
                output_set(bus, self.number(n), level);
            }
        }
        let before = self.inputs.map(|_| self.levels());
        self.outputs = outputs;
        self.inputs = Some(std::array::from_fn(|n| self.input(n, bus)));
        let levels = self.levels();
        if let Some(before) = before {
            for (n, interrupt) in [(1, CTS_CHG), (2, DSR_CHG)] {
                self.int_raw |= if levels[n] == before[n] { 0 } else { interrupt };
            }
        }
        let ticker = self.tickers[1];
        if self.clk_conf & (RST_CORE | RX_RST_CORE) == 0
            && ticker.clock.is_some()
            && self.receiver.level_set(levels[0], ticker.next(bus.time()), self.core.format())
        {
            self.received_at = None;
        }
        self.fifos_look();
    }

    /// Set the interrupts of the FIFOs, which last as long as their causes.
    fn fifos_look(&mut self) {
        // "Stores less data than what UART_TXFIFO_EMPTY_THRHD specifies".
        if self.tx.len() < (self.conf1 >> TXFIFO_EMPTY_THRHD & THRESHOLD) as usize {
            self.int_raw |= TXFIFO_EMPTY;
        }
        let full = (self.conf1 & THRESHOLD) as usize;
        if !self.rx.is_empty() && self.rx.len() >= full {
            self.int_raw |= RXFIFO_FULL;
        }
    }

    /// When something changes next.
    fn due(&self) -> Option<Time> {
        let due = |ticker: usize, due: Option<u64>| self.tickers[ticker].time_of(due?);
        let update = self.updates_at.and_then(|edge| self.sclk.time_of(16 * edge));
        [
            due(0, self.transmitter.due()),
            due(1, self.receiver.due()),
            due(1, self.timeout()),
            update,
        ]
        .into_iter()
        .flatten()
        .min()
    }

    /// Refuse the FIFOs while their RAM has no clock.
    fn ram_check(bus: &BusCx) -> Result<(), Refused> {
        match UART_MEM.is_open(bus) {
            true => Ok(()),
            false => Err(Refused::Undefined(
                "an access to a UART's FIFO while its RAM has no clock (SYSTEM_UART_MEM_CLK_EN)",
            )),
        }
    }

    /// Have the core clock's side take the registers, if it does so by itself.
    fn synchronise(&mut self) {
        if self.id & UPDATE_CTRL != 0 {
            self.core = self.registers;
        }
    }

    fn conf0_set(&mut self, value: u32) -> Result<(), Refused> {
        for (bit, what) in [(IRDA_EN, "IrDA"), (AUTOBAUD_EN, "the detection of a UART's baud rate")]
        {
            if value & bit != 0 {
                return Err(Refused::Unmodelled(what));
            }
        }
        if value >> STOP_BIT_NUM & 3 == 0 {
            return Err(Refused::Undefined("a STOP_BIT_NUM of 0"));
        }
        if value & !self.registers.conf0 & TXD_BRK != 0 {
            self.has_break = true;
        } else if value & TXD_BRK == 0 {
            self.has_break = false;
        }
        self.registers.conf0 = value & CONF0_BITS;
        if value & RXFIFO_RST != 0 {
            self.rx.clear();
        }
        if value & TXFIFO_RST != 0 {
            self.tx.clear();
        }
        self.synchronise();
        Ok(())
    }

    fn clk_conf_set(&mut self, value: u32, bus: &BusCx) -> Result<(), Refused> {
        if value & SCLK_DIV_A != 0 {
            return Err(Refused::Unmodelled("a fraction in the divider of a UART's core clock"));
        }
        let selected = value >> SCLK_SEL & 3;
        if value & SCLK_EN != 0 && selected == 2 && bus.shared::<Shared>().clocks.rc_fast.is_none()
        {
            return Err(Refused::Undefined("RC_FAST_CLK as a UART's clock while it is off"));
        }
        self.clk_conf = value & 0x0FFF_FFFF;
        if value & (RST_CORE | TX_RST_CORE) != 0 {
            (self.transmitter, self.is_sending) = (Transmitter::default(), false);
        }
        if value & (RST_CORE | RX_RST_CORE) != 0 {
            (self.receiver, self.received_at) = (Receiver::new(), None);
        }
        self.clocks_follow(bus);
        Ok(())
    }

    fn status(&self) -> u32 {
        let [rxd, cts, dsr] = self.levels();
        let [txd, rts, dtr] = self.outputs;
        let bits = [(dsr, 13), (cts, 14), (rxd, 15), (dtr, 29), (rts, 30), (txd, 31)];
        let levels = bits.iter().fold(0, |bits, &(level, bit)| bits | u32::from(level) << bit);
        levels | (self.tx.len() as u32) << 16 | self.rx.len() as u32
    }

    fn requests(&self) -> u32 {
        self.int_raw & self.int_ena
    }
}

/// The bits of a register that changes nothing that has a model, if `offset` is
/// one's.
fn kept_bits(offset: u32) -> Option<u32> {
    Some(match offset {
        RX_FILT => 0x1FF,
        FLOW_CONF => 0x3F,
        SWFC_CONF0 | SWFC_CONF1 => 0x1_FFFF,
        SLEEP_CONF | RS485_CONF => 0x3FF,
        AT_CMD_PRECNT..=AT_CMD_CHAR => 0xFFFF,
        DATE => u32::MAX,
        _ => return None,
    })
}

impl Model for Uart {
    // ESP-IDF turns the clock of UART0 off and holds it in reset if its console
    // is elsewhere, and prints through the boot ROM after that, which waits for
    // room in the FIFO by STATUS and writes to it.
    // TODO: measure on hardware what an access does then.
    const IS_SILENT_IN_RESET: bool = true;

    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        self.advance(bus);
        Ok(match offset {
            FIFO => {
                Uart::ram_check(bus)?;
                let byte = self.rx.pop_front();
                self.update(bus);
                let what = "a read of a UART's RX FIFO while it is empty";
                byte.ok_or(Refused::Undefined(what))?.into()
            }
            INT_RAW => self.int_raw,
            INT_ST => self.requests(),
            INT_ENA => self.int_ena,
            INT_CLR => return Err(WRITE_ONLY),
            CLKDIV => self.registers.clkdiv,
            STATUS => self.status(),
            CONF0 => self.registers.conf0,
            CONF1 => self.conf1,
            TXBRK_CONF => self.txbrk_conf,
            IDLE_CONF => self.idle_conf,
            MEM_CONF => self.mem_conf,
            FSM_STATUS => {
                u32::from(self.transmitter.is_busy()) << 4 | u32::from(self.receiver.is_busy())
            }
            CLK_CONF => self.clk_conf,
            ID => self.id | if self.updates_at.is_some() { REG_UPDATE } else { 0 },
            _ if kept_bits(offset).is_some() => self.kept[(offset / 4) as usize],
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        self.advance(bus);
        match offset {
            FIFO => {
                Uart::ram_check(bus)?;
                if self.clk_conf & SCLK_EN != 0 && self.clk_conf >> SCLK_SEL & 3 == 0 {
                    return Err(Refused::Undefined("a UART that sends with a SCLK_SEL of 0"));
                }
                if self.tx.len() == DEPTH {
                    return Err(Refused::Undefined("a write to a UART's TX FIFO while it is full"));
                }
                if self.registers.conf0 & TXFIFO_RST == 0 {
                    self.tx.push_back(value as u8);
                }
            }
            INT_RAW | INT_ST | STATUS | FSM_STATUS => return Err(READ_ONLY),
            INT_ENA if value & AT_CMD_CHAR_DET != 0 => {
                return Err(Refused::Unmodelled("the detection of AT_CMD characters"));
            }
            INT_ENA => self.int_ena = value & INTERRUPTS,
            INT_CLR => self.int_raw &= !value,
            CLKDIV if value & CLKDIV_INT == 0 => {
                return Err(Refused::Undefined("a CLKDIV of 0"));
            }
            CLKDIV => {
                self.registers.clkdiv = value & (0xF << CLKDIV_FRAG | CLKDIV_INT);
                self.synchronise();
            }
            CONF0 => self.conf0_set(value)?,
            CONF1 if value & (DIS_RX_DAT_OVF | RX_TOUT_FLOW_DIS) != 0 => {
                return Err(Refused::Unmodelled("DIS_RX_DAT_OVF and RX_TOUT_FLOW_DIS of a UART"));
            }
            CONF1 => self.conf1 = value & 0x3F_FFFF,
            TXBRK_CONF => self.txbrk_conf = value & 0xFF,
            IDLE_CONF => self.idle_conf = value & 0xF_FFFF,
            MEM_CONF if value & SIZES != SIZES_RESET => {
                return Err(Refused::Unmodelled("a UART's FIFO of another size than 128 bytes"));
            }
            MEM_CONF if value & MEM_FORCE_PD != 0 => {
                return Err(Refused::Unmodelled("the RAM of the UARTs without its power"));
            }
            MEM_CONF => self.mem_conf = value & 0x0FFF_FFFE,
            CLK_CONF => self.clk_conf_set(value, bus)?,
            ID => {
                self.id = value & !REG_UPDATE;
                if value & REG_UPDATE != 0 {
                    self.updates_at = Some(self.sclk.count(bus.time()) + 1);
                }
                self.synchronise();
            }
            RX_FILT if value & 1 << 8 != 0 => {
                return Err(Refused::Unmodelled("the filter of a UART's input"));
            }
            FLOW_CONF if value & 0x3F != 0 => {
                return Err(Refused::Unmodelled("a UART's flow control by software"));
            }
            RS485_CONF if value & 1 != 0 => return Err(Refused::Unmodelled("RS485")),
            _ => {
                let bits = kept_bits(offset).ok_or(Refused::NoModel)?;
                self.kept[(offset / 4) as usize] = value & bits;
            }
        }
        // What was written may have the transmitter start.
        self.advance(bus);
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.requests() != 0) << self.source
    }

    fn reset(&mut self, initial: &Self, _: Reset, bus: &mut BusCx) {
        self.clone_from(initial);
        self.clocks_follow(bus);
    }

    fn reset_alone(&mut self, initial: &Self, bus: &mut BusCx) {
        self.clone_from(initial);
        for n in 0..3 {
            output_set(bus, self.number(n), true);
        }
        pins_drive(bus);
    }

    fn clock_stop(&self) -> Result<(), Refused> {
        match self.transmitter.is_busy() {
            true => Err(Refused::Unmodelled("the clock of a UART turned off while it sends")),
            false => Ok(()),
        }
    }
}

/// Send and receive.
pub(crate) async fn run(cx: Cx<Block<Uart>>) {
    cx.running().await;
    loop {
        let (due, nets) = cx.access(|block, bus| {
            block.model.advance(bus);
            (block.model.due(), block.model.nets(bus))
        });
        let due = due.map(|time| cx.until(cycle_of(&cx, time)));
        let nets = nets.into_iter().map(|net| cx.changed(net));
        first([cx.written(), cx.clock_changed()].into_iter().chain(nets).chain(due)).await;
    }
}
