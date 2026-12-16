//! The DMA controller: 12 channels that copy data between memory and the
//! peripherals while the cores do something else (RP2040-datasheet build
//! 4c5ccacb2c2f section 2.5).
//!
//! Each channel has READ_ADDR, WRITE_ADDR, TRANS_COUNT and CTRL, which
//! appear four times in different orders. The last register of each order
//! is a trigger: a write there starts the channel (table 119). A channel
//! also starts when another that names it in CHAIN_TO completes, and
//! through MULTI_CHAN_TRIGGER.
//!
//! The DMA issues a transfer a cycle, from one of the channels that are
//! ready: it reads at that cycle, and writes what it read at the next,
//! while the next transfer reads. The channels take turns, those with
//! HIGH_PRIORITY first (table 125). The datasheet gives the rate, "one read
//! access and one write access, up to 32 bits in size, every clock cycle",
//! but not how many cycles a transfer takes from its trigger to its write.
//! READ_ADDR and WRITE_ADDR read as the addresses of the next transfer,
//! less one transfer while one is in flight, also where they do not
//! increment, as erratum RP2040-E12 has it.
//!
//! What has no model faults: a channel paced by a DREQ or a pacing timer,
//! the sniffer, the pacing timers' registers, FIFO_LEVELS and DBG_CTDREQ.
// TODO: check on hardware how many cycles pass from a trigger to the first
// read and from a read to its write, whether a trigger in a cycle at which
// the DMA has issued a transfer waits for the next, whether a channel that
// a bus error halts is still BUSY and chains, whether a write in flight
// when its channel is aborted chains, and what a channel started with no
// transfers does. Recorded with the other questions about the RP2040's
// hardware.
// TODO: an interrupt stays requested while RESETS holds the DMA in reset,
// until the DMA is next accessed or transfers.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, BusError, Size};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused, Requests};

#[cfg(test)]
mod tests;

/// The DMA's channels.
const CHANNELS: usize = 12;
/// The registers of channel n follow those of channel 0 at this distance
/// (table 121).
const CHANNEL: u32 = 0x40;
const INTR: u32 = 0x400;
const INTE0: u32 = 0x404;
const INTF0: u32 = 0x408;
const INTS0: u32 = 0x40C;
const INTE1: u32 = 0x414;
const INTF1: u32 = 0x418;
const INTS1: u32 = 0x41C;
const MULTI_CHAN_TRIGGER: u32 = 0x430;
const CHAN_ABORT: u32 = 0x444;
const N_CHANNELS: u32 = 0x448;
/// The debug registers of channel n, DBG_CTDREQ and DBG_TCR, are at this
/// offset and the next, plus n times [`CHANNEL`].
const DBG: u32 = 0x800;

/// The registers of a channel, in the order of each alias: the last is
/// the trigger (table 119).
const ALIASES: [[Csr; 4]; 4] = [
    [Csr::ReadAddr, Csr::WriteAddr, Csr::TransCount, Csr::Ctrl],
    [Csr::Ctrl, Csr::ReadAddr, Csr::WriteAddr, Csr::TransCount],
    [Csr::Ctrl, Csr::TransCount, Csr::ReadAddr, Csr::WriteAddr],
    [Csr::Ctrl, Csr::WriteAddr, Csr::TransCount, Csr::ReadAddr],
];

/// A channel's control and status registers.
#[derive(Clone, Copy)]
enum Csr {
    ReadAddr,
    WriteAddr,
    TransCount,
    Ctrl,
}

// The fields of CTRL (table 125).
const EN: u32 = 1 << 0;
const HIGH_PRIORITY: u32 = 1 << 1;
const INCR_READ: u32 = 1 << 4;
const INCR_WRITE: u32 = 1 << 5;
const RING_SEL: u32 = 1 << 10;
const IRQ_QUIET: u32 = 1 << 21;
const BSWAP: u32 = 1 << 22;
const BUSY: u32 = 1 << 24;
const WRITE_ERROR: u32 = 1 << 29;
const READ_ERROR: u32 = 1 << 30;
const AHB_ERROR: u32 = 1 << 31;
/// The read-write fields, bits 23 to 0.
const CTRL_RW: u32 = 0x00FF_FFFF;
/// TREQ_SEL's "Permanent request, for unpaced transfers".
const PERMANENT: u32 = 0x3F;
/// The first of TREQ_SEL's pacing timers, TIMER0 to TIMER3.
const TIMER0: u32 = 59;

/// The registers of channel `$n`, its CTRL resetting to CHAIN_TO naming
/// itself.
macro_rules! channel {
    ($n:literal) => {
        [
            Modelled { name: concat!("CH", $n, "_READ_ADDR"), offset: 0x40 * $n, reset: Some(0) },
            Modelled {
                name: concat!("CH", $n, "_WRITE_ADDR"),
                offset: 0x40 * $n + 0x04,
                reset: Some(0),
            },
            Modelled {
                name: concat!("CH", $n, "_TRANS_COUNT"),
                offset: 0x40 * $n + 0x08,
                reset: Some(0),
            },
            Modelled {
                name: concat!("CH", $n, "_CTRL_TRIG"),
                offset: 0x40 * $n + 0x0C,
                reset: Some($n << 11),
            },
            alias!($n, 0x10, "_AL1_CTRL"),
            alias!($n, 0x14, "_AL1_READ_ADDR"),
            alias!($n, 0x18, "_AL1_WRITE_ADDR"),
            alias!($n, 0x1C, "_AL1_TRANS_COUNT_TRIG"),
            alias!($n, 0x20, "_AL2_CTRL"),
            alias!($n, 0x24, "_AL2_TRANS_COUNT"),
            alias!($n, 0x28, "_AL2_READ_ADDR"),
            alias!($n, 0x2C, "_AL2_WRITE_ADDR_TRIG"),
            alias!($n, 0x30, "_AL3_CTRL"),
            alias!($n, 0x34, "_AL3_WRITE_ADDR"),
            alias!($n, 0x38, "_AL3_TRANS_COUNT"),
            alias!($n, 0x3C, "_AL3_READ_ADDR_TRIG"),
        ]
    };
}

/// An alias of a register of channel `$n`, which resets to "undef" (tables
/// 126 to 137): to what the register resets to.
macro_rules! alias {
    ($n:literal, $offset:literal, $name:literal) => {
        Modelled { name: concat!("CH", $n, $name), offset: 0x40 * $n + $offset, reset: None }
    };
}

/// The channels' registers that the model implements.
const CHANNEL_REGISTERS: [[Modelled; 16]; CHANNELS] = [
    channel!(0),
    channel!(1),
    channel!(2),
    channel!(3),
    channel!(4),
    channel!(5),
    channel!(6),
    channel!(7),
    channel!(8),
    channel!(9),
    channel!(10),
    channel!(11),
];

/// The registers of the whole DMA that the model implements.
const OTHER_REGISTERS: [Modelled; 10] = [
    Modelled { name: "INTR", offset: INTR, reset: Some(0) },
    Modelled { name: "INTE0", offset: INTE0, reset: Some(0) },
    Modelled { name: "INTF0", offset: INTF0, reset: Some(0) },
    Modelled { name: "INTS0", offset: INTS0, reset: Some(0) },
    Modelled { name: "INTE1", offset: INTE1, reset: Some(0) },
    Modelled { name: "INTF1", offset: INTF1, reset: Some(0) },
    Modelled { name: "INTS1", offset: INTS1, reset: Some(0) },
    Modelled { name: "MULTI_CHAN_TRIGGER", offset: MULTI_CHAN_TRIGGER, reset: Some(0) },
    Modelled { name: "CHAN_ABORT", offset: CHAN_ABORT, reset: Some(0) },
    // "undef" in table 151: the model has 12.
    Modelled { name: "N_CHANNELS", offset: N_CHANNELS, reset: None },
];

/// DBG_TCR of the channels `$n`.
macro_rules! dbg_tcr {
    ($($n:literal),*) => {
        [$(Modelled {
            name: concat!("CH", $n, "_DBG_TCR"),
            offset: DBG + 0x40 * $n + 4,
            reset: Some(0),
        }),*]
    };
}

const DBG_REGISTERS: [Modelled; CHANNELS] = dbg_tcr!(0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11);

/// The three lists in one, in the order of the description.
const ALL: [Modelled; 16 * CHANNELS + 10 + CHANNELS] = {
    let mut all = [OTHER_REGISTERS[0]; 16 * CHANNELS + 10 + CHANNELS];
    let mut index = 0;
    while index < 16 * CHANNELS {
        all[index] = CHANNEL_REGISTERS[index / 16][index % 16];
        index += 1;
    }
    while index < 16 * CHANNELS + 10 {
        all[index] = OTHER_REGISTERS[index - 16 * CHANNELS];
        index += 1;
    }
    while index < 16 * CHANNELS + 10 + CHANNELS {
        all[index] = DBG_REGISTERS[index - 16 * CHANNELS - 10];
        index += 1;
    }
    all
};

pub(crate) const REGISTERS: &[Modelled] = &ALL;

/// A channel's registers and progress.
#[derive(Clone, Copy, Default)]
struct Channel {
    /// The addresses of the next transfer to be issued.
    read_addr: u32,
    write_addr: u32,
    /// The transfers of the sequence that are still to be written.
    count: u32,
    /// What TRANS_COUNT was last written with: the length of the next
    /// sequence, as DBG_TCR shows it.
    reload: u32,
    /// CTRL's read-write fields.
    ctrl: u32,
    /// READ_ERROR and WRITE_ERROR.
    errors: u32,
    busy: bool,
    /// Transfers issued whose write is still to come: one at most.
    in_flight: u32,
}

impl Channel {
    /// The size of each transfer, in bytes, from DATA_SIZE.
    fn bytes(&self) -> u32 {
        1 << (self.ctrl >> 2 & 3)
    }

    fn size(&self) -> Size {
        match self.ctrl >> 2 & 3 {
            0 => Size::Byte,
            1 => Size::Half,
            _ => Size::Word,
        }
    }

    /// Whether the channel has a transfer to issue.
    fn ready(&self) -> bool {
        self.busy && self.ctrl & EN != 0 && self.count > self.in_flight
    }

    /// CTRL as it reads.
    fn ctrl(&self) -> u32 {
        let error = if self.errors != 0 { AHB_ERROR } else { 0 };
        error | self.errors | if self.busy { BUSY } else { 0 } | self.ctrl
    }

    /// `addr` after a transfer, if `incr`, wrapped on the ring of
    /// RING_SIZE if `ring` (table 125).
    fn advance(&self, addr: u32, incr: bool, ring: bool) -> u32 {
        if !incr {
            return addr;
        }
        let next = addr.wrapping_add(self.bytes());
        match self.ctrl >> 6 & 0xF {
            size @ 1.. if ring => {
                let mask = (1 << size) - 1;
                addr & !mask | next & mask
            }
            _ => next,
        }
    }
}

/// A transfer the DMA has issued.
#[derive(Clone, Copy)]
struct Issued {
    channel: usize,
    read: u32,
    write: u32,
    size: Size,
}

/// A transfer that has read, and is to write `value` at `addr`.
#[derive(Clone, Copy)]
struct Reading {
    channel: usize,
    addr: u32,
    size: Size,
    value: u32,
}

/// The DMA controller.
#[derive(Clone)]
pub(crate) struct Dma {
    channels: [Channel; CHANNELS],
    intr: u32,
    inte: [u32; 2],
    intf: [u32; 2],
    /// The numbers of the interrupts IRQ_0 and IRQ_1.
    interrupts: [u32; 2],
    requests: Requests,
    /// The high priority channels still to be served in this round of
    /// the scheduler, one bit each, and whether its one low priority
    /// channel has been.
    round: u32,
    low_served: bool,
    /// The low priority channel served last.
    last_low: usize,
    /// The transfer that writes at the next step.
    reading: Option<Reading>,
    /// The cycle of the last step, which issues a transfer and writes the
    /// one before.
    stepped: Option<u64>,
    /// How often RESETS had put the DMA into reset when the registers were
    /// last looked at.
    resets: u32,
}

impl Dma {
    /// The DMA after reset, with the numbers of its interrupts IRQ_0 and
    /// IRQ_1.
    pub(crate) fn new(interrupts: [u32; 2]) -> Self {
        let mut channels = [Channel::default(); CHANNELS];
        for (index, channel) in channels.iter_mut().enumerate() {
            // CHAIN_TO is the channel itself: see the description.
            channel.ctrl = (index as u32) << 11;
        }
        Dma {
            channels,
            intr: 0,
            inte: [0; 2],
            intf: [0; 2],
            interrupts,
            requests: Requests::default(),
            round: 0,
            low_served: false,
            last_low: CHANNELS - 1,
            reading: None,
            stepped: None,
            resets: 0,
        }
    }

    /// Reset the registers if RESETS has put the DMA into reset since they
    /// were last looked at. Whether it did.
    fn sync(&mut self, cx: &BusCx) -> bool {
        let resets = cx.shared::<Shared>().dma_resets;
        if resets == self.resets {
            return false;
        }
        self.reset();
        self.resets = resets;
        self.request(cx.cycle);
        true
    }

    /// Whether the DMA has a transfer to write or to issue.
    fn has_work(&self) -> bool {
        self.reading.is_some() || self.channels.iter().any(Channel::ready)
    }

    /// INTS0 or INTS1: the channels' interrupts passed to IRQ_0 or IRQ_1,
    /// and those forced (tables 138 to 144).
    fn ints(&self, line: usize) -> u32 {
        self.intr & self.inte[line] | self.intf[line]
    }

    /// Request the interrupts from the edge after `cycle`.
    fn request(&mut self, cycle: u64) {
        let lines = (0..2)
            .filter(|&line| self.ints(line) != 0)
            .fold(0, |lines, line| lines | 1 << self.interrupts[line]);
        self.requests.set(cycle, lines);
    }

    /// Start a channel, as a trigger does: unless it is disabled or busy
    /// already (section 2.5.2). It starts the sequence TRANS_COUNT was last
    /// written with.
    fn start(&mut self, index: usize) -> Result<(), Refused> {
        let channel = &mut self.channels[index];
        if channel.ctrl & EN == 0 || channel.busy {
            return Ok(());
        }
        match channel.ctrl >> 15 & 0x3F {
            PERMANENT => {}
            TIMER0.. => return Err(Refused::Unmodelled("a DMA channel paced by a pacing timer")),
            _ => return Err(Refused::Unmodelled("a DMA channel paced by a DREQ")),
        }
        if channel.reload == 0 {
            return Err(Refused::Unmodelled("starting a DMA channel with no transfers"));
        }
        channel.count = channel.reload;
        channel.busy = true;
        Ok(())
    }

    /// The trigger register of a channel was written with `value`: start
    /// it, or for 0, a null trigger, which raises its interrupt if it has
    /// IRQ_QUIET (section 2.5.2.3).
    fn trigger(&mut self, index: usize, value: u32) -> Result<(), Refused> {
        if value != 0 {
            return self.start(index);
        }
        if self.channels[index].ctrl & IRQ_QUIET != 0 {
            self.intr |= 1 << index;
        }
        Ok(())
    }

    /// The last transfer of a channel's sequence has written: it is no
    /// longer busy, raises its interrupt unless it has IRQ_QUIET, and
    /// starts the channel CHAIN_TO names, unless that is itself (section
    /// 2.5.2.2).
    fn complete(&mut self, index: usize) -> Result<(), Refused> {
        let channel = &mut self.channels[index];
        channel.busy = false;
        if channel.ctrl & IRQ_QUIET == 0 {
            self.intr |= 1 << index;
        }
        match (channel.ctrl >> 11 & 0xF) as usize {
            next if next == index => Ok(()),
            next if next < CHANNELS => self.start(next),
            _ => Err(Refused::Unmodelled("chaining to a DMA channel the DMA does not have")),
        }
    }

    /// A bus error halts the channel and raises its interrupt, IRQ_QUIET or
    /// not (table 125).
    fn halt(&mut self, index: usize, error: u32) {
        let channel = &mut self.channels[index];
        channel.errors |= error;
        channel.busy = false;
        self.intr |= 1 << index;
    }

    /// The channel to issue a transfer for, if any is ready. In each round,
    /// every high priority channel that is ready is served, then one low
    /// priority channel, in turn (table 125, HIGH_PRIORITY).
    fn pick(&mut self) -> Option<usize> {
        let ready = (0..CHANNELS)
            .filter(|&index| self.channels[index].ready())
            .fold(0u32, |ready, index| ready | 1 << index);
        if ready == 0 {
            return None;
        }
        let high = (0..CHANNELS)
            .filter(|&index| self.channels[index].ctrl & HIGH_PRIORITY != 0)
            .fold(0u32, |high, index| high | 1 << index)
            & ready;
        loop {
            let waiting = self.round & high;
            if waiting != 0 {
                let index = waiting.trailing_zeros() as usize;
                self.round &= !(1 << index);
                return Some(index);
            }
            let low = ready & !high;
            if !self.low_served && low != 0 {
                self.low_served = true;
                let after = (self.last_low + 1..self.last_low + 1 + CHANNELS)
                    .map(|index| index % CHANNELS)
                    .find(|&index| low & 1 << index != 0)
                    .expect("a low priority channel is ready");
                self.last_low = after;
                return Some(after);
            }
            (self.round, self.low_served) = (high, false);
        }
    }

    /// Issue a transfer of the next channel that is ready: its addresses
    /// move on to the next transfer.
    fn issue(&mut self) -> Result<Option<Issued>, Refused> {
        let Some(index) = self.pick() else { return Ok(None) };
        let channel = &mut self.channels[index];
        let (read, write, bytes) = (channel.read_addr, channel.write_addr, channel.bytes());
        // "READ_ADDR and WRITE_ADDR must always be aligned to the current
        // transfer size" (section 2.5.1.1).
        if read % bytes != 0 || write % bytes != 0 {
            return Err(Refused::Unmodelled("a DMA transfer at an unaligned address"));
        }
        let ring_write = channel.ctrl & RING_SEL != 0;
        channel.read_addr = channel.advance(read, channel.ctrl & INCR_READ != 0, !ring_write);
        channel.write_addr = channel.advance(write, channel.ctrl & INCR_WRITE != 0, ring_write);
        channel.in_flight += 1;
        Ok(Some(Issued { channel: index, read, write, size: channel.size() }))
    }

    /// The read of an issued transfer is over: what it read is to be
    /// written at the next step, swapped if the channel has BSWAP.
    fn read_done(&mut self, issued: Issued, read: Result<u32, BusError>) {
        let channel = &mut self.channels[issued.channel];
        let value = match read {
            Ok(value) => value,
            Err(_) => {
                // The channel halts at the read that failed.
                channel.in_flight -= 1;
                channel.read_addr = issued.read;
                self.halt(issued.channel, READ_ERROR);
                return;
            }
        };
        let value = match (channel.ctrl & BSWAP != 0, issued.size) {
            (true, Size::Half) => (value as u16).swap_bytes().into(),
            (true, Size::Word) => value.swap_bytes(),
            _ => value,
        };
        let (channel, addr, size) = (issued.channel, issued.write, issued.size);
        self.reading = Some(Reading { channel, addr, size, value });
    }

    /// A transfer has written: the last of a sequence completes it.
    fn written(&mut self, reading: Reading, written: Result<(), BusError>) -> Result<(), Refused> {
        let index = reading.channel;
        let channel = &mut self.channels[index];
        channel.in_flight -= 1;
        if written.is_err() {
            channel.write_addr = reading.addr;
            self.halt(index, WRITE_ERROR);
            return Ok(());
        }
        // An abort leaves the count at 0 with the write in flight.
        channel.count = channel.count.saturating_sub(1);
        if channel.busy && channel.count == 0 && channel.in_flight == 0 {
            return self.complete(index);
        }
        Ok(())
    }

    /// Abort a channel's sequence: it has no transfers left (section
    /// 2.5.5.3). One whose write is still to come keeps it BUSY until then,
    /// and then completes, as erratum RP2040-E13 has it.
    fn abort(&mut self, index: usize) {
        let channel = &mut self.channels[index];
        channel.count = 0;
        if channel.in_flight == 0 {
            channel.busy = false;
        }
    }

    /// Write a channel's register.
    fn write_csr(&mut self, index: usize, csr: Csr, value: u32) -> Result<(), Refused> {
        let channel = &mut self.channels[index];
        match csr {
            Csr::ReadAddr => channel.read_addr = value,
            Csr::WriteAddr => channel.write_addr = value,
            // Sets the length of the next sequence, not the one in
            // progress (section 2.5.1.2).
            Csr::TransCount => channel.reload = value,
            Csr::Ctrl => {
                if value >> 2 & 3 == 3 {
                    return Err(Refused::Unmodelled("a DMA channel with DATA_SIZE 3"));
                }
                if channel.busy && value >> 15 & 0x3F != PERMANENT {
                    return Err(Refused::Unmodelled("a DMA channel paced by a DREQ or a timer"));
                }
                channel.errors &= !(value & (READ_ERROR | WRITE_ERROR));
                channel.ctrl = value & CTRL_RW;
            }
        }
        Ok(())
    }
}

impl Block for Dma {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.sync(cx);
        if offset < CHANNEL * CHANNELS as u32 {
            let channel = &self.channels[(offset / CHANNEL) as usize];
            let in_flight = channel.in_flight * channel.bytes();
            return Ok(
                match ALIASES[(offset % CHANNEL / 0x10) as usize][(offset % 0x10 / 4) as usize] {
                    Csr::ReadAddr => channel.read_addr.wrapping_sub(in_flight),
                    Csr::WriteAddr => channel.write_addr.wrapping_sub(in_flight),
                    Csr::TransCount => channel.count,
                    Csr::Ctrl => channel.ctrl(),
                },
            );
        }
        match offset {
            INTR => Ok(self.intr),
            INTE0 => Ok(self.inte[0]),
            INTF0 => Ok(self.intf[0]),
            INTS0 => Ok(self.ints(0)),
            INTE1 => Ok(self.inte[1]),
            INTF1 => Ok(self.intf[1]),
            INTS1 => Ok(self.ints(1)),
            // Type SC in table 146.
            MULTI_CHAN_TRIGGER => Ok(0),
            // Erratum RP2040-E13: "the ABORT bit does not wait for these
            // in-flight transfers to complete before clearing".
            CHAN_ABORT => Ok(0),
            N_CHANNELS => Ok(CHANNELS as u32),
            _ if (DBG..DBG + CHANNEL * CHANNELS as u32).contains(&offset)
                && offset % CHANNEL == 4 =>
            {
                Ok(self.channels[((offset - DBG) / CHANNEL) as usize].reload)
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.sync(cx);
        let written = self.write_register(offset, value);
        self.request(cx.cycle);
        written
    }

    fn reset(&mut self) {
        *self = Dma { resets: self.resets, requests: self.requests, ..Dma::new(self.interrupts) };
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle))
    }
}

impl Dma {
    fn write_register(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        if offset < CHANNEL * CHANNELS as u32 {
            let index = (offset / CHANNEL) as usize;
            let slot = (offset % 0x10 / 4) as usize;
            self.write_csr(index, ALIASES[(offset % CHANNEL / 0x10) as usize][slot], value)?;
            return if slot == 3 { self.trigger(index, value) } else { Ok(()) };
        }
        let channels = (1 << CHANNELS) - 1;
        match offset {
            // Write one to clear, at any of the three (table 138).
            INTR | INTS0 | INTS1 => self.intr &= !value,
            INTE0 => self.inte[0] = value & 0xFFFF,
            INTF0 => self.intf[0] = value & 0xFFFF,
            INTE1 => self.inte[1] = value & 0xFFFF,
            INTF1 => self.intf[1] = value & 0xFFFF,
            MULTI_CHAN_TRIGGER => {
                for index in (0..CHANNELS).filter(|&index| value & channels & 1 << index != 0) {
                    self.start(index)?;
                }
            }
            CHAN_ABORT => {
                for index in (0..CHANNELS).filter(|&index| value & channels & 1 << index != 0) {
                    self.abort(index);
                }
            }
            N_CHANNELS => return Err(Refused::Unmodelled("a write to a read-only register")),
            _ if (DBG..DBG + CHANNEL * CHANNELS as u32).contains(&offset)
                && offset % CHANNEL == 4 =>
            {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}

/// What the DMA does over time: a step at each cycle at which it has a
/// transfer to write or to issue, and none otherwise.
pub(crate) async fn run(cx: Cx<Bus<Dma>>) {
    loop {
        let (work, stepped) = cx.access(|dma, bus| {
            if !live(dma, bus) {
                return (false, None);
            }
            (dma.block.has_work(), dma.block.stepped)
        });
        let now = cx.now();
        if !work {
            cx.written().await;
        } else if stepped == Some(now) {
            // A trigger after this cycle's step waits for the next.
            cx.until(now + 1).await;
        } else if let Err(what) = step(&cx).await {
            cx.access(|dma, bus| bus.fault(dma.names.unmodelled(what)));
            return;
        }
    }
}

/// One step: the transfer that read at the last step writes, and the next
/// transfer is issued and reads.
async fn step(cx: &Cx<Bus<Dma>>) -> Result<(), &'static str> {
    let now = cx.now();
    let reading = cx.regs(|dma| {
        dma.block.stepped = Some(now);
        dma.block.reading.take()
    });
    if let Some(reading) = reading {
        let written = cx.bus_write(reading.addr, reading.size, reading.value).await;
        cx.access(|dma, bus| {
            if !live(dma, bus) {
                return Ok(());
            }
            let done = dma.block.written(reading, written);
            dma.block.request(bus.cycle);
            done
        })
        .map_err(unmodelled)?;
    }
    let issued = cx.access(|dma, bus| if live(dma, bus) { dma.block.issue() } else { Ok(None) });
    if let Some(issued) = issued.map_err(unmodelled)? {
        let read = cx.bus_read(issued.read, issued.size).await;
        cx.access(|dma, bus| {
            if live(dma, bus) {
                dma.block.read_done(issued, read);
                dma.block.request(bus.cycle);
            }
        });
    }
    Ok(())
}

/// Whether the DMA is out of reset, and has not been in reset since it was
/// last looked at: a transfer in progress then goes on. A reset is seen to,
/// and drops the interrupts from the next edge.
fn live(dma: &mut Bus<Dma>, bus: &BusCx) -> bool {
    if dma.in_reset(bus) {
        dma.block.request(bus.cycle);
        return false;
    }
    !dma.block.sync(bus)
}

/// What a refusal of the DMA's own says has no model.
fn unmodelled(refused: Refused) -> &'static str {
    match refused {
        Refused::Unmodelled(what) => what,
        Refused::NoModel => unreachable!("the DMA's steps refuse only what has no model"),
    }
}
