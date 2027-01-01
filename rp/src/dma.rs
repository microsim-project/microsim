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
//! ready. It reads a cycle later, and writes what it read three cycles after
//! that, while the transfers after it are on their way. An access that waits
//! for its answer, as one of the flash does on a miss in the cache, holds up
//! every other, of any channel. The channels take turns, those with
//! HIGH_PRIORITY first (table 125). The datasheet gives the rate, "one read
//! access and one write access, up to 32 bits in size, every clock cycle". It
//! does not give the four cycles from a trigger to the first write, which are
//! as measured on an RP2040 B1, as are those from the last write of a channel
//! to the first of the one it chains to. Which of them comes before the read is
//! the model's choice. READ_ADDR and WRITE_ADDR read as the addresses of the
//! next transfer, less those that are in flight, also where they do not
//! increment, as erratum RP2040-E12 has it.
//!
//! After a bus error they have the addresses of the transfer that failed. On an
//! RP2040 B1 they are off by the transfers that were in flight, and TRANS_COUNT
//! by those that were still written.
//!
//! A channel issues a transfer only while its TREQ_SEL allows: always for
//! a permanent request, and otherwise while its counter of requests is not
//! 0, which each transfer it issues lowers by one (section 2.5.3.2). The
//! DREQs of the PIO blocks, the SPIs, the UARTs, the I2Cs and the ADC are in
//! [`crate::dreq`]: the counter is worked out from the words a FIFO has room for
//! or holds. A channel issues the first transfer for them two cycles after it
//! starts, and one for a change of a FIFO two cycles after the one in which the
//! FIFO changes, as measured on an RP2040 B1. A pacing timer requests X/Y times
//! a cycle (table 145), from the cycle TIMERn was written, and a channel counts
//! its requests from the cycle it starts, a cycle after each. So does a channel
//! paced by the DREQ of a PWM slice's wraps, a pulse at each wrap. A timer with
//! X 0 never requests, as after reset.
//!
//! A channel that starts with TRANS_COUNT 0 completes without a transfer, as on
//! an RP2040 B1: it raises its interrupt and chains. That it does so a cycle
//! after its start is the model's choice.
//!
//! The sniffer is in [`sniffer`]: it sees what the channel it selects reads, if
//! that has SNIFF_EN, as the read ends.
//!
//! The SIO is on the processors' own ports and not on the bus, so an access of
//! the DMA to it is a bus error, as at an address that nothing has.
//!
//! What has no model faults: a channel paced by the DREQ of a peripheral
//! other than a PIO block, an SPI, a UART, an I2C, the ADC and the PWM, two
//! busy channels paced by the same DREQ, a pacing timer with X greater than Y,
//! a write to DBG_CTDREQ and FIFO_LEVELS.
// TODO: check on hardware what DBG_CTDREQ reads for a permanent request. On an
// RP2040 B1 it was 0 just after the trigger, and 26 after an abort.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, BusError, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::NetId;
use sniffer::{Sniffer, bytes_swapped};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused, Requests, wait_states};
use crate::dreq::{Dreq, Pulse};

mod sniffer;

#[cfg(all(test, feature = "rp2040"))]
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
/// TIMER0, which TIMER1 to TIMER3 follow.
const TIMER: u32 = 0x420;
const TIMERS: usize = 4;
const MULTI_CHAN_TRIGGER: u32 = 0x430;
const SNIFF_CTRL: u32 = 0x434;
const SNIFF_DATA: u32 = 0x438;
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
const SNIFF_EN: u32 = 1 << 23;
const BUSY: u32 = 1 << 24;
const WRITE_ERROR: u32 = 1 << 29;
const READ_ERROR: u32 = 1 << 30;
const AHB_ERROR: u32 = 1 << 31;
/// The read-write fields, bits 23 to 0.
const CTRL_RW: u32 = 0x00FF_FFFF;
/// TREQ_SEL's "Permanent request, for unpaced transfers".
const PERMANENT: u32 = 0x3F;
/// The first of TREQ_SEL's pacing timers, TIMER0 to TIMER3.
const TREQ_TIMER0: u32 = 59;
/// The DREQs that carry words, by their numbers (table 120): those of the
/// PIO blocks, PIO0's TX FIFOs, its RX FIFOs and then PIO1's, and those of
/// the SPIs, SPI0's TX and RX and then SPI1's, and of the UARTs in the same
/// order, 0 to 23, those of the I2Cs, I2C0's TX and RX and then I2C1's, 32 to
/// 35, and the ADC's, 36. The DMA keeps them in that order, by their indices:
/// see [`word_dreq`].
const WORD_DREQS: usize = 29;
/// DREQ_I2C0_TX, the first of the I2Cs' (table 120).
const DREQ_I2C0_TX: usize = 32;
/// DREQ_ADC, which follows them (table 120).
const DREQ_ADC: usize = 36;
/// The DREQs of the PWM's wraps, DREQ_PWM_WRAP0 to DREQ_PWM_WRAP7, from
/// 24 on (table 120).
const DREQ_PWM_WRAP0: usize = 24;
const PWM_DREQS: usize = 8;
/// The DREQs the RP2040 has.
const DREQS: u32 = 40;
/// The other DREQs, by their numbers (table 120), and what a channel paced
/// by one meets.
const UNMODELLED_DREQS: [(u32, &str); 3] = [
    (37, "a DMA channel paced by DREQ_XIP_STREAM"),
    (38, "a DMA channel paced by DREQ_XIP_SSITX"),
    (39, "a DMA channel paced by DREQ_XIP_SSIRX"),
];

/// The index among the DREQs that carry words of the DREQ numbered `dreq`,
/// if it is one of them.
fn word_dreq(dreq: usize) -> Option<usize> {
    match dreq {
        0..24 => Some(dreq),
        DREQ_I2C0_TX..=DREQ_ADC => Some(dreq - DREQ_I2C0_TX + 24),
        _ => None,
    }
}

/// Whether the DREQ with the index `dreq` among those that carry words is
/// a TX FIFO's, whose words are those it has room for.
fn is_tx(dreq: usize) -> bool {
    match dreq {
        0..16 => dreq % 8 < 4,
        // The ADC's.
        28 => false,
        _ => dreq.is_multiple_of(2),
    }
}
/// The most a channel's counter of requests counts to: DBG_CTDREQ has six
/// bits (table 152), and the counter saturates (section 2.5.3.2).
const MAX_REQUESTS: u32 = 63;

/// The cycles from the issue of a transfer to its read, and from its read to
/// its write.
const TO_READ: u64 = 1;
const TO_WRITE: u64 = 3;
/// The cycles from the start of a channel to the first transfer that a DREQ of
/// a FIFO allows.
const TO_DREQ: u64 = 2;
/// The cycles by which a channel counts a timer's requests later than they are.
const TO_COUNT: u64 = 1;

/// The registers of channel `$n`.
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
                reset: Some(0),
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
const OTHER_REGISTERS: [Modelled; OTHERS] = [
    Modelled { name: "INTR", offset: INTR, reset: Some(0) },
    Modelled { name: "INTE0", offset: INTE0, reset: Some(0) },
    Modelled { name: "INTF0", offset: INTF0, reset: Some(0) },
    Modelled { name: "INTS0", offset: INTS0, reset: Some(0) },
    Modelled { name: "INTE1", offset: INTE1, reset: Some(0) },
    Modelled { name: "INTF1", offset: INTF1, reset: Some(0) },
    Modelled { name: "INTS1", offset: INTS1, reset: Some(0) },
    Modelled { name: "TIMER0", offset: TIMER, reset: Some(0) },
    Modelled { name: "TIMER1", offset: TIMER + 4, reset: Some(0) },
    Modelled { name: "TIMER2", offset: TIMER + 8, reset: Some(0) },
    Modelled { name: "TIMER3", offset: TIMER + 12, reset: Some(0) },
    Modelled { name: "MULTI_CHAN_TRIGGER", offset: MULTI_CHAN_TRIGGER, reset: Some(0) },
    Modelled { name: "SNIFF_CTRL", offset: SNIFF_CTRL, reset: Some(0) },
    Modelled { name: "SNIFF_DATA", offset: SNIFF_DATA, reset: Some(0) },
    Modelled { name: "CHAN_ABORT", offset: CHAN_ABORT, reset: Some(0) },
    // "undef" in table 151: the model has 12.
    Modelled { name: "N_CHANNELS", offset: N_CHANNELS, reset: None },
];

const OTHERS: usize = 16;

/// DBG_CTDREQ and DBG_TCR of the channels `$n`.
macro_rules! debug_registers {
    ($($n:literal),*) => {
        [$(
            Modelled {
                name: concat!("CH", $n, "_DBG_CTDREQ"),
                offset: DBG + 0x40 * $n,
                reset: Some(0),
            },
            Modelled {
                name: concat!("CH", $n, "_DBG_TCR"),
                offset: DBG + 0x40 * $n + 4,
                reset: Some(0),
            },
        )*]
    };
}

const DBG_REGISTERS: [Modelled; 2 * CHANNELS] =
    debug_registers!(0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11);

/// The three lists in one, in the order of the description.
const ALL: [Modelled; 16 * CHANNELS + OTHERS + 2 * CHANNELS] = {
    let mut all = [OTHER_REGISTERS[0]; 16 * CHANNELS + OTHERS + 2 * CHANNELS];
    let mut index = 0;
    while index < 16 * CHANNELS {
        all[index] = CHANNEL_REGISTERS[index / 16][index % 16];
        index += 1;
    }
    while index < 16 * CHANNELS + OTHERS {
        all[index] = OTHER_REGISTERS[index - 16 * CHANNELS];
        index += 1;
    }
    while index < all.len() {
        all[index] = DBG_REGISTERS[index - 16 * CHANNELS - OTHERS];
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
    /// Transfers issued whose write is still to come.
    in_flight: u32,
    /// Those of them whose read is still to come.
    unread: u32,
    /// For a channel paced by a pacing timer: the requests it has counted
    /// since it started, less the transfers it has issued, as DBG_CTDREQ
    /// reads.
    requests: u32,
    /// The cycle up to which it has counted them.
    counted: u64,
    /// The cycle it started at.
    started: u64,
    /// The cycles at which a transfer of its last read and wrote.
    read: Option<u64>,
    wrote: Option<u64>,
}

/// What paces a channel: TREQ_SEL (table 125).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Pacing {
    /// "Permanent request, for unpaced transfers".
    Permanent,
    /// A DREQ that carries words, by its index: see [`word_dreq`].
    Dreq(usize),
    /// The DREQ of a PWM slice's wraps, 0 to 7 for DREQ_PWM_WRAP0 to
    /// DREQ_PWM_WRAP7.
    Wrap(usize),
    /// A pacing timer, 0 to 3.
    Timer(usize),
}

/// A pacing timer, which requests X/Y times a cycle (table 145), counted
/// from the cycle it was last written.
#[derive(Clone, Copy, Default)]
struct Timer {
    x: u64,
    y: u64,
    since: u64,
}

impl Timer {
    /// Refuse a timer whose rate the datasheet does not give: it "can
    /// only generate TREQs at a rate of 1 per sys_clk (i.e. permanent
    /// TREQ) or less" (table 145).
    fn check(&self) -> Result<(), Refused> {
        if self.x > self.y {
            return Err(Refused::Unmodelled("a DMA pacing timer with X greater than Y"));
        }
        Ok(())
    }

    /// The requests in the cycles from [`Timer::since`] to before
    /// `cycle`, as a channel counts them, [`TO_COUNT`] late: an X/Y fraction of
    /// them.
    fn requests(&self, cycle: u64) -> u64 {
        // Y can be 0 too, as after reset.
        if self.x == 0 {
            return 0;
        }
        let cycles = u128::from(cycle.saturating_sub(self.since + TO_COUNT));
        (cycles * u128::from(self.x) / u128::from(self.y)) as u64
    }

    /// The first edge after `cycle` by which a channel counts another request,
    /// if the timer ever requests.
    fn next(&self, cycle: u64) -> Option<u64> {
        if self.x == 0 {
            return None;
        }
        let product = u128::from(self.requests(cycle) + 1) * u128::from(self.y);
        Some(self.since + TO_COUNT + product.div_ceil(u128::from(self.x)) as u64)
    }
}

impl Channel {
    /// What paces the channel, or what it is paced by that has no model.
    fn pacing(&self) -> Result<Pacing, Refused> {
        let treq = self.ctrl >> 15 & 0x3F;
        if let Some(index) = word_dreq(treq as usize) {
            return Ok(Pacing::Dreq(index));
        }
        match treq {
            PERMANENT => Ok(Pacing::Permanent),
            treq @ TREQ_TIMER0.. => Ok(Pacing::Timer((treq - TREQ_TIMER0) as usize)),
            dreq if (DREQ_PWM_WRAP0..DREQ_PWM_WRAP0 + PWM_DREQS).contains(&(dreq as usize)) => {
                Ok(Pacing::Wrap(dreq as usize - DREQ_PWM_WRAP0))
            }
            dreq @ ..DREQS => {
                let (_, what) = UNMODELLED_DREQS
                    .into_iter()
                    .find(|&(number, _)| number == dreq)
                    .expect("the DREQs without a model are those the others leave");
                Err(Refused::Unmodelled(what))
            }
            _ => Err(Refused::Unmodelled("a DMA channel paced by a DREQ the RP2040 does not have")),
        }
    }

    /// Add `requests` to the counter of requests, which saturates.
    fn requests_add(&mut self, requests: u64) {
        let requests = u64::from(self.requests) + requests;
        self.requests = requests.min(MAX_REQUESTS.into()) as u32;
    }

    /// Whether the channel is busy and paced by `pacing`.
    fn busy_with(&self, pacing: Pacing) -> bool {
        self.busy && self.pacing() == Ok(pacing)
    }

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

    /// Whether the channel has started with no transfers to do, and is still to
    /// complete.
    fn is_empty(&self) -> bool {
        self.busy && self.count == 0 && self.in_flight == 0
    }

    /// Whether the channel has a transfer to issue, if its pacing allows.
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

/// A transfer the DMA has issued, which reads at the cycle `due`.
#[derive(Clone, Copy)]
struct Issued {
    due: u64,
    channel: usize,
    read: u32,
    write: u32,
    size: Size,
}

/// A transfer that has read, and is to write `value` at `addr` at the cycle
/// `due`.
#[derive(Clone, Copy)]
struct Reading {
    due: u64,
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
    /// The DREQs of the PIO blocks, the SPIs, the UARTs and the I2Cs, by
    /// their indices: see [`word_dreq`].
    dreqs: [Dreq; WORD_DREQS],
    /// The DREQs of the PWM's wraps.
    wraps: [Pulse; PWM_DREQS],
    /// The DREQs last said to pace a busy channel, one bit each: those of
    /// the PIO blocks, the SPIs and the I2Cs and then those of the PWM. The
    /// nets show a drive only once the access is over, so they cannot say.
    served: u64,
    timers: [Timer; TIMERS],
    requests: Requests,
    sniffer: Sniffer,
    /// The high priority channels still to be served in this round of
    /// the scheduler, one bit each, and whether its one low priority
    /// channel has been.
    round: u32,
    low_served: bool,
    /// The low priority channel served last.
    last_low: usize,
    /// The transfers that are to read, and those that have read and are to
    /// write, the oldest first.
    issued: VecDeque<Issued>,
    reading: VecDeque<Reading>,
    /// The cycle of the last step, which issues one transfer, and has one read
    /// and one write.
    stepped: Option<u64>,
}

impl Dma {
    /// The DMA after reset, with the numbers of its interrupts IRQ_0 and
    /// IRQ_1, the DREQs of the PIO blocks, the SPIs and the I2Cs, and those of
    /// the PWM's wraps.
    pub(crate) fn new(
        interrupts: [u32; 2],
        dreqs: [Dreq; WORD_DREQS],
        wraps: [Pulse; PWM_DREQS],
    ) -> Self {
        Dma {
            channels: [Channel::default(); CHANNELS],
            intr: 0,
            inte: [0; 2],
            intf: [0; 2],
            interrupts,
            dreqs,
            wraps,
            served: 0,
            timers: [Timer::default(); TIMERS],
            requests: Requests::default(),
            sniffer: Sniffer::default(),
            round: 0,
            low_served: false,
            last_low: CHANNELS - 1,
            issued: VecDeque::new(),
            reading: VecDeque::new(),
            stepped: None,
        }
    }

    /// Count the requests of the pacing timers that busy channels are
    /// paced by, in the cycles before `cycle`.
    fn count(&mut self, cycle: u64) {
        for channel in &mut self.channels {
            if let (true, Ok(Pacing::Timer(timer))) = (channel.busy, channel.pacing()) {
                let timer = &self.timers[timer];
                channel.requests_add(timer.requests(cycle) - timer.requests(channel.counted));
                channel.counted = cycle;
            }
        }
    }

    /// Count the requests of the timers, and the pulses of the PWM's
    /// wraps, that busy channels are paced by, in the cycles before
    /// `bus.cycle`.
    fn count_all(&mut self, bus: &BusCx) {
        self.count(bus.cycle);
        for channel in &mut self.channels {
            if let (true, Ok(Pacing::Wrap(wrap))) = (channel.busy, channel.pacing()) {
                let wrap = &self.wraps[wrap];
                channel.requests_add(wrap.pulses(bus.nets, bus.clock, channel.counted, bus.cycle));
                channel.counted = bus.cycle;
            }
        }
    }

    /// The transfers channel `index` may issue at the edge `bus.cycle`, as
    /// its pacing allows: as many as its counter of requests (section
    /// 2.5.3.2). With the timers' requests counted.
    ///
    /// For a DREQ of a PIO block, an SPI, a UART or an I2C, that is the words
    /// the FIFO has room for or holds, as the DMA sees them, less the transfers
    /// that the words do not show yet: those that are still to access the FIFO,
    /// and one that does at this edge, which they show from the next.
    fn credits(&self, index: usize, bus: &BusCx) -> u32 {
        let channel = &self.channels[index];
        match channel.pacing() {
            Ok(Pacing::Permanent) => u32::MAX,
            Ok(Pacing::Timer(_) | Pacing::Wrap(_)) => channel.requests,
            Ok(Pacing::Dreq(dreq)) => {
                if bus.cycle < channel.started + TO_DREQ {
                    return 0;
                }
                let words = self.dreqs[dreq].words_before(bus.nets, bus.clock, bus.cycle);
                let (coming, accessed) = match is_tx(dreq) {
                    true => (channel.in_flight, channel.wrote),
                    false => (channel.unread, channel.read),
                };
                words.saturating_sub(coming + u32::from(accessed == Some(bus.cycle)))
            }
            Err(_) => 0,
        }
    }

    /// The channels that request a transfer at the edge `bus.cycle`, one
    /// bit each: those with a transfer to issue that their pacing allows.
    fn requesting(&mut self, bus: &BusCx) -> u32 {
        self.count_all(bus);
        (0..CHANNELS)
            .filter(|&index| self.channels[index].ready() && self.credits(index, bus) > 0)
            .fold(0, |requesting, index| requesting | 1 << index)
    }

    /// What the channels that have a transfer to issue but no request wait
    /// for, after the edge `bus.cycle`: a change of the words of their
    /// DREQs, and the edge their timers next request at. The next edge if
    /// a DREQ's words changed at this one, as the DMA sees that only then,
    /// or if the channel accesses the FIFO at this one, which
    /// [`Dma::credits`] counts from the next. A FIFO that passes the word
    /// on at once, as an I2C does, shows no change of its words.
    fn waits(&mut self, bus: &BusCx) -> (Vec<NetId>, Option<u64>) {
        self.count_all(bus);
        let (mut nets, mut next) = (Vec::new(), None::<u64>);
        for channel in self.channels.iter().filter(|channel| channel.ready()) {
            let edge = match channel.pacing() {
                Ok(Pacing::Dreq(index)) => {
                    let dreq = &self.dreqs[index];
                    nets.extend(dreq.nets());
                    let seen = dreq.words_before(bus.nets, bus.clock, bus.cycle);
                    let accessed = if is_tx(index) { channel.wrote } else { channel.read };
                    let changing = dreq.words(bus.nets) != seen || accessed == Some(bus.cycle);
                    let first = channel.started + TO_DREQ;
                    match bus.cycle < first {
                        true => Some(first),
                        false => changing.then_some(bus.cycle + 1),
                    }
                }
                Ok(Pacing::Timer(timer)) => self.timers[timer].next(bus.cycle),
                // A pulse driven at this edge is seen at the next.
                Ok(Pacing::Wrap(wrap)) => {
                    let wrap = &self.wraps[wrap];
                    nets.push(wrap.net());
                    wrap.high(bus.nets).then_some(bus.cycle + 1)
                }
                _ => None,
            };
            next = match (next, edge) {
                (Some(next), Some(edge)) => Some(next.min(edge)),
                (next, edge) => next.or(edge),
            };
        }
        (nets, next)
    }

    /// Say on each DREQ of the PIO blocks, the SPIs, the UARTs, the I2Cs, the
    /// ADC and the PWM whether a busy channel is paced by it.
    ///
    /// The clocks hear whether any channel is busy.
    fn serve(&mut self, cx: &mut BusCx) {
        let busy = self.channels.iter().any(|channel| channel.busy);
        if cx.shared::<Shared>().dma_busy != busy {
            cx.shared_mut::<Shared>().dma_busy = busy;
        }
        let served =
            self.channels.iter().filter(|channel| channel.busy).fold(0, |served, channel| {
                match channel.pacing() {
                    Ok(Pacing::Dreq(index)) => served | 1 << index,
                    Ok(Pacing::Wrap(index)) => served | 1 << (WORD_DREQS + index),
                    _ => served,
                }
            });
        let changed = served ^ self.served;
        if changed == 0 {
            return;
        }
        for (index, dreq) in self.dreqs.iter().enumerate() {
            if changed >> index & 1 != 0 {
                dreq.serve(served >> index & 1 != 0, cx);
            }
        }
        for (index, wrap) in self.wraps.iter().enumerate() {
            let bit = WORD_DREQS + index;
            if changed >> bit & 1 != 0 {
                wrap.serve(served >> bit & 1 != 0, cx);
            }
        }
        self.served = served;
    }

    /// DBG_CTDREQ of channel `index`: its counter of requests, which is 0
    /// while it is not busy.
    fn ctdreq(&mut self, index: usize, bus: &BusCx) -> Result<u32, Refused> {
        self.count_all(bus);
        if !self.channels[index].busy {
            return Ok(0);
        }
        match self.channels[index].pacing()? {
            Pacing::Permanent => {
                Err(Refused::Unmodelled("DBG_CTDREQ of a DMA channel with a permanent request"))
            }
            Pacing::Timer(_) | Pacing::Wrap(_) => Ok(self.channels[index].requests),
            Pacing::Dreq(_) => Ok(self.credits(index, bus).min(MAX_REQUESTS)),
        }
    }

    /// Write TIMERn at `cycle`: the timer counts its requests from then.
    fn timer_write(&mut self, index: usize, value: u32, cycle: u64) -> Result<(), Refused> {
        self.count(cycle);
        let (x, y) = (u64::from(value >> 16), u64::from(value & 0xFFFF));
        let timer = Timer { x, y, since: cycle };
        if self.channels.iter().any(|channel| channel.busy_with(Pacing::Timer(index))) {
            timer.check()?;
        }
        self.timers[index] = timer;
        Ok(())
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

    /// Start a channel at `cycle`, as a trigger does: unless it is
    /// disabled or busy already (section 2.5.2). It starts the sequence
    /// TRANS_COUNT was last written with, and counts its timer's requests
    /// from `cycle`.
    fn start(&mut self, index: usize, cycle: u64) -> Result<(), Refused> {
        let channel = &self.channels[index];
        if channel.ctrl & EN == 0 || channel.busy {
            return Ok(());
        }
        match channel.pacing()? {
            Pacing::Permanent => {}
            // "multiple channels should not be connected to the same DREQ"
            // (section 2.5.3.2).
            pacing @ (Pacing::Dreq(_) | Pacing::Wrap(_)) => {
                if self.channels.iter().any(|other| other.busy_with(pacing)) {
                    return Err(Refused::Unmodelled("two busy DMA channels paced by one DREQ"));
                }
            }
            Pacing::Timer(timer) => self.timers[timer].check()?,
        }
        let channel = &mut self.channels[index];
        channel.count = channel.reload;
        channel.busy = true;
        (channel.requests, channel.counted, channel.started) = (0, cycle, cycle);
        Ok(())
    }

    /// The trigger register of a channel was written with `value`: start
    /// it, or for 0, a null trigger, which raises its interrupt if it has
    /// IRQ_QUIET (section 2.5.2.3).
    fn trigger(&mut self, index: usize, value: u32, cycle: u64) -> Result<(), Refused> {
        if value != 0 {
            return self.start(index, cycle);
        }
        if self.channels[index].ctrl & IRQ_QUIET != 0 {
            self.intr |= 1 << index;
        }
        Ok(())
    }

    /// The last transfer of a channel's sequence has written: it is no
    /// longer busy, raises its interrupt unless it has IRQ_QUIET, and
    /// starts the channel CHAIN_TO names, unless that is itself (section
    /// 2.5.2.2), at `cycle`.
    fn complete(&mut self, index: usize, cycle: u64) -> Result<(), Refused> {
        let channel = &mut self.channels[index];
        channel.busy = false;
        if channel.ctrl & IRQ_QUIET == 0 {
            self.intr |= 1 << index;
        }
        match (channel.ctrl >> 11 & 0xF) as usize {
            next if next == index => Ok(()),
            next if next < CHANNELS => self.start(next, cycle),
            _ => Err(Refused::Unmodelled("chaining to a DMA channel the DMA does not have")),
        }
    }

    /// A bus error halts the channel and raises its interrupt, IRQ_QUIET or
    /// not (table 125).
    /// Its transfers that are in flight end with it.
    fn halt(&mut self, index: usize, error: u32) {
        let channel = &mut self.channels[index];
        channel.errors |= error;
        channel.busy = false;
        (channel.in_flight, channel.unread) = (0, 0);
        self.issued.retain(|issued| issued.channel != index);
        self.reading.retain(|reading| reading.channel != index);
        self.intr |= 1 << index;
    }

    /// The channel to issue a transfer for, of those requesting, `ready`,
    /// if any. In each round, every high priority channel that requests
    /// is served, then one low priority channel, in turn (table 125,
    /// HIGH_PRIORITY).
    fn pick(&mut self, ready: u32) -> Option<usize> {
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

    /// Issue a transfer at the edge `bus.cycle` for the next channel that
    /// requests one: its addresses move on to the next transfer, and its
    /// counter of requests goes down by one.
    fn issue(&mut self, bus: &BusCx) -> Result<(), Refused> {
        let requesting = self.requesting(bus);
        let Some(index) = self.pick(requesting) else { return Ok(()) };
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
        channel.unread += 1;
        if let Ok(Pacing::Timer(_) | Pacing::Wrap(_)) = channel.pacing() {
            channel.requests -= 1;
        }
        let (due, size) = (bus.cycle + TO_READ, channel.size());
        self.issued.push_back(Issued { due, channel: index, read, write, size });
        Ok(())
    }

    /// The cycle at which a transfer on its way next reads or writes, or a
    /// channel without transfers completes.
    fn next_due(&self) -> Option<u64> {
        let read = self.issued.front().map(|issued| issued.due);
        let written = self.reading.front().map(|reading| reading.due);
        let empty = self.channels.iter().filter(|channel| channel.is_empty());
        let completed = empty.map(|channel| channel.started + 1);
        read.into_iter().chain(written).chain(completed).min()
    }

    /// Complete the channels that started before `cycle` with no transfers.
    fn empty_complete(&mut self, cycle: u64) -> Result<(), Refused> {
        for index in 0..CHANNELS {
            let channel = &self.channels[index];
            if channel.is_empty() && channel.started < cycle {
                self.complete(index, cycle)?;
            }
        }
        Ok(())
    }

    /// The read of an issued transfer is over at `cycle`: what it read is to
    /// be written, swapped if the channel has BSWAP. The sniffer sees it so.
    fn read_done(&mut self, issued: Issued, read: Result<u32, BusError>, cycle: u64) {
        let channel = &mut self.channels[issued.channel];
        let value = match read {
            Ok(value) => value,
            Err(_) => {
                // The channel halts at the read that failed.
                (channel.read_addr, channel.write_addr) = (issued.read, issued.write);
                self.halt(issued.channel, READ_ERROR);
                return;
            }
        };
        channel.unread -= 1;
        channel.read = Some(cycle);
        let sniffed = channel.ctrl & SNIFF_EN != 0;
        let swapped = channel.ctrl & BSWAP != 0;
        let (channel, addr, size) = (issued.channel, issued.write, issued.size);
        let value = if swapped { bytes_swapped(value, size) } else { value };
        self.reading.push_back(Reading { due: cycle + TO_WRITE, channel, addr, size, value });
        if sniffed && self.sniffer.is_on(channel) {
            self.sniffer.observe(value, size);
        }
    }

    /// A transfer has written at `cycle`: the last of a sequence completes
    /// it.
    fn written(
        &mut self,
        reading: Reading,
        written: Result<(), BusError>,
        cycle: u64,
    ) -> Result<(), Refused> {
        let index = reading.channel;
        let channel = &mut self.channels[index];
        if written.is_err() {
            channel.write_addr = reading.addr;
            self.halt(index, WRITE_ERROR);
            return Ok(());
        }
        channel.in_flight -= 1;
        channel.wrote = Some(cycle);
        // An abort leaves the count at 0 with the write in flight.
        channel.count = channel.count.saturating_sub(1);
        if channel.busy && channel.count == 0 && channel.in_flight == 0 {
            return self.complete(index, cycle);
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
    fn csr_write(&mut self, index: usize, csr: Csr, value: u32) -> Result<(), Refused> {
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
                if channel.busy && (value ^ channel.ctrl) >> 15 & 0x3F != 0 {
                    return Err(Refused::Unmodelled("a change of a busy DMA channel's TREQ_SEL"));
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
        let read = self.register_read(offset, cx);
        self.serve(cx);
        read
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let written = self.register_write(offset, value, cx.cycle);
        self.request(cx.cycle);
        self.serve(cx);
        written
    }

    fn clears(&self, offset: u32) -> u32 {
        match offset {
            INTR | INTS0 | INTS1 => !0,
            // CTRL, in each of a channel's aliases.
            _ if offset < CHANNEL * CHANNELS as u32
                && matches!(
                    ALIASES[(offset % CHANNEL / 0x10) as usize][(offset % 0x10 / 4) as usize],
                    Csr::Ctrl
                ) =>
            {
                READ_ERROR | WRITE_ERROR
            }
            _ => 0,
        }
    }

    fn reset(&mut self) {
        let new = Dma::new(self.interrupts, self.dreqs, self.wraps);
        *self = Dma { requests: self.requests, served: self.served, ..new };
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle))
    }
}

impl Dma {
    fn register_read(&mut self, offset: u32, cx: &BusCx) -> Result<u32, Refused> {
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
            TIMER..MULTI_CHAN_TRIGGER => {
                let timer = &self.timers[((offset - TIMER) / 4) as usize];
                Ok((timer.x << 16 | timer.y) as u32)
            }
            // Type SC in table 146.
            #[expect(
                clippy::match_same_arms,
                reason = "the registers read 0 for different reasons"
            )]
            MULTI_CHAN_TRIGGER => Ok(0),
            SNIFF_CTRL => Ok(self.sniffer.ctrl()),
            SNIFF_DATA => Ok(self.sniffer.data()),
            // Erratum RP2040-E13: "the ABORT bit does not wait for these
            // in-flight transfers to complete before clearing".
            CHAN_ABORT => Ok(0),
            N_CHANNELS => Ok(CHANNELS as u32),
            _ if (DBG..DBG + CHANNEL * CHANNELS as u32).contains(&offset) => {
                let index = ((offset - DBG) / CHANNEL) as usize;
                match offset % CHANNEL {
                    0 => self.ctdreq(index, cx),
                    4 => Ok(self.channels[index].reload),
                    _ => Err(Refused::NoModel),
                }
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn register_write(&mut self, offset: u32, value: u32, cycle: u64) -> Result<(), Refused> {
        if offset < CHANNEL * CHANNELS as u32 {
            let index = (offset / CHANNEL) as usize;
            let slot = (offset % 0x10 / 4) as usize;
            self.csr_write(index, ALIASES[(offset % CHANNEL / 0x10) as usize][slot], value)?;
            return if slot == 3 { self.trigger(index, value, cycle) } else { Ok(()) };
        }
        let channels = (1 << CHANNELS) - 1;
        match offset {
            // Write one to clear, at any of the three (table 138).
            INTR | INTS0 | INTS1 => self.intr &= !value,
            INTE0 => self.inte[0] = value & 0xFFFF,
            INTF0 => self.intf[0] = value & 0xFFFF,
            INTE1 => self.inte[1] = value & 0xFFFF,
            INTF1 => self.intf[1] = value & 0xFFFF,
            TIMER..MULTI_CHAN_TRIGGER => {
                self.timer_write(((offset - TIMER) / 4) as usize, value, cycle)?;
            }
            MULTI_CHAN_TRIGGER => {
                for index in (0..CHANNELS).filter(|&index| value & channels & 1 << index != 0) {
                    self.start(index, cycle)?;
                }
            }
            SNIFF_CTRL => self.sniffer.ctrl_write(value)?,
            SNIFF_DATA => self.sniffer.data_write(value),
            CHAN_ABORT => {
                for index in (0..CHANNELS).filter(|&index| value & channels & 1 << index != 0) {
                    self.abort(index);
                }
            }
            N_CHANNELS => return Err(Refused::Unmodelled("a write to a read-only register")),
            _ if (DBG..DBG + CHANNEL * CHANNELS as u32).contains(&offset) => match offset % CHANNEL
            {
                // "Write any value: clears the counter, and cause channel
                // to re-initiate DREQ handshake" (table 152).
                0 => {
                    return Err(Refused::Unmodelled(
                        "a write to DBG_CTDREQ, which restarts the DREQ handshake",
                    ));
                }
                4 => return Err(Refused::Unmodelled("a write to a read-only register")),
                _ => return Err(Refused::NoModel),
            },
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}

/// What the DMA does over time: a step at each cycle at which it has a
/// transfer that is to read or write, or one to issue that its pacing allows,
/// and none otherwise.
pub(crate) async fn run(cx: Cx<Bus<Dma>>) {
    loop {
        let (work, stepped, (nets, next)) = cx.access(|dma, bus| {
            let dma = &mut dma.block;
            dma.serve(bus);
            let due = dma.next_due();
            if due.is_some_and(|due| due <= bus.cycle) || dma.requesting(bus) != 0 {
                return (true, dma.stepped, (Vec::new(), None));
            }
            let (nets, next) = dma.waits(bus);
            (false, dma.stepped, (nets, next.into_iter().chain(due).min()))
        });
        let now = cx.now();
        if !work {
            let mut waits: Vec<_> = nets.into_iter().map(|net| cx.changed(net)).collect();
            waits.push(cx.written());
            waits.extend(next.map(|cycle| cx.until(cycle)));
            first(waits).await;
        } else if stepped == Some(now) {
            // A trigger after this cycle's step waits for the next.
            cx.until(now + 1).await;
        } else if let Err(what) = step(&cx).await {
            cx.fault(PeripheralFault::Unmodelled { what });
            return;
        }
    }
}

/// Whether `addr` is in "the special IOPORT address segment,
/// 0xd0000000...0xdfffffff" (section 2.3.1), which the processors reach through
/// a port of their own. The crossbar that the DMA is on has no port to it
/// (section 2.1).
fn on_io_port(addr: u32) -> bool {
    addr >> 28 == 0xD
}

/// One step: the oldest transfer that is to write does, the oldest that is to
/// read does, channels without transfers complete, and the next transfer is
/// issued.
async fn step(cx: &Cx<Bus<Dma>>) -> Result<(), &'static str> {
    let now = cx.now();
    let (reading, issued) = cx.regs(|dma| {
        let dma = &mut dma.block;
        let reading = dma.reading.pop_front_if(|reading| reading.due <= now);
        (reading, dma.issued.front().is_some_and(|issued| issued.due <= now))
    });
    if let Some(reading) = reading {
        let written = match on_io_port(reading.addr) {
            true => Err(BusError { addr: reading.addr }),
            false => {
                bus_wait(cx, reading.addr, true).await;
                cx.bus_write(reading.addr, reading.size, reading.value).await
            }
        };
        cx.access(|dma, bus| {
            let done = dma.block.written(reading, written, bus.cycle);
            dma.block.request(bus.cycle);
            dma.block.serve(bus);
            done
        })
        .map_err(unmodelled)?;
    }
    // The write may have failed, and halted the channel that was to read.
    let issued = cx.regs(|dma| issued.then(|| dma.block.issued.pop_front()).flatten());
    if let Some(issued) = issued {
        let read = match on_io_port(issued.read) {
            true => Err(BusError { addr: issued.read }),
            false => {
                bus_wait(cx, issued.read, false).await;
                cx.bus_read(issued.read, issued.size).await
            }
        };
        cx.access(|dma, bus| {
            dma.block.read_done(issued, read, bus.cycle);
            dma.block.request(bus.cycle);
            dma.block.serve(bus);
        });
    }
    cx.access(|dma, bus| {
        // The accesses can have waited for their answers. The next step comes a
        // cycle after that.
        dma.block.stepped = Some(bus.cycle);
        dma.block.empty_complete(bus.cycle)?;
        dma.block.request(bus.cycle);
        dma.block.issue(bus)
    })
    .map_err(unmodelled)
}

/// The wait states of an access of the DMA's.
async fn bus_wait(cx: &Cx<Bus<Dma>>, addr: u32, write: bool) {
    let waits = wait_states(addr, write);
    if waits > 0 {
        cx.until(cx.now() + u64::from(waits)).await;
    }
}

/// What a refusal of the DMA's own says has no model.
fn unmodelled(refused: Refused) -> &'static str {
    match refused {
        Refused::Unmodelled(what) => what,
        Refused::NoModel | Refused::BusError | Refused::Circuit { .. } => {
            unreachable!("the DMA's steps refuse only what has no model")
        }
    }
}
