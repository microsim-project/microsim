//! The DMA controller, whose channels copy data between memory and the
//! peripherals while the cores do something else: 12 on the RP2040
//! (RP2040-datasheet build 4c5ccacb2c2f section 2.5) and 16 on the RP2350
//! (RP2350 datasheet, build f6dffdf503a8, section 12.6). Sections and tables
//! are the RP2040's unless it says otherwise.
//!
//! Each channel has READ_ADDR, WRITE_ADDR, TRANS_COUNT and CTRL, which
//! appear four times in different orders. The last register of each order
//! is a trigger: a write there starts the channel (table 119). A channel
//! also starts when another that names it in CHAIN_TO completes, and
//! through MULTI_CHAN_TRIGGER.
//!
//! The DMA issues a transfer a cycle, from one of the channels that are
//! ready. It reads two cycles later, and writes what it read two cycles after
//! that, while the transfers after it are on their way. Each of the two waits
//! for the cores where they use the same port of the bus fabric, and for each
//! other: see [`microsim_core::chip::crossbar`]. An access that waits
//! for its answer, as one of the flash does on a miss in the cache, holds up
//! every other, of any channel. The channels take turns, those with
//! HIGH_PRIORITY first (table 125). The datasheet gives the rate, "one read
//! access and one write access, up to 32 bits in size, every clock cycle". It
//! does not give the cycles from a trigger to the first read and write, which
//! are as measured on an RP2040 B1, as are those from the last write of a
//! channel to the first of the one it chains to. READ_ADDR and WRITE_ADDR read
//! as the addresses of the next transfer, less those that are in flight. On the
//! RP2040 they do so also where they do not increment, as erratum RP2040-E12
//! has it.
//!
//! Nobody has measured these cycles on an RP2350, nor those below, and the
//! model gives it the RP2040's, without the waits for the cores. Only a change
//! of a FIFO of its PIO blocks has a transfer issued a cycle earlier, as its
//! datasheet says in section 11.1.1.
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
//!
//! # The RP2350
//!
//! Its channels can also step their addresses down or by two transfers, and
//! MODE of TRANS_COUNT has them start again by themselves or never end (RP2350
//! section 12.6.2.2.1). A channel with an error does not start until the error
//! is cleared (section 12.6.7.1), and CHAN_ABORT reads as 1 until the transfers
//! in flight are over (section 12.6.8.3). As errata RP2350-E5 and RP2350-E8
//! have it, a channel that is aborted or that starts with no transfers chains
//! only if no other channel has written since it did.
//!
//! Every channel, interrupt, timer and the sniffer are at their security level
//! after reset, Secure and privileged, and so are the accesses of the channels.
//! The registers SECCFG and those of the DMA's memory protection unit have no
//! model. An access with fewer rights to what needs them is a bus error.
//!
//! What the RP2350's datasheet leaves open faults too: a reserved MODE, an
//! endless channel or one that triggers itself with a count of 0, and starting
//! a channel that is being aborted.
// TODO: check on hardware what DBG_CTDREQ reads for a permanent request. On an
// RP2040 B1 it was 0 just after the trigger, and 26 after an abort.
// TODO: check on an RP2350 what MODE of TRANS_COUNT reads while a sequence of
// another mode runs, how READ_ADDR reads with a transfer in flight where it
// steps down or by two, and whether an abort raises the channel's interrupt.

use std::collections::VecDeque;
use std::ops::RangeInclusive;

use microsim_core::PeripheralFault;
use microsim_core::chip::crossbar;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, BusError, Rights, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::NetId;
use sniffer::{Sniffer, bytes_swapped};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused, Requests};
use crate::dreq::Source;

mod sniffer;

#[cfg(all(test, any(feature = "rp2040", feature = "rp2350")))]
mod tests;

/// What the DMA of a chip has of its own.
pub(crate) struct Variant {
    /// The registers the model implements.
    pub registers: &'static [Modelled],
    channels: usize,
    /// The distance of the registers from TIMER0 to N_CHANNELS from the
    /// RP2040's.
    shift: u32,
    /// The RP2350's layout of CTRL, MODE of TRANS_COUNT and what else the
    /// RP2350's datasheet has in section 12.6.1 as "Changes from RP2040".
    rp2350: bool,
}

#[cfg(feature = "rp2040")]
pub(crate) const RP2040: Variant =
    Variant { registers: &RP2040_REGISTERS, channels: 12, shift: 0, rp2350: false };

// TODO: the wait states of the APB, which the RP2350's processors do not have
// yet either.
#[cfg(feature = "rp2350")]
pub(crate) const RP2350: Variant =
    Variant { registers: &RP2350_REGISTERS, channels: 16, shift: RP2350_SHIFT, rp2350: true };

#[cfg(feature = "rp2350")]
const RP2350_SHIFT: u32 = 0x20;

impl Variant {
    /// The position of RING_SIZE in CTRL, from which on the chips have the same
    /// fields.
    fn upper(&self) -> u32 {
        if self.rp2350 { 8 } else { 6 }
    }
}

/// The registers of channel n follow those of channel 0 at this distance
/// (table 121).
const CHANNEL: u32 = 0x40;
const INTR: u32 = 0x400;
/// INTE0, INTF0 and INTS0 follow each other from 0x404, and those of the
/// other interrupts at this distance each.
const INTERRUPT: u32 = 0x10;
/// The RP2040's TIMER0, which TIMER1 to TIMER3 follow. See [`Variant::shift`]
/// for where the RP2350 has it and those after it.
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

/// A register of the DMA.
#[derive(Clone, Copy)]
enum Register {
    /// One of a channel's four, and whether it is a trigger.
    Csr {
        channel: usize,
        csr: Csr,
        trigger: bool,
    },
    Intr,
    /// Those of an interrupt of the DMA.
    Inte(usize),
    Intf(usize),
    Ints(usize),
    Timer(usize),
    MultiChanTrigger,
    SniffCtrl,
    SniffData,
    ChanAbort,
    NChannels,
    /// Those of a channel.
    Ctdreq(usize),
    Tcr(usize),
}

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

// The fields of CTRL that both chips have in the same place (table 125, and
// RP2350 table 1259).
const EN: u32 = 1 << 0;
const HIGH_PRIORITY: u32 = 1 << 1;
const WRITE_ERROR: u32 = 1 << 29;
const READ_ERROR: u32 = 1 << 30;
const AHB_ERROR: u32 = 1 << 31;
// Those above INCR_WRITE, or the RP2350's INCR_WRITE_REV, from RING_SIZE on:
// see [`Ctrl::upper`].
const RING_SEL: u32 = 1 << 4;
const IRQ_QUIET: u32 = 1 << 15;
const BSWAP: u32 = 1 << 16;
const SNIFF_EN: u32 = 1 << 17;
/// BUSY, which is read-only and above all the read-write ones.
const BUSY: u32 = 1 << 18;

/// TREQ_SEL's "Permanent request, for unpaced transfers".
const PERMANENT: u32 = 0x3F;
/// The first of TREQ_SEL's pacing timers, TIMER0 to TIMER3.
const TREQ_TIMER0: u32 = 59;

/// The most a channel's counter of requests counts to: DBG_CTDREQ has six
/// bits (table 152), and the counter saturates (section 2.5.3.2).
const MAX_REQUESTS: u32 = 63;

/// The most transfers on their way at a time.
///
/// An RP2040 B1 has read five words of a FIFO as its first write to the APB is
/// under way.
const IN_FLIGHT: usize = 5;
/// The cycles from the start of a channel to the first transfer that a DREQ of
/// a FIFO allows.
const TO_DREQ: u64 = 2;
/// The cycles by which a channel counts a timer's requests later than they are.
const TO_COUNT: u64 = 1;

/// The registers of channel `$n`. "Note this field resets to 0, so channels 1
/// and above will chain to channel 0 by default" (RP2350 table 1259, CHAIN_TO),
/// as on an RP2040 B1.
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

/// The registers of the channels `$n`, and after them INTR, then INTE, INTF and
/// INTS of the interrupts `$line`, then `$others`, and the channels' debug
/// registers.
macro_rules! registers {
    ([$($n:literal),*], [$($line:literal),*], $others:expr) => {{
        let channels = [$(channel!($n)),*];
        let interrupts = [$([
            Modelled {
                name: concat!("INTE", $line),
                offset: INTR + INTERRUPT * $line + 0x4,
                reset: Some(0),
            },
            Modelled {
                name: concat!("INTF", $line),
                offset: INTR + INTERRUPT * $line + 0x8,
                reset: Some(0),
            },
            Modelled {
                name: concat!("INTS", $line),
                offset: INTR + INTERRUPT * $line + 0xC,
                reset: Some(0),
            },
        ]),*];
        let debug = [$([
            Modelled {
                name: concat!("CH", $n, "_DBG_CTDREQ"),
                offset: DBG + CHANNEL * $n,
                reset: Some(0),
            },
            Modelled {
                name: concat!("CH", $n, "_DBG_TCR"),
                offset: DBG + CHANNEL * $n + 4,
                reset: Some(0),
            },
        ]),*];
        joined(channels.as_flattened(), interrupts.as_flattened(), &$others, debug.as_flattened())
    }};
}

/// The registers from TIMER0 to N_CHANNELS, `shift` from the RP2040's.
const fn others(shift: u32) -> [Modelled; OTHERS] {
    [
        Modelled { name: "TIMER0", offset: TIMER + shift, reset: Some(0) },
        Modelled { name: "TIMER1", offset: TIMER + shift + 4, reset: Some(0) },
        Modelled { name: "TIMER2", offset: TIMER + shift + 8, reset: Some(0) },
        Modelled { name: "TIMER3", offset: TIMER + shift + 12, reset: Some(0) },
        Modelled { name: "MULTI_CHAN_TRIGGER", offset: MULTI_CHAN_TRIGGER + shift, reset: Some(0) },
        Modelled { name: "SNIFF_CTRL", offset: SNIFF_CTRL + shift, reset: Some(0) },
        Modelled { name: "SNIFF_DATA", offset: SNIFF_DATA + shift, reset: Some(0) },
        Modelled { name: "CHAN_ABORT", offset: CHAN_ABORT + shift, reset: Some(0) },
        // "undef" in table 151 and RP2350 table 1291: the model has its
        // channels.
        Modelled { name: "N_CHANNELS", offset: N_CHANNELS + shift, reset: None },
    ]
}

const OTHERS: usize = 9;

/// How many registers `channels` channels and `interrupts` interrupts make.
const fn registers_count(channels: usize, interrupts: usize) -> usize {
    (16 + 2) * channels + 1 + 3 * interrupts + OTHERS
}

/// The registers in one list, in the order of the description.
const fn joined<const N: usize>(
    channels: &[Modelled],
    interrupts: &[Modelled],
    others: &[Modelled],
    debug: &[Modelled],
) -> [Modelled; N] {
    let intr = [Modelled { name: "INTR", offset: INTR, reset: Some(0) }];
    let lists = [channels, &intr, interrupts, others, debug];
    let mut all = [others[0]; N];
    let (mut list, mut index, mut at) = (0, 0, 0);
    while list < lists.len() {
        if index == lists[list].len() {
            (list, index) = (list + 1, 0);
        } else {
            all[at] = lists[list][index];
            (index, at) = (index + 1, at + 1);
        }
    }
    assert!(at == N);
    all
}

#[cfg(feature = "rp2040")]
const RP2040_REGISTERS: [Modelled; registers_count(12, 2)] =
    registers!([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], [0, 1], others(0));

#[cfg(feature = "rp2350")]
const RP2350_REGISTERS: [Modelled; registers_count(16, 4)] = registers!(
    [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15],
    [0, 1, 2, 3],
    others(RP2350_SHIFT)
);

/// CTRL of a channel, as its last write left it.
#[derive(Clone, Copy)]
struct Ctrl {
    /// The read-write fields.
    fields: u32,
    /// The fields from RING_SIZE on, which the RP2350 has two bits above
    /// where the RP2040 has them.
    upper: u32,
    /// What a transfer adds to each address.
    read_step: u32,
    write_step: u32,
    pacing: Pacing,
}

impl Ctrl {
    fn new(variant: &Variant, value: u32) -> Ctrl {
        let shift = variant.upper();
        // Everything below BUSY.
        let fields = value & ((BUSY << shift) - 1);
        let upper = fields >> shift;
        let bytes = 1u32 << (fields >> 2 & 3);
        // INCR_READ and INCR_WRITE, each with its REV on the RP2350: "it
        // increments by transfer size times -1, 0, 1 or 2" (RP2350 section
        // 12.6.2.1.1).
        let step = |incr: u32| match (incr & 1 != 0, variant.rp2350 && incr & 2 != 0) {
            (false, false) => 0,
            (true, false) => bytes,
            (true, true) => bytes.wrapping_neg(),
            (false, true) => 2 * bytes,
        };
        let (read, write) = (fields >> 4, fields >> if variant.rp2350 { 6 } else { 5 });
        let pacing = match upper >> 9 & 0x3F {
            PERMANENT => Pacing::Permanent,
            treq @ TREQ_TIMER0.. => Pacing::Timer((treq - TREQ_TIMER0) as usize),
            dreq => Pacing::Dreq(dreq as usize),
        };
        Ctrl { fields, upper, read_step: step(read), write_step: step(write), pacing }
    }

    /// Whether the fields of `flag`, one below RING_SIZE, are set.
    fn has(&self, flag: u32) -> bool {
        self.fields & flag != 0
    }

    /// The same of one above it.
    fn has_upper(&self, flag: u32) -> bool {
        self.upper & flag != 0
    }

    /// The size of each transfer, in bytes, from DATA_SIZE.
    fn bytes(&self) -> u32 {
        1 << (self.fields >> 2 & 3)
    }

    fn size(&self) -> Size {
        match self.fields >> 2 & 3 {
            0 => Size::Byte,
            1 => Size::Half,
            _ => Size::Word,
        }
    }

    fn chain_to(&self) -> usize {
        (self.upper >> 5 & 0xF) as usize
    }

    /// The mask of the ring that the read address, or else the write address,
    /// wraps on: RING_SIZE of its lower bits, if RING_SEL names it (table 125).
    fn ring(&self, write: bool) -> Option<u32> {
        let size = self.upper & 0xF;
        (size != 0 && self.has_upper(RING_SEL) == write).then(|| (1 << size) - 1)
    }
}

/// What a channel does as it gets to the end of its sequence: MODE of the
/// RP2350's TRANS_COUNT (RP2350 table 1258). The RP2040 has no other than the
/// first.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// It halts.
    Normal,
    /// It "immediately re-triggers itself".
    TriggerSelf,
    /// It does not count its transfers, and so never gets there.
    Endless,
}

/// The position of MODE in the RP2350's TRANS_COUNT, above COUNT.
const MODE: u32 = 28;
const COUNT: u32 = (1 << MODE) - 1;

/// A channel's registers and progress.
#[derive(Clone, Copy)]
struct Channel {
    /// The addresses of the next transfer to be issued.
    read_addr: u32,
    write_addr: u32,
    /// The transfers of the sequence that are still to be written, or COUNT of
    /// an endless one.
    count: u32,
    /// MODE of the sequence.
    mode: Mode,
    /// What TRANS_COUNT was last written with: the length of the next
    /// sequence, as DBG_TCR shows it.
    reload: u32,
    ctrl: Ctrl,
    /// READ_ERROR and WRITE_ERROR.
    errors: u32,
    busy: bool,
    /// Its bit of CHAN_ABORT, on the RP2350.
    aborting: bool,
    /// Transfers issued whose write is still to come.
    in_flight: u32,
    /// Those of them whose read is still to come.
    unread: u32,
    /// For a channel paced by a pacing timer or a [`Source::Pulse`]: the
    /// requests it has counted since it started, less the transfers it has
    /// issued, as DBG_CTDREQ reads.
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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Pacing {
    /// "Permanent request, for unpaced transfers".
    Permanent,
    /// A DREQ, by its number (table 120, and RP2350 table 1254). The chip may
    /// not have it.
    Dreq(usize),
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
    /// The channel after reset, with `ctrl` in CTRL.
    fn new(ctrl: Ctrl) -> Channel {
        Channel {
            read_addr: 0,
            write_addr: 0,
            count: 0,
            mode: Mode::Normal,
            reload: 0,
            ctrl,
            errors: 0,
            busy: false,
            aborting: false,
            in_flight: 0,
            unread: 0,
            requests: 0,
            counted: 0,
            started: 0,
            read: None,
            wrote: None,
        }
    }

    /// Add `requests` to the counter of requests, which saturates.
    fn requests_add(&mut self, requests: u64) {
        let requests = u64::from(self.requests) + requests;
        self.requests = requests.min(MAX_REQUESTS.into()) as u32;
    }

    /// Whether the channel is busy and paced by `pacing`.
    fn busy_with(&self, pacing: Pacing) -> bool {
        self.busy && self.ctrl.pacing == pacing
    }

    /// Whether the channel has started with no transfers to do, and is still to
    /// complete.
    fn is_empty(&self) -> bool {
        self.busy && self.count == 0 && self.in_flight == 0
    }

    /// Whether the channel has a transfer to issue, if its pacing allows.
    fn ready(&self) -> bool {
        let left = match self.mode {
            Mode::Endless => self.count > 0,
            _ => self.count > self.in_flight,
        };
        self.busy && self.ctrl.has(EN) && left
    }

    /// CTRL as it reads.
    fn ctrl(&self, variant: &Variant) -> u32 {
        let error = if self.errors != 0 { AHB_ERROR } else { 0 };
        let busy = if self.busy { BUSY << variant.upper() } else { 0 };
        error | self.errors | busy | self.ctrl.fields
    }

    /// TRANS_COUNT as it reads.
    fn trans_count(&self) -> u32 {
        let mode = match self.mode {
            Mode::Normal => 0,
            Mode::TriggerSelf => 1,
            Mode::Endless => 15,
        };
        mode << MODE | self.count
    }

    /// READ_ADDR or WRITE_ADDR as it reads: the address of the next transfer
    /// to be issued, "adjusted downward by the number of in-flight transfers"
    /// (RP2040-datasheet appendix B.3.1). On the RP2350 that "is disabled for
    /// address-wrapping and non-incrementing transfers" (RP2350 section
    /// 12.6.1).
    fn addr_shown(&self, variant: &Variant, write: bool) -> u32 {
        let (addr, step) = match write {
            false => (self.read_addr, self.ctrl.read_step),
            true => (self.write_addr, self.ctrl.write_step),
        };
        let back = match variant.rp2350 {
            false => self.ctrl.bytes(),
            true if self.ctrl.ring(write).is_some() => 0,
            true => step,
        };
        addr.wrapping_sub(self.in_flight.wrapping_mul(back))
    }

    /// Move the addresses on to the next transfer, each wrapped on the ring if
    /// it has one (table 125).
    fn advance(&mut self) {
        let next = |addr: u32, step: u32, ring: Option<u32>| {
            let next = addr.wrapping_add(step);
            ring.map_or(next, |mask| addr & !mask | next & mask)
        };
        let ctrl = &self.ctrl;
        self.read_addr = next(self.read_addr, ctrl.read_step, ctrl.ring(false));
        self.write_addr = next(self.write_addr, ctrl.write_step, ctrl.ring(true));
    }
}

/// A transfer that the DMA has issued, which is to read.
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
    /// The first cycle in which its address can go out.
    from: u64,
    addr: u32,
    size: Size,
    value: u32,
}

/// A transfer that waits for its turn on the bus.
trait Transfer {
    /// The first cycle in which its address can go out.
    fn from(&self) -> u64;
}

impl Transfer for Issued {
    fn from(&self) -> u64 {
        0
    }
}

impl Transfer for Reading {
    fn from(&self) -> u64 {
        self.from
    }
}

/// The read or the write of a transfer, whose address is on the bus.
#[derive(Clone, Copy)]
struct Access<T> {
    of: T,
    /// The bus refuses the address.
    refused: bool,
    /// The last cycle of its data: none as long as it waits for its port.
    done: Option<u64>,
}

/// The reads or the writes of the transfers that are on their way.
#[derive(Clone)]
struct Queue<T> {
    /// The port of the bus that they use: see [`crossbar`].
    master: usize,
    /// How long after the last cycle of its data an access is made: a write a
    /// cycle, and a read none, as on an RP2040 B1.
    late: u64,
    /// Those to come, the oldest first.
    next: VecDeque<T>,
    /// Those whose address is on the bus, the oldest first. One more can go out
    /// in the last cycle of the one before.
    accesses: VecDeque<Access<T>>,
}

impl<T: Copy + Transfer> Queue<T> {
    fn new(master: usize, late: u64) -> Queue<T> {
        Queue { master, late, next: VecDeque::new(), accesses: VecDeque::new() }
    }

    fn len(&self) -> usize {
        self.next.len() + self.accesses.len()
    }

    fn retain(&mut self, keeps: impl Fn(&T) -> bool) {
        self.next.retain(&keeps);
        self.accesses.retain(|access| keeps(&access.of));
    }

    /// Find out which of them have got their ports before `cycle`, the one
    /// being processed.
    fn follow(&mut self, bus: &mut BusCx) {
        // The crossbar counts the chip's cycles.
        let (cycle, lag) = (bus.chip_cycle(), bus.chip_cycle() - bus.cycle);
        for access in self.accesses.iter_mut().filter(|access| access.done.is_none()) {
            let crossbar = bus.crossbar().expect("only a crossbar has an access wait");
            access.done = crossbar.done(self.master, cycle).map(|done| done - lag);
        }
    }

    /// Take the access that is to be made in this cycle.
    fn take_done(&mut self, cycle: u64) -> Option<Access<T>> {
        let late = self.late;
        self.accesses.pop_front_if(|access| access.done.is_some_and(|done| done + late <= cycle))
    }

    /// Put the address of the next one on the bus, if the one before is over
    /// with this cycle. `to` gives it, whether it is for a write, and whether
    /// the bus refuses it.
    fn ask(&mut self, bus: &mut BusCx, to: impl Fn(&T) -> (u32, bool, bool)) {
        let is_free = |access: &Access<T>| access.done.is_some_and(|done| done <= bus.cycle);
        if !self.accesses.back().is_none_or(is_free) {
            return;
        }
        let Some(of) = self.next.pop_front_if(|next| next.from() <= bus.cycle) else { return };
        let (addr, write, refused) = to(&of);
        let (cycle, done) = (bus.chip_cycle(), bus.cycle + 1);
        let done = match bus.crossbar().filter(|_| !refused) {
            Some(crossbar) => {
                crossbar.ask(self.master, addr, write, cycle);
                None
            }
            None => Some(done),
        };
        self.accesses.push_back(Access { of, refused, done });
    }

    /// The cycle at which there is something to do next, after this one.
    fn next_due(&self, cycle: u64) -> Option<u64> {
        let due = |access: &Access<T>| access.done.map_or(cycle + 1, |done| done + self.late);
        let goes_out = self.accesses.back().map_or(cycle, |last| last.done.unwrap_or(cycle));
        let goes_out = self.next.front().map(|next| goes_out.max(next.from()));
        self.accesses.front().map(due).into_iter().chain(goes_out).min()
    }
}

/// What the DMA is connected to.
#[derive(Clone)]
pub(crate) struct Wires {
    /// The numbers of its interrupts, IRQ_0 and those that follow.
    pub interrupts: Box<[u32]>,
    /// The DREQs, by their numbers (table 120, and RP2350 table 1254).
    pub dreqs: Box<[Source]>,
    /// The addresses at which the bus refuses an access of the DMA.
    pub refused: Box<[RangeInclusive<u32>]>,
}

impl Wires {
    /// Whether the bus gives the DMA an error at `addr`, before anything there
    /// is asked.
    ///
    /// The processors reach "the special IOPORT address segment,
    /// 0xd0000000...0xdfffffff" (section 2.3.1), and what is above it, through
    /// ports of their own. The crossbar that the DMA is on has no port to them
    /// (section 2.1).
    fn refuses(&self, addr: u32) -> bool {
        addr >= 0xD000_0000 || self.refused.iter().any(|range| range.contains(&addr))
    }
}

/// The DMA controller.
#[derive(Clone)]
pub(crate) struct Dma {
    variant: &'static Variant,
    wires: Wires,
    state: State,
    /// The DREQs last said to pace a busy channel, one bit each. The nets show
    /// a drive only once the access is over, so they cannot say.
    served: u64,
    requests: Requests,
    /// The edge of the latest write of an INTE or INTF.
    masked_at: Option<u64>,
}

/// What a reset clears.
#[derive(Clone)]
struct State {
    channels: Box<[Channel]>,
    intr: u32,
    inte: [u32; INTERRUPTS],
    intf: [u32; INTERRUPTS],
    timers: [Timer; TIMERS],
    sniffer: Sniffer,
    /// The high priority channels still to be served in this round of
    /// the scheduler, one bit each, and whether its one low priority
    /// channel has been.
    round: u32,
    low_served: bool,
    /// The low priority channel served last.
    last_low: usize,
    /// The channel that wrote last.
    last_written: Option<usize>,
    /// The transfers that are to read, and those that have read and are to
    /// write.
    reads: Queue<Issued>,
    writes: Queue<Reading>,
    /// The cycle of the last step, which issues one transfer, and has one read
    /// and one write.
    stepped: Option<u64>,
}

/// The most interrupts that the DMA of a chip has.
const INTERRUPTS: usize = 4;

impl State {
    fn new(variant: &Variant) -> State {
        State {
            channels: vec![Channel::new(Ctrl::new(variant, 0)); variant.channels].into(),
            intr: 0,
            inte: [0; INTERRUPTS],
            intf: [0; INTERRUPTS],
            timers: [Timer::default(); TIMERS],
            sniffer: Sniffer::default(),
            round: 0,
            low_served: false,
            last_low: variant.channels - 1,
            last_written: None,
            reads: Queue::new(crossbar::DMA_READ, 0),
            writes: Queue::new(crossbar::DMA_WRITE, 1),
            stepped: None,
        }
    }
}

impl Dma {
    /// The DMA of a chip after reset.
    pub(crate) fn new(variant: &'static Variant, wires: Wires) -> Self {
        let state = State::new(variant);
        Dma { variant, wires, state, served: 0, requests: Requests::default(), masked_at: None }
    }

    /// Count the requests of the pacing timers that busy channels are
    /// paced by, in the cycles before `cycle`.
    fn count(&mut self, cycle: u64) {
        let State { channels, timers, .. } = &mut self.state;
        for channel in channels {
            if let (true, Pacing::Timer(timer)) = (channel.busy, channel.ctrl.pacing) {
                let timer = &timers[timer];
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
        for channel in &mut self.state.channels {
            if let (true, Pacing::Dreq(dreq)) = (channel.busy, channel.ctrl.pacing)
                && let Some(Source::Pulse(wrap)) = self.wires.dreqs.get(dreq)
            {
                channel.requests_add(wrap.pulses(bus.nets, bus.clock, channel.counted, bus.cycle));
                channel.counted = bus.cycle;
            }
        }
    }

    /// The transfers channel `index` may issue at the edge `bus.cycle`, as
    /// its pacing allows: as many as its counter of requests (section
    /// 2.5.3.2). With the timers' requests counted.
    ///
    /// For the DREQ of a FIFO, that is the words it has room for or holds, as
    /// the DMA sees them, less the transfers that the words do not show yet:
    /// those that are still to access the FIFO, and one that does at this edge,
    /// which they show from the next.
    fn credits(&self, index: usize, bus: &BusCx) -> u32 {
        let channel = &self.state.channels[index];
        let dreq = match channel.ctrl.pacing {
            Pacing::Permanent => return u32::MAX,
            Pacing::Timer(_) => return channel.requests,
            Pacing::Dreq(dreq) => dreq,
        };
        let (dreq, coming, accessed) = match self.wires.dreqs.get(dreq) {
            Some(Source::Pulse(_)) => return channel.requests,
            Some(Source::Tx(dreq)) => (dreq, channel.in_flight, channel.wrote),
            Some(Source::Rx(dreq)) => (dreq, channel.unread, channel.read),
            Some(Source::Unmodelled(_)) | None => return 0,
        };
        if bus.cycle < channel.started + TO_DREQ {
            return 0;
        }
        let accessed = accessed == Some(bus.cycle);
        dreq.words_seen(bus, accessed).saturating_sub(coming)
    }

    /// The channels that request a transfer at the edge `bus.cycle`, one
    /// bit each: those with a transfer to issue that their pacing allows.
    fn requesting(&mut self, bus: &BusCx) -> u32 {
        self.count_all(bus);
        (0..self.variant.channels)
            .filter(|&index| self.state.channels[index].ready() && self.credits(index, bus) > 0)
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
        for channel in self.state.channels.iter().filter(|channel| channel.ready()) {
            let edge = match channel.ctrl.pacing {
                Pacing::Dreq(dreq) => match self.wires.dreqs.get(dreq) {
                    Some(source @ (Source::Tx(dreq) | Source::Rx(dreq))) => {
                        nets.extend(dreq.nets());
                        let accessed = match source {
                            Source::Tx(_) => channel.wrote,
                            _ => channel.read,
                        };
                        let changing = dreq.is_changing(bus, accessed == Some(bus.cycle));
                        let first = channel.started + TO_DREQ;
                        match bus.cycle < first {
                            true => Some(first),
                            false => changing.then_some(bus.cycle + 1),
                        }
                    }
                    // A pulse driven at this edge is seen at the next.
                    Some(Source::Pulse(wrap)) => {
                        nets.push(wrap.net());
                        wrap.high(bus.nets).then_some(bus.cycle + 1)
                    }
                    _ => None,
                },
                Pacing::Timer(timer) => self.state.timers[timer].next(bus.cycle),
                Pacing::Permanent => None,
            };
            next = match (next, edge) {
                (Some(next), Some(edge)) => Some(next.min(edge)),
                (next, edge) => next.or(edge),
            };
        }
        (nets, next.into_iter().chain(self.requests.coming(bus.cycle)).min())
    }

    /// Say on each DREQ whether a busy channel is paced by it.
    ///
    /// The clocks hear whether any channel is busy.
    fn serve(&mut self, cx: &mut BusCx) {
        let (mut busy, mut served) = (false, 0);
        for channel in self.state.channels.iter().filter(|channel| channel.busy) {
            busy = true;
            if let Pacing::Dreq(dreq) = channel.ctrl.pacing {
                served |= 1 << dreq;
            }
        }
        if cx.shared::<Shared>().dma_busy != busy {
            cx.shared_mut::<Shared>().dma_busy = busy;
        }
        let mut changed = served ^ self.served;
        while changed != 0 {
            let dreq = changed.trailing_zeros() as usize;
            changed &= changed - 1;
            self.wires.dreqs[dreq].serve(served >> dreq & 1 != 0, cx);
        }
        self.served = served;
    }

    /// DBG_CTDREQ of channel `index`: its counter of requests, which is 0
    /// while it is not busy.
    fn ctdreq(&mut self, index: usize, bus: &BusCx) -> Result<u32, Refused> {
        self.count_all(bus);
        let channel = &self.state.channels[index];
        match channel.ctrl.pacing {
            _ if !channel.busy => Ok(0),
            Pacing::Permanent => {
                Err(Refused::Unmodelled("DBG_CTDREQ of a DMA channel with a permanent request"))
            }
            Pacing::Timer(_) | Pacing::Dreq(_) => Ok(self.credits(index, bus).min(MAX_REQUESTS)),
        }
    }

    /// Write TIMERn at `cycle`: the timer counts its requests from then.
    fn timer_write(&mut self, index: usize, value: u32, cycle: u64) -> Result<(), Refused> {
        self.count(cycle);
        let (x, y) = (u64::from(value >> 16), u64::from(value & 0xFFFF));
        let timer = Timer { x, y, since: cycle };
        if self.state.channels.iter().any(|channel| channel.busy_with(Pacing::Timer(index))) {
            timer.check()?;
        }
        self.state.timers[index] = timer;
        Ok(())
    }

    /// INTSn: the channels' interrupts passed to IRQ_n, and those forced
    /// (tables 138 to 144).
    fn ints(&self, line: usize) -> u32 {
        self.state.intr & self.state.inte[line] | self.state.intf[line]
    }

    /// Request the interrupts as they are at the edge `cycle`, from the third
    /// edge after it, as on an RP2040 B1. An RP2350 does so a cycle earlier
    /// (section 12.6.1). So does an RP2040 B1 after a write of INTF, and the
    /// model after one of INTE too.
    fn request(&mut self, cycle: u64) {
        let lines = (self.wires.interrupts.iter().enumerate())
            .filter(|&(line, _)| self.ints(line) != 0)
            .fold(0, |lines, (_, interrupt)| lines | 1 << interrupt);
        let passing = if self.variant.rp2350 || self.masked_at == Some(cycle) { 1 } else { 2 };
        self.requests.raise_late(cycle, lines, passing);
    }

    /// Start a channel at `cycle`, as a trigger does: unless it is
    /// disabled or busy already (section 2.5.2). It starts the sequence
    /// TRANS_COUNT was last written with, and counts its timer's requests
    /// from `cycle`.
    fn start(&mut self, index: usize, cycle: u64) -> Result<(), Refused> {
        let rp2350 = self.variant.rp2350;
        let channels = &mut self.state.channels;
        let channel = &channels[index];
        if !channel.ctrl.has(EN) || channel.busy && !channel.aborting {
            return Ok(());
        }
        // "the DMA refuses to restart the offending channel until its error
        // status is cleared" (RP2350 section 12.6.7.1).
        if rp2350 && channel.errors != 0 {
            return Ok(());
        }
        // "Until this point, it is unsafe to restart the channel" (RP2350 table
        // 1290).
        if channel.aborting {
            return Err(Refused::Unmodelled("starting a DMA channel that is being aborted"));
        }
        match channel.ctrl.pacing {
            Pacing::Permanent => {}
            pacing @ Pacing::Dreq(dreq) => {
                match self.wires.dreqs.get(dreq) {
                    Some(Source::Unmodelled(what)) => return Err(Refused::Unmodelled(what)),
                    None => {
                        let what = "a DMA channel paced by a DREQ the chip does not have";
                        return Err(Refused::Unmodelled(what));
                    }
                    Some(_) => {}
                }
                // "multiple channels should not be connected to the same DREQ"
                // (section 2.5.3.2).
                if channels.iter().any(|other| other.busy_with(pacing)) {
                    return Err(Refused::Unmodelled("two busy DMA channels paced by one DREQ"));
                }
            }
            Pacing::Timer(timer) => self.state.timers[timer].check()?,
        }
        let channel = &mut channels[index];
        let (mode, count) = match rp2350 {
            false => (0, channel.reload),
            true => (channel.reload >> MODE, channel.reload & COUNT),
        };
        channel.mode = match (mode, count) {
            (0, _) => Mode::Normal,
            (1 | 15, 0) => {
                let what = "starting an endless or self-triggering DMA channel with COUNT 0";
                return Err(Refused::Unmodelled(what));
            }
            (1, _) => Mode::TriggerSelf,
            (15, _) => Mode::Endless,
            _ => return Err(Refused::Unmodelled("a DMA channel with a reserved MODE")),
        };
        channel.count = count;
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
        if self.state.channels[index].ctrl.has_upper(IRQ_QUIET) {
            self.state.intr |= 1 << index;
        }
        Ok(())
    }

    /// The last transfer of a channel's sequence has written, or it had none:
    /// it is no longer busy, raises its interrupt unless it has IRQ_QUIET, and
    /// starts the channel CHAIN_TO names, at `cycle`. One with the mode
    /// TRIGGER_SELF starts again too.
    fn complete(&mut self, index: usize, cycle: u64) -> Result<(), Refused> {
        let channel = &mut self.state.channels[index];
        channel.busy = false;
        let again = channel.mode == Mode::TriggerSelf;
        if !channel.ctrl.has_upper(IRQ_QUIET) {
            self.state.intr |= 1 << index;
        }
        self.chain(index, cycle)?;
        if again { self.start(index, cycle) } else { Ok(()) }
    }

    /// Start the channel that CHAIN_TO of a channel names, unless that is
    /// itself (section 2.5.2.2).
    ///
    /// The hardware takes it from the last write, which is this channel's when
    /// that has completed its sequence. Errata RP2350-E5 and RP2350-E8 have
    /// what else ends one there: it "will fire if and only if that channel is
    /// the last channel to have completed a write transfer". An RP2040 B1
    /// chains from a channel without transfers all the same.
    fn chain(&mut self, index: usize, cycle: u64) -> Result<(), Refused> {
        if self.variant.rp2350 && self.state.last_written != Some(index) {
            return Ok(());
        }
        match self.state.channels[index].ctrl.chain_to() {
            next if next == index => Ok(()),
            next if next < self.variant.channels => self.start(next, cycle),
            _ => Err(Refused::Unmodelled("chaining to a DMA channel the DMA does not have")),
        }
    }

    /// Complete the channels that started before `cycle` with no transfers: "in
    /// this case the channel completes on the cycle immediately after the
    /// trigger without performing any bus accesses" (erratum RP2350-E8).
    fn empties_complete(&mut self, cycle: u64) -> Result<(), Refused> {
        for index in 0..self.variant.channels {
            let channel = &self.state.channels[index];
            if channel.is_empty() && channel.started < cycle {
                self.complete(index, cycle)?;
            }
        }
        Ok(())
    }

    /// A bus error halts the channel and raises its interrupt, IRQ_QUIET or
    /// not (table 125).
    /// Its transfers that are in flight end with it.
    fn halt(&mut self, index: usize, error: u32) {
        let channel = &mut self.state.channels[index];
        channel.errors |= error;
        channel.busy = false;
        channel.aborting = false;
        (channel.in_flight, channel.unread) = (0, 0);
        self.state.reads.retain(|issued| issued.channel != index);
        self.state.writes.retain(|reading| reading.channel != index);
        self.state.intr |= 1 << index;
    }

    /// The channel to issue a transfer for, of those requesting, `ready`,
    /// if any. In each round, every high priority channel that requests
    /// is served, then one low priority channel, in turn (table 125,
    /// HIGH_PRIORITY).
    fn pick(&mut self, ready: u32) -> Option<usize> {
        if ready == 0 {
            return None;
        }
        let count = self.variant.channels;
        let state = &mut self.state;
        let high = (state.channels.iter().enumerate())
            .filter(|(_, channel)| channel.ctrl.has(HIGH_PRIORITY))
            .fold(0u32, |high, (index, _)| high | 1 << index)
            & ready;
        loop {
            let waiting = state.round & high;
            if waiting != 0 {
                let index = waiting.trailing_zeros() as usize;
                state.round &= !(1 << index);
                return Some(index);
            }
            let low = ready & !high;
            if !state.low_served && low != 0 {
                state.low_served = true;
                let after = (state.last_low + 1..state.last_low + 1 + count)
                    .map(|index| index % count)
                    .find(|&index| low & 1 << index != 0)
                    .expect("a low priority channel is ready");
                state.last_low = after;
                return Some(after);
            }
            (state.round, state.low_served) = (high, false);
        }
    }

    /// Issue a transfer at the edge `bus.cycle` for the next channel that
    /// requests one: its addresses move on to the next transfer, and its
    /// counter of requests goes down by one.
    fn issue(&mut self, bus: &BusCx) -> Result<(), Refused> {
        let requesting = self.requesting(bus);
        let Some(index) = self.pick(requesting) else { return Ok(()) };
        let channel = &mut self.state.channels[index];
        let (read, write, bytes) = (channel.read_addr, channel.write_addr, channel.ctrl.bytes());
        // "READ_ADDR and WRITE_ADDR must always be aligned to the current
        // transfer size" (section 2.5.1.1).
        if read % bytes != 0 || write % bytes != 0 {
            return Err(Refused::Unmodelled("a DMA transfer at an unaligned address"));
        }
        channel.advance();
        channel.in_flight += 1;
        channel.unread += 1;
        // Those that count them have one.
        channel.requests = channel.requests.saturating_sub(1);
        let size = channel.ctrl.size();
        self.state.reads.next.push_back(Issued { channel: index, read, write, size });
        Ok(())
    }

    /// The cycle at which a transfer on its way next reads or writes, or a
    /// channel without transfers completes, after `cycle`.
    fn next_due(&self, cycle: u64) -> Option<u64> {
        let State { channels, reads, writes, .. } = &self.state;
        let (read, written) = (reads.next_due(cycle), writes.next_due(cycle));
        let empty = channels.iter().filter(|channel| channel.is_empty());
        let completed = empty.map(|channel| channel.started + 1);
        read.into_iter().chain(written).chain(completed).min()
    }

    /// Whether another transfer can be on its way.
    fn has_room(&self) -> bool {
        self.state.reads.len() + self.state.writes.len() < IN_FLIGHT
    }

    /// Put the addresses of the next write and the next read on the bus, and
    /// say whether the DMA is on it.
    fn ask(&mut self, bus: &mut BusCx) {
        let busy = self.state.reads.len() + self.state.writes.len() > 0;
        if let Some(crossbar) = bus.crossbar() {
            crossbar.dma_busy_set(busy);
        }
        let (wires, State { reads, writes, .. }) = (&self.wires, &mut self.state);
        writes.ask(bus, |write| (write.addr, true, wires.refuses(write.addr)));
        reads.ask(bus, |read| (read.read, false, wires.refuses(read.read)));
    }

    /// The read of an issued transfer is over at `cycle`: what it read is to
    /// be written, swapped if the channel has BSWAP. The sniffer sees it so.
    fn read_done(&mut self, issued: Issued, read: Result<u32, BusError>, cycle: u64) {
        let channel = &mut self.state.channels[issued.channel];
        let Ok(value) = read else {
            // The channel halts at the read that failed.
            (channel.read_addr, channel.write_addr) = (issued.read, issued.write);
            self.halt(issued.channel, READ_ERROR);
            return;
        };
        channel.unread -= 1;
        channel.read = Some(cycle);
        let sniffed = channel.ctrl.has_upper(SNIFF_EN);
        let swapped = channel.ctrl.has_upper(BSWAP);
        let (channel, addr, size) = (issued.channel, issued.write, issued.size);
        let value = if swapped { bytes_swapped(value, size) } else { value };
        self.state.writes.next.push_back(Reading { channel, from: cycle + 1, addr, size, value });
        if sniffed && self.state.sniffer.is_on(channel) {
            self.state.sniffer.observe(value, size);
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
        let channel = &mut self.state.channels[index];
        if written.is_err() {
            channel.write_addr = reading.addr;
            self.halt(index, WRITE_ERROR);
            return Ok(());
        }
        channel.in_flight -= 1;
        channel.wrote = Some(cycle);
        self.state.last_written = Some(index);
        if channel.mode != Mode::Endless {
            // An abort leaves the count at 0 with the write in flight.
            channel.count = channel.count.saturating_sub(1);
        }
        if !channel.busy || channel.count != 0 || channel.in_flight != 0 {
            return Ok(());
        }
        if channel.aborting {
            channel.busy = false;
            let chained = self.chain(index, cycle);
            self.state.channels[index].aborting = false;
            return chained;
        }
        self.complete(index, cycle)
    }

    /// Write `channels` to CHAN_ABORT: each has no transfers left (section
    /// 2.5.5.3).
    ///
    /// One of the RP2040 whose write is still to come stays BUSY until then,
    /// and then completes, as erratum RP2040-E13 has it. On the RP2350 it does
    /// not, but "aborting a channel will cause its CHAIN_TO to fire, if and
    /// only if the aborted channel is the last channel to have completed a
    /// write transfer" (erratum RP2350-E5).
    fn abort(&mut self, channels: u32, cycle: u64) -> Result<(), Refused> {
        let named = |index: &usize| channels >> index & 1 != 0;
        let mut ended = Vec::new();
        for index in (0..self.variant.channels).filter(named) {
            let channel = &mut self.state.channels[index];
            channel.count = 0;
            channel.aborting = self.variant.rp2350;
            if channel.in_flight == 0 {
                ended.push((index, std::mem::take(&mut channel.busy)));
            }
        }
        if !self.variant.rp2350 {
            return Ok(());
        }
        // Their bits are set until all have chained, so that one that starts
        // another of them is a fault.
        let mut was_busy = ended.iter().filter(|&&(_, busy)| busy);
        let chained = was_busy.try_for_each(|&(index, _)| self.chain(index, cycle));
        for (index, _) in ended {
            self.state.channels[index].aborting = false;
        }
        chained
    }

    /// Write a channel's register.
    fn csr_write(&mut self, index: usize, csr: Csr, value: u32) -> Result<(), Refused> {
        let channel = &mut self.state.channels[index];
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
                let ctrl = Ctrl::new(self.variant, value);
                if channel.busy && ctrl.pacing != channel.ctrl.pacing {
                    return Err(Refused::Unmodelled("a change of a busy DMA channel's TREQ_SEL"));
                }
                channel.errors &= !(value & (READ_ERROR | WRITE_ERROR));
                channel.ctrl = ctrl;
            }
        }
        Ok(())
    }
}

impl Block for Dma {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let register = self.register(offset).ok_or(Refused::NoModel)?;
        // INTR has the interrupts of a channel only for who may reach it
        // (RP2350 table 1272).
        if matches!(register, Register::Intr) && cx.rights() != Rights::ALL {
            return Ok(0);
        }
        reachable(register, cx.rights())?;
        let read = self.register_read(register, cx);
        self.serve(cx);
        read
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let register = self.register(offset).ok_or(Refused::NoModel)?;
        reachable(register, cx.rights())?;
        let written = self.register_write(register, value, cx.cycle);
        self.request(cx.cycle);
        self.serve(cx);
        written
    }

    fn clears(&self, offset: u32) -> u32 {
        match self.register(offset) {
            Some(Register::Intr | Register::Ints(_)) => !0,
            Some(Register::Csr { csr: Csr::Ctrl, .. }) => READ_ERROR | WRITE_ERROR,
            _ => 0,
        }
    }

    fn reset(&mut self) {
        self.state = State::new(self.variant);
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle))
    }
}

/// Refuse an access with `rights` to `register`, if it needs more. All that has
/// a security level is Secure and privileged after reset, and "access from a
/// lower level returns a bus fault" (RP2350 section 12.6.6.1). The RP2040's
/// accesses all have every right.
fn reachable(register: Register, rights: Rights) -> Result<(), Refused> {
    match register {
        _ if rights == Rights::ALL => Ok(()),
        Register::NChannels => Ok(()),
        Register::Intr | Register::MultiChanTrigger | Register::ChanAbort => {
            Err(Refused::Unmodelled("an unprivileged or Non-secure access to all DMA channels"))
        }
        _ => Err(Refused::BusError),
    }
}

impl Dma {
    /// The register at `offset`, if the model implements one there.
    fn register(&self, offset: u32) -> Option<Register> {
        let channels = CHANNEL * self.variant.channels as u32;
        let interrupts = INTR..INTR + INTERRUPT * self.wires.interrupts.len() as u32;
        let channel = (offset % DBG / CHANNEL) as usize;
        if offset < channels {
            let slot = (offset % 0x10 / 4) as usize;
            let csr = ALIASES[(offset % CHANNEL / 0x10) as usize][slot];
            return Some(Register::Csr { channel, csr, trigger: slot == 3 });
        }
        if interrupts.contains(&offset) {
            let line = ((offset - INTR) / INTERRUPT) as usize;
            return match offset % INTERRUPT {
                0 if line == 0 => Some(Register::Intr),
                4 => Some(Register::Inte(line)),
                8 => Some(Register::Intf(line)),
                0xC => Some(Register::Ints(line)),
                _ => None,
            };
        }
        if (DBG..DBG + channels).contains(&offset) {
            return match offset % CHANNEL {
                0 => Some(Register::Ctdreq(channel)),
                4 => Some(Register::Tcr(channel)),
                _ => None,
            };
        }
        match offset.checked_sub(self.variant.shift)? {
            timer @ TIMER..MULTI_CHAN_TRIGGER => {
                Some(Register::Timer(((timer - TIMER) / 4) as usize))
            }
            MULTI_CHAN_TRIGGER => Some(Register::MultiChanTrigger),
            SNIFF_CTRL => Some(Register::SniffCtrl),
            SNIFF_DATA => Some(Register::SniffData),
            CHAN_ABORT => Some(Register::ChanAbort),
            N_CHANNELS => Some(Register::NChannels),
            _ => None,
        }
    }

    fn register_read(&mut self, register: Register, cx: &BusCx) -> Result<u32, Refused> {
        let (variant, state) = (self.variant, &self.state);
        Ok(match register {
            Register::Csr { channel, csr, .. } => {
                let channel = &state.channels[channel];
                match csr {
                    Csr::ReadAddr => channel.addr_shown(variant, false),
                    Csr::WriteAddr => channel.addr_shown(variant, true),
                    Csr::TransCount => channel.trans_count(),
                    Csr::Ctrl => channel.ctrl(variant),
                }
            }
            Register::Intr => state.intr,
            Register::Inte(line) => state.inte[line],
            Register::Intf(line) => state.intf[line],
            Register::Ints(line) => self.ints(line),
            Register::Timer(timer) => {
                let timer = &state.timers[timer];
                (timer.x << 16 | timer.y) as u32
            }
            // Type SC in table 146.
            Register::MultiChanTrigger => 0,
            Register::SniffCtrl => state.sniffer.ctrl(),
            Register::SniffData => state.sniffer.data(),
            // Erratum RP2040-E13: "the ABORT bit does not wait for these
            // in-flight transfers to complete before clearing". The RP2350's
            // does.
            Register::ChanAbort => (state.channels.iter().enumerate())
                .filter(|(_, channel)| channel.aborting)
                .fold(0, |aborting, (index, _)| aborting | 1 << index),
            Register::NChannels => variant.channels as u32,
            Register::Ctdreq(channel) => return self.ctdreq(channel, cx),
            Register::Tcr(channel) => state.channels[channel].reload,
        })
    }

    fn register_write(
        &mut self,
        register: Register,
        value: u32,
        cycle: u64,
    ) -> Result<(), Refused> {
        match register {
            Register::Csr { channel, csr, trigger } => {
                self.csr_write(channel, csr, value)?;
                if trigger {
                    self.trigger(channel, value, cycle)?;
                }
            }
            // Write one to clear, at any of them (table 138).
            Register::Intr | Register::Ints(_) => self.state.intr &= !value,
            Register::Inte(line) => {
                (self.state.inte[line], self.masked_at) = (value & 0xFFFF, Some(cycle));
            }
            Register::Intf(line) => {
                (self.state.intf[line], self.masked_at) = (value & 0xFFFF, Some(cycle));
            }
            Register::Timer(timer) => self.timer_write(timer, value, cycle)?,
            Register::MultiChanTrigger => {
                for index in (0..self.variant.channels).filter(|index| value >> index & 1 != 0) {
                    self.start(index, cycle)?;
                }
            }
            Register::SniffCtrl => self.state.sniffer.ctrl_write(value, self.variant.channels)?,
            Register::SniffData => self.state.sniffer.data_write(value),
            Register::ChanAbort => self.abort(value, cycle)?,
            // "Write any value: clears the counter, and cause channel to
            // re-initiate DREQ handshake" (table 152).
            Register::Ctdreq(_) => {
                return Err(Refused::Unmodelled(
                    "a write to DBG_CTDREQ, which restarts the DREQ handshake",
                ));
            }
            Register::NChannels | Register::Tcr(_) => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
        }
        Ok(())
    }
}

/// What the DMA does over time: a step at each cycle at which it has a
/// transfer that is to read or write, or one to issue that its pacing allows,
/// and none otherwise.
pub(crate) async fn run(cx: Cx<Bus<Dma>>) {
    if let Err(what) = steps(&cx).await {
        cx.fault(PeripheralFault::Unmodelled { what });
    }
}

async fn steps(cx: &Cx<Bus<Dma>>) -> Result<(), &'static str> {
    loop {
        let (work, stepped, (nets, next)) = cx.access(|dma, bus| {
            let dma = &mut dma.block;
            dma.serve(bus);
            dma.state.reads.follow(bus);
            dma.state.writes.follow(bus);
            // A reset ends the transfers.
            dma.ask(bus);
            let (due, stepped) = (dma.next_due(bus.cycle), dma.state.stepped);
            let requested = dma.requesting(bus) != 0 && dma.has_room();
            if due.is_some_and(|due| due <= bus.cycle) || requested {
                return (true, stepped, (Vec::new(), None));
            }
            let (nets, next) = dma.waits(bus);
            (false, stepped, (nets, next.into_iter().chain(due).min()))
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
        } else {
            step(cx).await?;
        }
    }
}

/// One step: the oldest write and the oldest read whose data has come are made,
/// channels without transfers complete, the next transfer is issued, and the
/// next accesses go out.
async fn step(cx: &Cx<Bus<Dma>>) -> Result<(), &'static str> {
    let written = cx.access(|dma, bus| dma.block.state.writes.take_done(bus.cycle));
    if let Some(Access { of, refused, .. }) = written {
        let written = match refused {
            true => Err(BusError { addr: of.addr }),
            false => cx.bus_write(of.addr, of.size, of.value).await,
        };
        cx.access(|dma, bus| {
            let done = dma.block.written(of, written, bus.cycle);
            dma.block.request(bus.cycle);
            dma.block.serve(bus);
            done
        })
        .map_err(unmodelled)?;
    }
    // The write may have failed, and halted the channel that was to read.
    if let Some(Access { of, refused, .. }) =
        cx.access(|dma, bus| dma.block.state.reads.take_done(bus.cycle))
    {
        let read = match refused {
            true => Err(BusError { addr: of.read }),
            false => cx.bus_read(of.read, of.size).await,
        };
        cx.access(|dma, bus| {
            dma.block.read_done(of, read, bus.cycle);
            dma.block.request(bus.cycle);
            dma.block.serve(bus);
        });
    }
    cx.access(|dma, bus| {
        // The accesses can have waited for their answers. The next step comes a
        // cycle after that.
        dma.block.state.stepped = Some(bus.cycle);
        dma.block.empties_complete(bus.cycle)?;
        dma.block.request(bus.cycle);
        if dma.block.has_room() {
            dma.block.issue(bus)?;
        }
        dma.block.ask(bus);
        Ok(())
    })
    .map_err(unmodelled)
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
