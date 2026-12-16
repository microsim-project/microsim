//! The DREQs of the PIO blocks' FIFOs, which pace the DMA's channels: nets
//! inside the chip (RP2040-datasheet build 4c5ccacb2c2f section 2.5.3).
//!
//! The DMA keeps a counter for each channel, which "Each 1-clock pulse on
//! the dreq signal will increment", and spends one count on each transfer
//! it issues: "the DMA attempts to keep as many transfers in flight as the
//! peripheral has capacity for" (section 2.5.3.2). The datasheet does not
//! say when a peripheral pulses. So here a DREQ carries the capacity
//! itself instead of pulses: the words its FIFO has room for, or holds, as
//! a number on four nets, from which the DMA works out its count. That
//! holds while the DMA is the only one to use the FIFO.
//!
//! The DMA sees the words as the block drove them at the edge before, as
//! a flip-flop would: a change of the FIFO a cycle after it, as figure 13
//! draws the counter a cycle after each pulse.
//!
//! "the user must not access a FIFO which is currently being serviced by
//! the DMA", and "multiple channels should not be connected to the same
//! DREQ", as that makes the counts go wrong. A fifth net says whether a
//! busy channel is paced by the DREQ, and the block faults when a core
//! accesses its FIFO then. The DMA faults on a second busy channel.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Sim};

use crate::pio::just_before;

/// The nets that carry a DREQ's number of words: enough for a joined FIFO
/// of eight.
const BITS: usize = 4;

/// A DREQ of a PIO block's FIFO, and whether a busy DMA channel is paced by
/// it.
#[derive(Clone, Copy)]
pub(crate) struct Dreq {
    /// The number of words, a bit on each, the lowest first. The block
    /// drives them.
    words: [(NetId, DriverId); BITS],
    /// High while a busy DMA channel is paced by the DREQ. The DMA drives
    /// it.
    served: (NetId, DriverId),
}

impl Dreq {
    /// The DREQ called `name`, such as DREQ_PIO0_TX0 (table 120), with
    /// `words` and no channel.
    pub(crate) fn new(sim: &mut Sim, name: &str, words: usize) -> Dreq {
        let mut net = |name: String, high: bool| {
            let net = sim.add_net(&name);
            let driver = sim.add_driver(net);
            sim.drive(driver, if high { Drive::High } else { Drive::Low });
            (net, driver)
        };
        Dreq {
            words: std::array::from_fn(|bit| net(format!("{name}_{bit}"), words >> bit & 1 != 0)),
            served: net(format!("{name}_SERVED"), false),
        }
    }

    /// The nets of the number of words.
    pub(crate) fn nets(&self) -> [NetId; BITS] {
        self.words.map(|(net, _)| net)
    }

    /// For the block: drive `words`, those its FIFO has room for or holds,
    /// when they change.
    pub(crate) fn offer(&self, words: usize, cx: &mut BusCx) {
        for (bit, &(_, driver)) in self.words.iter().enumerate() {
            cx.drive(driver, if words >> bit & 1 != 0 { Drive::High } else { Drive::Low });
        }
    }

    /// For the DMA: the words just before the clock edge `edge`, as a
    /// flip-flop samples them. What the block drives at an edge is seen at
    /// the next.
    pub(crate) fn words_before(&self, nets: &Nets, clock: &Clock, edge: u64) -> u32 {
        let time = just_before(clock, edge);
        self.number(|net| nets.level_at(net, time))
    }

    /// The words as the block last drove them.
    pub(crate) fn words(&self, nets: &Nets) -> u32 {
        self.number(|net| nets.level(net))
    }

    fn number(&self, level: impl Fn(NetId) -> Level) -> u32 {
        let bits = self.words.iter().enumerate();
        bits.fold(0, |words, (bit, &(net, _))| words | u32::from(level(net) == Level::High) << bit)
    }

    /// For the DMA: say whether a busy channel is paced by the DREQ, when
    /// that changes.
    pub(crate) fn serve(&self, served: bool, cx: &mut BusCx) {
        cx.drive(self.served.1, if served { Drive::High } else { Drive::Low });
    }

    /// For the block: whether a busy DMA channel is paced by the DREQ.
    pub(crate) fn served(&self, nets: &Nets) -> bool {
        nets.level(self.served.0) == Level::High
    }
}
