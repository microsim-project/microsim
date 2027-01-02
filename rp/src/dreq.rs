//! The DREQs of the FIFOs of the PIO blocks, the SPIs, the UARTs, the I2Cs and
//! the ADC, and of the PWM's wraps, which pace the DMA's channels: nets inside
//! the chip (RP2040-datasheet build 4c5ccacb2c2f section 2.5.3).
//!
//! The DMA keeps a counter for each channel, which "Each 1-clock pulse on
//! the dreq signal will increment", and spends one count on each transfer
//! it issues: "the DMA attempts to keep as many transfers in flight as the
//! peripheral has capacity for" (section 2.5.3.2). The datasheet does not
//! say when a peripheral pulses. So here a DREQ carries the capacity
//! itself instead of pulses: the words its FIFO has room for, or holds, as
//! a number on six nets, from which the DMA works out its count. That
//! holds while the DMA is the only one to use the FIFO.
//!
//! The DMA sees the words as the block drove them at the edge before, as
//! a flip-flop would: a change of the FIFO a cycle after it, as figure 13
//! draws the counter a cycle after each pulse. Those of the RP2350's PIO blocks
//! it sees at the edge at which the block drives them, as they have "Reduced
//! DMA request (DREQ) latency by one cycle vs RP2040" (RP2350 datasheet, build
//! f6dffdf503a8, section 11.1.1). For that the blocks come before the DMA among
//! the chip's peripherals.
//!
//! "the user must not access a FIFO which is currently being serviced by
//! the DMA", and "multiple channels should not be connected to the same
//! DREQ", as that makes the counts go wrong. Another net says whether a
//! busy channel is paced by the DREQ, and the block faults when a core
//! accesses its FIFO then. The DMA faults on a second busy channel.
//!
//! A wrap of a PWM slice is a [`Pulse`]: "The same pulse which sets the
//! interrupt flag in INTR is also available as a one-cycle data request"
//! (section 4.5.2.7). The slice drives it high for the cycle after the
//! edge of the wrap, and the DMA counts each edge it sees it high at, as
//! it counts a pacing timer's requests. The slice pulses only while a busy
//! channel is paced by it, which a second net says, so that it need not
//! wake at every wrap otherwise.

use std::ops::Bound;

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Change, Drive, DriverId, Electrical, Level, NetId, Nets};
use microsim_core::sim::{self, Clock};

use crate::Shared;
use crate::pio::just_before;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The nets that carry a DREQ's number of words: enough for a UART's FIFO
/// of 32.
const BITS: usize = 6;

/// A DREQ of a FIFO of a PIO block, an SPI, a UART, an I2C or the ADC, and
/// whether a busy DMA channel is paced by it.
#[derive(Clone, Copy)]
pub(crate) struct Dreq {
    /// The number of words, a bit on each, the lowest first. The block
    /// drives them.
    words: [(NetId, DriverId); BITS],
    /// High while a busy DMA channel is paced by the DREQ. The DMA drives
    /// it.
    served: (NetId, DriverId),
    /// The PIO block and its FIFO, if the DMA sees the words at the edge at
    /// which they are driven, and not at the next. It has them from
    /// [`Shared::pio_words`], as a net shows a change only once every
    /// peripheral has been polled. The nets wake it.
    pub(crate) at_once: Option<(usize, usize)>,
}

impl Dreq {
    /// The DREQ called `name`, such as DREQ_PIO0_TX0 (table 120), with
    /// `words` and no channel.
    pub(crate) fn new(sim: &mut sim::Builder, name: &str, words: usize) -> Dreq {
        let mut net = |name: String, high: bool| {
            let net = sim.net_add(&name);
            let driver = sim.driver_add(net, INTERNAL);
            sim.drive(driver, if high { Drive::High } else { Drive::Low });
            (net, driver)
        };
        Dreq {
            words: std::array::from_fn(|bit| net(format!("{name}_{bit}"), words >> bit & 1 != 0)),
            served: net(format!("{name}_SERVED"), false),
            at_once: None,
        }
    }

    /// The DREQ of the FIFO `fifo` of PIO`block`, whose words the DMA sees at
    /// the edge at which they are driven.
    pub(crate) fn with_at_once(self, block: usize, fifo: usize) -> Dreq {
        Dreq { at_once: Some((block, fifo)), ..self }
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

    /// For the DMA: the words it sees at the edge `cx.cycle`. Those just before
    /// it, as a flip-flop samples them, or those at it if the DREQ shows them
    /// at once. `accessed` says whether the DMA accesses the FIFO at this edge,
    /// which the former do not show yet.
    pub(crate) fn words_seen(&self, cx: &BusCx, accessed: bool) -> u32 {
        match self.at_once {
            Some((block, fifo)) => cx.shared::<Shared>().pio_words[block][fifo] as u32,
            None => self.words_before(cx).saturating_sub(accessed.into()),
        }
    }

    /// For the DMA: whether it can see other words at the edge after
    /// `cx.cycle`, without another change of the FIFO.
    pub(crate) fn is_changing(&self, cx: &BusCx, accessed: bool) -> bool {
        let words = || self.number(|net| cx.nets.level(net));
        self.at_once.is_none() && (accessed || words() != self.words_before(cx))
    }

    /// The words just before the edge `cx.cycle`. What the block drives at an
    /// edge is seen at the next.
    fn words_before(&self, cx: &BusCx) -> u32 {
        let time = just_before(cx.clock, cx.cycle);
        self.number(|net| cx.nets.level_at(net, time))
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

/// A DREQ of one-cycle pulses, those of the PWM's wraps, and whether a
/// busy DMA channel is paced by it.
#[derive(Clone, Copy)]
pub(crate) struct Pulse {
    /// High for the cycle of a pulse. The peripheral drives it.
    pulse: (NetId, DriverId),
    /// High while a busy DMA channel is paced by the DREQ. The DMA drives
    /// it.
    served: (NetId, DriverId),
}

impl Pulse {
    /// The DREQ called `name`, such as DREQ_PWM_WRAP0 (table 120), low and
    /// with no channel.
    pub(crate) fn new(sim: &mut sim::Builder, name: &str) -> Pulse {
        let mut net = |name: String| {
            let net = sim.net_add(&name);
            let driver = sim.driver_add(net, INTERNAL);
            sim.drive(driver, Drive::Low);
            (net, driver)
        };
        Pulse { pulse: net(name.into()), served: net(format!("{name}_SERVED")) }
    }

    /// The net of the pulses.
    pub(crate) fn net(&self) -> NetId {
        self.pulse.0
    }

    /// The net that says whether a busy channel is paced by the DREQ.
    pub(crate) fn served_net(&self) -> NetId {
        self.served.0
    }

    /// For the peripheral: drive the DREQ high or low, when that changes.
    pub(crate) fn drive(&self, high: bool, cx: &mut BusCx) {
        cx.drive(self.pulse.1, if high { Drive::High } else { Drive::Low });
    }

    /// Whether the peripheral drives the DREQ high.
    pub(crate) fn high(&self, nets: &Nets) -> bool {
        nets.level(self.pulse.0) == Level::High
    }

    /// For the DMA: the edges in `from + 1..=to` at which the DREQ was
    /// high just before, as a flip-flop samples it. The peripheral drives
    /// it at edges, so those are the edges after the ones in `from..to` at
    /// which it was driven high.
    pub(crate) fn pulses(&self, nets: &Nets, clock: &Clock, from: u64, to: u64) -> u64 {
        if to <= from {
            return 0;
        }
        let (start, end) = (clock.time_of_edge(from), clock.time_of_edge(to - 1));
        let (mut high, mut at, mut pulses) = (nets.level_at(self.pulse.0, start), from, 0);
        let window = (Bound::Excluded(start), Bound::Included(end));
        for Change { time, to: level, .. } in nets.changes_in(self.pulse.0, window) {
            let edge = clock.edge_at_or_after(time);
            if high == Level::High {
                pulses += edge - at;
            }
            (high, at) = (level, edge);
        }
        if high == Level::High {
            pulses += to - at;
        }
        pulses
    }

    /// For the DMA: say whether a busy channel is paced by the DREQ, when
    /// that changes.
    pub(crate) fn serve(&self, served: bool, cx: &mut BusCx) {
        cx.drive(self.served.1, if served { Drive::High } else { Drive::Low });
    }

    /// For the peripheral: whether a busy DMA channel is paced by the
    /// DREQ.
    pub(crate) fn served(&self, nets: &Nets) -> bool {
        nets.level(self.served.0) == Level::High
    }
}

/// What a DREQ of the chip's table is, as the DMA sees it.
#[derive(Clone, Copy)]
pub(crate) enum Source {
    /// A FIFO that channels write to, which offers the words it has room for.
    Tx(Dreq),
    /// A FIFO that channels read, which offers the words it holds.
    Rx(Dreq),
    /// The wraps of a PWM slice.
    Pulse(Pulse),
    /// One without a model, and what a channel paced by it meets.
    Unmodelled(&'static str),
}

impl Source {
    /// Those of a FIFO each way, the transmitter's first.
    pub(crate) fn pair([tx, rx]: [Dreq; 2]) -> [Source; 2] {
        [Source::Tx(tx), Source::Rx(rx)]
    }

    /// For the DMA: say whether a busy channel is paced by the DREQ, when
    /// that changes.
    pub(crate) fn serve(&self, served: bool, cx: &mut BusCx) {
        match self {
            Source::Tx(dreq) | Source::Rx(dreq) => dreq.serve(served, cx),
            Source::Pulse(pulse) => pulse.serve(served, cx),
            Source::Unmodelled(_) => {}
        }
    }
}
