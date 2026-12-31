//! IO_BANK0 and IO_QSPI: the function select and overrides of a bank's pins,
//! and their interrupts. RP2040 datasheet section 2.19.6, and section 9.11 of
//! the RP2350's.
//!
//! The control registers are those of the pads the peripherals share, see
//! [`crate::pad`]. A write changes what the pin is driven to at once.
//!
//! The pins' interrupts (sections 2.19.3 and 9.5) are a pin's levels as they
//! are, and its edges, which INTR holds until they are cleared. Each processor
//! has enables, forces and a status of its own. The edges are those the pin's
//! net has had since the bank came out of reset, whether an interrupt is
//! enabled or not. A pin that is neither high nor low counts as low.
//!
//! The RP2350's summary registers have a bit for each pin that requests an
//! interrupt. Every pin's interrupts are the Secure ones, as after reset:
//! ACCESSCTRL, which can make them Non-secure, has no model. Neither has
//! processor 1, and so its registers are faults.
//!
//! The status registers and the wake from dormant mode have no model. The
//! RP2040's DORMANT_WAKE_INTE0 to DORMANT_WAKE_INTE3 are there, with no pin
//! enabled, as embassy-rp disables a pin's wake whenever it lets go of one. To
//! enable one is a fault.
// TODO: check on hardware how long after a change of a pin the interrupt
// is requested. The model has the level of the cycle the change falls
// into, and requests the interrupt from the next, without the delay of
// the synchroniser inputs have on the chip.
// TODO: a pad whose input is disabled has its pin's edges all the same.
// Reading them, or enabling an interrupt of the pin, is a fault while the
// input is disabled, but not once it is enabled again.

use std::ops::Bound;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::{Cx, Wait};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Time, first};

use crate::Shared;
use crate::bus::{Block, Bus, Refused};
use crate::pad::Pad;

/// The first pin's control register. The others follow, eight bytes apart
/// (tables 284 and 327).
pub(crate) const FIRST_CTRL: u32 = 0x004;

/// The most registers that a bank has of each kind of interrupt register.
const REGISTERS: usize = 6;

/// A register of each kind.
type Each = [u32; REGISTERS];

/// A pin's four bits in each of those registers (table 287), which the
/// registers have for eight pins each, from the lowest bits on.
const LEVEL_LOW: u32 = 1 << 0;
const LEVEL_HIGH: u32 = 1 << 1;
const EDGE_LOW: u32 = 1 << 2;
const EDGE_HIGH: u32 = 1 << 3;
const BOTH_EDGES: u32 = EDGE_LOW | EDGE_HIGH;
/// The edges of eight pins.
const EDGES: u32 = 0xCCCC_CCCC;

const NO_PIN: &str = "an interrupt of a pin that has no model, or that the package does not have";

/// A bank of pins, and where its registers are.
pub(crate) struct Variant {
    /// The bank's pads, and when RESETS last took its registers out of reset.
    pub bank: fn(&Shared) -> (&[Pad], Time),
    pub pad: fn(&mut Shared, usize) -> &mut Pad,
    /// The control register of the first pad's pin.
    pub first_ctrl: u32,
    /// How many pads the bank has in the largest package.
    pub pads: usize,
    pub interrupts: Option<Interrupts>,
}

/// Where a bank's interrupt registers are: INTR for its pins, eight to a
/// register, and then as many registers each with processor 0's enables, its
/// forces and its status, and then processor 1's.
pub(crate) struct Interrupts {
    /// What sees the pins, for their findings.
    pub by: &'static str,
    pub intr: u32,
    /// How many pins the registers have, and the place of the first pad's among
    /// them.
    pub pins: usize,
    pub first_pin: usize,
    /// How many processors' registers have a model.
    pub processors: usize,
    /// The summary for processor 0: a bit for each pin with a Secure interrupt,
    /// and then as many registers for the Non-secure ones.
    pub summary: Option<u32>,
    /// The enables of the wake from dormant mode.
    pub wake: Option<u32>,
}

/// The kinds of interrupt registers.
#[derive(Clone, Copy)]
enum Kind {
    Raw,
    Enable(usize),
    Force(usize),
    Status(usize),
    /// The enables of the wake from dormant mode.
    Wake,
    /// The summary of the Secure interrupts, or else of the Non-secure ones.
    Summary(bool),
}

impl Interrupts {
    /// How many registers there are of each kind.
    fn registers(&self) -> usize {
        self.pins.div_ceil(8)
    }

    /// The kind of the interrupt register at `offset`, and which of the kind it
    /// is, or None if there is no such register with a model.
    fn find(&self, offset: u32) -> Option<(Kind, usize)> {
        if let Some(from_summary) = self.summary.and_then(|summary| offset.checked_sub(summary)) {
            let (words, word) = (self.pins.div_ceil(32), from_summary as usize / 4);
            if word < 2 * words {
                return Some((Kind::Summary(word < words), word % words));
            }
        }
        if let Some(from_wake) = self.wake.and_then(|wake| offset.checked_sub(wake)) {
            let register = from_wake as usize / 4;
            return (register < self.registers()).then_some((Kind::Wake, register));
        }
        let index = offset.checked_sub(self.intr)? as usize / 4;
        let (kind, register) = (index / self.registers(), index % self.registers());
        let processor = kind.checked_sub(1).map(|kind| kind / 3);
        let kind = match (kind, processor) {
            (0, _) => Kind::Raw,
            (_, Some(processor)) if processor < self.processors => match kind % 3 {
                1 => Kind::Enable(processor),
                2 => Kind::Force(processor),
                _ => Kind::Status(processor),
            },
            _ => return None,
        };
        Some((kind, register))
    }
}

/// The bits that the interrupt register `register` has for the pins `from..to`.
fn bits(register: usize, from: usize, to: usize) -> u32 {
    let below = |pin: usize| match pin.saturating_sub(8 * register) {
        pins @ 0..8 => (1 << (4 * pins)) - 1,
        _ => !0,
    };
    below(to) & !below(from)
}

/// The interrupts of the pins for one processor.
#[derive(Clone, Copy, Default)]
struct Processor {
    /// Its enables and forces.
    inte: Each,
    intf: Each,
    /// Its status when the pins were last looked at, and what of it was
    /// raised at the cycle `raised_at`.
    ints: Each,
    fresh: Each,
    raised_at: u64,
}

impl Processor {
    /// Work the status out anew from the `raw` interrupts, at `cycle`.
    fn update(&mut self, raw: Each, cycle: u64) {
        for (register, raw) in raw.into_iter().enumerate() {
            let ints = raw & self.inte[register] | self.intf[register];
            let new = ints & !self.ints[register];
            if new != 0 && self.raised_at != cycle {
                (self.fresh, self.raised_at) = ([0; REGISTERS], cycle);
            }
            self.fresh[register] |= new;
            self.ints[register] = ints;
        }
    }

    /// Whether the interrupt is requested at the clock edge `cycle`. One raised
    /// at an edge is requested from the next.
    ///
    /// "All interrupts are ORed together per-bank per-destination"
    /// (section 2.19.3).
    fn is_requested(&self, cycle: u64) -> bool {
        let fresh = if self.raised_at == cycle { self.fresh } else { [0; REGISTERS] };
        self.ints.iter().zip(fresh).any(|(ints, fresh)| ints & !fresh != 0)
    }
}

#[derive(Clone)]
pub(crate) struct IoBank {
    variant: &'static Variant,
    /// The lines of its interrupt for processors 0 and 1, among the chip's, as
    /// masks. That of a processor without a model is 0.
    lines: [u64; 2],
    /// The time up to which the pins' changes are in `levels` and
    /// `edges`, if any are since the bank came out of reset.
    synced: Option<Time>,
    /// Whether each pad's pin was high then, one bit each.
    levels: u64,
    /// The edges that the INTR registers hold.
    edges: Each,
    processors: [Processor; 2],
    /// What a pin met that has no model.
    failed: Option<&'static str>,
}

impl IoBank {
    pub(crate) fn new(variant: &'static Variant, lines: [u64; 2]) -> IoBank {
        IoBank {
            variant,
            lines,
            synced: None,
            levels: 0,
            edges: [0; REGISTERS],
            processors: Default::default(),
            failed: None,
        }
    }

    /// The register that has the interrupts of the pad `pad`, and where its
    /// bits start there.
    fn place(&self, pad: usize) -> (usize, usize) {
        let pin = pad + self.variant.interrupts.as_ref().map_or(0, |layout| layout.first_pin);
        (pin / 8, 4 * (pin % 8))
    }

    /// Take in what the pins have done up to this cycle.
    ///
    /// The edges come from the history of what the pads read, so that no pin
    /// has to be watched for them. If RESETS has had the bank in reset
    /// since the pins were last looked at, they count from its release.
    fn sync(&mut self, cx: &BusCx) {
        let now = cx.time();
        let (pads, released) = (self.variant.bank)(cx.shared::<Shared>());
        let from = match self.synced {
            Some(synced) if synced >= released => synced,
            _ => {
                self.reset();
                let high = |pad: &Pad| cx.nets.reading_at(pad.reads, released) == Level::High;
                let pins = pads.iter().enumerate();
                self.levels =
                    pins.fold(0, |levels, (pin, pad)| levels | u64::from(high(pad)) << pin);
                released
            }
        };
        for (pin, pad) in pads.iter().enumerate() {
            let (register, shift) = self.place(pin);
            // A pin can change at `from` after it was looked at then. A change
            // that was seen is to the level that is known.
            let unseen = (Bound::Included(from), Bound::Included(now));
            for change in cx.nets.reading_changes_in(pad.reads, unseen) {
                // A clock has many edges, of which INTR holds one of each kind.
                if self.edges[register] >> shift & BOTH_EDGES == BOTH_EDGES {
                    let high = cx.nets.reading_at(pad.reads, now) == Level::High;
                    self.levels = self.levels & !(1 << pin) | u64::from(high) << pin;
                    break;
                }
                let high = change.to == Level::High;
                if high != (self.levels >> pin & 1 != 0) {
                    self.levels ^= 1 << pin;
                    let edge = if high { EDGE_HIGH } else { EDGE_LOW };
                    self.edges[register] |= edge << shift;
                }
            }
        }
        self.synced = Some(now);
    }

    /// The raw interrupts of the pins of each INTR register: the edges
    /// that are held, and the levels as they are.
    ///
    /// "The level interrupts are not latched", and "The edge interrupts
    /// are stored in the INTR register" (section 2.19.3).
    fn raw(&self, pads: usize) -> Each {
        let mut raw = self.edges;
        for pad in 0..pads {
            let (register, shift) = self.place(pad);
            let high = self.levels >> pad & 1 != 0;
            raw[register] |= (if high { LEVEL_HIGH } else { LEVEL_LOW }) << shift;
        }
        raw
    }

    /// Work the processors' status out anew, as the pins are at this cycle.
    fn update(&mut self, cx: &BusCx) {
        let raw = self.raw((self.variant.bank)(cx.shared()).0.len());
        for processor in &mut self.processors {
            processor.update(raw, cx.cycle);
        }
    }

    /// Have the interrupts as the pins are, if any pin has one enabled or the
    /// bank was in reset. While none has, the edges can wait in the nets'
    /// history until a register is accessed.
    ///
    /// Returns the pads with an interrupt enabled, one bit each.
    pub(crate) fn refresh(&mut self, cx: &BusCx) -> u64 {
        let released = (self.variant.bank)(cx.shared()).1;
        let in_reset_since = self.synced.is_none_or(|synced| synced < released);
        let any = self.inte() != [0; REGISTERS];
        if in_reset_since || any {
            self.sync(cx);
            self.update(cx);
        }
        if any { self.enabled() } else { 0 }
    }

    /// The interrupts that either processor has enabled.
    fn inte(&self) -> Each {
        let [first, second] = &self.processors;
        std::array::from_fn(|register| first.inte[register] | second.inte[register])
    }

    /// The pads with an interrupt enabled, one bit each.
    fn enabled(&self) -> u64 {
        let inte = self.inte();
        (0..self.variant.pads).fold(0, |enabled, pad| {
            let (register, shift) = self.place(pad);
            enabled | u64::from(inte[register] >> shift & 0xF != 0) << pad
        })
    }

    /// Look at a pin with an interrupt enabled, whose pad is `pad`. One that
    /// floats with something connected to it is a finding.
    pub(crate) fn look(&mut self, pad: &Pad, cx: &mut BusCx) {
        let by = self.variant.interrupts.as_ref().map_or("", |layout| layout.by);
        if !pad.input_enabled() || pad.input(by, cx).is_err() {
            self.fail("an interrupt of a pad with its input disabled");
        }
    }

    /// Have the next access of a register fail with `what`, which has no model.
    pub(crate) fn fail(&mut self, what: &'static str) {
        self.failed = Some(what);
    }

    /// The place of the pad whose control register is at `offset`.
    fn pad(&self, offset: u32, cx: &BusCx) -> Result<usize, Refused> {
        let from_first = offset.checked_sub(self.variant.first_ctrl).ok_or(Refused::NoModel)?;
        match (from_first % 8, (from_first / 8) as usize) {
            (0, pad) if pad < (self.variant.bank)(cx.shared()).0.len() => Ok(pad),
            (0, pad) if pad < self.variant.pads => {
                Err(Refused::Unmodelled("a pin that the chip's package does not have"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn interrupts_read(
        &mut self,
        (kind, register): (Kind, usize),
        cx: &mut BusCx,
    ) -> Result<u32, Refused> {
        self.sync(cx);
        self.update(cx);
        let value = match kind {
            Kind::Raw => {
                let (pads, _) = (self.variant.bank)(cx.shared());
                self.all_present(register, !0, pads.len())?;
                let mut of_register = pads.iter().enumerate();
                if of_register.any(|(pad, it)| self.place(pad).0 == register && !it.input_enabled())
                {
                    let disabled = "a read of INTR for a pad with its input disabled";
                    return Err(Refused::Unmodelled(disabled));
                }
                self.raw(pads.len())[register]
            }
            Kind::Enable(processor) => self.processors[processor].inte[register],
            Kind::Force(processor) => self.processors[processor].intf[register],
            // "Interrupt status after masking & forcing" (table 299).
            Kind::Status(processor) => self.processors[processor].ints[register],
            Kind::Summary(true) => {
                let ints = &self.processors[0].ints;
                (0..32).fold(0, |summary, bit| {
                    let pin = 32 * register + bit;
                    let of_pin = ints.get(pin / 8).map_or(0, |ints| ints >> (4 * (pin % 8)) & 0xF);
                    summary | u32::from(of_pin != 0) << bit
                })
            }
            // No pin's interrupt is a Non-secure one, and a write that enables
            // a wake is a fault.
            Kind::Summary(false) | Kind::Wake => 0,
        };
        Ok(value)
    }

    fn interrupts_write(
        &mut self,
        (kind, register): (Kind, usize),
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        self.sync(cx);
        let pads = (self.variant.bank)(cx.shared()).0.len();
        match kind {
            // The edges are cleared by a write of 1, and the levels
            // are read-only (table 287).
            Kind::Raw => self.edges[register] &= !(value & EDGES),
            Kind::Enable(processor) => {
                let value = self.all_present(register, value, pads)?;
                self.processors[processor].inte[register] = value;
            }
            Kind::Force(processor) => {
                let value = self.all_present(register, value, pads)?;
                self.processors[processor].intf[register] = value;
            }
            Kind::Wake if self.all_present(register, value, pads)? != 0 => {
                let what = "a wake from the dormant mode by a pin (DORMANT_WAKE_INTE)";
                return Err(Refused::Unmodelled(what));
            }
            Kind::Wake => {}
            // Read-only in tables 299, and 778 of the RP2350, which do not say
            // what a write does.
            Kind::Status(_) | Kind::Summary(_) => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
        }
        self.update(cx);
        Ok(())
    }

    /// The bits of `value` that the interrupt register `register` has, if none
    /// is of a pin that the bank, with its `pads`, does not have.
    fn all_present(&self, register: usize, value: u32, pads: usize) -> Result<u32, Refused> {
        let Some(layout) = &self.variant.interrupts else { return Err(Refused::NoModel) };
        let value = value & bits(register, 0, layout.pins);
        match value & !bits(register, layout.first_pin, layout.first_pin + pads) {
            0 => Ok(value),
            _ => Err(Refused::Unmodelled(NO_PIN)),
        }
    }

    /// The interrupt register at `offset`, if it is one.
    fn interrupt_register(&self, offset: u32) -> Option<(Kind, usize)> {
        self.variant.interrupts.as_ref()?.find(offset)
    }
}

/// Raise the interrupts of a bank whose pins have no other signals to pass on.
/// Again whenever a register is written, or a pin with an interrupt enabled
/// changes.
pub(crate) async fn watch(cx: Cx<Bus<IoBank>>) {
    let mut waits = vec![cx.written()];
    let mut watched = Vec::new();
    loop {
        let nets = cx.access(|bank, bus| {
            let bank = &mut bank.block;
            let enabled = bank.refresh(bus);
            let pads = (bank.variant.bank)(bus.shared()).0.iter().enumerate();
            let pads: Vec<Pad> =
                pads.filter(|(pad, _)| enabled >> pad & 1 != 0).map(|(_, &pad)| pad).collect();
            pads.iter().for_each(|pad| bank.look(pad, bus));
            pads.iter().map(|pad| pad.net).collect::<Vec<NetId>>()
        });
        if nets != watched {
            waits.truncate(1);
            waits.extend(nets.iter().map(|&net| cx.changed(net)));
            watched = nets;
        }
        waits.iter_mut().for_each(Wait::renew);
        first(&mut waits).await;
    }
}

impl Block for IoBank {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        if let Some(register) = self.interrupt_register(offset) {
            return self.interrupts_read(register, cx);
        }
        let pad = self.pad(offset, cx)?;
        Ok((self.variant.bank)(cx.shared()).0[pad].io)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        if let Some(register) = self.interrupt_register(offset) {
            return self.interrupts_write(register, value, cx);
        }
        let index = self.pad(offset, cx)?;
        let shared = cx.shared::<Shared>();
        let mut pad = (self.variant.bank)(shared).0[index];
        let io = value & pad.io_bits();
        pad.io_check(io)?;
        pad.io = io;
        if let Some(output) = pad.clock_output() {
            shared.clocks.output(output, cx.time(), 0).map_err(Refused::Unmodelled)?;
        }
        *(self.variant.pad)(cx.shared_mut(), index) = pad;
        pad.settle(cx);
        Ok(())
    }

    /// The pads are the chip's, which resets them. See [`Shared::hold`].
    fn clears(&self, offset: u32) -> u32 {
        match self.interrupt_register(offset) {
            Some((Kind::Raw, _)) => !0,
            _ => 0,
        }
    }

    fn reset(&mut self) {
        *self = IoBank::new(self.variant, self.lines);
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        let line = |processor: usize| match self.processors[processor].is_requested(cycle) {
            true => self.lines[processor],
            false => 0,
        };
        line(0) | line(1)
    }
}
