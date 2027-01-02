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
//! enabled or not. A pin that is neither high nor low counts as low. The
//! registers show a change a few cycles after it, see [`SYNCHRONISED`].
//!
//! A pin also counts as low whose pad has its input disabled, as on an RP2040
//! B1: a pin that is high has a falling edge as its input is disabled, and a
//! rising one as it is enabled again. Of the RP2350 this is not known, and so
//! reading INTR of such a pad, or enabling an interrupt of it, is a fault
//! there.
//!
//! The RP2350's summary registers have a bit for each pin that requests an
//! interrupt. Every pin's interrupts are the Secure ones, as after reset:
//! ACCESSCTRL, which can make them Non-secure, has no model.
//!
//! The RP2040's user bank and both of the RP2350's have a third destination
//! besides the processors, which wakes the chip from the DORMANT state: see
//! [`crate::clocks::dormant`]. That of the RP2040's QSPI bank has no model, and
//! neither have the status registers.
// TODO: check on an RP2350 what the interrupts see of a pad whose input is
// disabled. What it does to the edges is as on the RP2040 once the input is
// enabled again.

use std::ops::Bound;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::{Cx, Wait};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Time, first};

use crate::Shared;
use crate::bus::{Block, Bus, Refused, Requests};
use crate::pad::Pad;
use crate::pio::just_before;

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

/// A read of an interrupt register at an edge shows the pins as they were just
/// before the edge this many before it.
///
/// On an RP2040 B1 a load of INTR right after the store of GPIO_OUT that
/// changes a pin shows neither its level nor its edge, and one a cycle later
/// both. That agrees with the two flip-flops of a synchroniser and an APB that
/// takes the value a cycle before the load ends. The model has the other
/// registers, the RP2350 and the edges that a write to INTR clears alike.
const SYNCHRONISED: u64 = 3;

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

impl Variant {
    /// The register that has the interrupts of the pad `pad`, and where its
    /// bits start there.
    fn place(&self, pad: usize) -> (usize, usize) {
        let pin = pad + self.interrupts.as_ref().map_or(0, |layout| layout.first_pin);
        (pin / 8, 4 * (pin % 8))
    }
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
    /// How many processors' registers have a model. What follows the
    /// processors' counts as [`WAKE`].
    pub processors: usize,
    /// The summaries for each processor: a bit for each pin with a Secure
    /// interrupt, and then as many registers for the Non-secure ones.
    pub summary: Option<u32>,
    /// Whether it is known that a pad with its input disabled is low to them.
    pub disabled_measured: bool,
    /// The bank's bit among those that ask for the wake from the DORMANT state.
    pub wake_bit: u32,
}

/// The place of the wake from the DORMANT state after the two processors, with
/// registers as theirs.
const WAKE: usize = 2;

/// The kinds of interrupt registers.
#[derive(Clone, Copy)]
enum Kind {
    Raw,
    Enable(usize),
    Force(usize),
    Status(usize),
    /// The summary of a processor's Secure interrupts, or else of its
    /// Non-secure ones.
    Summary(usize, bool),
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
            let (processor, word) = (word / (2 * words), word % (2 * words));
            if processor < self.processors {
                return Some((Kind::Summary(processor, word < words), word % words));
            }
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

/// The interrupts of the pins for one processor, or for the wake.
#[derive(Clone, Copy, Default)]
struct Processor {
    /// Its enables and forces.
    inte: Each,
    intf: Each,
    /// Its status when the pins were last looked at.
    ints: Each,
    /// Whether it gets the interrupt.
    requests: Requests,
}

impl Processor {
    /// The status in `register` with the `raw` interrupts: "Interrupt status
    /// after masking & forcing" (table 299).
    fn status(&self, raw: Each, register: usize) -> u32 {
        raw[register] & self.inte[register] | self.intf[register]
    }

    /// Work the status out anew from the `raw` interrupts, at `cycle`.
    /// The processor gets the interrupt `passing` edges later than the next.
    fn update(&mut self, raw: Each, cycle: u64, passing: u64) {
        self.ints = std::array::from_fn(|register| self.status(raw, register));
        self.requests.raise_late(cycle, u32::from(self.ints != [0; REGISTERS]), passing);
    }

    /// Whether the interrupt is requested at the clock edge `cycle`. It is from
    /// the second edge after a change of a pin, and the next after a write of
    /// INTF, as on an RP2040 B1. The model takes a write of INTE for the same.
    ///
    /// "All interrupts are ORed together per-bank per-destination"
    /// (section 2.19.3).
    fn is_requested(&self, cycle: u64) -> bool {
        self.requests.at(cycle) != 0
    }
}

/// What has been seen of a bank's pins up to a time.
#[derive(Clone, Copy, Default)]
struct Seen {
    /// That time, if the pins were looked at since the bank came out of reset.
    synced: Option<Time>,
    /// Whether each pad's pin was high then, one bit each.
    levels: u64,
    /// Whether each pad's input was enabled then, one bit each. A pad without
    /// is low.
    inputs: u64,
    /// The edges that the INTR registers hold.
    edges: Each,
}

impl Seen {
    /// Take in what the pins have done up to the time `until`.
    ///
    /// The edges come from the history of what the pads read, so that no pin
    /// has to be watched for them.
    fn sync(&mut self, variant: &Variant, until: Time, cx: &BusCx) {
        let (pads, _) = (variant.bank)(cx.shared::<Shared>());
        let Some(from) = self.synced else { return };
        let until = until.max(from);
        for (pin, pad) in pads.iter().enumerate() {
            // The bank looks as an input is enabled or disabled, so the input
            // was until now what it was then.
            if self.inputs >> pin & 1 == 0 {
                continue;
            }
            let (register, shift) = variant.place(pin);
            // A pin can change at `from` after it was looked at then. A change
            // that was seen is to the level that is known.
            let unseen = (Bound::Included(from), Bound::Included(until));
            for change in cx.nets.reading_changes_in(pad.reads, unseen) {
                // A clock has many edges, of which INTR holds one of each kind.
                if self.edges[register] >> shift & BOTH_EDGES == BOTH_EDGES {
                    let high = cx.nets.reading_at(pad.reads, until) == Level::High;
                    self.levels = self.levels & !(1 << pin) | u64::from(high) << pin;
                    break;
                }
                let high = change.to == Level::High;
                self.level_set(variant, pin, high);
            }
        }
        let inputs = inputs(pads);
        let mut changed = self.inputs ^ inputs;
        while changed != 0 {
            let pin = changed.trailing_zeros() as usize;
            changed &= changed - 1;
            let high = cx.nets.reading_at(pads[pin].reads, until) == Level::High;
            self.level_set(variant, pin, high && inputs >> pin & 1 != 0);
        }
        self.inputs = inputs;
        self.synced = Some(until);
    }

    /// Have the pad `pin` high or low, with the edge if it was not.
    fn level_set(&mut self, variant: &Variant, pin: usize, high: bool) {
        if high != (self.levels >> pin & 1 != 0) {
            self.levels ^= 1 << pin;
            let (register, shift) = variant.place(pin);
            let edge = if high { EDGE_HIGH } else { EDGE_LOW };
            self.edges[register] |= edge << shift;
        }
    }

    /// The raw interrupts of the `pads` pins of each INTR register: the edges
    /// that are held, and the levels as they are.
    ///
    /// "The level interrupts are not latched", and "The edge interrupts
    /// are stored in the INTR register" (section 2.19.3).
    fn raw(&self, variant: &Variant, pads: usize) -> Each {
        let mut raw = self.edges;
        for pad in 0..pads {
            let (register, shift) = variant.place(pad);
            let high = self.levels >> pad & 1 != 0;
            raw[register] |= (if high { LEVEL_HIGH } else { LEVEL_LOW }) << shift;
        }
        raw
    }
}

#[derive(Clone)]
pub(crate) struct IoBank {
    variant: &'static Variant,
    /// The lines of its interrupt for processors 0 and 1, among the chip's, as
    /// masks.
    lines: [u64; 2],
    /// The pins as they are, which request the interrupts and the wake.
    pins: Seen,
    /// The pins as the registers show them, which are behind.
    shown: Seen,
    processors: [Processor; 3],
    /// What a pin met that has no model.
    failed: Option<&'static str>,
}

impl IoBank {
    pub(crate) fn new(variant: &'static Variant, lines: [u64; 2]) -> IoBank {
        IoBank {
            variant,
            lines,
            pins: Seen::default(),
            shown: Seen::default(),
            processors: Default::default(),
            failed: None,
        }
    }

    /// Take in what the pins have done up to this cycle, and with `registers`
    /// also what the registers show of it.
    ///
    /// If RESETS has had the bank in reset since the pins were last looked at,
    /// the edges count from its release.
    fn sync(&mut self, cx: &BusCx, registers: bool) {
        // Between two edges, what follows until the next has yet to come.
        let now = cx.moment();
        let (pads, released) = (self.variant.bank)(cx.shared::<Shared>());
        let inputs = inputs(pads);
        if self.pins.synced.is_none_or(|synced| synced < released) {
            let before = self.pins.synced.map_or(inputs, |_| self.pins.inputs);
            self.reset();
            let high = |pad: &Pad| cx.nets.reading_at(pad.reads, released) == Level::High;
            let pins = pads.iter().enumerate();
            let levels = pins.fold(0, |levels, (pin, pad)| levels | u64::from(high(pad)) << pin);
            self.pins = Seen {
                synced: Some(released),
                levels: before & levels,
                inputs: before,
                edges: [0; REGISTERS],
            };
            self.shown = self.pins;
        }
        // PADS_BANK0 has the bank look as it enables or disables an input. That
        // has no delay here, as it was not measured.
        if inputs != self.shown.inputs {
            self.shown.sync(self.variant, now, cx);
        } else if registers {
            self.shown.sync(
                self.variant,
                just_before(cx.clock, cx.cycle.saturating_sub(SYNCHRONISED)),
                cx,
            );
        }
        self.pins.sync(self.variant, now, cx);
    }

    /// Work the processors' status out anew, as the pins are at this cycle.
    fn update(&mut self, cx: &mut BusCx, passing: u64) {
        let raw = self.pins.raw(self.variant, (self.variant.bank)(cx.shared()).0.len());
        for processor in &mut self.processors {
            processor.update(raw, cx.cycle, passing);
        }
        let wakes = self.processors[WAKE].ints != [0; REGISTERS];
        let bit = self.wake_bit();
        let pins_wake = cx.shared::<Shared>().pins_wake;
        let now = if wakes { pins_wake | bit } else { pins_wake & !bit };
        if now != pins_wake {
            cx.shared_mut::<Shared>().pins_wake = now;
        }
    }

    /// The bank's bit among those that ask for the wake from the DORMANT state,
    /// or 0 if it does not have that.
    fn wake_bit(&self) -> u32 {
        let wakes = |layout: &&Interrupts| layout.processors > WAKE;
        self.variant.interrupts.as_ref().filter(wakes).map_or(0, |layout| layout.wake_bit)
    }

    /// The edge after `cycle` at which the interrupts that the bank requests
    /// next change, if nothing else happens first.
    pub(crate) fn coming(&self, cycle: u64) -> Option<u64> {
        self.processors.iter().filter_map(|processor| processor.requests.coming(cycle)).min()
    }

    /// Have the interrupts as the pins are, if any pin has one enabled, the
    /// bank was in reset or a pad's input was enabled or disabled. While none
    /// has, the edges can wait in the nets' history until a register is
    /// accessed.
    ///
    /// Returns the pads with an interrupt enabled, one bit each.
    pub(crate) fn refresh(&mut self, cx: &mut BusCx) -> u64 {
        let (pads, released) = (self.variant.bank)(cx.shared::<Shared>());
        let inputs_changed = inputs(pads) != self.pins.inputs;
        let in_reset_since = self.pins.synced.is_none_or(|synced| synced < released);
        let any = self.inte() != [0; REGISTERS];
        if in_reset_since || inputs_changed || any {
            self.sync(cx, false);
            self.update(cx, 1);
        }
        if any { self.enabled() } else { 0 }
    }

    /// The interrupts that a processor or the wake has enabled.
    fn inte(&self) -> Each {
        let [first, second, wake] = &self.processors;
        std::array::from_fn(|at| first.inte[at] | second.inte[at] | wake.inte[at])
    }

    /// The pads with an interrupt enabled, one bit each.
    fn enabled(&self) -> u64 {
        let inte = self.inte();
        (0..self.variant.pads).fold(0, |enabled, pad| {
            let (register, shift) = self.variant.place(pad);
            enabled | u64::from(inte[register] >> shift & 0xF != 0) << pad
        })
    }

    /// Look at a pin with an interrupt enabled, whose pad is `pad`. One that
    /// floats with something connected to it is a finding.
    pub(crate) fn look(&mut self, pad: &Pad, cx: &mut BusCx) {
        let Some(layout) = &self.variant.interrupts else { return };
        pad.input(layout.by, cx);
        if !pad.input_enabled() && !layout.disabled_measured {
            self.failed = Some("an interrupt of a pad with its input disabled");
        }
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
        self.sync(cx, true);
        self.update(cx, 1);
        let pads = (self.variant.bank)(cx.shared()).0.len();
        let raw = self.shown.raw(self.variant, pads);
        let status =
            |processor: usize, register: usize| self.processors[processor].status(raw, register);
        let value = match kind {
            Kind::Raw => {
                let (pads, _) = (self.variant.bank)(cx.shared());
                self.all_present(register, !0, pads.len())?;
                let measured =
                    self.variant.interrupts.as_ref().is_some_and(|it| it.disabled_measured);
                let mut of_register = pads.iter().enumerate();
                if !measured
                    && of_register.any(|(pad, it)| {
                        self.variant.place(pad).0 == register && !it.input_enabled()
                    })
                {
                    let disabled = "a read of INTR for a pad with its input disabled";
                    return Err(Refused::Unmodelled(disabled));
                }
                raw[register]
            }
            Kind::Enable(processor) => self.processors[processor].inte[register],
            Kind::Force(processor) => self.processors[processor].intf[register],
            Kind::Status(processor) => status(processor, register),
            Kind::Summary(processor, true) => (0..32).fold(0, |summary, bit| {
                let pin = 32 * register + bit;
                let of_pin = match pin / 8 {
                    register @ 0..REGISTERS => status(processor, register) >> (4 * (pin % 8)) & 0xF,
                    _ => 0,
                };
                summary | u32::from(of_pin != 0) << bit
            }),
            // No pin's interrupt is a Non-secure one.
            Kind::Summary(_, false) => 0,
        };
        Ok(value)
    }

    fn interrupts_write(
        &mut self,
        (kind, register): (Kind, usize),
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        self.sync(cx, true);
        let pads = (self.variant.bank)(cx.shared()).0.len();
        match kind {
            // The edges are cleared by a write of 1, and the levels
            // are read-only (table 287).
            // An edge that INTR does not show yet is not cleared.
            Kind::Raw => {
                self.shown.edges[register] &= !(value & EDGES);
                self.pins = self.shown;
                self.pins.sync(self.variant, cx.moment(), cx);
            }
            Kind::Enable(processor) => {
                let value = self.all_present(register, value, pads)?;
                self.processors[processor].inte[register] = value;
            }
            Kind::Force(processor) => {
                let value = self.all_present(register, value, pads)?;
                self.processors[processor].intf[register] = value;
            }
            // Read-only in tables 299, and 778 of the RP2350, which do not say
            // what a write does.
            Kind::Status(_) | Kind::Summary(..) => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
        }
        self.update(cx, u64::from(matches!(kind, Kind::Raw)));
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

/// Whether each of `pads` has its input enabled, one bit each.
fn inputs(pads: &[Pad]) -> u64 {
    let pads = pads.iter().enumerate();
    pads.fold(0, |inputs, (pin, pad)| inputs | u64::from(pad.input_enabled()) << pin)
}

/// Raise the interrupts of a bank whose pins have no other signals to pass on.
/// Again whenever a register is written, or a pin with an interrupt enabled
/// changes.
pub(crate) async fn watch(cx: Cx<Bus<IoBank>>) {
    let mut waits = vec![cx.written()];
    let mut watched = Vec::new();
    loop {
        let (nets, next) = cx.access(|bank, bus| {
            let bank = &mut bank.block;
            let enabled = bank.refresh(bus);
            let pads = (bank.variant.bank)(bus.shared()).0.iter().enumerate();
            let pads: Vec<Pad> =
                pads.filter(|(pad, _)| enabled >> pad & 1 != 0).map(|(_, &pad)| pad).collect();
            pads.iter().for_each(|pad| bank.look(pad, bus));
            (pads.iter().map(|pad| pad.net).collect::<Vec<NetId>>(), bank.coming(bus.cycle))
        });
        if nets != watched {
            waits.truncate(1);
            waits.extend(nets.iter().map(|&net| cx.changed(net)));
            watched = nets;
        }
        let kept = waits.len();
        waits.iter_mut().for_each(Wait::renew);
        waits.extend(next.map(|cycle| cx.until(cycle)));
        first(&mut waits).await;
        waits.truncate(kept);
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
