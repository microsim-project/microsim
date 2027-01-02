//! The DMA controllers, DMA0 and DMA1: UM11126 rev 2.8 chapter 21.
//!
//! A channel copies data as XFERCFG and the descriptor say, once it is
//! triggered. The channel's descriptor, in the table at SRAMBASE, has the end
//! addresses, and is read as the channel begins. With RELOAD the one that it
//! links to follows, which has an XFERCFG too.
//!
//! A trigger sets TRIG, and the channel goes on until it is cleared, at the end
//! of a descriptor with CLRTRIG. That is a software trigger, or an edge of the
//! input that INPUTMUX gives the channel. With TRIGBURST an edge is good for
//! 2^BURSTPOWER transfers. With a level trigger the channel goes on as long as
//! the level is there, and to the end of the burst. Table 438 has an edge
//! without TRIGBURST cause "a single transfer". By table 439, in which only
//! TRIGBURST has the trigger determine "how much data is transferred", and by
//! section 21.5.8, in which such an edge starts a whole transfer, that is all
//! of the descriptor.
//!
//! The trigger output of a channel, which another can have as its input, is its
//! TRIG: section 21.5.8 has the next channel take its falling edge.
//!
//! With PERIPHREQEN each transfer waits for the request of the peripheral that
//! the channel belongs to. Of the channels that can go on the one with the
//! highest priority does, and of those the first.
//!
//! # Timing model
//!
//! The manual does not say how long anything takes. Here the DMA makes one
//! access to the bus in a cycle: a transfer is a read and then a write, and
//! nothing overlaps. It begins the cycle after what it waited for.
//!
//! # What is not modelled
//!
//! A fault: the triggers by the Hash-Crypt engine, a software
//! trigger of a channel with a level trigger and no burst, a level trigger
//! without an input, another XFERCFG for an active channel, an abort of one
//! that is enabled or busy, SWTRIG in a linked descriptor after CLRTRIG, an
//! address that is not aligned, and a number of transfers that is not a
//! multiple of a burst. So is a DMA whose clock is off while it has a transfer
//! to make.
// TODO: measure on hardware: how many cycles a transfer, a descriptor and a
// reload take, whether TRIG is cleared at the end without CLRTRIG and RELOAD
// (table 440 says so, table 441, which the model follows, does not), whether an
// edge without TRIGBURST is good for the whole descriptor, whether TRIG falls
// at the end of a burst, whether a trigger of a channel without a valid
// descriptor is kept (the model: no, by section 21.5.3), what an error does to
// the channel (the model: it stops, and is not active), and which of two
// channels of the same priority is first.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Rights, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::NetId;

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused, Requests};
use crate::fifos::check;
use crate::power::LowPower;
use crate::security::{self, Denied, Master};
use crate::signals::{Inputs, Request, Signals, Source, TRIGGER_HANDLED, Trigger, Wire, sources};

const CTRL: u32 = 0x00;
const INTSTAT: u32 = 0x04;
const SRAMBASE: u32 = 0x08;
const ENABLESET0: u32 = 0x20;
const ENABLECLR0: u32 = 0x28;
const ACTIVE0: u32 = 0x30;
const BUSY0: u32 = 0x38;
const ERRINT0: u32 = 0x40;
const INTENSET0: u32 = 0x48;
const INTENCLR0: u32 = 0x50;
const INTA0: u32 = 0x58;
const INTB0: u32 = 0x60;
const SETVALID0: u32 = 0x68;
const SETTRIG0: u32 = 0x70;
const ABORT0: u32 = 0x78;
/// The registers of channel 0, which those of the others follow.
const CHANNEL: u32 = 0x400;
const CHANNEL_SIZE: u32 = 0x10;
const CFG: u32 = 0x0;
const CTLSTAT: u32 = 0x4;
const XFERCFG: u32 = 0x8;

/// The registers of the whole DMA (table 421).
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: Some(0) },
    Modelled { name: "INTSTAT", offset: INTSTAT, reset: Some(0) },
    Modelled { name: "SRAMBASE", offset: SRAMBASE, reset: Some(0) },
    Modelled { name: "ENABLESET0", offset: ENABLESET0, reset: Some(0) },
    Modelled { name: "ENABLECLR0", offset: ENABLECLR0, reset: None },
    Modelled { name: "ACTIVE0", offset: ACTIVE0, reset: Some(0) },
    Modelled { name: "BUSY0", offset: BUSY0, reset: Some(0) },
    Modelled { name: "ERRINT0", offset: ERRINT0, reset: Some(0) },
    Modelled { name: "INTENSET0", offset: INTENSET0, reset: Some(0) },
    Modelled { name: "INTENCLR0", offset: INTENCLR0, reset: None },
    Modelled { name: "INTA0", offset: INTA0, reset: Some(0) },
    Modelled { name: "INTB0", offset: INTB0, reset: Some(0) },
    Modelled { name: "SETVALID0", offset: SETVALID0, reset: None },
    Modelled { name: "SETTRIG0", offset: SETTRIG0, reset: None },
    Modelled { name: "ABORT0", offset: ABORT0, reset: None },
];

macro_rules! channels {
    ($($n:literal)*) => {
        &[$([
            Modelled {
                name: concat!("CFG", $n),
                offset: CHANNEL + CHANNEL_SIZE * $n + CFG,
                reset: Some(0),
            },
            Modelled {
                name: concat!("CTLSTAT", $n),
                offset: CHANNEL + CHANNEL_SIZE * $n + CTLSTAT,
                reset: Some(0),
            },
            Modelled {
                name: concat!("XFERCFG", $n),
                offset: CHANNEL + CHANNEL_SIZE * $n + XFERCFG,
                reset: Some(0),
            },
        ]),*]
    };
}

/// Those of each channel.
pub(crate) const CHANNEL_REGISTERS: &[[Modelled; 3]] =
    channels!(0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22);

/// The channels of DMA0 and DMA1 (table 421, note 1).
pub(crate) const COUNTS: [usize; 2] = [23, 10];

/// CTRL (table 422).
const ENABLE: u32 = 1 << 0;
/// INTSTAT (table 423).
const ACTIVEINT: u32 = 1 << 1;
const ACTIVEERRINT: u32 = 1 << 2;
/// CFG (table 438).
const PERIPHREQEN: u32 = 1 << 0;
const HWTRIGEN: u32 = 1 << 1;
const TRIGPOL: u32 = 1 << 4;
const TRIGTYPE: u32 = 1 << 5;
const TRIGBURST: u32 = 1 << 6;
const BURSTPOWER_AT: u32 = 8;
const MAX_BURSTPOWER: u32 = 10;
const SRCBURSTWRAP: u32 = 1 << 14;
const DSTBURSTWRAP: u32 = 1 << 15;
const CHPRIORITY_AT: u32 = 16;
const CFG_BITS: u32 = PERIPHREQEN
    | HWTRIGEN
    | TRIGPOL
    | TRIGTYPE
    | TRIGBURST
    | 0xF << BURSTPOWER_AT
    | SRCBURSTWRAP
    | DSTBURSTWRAP
    | 7 << CHPRIORITY_AT;
/// CTLSTAT (table 440).
const VALIDPENDING: u32 = 1 << 0;
const TRIG: u32 = 1 << 2;
/// XFERCFG (table 441).
const CFGVALID: u32 = 1 << 0;
const RELOAD: u32 = 1 << 1;
const SWTRIG: u32 = 1 << 2;
const CLRTRIG: u32 = 1 << 3;
const SETINTA: u32 = 1 << 4;
const SETINTB: u32 = 1 << 5;
const WIDTH_AT: u32 = 8;
const SRCINC_AT: u32 = 12;
const DSTINC_AT: u32 = 14;
const XFERCOUNT_AT: u32 = 16;
const XFERCOUNT: u32 = 0x3FF << XFERCOUNT_AT;
const XFERCFG_BITS: u32 = CFGVALID
    | RELOAD
    | SWTRIG
    | CLRTRIG
    | SETINTA
    | SETINTB
    | 3 << WIDTH_AT
    | 3 << SRCINC_AT
    | 3 << DSTINC_AT
    | XFERCOUNT;

/// The bytes of a descriptor.
const DESCRIPTOR: u32 = 16;

const NO_CLOCK: &str = "a DMA that has a transfer to make while its clock is off (AHBCLKCTRL)";
const LEVEL_BY_SOFTWARE: &str =
    "a software trigger of a DMA channel with a level trigger and no burst";

/// What a channel has as its request (tables 413 and 414), if one is connected.
fn request_of(channel: usize) -> Option<Request> {
    const INTERFACES: [usize; 9] = [8, 0, 1, 3, 2, 4, 5, 6, 7];
    match channel {
        0 => Some(Request::Hash),
        2..=19 => {
            let interface = INTERFACES[(channel - 2) / 2];
            Some(match channel % 2 {
                0 => Request::Receive(interface),
                _ => Request::Transmit(interface),
            })
        }
        21 | 22 => Some(Request::Adc(channel - 21)),
        _ => None,
    }
}

/// The end addresses of a descriptor, and the one that it links to.
#[derive(Clone, Copy, Debug)]
struct Descriptor {
    source: u32,
    destination: u32,
    link: u32,
}

/// Where a channel is with the transfer that XFERCFG describes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum State {
    /// There is none, or it is over.
    #[default]
    Idle,
    /// It waits for SETVALID0.
    Invalid,
    Valid,
}

#[derive(Clone, Copy, Default)]
struct Channel {
    cfg: u32,
    /// XFERCFG, whose XFERCOUNT counts down.
    xfercfg: u32,
    enabled: bool,
    state: State,
    /// The addresses, once they are read.
    descriptor: Option<Descriptor>,
    /// It has been triggered since it was given the transfer.
    active: bool,
    /// Triggered until CLRTRIG.
    triggered: bool,
    /// The transfers that are left of a burst.
    burst: u32,
    /// Its level trigger is asserted.
    level: bool,
    valid_pending: bool,
}

impl Channel {
    fn is_triggered(&self) -> bool {
        self.triggered || self.burst > 0 || self.level
    }

    /// The transfers of a burst.
    fn burst(&self) -> u32 {
        1 << (self.cfg >> BURSTPOWER_AT & 0xF)
    }

    fn has_level_trigger(&self) -> bool {
        self.cfg & (HWTRIGEN | TRIGTYPE) == HWTRIGEN | TRIGTYPE
    }

    /// The transfers that are left after the next.
    fn count(&self) -> u32 {
        (self.xfercfg & XFERCOUNT) >> XFERCOUNT_AT
    }

    fn size(&self) -> Size {
        match self.xfercfg >> WIDTH_AT & 3 {
            0 => Size::Byte,
            1 => Size::Half,
            _ => Size::Word,
        }
    }

    /// The address of the next transfer, of those that end at `end`: "The
    /// address to be used in the transfer is calculated from the end address,
    /// data width, and transfer size" (table 418). With `wraps` each burst has
    /// the same.
    fn address(&self, end: u32, increment_at: u32, wraps: u32) -> u32 {
        let width = 1 << (self.xfercfg >> WIDTH_AT & 3);
        let step = match self.xfercfg >> increment_at & 3 {
            0 => 0,
            increment => width << (increment - 1),
        };
        let left = match self.cfg & wraps {
            0 => self.count(),
            _ => self.count() % self.burst(),
        };
        end.wrapping_sub(left * step)
    }

    /// Give it the transfer `xfercfg`, whose addresses are those of
    /// `descriptor` or are to be read.
    fn configure(&mut self, xfercfg: u32, descriptor: Option<Descriptor>) -> Result<(), Refused> {
        check(xfercfg, XFERCFG_BITS, &[])?;
        if xfercfg >> WIDTH_AT & 3 == 3 {
            return Err(Refused::Unmodelled("the reserved WIDTH of a DMA channel"));
        }
        (self.xfercfg, self.descriptor) = (xfercfg, descriptor);
        self.state = State::Invalid;
        if xfercfg & CFGVALID != 0 || std::mem::take(&mut self.valid_pending) {
            self.state = State::Valid;
        }
        Ok(())
    }

    /// Trigger it by software. "Additional DMA requests or triggers will have
    /// no effect until the channel configuration is updated by software"
    /// (section 21.5.3).
    fn software_trigger(&mut self) -> Result<(), Refused> {
        if self.has_level_trigger() && self.cfg & TRIGBURST == 0 {
            return Err(Refused::Unmodelled(LEVEL_BY_SOFTWARE));
        }
        self.triggered |= self.state != State::Idle;
        Ok(())
    }

    fn trigger_clear(&mut self) {
        (self.triggered, self.burst) = (false, 0);
    }

    /// Have it do nothing until it is given another transfer.
    fn stop(&mut self) {
        (self.state, self.active, self.descriptor) = (State::Idle, false, None);
    }
}

/// A DMA.
#[derive(Clone)]
pub(crate) struct Dma {
    number: usize,
    irq: u32,
    signals: Signals,
    enabled: bool,
    base: u32,
    channels: Vec<Channel>,
    /// The channel with an operation in the pipeline.
    busy: Option<usize>,
    errors: u32,
    interrupts_a: u32,
    interrupts_b: u32,
    interrupts_enabled: u32,
    requests: Requests,
    /// The triggers of peripherals that were high when last looked at, by the
    /// trigger inputs, and the trigger outputs, by the channels.
    wires: u32,
    outputs: u32,
}

impl Dma {
    /// The DMA `number`, which requests the interrupt `irq`, as after reset.
    pub fn new(number: usize, irq: u32, signals: Signals) -> Dma {
        Dma {
            number,
            irq,
            signals,
            enabled: false,
            base: 0,
            channels: vec![Channel::default(); COUNTS[number]],
            busy: None,
            errors: 0,
            interrupts_a: 0,
            interrupts_b: 0,
            interrupts_enabled: 0,
            requests: Requests::default(),
            wires: 0,
            outputs: 0,
        }
    }

    /// The channels that `is_set` is true for, one bit each.
    fn bits(&self, is_set: impl Fn(&Channel) -> bool) -> u32 {
        (0..).zip(&self.channels).map(|(n, channel)| u32::from(is_set(channel)) << n).sum()
    }

    /// The channels whose bits are set in `value`.
    fn each(&mut self, value: u32) -> impl Iterator<Item = &mut Channel> {
        let channels = self.channels.iter_mut().enumerate();
        channels.filter(move |(n, _)| value >> n & 1 != 0).map(|(_, channel)| channel)
    }

    fn intstat(&self) -> u32 {
        let pending = (self.interrupts_a | self.interrupts_b) & self.interrupts_enabled;
        let flag = |bits: u32, flag| if bits != 0 { flag } else { 0 };
        flag(pending, ACTIVEINT) | flag(self.errors, ACTIVEERRINT)
    }

    /// The net of the trigger input `input`, if it is of a peripheral.
    fn wire(&self, input: u32) -> Option<(Trigger, Wire)> {
        match sources(self.number).get(input as usize) {
            Some(&Source::Trigger(trigger)) => Some((trigger, self.signals.trigger(trigger))),
            _ => None,
        }
    }

    /// Look at the triggers again, and return those that changed.
    fn triggers_look(&mut self, cx: &BusCx) -> (u32, u32) {
        let inputs = 0..sources(self.number).len() as u32;
        let high = |input: &u32| self.wire(*input).is_some_and(|(_, wire)| wire.is_high(cx));
        let wires = inputs.filter(high).fold(0, |wires, input| wires | 1 << input);
        let outputs = self.bits(Channel::is_triggered);
        let changed = (wires ^ self.wires, outputs ^ self.outputs);
        (self.wires, self.outputs) = (wires, outputs);
        changed
    }

    /// Whether the trigger input `input` is high, and changed among `wires` or
    /// `outputs`.
    fn input(&self, input: u32, inputs: &Inputs, wires: u32, outputs: u32) -> (bool, bool) {
        let bit = |bits: u32, n: u32| n < 32 && bits >> n & 1 != 0;
        match sources(self.number).get(input as usize) {
            Some(Source::Trigger(_)) => (bit(self.wires, input), bit(wires, input)),
            Some(&Source::Output(n)) => {
                let channel = inputs.outputs[n];
                (bit(self.outputs, channel), bit(outputs, channel))
            }
            _ => (false, false),
        }
    }

    /// Tell the peripheral behind the trigger input `input` that its trigger
    /// was taken: a timer clears it then.
    fn trigger_handled(&self, input: u32, cx: &mut BusCx) {
        let (timer, trigger) = match self.wire(input) {
            Some((Trigger::Match(timer, channel), _)) => (self.signals.timers[timer], channel),
            Some((Trigger::Sct(request), _)) => (self.signals.sct, request),
            _ => return,
        };
        cx.peripheral_signal(timer, Signal { number: TRIGGER_HANDLED, data: [trigger as u32, 0] });
    }

    /// Take in what the hardware triggers have done, also those that the
    /// channels give each other.
    fn triggers_take(&mut self, cx: &mut BusCx) {
        let inputs = cx.shared::<Shared>().dma_inputs[self.number];
        loop {
            let (wires, outputs) = self.triggers_look(cx);
            for n in 0..self.channels.len() {
                let input = inputs.triggers[n];
                let enabled = input < 32 && inputs.triggers_enabled >> input & 1 != 0;
                let (level, changed) = self.input(input, &inputs, wires, outputs);
                let channel = &mut self.channels[n];
                let matches = level == (channel.cfg & TRIGPOL != 0) && enabled;
                channel.level =
                    channel.has_level_trigger() && matches && channel.state != State::Idle;
                let is_edge = channel.cfg & (HWTRIGEN | TRIGTYPE) == HWTRIGEN;
                if !(is_edge && matches && changed) || channel.state == State::Idle {
                    continue;
                }
                match channel.cfg & TRIGBURST {
                    0 => channel.triggered = true,
                    _ if channel.burst == 0 => channel.burst = channel.burst(),
                    _ => {}
                }
                self.trigger_handled(input, cx);
            }
            if self.bits(Channel::is_triggered) == self.outputs {
                break;
            }
        }
        for channel in &mut self.channels {
            channel.active |= Self::is_started(self.enabled, channel);
        }
        self.request(cx);
    }

    /// Whether `channel` goes on as far as it and the DMA are concerned.
    fn is_started(enabled: bool, channel: &Channel) -> bool {
        enabled && channel.enabled && channel.state == State::Valid && channel.is_triggered()
    }

    /// Request the interrupt, or not, from the next clock edge on.
    fn request(&mut self, cx: &BusCx) {
        self.requests.set(cx.cycle, self.intstat());
    }

    /// The channel `n`'s request, if it waits for one.
    fn request_wire(&self, n: usize) -> Option<Wire> {
        let paced = self.channels[n].cfg & PERIPHREQEN != 0;
        let request = request_of(n).filter(|_| paced);
        request.map(|request| self.signals.request(request))
    }

    /// The channel to go on with, if one can.
    fn pick(&self, cx: &BusCx) -> Option<usize> {
        let enabled = cx.shared::<Shared>().dma_inputs[self.number].requests_enabled;
        let ready = (0..self.channels.len()).filter(|&n| {
            let channel = &self.channels[n];
            let requested = channel.cfg & PERIPHREQEN == 0
                || enabled >> n & 1 != 0
                    && self.request_wire(n).is_some_and(|wire| wire.is_high(cx));
            requested && Self::is_started(self.enabled, channel)
        });
        ready.min_by_key(|&n| self.channels[n].cfg >> CHPRIORITY_AT & 7)
    }

    /// The nets that can have a channel go on.
    fn nets(&self, cx: &BusCx) -> Vec<NetId> {
        let inputs = &cx.shared::<Shared>().dma_inputs[self.number];
        let channels = self.channels.iter().enumerate();
        channels
            .filter(|(_, channel)| channel.state != State::Idle)
            .flat_map(|(n, channel)| {
                let trigger = (channel.cfg & HWTRIGEN != 0).then_some(inputs.triggers[n]);
                let trigger = trigger.and_then(|input| self.wire(input));
                let trigger = trigger.map(|(_, wire)| wire.net);
                [trigger, self.request_wire(n).map(|wire| wire.net)].into_iter().flatten()
            })
            .collect()
    }

    /// Whether the model has what the channel `n` is configured for, as it is
    /// to go on.
    fn channel_check(&self, n: usize, cx: &BusCx) -> Result<(), Refused> {
        let channel = &self.channels[n];
        let refused = |what| Err(Refused::Unmodelled(what));
        if channel.state == State::Idle || !channel.enabled {
            return Ok(());
        }
        let inputs = &cx.shared::<Shared>().dma_inputs[self.number];
        let source = sources(self.number).get(inputs.triggers[n] as usize);
        let enabled = source.is_some() && inputs.triggers_enabled >> inputs.triggers[n] & 1 != 0;
        if channel.has_level_trigger() && !enabled {
            return refused("a level trigger of a DMA channel without an input (INPUTMUX)");
        }
        let in_bursts = channel.cfg & (SRCBURSTWRAP | DSTBURSTWRAP) != 0
            || channel.cfg & (HWTRIGEN | TRIGBURST) == HWTRIGEN | TRIGBURST;
        let fits = (channel.count() + 1).is_multiple_of(channel.burst());
        if in_bursts && channel.descriptor.is_none() && !fits {
            return refused("a DMA channel whose transfers are not a multiple of its burst");
        }
        Ok(())
    }

    /// Begin a transfer of the channel `n`: the addresses that it reads and
    /// writes.
    fn transfer_begin(&mut self, n: usize, cx: &mut BusCx) -> Option<(u32, u32, Size)> {
        let channel = &mut self.channels[n];
        let descriptor = channel.descriptor?;
        if channel.level && channel.burst == 0 {
            channel.burst = if channel.cfg & TRIGBURST != 0 { channel.burst() } else { 1 };
            let input = cx.shared::<Shared>().dma_inputs[self.number].triggers[n];
            self.trigger_handled(input, cx);
        }
        let channel = &self.channels[n];
        let source = channel.address(descriptor.source, SRCINC_AT, SRCBURSTWRAP);
        let destination = channel.address(descriptor.destination, DSTINC_AT, DSTBURSTWRAP);
        Some((source, destination, channel.size()))
    }

    /// End a transfer of the channel `n`. Returns where the next descriptor is,
    /// if this was the last of one with RELOAD.
    fn transfer_end(&mut self, n: usize) -> Option<u32> {
        let channel = &mut self.channels[n];
        channel.burst = channel.burst.saturating_sub(1);
        let exhausted = channel.count() == 0;
        let left = channel.count().wrapping_sub(1) << XFERCOUNT_AT & XFERCOUNT;
        channel.xfercfg = channel.xfercfg & !XFERCOUNT | left;
        if !exhausted {
            return None;
        }
        if channel.xfercfg & CLRTRIG != 0 {
            channel.trigger_clear();
        }
        let link = channel.descriptor.map(|descriptor| descriptor.link);
        let link = link.filter(|_| channel.xfercfg & RELOAD != 0);
        if link.is_none() {
            channel.stop();
            self.interrupts_set(n, self.channels[n].xfercfg);
        }
        link
    }

    /// Set the interrupt flags that the exhausted `xfercfg` of the channel `n`
    /// asks for.
    fn interrupts_set(&mut self, n: usize, xfercfg: u32) {
        self.interrupts_a |= u32::from(xfercfg & SETINTA != 0) << n;
        self.interrupts_b |= u32::from(xfercfg & SETINTB != 0) << n;
    }

    /// Give the channel `n` the transfer `xfercfg` of the descriptor that it
    /// was linked to.
    fn reload(&mut self, n: usize, xfercfg: u32, next: Descriptor) -> Result<(), Refused> {
        let before = self.channels[n].xfercfg;
        if xfercfg & SWTRIG != 0 && before & CLRTRIG != 0 {
            return Err(Refused::Unmodelled(
                "SWTRIG of a linked descriptor of a DMA after one with CLRTRIG",
            ));
        }
        self.channels[n].configure(xfercfg, Some(next))?;
        self.interrupts_set(n, before);
        Ok(())
    }

    /// Have the channel `n` stop after an error.
    fn fail(&mut self, n: usize) {
        self.errors |= 1 << n;
        self.channels[n].stop();
        self.channels[n].trigger_clear();
    }

    /// The channel and the register at `offset`.
    fn channel(&self, offset: u32) -> Result<(usize, u32), Refused> {
        let from_first = offset.checked_sub(CHANNEL).ok_or(Refused::NoModel)?;
        let n = (from_first / CHANNEL_SIZE) as usize;
        if n >= self.channels.len() {
            return Err(Refused::NoModel);
        }
        Ok((n, from_first % CHANNEL_SIZE))
    }

    fn channel_write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let (n, register) = self.channel(offset)?;
        let channel = &mut self.channels[n];
        match register {
            CFG => {
                check(value, CFG_BITS, &[])?;
                if value >> BURSTPOWER_AT & 0xF > MAX_BURSTPOWER {
                    return Err(Refused::Unmodelled("a BURSTPOWER of a DMA channel above 10"));
                }
                channel.cfg = value;
            }
            XFERCFG => {
                if channel.active || self.busy == Some(n) {
                    return Err(Refused::Unmodelled(
                        "a write to XFERCFG of a DMA channel that is active",
                    ));
                }
                channel.configure(value, None)?;
                if value & SWTRIG != 0 {
                    channel.software_trigger()?;
                }
            }
            CTLSTAT => return Err(ONLY_READ),
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn register_write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let all = (1 << self.channels.len()) - 1;
        let bits = match offset {
            CTRL => ENABLE,
            SRAMBASE => !0x1FF,
            ENABLESET0..=ABORT0 => all,
            _ => !0,
        };
        check(value, bits, &[])?;
        match offset {
            CTRL => {
                self.enabled = value & ENABLE != 0;
                if !self.enabled {
                    self.channels.iter_mut().for_each(Channel::trigger_clear);
                }
            }
            SRAMBASE => self.base = value,
            ENABLESET0 => self.each(value).for_each(|channel| channel.enabled = true),
            ENABLECLR0 => self.each(value).for_each(|channel| channel.enabled = false),
            ERRINT0 => self.errors &= !value,
            INTENSET0 => self.interrupts_enabled |= value,
            INTENCLR0 => self.interrupts_enabled &= !value,
            INTA0 => self.interrupts_a &= !value,
            INTB0 => self.interrupts_b &= !value,
            SETVALID0 => self.each(value).for_each(|channel| match channel.state {
                State::Invalid => channel.state = State::Valid,
                _ => channel.valid_pending = true,
            }),
            SETTRIG0 => self.each(value).try_for_each(Channel::software_trigger)?,
            ABORT0 => {
                let busy = self.busy.map_or(0, |n| 1 << n);
                if self.each(value).any(|channel| channel.enabled) || busy & value != 0 {
                    return Err(Refused::Unmodelled(
                        "an abort of a DMA channel that is enabled or busy",
                    ));
                }
                self.each(value).for_each(|channel| {
                    channel.stop();
                    channel.trigger_clear();
                    channel.valid_pending = false;
                });
            }
            INTSTAT | ACTIVE0 | BUSY0 => return Err(ONLY_READ),
            _ => return self.channel_write(offset, value),
        }
        Ok(())
    }
}

const ONLY_READ: Refused = Refused::Unmodelled("a write to a register that is only read");

impl Block for Dma {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            CTRL => u32::from(self.enabled),
            INTSTAT => self.intstat(),
            SRAMBASE => self.base,
            ENABLESET0 => self.bits(|channel| channel.enabled),
            ACTIVE0 => self.bits(|channel| channel.active),
            BUSY0 => self.busy.map_or(0, |n| 1 << n),
            ERRINT0 => self.errors,
            INTENSET0 => self.interrupts_enabled,
            INTA0 => self.interrupts_a,
            INTB0 => self.interrupts_b,
            ENABLECLR0 | INTENCLR0 | SETVALID0 | SETTRIG0 | ABORT0 => {
                return Err(Refused::Unmodelled("a read of a register that is only written"));
            }
            _ => {
                let (n, register) = self.channel(offset)?;
                let channel = &self.channels[n];
                match register {
                    CFG => channel.cfg,
                    CTLSTAT => {
                        let trig = if channel.is_triggered() { TRIG } else { 0 };
                        trig | if channel.valid_pending { VALIDPENDING } else { 0 }
                    }
                    XFERCFG => channel.xfercfg,
                    _ => return Err(Refused::NoModel),
                }
            }
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        // What the triggers did before counts by the configuration of then.
        self.triggers_take(cx);
        self.register_write(offset, value)?;
        self.triggers_take(cx);
        (0..self.channels.len()).try_for_each(|n| self.channel_check(n, cx))
    }

    /// INPUTMUX has other inputs for the channels. That is no edge.
    fn signal(&mut self, _: Signal, cx: &mut BusCx) -> Result<(), Refused> {
        self.triggers_look(cx);
        (0..self.channels.len()).try_for_each(|n| self.channel_check(n, cx))
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Dma::new(self.number, self.irq, self.signals);
    }

    /// A transfer may not wait for its trigger or its request either, which
    /// only HWWAKE lets a DMA serve in deep-sleep mode.
    fn sleep(&mut self, _: LowPower, _: &mut BusCx) -> Result<(), Refused> {
        let has_transfer = |channel: &Channel| {
            channel.active || self.enabled && channel.enabled && channel.state == State::Valid
        };
        if self.busy.is_some() || self.channels.iter().any(has_transfer) {
            return Err(Refused::Unmodelled("a low-power mode with a transfer of a DMA to come"));
        }
        Ok(())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.reset(Reset::Software, cx);
        Ok(())
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle) != 0) << self.irq
    }
}

/// Make the transfers of the channels, for as long as the chip runs.
pub(crate) async fn run(cx: Cx<Bus<Dma>>) {
    loop {
        let (picked, nets) = cx.access(|bus, cx| {
            bus.block.triggers_take(cx);
            let picked = bus.block.pick(cx);
            bus.block.busy = picked;
            (picked, if picked.is_none() { bus.block.nets(cx) } else { Vec::new() })
        });
        let Some(channel) = picked else {
            let nets = nets.into_iter().map(|net| cx.changed(net));
            first(nets.chain([cx.written()]).collect::<Vec<_>>()).await;
            cx.access(|bus, cx| bus.block.triggers_take(cx));
            cx.clocks(1).await;
            continue;
        };
        if let Err(what) = transfer(&cx, channel).await {
            cx.fault(PeripheralFault::Unmodelled { what });
            return;
        }
    }
}

/// An access of a DMA that the bus answered with an error.
enum Stop {
    BusError,
    Unmodelled(&'static str),
}

impl From<Refused> for Stop {
    fn from(refused: Refused) -> Stop {
        match refused {
            Refused::Unmodelled(what) => Stop::Unmodelled(what),
            _ => unreachable!("a DMA's transfers refuse only what has no model"),
        }
    }
}

/// Make one transfer of the channel `n`, with all that belongs to it.
async fn transfer(cx: &Cx<Bus<Dma>>, n: usize) -> Result<(), &'static str> {
    let clocked = cx.access(|bus, cx| {
        bus.gate.is_none_or(|gate| gate.check(&cx.shared::<Shared>().gates).is_ok())
    });
    if !clocked {
        return Err(NO_CLOCK);
    }
    match transfer_make(cx, n).await {
        Ok(()) => {}
        Err(Stop::BusError) => cx.regs(|bus| bus.block.fail(n)),
        Err(Stop::Unmodelled(what)) => return Err(what),
    }
    Ok(())
}

async fn transfer_make(cx: &Cx<Bus<Dma>>, n: usize) -> Result<(), Stop> {
    let (base, loaded) = cx.regs(|bus| {
        let dma = &bus.block;
        (dma.base + DESCRIPTOR * n as u32, dma.channels[n].descriptor.is_some())
    });
    if !loaded {
        let descriptor = descriptor_read(cx, base).await?;
        cx.regs(|bus| bus.block.channels[n].descriptor = Some(descriptor));
    }
    let Some((source, destination, size)) = cx.access(|bus, cx| bus.block.transfer_begin(n, cx))
    else {
        return Ok(());
    };
    let value = read(cx, source, size).await?;
    aligned(destination, size)?;
    let rights = security_check(cx, destination, true)?;
    let written = cx.bus_write_as(rights, destination, size, value).await;
    written.map_err(|_| Stop::BusError)?;
    let link = cx.access(|bus, cx| {
        let link = bus.block.transfer_end(n);
        bus.block.triggers_take(cx);
        link
    });
    cx.clocks(1).await;
    let Some(link) = link else { return Ok(()) };
    if link % DESCRIPTOR != 0 {
        return Err(Stop::Unmodelled("a link of a DMA descriptor that is not aligned to 16 bytes"));
    }
    let xfercfg = read(cx, link, Size::Word).await?;
    let next = descriptor_read(cx, link).await?;
    cx.access(|bus, cx| {
        let done = bus.block.reload(n, xfercfg, next);
        bus.block.triggers_take(cx);
        done.and_then(|()| bus.block.channel_check(n, cx))
    })?;
    Ok(())
}

/// Read the addresses of the descriptor at `address`.
async fn descriptor_read(cx: &Cx<Bus<Dma>>, address: u32) -> Result<Descriptor, Stop> {
    Ok(Descriptor {
        source: read(cx, address + 0x4, Size::Word).await?,
        destination: read(cx, address + 0x8, Size::Word).await?,
        link: read(cx, address + 0xC, Size::Word).await?,
    })
}

/// Read from the bus, which takes a cycle.
async fn read(cx: &Cx<Bus<Dma>>, address: u32, size: Size) -> Result<u32, Stop> {
    aligned(address, size)?;
    let rights = security_check(cx, address, false)?;
    let value = cx.bus_read_as(rights, address, size).await.map_err(|_| Stop::BusError)?;
    cx.clocks(1).await;
    Ok(value)
}

/// The rights for an access to `address`, which the secure AHB controller may
/// refuse.
fn security_check(cx: &Cx<Bus<Dma>>, address: u32, is_write: bool) -> Result<Rights, Stop> {
    cx.access(|bus, cx| {
        let master = [Master::Dma0, Master::Dma1][bus.block.number];
        security::master_check(master, address, is_write, cx)
    })
    .map_err(|denied| match denied {
        Denied::BusError => Stop::BusError,
        Denied::Unmodelled(what) => Stop::Unmodelled(what),
    })
}

/// Section 21.5.7.
fn aligned(address: u32, size: Size) -> Result<(), Stop> {
    match address % size.bytes() {
        0 => Ok(()),
        _ => Err(Stop::Unmodelled("a transfer of a DMA at an address that is not aligned")),
    }
}
