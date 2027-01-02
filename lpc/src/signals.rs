//! What the DMAs hear from the peripherals, as nets inside the chip: their
//! requests, which pace a channel, and their triggers, which start one (UM11126
//! rev 2.8 section 21.5.1).
//!
//! A peripheral drives its nets, high while it requests, and a DMA waits for
//! those that its channels use. INPUTMUX says which ones these are.

use microsim_core::peripheral::BusCx;
use microsim_core::sim;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_desc::Chip;

use crate::Shared;
use crate::clocks::TIMERS;
use crate::pads::INTERFACES;

/// A request of a peripheral.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Request {
    /// That of a Flexcomm interface to receive.
    Receive(usize),
    /// That to transmit.
    Transmit(usize),
    /// That of a FIFO of the ADC.
    Adc(usize),
    /// That of the hash and AES engine.
    Hash,
}

/// The FIFOs of the ADC.
pub(crate) const ADC_FIFOS: usize = 2;
const HASH: usize = 2 * INTERFACES + ADC_FIFOS;
const REQUESTS: usize = HASH + 1;

impl Request {
    fn index(self) -> usize {
        match self {
            Request::Receive(interface) => 2 * interface,
            Request::Transmit(interface) => 2 * interface + 1,
            Request::Adc(fifo) => 2 * INTERFACES + fifo,
            Request::Hash => HASH,
        }
    }

    fn name(index: usize) -> String {
        match index.checked_sub(2 * INTERFACES) {
            Some(_) if index == HASH => "HASHCRYPT_REQUEST".into(),
            Some(fifo) => format!("ADC0_FIFO{fifo}_REQUEST"),
            None => {
                let way = if index.is_multiple_of(2) { "RX" } else { "TX" };
                format!("FLEXCOMM{}_{way}_REQUEST", index / 2)
            }
        }
    }
}

/// A trigger of a peripheral.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Trigger {
    /// The request of a pin interrupt.
    Pin(usize),
    /// A match of a CTIMER, by its number, with MR0 or MR1.
    Match(usize, usize),
    /// The output of the comparator.
    Comparator,
    /// A DMA request of the SCTimer, which is a trigger by table 416.
    Sct(usize),
}

/// The pin interrupts and the match registers of a timer that are triggers.
pub(crate) const PINS: usize = 4;
pub(crate) const TIMER_MATCHES: usize = 2;
/// The DMA requests of the SCTimer.
pub(crate) const SCT_REQUESTS: usize = 2;
const COMPARATOR: usize = PINS + TIMERS * TIMER_MATCHES;
const SCT: usize = COMPARATOR + 1;
const TRIGGERS: usize = SCT + SCT_REQUESTS;

/// The number of the [`Signal`](microsim_core::peripheral::Signal) that a DMA
/// took a trigger of a timer: that of the match register or the request in its
/// data.
pub(crate) const TRIGGER_HANDLED: u32 = 0;

impl Trigger {
    fn index(self) -> usize {
        match self {
            Trigger::Pin(pin) => pin,
            Trigger::Match(timer, channel) => PINS + timer * TIMER_MATCHES + channel,
            Trigger::Comparator => COMPARATOR,
            Trigger::Sct(request) => SCT + request,
        }
    }

    fn name(index: usize) -> String {
        match index.checked_sub(PINS) {
            Some(_) if index == COMPARATOR => "CMP0_TRIGGER".into(),
            Some(_) if index >= SCT => format!("SCT0_REQUEST{}", index - SCT),
            Some(n) => format!("CTIMER{}_MATCH{}", n / TIMER_MATCHES, n % TIMER_MATCHES),
            None => format!("PINT{index}_TRIGGER"),
        }
    }
}

/// A request or a trigger, as the net that it is on.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Wire {
    pub net: NetId,
    driver: DriverId,
}

impl Wire {
    fn new(sim: &mut sim::Builder, name: String) -> Wire {
        let net = sim.net_add(name);
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::Low);
        Wire { net, driver }
    }

    pub fn drive(&self, high: bool, cx: &mut BusCx) {
        cx.drive(self.driver, if high { Drive::High } else { Drive::Low });
    }

    pub fn is_high(&self, cx: &BusCx) -> bool {
        cx.nets.level(self.net) == Level::High
    }
}

/// All of them, and where the peripherals are that have to hear of a DMA or of
/// INPUTMUX, by the addresses of their registers.
#[derive(Clone, Copy)]
pub(crate) struct Signals {
    requests: [Wire; REQUESTS],
    triggers: [Wire; TRIGGERS],
    pub timers: [u32; TIMERS],
    pub sct: u32,
    pub dmas: [u32; DMAS],
}

/// The DMAs, DMA0 and DMA1.
pub(crate) const DMAS: usize = 2;

impl Signals {
    pub fn new(sim: &mut sim::Builder, chip: &Chip) -> Result<Signals, String> {
        let base = |name: String| {
            let base = chip.peripheral(&name).and_then(|peripheral| peripheral.base);
            base.ok_or_else(|| format!("it has no {name}"))
        };
        let (mut timers, mut dmas) = ([0; TIMERS], [0; DMAS]);
        for (number, timer) in timers.iter_mut().enumerate() {
            *timer = base(format!("CTIMER{number}"))?;
        }
        for (number, dma) in dmas.iter_mut().enumerate() {
            *dma = base(format!("DMA{number}"))?;
        }
        Ok(Signals {
            requests: std::array::from_fn(|index| Wire::new(sim, Request::name(index))),
            triggers: std::array::from_fn(|index| Wire::new(sim, Trigger::name(index))),
            timers,
            sct: base("SCT0".into())?,
            dmas,
        })
    }

    pub fn request(&self, request: Request) -> Wire {
        self.requests[request.index()]
    }

    pub fn trigger(&self, trigger: Trigger) -> Wire {
        self.triggers[trigger.index()]
    }
}

/// The most channels that a DMA has.
pub(crate) const CHANNELS: usize = 23;
/// The trigger inputs of a DMA that take the trigger outputs of channels.
pub(crate) const OUTPUTS: usize = 4;

/// What INPUTMUX has for a DMA, as its registers read. One that selects nothing
/// has the value after reset.
#[derive(Clone, Copy)]
pub(crate) struct Inputs {
    /// The trigger input of each channel, DMAn_ITRIG_INMUX.
    pub triggers: [u32; CHANNELS],
    /// The channels whose trigger outputs are inputs, DMAn_OTRIG_INMUX.
    pub outputs: [u32; OUTPUTS],
    /// DMAn_REQ_ENA and DMAn_ITRIG_ENA.
    pub requests_enabled: u32,
    pub triggers_enabled: u32,
}

/// Where a trigger input of a DMA comes from (table 416).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Source {
    Trigger(Trigger),
    /// The trigger output of the channel that DMAn_OTRIG_INMUX selects.
    Output(usize),
    Unmodelled(&'static str),
}

const HASH_CRYPT: Source = Source::Unmodelled("a trigger of a DMA by the Hash-Crypt engine");

/// The trigger inputs of DMA0 and DMA1.
const SOURCES: [&[Source]; DMAS] = [
    &[
        Source::Trigger(Trigger::Pin(0)),
        Source::Trigger(Trigger::Pin(1)),
        Source::Trigger(Trigger::Pin(2)),
        Source::Trigger(Trigger::Pin(3)),
        Source::Trigger(Trigger::Match(0, 0)),
        Source::Trigger(Trigger::Match(0, 1)),
        Source::Trigger(Trigger::Match(1, 0)),
        Source::Trigger(Trigger::Match(1, 1)),
        Source::Trigger(Trigger::Match(2, 0)),
        Source::Trigger(Trigger::Match(2, 1)),
        Source::Trigger(Trigger::Match(3, 0)),
        Source::Trigger(Trigger::Match(3, 1)),
        Source::Trigger(Trigger::Match(4, 0)),
        Source::Trigger(Trigger::Match(4, 1)),
        Source::Trigger(Trigger::Comparator),
        Source::Output(0),
        Source::Output(1),
        Source::Output(2),
        Source::Output(3),
        Source::Trigger(Trigger::Sct(0)),
        Source::Trigger(Trigger::Sct(1)),
        HASH_CRYPT,
    ],
    &[
        Source::Trigger(Trigger::Pin(0)),
        Source::Trigger(Trigger::Pin(1)),
        Source::Trigger(Trigger::Pin(2)),
        Source::Trigger(Trigger::Pin(3)),
        Source::Trigger(Trigger::Match(0, 0)),
        Source::Trigger(Trigger::Match(0, 1)),
        Source::Trigger(Trigger::Match(2, 0)),
        Source::Trigger(Trigger::Match(4, 0)),
        Source::Output(0),
        Source::Output(1),
        Source::Output(2),
        Source::Output(3),
        Source::Trigger(Trigger::Sct(0)),
        Source::Trigger(Trigger::Sct(1)),
        HASH_CRYPT,
    ],
];

/// The trigger inputs of the DMA `dma`.
pub(crate) fn sources(dma: usize) -> &'static [Source] {
    SOURCES[dma]
}

/// Whether a channel of a DMA has `trigger` as its input.
pub(crate) fn is_selected(trigger: Trigger, cx: &BusCx) -> bool {
    let shared = cx.shared::<Shared>();
    SOURCES.iter().zip(&shared.dma_inputs).any(|(sources, inputs)| {
        let input = sources.iter().position(|&source| source == Source::Trigger(trigger));
        input.is_some_and(|input| inputs.triggers.contains(&(input as u32)))
    })
}
