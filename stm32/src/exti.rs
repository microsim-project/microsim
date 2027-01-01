//! EXTI, the extended interrupt and event controller, as on the STM32C0 and G0.
//!
//! The STM32F3's, with a pending bit per line and its ports in SYSCFG, is
//! [`f3`], and the STM32F4's [`f4`]. The STM32U5's works as this one, but for
//! what [`u5`] says.
//!
//! Its configurable lines turn edges into interrupts, those of GPIO pins on
//! lines 0 to 15. The sections cited are those of RM0490 rev 6, for the C0. The
//! G0's are in RM0444 rev 6 section 13, which says the same but for the lines.
//! The description gives the chip's lines, as the bits that the registers
//! have, and the interrupts they share.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function wakes when the pin of a line that
//! can raise an interrupt or send an event changes.
//!
//! Each line selects a pin from a port in EXTI_EXTICRx (section 14.5.11), and
//! sees that pin's input, which analog mode switches off (section 8.3.12).
//! A floating or unknown input reads as low, and is a finding. An edge that
//! EXTI_RTSR1 or EXTI_FTSR1 selects sets the line's rising or falling
//! pending bit, but only while EXTI_IMR1 unmasks the line (section 14.3.1:
//! "The pending register is only set for an unmasked interrupt"). While
//! EXTI_EMR1 unmasks the line, the edge sends the core an event too, which
//! ends WFE and leaves nothing to clear (table 61). Setting a bit of
//! EXTI_SWIER1 is a rising edge on its line, whatever RTSR1 says (section
//! 14.4). Writing 1 to a pending bit clears it.
//!
//! An edge sets the pending bit, and sends the event, at the first HCLK edge
//! after it, and a pending bit requests the interrupt from the edge after that.
//! Lines 0 and 1 share the interrupt EXTI0_1, lines 2 and 3 EXTI2_3, and lines
//! 4 to 15 EXTI4_15 (table 56). On the G0, line 16, the PVD's, has the
//! interrupt PVD, and lines 17 and 18, the comparators', COMP (RM0444 rev 6
//! tables 61 and 65).
// TODO: measure on hardware: how many HCLK cycles the edge detection and
// synchronisation take; whether an edge reaches EXTI when its pin leaves
// analog mode, or when EXTI_EXTICRx moves a line to a pin at another level
// (the model: no); whether a pending bit still requests the interrupt after
// its line is masked again (the model: it does, as the mask comes before the
// pending register in figure 26); and whether a direct line sends an event as
// EXTI_EMR1 unmasks it while its request is there already (the model: no).
//!
//! Not modelled, and a fault when selected: the edges of lines 16 to 18, whose
//! sources have no model, though EXTI_SWIER1 can trigger the lines, the events
//! of the direct lines but those below, and lines on a port the chip does not
//! have, on a reserved port value, or on a pin that the option bytes make
//! something else or that a crystal oscillator has. A SYSCFG remap that moves
//! the GPIO of an unmasked line with an edge selected to another pin is a fault
//! too (see [`crate::syscfg`]): neither document says whether the move is an
//! edge.
//!
//! A line that EXTI_IMR1 unmasks wakes the chip from Stop mode with its
//! interrupt, and one that EXTI_EMR1 unmasks with its event, if WFE entered it
//! (see `crate::pwr`). The direct lines have no edge to select and no pending
//! bit, and send their event as their source's interrupt request rises (section
//! 14.4). Line 19 is the RTC's, and on the G0 line 21 is TAMP's and lines 29
//! and 30 the LPTIMs' (RM0444 rev 6 table 65). The RTC and TAMP check their
//! masks as the chip stops. The interrupt masks of the other direct lines are
//! kept, but their sources do not wake the chip in the model. Stop mode with a
//! pending bit set whose interrupt does not wake the core is a fault: the chip
//! aborts the entry then, whatever the NVIC has enabled (RM0490 rev 6 table 28,
//! note 2).

use std::collections::BTreeMap;
use std::iter;
use std::ops::{Bound, RangeBounds};

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Change, Changes, Drive, DriverId, Electrical, Level, NetId, Nets};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Pin, PortInputs, Shared,
    signal_interrupt, syscfg,
};

pub mod f3;
#[cfg(feature = "stm32f4")]
pub mod f4;
#[cfg(feature = "stm32u5")]
pub mod u5;

use f3::WithoutModel;

pub mod reg {
    pub const RTSR1: u32 = 0x00;
    pub const FTSR1: u32 = 0x04;
    pub const SWIER1: u32 = 0x08;
    pub const RPR1: u32 = 0x0C;
    pub const FPR1: u32 = 0x10;
    pub const SECCFGR1: u32 = 0x14;
    pub const PRIVCFGR1: u32 = 0x18;
    pub const EXTICR1: u32 = 0x60;
    pub const EXTICR4: u32 = 0x6C;
    pub const LOCKR: u32 = 0x70;
    pub const IMR1: u32 = 0x80;
    pub const EMR1: u32 = 0x84;
    pub const IMR2: u32 = 0x90;
    pub const EMR2: u32 = 0x94;
}

/// The lines whose source is a GPIO pin, one bit each.
const GPIO_LINES: u32 = 0xFFFF;

/// The line of the PVD's output. RM0444 rev 6 table 65.
const PVD_LINE: u32 = 1 << 16;

/// The lines of the outputs of COMP1 and COMP2. RM0444 rev 6 table 65.
const COMP_LINES: u32 = 0b11 << 17;

/// The direct lines whose sources send events: the RTC's, TAMP's, and those of
/// LPTIM1 and LPTIM2. RM0490 rev 6 table 60 and RM0444 rev 6 table 65.
const EVENT_LINES: u32 = 1 << 19 | 1 << 21 | 0b11 << 29;

/// EXTI_IMR1's reset value, with the direct lines unmasked.
const IMR_RESET: u32 = 0xFFF8_0000;

/// EXTI_IMR2's reset value, with the direct lines unmasked.
///
/// A revision B STM32G071 reads 0x3. RM0444 rev 6 section 13.5.14 gives
/// 0x1B, which sets the reserved bits 3 and 4 too, and ST's SVD gives
/// 0xFFFF_FFFF. The hardware decides.
const IMR2_RESET: u32 = 0x3;

/// What the EXTI of a series has of its own.
struct Traits {
    /// The configurable lines of each interrupt, by the name the descriptions
    /// give it. One that the model never requests has none.
    groups: &'static [(&'static str, u32)],
    without_model: &'static [WithoutModel],
    /// EXTI_IMR1's reset value.
    imr_reset: u32,
    /// The direct lines whose sources send events.
    event_lines: u32,
    /// The lines whose source is a signal inside the chip, by their numbers and
    /// the signals' names.
    signals: &'static [(usize, &'static str)],
    /// The port that a value of EXTI_EXTICRx selects, if it is not reserved.
    port: fn(u32) -> Option<char>,
}

impl Traits {
    /// The configurable lines of the interrupt `name`.
    fn lines_of(&self, name: &str) -> u32 {
        let group = self.groups.iter().find(|(group, _)| *group == name);
        group.unwrap_or_else(|| panic!("no EXTI lines for the interrupt {name}")).1
    }
}

/// The STM32C0's and G0's.
const TRAITS: Traits = Traits {
    // RM0490 rev 6 table 56 and RM0444 rev 6 table 61.
    groups: &[
        ("PVD", PVD_LINE),
        ("EXTI0_1", 0b11),
        ("EXTI2_3", 0b1100),
        ("EXTI4_15", 0xFFF0),
        ("COMP", COMP_LINES),
    ],
    without_model: &[
        WithoutModel {
            lines: PVD_LINE as u64,
            edge: "an edge of the PVD's output, on EXTI line 16",
            trigger: None,
        },
        WithoutModel {
            lines: COMP_LINES as u64,
            edge: "an edge of a comparator's output, on EXTI line 17 or 18",
            trigger: None,
        },
    ],
    imr_reset: IMR_RESET,
    event_lines: EVENT_LINES,
    signals: &[],
    port,
};

/// Section 14.5.11: 0x00 to 0x03 select ports A to D, 0x05 port F, and the rest
/// are reserved. RM0444 rev 6 section 13.5.11 has port E at 0x04, which only
/// the G0B1 and G0C1 have (its table 1).
fn port(value: u32) -> Option<char> {
    match value {
        0..=3 => Some(char::from(b'A' + value as u8)),
        5 => Some('F'),
        _ => None,
    }
}

/// Why a direct line's event cannot be unmasked.
const NO_EVENTS: &str = "the events of a direct EXTI line whose source sends none in the model";

/// Who reports an unclear input.
const BY: &str = "an EXTI line";

/// The registers of EXTI, with the reset values of section 14.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RTSR1", offset: reg::RTSR1, reset: Some(0) },
    ModelledRegister { name: "FTSR1", offset: reg::FTSR1, reset: Some(0) },
    ModelledRegister { name: "SWIER1", offset: reg::SWIER1, reset: Some(0) },
    ModelledRegister { name: "RPR1", offset: reg::RPR1, reset: Some(0) },
    ModelledRegister { name: "FPR1", offset: reg::FPR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR1", offset: reg::EXTICR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR2", offset: reg::EXTICR1 + 4, reset: Some(0) },
    ModelledRegister { name: "EXTICR3", offset: reg::EXTICR1 + 8, reset: Some(0) },
    ModelledRegister { name: "EXTICR4", offset: reg::EXTICR4, reset: Some(0) },
    ModelledRegister { name: "IMR1", offset: reg::IMR1, reset: Some(IMR_RESET) },
    ModelledRegister { name: "EMR1", offset: reg::EMR1, reset: Some(0) },
];

/// The registers of the G0's EXTI, with the reset values of RM0444 rev 6
/// section 13.5.
pub const G0_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RTSR1", offset: reg::RTSR1, reset: Some(0) },
    ModelledRegister { name: "FTSR1", offset: reg::FTSR1, reset: Some(0) },
    ModelledRegister { name: "SWIER1", offset: reg::SWIER1, reset: Some(0) },
    ModelledRegister { name: "RPR1", offset: reg::RPR1, reset: Some(0) },
    ModelledRegister { name: "FPR1", offset: reg::FPR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR1", offset: reg::EXTICR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR2", offset: reg::EXTICR1 + 4, reset: Some(0) },
    ModelledRegister { name: "EXTICR3", offset: reg::EXTICR1 + 8, reset: Some(0) },
    ModelledRegister { name: "EXTICR4", offset: reg::EXTICR4, reset: Some(0) },
    ModelledRegister { name: "IMR1", offset: reg::IMR1, reset: Some(IMR_RESET) },
    ModelledRegister { name: "EMR1", offset: reg::EMR1, reset: Some(0) },
    ModelledRegister { name: "IMR2", offset: reg::IMR2, reset: Some(IMR2_RESET) },
    ModelledRegister { name: "EMR2", offset: reg::EMR2, reset: Some(0) },
];

/// Add EXTI.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&TRAITS, description, chip, cx);
}

/// Add the EXTI of a series with `traits`.
fn add_with(
    traits: &'static Traits,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let remaps = syscfg::remaps(chip).iter().map(|remap| cx.signal(&remap.signal())).collect();
    let signals = traits.signals.iter().map(|&(line, name)| (line, cx.signal_of_chip(name)));
    let signals: Vec<_> = signals.collect();
    let absent = signals.iter().filter(|(_, net)| net.is_none());
    let absent = absent.fold(0, |lines, (line, _)| lines | 1 << line);
    let mut regs = Regs::new(traits, description, absent, remaps);
    regs.signals = signals.into_iter().filter_map(|(line, net)| Some((line, net?))).collect();
    for (&irq, name) in description.interrupts.iter().zip(&description.interrupt_names) {
        let lines = traits.lines_of(name) & !absent;
        if irq >= 64 && lines != 0 {
            let name = format!("{}_{name}", description.name);
            let net = cx.signal(&name);
            signal_interrupt::add(&name, net, irq, cx);
            let driver = cx.sim.driver_add(net, Electrical::PLACEHOLDER);
            regs.far.push((lines, driver, None));
        }
    }
    cx.shared.exti_lines = traits.imr_reset;
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// A direct line, as the peripheral that it is on drives it.
#[derive(Clone, Copy)]
pub struct DirectLine {
    /// Its bit in the masks.
    bit: u32,
    high: bool,
}

impl DirectLine {
    pub const fn new(line: u32) -> Self {
        DirectLine { bit: 1 << line, high: false }
    }

    /// Follow the peripheral's interrupt request, and send the core an event as
    /// it rises, if the event mask lets it through.
    pub fn follow(&mut self, requested: bool, cx: &mut BusCx) {
        let rises = requested && !self.high;
        self.high = requested;
        if rises && cx.shared::<Shared>().exti_events & self.bit != 0 {
            cx.event_send();
        }
    }

    /// Whether the line can wake the chip from Stop mode.
    pub fn wakes(self, cx: &BusCx) -> bool {
        let shared = cx.shared::<Shared>();
        (shared.exti_lines | shared.exti_events) & self.bit != 0
    }
}

/// Catch up, and again when a watched pin changes, when a pending bit's
/// request becomes visible, after a write, and when SYSCFG remaps a pin.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (watched, wake) = cx.access(|regs, bus| {
            regs.catch_up(bus);
            regs.far_signal(bus);
            let mut watched = regs.watched(bus.shared::<Shared>());
            watched.extend(&regs.remaps);
            (watched, regs.next_wake(bus.cycle))
        });
        let changes = watched.into_iter().map(|net| cx.changed(net));
        first(iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle))).chain(changes))
            .await;
    }
}

/// The bits of the register `name`, which the description has to give.
fn bits(description: &PeripheralDescription, name: &str) -> u32 {
    let register = description.register(name).unwrap_or_else(|| panic!("EXTI has no {name}"));
    register.bits.unwrap_or_else(|| panic!("the description does not give the bits of EXTI_{name}"))
}

/// The bits that are set in `lines`, by their numbers, from the lowest.
fn each(mut lines: u32) -> impl Iterator<Item = usize> {
    iter::from_fn(move || {
        let line = (lines != 0).then(|| lines.trailing_zeros() as usize);
        lines &= lines.wrapping_sub(1);
        line
    })
}

/// What an EXTI line is on.
#[derive(Clone, Copy, Debug)]
pub enum Source {
    /// A pin, read by its thresholds.
    Pin(Pin),
    /// A signal inside the chip.
    Signal(NetId),
}

impl Source {
    pub fn net(self) -> NetId {
        match self {
            Source::Pin(pin) => pin.net,
            Source::Signal(net) => net,
        }
    }

    /// The level that the line sees at `time`.
    pub fn level_at(self, nets: &Nets, time: Time) -> Level {
        match self {
            Source::Pin(pin) => nets.reading_at(pin.input, time),
            Source::Signal(net) => nets.level_at(net, time),
        }
    }

    /// The changes that the line sees at times in `range`.
    fn changes_in(self, nets: &Nets, range: impl RangeBounds<Time>) -> Changes<'_> {
        match self {
            Source::Pin(pin) => nets.reading_changes_in(pin.input, range),
            Source::Signal(net) => nets.changes_in(net, range),
        }
    }
}

/// What an EXTI line saw of its source when the line was last looked at.
///
/// A net can change again at the very instant of an access, after it, so the
/// time alone does not tell what is new.
#[derive(Clone, Copy, Debug)]
pub struct Seen {
    net: NetId,
    level: Level,
}

impl Seen {
    /// The changes of `source` up to `until` since `last`, which was at
    /// `since`, and what the line has seen with them.
    ///
    /// Without a `last`, or with one on another net, the line starts at the
    /// level that `source` has at `since`.
    pub fn changes(
        last: Option<Seen>,
        nets: &Nets,
        source: Source,
        since: Time,
        until: Time,
    ) -> (Vec<Change>, Seen) {
        let net = source.net();
        let then = source.level_at(nets, since);
        let mut from = last.filter(|seen| seen.net == net).map_or(then, |seen| seen.level);
        let later = source.changes_in(nets, (Bound::Excluded(since), Bound::Included(until)));
        let levels = iter::once((since, then)).chain(later.map(|change| (change.time, change.to)));
        let mut changes = vec![];
        for (time, to) in levels {
            if to != from {
                changes.push(Change { time, from, to });
                from = to;
            }
        }
        (changes, Seen { net, level: from })
    }
}

/// The registers and the pending edges.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    traits: &'static Traits,
    /// The configurable lines, one bit each.
    lines: u32,
    /// The lines with a bit in EXTI_IMR1, configurable and direct.
    imr_bits: u32,
    /// The lines with a bit in EXTI_EMR1.
    emr_bits: u32,
    /// The bits of EXTI_IMR2 and EXTI_EMR2, on a chip that has them.
    imr2_bits: Option<u32>,
    /// Whether EXTI has the registers of TrustZone and of the privilege levels.
    protects: bool,
    /// Each interrupt's number and its lines.
    groups: Vec<(u32, u32)>,
    /// The lines of each interrupt from IRQ64 on, where EXTI requests it, and
    /// whether it does, from when EXTI is first polled: see
    /// [`signal_interrupt`].
    far: Vec<(u32, DriverId, Option<bool>)>,
    /// The lines whose source is a signal, and the signals.
    signals: Vec<(usize, NetId)>,
    rtsr: u32,
    ftsr: u32,
    rpr: u32,
    fpr: u32,
    exticr: [u32; 4],
    imr: u32,
    imr2: u32,
    emr: u32,
    /// The pins' changes up to this time have been looked at.
    seen: Time,
    /// Edges found but not yet synchronised: the cycle at which each sets its
    /// pending bit, its line and whether it rose.
    arriving: Vec<(u64, usize, bool)>,
    /// The cycle at which each line last became pending.
    raised_at: [u64; 32],
    /// The nets of SYSCFG's remaps.
    remaps: Vec<NetId>,
    /// For each active line (see [`Regs::active`]), its port value and the
    /// net it was last caught up on.
    watching: [Option<(u32, NetId)>; 16],
    /// What each sensitive line has seen at `seen`.
    last: [Option<Seen>; 32],
}

impl Regs {
    /// The registers of a chip that lacks the sources of the lines `absent`.
    fn new(
        traits: &'static Traits,
        description: &PeripheralDescription,
        absent: u32,
        remaps: Vec<NetId>,
    ) -> Self {
        let lines = bits(description, "RTSR1");
        for name in ["FTSR1", "SWIER1", "RPR1", "FPR1"] {
            assert_eq!(bits(description, name), lines, "EXTI_{name}'s lines are not RTSR1's");
        }
        let groups: Vec<_> = description
            .interrupts
            .iter()
            .zip(&description.interrupt_names)
            .map(|(&irq, name)| (irq, traits.lines_of(name) & !absent))
            .collect();
        let grouped = groups.iter().fold(0, |lines, (_, group)| lines | group);
        let foreign = traits.without_model.iter().filter(|source| source.trigger.is_some());
        let foreign = foreign.fold(0, |lines, source| lines | source.lines as u32);
        assert_eq!(
            grouped | foreign,
            lines,
            "EXTI's configurable lines are not those of its interrupts"
        );
        Regs {
            base: description.base,
            names: Names::new(description),
            traits,
            lines,
            imr_bits: bits(description, "IMR1"),
            emr_bits: bits(description, "EMR1"),
            imr2_bits: description.register("IMR2").map(|_| bits(description, "IMR2")),
            protects: description.register("SECCFGR1").is_some(),
            groups,
            far: Vec::new(),
            signals: Vec::new(),
            rtsr: 0,
            ftsr: 0,
            rpr: 0,
            fpr: 0,
            exticr: [0; 4],
            imr: traits.imr_reset,
            imr2: IMR2_RESET,
            emr: 0,
            seen: Time::ZERO,
            arriving: Vec::new(),
            raised_at: [0; 32],
            remaps,
            watching: [None; 16],
            last: [None; 32],
        }
    }

    /// The lines whose source can set a pending bit or send an event: an edge
    /// selected, and the interrupt or the event unmasked.
    fn sensitive(&self) -> u32 {
        (self.rtsr | self.ftsr) & (self.imr | self.emr)
    }

    /// The sensitive lines on a pin.
    fn active(&self) -> u32 {
        self.sensitive() & GPIO_LINES
    }

    /// The sensitive lines on a signal, and the signals.
    fn active_signals(&self) -> impl Iterator<Item = (usize, NetId)> + '_ {
        let lines = self.sensitive();
        self.signals.iter().copied().filter(move |(line, _)| lines >> line & 1 != 0)
    }

    /// The port value that EXTI_EXTICRx gives `line`.
    fn port_value(&self, line: usize) -> u32 {
        self.exticr[line / 4] >> (8 * (line % 4)) & 0xFF
    }

    /// The port of each line, if the chip has it.
    fn ports(&self) -> [Option<char>; 16] {
        std::array::from_fn(|line| (self.traits.port)(self.port_value(line)))
    }

    /// The port of `line`, and its inputs, if the chip has it.
    fn source<'a>(&self, line: usize, shared: &'a Shared) -> Option<&'a PortInputs> {
        shared.inputs.get(&(self.traits.port)(self.port_value(line))?)
    }

    /// The nets of the active lines' pins and signals.
    fn watched(&self, shared: &Shared) -> Vec<NetId> {
        each(self.active())
            .filter_map(|line| self.source(line, shared).map(|inputs| inputs.pins[line].net))
            .chain(self.active_signals().map(|(_, net)| net))
            .collect()
    }

    /// Look at the active lines' pins and signals up to `cx.cycle`, and set the
    /// pending bits that are due.
    fn catch_up(&mut self, cx: &mut BusCx) {
        let mut findings = Vec::new();
        let until = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared::<Shared>();
        let mut remapped = false;
        let watching = std::mem::take(&mut self.watching);
        let last = std::mem::take(&mut self.last);
        for line in each(self.active()) {
            let Some(inputs) = self.source(line, shared) else { continue };
            let pin = inputs.pins[line];
            let net = pin.net;
            let port = self.port_value(line);
            remapped |= watching[line].is_some_and(|was| was.0 == port && was.1 != net);
            self.watching[line] = Some((port, net));
            if inputs.reads_nothing(line) {
                continue;
            }
            let (changes, seen) =
                Seen::changes(last[line], cx.nets, Source::Pin(pin), self.seen, until);
            self.last[line] = Some(seen);
            for change in changes {
                findings.extend(Finding::unclear_input(change.to, net, change.time, BY));
                self.edge_detect(line, change, cx);
            }
        }
        for index in 0..self.signals.len() {
            let (line, net) = self.signals[index];
            if self.sensitive() >> line & 1 != 0 {
                let source = Source::Signal(net);
                let (changes, seen) = Seen::changes(last[line], cx.nets, source, self.seen, until);
                self.last[line] = Some(seen);
                changes.into_iter().for_each(|change| self.edge_detect(line, change, cx));
            }
        }
        self.seen = until;
        for finding in findings {
            cx.report(finding);
        }
        if remapped {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a SYSCFG remap of a pin under an unmasked EXTI line with an edge selected",
            });
        }
        // The edges synchronised by now take effect.
        let (due, later) = self.arriving.drain(..).partition(|&(at, ..)| at <= cx.cycle);
        self.arriving = later;
        for (at, line, rising) in due {
            self.trigger(line, rising, at, cx);
        }
    }

    /// Take `change` of the source of `line`, if it is an edge that is
    /// selected.
    fn edge_detect(&mut self, line: usize, change: Change, cx: &BusCx) {
        let [was_high, high] = [change.from, change.to].map(|level| level == Level::High);
        let selected = if high { self.rtsr } else { self.ftsr };
        if high != was_high && selected >> line & 1 != 0 {
            let at = cx.clock.edge_at_or_after(change.time + Time::from_ps(1));
            self.arriving.push((at, line, high));
        }
    }

    /// Set the pending bit of `line` at `cycle`, and send the core an event, as
    /// far as the masks allow.
    fn trigger(&mut self, line: usize, rising: bool, cycle: u64, cx: &mut BusCx) {
        if self.emr >> line & 1 != 0 {
            cx.event_send();
        }
        if self.imr >> line & 1 == 0 {
            return;
        }
        if (self.rpr | self.fpr) >> line & 1 == 0 {
            self.raised_at[line] = cycle;
        }
        if rising {
            self.rpr |= 1 << line;
        } else {
            self.fpr |= 1 << line;
        }
    }

    /// The next cycle after `cycle` at which an edge sets its pending bit, or
    /// at which [`Regs::interrupts`] can change without an access.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let visible = each(self.rpr | self.fpr)
            .filter(|&line| self.raised_at[line] >= cycle)
            .map(|line| self.raised_at[line] + 1);
        self.arriving.iter().map(|&(at, ..)| at).chain(visible).min()
    }

    /// Check that the active lines are on pins that exist, and report the
    /// newly active lines whose pin is unclear now.
    fn lines_check(&self, was_active: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let mut findings = Vec::new();
        for line in each(self.active()) {
            let Some(inputs) = self.source(line, shared) else {
                return Err(PeripheralFault::Unmodelled {
                    what: "an EXTI line on a port the chip does not have",
                });
            };
            if let Some(taken) = inputs.reserved[line] {
                return Err(PeripheralFault::Unmodelled { what: taken.exti() });
            }
            if was_active >> line & 1 == 0 && !inputs.reads_nothing(line) {
                let Pin { net, input } = inputs.pins[line];
                let time = cx.clock.time_of_edge(cx.cycle);
                findings.extend(Finding::unclear_input(cx.nets.reading(input), net, time, BY));
            }
        }
        for finding in findings {
            cx.report(finding);
        }
        Ok(())
    }

    /// Refuse to select an edge of the lines whose sources have no model, among
    /// the `lines` to select.
    fn sources_check(&self, lines: u32) -> Result<(), PeripheralFault> {
        let mut sources = self.traits.without_model.iter();
        match sources.find(|source| lines & source.lines as u32 != 0) {
            Some(source) => Err(PeripheralFault::Unmodelled { what: source.edge }),
            None => Ok(()),
        }
    }

    // ---- registers ----

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::RTSR1 => self.rtsr,
            reg::FTSR1 => self.ftsr,
            // Section 14.5.3: "Reading of any bit always returns 0."
            reg::SWIER1 => 0,
            reg::RPR1 => self.rpr,
            reg::FPR1 => self.fpr,
            reg::EXTICR1..=reg::EXTICR4 if offset.is_multiple_of(4) => {
                self.exticr[((offset - reg::EXTICR1) / 4) as usize]
            }
            reg::IMR1 => self.imr,
            reg::EMR1 => self.emr,
            reg::SECCFGR1 | reg::PRIVCFGR1 | reg::LOCKR if self.protects => 0,
            reg::IMR2 if self.imr2_bits.is_some() => self.imr2,
            reg::EMR2 if self.imr2_bits.is_some() => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Write the bits under `mask` of the register at `offset`.
    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        mask: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value & mask;
        let reserved = |bits: u32, what: &'static str| {
            if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
        };
        let merge = |old: u32| old & !mask | value;
        let was_active = self.active();
        let old = (self.rtsr, self.ftsr, self.exticr, self.imr, self.emr);
        match offset {
            reg::RTSR1 => {
                reserved(self.lines, "a reserved bit of EXTI_RTSR1")?;
                self.sources_check(value)?;
                self.rtsr = merge(self.rtsr);
            }
            reg::FTSR1 => {
                reserved(self.lines, "a reserved bit of EXTI_FTSR1")?;
                self.sources_check(value)?;
                self.ftsr = merge(self.ftsr);
            }
            reg::SWIER1 => {
                reserved(self.lines, "a reserved bit of EXTI_SWIER1")?;
                let mut sources = self.traits.without_model.iter();
                let foreign = sources.find(|source| value & source.lines as u32 != 0);
                if let Some(what) = foreign.and_then(|source| source.trigger) {
                    return Err(PeripheralFault::Unmodelled { what });
                }
                // Section 14.4: a rising edge, "irrespective of the EXTI_RTSR1
                // register setting".
                for line in each(value) {
                    self.trigger(line, true, cx.cycle, cx);
                }
            }
            reg::RPR1 => {
                reserved(self.lines, "a reserved bit of EXTI_RPR1")?;
                self.rpr &= !value;
            }
            reg::FPR1 => {
                reserved(self.lines, "a reserved bit of EXTI_FPR1")?;
                self.fpr &= !value;
            }
            reg::EXTICR1..=reg::EXTICR4 if offset.is_multiple_of(4) => {
                let ports = (0..4).map(|byte| value >> (8 * byte) & 0xFF);
                if ports.into_iter().any(|port| (self.traits.port)(port).is_none()) {
                    return Err(PeripheralFault::Unmodelled {
                        what: "an EXTI_EXTICRx value of no port of the chip",
                    });
                }
                self.exticr_write(offset, merge, &cx.shared::<Shared>().exti_triggers)?;
            }
            reg::IMR1 => {
                // Section 14.5.12: the reserved bits "must be kept at reset
                // value", which is 1 for those from 20.
                if (value ^ self.traits.imr_reset) & mask & !self.imr_bits != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of EXTI_IMR1",
                    });
                }
                self.imr = merge(self.imr);
            }
            reg::EMR1 => {
                reserved(self.emr_bits, "a reserved bit of EXTI_EMR1")?;
                reserved(self.lines | self.traits.event_lines, NO_EVENTS)?;
                self.emr = merge(self.emr);
            }
            // Those that `crate::trustzone::aware` has.
            reg::SECCFGR1 | reg::PRIVCFGR1 | reg::LOCKR if self.protects => {}
            offset if self.imr2_bits.is_some() && matches!(offset, reg::IMR2 | reg::EMR2) => {
                self.write_masks_2(offset, value, mask)?;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        if let Err(fault) = self.lines_check(was_active, cx) {
            (self.rtsr, self.ftsr, self.exticr, self.imr, self.emr) = old;
            return Err(fault);
        }
        if self.exticr != old.2 {
            cx.shared_mut::<Shared>().exti_ports = self.ports();
        }
        // Borrowing what is shared to change it has every peripheral polled.
        if (self.imr, self.emr) != (old.3, old.4) {
            let shared = cx.shared_mut::<Shared>();
            (shared.exti_lines, shared.exti_events) = (self.imr, self.emr);
        }
        Ok(())
    }

    /// Write EXTI_EXTICRx, where `triggers` has the lines that trigger the U5's
    /// peripherals.
    fn exticr_write(
        &mut self,
        offset: u32,
        merge: impl Fn(u32) -> u32,
        triggers: &BTreeMap<u32, u16>,
    ) -> Result<(), PeripheralFault> {
        let index = ((offset - reg::EXTICR1) / 4) as usize;
        let new = merge(self.exticr[index]);
        let changes = new ^ self.exticr[index];
        let triggers = triggers.values().fold(0, |all, lines| all | lines) >> (4 * index);
        if (0..4).any(|line| triggers >> line & 1 != 0 && changes >> (8 * line) & 0xFF != 0) {
            return Err(PeripheralFault::Unmodelled {
                what: "changing EXTI_EXTICRx for a line that triggers a DMA or another peripheral",
            });
        }
        self.exticr[index] = new;
        Ok(())
    }

    /// Write EXTI_IMR2 or EXTI_EMR2, the masks of lines 32 and up, which are
    /// direct lines on the chips that are modelled.
    fn write_masks_2(&mut self, offset: u32, value: u32, mask: u32) -> Result<(), PeripheralFault> {
        let bits = self.imr2_bits.unwrap_or(0);
        let refusal = match offset {
            reg::EMR2 => {
                let reserved = (value & !bits != 0).then_some("a reserved bit of EXTI_EMR2");
                reserved.or((value != 0).then_some(NO_EVENTS))
            }
            // RM0444 rev 6 section 13.5.14: the reserved bits "must be kept
            // at reset value".
            _ => {
                ((value ^ IMR2_RESET) & mask & !bits != 0).then_some("a reserved bit of EXTI_IMR2")
            }
        };
        if let Some(what) = refusal {
            return Err(PeripheralFault::Unmodelled { what });
        }
        if offset == reg::IMR2 {
            self.imr2 = self.imr2 & !mask | value;
        }
        Ok(())
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requesting = self.requesting(cycle);
        self.groups
            .iter()
            .filter(|&&(irq, group)| irq < 64 && requesting & group != 0)
            .fold(0, |requests, (irq, _)| requests | 1 << irq)
    }

    /// Request the interrupts from IRQ64 on.
    fn far_signal(&mut self, cx: &mut BusCx) {
        let requesting = self.requesting(cx.cycle);
        for (lines, driver, driven) in &mut self.far {
            let requests = requesting & *lines != 0;
            if *driven != Some(requests) {
                *driven = Some(requests);
                cx.drive(*driver, if requests { Drive::High } else { Drive::Low });
            }
        }
    }

    /// The lines whose pending bits request their interrupts at `cycle`.
    fn requesting(&self, cycle: u64) -> u32 {
        each(self.rpr | self.fpr)
            .filter(|&line| self.raised_at[line] < cycle)
            .fold(0, |lines, line| lines | 1 << line)
    }

    /// The lines that request interrupt `line` at `cycle`, one bit each from
    /// the first of its group, as SYSCFG_ITLINE5 to 7 show them: EXTI0 and 1,
    /// EXTI2 and 3, and EXTI4 to 15 (RM0490 rev 6 sections 9.1.9 to 9.1.11).
    pub fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        let group = self.groups.iter().find(|&&(irq, _)| irq == line);
        group.map_or(0, |&(_, group)| (self.requesting(cycle) & group) >> group.trailing_zeros())
    }
}

/// The bits of a word that an access of `size` covers, before the shift to
/// its offset.
fn size_mask(size: Size) -> u32 {
    match size {
        Size::Byte => 0xFF,
        Size::Half => 0xFFFF,
        Size::Word => u32::MAX,
    }
}

impl Regs {
    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.catch_up(cx);
        let offset = addr - self.base;
        let shift = 8 * (offset & 3);
        Ok(self.register(offset & !3)? >> shift & size_mask(size))
    }

    fn write_sized(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        let offset = addr - self.base;
        let shift = 8 * (offset & 3);
        self.register_write(offset & !3, value << shift, size_mask(size) << shift, cx)?;
        // A line that this enables sees its pin from now on.
        self.catch_up(cx);
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.register_read(addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.write_sized(addr, size, value, cx)
    }
}

/// Section 14.5: "All the registers can be accessed with word (32-bit),
/// half-word (16-bit) and byte (8-bit) access."
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        Regs::interrupt_sources(self, line, cycle)
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.rpr | self.fpr != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop, Standby or Shutdown mode with a bit of EXTI_RPR1 or EXTI_FPR1 set, \
                       which aborts the entry",
            });
        }
        Ok(false)
    }
}

#[cfg(all(test, feature = "stm32g0"))]
mod g0_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod tests;
