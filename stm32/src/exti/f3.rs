//! The EXTI of the STM32F3: RM0316 rev 10 section 14.2 and 14.3.
//!
//! An async peripheral, like the C0's and G0's (see [`super`]): the registers
//! are [`Regs`], and the function wakes when the pin of a line that can set
//! its pending bit or send an event changes.
//!
//! There are 36 lines, 0 to 31 in the first set of registers and 32 to 35 in
//! the second (section 14.2.6). The external lines, 0 to 22 and 29 to 33, have
//! edges and a pending bit each, and the internal ones only a mask. GPIO
//! lines 0 to 15 take their ports from SYSCFG_EXTICRx (see
//! [`crate::syscfg::f3`]), and see their pin's input, which analog mode
//! switches off. A floating or unknown input reads as low, and is a finding.
//!
//! An edge that EXTI_RTSRx or EXTI_FTSRx selects sets the line's pending bit,
//! but only while EXTI_IMRx unmasks the line, as figure 50 has the mask before
//! the pending register, and as section 14.3.5 has it for the software
//! trigger. Writing 1 to a bit of EXTI_SWIERx that reads 0 sets the bit, and
//! the pending bit of an unmasked line, and clearing the pending bit clears
//! both (section 14.3.5). Unmasking a line later sets no pending bit. A
//! revision Y STM32F303RET6 on a NUCLEO-F303RE does all of this.
//!
//! While EXTI_EMRx unmasks a line, the edge or the software trigger sends the
//! core an event, which ends WFE and leaves no pending bit (section 14.2.5).
//!
//! An edge sets the pending bit, and sends the event, at the first clock edge
//! after it, and a pending bit requests the interrupt from the edge after that,
//! as on the C0. Lines 0 to 4 each have an interrupt, lines 5 to 9 share
//! EXTI9_5, lines 10 to 15 EXTI15_10, and line 16 is the PVD's (table 82).
// TODO: measure on hardware how many cycles the edge detection and
// synchronisation take, and whether a software trigger sends an event while the
// line's bit of EXTI_SWIERx is still 1 (the model: no, as it sets no pending bit
// then).
//!
//! Lines 17, 19 and 20 see the RTC's interrupt requests: of its alarms, of its
//! tamper and timestamp, and of its wake-up timer. EXTI has their vectors
//! (RM0316 rev 10 section 27.5 and table 82), and their edges set the pending
//! bits as a pin's do.
//!
//! Not modelled, and a fault: accesses narrower than a word (section 14.3); the
//! edges of lines 16, 18, 21, 22 and 29 to 33, whose sources have no model; a
//! software trigger of line 18, whose vector USB has, or of the comparators'
//! lines 21, 22 and 29 to 33, whose vectors are past those that the core
//! reaches; and lines on a port the chip does not have, or on a
//! pin that a crystal oscillator has. The internal lines' interrupts and events
//! "can be triggered only when the system is in STOP mode" (section 14.2.5),
//! which RCC refuses, so their masks are kept.
//!
//! The STM32F4's is the same but for its lines: see [`super::f4`]. So is that
//! of the CH32V003, whose crate has its own [`Traits`]: what a series has of
//! its own.

use std::iter;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Change, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::{BY, Seen, Source, each};
use crate::rcc::lanes;
use crate::syscfg::f3::{port, port_value};
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Pin, PortInputs, Shared,
    rtc,
};

pub mod reg {
    pub const IMR1: u32 = 0x00;
    pub const EMR1: u32 = 0x04;
    pub const RTSR1: u32 = 0x08;
    pub const FTSR1: u32 = 0x0C;
    pub const SWIER1: u32 = 0x10;
    pub const PR1: u32 = 0x14;
    pub const IMR2: u32 = 0x20;
    pub const EMR2: u32 = 0x24;
    pub const RTSR2: u32 = 0x28;
    pub const FTSR2: u32 = 0x2C;
    pub const SWIER2: u32 = 0x30;
    pub const PR2: u32 = 0x34;
}

/// The lines whose source is a GPIO pin, one bit each, but for those that a
/// series gives a signal.
const GPIO_LINES: u64 = 0xFFFF;

/// The line of the PVD's output. Section 14.2.6.
const PVD_LINE: u64 = 1 << 16;

/// The line of USB's wake-up, whose vector USB has. Section 14.2.6.
const USB_LINE: u64 = 1 << 18;

/// The lines of the RTC's alarms, its tamper and timestamp, and its wake-up
/// timer, by their signals. Section 14.2.6 and RM0316 rev 10 section 27.5.
const RTC_LINES: &[(usize, &str)] =
    &[(17, rtc::ALARM_REQUEST), (19, rtc::TAMP_STAMP_REQUEST), (20, rtc::WKUP_REQUEST)];

/// The lines of COMP1 to COMP7. Section 14.2.6.
const COMP_LINES: u64 = 0b11 << 21 | 0b1_1111 << 29;

/// EXTI_IMR1's reset value, with the internal lines unmasked. Section 14.3.1.
const IMR1_RESET: u32 = 0x1F80_0000;

/// EXTI_IMR2's reset value, with the internal lines 34 and 35 unmasked.
///
/// Section 14.3.7 gives 0xFFFF_FFFC, with the reserved bits set, but a
/// revision Y STM32F303RET6 on a NUCLEO-F303RE reads 0x0000_000C, the
/// reserved bits 0.
const IMR2_RESET: u32 = 0x0000_000C;

/// The lines of each interrupt that the description gives EXTI, by its name.
/// Table 82.
const GROUPS: &[(&str, u64)] = &[
    ("PVD", PVD_LINE),
    ("TAMP_STAMP", 1 << 19),
    ("RTC_WKUP", 1 << 20),
    ("EXTI0", 1 << 0),
    ("EXTI1", 1 << 1),
    ("EXTI2_TSC", 1 << 2),
    ("EXTI3", 1 << 3),
    ("EXTI4", 1 << 4),
    ("EXTI9_5", 0b1_1111 << 5),
    ("EXTI15_10", 0b11_1111 << 10),
    ("RTC_ALARM", 1 << 17),
    ("COMP1_2_3", 0b11 << 21 | 1 << 29),
    ("COMP4_5_6", 0b111 << 30),
    ("COMP7", 1 << 33),
];

/// The registers of EXTI, with the reset values of section 14.3.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "IMR1", offset: reg::IMR1, reset: Some(IMR1_RESET) },
    ModelledRegister { name: "EMR1", offset: reg::EMR1, reset: Some(0) },
    ModelledRegister { name: "RTSR1", offset: reg::RTSR1, reset: Some(0) },
    ModelledRegister { name: "FTSR1", offset: reg::FTSR1, reset: Some(0) },
    ModelledRegister { name: "SWIER1", offset: reg::SWIER1, reset: Some(0) },
    ModelledRegister { name: "PR1", offset: reg::PR1, reset: Some(0) },
    ModelledRegister { name: "IMR2", offset: reg::IMR2, reset: Some(IMR2_RESET) },
    ModelledRegister { name: "EMR2", offset: reg::EMR2, reset: Some(0) },
    ModelledRegister { name: "RTSR2", offset: reg::RTSR2, reset: Some(0) },
    ModelledRegister { name: "FTSR2", offset: reg::FTSR2, reset: Some(0) },
    ModelledRegister { name: "SWIER2", offset: reg::SWIER2, reset: Some(0) },
    ModelledRegister { name: "PR2", offset: reg::PR2, reset: Some(0) },
];

/// Lines whose sources have no model.
#[derive(Clone, Copy, Debug)]
pub struct WithoutModel {
    pub lines: u64,
    /// The fault of selecting an edge of one.
    pub edge: &'static str,
    /// The fault of triggering one from software, if its vector is not EXTI's
    /// or not one that the core reaches.
    pub trigger: Option<&'static str>,
}

/// What the EXTI of a series has of its own.
#[derive(Clone, Copy, Debug)]
pub struct Traits {
    /// The names of IMR, EMR, RTSR, FTSR, SWIER and PR, of the first set of
    /// registers and of the second, if there is one.
    pub names: [[Option<&'static str>; 2]; 6],
    /// The faults of setting a reserved bit in each.
    pub reserved: [&'static str; 6],
    /// IMR's reset value.
    pub imr: u64,
    /// The lines of each interrupt that a description can give EXTI, by its
    /// name.
    pub groups: &'static [(&'static str, u64)],
    pub without_model: &'static [WithoutModel],
    /// The lines whose source is a signal inside the chip, by their numbers
    /// and the signals' names.
    pub signals: &'static [(usize, &'static str)],
    /// The port that a value of SYSCFG_EXTICRx selects for a line, if it is one
    /// of the line's.
    pub port: fn(u32, usize) -> Option<char>,
    /// Whether the registers take bytes and half-words, of which a write
    /// changes only the bytes written.
    pub narrow: bool,
}

const TRAITS: Traits = Traits {
    names: [
        [Some("IMR1"), Some("IMR2")],
        [Some("EMR1"), Some("EMR2")],
        [Some("RTSR1"), Some("RTSR2")],
        [Some("FTSR1"), Some("FTSR2")],
        [Some("SWIER1"), Some("SWIER2")],
        [Some("PR1"), Some("PR2")],
    ],
    reserved: [
        // Section 14.3.7: IMR2's reserved bits "must be kept at reset value".
        // IMR1 has none.
        "a reserved bit of EXTI_IMR2",
        "a reserved bit of EXTI_EMRx",
        "a reserved bit of EXTI_RTSRx",
        "a reserved bit of EXTI_FTSRx",
        "a reserved bit of EXTI_SWIERx",
        "a reserved bit of EXTI_PRx",
    ],
    imr: IMR1_RESET as u64 | (IMR2_RESET as u64) << 32,
    groups: GROUPS,
    without_model: &[
        WithoutModel {
            lines: PVD_LINE,
            edge: "an edge of the PVD's output, on EXTI line 16",
            trigger: None,
        },
        WithoutModel {
            lines: USB_LINE,
            edge: "an edge of USB's wake-up, on EXTI line 18",
            trigger: Some("a software trigger of EXTI line 18, whose vector USB has"),
        },
        WithoutModel {
            lines: COMP_LINES,
            edge: "an edge of a comparator's output, on EXTI lines 21, 22 and 29 to 33",
            trigger: Some("a software trigger of a comparator's EXTI line, past EXTI's 64 vectors"),
        },
    ],
    signals: RTC_LINES,
    port,
    narrow: false,
};

/// Add EXTI.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add_with(&TRAITS, description, cx);
}

/// Add the EXTI of the series with `traits`.
pub fn add_with(traits: &'static Traits, description: &PeripheralDescription, cx: &mut Context) {
    let signals = traits.signals.iter().map(|&(line, name)| (line, cx.signal(name))).collect();
    let regs = Regs::new(traits, description, signals);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up, and again when a watched pin changes, when a pending bit's
/// request becomes visible, and after a write.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (watched, wake) = cx.access(|regs, bus| {
            regs.catch_up(bus);
            (regs.watched(bus.shared::<Shared>()), regs.next_wake(bus.cycle))
        });
        let changes = watched.into_iter().map(|net| cx.changed(net));
        first(iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle))).chain(changes))
            .await;
    }
}

/// The bits of the registers `names`, of the first set and the second, which
/// the description has to give, as lines.
fn lines(description: &PeripheralDescription, names: [Option<&str>; 2]) -> u64 {
    let [first, second] =
        names.map(|name| name.map_or(0, |name| u64::from(super::bits(description, name))));
    first | second << 32
}

/// EXTI refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The registers and the pending edges.
#[derive(Clone)]
pub struct Regs {
    traits: &'static Traits,
    base: u32,
    names: Names,
    /// The external lines, one bit each, lines 32 and up in the high word.
    lines: u64,
    /// The lines with a mask, external and internal.
    masked_lines: u64,
    /// The lines with a bit in EXTI_EMRx.
    event_lines: u64,
    /// Each interrupt's number and its lines.
    groups: Vec<(u32, u64)>,
    imr: u64,
    emr: u64,
    rtsr: u64,
    ftsr: u64,
    swier: u64,
    pr: u64,
    /// The pins' changes up to this time have been looked at.
    seen: Time,
    /// Edges found but not yet synchronised: the cycle at which each sets its
    /// pending bit, and its line.
    arriving: Vec<(u64, usize)>,
    /// The cycle at which each line last became pending.
    raised_at: [u64; 36],
    /// What each GPIO line has seen at `seen`.
    last: [Option<Seen>; 16],
    /// The lines whose source is a signal, by their numbers, with the signal's
    /// net and what the line has seen of it at `seen`.
    signals: Vec<(usize, NetId, Option<Seen>)>,
}

impl Regs {
    fn new(
        traits: &'static Traits,
        description: &PeripheralDescription,
        signals: Vec<(usize, NetId)>,
    ) -> Self {
        let [imr, emr, rtsr, alike @ ..] = traits.names;
        let lines = lines(description, rtsr);
        for names in alike {
            let other = self::lines(description, names);
            assert_eq!(other, lines, "the lines of EXTI's {names:?} are not those of {rtsr:?}");
        }
        // The vectors past the 64 lines that EXTI requests are of lines that
        // never set their pending bits, and their groups are left out.
        let unraised = traits.without_model.iter().filter(|source| source.trigger.is_some());
        let unraised = unraised.fold(0, |lines, source| lines | source.lines);
        let groups: Vec<_> = description
            .interrupts
            .iter()
            .zip(&description.interrupt_names)
            .map(|(&irq, name)| {
                let group = traits.groups.iter().find(|(group, _)| group == name);
                (irq, group.unwrap_or_else(|| panic!("no EXTI lines for the interrupt {name}")).1)
            })
            .filter(|&(irq, group)| {
                assert!(
                    irq < 64 || group & !unraised == 0,
                    "an EXTI line's vector past its 64 lines"
                );
                irq < 64
            })
            .collect();
        Regs {
            traits,
            base: description.base,
            names: Names::new(description),
            lines,
            masked_lines: self::lines(description, imr),
            event_lines: self::lines(description, emr),
            groups,
            imr: traits.imr,
            emr: 0,
            rtsr: 0,
            ftsr: 0,
            swier: 0,
            pr: 0,
            seen: Time::ZERO,
            arriving: Vec::new(),
            raised_at: [0; 36],
            last: [None; 16],
            signals: signals.into_iter().map(|(line, net)| (line, net, None)).collect(),
        }
    }

    /// The GPIO lines that can set their pending bits or send an event: an edge
    /// selected, and the interrupt or the event unmasked.
    fn active(&self) -> u64 {
        let signals = self.signals.iter().fold(0, |lines, &(line, ..)| lines | 1 << line);
        (self.rtsr | self.ftsr) & (self.imr | self.emr) & GPIO_LINES & !signals
    }

    /// The lines whose source is a signal that can set their pending bits or
    /// send an event, with their nets.
    fn active_signals(&self) -> impl Iterator<Item = (usize, NetId)> + '_ {
        let active = (self.rtsr | self.ftsr) & (self.imr | self.emr);
        let signals = self.signals.iter().filter(move |&&(line, ..)| active >> line & 1 != 0);
        signals.map(|&(line, net, _)| (line, net))
    }

    /// The port of GPIO line `line`, and its inputs, if the chip has it.
    fn source<'a>(&self, line: usize, shared: &'a Shared) -> Option<&'a PortInputs> {
        let letter = (self.traits.port)(port_value(&shared.exticr, line), line)?;
        shared.inputs.get(&letter)
    }

    /// The nets of the active lines' pins and signals.
    fn watched(&self, shared: &Shared) -> Vec<NetId> {
        each(self.active() as u32)
            .filter_map(|line| self.source(line, shared).map(|inputs| inputs.pins[line].net))
            .chain(self.active_signals().map(|(_, net)| net))
            .collect()
    }

    /// Look at the active lines' pins up to `cx.cycle`, and set the pending
    /// bits that are due.
    fn catch_up(&mut self, cx: &mut BusCx) {
        let mut findings = Vec::new();
        let until = cx.clock.time_of_edge(cx.cycle);
        let shared = cx.shared::<Shared>();
        let last = std::mem::take(&mut self.last);
        for line in each(self.active() as u32) {
            let Some(inputs) = self.source(line, shared) else { continue };
            if inputs.analog >> line & 1 != 0 {
                continue;
            }
            let pin = inputs.pins[line];
            let (changes, seen) =
                Seen::changes(last[line], cx.nets, Source::Pin(pin), self.seen, until);
            self.last[line] = Some(seen);
            for Change { time, from, to } in changes {
                findings.extend(Finding::unclear_input(to, pin.net, time, BY));
                let [was_high, high] = [from, to].map(|level| level == Level::High);
                let selected = if high { self.rtsr } else { self.ftsr };
                if high != was_high && selected >> line & 1 != 0 {
                    let at = cx.clock.edge_at_or_after(time + Time::from_ps(1));
                    self.arriving.push((at, line));
                }
            }
        }
        let active = (self.rtsr | self.ftsr) & (self.imr | self.emr);
        for (line, net, last) in &mut self.signals {
            if active >> *line & 1 == 0 {
                *last = None;
                continue;
            }
            let (changes, seen) =
                Seen::changes(*last, cx.nets, Source::Signal(*net), self.seen, until);
            *last = Some(seen);
            for Change { time, from, to } in changes {
                let [was_high, high] = [from, to].map(|level| level == Level::High);
                let selected = if high { self.rtsr } else { self.ftsr };
                if high != was_high && selected >> *line & 1 != 0 {
                    let at = cx.clock.edge_at_or_after(time + Time::from_ps(1));
                    self.arriving.push((at, *line));
                }
            }
        }
        self.seen = until;
        for finding in findings {
            cx.report(finding);
        }
        // The edges synchronised by now take effect.
        let (due, later) = self.arriving.drain(..).partition(|&(at, _)| at <= cx.cycle);
        self.arriving = later;
        for (at, line) in due {
            self.trigger(line, at, cx);
        }
    }

    /// Set the pending bit of `line` at `cycle`, and send the core an event, as
    /// far as the masks allow.
    fn trigger(&mut self, line: usize, cycle: u64, cx: &mut BusCx) {
        if self.emr >> line & 1 != 0 {
            cx.event_send();
        }
        if (self.imr & !self.pr) >> line & 1 != 0 {
            self.raised_at[line] = cycle;
            self.pr |= 1 << line;
        }
    }

    /// The next cycle after `cycle` at which an edge sets its pending bit, or
    /// at which [`Regs::interrupts`] can change without an access.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let visible = each64(self.pr)
            .filter(|&line| self.raised_at[line] >= cycle)
            .map(|line| self.raised_at[line] + 1);
        self.arriving.iter().map(|&(at, _)| at).chain(visible).min()
    }

    /// Check that the active lines are on pins that exist, and report the
    /// newly active lines whose pin is unclear now.
    fn lines_check(&self, was_active: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let mut findings = Vec::new();
        for line in each(self.active() as u32) {
            let Some(inputs) = self.source(line, shared) else {
                return refused("an EXTI line on a port the chip does not have");
            };
            if let Some(taken) = inputs.reserved[line] {
                return refused(taken.exti());
            }
            if was_active >> line & 1 == 0 && inputs.analog >> line & 1 == 0 {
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

    // ---- registers ----

    /// The lines of the register at `offset`, of both sets.
    fn lines_of(&self, offset: u32) -> Option<u64> {
        let [_, second] = self.traits.names[0];
        if offset >= reg::IMR2 && second.is_none() {
            return None;
        }
        Some(match offset {
            reg::IMR1 | reg::IMR2 => self.imr,
            reg::EMR1 | reg::EMR2 => self.emr,
            reg::RTSR1 | reg::RTSR2 => self.rtsr,
            reg::FTSR1 | reg::FTSR2 => self.ftsr,
            reg::SWIER1 | reg::SWIER2 => self.swier,
            reg::PR1 | reg::PR2 => self.pr,
            _ => return None,
        })
    }

    fn size_check(&self, offset: u32, size: Size) -> Result<(), PeripheralFault> {
        if size != Size::Word && !self.traits.narrow && self.lines_of(offset & !3).is_some() {
            return refused("an access to EXTI narrower than a word");
        }
        Ok(())
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        let bits = self.lines_of(offset).ok_or_else(|| self.names.no_model(offset))?;
        Ok((bits >> shift(offset)) as u32)
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.lines_of(offset).is_none() {
            return Err(self.names.no_model(offset));
        }
        let word = u64::from(value) << shift(offset);
        let register = u64::from(u32::MAX) << shift(offset);
        let traits = self.traits;
        // The reserved bits of the register that is the `index`th of its set.
        let reserved = |bits: u64, index: usize| {
            if word & !bits != 0 { refused(traits.reserved[index]) } else { Ok(()) }
        };
        let merge = |old: u64| old & !register | word;
        let was_active = self.active();
        let old = (self.imr, self.emr, self.rtsr, self.ftsr);
        match offset {
            reg::IMR1 | reg::IMR2 => {
                reserved(self.masked_lines, 0)?;
                self.imr = merge(self.imr);
            }
            reg::EMR1 | reg::EMR2 => {
                reserved(self.event_lines, 1)?;
                self.emr = merge(self.emr);
            }
            reg::RTSR1 | reg::RTSR2 => {
                reserved(self.lines, 2)?;
                traits.edges_check(word)?;
                self.rtsr = merge(self.rtsr);
            }
            reg::FTSR1 | reg::FTSR2 => {
                reserved(self.lines, 3)?;
                traits.edges_check(word)?;
                self.ftsr = merge(self.ftsr);
            }
            reg::SWIER1 | reg::SWIER2 => {
                reserved(self.lines, 4)?;
                self.software_trigger(word & !self.swier, cx)?;
            }
            _ => {
                reserved(self.lines, 5)?;
                self.pr &= !word;
                self.swier &= !word;
            }
        }
        if let Err(fault) = self.lines_check(was_active, cx) {
            (self.imr, self.emr, self.rtsr, self.ftsr) = old;
            return Err(fault);
        }
        // Borrowing what is shared to change it has every peripheral polled.
        let active = self.active() as u32;
        if active != cx.shared::<Shared>().exti_watched {
            cx.shared_mut::<Shared>().exti_watched = active;
        }
        Ok(())
    }

    /// Trigger `lines` from software, those whose bit of EXTI_SWIERx was 0.
    fn software_trigger(&mut self, lines: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mut without_model = self.traits.without_model.iter();
        let refusal =
            without_model.find_map(|source| source.trigger.filter(|_| lines & source.lines != 0));
        if let Some(what) = refusal {
            return refused(what);
        }
        // Section 14.3.5: "If the interrupt is enabled on this line in the
        // EXTI_IMR, writing a '1' to this bit when it is at '0' sets the
        // corresponding pending bit in EXTI_PR". Section 14.2.5: "an
        // interrupt/event request can also be generated by software".
        self.swier |= lines;
        for line in each64(lines) {
            self.trigger(line, cx.cycle, cx);
        }
        Ok(())
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requesting = self.requesting(cycle);
        self.groups
            .iter()
            .filter(|&&(_, group)| requesting & group != 0)
            .fold(0, |requests, (irq, _)| requests | 1 << irq)
    }

    /// The lines whose pending bits request their interrupts at `cycle`.
    fn requesting(&self, cycle: u64) -> u64 {
        each64(self.pr)
            .filter(|&line| self.raised_at[line] < cycle)
            .fold(0, |lines, line| lines | 1 << line)
    }
}

/// The line of bit 0 of the register at `offset`.
fn shift(offset: u32) -> u32 {
    if offset >= reg::IMR2 { 32 } else { 0 }
}

/// The bits that are set in `lines`, by their numbers, from the lowest.
fn each64(lines: u64) -> impl Iterator<Item = usize> {
    each(lines as u32).chain(each((lines >> 32) as u32).map(|line| line + 32))
}

impl Traits {
    /// Refuse to select an edge of the lines whose sources have no model, among
    /// the `lines` to select.
    fn edges_check(&self, lines: u64) -> Result<(), PeripheralFault> {
        match self.without_model.iter().find(|source| lines & source.lines != 0) {
            Some(source) => refused(source.edge),
            None => Ok(()),
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx);
        let offset = addr - self.base;
        self.size_check(offset, size)?;
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3)? & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        let offset = addr - self.base;
        self.size_check(offset, size)?;
        let (mask, shift) = lanes(offset, size);
        let (register, value) = (offset & !3, value << shift & mask);
        let value = match register {
            // Writing 0 to a bit of these leaves it as it is.
            reg::PR1 | reg::PR2 => value,
            _ => self.register(register)? & !mask | value,
        };
        self.register_write(register, value, cx)?;
        // A line that this enables sees its pin from now on.
        self.catch_up(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    /// Of the series with this EXTI only the CH32V003 has a model of a mode
    /// that stops the clocks. Its manual does not say what a pending line does.
    /// Table 20 has the STM32F3 ignore the entry into Stop mode then.
    // TODO: measure on hardware what the CH32V003 does.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.pr != 0 {
            return Err(PeripheralFault::Undefined {
                what: "Standby mode with a line of EXTI pending",
            });
        }
        Ok(false)
    }
}

#[cfg(all(test, feature = "stm32f3"))]
mod tests;
