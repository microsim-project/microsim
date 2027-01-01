//! Findings: things the simulation noticed that are probably mistakes,
//! though not certainly.
//!
//! A [`Fault`](crate::Fault) is something the emulator refuses to guess its
//! way past. A finding is softer: firmware or a board doing something that
//! works by luck on hardware, if at all, such as reading an input that
//! nothing drives. A finding stops the run as a fault does, unless the
//! simulation was told to allow that kind with
//! [`Sim::allow`](crate::sim::Sim::allow). Allowed findings are still
//! recorded, in [`Sim::findings`](crate::sim::Sim::findings).

use std::collections::BTreeSet;
use std::fmt;
use std::sync::{Mutex, PoisonError};

use crate::sim::Time;
use crate::sim::net::{Level, NetId};

/// The kinds of finding.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[non_exhaustive]
pub enum FindingKind {
    /// An input that matters was read while its net was floating: nothing
    /// drove it and no pull held it. On hardware it reads as noise.
    FloatingInput,
    /// An input that matters was read while its net was driven to a level
    /// nobody knows, or shorted. On hardware it reads as 0 or 1, and the
    /// simulation cannot tell which.
    UnknownInput,
    /// Firmware read a pin whose digital input is off, which reads the same
    /// whatever the pin carries. On hardware it does so too, so this is most
    /// likely a missing line of the pin's configuration.
    InputDisabled,
    /// An input changed too soon before the clock edge that samples it, or
    /// before another input that depends on it: less than the set-up time
    /// its datasheet asks for. On hardware the part may take either level.
    SetupTime,
    /// An input changed too soon after the clock edge that samples it: less
    /// than the hold time its datasheet asks for. On hardware the part may
    /// take either level.
    HoldTime,
    /// A pulse on an input was shorter than its datasheet's minimum pulse
    /// duration. On hardware the part may miss it.
    PulseDuration,
    /// A clock's edges came closer together than its datasheet's maximum
    /// clock frequency allows. On hardware the part may miss an edge.
    ClockFrequency,
    /// A push-pull output drove a net while another driver drove it too.
    /// On hardware the two fight as soon as they disagree, if they do not
    /// already: a short that only luck has kept away.
    Contention,
    /// A driver carried more current than its datasheet's absolute maximum
    /// rating, such as an output into a low resistance or against another
    /// output. On hardware it heats up and may be damaged: briefly and a
    /// little over may do no harm, a short circuit will.
    Overcurrent,
    /// A supply that a chip or part needs was off, at 0 V above its ground.
    /// On hardware one without power does nothing. A test that switches a
    /// part off allows it.
    Unpowered,
    /// A supply that a chip or part needs had no voltage that is known, such
    /// as on a net that nothing drives, or that only a driver holds high. On
    /// hardware it may run or not, and nobody can say which.
    UnknownVoltage,
    /// A supply that a chip needs was at a voltage outside the operating
    /// range that its datasheet gives. On hardware the chip may not run, or
    /// not as the datasheet says, and too high a voltage may damage it.
    SupplyRange,
    /// A chip's clock was faster than its datasheet allows at the voltage of
    /// its supply, such as 16 MHz on an ATmega328P at 3.3 V. On hardware it
    /// may run for years, or fail when it is hot.
    SpeedGrade,
    /// Firmware changed a chip's clock by more at once than its datasheet
    /// allows, such as an ATtiny85's by more than 2 % with OSCCAL. On hardware
    /// the CPU may misbehave there.
    ClockStep,
    /// A CPU ran an opcode its datasheet reserves. It does what the
    /// datasheet says, such as nothing, but firmware that runs one has
    /// almost certainly gone astray.
    ReservedOpcode,
    /// A CPU ran an illegal instruction and took the exception for it. Some
    /// firmware does so on purpose, such as Rust's `abort` on RISC-V, but most
    /// that runs one has gone astray.
    IllegalInstruction,
    /// A CPU pushed onto or popped from a stack outside its RAM, as its
    /// datasheet asks it not to. On hardware it reaches whatever is at that
    /// address instead, such as a register.
    StackOutsideRam,
    /// Firmware gave a peripheral new work before it had finished the last,
    /// where its datasheet says to wait, such as a byte to send while the
    /// last is still going out. On hardware the outcome depends on timing
    /// the datasheet does not give.
    Busy,
    /// A CPU used a byte of RAM that nothing had written since power-on.
    /// On hardware SRAM powers up holding no known value, so the firmware
    /// works only by luck.
    UnwrittenMemory,
    /// A CPU read bits of a register that hold no defined value: bits that
    /// no reset sets and that nothing has written since power-on, such as
    /// an output register's. On hardware they hold whatever the part
    /// powered up with, so the firmware works only by luck.
    UndefinedRegister,
    /// A peripheral raised a request again before the last was served, such
    /// as a timer's DMA request before the DMA acknowledged it. On hardware
    /// one of them is lost, so the firmware keeps up only by luck.
    Overrun,
    /// A transmitter on a bus sent what the bus's protocol forbids, such as
    /// a USB packet whose CRC is wrong or whose bit times are uneven beyond
    /// what the specification allows. On hardware the receiver ignores or
    /// misreads it, so a link that works does so by luck.
    Protocol,
    /// Firmware stopped the clock of a peripheral that was at work, where
    /// its datasheet says to disable the peripheral first. On hardware the
    /// peripheral freezes where it was, and what it drives holds until its
    /// clock runs again, which the firmware may not expect. Or it stopped the
    /// clock of a memory in a sleep mode, and ran code from there after it.
    ClockStopped,
    /// Firmware changed the frequency of the clock of a peripheral that was
    /// at work, such as a UART with a character on its line. On hardware the
    /// rest of the work goes at the new speed, so the character is probably
    /// garbled.
    ClockChanged,
    /// A crystal oscillator started without a capacitor to ground at an end of
    /// its crystal, where its datasheet asks for one. On hardware it may not
    /// start, or only sometimes, or run off its frequency.
    LoadCapacitor,
    /// A chip that runs from a clock on one of its pins had none there. On
    /// hardware it does nothing until the clock comes. A test of a board whose
    /// clock starts later than the chip's power allows it.
    NoClock,
    /// Firmware or the board did what the errata sheet of a part says may
    /// upset it. On hardware it may go well most of the time.
    Erratum,
    /// A peripheral did something whose time depends on a clock whose
    /// frequency the datasheet does not give then, such as a timeout counted
    /// on an oscillator that is still locking. On hardware it comes sooner or
    /// later, by an amount nobody can say.
    UnknownFrequency,
    /// An assertion that the hardware checks for the firmware does not hold,
    /// and the hardware brings the firmware to a stop.
    Assertion,
    /// A radio took a signal that it gets only by luck, such as one barely
    /// stronger than the weakest that its datasheet promises, or than another
    /// on its channel. On hardware some packets are lost.
    Reception,
    /// Firmware did what the datasheet does not define, and the model does what
    /// a chip was seen to do. Another chip of the kind may do something else.
    Undocumented,
}

impl fmt::Display for FindingKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            FindingKind::FloatingInput => "read a floating input",
            FindingKind::UnknownInput => "read an input whose level nobody knows",
            FindingKind::SetupTime => "missed its set-up time",
            FindingKind::HoldTime => "missed its hold time",
            FindingKind::PulseDuration => "was shorter than its minimum pulse duration",
            FindingKind::ClockFrequency => "was clocked faster than its maximum clock frequency",
            FindingKind::Contention => "drove a net that another driver drove too",
            FindingKind::Overcurrent => "carried more current than its absolute maximum rating",
            FindingKind::Unpowered => "was at 0 V",
            FindingKind::UnknownVoltage => "had no known voltage",
            FindingKind::SupplyRange => "was outside its operating range",
            FindingKind::SpeedGrade => "was faster than the supply allows",
            FindingKind::ReservedOpcode => "ran a reserved opcode",
            FindingKind::IllegalInstruction => "ran an illegal instruction",
            FindingKind::StackOutsideRam => "used a stack outside RAM",
            FindingKind::Busy => "was given new work before it had finished the last",
            FindingKind::InputDisabled => "read an input that is off",
            FindingKind::UnwrittenMemory => "read RAM that was never written",
            FindingKind::ClockStep => "changed its frequency by more at once than is allowed",
            FindingKind::UndefinedRegister => "read register bits that hold no defined value",
            FindingKind::Overrun => "raised a request again before the last was served",
            FindingKind::Protocol => "broke the protocol of its bus",
            FindingKind::ClockStopped => "had its clock stopped while at work",
            FindingKind::ClockChanged => "had its clock changed while at work",
            FindingKind::LoadCapacitor => "started without a load capacitor",
            FindingKind::NoClock => "had no clock",
            FindingKind::Erratum => "met the conditions of an erratum",
            FindingKind::UnknownFrequency => "timed something on a clock of unknown frequency",
            FindingKind::Assertion => "reported a failed assertion",
            FindingKind::Reception => "received a signal by luck",
            FindingKind::Undocumented => "was used in a way that the datasheet does not define",
        })
    }
}

/// A component of a board, such as IC7, a 74HCT574, that findings name.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Component {
    /// Its reference designator, such as "IC7".
    pub reference: String,
    /// Its value, such as "74HCT574", if it has one.
    pub value: Option<String>,
}

impl fmt::Display for Component {
    /// The reference, then the value in brackets: "IC7 (74HCT574)".
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.reference)?;
        if let Some(value) = &self.value {
            write!(f, " ({value})")?;
        }
        Ok(())
    }
}

/// A [`Component`] of a simulation.
///
/// See [`Sim::component_add`](crate::sim::Sim::component_add).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ComponentId(pub(crate) u32);

/// One finding: what, on which net if it concerns one, when, who noticed,
/// and in which component.
///
/// A model makes a `Finding<()>`, which names no component, and reports it.
/// Whoever it reports to names the component the model was built in, as
/// [`Finding::of`] does, so every finding a simulation records names one.
/// See [`Sim::build`](crate::sim::Sim::build).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Finding<C = ComponentId> {
    pub kind: FindingKind,
    pub net: Option<NetId>,
    pub time: Time,
    /// What noticed it, such as "a GPIO input register" or the pin "CP".
    pub by: &'static str,
    /// The component whose model noticed it.
    pub component: C,
}

impl Finding<()> {
    /// `by` read `net` at `time`, and it was floating.
    pub fn floating_input(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::FloatingInput, net: Some(net), time, by, component: () }
    }

    /// `by`, a register, was read at `time` while bits of it held no defined
    /// value.
    pub fn undefined_register(time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::UndefinedRegister, net: None, time, by, component: () }
    }

    /// `by` read `net` at `time`, and nobody knows its level.
    pub fn unknown_input(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::UnknownInput, net: Some(net), time, by, component: () }
    }

    /// `by`, a timing requirement on `net`, was not met by the change of
    /// `net` that came too soon before `time`.
    pub fn setup_time(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::SetupTime, net: Some(net), time, by, component: () }
    }

    /// `by`, a timing requirement on `net`, was not met by the change of
    /// `net` at `time`, too soon after the edge that sampled it.
    pub fn hold_time(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::HoldTime, net: Some(net), time, by, component: () }
    }

    /// `by`, a pulse on `net` that ended at `time`, was too short.
    pub fn pulse_duration(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::PulseDuration, net: Some(net), time, by, component: () }
    }

    /// `by`, a clock on `net`, had an edge at `time` that came too soon
    /// after the one before it.
    pub fn clock_frequency(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::ClockFrequency, net: Some(net), time, by, component: () }
    }

    /// `by`, a push-pull output on `net`, drove it from `time` while
    /// another driver drove it too.
    pub fn contention(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::Contention, net: Some(net), time, by, component: () }
    }

    /// `by`, a driver of `net`, carried more than its maximum current from
    /// `time`.
    pub fn overcurrent(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::Overcurrent, net: Some(net), time, by, component: () }
    }

    /// `by` was given new work at `time` before it had finished the last.
    pub fn busy(time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::Busy, net: None, time, by, component: () }
    }

    /// `by` raised the request on `net` again at `time`, before the last was
    /// served.
    pub fn overrun(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::Overrun, net: Some(net), time, by, component: () }
    }

    /// `by`, a rule of a bus's protocol, was broken by what was sent on
    /// `net`, noticed at `time`.
    pub fn protocol(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::Protocol, net: Some(net), time, by, component: () }
    }

    /// `by`, a peripheral at work, had its clock stopped at `time`.
    pub fn clock_stopped(time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::ClockStopped, net: None, time, by, component: () }
    }

    /// `by`, a peripheral at work, had the frequency of its clock changed at
    /// `time`.
    pub fn clock_changed(time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::ClockChanged, net: None, time, by, component: () }
    }

    /// `by`, a crystal oscillator, started at `time` without a capacitor from
    /// `net`, one of its pins, to ground.
    pub fn load_capacitor(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::LoadCapacitor, net: Some(net), time, by, component: () }
    }

    /// `by`, a pin on `net` that a chip takes its clock from, carried none at
    /// `time`.
    pub fn no_clock(net: NetId, time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::NoClock, net: Some(net), time, by, component: () }
    }

    /// `by`, which names the erratum, met its conditions at `time`.
    pub fn erratum(time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::Erratum, net: None, time, by, component: () }
    }

    /// `by` timed something at `time` on a clock whose frequency is not
    /// known.
    pub fn unknown_frequency(time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::UnknownFrequency, net: None, time, by, component: () }
    }

    /// `by`, which the datasheet does not define, was done at `time`.
    pub fn undocumented(time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::Undocumented, net: None, time, by, component: () }
    }

    /// `by`, which names what the signal lacks, held for what a radio received
    /// at `time`.
    pub fn reception(time: Time, by: &'static str) -> Self {
        Finding { kind: FindingKind::Reception, net: None, time, by, component: () }
    }

    /// What reading `level` is a finding of, if anything: none for a plain
    /// 0 or 1.
    pub fn unclear_input(level: Level, net: NetId, time: Time, by: &'static str) -> Option<Self> {
        match level {
            Level::Low | Level::High => None,
            Level::Floating => Some(Finding::floating_input(net, time, by)),
            Level::Unknown | Level::Conflict => Some(Finding::unknown_input(net, time, by)),
        }
    }

    /// The finding, made by a model built in `component`.
    pub fn of(self, component: ComponentId) -> Finding {
        let Finding { kind, net, time, by, component: () } = self;
        Finding { kind, net, time, by, component }
    }
}

/// `text` for as long as the program runs, for [`Finding::by`] where a
/// description and not the model has the name.
///
/// The same text is kept once, however often it is asked for.
pub(crate) fn interned(text: String) -> &'static str {
    static TEXTS: Mutex<BTreeSet<&'static str>> = Mutex::new(BTreeSet::new());
    let mut texts = TEXTS.lock().unwrap_or_else(PoisonError::into_inner);
    if let Some(kept) = texts.get(&text[..]) {
        return kept;
    }
    let kept = Box::leak(text.into_boxed_str());
    texts.insert(kept);
    kept
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::net::Nets;

    #[test]
    fn the_same_text_is_kept_once() {
        let [one, other] = [(); 2].map(|()| interned("VCORE (1 V to 2 V)".to_owned()));
        assert_eq!(one, "VCORE (1 V to 2 V)");
        assert!(std::ptr::eq(one, other));
    }

    #[test]
    fn reading_a_level_is_a_finding_unless_it_is_low_or_high() {
        let net = Nets::new().add("IN");
        let at = Time::from_us(1);
        let read = |level| Finding::unclear_input(level, net, at, "a pin");
        assert_eq!(read(Level::Low), None);
        assert_eq!(read(Level::High), None);
        assert_eq!(read(Level::Floating), Some(Finding::floating_input(net, at, "a pin")));
        for level in [Level::Unknown, Level::Conflict] {
            assert_eq!(read(level), Some(Finding::unknown_input(net, at, "a pin")), "{level:?}");
        }
    }
}
