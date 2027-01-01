//! Conditions the emulator refuses to guess its way past.
//!
//! Each layer raises a fault of its own, and the layer above names where it
//! came from: a peripheral raises a [`PeripheralFault`], which its chip names
//! in a [`ComponentFault`], which the simulation names in a [`Fault`].

use std::fmt;

use crate::sim::Time;
use crate::{Component, ComponentId, FindingKind};

/// What stops a run.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Fault {
    /// The model of `component` stopped the run with `fault`.
    Component { component: Component, fault: ComponentFault },
    /// Drivers force a net to opposite levels: a short circuit, which on
    /// hardware damages something or at best reads as anything.
    /// `components` are those of the drivers that force it.
    ShortCircuit { net: String, time: Time, components: Vec<Component> },
    /// Devices or tasks kept waking each other without time advancing: a
    /// loop with no delay in it. `components` are those that woke in the
    /// last round.
    Oscillation { time: Time, components: Vec<Component> },
    /// What `net` carries, or an input on it reads, changed at `time`, but had
    /// changed at `last` already, which is later. The nets keep their changes
    /// in the order of time, so they cannot take one from before.
    ///
    /// Chips that drive nets that have to do with each other get out of step
    /// where one ends an instruction past the end of a run and another does
    /// not get as far.
    OutOfOrder { net: String, time: Time, last: Time },
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let list = |components: &[Component]| {
            components.iter().map(Component::to_string).collect::<Vec<_>>().join(", ")
        };
        match self {
            Fault::Component { component, fault } => write!(f, "{component}: {fault}"),
            Fault::ShortCircuit { net, time, components } => write!(
                f,
                "short circuit on {net} at {time}: {} force opposite levels",
                list(components)
            ),
            Fault::Oscillation { time, components } => write!(
                f,
                "the simulation did not settle at {time}: {} keep waking each other",
                list(components)
            ),
            Fault::OutOfOrder { net, time, last } => write!(
                f,
                "{net} changed at {time}, but had changed at {last} already: chips on it are out \
                 of step"
            ),
        }
    }
}

impl std::error::Error for Fault {}

/// What stops a run in one component, such as a chip or a part. The
/// simulation names the component: see [`Fault::Component`].
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum ComponentFault {
    /// The word at `pc` is not an instruction of this CPU.
    ///
    /// For a 32-bit Thumb instruction, `opcode` has the first halfword in
    /// its upper half. For a RISC-V instruction, it is the instruction's 16
    /// or 32 bits.
    InvalidOpcode { pc: u32, opcode: u32 },
    /// A real instruction that the emulator does not model yet.
    Unsupported { pc: u32, what: &'static str },
    /// The architecture does not say what the instruction at `pc` does.
    Unpredictable { pc: u32, what: &'static str },
    /// The CPU raised a HardFault, and the machine is set to stop rather
    /// than run the handler.
    HardFault { pc: u32, why: &'static str },
    /// A fault where no handler can run, such as inside the HardFault
    /// handler. The core stops, as it does on hardware.
    Lockup { pc: u32, why: &'static str },
    /// Something the emulator does not model yet, such as what firmware asked
    /// a peripheral for, or a circuit whose voltages take solving. Stopping is
    /// better than carrying on with wrong behaviour.
    Unmodelled { what: &'static str },
    /// The peripheral named `peripheral` stopped the run with `fault`.
    Peripheral { peripheral: String, fault: PeripheralFault },
    /// The peripheral named `peripheral` cannot work with `part` on the board,
    /// for what it is or where it is. A [`PeripheralFault::Circuit`], with the
    /// part named.
    Circuit { peripheral: String, part: Box<Component>, what: &'static str },
    /// Firmware used a value the datasheet leaves undefined, such as a
    /// register's before it was first written. On hardware it could be
    /// anything.
    Undefined { what: &'static str },
    /// A data access outside implemented memory.
    BadDataAddress { addr: u32 },
    /// A program memory access outside flash.
    BadProgramAddress { word_addr: u32 },
    /// A write to memory that only reads, such as a board's ROM.
    ReadOnly { addr: u32 },
    /// The component began to drive `net` without rails: nothing gave
    /// it any, as for a part on a board whose supply pins are left open.
    /// See [`Sim::rails_set`](crate::sim::Sim::rails_set).
    NoRails { net: String, time: Time },
    /// `by` read `net`, whose voltage depends on the elements of `parts` in a
    /// way that is not modelled, such as a capacitor's. See
    /// [`Nets::element_add`](crate::sim::net::Nets::element_add).
    Unsolved { net: String, time: Time, by: &'static str, parts: Vec<Component> },
    /// A finding of a kind the simulation was not told to allow, with the
    /// name of its net, if it has one. See [`crate::finding`].
    Finding { kind: FindingKind, net: Option<String>, time: Time, by: &'static str },
}

impl fmt::Display for ComponentFault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            ComponentFault::InvalidOpcode { pc, opcode } => {
                write!(f, "invalid opcode {opcode:#06x} at {pc:#06x}")
            }
            ComponentFault::Unsupported { pc, what } => {
                write!(f, "{what} at {pc:#06x} is not modelled yet")
            }
            ComponentFault::Unpredictable { pc, what } => {
                write!(f, "{what} at {pc:#06x}: the architecture leaves this unpredictable")
            }
            ComponentFault::HardFault { pc, why } => write!(f, "HardFault at {pc:#06x}: {why}"),
            ComponentFault::Lockup { pc, why } => write!(f, "lockup at {pc:#06x}: {why}"),
            ComponentFault::Unmodelled { what } => write!(f, "{what} is not modelled yet"),
            ComponentFault::Peripheral { ref peripheral, ref fault } => {
                write!(f, "{peripheral}: {fault}")
            }
            ComponentFault::Circuit { ref peripheral, ref part, what } => {
                write!(f, "{peripheral}: {part} on the board, {what}, is not modelled yet")
            }
            ComponentFault::Undefined { what } => {
                write!(f, "{what}, which the datasheet leaves undefined")
            }
            ComponentFault::BadDataAddress { addr } => {
                write!(f, "data access outside memory at {addr:#06x}")
            }
            ComponentFault::BadProgramAddress { word_addr } => {
                write!(f, "program memory access outside flash at word address {word_addr:#06x}")
            }
            ComponentFault::ReadOnly { addr } => {
                write!(f, "write to read-only memory at {addr:#06x}")
            }
            ComponentFault::NoRails { ref net, time } => {
                write!(f, "drives {net} at {time} without rails")
            }
            ComponentFault::Unsolved { ref net, time, by, ref parts } => {
                let parts = parts.iter().map(Component::to_string).collect::<Vec<_>>();
                write!(
                    f,
                    "{by} read {net} at {time}, whose voltage depends on {}: that is not modelled \
                     yet",
                    parts.join(", ")
                )
            }
            ComponentFault::Finding { kind, ref net, time, by } => {
                write!(f, "{by} {kind}")?;
                if let Some(net) = net {
                    write!(f, " on {net}")?;
                }
                write!(f, " at {time} (allow {kind:?} findings if intended)")
            }
        }
    }
}

impl std::error::Error for ComponentFault {}

/// What stops a run in one of a chip's peripherals. The chip names the
/// peripheral: see [`ComponentFault::Peripheral`].
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum PeripheralFault {
    /// Firmware asked the peripheral for something the emulator does not
    /// model yet, such as a setting of one of its registers.
    Unmodelled { what: &'static str },
    /// Firmware touched a register that has no model, or an offset where
    /// `register` is None and the peripheral has none.
    NoModel { register: Option<String>, offset: u32 },
    /// Firmware used a value the datasheet leaves undefined, such as a
    /// register's before it was first written. On hardware it could be
    /// anything.
    Undefined { what: &'static str },
    /// An access at an address where the peripheral has nothing.
    BadDataAddress { addr: u32 },
    /// The hardware refuses an access with a bus error, such as a security
    /// controller does with one that its rules do not permit.
    ///
    /// A bus master gets a [`BusError`](crate::peripheral::BusError). A core
    /// whose bus errors are modelled for the access raises its exception for
    /// it, and any other stops the run.
    Refused { addr: u32 },
    /// The component `part` of the board is `what`, which the peripheral
    /// cannot work with, such as a second crystal on an oscillator's pins. The
    /// simulation names the part: see [`ComponentFault::Circuit`].
    Circuit { part: ComponentId, what: &'static str },
}

impl fmt::Display for PeripheralFault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            PeripheralFault::Unmodelled { what } => write!(f, "{what} is not modelled yet"),
            PeripheralFault::NoModel { register: Some(ref register), .. } => {
                write!(f, "{register} is not modelled yet")
            }
            PeripheralFault::NoModel { register: None, offset } => {
                write!(f, "offset {offset:#x}, where it has no register, is not modelled yet")
            }
            PeripheralFault::Undefined { what } => {
                write!(f, "{what}, which the datasheet leaves undefined")
            }
            PeripheralFault::BadDataAddress { addr } => {
                write!(f, "data access outside memory at {addr:#06x}")
            }
            PeripheralFault::Refused { addr } => {
                write!(f, "a bus error that refuses the access at {addr:#06x}")
            }
            PeripheralFault::Circuit { what, .. } => {
                write!(f, "a part of the board, {what}, is not modelled yet")
            }
        }
    }
}

impl std::error::Error for PeripheralFault {}

#[cfg(test)]
mod tests {
    use super::*;

    /// A fault in a peripheral says which, before what is not modelled.
    #[test]
    fn an_unmodelled_fault_in_a_peripheral_names_it() {
        let fault = ComponentFault::Peripheral {
            peripheral: "USART2".into(),
            fault: PeripheralFault::Unmodelled { what: "USART parity (PCE)" },
        };
        assert_eq!(fault.to_string(), "USART2: USART parity (PCE) is not modelled yet");
    }

    /// A fault over a part of the board says which part, after the
    /// peripheral.
    #[test]
    fn a_fault_over_a_part_of_the_board_names_the_part() {
        let part = Component { reference: "Y2".into(), value: Some("8 MHz".into()) };
        let what = "a second crystal on the oscillator's pins";
        let fault = ComponentFault::Circuit { peripheral: "CLK".into(), part: part.into(), what };
        assert_eq!(
            fault.to_string(),
            "CLK: Y2 (8 MHz) on the board, a second crystal on the oscillator's pins, is not \
             modelled yet"
        );
    }

    /// A register without a model is named after its peripheral, or its
    /// offset is when the peripheral has no register there.
    #[test]
    fn a_register_without_a_model_is_named_after_its_peripheral() {
        let named = |register: Option<&str>, offset| {
            let register = register.map(str::to_owned);
            let fault = PeripheralFault::NoModel { register, offset };
            ComponentFault::Peripheral { peripheral: "ADC".into(), fault }.to_string()
        };
        assert_eq!(named(Some("CR1"), 4), "ADC: CR1 is not modelled yet");
        assert_eq!(
            named(None, 0x3FC),
            "ADC: offset 0x3fc, where it has no register, is not modelled yet"
        );
    }

    /// A fault in a component says which, before the fault.
    #[test]
    fn a_fault_in_a_component_names_it() {
        let fault = Fault::Component {
            component: Component { reference: "IC3".into(), value: Some("PCF8574".into()) },
            fault: ComponentFault::Unmodelled { what: "a 10-bit address" },
        };
        assert_eq!(fault.to_string(), "IC3 (PCF8574): a 10-bit address is not modelled yet");
    }

    /// A fault in a peripheral of a component names the component, then
    /// the peripheral, then what.
    #[test]
    fn a_fault_in_a_peripheral_names_its_component_first() {
        let fault = PeripheralFault::Unmodelled { what: "parity" };
        let fault = ComponentFault::Peripheral { peripheral: "USART2".into(), fault };
        let component = Component { reference: "U1".into(), value: Some("ATmega328P".into()) };
        let fault = Fault::Component { component, fault };
        assert_eq!(fault.to_string(), "U1 (ATmega328P): USART2: parity is not modelled yet");
    }

    /// A short circuit and an oscillation name every component they
    /// involve.
    #[test]
    fn a_short_circuit_and_an_oscillation_name_their_components() {
        let components = vec![
            Component { reference: "U1".into(), value: Some("74HC74".into()) },
            Component { reference: "bench".into(), value: None },
        ];
        let time = Time::from_us(3);
        let short = Fault::ShortCircuit { net: "D".into(), time, components: components.clone() };
        assert_eq!(
            short.to_string(),
            "short circuit on D at 3 µs: U1 (74HC74), bench force opposite levels"
        );
        let oscillation = Fault::Oscillation { time, components };
        assert_eq!(
            oscillation.to_string(),
            "the simulation did not settle at 3 µs: U1 (74HC74), bench keep waking each other"
        );
        let last = Time::from_us(4);
        assert_eq!(
            Fault::OutOfOrder { net: "D".into(), time, last }.to_string(),
            "D changed at 3 µs, but had changed at 4 µs already: chips on it are out of step"
        );
    }

    /// A component is named by its reference, then its value in brackets,
    /// or by its reference alone if it has no value.
    #[test]
    fn a_component_is_named_by_its_reference_and_value() {
        let named = |value: Option<&str>| {
            Component { reference: "U1".into(), value: value.map(str::to_owned) }.to_string()
        };
        assert_eq!(named(Some("74HC74")), "U1 (74HC74)");
        assert_eq!(named(None), "U1");
    }

    /// A finding names its component, then what in it noticed, then what
    /// it noticed.
    #[test]
    fn a_finding_names_its_component_first() {
        let fault = ComponentFault::Finding {
            kind: FindingKind::PulseDuration,
            net: Some("/CLK".into()),
            time: Time::from_ns(250),
            by: "CP high",
        };
        let component = Component { reference: "IC7".into(), value: Some("74HCT574".into()) };
        assert_eq!(
            Fault::Component { component, fault }.to_string(),
            "IC7 (74HCT574): CP high was shorter than its minimum pulse duration on /CLK at 250 ns \
             (allow PulseDuration findings if intended)"
        );
    }
}
