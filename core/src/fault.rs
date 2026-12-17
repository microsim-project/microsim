//! Conditions the emulator refuses to guess its way past.

use std::fmt;

use crate::sim::Time;
use crate::{Component, FindingKind};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Fault {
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
    /// Firmware asked a peripheral for something the emulator does not model
    /// yet. Stopping is better than carrying on with wrong behaviour.
    Unmodelled { what: &'static str },
    /// The peripheral named `peripheral` stopped the run with `fault`.
    Peripheral { peripheral: String, fault: PeripheralFault },
    /// Firmware used a value the datasheet leaves undefined, such as a
    /// register's before it was first written. On hardware it could be
    /// anything.
    Undefined { what: &'static str },
    /// A data access outside implemented memory.
    BadDataAddress { addr: u32 },
    /// A program memory access outside flash.
    BadProgramAddress { word_addr: u32 },
    /// Devices kept waking each other without time advancing: a loop with
    /// no delay in it.
    Oscillation { time: Time },
    /// Two drivers force a net to opposite levels: a short circuit, which
    /// on hardware damages something or at best reads as anything.
    ShortCircuit { net: String, time: Time },
    /// A write to memory that only reads, such as a board's ROM.
    ReadOnly { addr: u32 },
    /// A finding of a kind the simulation was not told to allow, with the
    /// name of its net, if it has one, and its component. See
    /// [`crate::finding`].
    Finding {
        kind: FindingKind,
        net: Option<String>,
        time: Time,
        by: &'static str,
        component: Component,
    },
    /// A fault that the model of `component` stopped the run with, such as
    /// a command to it that is not modelled. See
    /// [`Sim::build`](crate::sim::Sim::build).
    In { component: Component, fault: Box<Fault> },
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Fault::InvalidOpcode { pc, opcode } => {
                write!(f, "invalid opcode {opcode:#06x} at {pc:#06x}")
            }
            Fault::Unsupported { pc, what } => {
                write!(f, "{what} at {pc:#06x} is not modelled yet")
            }
            Fault::Unpredictable { pc, what } => {
                write!(f, "{what} at {pc:#06x}: the architecture leaves this unpredictable")
            }
            Fault::HardFault { pc, why } => write!(f, "HardFault at {pc:#06x}: {why}"),
            Fault::Lockup { pc, why } => write!(f, "lockup at {pc:#06x}: {why}"),
            Fault::Unmodelled { what } => write!(f, "{what} is not modelled yet"),
            Fault::Peripheral { ref peripheral, ref fault } => write!(f, "{peripheral}: {fault}"),
            Fault::In { ref component, ref fault } => write!(f, "{component}: {fault}"),
            Fault::Undefined { what } => write!(f, "{what}, which the datasheet leaves undefined"),
            Fault::BadDataAddress { addr } => {
                write!(f, "data access outside memory at {addr:#06x}")
            }
            Fault::BadProgramAddress { word_addr } => {
                write!(f, "program memory access outside flash at word address {word_addr:#06x}")
            }
            Fault::Oscillation { time } => {
                write!(f, "the simulation did not settle at {time}: devices keep waking each other")
            }
            Fault::ShortCircuit { ref net, time } => {
                write!(f, "short circuit on {net} at {time}: two drivers force opposite levels")
            }
            Fault::ReadOnly { addr } => write!(f, "write to read-only memory at {addr:#06x}"),
            Fault::Finding { kind, ref net, time, by, ref component } => {
                write!(f, "{component} {by} {kind}")?;
                if let Some(net) = net {
                    write!(f, " on {net}")?;
                }
                write!(f, " at {time} (allow {kind:?} findings if intended)")
            }
        }
    }
}

impl std::error::Error for Fault {}

/// What stops a run in one of a chip's peripherals. The chip names the
/// peripheral: see [`Fault::Peripheral`].
#[derive(Clone, Debug, PartialEq, Eq)]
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
        let fault = Fault::Peripheral {
            peripheral: "USART2".into(),
            fault: PeripheralFault::Unmodelled { what: "USART parity (PCE)" },
        };
        assert_eq!(fault.to_string(), "USART2: USART parity (PCE) is not modelled yet");
    }

    /// A register without a model is named after its peripheral, or its
    /// offset is when the peripheral has no register there.
    #[test]
    fn a_register_without_a_model_is_named_after_its_peripheral() {
        let named = |register: Option<&str>, offset| {
            let register = register.map(str::to_owned);
            let fault = PeripheralFault::NoModel { register, offset };
            Fault::Peripheral { peripheral: "ADC".into(), fault }.to_string()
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
        let fault = Fault::In {
            component: Component { reference: "IC3".into(), value: Some("PCF8574".into()) },
            fault: Box::new(Fault::Unmodelled { what: "a 10-bit address" }),
        };
        assert_eq!(fault.to_string(), "IC3 (PCF8574): a 10-bit address is not modelled yet");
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
        let fault = Fault::Finding {
            kind: FindingKind::PulseDuration,
            net: Some("/CLK".into()),
            time: Time::from_ns(250),
            by: "CP high",
            component: Component { reference: "IC7".into(), value: Some("74HCT574".into()) },
        };
        assert_eq!(
            fault.to_string(),
            "IC7 (74HCT574) CP high was shorter than its minimum pulse duration on /CLK at 250 ns \
             (allow PulseDuration findings if intended)"
        );
    }
}
