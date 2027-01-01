//! Which pins the peripherals have. DS40002204A sections 15 and 16.3.2, and for
//! the tinyAVR 2-series DS40002234B chapter 16.
//!
//! A peripheral's signal, such as `USART0.TXD`, is on one pad, or on one of two
//! that the port multiplexer selects from. The names are those of the chip's
//! description, which has each signal on its pads.
//!
//! A peripheral tells the ports of its signal's pads what the signal does as an
//! output: see [`Output`]. The port whose pad is selected then drives its pin.
//! For a signal that is an input, the peripheral reads the pin itself: see
//! [`Input`]. What the ports' registers say about that is in [`Shared`].

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, Signal};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Nets};

use super::description::Series;
use super::divider::Divider;
use super::errata::{Errata, Erratum};
use super::vref::References;

/// What the ports and the port multiplexer tell the peripherals.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Shared {
    /// The registers of PORTMUX, the first the lowest byte.
    pub multiplexer: u64,
    /// PORTA to PORTC.
    pub ports: [Setup; 3],
    /// The clock that TCA0 counts, which TCBs can count too.
    pub timer_clock: TimerClock,
    /// The peripherals that keep the main clock running in standby mode, one
    /// bit each.
    pub clock_users: u8,
    /// When OSC20M has started, if it runs for the main clock or because of
    /// RUNSTDBY.
    pub osc20m: Option<Time>,
    /// When OSC20M has started, if TCD0 requests it.
    pub osc20m_user: Option<Time>,
    /// The voltage references.
    pub references: References,
    /// The setting of the divider DACREF0, while AC0 is enabled.
    pub dacref: Option<u8>,
}

/// CLK_TCA. DS40002204A figure 20-3.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TimerClock {
    pub divider: Divider,
    /// TCA0 counts events in place of the prescaled clock.
    pub counts_events: bool,
}

/// What a port's registers say about its pins, one bit each.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Setup {
    /// DIR.
    pub outputs: u8,
    /// Those that INVEN inverts.
    pub inverted: u8,
    /// Those whose input buffer is disabled.
    pub disabled: u8,
}

/// What a signal does to its pin.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Drives {
    /// The value that the pin has in place of OUT's, if it is an output.
    pub value: Option<bool>,
    /// The pin is pulled low, output or not: an open drain.
    pub sinks: bool,
    /// The pin is an input, whatever DIR says.
    pub is_input: bool,
    /// The pin is an output, whatever DIR says.
    pub is_output: bool,
    /// The pin, which is an output, has a level that nobody knows.
    pub is_unknown: bool,
}

impl Drives {
    /// An input, whatever DIR says.
    pub const INPUT: Drives =
        Drives { value: None, sinks: false, is_input: true, is_output: false, is_unknown: false };

    /// `value` in place of OUT's, if there is one.
    pub fn of(value: Option<bool>) -> Drives {
        Drives { value, ..Drives::default() }
    }

    /// `value` in place of OUT's.
    pub fn value(value: bool) -> Drives {
        Drives::of(Some(value))
    }
}

/// Another change of a signal than one of its value: of its [`Drives`], or of
/// the port's DIR, and one of PORTMUX.
const DRIVES: u32 = 0;
const DIRECTION: u32 = 1;
const MULTIPLEXER: u32 = 2;

/// What a port is told.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Told {
    /// What the signal of that number does to its pin.
    Drives(u32, Drives),
    /// The peripheral with that signal sets the bit of its pin in DIR, or
    /// clears it.
    Direction(u32, bool),
    /// What PORTMUX's registers have.
    Multiplexer(u64),
}

impl Told {
    fn signal(self) -> Signal {
        let (number, data) = match self {
            Told::Drives(index, Drives { value, sinks, is_input, is_output, is_unknown }) => {
                let value = value.map_or(0, |value| 1 | u32::from(value) << 1);
                let others = [sinks, is_input, is_output, is_unknown].into_iter().enumerate();
                let others = others.map(|(at, set)| u32::from(set) << (at + 2)).sum::<u32>();
                (DRIVES, [index, value | others])
            }
            Told::Direction(index, output) => (DIRECTION, [index, output.into()]),
            Told::Multiplexer(registers) => {
                (MULTIPLEXER, [registers as u32, (registers >> 32) as u32])
            }
        };
        Signal { number, data }
    }

    /// What `signal` says.
    pub fn of(signal: Signal) -> Told {
        let [first, second] = signal.data;
        match signal.number {
            DRIVES => {
                let value = (second & 1 != 0).then_some(second & 2 != 0);
                let [sinks, is_input, is_output, is_unknown] =
                    [2, 3, 4, 5].map(|at| second >> at & 1 != 0);
                Told::Drives(first, Drives { value, sinks, is_input, is_output, is_unknown })
            }
            DIRECTION => Told::Direction(first, second != 0),
            _ => Told::Multiplexer(u64::from(first) | u64::from(second) << 32),
        }
    }

    /// Tell the port with its registers at `port`.
    pub fn tell(self, port: u16, cx: &mut BusCx) {
        cx.peripheral_signal(port.into(), self.signal());
    }
}

/// Which bits of PORTMUX have to be what for a pad to have a signal.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Selection {
    mask: u64,
    value: u64,
}

impl Selection {
    /// Of the signal `name` on the pad that has it by default, or on the
    /// alternative one, on silicon with `errata`. DS40002204A sections 15.3.1
    /// to 15.3.4.
    pub fn of(name: &str, is_alternative: bool, errata: Errata, series: Series) -> Selection {
        let (peripheral, signal) = name.split_once('.').unwrap_or((name, ""));
        if series == Series::Two {
            return Selection::routed(peripheral, signal, is_alternative);
        }
        let channel = || signal.trim_end_matches("_OUT").chars().last()?.to_digit(10);
        let bit = match peripheral {
            "EVSYS" => channel(),
            // The inputs are on one pad each.
            "CCL" if signal.ends_with("_OUT") => channel().map(|n| 4 + n),
            "USART0" => Some(8),
            "SPI0" => Some(10),
            "TWI0" => Some(12),
            // With the erratum, the bit of WO0 to WO2 moves WO3 to WO5 too.
            "TCA0" if errata.has(Erratum::PortmuxWaveforms) => channel().map(|n| 16 + n % 3),
            "TCA0" => channel().map(|n| 16 + n),
            "TCB0" => Some(24),
            "TCB1" => Some(25),
            _ => None,
        };
        let mask = bit.map_or(0, |bit| 1 << bit);
        // An event output is on its only pad, once its bit is set.
        let is_set = is_alternative || peripheral == "EVSYS";
        Selection { mask, value: if is_set { mask } else { 0 } }
    }

    /// The same of `signal` of `peripheral` of a chip of the 2-series.
    /// DS40002234B sections 16.3.1 to 16.3.6. The USARTs and the SPI have two
    /// bits, with which their signals may be on no pin at all.
    fn routed(peripheral: &str, signal: &str, is_alternative: bool) -> Selection {
        let channel = || signal.trim_end_matches("_OUT").chars().last()?.to_digit(10);
        let (bit, width) = match peripheral {
            "EVSYS" if signal == "EVOUTA" => (Some(0), 1),
            "EVSYS" if signal == "EVOUTB" => (Some(1), 1),
            // The inputs are on one pad each.
            "CCL" if signal.ends_with("_OUT") => (channel().map(|n| 8 + n), 1),
            "USART0" => (Some(16), 2),
            "USART1" => (Some(18), 2),
            "SPI0" => (Some(24), 2),
            "TCA0" => (channel().map(|n| 32 + n), 1),
            "TCB0" => (Some(40), 1),
            "TCB1" => (Some(41), 1),
            _ => (None, 1),
        };
        bit.map_or(Selection::default(), |bit| Selection {
            mask: ((1 << width) - 1) << bit,
            value: u64::from(is_alternative) << bit,
        })
    }

    /// Whether the bit of PORTMUX that selects it selects `other` too.
    pub fn is_with(self, other: Selection) -> bool {
        self.mask != 0 && self == other
    }

    /// Whether PORTMUX's registers `multiplexer` select it.
    pub fn is_selected(self, multiplexer: u64) -> bool {
        multiplexer & self.mask == self.value
    }
}

/// A signal of a peripheral that is an output. The default is on no pin.
#[derive(Clone, Debug, Default)]
pub struct Output {
    /// The number of the signal.
    pub index: u32,
    /// The ports of its pads.
    pub ports: Vec<u16>,
    /// What drives the net that the CCL has it from, for a peripheral that
    /// gives it as it gives it to the pin.
    pub inside: Option<DriverId>,
}

impl Output {
    /// Have the signal do `drives` to its pin.
    pub fn drive(&self, drives: Drives, cx: &mut BusCx) {
        self.tell(Told::Drives(self.index, drives), cx);
        if let Some(driver) = self.inside {
            cx.pass_on(
                driver,
                match drives.value {
                    Some(true) => Drive::High,
                    Some(false) => Drive::Low,
                    None => Drive::Unknown,
                },
            );
        }
    }

    /// Make the pin an output in the port's DIR, or an input.
    pub fn direct(&self, output: bool, cx: &mut BusCx) {
        self.tell(Told::Direction(self.index, output), cx);
    }

    fn tell(&self, told: Told, cx: &mut BusCx) {
        for &port in &self.ports {
            told.tell(port, cx);
        }
    }
}

/// A pad that a signal is on.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub selection: Selection,
    /// Which of PORTA to PORTC it belongs to, and which bit it is.
    pub port: usize,
    pub bit: u8,
    pub net: NetId,
    pub input: InputId,
}

/// A signal of a peripheral that is an input.
#[derive(Clone, Debug, Default)]
pub struct Input {
    pub places: Vec<Place>,
}

/// A signal whose pin a peripheral reads.
#[derive(Clone, Copy, Debug)]
pub struct Pin {
    pub net: NetId,
    pub input: InputId,
    /// INVEN: the peripheral has the pin's level inverted.
    pub is_inverted: bool,
    /// DIR has the pin as an output.
    pub is_output: bool,
}

impl Input {
    /// The pin that has the signal, as the registers that `shared` tells of
    /// say.
    pub fn pin(&self, shared: &Shared) -> Result<Pin, PeripheralFault> {
        let mut places = self.places.iter();
        let place = places.find(|place| place.selection.is_selected(shared.multiplexer));
        let Some(&Place { port, bit, net, input, .. }) = place else {
            return Err(PeripheralFault::Undefined {
                what: "a signal on a pin that the package does not have, or on none (PORTMUX)",
            });
        };
        let has = |pins: u8| pins >> bit & 1 != 0;
        let Setup { outputs, inverted, disabled } = shared.ports[port];
        if has(disabled) {
            return Err(PeripheralFault::Unmodelled {
                what: "an input of it on a pin whose input buffer is disabled (PINnCTRL.ISC)",
            });
        }
        Ok(Pin { net, input, is_inverted: has(inverted), is_output: has(outputs) })
    }

    /// The nets of the pins that can have the signal.
    pub fn nets(&self) -> impl Iterator<Item = NetId> {
        self.places.iter().map(|place| place.net)
    }
}

impl Pin {
    /// `level` as the peripheral has it.
    fn seen(self, level: Level) -> Result<bool, Level> {
        level.bit().map(|high| high != self.is_inverted).ok_or(level)
    }

    /// Whether the signal is high just before `time`, or the pin's level if
    /// that is not a plain one.
    pub fn before(self, nets: &Nets, time: Time) -> Result<bool, Level> {
        self.seen(nets.reading_before(self.input, time))
    }

    /// Whether the signal is high now, or the pin's level.
    pub fn now(self, nets: &Nets) -> Result<bool, Level> {
        self.seen(nets.reading(self.input))
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
