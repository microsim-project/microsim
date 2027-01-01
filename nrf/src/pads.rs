//! The pins of the ports P0 and P1, which the GPIO shares with the other
//! peripherals.
//!
//! 4413_417 v1.11 section 6.9. PIN_CNF configures a pin's direction, its input
//! buffer, its pull, the strength of its output and its sense mechanism. The
//! pins are in the chip's shared state.
//!
//! A pin has two drivers, one for the standard drive and the pulls, and one for
//! the high drive.

use std::collections::BTreeMap;

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Rails, Thresholds};
use microsim_core::{Finding, sim};
use microsim_desc::PadDrivers;

use crate::Shared;
use crate::interface::Refused;

/// The pins of a port have the numbers from this times the port's on.
pub(crate) const PORT: usize = 32;
/// P0 has 32 pins and P1 16 (section 6.9.2).
const PINS: usize = 48;

/// DIR of PIN_CNF: output.
pub(crate) const DIR: u32 = 1;
/// INPUT: the input buffer is disconnected.
const DISCONNECT: u32 = 1 << 1;
/// Where PULL, DRIVE and SENSE start.
const PULL: u32 = 2;
const DRIVE: u32 = 8;
const SENSE: u32 = 16;
/// PIN_CNF after reset.
pub(crate) const RESET: u32 = DISCONNECT;
/// The bits that PIN_CNF has.
pub(crate) const BITS: u32 = DIR | DISCONNECT | 3 << PULL | 7 << DRIVE | 3 << SENSE;

/// The name of a pin, such as `P0.18`.
pub(crate) fn name(pin: usize) -> String {
    format!("P{}.{:02}", pin / PORT, pin % PORT)
}

/// The names of the pins, whether or not the package has them.
pub(crate) fn names() -> Vec<String> {
    (0..PINS).map(name).collect()
}

/// The pin that can be the reset pin, nRESET (section 4.5.1.62).
pub(crate) const NRESET: &str = "P0.18";

/// How strongly a pin drives a level.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Strength {
    Standard,
    High,
    Disconnect,
}

/// What the pin of the package is connected to.
#[derive(Clone, Copy)]
struct Pad {
    net: NetId,
    /// It reads the pin also while the input buffer is disconnected.
    input: InputId,
    standard: DriverId,
    high: DriverId,
}

#[derive(Clone, Copy)]
pub(crate) struct Pin {
    /// The package may not have the pin.
    pad: Option<Pad>,
    /// PIN_CNF.
    pub cnf: u32,
    /// The pin's bit in OUT.
    pub out: bool,
    /// What has the pin in place of the GPIO since the last reset.
    pub reserved: Option<Reserved>,
    /// The level that a peripheral drives the pin to, in place of the GPIO.
    output: Option<bool>,
    /// How many peripherals have the pin as an input.
    inputs: u8,
}

/// What the UICR gives a pin to.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Reserved {
    Reset,
    Nfc,
}

impl Reserved {
    /// The refusal to use the pin as another.
    pub fn refused(self) -> Refused {
        Refused::Unmodelled(match self {
            Reserved::Reset => "the GPIO of P0.18, which PSELRESET makes the reset pin,",
            Reserved::Nfc => {
                "the GPIO of P0.09 and P0.10, which UICR.NFCPINS gives to the NFC antenna,"
            }
        })
    }
}

/// What a peripheral does with a pin that it takes from the GPIO. PIN_CNF still
/// gives the pulls and the strength of the output.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Use {
    Input,
    /// Drive the pin, to a high level at first or not.
    Output(bool),
}

impl Pin {
    const RESET: Pin =
        Pin { pad: None, cnf: RESET, out: false, reserved: None, output: None, inputs: 0 };

    /// The reserved values of PULL and SENSE.
    pub fn is_reserved_cnf(cnf: u32) -> bool {
        cnf & !BITS != 0 || cnf >> PULL & 3 == 2 || cnf >> SENSE & 3 == 1
    }

    pub fn is_connected(&self) -> bool {
        self.cnf & DISCONNECT == 0
    }

    /// Whether the GPIO's IN reads the pin: with its input buffer connected, or
    /// while a peripheral has it as an input, as on an nRF52840-QIAA-D.
    pub fn is_read(&self) -> bool {
        self.is_connected() || self.inputs != 0
    }

    /// Whether the drive strength is S0D1 or H0D1, which disconnect the pin for
    /// a high level.
    pub fn is_open_drain(&self) -> bool {
        self.cnf >> DRIVE & 7 >= 6
    }

    /// The level that the sense mechanism waits for. "Input buffers must be
    /// connected [...] for the sense mechanism to get access to the pin."
    pub fn sensed(&self) -> Option<Level> {
        match self.cnf >> SENSE & 3 {
            2 if self.is_connected() => Some(Level::High),
            3 if self.is_connected() => Some(Level::Low),
            _ => None,
        }
    }

    /// Configure it and drive it as `kept` was by the GPIO.
    pub fn restore(&mut self, kept: &Pin) {
        (self.cnf, self.out) = (kept.cnf, kept.out);
    }

    /// Put it back to how it is after reset.
    pub fn reset(&mut self) {
        *self = Pin { pad: self.pad, ..Pin::RESET };
    }

    /// The net and the input that reads it, if the package has the pin.
    pub fn input(&self) -> Option<(NetId, InputId)> {
        self.pad.map(|pad| (pad.net, pad.input))
    }

    /// What the driver for the standard drive and the pulls does, and the one
    /// for the high drive.
    fn drives(&self) -> [Drive; 2] {
        let pull = match self.cnf >> PULL & 3 {
            1 => Drive::PullDown,
            3 => Drive::PullUp,
            _ => Drive::HighZ,
        };
        let out = match self.output {
            None if self.cnf & DIR == 0 || self.inputs != 0 => return [pull, Drive::HighZ],
            None => self.out,
            Some(level) => level,
        };
        let drive = self.cnf >> DRIVE & 7;
        // S0S1, H0S1, S0H1, H0H1, D0S1, D0H1, S0D1 and H0D1.
        let (level, strength) = if out {
            let strength = match drive {
                0 | 1 | 4 => Strength::Standard,
                2 | 3 | 5 => Strength::High,
                _ => Strength::Disconnect,
            };
            (Drive::High, strength)
        } else {
            let strength = match drive {
                0 | 2 | 6 => Strength::Standard,
                1 | 3 | 7 => Strength::High,
                _ => Strength::Disconnect,
            };
            (Drive::Low, strength)
        };
        match strength {
            Strength::Standard => [level, Drive::HighZ],
            Strength::High => [pull, level],
            Strength::Disconnect => [pull, Drive::HighZ],
        }
    }
}

#[derive(Clone)]
pub(crate) struct Pads(Vec<Pin>);

impl Pads {
    /// The pins of a chip whose package has the pads with `nets`, which reads
    /// by `thresholds` and drives as `drivers` say.
    pub fn new(
        sim: &mut sim::Builder,
        rails: Rails,
        nets: &BTreeMap<&str, NetId>,
        thresholds: &[(f64, Thresholds)],
        drivers: &PadDrivers,
    ) -> Pads {
        let pin = |pin| {
            let name = name(pin);
            let pad = nets.get(&name[..]).map(|&net| {
                let now = sim.now();
                let input = sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now);
                let standard = sim.driver_add(net, drivers.of(&name));
                let high = sim.driver_add(net, drivers.of_kind(&name, "high_drive"));
                Pad { net, input, standard, high }
            });
            Pin { pad, ..Pin::RESET }
        };
        Pads((0..PINS).map(pin).collect())
    }

    /// The pin with the number `pin`, if the ports have it.
    pub fn pin(&self, pin: usize) -> Option<&Pin> {
        self.0.get(pin)
    }

    /// The pins of `port`.
    pub fn port(&self, port: usize) -> &[Pin] {
        &self.0[port * PORT..PINS.min((port + 1) * PORT)]
    }
}

/// Change `pin`, and have the chip drive it as it says from the time being
/// processed.
pub(crate) fn pin_change(bus: &mut BusCx, pin: usize, change: impl FnOnce(&mut Pin)) {
    let pin = &mut bus.shared_mut::<Shared>().pads.0[pin];
    let before = *pin;
    change(pin);
    let after = *pin;
    let Some(pad) = after.pad else { return };
    let drives = before.drives().into_iter().zip(after.drives());
    for (driver, (before, after)) in [pad.standard, pad.high].into_iter().zip(drives) {
        if before != after {
            bus.drive(driver, after);
        }
    }
}

/// Give `pin` to a peripheral that uses it as `uses` says.
///
/// "Only one peripheral can be assigned to drive a particular GPIO pin at a
/// time. Failing to do so may result in unpredictable behavior" (section
/// 6.34.8, and others). So a pin that is driven has no other user here.
pub(crate) fn pin_take(bus: &mut BusCx, pin: usize, uses: Use) -> Result<(), Refused> {
    let taken = bus.shared::<Shared>().pads.pin(pin);
    let taken = taken.ok_or(Refused::Undefined("a pin that the ports do not have"))?;
    if let Some(by) = taken.reserved {
        return Err(by.refused());
    }
    if taken.output.is_some() || uses != Use::Input && taken.inputs != 0 {
        return Err(Refused::Undefined("a pin that another peripheral uses"));
    }
    pin_change(bus, pin, |pin| match uses {
        Use::Input => pin.inputs += 1,
        Use::Output(level) => pin.output = Some(level),
    });
    Ok(())
}

/// Give `pin` back, which a peripheral took to use as `uses` says.
pub(crate) fn pin_release(bus: &mut BusCx, pin: usize, uses: Use) {
    pin_change(bus, pin, |pin| match uses {
        Use::Input => pin.inputs -= 1,
        Use::Output(_) => pin.output = None,
    });
}

/// Drive `pin`, which a peripheral took as an output, to a high level or not.
pub(crate) fn pin_output(bus: &mut BusCx, pin: usize, high: bool) {
    pin_change(bus, pin, |pin| pin.output = Some(high));
}

/// Stop driving `pin`, which a peripheral took as an input and drives at times.
pub(crate) fn pin_float(bus: &mut BusCx, pin: usize) {
    pin_change(bus, pin, |pin| pin.output = None);
}

/// What `input` of a pin reads at the time being processed. `what` names it if
/// that is not clear, which is a finding.
pub(crate) fn input_read(bus: &mut BusCx, input: (NetId, InputId), what: &'static str) -> Level {
    let (reads, finding) = input_peek(bus, input, what);
    if let Some(finding) = finding {
        bus.report(finding);
    }
    reads
}

/// What [`input_read`] returns, and the finding, which is not reported.
pub(crate) fn input_peek(
    bus: &BusCx,
    (net, input): (NetId, InputId),
    what: &'static str,
) -> (Level, Option<Finding<()>>) {
    let (since, reads) = bus.nets.reading_stretch_at(input, bus.time());
    (reads, Finding::unclear_input(reads, net, since, what))
}
