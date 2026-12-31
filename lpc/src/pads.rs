//! The pins of the ports 0 and 1, which the peripherals share.
//!
//! UM11126 rev 2.8 chapter 15. A pin's register in IOCON selects its function
//! and configures its pull, its output and its digital input. With the GPIO as
//! its function, the pin is driven as DIR and the output bit of its port say.
//! The pins are in the chip's shared state.
//!
//! The digital input is off after reset but on four pins, and then reads as 0
//! whatever the pin carries. Reading a pin so by its own register is a finding.
//!
//! PIO0_13 and PIO0_14 are open-drain in I2C mode, with EGP clear. By note 5 to
//! table 3 of the data sheet, LPC55S6x rev 2.5, they always are: "Open-drain
//! configuration applies to all functions on this pin." By section 15.4.2.8 of
//! the manual, which this follows, they "can be open-drain or not, as standard
//! (MFIO) pins".
//!
//! Slew rate and the input filter change nothing here, as a net has no slopes
//! and pulses as short as 50 ns pass. The analog switch, ASW, connects nothing,
//! as the analog peripherals have no model.
//!
//! Not modelled, and faults: a function but the GPIO, repeater mode, the
//! pull-up current source and the 1.8 V signalling of I2C mode, pulls in I2C
//! mode, and an inverted input that is off.
// TODO: measure on hardware whether PIO0_13 drives high with EGP set, what an
// inverted input reads as while it is off, and how old the level is that a
// read returns. Here it is that at the start of the reading cycle.
// TODO: erratum GPIO.1 (ES_LPC55S6x rev 2.9 section 3.16), a low pulse of about
// 200 us on four pins of revision 0A as the supply comes up, has no model.

use std::collections::BTreeMap;

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Rails, Thresholds};
use microsim_core::{Finding, FindingKind, sim};
use microsim_desc::PadDrivers;

use crate::Shared;
use crate::bus::Refused;

/// The pins of a port.
pub(crate) const PORT: usize = 32;

/// The names of the pins, whether or not the package has them.
pub(crate) const NAMES: [&str; 2 * PORT] = [
    "PIO0_0", "PIO0_1", "PIO0_2", "PIO0_3", "PIO0_4", "PIO0_5", "PIO0_6", "PIO0_7", "PIO0_8",
    "PIO0_9", "PIO0_10", "PIO0_11", "PIO0_12", "PIO0_13", "PIO0_14", "PIO0_15", "PIO0_16",
    "PIO0_17", "PIO0_18", "PIO0_19", "PIO0_20", "PIO0_21", "PIO0_22", "PIO0_23", "PIO0_24",
    "PIO0_25", "PIO0_26", "PIO0_27", "PIO0_28", "PIO0_29", "PIO0_30", "PIO0_31", "PIO1_0",
    "PIO1_1", "PIO1_2", "PIO1_3", "PIO1_4", "PIO1_5", "PIO1_6", "PIO1_7", "PIO1_8", "PIO1_9",
    "PIO1_10", "PIO1_11", "PIO1_12", "PIO1_13", "PIO1_14", "PIO1_15", "PIO1_16", "PIO1_17",
    "PIO1_18", "PIO1_19", "PIO1_20", "PIO1_21", "PIO1_22", "PIO1_23", "PIO1_24", "PIO1_25",
    "PIO1_26", "PIO1_27", "PIO1_28", "PIO1_29", "PIO1_30", "PIO1_31",
];

/// The register of a pin (tables 334, 335 and 337).
const FUNC: u32 = 0xF;
const MODE_AT: u32 = 4;
const MODE: u32 = 3 << MODE_AT;
const SLEW: u32 = 1 << 6;
const INVERT: u32 = 1 << 7;
const DIGIMODE: u32 = 1 << 8;
const OD: u32 = 1 << 9;
/// Of a pin without an analog input: "ASW register field exists but writing in
/// it has no effect on the pin" (section 15.4.1).
const ASW: u32 = 1 << 10;
const BITS: u32 = FUNC | MODE | SLEW | INVERT | DIGIMODE | OD | ASW;
/// Those that PIO0_13 and PIO0_14 have besides.
const SSEL: u32 = 1 << 11;
const FILTEROFF: u32 = 1 << 12;
const ECS: u32 = 1 << 13;
const EGP: u32 = 1 << 14;
const I2CFILTER: u32 = 1 << 15;
const I2C_BITS: u32 = SSEL | FILTEROFF | ECS | EGP | I2CFILTER;

/// The function of SWCLK and SWDIO, on PIO0_11 and PIO0_12. No debugger drives
/// them here.
const SWD: u32 = 6;

/// Whether the pin `pin` is one of the two for I2C.
const fn is_i2c(pin: usize) -> bool {
    matches!(pin, 13 | 14)
}

/// The register of `pin` after reset (table 333).
pub(crate) const fn iocon_reset(pin: usize) -> u32 {
    match pin {
        2 => 0x0110,
        5 => 0x0120,
        11 => 0x0116,
        12 => 0x0126,
        13 | 14 => 0x5000,
        _ => 0,
    }
}

/// What a pin of the package is connected to.
#[derive(Clone, Copy)]
struct Pad {
    net: NetId,
    /// It reads the pin also while the digital input is off.
    input: InputId,
    driver: DriverId,
}

#[derive(Clone, Copy)]
pub(crate) struct Pin {
    /// The package may not have the pin.
    pad: Option<Pad>,
    /// Its register in IOCON.
    pub iocon: u32,
    /// The pin's direction and output bit in the GPIO.
    pub dir: bool,
    pub out: bool,
}

impl Pin {
    fn has_function(&self, function: u32) -> bool {
        self.iocon & FUNC == function
    }

    pub fn is_bonded(&self) -> bool {
        self.pad.is_some()
    }

    /// The net of the pin and what reads it, if the package has the pin.
    pub fn input(&self) -> Option<(NetId, InputId)> {
        self.pad.map(|pad| (pad.net, pad.input))
    }

    /// Whether the pin has its digital input on.
    fn is_digital(&self) -> bool {
        self.iocon & DIGIMODE != 0
    }

    /// Whether the peripherals see the pin as high while it reads as `level`.
    /// One whose digital input is off is low.
    pub fn takes(&self, level: Level) -> bool {
        self.is_digital() && (level == Level::High) != (self.iocon & INVERT != 0)
    }

    /// Whether they see it as high at `time`.
    pub fn level_at(&self, time: Time, cx: &BusCx) -> bool {
        self.pad.is_some_and(|pad| self.takes(cx.nets.reading_at(pad.input, time)))
    }

    /// The finding if a program relies on the level that the pin has at `time`,
    /// by `by`, and its digital input is off or its level is not clear.
    fn doubt(&self, time: Time, by: &'static str, cx: &BusCx) -> Option<Finding<()>> {
        let pad = self.pad?;
        if !self.is_digital() {
            let kind = FindingKind::InputDisabled;
            return Some(Finding { kind, net: Some(pad.net), time, by, component: () });
        }
        Finding::unclear_input(cx.nets.reading_at(pad.input, time), pad.net, time, by)
    }

    /// What the chip does to the pin `number`, which this is.
    fn drive(&self, number: usize) -> Drive {
        let pull = match (self.iocon & MODE) >> MODE_AT {
            1 => Drive::PullDown,
            2 => Drive::PullUp,
            _ => Drive::HighZ,
        };
        let open_drain = self.iocon & OD != 0 || is_i2c(number) && self.iocon & EGP == 0;
        match (self.dir && self.has_function(0), self.out) {
            (true, false) => Drive::Low,
            (true, true) if !open_drain => Drive::High,
            _ => pull,
        }
    }
}

/// Whether the model has what `value` asks for in the register of `pin`.
fn iocon_check(pin: usize, value: u32) -> Result<(), Refused> {
    let refused = |what| Err(Refused::Unmodelled(what));
    let bits = if is_i2c(pin) { BITS | I2C_BITS } else { BITS };
    if value & !bits != 0 {
        return refused("setting a reserved bit");
    }
    if !(value & FUNC == 0 || value & FUNC == SWD && matches!(pin, 11 | 12)) {
        return refused("a function of a pin other than the GPIO");
    }
    if value & MODE == MODE {
        return refused("the repeater mode of a pin");
    }
    if value & (INVERT | DIGIMODE) == INVERT {
        return refused("INVERT of a pin whose digital input is off (DIGIMODE)");
    }
    if is_i2c(pin) && value & EGP == 0 && value & (SSEL | ECS | MODE) != 0 {
        return refused("a pull, a pull-up current source or 1.8 V signalling in I2C mode");
    }
    Ok(())
}

/// The pins, and the MASK registers of the two ports.
#[derive(Clone)]
pub(crate) struct Pads {
    pins: Vec<Pin>,
    pub mask: [u32; 2],
}

impl Pads {
    /// The pins of a chip whose package has the pads with `nets`, which read by
    /// `thresholds` and drive as `drivers` say, as after reset.
    pub fn new(
        sim: &mut sim::Builder,
        rails: Rails,
        nets: &BTreeMap<&str, NetId>,
        thresholds: &[(f64, Thresholds)],
        drivers: &PadDrivers,
    ) -> Pads {
        let pin = |(number, name): (usize, &str)| {
            let now = sim.now();
            let pad = nets.get(name).map(|&net| {
                let input = sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now);
                Pad { net, input, driver: sim.driver_add(net, drivers.of(name)) }
            });
            let pin = Pin { pad, iocon: iocon_reset(number), dir: false, out: false };
            if let Some(pad) = pad {
                sim.nets_mut().drive(pad.driver, pin.drive(number), now);
            }
            pin
        };
        Pads { pins: NAMES.into_iter().enumerate().map(pin).collect(), mask: [0; 2] }
    }

    /// The pin with the number `pin`, counted through both ports.
    pub fn pin(&self, pin: usize) -> &Pin {
        &self.pins[pin]
    }

    /// The pins of `port`.
    pub fn port(&self, port: usize) -> &[Pin] {
        &self.pins[port * PORT..][..PORT]
    }
}

/// Change `pin`, and have the chip drive it as it says from the time being
/// processed.
pub(crate) fn pin_change(cx: &mut BusCx, pin: usize, change: impl FnOnce(&mut Pin)) {
    let state = &mut cx.shared_mut::<Shared>().pads.pins[pin];
    let before = state.drive(pin);
    change(state);
    let (after, pad) = (state.drive(pin), state.pad);
    if let Some(pad) = pad
        && before != after
    {
        cx.drive(pad.driver, after);
    }
}

/// Drive all pins as they say, after a reset of the chip has put them back.
pub(crate) fn pins_reset(cx: &mut BusCx) {
    for number in 0..NAMES.len() {
        let pin = *cx.shared::<Shared>().pads.pin(number);
        if let Some(pad) = pin.pad {
            cx.drive(pad.driver, pin.drive(number));
        }
    }
}

/// Have the register of `pin` in IOCON be `value`.
pub(crate) fn iocon_write(cx: &mut BusCx, pin: usize, value: u32) -> Result<(), Refused> {
    iocon_check(pin, value)?;
    pin_change(cx, pin, |pin| pin.iocon = value);
    Ok(())
}

/// Reset the GPIO's registers of `port`.
pub(crate) fn port_reset(cx: &mut BusCx, port: usize) {
    for pin in port * PORT..(port + 1) * PORT {
        pin_change(cx, pin, |pin| (pin.dir, pin.out) = (false, false));
    }
    cx.shared_mut::<Shared>().pads.mask[port] = 0;
}

/// Whether the digital input of `pin` is high, for `by`. A level that is not
/// clear is a finding.
///
/// One that is off reads as 0. That is a finding if it is asked for `alone`,
/// and not with the rest of its port. So is a floating pin that nothing on the
/// board is connected to.
pub(crate) fn pin_read(cx: &mut BusCx, number: usize, by: &'static str, alone: bool) -> bool {
    let pin = *cx.shared::<Shared>().pads.pin(number);
    let time = cx.time();
    // Those that are of no interest in a read of the whole port.
    let is_other = |pad: Pad| {
        let floats = cx.nets.reading_at(pad.input, time) == Level::Floating;
        !pin.is_digital() || floats && cx.nets.component_count(pad.net) <= 1
    };
    if let Some(finding) = pin.doubt(time, by, cx)
        && (alone || !pin.pad.is_some_and(is_other))
    {
        cx.report(finding);
    }
    pin.level_at(time, cx)
}

/// The pins whose levels a peripheral that watches them has no clear answer
/// from.
#[derive(Default)]
pub(crate) struct Doubts(Vec<usize>);

impl Doubts {
    /// Report those among `pins`, by their numbers, that are newly so for `by`.
    pub fn report(&mut self, pins: &[usize], by: &'static str, cx: &mut BusCx) {
        let time = cx.moment();
        let mut doubts = Vec::new();
        for &number in pins {
            let Some(finding) = cx.shared::<Shared>().pads.pin(number).doubt(time, by, cx) else {
                continue;
            };
            if !self.0.contains(&number) {
                cx.report(finding);
            }
            doubts.push(number);
        }
        self.0 = doubts;
    }
}
