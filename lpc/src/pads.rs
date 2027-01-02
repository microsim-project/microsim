//! The pins of the ports 0 and 1, which the peripherals share.
//!
//! UM11126 rev 2.8 chapter 15. A pin's register in IOCON selects its function
//! and configures its pull, its output and its digital input. With the GPIO as
//! its function, the pin is driven as DIR and the output bit of its port say,
//! and with the secure GPIO as the registers of that one say.
//! The pins are in the chip's shared state.
//!
//! With a line of a Flexcomm interface, a timer or the PLU as its function, the
//! pin follows two nets inside the chip, a [`Line`]: the peripheral drives the
//! one that the pin does what, and reads the pin from the other. IOCON passes
//! the levels on. "Match Output functionality can be selected on a number of
//! pins in parallel" (table 537).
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
//! and pulses as short as 50 ns pass. The analog switch, ASW, connects a pin to
//! the ADC or the comparator while the pin's digital input is off. On revision
//! 0A it is closed on some pins with ASW clear (table 337).
//!
//! Not modelled, and faults: the other functions, another line on two pins at
//! once, as the manual does not say which of them it is read from, repeater
//! mode, the pull-up current source and the 1.8 V signalling of I2C mode, pulls
//! in I2C mode, and an inverted input that is off.
// TODO: measure on hardware whether PIO0_13 drives high with EGP set, what an
// inverted input reads as while it is off, and how old the level is that a
// read returns. Here it is that at the start of the reading cycle.
// TODO: erratum GPIO.1 (ES_LPC55S6x rev 2.9 section 3.16), a low pulse of about
// 200 us on four pins of revision 0A as the supply comes up, has no model.

use std::collections::BTreeMap;

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{
    Drive, DriverId, Electrical, InputId, Level, NetId, Nets, Rails, Thresholds,
};
use microsim_core::{Finding, FindingKind, sim};
use microsim_desc::{Chip, PadDrivers};

use crate::Shared;
use crate::bus::Refused;
use crate::clocks::TIMERS;

/// The pins of a port.
pub(crate) const PORT: usize = 32;

/// The ports as the GPIO and then the secure GPIO have them. The latter has
/// port 0 again.
pub(crate) const PORTS: usize = 3;
/// The one of the secure GPIO.
pub(crate) const SECURE_PORT: usize = 2;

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

/// The function of the pins of port 0 for the secure GPIO (table 342).
const SECURE_GPIO: u32 = 10;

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

/// The Flexcomm interfaces, of which the last is the high-speed SPI.
pub(crate) const INTERFACES: usize = 9;
pub(crate) const HIGH_SPEED: usize = 8;

/// The lines of a Flexcomm interface (table 597), as the description of its
/// kind names them.
pub(crate) const LINES: [&str; 7] =
    ["SCK", "RXD_SDA_MOSI", "TXD_SCL_MISO", "CTS_SDA_SSEL0", "RTS_SCL_SSEL1", "SSEL2", "SSEL3"];
/// Their numbers, as the USART and the SPI call them. SSEL0 is the first slave
/// select, with the others behind it.
pub(crate) const RXD: usize = 1;
pub(crate) const TXD: usize = 2;
pub(crate) const CTS: usize = 3;
pub(crate) const RTS: usize = 4;
pub(crate) const SCK: usize = 0;
pub(crate) const MOSI: usize = 1;
pub(crate) const MISO: usize = 2;
pub(crate) const SSEL0: usize = 3;

/// The match outputs of a CTIMER.
pub(crate) const MATCHES: usize = 4;
/// The inputs CT_INP0 to CT_INP16, of which INPUTMUX has the CTIMERs take some.
pub(crate) const CAPTURES: usize = 17;

/// The inputs UTICK_CAP0 to UTICK_CAP3.
const TICK_CAPTURES: usize = 4;

/// The inputs SCT_GPI0 to SCT_GPI7, of which INPUTMUX has the SCTimer take
/// some, and the outputs of the SCTimer.
pub(crate) const SCT_PINS: usize = 8;
pub(crate) const SCT_OUTPUTS: usize = 10;

/// The primary inputs and outputs of the PLU.
pub(crate) const PLU_INPUTS: usize = 6;
pub(crate) const PLU_OUTPUTS: usize = 8;

/// A line of a Flexcomm interface, a timer or the PLU, by its number among all
/// of them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct LineId(u8);

const FIRST_MATCH: usize = INTERFACES * LINES.len();
const FIRST_CAPTURE: usize = FIRST_MATCH + TIMERS * MATCHES;
const FIRST_TICK_CAPTURE: usize = FIRST_CAPTURE + CAPTURES;
const COMPARATOR: usize = FIRST_TICK_CAPTURE + TICK_CAPTURES;
const FIRST_PLU_OUTPUT: usize = COMPARATOR + 1;
const FIRST_PLU_INPUT: usize = FIRST_PLU_OUTPUT + PLU_OUTPUTS;
const PLU_CLKIN: usize = FIRST_PLU_INPUT + PLU_INPUTS;
const USB0_VBUS: usize = PLU_CLKIN + 1;
const FIRST_SCT_OUTPUT: usize = USB0_VBUS + 1;
const FIRST_SCT_PIN: usize = FIRST_SCT_OUTPUT + SCT_OUTPUTS;
const LINE_COUNT: usize = FIRST_SCT_PIN + SCT_PINS;

impl LineId {
    /// CMP0_OUT, the output of the comparator.
    pub const COMPARATOR: LineId = LineId(COMPARATOR as u8);
    /// The clock of the PLU's flip-flops.
    pub const PLU_CLKIN: LineId = LineId(PLU_CLKIN as u8);
    /// Where the USB sees the supply of its host.
    pub const USB0_VBUS: LineId = LineId(USB0_VBUS as u8);

    /// The line `line` of [`LINES`] of the interface `interface`.
    pub fn flexcomm(interface: usize, line: usize) -> LineId {
        LineId((interface * LINES.len() + line) as u8)
    }

    /// The output MAT`channel` of the CTIMER `timer`.
    pub fn matching(timer: usize, channel: usize) -> LineId {
        LineId((FIRST_MATCH + timer * MATCHES + channel) as u8)
    }

    /// CT_INP`input`.
    pub fn capture(input: usize) -> LineId {
        LineId((FIRST_CAPTURE + input) as u8)
    }

    /// UTICK_CAP`input`.
    pub const fn tick_capture(input: usize) -> LineId {
        LineId((FIRST_TICK_CAPTURE + input) as u8)
    }

    /// PLU_OUT`output`.
    pub fn plu_output(output: usize) -> LineId {
        LineId((FIRST_PLU_OUTPUT + output) as u8)
    }

    /// PLU_IN`input`.
    pub fn plu_input(input: usize) -> LineId {
        LineId((FIRST_PLU_INPUT + input) as u8)
    }

    /// SCT0_OUT`output`.
    pub fn sct_output(output: usize) -> LineId {
        LineId((FIRST_SCT_OUTPUT + output) as u8)
    }

    /// SCT_GPI`pin`.
    pub fn sct_pin(pin: usize) -> LineId {
        LineId((FIRST_SCT_PIN + pin) as u8)
    }

    fn name(self) -> String {
        let number = usize::from(self.0);
        match number {
            ..FIRST_MATCH => {
                format!("FLEXCOMM{}_{}", number / LINES.len(), LINES[number % LINES.len()])
            }
            FIRST_MATCH..FIRST_CAPTURE => {
                let matching = number - FIRST_MATCH;
                format!("CTIMER{}_MAT{}", matching / MATCHES, matching % MATCHES)
            }
            FIRST_CAPTURE..FIRST_TICK_CAPTURE => format!("CT_INP{}", number - FIRST_CAPTURE),
            COMPARATOR => "CMP0_OUT".into(),
            FIRST_PLU_OUTPUT..FIRST_PLU_INPUT => format!("PLU_OUT{}", number - FIRST_PLU_OUTPUT),
            FIRST_PLU_INPUT..PLU_CLKIN => format!("PLU_IN{}", number - FIRST_PLU_INPUT),
            PLU_CLKIN => "PLU_CLKIN".into(),
            USB0_VBUS => "USB0_VBUS".into(),
            FIRST_SCT_OUTPUT..FIRST_SCT_PIN => format!("SCT0_OUT{}", number - FIRST_SCT_OUTPUT),
            FIRST_SCT_PIN.. => format!("SCT_GPI{}", number - FIRST_SCT_PIN),
            _ => format!("UTICK_CAP{}", number - FIRST_TICK_CAPTURE),
        }
    }

    /// Whether it is only driven, and so can be on many pins.
    fn is_output(self) -> bool {
        matches!(
            usize::from(self.0),
            FIRST_MATCH..FIRST_CAPTURE
                | COMPARATOR
                | FIRST_PLU_OUTPUT..FIRST_PLU_INPUT
                | FIRST_SCT_OUTPUT..FIRST_SCT_PIN
        )
    }

    /// The one that a chip's description has as `signal` of `peripheral`.
    fn of(peripheral: &str, signal: &str) -> Option<LineId> {
        let number = |name: &str, prefix: &str, count: usize| {
            let number = name.strip_prefix(prefix)?.parse().ok();
            number.filter(|&number| number < count)
        };
        if let Some(interface) = number(peripheral, "FLEXCOMM", INTERFACES) {
            let line = LINES.iter().position(|&line| line == signal)?;
            return Some(LineId::flexcomm(interface, line));
        }
        if let Some(timer) = number(peripheral, "CTIMER", TIMERS) {
            return Some(LineId::matching(timer, number(signal, "MAT", MATCHES)?));
        }
        if peripheral == "UTICK0" {
            return number(signal, "CAP", TICK_CAPTURES).map(LineId::tick_capture);
        }
        if (peripheral, signal) == ("PMC", "CMP0_OUT") {
            return Some(LineId::COMPARATOR);
        }
        if (peripheral, signal) == ("USB0", "VBUS") {
            return Some(LineId::USB0_VBUS);
        }
        if peripheral == "PLU" {
            let output = number(signal, "OUT", PLU_OUTPUTS).map(LineId::plu_output);
            let input = || number(signal, "IN", PLU_INPUTS).map(LineId::plu_input);
            let clock = || (signal == "CLKIN").then_some(LineId::PLU_CLKIN);
            return output.or_else(input).or_else(clock);
        }
        if peripheral == "SCT0" {
            return number(signal, "OUT", SCT_OUTPUTS).map(LineId::sct_output);
        }
        if peripheral != "INPUTMUX" {
            return None;
        }
        let capture = number(signal, "CT_INP", CAPTURES).map(LineId::capture);
        capture.or_else(|| number(signal, "SCT_GPI", SCT_PINS).map(LineId::sct_pin))
    }
}

/// A line of a Flexcomm interface or a timer, as nets inside the chip between
/// it and the pin that has the line as its function.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Line {
    /// What the peripheral drives. The pin follows it.
    pub out: (NetId, DriverId),
    /// What it reads: low or high as the pin is, unknown while the pin's level
    /// is not clear or its digital input is off, and floating without a pin.
    pub input: (NetId, DriverId),
}

impl Line {
    /// What a timer reads as its input, if this is the line `id`: the pin, or
    /// the output itself.
    pub fn source(&self, id: LineId) -> NetId {
        if id.is_output() { self.out.0 } else { self.input.0 }
    }
}

/// All lines.
#[derive(Clone, Copy)]
pub(crate) struct Lines([Line; LINE_COUNT]);

impl Lines {
    /// New nets for the lines. The outputs are low, and nothing is on the
    /// others.
    pub fn new(sim: &mut sim::Builder) -> Lines {
        Lines(std::array::from_fn(|number| {
            let mut net = |way| {
                let net = sim.net_add(format!("{}_{way}", LineId(number as u8).name()));
                (net, sim.driver_add(net, Electrical::PLACEHOLDER))
            };
            let line = Line { out: net("OUT"), input: net("IN") };
            if LineId(number as u8).is_output() {
                sim.drive(line.out.1, Drive::Low);
            }
            line
        }))
    }

    pub fn line(&self, id: LineId) -> Line {
        self.0[usize::from(id.0)]
    }

    /// Those of the Flexcomm interface `interface`.
    pub fn of_flexcomm(&self, interface: usize) -> [Line; LINES.len()] {
        std::array::from_fn(|line| self.line(LineId::flexcomm(interface, line)))
    }
}

/// The pins that can have the lines, by their numbers and the number of the
/// function.
type Functions = BTreeMap<(usize, u32), LineId>;

/// What `chip`'s description has of them.
fn functions(chip: &Chip) -> Result<Functions, String> {
    let mut functions = BTreeMap::new();
    for pad in &chip.pads {
        let Some(pin) = NAMES.iter().position(|&name| name == pad.name) else { continue };
        for function in &pad.functions {
            let (Some(af), Some(peripheral)) = (function.af, &function.peripheral) else {
                return Err(format!("its {} has a function without a number", pad.name));
            };
            let id = LineId::of(peripheral, &function.signal).filter(|_| pad.checked);
            let id = id.ok_or_else(|| {
                let signal = &function.signal;
                format!("its {} has no checked line {signal} of {peripheral}", pad.name)
            })?;
            functions.insert((pin, af.into()), id);
        }
    }
    Ok(functions)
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
    /// The line that is its function, if one is.
    line: Option<LineId>,
    /// What the GPIO and the secure GPIO have it do.
    pub io: [Output; 2],
}

/// The direction and the output bit of a pin.
#[derive(Clone, Copy, Default)]
pub(crate) struct Output {
    pub dir: bool,
    pub out: bool,
}

impl Pin {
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

    /// What the chip does to the pin `number`, which this is, by `lines`.
    fn drive(&self, number: usize, lines: &Lines, nets: &Nets) -> Drive {
        let pull = match (self.iocon & MODE) >> MODE_AT {
            1 => Drive::PullDown,
            2 => Drive::PullUp,
            _ => Drive::HighZ,
        };
        let open_drain = self.iocon & OD != 0 || is_i2c(number) && self.iocon & EGP == 0;
        let io = match self.iocon & FUNC {
            0 => self.io[0],
            SECURE_GPIO => self.io[1],
            _ => Output::default(),
        };
        let level = match self.line {
            Some(id) => nets.level(lines.line(id).out.0),
            None if io.dir && io.out => Level::High,
            None if io.dir => Level::Low,
            None => Level::Floating,
        };
        match level {
            Level::Low => Drive::Low,
            Level::High if !open_drain => Drive::High,
            Level::High | Level::Floating => pull,
            Level::Unknown | Level::Conflict => Drive::Unknown,
        }
    }

    /// What its line reads from it.
    fn passes(&self, nets: &Nets) -> Drive {
        let Some(pad) = self.pad.filter(|_| self.is_digital()) else { return Drive::Unknown };
        match nets.reading(pad.input) {
            level @ (Level::Low | Level::High) if self.takes(level) => Drive::High,
            Level::Low | Level::High => Drive::Low,
            _ => Drive::Unknown,
        }
    }
}

/// Whether the model has what `value` asks for in the register of `pin`, which
/// has a line as that function if `is_line`.
fn iocon_check(pin: usize, value: u32, is_line: bool) -> Result<(), Refused> {
    let refused = |what| Err(Refused::Unmodelled(what));
    let bits = if is_i2c(pin) { BITS | I2C_BITS } else { BITS };
    if value & !bits != 0 {
        return refused("setting a reserved bit");
    }
    let is_modelled = match value & FUNC {
        0 => true,
        SECURE_GPIO => pin < PORT,
        SWD => matches!(pin, 11 | 12),
        _ => false,
    };
    if !(is_line || is_modelled) {
        return refused("a function of a pin without a model");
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

/// The pins, and the MASK registers of the [`PORTS`].
#[derive(Clone)]
pub(crate) struct Pads {
    pins: Vec<Pin>,
    pub mask: [u32; PORTS],
    lines: Lines,
    functions: Functions,
    /// The pins that have a line, by their numbers.
    on_lines: Vec<usize>,
    /// See [`Silicon::inverted_switches`](crate::syscon::Silicon).
    pub inverted_switches: &'static [usize],
}

impl Pads {
    /// The pins of `chip`, whose package has the pads with `nets`, which read
    /// by `thresholds` and drive as `drivers` say, as after reset, and can have
    /// `lines`.
    pub fn new(
        sim: &mut sim::Builder,
        chip: &Chip,
        lines: Lines,
        nets: &BTreeMap<&str, NetId>,
        (rails, thresholds): (Rails, &[(f64, Thresholds)]),
        drivers: &PadDrivers,
    ) -> Result<Pads, String> {
        let pin = |(number, name): (usize, &str)| {
            let now = sim.now();
            let pad = nets.get(name).map(|&net| {
                let input = sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now);
                Pad { net, input, driver: sim.driver_add(net, drivers.of(name)) }
            });
            let iocon = iocon_reset(number);
            let pin = Pin { pad, iocon, line: None, io: [Output::default(); 2] };
            if let Some(pad) = pad {
                let drive = pin.drive(number, &lines, sim.nets_mut());
                sim.nets_mut().drive(pad.driver, drive, now);
            }
            pin
        };
        let pins = NAMES.into_iter().enumerate().map(pin).collect();
        let (functions, on_lines) = (functions(chip)?, Vec::new());
        Ok(Pads { pins, mask: [0; PORTS], lines, functions, on_lines, inverted_switches: &[] })
    }

    /// The pin with the number `pin`, counted through both ports.
    pub fn pin(&self, pin: usize) -> &Pin {
        &self.pins[pin]
    }

    /// The pins of `port` of the GPIO.
    pub fn port(&self, port: usize) -> &[Pin] {
        &self.pins[port * PORT..][..PORT]
    }

    pub fn line(&self, id: LineId) -> Line {
        self.lines.line(id)
    }

    /// Whether a pin has the line `id`.
    pub fn has_pin(&self, id: LineId) -> bool {
        self.on_lines.iter().any(|&pin| self.pins[pin].line == Some(id))
    }

    /// Change `pin`. Returns how the chip drives it from now on, if that is not
    /// as before.
    fn change(
        &mut self,
        pin: usize,
        nets: &Nets,
        change: impl FnOnce(&mut Pin),
    ) -> Option<(DriverId, Drive)> {
        let state = &mut self.pins[pin];
        let before = state.drive(pin, &self.lines, nets);
        change(state);
        let after = state.drive(pin, &self.lines, nets);
        state.pad.filter(|_| before != after).map(|pad| (pad.driver, after))
    }

    /// The nets that a pin with a line, and the line, follow.
    pub fn line_nets(&self) -> impl Iterator<Item = NetId> {
        let nets = self.on_lines.iter().filter_map(|&number| {
            let pin = self.pins[number];
            Some([self.lines.line(pin.line?).out.0, pin.pad?.net])
        });
        nets.flatten()
    }
}

/// Change `pin`, and have the chip drive it as it says from the time being
/// processed.
fn pin_change(cx: &mut BusCx, pin: usize, change: impl FnOnce(&mut Pin)) {
    let nets = cx.nets;
    if let Some((driver, drive)) = cx.shared_mut::<Shared>().pads.change(pin, nets, change) {
        cx.drive(driver, drive);
    }
}

/// Change what the GPIO or the secure GPIO, by its place in [`Pin::io`], has
/// `pin` do.
///
/// No peripheral is polled for it: what they do goes by the register in IOCON
/// and by the net.
pub(crate) fn output_change(
    cx: &mut BusCx,
    pin: usize,
    io: usize,
    change: impl FnOnce(&mut Output),
) {
    let nets = cx.nets;
    let pads = &mut cx.shared_mut_unpolled::<Shared>().pads;
    if let Some((driver, drive)) = pads.change(pin, nets, |pin| change(&mut pin.io[io])) {
        cx.drive(driver, drive);
    }
}

/// Drive all pins as they say, after a reset of the chip has put them back. No
/// line has a pin then.
pub(crate) fn pins_reset(cx: &mut BusCx) {
    let nets = cx.nets;
    for number in 0..NAMES.len() {
        let pads = &cx.shared::<Shared>().pads;
        let pin = *pads.pin(number);
        if let Some(pad) = pin.pad {
            let drive = pin.drive(number, &pads.lines, nets);
            cx.drive(pad.driver, drive);
        }
    }
    let lines = cx.shared::<Shared>().pads.lines;
    for line in lines.0 {
        cx.drive(line.input.1, Drive::HighZ);
    }
}

/// The wake-up pins 0 to 3, by their numbers through both ports (data sheet
/// table 3): PIO1_1, PIO0_28, PIO1_18 and PIO1_30.
pub(crate) const WAKE_UP: [usize; 4] = [33, 28, 50, 62];

/// Let go of all pins, as in deep power-down mode, but have `pulls` on the
/// [`WAKE_UP`] ones.
pub(crate) fn pins_power_down(cx: &mut BusCx, pulls: [Drive; WAKE_UP.len()]) {
    for number in 0..NAMES.len() {
        if let Some(pad) = cx.shared::<Shared>().pads.pin(number).pad {
            let wake_up = WAKE_UP.iter().position(|&pin| pin == number);
            cx.drive(pad.driver, wake_up.map_or(Drive::HighZ, |n| pulls[n]));
        }
    }
}

/// Have the pins with a line and the lines follow each other, at the time that
/// one changes.
pub(crate) fn lines_pass(cx: &mut BusCx) {
    let nets = cx.nets;
    let pads = &cx.shared::<Shared>().pads;
    let mut changes = Vec::new();
    for &number in &pads.on_lines {
        let pin = &pads.pins[number];
        let (Some(id), Some(pad)) = (pin.line, pin.pad) else { continue };
        let input = pads.lines.line(id).input.1;
        let passed = (!id.is_output()).then(|| (input, pin.passes(nets)));
        let drives = [Some((pad.driver, pin.drive(number, &pads.lines, nets))), passed];
        let drives = drives.into_iter().flatten();
        changes.extend(drives.filter(|&(driver, drive)| nets.drive_of(driver) != drive));
    }
    for (driver, drive) in changes {
        cx.pass_on(driver, drive);
    }
}

/// The net of the pin `number`, and whether that is connected to the analog
/// input that the pin has.
pub(crate) fn analog_net(cx: &BusCx, number: usize) -> Result<(NetId, bool), &'static str> {
    let pads = &cx.shared::<Shared>().pads;
    let pin = pads.pins[number];
    let pad = pin.pad.ok_or("an analog input that the package does not have")?;
    let is_closed = (pin.iocon & ASW != 0) != pads.inverted_switches.contains(&number);
    Ok((pad.net, is_closed && !pin.is_digital()))
}

/// Report what is unclear about the pin that has the line `id`, for `by`, which
/// reads it.
pub(crate) fn line_doubt(cx: &mut BusCx, id: LineId, by: &'static str) {
    let pads = &cx.shared::<Shared>().pads;
    let pin = pads.on_lines.iter().map(|&pin| pads.pins[pin]).find(|pin| pin.line == Some(id));
    let time = cx.moment();
    if let Some(finding) = pin.and_then(|pin| pin.doubt(time, by, cx)) {
        cx.report(finding);
    }
}

/// Have the register of `pin` in IOCON be `value`.
pub(crate) fn iocon_write(cx: &mut BusCx, pin: usize, value: u32) -> Result<(), Refused> {
    let pads = &cx.shared::<Shared>().pads;
    let new = pads.functions.get(&(pin, value & FUNC)).copied();
    iocon_check(pin, value, new.is_some())?;
    let old = pads.pins[pin].line;
    let new_read = new.filter(|id| !id.is_output());
    if new_read.is_some() && pads.on_lines.iter().any(|&on| on != pin && pads.pins[on].line == new)
    {
        return Err(Refused::Unmodelled(
            "an input or a line of a Flexcomm interface on two pins at once",
        ));
    }
    line_change(cx, pin, old, new);
    pin_change(cx, pin, |pin| (pin.iocon, pin.line) = (value, new));
    Ok(())
}

/// Have the line `new` be on `pin` instead of `old`.
fn line_change(cx: &mut BusCx, pin: usize, old: Option<LineId>, new: Option<LineId>) {
    if new == old {
        return;
    }
    let pads = &mut cx.shared_mut::<Shared>().pads;
    pads.on_lines.retain(|&on| on != pin);
    pads.on_lines.extend(new.map(|_| pin));
    if let Some(old) = old {
        let input = pads.lines.line(old).input.1;
        cx.drive(input, Drive::HighZ);
    }
}

/// Reset the register of `pin` in IOCON.
pub(crate) fn iocon_clear(cx: &mut BusCx, pin: usize) {
    let old = cx.shared::<Shared>().pads.pins[pin].line;
    line_change(cx, pin, old, None);
    pin_change(cx, pin, |state| (state.iocon, state.line) = (iocon_reset(pin), None));
}

/// Reset the registers of `port`, one of the [`PORTS`].
pub(crate) fn port_reset(cx: &mut BusCx, port: usize) {
    let (first, io) = (port % 2 * PORT, port / 2);
    for pin in first..first + PORT {
        output_change(cx, pin, io, |output| *output = Output::default());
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
