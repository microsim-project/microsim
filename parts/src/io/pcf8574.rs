//! The PCF8574 and PCF8574A: 8-bit I/O expanders on I²C.
//!
//! Written from NXP's data sheet PCF8574_PCF8574A rev 5. The two differ
//! only in the fixed part of their address, `0100` or `0111`, which the
//! levels of A2, A1 and A0 follow (section 7.1.1). The address pins have
//! no pull-ups and must be held high or low (section 7.1): one that floats
//! is a finding, and since nobody knows whether the chip answers then,
//! the run stops with [`ComponentFault::Undefined`].
//!
//! The chip has no registers but the port (section 8). Each byte written
//! to it sets P7 to P0, and each byte read from it gives their levels.
//!
//! # Quasi-bidirectional pins
//!
//! Each pin is pulled high by a weak current source and pulled low by a
//! strong transistor when a 0 is written to it (section 8.1). Firmware
//! uses a pin as an input by writing a 1 to it. A read gives the level on
//! the pin, so a pin written 0 reads 0 whatever drives it. Something that
//! drives such a pin high is a short circuit, which section 8.1 warns
//! "could potentially damage the part". At power-on, every pin is pulled
//! high (section 8.4).
//!
//! Writing a 1 also turns on an "accelerator", a stronger pull-up, for the
//! high time of the acknowledge clock (section 8.1). It only speeds up the
//! rising edge, and is weak enough not to fight a pin held low. Nets here
//! have no rising edges to speed up, so the model leaves it out: a pin
//! written 1 is the weak pull-up from the start.
//!
//! # When the port changes
//!
//! Figures 8 and 9 put the chip's "write to port" and "read from port"
//! pulses at the rising edge of an acknowledge clock. The write pulse
//! comes in the acknowledge of each byte written, and the pins follow it
//! within tv(Q). The read pulse comes in the acknowledge of the address
//! of a read, and in each acknowledge from the controller after that. It
//! takes the levels on the pins that the next byte sends. A pin that
//! changes within th(D) of it is a
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding: figure 9
//! shows its new level lost. A transfer cut short by a STOP or START
//! leaves the port as the last write pulse set it.
//!
//! # INT
//!
//! INT is an open-drain output, low while the levels on the pins differ
//! from what the last read pulse took (section 1). That reference is all
//! ones at power-on, so a pin held low then makes INT active (section
//! 8.5). Each read pulse and write pulse resets INT: the reference becomes
//! the pins' levels then. A write's own change to the pins comes after
//! that, and section 8.5 makes any edge on them an interrupt, so the model
//! raises INT for it. INT goes active within tv(INT) of a change on the
//! pins and inactive within trst(INT) of a reset.
//!
//! Section 8.5 says a write "may" reset INT at the acknowledge of its
//! address. Whether it does, nobody says, so from there until a read or
//! write pulse decides it, an active INT is driven to a level nobody
//! knows. A pin whose level is not a plain 0 or 1 leaves INT unknown too,
//! unless another pin already decides it.
//!
//! # Timing
//!
//! [`Timing::MAX`] has the limits of table 10, over the whole supply and
//! temperature range, with each delay at its maximum. The I²C bus runs
//! at up to 100 kHz.
//!
//! # Power
//!
//! Without power, the chip forgets the port and what INT compares it with. The
//! power-on reset sets them when the power returns (section 8.4).

use microsim_core::param::{Limits, Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, NetId};
use microsim_core::sim::{Builder, State, TaskCx, Time, first};
use microsim_core::units::{Resistance, Voltage};
use microsim_core::{ComponentFault, Finding};
use microsim_proto::i2c::{self, Interrupted, Labels, Requirements, Target};

use crate::description::{Column, Description, Supply};
use crate::output::{Loaded, Output, Voltages};

/// P0 to P7, from table 9 and the maximum current of table 7. The pull-up is a
/// current source, of 30 µA to 300 µA into a pin at VSS and 100 µA in
/// section 1. This is the resistance through which that flows from 5 V.
const PORT: Output = Output {
    pull_up: Some(Limits {
        minimum: Some(Resistance::from_ohms(16_667)),
        typical: Some(Resistance::from_ohms(50_000)),
        maximum: Some(Resistance::from_ohms(166_667)),
    }),
    ..Output::new(&[Voltages::low(5_000, Loaded::currents(1_000, 25_000, 10_000))]).at_most(MOST)
};

/// SDA, from table 9 and the maximum current of table 7.
const SDA: Output = Output::new(&[Voltages::low(2_500, Loaded::limit(400, 3_000))]).at_most(MOST);

/// INT, in the same way.
const INT: Output = Output::new(&[Voltages::low(2_500, Loaded::limit(400, 1_600))]).at_most(MOST);

/// The output current of table 7, in milliamperes.
const MOST: u64 = 25;

/// The nets the chip's pins are on, by their names in table 3.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub a0: NetId,
    pub a1: NetId,
    pub a2: NetId,
    pub scl: NetId,
    pub sda: NetId,
    /// INT, active low and open-drain.
    pub int: NetId,
    /// P0 to P7.
    pub p: [NetId; 8],
}

/// Which of the two parts: they answer to different addresses (section
/// 7.1.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Variant {
    /// The PCF8574, at addresses `0100 xxx`, 20h to 27h.
    Pcf8574,
    /// The PCF8574A, at addresses `0111 xxx`, 38h to 3Fh.
    Pcf8574A,
}

impl Variant {
    /// A6 to A3 of the address (figure 6).
    fn fixed(self) -> u8 {
        match self {
            Variant::Pcf8574 => 0b0100,
            Variant::Pcf8574A => 0b0111,
        }
    }

    fn names(self) -> &'static Names {
        match self {
            Variant::Pcf8574 => &PCF8574_NAMES,
            Variant::Pcf8574A => &PCF8574A_NAMES,
        }
    }
}

/// The chip's timing, from table 10.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    pub bus: i2c::Timing,
    /// tv(Q), from the write pulse to the pins valid.
    pub output_valid: Time,
    /// th(D), how long the pins must hold their levels after a read
    /// pulse.
    pub input_hold: Time,
    /// tv(INT), from a change on the pins to INT valid.
    pub interrupt_valid: Time,
    /// trst(INT), from SCL to INT reset.
    pub interrupt_reset: Time,
}

impl Timing {
    /// The limits of table 10, at VDD = 2.5 V to 6 V and −40 °C to 85 °C.
    pub const MAX: Timing = Timing {
        bus: i2c::Timing {
            output_valid: Time::from_ns(3400),
            requirements: Requirements {
                clock_period: Time::from_us(10),
                clock_high: Time::from_us(4),
                clock_low: Time::from_ns(4700),
                start_hold: Time::from_us(4),
                start_setup: Time::from_ns(4700),
                data_setup: Time::from_ns(250),
                stop_setup: Time::from_us(4),
                bus_free: Time::from_ns(4700),
            },
        },
        output_valid: Time::from_us(4),
        input_hold: Time::from_us(4),
        interrupt_valid: Time::from_us(4),
        interrupt_reset: Time::from_us(4),
    };

    /// The delays of `parameters`, for the component that `sim` builds, with
    /// the rest as in [`Timing::MAX`].
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            bus: i2c::Timing { output_valid: time("tVD;DAT"), ..Timing::MAX.bus },
            output_valid: time("tv(Q)"),
            input_hold: Timing::MAX.input_hold,
            interrupt_valid: time("tv(INT)"),
            interrupt_reset: time("trst(INT)"),
        }
    }
}

/// What findings name a variant's pins and requirements by.
struct Names {
    labels: Labels,
    address: [&'static str; 3],
    p: [&'static str; 8],
    input_hold: &'static str,
}

const PCF8574_NAMES: Names = Names {
    labels: Labels {
        scl: "SCL",
        sda: "SDA",
        clock_period: "fSCL, SCL period",
        clock_high: "tHIGH, SCL high",
        clock_low: "tLOW, SCL low",
        start_hold: "tHD;STA, START to SCL falling",
        start_setup: "tSU;STA, SCL rising to START",
        data_setup: "tSU;DAT, SDA to SCL rising",
        stop_setup: "tSU;STO, SCL rising to STOP",
        bus_free: "tBUF, STOP to START",
    },
    address: ["A0", "A1", "A2"],
    p: ["P0", "P1", "P2", "P3", "P4", "P5", "P6", "P7"],
    input_hold: "th(D), read pulse to P changing",
};

const PCF8574A_NAMES: Names = Names {
    labels: Labels {
        scl: "PCF8574A SCL",
        sda: "PCF8574A SDA",
        clock_period: "PCF8574A fSCL, SCL period",
        clock_high: "PCF8574A tHIGH, SCL high",
        clock_low: "PCF8574A tLOW, SCL low",
        start_hold: "PCF8574A tHD;STA, START to SCL falling",
        start_setup: "PCF8574A tSU;STA, SCL rising to START",
        data_setup: "PCF8574A tSU;DAT, SDA to SCL rising",
        stop_setup: "PCF8574A tSU;STO, SCL rising to STOP",
        bus_free: "PCF8574A tBUF, STOP to START",
    },
    address: ["PCF8574A A0", "PCF8574A A1", "PCF8574A A2"],
    p: [
        "PCF8574A P0",
        "PCF8574A P1",
        "PCF8574A P2",
        "PCF8574A P3",
        "PCF8574A P4",
        "PCF8574A P5",
        "PCF8574A P6",
        "PCF8574A P7",
    ],
    input_hold: "PCF8574A th(D), read pulse to P changing",
};

/// The levels of the pins, as bits, and which of them are not a plain 0
/// or 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Levels {
    bits: u8,
    unknown: u8,
}

/// What the chip remembers at power-on: every pin was high (section 8.5).
const POWER_ON: Memory =
    Memory { reference: Some(Levels { bits: 0xFF, unknown: 0 }), read_at: None };

/// What the chip remembers, shared by its tasks.
#[derive(Clone, Copy, Debug)]
struct Memory {
    /// What INT compares the pins with: their levels at the last reset.
    /// `None` while nobody knows whether INT was reset.
    reference: Option<Levels>,
    /// The last read pulse.
    read_at: Option<Time>,
}

/// The chip's pins and memory, shared by its tasks.
#[derive(Clone)]
struct Chip {
    cx: TaskCx,
    names: &'static Names,
    timing: Timing,
    address: [In; 3],
    fixed: u8,
    p_in: [In; 8],
    p_out: [Out; 8],
    int: Out,
    memory: State<Memory>,
}

impl Chip {
    fn levels(&self) -> Levels {
        let mut levels = Levels { bits: 0, unknown: 0 };
        for (bit, input) in self.p_in.iter().enumerate() {
            match input.bit() {
                Some(high) => levels.bits |= u8::from(high) << bit,
                None => levels.unknown |= 1 << bit,
            }
        }
        levels
    }

    /// What drives INT: low while a pin certainly differs from the
    /// reference, released while none can.
    fn interrupt(&self) -> Drive {
        let Some(reference) = self.memory.get(|memory| memory.reference) else {
            return Drive::Unknown;
        };
        let levels = self.levels();
        let unknown = reference.unknown | levels.unknown;
        if (levels.bits ^ reference.bits) & !unknown != 0 {
            Drive::Low
        } else if unknown != 0 {
            Drive::Unknown
        } else {
            Drive::HighZ
        }
    }

    fn interrupt_update(&mut self, delay: Time) {
        let drive = self.interrupt();
        self.int.drive_after(drive, delay);
    }

    /// Reset INT, with the pins' levels now as the reference.
    fn reset_interrupt(&mut self) {
        let levels = self.levels();
        self.memory.with(|memory| memory.reference = Some(levels));
        self.interrupt_update(self.timing.interrupt_reset);
    }

    /// Whether the chip answers to a 7-bit address.
    fn answers_to(&self, address: u8) -> Result<bool, ComponentFault> {
        let mut pins = 0;
        for (bit, input) in self.address.iter().enumerate() {
            let Some(high) = input.sample() else {
                return Err(ComponentFault::Undefined {
                    what: "whether a PCF8574 answers with an address pin that is not a plain 0 \
                           or 1",
                });
            };
            pins |= u8::from(high) << bit;
        }
        Ok(address == self.fixed << 3 | pins)
    }

    /// The write pulse: the port takes `byte` (section 8.2), and INT is
    /// reset (section 8.5).
    fn write(&mut self, byte: u8) {
        for (bit, out) in self.p_out.iter_mut().enumerate() {
            let drive = if byte >> bit & 1 != 0 { Drive::PullUp } else { Drive::Low };
            out.drive_after(drive, self.timing.output_valid);
        }
        self.reset_interrupt();
    }

    /// The read pulse: take the levels on the pins (section 8.3), and
    /// reset INT (section 8.5).
    fn read(&mut self) -> Levels {
        let now = self.cx.now();
        for (input, by) in self.p_in.iter().zip(self.names.p) {
            if let Some(finding) = Finding::unclear_input(input.level(), input.net(), now, by) {
                self.cx.report(finding);
            }
        }
        self.memory.with(|memory| memory.read_at = Some(now));
        self.reset_interrupt();
        self.levels()
    }

    /// The acknowledge of a write's address, which may reset INT (section
    /// 8.5). If INT is active, nobody knows whether it still is.
    fn write_addressed(&mut self) {
        if self.interrupt() != Drive::HighZ {
            self.memory.with(|memory| memory.reference = None);
            self.interrupt_update(self.timing.interrupt_reset);
        }
    }
}

/// Put a PCF8574 or PCF8574A on the board.
pub fn add(sim: &mut Builder, variant: Variant, pins: Pins, timing: Timing) {
    let port = PORT.of(sim);
    let names = variant.names();
    let address = [pins.a0, pins.a1, pins.a2];
    let chip = Chip {
        cx: sim.cx(),
        names,
        timing,
        address: std::array::from_fn(|bit| In::new(sim, address[bit]).named(names.address[bit])),
        fixed: variant.fixed(),
        p_in: std::array::from_fn(|bit| In::new(sim, pins.p[bit]).named(names.p[bit])),
        p_out: pins.p.map(|net| Out::delayed(sim, net, timing.output_valid, &port)),
        int: Out::delayed(sim, pins.int, timing.interrupt_valid, INT.of(sim)),
        memory: sim.state(POWER_ON),
    };
    let bus_pins = i2c::Pins { scl: pins.scl, sda: pins.sda };
    let bus = Target::new(sim, bus_pins, timing.bus, &names.labels, SDA.of(sim));
    let watched = chip.clone();
    sim.powered_spawn(move |cx| {
        let (mut bus, mut chip) = (bus.clone(), chip.clone());
        async move {
            loop {
                bus.start().await;
                if let Err(fault) = transfer(&mut bus, &mut chip).await {
                    cx.fault(fault);
                }
            }
        }
    });
    sim.powered_spawn(move |_| {
        let mut chip = watched.clone();
        async move { watch(&mut chip).await }
    });
}

/// Watch the pins: for changes too soon after a read pulse, and for INT.
async fn watch(chip: &mut Chip) {
    // Power-on (section 8.4).
    let power_on = chip.cx.now();
    chip.memory.with(|memory| *memory = POWER_ON);
    for out in &mut chip.p_out {
        out.drive_after(Drive::PullUp, Time::ZERO);
    }
    chip.interrupt_update(Time::ZERO);
    loop {
        first(chip.p_in.iter().map(|input| input.changed())).await;
        let now = chip.cx.now();
        let read_at = chip.memory.get(|memory| memory.read_at);
        if let Some(read_at) = read_at
            && now - read_at < chip.timing.input_hold
        {
            for input in chip.p_in.iter().filter(|input| input.changed_at() == now) {
                chip.cx.report(Finding::hold_time(input.net(), now, chip.names.input_hold));
            }
        }
        // At power-on the pins settle, as the chip does.
        let delay = if now == power_on { Time::ZERO } else { chip.timing.interrupt_valid };
        chip.interrupt_update(delay);
    }
}

/// Serve one transfer, from its START. A START or STOP that cuts it short
/// ends it as `Ok(Err(..))`.
async fn transfer(
    bus: &mut Target,
    chip: &mut Chip,
) -> Result<Result<(), Interrupted>, ComponentFault> {
    let address = match bus.receive().await {
        Ok(address) => address,
        Err(interrupted) => return Ok(Err(interrupted)),
    };
    if !chip.answers_to(address >> 1)? {
        return Ok(Ok(()));
    }
    let read = address & 1 != 0;
    Ok(if read { read_serve(bus, chip).await } else { write_serve(bus, chip).await })
}

/// Section 8.2: each byte written sets the port, at the write pulse in its
/// acknowledge.
async fn write_serve(bus: &mut Target, chip: &mut Chip) -> Result<(), Interrupted> {
    bus.acknowledge(true).await?;
    chip.write_addressed();
    bus.ninth_clock_end().await?;
    loop {
        let byte = bus.receive().await?;
        bus.acknowledge(true).await?;
        chip.write(byte);
        bus.ninth_clock_end().await?;
    }
}

/// Section 8.3: each byte read sends the levels the last read pulse took,
/// until the controller does not acknowledge one.
async fn read_serve(bus: &mut Target, chip: &mut Chip) -> Result<(), Interrupted> {
    bus.acknowledge(true).await?;
    let mut levels = chip.read();
    bus.ninth_clock_end().await?;
    loop {
        bus.transmit(levels.bits, levels.unknown).await?;
        let acknowledged = bus.acknowledgement().await?;
        if acknowledged {
            levels = chip.read();
        }
        bus.ninth_clock_end().await?;
        if !acknowledged {
            return Ok(());
        }
    }
}

/// The pins of the DIP16 and the SO16, from table 3.
const PINS: &[&str] = &[
    "A0", "A1", "A2", "P0", "P1", "P2", "P3", "VSS", "P4", "P5", "P6", "P7", "INT", "SCL", "SDA",
    "VDD",
];

/// The supply of table 9, which names no typical one.
const SUPPLY: Supply =
    Supply { vcc: "VDD", gnd: "VSS", ..Supply::vcc_to_gnd_between(2_500, 6_000) };

/// The delays of table 10, of which each has the longest only.
const PARAMETERS: Table = Table {
    rows: &[
        Row::at_most("tVD;DAT", Timing::MAX.bus.output_valid),
        Row::at_most("tv(Q)", Timing::MAX.output_valid),
        Row::at_most("tv(INT)", Timing::MAX.interrupt_valid),
        Row::at_most("trst(INT)", Timing::MAX.interrupt_reset),
    ],
};

/// The documents of the parts.
const DOCUMENTS: &[Document] = &[Document::new(
    "PCF8574",
    "5",
    "PCF8574; PCF8574A remote 8-bit I/O expander for I2C-bus with interrupt, product data sheet",
    "https://www.nxp.com/docs/en/data-sheet/PCF8574_PCF8574A.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tVD;DAT", "Delay from SCL low to SDA valid"),
    ("tv(Q)", "Delay from the write pulse to the pins valid"),
    ("tv(INT)", "Delay from a change on the pins to INT valid"),
    ("trst(INT)", "Delay from SCL to INT reset"),
];

/// NXP's PCF8574, at addresses 20h to 27h.
///
/// Its names are those of table 1 without the SSOP20, whose pins are numbered
/// otherwise.
pub static PCF8574: Description = Description {
    names: &[("PCF8574P", "SOT38-4"), ("PCF8574T/3", "SOT162-1")],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&PORT, &SDA, &INT],
    contents: None,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(2_500),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, _| {
            add(sim, Variant::Pcf8574, pinout(pin), Timing::of(parameters, sim));
            None
        },
    }],
};

/// NXP's PCF8574A, a [`PCF8574`] at addresses 38h to 3Fh.
pub static PCF8574A: Description = Description {
    names: &[("PCF8574AP", "SOT38-4"), ("PCF8574AT/3", "SOT162-1")],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&PORT, &SDA, &INT],
    contents: None,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(2_500),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, _| {
            add(sim, Variant::Pcf8574A, pinout(pin), Timing::of(parameters, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        a0: pin("A0"),
        a1: pin("A1"),
        a2: pin("A2"),
        scl: pin("SCL"),
        sda: pin("SDA"),
        int: pin("INT"),
        p: PCF8574_NAMES.p.map(pin),
    }
}

#[cfg(test)]
mod tests;
