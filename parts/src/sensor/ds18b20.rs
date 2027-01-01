//! The DS18B20: a digital thermometer on 1-Wire.
//!
//! Written from Maxim's data sheet 19-7487 rev 6. The chip is a target on
//! the [`onewire`] bus with family code 28h. It takes the function commands
//! of table 3: Convert T, Read, Write and Copy Scratchpad, Recall E2 and
//! Read Power Supply.
//!
//! # Power
//!
//! The chip is powered on VDD. Parasite power is not modelled, so Read Power
//! Supply sends a 1, and read slots after Convert T and Copy Scratchpad say
//! whether the operation is over. Without power, the scratchpad is lost and
//! the EEPROM is kept (Memory). The data sheet does not say what a copy to
//! the EEPROM leaves that a loss of power cuts short, so the run stops when
//! the power returns after one.
//!
//! # The temperature
//!
//! The test gives the temperature the chip measures, its error included,
//! as a [`Quantity`] in °C, or with [`Ds18b20::temperature_set`]. A conversion
//! of one that nobody has set stops the run. A conversion takes tCONV for the
//! resolution the configuration register sets, at its longest (table 2). The
//! temperature register holds the temperature from any time in the
//! conversion, to the resolution. Which way the chip rounds, the data
//! sheet does not say. Bits in which the possible results differ, and the
//! bits a resolution below 12 bits leaves undefined (Operation—Measuring
//! Temperature), read as unknown. The scratchpad's CRC has the bits that
//! depend on them unknown too.
//!
//! The alarm flag is set after a conversion whose result is at most TL or
//! at least TH (Operation—Alarm Signaling). Before the first conversion
//! the data sheet gives it no value.
//!
//! # The ROM code
//!
//! Each chip has a serial number of its own (64-Bit Lasered ROM Code), so it is
//! the parameter `serial` of a part built by its name. Unless a test sets it,
//! it follows from the simulation's seed, and differs between the chips of a
//! board. [`Ds18b20::rom`] gives the code with it. As text it has the most
//! significant byte first, such as `00000A1B2C3D`.
//!
//! # Memory
//!
//! The test gives what the EEPROM holds, which the scratchpad's TH, TL and
//! configuration register take at power-up. Copy Scratchpad takes tWR, at
//! its longest. Byte 6 of the scratchpad is reserved, and the data sheet
//! gives it no value, so the test gives it too.
//!
//! # What the data sheet leaves open
//!
//! These stop the run with [`ComponentFault::Undefined`], which names them:
//!
//! - Alarm Search before the first conversion, or after one whose alarm could
//!   go either way;
//! - a reset before Write Scratchpad has its three bytes, after which "the data
//!   may be corrupted" (section Write Scratchpad);
//! - a slot after a function command is over, such as a tenth byte of Read
//!   Scratchpad;
//! - a read slot after Recall E2, as the data sheet gives no time for it. The
//!   recalled data is in the scratchpad at once;
//! - Convert T, Write or Copy Scratchpad or Recall E2 while a conversion or a
//!   copy is running;
//! - a function command the chip does not have;
//! - a temperature outside the operating range of -55 °C to +125 °C.

use microsim_core::ComponentFault;
use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::net::NetId;
use microsim_core::sim::task::Signal;
use microsim_core::sim::{Builder, Quantity, Sim, State, TaskCx, Time};
use microsim_core::units::Voltage;
use microsim_proto::onewire::{self, Labels, Reset, Target};

use crate::description::{Column, Contents, Description, Supply};
use crate::output::{Loaded, Output, Voltages};

/// DQ, from DC Electrical Characteristics. The datasheet gives no maximum
/// current.
const OUTPUT: Output = Output::new(&[Voltages::low(3_000, Loaded::limit(400, 4_000))]);

/// The family code of the ROM code (64-Bit Lasered ROM Code).
pub const FAMILY: u8 = 0x28;

/// The function commands (table 3).
const CONVERT_T: u8 = 0x44;
const READ_SCRATCHPAD: u8 = 0xBE;
const WRITE_SCRATCHPAD: u8 = 0x4E;
const COPY_SCRATCHPAD: u8 = 0x48;
const RECALL_E2: u8 = 0xB8;
const READ_POWER_SUPPLY: u8 = 0xB4;

/// The configuration register's bits that are reserved and read as 0 and
/// 1s (figure 10).
const CONFIG_FIXED: u8 = 0x1F;
const CONFIG_RESOLUTION: u8 = 0x60;

/// The chip's timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    pub bus: onewire::Timing,
    /// tCONV at 12 bits.
    ///
    /// Each bit less halves it (table 2).
    pub conversion: Time,
    /// tWR, the EEPROM write of Copy Scratchpad.
    pub copy: Time,
}

impl Timing {
    /// The chip's timing at its longest, from AC Electrical
    /// Characteristics.
    pub const LONGEST: Timing = Timing {
        bus: onewire::Timing::STANDARD_SPEED,
        conversion: Time::from_ms(750),
        copy: Time::from_ms(10),
    };
}

const LABELS: Labels = Labels {
    dq: "DQ",
    reset_high: "tRSTH, reset to the first slot",
    slot: "tSLOT, slot to slot",
    recovery: "tREC, high between slots",
    low_min: "tLOW1, low that starts a slot",
    write_low: "tLOW0 and tLOW1, low ending in the sampling window",
    reset_low: "tRSTL, low too long for a slot",
};

/// What the EEPROM holds: TH, TL and the configuration register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Memory {
    pub th: u8,
    pub tl: u8,
    pub config: u8,
}

/// What a test gives a DS18B20 that the data sheet does not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Setup {
    /// What the EEPROM holds at power-up.
    pub eeprom: Memory,
    /// Byte 6 of the scratchpad, which is reserved.
    pub reserved: u8,
}

impl Setup {
    /// How many bytes [`Setup::contents`] is.
    const BYTES: usize = 4;

    /// As the contents that a part built by its name takes: TH, TL, the
    /// configuration register and the reserved byte.
    pub fn contents(&self) -> [u8; Setup::BYTES] {
        let Memory { th, tl, config } = self.eeprom;
        [th, tl, config, self.reserved]
    }

    /// What [`Setup::contents`] gives as `contents`. The bits of the
    /// configuration register that "cannot be overwritten" (figure 10) are as
    /// they are in every chip.
    fn of(contents: &[u8]) -> Setup {
        let &[th, tl, config, reserved] = contents else {
            panic!("a DS18B20 holds {} bytes, not {}", Setup::BYTES, contents.len());
        };
        let config = config & CONFIG_RESOLUTION | CONFIG_FIXED;
        Setup { eeprom: Memory { th, tl, config }, reserved }
    }
}

/// The temperature register, with the bits nobody knows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Reading {
    value: u16,
    unknown: u16,
}

/// The temperature register at power-up: +85 °C (table 1).
const POWER_ON_READING: Reading = Reading { value: 0x0550, unknown: 0 };

/// The chip's state, shared by its task and the test.
#[derive(Clone, Debug)]
struct Chip {
    reading: Reading,
    th: u8,
    tl: u8,
    config: u8,
    reserved: u8,
    eeprom: Memory,
    /// The alarm flag, if known.
    alarm: Option<bool>,
    /// A conversion: when it started and when it is over.
    conversion: Option<(Time, Time)>,
    /// A copy to the EEPROM: what it writes and when it is over.
    copy: Option<(Memory, Time)>,
}

impl Chip {
    /// The chip as it powers up, with what it kept: the scratchpad has the
    /// EEPROM's TH, TL and configuration.
    fn new(eeprom: Memory, reserved: u8) -> Chip {
        let Memory { th, tl, config } = eeprom;
        Chip {
            reading: POWER_ON_READING,
            th,
            tl,
            config,
            reserved,
            eeprom,
            alarm: None,
            conversion: None,
            copy: None,
        }
    }

    /// Finish a copy that is over by `now`.
    fn copy_settle(&mut self, now: Time) {
        if let Some((memory, done)) = self.copy
            && done <= now
        {
            self.eeprom = memory;
            self.copy = None;
        }
    }

    /// Whether a conversion or a copy runs at `now`.
    fn busy(&self, now: Time) -> bool {
        let running = |done: Time| now < done;
        self.conversion.is_some_and(|(_, done)| running(done))
            || self.copy.is_some_and(|(_, done)| running(done))
    }

    /// The bits of the temperature register a resolution leaves undefined.
    fn undefined_bits(&self) -> u32 {
        3 - u32::from((self.config & CONFIG_RESOLUTION) >> 5)
    }

    /// The scratchpad's nine bytes, with the bits nobody knows (figure 9).
    fn scratchpad(&self) -> [(u8, u8); 9] {
        let [low, high] = self.reading.value.to_le_bytes();
        let [low_unknown, high_unknown] = self.reading.unknown.to_le_bytes();
        let mut bytes = [
            (low, low_unknown),
            (high, high_unknown),
            (self.th, 0),
            (self.tl, 0),
            (self.config, 0),
            (0xFF, 0),
            (self.reserved, 0),
            (0x10, 0),
            (0, 0),
        ];
        let data: Vec<u8> = bytes[..8].iter().map(|&(value, _)| value).collect();
        let crc = onewire::crc(&data);
        // The CRC is linear: each unknown bit flips the CRC bits it
        // reaches, whatever the others are.
        let mut unknown = 0;
        for index in 0..8 {
            for bit in 0..8 {
                if bytes[index].1 >> bit & 1 != 0 {
                    let mut flipped = data.clone();
                    flipped[index] ^= 1 << bit;
                    unknown |= onewire::crc(&flipped) ^ crc;
                }
            }
        }
        bytes[8] = (crc, unknown);
        bytes
    }
}

/// A DS18B20 on the board, for a test to look at and to give its temperature.
#[derive(Clone, Debug)]
pub struct Ds18b20 {
    chip: State<Chip>,
    rom: [u8; 8],
    temperature: Quantity<f64>,
}

impl Ds18b20 {
    /// The 64-bit ROM code, least significant byte first.
    pub fn rom(&self) -> [u8; 8] {
        self.rom
    }

    /// What the EEPROM holds.
    pub fn eeprom(&self, sim: &mut Sim) -> Memory {
        sim.with_state(&self.chip, |chip| chip.eeprom)
    }

    /// Have the chip measure `celsius` from now on.
    pub fn temperature_set(&self, sim: &mut Sim, celsius: f64) {
        self.temperature.set_now(sim, celsius);
    }

    /// The temperature it measures, in °C, to set it for later times.
    pub fn temperature(&self) -> &Quantity<f64> {
        &self.temperature
    }
}

/// Put a DS18B20 on the bus on `dq`, which measures `temperature`, in °C, and
/// whose ROM code has the serial number `serial`, least significant byte first.
///
/// # Panics
///
/// If the configuration register in `setup` does not have its reserved
/// bits as figure 10 gives them.
pub fn add(
    sim: &mut Builder,
    dq: NetId,
    timing: Timing,
    serial: [u8; 6],
    setup: Setup,
    temperature: Quantity<f64>,
) -> Ds18b20 {
    let config = setup.eeprom.config;
    assert_eq!(config & !CONFIG_RESOLUTION, CONFIG_FIXED, "{config:#04x} is no configuration");
    let rom = onewire::rom(FAMILY, serial);
    let chip = sim.state(Chip::new(setup.eeprom, setup.reserved));
    let copies = sim.signal();
    let bus = Target::new(sim, dq, rom, timing.bus, &LABELS, OUTPUT.of(sim));
    let quantity = temperature.clone();
    let device = Device { cx: sim.cx(), chip: chip.clone(), temperature, timing, copies };
    sim.powered_spawn(move |cx| {
        let (mut device, mut bus) = (device.clone(), bus.clone());
        async move {
            if device.chip.get(|chip| chip.copy.is_some()) {
                let what = "a DS18B20 copy to the EEPROM that a loss of power cut short";
                cx.fault(ComponentFault::Unmodelled { what });
            }
            device.chip.with(|chip| *chip = Chip::new(chip.eeprom, chip.reserved));
            loop {
                let alarm = device.clone();
                bus.select(move || alarm.alarm()).await;
                if let Err(fault) = device.function(&mut bus).await {
                    cx.fault(fault);
                    bus.idle().await;
                }
            }
        }
    });
    // A copy ends at its time whether or not the bus does anything then.
    let copied = chip.clone();
    sim.powered_spawn(move |cx| {
        let mut chip = copied.clone();
        async move {
            loop {
                copies.wait().await;
                cx.delay(timing.copy).await;
                chip.with(|chip| chip.copy_settle(cx.now()));
            }
        }
    });
    Ds18b20 { chip, rom, temperature: quantity }
}

/// The documents of the parts.
const DOCUMENTS: &[Document] = &[Document::new(
    "DS18B20",
    "6",
    "DS18B20 Programmable Resolution 1-Wire Digital Thermometer datasheet (19-7487)",
    "https://www.analog.com/media/en/technical-documentation/data-sheets/DS18B20.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("serial", "Serial number, a part of the ROM code"),
    ("tWR", "Time to write the scratchpad to the EEPROM"),
    ("tCONV", "Time of a conversion at 12 bits"),
];

/// Describes the DS18B20 in one package, with its ordering codes, that
/// package's name, and its pins.
///
/// The supply, tWR and tCONV are those of DC Electrical Characteristics, AC
/// Electrical Characteristics–NV Memory and AC Electrical Characteristics.
/// tCONV is that at 12 bits: at fewer, each bit less halves it.
macro_rules! ds18b20 {
    ($(#[$doc:meta])* $part:ident, $code:literal, $package:literal, $pins:expr) => {
        $(#[$doc])*
        pub static $part: Description = Description {
            names: &[($code, $package), (concat!($code, "+"), $package)],
            pins: $pins,
            supply: Some(Supply { vcc: "VDD", ..Supply::vcc_to_gnd_between(3_000, 5_500) }),
            outputs: &[&OUTPUT],
            contents: Some(Contents { bytes: Setup::BYTES, new: None }),
            documents: DOCUMENTS,
            symbols: SYMBOLS,
            columns: &[Column {
                from: Voltage::from_mv(3_000),
                parameters: Table {
                    rows: &[
                        Row::identifier("serial", 6),
                        Row::delay("tWR", Time::from_ms(2), Timing::LONGEST.copy),
                        Row::at_most("tCONV", Timing::LONGEST.conversion),
                    ],
                },
                add: place,
            }],
        };
    };
}

ds18b20!(
    /// The DS18B20 in a TO-92, with three pins.
    DS18B20,
    "DS18B20",
    "TO-92",
    &["GND", "DQ", "VDD"]
);
ds18b20!(
    /// The DS18B20 in an SO with eight pins.
    DS18B20Z,
    "DS18B20Z",
    "SO",
    &["NC", "NC", "VDD", "DQ", "GND", "NC", "NC", "NC"]
);
ds18b20!(
    /// The DS18B20 in a µSOP, which Ordering Information calls an FSOP.
    DS18B20U,
    "DS18B20U",
    "FSOP",
    &["DQ", "NC", "NC", "GND", "NC", "NC", "NC", "VDD"]
);

/// Add a DS18B20 with the times of `parameters` and the [`Setup::contents`]
/// that it holds, which measures no temperature until the test sets one.
fn place(
    sim: &mut Builder,
    pin: &dyn Fn(&str) -> NetId,
    parameters: &Parameters,
    contents: &[u8],
) -> Option<Handle> {
    let conversion = parameters.time("tCONV", sim);
    let timing = Timing { conversion, copy: parameters.time("tWR", sim), ..Timing::LONGEST };
    let [a, b, c, d, e, f, ..] = parameters.identifier("serial", sim).value().to_le_bytes();
    let serial = [a, b, c, d, e, f];
    let temperature = Quantity::unset(sim);
    Some(Handle::new(add(sim, pin("DQ"), timing, serial, Setup::of(contents), temperature)))
}

/// The chip as its task sees it.
#[derive(Clone)]
struct Device {
    cx: TaskCx,
    chip: State<Chip>,
    temperature: Quantity<f64>,
    timing: Timing,
    /// Raised when a copy to the EEPROM starts.
    copies: Signal,
}

const BUSY: ComponentFault =
    ComponentFault::Undefined { what: "a DS18B20 command while it converts or copies" };

impl Device {
    /// Finish a conversion or a copy that is over by now.
    fn settle(&mut self) -> Result<(), ComponentFault> {
        let now = self.cx.now();
        self.chip.with(|chip| chip.copy_settle(now));
        let Some((started, done)) = self.chip.get(|chip| chip.conversion) else { return Ok(()) };
        if now < done {
            return Ok(());
        }
        let celsius = self.temperature.during(started, done);
        if celsius.is_empty() {
            let what = "the temperature of a DS18B20 for which the test has set none";
            return Err(ComponentFault::Undefined { what });
        }
        let (undefined, th, tl) = self.chip.get(|chip| (chip.undefined_bits(), chip.th, chip.tl));
        let mut codes = Vec::new();
        for celsius in celsius {
            if !(-55.0..=125.0).contains(&celsius) {
                return Err(ComponentFault::Undefined {
                    what: "a DS18B20 temperature outside its operating range",
                });
            }
            // In steps of the resolution, which within the operating
            // range fit an i16 exactly.
            let steps = celsius * 16.0 / f64::from(1u16 << undefined);
            for step in [steps.floor(), steps.ceil()] {
                codes.push((step as i16) << undefined);
            }
        }
        let first = codes[0] as u16;
        let unknown = codes
            .iter()
            .fold((1 << undefined) - 1, |unknown, &code| unknown | (code as u16 ^ first));
        // Operation—Alarm Signaling: bits 11 to 4 are compared with TH and
        // TL, as two's complement.
        let alarms: Vec<bool> = codes
            .iter()
            .map(|&code| {
                let whole = (code >> 4) as i8;
                whole <= tl as i8 || whole >= th as i8
            })
            .collect();
        let alarm = alarms.iter().all(|&alarm| alarm == alarms[0]).then_some(alarms[0]);
        self.chip.with(|chip| {
            chip.reading = Reading { value: first, unknown };
            chip.alarm = alarm;
            chip.conversion = None;
        });
        Ok(())
    }

    /// Whether the chip answers Alarm Search.
    fn alarm(&self) -> bool {
        let mut device = self.clone();
        if let Err(fault) = device.settle() {
            self.cx.fault(fault);
            return false;
        }
        match self.chip.get(|chip| chip.alarm) {
            Some(alarm) => alarm,
            None => {
                self.cx.fault(ComponentFault::Undefined {
                    what: "the DS18B20's alarm flag, before a conversion has set it either way",
                });
                false
            }
        }
    }

    /// A function command and what follows it, up to the reset after it.
    async fn function(&mut self, bus: &mut Target) -> Result<(), ComponentFault> {
        let Ok(command) = bus.receive().await else { return Ok(()) };
        self.settle()?;
        let now = self.cx.now();
        let busy = self.chip.get(|chip| chip.busy(now));
        let over =
            ComponentFault::Undefined { what: "a slot after a DS18B20 function command was over" };
        match command {
            CONVERT_T | WRITE_SCRATCHPAD | COPY_SCRATCHPAD | RECALL_E2 if busy => return Err(BUSY),
            CONVERT_T => {
                let shift = self.chip.get(Chip::undefined_bits);
                let done = now + Time::from_ps(self.timing.conversion.as_ps() >> shift);
                self.chip.with(|chip| chip.conversion = Some((now, done)));
                while bus.send_done(done).await.is_ok() {}
                return Ok(());
            }
            READ_SCRATCHPAD => {
                for (value, unknown) in self.chip.get(Chip::scratchpad) {
                    if bus.transmit(value, unknown).await.is_err() {
                        return Ok(());
                    }
                }
            }
            WRITE_SCRATCHPAD => {
                let mut bytes = [0; 3];
                for byte in &mut bytes {
                    *byte = bus.receive().await.map_err(|Reset| ComponentFault::Undefined {
                        what: "a reset before DS18B20 Write Scratchpad had its three bytes",
                    })?;
                }
                let [th, tl, config] = bytes;
                // Figure 10: the reserved bits cannot be overwritten.
                let config = config & CONFIG_RESOLUTION | CONFIG_FIXED;
                self.chip.with(|chip| (chip.th, chip.tl, chip.config) = (th, tl, config));
            }
            COPY_SCRATCHPAD => {
                let done = now + self.timing.copy;
                self.chip.with(|chip| {
                    let memory = Memory { th: chip.th, tl: chip.tl, config: chip.config };
                    chip.copy = Some((memory, done));
                });
                self.copies.raise();
                while bus.send_done(done).await.is_ok() {}
                return Ok(());
            }
            RECALL_E2 => {
                self.chip.with(|chip| {
                    (chip.th, chip.tl, chip.config) =
                        (chip.eeprom.th, chip.eeprom.tl, chip.eeprom.config);
                });
                bus.reset_expect(ComponentFault::Undefined {
                    what: "a read slot after DS18B20 Recall E2, which takes a time the data \
                           sheet does not give",
                })
                .await;
                return Ok(());
            }
            // Powered on VDD.
            READ_POWER_SUPPLY => {
                if bus.bit_send(true).await.is_err() {
                    return Ok(());
                }
            }
            _ => {
                return Err(ComponentFault::Undefined {
                    what: "a function command the DS18B20 does not have",
                });
            }
        }
        bus.reset_expect(over).await;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
