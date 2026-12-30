//! TEMP, the temperature sensor.
//!
//! 4413_417 v1.11 section 6.28. A measurement takes tTEMP, 36 µs, and gives the
//! temperature that the die has when it ends, to the nearest quarter of a
//! degree. The sensor is exact here, also without the HFXO that the document
//! wants for its accuracy.
//!
//! # The coefficients
//!
//! The document does not say how the sensor computes with A0 to T4. So the
//! temperature is right if they are those of the FICR, and otherwise a
//! measurement is a fault. After reset they are those of the chip's
//! description, which the FICR has too unless a test chose others. Then
//! firmware needs the workaround for erratum 66, which copies them (4413_679
//! v1.4 section 3.4).
//!
//! # What is a fault
//!
//! Besides that, a START during a measurement, which the document does not
//! define, and a temperature that is outside the sensor's range or that nobody
//! has set.

use microsim_core::sim::{Measured, Time};

use crate::interface::{Io, Model, Refused};

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const DATARDY: u32 = 0x100;
const TEMP: u32 = 0x508;

/// tTEMP.
const MEASUREMENT: Time = Time::from_us(36);
/// TTEMP,RANGE.
const RANGE: std::ops::RangeInclusive<f64> = -40.0..=85.0;

/// The coefficients: the offset of the register, its name, and its bits.
pub(crate) const COEFFICIENTS: [(u32, &str, u32); 17] = [
    (0x520, "A0", 0xFFF),
    (0x524, "A1", 0xFFF),
    (0x528, "A2", 0xFFF),
    (0x52C, "A3", 0xFFF),
    (0x530, "A4", 0xFFF),
    (0x534, "A5", 0xFFF),
    (0x540, "B0", 0x3FFF),
    (0x544, "B1", 0x3FFF),
    (0x548, "B2", 0x3FFF),
    (0x54C, "B3", 0x3FFF),
    (0x550, "B4", 0x3FFF),
    (0x554, "B5", 0x3FFF),
    (0x560, "T0", 0xFF),
    (0x564, "T1", 0xFF),
    (0x568, "T2", 0xFF),
    (0x56C, "T3", 0xFF),
    (0x570, "T4", 0xFF),
];

/// The values of the coefficients, in the order of [`COEFFICIENTS`].
pub(crate) type Coefficients = [u32; COEFFICIENTS.len()];

#[derive(Clone)]
pub(crate) struct Temp {
    /// The temperature of the die in °C, if anybody gives one.
    die: Option<Measured<f64>>,
    /// The coefficients of the FICR, and those of the registers.
    production: Coefficients,
    coefficients: Coefficients,
    /// The cycle at which the measurement ends.
    ends: Option<u64>,
    temp: u32,
}

impl Temp {
    /// The sensor of a die at the temperature `die`, whose registers have the
    /// coefficients `reset` after reset and need `production`.
    pub fn new(die: Option<Measured<f64>>, production: Coefficients, reset: Coefficients) -> Temp {
        Temp { die, production, coefficients: reset, ends: None, temp: 0 }
    }
}

/// The number and the bits of the coefficient whose register is at `offset`.
fn coefficient(offset: u32) -> Result<(usize, u32), Refused> {
    let mut all = COEFFICIENTS.iter().enumerate();
    let found = all.find(|(_, (register, ..))| *register == offset);
    found.map(|(n, &(_, _, bits))| (n, bits)).ok_or(Refused::NoModel)
}

impl Model for Temp {
    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match task {
            START if self.ends.is_some() => {
                return Err(Refused::Undefined("a START of the TEMP while it measures"));
            }
            START if self.coefficients != self.production => {
                return Err(Refused::Unmodelled(
                    "a measurement of the temperature with other coefficients than the FICR's, \
                     which firmware copies for erratum 66",
                ));
            }
            START => {
                self.ends = Some(io.bus.clock.edge_at_or_after(io.bus.time() + MEASUREMENT));
            }
            STOP => self.ends = None,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn next(&self, _: &Io) -> Option<u64> {
        self.ends
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.ends = None;
        let celsius = self.die.as_ref().and_then(|die| io.bus.measure(die, io.bus.time()));
        let celsius = celsius.ok_or(Refused::Unmodelled(
            "the temperature sensor without a temperature for it to measure \
             (Config::temperature, or the Die of a part built by name)",
        ))?;
        if !RANGE.contains(&celsius) {
            return Err(Refused::Unmodelled(
                "a temperature outside the sensor's range of -40 to 85 °C",
            ));
        }
        self.temp = (celsius * 4.0).round() as i32 as u32;
        io.event(DATARDY);
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        match offset {
            TEMP => Ok(self.temp),
            _ => coefficient(offset).map(|(n, _)| self.coefficients[n]),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut Io) -> Result<(), Refused> {
        if offset == TEMP {
            return Err(Refused::Undefined("a write of TEMP, which can only be read"));
        }
        let (n, bits) = coefficient(offset)?;
        if value & !bits != 0 {
            return Err(Refused::Undefined("a write of 1 to a reserved bit of a coefficient"));
        }
        if self.ends.is_some() {
            return Err(Refused::Undefined("a write of a coefficient while the TEMP measures"));
        }
        self.coefficients[n] = value;
        Ok(())
    }
}
