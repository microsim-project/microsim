//! The temperature sensor, an input of ADC0. DS40002204A section 30.3.2.6, and
//! DS40002234B section 30.3.3.7 for the tinyAVR 2-series.
//!
//! No document gives its voltage, but a formula from a result of 10 bits to the
//! temperature in kelvin, (RES - TEMPSENSE1) · TEMPSENSE0 / 256, whose factors
//! production measured of each chip. The model has the voltage at which the
//! formula gives the temperature of the test, in the middle of its code.
//!
//! The documents ask for 32 µs in which the sensor starts, and for a sample of
//! as long. Less than either is a finding.
// TODO: measure on an ATtiny1614 what the calibration of some chips is, and
// how far off the results are with less than 32 us.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Measured;

/// TEMPSENSE0 and TEMPSENSE1 of the signature row: the gain, and the offset,
/// which is signed.
///
/// They are made up, as they are another in each chip. The gain is the
/// resolution of 0.55 °C in DS40002204A table 36-28. The offset is negative, so
/// that firmware that takes it as unsigned is wrong here too.
pub const CALIBRATION: [u8; 2] = [GAIN, OFFSET as u8];
const GAIN: u8 = 141;
const OFFSET: i8 = -5;

/// How long the sensor takes to start, and a sample of it at least, in
/// microseconds.
const SETTLING_US: u64 = 32;

/// 0 °C, in kelvin.
const ZERO_CELSIUS: f64 = 273.15;

/// The sensor.
#[derive(Clone, Debug)]
pub struct Sensor {
    /// The temperature that it measures, in °C, if given.
    temperature: Option<Measured<f64>>,
}

impl Sensor {
    pub fn new(temperature: Option<Measured<f64>>) -> Sensor {
        Sensor { temperature }
    }

    /// The voltage of the sensor, with `reference` the one that the formula is
    /// for.
    pub fn volts(&self, reference: f64, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let measured = self.temperature.as_ref().and_then(|given| cx.measure(given, cx.time()));
        let celsius = measured.ok_or(PeripheralFault::Unmodelled {
            what: "the ADC's temperature sensor without a temperature for it to read \
                   (Config::temperature, or the Die of a part built by name)",
        })?;
        let code = (celsius + ZERO_CELSIUS) * 256.0 / f64::from(GAIN) + f64::from(OFFSET);
        Ok((code + 0.5) / 1024.0 * reference)
    }
}

/// Whether `cycles` of CLK_PER at `hz` are less than the sensor needs.
pub fn is_short(cycles: u64, hz: u64) -> bool {
    cycles * 1_000_000 < SETTLING_US * hz
}
