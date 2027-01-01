//! The voltage references. DS40002204A chapter 18, and DS40002234B chapter 19
//! for the tinyAVR 2-series.
//!
//! There is one for each ADC, and one for each DAC with the comparator of its
//! number, which makes five on the largest chips. A reference is on while a
//! peripheral requests it or VREF forces it to be, which [`References`] keeps
//! for the peripherals to see.
//!
//! It takes its start-up time from when it is switched on, or from a change of
//! its level, which no document says. What uses it before then is a finding.
//! What the supply is too low for (table 36-22) faults.
//!
//! On the 2-series it has the levels of the comparator's reference alone, as
//! the ADC selects those of its own. One of them is VDD. NVMREFEN is held and
//! does nothing.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::Rails;

use super::description::{ModelledRegister, Series};
use super::pins::Shared;

const CTRLA: u32 = 0;
const CTRLB: u32 = 1;
const CTRLC: u32 = 2;
const CTRLD: u32 = 3;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 18.4.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", CTRLA),
    zeroed("CTRLB", CTRLB),
    zeroed("CTRLC", CTRLC),
    zeroed("CTRLD", CTRLD),
];

/// The levels that a reference has, by the setting that selects each, with the
/// names of tables 36-22 to 36-24. Section 18.5.1.
const LEVELS: [&str; 5] = ["INT055V", "INT11V", "INT25V", "INT43V", "INT15V"];

/// The same on the 2-series, with the names of DS40002234B section 19.5.1.
const LATER_LEVELS: [&str; 4] = ["1V024", "2V048", "2V500", "4V096"];

/// The setting there that selects VDD.
const VDD: u8 = 7;

/// NVMREFEN in CTRLB there. DS40002234B section 19.5.2.
const NVMREFEN: u8 = 1 << 2;

/// The levels of a reference of a chip of `series` that are not VDD.
pub fn levels(series: Series) -> &'static [&'static str] {
    match series {
        Series::ZeroAndOne => &LEVELS,
        Series::Two => &LATER_LEVELS,
    }
}

/// The number of the signal with which VREF tells the DACs and comparators
/// that a reference is another.
pub const CHANGED: u32 = 2;

/// Which reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Adc(usize),
    /// Of the DAC and the comparator of that number.
    Dac(usize),
}

impl Source {
    /// Its bit in CTRLB, by which it is told apart here too. Section 18.5.2.
    fn bit(self) -> usize {
        match self {
            Source::Dac(0) => 0,
            Source::Adc(0) => 1,
            Source::Dac(1) => 3,
            Source::Adc(_) => 4,
            Source::Dac(_) => 5,
        }
    }
}

/// What uses a reference, one bit each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum User {
    /// The ADC, or the DAC.
    Converter = 1 << 0,
    Comparator = 1 << 1,
}

/// The state of a reference.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Reference {
    level: u8,
    is_forced: bool,
    users: u8,
    /// Since when it is on with that level.
    since: Option<Time>,
}

impl Reference {
    fn follow(&mut self, now: Time) {
        let is_on = self.is_forced || self.users != 0;
        self.since = is_on.then(|| self.since.unwrap_or(now));
    }
}

/// The references, as the peripherals share them, by [`Source::bit`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct References([Reference; 6]);

impl References {
    /// Have `user` use the reference `source`, or no longer.
    pub fn request(source: Source, user: User, uses: bool, cx: &mut BusCx) {
        let of = |shared: &Shared| shared.references.0[source.bit()].users;
        let users = of(cx.shared());
        let new = if uses { users | user as u8 } else { users & !(user as u8) };
        if new != users {
            let now = cx.moment();
            let reference = &mut cx.shared_mut::<Shared>().references.0[source.bit()];
            reference.users = new;
            reference.follow(now);
        }
    }

    /// The setting of the level of the reference `source`.
    pub fn level(&self, source: Source) -> u8 {
        self.0[source.bit()].level
    }

    /// Whether the reference `source` is VDD, as only the 2-series has it.
    pub fn is_supply(&self, source: Source) -> bool {
        self.level(source) == VDD
    }

    /// Whether CTRLB forces the reference `source` to be on.
    pub fn is_forced(&self, source: Source) -> bool {
        self.0[source.bit()].is_forced
    }
}

/// The most levels of a reference.
pub const MOST_LEVELS: usize = LEVELS.len();

/// The voltages of the references, as the chip's parameters have them.
#[derive(Clone, Copy, Debug)]
pub struct Levels {
    /// By the setting.
    pub volts: [f64; MOST_LEVELS],
    /// The least supply for each.
    pub supply: [f64; MOST_LEVELS],
    pub start_up: Time,
}

impl Levels {
    /// The voltage of `source`, which is on, and when it has it. A fault if the
    /// supply is too low for it.
    pub fn voltage(
        &self,
        source: Source,
        rails: Rails,
        cx: &BusCx,
    ) -> Result<(f64, Time), PeripheralFault> {
        let reference = cx.shared::<Shared>().references.0[source.bit()];
        let level = usize::from(reference.level);
        let supply = cx.nets.voltage(rails.vcc, rails.gnd);
        let since = reference.since.unwrap_or_else(|| cx.moment());
        let ready = since + self.start_up;
        if reference.level == VDD {
            let volts = supply.ok_or(PeripheralFault::Undefined {
                what: "VDD as a reference while nobody knows its voltage (VREF.CTRLA)",
            })?;
            return Ok((volts, ready));
        }
        if supply.is_some_and(|volts| volts < self.supply[level]) {
            return Err(PeripheralFault::Undefined {
                what: "a voltage reference that VDD is too low for (VREF.CTRLA, CTRLC or CTRLD)",
            });
        }
        Ok((self.volts[level], ready))
    }
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Vref {
    base: u32,
    series: Series,
    registers: [u8; 4],
    /// The references that the chip has.
    references: Vec<Source>,
    /// The registers of the DACs and comparators.
    followers: Vec<u16>,
}

impl Vref {
    /// VREF at `base` of a chip of `series`, with the references `references`,
    /// which tells the peripherals at `followers` of changes.
    pub fn new(base: u16, series: Series, references: Vec<Source>, followers: Vec<u16>) -> Vref {
        Vref { base: base.into(), series, registers: [0; 4], references, followers }
    }

    /// The two references that the register at `offset` selects the levels of,
    /// the one of its upper half first. Sections 18.5.1, 18.5.3 and 18.5.4.
    fn sources(&self, offset: u32) -> [Option<Source>; 2] {
        match offset {
            CTRLA if self.series == Series::Two => [None, Some(Source::Dac(0))],
            CTRLA => [Some(Source::Adc(0)), Some(Source::Dac(0))],
            CTRLC => [Some(Source::Adc(1)), Some(Source::Dac(1))],
            _ => [None, Some(Source::Dac(2))],
        }
    }
}

impl MemoryMapped for Vref {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.registers[(addr - self.base) as usize].into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (offset, value) = (addr - self.base, value as u8);
        let now = cx.moment();
        let mut references = cx.shared::<Shared>().references;
        let kept = if offset == CTRLB {
            let mut bits = if self.series == Series::Two { NVMREFEN } else { 0 };
            for source in &self.references {
                bits |= 1 << source.bit();
                let reference = &mut references.0[source.bit()];
                reference.is_forced = value >> source.bit() & 1 != 0;
                reference.follow(now);
            }
            value & bits
        } else {
            let mut kept = 0;
            for (source, shift) in self.sources(offset).into_iter().zip([4, 0]) {
                let Some(source) = source else { continue };
                let level = value >> shift & 0b111;
                let is_vdd = self.series == Series::Two && level == VDD;
                if usize::from(level) >= levels(self.series).len() && !is_vdd {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved voltage of a reference (VREF.CTRLA, CTRLC or CTRLD)",
                    });
                }
                kept |= level << shift;
                let reference = &mut references.0[source.bit()];
                if std::mem::replace(&mut reference.level, level) != level {
                    reference.since = None;
                    reference.follow(now);
                }
            }
            kept
        };
        self.registers[offset as usize] = kept;
        if references != cx.shared::<Shared>().references {
            cx.shared_mut::<Shared>().references = references;
            for &follower in &self.followers {
                cx.peripheral_signal(follower.into(), Signal { number: CHANGED, data: [0; 2] });
            }
        }
        Ok(())
    }
}

impl Peripheral for Vref {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.registers = [0; 4];
        Ok(())
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
