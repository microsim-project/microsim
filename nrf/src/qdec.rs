//! QDEC, the quadrature decoder.
//!
//! 4413_417 v1.11 section 6.18. The decoder samples the phases A and B at the
//! end of each sample period, compares them with the sample before (table 32),
//! and accumulates the movement and the double transitions.
//!
//! The first sample after a START is compared with the last one before it, also
//! if the decoder was disabled since, as on an nRF52840-QIAA-D. Both phases are
//! low before the first of all. A phase that has no pin, and one that is not
//! clear, which is a finding, is low.
// TODO: check on hardware that the first of all is compared with low phases.
//!
//! The debounce filters sample the phases at 1 MHz, from START on. A phase
//! passes its filter at the end of a sample period in which every sample was
//! the same. Until each phase has passed for the first time, a sample is no
//! movement.
//!
//! The LED is on for LEDPRE before each sample, and as long as the decoder runs
//! with the debounce filters.
//!
//! # Timing
//!
//! These times are in no document, and those of an nRF52840-QIAA-D with a
//! sample period of 128 µs, an LEDPRE of 16 µs and no debounce filters.
//!
//! The first sample comes LEDPRE and [`STARTING`] after a START, and a sample
//! period later for the first START since ENABLE. With the debounce filters,
//! with which there is no measurement, it comes a sample period after each.
//!
//! STOPPED comes [`STOPPING`] after a STOP, also if the decoder does not run,
//! and the sample period under way ends without a sample.
// TODO: measure on hardware when the first sample comes with another LEDPRE
// and with the debounce filters, and whether ENABLE has to do with it.
//!
//! # What is a fault
//!
//! What the document does not define or allow:
//!
//! - a task of a QDEC that is not enabled, and a START while it runs or before
//!   STOPPED
//! - changing the pins while it is enabled, and how it samples while it runs
//! - a phase whose pin has its input buffer disconnected
//! - an LEDPRE that is not shorter than the sample period

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;
use microsim_core::sim::net::{InputId, Level, NetId};

use crate::Shared;
use crate::interface::{Io, Model, Refused, Short};
use crate::pads::{Pin, Use, input_read, pin_output, pin_release, pin_take};

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const READCLRACC: u32 = 0x008;
const RDCLRACC: u32 = 0x00C;
const RDCLRDBL: u32 = 0x010;
const SAMPLERDY: u32 = 0x100;
const REPORTRDY: u32 = 0x104;
const ACCOF: u32 = 0x108;
const DBLRDY: u32 = 0x10C;
const STOPPED: u32 = 0x110;
const ENABLE: u32 = 0x500;
const LEDPOL: u32 = 0x504;
const SAMPLEPER: u32 = 0x508;
const SAMPLE: u32 = 0x50C;
const REPORTPER: u32 = 0x510;
const ACC: u32 = 0x514;
const ACCREAD: u32 = 0x518;
const PSEL: u32 = 0x51C;
const PSEL_END: u32 = PSEL + 4 * 3;
const DBFEN: u32 = 0x528;
const LEDPRE: u32 = 0x540;
const ACCDBL: u32 = 0x544;
const ACCDBLREAD: u32 = 0x548;

/// The places of the pins in PSEL.
const LED: usize = 0;
const A: usize = 1;
const B: usize = 2;
/// CONNECT of the PSEL registers: disconnected.
const DISCONNECTED: u32 = 1 << 31;

/// The cycles of a microsecond.
const US: u64 = 64;
/// The shortest sample period, in microseconds. Each value of SAMPLEPER doubles
/// it.
const PERIOD: u64 = 128;
/// The samples of a report, by REPORTPER.
const REPORTS: [u32; 9] = [10, 40, 80, 120, 160, 200, 240, 280, 1];

/// The range of ACC, and the most that ACCDBL has.
const ACC_RANGE: std::ops::RangeInclusive<i32> = -1024..=1023;
const ACCDBL_MAX: u32 = 15;

/// The cycles from a START to where LEDPRE begins for the first sample, and
/// from a STOP to STOPPED.
const STARTING: u64 = US;
const STOPPING: u64 = 26;

/// What a double transition has in SAMPLE.
const DOUBLE: i32 = 2;

const BY: &str = "a phase of the QDEC";

/// The decoder while it runs.
#[derive(Clone, Default)]
struct Run {
    /// The cycle at which the sample period began, and that of its end.
    began: u64,
    ends: u64,
    /// The cycle at which the LED is switched on, until it is.
    lights: Option<u64>,
    /// What the debounce filters pass.
    filtered: [Option<bool>; 2],
    /// The samples since the last report.
    samples: u32,
}

#[derive(Clone)]
pub(crate) struct Qdec {
    is_enabled: bool,
    /// PSEL.LED, PSEL.A and PSEL.B.
    psel: [u32; 3],
    /// The LED is on with a high level.
    ledpol: bool,
    sampleper: u32,
    reportper: u32,
    dbfen: bool,
    ledpre: u32,
    sample: i32,
    acc: i32,
    accread: i32,
    accdbl: u32,
    accdblread: u32,
    /// The phases of the last sample.
    before: [bool; 2],
    /// Whether there was a START since ENABLE.
    has_started: bool,
    run: Option<Run>,
    /// The cycle of STOPPED, from STOP on.
    stopping: Option<u64>,
}

/// The value of SAMPLE for the phases `now` after those `before` (table 32).
fn decode(before: [bool; 2], now: [bool; 2]) -> i32 {
    // Where the phases are in a cycle of movement in the positive direction.
    let place = |[a, b]: [bool; 2]| i32::from(a) * 2 + i32::from(a != b);
    match (place(now) - place(before)).rem_euclid(4) {
        3 => -1,
        step => step,
    }
}

impl Qdec {
    pub fn new() -> Qdec {
        Qdec {
            is_enabled: false,
            psel: [u32::MAX; 3],
            ledpol: false,
            sampleper: 0,
            reportper: 0,
            dbfen: false,
            ledpre: 0x10,
            sample: 0,
            acc: 0,
            accread: 0,
            accdbl: 0,
            accdblread: 0,
            before: [false; 2],
            has_started: false,
            run: None,
            stopping: None,
        }
    }

    /// The pins that it has while it is enabled.
    fn pins(&self) -> Vec<(usize, Use)> {
        let uses = [Use::Output(!self.ledpol), Use::Input, Use::Input];
        let pins = self.psel.iter().zip(uses).filter(|(psel, _)| **psel & DISCONNECTED == 0);
        pins.map(|(psel, uses)| (*psel as usize & 0x3F, uses)).collect()
    }

    fn enable(&mut self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let is_enabled = match value {
            0 => false,
            1 => true,
            _ => return Err(Refused::Undefined("a reserved value of ENABLE")),
        };
        if is_enabled == self.is_enabled {
            return Ok(());
        }
        if self.run.is_some() {
            return Err(Refused::Undefined("disabling the QDEC before a STOP"));
        }
        self.is_enabled = is_enabled;
        self.has_started = false;
        for (pin, uses) in self.pins() {
            if is_enabled {
                pin_take(bus, pin, uses)?;
            } else {
                pin_release(bus, pin, uses);
            }
        }
        Ok(())
    }

    /// Switch the LED on or off, if it has a pin.
    fn led(&self, is_on: bool, bus: &mut BusCx) {
        if self.psel[LED] & DISCONNECTED == 0 {
            pin_output(bus, self.psel[LED] as usize & 0x3F, is_on == self.ledpol);
        }
    }

    /// The sample period in cycles.
    fn period(&self) -> u64 {
        (PERIOD << self.sampleper) * US
    }

    /// Begin a sample period at the cycle `now`, which ends at `ends`.
    fn begin(&self, run: &mut Run, now: u64, ends: u64) {
        (run.began, run.ends) = (now, ends);
        run.lights = (!self.dbfen).then(|| run.ends - u64::from(self.ledpre) * US);
    }

    fn start(&mut self, bus: &mut BusCx) -> Result<(), Refused> {
        if self.run.is_some() {
            return Err(Refused::Undefined("a START of the QDEC while it runs"));
        }
        if self.stopping.is_some() {
            return Err(Refused::Undefined("a START of the QDEC before STOPPED"));
        }
        let has_led = self.psel[LED] & DISCONNECTED == 0 && !self.dbfen;
        if has_led && u64::from(self.ledpre) >= PERIOD << self.sampleper {
            return Err(Refused::Undefined("an LEDPRE of the sample period or more"));
        }
        for phase in [A, B] {
            let psel = self.psel[phase];
            let pin = bus.shared::<Shared>().pads.pin(psel as usize & 0x3F);
            if psel & DISCONNECTED == 0 && !pin.is_some_and(Pin::is_connected) {
                return Err(Refused::Undefined("a phase of the QDEC without its input buffer"));
            }
        }
        let mut run = Run::default();
        let is_first = !std::mem::replace(&mut self.has_started, true);
        let first = if self.dbfen {
            self.period()
        } else {
            let period = if is_first { self.period() } else { 0 };
            period + STARTING + u64::from(self.ledpre) * US
        };
        self.begin(&mut run, bus.cycle, bus.cycle + first);
        if self.dbfen {
            self.led(true, bus);
        }
        self.run = Some(run);
        Ok(())
    }

    /// The net and the input of `phase`, if its pin is on the package.
    fn input(&self, phase: usize, bus: &BusCx) -> Option<(NetId, InputId)> {
        let psel = self.psel[phase];
        let pin = (psel & DISCONNECTED == 0).then_some(psel as usize & 0x3F)?;
        bus.shared::<Shared>().pads.pin(pin)?.input()
    }

    /// The level of `phase` now.
    fn level(&self, phase: usize, bus: &mut BusCx) -> bool {
        let input = self.input(phase, bus);
        input.is_some_and(|input| input_read(bus, input, BY) == Level::High)
    }

    /// The level that `phase` had at every sample of its debounce filter in the
    /// period of `run`, if it had the same at each.
    fn steady(&self, phase: usize, run: &Run, bus: &mut BusCx) -> Option<bool> {
        let level = self.level(phase, bus);
        let Some((_, input)) = self.input(phase, bus) else { return Some(level) };
        let began = bus.clock.time_of_edge(run.began);
        // The samples are whole microseconds after the start, from the first
        // on.
        let sample_from = |time: Time| {
            let elapsed = time.as_ps().saturating_sub(began.as_ps()).div_ceil(1_000_000);
            began + Time::from_us(elapsed.max(1))
        };
        let mut until = Time::MAX;
        for (since, reads) in bus.nets.reading_stretches(input, bus.time()) {
            if sample_from(since) < until && (reads == Level::High) != level {
                return None;
            }
            if since <= began {
                break;
            }
            until = since;
        }
        Some(level)
    }

    /// The sample period of `run` has ended.
    fn sampled(&mut self, mut run: Run, io: &mut Io) {
        let phases = if self.dbfen {
            let steady = [A, B].map(|phase| self.steady(phase, &run, io.bus));
            for (filtered, steady) in run.filtered.iter_mut().zip(steady) {
                *filtered = steady.or(*filtered);
            }
            match run.filtered {
                [Some(a), Some(b)] => Some([a, b]),
                _ => None,
            }
        } else {
            let phases = [A, B].map(|phase| self.level(phase, io.bus));
            // "The LED is switched on for a set period before sampling and then
            // switched off immediately after."
            self.led(false, io.bus);
            Some(phases)
        };
        let before = self.before;
        self.before = phases.unwrap_or(before);
        self.sample = decode(before, self.before);
        io.event(SAMPLERDY);
        self.accumulate(io);
        run.samples += 1;
        if run.samples == REPORTS[self.reportper as usize] {
            run.samples = 0;
            if self.acc != 0 {
                io.event(REPORTRDY);
            }
            if self.accdbl != 0 {
                io.event(DBLRDY);
            }
        }
        let now = run.ends;
        self.begin(&mut run, now, now + self.period());
        self.run = Some(run);
    }

    /// Accumulate SAMPLE. One "that would cause this register to overflow or
    /// underflow [...] will be ignored and an overflow event (ACCOF) will be
    /// generated."
    fn accumulate(&mut self, io: &mut Io) {
        if self.sample == DOUBLE {
            if self.accdbl == ACCDBL_MAX {
                io.event(ACCOF);
            } else {
                self.accdbl += 1;
            }
        } else if ACC_RANGE.contains(&(self.acc + self.sample)) {
            self.acc += self.sample;
        } else {
            io.event(ACCOF);
        }
    }

    /// Refuse to change how it samples while it does.
    fn idle_check(&self) -> Result<(), Refused> {
        if self.run.is_some() {
            return Err(Refused::Undefined("a change of how the QDEC samples while it runs"));
        }
        Ok(())
    }

    /// Write the register at `offset` that has a value up to `most`.
    fn setting(&mut self, offset: u32, value: u32, most: u32) -> Result<(), Refused> {
        if value > most || offset == LEDPRE && value == 0 {
            return Err(Refused::Undefined("a reserved value of a register of the QDEC"));
        }
        self.idle_check()?;
        match offset {
            LEDPOL => self.ledpol = value == 1,
            SAMPLEPER => self.sampleper = value,
            REPORTPER => self.reportper = value,
            DBFEN => self.dbfen = value == 1,
            _ => self.ledpre = value,
        }
        Ok(())
    }
}

impl Model for Qdec {
    const SHORTS: &'static [Short] = &[
        (0, REPORTRDY, READCLRACC),
        (1, SAMPLERDY, STOP),
        (2, REPORTRDY, RDCLRACC),
        (3, REPORTRDY, STOP),
        (4, DBLRDY, RDCLRDBL),
        (5, DBLRDY, STOP),
        (6, SAMPLERDY, READCLRACC),
    ];

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        if !self.is_enabled {
            return Err(Refused::Undefined("a task of the QDEC while it is not enabled"));
        }
        match task {
            START => self.start(io.bus)?,
            STOP => {
                if self.run.take().is_some() {
                    self.led(false, io.bus);
                }
                self.stopping = Some(io.bus.cycle + STOPPING);
            }
            READCLRACC | RDCLRACC | RDCLRDBL => {
                if task != RDCLRDBL {
                    self.accread = std::mem::take(&mut self.acc);
                }
                if task != RDCLRACC {
                    self.accdblread = std::mem::take(&mut self.accdbl);
                }
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn next(&self, _: &Io) -> Option<u64> {
        let run = self.run.as_ref().map(|run| run.lights.unwrap_or(run.ends));
        run.into_iter().chain(self.stopping).min()
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        if self.stopping.take().is_some() {
            io.event(STOPPED);
            return Ok(());
        }
        let Some(mut run) = self.run.take() else { return Ok(()) };
        if run.lights.take().is_some() {
            self.led(true, io.bus);
            self.run = Some(run);
        } else {
            self.sampled(run, io);
        }
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            ENABLE => self.is_enabled.into(),
            LEDPOL => self.ledpol.into(),
            SAMPLEPER => self.sampleper,
            SAMPLE => self.sample as u32,
            REPORTPER => self.reportper,
            ACC => self.acc as u32,
            ACCREAD => self.accread as u32,
            PSEL..PSEL_END => self.psel[(offset - PSEL) as usize / 4],
            DBFEN => self.dbfen.into(),
            LEDPRE => self.ledpre,
            ACCDBL => self.accdbl,
            ACCDBLREAD => self.accdblread,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        match offset {
            ENABLE => self.enable(value, io.bus)?,
            LEDPOL => {
                self.setting(offset, value, 1)?;
                if self.is_enabled {
                    self.led(false, io.bus);
                }
            }
            DBFEN => self.setting(offset, value, 1)?,
            SAMPLEPER => self.setting(offset, value, 10)?,
            REPORTPER => self.setting(offset, value, 8)?,
            LEDPRE => self.setting(offset, value, 0x1FF)?,
            PSEL..PSEL_END => {
                let psel = &mut self.psel[(offset - PSEL) as usize / 4];
                if self.is_enabled && value != *psel {
                    return Err(Refused::Undefined("a change of the QDEC's pins while enabled"));
                }
                *psel = value;
            }
            SAMPLE | ACC | ACCREAD | ACCDBL | ACCDBLREAD => {
                return Err(Refused::Undefined("a write of a register that can only be read"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests {
    use super::decode;

    /// 4413_417 v1.11 section 6.18.1, table 32: A and B before and now, and
    /// SAMPLE.
    #[test]
    fn a_pair_of_samples_is_decoded_as_table_32_has_it() {
        let table = [
            [0, 0, 0, 0, 0],
            [0, 0, 0, 1, 1],
            [0, 0, 1, 0, -1],
            [0, 0, 1, 1, 2],
            [0, 1, 0, 0, -1],
            [0, 1, 0, 1, 0],
            [0, 1, 1, 0, 2],
            [0, 1, 1, 1, 1],
            [1, 0, 0, 0, 1],
            [1, 0, 0, 1, 2],
            [1, 0, 1, 0, 0],
            [1, 0, 1, 1, -1],
            [1, 1, 0, 0, 2],
            [1, 1, 0, 1, -1],
            [1, 1, 1, 0, 1],
            [1, 1, 1, 1, 0],
        ];
        for [a, b, c, d, sample] in table {
            assert_eq!(decode([a != 0, b != 0], [c != 0, d != 0]), sample);
        }
    }
}
