//! The DS3231: a real-time clock on I²C.
//!
//! Written from Maxim's data sheet 19-5170 rev 10. The chip answers to
//! `1101000` (Slave receiver mode). A write sets the register pointer and
//! writes data from there. A read sends from the pointer. The registers are
//! those of figure 1, and the pointer wraps from 12h to 00h (Address Map).
//!
//! # The supplies
//!
//! The chip runs on VCC, or on VBAT while VCC is below both VPF and VBAT (table
//! 1). It can do without either. While VCC is below VPF it holds RST low, and
//! INT/SQW is high impedance unless BBSQW is set (Control Register). On VBAT
//! the oscillator stops if EOSC is set, and the clock stands still. OSF is set
//! once that has taken tOSF, typically 100 ms, and unknown before. The I²C
//! interface works on either (I2C Interface).
//!
//! When power is first applied, the registers have their power-on values, with
//! OSF set and the date and time at 01/01/00 01 00:00:00 (Power Control). The
//! oscillator starts when VCC exceeds VPF, or on VBAT when the chip is
//! addressed. It typically takes less than a second to start, which the model
//! takes to be none. Without both supplies the chip forgets everything.
//!
//! [`Rtc::time_set`] makes it a chip that has kept time since firmware set it.
//!
//! How fast VCC falls is not checked against tVCCF, as a supply in a
//! simulation steps.
//!
//! The oscillator runs at exactly 32.768 kHz. How its frequency moves with
//! temperature and the aging offset, by a few ppm, is not modelled. The
//! aging offset register holds what is written.
//!
//! # The clock
//!
//! The clock counts in the registers' BCD, in 12-hour or 24-hour mode, and
//! takes every year whose last two digits divide by 4 as a leap year
//! (Clock and Calendar). The century bit toggles when the year overflows.
//! Reads of 00h to 06h come from the user buffer, which a START fills, and
//! a read that rolls over from 12h to 00h (Address Map).
//!
//! A write to the seconds restarts the countdown chain. The data sheet
//! makes a write take effect on the acknowledge. The model writes at the
//! eighth clock of the byte, a clock earlier.
//!
//! # Outputs
//!
//! INT/SQW and 32kHz are open drain. INT/SQW is active while an alarm flag
//! is set with its interrupt enabled and INTCN set, or with INTCN clear
//! outputs the square wave RS2 and RS1 select. The square wave is low for
//! the first half of each period, and its periods start with the second,
//! so that at 1 Hz it rises 500 ms after the seconds are written. The
//! 32kHz output is low for the first half of each period of the
//! oscillator, whose periods start at time zero.
//!
//! # The temperature
//!
//! The test gives the temperature the sensor measures, its error included,
//! as a [`Quantity`] in °C. The registers hold it in quarters of a degree
//! (Temperature Registers). Which way the sensor rounds, the data sheet
//! does not say: the bits in which the two nearest quarters differ read as
//! unknown.
//!
//! The registers hold 0 °C when power is first applied. The first conversion is
//! "approximately 2 seconds" after the oscillator starts (Power Control), but
//! "upon power reset" by Temperature Registers, so that until 2 seconds and
//! the longest tCONV have passed they hold either 0 °C or a temperature.
//!
//! The chip converts every 64 seconds, from a time the data sheet does not
//! give, and when CONV is set, taking tCONV of 125 ms to 200 ms (AC
//! Electrical Characteristics). The registers hold a temperature from any
//! time a conversion could have measured it: the last 64 seconds and the
//! longest tCONV, or since the last conversion that CONV started and that
//! is surely over. Bits in which those temperatures differ read as unknown.
//! So does CONV, between the shortest and the longest tCONV. A conversion
//! that CONV starts while one of the 64-second conversions runs is taken
//! to start all the same.
//!
//! RST is held low for tREC after VCC exceeds VPF, or let go at once if the
//! oscillator was not running then. After that, a press of a
//! pushbutton on it is debounced as Pushbutton Reset Function describes.
//!
//! # What the datasheet leaves open
//!
//! These stop the run with [`ComponentFault::Undefined`], which names them:
//!
//! - a read before anything has set the register pointer, which the data sheet
//!   gives no value at power-on;
//! - an access to an address past 12h;
//! - the clock counting from an illogical time or date, which "result in
//!   undefined operation" (Clock and Calendar);
//! - a 1 written to a bit that figure 1 gives as 0;
//! - a 1 written to OSF while it is clear, which the data sheet does not
//!   describe;
//! - CONV set while a conversion it started may still run, which the data sheet
//!   says to avoid;
//! - a temperature outside the operating range;
//! - a temperature that the test has not set;
//! - VCC between the lowest and the highest VPF, 2.45 V and 2.70 V.
//!
//! These read as bits nobody knows. An unknown A1F or A2F makes INT/SQW
//! unknown while its interrupt is enabled.
//!
//! - the alarm registers until they are written, as "the registers' state is
//!   not defined when power is first applied" (figure 1);
//! - A1F and A2F, which are "X" at power-on (Status Register), until they are
//!   written 0;
//! - A1F and A2F after a check against an alarm that is not all written, whose
//!   mask bits table 2 does not list, or whose hours are in the other of
//!   12-hour and 24-hour mode from the clock's;
//! - OSF, once the oscillator has stopped for less than tOSF;
//! - an INT/SQW that an alarm would pull low while VCC is below VPF with BBSQW
//!   set, as the data sheet describes only the square wave;
//! - 32kHz while the oscillator is stopped;
//! - BSY, as temperature conversions run every 64 seconds from a time the data
//!   sheet does not give.

use std::future::{Future, pending};
use std::ops::RangeInclusive;
use std::pin::Pin;

use microsim_core::ComponentFault;
use microsim_core::param::{Limits, Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, NetId};
use microsim_core::sim::{Builder, Quantity, Signal, Sim, State, TaskCx, Time, first};
use microsim_core::units::{Resistance, Voltage};
use microsim_proto::i2c::registers::{self, Byte, RegisterMap};
use microsim_proto::i2c::{self, Labels, Requirements, Target};

use crate::description::{Column, Description, Second, Supply};
use crate::output::{Loaded, Output, Voltages};

mod power;

pub use power::Supplies;
use power::{Condition, Switch};

/// 32kHz, INT/SQW and SDA, from Electrical Characteristics. The datasheet gives
/// no maximum current.
const OUTPUT: Output = Output::new(&[Voltages::low(2_300, Loaded::limit(400, 3_000))]);

/// RST, from Electrical Characteristics, with its pull-up, nominally 50 kΩ
/// (note 6).
const RST: Output = Output {
    pull_up: Some(Limits {
        minimum: None,
        typical: Some(Resistance::from_ohms(50_000)),
        maximum: None,
    }),
    ..Output::new(&[Voltages::low(2_300, Loaded::limit(400, 1_000))])
};

/// The nets the chip's pins are on, by their names in Pin Description.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub scl: NetId,
    pub sda: NetId,
    /// INT/SQW, active low as an interrupt.
    pub int_sqw: NetId,
    /// 32kHz.
    pub out_32khz: NetId,
    /// RST, active low.
    pub rst: NetId,
    pub supplies: Supplies,
}

/// The chip's timing, from AC Electrical Characteristics and
/// Power-Switch Characteristics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    pub bus: i2c::Timing,
    /// tREC, from power-on to RST released.
    pub recovery: Time,
    /// PBDB, for which the chip holds RST low after a press.
    pub debounce: Time,
    /// tRST, for which the chip holds RST low after a release.
    pub reset_active: Time,
}

impl Timing {
    /// The chip on a Fast-mode bus, where SCL runs at up to 400 kHz. tREC
    /// is at its maximum. PBDB and tRST have only typical values.
    pub const FAST_MODE: Timing = Timing {
        bus: i2c::Timing {
            // tHD:DAT at its maximum.
            output_valid: Time::from_ns(900),
            requirements: Requirements {
                clock_period: Time::from_ns(2500),
                clock_high: Time::from_ns(600),
                clock_low: Time::from_ns(1300),
                start_hold: Time::from_ns(600),
                start_setup: Time::from_ns(600),
                data_setup: Time::from_ns(100),
                stop_setup: Time::from_ns(600),
                bus_free: Time::from_ns(1300),
            },
        },
        recovery: Time::from_ms(300),
        debounce: Time::from_ms(250),
        reset_active: Time::from_ms(250),
    };
}

const LABELS: Labels = Labels {
    scl: "SCL",
    sda: "SDA",
    clock_period: "fSCL, SCL period",
    clock_high: "tHIGH, SCL high",
    clock_low: "tLOW, SCL low",
    start_hold: "tHD:STA, START to SCL falling",
    start_setup: "tSU:STA, SCL rising to START",
    data_setup: "tSU:DAT, SDA to SCL rising",
    stop_setup: "tSU:STO, SCL rising to STOP",
    bus_free: "tBUF, STOP to START",
};

/// A date and time, as the timekeeping registers hold them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DateTime {
    /// 2000 to 2199: the century bit and the year register.
    pub year: u16,
    /// 1 to 12.
    pub month: u8,
    /// The date of the month, from 1.
    pub date: u8,
    /// The day of the week, 1 to 7, which firmware gives a meaning.
    pub day: u8,
    /// 0 to 23.
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
}

impl DateTime {
    /// The next second.
    fn next(self) -> DateTime {
        let mut t = self;
        t.second += 1;
        if t.second < 60 {
            return t;
        }
        t.second = 0;
        t.minute += 1;
        if t.minute < 60 {
            return t;
        }
        t.minute = 0;
        t.hour += 1;
        if t.hour < 24 {
            return t;
        }
        t.hour = 0;
        t.day = t.day % 7 + 1;
        t.date += 1;
        if t.date <= days_in(t.month, t.year) {
            return t;
        }
        t.date = 1;
        t.month += 1;
        if t.month <= 12 {
            return t;
        }
        t.month = 1;
        t.year = if t.year == 2199 { 2000 } else { t.year + 1 };
        t
    }

    /// The registers 00h to 06h, in 12-hour mode if `twelve`.
    fn encode(self, twelve: bool) -> [u8; 7] {
        let hours = if twelve {
            let hour = match self.hour % 12 {
                0 => 12,
                hour => hour,
            };
            TWELVE | u8::from(self.hour >= 12) << 5 | to_bcd(hour)
        } else {
            to_bcd(self.hour)
        };
        let century = u8::from(self.year >= 2100) << 7;
        let year = u8::try_from(self.year % 100).expect("below 100");
        [
            to_bcd(self.second),
            to_bcd(self.minute),
            hours,
            self.day,
            to_bcd(self.date),
            century | to_bcd(self.month),
            to_bcd(year),
        ]
    }

    /// The date and time registers 00h to 06h hold, and whether in 12-hour
    /// mode, or `None` if they are illogical.
    fn decode(time: &[u8; 7]) -> Option<(DateTime, bool)> {
        let twelve = time[2] & TWELVE != 0;
        let hour = if twelve {
            let hour = bcd(time[2] & 0x1F, 1, 12)?;
            hour % 12 + if time[2] & PM != 0 { 12 } else { 0 }
        } else {
            bcd(time[2] & 0x3F, 0, 23)?
        };
        let year = 2000 + 100 * u16::from(time[5] >> 7) + u16::from(bcd(time[6], 0, 99)?);
        let month = bcd(time[5] & 0x1F, 1, 12)?;
        let t = DateTime {
            year,
            month,
            date: bcd(time[4], 1, days_in(month, year))?,
            day: (1..=7).contains(&time[3]).then_some(time[3])?,
            hour,
            minute: bcd(time[1], 0, 59)?,
            second: bcd(time[0], 0, 59)?,
        };
        let fixed = time.iter().zip(FIXED_ZERO).any(|(&value, zero)| value & zero != 0);
        (!fixed).then_some((t, twelve))
    }
}

/// The days of a month. Every year whose last two digits divide by 4 is a
/// leap year, up to 2199: the chip compensates for leap years "Valid Up to
/// 2100" (Benefits and Features).
fn days_in(month: u8, year: u16) -> u8 {
    match month {
        2 if year.is_multiple_of(4) => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

/// A BCD byte's value, if both digits are digits and it is in range.
fn bcd(byte: u8, min: u8, max: u8) -> Option<u8> {
    let (tens, units) = (byte >> 4, byte & 0x0F);
    let value = tens * 10 + units;
    (units <= 9 && (min..=max).contains(&value)).then_some(value)
}

fn to_bcd(value: u8) -> u8 {
    value / 10 * 16 + value % 10
}

/// The hours register's 12/24 and AM/PM bits.
const TWELVE: u8 = 1 << 6;
const PM: u8 = 1 << 5;

/// The bits of 00h to 06h that figure 1 gives as 0.
const FIXED_ZERO: [u8; 7] = [0x80, 0x80, 0x80, 0xF8, 0xC0, 0x60, 0x00];

/// The control register's bits (Control Register).
const EOSC: u8 = 1 << 7;
const BBSQW: u8 = 1 << 6;
const CONV: u8 = 1 << 5;
const INTCN: u8 = 1 << 2;
const A2IE: u8 = 1 << 1;
const A1IE: u8 = 1 << 0;
const CONTROL_AT_POWER_ON: u8 = 0x1C;

/// The status register's bits (Status Register).
const OSF: u8 = 1 << 7;
const EN32KHZ: u8 = 1 << 3;
const BSY: u8 = 1 << 2;
const STATUS_ZERO: u8 = 0x70;

/// The alarm registers' bits: the mask bit, and DY/DT (figure 1).
const MASK: u8 = 1 << 7;
const DAY: u8 = 1 << 6;

/// tCONV, at its shortest and longest.
const CONVERSION: [Time; 2] = [Time::from_ms(125), Time::from_ms(200)];
/// How often the chip converts by itself (32kHz TCXO).
const CONVERSION_PERIOD: Time = Time::from_secs(64);

/// How long the first conversion comes after the oscillator starts, about
/// (Power Control).
const FIRST_CONVERSION: Time = Time::from_secs(2);
/// tOSF, for which the oscillator has to stop for OSF to be set, typically (AC
/// Electrical Characteristics).
const STOP_FLAGGED: Time = Time::from_ms(100);

const SECOND: Time = Time::from_secs(1);
const PS_PER_SECOND: u64 = 1_000_000_000_000;

/// The chip's state, shared by its tasks.
#[derive(Clone, Debug)]
struct Registers {
    /// The timekeeping registers 00h to 06h.
    time: [u8; 7],
    /// What reads of 00h to 06h give: the time at the last START.
    user: [u8; 7],
    /// The alarm registers 07h to 0Dh, once written.
    alarms: [Option<u8>; 7],
    control: u8,
    /// OSF, where known. While the oscillator is stopped, see
    /// [`Registers::osf`].
    osf: Option<bool>,
    en32khz: bool,
    /// A1F and A2F, where known.
    flags: [Option<bool>; 2],
    aging: u8,
    /// When CONV last started a conversion.
    conversion: Option<Time>,
    /// When the second the time registers hold began.
    second_began: Time,
    pointer: Option<u8>,
    condition: Condition,
    oscillator: Oscillator,
    /// Whether the oscillator was running when VCC last exceeded VPF, so that
    /// RST is held low for tREC.
    recovers: bool,
}

/// The oscillator, and with it what the temperature registers can hold.
#[derive(Clone, Copy, Debug)]
struct Oscillator {
    /// When it started for the first time.
    started: Option<Time>,
    /// When it stopped, unless it runs.
    stopped: Option<Time>,
    /// When it last started again.
    resumed: Time,
    /// The earliest time that the temperature registers could have been
    /// measured at when it last stopped.
    measured: Time,
    /// Until when the temperature registers may hold the 0 °C of power-on.
    zero_until: Time,
}

impl Oscillator {
    /// Of a chip that has just got power.
    const NEW: Oscillator = Oscillator {
        started: None,
        stopped: None,
        resumed: Time::ZERO,
        measured: Time::ZERO,
        zero_until: Time::ZERO,
    };

    fn is_running(&self) -> bool {
        self.started.is_some() && self.stopped.is_none()
    }

    /// Until when the first conversion may last, if the oscillator starts at
    /// `now`.
    fn first_conversion(now: Time) -> Time {
        now + FIRST_CONVERSION + CONVERSION[1]
    }

    fn start(&mut self, now: Time) {
        self.started = Some(now);
        self.zero_until = Oscillator::first_conversion(now);
    }

    fn stop(&mut self, now: Time) {
        self.measured = self.measured_from(now);
        self.stopped = Some(now);
    }

    /// Run again after a stop at `stopped`.
    fn resume(&mut self, stopped: Time, now: Time) {
        self.stopped = None;
        self.resumed = now;
        if stopped < self.zero_until {
            self.zero_until = Oscillator::first_conversion(now);
        }
    }

    /// The earliest time that the last of the 64-second conversions could have
    /// measured the temperature at, by `now`.
    fn measured_from(&self, now: Time) -> Time {
        let span = CONVERSION_PERIOD + CONVERSION[1];
        let earliest = if now > self.resumed + span && self.stopped.is_none() {
            now - span
        } else {
            self.measured
        };
        earliest.max(self.started.unwrap_or(Time::ZERO))
    }

    /// Whether the temperature registers may hold the 0 °C of power-on, and
    /// whether they can hold anything else.
    fn zero(&self, now: Time) -> (bool, bool) {
        let Some(started) = self.started else { return (true, false) };
        let may_be = self.stopped.unwrap_or(now) < self.zero_until;
        (may_be, !may_be || now >= started + CONVERSION[0])
    }
}

/// What the date and time registers are reset to: 01/01/00 01 00:00:00 (Power
/// Control).
const TIME_AT_POWER_ON: DateTime =
    DateTime { year: 2000, month: 1, date: 1, day: 1, hour: 0, minute: 0, second: 0 };

impl Registers {
    /// The chip when power is first applied, as if VCC were below VPF.
    fn new() -> Registers {
        let time = TIME_AT_POWER_ON.encode(false);
        Registers {
            time,
            user: time,
            alarms: [None; 7],
            control: CONTROL_AT_POWER_ON,
            osf: Some(true),
            en32khz: true,
            flags: [None; 2],
            aging: 0,
            conversion: None,
            second_began: Time::ZERO,
            pointer: None,
            condition: Condition { power_fail: true, battery: false },
            oscillator: Oscillator::NEW,
            recovers: false,
        }
    }

    /// Hold `time` at `now`, in 24-hour mode, as a chip that has kept it since
    /// firmware set it.
    fn keep(&mut self, time: DateTime, now: Time) {
        self.time = time.encode(false);
        self.user = self.time;
        self.osf = Some(false);
        self.second_began = now;
        let stopped = self.oscillator.stopped;
        self.oscillator = Oscillator { started: Some(Time::ZERO), stopped, ..Oscillator::NEW };
    }

    /// Start the oscillator for the first time (Power Control).
    fn start(&mut self, now: Time) {
        self.oscillator.start(now);
        self.second_began = now;
    }

    /// Be supplied as `condition` says from `now` on.
    fn supply(&mut self, condition: Condition, now: Time) {
        if self.condition.power_fail && !condition.power_fail {
            self.recovers = self.oscillator.is_running();
        }
        self.condition = condition;
        if !condition.power_fail && self.oscillator.started.is_none() {
            self.start(now);
        }
        self.enable(now);
    }

    /// Stop the oscillator on VBAT if EOSC is set, or start it again (Control
    /// Register). "When EOSC is disabled, all register data is static", so the
    /// clock goes on from its second.
    fn enable(&mut self, now: Time) {
        let enabled = !self.condition.battery || self.control & EOSC == 0;
        match self.oscillator.stopped {
            None if !enabled && self.oscillator.started.is_some() => self.oscillator.stop(now),
            Some(stopped) if enabled => {
                self.osf = self.osf(now);
                self.oscillator.resume(stopped, now);
                self.second_began = now;
            }
            _ => {}
        }
    }

    /// OSF at `now`, where known.
    fn osf(&self, now: Time) -> Option<bool> {
        match self.oscillator.stopped {
            Some(stopped) if now >= stopped + STOP_FLAGGED => Some(true),
            Some(_) => self.osf.filter(|&set| set),
            None => self.osf,
        }
    }

    /// Count a second, then check the alarms against the new time (Alarms:
    /// "The match is tested on the once-per-second update").
    fn tick(&mut self) -> Result<(), ComponentFault> {
        self.second_began += SECOND;
        let (time, twelve) = DateTime::decode(&self.time).ok_or(ComponentFault::Undefined {
            what: "the DS3231 counting from an illogical time or date",
        })?;
        self.time = time.next().encode(twelve);
        for alarm in 0..2 {
            let matches = self.matches(alarm);
            let flag = &mut self.flags[alarm];
            match (matches, *flag) {
                (_, Some(true)) | (Some(false), _) => {}
                (Some(true), _) => *flag = Some(true),
                (None, _) => *flag = None,
            }
        }
        Ok(())
    }

    /// Whether the time matches alarm 1 or 2 (table 2), or `None` if
    /// nobody can say.
    fn matches(&self, alarm: usize) -> Option<bool> {
        // The fields of the time each register compares with: seconds,
        // minutes, hours, and day or date.
        let (registers, first) = if alarm == 0 { (0..4, 0) } else { (4..7, 1) };
        let registers: Vec<u8> = self.alarms[registers].iter().copied().collect::<Option<_>>()?;
        // The fields compared are those with the mask bit clear, which
        // must come before those with it set.
        let compared = registers.iter().take_while(|&&register| register & MASK == 0).count();
        if registers[compared..].iter().any(|&register| register & MASK == 0) {
            return None;
        }
        // Alarm 2 has no seconds: it matches at 00 seconds.
        let mut matches = first == 0 || self.time[0] == 0;
        for (field, &register) in (first..).zip(&registers[..compared]) {
            matches &= match field {
                0 | 1 => register & 0x7F == self.time[field],
                2 if (register ^ self.time[2]) & TWELVE != 0 => return None,
                2 => register & 0x7F == self.time[2],
                _ if register & DAY != 0 => register & 0x0F == self.time[3],
                _ => register & 0x3F == self.time[4],
            };
        }
        Some(matches)
    }

    /// The square wave's frequency, from RS2 and RS1.
    fn rate(&self) -> u64 {
        [1, 1024, 4096, 8192][usize::from(self.control >> 3 & 3)]
    }

    /// What drives INT/SQW at `now`, which is within the current second.
    fn int_sqw(&self, now: Time) -> Drive {
        if self.condition.power_fail && self.control & BBSQW == 0 {
            return Drive::HighZ;
        }
        if self.control & INTCN == 0 {
            return match self.oscillator.is_running() {
                true => open_drain(square(self.second_began, now, self.rate()).0),
                false => Drive::Unknown,
            };
        }
        let enabled = [self.control & A1IE != 0, self.control & A2IE != 0];
        let mut drive = Drive::HighZ;
        for (flag, enabled) in self.flags.into_iter().zip(enabled) {
            match flag {
                _ if !enabled => {}
                Some(true) if self.condition.power_fail => drive = Drive::Unknown,
                Some(true) => return Drive::Low,
                Some(false) => {}
                None => drive = Drive::Unknown,
            }
        }
        drive
    }

    /// When the clock next has something to do, if it runs: count a second, or
    /// change the square wave.
    fn next_event(&self, now: Time) -> Option<Time> {
        let tick = self.second_began + SECOND;
        self.oscillator.is_running().then(|| {
            if self.control & INTCN == 0 {
                tick.min(square(self.second_began, now, self.rate()).1)
            } else {
                tick
            }
        })
    }

    fn status(&self, now: Time) -> Byte {
        let mut byte = Byte { value: u8::from(self.en32khz) << 3, unknown: BSY };
        match self.osf(now) {
            Some(set) => byte.value |= u8::from(set) << 7,
            None => byte.unknown |= OSF,
        }
        for (bit, flag) in self.flags.into_iter().enumerate() {
            match flag {
                Some(set) => byte.value |= u8::from(set) << bit,
                None => byte.unknown |= 1 << bit,
            }
        }
        byte
    }

    /// Write the status register. A1F and A2F are only cleared, OSF too as
    /// far as the data sheet says (Status Register). BSY only reads.
    fn status_set(&mut self, value: u8) -> Result<(), ComponentFault> {
        if value & STATUS_ZERO != 0 {
            return Err(FIXED);
        }
        if value & OSF == 0 {
            self.osf = Some(false);
        } else if self.osf == Some(false) {
            return Err(ComponentFault::Undefined {
                what: "a 1 written to the DS3231's OSF while clear",
            });
        }
        self.en32khz = value & EN32KHZ != 0;
        for (bit, flag) in self.flags.iter_mut().enumerate() {
            if value >> bit & 1 == 0 {
                *flag = Some(false);
            }
        }
        Ok(())
    }
}

const FIXED: ComponentFault =
    ComponentFault::Undefined { what: "a 1 written to a bit the DS3231 gives as 0" };

/// Drive an open-drain output.
fn open_drain(high: bool) -> Drive {
    if high { Drive::HighZ } else { Drive::Low }
}

/// A square wave of `hz` whose periods start with each second from
/// `start`, low in their first halves. Its level at `now`, and when it
/// next changes. The halves start on whole picoseconds, rounded up.
fn square(start: Time, now: Time, hz: u64) -> (bool, Time) {
    let halves = 2 * hz;
    let into = (now - start).as_ps() % PS_PER_SECOND;
    let second = now - Time::from_ps(into);
    let half = into * halves / PS_PER_SECOND;
    let next = ((half + 1) * PS_PER_SECOND).div_ceil(halves);
    (half % 2 == 1, second + Time::from_ps(next))
}

/// A DS3231 on the board, for a test to look at, and to give its time and its
/// temperature.
#[derive(Clone, Debug)]
pub struct Rtc {
    registers: State<Registers>,
    wake: Signal,
    temperature: Quantity<f64>,
}

impl Rtc {
    /// The date and time the clock holds, or `None` if they are illogical.
    pub fn time(&self, sim: &mut Sim) -> Option<DateTime> {
        sim.with_state(&self.registers, |r| DateTime::decode(&r.time).map(|(time, _)| time))
    }

    /// Have the chip hold `time` now, in 24-hour mode and at the start of a
    /// second, as one that has kept it since firmware set it: its oscillator
    /// has been running, and OSF is clear.
    ///
    /// # Panics
    ///
    /// If `time` is illogical, such as 30 February.
    pub fn time_set(&self, sim: &mut Sim, time: DateTime) {
        let encoded = DateTime::decode(&time.encode(false));
        assert_eq!(encoded, Some((time, false)), "{time:?} is illogical");
        let now = sim.now();
        sim.with_state(&self.registers, |r| r.keep(time, now));
        sim.raise(self.wake);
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

/// Put a DS3231 on the board that has never had power, and that measures
/// `temperature`, in °C, which has to stay within `operating`.
///
/// The component's rails are its supplies, whatever they were.
pub fn add(
    sim: &mut Builder,
    pins: Pins,
    timing: Timing,
    operating: RangeInclusive<f64>,
    temperature: Quantity<f64>,
) -> Rtc {
    let switch = Switch::new(sim, pins.supplies);
    let registers = sim.state(Registers::new());
    let wake = sim.signal();
    let rtc = Rtc { registers: registers.clone(), wake, temperature: temperature.clone() };
    // Before the tasks of the pins, which go by what this finds.
    let supplied = registers.clone();
    sim.powered_spawn(move |cx| switch.follow(cx, supplied.clone(), wake));
    let chip = Chip { cx: sim.cx(), registers: registers.clone(), wake, operating, temperature };
    let i2c = i2c::Pins { scl: pins.scl, sda: pins.sda };
    let bus = Target::new(sim, i2c, timing.bus, &LABELS, OUTPUT.of(sim));
    sim.powered_spawn(move |cx| {
        let (mut bus, mut chip) = (bus.clone(), chip.clone());
        async move { registers::serve(cx, &mut bus, &mut chip).await }
    });
    let int_sqw = Out::new(sim, pins.int_sqw, OUTPUT.of(sim));
    let of_clock = registers.clone();
    sim.powered_spawn(move |cx| clock(cx, of_clock.clone(), wake, int_sqw.clone()));
    let out_32khz = Out::new(sim, pins.out_32khz, OUTPUT.of(sim));
    let of_32khz = registers.clone();
    sim.powered_spawn(move |cx| oscillator(cx, of_32khz.clone(), wake, out_32khz.clone()));
    let rst = Reset {
        input: In::new(sim, pins.rst).named("RST"),
        out: Out::new(sim, pins.rst, RST.of(sim)),
        timing,
        registers: registers.clone(),
        wake,
    };
    sim.powered_spawn(move |cx| rst.clone().run(cx));
    sim.spawn(move |cx| forget(cx, registers));
    rtc
}

/// Reset the registers whenever the chip loses its power.
async fn forget(cx: TaskCx, mut registers: State<Registers>) {
    loop {
        cx.while_powered(pending::<()>()).await;
        registers.with(|registers| *registers = Registers::new());
        cx.power_on().await;
    }
}

/// The documents of the parts.
const DOCUMENTS: &[Document] = &[Document::new(
    "DS3231",
    "10",
    "DS3231 Extremely Accurate I2C-Integrated RTC/TCXO/Crystal datasheet (19-5170)",
    "https://www.analog.com/media/en/technical-documentation/data-sheets/DS3231.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tHD:DAT", "Delay from SCL low to a change of SDA"),
    ("tREC", "Time from power-on to RST released"),
    ("PBDB", "Time that RST is held low after the press of a button"),
    ("tRST", "Time that RST is held low after the release of a button"),
];

/// Describes the DS3231 of one temperature range, in °C, by its ordering codes.
///
/// The supplies are those of Recommended Operating Conditions, and the
/// parameters those of AC Electrical Characteristics and Power-Switch
/// Characteristics.
macro_rules! ds3231 {
    ($(#[$doc:meta])* $part:ident, $code:literal, $operating:expr) => {
        $(#[$doc])*
        pub static $part: Description = Description {
            names: &[($code, "SO"), (concat!($code, "#"), "SO")],
            pins: &[
                "32kHz", "VCC", "INT/SQW", "RST", "NC", "NC", "NC", "NC", "NC", "NC", "NC", "NC",
                "GND", "VBAT", "SDA", "SCL",
            ],
            supply: Some(Supply {
                backup: Some(Second {
                    name: "VBAT",
                    range: Supply::vcc_to_gnd(2_300, 3_000, 5_500).range,
                }),
                ..Supply::vcc_to_gnd(2_300, 3_300, 5_500)
            }),
            outputs: &[&OUTPUT, &RST],
            contents: None,
            documents: DOCUMENTS,
            symbols: SYMBOLS,
            columns: &[Column {
                from: Voltage::from_mv(2_300),
                parameters: Table {
                    rows: &[
                        Row::between("tHD:DAT", Time::ZERO, Timing::FAST_MODE.bus.output_valid),
                        Row::delay("tREC", Time::from_ms(250), Timing::FAST_MODE.recovery),
                        Row::typical("PBDB", Timing::FAST_MODE.debounce),
                        Row::typical("tRST", Timing::FAST_MODE.reset_active),
                    ],
                },
                add: |sim, pin, parameters, _| Some(place(sim, pin, parameters, $operating)),
            }],
        };
    };
}

ds3231!(
    /// The DS3231S, for 0 °C to +70 °C.
    DS3231S,
    "DS3231S",
    0.0..=70.0
);
ds3231!(
    /// The DS3231SN, for -40 °C to +85 °C.
    DS3231SN,
    "DS3231SN",
    -40.0..=85.0
);

/// Add a DS3231 with the times of `parameters`, which measures no temperature
/// until the test sets one.
fn place(
    sim: &mut Builder,
    pin: &dyn Fn(&str) -> NetId,
    parameters: &Parameters,
    operating: RangeInclusive<f64>,
) -> Handle {
    let pins = Pins {
        scl: pin("SCL"),
        sda: pin("SDA"),
        int_sqw: pin("INT/SQW"),
        out_32khz: pin("32kHz"),
        rst: pin("RST"),
        supplies: Supplies { vcc: pin("VCC"), vbat: pin("VBAT"), gnd: pin("GND") },
    };
    let output_valid = parameters.time("tHD:DAT", sim);
    let timing = Timing {
        bus: i2c::Timing { output_valid, ..Timing::FAST_MODE.bus },
        recovery: parameters.time("tREC", sim),
        debounce: parameters.time("PBDB", sim),
        reset_active: parameters.time("tRST", sim),
    };
    let temperature = Quantity::unset(sim);
    Handle::new(add(sim, pins, timing, operating, temperature))
}

/// Count the seconds and drive INT/SQW.
async fn clock(cx: TaskCx, mut registers: State<Registers>, wake: Signal, mut int_sqw: Out) {
    loop {
        while registers.get(|r| r.oscillator.is_running() && cx.now() >= r.second_began + SECOND) {
            if let Err(fault) = registers.with(Registers::tick) {
                cx.fault(fault);
                return;
            }
        }
        let now = cx.now();
        let (drive, next) = registers.get(|r| (r.int_sqw(now), r.next_event(now)));
        int_sqw.drive(drive);
        first(next.map(|next| cx.until(next)).into_iter().chain([wake.wait()])).await;
    }
}

/// Drive 32kHz while EN32kHz is set (Status Register) and the oscillator runs.
async fn oscillator(cx: TaskCx, registers: State<Registers>, wake: Signal, mut out: Out) {
    loop {
        match registers.get(|r| (r.en32khz, r.oscillator.is_running())) {
            (true, true) => {
                let (high, next) = square(Time::ZERO, cx.now(), 32_768);
                out.drive(open_drain(high));
                first([cx.until(next), wake.wait()]).await;
            }
            (true, false) => {
                out.drive(Drive::Unknown);
                wake.wait().await;
            }
            (false, _) => {
                out.drive(Drive::HighZ);
                wake.wait().await;
            }
        }
    }
}

/// What drives RST.
#[derive(Clone)]
struct Reset {
    input: In,
    out: Out,
    timing: Timing,
    registers: State<Registers>,
    wake: Signal,
}

impl Reset {
    /// Hold RST low while VCC is below VPF, and for tREC after that if the
    /// oscillator was running (note 13). Then watch the pushbutton.
    async fn run(self, cx: TaskCx) {
        loop {
            self.out.clone().drive(Drive::Low);
            self.power_fail(false).await;
            let failed: Pin<Box<dyn Future<Output = ()> + Send>> = Box::pin(self.power_fail(true));
            first([failed, Box::pin(self.pushbutton(cx))]).await;
        }
    }

    /// Wait until VCC is below VPF, or is not.
    async fn power_fail(&self, fails: bool) {
        while self.registers.get(|r| r.condition.power_fail) != fails {
            self.wake.wait().await;
        }
    }

    /// Drive RST through its internal pull-up, and low after a press of a
    /// pushbutton (Pushbutton Reset Function).
    async fn pushbutton(&self, cx: TaskCx) {
        let (rst, timing, mut out) = (self.input, self.timing, self.out.clone());
        if self.registers.get(|r| r.recovers) {
            cx.delay(timing.recovery).await;
        }
        out.drive(Drive::PullUp);
        loop {
            rst.falling().await;
            out.drive(Drive::Low);
            cx.delay(timing.debounce).await;
            out.drive(Drive::PullUp);
            // A press already over makes RST rise as the chip lets go.
            rst.rising().await;
            out.drive(Drive::Low);
            cx.delay(timing.reset_active).await;
            out.drive(Drive::PullUp);
        }
    }
}

/// The chip as the bus sees it.
#[derive(Clone)]
struct Chip {
    cx: TaskCx,
    registers: State<Registers>,
    /// Tells the clock and the oscillator that a register changed.
    wake: Signal,
    /// The temperatures it operates at, in °C.
    operating: RangeInclusive<f64>,
    temperature: Quantity<f64>,
}

impl Chip {
    /// What CONV reads: set from when it is written until the conversion
    /// is over (Control Register).
    fn converting(&self) -> Byte {
        let now = self.cx.now();
        match self.registers.get(|r| r.conversion) {
            Some(began) if now < began + CONVERSION[0] => CONV.into(),
            Some(began) if now < began + CONVERSION[1] => Byte { value: 0, unknown: CONV },
            _ => 0.into(),
        }
    }

    /// The temperature registers 11h and 12h: the temperature in quarters
    /// of a degree, from any time a conversion could have measured it.
    fn temperature(&self) -> Result<[Byte; 2], ComponentFault> {
        let now = self.cx.now();
        let (oscillator, conversion) = self.registers.get(|r| (r.oscillator, r.conversion));
        let mut from = oscillator.measured_from(now);
        let (mut zero, mut measured) = oscillator.zero(now);
        if let Some(began) = conversion
            && now >= began + CONVERSION[1]
        {
            from = from.max(began);
            (zero, measured) = (false, true);
        }
        let mut codes = Vec::new();
        if zero {
            codes.push(0);
        }
        let temperatures = if measured { self.temperature.during(from, now) } else { Vec::new() };
        if measured && temperatures.is_empty() {
            return Err(ComponentFault::Undefined {
                what: "the temperature of a DS3231 for which the test has set none",
            });
        }
        for celsius in temperatures {
            if !self.operating.contains(&celsius) {
                return Err(ComponentFault::Undefined {
                    what: "a DS3231 temperature outside its operating range",
                });
            }
            let quarters = celsius * 4.0;
            // Within the operating range, so the casts are exact.
            codes.extend([quarters.floor() as i16, quarters.ceil() as i16]);
        }
        // The ten bits of the code, from the top of 11h.
        let bytes = |code: i16| (code << 6).to_be_bytes();
        let first = bytes(codes[0]);
        let mut unknown = [0; 2];
        for &code in &codes[1..] {
            for (index, byte) in bytes(code).into_iter().enumerate() {
                unknown[index] |= byte ^ first[index];
            }
        }
        Ok([0, 1].map(|index| Byte { value: first[index], unknown: unknown[index] }))
    }
}

const PAST_12H: ComponentFault =
    ComponentFault::Undefined { what: "a DS3231 register address past 12h" };

impl RegisterMap for Chip {
    const UNSET_POINTER: ComponentFault = ComponentFault::Undefined {
        what: "what a DS3231 reads before its register pointer is set",
    };

    /// Address Map: "the user buffers are synchronized to the internal
    /// registers on any START".
    fn started(&mut self) {
        self.registers.with(|r| r.user = r.time);
    }

    /// Power Control: an address starts the oscillator of a chip that has only
    /// had VBAT.
    fn answers_to(&mut self, address: u8) -> Result<bool, ComponentFault> {
        let answers = address == 0b110_1000;
        if answers && self.registers.get(|r| r.oscillator.started.is_none()) {
            let now = self.cx.now();
            self.registers.with(|r| r.start(now));
            self.wake.raise();
        }
        Ok(answers)
    }

    fn pointer(&self) -> Option<u8> {
        self.registers.get(|r| r.pointer)
    }

    fn pointer_set(&mut self, pointer: Option<u8>) {
        self.registers.with(|r| r.pointer = pointer);
    }

    fn next(&self, register: u8) -> u8 {
        if register >= 0x12 { 0 } else { register + 1 }
    }

    fn write(&mut self, register: u8, value: u8) -> Result<(), ComponentFault> {
        let now = self.cx.now();
        self.registers.with(|r| {
            match register {
                0x00..=0x06 => {
                    let index = usize::from(register);
                    if value & FIXED_ZERO[index] != 0 {
                        return Err(FIXED);
                    }
                    r.time[index] = value;
                    // Clock and Calendar: "The countdown chain is reset
                    // whenever the seconds register is written."
                    if register == 0 {
                        r.second_began = now;
                    }
                }
                0x07..=0x0D => r.alarms[usize::from(register - 0x07)] = Some(value),
                0x0E => {
                    if value & CONV != 0 {
                        if r.conversion.is_some_and(|began| now < began + CONVERSION[1]) {
                            return Err(ComponentFault::Undefined {
                                what: "CONV set while a DS3231 conversion may still run",
                            });
                        }
                        r.conversion = Some(now);
                    }
                    r.control = value & !CONV;
                    r.enable(now);
                }
                0x0F => r.status_set(value)?,
                0x10 => r.aging = value,
                // Read only.
                0x11 | 0x12 => {}
                _ => return Err(PAST_12H),
            }
            Ok(())
        })?;
        self.wake.raise();
        Ok(())
    }

    fn read(&mut self, register: u8) -> Result<Byte, ComponentFault> {
        match register {
            0x0E => {
                let conv = self.converting();
                let control = self.registers.get(|r| r.control);
                return Ok(Byte { value: control | conv.value, unknown: conv.unknown });
            }
            0x11 => return Ok(self.temperature()?[0]),
            0x12 => return Ok(self.temperature()?[1]),
            _ => {}
        }
        let once_written =
            |value: Option<u8>| value.map_or(Byte { value: 0, unknown: 0xFF }, Byte::from);
        let now = self.cx.now();
        self.registers.get(|r| match register {
            0x00..=0x06 => Ok(r.user[usize::from(register)].into()),
            0x07..=0x0D => Ok(once_written(r.alarms[usize::from(register - 0x07)])),
            0x0F => Ok(r.status(now)),
            0x10 => Ok(r.aging.into()),
            _ => Err(PAST_12H),
        })
    }

    /// Address Map: the user buffers are synchronized "when the register
    /// pointer rolls over to zero".
    fn read_over(&mut self, register: u8) -> Result<(), ComponentFault> {
        if register == 0x12 {
            self.started();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
