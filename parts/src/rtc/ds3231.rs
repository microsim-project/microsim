//! The DS3231: a real-time clock on I²C.
//!
//! Written from Maxim's data sheet 19-5170 rev 10. The chip answers to
//! `1101000` (Slave receiver mode). A write sets the register pointer and
//! writes data from there. A read sends from the pointer. The registers are
//! those of figure 1, and the pointer wraps from 12h to 00h (Address Map).
//!
//! # The chip at time zero
//!
//! The chip comes onto VCC at time zero, after keeping time on its battery.
//! Its oscillator runs, and it holds the date and time [`add`] is given, at
//! the start of a second. OSF is clear, and the control register and
//! EN32kHz have their power-on values, as after firmware that set only the
//! time. VBAT and the switch between supplies are not modelled, nor are
//! EOSC and BBSQW, which only act on the battery. They hold what is
//! written.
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
//! RST is held low for tREC from time zero. After that, a press of a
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
//! - a temperature outside the operating range of -40 °C to +85 °C.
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
//! - BSY, as temperature conversions run every 64 seconds from a time the data
//!   sheet does not give.

use microsim_core::ComponentFault;
use microsim_core::sim::net::{Drive, NetId, Resistances};
use microsim_core::sim::{Builder, Quantity, Signal, Sim, State, TaskCx, Time, first};
use microsim_logic::{In, Out};

use microsim_logic::i2c::registers::{self, Byte, RegisterMap};
use microsim_logic::i2c::{self, Labels, Requirements, Target};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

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
    osf: bool,
    en32khz: bool,
    /// A1F and A2F, where known.
    flags: [Option<bool>; 2],
    aging: u8,
    /// When CONV last started a conversion.
    conversion: Option<Time>,
    /// When the second the time registers hold began.
    second_began: Time,
    pointer: Option<u8>,
}

impl Registers {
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
        if self.control & INTCN == 0 {
            return open_drain(square(self.second_began, now, self.rate()).0);
        }
        let enabled = [self.control & A1IE != 0, self.control & A2IE != 0];
        let mut drive = Drive::HighZ;
        for (flag, enabled) in self.flags.into_iter().zip(enabled) {
            match flag {
                _ if !enabled => {}
                Some(true) => return Drive::Low,
                Some(false) => {}
                None => drive = Drive::Unknown,
            }
        }
        drive
    }

    /// When the clock next has something to do: count a second, or change
    /// the square wave.
    fn next_event(&self, now: Time) -> Time {
        let tick = self.second_began + SECOND;
        if self.control & INTCN == 0 {
            tick.min(square(self.second_began, now, self.rate()).1)
        } else {
            tick
        }
    }

    fn status(&self) -> Byte {
        let mut byte = Byte { value: 0, unknown: BSY };
        byte.value |= u8::from(self.osf) << 7 | u8::from(self.en32khz) << 3;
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
    fn set_status(&mut self, value: u8) -> Result<(), ComponentFault> {
        if value & STATUS_ZERO != 0 {
            return Err(FIXED);
        }
        if value & OSF == 0 {
            self.osf = false;
        } else if !self.osf {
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

/// A DS3231 on the board, for a test to look at.
pub struct Rtc {
    registers: State<Registers>,
}

impl Rtc {
    /// The date and time the clock holds, or `None` if they are illogical.
    pub fn time(&self, sim: &mut Sim) -> Option<DateTime> {
        sim.with_state(&self.registers, |r| DateTime::decode(&r.time).map(|(time, _)| time))
    }
}

/// Put a DS3231 on the board that holds `time`, in 24-hour mode, at time
/// zero, and measures `temperature`, in °C.
///
/// # Panics
///
/// If `time` is illogical, such as 30 February.
pub fn add(
    sim: &mut Builder,
    pins: Pins,
    timing: Timing,
    time: DateTime,
    temperature: Quantity<f64>,
) -> Rtc {
    let registers = time.encode(false);
    assert_eq!(DateTime::decode(&registers), Some((time, false)), "{time:?} is illogical");
    let registers = sim.state(Registers {
        time: registers,
        user: registers,
        alarms: [None; 7],
        control: CONTROL_AT_POWER_ON,
        osf: false,
        en32khz: true,
        flags: [None; 2],
        aging: 0,
        conversion: None,
        second_began: Time::ZERO,
        pointer: None,
    });
    let wake = sim.signal();
    let mut chip = Chip { cx: sim.cx(), registers: registers.clone(), wake, temperature };
    let mut bus = Target::new(
        sim,
        i2c::Pins { scl: pins.scl, sda: pins.sda },
        timing.bus,
        &LABELS,
        RESISTANCES,
    );
    sim.spawn(move |cx| async move { registers::serve(cx, &mut bus, &mut chip).await });
    let int_sqw = Out::new(sim, pins.int_sqw, RESISTANCES);
    let clock_registers = registers.clone();
    sim.spawn(move |cx| clock(cx, clock_registers, wake, int_sqw));
    let out_32khz = Out::new(sim, pins.out_32khz, RESISTANCES);
    let khz_registers = registers.clone();
    sim.spawn(move |cx| oscillator(cx, khz_registers, wake, out_32khz));
    let rst = (In::new(sim, pins.rst).named("RST"), Out::new(sim, pins.rst, RESISTANCES));
    sim.spawn(move |cx| reset(cx, rst.0, rst.1, timing));
    Rtc { registers }
}

/// Count the seconds and drive INT/SQW.
async fn clock(cx: TaskCx, mut registers: State<Registers>, wake: Signal, mut int_sqw: Out) {
    loop {
        while cx.now() >= registers.get(|r| r.second_began) + SECOND {
            if let Err(fault) = registers.with(Registers::tick) {
                cx.fault(fault);
                return;
            }
        }
        let now = cx.now();
        let (drive, next) = registers.get(|r| (r.int_sqw(now), r.next_event(now)));
        int_sqw.drive(drive);
        first([cx.until(next), wake.wait()]).await;
    }
}

/// Drive 32kHz while EN32kHz is set (Status Register).
async fn oscillator(cx: TaskCx, registers: State<Registers>, wake: Signal, mut out: Out) {
    loop {
        if registers.get(|r| r.en32khz) {
            let (high, next) = square(Time::ZERO, cx.now(), 32_768);
            out.drive(open_drain(high));
            first([cx.until(next), wake.wait()]).await;
        } else {
            out.drive(Drive::HighZ);
            wake.wait().await;
        }
    }
}

/// Drive RST: low for tREC from power-on, then through its internal
/// pull-up, and low again after a press of a pushbutton (Pushbutton Reset
/// Function).
async fn reset(cx: TaskCx, rst: In, mut out: Out, timing: Timing) {
    out.drive(Drive::Low);
    cx.delay(timing.recovery).await;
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

/// The chip as the bus sees it.
struct Chip {
    cx: TaskCx,
    registers: State<Registers>,
    /// Tells the clock and the oscillator that a register changed.
    wake: Signal,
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
        let span = CONVERSION_PERIOD + CONVERSION[1];
        let mut from = if now > span { now - span } else { Time::ZERO };
        if let Some(began) = self.registers.get(|r| r.conversion)
            && now >= began + CONVERSION[1]
        {
            from = from.max(began);
        }
        let mut codes = Vec::new();
        for celsius in self.temperature.during(from, now) {
            if !(-40.0..=85.0).contains(&celsius) {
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

    fn answers_to(&mut self, address: u8) -> Result<bool, ComponentFault> {
        Ok(address == 0b110_1000)
    }

    fn pointer(&self) -> Option<u8> {
        self.registers.get(|r| r.pointer)
    }

    fn set_pointer(&mut self, pointer: Option<u8>) {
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
                }
                0x0F => r.set_status(value)?,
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
        self.registers.get(|r| match register {
            0x00..=0x06 => Ok(r.user[usize::from(register)].into()),
            0x07..=0x0D => Ok(match r.alarms[usize::from(register - 0x07)] {
                Some(value) => value.into(),
                None => Byte { value: 0, unknown: 0xFF },
            }),
            0x0F => Ok(r.status()),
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
