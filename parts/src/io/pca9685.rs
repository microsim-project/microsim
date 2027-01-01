//! The PCA9685: a 16-channel, 12-bit PWM controller on I²C.
//!
//! Written from NXP's data sheet PCA9685 rev 4. The chip answers to `1`
//! and the levels of A5 to A0 (section 7.1.1), to the LED All Call and
//! Sub Call addresses its registers hold, when MODE1 enables them
//! (sections 7.1.2 and 7.1.3), and to the Software Reset (section 7.6).
//! The address pins have no pull-ups and must be held high or low: one
//! that floats is a finding, and stops the run, as nobody knows whether
//! the chip answers then.
//!
//! A write sets the Control register, the pointer, and writes data from
//! there. A read sends from the pointer (section 9). The pointer is 00h
//! at power-on (figure 6), stays where it is unless MODE1.AI is set, and
//! otherwise moves on as table 4 says. Register addresses that table 4
//! reserves are not acknowledged. TestMode, FFh, "may cause
//! unpredictable results": touching it stops the run.
//!
//! # PWM
//!
//! A 12-bit counter runs from 0 to 4095 and over again, one count for
//! every PRE_SCALE + 1 cycles of the oscillator (sections 7.3.3 and
//! 7.3.5). Each channel's output is asserted when the counter reaches its
//! ON count and negated when it reaches its OFF count. LEDn_ON_H bit 4
//! makes it always on, from its ON count, and LEDn_OFF_H bit 4 always off,
//! which takes precedence (section 7.3.3). Equal ON and OFF counts, which
//! the data sheet says should never be programmed, give an output that is
//! off, as figure 9 shows.
//!
//! A write to a channel's registers takes effect at the STOP, or with
//! MODE2.OCH at the acknowledge of the last of its four registers (table
//! 6). From there it waits for the counter to start over: figures 10 and
//! 11 show the outputs change in the cycle after the registers. A write
//! to ALL_LED_ON or ALL_LED_OFF writes those registers of every channel.
//!
//! The asserted level is high, or low with MODE2.INVRT. A high is driven
//! with MODE2.OUTDRV, the default, and left to a pull-up without. While
//! OE is high the outputs are as MODE2.OUTNE says instead (section 7.4),
//! after the delays of table 15.
//!
//! # The oscillator
//!
//! The internal oscillator runs at 25 MHz typical, and the data sheet
//! gives no limits. [`Timing::oscillator`] sets its period. MODE1.EXTCLK
//! switches to the EXTCLK pin, whose rising edges the model counts, and
//! must be set as table 5 says, while SLEEP is set. It stays set until a
//! reset.
//!
//! # Sleep and restart
//!
//! The chip powers up asleep, with MODE1.SLEEP set. Setting SLEEP lets
//! the counter finish its cycle and stops it there, the outputs as they
//! were (section 7.3.1.1). Clearing it starts the oscillator, which takes
//! up to 500 µs (table 5 note 2), and the counter starts over when it has.
//! PRE_SCALE can be written only while SLEEP is set (section 7.3.5).
//!
//! A sleep while any channel is not always off sets MODE1.RESTART, and the
//! channels stay stopped until it is cleared: by writing a 1 to it, which
//! must come at least 500 µs after SLEEP was cleared, or by writing a
//! channel's registers and having them take effect (section 7.3.1.1).
//! What misses the 500 µs is a
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) finding, and so is
//! an access to the PWM registers within it, after which "timings on LEDn
//! outputs are not guaranteed" (table 5 note 2). With EXTCLK the oscillator
//! needs no time.
//!
//! A sleep after every channel was made always off is an orderly shutdown,
//! after which "the contents of all PWM registers are invalidated and
//! must be reloaded before reuse". Their ON and OFF counts read as levels
//! nobody knows until they are written again, and a channel that runs on
//! one of them stops the run.
//!
//! # Resets
//!
//! At power-on and after a Software Reset (section 7.6), the registers
//! are as tables 5 to 10 give them and the outputs low. The Software Reset
//! is the General Call address with data 06h, and acts at the STOP after
//! it. Without power the chip forgets its registers, and the power-on reset
//! sets them when the power returns (section 7.5).
//!
//! The bus interface resets itself if SDA or SCL is held low for "a
//! minimum of 25 ms" (table 15 note 1), how much more nobody says. A line
//! held low that long in a transfer to the chip stops the run.
//!
//! # Timing
//!
//! [`Timing`] has the limits of table 15 for each speed of the bus. Spike
//! suppression and the edge rate control of the outputs are not modelled.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Builder, Signal, State, TaskCx, Time, first};
use microsim_core::units::Voltage;
use microsim_core::{ComponentFault, Finding};
use microsim_proto::i2c::registers::Byte;
use microsim_proto::i2c::{self, Condition, Interrupted, Labels, Target};

use crate::description::{Column, Description, Supply};
use crate::output::{Loaded, Output, Voltages};

/// LED0 to LED15, from table 14 and the maximum current of table 13. VOL is
/// given for 2.3 V to 4.5 V.
const LED_OUTPUT: Output = Output::new(&[
    Voltages::new(2_300, LED_LOW, Loaded::limit(1_600, 10_000)),
    Voltages::new(3_000, LED_LOW, Loaded::limit(2_300, 10_000)),
    Voltages::new(4_500, LED_LOW, Loaded::limit(4_000, 10_000)),
])
.at_most(25);
const LED_LOW: Loaded = Loaded::currents(500, 25_000, 12_000);

/// SDA, from table 14. The datasheet gives no maximum current for it.
const SDA: Output = Output::new(&[
    Voltages::low(2_300, Loaded::currents(400, 28_000, 20_000)),
    Voltages::low(5_000, Loaded::currents(400, 40_000, 30_000)),
]);

/// The nets the chip's pins are on, by their names in table 3.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A5.
    pub address: [NetId; 6],
    pub scl: NetId,
    pub sda: NetId,
    /// OE, active low.
    pub oe: NetId,
    pub extclk: NetId,
    /// LED0 to LED15.
    pub led: [NetId; 16],
}

/// The chip's timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    pub bus: i2c::Timing,
    /// The period of the internal oscillator.
    pub oscillator: Time,
    /// How long the internal oscillator takes to start, at most.
    pub oscillator_start: Time,
    pub output_enable: OutputEnable,
}

/// The delays from OE to the LED outputs, by the names of table 15.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OutputEnable {
    /// tPLZ, low to off.
    pub low_to_off: Time,
    /// tPZL, off to low.
    pub off_to_low: Time,
    /// tPHZ, high to off.
    pub high_to_off: Time,
    /// tPZH, off to high.
    pub off_to_high: Time,
    /// tPLH, low to high.
    pub low_to_high: Time,
    /// tPHL, high to low.
    pub high_to_low: Time,
}

impl OutputEnable {
    /// The maxima of table 15, the same at every speed of the bus.
    pub const MAX: OutputEnable = OutputEnable {
        low_to_off: Time::from_ns(40),
        off_to_low: Time::from_ns(60),
        high_to_off: Time::from_ns(60),
        off_to_high: Time::from_ns(40),
        low_to_high: Time::from_ns(40),
        high_to_low: Time::from_ns(60),
    };

    /// The delay of a change of an output from one drive to another.
    fn delay(&self, from: Drive, to: Drive) -> Time {
        match (from, to) {
            (Drive::Low, Drive::HighZ) => self.low_to_off,
            (Drive::HighZ, Drive::Low) => self.off_to_low,
            (Drive::High, Drive::HighZ) => self.high_to_off,
            (Drive::HighZ, Drive::High) => self.off_to_high,
            (Drive::Low, Drive::High) => self.low_to_high,
            (Drive::High, Drive::Low) => self.high_to_low,
            _ => Time::ZERO,
        }
    }
}

impl Timing {
    /// The chip on a Standard-mode bus, up to 100 kHz, with the limits of
    /// table 15, the typical 25 MHz of section 1 and the 500 µs of table 5
    /// note 2.
    pub const STANDARD_MODE: Timing = Timing::on(i2c::Timing::STANDARD_MODE);

    /// The chip on a Fast-mode bus, up to 400 kHz.
    pub const FAST_MODE: Timing = Timing::on(i2c::Timing::FAST_MODE);

    /// The chip on a Fast-mode Plus bus, up to 1 MHz.
    pub const FAST_MODE_PLUS: Timing = Timing::on(i2c::Timing::FAST_MODE_PLUS);

    /// The chip on a bus whose limits are those of UM10204, which table 15
    /// repeats.
    const fn on(bus: i2c::Timing) -> Timing {
        Timing {
            bus,
            oscillator: Time::from_ns(40),
            oscillator_start: Time::from_us(500),
            output_enable: OutputEnable::MAX,
        }
    }

    /// The delays of `parameters`, for the component that `sim` builds, with
    /// the rest as in [`Timing::FAST_MODE_PLUS`].
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        let bus = i2c::Timing { output_valid: time("tVD;DAT"), ..Timing::FAST_MODE_PLUS.bus };
        Timing {
            bus,
            output_enable: OutputEnable {
                low_to_off: time("tPLZ"),
                off_to_low: time("tPZL"),
                high_to_off: time("tPHZ"),
                off_to_high: time("tPZH"),
                low_to_high: time("tPLH"),
                high_to_low: time("tPHL"),
            },
            ..Timing::FAST_MODE_PLUS
        }
    }
}

const LABELS: Labels = Labels {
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
};

const ADDRESS_NAMES: [&str; 6] = ["A0", "A1", "A2", "A3", "A4", "A5"];

/// Who reports a restart or PWM access too soon after SLEEP is cleared.
const SLEEP_TO_RESTART: &str = "500 µs, SLEEP cleared to RESTART";
const SLEEP_TO_PWM: &str = "500 µs, SLEEP cleared to a PWM register";

/// How long SDA or SCL may be held low before the bus interface may reset
/// itself (table 15 note 1).
const BUS_TIMEOUT: Time = Time::from_ms(25);

// Registers (table 4).
const MODE1: u8 = 0x00;
const MODE2: u8 = 0x01;
const SUBADR1: u8 = 0x02;
const ALLCALLADR: u8 = 0x05;
const LED0_ON_L: u8 = 0x06;
const LED15_OFF_H: u8 = 0x45;
const ALL_LED_ON_L: u8 = 0xFA;
const ALL_LED_OFF_H: u8 = 0xFD;
const PRE_SCALE: u8 = 0xFE;
const TEST_MODE: u8 = 0xFF;

// MODE1's bits (table 5).
const RESTART: u8 = 1 << 7;
const EXTCLK: u8 = 1 << 6;
const AI: u8 = 1 << 5;
const SLEEP: u8 = 1 << 4;
const ALLCALL: u8 = 1 << 0;

// MODE2's bits (table 6).
const INVRT: u8 = 1 << 4;
const OCH: u8 = 1 << 3;
const OUTDRV: u8 = 1 << 2;
const OUTNE: u8 = 0b11;

/// Bit 4 of LEDn_ON_H and LEDn_OFF_H: always on, always off (table 7).
const FULL: u8 = 1 << 4;

/// The General Call address byte, a write to `0000 000`, and the data
/// byte of a Software Reset (section 7.6).
const GENERAL_CALL: u8 = 0x00;
const SWRST: u8 = 0x06;

/// The four registers of a channel: ON_L, ON_H, OFF_L and OFF_H.
type Channel = [u8; 4];

/// A channel's registers at power-on (table 7): always off.
const CHANNEL_POWER_ON: Channel = [0, 0, 0, FULL];

/// What a channel does in a cycle of the counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Setting {
    on: u16,
    off: u16,
    full_on: bool,
    full_off: bool,
}

impl Setting {
    fn of(channel: Channel) -> Setting {
        Setting {
            on: u16::from_le_bytes([channel[0], channel[1] & 0x0F]),
            off: u16::from_le_bytes([channel[2], channel[3] & 0x0F]),
            full_on: channel[1] & FULL != 0,
            full_off: channel[3] & FULL != 0,
        }
    }

    /// The output once the counter reaches `count`, from `level`.
    fn at(self, count: u16, level: bool) -> bool {
        if self.full_off {
            return false;
        }
        let mut level = level;
        if count == self.on {
            level = true;
        }
        if count == self.off && !self.full_on {
            level = false;
        }
        level
    }

    /// The counts at which the output may change, besides 0.
    fn events(self) -> [u16; 2] {
        [self.on, self.off]
    }
}

/// What the oscillator is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Oscillator {
    Off,
    /// Starting, until it runs at the given time.
    Starting(Time),
    Running,
}

/// The chip's state, shared by its tasks.
#[derive(Clone, Debug)]
struct Registers {
    mode1: u8,
    mode2: u8,
    subadr: [u8; 3],
    allcalladr: u8,
    prescale: u8,
    channels: [Channel; 16],
    /// The registers of each channel, as bits, whose contents an orderly
    /// shutdown invalidated.
    invalid: [u8; 16],
    /// The registers of each channel written since they last took effect,
    /// as bits.
    written: [u8; 16],
    /// What the channels take at the next start of the counter.
    taken: [Channel; 16],
    pointer: Option<u8>,
    oscillator: Oscillator,
    /// When SLEEP was last cleared, while it stays clear and the internal
    /// oscillator is in use.
    woke_at: Option<Time>,
    /// Counts resets, so that the counter's task can tell one happened.
    resets: u32,
    /// A Software Reset waits for the STOP.
    reset_armed: bool,
    /// A transfer addressed to the chip is in progress.
    addressed: bool,
}

const POWER_ON: Registers = Registers {
    mode1: SLEEP | ALLCALL,
    mode2: OUTDRV,
    subadr: [0xE2, 0xE4, 0xE8],
    allcalladr: 0xE0,
    prescale: 0x1E,
    channels: [CHANNEL_POWER_ON; 16],
    invalid: [0; 16],
    written: [0; 16],
    taken: [CHANNEL_POWER_ON; 16],
    pointer: Some(0),
    oscillator: Oscillator::Off,
    woke_at: None,
    resets: 0,
    reset_armed: false,
    addressed: false,
};

impl Registers {
    fn sleeping(&self) -> bool {
        self.mode1 & SLEEP != 0
    }

    fn restart_pending(&self) -> bool {
        self.mode1 & RESTART != 0
    }

    /// Where the pointer goes after an access (table 4 remarks).
    fn next(&self, register: u8) -> u8 {
        match register {
            _ if self.mode1 & AI == 0 => register,
            LED15_OFF_H | PRE_SCALE => MODE1,
            _ => register.wrapping_add(1),
        }
    }

    /// Whether a register address exists (table 4).
    fn exists(register: u8) -> bool {
        register <= LED15_OFF_H || register >= ALL_LED_ON_L
    }

    /// The bytes of the channels a PWM register address writes: one
    /// channel's, or with ALL_LED all of them.
    fn channel_byte(register: u8) -> Option<(std::ops::Range<usize>, usize)> {
        match register {
            LED0_ON_L..=LED15_OFF_H => {
                let index = usize::from(register - LED0_ON_L);
                Some((index / 4..index / 4 + 1, index % 4))
            }
            ALL_LED_ON_L..=ALL_LED_OFF_H => Some((0..16, usize::from(register - ALL_LED_ON_L))),
            _ => None,
        }
    }

    /// Whether the PWM runs: awake, its oscillator running, and no restart
    /// pending.
    fn runs(&self) -> bool {
        !self.sleeping() && self.oscillator == Oscillator::Running && !self.restart_pending()
    }

    /// Let the channels' writes take effect, at the next start of the
    /// counter. That clears a pending restart (section 7.3.1.1).
    fn take(&mut self, channels: impl Iterator<Item = usize>) {
        for channel in channels {
            self.taken[channel] = self.channels[channel];
            self.written[channel] = 0;
        }
        self.mode1 &= !RESTART;
    }

    /// Stop the counter for sleep, at the end of its cycle. `active` is
    /// whether any channel was not always off.
    fn sleep(&mut self, active: bool) {
        self.oscillator = Oscillator::Off;
        if active {
            self.mode1 |= RESTART;
        } else {
            // An orderly shutdown: all but the always-off bits.
            self.invalid = [0b1111; 16];
        }
    }
}

/// What reads give of a channel's register that an orderly shutdown
/// invalidated: its bits nobody knows (table 7 keeps bits 7 to 5 zero).
fn invalid_bits(byte: usize) -> u8 {
    match byte {
        1 => 0x1F,
        3 => 0x0F,
        _ => 0xFF,
    }
}

/// The chip's pins and state, shared by its tasks.
#[derive(Clone)]
struct Chip {
    cx: TaskCx,
    timing: Timing,
    address: [In; 6],
    oe: In,
    extclk: In,
    sda: NetId,
    led: [Out; 16],
    registers: State<Registers>,
    /// The asserted state of each output, from the PWM.
    levels: State<[bool; 16]>,
    /// What each output was last told to drive.
    driven: State<[Drive; 16]>,
    /// Raised when the PWM may have to start, stop or start over.
    changed: Signal,
}

impl Chip {
    /// The power-on reset (section 7.5). Each task that starts with the
    /// chip's state calls it, as nothing says which of them starts first when
    /// the power returns.
    fn power_on(&mut self) {
        self.registers.with(|r| *r = POWER_ON);
        self.levels.with(|levels| *levels = [false; 16]);
    }

    /// What an output drives, for an asserted state and a level of OE.
    fn drive(mode2: u8, asserted: bool, oe: Option<bool>) -> Drive {
        let totem_pole = mode2 & OUTDRV != 0;
        let enabled = match (mode2 & INVRT != 0) ^ asserted {
            true if totem_pole => Drive::High,
            true => Drive::HighZ,
            false => Drive::Low,
        };
        let disabled = match mode2 & OUTNE {
            0b00 => Drive::Low,
            0b01 if totem_pole => Drive::High,
            _ => Drive::HighZ,
        };
        match oe {
            Some(false) => enabled,
            Some(true) => disabled,
            None if enabled == disabled => enabled,
            None => Drive::Unknown,
        }
    }

    /// Drive the outputs as the registers, the PWM and OE say, at once or
    /// after the delays of OE.
    fn update(&mut self, oe: Option<bool>, oe_changed: bool) {
        let mode2 = self.registers.get(|r| r.mode2);
        let levels = self.levels.get(|levels| *levels);
        let delays = self.timing.output_enable;
        let mut driven = self.driven.get(|driven| *driven);
        for (index, out) in self.led.iter_mut().enumerate() {
            let drive = Chip::drive(mode2, levels[index], oe);
            if drive != driven[index] {
                let delay =
                    if oe_changed { delays.delay(driven[index], drive) } else { Time::ZERO };
                out.drive_after(drive, delay);
                driven[index] = drive;
            }
        }
        self.driven.with(|old| *old = driven);
    }

    /// Drive the outputs after a change that is not OE's.
    fn apply(&mut self) {
        let oe = self.oe.bit();
        self.update(oe, false);
    }

    /// Whether the chip answers to a 7-bit address, and whether as the
    /// Software Reset.
    fn answers_to(&self, address: u8) -> Result<bool, ComponentFault> {
        let mut pins = 0;
        for (bit, input) in self.address.iter().enumerate() {
            let Some(high) = input.sample() else {
                return Err(ComponentFault::Undefined {
                    what: "whether a PCA9685 answers with an address pin that is not a plain 0 \
                           or 1",
                });
            };
            pins |= u8::from(high) << bit;
        }
        let (mode1, subadr, allcalladr) = self.registers.get(|r| (r.mode1, r.subadr, r.allcalladr));
        let sub = (0..3).any(|n| mode1 & (1 << (3 - n)) != 0 && address == subadr[n] >> 1);
        let all = mode1 & ALLCALL != 0 && address == allcalladr >> 1;
        Ok(address == 0x40 | pins || sub || all)
    }

    /// Report an access to the PWM registers within the oscillator's
    /// start (table 5 note 2).
    fn pwm_access_check(&self, register: u8) {
        let (_, soon) = self.woken();
        if Registers::channel_byte(register).is_some() && soon {
            self.report(SLEEP_TO_PWM);
        }
    }

    /// A restart must come at least 500 µs after SLEEP was cleared
    /// (section 7.3.1.1).
    fn check_restart(&self) {
        let (sleeping, soon) = self.woken();
        if sleeping || soon {
            self.report(SLEEP_TO_RESTART);
        }
    }

    /// Whether SLEEP is set, and whether the internal oscillator is still
    /// within its start.
    fn woken(&self) -> (bool, bool) {
        let now = self.cx.now();
        let (sleeping, woke_at) = self.registers.get(|r| (r.sleeping(), r.woke_at));
        (sleeping, woke_at.is_some_and(|at| now - at < self.timing.oscillator_start))
    }

    fn report(&self, by: &'static str) {
        self.cx.report(Finding::setup_time(self.sda, self.cx.now(), by));
    }

    fn write(&mut self, register: u8, value: u8) -> Result<(), ComponentFault> {
        self.pwm_access_check(register);
        match register {
            MODE1 => self.mode1_write(value)?,
            MODE2 => {
                // Bits 7 to 5 are read only (table 6).
                self.registers.with(|r| r.mode2 = value & 0x1F);
                self.apply();
            }
            // Bit 0 is read only (tables 9 and 10).
            SUBADR1..=0x04 => {
                self.registers.with(|r| r.subadr[usize::from(register - SUBADR1)] = value & 0xFE);
            }
            ALLCALLADR => self.registers.with(|r| r.allcalladr = value & 0xFE),
            PRE_SCALE => self.registers.with(|r| {
                // Blocked while awake, and at least 3 (section 7.3.5).
                if r.sleeping() {
                    r.prescale = value.max(3);
                }
            }),
            TEST_MODE => {
                return Err(ComponentFault::Undefined {
                    what: "a write to the PCA9685's TestMode register, which may cause \
                           unpredictable results",
                });
            }
            _ => {
                let (channels, byte) = Registers::channel_byte(register).expect("a PWM register");
                // Bits 7 to 5 of the high bytes are not writable (table 7).
                let value = if byte % 2 == 1 { value & 0x1F } else { value };
                self.registers.with(|r| {
                    for channel in channels {
                        r.channels[channel][byte] = value;
                        r.invalid[channel] &= !(1 << byte);
                        r.written[channel] |= 1 << byte;
                    }
                });
            }
        }
        Ok(())
    }

    fn mode1_write(&mut self, value: u8) -> Result<(), ComponentFault> {
        let now = self.cx.now();
        let was = self.registers.get(|r| r.mode1);
        if value & EXTCLK != 0 && was & EXTCLK == 0 && (was & SLEEP == 0 || value & SLEEP == 0) {
            return Err(ComponentFault::Undefined {
                what: "setting a PCA9685's EXTCLK bit other than while SLEEP is set (table 5)",
            });
        }
        if value & RESTART != 0 && was & RESTART != 0 {
            self.check_restart();
        }
        let start = self.timing.oscillator_start;
        self.registers.with(|r| {
            // RESTART clears by writing a 1, EXTCLK cannot be cleared.
            let restart = was & RESTART & !value;
            r.mode1 = restart | value & !RESTART | was & EXTCLK;
            if was & SLEEP != 0 && value & SLEEP == 0 {
                let external = r.mode1 & EXTCLK != 0;
                r.oscillator =
                    if external { Oscillator::Running } else { Oscillator::Starting(now + start) };
                r.woke_at = (!external).then_some(now);
            }
            if value & SLEEP != 0 {
                r.woke_at = None;
            }
        });
        self.changed.raise();
        Ok(())
    }

    fn read(&mut self, register: u8) -> Result<Byte, ComponentFault> {
        if register == TEST_MODE {
            return Err(ComponentFault::Undefined {
                what: "what the PCA9685's TestMode register reads",
            });
        }
        self.pwm_access_check(register);
        Ok(self.registers.get(|r| match register {
            MODE1 => r.mode1.into(),
            MODE2 => r.mode2.into(),
            SUBADR1..=0x04 => r.subadr[usize::from(register - SUBADR1)].into(),
            ALLCALLADR => r.allcalladr.into(),
            PRE_SCALE => r.prescale.into(),
            // Write only, reads zero (table 4).
            ALL_LED_ON_L..=ALL_LED_OFF_H => 0.into(),
            _ => {
                let (channels, byte) = Registers::channel_byte(register).expect("a PWM register");
                let channel = channels.start;
                let unknown =
                    if r.invalid[channel] >> byte & 1 != 0 { invalid_bits(byte) } else { 0 };
                Byte { value: r.channels[channel][byte] & !unknown, unknown }
            }
        }))
    }

    /// At the acknowledge of a write with MODE2.OCH: the channels whose
    /// four registers have all been written take them (table 6 note 3).
    fn acknowledged_write(&mut self) {
        let restarted = self.registers.with(|r| {
            if r.mode2 & OCH == 0 {
                return false;
            }
            let complete: Vec<usize> = (0..16).filter(|&c| r.written[c] == 0b1111).collect();
            let any = !complete.is_empty();
            r.take(complete.into_iter());
            any
        });
        if restarted {
            self.changed.raise();
        }
    }

    /// At a STOP: the writes take effect without MODE2.OCH (table 6 note
    /// 2), and a Software Reset happens.
    fn stopped(&mut self) {
        if self.registers.get(|r| r.reset_armed) {
            self.reset();
            return;
        }
        let restarted = self.registers.with(|r| {
            if r.mode2 & OCH != 0 || r.written.iter().all(|&written| written == 0) {
                return false;
            }
            r.take(0..16);
            true
        });
        if restarted {
            self.changed.raise();
        }
    }

    /// Reset to the state at power-on, outputs low (section 7.6).
    fn reset(&mut self) {
        self.registers.with(|r| *r = Registers { resets: r.resets + 1, ..POWER_ON });
        self.levels.with(|levels| *levels = [false; 16]);
        self.apply();
        self.changed.raise();
    }
}

/// Put a PCA9685 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = LED_OUTPUT.of(sim);
    let chip = Chip {
        cx: sim.cx(),
        timing,
        address: std::array::from_fn(|bit| {
            In::new(sim, pins.address[bit]).named(ADDRESS_NAMES[bit])
        }),
        oe: In::new(sim, pins.oe).named("OE"),
        extclk: In::new(sim, pins.extclk).named("EXTCLK"),
        sda: pins.sda,
        led: pins.led.map(|net| Out::delayed(sim, net, Time::ZERO, &through)),
        registers: sim.state(POWER_ON),
        levels: sim.state([false; 16]),
        driven: sim.state([Drive::HighZ; 16]),
        changed: sim.signal(),
    };
    let bus_pins = i2c::Pins { scl: pins.scl, sda: pins.sda };
    let bus = Target::new(sim, bus_pins, timing.bus, &LABELS, SDA.of(sim));
    let served = chip.clone();
    sim.powered_spawn(move |cx| {
        let (mut bus, mut chip) = (bus.clone(), served.clone());
        async move {
            if let Err(fault) = serve(&mut bus, &mut chip).await {
                cx.fault(fault);
            }
        }
    });
    let counter = chip.clone();
    sim.powered_spawn(move |cx| {
        let mut chip = counter.clone();
        async move {
            chip.power_on();
            if let Err(fault) = count(&mut chip).await {
                cx.fault(fault);
            }
        }
    });
    let enabled = chip.clone();
    sim.powered_spawn(move |_| {
        let mut chip = enabled.clone();
        async move {
            chip.power_on();
            chip.driven.with(|driven| *driven = [Drive::HighZ; 16]);
            oe_watch(&mut chip).await;
        }
    });
    for net in [pins.scl, pins.sda] {
        let line = In::new(sim, net);
        let registers = chip.registers.clone();
        sim.powered_spawn(move |cx| bus_timeout_watch(cx, line, registers.clone()));
    }
}

/// Drive the outputs as OE says, after its delays.
async fn oe_watch(chip: &mut Chip) {
    // Power-on: the outputs are low (table 6 note 1).
    let oe = chip.oe.sample();
    chip.update(oe, false);
    loop {
        chip.oe.changed().await;
        let oe = chip.oe.sample();
        chip.update(oe, true);
    }
}

/// Stop the run when SDA or SCL is held low long enough for the bus
/// interface to reset itself in a transfer to the chip.
async fn bus_timeout_watch(cx: TaskCx, line: In, registers: State<Registers>) {
    loop {
        if line.level() != Level::Low {
            line.changed().await;
            continue;
        }
        if cx.within(BUS_TIMEOUT, line.changed()).await.is_none() && registers.get(|r| r.addressed)
        {
            cx.fault(ComponentFault::Unmodelled {
                what: "the PCA9685's bus time-out, with SDA or SCL held low for 25 ms",
            });
            return;
        }
        if line.level() == Level::Low {
            line.changed().await;
        }
    }
}

/// Take part in the transfers on the bus, for ever.
async fn serve(bus: &mut Target, chip: &mut Chip) -> Result<(), ComponentFault> {
    loop {
        if bus.condition().await == Condition::Stop {
            chip.stopped();
            continue;
        }
        chip.registers.with(|r| r.reset_armed = false);
        let ended = transfer(bus, chip).await;
        chip.registers.with(|r| r.addressed = false);
        if ended? == Some(Condition::Stop) {
            chip.stopped();
        }
    }
}

/// One transfer, from just after its START. Returns the condition that
/// ended it, if it waited for one.
async fn transfer(bus: &mut Target, chip: &mut Chip) -> Result<Option<Condition>, ComponentFault> {
    let ended = |interrupted: Interrupted| Ok(Some(interrupted.by));
    let address = match bus.receive().await {
        Ok(address) => address,
        Err(interrupted) => return ended(interrupted),
    };
    if address == GENERAL_CALL {
        return software_reset(bus, chip).await;
    }
    if !chip.answers_to(address >> 1)? {
        return Ok(None);
    }
    if let Err(interrupted) = bus.respond(true).await {
        return ended(interrupted);
    }
    chip.registers.with(|r| r.addressed = true);
    let result = if address & 1 == 0 { write(bus, chip).await } else { read(bus, chip).await };
    match result {
        Ok(Ok(())) => Ok(None),
        Ok(Err(interrupted)) => ended(interrupted),
        Err(fault) => Err(fault),
    }
}

/// The Software Reset (section 7.6): the General Call address, then 06h,
/// each acknowledged, then the STOP. Other data is not acknowledged.
async fn software_reset(
    bus: &mut Target,
    chip: &mut Chip,
) -> Result<Option<Condition>, ComponentFault> {
    let interrupted = async {
        bus.respond(true).await?;
        let byte = bus.receive().await?;
        bus.respond(byte == SWRST).await?;
        if byte == SWRST {
            chip.registers.with(|r| r.reset_armed = true);
        }
        // Further bytes are not acknowledged, and break the format.
        loop {
            bus.receive().await?;
            chip.registers.with(|r| r.reset_armed = false);
            bus.respond(false).await?;
        }
    };
    let interrupted: Result<(), Interrupted> = interrupted.await;
    Ok(interrupted.err().map(|interrupted| interrupted.by))
}

/// A write: the Control register, then data for as long as the controller
/// sends it. A byte that a START or STOP cuts short is not written.
async fn write(
    bus: &mut Target,
    chip: &mut Chip,
) -> Result<Result<(), Interrupted>, ComponentFault> {
    let register = match bus.receive().await {
        Ok(register) => register,
        Err(interrupted) => return Ok(Err(interrupted)),
    };
    let exists = Registers::exists(register);
    if exists {
        chip.registers.with(|r| r.pointer = Some(register));
    }
    if let Err(interrupted) = bus.respond(exists).await {
        return Ok(Err(interrupted));
    }
    if !exists {
        return Ok(Ok(()));
    }
    loop {
        let value = match bus.receive().await {
            Ok(value) => value,
            Err(interrupted) => return Ok(Err(interrupted)),
        };
        let register = chip.registers.get(|r| r.pointer).expect("a write sets the pointer");
        chip.write(register, value)?;
        if let Err(interrupted) = bus.acknowledge(true).await {
            return Ok(Err(interrupted));
        }
        chip.acknowledged_write();
        if let Err(interrupted) = bus.ninth_clock_end().await {
            return Ok(Err(interrupted));
        }
        chip.registers.with(|r| r.pointer = Some(r.next(register)));
    }
}

/// A read: data from the pointer on, for as long as the controller
/// acknowledges it.
async fn read(
    bus: &mut Target,
    chip: &mut Chip,
) -> Result<Result<(), Interrupted>, ComponentFault> {
    loop {
        let Some(register) = chip.registers.get(|r| r.pointer) else {
            return Err(ComponentFault::Undefined {
                what: "what a PCA9685 reads after a read cut short in the middle of a byte",
            });
        };
        let byte = chip.read(register)?;
        match bus.transmit(byte.value, byte.unknown).await {
            Ok(()) => {}
            Err(interrupted) if interrupted.bits == 0 => return Ok(Err(interrupted)),
            Err(interrupted) => {
                chip.registers.with(|r| r.pointer = None);
                return Ok(Err(interrupted));
            }
        }
        chip.registers.with(|r| r.pointer = Some(r.next(register)));
        match bus.acknowledged().await {
            Ok(true) => {}
            Ok(false) => return Ok(Ok(())),
            Err(interrupted) => return Ok(Err(interrupted)),
        }
    }
}

/// Run the PWM counter, for ever.
async fn count(chip: &mut Chip) -> Result<(), ComponentFault> {
    loop {
        let resets = chip.registers.get(|r| r.resets);
        // Wait for the oscillator, and for no restart to be pending.
        let now = chip.cx.now();
        let ready = chip.registers.with(|r| {
            if let Oscillator::Starting(at) = r.oscillator
                && at <= now
            {
                r.oscillator = Oscillator::Running;
            }
            r.runs()
        });
        if !ready {
            match chip.registers.get(|r| r.oscillator) {
                Oscillator::Starting(at) => {
                    first([chip.cx.until(at), chip.changed.wait()]).await;
                }
                _ => {
                    chip.changed.wait().await;
                }
            }
            continue;
        }
        if cycle(chip, resets).await? {
            continue;
        }
        // At the end of a cycle: SLEEP stops the counter here.
        chip.registers.with(|r| {
            if r.sleeping() {
                let active = r.taken.iter().any(|&channel| !Setting::of(channel).full_off);
                r.sleep(active);
            }
        });
    }
}

/// One cycle of the counter, from 0 to 4095. Returns whether a reset cut
/// it short.
async fn cycle(chip: &mut Chip, resets: u32) -> Result<bool, ComponentFault> {
    let (taken, invalid, prescale, external) =
        chip.registers.get(|r| (r.taken, r.invalid, r.prescale, r.mode1 & EXTCLK != 0));
    let settings = taken.map(Setting::of);
    for (setting, invalid) in settings.iter().zip(invalid) {
        if !setting.full_off && invalid != 0 {
            return Err(ComponentFault::Undefined {
                what: "PWM from PCA9685 registers that an orderly shutdown invalidated",
            });
        }
    }
    let mut counts: Vec<u16> = settings.iter().flat_map(|setting| setting.events()).collect();
    counts.push(0);
    counts.sort_unstable();
    counts.dedup();
    let cycles_per_count = u64::from(prescale) + 1;
    let start = chip.cx.now();
    let mut edges = 0;
    for count in counts.into_iter().chain([4096]) {
        let due = u64::from(count) * cycles_per_count;
        let reset = if external {
            wait_edges(chip, &mut edges, due, resets).await?
        } else {
            let at = start + chip.timing.oscillator * due;
            wait_until(chip, at, resets).await
        };
        if reset {
            return Ok(true);
        }
        if count == 4096 {
            break;
        }
        chip.levels.with(|levels| {
            for (level, setting) in levels.iter_mut().zip(settings) {
                *level = setting.at(count, *level);
            }
        });
        chip.apply();
    }
    Ok(false)
}

/// Wait until `at`, or a reset. Returns whether a reset came.
async fn wait_until(chip: &Chip, at: Time, resets: u32) -> bool {
    loop {
        if chip.registers.get(|r| r.resets) != resets {
            return true;
        }
        if chip.cx.now() >= at {
            return false;
        }
        first([chip.cx.until(at), chip.changed.wait()]).await;
    }
}

/// Count rising edges of EXTCLK up to `due`, or wait for a reset.
/// Returns whether a reset came.
async fn wait_edges(
    chip: &Chip,
    edges: &mut u64,
    due: u64,
    resets: u32,
) -> Result<bool, ComponentFault> {
    loop {
        if chip.registers.get(|r| r.resets) != resets {
            return Ok(true);
        }
        if *edges >= due {
            return Ok(false);
        }
        first([chip.extclk.changed(), chip.changed.wait()]).await;
        if chip.extclk.changed_at() != chip.cx.now() {
            continue;
        }
        // A change to high from a plain low: a level that is not a plain
        // 0 or 1 stops the run when it comes.
        match chip.extclk.sample() {
            Some(true) => *edges += 1,
            Some(false) => {}
            None => {
                return Err(ComponentFault::Undefined {
                    what: "whether a PCA9685 counts an EXTCLK edge at an unclear level",
                });
            }
        }
    }
}

/// The delays of table 15, on a Fast-mode Plus bus. Those of the outputs have
/// the longest only.
const PARAMETERS: Table = Table {
    rows: &[
        Row::between("tVD;DAT", Time::from_ns(50), Timing::FAST_MODE_PLUS.bus.output_valid),
        Row::at_most("tPLZ", OutputEnable::MAX.low_to_off),
        Row::at_most("tPZL", OutputEnable::MAX.off_to_low),
        Row::at_most("tPHZ", OutputEnable::MAX.high_to_off),
        Row::at_most("tPZH", OutputEnable::MAX.off_to_high),
        Row::at_most("tPLH", OutputEnable::MAX.low_to_high),
        Row::at_most("tPHL", OutputEnable::MAX.high_to_low),
    ],
};

/// What the LED outputs are called.
const LED: [&str; 16] = [
    "LED0", "LED1", "LED2", "LED3", "LED4", "LED5", "LED6", "LED7", "LED8", "LED9", "LED10",
    "LED11", "LED12", "LED13", "LED14", "LED15",
];

/// NXP's PCA9685, on a bus of up to 1 MHz.
///
/// Its names are those of table 1 without the HVQFN28, whose pins are numbered
/// otherwise. Its supply is that of table 14, which names no typical one.
pub static PCA9685: Description = Description {
    names: &[("PCA9685PW", "SOT361-1"), ("PCA9685PW/Q900", "SOT361-1")],
    pins: &[
        "A0", "A1", "A2", "A3", "A4", "LED0", "LED1", "LED2", "LED3", "LED4", "LED5", "LED6",
        "LED7", "VSS", "LED8", "LED9", "LED10", "LED11", "LED12", "LED13", "LED14", "LED15", "OE",
        "A5", "EXTCLK", "SCL", "SDA", "VDD",
    ],
    supply: Some(Supply { vcc: "VDD", gnd: "VSS", ..Supply::vcc_to_gnd_between(2_300, 5_500) }),
    outputs: &[&LED_OUTPUT, &SDA],
    contents: None,
    documents: &[Document::new(
        "PCA9685",
        "4",
        "PCA9685 16-channel, 12-bit PWM Fm+ I2C-bus LED controller, product data sheet",
        "https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf",
    )],
    symbols: &[
        ("tVD;DAT", "Delay from SCL low to SDA valid"),
        ("tPLZ", "Delay of an LED output from low to off"),
        ("tPZL", "Delay of an LED output from off to low"),
        ("tPHZ", "Delay of an LED output from high to off"),
        ("tPZH", "Delay of an LED output from off to high"),
        ("tPLH", "Delay of an LED output from low to high"),
        ("tPHL", "Delay of an LED output from high to low"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(2_300),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        address: ADDRESS_NAMES.map(pin),
        scl: pin("SCL"),
        sda: pin("SDA"),
        oe: pin("OE"),
        extclk: pin("EXTCLK"),
        led: LED.map(pin),
    }
}

#[cfg(test)]
mod tests;
