//! CLOCK, the clock control.
//!
//! 4413_417 v1.11 section 5.4.
//!
//! # The high frequency clock
//!
//! The chip runs from the internal oscillator, HFINT, until firmware starts the
//! crystal oscillator, HFXO, for which the board needs a crystal of 32 MHz with
//! its load capacitors between XC1 and XC2. HFXO is started after the power-up
//! time and HFXODEBOUNCE. The power-up time is the crystal's start-up time, or
//! else [`HFXO_POWER_UP`].
//!
//! Both sources are 64 MHz here. On the chip HFINT may be 8 % off (section
//! 5.4.4.1). HFCLKSTAT says that the clock runs, as it has to for the core to
//! read it.
//!
//! # The low frequency clock
//!
//! It comes from the RC oscillator, LFRC, from a crystal of 32.768 kHz between
//! XL1 and XL2, LFXO, or from the high frequency clock, LFSYNT. LFRC takes
//! [`LFRC_START`]. LFXO takes the crystal's start-up time, or else
//! [`LFXO_START`], and LFRC runs in its place until then. The document gives no
//! time for LFSYNT, which starts at once here. All of them have their nominal
//! frequency.
//!
//! # The calibration of the LFRC
//!
//! It changes nothing here, as the LFRC has its nominal frequency. The document
//! gives no time for it, so it takes [`CALIBRATION`], as measured. The
//! calibration timer tells with CTSTARTED and CTSTOPPED at once that it was
//! started or stopped.
//!
//! # A second start
//!
//! A start of an oscillator that runs already generates its event again at
//! once, as it was seen to on an nRF52840-QIAA-D. The document does not say so.
//!
//! # What has no model, and faults
//!
//! LFRC's ultra-low power mode, an external clock on XL1, and the trace port.
//!
//! What the document does not allow or define is a fault too: starting an
//! oscillator that still starts, stopping the low frequency clock before it
//! runs, and changing LFCLKSRC while it does. So are a calibration without the
//! LFRC or the HFXO running, or stopping one of them before DONE, and the
//! calibration timer without the low frequency clock or with an interval of 0.
// TODO: check on hardware what a second HFCLKSTART or LFCLKSTART does before
// the event of the first.

use microsim_core::chip::oscillator::{Pins, crystal_circuit};
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use crate::Shared;
use crate::interface::{Io, Refused};
use crate::lfclk::{LFRC_START, lfclk_set};

const HFCLKSTART: u32 = 0x000;
const HFCLKSTOP: u32 = 0x004;
const LFCLKSTART: u32 = 0x008;
const LFCLKSTOP: u32 = 0x00C;
const CAL: u32 = 0x010;
const CTSTART: u32 = 0x014;
const CTSTOP: u32 = 0x018;
const HFCLKSTARTED: u32 = 0x100;
const LFCLKSTARTED: u32 = 0x104;
const DONE: u32 = 0x10C;
const CTTO: u32 = 0x110;
const CTSTARTED: u32 = 0x128;
const CTSTOPPED: u32 = 0x12C;
const HFCLKRUN: u32 = 0x408;
const HFCLKSTAT: u32 = 0x40C;
const LFCLKRUN: u32 = 0x414;
const LFCLKSTAT: u32 = 0x418;
const LFCLKSRCCOPY: u32 = 0x41C;
const LFCLKSRC: u32 = 0x518;
const HFXODEBOUNCE: u32 = 0x528;
const CTIV: u32 = 0x538;
const TRACECONFIG: u32 = 0x55C;
const LFRCMODE: u32 = 0x5B4;

/// The events that only a power-on or brownout reset clears, by erratum 36
/// (4413_679 v1.4 section 3.2).
pub(crate) const RETAINED: [u32; 2] = [DONE, CTTO];

/// STATE of HFCLKSTAT and LFCLKSTAT.
const RUNNING: u32 = 1 << 16;
/// SRC of HFCLKSTAT.
const XTAL: u32 = 1;

/// SRC, BYPASS and EXTERNAL of LFCLKSRC.
const SRC: u32 = 3;
const BYPASS: u32 = 1 << 16;
const EXTERNAL: u32 = 1 << 17;

/// The power-up time of the HFXO, tPOWER_X32M, with a crystal that gives none
/// of its own: that of an Epson TSX-3225, for which HFXODEBOUNCE is right after
/// reset (sections 5.4.4.2 and 5.4.3.22).
const HFXO_POWER_UP: Time = Time::from_us(50);
/// The unit of HFXODEBOUNCE: "Debounce time = HFXODEBOUNCE * 16 µs."
const DEBOUNCE: u64 = 16;
/// tSTART_LFXO, with a crystal that gives no time of its own.
const LFXO_START: Time = Time::from_ms(250);
/// The time that a calibration of the LFRC takes, as measured on an
/// nRF52840-QIAA-D: 31 765 to 31 768 µs.
const CALIBRATION: Time = Time::from_us(31_768);
/// The unit of CTIV, "in multiple of 0.25 seconds".
const INTERVAL: u64 = 250;

const HFXO_HZ: u64 = 32_000_000;
const LFXO_HZ: u64 = 32_768;

/// The crystal oscillator of the high frequency clock.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Hfxo {
    Off,
    /// It is started at this cycle.
    Starting(u64),
    On,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Source {
    Rc,
    Xtal,
    Synth,
}

/// The low frequency clock, once LFCLKSTART was triggered.
#[derive(Clone, Copy)]
struct Lfclk {
    source: Source,
    /// The cycle from which it runs from its source. Before the crystal does,
    /// the LFRC runs.
    started: u64,
    /// LFCLKSTARTED was generated.
    told: bool,
}

#[derive(Clone)]
pub(crate) struct Clock {
    /// XC1 and XC2, and XL1 and XL2.
    hfxo_pins: Pins,
    lfxo_pins: Pins,
    hfxo: Hfxo,
    lfclk: Option<Lfclk>,
    lfclksrc: u32,
    /// LFCLKSRCCOPY.
    copy: u32,
    debounce: u32,
    ctiv: u32,
    /// The cycle at which the calibration is done.
    calibrated: Option<u64>,
    /// The cycle at which the calibration timer reaches 0.
    timeout: Option<u64>,
}

/// The time that the crystal of `hz` between `pins` takes to start, or `none`
/// where it does not say. `by` is the oscillator, `without` what a board
/// without the crystal is, and `other` what one with a crystal of another
/// frequency has.
fn start_up(
    pins: Pins,
    hz: u64,
    none: Time,
    [by, without, other]: [&'static str; 3],
    bus: &mut BusCx,
) -> Result<Time, Refused> {
    let circuit = crystal_circuit(bus.nets, pins)?.ok_or(Refused::Unmodelled(without))?;
    if circuit.crystal.frequency.as_hz() != hz {
        return Err(Refused::Circuit { part: circuit.component, what: other });
    }
    for finding in circuit.missing_capacitors(pins, bus.time(), by) {
        bus.report(finding);
    }
    Ok(circuit.crystal.start_up.unwrap_or(none))
}

/// The cycle at which `time` from now is over.
fn after(time: Time, bus: &BusCx) -> u64 {
    bus.clock.edge_at_or_after(bus.time() + time)
}

impl Clock {
    pub fn new(hfxo_pins: Pins, lfxo_pins: Pins) -> Clock {
        Clock {
            hfxo_pins,
            lfxo_pins,
            hfxo: Hfxo::Off,
            lfclk: None,
            lfclksrc: 0,
            copy: 0,
            debounce: 0x10,
            ctiv: 0,
            calibrated: None,
            timeout: None,
        }
    }

    /// Generate the events of the oscillators that have started by now, and of
    /// the calibration and its timer.
    pub fn catch_up(&mut self, io: &mut Io) {
        let now = io.bus.cycle;
        if matches!(self.hfxo, Hfxo::Starting(at) if at <= now) {
            self.hfxo = Hfxo::On;
            io.bus.shared_mut::<Shared>().hfxo = true;
            io.event(HFCLKSTARTED);
        }
        if let Some(lfclk) = &mut self.lfclk
            && !lfclk.told
            && lfclk.started <= now
        {
            lfclk.told = true;
            io.event(LFCLKSTARTED);
        }
        if self.calibrated.take_if(|at| *at <= now).is_some() {
            io.event(DONE);
        }
        if self.timeout.take_if(|at| *at <= now).is_some() {
            io.event(CTTO);
        }
    }

    /// The cycle at which the next of these events comes.
    pub fn next(&self) -> Option<u64> {
        let hfxo = match self.hfxo {
            Hfxo::Starting(at) => Some(at),
            _ => None,
        };
        let lfclk = self.lfclk.filter(|lfclk| !lfclk.told).map(|lfclk| lfclk.started);
        [hfxo, lfclk, self.calibrated, self.timeout].into_iter().flatten().min()
    }

    /// Whether HFXO is started, which has the high frequency clock run while
    /// the core sleeps.
    pub fn is_hfxo_started(&self) -> bool {
        self.hfxo != Hfxo::Off
    }

    fn hfxo_start(&mut self, io: &mut Io) -> Result<(), Refused> {
        match self.hfxo {
            Hfxo::Off => {}
            Hfxo::On => {
                io.event(HFCLKSTARTED);
                return Ok(());
            }
            Hfxo::Starting(_) => {
                return Err(Refused::Undefined("HFCLKSTART while the HFXO starts"));
            }
        }
        let texts = [
            "the HFXO",
            "the HFXO on a board without a crystal between XC1 and XC2",
            "a crystal for the HFXO of other than 32 MHz",
        ];
        let power_up = start_up(self.hfxo_pins, HFXO_HZ, HFXO_POWER_UP, texts, io.bus)?;
        let debounce = Time::from_us(u64::from(self.debounce) * DEBOUNCE);
        self.hfxo = Hfxo::Starting(after(power_up + debounce, io.bus));
        Ok(())
    }

    /// Start the low frequency clock from what LFCLKSRC says, by table 8.
    fn lfclk_start(&mut self, io: &mut Io) -> Result<(), Refused> {
        match self.lfclk {
            None => {}
            Some(Lfclk { told: true, .. }) => {
                io.event(LFCLKSTARTED);
                return Ok(());
            }
            Some(_) => return Err(Refused::Undefined("LFCLKSTART while the LFCLK starts")),
        }
        let source = match (self.lfclksrc & SRC, self.lfclksrc & (EXTERNAL | BYPASS)) {
            (0, 0) => Source::Rc,
            (1, 0) => Source::Xtal,
            (2, 0) => Source::Synth,
            (1, bits) if bits & EXTERNAL != 0 => {
                return Err(Refused::Unmodelled("the LFCLK from an external clock"));
            }
            _ => return Err(Refused::Undefined("an LFCLKSRC that table 8 says not to use")),
        };
        let now = io.bus.cycle;
        // The watchdog may have it running.
        let is_running = io.bus.shared::<Shared>().lfclk.is_running(now);
        let rc = if is_running { now } else { after(LFRC_START, io.bus) };
        let (runs, started) = match source {
            Source::Rc => (rc, rc),
            Source::Xtal => {
                let texts = [
                    "the LFXO",
                    "the LFXO on a board without a crystal between XL1 and XL2",
                    "a crystal for the LFXO of other than 32.768 kHz",
                ];
                let time = start_up(self.lfxo_pins, LFXO_HZ, LFXO_START, texts, io.bus)?;
                let started = after(time, io.bus);
                (rc.min(started), started)
            }
            Source::Synth => (now, now),
        };
        self.copy = self.lfclksrc;
        self.lfclk = Some(Lfclk { source, started, told: false });
        lfclk_set(io.bus, Some(runs));
        Ok(())
    }

    /// Start to calibrate the LFRC, by section 5.4.2.2.
    fn calibrate(&mut self, io: &mut Io) -> Result<(), Refused> {
        let state = self.lfclk_state(io.bus);
        let selected = self.lfclk.is_some_and(|lfclk| lfclk.source == Source::Rc);
        if !selected || state == 0 {
            return Err(Refused::Undefined("CAL while the LFCLK does not run from the LFRC"));
        }
        if self.hfxo != Hfxo::On {
            return Err(Refused::Undefined("CAL while the HFXO does not run"));
        }
        if self.calibrated.is_some() {
            return Err(Refused::Undefined("CAL before the last calibration is done"));
        }
        self.calibrated = Some(after(CALIBRATION, io.bus));
        Ok(())
    }

    /// Start the calibration timer, by section 5.4.2.3.
    fn timer_start(&mut self, io: &mut Io) -> Result<(), Refused> {
        if self.lfclk_state(io.bus) == 0 {
            return Err(Refused::Undefined("CTSTART while the LFCLK does not run"));
        }
        if self.ctiv == 0 {
            return Err(Refused::Undefined("CTSTART with a CTIV of 0"));
        }
        // "Triggering CTSTART while the calibration timer is running will
        // immediately return a CTSTARTED event."
        if self.timeout.is_none() {
            let interval = Time::from_ms(INTERVAL * u64::from(self.ctiv));
            self.timeout = Some(after(interval, io.bus));
        }
        io.event(CTSTARTED);
        Ok(())
    }

    /// LFCLKSTAT. The watchdog may have the LFRC run without a LFCLKSTART.
    fn lfclk_state(&self, bus: &BusCx) -> u32 {
        if !bus.shared::<Shared>().lfclk.is_running(bus.cycle) {
            return 0;
        }
        let started = self.lfclk.filter(|lfclk| lfclk.started <= bus.cycle);
        RUNNING | started.map_or(Source::Rc, |lfclk| lfclk.source) as u32
    }

    pub fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match task {
            HFCLKSTART => return self.hfxo_start(io),
            HFCLKSTOP | LFCLKSTOP if self.calibrated.is_some() => {
                return Err(Refused::Undefined("a stop of an oscillator before DONE"));
            }
            HFCLKSTOP => {
                self.hfxo = Hfxo::Off;
                io.bus.shared_mut::<Shared>().hfxo = false;
            }
            LFCLKSTART => return self.lfclk_start(io),
            // "the LFCLKSTOP task can only be triggered after the STATE field
            // in register LFCLKSTAT indicates LFCLK running state." The boot
            // loader of the XIAO nRF52840 does it before it starts the LFCLK,
            // in case the program that ran before has, so then it does nothing.
            // After a soft reset it also does it while the LFRC starts, which
            // it then takes back.
            LFCLKSTOP if self.lfclk.is_none() && self.lfclk_state(io.bus) == 0 => {}
            LFCLKSTOP
                if self.lfclk_state(io.bus) == 0
                    && self.lfclk.is_some_and(|lfclk| lfclk.source != Source::Rc) =>
            {
                return Err(Refused::Undefined("LFCLKSTOP before the LFCLK runs"));
            }
            LFCLKSTOP if self.timeout.is_some() => {
                return Err(Refused::Undefined("LFCLKSTOP while the calibration timer runs"));
            }
            CAL => return self.calibrate(io),
            CTSTART => return self.timer_start(io),
            CTSTOP => {
                self.timeout = None;
                io.event(CTSTOPPED);
            }
            LFCLKSTOP => {
                self.lfclk = None;
                lfclk_set(io.bus, None);
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    pub fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            HFCLKRUN => u32::from(self.hfxo != Hfxo::Off),
            HFCLKSTAT => RUNNING | if self.hfxo == Hfxo::On { XTAL } else { 0 },
            LFCLKRUN => u32::from(self.lfclk.is_some()),
            LFCLKSTAT => self.lfclk_state(io.bus),
            LFCLKSRCCOPY => self.copy & SRC,
            LFCLKSRC => self.lfclksrc,
            HFXODEBOUNCE => self.debounce,
            CTIV => self.ctiv,
            TRACECONFIG | LFRCMODE => 0,
            _ => return Err(Refused::NoModel),
        })
    }

    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        match offset {
            LFCLKSRC if self.lfclk.is_some() => {
                Err(Refused::Undefined("a write of LFCLKSRC while the LFCLK is started"))
            }
            LFCLKSRC if value & !(SRC | BYPASS | EXTERNAL) != 0 || value & SRC == SRC => {
                Err(Refused::Undefined("a reserved value of LFCLKSRC"))
            }
            LFCLKSRC => {
                self.lfclksrc = value;
                Ok(())
            }
            HFXODEBOUNCE if matches!(self.hfxo, Hfxo::Starting(_)) => {
                Err(Refused::Undefined("a write of HFXODEBOUNCE while the HFXO is starting"))
            }
            HFXODEBOUNCE if !(1..=0xFF).contains(&value) => {
                Err(Refused::Undefined("an HFXODEBOUNCE outside 1 to 255"))
            }
            HFXODEBOUNCE => {
                self.debounce = value;
                Ok(())
            }
            // 0 is out of its range, but firmware writes it to undo erratum 36.
            CTIV if value > 0x7F => Err(Refused::Undefined("a CTIV above 127")),
            CTIV => {
                self.ctiv = value;
                Ok(())
            }
            TRACECONFIG if value != 0 => Err(Refused::Unmodelled("the trace port")),
            LFRCMODE if value != 0 => {
                Err(Refused::Unmodelled("the ultra-low power mode of the LFRC"))
            }
            TRACECONFIG | LFRCMODE => Ok(()),
            _ => Err(Refused::NoModel),
        }
    }

    /// 4413_679 v1.4 section 3.2, erratum 36: only a power-on or brownout reset
    /// resets CTIV.
    pub fn reset(&mut self, initial: &Clock, supply: bool, bus: &mut BusCx) {
        if self.lfclk.is_some() {
            lfclk_set(bus, None);
        }
        let ctiv = if supply { 0 } else { self.ctiv };
        self.clone_from(initial);
        self.ctiv = ctiv;
    }
}
