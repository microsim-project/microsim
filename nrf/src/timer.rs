//! TIMER, the timers.
//!
//! 4413_417 v1.11 section 6.30.
//!
//! # Timing
//!
//! Tasks take effect at the edges of the 16 MHz clock. One that firmware
//! triggers between two takes effect at the next, except that CAPTURE and COUNT
//! act at once. A START has the prescaler start over, so that the first
//! increment comes a whole period of the timer later. A CLEAR leaves the
//! prescaler as it is, as it did on an nRF52840-QIAA-D.
//!
//! By the document a STOP wins over a START "within the same period of
//! PCLK16M". On that chip a START by the instruction after the one that
//! triggers STOP counts all the same, so here only a STOP of the same cycle
//! wins, as from the PPI.
//!
//! The SHUTDOWN task is a STOP that also clears the counter, as it did there.
//!
//! # A timer with four CC registers
//!
//! The registers of the fifth and the sixth read as 0 and ignore writes, as
//! COMPARE\[4\] and CC\[4\] of TIMER0 did on that chip. The document does not
//! have them, but nrfx's driver writes to COMPARE of them on every timer.
//!
//! # What is a fault
//!
//! Changing MODE, BITMODE or PRESCALER while the timer is started, and reserved
//! values of them.

use crate::interface::{Io, Model, Refused, Short};
use crate::ppi::PERIOD;

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const COUNT: u32 = 0x008;
const CLEAR: u32 = 0x00C;
const SHUTDOWN: u32 = 0x010;
const CAPTURE: u32 = 0x040;
const CAPTURE_END: u32 = CAPTURE + 4 * CHANNELS as u32;
const COMPARE: u32 = 0x140;
const COMPARE_END: u32 = COMPARE + 4 * CHANNELS as u32;
const MODE: u32 = 0x504;
const BITMODE: u32 = 0x508;
const PRESCALER: u32 = 0x510;
const CC: u32 = 0x540;
const CC_END: u32 = CC + 4 * CHANNELS as u32;

/// The most CC registers that a timer has.
const CHANNELS: usize = 6;

#[derive(Clone)]
pub(crate) struct Timer {
    /// The number of CC registers, 4 or 6.
    channels: usize,
    started: bool,
    /// The cycle of the last STOP.
    stopped: Option<u64>,
    /// The counter at the cycle `since`, that of an increment or of the START.
    count: u32,
    since: u64,
    mode: u32,
    bitmode: u32,
    prescaler: u32,
    cc: [u32; CHANNELS],
}

/// The first edge of the 16 MHz clock at or after `cycle`.
fn edge(cycle: u64) -> u64 {
    cycle.next_multiple_of(PERIOD)
}

impl Timer {
    pub fn new(channels: usize) -> Timer {
        Timer {
            channels,
            started: false,
            stopped: None,
            count: 0,
            since: 0,
            mode: 0,
            bitmode: 0,
            prescaler: 4,
            cc: [0; CHANNELS],
        }
    }

    /// The bits of the counter that there are.
    fn mask(&self) -> u32 {
        match self.bitmode {
            0 => 0xFFFF,
            1 => 0xFF,
            2 => 0xFF_FFFF,
            _ => u32::MAX,
        }
    }

    /// The cycles between increments, while the timer counts by itself: "fTIMER
    /// = 16 MHz / (2^PRESCALER)".
    fn period(&self) -> Option<u64> {
        (self.started && self.mode == 0).then_some(PERIOD << self.prescaler)
    }

    /// Bring the counter up to `cycle`.
    fn advance(&mut self, cycle: u64) {
        let Some(period) = self.period() else { return };
        let increments = cycle.saturating_sub(self.since) / period;
        // Whole turns of the counter do not matter.
        self.count = self.count.wrapping_add(increments as u32) & self.mask();
        self.since += increments * period;
    }

    /// Generate the events of the counter's value, which it was incremented to.
    fn compare(&self, io: &mut Io) {
        for (n, cc) in self.cc[..self.channels].iter().enumerate() {
            if (cc ^ self.count) & self.mask() == 0 {
                io.event(COMPARE + 4 * n as u32);
            }
        }
    }

    fn stop(&mut self, now: u64) {
        self.advance(now);
        self.started = false;
        self.stopped = Some(now);
    }

    /// Refuse `value` for one of the registers that must only change when the
    /// timer is stopped, `running` being the message for that. The highest
    /// value it may have is `max`.
    fn check(&self, value: u32, max: u32, running: &'static str) -> Result<(), Refused> {
        if self.started {
            Err(Refused::Undefined(running))
        } else if value > max {
            Err(Refused::Undefined("a reserved value of MODE, BITMODE or PRESCALER"))
        } else {
            Ok(())
        }
    }
}

impl Model for Timer {
    const SHORTS: &'static [Short] = &[
        (0, COMPARE, CLEAR),
        (1, COMPARE + 0x04, CLEAR),
        (2, COMPARE + 0x08, CLEAR),
        (3, COMPARE + 0x0C, CLEAR),
        (4, COMPARE + 0x10, CLEAR),
        (5, COMPARE + 0x14, CLEAR),
        (8, COMPARE, STOP),
        (9, COMPARE + 0x04, STOP),
        (10, COMPARE + 0x08, STOP),
        (11, COMPARE + 0x0C, STOP),
        (12, COMPARE + 0x10, STOP),
        (13, COMPARE + 0x14, STOP),
    ];

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        let now = io.bus.cycle;
        match task {
            // "If the START task and the STOP task are triggered at the same
            // time, meaning within the same period of PCLK16M, the STOP task
            // will be prioritized."
            START if self.started || self.stopped == Some(now) => {}
            START => {
                self.started = true;
                self.since = edge(now);
            }
            STOP => self.stop(now),
            SHUTDOWN => {
                self.stop(now);
                self.count = 0;
            }
            // "the COUNT task has no effect in Timer mode."
            COUNT if self.started && self.mode != 0 => {
                self.count = self.count.wrapping_add(1) & self.mask();
                self.compare(io);
            }
            COUNT => {}
            CLEAR => {
                self.advance(edge(now));
                self.count = 0;
            }
            CAPTURE..CAPTURE_END => {
                self.advance(now);
                self.cc[(task - CAPTURE) as usize / 4] = self.count;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// The cycle at which the counter is incremented to the value of a CC
    /// register.
    fn next(&self, _: &Io) -> Option<u64> {
        let period = self.period()?;
        let increments = self.cc[..self.channels].iter().map(|cc| {
            let left = cc.wrapping_sub(self.count) & self.mask();
            if left == 0 { u64::from(self.mask()) + 1 } else { u64::from(left) }
        });
        increments.min().map(|increments| self.since + increments * period)
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        if let Some(cycle) = self.next(io) {
            self.advance(cycle);
            self.compare(io);
        }
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            // Only those that the description does not have come here.
            COMPARE..COMPARE_END => 0,
            CC..CC_END if (offset - CC) as usize / 4 >= self.channels => 0,
            MODE => self.mode,
            BITMODE => self.bitmode,
            PRESCALER => self.prescaler,
            CC..CC_END => self.cc[(offset - CC) as usize / 4],
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        match offset {
            MODE => {
                self.check(value, 2, "a write of MODE while the timer is started")?;
                self.mode = value;
            }
            // "PRESCALER and BITMODE must only be updated when the timer is
            // stopped", or "unpredictable behavior may occur."
            BITMODE => {
                self.check(value, 3, "a write of BITMODE while the timer is started")?;
                self.bitmode = value;
                self.count &= self.mask();
            }
            PRESCALER => {
                self.check(value, 9, "a write of PRESCALER while the timer is started")?;
                self.prescaler = value;
            }
            // Those that it does not have.
            COMPARE..COMPARE_END => {}
            CC..CC_END if (offset - CC) as usize / 4 >= self.channels => {}
            CC..CC_END => {
                self.advance(io.bus.cycle);
                self.cc[(offset - CC) as usize / 4] = value;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}
