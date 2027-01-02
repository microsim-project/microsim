//! A timer group: a timer of 54 bits, a watchdog, and the counters that measure
//! the clocks of the RTC. TRM 1.4 chapter 11, and chapter 12 for the watchdog.
//!
//! The prescalers start as their timer does, and as their DIVCNT_RST is
//! written. A divider takes effect at once.
// TODO: measure on hardware whether T0_DIVIDER needs T0_DIVCNT_RST, and whether a
// prescaler goes on where it was as the timer is enabled again.
//!
//! TIMG_T0UPDATE_REG is clear again at the next edge of the clock in front of
//! the prescaler, with which the count is logged.
//!
//! # The watchdog
//!
//! Its configuration takes effect with WDT_CONF_UPDATE_EN, as ESP-IDF's
//! `mwdt_ll.h` says, and WDT_EN at once, as the same file sets it alone. The
//! prescaler takes effect with WDT_DIVCNT_RST too.
//!
//! That of group 0 runs after a reset if the chip boots from the flash, until
//! WDT_FLASHBOOT_MOD_EN is cleared (section 12.2.2.4). A reset of the group
//! alone starts it again, for which ESP-IDF's `timer_ll.h` clears the bit.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - another divider of the timer while it runs, which "can be unpredictable"
//!   (section 11.2.1)
//! - the clock of the group turned off in the system registers while the timer
//!   or the watchdog runs
//! - the clock of the RTC changed while it is measured

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::{Time, first};

use crate::Shared;
use crate::block::{Block, Model, READ_ONLY, Refused, WRITE_ONLY, cycle_of};
use crate::clocks::{Beat, Clocks};
use crate::rtc_cntl::Cause;
use crate::watchdog::{Action, KEY, Resets, Stages, reset_length};

const T0CONFIG: u32 = 0x00;
const T0LO: u32 = 0x04;
const T0HI: u32 = 0x08;
const T0UPDATE: u32 = 0x0C;
const T0ALARMLO: u32 = 0x10;
const T0ALARMHI: u32 = 0x14;
const T0LOADLO: u32 = 0x18;
const T0LOADHI: u32 = 0x1C;
const T0LOAD: u32 = 0x20;
const WDTCONFIG0: u32 = 0x48;
const WDTCONFIG1: u32 = 0x4C;
const WDTCONFIG5: u32 = 0x5C;
const WDTFEED: u32 = 0x60;
const WDTWPROTECT: u32 = 0x64;
const RTCCALICFG: u32 = 0x68;
const RTCCALICFG1: u32 = 0x6C;
const INT_ENA: u32 = 0x70;
const INT_RAW: u32 = 0x74;
const INT_ST: u32 = 0x78;
const INT_CLR: u32 = 0x7C;
const RTCCALICFG2: u32 = 0x80;
const DATE: u32 = 0xF8;
const REGCLK: u32 = 0xFC;

/// The fields of TIMG_T0CONFIG_REG (register 11.1).
const T0_USE_XTAL: u32 = 1 << 9;
const T0_ALARM_EN: u32 = 1 << 10;
const T0_DIVCNT_RST: u32 = 1 << 12;
const T0_DIVIDER: u32 = 0xFFFF << 13;
const T0_AUTORELOAD: u32 = 1 << 29;
const T0_INCREASE: u32 = 1 << 30;
const T0_EN: u32 = 1 << 31;

/// The fields of TIMG_WDTCONFIG0_REG (register 11.10).
const WDT_PROCPU_RESET_EN: u32 = 1 << 13;
const WDT_FLASHBOOT_MOD_EN: u32 = 1 << 14;
const WDT_SYS_RESET_LENGTH: u32 = 15;
const WDT_CPU_RESET_LENGTH: u32 = 18;
const WDT_USE_XTAL: u32 = 1 << 21;
const WDT_CONF_UPDATE_EN: u32 = 1 << 22;
/// The field of stage 0. Each stage after it has the two bits below.
const WDT_STG0: u32 = 29;
const WDT_EN: u32 = 1 << 31;
/// The bits that the register keeps.
const WDTCONFIG0_BITS: u32 = 0xFFBF_F000;

/// The fields of TIMG_WDTCONFIG1_REG (register 11.11).
const WDT_DIVCNT_RST: u32 = 1;
const WDT_CLK_PRESCALE: u32 = 16;

/// The fields of TIMG_RTCCALICFG_REG (register 11.18).
const CALI_START_CYCLING: u32 = 1 << 12;
const CALI_CLK_SEL: u32 = 3 << 13;
const CALI_RDY: u32 = 1 << 15;
const CALI_MAX: u32 = 0x7FFF << 16;
const CALI_START: u32 = 1 << 31;

/// The fields of TIMG_RTCCALICFG1_REG and TIMG_RTCCALICFG2_REG (registers 11.19
/// and 11.20).
const CALI_CYCLING_DATA_VLD: u32 = 1;
const CALI_TIMEOUT: u32 = 1;
/// CALI_VALUE and CALI_TIMEOUT_THRES are the bits from this one on.
const CALI_VALUE: u32 = 7;

/// The fields of TIMG_REGCLK_REG (register 11.26).
const WDT_CLK_IS_ACTIVE: u32 = 1 << 29;
const TIMER_CLK_IS_ACTIVE: u32 = 1 << 30;

/// The bits of the interrupts (registers 11.21 to 11.24).
const T0_INT: u32 = 1;
const WDT_INT: u32 = 2;

/// The timer has 54 bits.
const MASK: u64 = (1 << 54) - 1;

/// Change the low 32 bits of `value`, or the 22 above.
fn part_set(value: &mut u64, is_low: bool, part: u32) {
    *value = match is_low {
        true => *value & !0xFFFF_FFFF | u64::from(part),
        false => u64::from(part & 0x3F_FFFF) << 32 | *value & 0xFFFF_FFFF,
    };
}

/// The ticks of a prescaler.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Ticker {
    /// It divides XTAL_CLK, and APB_CLK otherwise.
    uses_xtal: bool,
    divider: u64,
    is_on: bool,
    /// The ticks at the edge `from` of the clock.
    base: u64,
    from: u64,
}

impl Ticker {
    const fn new(divider: u64) -> Ticker {
        Ticker { uses_xtal: false, divider, is_on: false, base: 0, from: 0 }
    }

    /// The edges of the clock in front of it.
    fn edges(&self, clocks: &Clocks, now: Time) -> u64 {
        if self.uses_xtal { Beat::XTAL.edges(now) } else { clocks.apb.count(now) }
    }

    fn ticks(&self, clocks: &Clocks, now: Time) -> u64 {
        match self.is_on {
            true => self.base + (self.edges(clocks, now) - self.from) / self.divider,
            false => self.base,
        }
    }

    /// When the ticks get to `ticks`, if it runs.
    fn time_of(&self, clocks: &Clocks, ticks: u64) -> Option<Time> {
        let edges = ticks.saturating_sub(self.base).saturating_mul(self.divider);
        let edges = edges.saturating_add(self.from);
        self.is_on.then(|| match self.uses_xtal {
            true => Beat::XTAL.time_of(edges),
            false => clocks.apb.time_of(edges),
        })
    }

    /// Start the prescaler again.
    fn restart(&mut self, clocks: &Clocks, now: Time) {
        self.base = self.ticks(clocks, now);
        self.from = self.edges(clocks, now);
    }

    /// Count with `divider` from now on, and only if `is_on`.
    fn set(&mut self, uses_xtal: bool, divider: u64, is_on: bool, clocks: &Clocks, now: Time) {
        if (self.uses_xtal, self.divider, self.is_on) != (uses_xtal, divider, is_on) {
            self.base = self.ticks(clocks, now);
            (self.uses_xtal, self.divider, self.is_on) = (uses_xtal, divider, is_on);
            self.from = self.edges(clocks, now);
        }
    }
}

/// The timer T0.
#[derive(Clone)]
struct Timer {
    /// TIMG_T0CONFIG_REG.
    conf: u32,
    ticker: Ticker,
    /// The count at the tick `origin`.
    base: u64,
    origin: u64,
    alarm: u64,
    load: u64,
    /// TIMG_T0LO_REG and TIMG_T0HI_REG.
    logged: u64,
    /// The edge of the clock in front of the prescaler at which the count is
    /// logged.
    logs_at: Option<u64>,
}

impl Timer {
    fn new() -> Timer {
        Timer {
            conf: 0x6000_2000,
            ticker: Ticker::new(2),
            base: 0,
            origin: 0,
            alarm: 0,
            load: 0,
            logged: 0,
            logs_at: None,
        }
    }

    /// "Programming value 0 to TIMG_T0_DIVIDER will result in the divisor being
    /// 65536. When the TIMG_T0_DIVIDER is set to 1, the actual divisor is 2"
    /// (section 11.2.1).
    fn divider(&self) -> u64 {
        match (self.conf & T0_DIVIDER) >> T0_DIVIDER.trailing_zeros() {
            0 => 65536,
            1 => 2,
            divider => divider.into(),
        }
    }

    /// The count at `ticks`.
    fn count(&self, ticks: u64) -> u64 {
        let counted = ticks - self.origin;
        match self.conf & T0_INCREASE {
            0 => self.base.wrapping_sub(counted) & MASK,
            _ => self.base.wrapping_add(counted) & MASK,
        }
    }

    /// Log the count, if it is due. The clock in front of the prescaler has to
    /// run for that.
    fn log(&mut self, is_active: bool, clocks: &Clocks, now: Time) {
        let edges = self.ticker.edges(clocks, now);
        if is_active && self.logs_at.is_some_and(|edge| edge <= edges) {
            self.logged = self.count(self.ticker.ticks(clocks, now));
            self.logs_at = None;
        }
    }

    /// How far the count is past the alarm, in the direction that it goes.
    fn passed(&self, ticks: u64) -> u64 {
        match self.conf & T0_INCREASE {
            0 => self.alarm.wrapping_sub(self.count(ticks)) & MASK,
            _ => self.count(ticks).wrapping_sub(self.alarm) & MASK,
        }
    }

    /// Whether an alarm has come. Tables 11.2-1 and 11.2-2. With `is_late` it
    /// is one for a count that was already past it, and a reload is at once.
    fn alarm(&mut self, ticks: u64, is_late: bool) -> bool {
        let passed = self.passed(ticks);
        if self.conf & T0_ALARM_EN == 0 || !self.ticker.is_on || passed >= 1 << 53 {
            return false;
        }
        self.conf &= !T0_ALARM_EN;
        if self.conf & T0_AUTORELOAD != 0 {
            self.base = self.load;
            self.origin = if is_late { ticks } else { ticks - passed };
        }
        true
    }

    /// When the next alarm comes.
    fn due(&self, clocks: &Clocks, now: Time) -> Option<Time> {
        let ticks = self.ticker.ticks(clocks, now);
        let left = self.passed(ticks).wrapping_neg() & MASK;
        let is_enabled = self.conf & T0_ALARM_EN != 0;
        self.ticker.time_of(clocks, ticks + left).filter(|_| is_enabled)
    }
}

/// The main system watchdog.
#[derive(Clone)]
struct Watchdog {
    /// TIMG_WDTCONFIG0_REG to TIMG_WDTCONFIG5_REG.
    conf: [u32; 6],
    /// The same as they are in effect.
    active: [u32; 6],
    key: u32,
    ticker: Ticker,
    stages: Stages,
    /// The flash boot protection is on, by the strapping pins.
    protects: bool,
}

impl Watchdog {
    fn new() -> Watchdog {
        // The TRM's reset values of registers 11.10 to 11.15.
        let conf = [0x0004_C000, 0x0001_0000, 0x018C_BA80, 0x07FF_FFFF, 0x000F_FFFF, 0x000F_FFFF];
        Watchdog {
            conf,
            active: conf,
            key: KEY,
            ticker: Ticker::new(1),
            stages: Stages::default(),
            protects: false,
        }
    }

    /// Whether it counts, if its clock is on. While it does not, no stage ends,
    /// whatever its timeout is set to (section 12.2.2.1).
    fn is_on(&self) -> bool {
        self.active[0] & WDT_EN != 0 || self.protects
    }

    fn holds(&self) -> [u64; 4] {
        std::array::from_fn(|stage| self.active[2 + stage].into())
    }

    /// What the end of `stage` does. The flash boot protection has stage 0
    /// "reset the system upon expiry, known as core reset" (section 12.2.2.4).
    fn action(&self, stage: usize) -> Action {
        if stage == 0 && self.protects {
            return Action::Core;
        }
        let field = self.active[0] >> (WDT_STG0 - 2 * stage as u32) & 3;
        Action::of(field).expect("two bits have an action")
    }
}

/// The counters that measure a clock of the RTC (section 11.2.5).
#[derive(Clone, Copy)]
enum Calibration {
    Idle,
    /// Since a time, a clock if it runs.
    Runs(Time, Option<Beat>),
    /// It counted so many cycles of XTAL_CLK.
    Done(u64),
    TimedOut,
}

#[derive(Clone)]
pub(crate) struct Timg {
    /// The bits of its interrupts among the sources of the interrupt matrix.
    sources: [u32; 2],
    /// The causes of its watchdog's resets, of the CPU and of the core.
    causes: [Cause; 2],
    /// The address of the RTC controller, which resets the chip.
    rtc_cntl: u32,
    timer: Timer,
    watchdog: Watchdog,
    /// TIMG_RTCCALICFG_REG and TIMG_RTCCALICFG2_REG.
    cali: u32,
    cali_2: u32,
    calibration: Calibration,
    /// When the periodic calculation began.
    cycles_since: Time,
    int_ena: u32,
    int_raw: u32,
    regclk: u32,
    date: u32,
}

impl Timg {
    /// The group `n`.
    pub fn new(n: usize, sources: [u32; 2], rtc_cntl: u32) -> Timg {
        Timg {
            sources,
            causes: [
                [Cause::Watchdog0Cpu, Cause::Watchdog0Core],
                [Cause::Watchdog1Cpu, Cause::Watchdog1Core],
            ][n],
            rtc_cntl,
            timer: Timer::new(),
            watchdog: Watchdog::new(),
            cali: 0x0001_3000,
            cali_2: 0xFFFF_FF98,
            calibration: Calibration::Idle,
            cycles_since: Time::ZERO,
            int_ena: 0,
            int_raw: 0,
            regclk: 0x6000_0000,
            date: 0x0200_6191,
        }
    }

    /// Do what is due.
    fn advance(&mut self, bus: &mut BusCx) {
        let now = bus.time();
        let clocks = &bus.shared::<Shared>().clocks;
        let is_active = self.regclk & TIMER_CLK_IS_ACTIVE != 0;
        let ticks = self.timer.ticker.ticks(clocks, now);
        if self.timer.alarm(ticks, false) {
            self.int_raw |= T0_INT;
        }
        self.timer.log(is_active, clocks, now);
        let count = self.watchdog.ticker.ticks(clocks, now);
        while self.watchdog.is_on()
            && let Some(stage) = self.watchdog.stages.expire(count, self.watchdog.holds())
        {
            let action = self.watchdog.action(stage);
            if action == Action::Interrupt {
                self.int_raw |= WDT_INT;
            }
            let conf = self.watchdog.active[0];
            let length =
                if action == Action::Cpu { WDT_CPU_RESET_LENGTH } else { WDT_SYS_RESET_LENGTH };
            let [cpu, core] = self.causes;
            let cpu_is_enabled = conf & WDT_PROCPU_RESET_EN != 0;
            let length = reset_length(conf >> length);
            let resets = Resets { cpu, core, cpu_is_enabled };
            if let Some(cause) = resets.cause(action, bus) {
                cause.reset(self.rtc_cntl, length, bus);
                break;
            }
        }
    }

    /// Have the timers follow their registers.
    fn update(&mut self, bus: &mut BusCx) {
        let now = bus.time();
        let shared = bus.shared::<Shared>();
        let clocks = &shared.clocks;
        let timer = &mut self.timer;
        let is_on = timer.conf & T0_EN != 0 && self.regclk & TIMER_CLK_IS_ACTIVE != 0;
        timer.ticker.set(timer.conf & T0_USE_XTAL != 0, timer.divider(), is_on, clocks, now);
        // "To avoid alarm being enabled 'too late'" (section 11.2.3).
        if timer.alarm(timer.ticker.ticks(clocks, now), true) {
            self.int_raw |= T0_INT;
        }
        let watchdog = &mut self.watchdog;
        let conf = watchdog.active[0];
        watchdog.protects = conf & WDT_FLASHBOOT_MOD_EN != 0
            && self.causes[0] == Cause::Watchdog0Cpu
            && shared.boots_from_flash;
        let is_on = watchdog.is_on() && self.regclk & WDT_CLK_IS_ACTIVE != 0;
        let divider = watchdog.active[1] >> WDT_CLK_PRESCALE;
        watchdog.ticker.set(conf & WDT_USE_XTAL != 0, divider.into(), is_on, clocks, now);
    }

    /// When there is more to do.
    fn due(&self, bus: &BusCx) -> Option<Time> {
        let (clocks, now) = (&bus.shared::<Shared>().clocks, bus.time());
        let watchdog = &self.watchdog;
        let stage = watchdog.ticker.time_of(clocks, watchdog.stages.due(watchdog.holds()));
        self.timer.due(clocks, now).into_iter().chain(stage).min()
    }

    fn timer_conf_set(&mut self, value: u32, bus: &BusCx) -> Result<(), Refused> {
        let (clocks, now) = (&bus.shared::<Shared>().clocks, bus.time());
        let timer = &mut self.timer;
        let before = timer.conf;
        if before & value & T0_EN != 0
            && ((before ^ value) & T0_DIVIDER != 0 || value & T0_DIVCNT_RST != 0)
        {
            return Err(Refused::Undefined("another divider of a timer that runs"));
        }
        // The direction can change as the timer runs (section 11.2.2).
        let ticks = timer.ticker.ticks(clocks, now);
        (timer.base, timer.origin) = (timer.count(ticks), ticks);
        timer.conf = value & !T0_DIVCNT_RST & 0xFFFF_E600;
        if value & T0_DIVCNT_RST != 0 {
            timer.ticker.restart(clocks, now);
        }
        if (before ^ value) & T0_USE_XTAL != 0 && timer.logs_at.is_some() {
            return Err(Refused::Undefined("another clock of a timer whose count is being logged"));
        }
        Ok(())
    }

    /// Write a register of the watchdog, whose key is right.
    fn watchdog_set(&mut self, offset: u32, value: u32, bus: &BusCx) -> Result<(), Refused> {
        let (clocks, now) = (&bus.shared::<Shared>().clocks, bus.time());
        let watchdog = &mut self.watchdog;
        match offset {
            WDTCONFIG0 => {
                watchdog.conf[0] = value & WDTCONFIG0_BITS;
                watchdog.active[0] = watchdog.active[0] & !WDT_EN | value & WDT_EN;
                if value & WDT_CONF_UPDATE_EN != 0 {
                    watchdog.active = watchdog.conf;
                }
            }
            WDTCONFIG1 => {
                if value >> WDT_CLK_PRESCALE == 0 {
                    return Err(Refused::Undefined("a WDT_CLK_PRESCALE of 0"));
                }
                watchdog.conf[1] = value & !0xFFFF;
                if value & WDT_DIVCNT_RST != 0 {
                    watchdog.active[1] = watchdog.conf[1];
                    watchdog.ticker.restart(clocks, now);
                }
            }
            WDTFEED => {
                let count = watchdog.ticker.ticks(clocks, now);
                watchdog.stages.feed(count);
            }
            _ => watchdog.conf[((offset - WDTCONFIG0) / 4) as usize] = value,
        }
        Ok(())
    }

    /// The clock that TIMG_RTC_CALI_CLK_SEL selects, if it runs, and for how
    /// many cycles it is measured.
    fn cali_clock(&self, clocks: &Clocks) -> Result<(Option<Beat>, u64), Refused> {
        let cycles = (self.cali & CALI_MAX) >> CALI_MAX.trailing_zeros();
        if cycles == 0 {
            return Err(Refused::Undefined("a TIMG_RTC_CALI_MAX of 0"));
        }
        let beat = match (self.cali & CALI_CLK_SEL) >> CALI_CLK_SEL.trailing_zeros() {
            0 => Some(Beat::RC_SLOW),
            1 => clocks.rc_fast_div,
            // XTAL32K_CLK does not run.
            2 => None,
            _ => return Err(Refused::Undefined("a TIMG_RTC_CALI_CLK_SEL of 3")),
        };
        Ok((beat, cycles.into()))
    }

    /// The cycles of XTAL_CLK in `cycles` of `beat` after the next edge after
    /// `since`, and when they are over.
    fn measured(beat: Beat, cycles: u64, since: Time) -> (u64, Time) {
        let start = beat.edges(since) + 1;
        let [start, end] = [start, start + cycles].map(|edge| beat.time_of(edge));
        (Beat::XTAL.edges(end) - Beat::XTAL.edges(start), end)
    }

    /// When a calculation that began at `since` is over the time it has.
    fn cali_timeout(&self, since: Time) -> Time {
        let threshold = u64::from(self.cali_2 >> CALI_VALUE);
        Beat::XTAL.time_of(Beat::XTAL.edges(since) + threshold + 1)
    }

    /// Finish the calculation, if it is.
    fn cali_advance(&mut self, bus: &BusCx) -> Result<(), Refused> {
        let Calibration::Runs(since, beat) = self.calibration else { return Ok(()) };
        let (now, clocks) = (bus.time(), &bus.shared::<Shared>().clocks);
        let (current, cycles) = self.cali_clock(clocks)?;
        if current != beat {
            return Err(Refused::Unmodelled("a clock of the RTC changed while it is measured"));
        }
        let timeout = self.cali_timeout(since);
        match beat.map(|beat| Timg::measured(beat, cycles, since)) {
            Some((value, end)) if end <= now && end < timeout => {
                self.calibration = Calibration::Done(value);
            }
            _ if timeout <= now => self.calibration = Calibration::TimedOut,
            _ => {}
        }
        Ok(())
    }

    /// TIMG_RTCCALICFG1_REG.
    fn cali_value(&self, bus: &BusCx) -> Result<u32, Refused> {
        let (now, clocks) = (bus.time(), &bus.shared::<Shared>().clocks);
        if self.cali & CALI_START_CYCLING == 0 {
            return Ok(match self.calibration {
                Calibration::Done(value) => (value as u32) << CALI_VALUE,
                _ => 0,
            });
        }
        let (beat, cycles) = self.cali_clock(clocks)?;
        let done = beat.map(|beat| Timg::measured(beat, cycles, self.cycles_since));
        Ok(match done.filter(|&(_, end)| end <= now) {
            Some((value, _)) => (value as u32) << CALI_VALUE | CALI_CYCLING_DATA_VLD,
            None => 0,
        })
    }

    /// Whether a calculation took too long.
    fn cali_is_late(&self, bus: &BusCx) -> Result<bool, Refused> {
        if self.cali & CALI_START_CYCLING == 0 {
            return Ok(matches!(self.calibration, Calibration::TimedOut));
        }
        let (beat, cycles) = self.cali_clock(&bus.shared::<Shared>().clocks)?;
        let timeout = self.cali_timeout(self.cycles_since);
        let is_done =
            beat.is_some_and(|beat| Timg::measured(beat, cycles, self.cycles_since).1 < timeout);
        Ok(!is_done && timeout <= bus.time())
    }

    fn cali_set(&mut self, value: u32, bus: &BusCx) -> Result<(), Refused> {
        let bits = CALI_START_CYCLING | CALI_CLK_SEL | CALI_MAX | CALI_START;
        let before = std::mem::replace(&mut self.cali, value & bits);
        if value & CALI_START_CYCLING != 0 {
            if value & CALI_START != 0 {
                let what = "a periodic and a one-shot calculation of the RTC's clock at once";
                return Err(Refused::Undefined(what));
            }
            if before != self.cali {
                self.cycles_since = bus.time();
            }
        }
        if value & !before & CALI_START != 0 {
            let (beat, _) = self.cali_clock(&bus.shared::<Shared>().clocks)?;
            self.calibration = Calibration::Runs(bus.time(), beat);
        }
        Ok(())
    }

    fn requests(&self) -> u32 {
        self.int_raw & self.int_ena
    }
}

impl Model for Timg {
    /// esp-hal turns off the watchdog of TIMG1 after the clock of the group.
    const IS_SILENT_WITHOUT_CLOCK: bool = true;

    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        self.advance(bus);
        let timer = &self.timer;
        Ok(match offset {
            T0CONFIG => timer.conf,
            T0LO => timer.logged as u32,
            T0HI => (timer.logged >> 32) as u32,
            T0UPDATE => u32::from(timer.logs_at.is_some()) << 31,
            T0ALARMLO => timer.alarm as u32,
            T0ALARMHI => (timer.alarm >> 32) as u32,
            T0LOADLO => timer.load as u32,
            T0LOADHI => (timer.load >> 32) as u32,
            WDTCONFIG0..=WDTCONFIG5 => self.watchdog.conf[((offset - WDTCONFIG0) / 4) as usize],
            WDTWPROTECT => self.watchdog.key,
            // ESP-IDF sets a bit of it with a read before the write, which
            // would clear other interrupts if it read anything but 0. So it is
            // on an ESP32-C3 of revision 0.4.
            INT_CLR => 0,
            T0LOAD | WDTFEED => return Err(WRITE_ONLY),
            RTCCALICFG => {
                self.cali_advance(bus)?;
                let is_ready = matches!(self.calibration, Calibration::Done(_));
                self.cali | if is_ready { CALI_RDY } else { 0 }
            }
            RTCCALICFG1 => {
                self.cali_advance(bus)?;
                self.cali_value(bus)?
            }
            RTCCALICFG2 => {
                self.cali_advance(bus)?;
                self.cali_2 | if self.cali_is_late(bus)? { CALI_TIMEOUT } else { 0 }
            }
            INT_ENA => self.int_ena,
            INT_RAW => self.int_raw,
            INT_ST => self.requests(),
            DATE => self.date,
            REGCLK => self.regclk,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        self.advance(bus);
        let timer = &mut self.timer;
        match offset {
            T0CONFIG => self.timer_conf_set(value, bus)?,
            T0UPDATE => {
                let clocks = &bus.shared::<Shared>().clocks;
                timer.logs_at = Some(timer.ticker.edges(clocks, bus.time()) + 1);
            }
            T0ALARMLO | T0ALARMHI => part_set(&mut timer.alarm, offset == T0ALARMLO, value),
            T0LOADLO | T0LOADHI => part_set(&mut timer.load, offset == T0LOADLO, value),
            T0LOAD => {
                let clocks = &bus.shared::<Shared>().clocks;
                timer.base = timer.load;
                timer.origin = timer.ticker.ticks(clocks, bus.time());
            }
            WDTWPROTECT => self.watchdog.key = value,
            // "Will be ignored" (section 12.2.2.3).
            WDTCONFIG0..=WDTFEED if self.watchdog.key != KEY => {}
            WDTCONFIG0..=WDTFEED => self.watchdog_set(offset, value, bus)?,
            RTCCALICFG => {
                self.cali_advance(bus)?;
                self.cali_set(value, bus)?;
            }
            RTCCALICFG2 => {
                self.cali_advance(bus)?;
                self.cali_2 = value & 0xFFFF_FFF8;
            }
            INT_ENA => self.int_ena = value & (T0_INT | WDT_INT),
            INT_CLR => self.int_raw &= !value,
            T0LO | T0HI | RTCCALICFG1 | INT_RAW | INT_ST => return Err(READ_ONLY),
            DATE => self.date = value & 0x0FFF_FFFF,
            REGCLK => self.regclk = value & 0xE000_0000,
            _ => return Err(Refused::NoModel),
        }
        self.update(bus);
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        let requests = self.requests();
        let [timer, watchdog] = self.sources;
        u64::from(requests & T0_INT != 0) << timer | u64::from(requests & WDT_INT != 0) << watchdog
    }

    fn reset(&mut self, initial: &Self, _: Reset, bus: &mut BusCx) {
        self.clone_from(initial);
        self.released(bus);
    }

    fn released(&mut self, bus: &mut BusCx) {
        self.cycles_since = bus.time();
    }

    fn clock_stop(&self) -> Result<(), Refused> {
        match self.timer.ticker.is_on || self.watchdog.ticker.is_on {
            true => Err(Refused::Unmodelled(
                "the clock of a timer group turned off while its timer or its watchdog runs",
            )),
            false => Ok(()),
        }
    }
}

/// Have each alarm, and each end of a stage of the watchdog, when it comes.
pub(crate) async fn run(cx: Cx<Block<Timg>>) {
    // The GPIO samples the strapping pins as the chip comes out of its reset.
    cx.running().await;
    cx.until(cx.now() + 1).await;
    cx.access(|block, bus| block.model.update(bus));
    loop {
        let due = cx.access(|block, bus| {
            block.model.advance(bus);
            block.model.due(bus)
        });
        let due = due.map(|time| cx.until(cycle_of(&cx, time)));
        first([cx.written(), cx.clock_changed()].into_iter().chain(due)).await;
    }
}
