//! PWM, the pulse width modulation.
//!
//! 4413_417 v1.11 section 6.17. A counter with four channels, whose compare
//! values EasyDMA takes from one or two sequences in the RAM. The PWM has its
//! pins while it generates pulses, and the GPIO has them otherwise.
//!
//! # Timing
//!
//! The first period begins [`STARTING`] after the task SEQSTART, as on an
//! nRF52840-QIAA-D with a PWM_CLK of 1 MHz. Later values take no time to load,
//! so that a period is never too short for one (section 6.17.3). A SEQSTART of
//! a PWM that is running takes effect with the next period.
//!
//! COUNTERTOP is taken with a value from the RAM, as section 6.17.1 has it and
//! that chip does. Table 30 has it taken at the end of each period.
//!
//! LOOPSDONE comes with the last SEQEND\[1\], as in figures 87 and 88 and on
//! that chip. In figure 85 it comes a period later. As REFRESH and ENDDELAY
//! "are ignored at the end of a complex sequence", a SEQSTART by a shortcut
//! from it then follows without a gap.
// TODO: measure on hardware whether the time to the first period depends on
// PRESCALER.
//!
//! # What is a finding
//!
//! A second NEXTSTEP in a period, which no document has. That chip ignored it.
//!
//! # Errata
//!
//! Erratum 183, false SEQEND events with the shortcuts from LOOPSDONE to
//! SEQSTART if sequence 1 has a single value, has no model. The document does
//! not say when they come (4413_679 v1.4 section 3.20).
//!
//! # What is a fault
//!
//! What the document does not define or allow:
//!
//! - a task of a PWM that is not enabled
//! - a sequence without values, with a number that LOAD does not divide, or
//!   outside the RAM
//! - a COUNTERTOP below 3, also one from the RAM
//! - changing MODE, DECODER, PRESCALER or LOOP while pulses are generated,
//!   which "immediately" does something
//! - changing a PSEL register while the PWM is enabled
//! - a SEQSTART between STOP and STOPPED, after which an nRF52840-QIAA-D gave a
//!   SEQEND without a SEQSTARTED
//! - OUT\[3\] with a pin if LOAD is WaveForm

use std::mem::take;

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Size};
use microsim_core::sim::{first, join};

use crate::easydma::{Buffer, Channel as Dma};
use crate::interface::{self, Block, Io, Model, Refused, Short};
use crate::nvmc::Area;
use crate::pads::{Use, pin_output, pin_release, pin_take};
use crate::serial::Serial;

const STOP: u32 = 0x004;
const SEQSTART: [u32; 2] = [0x008, 0x00C];
const NEXTSTEP: u32 = 0x010;
const STOPPED: u32 = 0x104;
const SEQSTARTED: [u32; 2] = [0x108, 0x10C];
const SEQEND: [u32; 2] = [0x110, 0x114];
const PWMPERIODEND: u32 = 0x118;
const LOOPSDONE: u32 = 0x11C;
const ENABLE: u32 = 0x500;
const MODE: u32 = 0x504;
const COUNTERTOP: u32 = 0x508;
const PRESCALER: u32 = 0x50C;
const DECODER: u32 = 0x510;
const LOOP: u32 = 0x514;
const SEQ: u32 = 0x520;
const SEQ_END: u32 = SEQ + 0x40;
const PSEL: u32 = 0x560;
const PSEL_END: u32 = PSEL + 16;

/// LOAD of DECODER.
const LOAD: u32 = 3;
const COMMON: u32 = 0;
const GROUPED: u32 = 1;
const WAVE_FORM: u32 = 3;
/// MODE of DECODER: NextStep.
const NEXT_STEP: u32 = 1 << 8;

/// The polarity in a value: the first edge in a period is falling.
const FALLING: u16 = 1 << 15;

const OUTPUTS: usize = 4;
/// The cycles of a period of PWM_CLK without a prescaler, 16 MHz.
const TICK: u64 = 4;
/// The cycles from a SEQSTART to the first period, half a microsecond.
const STARTING: u64 = 32;

/// The registers of a sequence.
#[derive(Clone, Copy)]
struct Sequence {
    /// PTR and CNT.
    values: Dma,
    refresh: u32,
    end_delay: u32,
}

/// A sequence that is played.
#[derive(Clone, Copy)]
struct Playback {
    sequence: usize,
    values: Buffer,
    /// How often sequence 1 is still to end, or 0 for a single sequence.
    loops: u32,
    /// The periods to come before the next value.
    periods: u32,
    /// The last value has been loaded, and stays.
    is_done: bool,
}

/// What a period begins with: the values from `address` on, or those of the
/// last one.
type Load = Option<u32>;

#[derive(Clone)]
pub(crate) struct Pwm {
    ram: Area,
    is_enabled: bool,
    mode: u32,
    countertop: u32,
    prescaler: u32,
    decoder: u32,
    loops: u32,
    sequences: [Sequence; 2],
    psel: [u32; OUTPUTS],
    /// The sequence that a SEQSTART wants played, from the next period on.
    starting: Option<(usize, Buffer)>,
    playback: Option<Playback>,
    /// A NEXTSTEP has come in this period.
    is_stepped: bool,
    /// A STOP has come.
    is_stopping: bool,
    /// Whether pulses are generated or about to be, on which pins.
    generates: Option<Vec<(usize, usize)>>,
    /// It has those pins, from the first period on.
    has_pins: bool,
    /// How often that has begun or ended.
    changes: u64,
    /// The compare values, with their polarity.
    compares: [u16; OUTPUTS],
    /// The top of the counter in this period.
    top: u32,
}

impl Pwm {
    pub fn new(ram: Area) -> Pwm {
        let sequence = Sequence { values: Dma::of_samples(), refresh: 1, end_delay: 0 };
        Pwm {
            ram,
            is_enabled: false,
            mode: 0,
            countertop: 0x3FF,
            prescaler: 0,
            decoder: 0,
            loops: 0,
            sequences: [sequence; 2],
            psel: [u32::MAX; OUTPUTS],
            starting: None,
            playback: None,
            is_stepped: false,
            is_stopping: false,
            generates: None,
            has_pins: false,
            changes: 0,
            compares: [0; OUTPUTS],
            top: 0,
        }
    }

    /// How many values of 16 bits LOAD takes at a time.
    fn width(&self) -> u32 {
        match self.decoder & LOAD {
            COMMON => 1,
            GROUPED => 2,
            _ => 4,
        }
    }

    /// The values of `sequence`, which starts.
    fn values(&mut self, sequence: usize) -> Result<Buffer, Refused> {
        let width = self.width();
        let values = self.sequences[sequence].values.buffer(self.ram)?;
        if values.size == 0 || !values.size.is_multiple_of(2 * width) {
            return Err(Refused::Undefined("a sequence of the PWM that LOAD does not divide"));
        }
        Ok(values)
    }

    fn start(&mut self, sequence: usize, io: &mut Io) -> Result<(), Refused> {
        if self.is_stopping {
            return Err(Refused::Undefined("a SEQSTART of the PWM before STOPPED"));
        }
        self.starting = Some((sequence, self.values(sequence)?));
        if self.generates.is_some() {
            return Ok(());
        }
        if self.decoder & LOAD == WAVE_FORM && Serial::pin_of(self.psel[3]).is_some() {
            return Err(Refused::Undefined("OUT[3] of the PWM with a pin in the mode WaveForm"));
        }
        let pins = self.psel.iter().enumerate();
        let pins = pins.filter_map(|(n, &psel)| Some((n, Serial::pin_of(psel)?)));
        self.generates = Some(pins.collect());
        self.changes += 1;
        io.wake();
        Ok(())
    }

    /// Take the pins for the first period, which begins at this cycle and then
    /// drives them.
    fn pins_take(&mut self, bus: &mut BusCx) -> Result<(), Refused> {
        self.has_pins = true;
        for &(_, pin) in self.generates.iter().flatten() {
            pin_take(bus, pin, Use::Output(false))?;
        }
        Ok(())
    }

    /// Stop generating pulses, and give the pins back to the GPIO.
    fn stop(&mut self, bus: &mut BusCx) {
        let pins = self.generates.take();
        if take(&mut self.has_pins) {
            for (_, pin) in pins.into_iter().flatten() {
                pin_release(bus, pin, Use::Output(false));
            }
        }
        self.changes += 1;
        (self.starting, self.playback) = (None, None);
        (self.is_stepped, self.is_stopping) = (false, false);
    }

    /// What the period that begins loads from the RAM.
    fn load(&mut self) -> Result<Load, Refused> {
        if let Some((sequence, values)) = self.starting.take() {
            self.playback =
                Some(Playback { sequence, values, loops: self.loops, periods: 0, is_done: false });
            self.is_stepped = false;
            return Ok(Some(values.address));
        }
        let is_stepped = take(&mut self.is_stepped);
        let Some(mut playback) = self.playback else { return Ok(None) };
        if playback.is_done {
            return Ok(None);
        }
        if self.decoder & NEXT_STEP != 0 {
            if !is_stepped {
                return Ok(None);
            }
        } else if playback.periods != 0 {
            playback.periods -= 1;
            self.playback = Some(playback);
            return Ok(None);
        }
        if playback.values.done == playback.values.size {
            playback.sequence ^= 1;
            playback.values = self.values(playback.sequence)?;
        }
        self.playback = Some(playback);
        Ok(Some(playback.values.address + playback.values.done))
    }

    /// The period that begins has loaded `values`.
    fn loaded(&mut self, values: &[u16], io: &mut Io) -> Result<(), Refused> {
        self.compares = match (self.decoder & LOAD, values) {
            (COMMON, &[all]) => [all; 4],
            (GROUPED, &[low, high]) => [low, low, high, high],
            (_, &[a, b, c, d]) => [a, b, c, d],
            _ => unreachable!("LOAD does not change while pulses are generated"),
        };
        let playback = self.playback.as_mut().expect("a sequence is played");
        let Playback { sequence, .. } = *playback;
        if playback.values.done == 0 {
            io.event(SEQSTARTED[sequence]);
        }
        playback.values.done += 2 * values.len() as u32;
        playback.periods = self.sequences[sequence].refresh;
        if playback.values.done < playback.values.size {
            return Ok(());
        }
        playback.periods += self.sequences[sequence].end_delay;
        let is_looped = playback.loops != 0;
        if sequence == 1 {
            playback.loops = playback.loops.saturating_sub(1);
        }
        playback.is_done = playback.loops == 0;
        let is_loop_done = is_looped && playback.is_done;
        io.event(SEQEND[sequence]);
        if is_loop_done {
            io.event(LOOPSDONE);
        }
        Ok(())
    }

    /// Take COUNTERTOP for the period that begins.
    fn top_take(&mut self) -> Result<(), Refused> {
        self.top = match self.decoder & LOAD {
            WAVE_FORM => self.compares[3].into(),
            _ => self.countertop,
        };
        if !(3..0x8000).contains(&self.top) {
            return Err(Refused::Undefined("a COUNTERTOP of the PWM below 3 or above 32767"));
        }
        Ok(())
    }

    /// The level of output `n` once the counter has counted `ticks` in the
    /// period, and the ticks at which it changes next.
    ///
    /// By section 6.17.1 an output is inverted as the counter reaches its
    /// compare value, for up-and-down for the second time too, and not at all
    /// if that is above COUNTERTOP.
    fn output(&self, n: usize, ticks: u32) -> (bool, Option<u32>) {
        let (compare, falls) = (self.compares[n] & !FALLING, self.compares[n] & FALLING != 0);
        let (compare, period) = (u32::from(compare).min(self.top), self.period());
        let end = if self.mode == 0 { period } else { period - compare };
        let is_past = (compare..end).contains(&ticks);
        let next = [compare, end].into_iter().find(|&edge| edge > ticks && edge < period);
        (is_past != falls, next)
    }

    /// The ticks of a period: "TPWM(Up) = TPWM_CLK * COUNTERTOP" and
    /// "TPWM(Up And Down) = TPWM_CLK * 2 * COUNTERTOP".
    fn period(&self) -> u32 {
        self.top << self.mode
    }

    fn enable(&mut self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        if value > 1 {
            return Err(Refused::Undefined("a reserved value of ENABLE"));
        }
        if value == 0 {
            self.stop(bus);
        }
        self.is_enabled = value == 1;
        Ok(())
    }

    /// Refuse a change that the document wants before pulses are generated.
    fn idle_check(&self) -> Result<(), Refused> {
        if self.generates.is_some() {
            return Err(Refused::Undefined("a change of how the PWM generates pulses as it does"));
        }
        Ok(())
    }

    fn sequence_write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let sequence = &mut self.sequences[(offset / 0x20) as usize];
        match offset % 0x20 {
            register @ (0 | 4) => sequence.values.write(register, value)?,
            8 | 12 if value > 0x00FF_FFFF => {
                return Err(Refused::Undefined("a REFRESH or an ENDDELAY above 24 bits"));
            }
            8 => sequence.refresh = value,
            12 => sequence.end_delay = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}

impl Model for Pwm {
    const SHORTS: &'static [Short] = &[
        (0, SEQEND[0], STOP),
        (1, SEQEND[1], STOP),
        (2, LOOPSDONE, SEQSTART[0]),
        (3, LOOPSDONE, SEQSTART[1]),
        (4, LOOPSDONE, STOP),
    ];

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        if !self.is_enabled {
            return Err(Refused::Undefined("a task of a PWM that is not enabled"));
        }
        match task {
            STOP if self.generates.is_some() => self.is_stopping = true,
            STOP => io.event(STOPPED),
            NEXTSTEP if self.generates.is_none() || self.decoder & NEXT_STEP == 0 => {}
            NEXTSTEP if self.is_stepped => {
                io.undocumented("the PWM's second NEXTSTEP in a period");
            }
            NEXTSTEP => self.is_stepped = true,
            _ if task == SEQSTART[0] => self.start(0, io)?,
            _ if task == SEQSTART[1] => self.start(1, io)?,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            ENABLE => self.is_enabled.into(),
            MODE => self.mode,
            COUNTERTOP => self.countertop,
            PRESCALER => self.prescaler,
            DECODER => self.decoder,
            LOOP => self.loops,
            SEQ..SEQ_END => {
                let sequence = &self.sequences[((offset - SEQ) / 0x20) as usize];
                match (offset - SEQ) % 0x20 {
                    register @ (0 | 4) => sequence.values.read(register)?,
                    8 => sequence.refresh,
                    12 => sequence.end_delay,
                    _ => return Err(Refused::NoModel),
                }
            }
            PSEL..PSEL_END => self.psel[(offset - PSEL) as usize / 4],
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        let (register, bits) = match offset {
            ENABLE => return self.enable(value, io.bus),
            SEQ..SEQ_END => return self.sequence_write(offset - SEQ, value),
            PSEL..PSEL_END if self.is_enabled => {
                return Err(Refused::Undefined("a write of a PSEL register of an enabled PWM"));
            }
            PSEL..PSEL_END => {
                self.psel[(offset - PSEL) as usize / 4] = value;
                return Ok(());
            }
            COUNTERTOP => (&mut self.countertop, 0x7FFF),
            MODE | PRESCALER | DECODER | LOOP => {
                self.idle_check()?;
                match offset {
                    MODE => (&mut self.mode, 1),
                    PRESCALER => (&mut self.prescaler, 7),
                    DECODER => (&mut self.decoder, LOAD | NEXT_STEP),
                    _ => (&mut self.loops, 0xFFFF),
                }
            }
            _ => return Err(Refused::NoModel),
        };
        if value & !bits != 0 {
            return Err(Refused::Undefined("a write of 1 to a reserved bit of the PWM"));
        }
        *register = value;
        Ok(())
    }

    fn is_transferring(&self) -> bool {
        self.starting.is_some() || self.playback.is_some()
    }

    /// The GPIO takes its pins back by itself.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        let changes = self.changes + 1;
        self.clone_from(initial);
        self.changes = changes;
    }
}

type PwmCx = Cx<Block<Pwm>>;

/// Generate pulses.
pub(crate) async fn run(cx: PwmCx) {
    join(generate(&cx), interface::run(cx)).await;
}

fn act(cx: &PwmCx, act: impl FnOnce(&mut Pwm, &mut Io) -> Result<(), Refused>) {
    cx.access(|block, bus| block.drive(bus, act));
}

async fn generate(cx: &PwmCx) {
    loop {
        let changes = cx.regs(|block| block.model.changes);
        if cx.regs(|block| block.model.generates.is_none()) {
            cx.written().await;
            continue;
        }
        let mut start = cx.now() + STARTING;
        if !passed(cx, start, changes).await {
            continue;
        }
        act(cx, |pwm, io| pwm.pins_take(io.bus));
        while let Some(next) = period(cx, start, changes).await {
            start = next;
        }
    }
}

/// Generate the period that begins at the cycle `start`, unless the generation
/// that `changes` numbers is over before that ends. Returns the cycle at which
/// the next one begins, if one does.
async fn period(cx: &PwmCx, start: u64, changes: u64) -> Option<u64> {
    let mut load = None;
    act(cx, |pwm, _| {
        load = pwm.load()?;
        Ok(())
    });
    if let Some(address) = load {
        let mut values = Vec::new();
        for n in 0..cx.regs(|block| block.model.width()) {
            let value = cx.bus_read(address + 2 * n, Size::Half).await;
            values.push(value.expect("the sequence is in the RAM") as u16);
        }
        act(cx, |pwm, io| {
            pwm.loaded(&values, io)?;
            pwm.top_take()
        });
    }
    let (tick, period) = cx.regs(|block| (TICK << block.model.prescaler, block.model.period()));
    let mut ticks = 0;
    while ticks < period {
        let mut next = period;
        act(cx, |pwm, io| {
            for &(n, pin) in pwm.generates.iter().flatten() {
                let (level, edge) = pwm.output(n, ticks);
                pin_output(io.bus, pin, level);
                next = next.min(edge.unwrap_or(period));
            }
            Ok(())
        });
        ticks = next;
        if !passed(cx, start + u64::from(ticks) * tick, changes).await {
            return None;
        }
    }
    let mut goes_on = true;
    act(cx, |pwm, io| {
        io.event(PWMPERIODEND);
        if pwm.is_stopping {
            pwm.stop(io.bus);
            io.event(STOPPED);
            goes_on = false;
        }
        Ok(())
    });
    goes_on.then_some(start + u64::from(period) * tick)
}

/// Wait for `cycle`. Returns whether the generation that `changes` numbers goes
/// on until then.
async fn passed(cx: &PwmCx, cycle: u64, changes: u64) -> bool {
    loop {
        if cx.regs(|block| block.model.changes) != changes {
            return false;
        }
        if cx.now() >= cycle {
            return true;
        }
        first([cx.until(cycle), cx.written()]).await;
    }
}
