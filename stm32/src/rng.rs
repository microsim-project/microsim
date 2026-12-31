//! The true random number generator (RNG) of the STM32U5: RM0456 rev 7 chapter
//! 48.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function ends the steps of the generation.
//!
//! The numbers are random only to the firmware. They follow from the
//! simulation's seed, see [`microsim_core::sim::Sim::with_seed`], and the
//! chip's reference, so that a run can be repeated. A reset does not start them
//! over.
//!
//! The noise source is sampled with the clock that RCC selects, and the
//! conditioning runs on HCLK. A step of the generation, or its part, is a
//! number of samples and then a number of HCLK cycles, from table 463 and
//! section 48.5. Four words are ready after the initialization, and four more
//! wait behind them. Then the RNG rests until the first four are read. RNGEN
//! clear stops the samples only, and so does a clock that is off. Without its
//! clock enable in RCC the RNG stands still.
//!
//! The model's noise source has no errors, so SECS and SEIS stay clear, and the
//! thresholds in RNG_HTCR have no effect. The clock checker finds a clock that
//! is off.
// TODO: measure on hardware whether the analog noise source needs its 16 cycles
// again as RNGEN is set after the initialization. The model does without.
//!
//! Not modelled, and a fault:
//!
//! - a configuration that is neither the reset value nor A, B or C of table
//!   464. The table leaves A to AN4230, so it is as ST's device header
//!   stm32u545xx.h has it, in RNG_CR_NIST_VALUE
//! - CLKDIV and CED with RNGEN set before and after the write, which "can be
//!   written only when the core is disabled"
//! - RNG_NSCR without an oscillator
//! - Stop mode while it samples or conditions. Section 48.3.8 has firmware
//!   clear RNGEN before
//! - accesses narrower than a word, for which "an AHB bus error is generated"
//!   (section 48.2).

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_core::param::draw;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{NetId, Square};
use microsim_core::sim::{Sim, Time, first};

use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, mco};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const SR: u32 = 0x04;
    pub const DR: u32 = 0x08;
    pub const NSCR: u32 = 0x0C;
    pub const HTCR: u32 = 0x10;
}

// RNG_CR, section 48.7.1.
pub const RNGEN: u32 = 1 << 2;
pub const IE: u32 = 1 << 3;
pub const CED: u32 = 1 << 5;
pub const ARDIS: u32 = 1 << 7;
pub const RNG_CONFIG3: u32 = 0xF << 8;
pub const NISTC: u32 = 1 << 12;
pub const RNG_CONFIG2: u32 = 0b111 << 13;
pub const CLKDIV: u32 = 0xF << 16;
pub const RNG_CONFIG1: u32 = 0x3F << 20;
pub const CONDRST: u32 = 1 << 30;
pub const CONFIGLOCK: u32 = 1 << 31;

/// The configuration bits, which are written with CONDRST only.
const CONFIGURATION: u32 = CED | ARDIS | RNG_CONFIG3 | NISTC | RNG_CONFIG2 | CLKDIV | RNG_CONFIG1;

// RNG_SR, section 48.7.2.
pub const DRDY: u32 = 1 << 0;
pub const CECS: u32 = 1 << 1;
pub const SECS: u32 = 1 << 2;
pub const CEIS: u32 = 1 << 5;
pub const SEIS: u32 = 1 << 6;

/// RNG_NSCR's EN_OSCx, section 48.7.4.
const EN_OSC: u32 = 0x0003_FFFF;

const CR_RESET: u32 = 0x0080_0D00;
const HTCR_RESET: u32 = 0x0000_72AC;

/// The words that the conditioning gives at once.
const WORDS: usize = 4;
/// The HCLK cycles of a round of the conditioning, section 48.5.
const ROUND: u64 = 203;

/// The registers of the RNG, with the reset values of section 48.7.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(CR_RESET) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "NSCR", offset: reg::NSCR, reset: Some(EN_OSC) },
    ModelledRegister { name: "HTCR", offset: reg::HTCR, reset: Some(HTCR_RESET) },
];

/// Add the RNG.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the RNG has one interrupt") };
    let reference = Sim::component(cx.sim, cx.sim.component()).reference.clone();
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        clock: cx.signal(mco::RNG),
        noise: Noise { seed: cx.sim.seed(), reference, count: 0 },
        cr: CR_RESET,
        interrupts: 0,
        nscr: EN_OSC,
        htcr: HTCR_RESET,
        is_clock_slow: false,
        output: VecDeque::new(),
        conditioned: None,
        step: None,
        sampled: Sampled { clock: None, until: Time::ZERO },
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// End the steps of the generation, and check the clock as it changes.
async fn behaviour(cx: Cx<Regs>) {
    let clock = cx.regs(|regs| regs.clock);
    loop {
        cx.access(Regs::settle);
        let ends = cx.access(Regs::ends);
        let changes = [cx.written(), cx.wave_changed(clock), cx.clock_changed()];
        first(changes.into_iter().chain(ends.map(|ends| cx.until(ends)))).await;
    }
}

/// What the numbers follow from.
#[derive(Clone, Debug)]
struct Noise {
    seed: u64,
    reference: String,
    /// How many numbers were drawn.
    count: u64,
}

impl Noise {
    /// The next word. It is not 0, as section 48.7.3 has that for an error.
    fn word(&mut self) -> u32 {
        loop {
            let word = draw(self.seed, &self.reference, &format!("RNG {}", self.count)) as u32;
            self.count += 1;
            if word != 0 {
                return word;
            }
        }
    }
}

/// A part of a step: a number of cycles of the RNG's clock, and then a number
/// of HCLK cycles.
#[derive(Clone, Copy, Debug)]
struct Part {
    samples: u64,
    conditioning: u64,
    /// When the HCLK cycles are over, once the samples are there.
    ends: Option<u64>,
}

/// A step of the generation, which is over when both its parts are.
#[derive(Clone, Copy, Debug)]
struct Step {
    kind: Kind,
    parts: [Part; 2],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    /// The end of the reset of the conditioning, after CONDRST was cleared.
    Release,
    /// The start of the noise source and the start-up health tests.
    StartUp,
    /// The initialization of the conditioning keys, with the first four words.
    Keys,
    /// Four more words.
    Words,
}

/// Up to when the samples are counted, and the clock since.
#[derive(Clone, Copy, Debug)]
struct Sampled {
    clock: Option<Square>,
    until: Time,
}

#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    /// The net of the RNG's clock.
    clock: NetId,
    noise: Noise,
    cr: u32,
    /// CEIS.
    interrupts: u32,
    nscr: u32,
    htcr: u32,
    /// CECS.
    is_clock_slow: bool,
    /// The output FIFO.
    output: VecDeque<u32>,
    /// The conditioning output register.
    conditioned: Option<[u32; WORDS]>,
    step: Option<Step>,
    sampled: Sampled,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// RNG_CONFIG1 of RNG_CR.
fn config1(cr: u32) -> u32 {
    (cr & RNG_CONFIG1) >> RNG_CONFIG1.trailing_zeros()
}

/// Whether `cr` has configuration B of table 464.
fn is_configuration_b(cr: u32) -> bool {
    config1(cr) == 0x18 && cr & (NISTC | RNG_CONFIG3) == NISTC
}

/// Whether `cr` has configuration A of table 464, from ST's device header.
fn is_configuration_a(cr: u32) -> bool {
    config1(cr) == 0x0F && cr & (NISTC | RNG_CONFIG3) == NISTC | RNG_CONFIG3
}

/// Whether `cr` has the values of configuration C of table 464 with NISTC set,
/// as Embassy has them. RNG_CONFIG3 then gives the two loops that the table has
/// for C.
fn is_configuration_c_custom(cr: u32) -> bool {
    config1(cr) == 0x0F && cr & (NISTC | RNG_CONFIG3) == NISTC | 0xD << 8
}

/// Whether the manual has the timing of the configuration in `cr`: A, B, and
/// the reset value and C, which differ in RNG_CONFIG1. RNG_CONFIG3 counts with
/// NISTC only. RNG_CONFIG2 may be 1, "when RNG power consumption is critical".
fn is_configuration_known(cr: u32) -> bool {
    let is_default = cr & NISTC == 0 && matches!(config1(cr), 0x08 | 0x0F);
    cr & RNG_CONFIG2 <= 1 << RNG_CONFIG2.trailing_zeros()
        && (is_default
            || is_configuration_a(cr)
            || is_configuration_b(cr)
            || is_configuration_c_custom(cr))
}

impl Step {
    /// `parts` are the cycles of the RNG's clock and of HCLK for each part.
    fn new(kind: Kind, parts: [(u64, u64); 2]) -> Step {
        let part = |(samples, conditioning)| Part { samples, conditioning, ends: None };
        Step { kind, parts: parts.map(part) }
    }

    /// The step `kind` with the configuration in `cr`.
    fn of(kind: Kind, cr: u32) -> Step {
        let divider = 1 << ((cr & CLKDIV) >> CLKDIV.trailing_zeros());
        // With NISTC clear "two conditioning loops are performed". Otherwise
        // "RNG_CONFIG3[1:0] defines the loop number N".
        let config3 = (cr & RNG_CONFIG3) >> RNG_CONFIG3.trailing_zeros();
        let loops = if cr & NISTC == 0 { 2 } else { u64::from(config3 & 0b11) + 1 };
        let is_b = is_configuration_b(cr);
        let parts = match kind {
            // Section 48.7.1: "about 2 AHB clock cycles + 2 RNG clock cycles".
            Kind::Release => [(2, 2), (0, 0)],
            // Table 463 and the note below it.
            Kind::StartUp if is_b => [(16 + 1035 * divider, 0), (0, 13 * ROUND)],
            Kind::StartUp => {
                let wait = if config1(cr) == 0x08 { 16 } else { 192 };
                [(wait + 11 + 1024 * divider, 0), (0, 13 * ROUND)]
            }
            Kind::Keys if is_b => [(3 * 32 * divider, ROUND), (32 * divider, 4 * ROUND)],
            Kind::Keys => {
                let keys = ((1 + 2 * loops) * 128 * divider, ROUND);
                [keys, (128 * divider, (2 * loops + 2) * ROUND)]
            }
            // Section 48.5: the slower of the two stages.
            Kind::Words if is_b => [(32 * divider, 0), (0, ROUND)],
            Kind::Words => [(128 * loops * divider, 0), (0, loops * ROUND)],
        };
        Step::new(kind, parts)
    }
}

impl Regs {
    /// Whether the noise source is sampled during `step`.
    fn is_sampling(&self, step: &Step) -> bool {
        step.kind == Kind::Release || self.cr & RNGEN != 0
    }

    /// Bring the generation up to now, and take the clock as it is.
    fn settle(&mut self, cx: &mut BusCx) {
        let now = cx.time();
        let clock = cx.nets.wave(self.clock).clock();
        let sampled = std::mem::replace(&mut self.sampled, Sampled { clock, until: now });
        let samples = sampled.clock.map_or(0, |clock| clock.rises().between(sampled.until, now));
        if let Some(mut step) = self.step {
            let samples = if self.is_sampling(&step) { samples } else { 0 };
            for part in &mut step.parts {
                part.samples = part.samples.saturating_sub(samples);
                if part.samples == 0 {
                    part.ends.get_or_insert(cx.cycle + part.conditioning);
                }
            }
            self.step = Some(step);
            if step.parts.iter().all(|part| part.ends.is_some_and(|ends| cx.cycle >= ends)) {
                self.step_end(step.kind, cx.cycle);
            }
        }
        // Section 48.3.6: the clock "must be higher than the AHB clock
        // frequency divided by 32", which all that RCC selects are, while they
        // run.
        let is_slow = self.cr & (RNGEN | CED) == RNGEN && clock.is_none();
        if is_slow && !self.is_clock_slow {
            self.interrupts |= CEIS;
        }
        self.is_clock_slow = is_slow;
        cx.shared_mut::<Shared>().u5.rng_has_numbers = self.has_numbers();
    }

    /// Whether the noise source is on, and there are words of it.
    fn has_numbers(&self) -> bool {
        self.cr & RNGEN != 0 && !self.output.is_empty()
    }

    /// Begin the step `kind` at `cycle`.
    fn step_start(&mut self, kind: Kind, cycle: u64) {
        let mut step = Step::of(kind, self.cr);
        for part in step.parts.iter_mut().filter(|part| part.samples == 0) {
            part.ends = Some(cycle + part.conditioning);
        }
        self.step = Some(step);
    }

    /// Go on after the step `kind`.
    fn step_end(&mut self, kind: Kind, cycle: u64) {
        self.step = None;
        match kind {
            Kind::Release => {
                self.cr &= !CONDRST;
                if self.cr & RNGEN != 0 {
                    self.step_start(Kind::StartUp, cycle);
                }
            }
            Kind::StartUp => self.step_start(Kind::Keys, cycle),
            Kind::Keys | Kind::Words => {
                self.conditioned = Some([(); WORDS].map(|()| self.noise.word()));
                self.output_fill(cycle);
            }
        }
    }

    /// Section 48.3.3: with the FIFO empty "the content of the 128-bit
    /// conditioning output register is pushed into the output FIFO, and a new
    /// conditioning round is automatically started".
    fn output_fill(&mut self, cycle: u64) {
        if self.output.is_empty()
            && let Some(words) = self.conditioned.take()
        {
            self.output.extend(words);
            self.step_start(Kind::Words, cycle);
        }
    }

    /// The cycle at which the first of the parts that run has its samples or is
    /// over.
    fn ends(&mut self, cx: &mut BusCx) -> Option<u64> {
        let step = self.step.as_ref()?;
        let clock = self.sampled.clock.filter(|_| self.is_sampling(step));
        let ends = step.parts.iter().filter_map(|part| match part.ends {
            Some(ends) => Some(ends).filter(|&ends| ends > cx.cycle),
            None => {
                let sampled = clock?.rises().nth_after(self.sampled.until, part.samples)?;
                Some(cx.clock.edge_at_or_after(sampled))
            }
        });
        ends.min()
    }

    fn cr_write(&mut self, value: u32, cycle: u64) -> Result<(), PeripheralFault> {
        if value & !(CONFIGURATION | CONFIGLOCK | CONDRST | IE | RNGEN) != 0 {
            return refused("a reserved bit of RNG_CR");
        }
        // Section 48.7.1: the configuration is "taken into account only if the
        // CONDRST bit is set to 1 in the same access, while CONFIGLOCK remains
        // at 0".
        let old = self.cr;
        let is_taken = value & CONDRST != 0 && old & CONFIGLOCK == 0;
        let kept = if is_taken { CONFIGLOCK } else { CONFIGLOCK | CONFIGURATION };
        let new = value & (!kept | CONFIGLOCK) | old & kept;
        if old & new & RNGEN != 0 && (old ^ new) & (CLKDIV | CED) != 0 {
            return refused("a change of CLKDIV or CED in RNG_CR with RNGEN set");
        }
        if !is_configuration_known(new) {
            return refused("a configuration in RNG_CR that RM0456 table 464 does not have");
        }
        self.cr = new;
        if value & CONDRST != 0 {
            self.output.clear();
            (self.conditioned, self.step, self.interrupts) = (None, None, 0);
        } else if old & CONDRST != 0 {
            // It reads as 1 until the reset is over.
            self.cr |= CONDRST;
            if self.step.is_none() {
                self.step_start(Kind::Release, cycle);
            }
        } else if self.step.is_none() && self.output.is_empty() && new & RNGEN != 0 {
            self.step_start(Kind::StartUp, cycle);
        }
        Ok(())
    }

    fn data_read(&mut self, cycle: u64) -> u32 {
        // Section 48.7.3: "When DRDY = 0, the RNDATA value is zero."
        let word = self.output.pop_front().unwrap_or(0);
        self.output_fill(cycle);
        word
    }

    /// RNG_SR.
    fn status(&self) -> u32 {
        let flag = |is_set: bool, flag: u32| if is_set { flag } else { 0 };
        self.interrupts | flag(self.is_clock_slow, CECS) | flag(!self.output.is_empty(), DRDY)
    }

    /// Section 48.7.4: written with CONDRST set and CONFIGLOCK clear only.
    fn is_unlocked(&self) -> bool {
        self.cr & (CONDRST | CONFIGLOCK) == CONDRST
    }

    /// The registers as `initial` has them. The noise goes on.
    fn put_back(&mut self, initial: &Self, now: Time) {
        let noise = self.noise.clone();
        self.clone_from(initial);
        (self.noise, self.sampled.until) = (noise, now);
    }
}

fn size_check(size: Size) -> Result<(), PeripheralFault> {
    if size == Size::Word {
        Ok(())
    } else {
        refused("an access to a register of the RNG that is not of a word")
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        size_check(size)?;
        self.settle(cx);
        Ok(match addr - self.base {
            reg::CR => self.cr,
            reg::SR => self.status(),
            reg::DR => {
                cx.wake();
                self.data_read(cx.cycle)
            }
            reg::NSCR => self.nscr,
            reg::HTCR => self.htcr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        size_check(size)?;
        self.settle(cx);
        match addr - self.base {
            reg::CR => self.cr_write(value, cx.cycle)?,
            // CEIS and SEIS are cleared by a 0, the others are read-only.
            reg::SR => self.interrupts &= value,
            reg::NSCR if value & !EN_OSC != 0 => return refused("a reserved bit of RNG_NSCR"),
            reg::NSCR if value == 0 => {
                return refused("RNG_NSCR without an oscillator for the RNG");
            }
            reg::NSCR if self.is_unlocked() => self.nscr = value,
            reg::HTCR if self.is_unlocked() => self.htcr = value,
            reg::NSCR | reg::HTCR | reg::DR => {}
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// Section 48.4: "Interrupts are generated only when RNG is enabled."
    fn interrupts(&self, _: u64) -> u64 {
        let is_requested =
            self.cr & (IE | RNGEN) == IE | RNGEN && self.status() & (DRDY | CEIS | SEIS) != 0;
        if is_requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let is_running = self.step.is_some_and(|step| {
            let is_conditioning = |part: &Part| part.ends.is_some_and(|ends| cx.cycle < ends);
            self.is_sampling(&step) || step.parts.iter().any(is_conditioning)
        });
        if mode.is_some() && is_running {
            return refused("Stop mode while the RNG generates numbers");
        }
        Ok(false)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.put_back(initial, cx.time());
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.put_back(initial, cx.time());
        Ok(())
    }
}

#[cfg(test)]
mod tests;
