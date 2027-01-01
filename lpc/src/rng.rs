//! The random number generator, RNG: UM11126 rev 2.8 sections 47.15 and 47.16.
//!
//! The numbers are random only to the firmware. They follow from the
//! simulation's seed, see [`microsim_core::sim::Sim::with_seed`], and the
//! chip's reference, so that a run can be repeated. A reset does not start them
//! over, as a chip does not repeat its numbers either.
//!
//! RANDOM_NUMBER has a new number at each read, however soon that is.
//! REFRESH_CNT counts the updates of CLK_RATIO since then, up to 31. The chi
//! squared test has its result after some of them, which is always a good one.
//!
//! The manual has MODE 0 disable the counter, and yet waits for REFRESH_CNT in
//! section 47.15.6 without setting MODE. So do `fsl_rng.c` of NXP's SDK and
//! `lpc55-hal`, which does not even turn the test on. Here the counter counts
//! in every mode.
//!
//! Section 47.15.5 and `fsl_rng.c` power the RNG up with PDEN_RNG of PDRUNCFG0,
//! which is set after reset. `lpc55-hal` only turns its clock on, and runs on
//! chips. Here the RNG works without the former.
//!
//! Not modelled, and faults: the reserved values of CLOCK_SEL and DATA_SEL.
// TODO: measure on hardware: how long an update takes and what SHIFT4X does to
// it, how many the test takes, PDEN_RNG and MODE, and the registers as the boot
// ROM leaves them.

use microsim_core::param::draw;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::{Builder, Sim};

use crate::bus::{Block, Modelled, Refused};
use crate::fifos::check;

const RANDOM_NUMBER: u32 = 0x0;
const COUNTER_VAL: u32 = 0x8;
const COUNTER_CFG: u32 = 0xC;
const ONLINE_TEST_CFG: u32 = 0x10;
const ONLINE_TEST_VAL: u32 = 0x14;
const MODULEID: u32 = 0xFFC;

/// Table 1009. By tables 1014 and 1015, and the SVD, the last two are not 0
/// after reset.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "RANDOM_NUMBER", offset: RANDOM_NUMBER, reset: None },
    Modelled { name: "COUNTER_VAL", offset: COUNTER_VAL, reset: Some(0) },
    Modelled { name: "COUNTER_CFG", offset: COUNTER_CFG, reset: Some(0) },
    Modelled { name: "ONLINE_TEST_CFG", offset: ONLINE_TEST_CFG, reset: Some(0) },
    Modelled { name: "ONLINE_TEST_VAL", offset: ONLINE_TEST_VAL, reset: Some(UNTESTED) },
    Modelled { name: "MODULEID", offset: MODULEID, reset: Some(ID) },
];

/// COUNTER_VAL (table 1011): where REFRESH_CNT is, and its highest value.
const REFRESH_CNT_AT: u32 = 8;
const REFRESH_CNT_MAX: u64 = 31;

/// COUNTER_CFG (table 1012).
const MODE: u32 = 3;
const ONCE: u32 = 1;
const CLOCK_SEL_AT: u32 = 2;
const CLOCK_SEL_MAX: u32 = 4;
const SHIFT4X_AT: u32 = 5;
const COUNTER_CFG_BITS: u32 = 0xFF;

/// ONLINE_TEST_CFG (table 1013). DATA_SEL has only the one value.
const ACTIVATE: u32 = 1;

/// ONLINE_TEST_VAL (table 1014): MIN_CHI_SQUARED, and MAX_CHI_SQUARED above it,
/// without a result and with one. `fsl_rng.c` waits until the first is the
/// lower one, and repeats the test if the second is above 4.
const UNTESTED: u32 = 0x0F0;
const TESTED: u32 = 0x320;

/// Table 1015.
const ID: u32 = 0xA0B8_3200;

/// The clocks from one update of CLK_RATIO to the next, and the updates that
/// the test takes. Both are assumptions.
const UPDATE: u64 = 64;
const TEST: u64 = 16;

/// What a chip's random values follow from: the seed of the simulation and the
/// chip's reference.
#[derive(Clone)]
pub(crate) struct Noise {
    seed: u64,
    reference: String,
}

impl Noise {
    /// That of the chip that `sim` builds.
    pub fn of(sim: &Builder) -> Noise {
        let reference = Sim::component(sim, sim.component()).reference.clone();
        Noise { seed: sim.seed(), reference }
    }

    /// The value for `symbol`, always the same.
    pub fn draw(&self, symbol: &str) -> u64 {
        draw(self.seed, &self.reference, symbol)
    }
}

pub(crate) struct Rng {
    noise: Noise,
    /// How many numbers were drawn.
    count: u64,
    counter_cfg: u32,
    /// When RANDOM_NUMBER was last read, and COUNTER_CFG written.
    read_at: u64,
    configured_at: u64,
    /// Since when the test is on, if it is.
    tested_from: Option<u64>,
}

impl Rng {
    pub fn new(noise: Noise) -> Rng {
        Rng { noise, count: 0, counter_cfg: 0, read_at: 0, configured_at: 0, tested_from: None }
    }

    fn number(&mut self) -> u32 {
        self.count += 1;
        self.noise.draw(&format!("RNG {}", self.count)) as u32
    }

    /// The updates of CLK_RATIO since the cycle `since`.
    fn updates(&self, since: u64, cycle: u64) -> u64 {
        let update = UPDATE << (2 * (self.counter_cfg >> SHIFT4X_AT));
        cycle.saturating_sub(since) / update
    }

    fn counter(&self, cycle: u64) -> u32 {
        let updates = self.updates(self.read_at, cycle);
        if updates == 0 && self.count == 0 {
            return 0;
        }
        let ratio = self.noise.draw(&format!("CLK_RATIO {} {updates}", self.count)) as u32 & 0xFF;
        (updates.min(REFRESH_CNT_MAX) as u32) << REFRESH_CNT_AT | ratio
    }
}

impl Block for Rng {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            RANDOM_NUMBER => {
                self.read_at = cx.cycle;
                self.number()
            }
            COUNTER_VAL => self.counter(cx.cycle),
            // "Will return to 00 once done."
            COUNTER_CFG
                if self.counter_cfg & MODE == ONCE
                    && self.updates(self.configured_at, cx.cycle) > 0 =>
            {
                self.counter_cfg &= !MODE;
                self.counter_cfg
            }
            COUNTER_CFG => self.counter_cfg,
            ONLINE_TEST_CFG => self.tested_from.map_or(0, |_| ACTIVATE),
            ONLINE_TEST_VAL => match self.tested_from {
                Some(since) if self.updates(since, cx.cycle) >= TEST => TESTED,
                _ => UNTESTED,
            },
            MODULEID => ID,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            COUNTER_CFG => {
                check(value, COUNTER_CFG_BITS, &[])?;
                if value >> CLOCK_SEL_AT & 7 > CLOCK_SEL_MAX {
                    return Err(Refused::Unmodelled("a reserved clock of the RNG (CLOCK_SEL)"));
                }
                if value & MODE == MODE {
                    return Err(Refused::Unmodelled("the reserved mode of the RNG's counter"));
                }
                (self.counter_cfg, self.configured_at) = (value, cx.cycle);
            }
            ONLINE_TEST_CFG => {
                check(value, ACTIVATE, &[])?;
                let since = self.tested_from.unwrap_or(cx.cycle);
                self.tested_from = (value == ACTIVATE).then_some(since);
            }
            RANDOM_NUMBER | COUNTER_VAL | ONLINE_TEST_VAL | MODULEID => {
                return Err(Refused::Unmodelled("a write of a register that is read-only"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        (self.counter_cfg, self.tested_from) = (0, None);
        (self.read_at, self.configured_at) = (cx.cycle, cx.cycle);
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.reset(Reset::External, cx);
        Ok(())
    }
}
