//! The RP2350's true random number generator: RP2350 datasheet section 12.12.
//!
//! It samples a ring oscillator of its own, and has a number once it "generates
//! a block of 192 entropy bits". The samples are random only to the firmware.
//! They follow from the simulation's seed, see
//! [`microsim_core::sim::Sim::with_seed`], and the chip's reference.
//!
//! The model has the raw samples, with all three checks bypassed in
//! TRNG_DEBUG_CONTROL, as the boot ROM and the Pico SDK have it. It takes a
//! sample every SAMPLE_CNT1 cycles of `clk_sys`, "the number of rng_clk cycles
//! between two consecutive ring oscillator samples" (table 1380), and with 0
//! "one ROSC bit into EHR every cycle" (section 12.12.4.1). The samples are as
//! good as unrelated at every period, where the chip's follow the oscillator.
//!
//! From the listing of the boot ROM (section 12.12.4.1) is that the next number
//! is started by the read of EHR_DATA5, and from its published source that a
//! write to SAMPLE_CNT1 starts the number over.
//!
//! Not modelled, and faults: a number with any of the checks, as the datasheet
//! gives only typical times for it, the interrupt, and the registers for tests.

use microsim_core::param::draw;
use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};

const RNG_IMR: u32 = 0x100;
const RNG_ISR: u32 = 0x104;
const RNG_ICR: u32 = 0x108;
const TRNG_CONFIG: u32 = 0x10C;
const TRNG_VALID: u32 = 0x110;
const EHR_DATA0: u32 = 0x114;
const EHR_DATA5: u32 = 0x128;
const RND_SOURCE_ENABLE: u32 = 0x12C;
const SAMPLE_CNT1: u32 = 0x130;
const TRNG_DEBUG_CONTROL: u32 = 0x138;
const TRNG_SW_RESET: u32 = 0x140;
const TRNG_BUSY: u32 = 0x1B8;
const RST_BITS_COUNTER: u32 = 0x1BC;

/// EHR_VALID in RNG_IMR, RNG_ISR and RNG_ICR (tables 1373 to 1375).
const EHR_VALID: u32 = 1 << 0;
/// The interrupts of RNG_IMR, all masked after reset.
const MASKS: u32 = 0b1111;
/// AUTO_CORRELATE_BYPASS, TRNG_CRNGT_BYPASS and VNC_BYPASS (table 1382).
const BYPASS: u32 = 0b1110;
const SAMPLE_CNT1_RESET: u32 = 0xFFFF;

/// The bits of a number.
const BITS: u64 = 192;

const READ_ONLY: Refused = Refused::Unmodelled("a write to a read-only register");

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "RNG_IMR", offset: RNG_IMR, reset: Some(MASKS) },
    Modelled { name: "RNG_ISR", offset: RNG_ISR, reset: Some(0) },
    Modelled { name: "RNG_ICR", offset: RNG_ICR, reset: Some(0) },
    Modelled { name: "TRNG_CONFIG", offset: TRNG_CONFIG, reset: Some(0) },
    Modelled { name: "TRNG_VALID", offset: TRNG_VALID, reset: Some(0) },
    Modelled { name: "EHR_DATA0", offset: EHR_DATA0, reset: Some(0) },
    Modelled { name: "EHR_DATA1", offset: 0x118, reset: Some(0) },
    Modelled { name: "EHR_DATA2", offset: 0x11C, reset: Some(0) },
    Modelled { name: "EHR_DATA3", offset: 0x120, reset: Some(0) },
    Modelled { name: "EHR_DATA4", offset: 0x124, reset: Some(0) },
    Modelled { name: "EHR_DATA5", offset: EHR_DATA5, reset: Some(0) },
    Modelled { name: "RND_SOURCE_ENABLE", offset: RND_SOURCE_ENABLE, reset: Some(0) },
    Modelled { name: "SAMPLE_CNT1", offset: SAMPLE_CNT1, reset: Some(SAMPLE_CNT1_RESET) },
    Modelled { name: "TRNG_DEBUG_CONTROL", offset: TRNG_DEBUG_CONTROL, reset: Some(0) },
    Modelled { name: "TRNG_SW_RESET", offset: TRNG_SW_RESET, reset: Some(0) },
    Modelled { name: "TRNG_BUSY", offset: TRNG_BUSY, reset: Some(0) },
    Modelled { name: "RST_BITS_COUNTER", offset: RST_BITS_COUNTER, reset: Some(0) },
];

pub(crate) struct Trng {
    noise: Noise,
    masks: u32,
    /// EHR_VALID of RNG_ISR. The other bits are of the checks.
    status: u32,
    config: u32,
    enabled: bool,
    period: u32,
    bypass: u32,
    /// The number, once it is there.
    number: Option<[u32; 6]>,
    /// How many samples of the next number there were at the cycle `since`. It
    /// has more since then if the source is enabled.
    samples: u64,
    since: u64,
}

/// What the samples follow from.
struct Noise {
    seed: u64,
    reference: String,
    /// How many times it was drawn from.
    count: u64,
}

impl Noise {
    fn number(&mut self) -> [u32; 6] {
        let mut words = [0; 6];
        for pair in words.as_chunks_mut::<2>().0 {
            let drawn = draw(self.seed, &self.reference, &format!("TRNG {}", self.count));
            *pair = [drawn as u32, (drawn >> 32) as u32];
            self.count += 1;
        }
        words
    }
}

impl Trng {
    /// The generator of the chip `reference` in a simulation with `seed`.
    pub(crate) fn new(seed: u64, reference: &str) -> Trng {
        Trng::after_reset(Noise { seed, reference: reference.into(), count: 0 })
    }

    fn after_reset(noise: Noise) -> Trng {
        Trng {
            noise,
            masks: MASKS,
            status: 0,
            config: 0,
            enabled: false,
            period: SAMPLE_CNT1_RESET,
            bypass: 0,
            number: None,
            samples: 0,
            since: 0,
        }
    }

    /// Take the samples up to `cycle`.
    fn settle(&mut self, cycle: u64) {
        if self.enabled && self.number.is_none() {
            let period = u64::from(self.period.max(1));
            let taken = (cycle - self.since) / period;
            self.samples += taken;
            self.since += taken * period;
            if self.samples >= BITS {
                self.number = Some(self.noise.number());
                self.status = EHR_VALID;
                self.samples = 0;
            }
        }
    }

    /// Start the next number at `cycle`, without the samples so far.
    fn restart(&mut self, cycle: u64) {
        (self.samples, self.since) = (0, cycle);
    }

    /// Whether what is set up has a model.
    fn check(&self) -> Result<(), Refused> {
        if self.enabled && self.bypass != BYPASS {
            return Err(Refused::Unmodelled("a random number with the entropy checks"));
        }
        Ok(())
    }
}

impl Block for Trng {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.settle(cx.cycle);
        Ok(match offset {
            RNG_IMR => self.masks,
            RNG_ISR => self.status,
            RNG_ICR | TRNG_SW_RESET | RST_BITS_COUNTER => 0,
            TRNG_CONFIG => self.config,
            TRNG_VALID => self.number.is_some().into(),
            EHR_DATA0..=EHR_DATA5 => {
                let word = self.number.map_or(0, |words| words[(offset - EHR_DATA0) as usize / 4]);
                // "read the last result register, EHR_DATA[5] to clear all of
                // the result registers" (section 12.12.3).
                if offset == EHR_DATA5 && self.number.take().is_some() {
                    self.restart(cx.cycle);
                }
                word
            }
            RND_SOURCE_ENABLE => self.enabled.into(),
            SAMPLE_CNT1 => self.period,
            TRNG_DEBUG_CONTROL => self.bypass,
            TRNG_BUSY => (self.enabled && self.number.is_none()).into(),
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.settle(cx.cycle);
        match offset {
            RNG_IMR if value & EHR_VALID == 0 => {
                return Err(Refused::Unmodelled("the interrupt of the TRNG"));
            }
            RNG_IMR => self.masks = value & MASKS,
            RNG_ICR => self.status &= !value,
            TRNG_CONFIG => self.config = value & 0b11,
            RND_SOURCE_ENABLE => {
                let enabled = value & 1 != 0;
                if enabled && !self.enabled {
                    self.since = cx.cycle;
                }
                self.enabled = enabled;
                return self.check();
            }
            SAMPLE_CNT1 => {
                self.period = value;
                self.restart(cx.cycle);
            }
            TRNG_DEBUG_CONTROL => {
                self.bypass = value & BYPASS;
                return self.check();
            }
            TRNG_SW_RESET if value & 1 != 0 => self.reset(),
            TRNG_SW_RESET => {}
            // "RND_SORCE_ENABLE register must be unset in order for the reset
            // to take place" (table 1386).
            RST_BITS_COUNTER if self.enabled => {}
            RST_BITS_COUNTER => {
                self.number = None;
                self.restart(cx.cycle);
            }
            RNG_ISR | TRNG_VALID | EHR_DATA0..=EHR_DATA5 | TRNG_BUSY => return Err(READ_ONLY),
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// The numbers go on: the oscillator has no reset.
    fn reset(&mut self) {
        let noise = Noise { reference: std::mem::take(&mut self.noise.reference), ..self.noise };
        *self = Trng::after_reset(noise);
    }
}
