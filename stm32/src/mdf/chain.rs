//! The digital processing of a filter: RM0456 rev 7 sections 39.4.8 and
//! 40.4.7.
//!
//! The samples are whole numbers from the CIC filter to the saturation after
//! SCALE, as the manual has them. It gives the reshape filter and the
//! high-pass filter by their frequency responses alone, and these calculate
//! with fractions, so that a sample from them may differ from the chip's in its
//! last bits.
//!
//! The tables and figures cited are those of the ADF, which the MDF's chapter
//! repeats.

/// The largest sample of 24 bits.
pub const MAX: i32 = (1 << 23) - 1;
const MIN: i32 = -(1 << 23);

/// `value` in 24 bits, and whether it did not fit.
fn saturate(value: i64) -> (i32, bool) {
    let saturated = value.clamp(MIN.into(), MAX.into());
    (saturated as i32, saturated != value)
}

/// A cascaded-integrator-comb filter that gives one sample for each
/// `decimation` that it takes.
#[derive(Clone, Debug)]
pub struct Cic {
    order: usize,
    /// FastSinc: a Sinc2 whose samples each have the one before the last added.
    last: Option<[i64; 2]>,
    decimation: u32,
    /// The samples since the last that it gave, with the one of that.
    pub count: u32,
    integrators: [i64; 5],
    combs: [i64; 5],
}

impl Cic {
    /// A filter of `order`, or FastSinc for an order of 0.
    pub fn new(order: usize, decimation: u32) -> Cic {
        let (order, last) = if order == 0 { (2, Some([0; 2])) } else { (order, None) };
        Cic { order, last, decimation, count: 0, integrators: [0; 5], combs: [0; 5] }
    }

    /// Take a sample. What it gives wraps around at 26 bits, its "26-bit CIC
    /// capability".
    pub fn push(&mut self, sample: i32) -> Option<i32> {
        let mut value = i64::from(sample);
        for integrator in &mut self.integrators[..self.order] {
            *integrator = integrator.wrapping_add(value);
            value = *integrator;
        }
        if self.count == self.decimation {
            self.count = 0;
        }
        self.count += 1;
        if self.count < self.decimation {
            return None;
        }
        for comb in &mut self.combs[..self.order] {
            let before = std::mem::replace(comb, value);
            value = value.wrapping_sub(before);
        }
        if let Some([older, last]) = &mut self.last {
            let sum = value.wrapping_add(*older);
            (*older, *last) = (*last, value);
            value = sum;
        }
        Some(((value << 38) >> 38) as i32)
    }
}

/// The integrator, which gives the sum of some samples for them.
#[derive(Clone, Debug, Default)]
pub struct Integrator {
    sum: i64,
    /// The samples since the last sum, with those of that.
    pub count: u32,
}

/// The shifts of INTDIV: the sum is "divided by 128", 32, 4 or not.
const DIVISIONS: [u32; 4] = [7, 5, 2, 0];

impl Integrator {
    /// Take a sample, of `length` for a sum, and give the sum divided as
    /// `division` has it, rounded down, and whether 24 bits do not hold that.
    pub fn push(&mut self, sample: i32, length: u32, division: u32) -> Option<(i32, bool)> {
        if self.count == length {
            *self = Integrator::default();
        }
        self.sum += i64::from(sample);
        self.count += 1;
        (self.count == length).then(|| saturate(self.sum >> DIVISIONS[division as usize]))
    }
}

/// SCALE: `value` times the gain of `code`, and whether it saturates at 24
/// bits. Table 395 has steps of 3 dB, which are a factor of 2 in two: 1, 1.5,
/// 2, 3 and so on.
///
/// What a shift to the right loses is rounded down, which the manual does not
/// say.
// TODO: measure the rounding on hardware.
pub fn scale(value: i32, code: u32) -> (i32, bool) {
    // 0x20 to 0x2F are 16 to 1 steps below 0 dB.
    let steps = code as i32 - if code >= 0x20 { 0x30 } else { 0 };
    let (shift, factor) = (steps.div_euclid(2), if steps & 1 == 0 { 2 } else { 3 });
    let product = i64::from(value) * factor;
    saturate(if shift > 0 { product << (shift - 1) } else { product >> (1 - shift) })
}

/// Whether table 395 has a gain for `code`.
pub fn is_scale(code: u32) -> bool {
    matches!(code, 0..=0x18 | 0x20..=0x2F)
}

/// The zeros and the poles of the reshape filter, in sections of the second
/// order: what 1/z has as its factor above, and what 1/z and its square have
/// below.
///
/// The manual has no coefficients. These are fitted to the curves of figure
/// 370, which show a filter of the seventh order with its zeros on the unit
/// circle. The passband is within 0.02 dB of the figure's.
const SECTIONS: [(f64, [f64; 2]); 3] = [
    (-1.200_930_097_2, [-1.577_814_903_8, 0.718_553_120_5]),
    (-0.982_876_563_9, [-1.515_124_068_8, 0.843_566_790_0]),
    (-0.047_145_237_2, [-1.515_066_462_6, 0.953_028_132_9]),
];
/// Its real pole, whose zero is at half of the sample rate.
const POLE: f64 = 0.796_750_627_7;
const GAIN: f64 = 0.003_810_002_314_1;

/// The reshape filter.
#[derive(Clone, Debug, Default)]
pub struct Reshape {
    first: f64,
    sections: [[f64; 2]; 3],
}

impl Reshape {
    /// Take a sample and give one, and whether that saturates.
    pub fn push(&mut self, sample: i32) -> (i32, bool) {
        let state = f64::from(sample) * GAIN + POLE * self.first;
        let mut value = state + self.first;
        self.first = state;
        for (held, (zero, poles)) in self.sections.iter_mut().zip(SECTIONS) {
            // The transposed direct form II.
            let output = value + held[0];
            held[0] = zero * value - poles[0] * output + held[1];
            held[1] = value - poles[1] * output;
            value = output;
        }
        saturate(value.round() as i64)
    }
}

/// The pole of the high-pass filter for each value of HPFC, which puts its
/// cut-off frequency at 0.000625, 0.00125, 0.0025 and 0.0095 of the sample
/// rate: (1 - t) / (1 + t), with t the tangent of pi times that.
const HIGH_PASS: [f64; 4] = [0.996_080_699_7, 0.992_176_700_2, 0.984_414_127_4, 0.942_022_859_8];

/// The high-pass filter, of the first order and with a gain of 0 dB.
#[derive(Clone, Debug, Default)]
pub struct HighPass {
    input: f64,
    output: f64,
}

impl HighPass {
    /// Take a sample and give one, and whether that saturates.
    pub fn push(&mut self, sample: i32, cut_off: u32) -> (i32, bool) {
        let (pole, input) = (HIGH_PASS[cut_off as usize], f64::from(sample));
        self.output = pole * self.output + (1.0 + pole) / 2.0 * (input - self.input);
        self.input = input;
        saturate(self.output.round() as i64)
    }
}

#[cfg(test)]
mod tests;
