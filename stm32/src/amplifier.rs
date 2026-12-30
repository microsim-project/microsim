//! What the operational amplifiers of several families have in common.

/// The first step of an output, in microvolts, and the least that tells what a
/// step does to the inputs.
const PROBE: i64 = 10_000;
const LEAST_STEP: i64 = 1_000;

/// What a circuit does to the inputs of an amplifier as its output moves,
/// learned from what the last step of the output did.
///
/// An amplifier moves its output until its inputs are at the same voltage.
/// Where the output cannot do that, or does the opposite, it ends at the end of
/// its range that the inputs ask for. To find the way it takes a first step of
/// 10 mV, so an output on a circuit that it does not know yet goes there in two
/// or three moves. Voltages of the output are in microvolts.
#[derive(Clone, Copy, Debug, Default)]
pub struct Feedback {
    /// The output when last looked at, and the voltage of the positive input
    /// above the negative one with that, in volts.
    seen: Option<(i64, f64)>,
    /// How much that voltage moves with the output.
    gain: Option<f64>,
}

impl Feedback {
    /// How much the voltage of the positive input above the negative one moves
    /// with the output, once that is known. Negative feedback is below 0.
    pub fn gain(&self) -> Option<f64> {
        self.gain
    }

    /// Where the output goes from `volts`, with the positive input `above` the
    /// negative one, within `lowest` and `highest`.
    pub fn target(&mut self, volts: i64, above: f64, [lowest, highest]: [i64; 2]) -> i64 {
        if let Some((before, was_above)) = self.seen
            && (volts - before).abs() >= LEAST_STEP
        {
            self.gain = Some((above - was_above) / ((volts - before) as f64 * 1e-6));
        }
        self.seen = Some((volts, above));
        let target = match self.gain {
            Some(gain) if gain < -1e-6 => volts - (above / gain * 1e6).round() as i64,
            _ if above.abs() < 1e-9 => volts,
            Some(_) => {
                if above > 0.0 {
                    highest
                } else {
                    lowest
                }
            }
            None => volts + if above > 0.0 { PROBE } else { -PROBE },
        };
        target.clamp(lowest, highest)
    }
}
