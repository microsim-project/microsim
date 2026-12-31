//! The inputs that a timer samples, as it sees their pins.

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, WaitFor};
use microsim_core::sim::net::Level;

use crate::Shared;
use crate::pads::{LineId, line_doubt};

/// The most inputs that a timer has.
pub(crate) const INPUTS: usize = 4;

/// The levels of a timer's inputs. One that is used and whose level is not
/// clear, or that has no pin, is a finding.
#[derive(Clone, Copy, Default)]
pub(crate) struct Inputs {
    /// Those that are high, one bit each. One without a clear level stays as it
    /// was.
    pub high: u32,
    /// Those that are used.
    used: u32,
    /// Those of them whose level is not clear.
    doubtful: u32,
}

impl Inputs {
    /// Take in the levels of the inputs `used`, which are on `lines`, for the
    /// timer `by`. One without a line is low. Returns those that were not used
    /// before, which have no edge.
    pub fn take(
        &mut self,
        used: u32,
        lines: [Option<LineId>; INPUTS],
        by: &'static str,
        cx: &mut BusCx,
    ) -> u32 {
        let mut doubtful = 0;
        for (input, id) in lines.into_iter().enumerate() {
            let bit = 1 << input;
            if used & bit == 0 {
                continue;
            }
            let net = id.map(|id| cx.shared::<Shared>().pads.line(id).source(id));
            let level = net.map_or(Level::Low, |net| cx.nets.level(net));
            match level {
                Level::High => self.high |= bit,
                Level::Low => self.high &= !bit,
                _ => doubtful |= bit,
            }
            if let (Some(id), Some(net)) = (id, net)
                && doubtful & !self.doubtful & bit != 0
            {
                match level {
                    // Without a pin.
                    Level::Floating => cx.report(Finding::floating_input(net, cx.moment(), by)),
                    _ => line_doubt(cx, id, by),
                }
            }
        }
        let new = used & !self.used;
        (self.used, self.doubtful) = (used, doubtful);
        new
    }

    /// The changes of those that are used.
    pub fn waits(&self, lines: [Option<LineId>; INPUTS], cx: &BusCx) -> Vec<WaitFor> {
        let used = lines.into_iter().enumerate().filter(|(input, _)| self.used >> input & 1 != 0);
        let pads = &cx.shared::<Shared>().pads;
        used.filter_map(|(_, id)| Some(WaitFor::Net(pads.line(id?).source(id?)))).collect()
    }
}
