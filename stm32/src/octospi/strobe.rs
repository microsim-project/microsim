//! The data of a read that the memory strobes with DQS.

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Change, Cursor, Level, NetId, Nets};

use super::BY;

/// What takes the bytes of a read on eight lines at double transfer rate, as
/// DQS strobes them: the first of each two as it rises, and the second as it
/// falls (RM0456 rev 7 figures 148 and 157).
#[derive(Debug)]
pub(super) struct Strobe {
    dqs: NetId,
    /// IO0 to IO7, or for the HSPI's DQS1 IO8 to IO15.
    lines: [NetId; 8],
    cursor: Cursor,
    /// DQS has risen, and the second byte of the two is to come.
    is_high: bool,
    /// From where and until where after an edge of DQS the data may not change.
    window: [Time; 2],
    /// The bytes, and what is wrong with each. That matters once the byte is
    /// taken: CLK runs on beyond the end of the command, where the memory may
    /// have anything.
    taken: VecDeque<(u8, Vec<Finding<()>>)>,
}

impl Strobe {
    /// Follow DQS from `time` on, which the delay block delays by `delay`. The
    /// data may not change in the `window` after its edges, in ps.
    ///
    /// The tables that have it, such as DS14216 rev 5 table 130, are for a
    /// delay block that is on, and do not say at which phase. The model takes
    /// phase 0.
    pub fn new(
        dqs: NetId,
        lines: [NetId; 8],
        window: [u64; 2],
        delay: Time,
        nets: &Nets,
        time: Time,
    ) -> Strobe {
        Strobe {
            dqs,
            lines,
            cursor: nets.cursor(dqs, time),
            is_high: false,
            window: window.map(|after| delay + Time::from_ps(after)),
            taken: VecDeque::new(),
        }
    }

    /// Whether the next two bytes are in.
    pub fn has_next(&self) -> bool {
        self.taken.len() >= 2
    }

    /// The next two bytes, in their order on the lines, with what is wrong with
    /// them.
    pub fn next(&mut self) -> [(u8, Vec<Finding<()>>); 2] {
        [(); 2].map(|()| self.taken.pop_front().expect("they are in"))
    }

    /// Take what came in up to `now`. Returns what is wrong with DQS.
    pub fn follow(&mut self, nets: &Nets, now: Time) -> Vec<Finding<()>> {
        let mut findings = Vec::new();
        let [_, hold] = self.window;
        if now <= self.cursor.time() + hold {
            return findings;
        }
        let until = now - hold;
        let mut cursor = self.cursor;
        for Change { time, to, .. } in nets.changes_since(self.dqs, &mut cursor, until) {
            match to {
                Level::High => self.is_high = true,
                Level::Low if self.is_high => self.is_high = false,
                // The memory begins to drive DQS, low.
                Level::Low | Level::Floating => {
                    self.is_high = false;
                    continue;
                }
                Level::Unknown | Level::Conflict => {
                    findings.extend(Finding::unclear_input(to, self.dqs, time, BY));
                    continue;
                }
            }
            let mut wrong = Vec::new();
            let byte = self.byte(nets, time, &mut wrong);
            self.taken.push_back((byte, wrong));
        }
        self.cursor = cursor;
        findings
    }

    /// The byte that the edge of DQS at `time` strobes.
    fn byte(&self, nets: &Nets, time: Time, findings: &mut Vec<Finding<()>>) -> u8 {
        let [setup, hold] = self.window.map(|after| time + after);
        (0..).zip(self.lines).fold(0, |byte, (bit, line)| {
            let level = nets.level_at(line, hold);
            findings.extend(Finding::unclear_input(level, line, hold, BY));
            if let Some(change) = nets.changes_in(line, ..=hold).next_back()
                && change.time > setup
            {
                let by = "the setup time of an OCTOSPI's or HSPI's data after DQS";
                findings.push(Finding::setup_time(line, change.time, by));
            }
            byte | u8::from(level == Level::High) << bit
        })
    }
}
