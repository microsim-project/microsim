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
    /// IO0 to IO7.
    lines: [NetId; 8],
    cursor: Cursor,
    /// DQS has risen, and the second byte of the two is to come.
    is_high: bool,
    /// From where and until where after an edge of DQS the data may not change.
    window: [Time; 2],
    taken: VecDeque<u8>,
}

impl Strobe {
    /// Follow DQS from `time` on, which the delay block delays by `delay`, in
    /// the voltage range `range`.
    ///
    /// DS14216 rev 5 table 130: tsr(DQ) is -0.25 ns in range 1 and 0 in range
    /// 4, and thr(DQ) 1.25 ns and 1.75 ns. The table is for a delay block that
    /// is on, and does not say at which phase. The model takes phase 0.
    pub fn new(
        dqs: NetId,
        lines: [NetId; 8],
        range: usize,
        delay: Time,
        nets: &Nets,
        time: Time,
    ) -> Strobe {
        let window = if range == 4 { [0, 1_750] } else { [250, 1_250] };
        Strobe {
            dqs,
            lines,
            cursor: nets.cursor(dqs, time),
            is_high: false,
            window: window.map(|after| delay + Time::from_ps(after)),
            taken: VecDeque::new(),
        }
    }

    /// The next two bytes that came in, in their order on the lines.
    pub fn next(&mut self) -> Option<[u8; 2]> {
        if self.taken.len() < 2 {
            return None;
        }
        self.taken.pop_front().zip(self.taken.pop_front()).map(|(first, second)| [first, second])
    }

    /// Take what came in up to `now`. Returns what is wrong with it.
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
            let byte = self.byte(nets, time, &mut findings);
            self.taken.push_back(byte);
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
                let by = "the setup time of an OCTOSPI's data after DQS";
                findings.push(Finding::setup_time(line, change.time, by));
            }
            byte | u8::from(level == Level::High) << bit
        })
    }
}
