//! The arbiter of a master port: RM0456 rev 7 section 17.4.11, figure 68.
//!
//! Priority 3 goes before the others. Priorities 0 to 2 share what it leaves:
//! priority p requests in queues 0 to p, each queue is a round robin, and a
//! further round robin goes over the queues with a request.
//!
//! Reads and writes have such an arbiter each, "A final round-robin arbitration
//! stage between read and write" is after them (AN5593 rev 9 section 2.4).
// TODO: measure on hardware: whether that last stage alternates between a read
// of priority 3 and a write of a lower one (the model: no, as RM0456 has
// priority 3 granted "against any other low-priority traffic class").

/// The queue of priority 3.
const HIGH: usize = 3;

/// What wants the port: a channel, and its priority.
pub type Want = (usize, u32);

/// A channel that an arbiter picked, and the queue it was picked from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Picked {
    channel: usize,
    queue: usize,
}

/// The arbiter of the reads or of the writes.
#[derive(Clone, Debug, Default)]
struct Queues {
    /// The channel that each queue granted last.
    last: [Option<usize>; 4],
    /// The queue of priorities 0 to 2 that was granted last.
    queue: Option<usize>,
}

impl Queues {
    fn pick(&self, wants: &[Want]) -> Option<Picked> {
        let of_queue = |queue: usize| {
            let first = self.last[queue].map_or(0, |last| last + 1);
            let member = |&&(_, priority): &&Want| match priority as usize {
                HIGH => queue == HIGH,
                priority => queue <= priority,
            };
            // The next channel from `first` on, or else the first of all.
            let members = wants.iter().filter(member).map(|&(channel, _)| channel);
            let channel = members.min_by_key(|&channel| (channel < first, channel))?;
            Some(Picked { channel, queue })
        };
        let first = self.queue.map_or(0, |last| last + 1);
        of_queue(HIGH).or_else(|| (0..HIGH).find_map(|n| of_queue((first + n) % HIGH)))
    }

    fn grant(&mut self, picked: Picked) {
        self.last[picked.queue] = Some(picked.channel);
        if picked.queue != HIGH {
            self.queue = Some(picked.queue);
        }
    }
}

/// The arbiter of a port.
#[derive(Clone, Debug, Default)]
pub struct Arbiter {
    reads: Queues,
    writes: Queues,
    /// Whether the last grant was a write.
    wrote: bool,
}

impl Arbiter {
    /// Grant the port to one of the channels that want to read or to write,
    /// and say which and whether it writes.
    pub fn grant(&mut self, reads: &[Want], writes: &[Want]) -> Option<(usize, bool)> {
        let (read, write) = (self.reads.pick(reads), self.writes.pick(writes));
        let writes = match (read, write) {
            (None, None) => return None,
            (Some(read), Some(write)) if (read.queue == HIGH) != (write.queue == HIGH) => {
                write.queue == HIGH
            }
            (Some(_), Some(_)) => !self.wrote,
            (_, write) => write.is_some(),
        };
        let (queues, picked) =
            if writes { (&mut self.writes, write?) } else { (&mut self.reads, read?) };
        queues.grant(picked);
        self.wrote = writes;
        Some((picked.channel, writes))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How often each of `wants` is granted in `count` grants, all of them
    /// always wanting to read.
    fn shares(wants: &[Want], count: usize) -> Vec<usize> {
        let mut arbiter = Arbiter::default();
        let mut shares = vec![0; wants.len()];
        for _ in 0..count {
            let (channel, _) = arbiter.grant(wants, &[]).unwrap();
            shares[wants.iter().position(|&(x, _)| x == channel).unwrap()] += 1;
        }
        shares
    }

    /// RM0456 rev 7 section 17.4.11, example 1: requests of the same priority
    /// get as much each.
    #[test]
    fn requests_of_one_priority_share_the_port_equally() {
        for priority in 0..4 {
            assert_eq!(shares(&[(2, priority), (5, priority), (7, priority)], 36), [12, 12, 12]);
        }
    }

    /// Example 1: "If req0 is assigned to priority 0 and req1 to priority 1,
    /// the allocated bandwidth to req0 (BP0) is 3 times less than the allocated
    /// bandwidth to req1 (BP1)", and "5 times less" for priority 2.
    ///
    /// The manual divides the port among the queues that have requests: two of
    /// them in the first case, three in the second.
    #[test]
    fn a_lower_priority_gets_a_smaller_share() {
        assert_eq!(shares(&[(0, 1), (1, 1)], 40), [20, 20]);
        assert_eq!(shares(&[(0, 0), (1, 1)], 40), [10, 30]);
        assert_eq!(shares(&[(0, 0), (1, 2)], 60), [10, 50]);
    }

    /// Example 2: with a request of each priority 0 to 2, the shares are 1/9,
    /// 5/18 and 11/18.
    #[test]
    fn three_priorities_share_as_the_manual_works_out() {
        assert_eq!(shares(&[(0, 0), (1, 1), (2, 2)], 180), [20, 50, 110]);
    }

    /// Section 17.4.11: priority 3 "is granted via a fixed-priority arbitration
    /// against any other low-priority traffic class".
    #[test]
    fn priority_3_goes_before_the_others() {
        assert_eq!(shares(&[(0, 2), (9, 3)], 10), [0, 10]);
        let mut arbiter = Arbiter::default();
        for _ in 0..3 {
            assert_eq!(arbiter.grant(&[(0, 2)], &[(9, 3)]), Some((9, true)));
            assert_eq!(arbiter.grant(&[(9, 3)], &[(0, 2)]), Some((9, false)));
        }
    }

    /// AN5593 rev 9 section 2.4: "A final round-robin arbitration stage between
    /// read and write".
    #[test]
    fn reads_and_writes_take_turns() {
        let mut arbiter = Arbiter::default();
        let grants: Vec<_> = (0..4).map(|_| arbiter.grant(&[(0, 2)], &[(1, 0)]).unwrap()).collect();
        assert_eq!(grants, [(1, true), (0, false), (1, true), (0, false)]);
        assert_eq!(arbiter.grant(&[], &[]), None);
    }
}
