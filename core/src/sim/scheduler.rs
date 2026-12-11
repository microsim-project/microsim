use std::cmp::Ordering;
use std::collections::{BTreeSet, BinaryHeap};

use super::Time;

/// Handle to a scheduled event, for cancelling it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct EventId(u64);

struct Entry<E> {
    time: Time,
    id: u64,
    event: E,
}

// Ordered so that the earliest time is the heap maximum, and events at the
// same time come out in the order they were scheduled.
impl<E> Ord for Entry<E> {
    fn cmp(&self, other: &Self) -> Ordering {
        (other.time, other.id).cmp(&(self.time, self.id))
    }
}
impl<E> PartialOrd for Entry<E> {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl<E> PartialEq for Entry<E> {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}
impl<E> Eq for Entry<E> {}

/// The event queue of one simulation.
///
/// Events come out in time order. Events at the same time come out in the
/// order they were scheduled, so a run is deterministic.
pub struct Scheduler<E> {
    queue: BinaryHeap<Entry<E>>,
    cancelled: BTreeSet<u64>,
    next_id: u64,
}

impl<E> Default for Scheduler<E> {
    fn default() -> Self {
        Scheduler { queue: BinaryHeap::new(), cancelled: BTreeSet::new(), next_id: 0 }
    }
}

impl<E> Scheduler<E> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn schedule(&mut self, time: Time, event: E) -> EventId {
        let id = self.next_id;
        self.next_id += 1;
        self.queue.push(Entry { time, id, event });
        EventId(id)
    }

    /// Cancel an event. Cancelling one that has already fired does nothing.
    pub fn cancel(&mut self, id: EventId) {
        if self.queue.iter().any(|entry| entry.id == id.0) {
            self.cancelled.insert(id.0);
        }
    }

    fn drop_cancelled(&mut self) {
        while let Some(entry) = self.queue.peek() {
            if !self.cancelled.remove(&entry.id) {
                break;
            }
            self.queue.pop();
        }
    }

    /// Time of the earliest pending event.
    pub fn next_time(&mut self) -> Option<Time> {
        self.drop_cancelled();
        self.queue.peek().map(|entry| entry.time)
    }

    /// Remove and return the earliest event if it is due at `now`.
    pub fn pop_due(&mut self, now: Time) -> Option<(Time, E)> {
        if self.next_time()? > now {
            return None;
        }
        self.queue.pop().map(|entry| (entry.time, entry.event))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn events_come_out_in_time_order_then_scheduling_order() {
        let mut scheduler = Scheduler::new();
        scheduler.schedule(Time::from_ns(20), "c");
        scheduler.schedule(Time::from_ns(10), "a");
        scheduler.schedule(Time::from_ns(20), "d");
        scheduler.schedule(Time::from_ns(10), "b");
        assert_eq!(scheduler.next_time(), Some(Time::from_ns(10)));
        assert_eq!(scheduler.pop_due(Time::from_ns(9)), None);
        let mut order = Vec::new();
        while let Some((_, event)) = scheduler.pop_due(Time::from_ns(20)) {
            order.push(event);
        }
        assert_eq!(order, ["a", "b", "c", "d"]);
        assert_eq!(scheduler.next_time(), None);
    }

    #[test]
    fn cancelled_events_never_fire() {
        let mut scheduler = Scheduler::new();
        let first = scheduler.schedule(Time::from_ns(1), 1);
        scheduler.schedule(Time::from_ns(2), 2);
        scheduler.cancel(first);
        assert_eq!(scheduler.next_time(), Some(Time::from_ns(2)));
        assert_eq!(scheduler.pop_due(Time::MAX), Some((Time::from_ns(2), 2)));
        // Cancelling an event that already fired is harmless.
        scheduler.cancel(first);
        let third = scheduler.schedule(Time::from_ns(3), 3);
        assert_eq!(scheduler.pop_due(Time::MAX), Some((Time::from_ns(3), 3)));
        scheduler.cancel(third);
        assert_eq!(scheduler.pop_due(Time::MAX), None);
    }
}
