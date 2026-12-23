//! The event queue: events in time order, ties in the order they were
//! scheduled.

use std::collections::BTreeMap;

use super::Time;

/// Handle to a scheduled event, for cancelling it: where it is in the
/// queue.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct EventId(Key);

/// Events come out in time order, and at one time in the order they were
/// scheduled.
type Key = (Time, u64);

/// The event queue of one simulation.
///
/// Events come out in time order. Events at the same time come out in the
/// order they were scheduled, so a run is deterministic.
pub(crate) struct Scheduler<E> {
    queue: BTreeMap<Key, E>,
    next_id: u64,
}

impl<E> Default for Scheduler<E> {
    fn default() -> Self {
        Scheduler { queue: BTreeMap::new(), next_id: 0 }
    }
}

impl<E> Scheduler<E> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn schedule(&mut self, time: Time, event: E) -> EventId {
        let key = (time, self.next_id);
        self.next_id += 1;
        self.queue.insert(key, event);
        EventId(key)
    }

    /// Cancel an event. Cancelling one that has already fired does nothing.
    pub fn cancel(&mut self, id: EventId) {
        self.queue.remove(&id.0);
    }

    /// Cancel the event at `time` that `is_it` picks, for whoever kept no
    /// [`EventId`]. Looks through the events at that time only.
    pub fn cancel_at(&mut self, time: Time, is_it: impl Fn(&E) -> bool) {
        let mut at = self.queue.range((time, 0)..=(time, u64::MAX));
        if let Some(&key) = at.find(|&(_, event)| is_it(event)).map(|(key, _)| key) {
            self.queue.remove(&key);
        }
    }

    /// Time of the earliest pending event.
    pub fn next_time(&self) -> Option<Time> {
        self.queue.first_key_value().map(|(&(time, _), _)| time)
    }

    /// Remove and return the earliest event if it is due at `now`.
    pub fn pop_due(&mut self, now: Time) -> Option<(Time, E)> {
        let entry = self.queue.first_entry()?;
        if entry.key().0 > now {
            return None;
        }
        let ((time, _), event) = entry.remove_entry();
        Some((time, event))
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
    fn an_event_can_be_cancelled_by_its_time_and_what_it_is() {
        let mut scheduler = Scheduler::new();
        for (ns, event) in [(1, "a"), (2, "b"), (2, "c"), (3, "c")] {
            scheduler.schedule(Time::from_ns(ns), event);
        }
        scheduler.cancel_at(Time::from_ns(2), |&event| event == "c");
        scheduler.cancel_at(Time::from_ns(2), |&event| event == "x");
        scheduler.cancel_at(Time::from_ns(1), |&event| event == "b");
        let mut left = Vec::new();
        while let Some(event) = scheduler.pop_due(Time::MAX) {
            left.push(event);
        }
        assert_eq!(
            left,
            [(Time::from_ns(1), "a"), (Time::from_ns(2), "b"), (Time::from_ns(3), "c")]
        );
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
