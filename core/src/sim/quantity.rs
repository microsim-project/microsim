//! Physical quantities that parts measure, as a test sets them.

use super::Sim;
use super::Time;
use super::task::State;

/// A physical quantity that a part measures, such as a temperature.
///
/// A test sets it: a value from the start of the run, and the values it steps
/// to at later times. One that nobody has set yet has no value.
///
/// The value is what the part measures, its errors included: a sensor
/// reads it as it is, to its resolution. A part reads it as of the time it
/// measures, with [`Quantity::at`], or over the time a measurement could
/// have been made, with [`Quantity::during`].
///
/// The past is fixed, so that a run stays deterministic: a test sets
/// values only for times still to come. A quantity that is
/// [unset](Quantity::unset) has no past yet.
///
/// ```
/// # use microsim_core::sim::{Quantity, Sim, Time};
/// let mut sim = Sim::new();
/// let temperature = Quantity::new(&sim, 21.5);
/// temperature.set(&mut sim, Time::from_secs(10), 30.0);
/// ```
#[derive(Debug)]
pub struct Quantity<T> {
    /// When each value began, in order. The first holds before its time too.
    steps: State<Vec<(Time, T)>>,
}

impl<T> Clone for Quantity<T> {
    fn clone(&self) -> Self {
        Quantity { steps: self.steps.clone() }
    }
}

impl<T: Clone + Send + 'static> Quantity<T> {
    /// A quantity that is `value` from the start of the run, and before
    /// it.
    pub fn new(sim: &Sim, value: T) -> Quantity<T> {
        Quantity { steps: sim.state(vec![(Time::ZERO, value)]) }
    }

    /// A quantity that nobody has set. The first value it is set to holds
    /// before its time too.
    ///
    /// A part that reads one has no value to go by, and should stop the run.
    pub fn unset(sim: &Sim) -> Quantity<T> {
        Quantity { steps: sim.state(Vec::new()) }
    }

    /// Step to `value` now, until the next step.
    ///
    /// The simulation's present is fixed, so the step is a picosecond after it.
    pub fn set_now(&self, sim: &mut Sim, value: T) {
        self.set(sim, sim.now() + Time::from_ps(1), value);
    }

    /// Step to `value` at `at`, until the next step. A step already set
    /// for `at` is replaced.
    ///
    /// # Panics
    ///
    /// If `at` is not after the simulation's present, which is fixed.
    pub fn set(&self, sim: &mut Sim, at: Time, value: T) {
        assert!(at > sim.now(), "a quantity is set only for times after {}", sim.now());
        sim.with_state(&self.steps, |steps| {
            match steps.binary_search_by_key(&at, |&(time, _)| time) {
                Ok(index) => steps[index].1 = value,
                Err(index) => steps.insert(index, (at, value)),
            }
        });
    }

    /// The value at `time`, or `None` if nobody has set any. Only inside a
    /// running task.
    pub fn at(&self, time: Time) -> Option<T> {
        self.steps.get(|steps| value_at(steps, time).cloned())
    }

    /// The values from `from` to `to`, both included, in order. There is at
    /// least one, unless nobody has set any. Only inside a running task.
    pub fn during(&self, from: Time, to: Time) -> Vec<T> {
        self.steps.get(|steps| {
            let later = steps.iter().skip(1).filter(|&&(time, _)| from < time && time <= to);
            let mut values: Vec<T> = value_at(steps, from).cloned().into_iter().collect();
            values.extend(later.map(|(_, value)| value.clone()));
            values
        })
    }
}

/// The value of the step that `time` falls in, which is the first for a time
/// before it.
fn value_at<T>(steps: &[(Time, T)], time: Time) -> Option<&T> {
    let index = steps.partition_point(|&(began, _)| began <= time);
    steps.get(index.saturating_sub(1)).map(|(_, value)| value)
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn ms(ms: u64) -> Time {
        Time::from_ms(ms)
    }

    /// Reads the quantity from a task at `at`, and returns what `read`
    /// gives.
    fn read<R: Send + 'static>(
        sim: &mut Sim,
        at: Time,
        read: impl FnOnce() -> R + Send + 'static,
    ) -> R {
        let task = sim.build_component("bench", None).spawn(move |cx| async move {
            cx.until(at).await;
            read()
        });
        sim.run_until(at).expect("no fault");
        sim.take_result(&task).expect("the task is done")
    }

    #[test]
    fn a_quantity_holds_its_value_until_a_step() {
        let mut sim = Sim::new();
        let quantity = Quantity::new(&sim, 1);
        quantity.set(&mut sim, ms(20), 3);
        quantity.set(&mut sim, ms(10), 2);
        let q = quantity.clone();
        let values = read(&mut sim, ms(30), move || {
            [ms(0), ms(9), ms(10), ms(19), ms(20), ms(100)].map(|time| q.at(time))
        });
        assert_eq!(values, [1, 1, 2, 2, 3, 3].map(Some));
    }

    #[test]
    fn an_unset_quantity_has_no_value_until_it_is_set_and_then_has_a_past_too() {
        let mut sim = Sim::new();
        let quantity = Quantity::unset(&sim);
        let q = quantity.clone();
        let values = read(&mut sim, ms(10), move || (q.at(ms(5)), q.during(ms(0), ms(10))));
        assert_eq!(values, (None, vec![]));
        quantity.set_now(&mut sim, 7);
        quantity.set(&mut sim, ms(20), 8);
        let q = quantity.clone();
        let values = read(&mut sim, ms(30), move || (q.at(ms(5)), q.during(ms(0), ms(30))));
        assert_eq!(values, (Some(7), vec![7, 8]));
    }

    #[test]
    fn a_quantity_set_now_keeps_what_it_was() {
        let mut sim = Sim::new();
        let quantity = Quantity::new(&sim, 1);
        sim.run_until(ms(10)).unwrap();
        quantity.set_now(&mut sim, 2);
        let values = read(&mut sim, ms(11), move || quantity.during(ms(10), ms(11)));
        assert_eq!(values, [1, 2]);
    }

    #[test]
    fn a_step_at_the_same_time_replaces_the_one_set_before() {
        let mut sim = Sim::new();
        let quantity = Quantity::new(&sim, 1);
        quantity.set(&mut sim, ms(10), 2);
        quantity.set(&mut sim, ms(10), 5);
        let q = quantity.clone();
        assert_eq!(read(&mut sim, ms(20), move || q.at(ms(10))), Some(5));
    }

    #[test]
    fn during_gives_every_value_in_a_span_in_order() {
        let mut sim = Sim::new();
        let quantity = Quantity::new(&sim, 1);
        for (at, value) in [(10, 2), (20, 3), (30, 4)] {
            quantity.set(&mut sim, ms(at), value);
        }
        let q = quantity.clone();
        let spans = read(&mut sim, ms(40), move || {
            [q.during(ms(5), ms(20)), q.during(ms(10), ms(15)), q.during(ms(31), ms(90))]
        });
        assert_eq!(spans, [vec![1, 2, 3], vec![2], vec![4]]);
    }

    #[test]
    fn a_test_sets_a_quantity_between_runs() {
        let mut sim = Sim::new();
        let quantity = Quantity::new(&sim, 1);
        sim.run_until(ms(10)).expect("no fault");
        quantity.set(&mut sim, ms(15), 2);
        let q = quantity.clone();
        assert_eq!(read(&mut sim, ms(20), move || q.at(ms(16))), Some(2));
    }

    #[test]
    #[should_panic(expected = "a quantity is set only for times after")]
    fn the_past_of_a_quantity_cannot_be_set() {
        let mut sim = Sim::new();
        let quantity = Quantity::new(&sim, 1);
        sim.run_until(ms(10)).expect("no fault");
        quantity.set(&mut sim, ms(10), 2);
    }
}
