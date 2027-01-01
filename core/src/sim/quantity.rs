//! Physical quantities that parts measure, as a test sets them.

use super::task::{State, States};
use super::{Signal, Sim, TaskCx, Time, first};

/// A physical quantity that a part measures, such as a temperature.
///
/// A test sets it: a value from the start of the run, and the values it steps
/// to at later times. One that nobody has set yet has no value.
///
/// The value is what the part measures, its errors included: a sensor
/// reads it as it is, to its resolution. A part reads it as of the time it
/// measures, with [`Quantity::at`], or over the time a measurement could
/// have been made, with [`Quantity::during`], and waits for the next with
/// [`Quantity::changed`]. A chip's peripheral reads it with
/// [`BusCx::measure`](crate::peripheral::BusCx::measure).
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
    /// Raised as a test sets a step.
    set: Signal,
}

impl<T> Clone for Quantity<T> {
    fn clone(&self) -> Self {
        Quantity { steps: self.steps.clone(), set: self.set }
    }
}

impl<T: Clone + Send + 'static> Quantity<T> {
    /// A quantity that is `value` from the start of the run, and before
    /// it.
    pub fn new(sim: &Sim, value: T) -> Quantity<T> {
        Quantity { steps: sim.state(vec![(Time::ZERO, value)]), set: sim.signal() }
    }

    /// A quantity that nobody has set. The first value it is set to holds
    /// before its time too.
    ///
    /// A part that reads one has no value to go by, and should stop the run.
    pub fn unset(sim: &Sim) -> Quantity<T> {
        Quantity { steps: sim.state(Vec::new()), set: sim.signal() }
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
        sim.raise(self.set);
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

    /// Wait for the next step after this call, or, if nobody has set any, for
    /// the first to be set.
    pub async fn changed(&self, cx: &TaskCx) {
        let now = cx.now();
        let was_unset = self.steps.get(Vec::is_empty);
        loop {
            // A test may still set an earlier step than the next.
            let set = self.set.wait();
            let next = self.steps.get(|steps| steps.iter().map(|&(at, _)| at).find(|&at| at > now));
            match next {
                Some(_) if was_unset => return,
                Some(at) if at <= cx.now() => return,
                Some(at) => _ = first([cx.until(at), set]).await,
                None => set.await,
            }
        }
    }
}

/// What a chip is given to measure, such as the temperature of its die: one
/// value for the whole run, or a [`Quantity`] that a test changes.
///
/// A chip's peripheral reads it with
/// [`BusCx::measure`](crate::peripheral::BusCx::measure).
#[derive(Clone, Debug)]
pub enum Measured<T> {
    Constant(T),
    Quantity(Quantity<T>),
}

impl<T: Clone + Send + 'static> Measured<T> {
    /// Wait until it may have changed: see [`Quantity::changed`]. A constant
    /// never does. With [`Measured::now`], for a task of the chip that has the
    /// value act on a net.
    pub async fn changed(&self, cx: &TaskCx) {
        match self {
            Measured::Constant(_) => std::future::pending().await,
            Measured::Quantity(quantity) => quantity.changed(cx).await,
        }
    }

    /// The value now, or `None` if nobody has set any.
    pub fn now(&self, cx: &TaskCx) -> Option<T> {
        match self {
            Measured::Constant(value) => Some(value.clone()),
            Measured::Quantity(quantity) => quantity.at(cx.now()),
        }
    }

    /// The value at `time`, or `None` if nobody has set any. `states` are those
    /// of the simulation, which only a quantity needs.
    pub(crate) fn at(&self, time: Time, states: Option<States>) -> Option<T> {
        match self {
            Measured::Constant(value) => Some(value.clone()),
            Measured::Quantity(quantity) => {
                let states = states.expect("a quantity is only read in a chip in a simulation");
                states.get(&quantity.steps, |steps| value_at(steps, time).cloned())
            }
        }
    }
}

impl From<f64> for Measured<f64> {
    fn from(value: f64) -> Self {
        Measured::Constant(value)
    }
}

impl<T> From<Quantity<T>> for Measured<T> {
    fn from(quantity: Quantity<T>) -> Self {
        Measured::Quantity(quantity)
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
    use crate::peripheral::BusCx;
    use crate::sim::Clock;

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
        let task = sim.component_build("bench", None).spawn(move |cx| async move {
            cx.until(at).await;
            read()
        });
        sim.run_until(at).expect("no fault");
        sim.result_take(&task).expect("the task is done")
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

    /// The times at which a task sees `quantity` change, with its value then.
    fn follow(sim: &mut Sim, quantity: &Quantity<i32>) -> State<Vec<(Time, Option<i32>)>> {
        let seen = sim.state(Vec::new());
        let (measured, mut log) = (Measured::from(quantity.clone()), seen.clone());
        sim.component_build("bench", None).spawn(move |cx| async move {
            loop {
                measured.changed(&cx).await;
                log.with(|log| log.push((cx.now(), measured.now(&cx))));
            }
        });
        seen
    }

    #[test]
    fn a_task_waits_for_each_step_set_before_or_between_runs() {
        let mut sim = Sim::new();
        let quantity = Quantity::new(&sim, 1);
        quantity.set(&mut sim, ms(10), 2);
        quantity.set(&mut sim, ms(40), 5);
        let seen = follow(&mut sim, &quantity);
        sim.run_until(ms(15)).unwrap();
        quantity.set(&mut sim, ms(30), 4);
        quantity.set(&mut sim, ms(20), 3);
        sim.run_until(ms(50)).unwrap();
        quantity.set_now(&mut sim, 6);
        sim.run_until(ms(60)).unwrap();
        let expected = [
            (ms(10), Some(2)),
            (ms(20), Some(3)),
            (ms(30), Some(4)),
            (ms(40), Some(5)),
            (ms(50) + Time::from_ps(1), Some(6)),
        ];
        assert_eq!(sim.with_state(&seen, |seen| seen.clone()), expected);
    }

    #[test]
    fn a_task_waits_for_an_unset_quantity_to_be_set() {
        let mut sim = Sim::new();
        let quantity = Quantity::unset(&sim);
        let seen = follow(&mut sim, &quantity);
        sim.run_until(ms(10)).unwrap();
        quantity.set(&mut sim, ms(20), 7);
        sim.run_until(ms(30)).unwrap();
        // The first value holds before its time too.
        let expected = [(ms(10), Some(7)), (ms(20), Some(7))];
        assert_eq!(sim.with_state(&seen, |seen| seen.clone()), expected);
    }

    /// What a chip's peripheral measures of `measured` at each of `times`.
    fn measure(sim: &Sim, measured: &Measured<f64>, times: [Time; 3]) -> [Option<f64>; 3] {
        let (clock, mut effects) = (Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, sim.nets(), &clock, &mut effects);
        cx.states_set(States(&sim.scope), crate::ComponentId(0));
        times.map(|time| cx.measure(measured, time))
    }

    #[test]
    fn a_peripheral_measures_a_quantity_as_of_a_time() {
        let mut sim = Sim::new();
        let quantity = Quantity::new(&sim, 25.0);
        quantity.set(&mut sim, ms(10), 85.0);
        let values = measure(&sim, &quantity.into(), [ms(0), ms(9), ms(10)]);
        assert_eq!(values, [25.0, 25.0, 85.0].map(Some));
    }

    #[test]
    fn a_peripheral_measures_a_constant_at_any_time() {
        let values = measure(&Sim::new(), &25.0.into(), [ms(0), ms(9), ms(10)]);
        assert_eq!(values, [Some(25.0); 3]);
    }

    #[test]
    fn a_peripheral_measures_nothing_of_a_quantity_that_nobody_has_set() {
        let sim = Sim::new();
        let quantity = Quantity::unset(&sim);
        assert_eq!(measure(&sim, &quantity.into(), [ms(0), ms(9), ms(10)]), [None; 3]);
    }

    #[test]
    #[should_panic(expected = "a handle can only be used in the simulation it came from")]
    fn a_peripheral_cannot_measure_a_quantity_of_another_simulation() {
        let quantity = Quantity::new(&Sim::new(), 25.0);
        measure(&Sim::new(), &quantity.into(), [ms(0); 3]);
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
