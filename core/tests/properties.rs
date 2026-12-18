//! Properties of every run, checked on random circuits.
//!
//! Most tests build a circuit from [`circuit`] and run it two ways that must
//! give the same run. When one does not, proptest shrinks the circuit to the
//! smallest that still fails and prints it.
//!
//! The circuits come from a fixed seed, so every run of the tests checks the
//! same ones. `PROPTEST_RNG_SEED` and `PROPTEST_CASES` ask for others.

#[path = "support/circuit.rs"]
mod circuit;

use circuit::{END, Run, circuit, in_order, shuffled, time};
use microsim_core::sim::Stop;
use proptest::prelude::*;
use proptest::test_runner::RngSeed;

/// Proptest's configuration, with a fixed seed unless one is asked for.
fn config() -> ProptestConfig {
    let default = ProptestConfig::default();
    ProptestConfig {
        rng_seed: match default.rng_seed {
            RngSeed::Random => RngSeed::Fixed(0),
            seed => seed,
        },
        // The seed finds a failure again, so it needs no file.
        failure_persistence: None,
        ..default
    }
}

proptest! {
    #![proptest_config(config())]

    /// The same circuit gives the same run, down to the bytes of its VCD.
    #[test]
    fn a_run_is_the_same_every_time(circuit in circuit()) {
        let order = in_order(&circuit);
        let [first, second] = [(), ()].map(|()| {
            let mut run = Run::new(&circuit, &order);
            run.until(END);
            run
        });
        prop_assert_eq!(first.outcome(), second.outcome());
        prop_assert_eq!(first.vcd(), second.vcd());
    }

    /// A run in parts, each up to some time, is the same as one in one go.
    #[test]
    fn a_run_in_parts_is_the_same_as_one_in_one_go(
        circuit in circuit(),
        mut parts in prop::collection::vec(time(), 1..=4),
    ) {
        let order = in_order(&circuit);
        let mut whole = Run::new(&circuit, &order);
        whole.until(END);
        parts.sort();
        let mut split = Run::new(&circuit, &order);
        for &part in &parts {
            split.until(part);
        }
        split.until(END);
        prop_assert_eq!(whole.outcome(), split.outcome());
        prop_assert_eq!(whole.vcd(), split.vcd());
    }

    /// A run that stops at its deadline has got there, whether or not
    /// anything happens then.
    #[test]
    fn a_run_that_stops_at_its_deadline_is_at_it(
        circuit in circuit(),
        mut parts in prop::collection::vec(time(), 1..=4),
    ) {
        parts.sort();
        let mut run = Run::new(&circuit, &in_order(&circuit));
        for part in parts {
            run.until(part);
            let outcome = run.outcome();
            if outcome.result == Ok(Stop::Deadline) {
                prop_assert_eq!(outcome.now, part);
            }
        }
    }

    /// Running further only adds to what happened: time never goes back, and
    /// every net's history up to the end of one part stays as it was.
    #[test]
    fn running_further_keeps_the_past(
        circuit in circuit(),
        mut parts in prop::collection::vec(time(), 1..=4),
    ) {
        parts.sort();
        parts.push(END);
        let mut run = Run::new(&circuit, &in_order(&circuit));
        run.until(parts.remove(0));
        let mut before = run.outcome();
        for part in parts {
            run.until(part);
            let after = run.outcome();
            let (was, is) = (before.now, after.now);
            prop_assert!(is >= was, "time went back from {was} to {is}");
            for (name, (history, _)) in &after.nets {
                let times: Vec<_> = history.iter().map(|&(time, _)| time).collect();
                prop_assert!(times.is_sorted(), "{name} has changes out of order: {history:?}");
                prop_assert!(times.last() <= Some(&is), "{name} changed after {is}");
                let (past, _) = &before.nets[name];
                prop_assert!(history.starts_with(past), "{name} was {past:?} and is {history:?}");
            }
            prop_assert!(after.findings.starts_with(&before.findings));
            before = after;
        }
    }

    /// The order a circuit's nets and components are added in does not
    /// change its run, as nothing that runs at an instant sees what else runs
    /// then.
    ///
    /// Only the order of the findings of one instant may change: they are
    /// listed in the order what found them ran in.
    #[test]
    fn the_order_a_circuit_is_built_in_does_not_change_its_run(
        (circuit, order) in shuffled(),
    ) {
        let mut ordered = Run::new(&circuit, &in_order(&circuit));
        ordered.until(END);
        let mut shuffled = Run::new(&circuit, &order);
        shuffled.until(END);
        let [mut ordered, mut shuffled] = [ordered.outcome(), shuffled.outcome()];
        ordered.findings.sort();
        shuffled.findings.sort();
        prop_assert_eq!(ordered, shuffled);
    }
}
