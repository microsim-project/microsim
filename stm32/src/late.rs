//! The outputs of an OCTOSPI or an SDMMC that change between two edges of its
//! kernel clock.
//!
//! At double transfer rate the memory takes a level at each edge of CLK, so the
//! next one comes a while after it: DS14216 rev 5 tables 129 and 130. The
//! interface drives a net inside the chip at the edge, and a task passes it on
//! to the output. The output is at an unknown level from the end of its hold
//! time until it is valid at the latest, so that a memory that samples there
//! finds that out.

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};

const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// How long an output holds its level after an edge of CLK, and when it has the
/// next one at the latest.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Delay {
    pub hold: Time,
    pub valid: Time,
}

/// The delay of the changes from now on, which the interface sets for the tasks
/// of its outputs. In picoseconds.
#[derive(Clone, Debug, Default)]
pub(crate) struct Shared(Arc<[AtomicU64; 2]>);

impl Shared {
    pub fn set(&self, delay: Delay) {
        for (shared, time) in self.0.iter().zip([delay.hold, delay.valid]) {
            shared.store(time.as_ps(), Ordering::Relaxed);
        }
    }

    pub fn get(&self) -> Delay {
        let [hold, valid] = [0, 1].map(|n| Time::from_ps(self.0[n].load(Ordering::Relaxed)));
        Delay { hold, valid }
    }
}

/// Add a driver whose changes reach `output` later, by the `delay` that is set
/// as they come.
pub(crate) fn add(sim: &mut Builder, name: &str, output: NetId, delay: &Shared) -> DriverId {
    let early = sim.net_add(format!("{name} at the edge"));
    let driver = sim.driver_add(output, INTERNAL);
    let delay = delay.clone();
    sim.spawn(move |cx| pass_on(cx, early, driver, delay));
    sim.driver_add(early, INTERNAL)
}

async fn pass_on(cx: TaskCx, early: NetId, driver: DriverId, delay: Shared) {
    let mut level = Level::Floating;
    let mut changes: VecDeque<(Time, Drive)> = VecDeque::new();
    loop {
        let changed = cx.changed(early);
        let now = cx.now();
        let to = cx.level(early);
        if to != level {
            level = to;
            let Delay { hold, valid } = delay.get();
            // What was to come after the hold time does not come.
            changes.retain(|&(time, _)| time <= now + hold);
            changes.push_back((now + hold, Drive::Unknown));
            changes.push_back((now + valid, passed(level)));
        }
        while let Some((_, drive)) = changes.pop_front_if(|&mut (time, _)| time <= now) {
            cx.drive(driver, drive);
        }
        match changes.front() {
            Some(&(time, _)) => {
                first([changed, cx.until(time)]).await;
            }
            None => changed.await,
        }
    }
}

/// What an output is driven to for the `level` of the net inside.
pub(crate) fn passed(level: Level) -> Drive {
    match level {
        Level::High => Drive::High,
        Level::Low => Drive::Low,
        Level::Floating => Drive::HighZ,
        Level::Unknown | Level::Conflict => Drive::Unknown,
    }
}
