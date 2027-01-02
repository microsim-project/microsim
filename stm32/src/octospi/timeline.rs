//! What drives the outputs of an OCTOSPI or the HSPI.
//!
//! Those of the OCTOSPI change at the edges of its kernel clock, or a while
//! after them: see [`crate::late`]. Without a division of its kernel clock the
//! HSPI also changes them in between, twice in a cycle. So it says ahead when
//! each output changes, and a task has it change then: see [`Timeline`].

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};

use super::{INTERNAL, Pins};
use crate::late::Delay;

/// One of the outputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Output {
    Ncs,
    Clk,
    Io(usize),
    /// DQS, or the HSPI's DQS0 or DQS1.
    Dqs(usize),
}

#[derive(Clone)]
pub(super) enum Outputs {
    Edges(Edges),
    Timeline(Timeline),
}

/// The drivers of an OCTOSPI.
#[derive(Clone)]
pub(super) struct Edges {
    pub ncs: DriverId,
    pub clk: DriverId,
    pub io: [DriverId; 8],
    /// Those for changes that reach IO0 to IO7 after a delay.
    pub late: [DriverId; 8],
    pub dqs: DriverId,
    pub dqs_late: DriverId,
}

impl Edges {
    fn driver(&self, output: Output, is_late: bool) -> DriverId {
        match output {
            Output::Ncs => self.ncs,
            Output::Clk => self.clk,
            Output::Io(line) if is_late => self.late[line],
            Output::Io(line) => self.io[line],
            Output::Dqs(_) if is_late => self.dqs_late,
            Output::Dqs(_) => self.dqs,
        }
    }
}

impl Pins {
    /// Change an output: `after` the cycle that is processed, which only the
    /// HSPI can have, and by the delay after that if it `is_late`.
    pub(super) fn drive(
        &self,
        output: Output,
        drive: Drive,
        is_late: bool,
        after: Time,
        cx: &mut BusCx,
    ) {
        match &self.outputs {
            Outputs::Edges(edges) => cx.drive(edges.driver(output, is_late), drive),
            Outputs::Timeline(timeline) => {
                let none = Delay { hold: Time::ZERO, valid: Time::ZERO };
                let delay = if is_late { self.delay.get() } else { none };
                timeline.add(output, drive, cx.time() + after, delay, cx);
            }
        }
    }

    /// Have no output driven, as after a reset.
    pub(super) fn release(&self, cx: &mut BusCx) {
        if let Outputs::Timeline(timeline) = &self.outputs {
            timeline.release(cx);
        }
    }
}

/// The changes of the HSPI's outputs to come.
#[derive(Clone)]
pub(super) struct Timeline {
    shared: Arc<Mutex<Changes>>,
    /// Changes its level as the task has to look at them.
    told: DriverId,
}

#[derive(Default)]
struct Changes {
    /// The output, and what it is driven to, in the order of their times.
    queue: VecDeque<(Time, usize, Drive)>,
    /// What each output is driven to in the end.
    drives: Vec<Drive>,
    /// All outputs are let go before the changes.
    is_released: bool,
    /// The level that the task is told with.
    is_high: bool,
    /// The task has not looked yet.
    is_new: bool,
}

/// The number of an output in [`Changes`], those of the lines after the others.
fn number(output: Output) -> usize {
    match output {
        Output::Ncs => 0,
        Output::Clk => 1,
        Output::Dqs(strobe) => 2 + strobe,
        Output::Io(line) => 4 + line,
    }
}

impl Timeline {
    /// The task that drives `nets`, which are NCS, CLK, DQS0, DQS1 and the
    /// lines.
    pub fn new(sim: &mut Builder, name: &str, nets: &[NetId]) -> Timeline {
        let drivers: Vec<_> = nets.iter().map(|&net| sim.driver_add(net, INTERNAL)).collect();
        let told = sim.net_add(format!("{name} has changes to come"));
        let drives = vec![Drive::HighZ; nets.len()];
        let shared = Arc::new(Mutex::new(Changes { drives, ..Changes::default() }));
        let changes = Arc::clone(&shared);
        sim.spawn(move |cx| outputs_drive(cx, told, drivers, changes));
        Timeline { shared, told: sim.driver_add(told, INTERNAL) }
    }

    /// Have `output` change `delay` after `from`, and be unknown in between.
    fn add(&self, output: Output, drive: Drive, from: Time, delay: Delay, cx: &mut BusCx) {
        let mut changes = self.shared.lock().expect("no task panicked");
        let number = number(output);
        if std::mem::replace(&mut changes.drives[number], drive) == drive {
            return;
        }
        if delay.hold < delay.valid {
            changes.add(from + delay.hold, number, Drive::Unknown);
        }
        changes.add(from + delay.valid, number, drive);
        self.tell(&mut changes, cx);
    }

    fn release(&self, cx: &mut BusCx) {
        let mut changes = self.shared.lock().expect("no task panicked");
        changes.clear();
        self.tell(&mut changes, cx);
    }

    /// Have the task look at the changes, once for all of an instant.
    fn tell(&self, changes: &mut Changes, cx: &mut BusCx) {
        if !std::mem::replace(&mut changes.is_new, true) {
            changes.is_high = !changes.is_high;
            cx.drive(self.told, if changes.is_high { Drive::High } else { Drive::Low });
        }
    }
}

impl Changes {
    fn add(&mut self, time: Time, output: usize, drive: Drive) {
        let at = self.queue.partition_point(|change| change.0 <= time);
        self.queue.insert(at, (time, output, drive));
    }

    fn clear(&mut self) {
        self.queue.clear();
        self.drives.fill(Drive::HighZ);
        self.is_released = true;
    }
}

async fn outputs_drive(
    cx: TaskCx,
    told: NetId,
    drivers: Vec<DriverId>,
    shared: Arc<Mutex<Changes>>,
) {
    loop {
        let changed = cx.changed(told);
        let next = {
            let mut changes = shared.lock().expect("no task panicked");
            changes.is_new = false;
            if cx.level(told) == Level::Floating {
                // A reset has let go of it.
                changes.clear();
            }
            if std::mem::take(&mut changes.is_released) {
                drivers.iter().for_each(|&driver| cx.drive(driver, Drive::HighZ));
            }
            let now = cx.now();
            while let Some((_, output, drive)) = changes.queue.pop_front_if(|it| it.0 <= now) {
                cx.drive(drivers[output], drive);
            }
            changes.queue.front().map(|change| change.0)
        };
        match next {
            Some(time) => {
                first([changed, cx.until(time)]).await;
            }
            None => changed.await,
        }
    }
}
