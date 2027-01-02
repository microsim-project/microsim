//! RESETN, the chip's reset pin, which has no registers.
//!
//! Data sheet LPC55S6x rev 2.5 table 3: "A LOW on this pin resets the device".
//! UM11126 rev 2.8 section 4.6.1: "The reset remains asserted until the
//! external reset is released", so that [`crate::boot`] starts the program once
//! the pin has risen. The pin has a pull-up (table 4), which is always on. One
//! that is low since power-on extends the power-on reset.
//!
//! The pin filters glitches. The data sheet gives the pulses that the filter
//! takes as 3 ns to 20 ns (table 3, note 7). Here a pulse of up to 3 ns does
//! nothing, one of 20 ns resets the chip, and one in between is a finding and
//! does not.
//!
//! A reset starts the function again, so that it keeps nothing of its own.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Change, Drive, DriverId, InputId, Level, NetId, Rails, Thresholds};
use microsim_core::sim::{self, Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::PadDrivers;

/// The pad.
pub(crate) const NAME: &str = "RESETN";

/// The longest pulse that the filter takes for sure, and the longest that it
/// may take.
const FILTERED: Time = Time::from_ns(3);
const MAY_FILTER: Time = Time::from_ns(20);

/// What a finding of the pin names as having noticed it.
const BY: &str = "the RESETN pin";

/// The pin's net, what reads it, and what pulls it up.
#[derive(Clone, Copy)]
pub(crate) struct ResetPin {
    net: NetId,
    input: InputId,
    driver: DriverId,
}

impl MemoryMapped for ResetPin {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the reset pin has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the reset pin has no registers")
    }
}

impl Registers for ResetPin {}

impl ResetPin {
    /// The pin of the chip being built, on `net`.
    pub fn new(
        sim: &mut sim::Builder,
        net: NetId,
        (rails, thresholds): (Rails, &[(f64, Thresholds)]),
        drivers: &PadDrivers,
    ) -> ResetPin {
        let now = sim.now();
        let input = sim.nets_mut().input_add(net, rails, thresholds.to_vec(), now);
        let driver = sim.driver_add(net, drivers.of(NAME));
        sim.drive(driver, Drive::PullUp);
        ResetPin { net, input, driver }
    }

    /// The function of the pin, which resets the chip.
    pub fn watch(self) -> Async<ResetPin> {
        Async::new(self, run)
    }

    /// Wait until the pin is not low.
    pub async fn released<R>(&self, cx: &Cx<R>) {
        loop {
            let changed = cx.changed(self.net);
            if self.level(cx).1 != Level::Low {
                return;
            }
            changed.await;
        }
    }

    /// What the pin reads as now, and since when.
    fn level<R>(&self, cx: &Cx<R>) -> (Time, Level) {
        let now = cx.now();
        cx.nets(|nets, clock| nets.reading_stretch_at(self.input, clock.time_of_edge(now)))
    }
}

async fn run(cx: Cx<ResetPin>) {
    let pin = cx.regs(|pin| *pin);
    cx.drive(pin.driver, Drive::PullUp);
    let mut changed = cx.changed(pin.net);
    let (since, level) = pin.level(&cx);
    if level == Level::Low {
        let cause = if since <= cx.powered_at() { Reset::PowerOn } else { Reset::External };
        // It does nothing if the chip is held in reset already.
        cx.access(|_, bus| bus.hold_in_reset(cause));
    }
    let now = cx.now();
    let mut cursor = cx.nets(|nets, clock| nets.reading_cursor(pin.input, clock.time_of_edge(now)));
    // When the low level began that has not reset the chip yet.
    let mut fell = None;
    loop {
        match fell {
            Some(at) => {
                let sure = cx.nets(|_, clock| clock.edge_at_or_after(at + MAY_FILTER));
                if cx.now() < sure {
                    first([cx.until(sure), changed]).await;
                }
            }
            None => changed.await,
        }
        changed = cx.changed(pin.net);
        let now = cx.now();
        let (now, changes) = cx.nets(|nets, clock| {
            let now = clock.time_of_edge(now);
            (now, nets.reading_changes_since(pin.input, &mut cursor, now).collect::<Vec<_>>())
        });
        let mut resets = false;
        for Change { time: at, to: level, .. } in changes {
            if let Some(fell) = fell.take() {
                let pulse = at - fell;
                resets |= pulse >= MAY_FILTER;
                if pulse > FILTERED && pulse < MAY_FILTER {
                    cx.report(Finding::pulse_duration(pin.net, at, BY));
                }
            }
            match level {
                Level::Low => fell = Some(at),
                level => {
                    if let Some(finding) = Finding::unclear_input(level, pin.net, at, BY) {
                        cx.report(finding);
                    }
                }
            }
        }
        if resets || fell.is_some_and(|fell| now >= fell + MAY_FILTER) {
            // This starts the function again.
            cx.access(|_, bus| bus.hold_in_reset_again(Reset::External));
            return;
        }
    }
}
