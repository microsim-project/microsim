//! The clock outputs, clk_gpout0 to clk_gpout3: RP2040 datasheet sections
//! 2.15.3 and 2.15.6.3.
//!
//! Each has a generator and drives a net inside the chip, as one
//! [`Drive::Clock`], which the pin with it as its function passes on: see
//! [`crate::pad`]. While its generator is disabled, the net is low, as "the
//! enable is synchronised to the end of the clock cycle" (section 2.15.3.3).
//!
//! A generator that is enabled has its first rising edge two cycles of its
//! source after the write: it needs "2 cycles of the source clock to stop the
//! output and 2 cycles of the new source to restart the output" (section
//! 2.15.3.2). One that is disabled ends the high half it is in. A new divisor
//! holds from the end of the output's cycle, as the generator is "synchronising
//! the divisor change to the end of the clock cycle". As the source changes its
//! frequency, the output ends the high half it is in, and starts again with the
//! new clock's next edge.
//!
//! Only what a pin carries is checked, as firmware can enable an output before
//! it sets the divisor. A pin that carries a clock that is not high for half of
//! its period, or one of more than 50 MHz, is a fault. An output that has such
//! a clock and no pin is at a level nobody knows.
// TODO: measure on hardware how many cycles an output takes to start and to
// stop, and what it does as the frequency of its source changes.
// TODO: measure on hardware the phase of an output from a PLL or an oscillator
// against clk_sys. The model has the source's edges count from the edge of
// clk_sys that a write takes effect at. Those of a clock on a pin, which are
// known, are the pin's own, with no delay.
// TODO: measure on hardware the duty cycle of the PLLs' and the oscillators'
// clocks, which an output that does not divide passes on. The datasheet gives
// none, and the model has all of them high for half of their period.

use std::task::Waker;

use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Square};
use microsim_core::sim::{self, Time};
use microsim_core::units::Frequency;

use super::{ENABLE, OUTPUTS, PS, Tree};
use crate::Shared;

/// DC50: "Enables duty cycle correction for odd divisors" (table 209).
pub(super) const DC50: u32 = 1 << 12;

/// "Up to 4 generated clocks can be output to GPIOs at up to 50 MHz" (section
/// 2.15.1).
const MAX_HZ: u64 = 50_000_000;

/// The pins that have clk_gpout0 to clk_gpout3 as their function 8 (table
/// 280).
const GPIOS: [usize; 4] = [21, 23, 24, 25];

/// Which clock output GPIO `pin` has as its function 8, if it has one.
pub(crate) fn of_gpio(pin: usize) -> Option<usize> {
    GPIOS.iter().position(|&gpio| gpio == pin)
}

/// The net of a clock output, and the driver on it.
#[derive(Clone, Copy)]
pub(crate) struct Wire {
    pub net: NetId,
    driver: DriverId,
}

/// The nets of the four outputs, low as after reset.
pub(crate) fn wires(sim: &mut sim::Builder) -> [Wire; 4] {
    std::array::from_fn(|index| {
        let net = sim.net_add(format!("CLK_GPOUT{index}"));
        // Nothing outside the chip loads the net.
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::Low);
        Wire { net, driver }
    })
}

/// A clock that an output has, but for the edge that it starts with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Clock {
    source: Source,
    /// What its generator divides by.
    divider: u32,
}

/// What an output's generator runs from: `hz` over `divider`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Source {
    hz: u64,
    divider: u32,
    /// For clk_sys, how often the chip's clock had changed.
    sys: Option<usize>,
    /// The clock on a pin that it is, whose edges are known.
    on_pin: Option<Square>,
}

impl Source {
    /// Its edge `count` cycles after the clock edge being processed.
    fn edge(self, count: u64, cx: &BusCx) -> Time {
        if self.sys.is_some() {
            return cx.clock.time_of_edge(cx.cycle + count);
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if let Some(time) = self.on_pin.and_then(|clock| clock.rises().nth_after(now, count)) {
            return time;
        }
        let ps = u128::from(count) * u128::from(self.divider) * PS / u128::from(self.hz);
        now + Time::from_ps(ps as u64)
    }
}

impl Tree {
    /// The clock of the output `index` at `now`, if its generator is enabled,
    /// or why a pin cannot carry it. The chip's clock has changed `changes`
    /// times.
    pub(crate) fn output(
        &self,
        index: usize,
        now: Time,
        changes: usize,
    ) -> Result<Option<Clock>, &'static str> {
        let (ctrl, div) = (self.ctrl[OUTPUTS + index], self.div[OUTPUTS + index]);
        if ctrl & ENABLE == 0 {
            return Ok(None);
        }
        let source = self.aux(OUTPUTS + index)?;
        let rate = self.rate(source, now)?;
        if div & self.variant.frac() != 0 {
            return Err("a fractional divisor of a clock output on a pin");
        }
        let by = self.divisor(OUTPUTS + index);
        let output = rate.divided_by(by, ctrl & DC50 != 0);
        if !output.even {
            return Err("a clock output on a pin that is not high for half of its period, as an \
                 odd divisor without DC50 has it");
        }
        if output.hz > MAX_HZ * output.divider {
            return Err("a clock output on a pin of more than 50 MHz");
        }
        let Ok(_) = u32::try_from(output.divider) else {
            return Err("a clock output on a pin that is divided by 2^32 or more");
        };
        let sys = matches!(source, super::Source::Sys).then_some(changes);
        let source = Source { hz: rate.hz, divider: rate.divider as u32, sys, on_pin: rate.on_pin };
        Ok(Some(Clock { source, divider: by as u32 }))
    }

    /// Whether the clock outputs that pins have as their function are ones that
    /// a pin can carry at `now`, or why one is not.
    pub(super) fn pins_check(&self, shared: &Shared, now: Time) -> Result<(), &'static str> {
        for index in GPIOS.iter().filter_map(|&pin| shared.bank0.get(pin)?.clock_output()) {
            self.output(index, now, 0)?;
        }
        Ok(())
    }

    /// Whether any clock output is enabled.
    pub(super) fn has_outputs(&self) -> bool {
        self.ctrl[OUTPUTS..].iter().any(|ctrl| ctrl & ENABLE != 0)
    }
}

/// What an output has on its net.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    /// Its generator is disabled.
    Low,
    /// A clock that no pin can carry.
    Unknown,
    Clock(Clock),
}

/// A clock output, on its net.
pub(super) struct Output {
    wire: Wire,
    /// Which one it is, and the number of its wait among the clocks block's.
    index: usize,
    state: State,
    /// It waits for the end of the high half it is in, and its cycle ends at
    /// this time.
    ending: Option<Time>,
}

impl Output {
    pub(super) fn new(index: usize, wire: Wire) -> Output {
        Output { wire, index, state: State::Low, ending: None }
    }

    pub(super) fn is_off(&self) -> bool {
        self.state == State::Low
    }

    /// Have the net carry what `tree` says, as the clocks block is polled.
    /// Until the output is low, have the chip poll the block again when it is.
    pub(super) fn follow(&mut self, tree: &Tree, waker: Option<&Waker>, cx: &mut BusCx) {
        let wait = self.index as u64;
        let ending = self.ending.take();
        if ending.is_some() {
            cx.wait(WaitRequest::Cancel(wait, WaitFor::Net(self.wire.net)));
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let state = match tree.output(self.index, now, cx.clock.changes()) {
            Ok(None) => State::Low,
            Ok(Some(clock)) => State::Clock(clock),
            Err(_) => State::Unknown,
        };
        if state == self.state {
            return;
        }
        let end = ending.unwrap_or_else(|| match cx.nets.drive_of(self.wire.driver) {
            Drive::Clock(clock) => clock.rise_at_or_after(now).expect("the clock goes on"),
            _ => now,
        });
        if cx.nets.level(self.wire.net) == Level::High
            && let Some(waker) = waker
        {
            let request = WaitRequest::Wait(wait, WaitFor::Net(self.wire.net), waker.clone());
            cx.wait(request);
            self.ending = Some(end);
            return;
        }
        let drive = match state {
            State::Low => Drive::Low,
            State::Unknown => Drive::Unknown,
            State::Clock(Clock { source, divider }) => {
                let start = match self.state {
                    State::Clock(old) if old.source == source => end,
                    State::Clock(_) => source.edge(1, cx),
                    _ => source.edge(2, cx),
                };
                let clock = Square::new(Frequency::from_hz(source.hz), start);
                Drive::Clock(clock.divided_by(source.divider * divider))
            }
        };
        cx.pass_on(self.wire.driver, drive);
        self.state = state;
    }

    /// Low, as after a reset of the chip, which has forgotten the waits.
    pub(super) fn reset(&mut self, cx: &mut BusCx) {
        (self.state, self.ending) = (State::Low, None);
        cx.pass_on(self.wire.driver, Drive::Low);
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests;
