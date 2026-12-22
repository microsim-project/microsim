//! A clock that the board drives into XTAL1, DS40002061B section 9.8.
//!
//! The chip runs from the clock that is on the net of XTAL1, at its edges, as
//! the CKSEL fuses or the clock switch select it. Without one the chip waits
//! after power-on until it comes, which is a finding.
//!
//! "A variation in frequency of more than 2% from one clock cycle to the next
//! can lead to unpredictable behavior. If changes of more than 2% is required,
//! ensure that the MCU is kept in Reset during the changes." So a clock that
//! stops or changes by more while the chip uses it is a fault. A smaller change
//! and one during a reset are not modelled, and a fault too.
//!
//! Atmel-7766J section 6.6, DS40002211A section 10.9 and Atmel-7799E section
//! 8.7 say the same.

use microsim_core::Finding;
use microsim_core::chip::oscillator::external_clock;
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{InputId, Nets, Square};

use crate::Shared;

/// What findings call the pin.
pub(crate) const XTAL1: &str = "XTAL1";

/// The clock that a chip has on XTAL1 as it starts to use it.
pub(crate) struct Found {
    pub clock: Square,
    /// Its frequency in hertz.
    pub hz: u64,
    /// What to report of it.
    pub finding: Option<Finding<()>>,
}

/// The clock on XTAL1, which `input` reads, for a chip that starts to use it at
/// `time`. `None` if there is no clock, and a fault if it is not one for a chip
/// that takes up to `max_hz`.
pub(crate) fn find(
    nets: &Nets,
    input: InputId,
    max_hz: u64,
    time: Time,
) -> Result<Option<Found>, PeripheralFault> {
    let Some(external) = external_clock(nets, input) else { return Ok(None) };
    let Some(hz) = external.clock.hz() else {
        return Err(PeripheralFault::Unmodelled {
            what: "a clock on XTAL1 that is not a whole number of hertz",
        });
    };
    if hz > max_hz {
        return Err(PeripheralFault::Undefined {
            what: "a clock on XTAL1 above the highest frequency for an external clock",
        });
    }
    let finding = external.check_levels(nets.input_net(input), time, XTAL1);
    Ok(Some(Found { clock: external.clock, hz, finding }))
}

/// Watches the clock on XTAL1 while the chip uses it, as
/// [`Shared::external_clock`] says.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Watch {
    input: InputId,
}

pub(crate) fn watch(input: InputId) -> Async<Watch> {
    Async::new(Watch { input }, behaviour)
}

impl MemoryMapped for Watch {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("XTAL1 has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("XTAL1 has no registers")
    }
}

/// It has no registers, so the chip never maps an address to it.
impl Registers for Watch {}

async fn behaviour(cx: Cx<Watch>) {
    let input = cx.regs(|watch| watch.input);
    let net = cx.nets(|nets, _| nets.input_net(input));
    let mut before = None;
    loop {
        let changed = cx.wave_changed(net);
        let now = cx.nets(|nets, _| external_clock(nets, input));
        let (used, held) = cx.access(|_, bus| {
            (bus.shared::<Shared>().external_clock, bus.running_since().is_none())
        });
        let clock = now.map(|external| external.clock);
        if let Some(used) = used.filter(|&used| clock != Some(used)) {
            cx.fault(replaced(used, clock, held));
            return;
        }
        // The levels may change with a supply. What they were as the chip
        // started to use the clock is reported then.
        if used.is_some() && before.is_some() && now != before {
            let time = cx.nets(|_, clock| clock.time_of_edge(cx.now()));
            if let Some(finding) = now.and_then(|now| now.check_levels(net, time, XTAL1)) {
                cx.report(finding);
            }
        }
        before = now;
        changed.await;
    }
}

/// The fault of the clock `from`, which the chip uses, becoming `to`, while the
/// chip is `held` in reset or not.
fn replaced(from: Square, to: Option<Square>, held: bool) -> PeripheralFault {
    if held {
        return PeripheralFault::Unmodelled {
            what: "a change of the clock on XTAL1 during a reset",
        };
    }
    match to {
        None => PeripheralFault::Undefined { what: "stopping the clock on XTAL1 outside a reset" },
        Some(to) if beyond_2_percent(from, to) => PeripheralFault::Undefined {
            what: "changing the clock on XTAL1 by more than 2 % outside a reset",
        },
        Some(_) => PeripheralFault::Unmodelled {
            what: "another clock on XTAL1 while the chip runs from it",
        },
    }
}

/// Whether the periods of two clocks differ by more than 2 % of the first.
fn beyond_2_percent(from: Square, to: Square) -> bool {
    // A period is the divider over the frequency.
    let period = |clock: Square, other: Square| {
        u128::from(clock.divider()) * u128::from(other.frequency().as_hz())
    };
    let (before, after) = (period(from, to), period(to, from));
    100 * before.abs_diff(after) > 2 * before
}

#[cfg(test)]
mod tests;
