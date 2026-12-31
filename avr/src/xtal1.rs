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
use microsim_core::sim::net::{InputId, Level, Nets, Square};
use microsim_core::sim::{Rate, Time};

use crate::Shared;
use crate::clock_switch::Fused;
use crate::fuses::{self, Source};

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
    let finding = external.levels_check(nets.input_net(input), time, XTAL1);
    Ok(Some(Found { clock: external.clock, hz, finding }))
}

/// A clock source on XTAL1 that is on: a crystal, or a clock from outside.
#[derive(Clone, Copy, Debug)]
pub(crate) struct OnXtal1 {
    pub rate: Rate,
    /// The clock from outside, if it is that.
    pub external: Option<Square>,
    /// How long the crystal takes to oscillate, before its cycles are counted,
    /// if it gives that.
    pub crystal_start: Time,
    /// Which of XTAL1 and XTAL2 it takes from the port.
    pub pins: [bool; 2],
}

impl OnXtal1 {
    /// The one that the fuses select, if CKSEL is that of one.
    pub fn of_fuses(fused: &Fused) -> Option<OnXtal1> {
        let Fused { source, external, crystal_start, .. } = *fused;
        let pins = fused.clocks.sources[usize::from(fused.cksel)].pins();
        pins[0].then_some(OnXtal1 { rate: source, external, crystal_start, pins })
    }

    /// Start the one that `cksel` selects, on the board as it is now. `None` if
    /// that is not on XTAL1, and a fault if the board does not have it.
    ///
    /// The port has to let the pins go first. The datasheets have the chip take
    /// them only once the source is "selected as system clock" (doc8303H table
    /// 10-11), and an oscillator does not start on a pin that is driven.
    pub fn start(
        fused: &Fused,
        cksel: u8,
        cx: &mut BusCx,
    ) -> Result<Option<OnXtal1>, PeripheralFault> {
        let source = fused.clocks.sources[usize::from(cksel)];
        let pins = source.pins();
        if !pins[0] {
            return Ok(None);
        }
        if fused.timer.iter().flatten().any(|&net| cx.nets.level(net) == Level::High) {
            return Err(PeripheralFault::Undefined {
                what: "starting a clock source on XTAL1 while Timer/Counter0 runs from the pin \
                       (ASSR AS0)",
            });
        }
        if source == Source::External {
            let input = fused.xtal1.expect("a chip that changes its clock reads XTAL1");
            let found = find(cx.nets, input, fused.clocks.external_max_hz, cx.time())?;
            let Some(Found { clock, hz, finding }) = found else {
                return Err(PeripheralFault::Undefined {
                    what: "starting the external clock without one on XTAL1",
                });
            };
            finding.into_iter().for_each(|finding| cx.report(finding));
            let (rate, external) = (hz.into(), Some(clock));
            return Ok(Some(OnXtal1 { rate, external, crystal_start: Time::ZERO, pins }));
        }
        let oscillator = fuses::crystal_oscillator(&fused.clocks, cksel);
        let oscillator = oscillator.expect("the other sources on XTAL1 have a crystal");
        let circuit = oscillator.find(cx.nets, fused.xtal)?;
        for finding in oscillator.check_load(&circuit, fused.xtal, cx.time()) {
            cx.report(finding);
        }
        let rate = circuit.crystal.frequency.as_hz().into();
        let crystal_start = circuit.crystal.start_up.unwrap_or(Time::ZERO);
        Ok(Some(OnXtal1 { rate, external: None, crystal_start, pins }))
    }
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
            if let Some(finding) = now.and_then(|now| now.levels_check(net, time, XTAL1)) {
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
