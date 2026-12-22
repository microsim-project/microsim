//! The configurable clock output, CCO. RM0016 rev 14, sections 9.7 and 9.9.10.
//!
//! CCOEN in CLK_CCOR starts the oscillator that CCOSEL selects, and keeps it
//! on. Once it is ready, the clock is on the net `CLK.CCO` as one
//! [`Drive::Clock`], from its next rising edge on, and the port passes it on to
//! the pin: see [`crate::gpio`]. A clock that is divided is divided from that
//! edge. As the clock changes, such as with CLK_CKDIVR or as the master clock
//! is switched, the output ends the high half it is in and then goes on with
//! the next rising edge of the new clock. With CCOEN clear it ends that half
//! too, and lets the pin go. CCOBSY and CCORDY clear then: "Both CCOBSY and
//! CCORDY remain at 1 till the shut down is completed" (section 9.7).
//!
//! fMASTER and fCPU have the edges of the chip's clock. The HSI and the crystal
//! have edges from when they are ready, which the chip's need not be in step
//! with even as they are its master clock.
// TODO: measure on hardware how the output starts, how it passes from one clock
// to another, and when it stops. RM0016 rev 14 says no more than the above.
//
// TODO: measure on hardware whether CCOBSY reads set while the clock is output.
// RM0016 rev 14 section 9.7 has it "set to indicate that the configurable clock
// output system is operating" and set until the shut down is completed. Section
// 9.9.10 has it say that the source "is being switched-on and stabilized", and
// "remains set until the CCO clock is enabled". The model follows section 9.7.
// CCOSEL is write-protected while CCOBSY is set, so a write of another one
// while the clock is output faults. One before that, and one that clears CCOEN,
// leaves CCOSEL as it is.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Square};
use microsim_core::sim::{Rate, Time};
use microsim_core::units::Frequency;

use super::{CCOEN, CCOR_BITS, CCOSEL, HSIDIV, RESERVED, Regs, Source};
use crate::shared::Shared;

/// CLK_CCOR's CCOBSY and CCORDY.
const CCOBSY: u8 = 1 << 6;
const CCORDY: u8 = 1 << 5;

/// The net `CLK.CCO`, and the driver on it.
#[derive(Clone, Copy, Debug)]
pub struct Pin {
    pub net: NetId,
    pub driver: DriverId,
}

/// What CCOSEL selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Selection {
    /// An oscillator, undivided.
    Oscillator(Source),
    /// fHSIDIV, the HSI divided by HSIDIV.
    HsiDiv,
    Master,
    /// fCPU over this.
    Cpu(u32),
}

impl Selection {
    /// The selection of CLK_CCOR's value `ccor`, unless it is reserved.
    fn of(ccor: u8) -> Option<Selection> {
        Some(match (ccor & CCOSEL) >> 1 {
            0b0000 => Selection::HsiDiv,
            0b0001 => Selection::Oscillator(Source::Lsi),
            0b0010 => Selection::Oscillator(Source::Hse),
            0b0011 => return None,
            select @ 0b0100..=0b1010 => Selection::Cpu(1 << (select - 0b0100)),
            0b1011 => Selection::Oscillator(Source::Hsi),
            0b1100 => Selection::Master,
            _ => Selection::Cpu(1),
        })
    }

    /// The oscillator that it needs on. The master clock runs anyway.
    fn oscillator(self) -> Option<Source> {
        match self {
            Selection::Oscillator(source) => Some(source),
            Selection::HsiDiv => Some(Source::Hsi),
            Selection::Master | Selection::Cpu(_) => None,
        }
    }
}

/// A clock that is output, but for the edge that it started with: `hz` over
/// `divider`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Output {
    hz: u64,
    divider: u32,
    edges: Edges,
}

/// Which edges a clock has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Edges {
    /// Those of the chip's clock, after it has changed this often.
    Chip(usize),
    /// Those of an oscillator that has one at this time.
    From(Time),
}

/// What the output waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Next {
    /// A write, or a change of the chip's clock.
    Change,
    /// This cycle, at which the oscillator is ready.
    Ready(u64),
    /// The end of the high half that it is in.
    Fall,
}

impl Regs {
    /// CLK_CCOR as it reads.
    pub(super) fn ccor(&self) -> u8 {
        let busy = if self.output_busy() { CCOBSY } else { 0 };
        let ready = if self.output.is_some() { CCORDY } else { 0 };
        self.ccor | busy | ready
    }

    /// Whether the output is on, or not off yet.
    pub(super) fn output_busy(&self) -> bool {
        self.ccor & CCOEN != 0 || self.output.is_some()
    }

    /// Whether the output needs `source`, whose enable bit then cannot be
    /// cleared. Sections 9.9.1 and 9.9.2.
    pub(super) fn outputs(&self, source: Source) -> bool {
        let selected = Selection::of(self.ccor).and_then(Selection::oscillator);
        self.output_busy() && selected == Some(source)
    }

    /// CLK_CCOR. CCOBSY and CCORDY are read-only.
    pub(super) fn write_ccor(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CCOR_BITS != 0 {
            return Err(RESERVED);
        }
        let mut new = value & (CCOSEL | CCOEN);
        if self.output_busy() && (new ^ self.ccor) & CCOSEL != 0 {
            if new & CCOEN != 0 && self.output.is_some() {
                return Err(PeripheralFault::Unmodelled {
                    what: "changing CLK_CCOR.CCOSEL while the clock is output, on which RM0016 \
                           rev 14 sections 9.7 and 9.9.10 disagree",
                });
            }
            new = self.ccor & CCOSEL | new & CCOEN;
        }
        if new & CCOEN != 0 {
            let Some(selection) = Selection::of(new) else {
                return Err(PeripheralFault::Undefined {
                    what: "the clock output with the reserved value 0b0011 of CLK_CCOR.CCOSEL",
                });
            };
            // "The CCO automatically activates the target oscillator if
            // needed", and sets its enable bit (sections 9.7, 9.9.1 and 9.9.2).
            match selection.oscillator() {
                Some(Source::Hsi) => self.start_hsi(cx),
                Some(Source::Lsi) => {
                    self.lsien = true;
                    self.hold_lsi(cx);
                }
                Some(Source::Hse) => self.start_hse(cx)?,
                None => {}
            }
        }
        self.ccor = new;
        Ok(())
    }

    /// Have `pin` carry the clock that CLK_CCOR selects, or none, and say what
    /// to do so again after.
    pub(super) fn follow_output(&mut self, pin: Pin, cx: &mut BusCx) -> Next {
        let now = cx.clock.time_of_edge(cx.cycle);
        let selection = Selection::of(self.ccor).filter(|_| self.ccor & CCOEN != 0);
        if let Some(source) = selection.and_then(Selection::oscillator) {
            let ready = self.ready_at(source, cx.shared::<Shared>());
            if ready > now {
                return Next::Ready(cx.clock.edge_at_or_after(ready));
            }
        }
        let wanted = selection.map(|selection| self.output_of(selection, cx));
        if wanted == self.output {
            return Next::Change;
        }
        if cx.nets.level(pin.net) == Level::High {
            return Next::Fall;
        }
        let drive = wanted.map_or(Drive::HighZ, |output| {
            let rises = self.next_rise(output, selection, cx);
            let clock = Square::new(Frequency::from_hz(output.hz), rises);
            Drive::Clock(clock.divided_by(output.divider))
        });
        cx.pass_on(pin.driver, drive);
        self.output = wanted;
        Next::Change
    }

    /// The clock that `selection` selects, whose oscillator is ready.
    fn output_of(&self, selection: Selection, cx: &BusCx) -> Output {
        let shared = cx.shared::<Shared>();
        let own = |source, rate: Rate, divider| Output {
            hz: rate.hz,
            divider,
            edges: Edges::From(self.ready_at(source, shared)),
        };
        let chip =
            |divider| Output { hz: cx.clock.hz(), divider, edges: Edges::Chip(cx.clock.changes()) };
        match selection {
            Selection::Oscillator(Source::Hsi) => own(Source::Hsi, shared.hsi.rate, 1),
            Selection::Oscillator(source) => own(source, self.rate(source, shared), 1),
            Selection::HsiDiv => {
                own(Source::Hsi, shared.hsi.rate, 1 << ((self.ckdivr & HSIDIV) >> 3))
            }
            Selection::Master => chip(1),
            Selection::Cpu(divider) => chip(divider * shared.cpu_clock.divider() as u32),
        }
    }

    /// The first rising edge from now on of the clock that `output` divides.
    fn next_rise(&self, output: Output, selection: Option<Selection>, cx: &BusCx) -> Time {
        let now = cx.clock.time_of_edge(cx.cycle);
        if let Edges::From(time) = output.edges {
            let clock = Square::new(Frequency::from_hz(output.hz), time);
            return clock.rise_at_or_after(now).expect("the clock goes on");
        }
        let Some(Selection::Cpu(_)) = selection else { return now };
        // fCPU's edges are in fMASTER's cycles.
        let shared = cx.shared::<Shared>();
        let cycle = shared.domains.master.map_or(cx.cycle, |master| cx.cycle_of(master));
        let ahead = shared.cpu_clock.next_edge(cycle) - cycle;
        cx.clock.time_of_edge(cx.cycle + ahead)
    }
}
