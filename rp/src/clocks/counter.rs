//! The frequency counter, FC0: RP2040 datasheet section 2.15.4, and RP2350
//! datasheet section 8.1.4. Sections and tables are the RP2040's.
//!
//! It counts "the clock edges seen over a test interval", which "is defined by
//! counting cycles of clk_ref". FC0_REF_KHZ has the frequency of that, and
//! nothing checks it against the clock itself: a wrong one gives a wrong
//! result, as on the chip.
//!
//! An interval is 2^INTERVAL / 1024 ms, which table 244 has as "0.98us *
//! 2**interval". One edge is then 2^(15 - INTERVAL) in FC0_RESULT, whose lowest
//! bit is 1/32 kHz, and each accuracy of table 207 is two edges. The count here
//! has every whole cycle of the clock, as if it started with an edge, and one
//! more of `clk_ref`.
//!
//! The rest is as measured on an RP2040 B1, also where the datasheet has it
//! otherwise:
//!
//! - The interval begins 5 to 6 cycles of `clk_ref` after the write of FC0_SRC,
//!   with FC0_DELAY at 0, 1 or 7. RUNNING is set for the interval, and DONE a
//!   few cycles after it.
//! - DIED is never set. A clock that is stopped, or the source NULL, gives a
//!   result of 0, and SLOW if FC0_MIN_KHZ is not 0. One that stops during the
//!   count leaves WAITING set and DONE clear, with the edges that it had in
//!   FC0_RESULT.
//! - A write of FC0_SRC during a count starts a new one.
//!
//! Not modelled, and faults: a write to the other registers and a read of the
//! result while it counts, a change of `clk_ref` or of the clock that it
//! counts, and an interval of no cycle of `clk_ref`.
// TODO: check on hardware whether SLOW is set during the count of a clock that
// runs, as it is for one that is stopped.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::Time;
use microsim_core::sim::net::NetId;

use super::{PS, Rate, Source, inputs};
use crate::Shared;
use crate::bus::Refused;

/// The registers, from FC0_REF_KHZ on.
const REF_KHZ: u32 = 0x00;
const MIN_KHZ: u32 = 0x04;
const MAX_KHZ: u32 = 0x08;
const DELAY: u32 = 0x0C;
const INTERVAL: u32 = 0x10;
const SRC: u32 = 0x14;
const STATUS: u32 = 0x18;
const RESULT: u32 = 0x1C;

/// The bits of FC0_STATUS (table 246).
const PASS: u32 = 1 << 0;
const DONE: u32 = 1 << 4;
const RUNNING: u32 = 1 << 8;
const WAITING: u32 = 1 << 12;
const FAIL: u32 = 1 << 16;
const SLOW: u32 = 1 << 20;
const FAST: u32 = 1 << 24;

/// How many cycles of `clk_ref` after the write of FC0_SRC the interval begins,
/// and how many after its end DONE is set. An RP2040 B1 took 4.9 to 6.1 and
/// about 3.
const START: u64 = 5;
const SETTLE: u64 = 3;

/// The number of its wait for the clock on a pin among the clocks block's,
/// after those of the clock outputs and inputs.
const WAIT: u64 = inputs::WAITS + 3;

/// A count of a clock's edges.
#[derive(Clone, Copy)]
struct Count {
    source: Option<Source>,
    /// When the interval begins and when it ends, and when DONE is set.
    start: Time,
    end: Time,
    done: Time,
    /// The clock that it counts, if it is not stopped, and `clk_ref`.
    rate: Option<Rate>,
    reference: Rate,
    /// The clock has stopped during the count.
    died: bool,
    /// The edges that it has counted at `end`.
    edges: u64,
    /// The net that the clock comes from, if it is one on a pin.
    net: Option<NetId>,
}

/// The frequency counter.
#[derive(Clone, Copy)]
pub(super) struct Counter {
    ref_khz: u32,
    min_khz: u32,
    max_khz: u32,
    delay: u32,
    interval: u32,
    src: u32,
    /// The latest count, if there was one since the reset.
    count: Option<Count>,
}

/// How many cycles of `rate` there are in `time`.
fn cycles(rate: Rate, time: Time) -> u64 {
    (u128::from(time.as_ps()) * u128::from(rate.hz) / (u128::from(rate.divider) * PS)) as u64
}

/// How long `cycles` cycles of `rate` take, rounded up.
fn time(rate: Rate, cycles: u64) -> Time {
    let ps = u128::from(cycles) * u128::from(rate.divider) * PS;
    Time::from_ps(ps.div_ceil(u128::from(rate.hz)) as u64)
}

/// The clock of `source` now, and the net that it comes from if it is one on a
/// pin. None for a clock that is stopped. An error is what about it has no
/// model.
fn clock_of(
    source: Option<Source>,
    cx: &BusCx,
) -> Result<Option<(Rate, Option<NetId>)>, &'static str> {
    let Some(source) = source else { return Ok(None) };
    let shared = cx.shared::<Shared>();
    let tree = &shared.clocks;
    let input = match source {
        Source::Pin(index) => Some(index),
        Source::Xosc if tree.xosc.is_none() => Some(inputs::XIN),
        _ => None,
    };
    if let Some(index) = input {
        let (clock, net) = match inputs::find(index, shared, cx.nets) {
            Ok(external) => (external.clock, inputs::net(index, shared)),
            Err(inputs::NO_CLOCK) => return Ok(None),
            Err(super::UNSTABLE) if index == inputs::XIN => return Ok(None),
            Err(why) => return Err(why),
        };
        let hz = clock.hz().ok_or(inputs::NOT_WHOLE)?;
        return Ok(Some((Rate { hz, divider: 1, even: true, on_pin: Some(clock) }, net)));
    }
    match tree.rate(source, cx.clock.time_of_edge(cx.cycle)) {
        Ok(rate) => Ok(Some((rate, None))),
        Err(super::NO_OUTPUT | super::DISABLED | super::RING_OFF) => Ok(None),
        Err(why) => Err(why),
    }
}

impl Counter {
    /// As after reset: tables 240 to 247.
    pub(super) fn new() -> Counter {
        let (max_khz, delay, interval) = (0x01FF_FFFF, 1, 8);
        Counter { ref_khz: 0, min_khz: 0, max_khz, delay, interval, src: 0, count: None }
    }

    /// The register `register`, or None if it has none there.
    pub(super) fn read(&self, register: u32, now: Time) -> Option<Result<u32, Refused>> {
        Some(Ok(match register {
            REF_KHZ => self.ref_khz,
            MIN_KHZ => self.min_khz,
            MAX_KHZ => self.max_khz,
            DELAY => self.delay,
            INTERVAL => self.interval,
            SRC => self.src,
            STATUS => self.status(now),
            RESULT if self.count.is_some_and(|count| now < count.done && !count.died) => {
                let what = "a read of FC0_RESULT before the frequency count is done";
                return Some(Err(Refused::Unmodelled(what)));
            }
            RESULT => self.result(),
            _ => return None,
        }))
    }

    /// Write `value` to the register `register`. None if it has none there.
    ///
    /// `sources` are the clocks that it can count, from an SRC of 1 on.
    pub(super) fn write(
        &mut self,
        register: u32,
        value: u32,
        sources: &[Source],
        waker: Option<&Waker>,
        cx: &mut BusCx,
    ) -> Option<Result<(), Refused>> {
        if register > RESULT {
            return None;
        }
        let refused = |what| Some(Err(Refused::Unmodelled(what)));
        if register >= STATUS {
            return refused("a write to a read-only register");
        }
        if register != SRC && self.counting(cx.clock.time_of_edge(cx.cycle)).is_some() {
            return refused("a write to the frequency counter while it counts");
        }
        match register {
            REF_KHZ => self.ref_khz = value & 0x000F_FFFF,
            MIN_KHZ => self.min_khz = value & 0x01FF_FFFF,
            MAX_KHZ => self.max_khz = value & 0x01FF_FFFF,
            DELAY => self.delay = value & 7,
            INTERVAL => self.interval = value & 15,
            SRC => {
                let src = value & 0xFF;
                match self.start(src, sources, waker, cx) {
                    Ok(count) => (self.src, self.count) = (src, Some(count)),
                    Err(what) => return refused(what),
                }
            }
            _ => return None,
        }
        Some(Ok(()))
    }

    /// Start a count of the clock that `src` selects among `sources`: "Writing
    /// to this register initiates the frequency count" (table 245).
    fn start(
        &self,
        src: u32,
        sources: &[Source],
        waker: Option<&Waker>,
        cx: &mut BusCx,
    ) -> Result<Count, &'static str> {
        let source = match src.checked_sub(1) {
            None => None,
            Some(index) => Some(
                *sources
                    .get(index as usize)
                    .ok_or("a frequency count of a source that FC0_SRC does not have")?,
            ),
        };
        let now = cx.clock.time_of_edge(cx.cycle);
        let reference = cx.shared::<Shared>().clocks.ref_rate(now)?;
        let length = (u64::from(self.ref_khz) << self.interval) >> 10;
        if length == 0 {
            return Err("a frequency count over no cycle of clk_ref, as FC0_REF_KHZ and \
                        FC0_INTERVAL have it");
        }
        let clock = clock_of(source, cx)?;
        let (rate, net) = clock.map_or((None, None), |(rate, net)| (Some(rate), net));
        let start = now + time(reference, START);
        let end = start + time(reference, length);
        let done = end + time(reference, SETTLE);
        // The RP2040 B1 had one more edge of clk_ref over every interval.
        let one_more = u64::from(matches!(source, Some(Source::Ref)));
        let edges = rate.map_or(0, |rate| cycles(rate, end - start) + one_more);
        let count = Count { source, start, end, done, rate, reference, died: false, edges, net };
        count.wait(waker, cx);
        Ok(count)
    }

    /// Whether it counts at `now`.
    pub(super) fn is_counting(&self, now: Time) -> bool {
        self.counting(now).is_some()
    }

    /// The count that is going on at `now`.
    fn counting(&self, now: Time) -> Option<&Count> {
        self.count.as_ref().filter(|count| now < count.end)
    }

    /// FC0_STATUS at `now`.
    fn status(&self, now: Time) -> u32 {
        let Some(count) = &self.count else { return 0 };
        // The limits are for the edges that it has, which are none yet.
        let none = if self.min_khz == 0 { 0 } else { SLOW };
        match now {
            _ if count.died && now >= count.end => return WAITING,
            _ if now < count.start => return none,
            _ if now < count.end => return RUNNING | none,
            _ if now < count.done => return none,
            _ => {}
        }
        // "the PASS bit in FC0_STATUS will be set when DONE is set if the
        // frequency is within the specified range. Otherwise, either the FAST
        // or SLOW bit will be set" (section 2.15.6.2). The RP2040 B1 had FAST
        // for 46.875 kHz with a maximum of 46.
        let result = self.result();
        DONE | match result {
            _ if result < self.min_khz << 5 => SLOW | FAIL,
            _ if result > self.max_khz << 5 => FAST | FAIL,
            _ => PASS,
        }
    }

    /// FC0_RESULT (table 247): KHZ in bits 29 to 5, and FRAC below.
    fn result(&self) -> u32 {
        let edges = self.count.map_or(0, |count| count.edges);
        (edges << (15 - self.interval)) as u32 & 0x3FFF_FFFF
    }

    /// See that the clocks of the count are as they were, as the clocks block
    /// is polled.
    pub(super) fn follow(&mut self, waker: Option<&Waker>, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        let Some(count) = self.count.as_mut().filter(|count| now < count.end) else { return };
        let reference = cx.shared::<Shared>().clocks.ref_rate(now);
        if !reference.is_ok_and(|reference| reference.is(count.reference)) {
            let what = "a change of clk_ref during a frequency count";
            return cx.fault(PeripheralFault::Unmodelled { what });
        }
        match (clock_of(count.source, cx), count.rate) {
            (Ok(None), None) => {}
            (Ok(Some((new, _))), Some(old)) if new.is(old) => {}
            (Ok(None), Some(rate)) => {
                let counted = now.max(count.start) - count.start;
                (count.edges, count.rate, count.died) = (cycles(rate, counted), None, true);
            }
            _ => {
                let what = "a change of the clock that the frequency counter counts";
                return cx.fault(PeripheralFault::Unmodelled { what });
            }
        }
        count.wait(waker, cx);
    }
}

impl Count {
    /// Have the chip poll the block when what the pin carries changes that the
    /// clock comes from.
    fn wait(&self, waker: Option<&Waker>, cx: &mut BusCx) {
        let (Some(net), Some(waker)) = (self.net, waker) else { return };
        let on = WaitFor::Wave(net);
        cx.wait(WaitRequest::Cancel(WAIT, on));
        cx.wait(WaitRequest::Wait(WAIT, on, waker.clone()));
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests;
