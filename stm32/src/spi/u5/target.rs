//! The STM32U5's SPI as a target.
//!
//! A target is selected while its internal NSS is active: SSI with SSM, and
//! otherwise the pin, from the first time that it becomes active with SPE set
//! (section 68.4.11). It follows SCK, its data and NSS as the GPIO passes them
//! on, at edges of HCLK, or of its kernel clock if that is not PCLK, and sees
//! nothing while it is not selected. An SCK faster than a quarter of that clock
//! is a fault, as the model cannot follow it, where the
//! chip has SCK clock the shift register itself.
//!
//! The first edge of SCK takes a frame from TxFIFO, and the edge that captures
//! the last bit puts the received one in RxFIFO. Between frames MISO has the
//! first bit of TxFIFO with CPHA clear, and the last bit before with CPHA set.
//!
//! A frame that begins with TxFIFO empty sets UDR (section 68.5.2). With UDRCFG
//! the target sends what it received last, and only zeros if it does not
//! receive. Without, it sends a frame of bits that nobody knows, and then
//! SPI_UDRDR again and again. TxFIFO is used again once UDR is cleared.
//!
//! A frame that NSS cuts short is a fault, and so is an SCK that goes on after
//! TSIZE frames, as no document says what they do.
// TODO: check on hardware when an underrun is over: section 68.5.2 has the
// event and the clearing "always" take "a few extra SPI clock cycles". The
// model has them at once.

use std::ops::Bound;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Change, Drive, Level};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::controller::VDD_2V7;
use super::{BY_TARGET as BY, COMM, CPHA, CPOL, Frame, Regs, SSM, UDR, UDRCFG, refused};
use crate::u5::Line;
use crate::{Shared, supply, u5};

/// What a target keeps besides the registers.
#[derive(Clone, Copy)]
pub(super) struct Target {
    /// NSS was inactive since SPE was set.
    is_armed: bool,
    is_selected: bool,
    /// The NSS pin when it was last looked at.
    nss: Option<Level>,
    /// Until when the changes of SCK are taken, and its level then.
    seen: Time,
    sck: Level,
    /// The edges of the frame that is under way, and when its first came.
    pub(super) edges: u32,
    first_edge: Time,
    /// The clock has run since that edge, so that it can time the frame.
    pub(super) is_timed: bool,
    /// In TI mode, NSS was high as SCK last fell outside a frame or at its end,
    /// so that a frame starts.
    pub(super) pulsed: bool,
    /// In TI mode, the cycle at which MISO is released after a frame.
    pub(super) release: Option<u64>,
    /// The frame that goes out, and the bits that have come in.
    pub(super) frame: Frame,
    received: u32,
    /// The last frame that came in.
    last: Option<u32>,
    /// It has sent the frame that comes before SPI_UDRDR in an underrun.
    has_sent_dummy: bool,
    /// What MISO has during a frame, and with CPHA after it.
    pub(super) miso: Drive,
    /// What the target drives MISO with.
    driven: Drive,
}

impl Target {
    pub(super) const IDLE: Target = Target {
        is_armed: false,
        is_selected: false,
        nss: None,
        seen: Time::ZERO,
        sck: Level::Floating,
        edges: 0,
        first_edge: Time::ZERO,
        is_timed: false,
        pulsed: false,
        release: None,
        frame: Frame { out: None, bits: 0 },
        received: 0,
        last: None,
        has_sent_dummy: false,
        miso: Drive::Unknown,
        driven: Drive::HighZ,
    };

    /// A target from the time `now` on, with SCK at `sck`.
    pub(super) fn new(now: Time, sck: Level) -> Self {
        Target { seen: now, sck, ..Target::IDLE }
    }

    /// Whether an edge of a frame is still to come.
    pub(super) fn in_frame(&self) -> bool {
        self.edges != 0
    }
}

/// Follow the pins until SPE changes.
pub(super) async fn follow(cx: &Cx<Regs>) {
    let enabled = cx.regs(|regs| regs.enabled);
    while cx.regs(|regs| regs.enabled == enabled) {
        cx.access(|regs, bus| {
            if let Err(fault) = regs.noting(bus, Regs::catch_up) {
                bus.fault(fault);
            }
        });
        let (pins, release) = cx.regs(|regs| (regs.pins, regs.target.release));
        let changed = [pins.sck, pins.nss].map(|pin| cx.changed(pin.input));
        // The edge at which the interrupt is requested, in Stop mode.
        let due = cx.regs(|regs| regs.is_due(cx.now())).then(|| cx.until(cx.now() + 1));
        let release = release.map(|cycle| cx.until(cycle));
        first(changed.into_iter().chain(release).chain(due).chain([cx.written()])).await;
    }
}

impl Regs {
    /// Whether the internal NSS is active. A floating NSS pin, or one at a
    /// level nobody knows, is a finding, and selects nothing if it is allowed.
    fn is_selected(&mut self, cx: &mut BusCx) -> bool {
        if self.is_ti() {
            // NSS only has pulses, which SCK captures.
            return true;
        }
        if self.cfg2 & SSM != 0 {
            return self.is_selected_by_ssi();
        }
        let net = self.pins.nss.input;
        let level = cx.nets.level(net);
        if self.target.nss.replace(level) != Some(level)
            && let Some(finding) = Finding::unclear_input(level, net, cx.time(), BY)
        {
            cx.report(finding);
        }
        let is_active = self.is_active(level);
        self.target.is_armed |= !is_active;
        is_active && self.target.is_armed
    }

    /// Take the changes of NSS and SCK up to now, and drive MISO.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let is_selected = self.is_selected(cx);
        if is_selected && !self.target.is_selected {
            self.target.is_selected = true;
            self.known_sck(self.target.sck, now, cx);
        }
        let unseen = (Bound::Excluded(self.target.seen), Bound::Included(now));
        let sck = self.pins.sck.input;
        let mut changes: Vec<Change> = cx.nets.changes_in(sck, unseen).collect();
        // SCK can change in the instant up to which it was already looked at.
        let from = changes.last().map_or(self.target.sck, |change| change.to);
        let to = cx.nets.level(sck);
        if from != to {
            changes.push(Change { time: now, from, to });
        }
        self.target.seen = now;
        for Change { time, from, to } in changes {
            self.target.sck = to;
            if self.target.is_selected && self.known_sck(to, time, cx) && is_plain(from) {
                self.edge(time, to == Level::High, cx)?;
            }
        }
        if !is_selected && self.target.is_selected {
            if self.target.in_frame() {
                return refused("an SPI target deselected in the middle of a frame");
            }
            self.target.is_selected = false;
        }
        self.target.release = self.target.release.filter(|&cycle| cycle > cx.cycle);
        self.miso_drive(cx);
        Ok(())
    }

    /// Whether SCK is high or low. If not, that is a finding.
    fn known_sck(&self, level: Level, time: Time, cx: &mut BusCx) -> bool {
        let finding = Finding::unclear_input(level, self.pins.sck.input, time, BY);
        let known = finding.is_none();
        if let Some(finding) = finding {
            cx.report(finding);
        }
        known
    }

    /// Drive MISO as the selection and the direction say. DS14216 rev 5
    /// table 136 has it released 9 to 16 ns after NSS. The model does that at
    /// the edge of HCLK that sees NSS.
    fn miso_drive(&mut self, cx: &mut BusCx) {
        let drive = if !self.sends() || !self.target.is_selected {
            Drive::HighZ
        } else if self.is_ti() {
            self.ti_miso()
        } else if !self.target.in_frame() && self.cfg2 & CPHA == 0 {
            // The first bit of the next frame is there before its first edge.
            if self.is_complete() { self.target.miso } else { self.bit(self.next_out(), 0) }
        } else {
            self.target.miso
        };
        if drive != self.target.driven {
            self.target.driven = drive;
            cx.drive(self.out_pin().driver, drive);
        }
    }

    /// Bit `index` of `frame`, as it goes out.
    pub(super) fn bit(&self, frame: Frame, index: u32) -> Drive {
        let shift = self.shift(index, frame.bits);
        match frame.out {
            None => Drive::Unknown,
            Some(out) if out >> shift & 1 != 0 => Drive::High,
            Some(_) => Drive::Low,
        }
    }

    /// Whether a frame of data that begins now is an underrun, or goes on with
    /// one.
    fn underruns(&self) -> bool {
        self.sends() && (self.flags & UDR != 0 || self.tx.is_empty())
    }

    /// The frame that a target sends if it begins now.
    fn next_out(&self) -> Frame {
        let bits = self.bits();
        let out = if self.is_crc_next() {
            return self.crc_frame();
        } else if !self.underruns() {
            self.tx.front().copied()
        } else if self.cfg1 & UDRCFG == 0 {
            self.target.has_sent_dummy.then_some(self.udrdr)
        } else if self.cfg2 & COMM == 0b01 << 17 {
            // Section 68.8.3: "all zeros pattern is repeated".
            Some(0)
        } else {
            self.target.last
        };
        Frame { out, bits }
    }

    /// An edge of SCK, to `high`, at `time`.
    fn edge(&mut self, time: Time, high: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.is_ti() {
            return self.ti_edge(time, high, cx);
        }
        let leading = high != (self.cfg2 & CPOL != 0);
        if self.target.edges == 0 {
            self.frame_start(time, leading, cx)?;
        }
        self.target.edges += 1;
        let (frame, cpha) = (self.target.frame, self.cfg2 & CPHA != 0);
        let index = (self.target.edges - 1) / 2;
        if leading && index == frame.bits - 1 {
            self.speed_check(time, cx)?;
        }
        if leading != cpha {
            self.capture(index, time, cx);
        } else {
            let next = if cpha { index } else { index + 1 };
            if next < frame.bits {
                self.target.miso = self.bit(frame, next);
            }
        }
        if self.target.edges == 2 * frame.bits {
            self.target.edges = 0;
        }
        Ok(())
    }

    /// The first edge of a frame.
    pub(super) fn frame_start(
        &mut self,
        time: Time,
        leading: bool,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        if !leading {
            // Section 68.4.11: "The SCK signal must be settled to the idle
            // state level corresponding to the selected polarity, before the
            // SPI slave is selected by NSS".
            return refused("a frame to an SPI target that starts with SCK off its idle level");
        }
        if self.is_complete() {
            return refused("an SCK that goes on after the TSIZE frames of an SPI target");
        }
        let frame = self.next_out();
        if self.is_crc_next() {
            self.in_crc = true;
        } else {
            self.count_begun();
            if self.underruns() {
                self.flags |= UDR;
                self.target.has_sent_dummy = true;
            } else if self.sends() {
                self.tx.pop_front();
                self.target.has_sent_dummy = false;
            }
        }
        self.shifting = true;
        self.target.miso = self.bit(frame, 0);
        self.target.frame = frame;
        self.target.received = 0;
        self.target.first_edge = time;
        self.target.is_timed = !cx.shared::<Shared>().oscillators_stopped;
        Ok(())
    }

    /// Take a bit in, and with the last the frame.
    pub(super) fn capture(&mut self, index: u32, time: Time, cx: &mut BusCx) {
        let frame = self.target.frame;
        if self.receives() {
            let input = self.in_pin().input;
            let level = cx.nets.level_at(input, time);
            if let Some(finding) = Finding::unclear_input(level, input, time, BY) {
                cx.report(finding);
            }
            let bit = u32::from(level == Level::High);
            self.target.received |= bit << self.shift(index, frame.bits);
        }
        if index == frame.bits - 1 {
            let received = self.receives().then_some(self.target.received);
            self.target.last = received;
            self.frame_end(frame, received, cx);
            self.shifting = false;
        }
    }

    /// Check the frequency of SCK over a frame, whose last leading edge is at
    /// `time`, against what the model can follow and [`fastest`].
    pub(super) fn speed_check(&self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let periods = u64::from(self.target.frame.bits - 1);
        if !self.target.is_timed {
            // Section 68.4.15: in Stop mode, "all the data flow between the SPI
            // interface and associated FIFOs is handled by an external SCK".
            let taken = u128::from((time - self.target.first_edge).as_ps());
            let most = u128::from(fastest(supply::vdd(cx), u5::line(cx))) * taken;
            if self.sends() && u128::from(periods) * 1_000_000_000_000 > most {
                cx.report(Finding::clock_frequency(self.pins.sck.input, time, BY));
            }
            return Ok(());
        }
        // What the pins did took less than a cycle more or less.
        let cycle = |time| cx.clock.edge_at_or_after(time);
        let taken = cycle(time) - cycle(self.target.first_edge);
        if taken < 4 * periods {
            return refused(
                "an SPI target with an SCK faster than a quarter of the clock it runs on",
            );
        }
        if self.sends()
            && periods * cx.clock.hz() > fastest(supply::vdd(cx), u5::line(cx)) * (taken + 1)
        {
            cx.report(Finding::clock_frequency(self.pins.sck.input, time, BY));
        }
        Ok(())
    }
}

/// The fastest SCK of a target that sends, in voltage range 1: DS14216 rev 5
/// table 136, DS13086 rev 10 table 150 and DS13633 rev 3 table 149. It is 25 or
/// 25.5 MHz below 2.7 V on some pins, which the model does not tell apart. One
/// that only receives can have a faster one than HCLK / 4.
pub(super) fn fastest(vdd: Option<i64>, line: Line) -> u64 {
    match (vdd, line) {
        (Some(..VDD_2V7), Line::U545 | Line::U595) => 37_000_000,
        (_, Line::U545 | Line::U595) => 35_500_000,
        (Some(..VDD_2V7), Line::U585) => 41_500_000,
        (_, Line::U585) => 38_500_000,
    }
}

/// Whether a level is high or low.
fn is_plain(level: Level) -> bool {
    matches!(level, Level::High | Level::Low)
}
