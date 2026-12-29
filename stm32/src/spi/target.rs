//! The SPI as a target, in Motorola mode but for what the module `ti` has:
//! section 27.5 of RM0490 rev 6, table 62 of DS13867 rev 4
//! and table 72 of DS12232 rev 5.
//!
//! A target is selected while its internal NSS is low: SSI with SSM, the NSS
//! pin without (section 27.5.5). It follows SCK, MOSI and NSS as the GPIO
//! passes them on, at edges of HCLK, and sees nothing while it is not selected.
//!
//! The first edge of SCK moves a frame from TXFIFO to the shift register and
//! sets BSY. The edge that captures the last bit puts the received frame in
//! RXFIFO and clears BSY. A frame for which TXFIFO has nothing puts a level
//! nobody knows on MISO, as "there is no underflow error signal" (section
//! 27.5.9). That is a finding only if the controller reads it. With CPHA
//! clear MISO has the first bit of TXFIFO between frames, and with CPHA set the
//! last bit of the frame before.
//!
//! MISO changes, and is driven and released, at the edge of HCLK that sees SCK
//! or NSS change. The tables have it take up to 34 ns, for ta(SO).
//!
//! With RXONLY, and with BIDIMODE and without BIDIOE, a target does not drive
//! MISO, and with BIDIMODE it receives on MISO (section 27.9.1, BIDIOE).
//!
//! SPE may be cleared during the last frame that a target sends, which then
//! still ends: ES0568 rev 4 section 2.10.2 and ES0418 rev 6 section 2.14.2 have
//! firmware do so, "mandatorily before the end of the frame transfer", and then
//! wait for BSY to clear. The erratum itself is that BSY "may sporadically
//! remain high at the end of a data transfer in slave mode" otherwise. The
//! model never has it do so.
//!
//! These are findings: an SCK that is not at a known level while the target is
//! selected, a frame whose SCK is faster than fPCLK / 2 (section 27.2), and an
//! NSS that falls less than tsu(NSS) before SCK or rises less than th(NSS)
//! after it. As the GPIO passes edges on up to a period of HCLK late, each is
//! reported only if it is certain.
// TODO: check on hardware when a target takes a frame from TXFIFO, what MISO
// has between frames, when BSY clears with CPHA set, where the model has it low
// for half a period of SCK and section 27.5.10 has "at least one SPI clock
// cycle", and what a frame that NSS cuts short, or an SCK that runs in Stop
// mode, does. The model faults on the last two.
// Not checked: tsu(SI) and th(SI), for the reason that `super` gives, and that
// SCK is within the 22 and 23 MHz of the tables for a target that sends with
// VDD under 2.7 V, and the 8 MHz of table 72 in voltage range 2.

use std::ops::Bound;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Change, Drive, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::{BIDIMODE, CPHA, CPOL, LSBFIRST, MSTR, Regs, SPE, SSI, SSM};
use crate::Shared;

/// What reads of the inputs are reported as.
pub(super) const BY: &str = "an SPI target";

/// What a target keeps besides the registers.
#[derive(Clone)]
pub(super) struct Target {
    selected: bool,
    /// When NSS fell, without SSM.
    nss_fell: Option<Time>,
    /// The NSS pin when it was last looked at.
    nss: Option<Level>,
    /// Until when the changes of SCK are taken, and its level then.
    seen: Time,
    sck: Level,
    /// The edges of the frame that is under way, and when its first and the
    /// latest came.
    pub(super) edges: u32,
    first_edge: Time,
    last_edge: Option<Time>,
    /// The frame that goes out, and the bits that have come in.
    pub(super) out: Option<u16>,
    received: u16,
    /// What MISO has during a frame, and with CPHA after it.
    pub(super) miso: Drive,
    /// What the target drives MISO with.
    driven: Drive,
    /// In TI mode, NSS was high as SCK last sampled, so that a frame follows.
    pub(super) pulsed: bool,
    /// In TI mode, the cycle at which MISO is released after the last frame.
    pub(super) release: Option<u64>,
}

impl Target {
    pub(super) const IDLE: Target = Target {
        selected: false,
        nss_fell: None,
        nss: None,
        seen: Time::ZERO,
        sck: Level::Floating,
        edges: 0,
        first_edge: Time::ZERO,
        last_edge: None,
        out: None,
        received: 0,
        miso: Drive::Unknown,
        driven: Drive::HighZ,
        pulsed: false,
        release: None,
    };

    /// Whether an edge of a frame is still to come.
    pub(super) fn in_frame(&self) -> bool {
        self.edges != 0
    }
}

/// Follow the pins until SPE or MSTR changes.
pub(super) async fn follow(cx: &Cx<Regs>) {
    let enabled = cx.regs(|regs| regs.enabled);
    while cx.regs(|regs| regs.enabled == enabled) {
        cx.access(|regs, bus| {
            if let Err(fault) = regs.noting(bus, Regs::catch_up) {
                bus.fault(fault);
            }
            regs.drive_requests(bus);
        });
        let (pins, release) = cx.regs(|regs| (regs.pins, regs.target.release));
        let release = release.map(|cycle| cx.until(cycle));
        let [sck, nss] = [pins.sck_in, pins.nss_in].map(|net| cx.changed(net));
        first([sck, nss, cx.written()].into_iter().chain(release)).await;
    }
}

impl Regs {
    /// Whether the SPI is a target, with SPE or at the end of its last frame.
    pub(super) fn is_target(&self) -> bool {
        self.cr1 & MSTR == 0 && (self.cr1 & SPE != 0 || self.stopping)
    }

    /// Whether the last bit of the target's frame is still to come, which is
    /// what BSY says.
    pub(super) fn target_busy(&self) -> bool {
        if self.ti() {
            return self.target.in_frame();
        }
        // Without CPHA the last edge only ends the last bit.
        let last = 2 * self.bits() - u32::from(self.cr1 & CPHA == 0);
        (1..last).contains(&self.target.edges)
    }

    /// Start as a target, or stop.
    pub(super) fn target_switch(&mut self, cx: &mut BusCx) {
        let sck = cx.nets.level(self.pins.sck_in);
        self.target = Target { seen: cx.time(), sck, ..Target::IDLE };
        cx.drive(self.pins.miso, Drive::HighZ);
    }

    /// Whether the internal NSS is low. A floating NSS pin, or one at a level
    /// nobody knows, is a finding, and selects nothing if it is allowed.
    fn selected(&mut self, cx: &mut BusCx) -> bool {
        if self.ti() {
            // NSS says when a frame starts instead.
            return true;
        }
        if self.cr1 & SSM != 0 {
            self.target.nss = None;
            return self.cr1 & SSI == 0;
        }
        let net = self.pins.nss_in;
        let level = cx.nets.level(net);
        if self.target.nss.replace(level) != Some(level)
            && let Some(finding) = Finding::unclear_input(level, net, cx.time(), BY)
        {
            cx.report(finding);
        }
        level == Level::Low
    }

    /// Take the changes of NSS and SCK up to now, and drive MISO.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let selected = self.selected(cx);
        if selected && !self.target.selected {
            let nss_fell = (self.cr1 & SSM == 0).then_some(now);
            let Target { seen, sck, driven, .. } = self.target;
            self.target = Target {
                selected,
                nss_fell,
                seen,
                sck,
                driven,
                nss: self.target.nss,
                ..Target::IDLE
            };
            self.known_sck(sck, now, cx);
        }
        let unseen = (Bound::Excluded(self.target.seen), Bound::Included(now));
        let mut changes: Vec<Change> = cx.nets.changes_in(self.pins.sck_in, unseen).collect();
        // SCK can change in the instant up to which it was already looked at.
        let (from, to) = (
            changes.last().map_or(self.target.sck, |change| change.to),
            cx.nets.level(self.pins.sck_in),
        );
        if from != to {
            changes.push(Change { time: now, from, to });
        }
        self.target.seen = now;
        for Change { time, from, to } in changes {
            self.target.sck = to;
            if !self.target.selected {
                continue;
            }
            if self.in_stop(time, cx) {
                return Err(PeripheralFault::Unmodelled {
                    what: "an SCK that runs in Stop mode while an SPI target is selected",
                });
            }
            let plain = |level| matches!(level, Level::High | Level::Low);
            if self.known_sck(to, time, cx) && plain(from) {
                self.edge(time, to == Level::High, cx)?;
            }
        }
        if !selected && self.target.selected {
            self.deselect(now, cx)?;
        }
        if self.target.release.is_some_and(|cycle| cx.cycle >= cycle) {
            self.target.release = None;
        }
        if self.stopping && !self.target.in_frame() {
            self.switch(false, cx);
        } else {
            self.miso_drive(cx);
        }
        Ok(())
    }

    /// Whether the chip was in Stop mode at `time`, or had its clock start
    /// again after it.
    fn in_stop(&self, time: Time, cx: &BusCx) -> bool {
        // The clock stops within a cycle, so the next but one is after Stop
        // mode.
        self.slept_at.is_some_and(|last| {
            time > cx.clock.time_of_edge(last)
                && (cx.cycle <= last + 1 || time < cx.clock.time_of_edge(last + 2))
        })
    }

    /// Whether SCK is high or low. If not, that is a finding.
    fn known_sck(&self, level: Level, time: Time, cx: &mut BusCx) -> bool {
        let finding = Finding::unclear_input(level, self.pins.sck_in, time, BY);
        let known = finding.is_none();
        if let Some(finding) = finding {
            cx.report(finding);
        }
        known
    }

    /// NSS rose, or SSI.
    fn deselect(&mut self, now: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.target_busy() {
            // Section 2.10.1 of ES0568 and 2.14.1 of ES0418 have BSY stay set
            // then.
            return Err(PeripheralFault::Unmodelled {
                what: "an SPI target deselected in the middle of a frame",
            });
        }
        if let (Some(_), Some(last)) = (self.target.nss_fell, self.target.last_edge)
            && cycles(last, now, cx) < 2 * self.pclk
        {
            // Tables 62 and 72, th(NSS): 2 TPCLK.
            cx.report(Finding::hold_time(self.pins.nss_in, now, BY));
        }
        self.target.selected = false;
        self.target.edges = 0;
        Ok(())
    }

    /// Drive MISO as the selection and the direction say.
    fn miso_drive(&mut self, cx: &mut BusCx) {
        let target = &self.target;
        let drive = if !target.selected || !self.sends() {
            Drive::HighZ
        } else if self.ti() {
            self.ti_miso()
        } else if target.edges == 0 && self.cr1 & CPHA == 0 {
            self.first_out()
        } else {
            target.miso
        };
        if drive != self.target.driven {
            self.target.driven = drive;
            cx.drive(self.pins.miso, drive);
        }
    }

    /// The first bit of the next frame in TXFIFO, or of the CRC once that is
    /// empty with CRCNEXT.
    fn first_out(&self) -> Drive {
        if self.tx.len() < self.frame_bytes() && self.crcnext() {
            return self.bit(Some(self.crc.sent), 0);
        }
        let mut bytes = self.tx.iter().copied();
        let low = bytes.next();
        let high = if self.frame_bytes() == 2 { bytes.next() } else { Some(0) };
        match (low, high) {
            (Some(low), Some(high)) => self.bit(Some(u16::from_le_bytes([low, high])), 0),
            _ => Drive::Unknown,
        }
    }

    /// Bit `index` of the frame `out`, in the order that LSBFIRST gives.
    pub(super) fn bit(&self, out: Option<u16>, index: u32) -> Drive {
        let shift = self.shift(index);
        out.map_or(
            Drive::Unknown,
            |out| if out >> shift & 1 != 0 { Drive::High } else { Drive::Low },
        )
    }

    /// Where in a frame the bit is that goes over the line as number `index`.
    fn shift(&self, index: u32) -> u32 {
        if self.format() & LSBFIRST != 0 { index } else { self.bits() - 1 - index }
    }

    /// An edge of SCK, to `high`, at `time`.
    fn edge(&mut self, time: Time, high: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.ti() {
            self.ti_edge(time, high, cx);
            return Ok(());
        }
        let leading = high != (self.cr1 & CPOL != 0);
        if self.target.edges == 0 {
            self.frame_start(time, leading, cx)?;
        }
        self.target.last_edge = Some(time);
        self.target.edges += 1;
        let (bits, cpha) = (self.bits(), self.cr1 & CPHA != 0);
        let index = (self.target.edges - 1) / 2;
        if leading && index == bits - 1 {
            self.speed_check(time, cx);
        }
        if leading != cpha {
            self.capture(index, time, cx);
        } else {
            let next = if cpha { index } else { index + 1 };
            if next < bits {
                self.target.miso = self.bit(self.target.out, next);
            }
        }
        if self.target.edges == 2 * bits {
            self.target.edges = 0;
        }
        Ok(())
    }

    /// The first edge of a frame.
    fn frame_start(
        &mut self,
        time: Time,
        leading: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if !leading {
            // Section 27.5.8: "The SCK signal must be settled at an idle state
            // level corresponding to the selected polarity before the SPI slave
            // is enabled."
            return Err(PeripheralFault::Unmodelled {
                what: "a frame to an SPI target that starts with SCK away from its idle level",
            });
        }
        if let Some(fell) = self.target.nss_fell.filter(|_| self.target.last_edge.is_none())
            && cycles(fell, time, cx) < 4 * self.pclk
        {
            // Tables 62 and 72, tsu(NSS): 4 TPCLK.
            cx.report(Finding::setup_time(self.pins.nss_in, time, BY));
        }
        self.start_shifting(time);
        if self.cr1 & CPHA == 0 {
            // It has been there since before the edge.
            self.target.miso = self.bit(self.target.out, 0);
        }
        Ok(())
    }

    /// Have a frame from TXFIFO, if it has one, go out from the edge at `time`,
    /// and another come in.
    pub(super) fn start_shifting(&mut self, time: Time) {
        self.target.out = if self.sends() { self.next_out() } else { None };
        self.target.received = 0;
        self.target.first_edge = time;
    }

    /// Take a bit in, and with the last the frame.
    pub(super) fn capture(&mut self, index: u32, time: Time, cx: &mut BusCx) {
        let Some(input) = self.target_input() else { return };
        let level = cx.nets.level_at(input, time);
        if let Some(finding) = Finding::unclear_input(level, input, time, BY) {
            cx.report(finding);
        }
        self.target.received |= u16::from(level == Level::High) << self.shift(index);
        if index == self.bits() - 1 {
            self.receive(self.target.received);
        }
    }

    /// What a target receives on: MOSI, MISO in half-duplex mode, and nothing
    /// while it sends there.
    fn target_input(&self) -> Option<NetId> {
        match (self.cr1 & BIDIMODE != 0, self.sends()) {
            (false, _) => Some(self.pins.mosi_in),
            (true, false) => Some(self.pins.miso_in),
            (true, true) => None,
        }
    }

    /// Check the frequency of SCK over a frame, whose last leading edge is at
    /// `time`: "Slave mode frequency up to fPCLK/2" (section 27.2), which is as
    /// fast as tables 62 and 72 allow at the fastest PCLK.
    ///
    /// On the STM32F3 the frequency is checked against DocID026415 rev 5 table
    /// 74 too (see [`Regs::sck_check`]).
    pub(super) fn speed_check(&self, time: Time, cx: &mut BusCx) {
        let taken = cycles(self.target.first_edge, time, cx);
        let periods = u64::from(self.bits() - 1);
        if taken < periods * 2 * self.pclk {
            cx.report(Finding::clock_frequency(self.pins.sck_in, time, BY));
        } else if let Some(hz) = (cx.shared::<Shared>().clocks.hclk() * periods).checked_div(taken)
            && let Err(fault) = self.sck_check(hz, BY, cx)
        {
            cx.fault(fault);
        }
    }
}

/// The cycles of HCLK from `from` to `to`. What the pins did took less than one
/// more or less.
fn cycles(from: Time, to: Time, cx: &BusCx) -> u64 {
    cx.clock.edge_at_or_after(to) - cx.clock.edge_at_or_after(from)
}
