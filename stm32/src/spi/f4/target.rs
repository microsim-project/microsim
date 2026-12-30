//! The SPI as a target: section 27.3 of the PY32F030 Reference Manual V1.6 and
//! table 5-35 of the PY32F030 Datasheet V1.8.
//!
//! A target is selected while its internal NSS is low: SSI with SSM, the NSS
//! pin without (section 27.3.5). It follows SCK, MOSI and NSS as the GPIO
//! passes them on, at edges of HCLK, and sees nothing while it is not selected.
//!
//! The first edge of SCK moves a frame from TXFIFO to the shift register and
//! sets BSY. The edge that captures the last bit puts the received frame in
//! RXFIFO and clears BSY. A frame for which TXFIFO has nothing puts a level
//! nobody knows on MISO, as "there is no underflow error signal" (section
//! 27.3.9.2). That is a finding only if the controller reads it. With CPHA
//! clear MISO has the first bit of TXFIFO between frames, and with CPHA set the
//! last bit of the frame before.
//!
//! MISO changes at the edge of HCLK that sees SCK or NSS change, so within a
//! period of PCLK, as note 2 of table 5-35 has it. It is released two periods
//! of PCLK after NSS rises, the least tdis(SO).
//!
//! On an STM32F411RET6, an NSS that rises in the middle of a frame has MISO
//! released at once. What has come in of the frame is lost, without RXNE. BSY
//! stays set, and the next frame that NSS selects the target for starts at its
//! first bit. It has the data of the one that was cut short, unless firmware
//! has written new data to the Tx buffer since.
// TODO: measure on hardware what the CRC has after such a frame, and whether SSI
// does the same. Both are faults.
//!
//! With RXONLY, and with BIDIMODE and without BIDIOE, a target does not drive
//! MISO, and with BIDIMODE it receives on MISO (section 27.4.1, BIDIOE).
//!
//! These are findings: an SCK that is not at a known level while the target is
//! selected, a frame whose SCK is faster than fPCLK / 4, or as fast without
//! SLVFM (section 27.4.2), or on the PY32F002B-C faster than fPCLK / 8, and an
//! NSS that falls less than tsu(NSS) before SCK or rises less than th(NSS)
//! after it. As the GPIO passes edges on up to a period of HCLK late, each is
//! reported only if it is certain.
// TODO: check on hardware when a target takes a frame from TXFIFO, what MISO
// has between frames, when BSY clears with CPHA set, where the model has it low
// for half a period of SCK and section 27.3.10.3 has "at least one SPI clock
// cycle", and what a frame that NSS cuts short, or an SCK that runs in Stop
// mode, does. The model faults on the last two.
// Not checked: tsu(SI) and th(SI), for the reason that `super` gives.

use std::ops::Bound;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Change, Drive, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::{BIDIMODE, CPHA, CPOL, CRCEN, LSBFIRST, MSTR, Regs, SLVFM, SPE, SSI, SSM};

/// What reads of the inputs are reported as.
const BY: &str = "an SPI target";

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
    edges: u32,
    first_edge: Time,
    last_edge: Option<Time>,
    /// The frame that goes out, and the bits that have come in.
    out: Option<u16>,
    received: u16,
    /// It has sent a frame since SPE was set.
    has_sent: bool,
    /// It has sent a frame since SPE was set and then had nothing to send.
    ran_dry: bool,
    /// What MISO has during a frame, and with CPHA after it.
    miso: Drive,
    /// NSS rose in the middle of a frame, and none has started since, and what
    /// was going out then.
    pub(super) cut: bool,
    again: Option<u16>,
    /// What the target drives MISO with.
    driven: Drive,
    /// The cycle at which MISO is released, after NSS rose.
    release: Option<u64>,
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
        has_sent: false,
        ran_dry: false,
        miso: Drive::Unknown,
        cut: false,
        again: None,
        driven: Drive::HighZ,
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
        let changed = [pins.sck_in, pins.nss_in].map(|net| cx.changed(net));
        let release = release.map(|cycle| cx.until(cycle));
        first(changed.into_iter().chain([cx.written()]).chain(release)).await;
    }
}

impl Regs {
    pub(super) fn is_target(&self) -> bool {
        self.cr1 & MSTR == 0 && (self.cr1 & SPE != 0 || self.stopping)
    }

    /// Whether the last bit of the target's frame is still to come, which is
    /// what BSY says.
    pub(super) fn target_busy(&self) -> bool {
        // Without CPHA the last edge only ends the last bit.
        let last = 2 * self.bits() - u32::from(self.cr1 & CPHA == 0);
        (1..last).contains(&self.target.edges)
    }

    /// Start as a target, or stop.
    ///
    /// An SCK that ran with CRCEN before SPE has disturbed the STM32F4's CRC.
    pub(super) fn target_switch(&mut self, cx: &mut BusCx) {
        let sck = cx.nets.level(self.pins.sck_in);
        if self.traits.has_f4_crc && self.is_target() && self.cr1 & CRCEN != 0 {
            let since = (Bound::Excluded(self.crc.watched), Bound::Included(cx.time()));
            let mut changes = cx.nets.changes_in(self.pins.sck_in, since);
            self.crc.disturbed |= changes.any(|change| is_edge(&change));
        }
        self.crc.watched = cx.time();
        self.target = Target { seen: cx.time(), sck, ..Target::IDLE };
        cx.drive(self.pins.miso, Drive::HighZ);
    }

    /// Whether the internal NSS is low. A floating NSS pin, or one at a level
    /// nobody knows, is a finding, and selects nothing if it is allowed.
    fn selected(&mut self, cx: &mut BusCx) -> bool {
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
            let Target { seen, sck, driven, has_sent, cut, again, .. } = self.target;
            self.target = Target {
                selected,
                nss_fell,
                seen,
                sck,
                driven,
                has_sent,
                cut,
                again,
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
            if self.known_sck(to, time, cx) && is_plain(from) {
                self.edge(time, to == Level::High, cx)?;
                if self.stopping && !self.target_busy() {
                    self.switch(false, cx);
                    return Ok(());
                }
            }
        }
        if !selected && self.target.selected {
            self.deselect(now, cx)?;
        }
        if self.target.release.is_some_and(|cycle| cx.cycle >= cycle) {
            self.target.release = None;
        }
        self.miso_drive(cx);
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
            if !self.traits.nss_ends_frame || self.cr1 & SSM != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "an SPI target deselected in the middle of a frame",
                });
            }
            if self.cr1 & CRCEN != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "an SPI target deselected in the middle of a frame with CRCEN set",
                });
            }
            (self.target.cut, self.target.again) = (true, self.target.out);
        }
        if let (Some(_), Some(last)) = (self.target.nss_fell, self.target.last_edge)
            && cycles(last, now, cx) < 2 * self.pclk
        {
            // Table 5-35, th(NSS): 2 Tpclk + 10 ns.
            cx.report(Finding::hold_time(self.pins.nss_in, now, BY));
        }
        self.target.selected = false;
        self.target.edges = 0;
        // Table 5-35 has 2 to 4 Tpclk, and 5 ns, for tdis(SO).
        self.target.release = Some(cx.cycle + self.traits.miso_release * self.pclk);
        Ok(())
    }

    /// Drive MISO as the selection and the direction say.
    fn miso_drive(&mut self, cx: &mut BusCx) {
        let target = &self.target;
        let drive = match (target.selected, target.release) {
            _ if !self.sends() => Drive::HighZ,
            (false, None) => Drive::HighZ,
            (false, Some(_)) => target.driven,
            (true, _) if target.edges == 0 && self.cr1 & CPHA == 0 => self.first_out(),
            (true, _) => target.miso,
        };
        if drive != self.target.driven {
            self.target.driven = drive;
            cx.drive(self.pins.miso, drive);
        }
    }

    /// The first bit of the next frame in TXFIFO.
    fn first_out(&self) -> Drive {
        if self.tx.is_empty() && self.crc_waits() {
            return self.bit(Some(self.crc.sent), 0);
        }
        let mut bytes = self.tx.iter().copied();
        let low = bytes.next();
        let high = if self.frame_bytes() == 2 { bytes.next() } else { Some(0) };
        match (low, high) {
            (Some(low), Some(high)) => self.bit(Some(u16::from_le_bytes([low, high])), 0),
            _ => self.bit(self.target.again, 0),
        }
    }

    /// Bit `index` of the frame `out`, in the order that LSBFIRST gives.
    fn bit(&self, out: Option<u16>, index: u32) -> Drive {
        let shift = self.shift(index);
        out.map_or(
            Drive::Unknown,
            |out| if out >> shift & 1 != 0 { Drive::High } else { Drive::Low },
        )
    }

    /// Where in a frame the bit is that goes over the line as number `index`.
    fn shift(&self, index: u32) -> u32 {
        if self.cr1 & LSBFIRST != 0 { index } else { self.bits() - 1 - index }
    }

    /// An edge of SCK, to `high`, at `time`.
    fn edge(&mut self, time: Time, high: bool, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let leading = high != (self.cr1 & CPOL != 0);
        if self.target.edges == 0 {
            self.frame_start(time, leading, cx)?;
        }
        self.target.last_edge = Some(time);
        self.target.edges += 1;
        let (bits, cpha) = (self.bits(), self.cr1 & CPHA != 0);
        let index = (self.target.edges - 1) / 2;
        if leading && index == bits - 1 {
            self.speed_check(time, cx)?;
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
            self.target.ran_dry |= self.target.has_sent && !self.has_out();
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
            // Section 27.3.8: "The SCK signal must be settled at an idle state
            // level corresponding to the selected polarity before the SPI slave
            // is enabled."
            return Err(PeripheralFault::Unmodelled {
                what: "a frame to an SPI target that starts with SCK away from its idle level",
            });
        }
        if let Some(fell) = self.target.nss_fell.filter(|_| self.target.last_edge.is_none())
            && cycles(fell, time, cx) < self.traits.nss_setup * self.pclk
        {
            // Table 5-35, tsu(NSS): 4 Tpclk. 2 in table 5-39 of the PY32F040
            // Datasheet V1.1.
            cx.report(Finding::setup_time(self.pins.nss_in, time, BY));
        }
        if self.crc.disturbed {
            // RM0383 rev 4 section 20.3.6: "the CRC is sensitive to the SCK
            // slave input clock as soon as CRCEN is set, and this, whatever the
            // value of the SPE bit", and "even if a high level is applied on
            // the NSS pin".
            return Err(PeripheralFault::Unmodelled {
                what: "a frame to an SPI target whose CRC counts an SCK that ran while the \
                       target was not selected or not enabled",
            });
        }
        let sends = self.sends() && self.has_out();
        let cpha = self.cr1 & CPHA != 0;
        if sends && self.traits.has_an1034 && self.target.has_sent {
            let by = "an SPI target that sends a frame without SPE toggled since the last";
            cx.report(Finding::erratum(cx.time(), by));
        }
        if sends && self.traits.has_an1065 && !cpha && self.target.ran_dry {
            let by = "an SPI target with CPHA clear that sends again without SPE toggled";
            cx.report(Finding::erratum(cx.time(), by));
        }
        self.target.has_sent |= sends;
        self.crc.in_frame = false;
        let again = self.target.again.take();
        self.target.cut = false;
        self.target.out = if sends || !self.sends() { self.next_frame() } else { again };
        if !cpha {
            // It has been there since before the edge.
            self.target.miso = self.bit(self.target.out, 0);
        }
        self.target.received = 0;
        self.target.first_edge = time;
        Ok(())
    }

    /// Take a bit in, and with the last the frame.
    fn capture(&mut self, index: u32, time: Time, cx: &mut BusCx) {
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
    /// `time`, against SLVFM (section 27.4.2).
    fn speed_check(&self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let taken = cycles(self.target.first_edge, time, cx);
        // At the limit, which is fPCLK / 4 on a chip with SLVFM.
        let (divider, inclusive) = self.traits.target_limit;
        let limit = u64::from(self.bits() - 1) * divider * self.pclk;
        let fast = self.cr2 & SLVFM != 0;
        let periods = u64::from(self.bits() - 1);
        // Certain, though `taken` is up to a cycle short.
        let too_fast = self.traits.target_fastest.is_some_and(|fastest| {
            periods * cx.clock.hz() > fastest(self.conditions(cx)) * (taken + 1)
        });
        if too_fast || taken < limit || (taken == limit && !fast && !inclusive) {
            cx.report(Finding::clock_frequency(self.pins.sck_in, time, BY));
        }
        if fast && taken > limit + 1 {
            // "When the speed of SPI clock is less than pclk/4, this register
            // bit must not be set."
            return Err(PeripheralFault::Unmodelled {
                what: "slave fast mode (SPI_CR2 SLVFM) with an SCK slower than fPCLK / 4",
            });
        }
        Ok(())
    }
}

/// Whether a level is high or low.
fn is_plain(level: Level) -> bool {
    matches!(level, Level::High | Level::Low)
}

/// Whether a change goes from high to low or back.
fn is_edge(change: &Change) -> bool {
    is_plain(change.from) && is_plain(change.to)
}

/// The cycles of HCLK from `from` to `to`. What the pins did took less than one
/// more or less.
fn cycles(from: Time, to: Time, cx: &BusCx) -> u64 {
    cx.clock.edge_at_or_after(to) - cx.clock.edge_at_or_after(from)
}
