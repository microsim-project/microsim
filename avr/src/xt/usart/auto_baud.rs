//! The auto-baud modes of the receiver. DS40002204A section 24.3.3.2.5.
//!
//! Frames come in as in normal mode, until the line is low for eleven bits:
//! that is a break, which the next rising edge ends. After it, the sync field
//! sets BAUD: the cycles from the falling edge of its start bit to the fourth
//! falling edge after that, which are eight bits, are twice the new setting.
//!
//! In GENAUTO mode any sync field will do whose setting there is. In LINAUTO
//! mode its falling edges have to be two bits apart at the setting before it,
//! within a window.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::{Cx, Wait};
use microsim_core::sim::{Time, first};

use super::{
    Erratum, INCONSISTENT, LEAST_BAUD, LINAUTO, Line, RXMODE, Reception, Regs, START_CYCLES,
    SYNCHRONISER_CYCLES,
};

/// The bits that a break is low for, by section 24.5.5: "The break detector has
/// a fixed threshold of 11 bits low for a break to be detected".
const BREAK_BITS: u64 = 11;

/// The bits of the sync field that are measured, its start bit included.
const SYNC_BITS: u64 = 8;

/// What the auto-baud modes keep.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct State {
    /// ISFIF and BDF.
    pub(super) is_inconsistent: bool,
    pub(super) is_detected: bool,
    /// WFB: the next low stretch of the line is a break.
    pub(super) takes_any_break: bool,
    /// Nothing is received since a sync field was inconsistent.
    pub(super) is_deaf: bool,
    /// The receiver is idle after that, and only a break ends it.
    pub(super) needs_break: bool,
    /// The next frame has the protected identifier of a LIN frame.
    pub(super) identifies: bool,
}

/// What the line did while it was waited for.
enum Edge {
    /// The first edge to the level came at this time.
    At(Time),
    /// None came in time.
    Late,
    /// The receiver is off.
    Off,
}

/// Look at what comes in with the start bit of `reception`. Whether it is a
/// frame, which is then still to be taken, and not a break.
pub(super) async fn is_frame(cx: &Cx<Regs>, reception: &Reception) -> bool {
    // The line has to be low at the last sample of the break too.
    let last = reception.start + BREAK_BITS * reception.bit - 1;
    let limit = cx.regs(|regs| regs.cycle_of(last)) - SYNCHRONISER_CYCLES;
    match edge_next(cx, reception.line, reception.fell, true, Some(limit)).await {
        Edge::At(_) => true,
        Edge::Late => {
            synchronise(cx, reception.line, reception.fell).await;
            false
        }
        Edge::Off => false,
    }
}

/// Look at a line that is still low after a frame, as a break can begin within
/// one.
pub(super) async fn rest_take(cx: &Cx<Regs>, reception: &Reception) {
    let line = reception.line;
    let fell = cx.access(|regs, bus| {
        let is_low = regs.is_auto_baud() && line.now(bus.nets) == Ok(false);
        regs.receiving |= is_low && regs.is_on(super::RXEN);
        is_low.then(|| line.began(bus.nets, bus.time()))
    });
    let Some(fell) = fell else { return };
    let edge = cycle_at(cx, fell);
    let start = cx.regs(|regs| regs.tick_from(edge + SYNCHRONISER_CYCLES + 1));
    if is_frame(cx, &Reception { fell, start, ..*reception }).await {
        cx.access(Regs::reception_end);
    }
}

/// Take the sync field after the break that began at `fell`.
pub(super) async fn synchronise(cx: &Cx<Regs>, line: Line, fell: Time) {
    let Some(baud) = setting_measure(cx, line, fell).await else { return };
    // It is known once the edge is through the synchroniser.
    let cycle = cx.now() + SYNCHRONISER_CYCLES + 1;
    while cx.now() < cycle {
        first([cx.until(cycle), cx.written()]).await;
        if !cx.regs(|regs| regs.receiving) {
            return;
        }
    }
    cx.access(|regs, bus| regs.setting_take(baud, bus));
}

/// The setting of BAUD by the sync field after the break that began at `fell`,
/// and 0 if the field is inconsistent. None if the receiver went off.
async fn setting_measure(cx: &Cx<Regs>, line: Line, fell: Time) -> Option<u64> {
    let mut fell = fell;
    loop {
        let rose = edge_wait(cx, line, fell, true).await?;
        let start = edge_wait(cx, line, rose, false).await?;
        match cx.regs(|regs| regs.sync_window()) {
            None => return setting_of_any(cx, line, start).await,
            Some(window) => match setting_in(cx, line, start, window).await? {
                Field::Setting(baud) => return Some(baud),
                Field::Break(at) => fell = at,
            },
        }
    }
}

/// What came after a break in LINAUTO mode.
enum Field {
    /// A sync field with this setting, or an inconsistent one with 0.
    Setting(u64),
    /// Another break, which began at this time.
    Break(Time),
}

/// The cycle of the edge of the clock that sees what happened at `time`.
fn cycle_at(cx: &Cx<Regs>, time: Time) -> u64 {
    cx.nets(|_, clock| clock.edge_at_or_after(time))
}

/// Measure a sync field that began at `start`, in GENAUTO mode.
async fn setting_of_any(cx: &Cx<Regs>, line: Line, start: Time) -> Option<u64> {
    let mut time = start;
    for _ in 0..SYNC_BITS / 2 {
        time = edge_wait(cx, line, time, true).await?;
        time = edge_wait(cx, line, time, false).await?;
    }
    Some((cycle_at(cx, time) - cycle_at(cx, start)) / 2)
}

/// Measure a sync field that began at `start`, in LINAUTO mode, whose bits have
/// to be in `window`.
async fn setting_in(cx: &Cx<Regs>, line: Line, start: Time, window: Window) -> Option<Field> {
    let first_cycle = cycle_at(cx, start);
    // The last falling edge, and the last edge.
    let (mut fell, mut last, mut time) = (first_cycle, first_cycle, start);
    let mut measured = 0;
    for bit in 1..=SYNC_BITS + 1 {
        let is_low = bit % 2 == 1;
        let limit = if is_low {
            Some(last + cx.regs(|regs| BREAK_BITS * 16 * u64::from(regs.baud) / 64))
        } else {
            (!window.is_of_bits).then_some(fell + window.cycles.1 + 1)
        };
        let before = time;
        match edge_next(cx, line, time, is_low, limit).await {
            Edge::At(at) => time = at,
            Edge::Late if is_low => return Some(Field::Break(before)),
            Edge::Late => return Some(Field::Setting(0)),
            Edge::Off => return None,
        }
        let now = cycle_at(cx, time);
        let (least, most) = window.cycles;
        let is_right = if window.is_of_bits {
            (least..=most).contains(&(now - last))
        } else if is_low {
            // The last bit has no end that is measured.
            now - fell <= most || bit > SYNC_BITS
        } else {
            (least..=most).contains(&(now - fell))
        };
        if !is_right {
            return Some(Field::Setting(0));
        }
        last = now;
        if !is_low {
            fell = now;
        }
        if bit == SYNC_BITS {
            measured = (now - first_cycle) / 2;
        }
    }
    Some(Field::Setting(measured))
}

/// Wait for the first edge of `line` after `after`, a rising one if `high`.
/// None if the receiver went off.
async fn edge_wait(cx: &Cx<Regs>, line: Line, after: Time, high: bool) -> Option<Time> {
    match edge_next(cx, line, after, high, None).await {
        Edge::At(time) => Some(time),
        Edge::Late | Edge::Off => None,
    }
}

/// Wait for the first edge of `line` after `after`, a rising one if `high`, up
/// to the cycle `limit`, if there is one.
async fn edge_next(cx: &Cx<Regs>, line: Line, after: Time, high: bool, limit: Option<u64>) -> Edge {
    loop {
        let (edge, is_on) =
            cx.access(|regs, bus| (line.edge_after(after, false, high, bus), regs.receiving));
        if !is_on {
            return Edge::Off;
        }
        let end = limit.map(|limit| cx.nets(|_, clock| clock.time_of_edge(limit)));
        match edge {
            Some(at) if end.is_none_or(|end| at < end) => return Edge::At(at),
            Some(_) => return Edge::Late,
            None if limit.is_some_and(|limit| cx.now() >= limit) => return Edge::Late,
            None => {}
        }
        let mut waits: Vec<Wait<_>> = vec![cx.changed(line.net()), cx.written()];
        waits.extend(limit.map(|limit| cx.until(limit)));
        first(waits).await;
    }
}

/// How far apart the edges of a sync field may be in LINAUTO mode.
#[derive(Clone, Copy, Debug)]
pub(super) struct Window {
    /// Each bit is measured, and not each two bits from one falling edge to the
    /// next.
    is_of_bits: bool,
    /// The fewest and the most cycles.
    cycles: (u64, u64),
}

impl Regs {
    /// Whether RXMODE is an auto-baud mode.
    pub(super) fn is_auto_baud(&self) -> bool {
        self.ctrlb & RXMODE >= super::GENAUTO
    }

    fn is_lin(&self) -> bool {
        self.ctrlb & RXMODE == LINAUTO
    }

    /// The window of the sync field, which GENAUTO mode does not have.
    ///
    /// Section 24.5.7 has "every two bits" within 32 ± 6 samples, and ABW of
    /// the chips that have it chooses others: DS40002234B section 24.5.11. With
    /// [`Erratum::UsartSyncField`] it is each bit, "within ±15%".
    fn sync_window(&self) -> Option<Window> {
        if !self.is_lin() {
            return None;
        }
        let baud = u64::from(self.baud);
        if self.errata.has(Erratum::UsartSyncField) {
            // 16 samples of BAUD / 64 cycles.
            let cycles = ((baud * 85).div_ceil(400), baud * 115 / 400);
            return Some(Window { is_of_bits: true, cycles });
        }
        let samples = [6, 5, 7, 8][usize::from(self.others[super::CTRLD_COPY] >> 6)];
        let cycles = ((baud * (32 - samples)).div_ceil(64), baud * (32 + samples) / 64);
        Some(Window { is_of_bits: false, cycles })
    }

    /// A sync field has come in that gives the setting `baud`, which is 0 if it
    /// is inconsistent.
    fn setting_take(&mut self, baud: u64, cx: &mut BusCx) {
        self.reception_end(cx);
        let Some(baud) = u16::try_from(baud).ok().filter(|&baud| baud >= LEAST_BAUD) else {
            if !self.auto.is_inconsistent {
                self.raised[INCONSISTENT] = cx.cycle;
            }
            (self.auto.is_inconsistent, self.auto.is_deaf) = (true, true);
            return;
        };
        if baud != self.baud {
            if self.is_sending() {
                cx.fault(PeripheralFault::Undefined {
                    what: "a sync field that changes the baud rate while a frame is sent \
                           (USART.BAUD)",
                });
            }
            self.baud = baud;
            self.origin = cx.cycle + START_CYCLES;
        }
        self.auto.is_detected = true;
        self.auto.needs_break = false;
        self.auto.identifies = self.is_lin();
    }

    /// What a frame is in LINAUTO mode, whose bits, from the start bit on,
    /// `bit` gives: section 24.3.4.1 and DS40002234B section 24.5.2. Bit 8 says
    /// whether it is in the response. Only the identifier has parity, which
    /// is its bits 6 and 7.
    pub(super) fn lin_frame(&mut self, frame: &mut crate::frame::Received, has_parity: bool) {
        if !self.is_lin() {
            return;
        }
        let is_identifier = std::mem::take(&mut self.auto.identifies);
        let bit = |n: u16| frame.data >> n & 1;
        let parity = [bit(0) ^ bit(1) ^ bit(2) ^ bit(4), 1 ^ bit(1) ^ bit(3) ^ bit(4) ^ bit(5)];
        frame.parity_error = has_parity && is_identifier && parity != [bit(6), bit(7)];
        frame.data = frame.data & 0xFF | u16::from(!is_identifier) << 8;
    }

    /// Have the next low stretch be a break, as WFB says.
    pub(super) fn any_break_take(&mut self) -> Result<(), PeripheralFault> {
        if self.ctrlb & RXMODE != super::GENAUTO {
            // "The WFB functionality of the Generic Auto-Baud mode is not
            // compatible with the LIN Constrained Auto-Baud mode."
            return Err(PeripheralFault::Undefined {
                what: "a wait for a break other than in generic auto-baud mode (USART.STATUS.WFB)",
            });
        }
        if !self.is_on(super::RXEN) || self.receiving || self.auto.is_deaf {
            return Err(PeripheralFault::Unmodelled {
                what: "a wait for a break while the receiver is off or at work (USART.STATUS.WFB)",
            });
        }
        self.auto.takes_any_break = true;
        Ok(())
    }

    /// Clear the flags that `value` has set. "Writing a '1' to this bit will
    /// clear the flag and bring the USART back to Idle state": section 24.5.5.
    /// With [`Erratum::UsartDeafAfterSync`] it stays deaf.
    pub(super) fn auto_clear(&mut self, value: u8, cx: &BusCx) {
        if value & super::BDF != 0 {
            self.auto.is_detected = false;
        }
        if value & super::ISFIF != 0 && std::mem::take(&mut self.auto.is_inconsistent) {
            let stays = self.auto.is_deaf && self.errata.has(Erratum::UsartDeafAfterSync);
            if self.auto.is_deaf && !stays {
                (self.auto.is_deaf, self.auto.needs_break) = (false, true);
                self.look_from_now(cx);
            }
        }
    }
}

#[cfg(test)]
mod tests;
