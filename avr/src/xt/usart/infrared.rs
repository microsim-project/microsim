//! The infrared mode. DS40002204A section 24.3.3.2.7.
//!
//! TXD and RXD have the inverted light: a bit that is 0 is a low pulse at its
//! start, and a bit that is 1 none. With TXPL at 0xFF nothing is encoded or
//! decoded, and the frames are those of asynchronous mode.
//!
//! The receiver takes a pulse that is low for RXPL + 1 cycles, or any with RXPL
//! at 0, by its falling edge. The first is the start bit. A later one is of the
//! bit whose start is the nearest to it. So a low level that goes on over
//! several bits is a single pulse. A frame is there half a bit later than in
//! asynchronous mode. That, and where the pulses may be, is not documented but
//! is so in Microchip's simulator. It decodes pulses with TXPL at 0xFF too,
//! which the datasheet contradicts.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;

use super::{IRCOM, Line, RXEN, Reception, Regs, Setup, TXEN, is_received};

/// How long the pulse of a bit is.
#[derive(Clone, Copy, Debug)]
pub(super) enum Pulse {
    /// In ticks, of which a bit has 16.
    Ticks(u64),
    Cycles(u64),
}

/// The value of TXPL that turns the coding off.
const UNCODED: u8 = 0xFF;

impl Regs {
    /// The pulses that the transmitter sends, if it codes its bits. Section
    /// 24.5.13.
    pub(super) fn pulse(&self) -> Option<Pulse> {
        match self.others[super::TXPL_COPY] {
            _ if !matches!(self.setup, Setup::Infrared(_)) => None,
            UNCODED => None,
            0 => Some(Pulse::Ticks(3)),
            cycles => Some(Pulse::Cycles(cycles.into())),
        }
    }

    /// The cycle in which the pulse of the bit at `tick` ends.
    pub(super) fn pulse_end(&self, pulse: Pulse, tick: u64) -> u64 {
        match pulse {
            Pulse::Ticks(ticks) => self.cycle_of(tick + ticks),
            Pulse::Cycles(cycles) => self.cycle_of(tick) + cycles,
        }
    }

    /// The cycles that a pulse has to be low for. Section 24.5.14.
    fn pulse_least(&self) -> u64 {
        u64::from(self.others[super::RXPL_COPY]) + 1
    }

    /// Set TXPL or RXPL, whose copy is at `copy`. "It must be configured before
    /// the USART transmitter is enabled", or the receiver: sections 24.5.13 and
    /// 24.5.14.
    pub(super) fn pulse_write(&mut self, copy: usize, value: u8) -> Result<(), PeripheralFault> {
        let enable = if copy == super::TXPL_COPY { TXEN } else { RXEN };
        let is_infrared = self.ctrlc & super::CMODE == IRCOM;
        if is_infrared && self.is_on(enable) && value != self.others[copy] {
            return Err(PeripheralFault::Undefined {
                what: "a change of the pulse length of the infrared mode while it is on \
                       (USART.TXPLCTRL or RXPLCTRL)",
            });
        }
        self.others[copy] = value;
        Ok(())
    }
}

/// Take the frame whose start bit is the pulse at the start of `reception`.
pub(super) async fn frame_take(cx: &Cx<Regs>, reception: &Reception) {
    let least = cx.regs(|regs| regs.pulse_least());
    let (line, fell) = (reception.line, reception.fell);
    let edge = cx.nets(|_, clock| clock.edge_at_or_after(fell));
    loop {
        let (rose, is_on) =
            cx.access(|regs, bus| (line.edge_after(fell, false, true, bus), regs.receiving));
        if !is_on {
            return;
        }
        let end = rose.map(|rose| cx.nets(|_, clock| clock.edge_at_or_after(rose)));
        if end.unwrap_or(cx.now()) >= edge + least {
            break;
        }
        if end.is_some() {
            // Too short. Another one may have come already.
            cx.access(|regs, bus| {
                regs.reception_end(bus);
                regs.looked = (fell, true);
            });
            return;
        }
        first([cx.changed(line.net()), cx.written(), cx.until(edge + least)]).await;
    }
    cx.regs(Regs::start_bit);
    let (format, bit) = (reception.format, reception.bit);
    let stop = format.stop_bit();
    if !is_received(cx, reception.samples(stop)[2] + bit / 2).await {
        return;
    }
    cx.access(|regs, bus| {
        // The cycle half a bit before the start of the bit `number`.
        let period = regs.period();
        let before = |number: u64| edge + (number * bit - bit / 2) * period / 64;
        let frame = format
            .received(|number| !has_pulse(line, before(number), before(number + 1), least, bus));
        regs.reception_end(bus);
        // The start bit of the next frame can have come.
        regs.looked = (bus.clock.time_of_edge(before(stop + 1)), true);
        regs.frame_received(format, frame, bus);
    });
}

/// Whether a pulse of `least` cycles or more begins on `line` after the cycle
/// `from` and up to `to`.
fn has_pulse(line: Line, from: u64, to: u64, least: u64, cx: &BusCx) -> bool {
    let end = cx.clock.time_of_edge(to);
    let mut time = cx.clock.time_of_edge(from);
    while let Some(fell) = line.edge_found(time, false, false, cx).filter(|&fell| fell <= end) {
        let rose = line.edge_found(fell, false, true, cx).unwrap_or(cx.time());
        let cycle = |time| cx.clock.edge_at_or_after(time);
        if cycle(rose) >= cycle(fell) + least {
            return true;
        }
        time = fell;
    }
    false
}

#[cfg(test)]
mod tests;
