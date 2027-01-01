//! IrDA mode: PY32F040 Reference Manual V0.2 section 30.3.12.
//!
//! The transmitter's pulse starts a quarter into its bit, as in the start bit
//! of figure 30-19. The figure has that of data bit 2 closer to the bit's
//! start, and the text says nothing.
//!
//! The decoder gives the receiver a line of its own, which is high. A pulse on
//! RX has it low for a bit, from two periods of PCLK / PSC after the pulse's
//! start, as a longer one is valid. A pulse shorter than one period is none.
//! One in between "may be received or filtered out", which is a fault.
//!
//! The section has LINEN, STOP, CLKEN and HDSEL clear, and PSC at 1 without
//! IRLP. It says nothing of breaks, oversampling by 8 and automatic baud rate
//! detection. IREN with any of these is a fault. That PCLK / PSC is to be 1.42
//! MHz to 2.12 MHz with IRLP is for the firmware to see to.
// TODO: measure on hardware where in its bit the transmitter's pulse is, how
// long after a pulse the receiver has the bit, and how its width is rounded.

use microsim_core::PeripheralFault;

use super::{
    ABREN, CLKEN, Cx, Drive, DriverId, HDSEL, IREN, IRLP, LINEN, Level, PSC, Regs, SBK, STOP, Time,
    first, unmodelled,
};

/// The pulse of a 0, in HCLK cycles.
#[derive(Clone, Copy)]
pub(super) struct Pulse {
    /// From the start of the bit.
    start: u64,
    width: u64,
}

impl Pulse {
    /// The pulse that the registers select, in IrDA mode.
    pub(super) fn of(regs: &Regs) -> Option<Pulse> {
        let period = u64::from(regs.brr);
        let width = if regs.cr3 & IRLP != 0 { 3 * psc(regs) } else { 3 * period / 16 };
        let [start, width] = [period / 4, width].map(|cycles| cycles * regs.apb_divider);
        (regs.cr3 & IREN != 0).then_some(Pulse { start, width })
    }

    /// Send one bit of `length` HCLK cycles.
    pub(super) async fn send(self, cx: &Cx<Regs>, tx: DriverId, high: bool, length: u64) {
        let start = cx.now();
        if !high {
            cx.until(start + self.start).await;
            cx.drive(tx, Drive::High);
            cx.until(start + self.start + self.width).await;
            cx.drive(tx, Drive::Low);
        }
        cx.until(start + length).await;
    }
}

fn psc(regs: &Regs) -> u64 {
    u64::from(regs.gtpr & PSC)
}

/// A fault if IrDA mode is on with settings that it does not have.
pub(super) fn settings_check(regs: &Regs) -> Result<(), PeripheralFault> {
    if regs.cr3 & IREN == 0 {
        return Ok(());
    }
    let low_power = regs.cr3 & IRLP != 0;
    let pulse = Pulse::of(regs);
    let refused = [
        (
            regs.cr2 & (LINEN | STOP | CLKEN) != 0 || regs.cr3 & HDSEL != 0,
            "USART IrDA mode (IREN) with LINEN, STOP, CLKEN or HDSEL set",
        ),
        (
            regs.cr1 & SBK != 0 || regs.over8() || regs.cr3 & ABREN != 0,
            "USART IrDA mode (IREN) with SBK, OVER8 or ABREN set",
        ),
        (psc(regs) == 0, "USART IrDA mode (IREN) with PSC 0"),
        (!low_power && psc(regs) != 1, "USART IrDA mode (IREN) with PSC above 1 and IRLP clear"),
        (
            pulse.is_some_and(|pulse| pulse.start + pulse.width > regs.frame().bit()),
            "USART IrDA mode (IREN) with a pulse that does not fit in a bit",
        ),
    ];
    match refused.iter().find(|&&(is_so, _)| is_so) {
        Some(&(_, what)) => Err(unmodelled(what)),
        None => Ok(()),
    }
}

/// Drive `decoded` with what the pulses on RX say.
pub(super) async fn decode(cx: &Cx<Regs>, decoded: DriverId) {
    // The cycle at which the pulse on RX is long enough, and that up to which
    // the last one keeps `decoded` low.
    let (mut valid_at, mut low_until) = (None, None);
    // The time of the last change of RX that has been seen.
    let mut seen = Time::ZERO;
    loop {
        let now = cx.now();
        // SWAP gives it another pin.
        let rx = cx.regs(|regs| regs.pins.rx);
        let (on, sending, period, bit) = cx.regs(|regs| {
            let on = regs.cr3 & IREN != 0 && regs.receiver_on();
            (on, regs.sending, psc(regs) * regs.apb_divider, regs.frame().bit())
        });
        if !on {
            (valid_at, low_until) = (None, None);
            cx.drive(decoded, Drive::HighZ);
            cx.written().await;
            seen = cx.nets(|_, clock| clock.time_of_edge(cx.now()));
            continue;
        }
        if valid_at.is_some_and(|at| at <= now) {
            valid_at = None;
            low_until = Some(now + bit);
        }
        // RX's last change since, with the length of the pulse if it ended one.
        let change = cx.nets(|nets, clock| {
            let mut changes = nets.changes_in(rx, ..=clock.time_of_edge(now)).rev();
            let last = changes.next().filter(|change| change.time > seen)?;
            let edge = clock.edge_at_or_after(last.time);
            let width = changes.next().map(|fall| last.time - fall.time);
            let period = clock.time_of_edge(edge + period) - clock.time_of_edge(edge);
            Some((last, edge, width.is_some_and(|width| width >= period)))
        });
        if let Some((last, edge, is_long)) = change {
            seen = last.time;
            if sending {
                valid_at = None;
            } else if (last.from, last.to) == (Level::High, Level::Low) {
                valid_at = Some(edge + 2 * period);
            } else if last.from == Level::Low
                && valid_at.take().is_some_and(|at| now < at)
                && is_long
            {
                cx.fault(unmodelled("an IrDA pulse of one to two periods of a USART's PSC"));
                return std::future::pending().await;
            }
        }
        if low_until.is_some_and(|until| until <= now) {
            low_until = None;
        }
        cx.drive(decoded, if low_until.is_some() { Drive::Low } else { Drive::High });
        let waits = [cx.changed(rx), cx.written()].into_iter();
        first(waits.chain([valid_at, low_until].into_iter().flatten().map(|at| cx.until(at))))
            .await;
    }
}
