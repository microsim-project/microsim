//! LIN mode: PY32F040 Reference Manual V0.2 section 30.3.8.
//!
//! With LINEN, SBK sends 13 bits of low and one of high. While the receiver is
//! on, a detector looks for breaks beside it: a run of low that starts with a
//! start bit and has 10 bits, or 11 with LBDL, by the samples that give a bit's
//! value. LBD is set once RX is high after it. A bit that reads high before
//! ends the run, and the detector looks for the next. The receiver makes a
//! character with a framing error of the break, as it does without LINEN.
//!
//! The section has CLKEN, STOP, HDSEL and M clear. It says nothing of mute mode
//! and automatic baud rate detection. LINEN with any of these is a fault.
// TODO: measure on hardware how long after the end of the break LBD is set, and
// what the break detection does in mute mode.

use microsim_core::Finding;

use super::{Cx, LBD, LBDL, LINEN, Level, NetId, Regs, first, highs, start_bit};

/// The bits of low that SBK sends.
pub(super) const BREAK: u64 = 13;

/// Set LBD at the end of each break.
pub(super) async fn breaks_detect(cx: &Cx<Regs>) {
    loop {
        let rx = cx.regs(|regs| regs.pins.rx);
        let now = cx.now();
        let start = cx.nets(|nets, clock| {
            cx.regs(|regs| {
                let detects = regs.listens() && regs.cr2 & LINEN != 0;
                let from = regs.break_from;
                detects.then(|| regs.falling_edge(nets, clock, clock.time_of_edge(now), from))?
            })
        });
        let Some(start) = start else {
            first([cx.changed(rx), cx.written()]).await;
            continue;
        };
        let epoch = cx.regs(|regs| {
            regs.in_break = true;
            regs.rx_epoch
        });
        let is_break = is_break(cx, rx, start, epoch).await;
        let now = cx.now();
        cx.regs(|regs| {
            // Disabling the receiver ends the search.
            if regs.rx_epoch != epoch {
                return;
            }
            regs.in_break = false;
            regs.break_from = now;
            if is_break {
                regs.raise(LBD, now);
            }
        });
    }
}

/// Whether the run of low whose start bit's sample 1 is cycle `start` is a
/// break. Returns once RX is high after it.
async fn is_break(cx: &Cx<Regs>, rx: NetId, start: u64, epoch: u64) -> bool {
    let still_on = || cx.regs(|regs| regs.rx_epoch == epoch);
    let (frame, bits) = cx.regs(|regs| (regs.frame(), if regs.cr2 & LBDL != 0 { 11 } else { 10 }));
    if start_bit(cx, rx, start, frame).await.is_none() {
        return false;
    }
    for bit in 1..bits {
        cx.until(start + frame.last_sample(bit)).await;
        if !still_on() || highs(cx, rx, start, frame, bit, frame.middle()) >= 2 {
            return false;
        }
    }
    while still_on() {
        let (time, level) = cx.nets(|nets, clock| {
            let now = clock.time_of_edge(cx.now());
            (now, nets.level_at(rx, now))
        });
        if level == Level::High {
            return true;
        }
        if let Some(finding) = Finding::unclear_input(level, rx, time, "a USART receiver") {
            cx.report(finding);
        }
        first([cx.changed(rx), cx.written()]).await;
    }
    false
}
