//! Smartcard mode: PY32F040 Reference Manual V0.2 section 30.3.11.
//!
//! The section has LINEN, HDSEL and IREN clear, and M, PCE and STOP at 1.5
//! bits. It "recommends" the latter and allows 0.5 for a receiver, which is not
//! modelled. It says nothing of oversampling by 8, automatic baud rate
//! detection and mute mode, and a break "has no meaning". SCEN with any of
//! these is a fault.
//!
//! The section has a NACK "after the reception of the frame is complete (i.e.
//! when the stop bit ends)". Section 30.3.3 has the transmitter sample it in
//! the middle of the last of the 1.5 stop bits, so that is where it is here.
//! ISO 7816-3 agrees. A receiver that sends one does not set FE itself, and
//! has the character with PE and RXNE, as the NACK ends.
// TODO: measure on hardware whether a receiver that sends a NACK sets FE, and
// whether CK runs with UE alone and how it starts.

use microsim_core::PeripheralFault;

use super::{
    ABREN, CLKEN, Cx, Drive, ERSW, Frame, GT, HDSEL, IREN, LINEN, M, NetId, PCE, PSC, RTOEN, RWU,
    Regs, SBK, SCEN, STOP, STOP_HALF, UE, WAIT_RPT, first, highs, unmodelled,
};

/// The bits of PSC that divide the card's clock.
const DIVIDER: u32 = PSC & 0x1F;

/// A fault if smartcard mode is on with settings that it does not have, or a
/// half stop bit is set without it.
pub(super) fn settings_check(regs: &Regs) -> Result<(), PeripheralFault> {
    let half_stop = regs.cr2 & STOP_HALF != 0;
    if regs.cr3 & SCEN == 0 {
        let what = "USART_CR2's STOP at 0.5 or 1.5 bits without smartcard mode";
        return if half_stop { Err(unmodelled(what)) } else { Ok(()) };
    }
    let refused = [
        (
            regs.cr2 & LINEN != 0 || regs.cr3 & (HDSEL | IREN) != 0,
            "USART smartcard mode (SCEN) with LINEN, HDSEL or IREN set",
        ),
        (
            regs.cr1 & (M | PCE) != M | PCE || regs.cr2 & (STOP | STOP_HALF) != STOP | STOP_HALF,
            "USART smartcard mode (SCEN) without M, PCE and 1.5 stop bits",
        ),
        (
            regs.cr1 & (SBK | RWU) != 0 || regs.over8() || regs.cr3 & ABREN != 0,
            "USART smartcard mode (SCEN) with SBK, RWU, OVER8 or ABREN set",
        ),
        (
            regs.cr2 & CLKEN != 0 && regs.gtpr & DIVIDER == 0,
            "USART smartcard mode (SCEN) with CLKEN set and PSC 0",
        ),
        // The manual has the timeout count from the character that is sent
        // too, and does not say how.
        (regs.cr2 & RTOEN != 0, "USART smartcard mode (SCEN) with RTOEN set"),
    ];
    match refused.iter().find(|&&(is_so, _)| is_so) {
        Some(&(_, what)) => Err(unmodelled(what)),
        None => Ok(()),
    }
}

/// Whether CK has the card's clock.
pub(super) fn is_clocked(regs: &Regs) -> bool {
    regs.cr1 & UE != 0 && regs.cr2 & CLKEN != 0 && regs.cr3 & SCEN != 0
}

/// Give CK the card's clock while it is on.
pub(super) async fn clock(cx: &Cx<Regs>) {
    let ck = cx.regs(|regs| regs.pins.ck);
    loop {
        while !cx.regs(|regs| is_clocked(regs)) {
            cx.written().await;
        }
        let half = cx.regs(|regs| u64::from(regs.gtpr & DIVIDER) * regs.apb_divider);
        let mut high = false;
        while cx.regs(|regs| is_clocked(regs)) {
            cx.drive(ck, if high { Drive::High } else { Drive::Low });
            high = !high;
            let end = cx.now() + half;
            while cx.now() < end && cx.regs(|regs| is_clocked(regs)) {
                first([cx.until(end), cx.written()]).await;
            }
        }
        cx.drive(ck, Drive::HighZ);
    }
}

/// Wait the half bit before a frame that is sent.
pub(super) async fn wait_for_line(cx: &Cx<Regs>, frame: Frame) {
    cx.clocks(frame.half()).await;
    if cx.regs(|regs| regs.receiving) {
        cx.fault(unmodelled("a USART's smartcard transmission during a frame it receives"));
        std::future::pending::<()>().await;
    }
}

/// Wait for the guard time after a frame. Data to send ends it, but for a
/// series with [`Traits::card_extended`](super::Traits::card_extended): the
/// USART "inserts" it between two characters (PY32L090 Reference Manual
/// (Chinese) V0.2 section 30.3.15).
pub(super) async fn guard(cx: &Cx<Regs>, frame: Frame) {
    let (bits, whole) =
        cx.regs(|regs| (u64::from((regs.gtpr & GT) >> 8), regs.traits.card_extended));
    let end = cx.now() + bits * frame.bit();
    while cx.now() < end && (whole || cx.regs(|regs| regs.tdr.is_none())) {
        first([cx.until(end), cx.written()]).await;
    }
}

/// The length of a NACK in half bits. PY32L090 Reference Manual (Chinese) V0.2
/// section 30.5.5, ERSW: 1 bit with 3, 1.5 bits with 2, and 2 bits with 0 or 1.
fn nack_halves(regs: &Regs) -> u64 {
    match (regs.cr2 & ERSW) >> ERSW.trailing_zeros() {
        3 => 2,
        2 => 3,
        _ => 4,
    }
}

/// Receive the stop bits of the frame whose start bit's sample 1 is cycle
/// `start`, and answer a parity error in `data` with a NACK. Returns whether
/// the line was low in them, or None once the receiver is disabled.
pub(super) async fn stop_receive(
    cx: &Cx<Regs>,
    rx: NetId,
    start: u64,
    epoch: u64,
    frame: Frame,
    data: u16,
) -> Option<bool> {
    let still_on = || cx.regs(|regs| regs.rx_epoch == epoch);
    let (tx, nacks) = cx.regs(|regs| {
        let wrong = !regs.parity_holds(regs.in_line_order(data));
        (regs.pins.tx, regs.cr3 & super::NACK != 0 && wrong)
    });
    // The start bit began a cycle before its sample 1.
    let stop = start - 1 + frame.stop_bit() * frame.bit();
    if nacks {
        cx.until(stop + frame.half()).await;
        if !still_on() {
            return None;
        }
        cx.drive(tx, Drive::Low);
        let now = cx.now();
        let halves = cx.regs(|regs| {
            if !regs.traits.card_extended {
                return 2;
            }
            regs.raise(WAIT_RPT, now);
            nack_halves(regs)
        });
        cx.until(stop + (1 + halves) * frame.bit() / 2).await;
        cx.drive(tx, Drive::HighZ);
        return still_on().then_some(false);
    }
    // Section 30.3.3: "The 1.5 stop bits are sampled at sample points 16, 17
    // and 18", and FE and RXNE are set at their end.
    cx.until(start + frame.stop_bit() * frame.bit() + frame.stop()).await;
    let highs = highs(cx, rx, start, frame, frame.stop_bit(), &[16, 17, 18]);
    still_on().then_some(highs < 2)
}
