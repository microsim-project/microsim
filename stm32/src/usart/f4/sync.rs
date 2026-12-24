//! Synchronous mode: section 26.3.8.

use super::{
    CLKEN, CPHA, CPOL, Cx, Drive, DriverId, Frame, LBCL, NetId, RXNE, Received, Regs,
    drive_outputs, level_at,
};

/// The clock on CK, and what the receiver listens to.
#[derive(Clone, Copy)]
pub(super) struct Sync {
    ck: DriverId,
    rx: NetId,
    cpol: bool,
    cpha: bool,
    /// The last data bit has a clock pulse too.
    lbcl: bool,
}

impl Sync {
    /// The settings of USART_CR2, if it selects synchronous mode.
    pub(super) fn of(regs: &Regs) -> Option<Sync> {
        let set = |bit| regs.cr2 & bit != 0;
        set(CLKEN).then(|| Sync {
            ck: regs.pins.ck,
            rx: regs.pins.rx,
            cpol: set(CPOL),
            cpha: set(CPHA),
            lbcl: set(LBCL),
        })
    }

    /// CK outside the data bits.
    pub(super) fn at_rest(self) -> Drive {
        if self.cpol { Drive::High } else { Drive::Low }
    }

    fn active(self) -> Drive {
        if self.cpol { Drive::Low } else { Drive::High }
    }

    /// Clock one data bit, from the cycle at which TX got it to that at which
    /// it ends. Returns what RX was at the capture edge, if the receiver
    /// listens.
    async fn clock_bit(self, cx: &Cx<Regs>, frame: Frame, pulse: bool, listens: bool) -> bool {
        let start = cx.now();
        let drive = |level: Drive| {
            if pulse {
                cx.drive(self.ck, level);
            }
        };
        if self.cpha {
            drive(self.active());
        }
        cx.until(start + frame.half()).await;
        let high = listens && level_at(cx, self.rx, cx.now());
        drive(if self.cpha { self.at_rest() } else { self.active() });
        cx.until(start + frame.bit()).await;
        drive(self.at_rest());
        high
    }

    /// Send the bits of `data` after the start bit, and the stop bits, and
    /// receive a frame meanwhile if the receiver is on.
    pub(super) async fn exchange(self, cx: &Cx<Regs>, tx: DriverId, data: u16, frame: Frame) {
        let on = || cx.regs(|regs| regs.receiver_on().then_some(regs.rx_epoch));
        let epoch = on();
        let mut received = Received { data: 0, noise: false, framing_error: false };
        for index in 0..frame.data_bits {
            cx.drive(tx, if data >> index & 1 != 0 { Drive::High } else { Drive::Low });
            let pulse = self.lbcl || index + 1 < frame.data_bits;
            let listens = epoch.is_some() && on() == epoch;
            let high = self.clock_bit(cx, frame, pulse, listens).await;
            received.data |= u16::from(high) << index;
        }
        cx.drive(tx, Drive::High);
        let stop = cx.now();
        cx.until(stop + frame.taken()).await;
        if epoch.is_some() && on() == epoch {
            let now = cx.now();
            cx.regs(|regs| regs.receive(&received, now));
            debug_assert!(cx.regs(|regs| regs.sr & RXNE != 0));
            drive_outputs(cx);
        }
        cx.until(stop + frame.stop_bits * frame.bit()).await;
    }
}
