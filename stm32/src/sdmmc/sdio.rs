//! What an SDMMC has for SDIO cards: their interrupts and Read Wait, section
//! 31.6.1 of RM0456 rev 7.

use std::future::{Future, poll_fn};
use std::pin::Pin;
use std::task::Poll;

use microsim_core::peripheral::task::{Cx, Wait};
use microsim_core::sim::net::Drive;

use super::bus::{data_level, rising};
use super::data::{BLOCKS, Halt, is_aborted};
use super::{
    DBCKEND, DTMODE, RWMOD, RWSTART, RWSTOP, Regs, SDIOEN, SDIOIT, STOPPED, WIDBUS, WIDE_8,
    undefined,
};

/// After how many cycles an interrupt period opens after a block, and how long
/// it is between two.
const GAP: u32 = 2;

/// The interrupt period, in which D1 is the interrupt of a card. With one data
/// line it always is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Period {
    Closed,
    Open,
    /// It opens at the last of so many more edges, for good or for the gap
    /// between two blocks.
    Opens {
        after: u32,
        is_gap: bool,
    },
    /// It is open for so many more edges.
    Closes {
        after: u32,
    },
}

impl Period {
    /// "The interrupt period resumes 2 SDMMC_CK after the completion of the
    /// data block."
    pub const AFTER_LAST: Period = Period::Opens { after: GAP, is_gap: false };
}

impl Regs {
    /// A block has ended. "At the data block gap the interrupt period is
    /// limited to 2 SDMMC_CK cycles."
    pub(super) fn period_after_block(&mut self) {
        self.period = if self.dcount > 0 {
            Period::Opens { after: GAP, is_gap: true }
        } else if self.dctrl & DTMODE == STOPPED {
            // "The SDMMC masks the interrupt period after the last data block
            // until the end of the CMD12".
            Period::Closed
        } else {
            Period::AFTER_LAST
        };
    }

    /// The response to a suspend command has come, or to one that `resumes`.
    ///
    /// The manual numbers the bits of a response in the order in which they
    /// come: BS as 39 and DF as 32. These are the bits 0 and 7 of the data with
    /// which CMD52 answers, the lowest byte of SDMMC_RESP1R.
    pub(super) fn period_suspend(&mut self, resumes: bool) {
        let data = self.response.1[0];
        if resumes && data >> 7 & 1 != 0 {
            self.period = Period::Closed;
        } else if !resumes && data & 1 == 0 {
            self.period = Period::Open;
        }
    }

    /// Whether an interrupt may come at this edge of SDMMC_CK.
    fn period_step(&mut self) -> bool {
        self.period = match self.period {
            Period::Opens { after: 1, is_gap: false } => Period::Open,
            Period::Opens { after: 1, is_gap: true } => Period::Closes { after: GAP - 1 },
            Period::Opens { after, is_gap } => Period::Opens { after: after - 1, is_gap },
            Period::Closes { after: 0 } => Period::Closed,
            Period::Closes { after } => Period::Closes { after: after - 1 },
            period => period,
        };
        matches!(self.period, Period::Open | Period::Closes { .. })
    }
}

/// Take the interrupt of the card at an edge of SDMMC_CK, if it may come.
pub(super) fn interrupt_sample(cx: &Cx<Regs>) {
    let is_open = cx.regs(Regs::period_step);
    interrupt_take(cx, is_open);
}

/// Take the interrupt of the card, in a period that `is_open` or not. It is
/// level-sensitive.
fn interrupt_take(cx: &Cx<Regs>, is_open: bool) {
    let (is_enabled, is_wide) =
        cx.regs(|regs| (regs.dctrl & SDIOEN != 0, regs.clkcr & WIDBUS != 0));
    if !is_enabled || is_wide && !is_open {
        return;
    }
    // Table 292: a start bit has D3 low too.
    if !data_level(cx, 1) && (!is_wide || data_level(cx, 3)) {
        cx.regs(|regs| regs.flags |= SDIOIT);
    }
}

/// Wait with SDMMC_CK stopped until the registers are as `is` has it, and take
/// the interrupts that come meanwhile.
pub(super) async fn stopped(cx: &Cx<Regs>, is: impl Fn(&Regs) -> bool) {
    let line = cx.regs(|regs| regs.pins.data[1].input);
    let mut waits = [cx.written(), cx.changed(line)];
    poll_fn(|context| {
        loop {
            if cx.regs(|regs| is(regs)) {
                return Poll::Ready(());
            }
            interrupt_take(cx, cx.regs(|regs| regs.period == Period::Open));
            waits.iter_mut().for_each(Wait::renew);
            // Both are polled, so that both leave their waker.
            let ready = waits.each_mut().map(|wait| Pin::new(wait).poll(context).is_ready());
            if ready == [false; 2] {
                return Poll::Pending;
            }
        }
    })
    .await;
}

/// Have the card wait after a block, if the firmware wants that: the state R_W.
pub(super) async fn read_wait(cx: &Cx<Regs>) -> Result<(), Halt> {
    let (starts, by_clock, is_eight) = cx.regs(|regs| {
        (regs.dctrl & RWSTART != 0, regs.dctrl & RWMOD != 0, regs.clkcr & WIDBUS == WIDE_8)
    });
    if !starts {
        return Ok(());
    }
    if is_eight && !by_clock {
        // It "is defined only for the SD 1-bit and 4-bit modes".
        if let Err(fault) = undefined::<()>("the Read Wait on D2 of an SDMMC with eight lines") {
            cx.fault(fault);
        }
    }
    cx.regs(|regs| {
        regs.flags |= DBCKEND;
        regs.period = Period::AFTER_LAST;
    });
    rising().await;
    if by_clock {
        // "The SDMMC_CK may be stopped 2 SDMMC_CK cycles after the end bit."
        rising().await;
        cx.regs(|regs| regs.is_paused = regs.dctrl & RWSTOP == 0);
    } else {
        cx.regs(|regs| regs.wanted.data[2] = Drive::Low);
    }
    while cx.regs(|regs| regs.dctrl & RWSTOP == 0 && !regs.is_aborted) {
        rising().await;
    }
    if !by_clock {
        // "To exit Read Wait the host must raise SDMMC_D2 high during one
        // SDMMC_CK cycles before making it Hi-Z".
        cx.regs(|regs| regs.wanted.data[2] = Drive::High);
        rising().await;
        cx.regs(|regs| regs.wanted.data[2] = Drive::HighZ);
        rising().await;
    }
    cx.regs(|regs| {
        regs.dctrl &= !RWSTOP;
        regs.period = Period::Closed;
    });
    if is_aborted(cx, BLOCKS) { Err(Halt::Aborted { resets: true }) } else { Ok(()) }
}
