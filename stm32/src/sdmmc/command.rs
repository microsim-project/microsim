//! The command path of an SDMMC: section 31.5.4 of RM0456 rev 7.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::Drive;
use microsim_proto::sd::crc7;

use super::bus::{cmd, d0, rising};
use super::sdio::Period;
use super::{
    CCRCFAIL, CMDINDEX, CMDREND, CMDSENT, CMDSTOP, CMDSUSPEND, CMDTRANS, CPSMEN, CTIMEOUT, Command,
    DTDIR, LONG, Regs, SHORT_NO_CRC, WAITRESP, Work,
};

/// "The response timeout has a fixed value of 64 SDMMC_CK clock periods."
const TIMEOUT: u32 = 64;

/// "The CPSM remains in the Idle state for at least eight SDMMC_CK periods to
/// meet the NCC and NRC timing constraints."
const BETWEEN: u32 = 8;

/// Send the commands and take their responses, one after the other. Each edge
/// of [`rising`] is one at which the card samples what this has set before.
pub(super) async fn path(cx: &Cx<Regs>) {
    loop {
        let Some(command) = cx.regs(|regs| regs.command) else {
            rising().await;
            continue;
        };
        for bit in (0..48).rev() {
            let is_high = token(command.cmdr & CMDINDEX, command.argument) >> bit & 1 != 0;
            cx.regs(|regs| regs.wanted.cmd = if is_high { Drive::High } else { Drive::Low });
            rising().await;
        }
        cx.regs(|regs| regs.wanted.cmd = Drive::HighZ);
        command_end(cx, command);
        let has_response = command.cmdr & WAITRESP != 0 && response(cx, command).await;
        cx.regs(|regs| {
            regs.command = None;
            regs.cmdr &= !CPSMEN;
        });
        for cycle in 1..=BETWEEN {
            rising().await;
            // Section 31.10.11: BUSYD0 is "sampled at the end of a CMD response
            // and a second time 2 SDMMC_CK cycles after the CMD response".
            if cycle == 2 && has_response {
                busy_check(cx, 2);
            }
        }
    }
}

/// The 48 bits of a command: table 277.
fn token(index: u32, argument: u32) -> u64 {
    let content = 1 << 38 | u64::from(index) << 32 | u64::from(argument);
    content << 8 | u64::from(crc7(content.into(), 40)) << 1 | 1
}

/// The card has had the end bit of `command`.
fn command_end(cx: &Cx<Regs>, command: Command) {
    cx.access(|regs, bus| {
        if command.cmdr & CMDSTOP != 0 {
            regs.is_aborted = true;
            // The data that it stops may be on the lines for as long as that.
            regs.period = Period::AFTER_LAST;
        }
        // "The interrupt period is terminated at the end of the command."
        if command.cmdr & CMDTRANS != 0 && command.cmdr & CMDSUSPEND == 0 {
            regs.period = Period::Closed;
        }
        if command.cmdr & CMDTRANS != 0
            && regs.dctrl & DTDIR != 0
            && let Err(fault) = regs.transfer_start(false)
        {
            bus.fault(fault);
        }
        if command.cmdr & WAITRESP == 0 {
            regs.flags |= CMDSENT;
        }
    });
}

/// Wait for the response, and take it. Returns whether there is one, right or
/// wrong.
async fn response(cx: &Cx<Regs>, command: Command) -> bool {
    let mut waited = 0;
    loop {
        rising().await;
        waited += 1;
        if !cmd(cx) {
            break;
        }
        if waited == TIMEOUT {
            cx.regs(|regs| regs.flags |= CTIMEOUT);
            return false;
        }
    }
    let is_long = command.cmdr & WAITRESP == LONG;
    let mut bits: u128 = 0;
    for _ in 1..if is_long { 136 } else { 48 } {
        rising().await;
        bits = bits << 1 | u128::from(cmd(cx));
    }
    // What the CRC is over: the 120 bits before it in a long response, and all
    // 40 in a short one.
    let count = if is_long { 120 } else { 40 };
    let crc = crc7(bits >> 8, count);
    let is_right = bits as u8 == crc << 1 | 1;
    let is_received = command.cmdr & WAITRESP == SHORT_NO_CRC || is_right;
    cx.access(|regs, bus| {
        // Table 295. "The SDMMC_RESP4R register LSB is always 0."
        regs.response = if is_long {
            // The first bits, of which 111111 are reserved, are gone.
            let words = [96, 64, 32, 0].map(|shift| (bits >> shift) as u32);
            (CMDINDEX, [words[0], words[1], words[2], words[3] & !1])
        } else {
            ((bits >> 40) as u32 & CMDINDEX, [(bits >> 8) as u32, 0, 0, 0])
        };
        if !is_received {
            regs.flags |= CCRCFAIL;
            return;
        }
        regs.flags |= CMDREND;
        if command.cmdr & CMDSUSPEND != 0 {
            regs.period_suspend(command.cmdr & CMDTRANS != 0);
        }
        if command.cmdr & CMDTRANS != 0
            && regs.dctrl & DTDIR == 0
            && let Err(fault) = regs.transfer_start(false)
        {
            bus.fault(fault);
        }
    });
    busy_check(cx, 0);
    true
}

/// Have the data path wait for the card if that signals that it is busy, unless
/// it transfers data. The response ended `waited` cycles ago.
fn busy_check(cx: &Cx<Regs>, waited: u64) {
    if cx.regs(|regs| regs.data.is_none()) && !d0(cx) {
        cx.regs(|regs| {
            regs.is_busy = true;
            regs.data_start(Work::Busy { waited });
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// CMD0 and CMD17, from section 4.5 of the SD Association's Physical Layer
    /// Simplified Specification, version 9.10.
    #[test]
    fn a_command_ends_with_its_crc() {
        assert_eq!(token(0, 0), 0x4000_0000_0095);
        assert_eq!(token(17, 0) as u8 >> 1, 0b010_1010);
    }
}
