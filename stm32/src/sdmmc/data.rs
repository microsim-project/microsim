//! The data path of an SDMMC: section 31.5.4 of RM0456 rev 7.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::Drive;
use microsim_proto::sd::crc16;

use super::bus::{d0, data_in, rising};
use super::{
    BUSYD0END, DABORT, DATAEND, DBCKEND, DCRCFAIL, DHOLD, DTIMEOUT, FIFO, FIFORST, RXOVERR, Regs,
    TXUNDERR, Work, sdio,
};

/// The data timer starts "2 cycles after the data block end bit, or data read
/// command end bit, or R1b response".
const TIMER_LATE: u64 = 2;

/// Within how many cycles the CRC status has to start.
const STATUS: u32 = 8;

/// Why a transfer does not go on.
pub(super) enum Halt {
    /// It failed, which a flag says, and waits for an abort.
    Failed,
    /// The command path has signalled an abort. `resets` is whether the
    /// firmware has to reset the FIFO for it.
    Aborted { resets: bool },
}

/// Transfer data, one transfer after the other. Each edge of [`rising`] is one
/// at which the card samples what this has set before.
pub(super) async fn path(cx: &Cx<Regs>) {
    loop {
        match cx.regs(|regs| regs.data) {
            None => rising().await,
            Some(Work::Busy { waited }) => busy(cx, waited).await,
            Some(Work::Transfer { receives, block, by_dten }) => {
                let result =
                    if receives { receive(cx, block).await } else { send(cx, block).await };
                match result {
                    Ok(flag) => cx.regs(|regs| regs.data_end(flag)),
                    Err(halt) => halted(cx, halt, receives, by_dten).await,
                }
            }
        }
    }
}

/// Wait until the card is no longer busy after a response, `waited` cycles
/// ago.
async fn busy(cx: &Cx<Regs>, mut waited: u64) {
    let timeout = timeout(cx);
    let mut is_late = false;
    loop {
        rising().await;
        waited += 1;
        if d0(cx) {
            break;
        }
        if waited >= timeout && !is_late {
            is_late = true;
            cx.regs(|regs| regs.transfer_flag(DTIMEOUT));
        }
    }
    cx.regs(|regs| regs.is_busy = false);
    // "Set after the command response when end of busy before the timeout."
    while is_late && !cx.regs(|regs| regs.is_aborted) {
        rising().await;
    }
    cx.regs(|regs| regs.data_end(if regs.is_aborted { DABORT } else { BUSYD0END }));
}

/// The cycles that the data timer allows.
fn timeout(cx: &Cx<Regs>) -> u64 {
    cx.regs(|regs| TIMER_LATE + u64::from(regs.dtimer))
}

/// See a transfer off that did not go to its end: table 286.
async fn halted(cx: &Cx<Regs>, halt: Halt, receives: bool, by_dten: bool) {
    let resets = match halt {
        Halt::Aborted { resets } => resets,
        Halt::Failed => {
            cx.regs(|regs| regs.is_over = true);
            while !cx.regs(|regs| regs.is_aborted || by_dten && regs.is_flushed()) {
                rising().await;
            }
            if !cx.regs(|regs| regs.is_aborted) {
                cx.regs(|regs| regs.data_end(0));
                return;
            }
            true
        }
    };
    cx.regs(|regs| regs.is_over = true);
    if !receives {
        // A card that a command stops is busy only some cycles after it. The
        // model gives it the two after which the data timer starts.
        for _ in 0..=TIMER_LATE {
            rising().await;
        }
        while !d0(cx) {
            rising().await;
        }
    }
    while !cx.regs(|regs| regs.is_flushed() || !resets && !regs.has_idma()) {
        rising().await;
    }
    cx.regs(|regs| regs.data_end(DABORT));
}

/// Take the `bits` of all lines into their CRCs.
fn crcs_take(crcs: &mut [u16; 8], bits: u8) {
    for (line, crc) in crcs.iter_mut().enumerate() {
        *crc = crc16(*crc, bits >> line & 1 != 0);
    }
}

/// The bits that `crcs` have on the lines in the cycle `index` of 16.
fn crcs_bits(crcs: &[u16; 8], index: usize) -> u8 {
    crcs.iter()
        .enumerate()
        .fold(0, |bits, (line, crc)| bits | ((crc >> (15 - index) & 1) as u8) << line)
}

/// Whether the transfer is aborted at this edge, with `left` cycles of its data
/// to come: not "during or after the 2 last bits of the transfer".
pub(super) fn is_aborted(cx: &Cx<Regs>, left: u64) -> bool {
    left >= 2 && cx.regs(|regs| regs.is_aborted)
}

/// What [`is_aborted`] takes between two blocks.
pub(super) const BLOCKS: u64 = u64::MAX;

/// Wait in the state Wait_R for the start bit of a block. Returns false if
/// there is none, as the transfer is held.
async fn start_wait(cx: &Cx<Regs>) -> Result<bool, Halt> {
    let timeout = timeout(cx);
    let mut waited = 0;
    loop {
        rising().await;
        waited += 1;
        if is_aborted(cx, BLOCKS) {
            return Err(Halt::Aborted { resets: true });
        }
        // "When holding the timeout is disabled."
        let (is_holding, is_drained) = cx.regs(|regs| {
            regs.is_held = regs.is_holding();
            (regs.is_held, regs.is_drained())
        });
        if is_holding {
            if is_drained {
                return Ok(false);
            }
            waited = 0;
            continue;
        }
        // "waits for a start bit on SDMMC_D[n:0]"
        if data_in(cx) == 0 {
            return Ok(true);
        }
        if waited >= timeout {
            cx.regs(|regs| regs.transfer_flag(DTIMEOUT));
            return Err(Halt::Failed);
        }
    }
}

/// Receive all blocks, and have them taken from the FIFO. Returns the flag that
/// this ends with.
async fn receive(cx: &Cx<Regs>, block: u32) -> Result<u32, Halt> {
    let lines = cx.regs(|regs| regs.lines());
    let all = u8::MAX >> (8 - lines);
    let (mut word, mut count) = (0u32, 0u32);
    let mut is_right = true;
    while cx.regs(|regs| regs.dcount) > 0 {
        if !start_wait(cx).await? {
            return Ok(DHOLD);
        }
        cx.regs(|regs| regs.is_stalled = regs.fifo.len() == FIFO && regs.has_flow_control());
        let mut crcs = [0; 8];
        for left in (0..block).rev() {
            let mut byte = 0u32;
            for cycle in (0..8 / lines as u64).rev() {
                rising().await;
                let bits = data_in(cx);
                crcs_take(&mut crcs, bits);
                byte = byte << lines | u32::from(bits);
                let to_come =
                    cx.regs(|regs| u64::from(regs.dcount - 1)) * (8 / lines as u64) + cycle;
                if is_aborted(cx, to_come) {
                    // "The remaining data in the shift register is written to
                    // the data FIFO".
                    if count % 4 != 0 && cx.regs(|regs| regs.fifo.len() < FIFO) {
                        fifo_put(cx, word, false)?;
                    }
                    return Err(Halt::Aborted { resets: true });
                }
            }
            word |= byte << (8 * (count % 4));
            count += 1;
            let dcount = cx.regs(|regs| {
                regs.dcount -= 1;
                regs.dcount
            });
            if count.is_multiple_of(4) || dcount == 0 {
                fifo_put(cx, std::mem::take(&mut word), left > 0)?;
            }
        }
        for index in 0..16 {
            rising().await;
            is_right &= data_in(cx) == crcs_bits(&crcs, index) & all;
            if cx.regs(|regs| regs.dcount > 0) && is_aborted(cx, BLOCKS) {
                return Err(Halt::Aborted { resets: true });
            }
        }
        rising().await;
        is_right &= data_in(cx) == all;
        cx.regs(Regs::period_after_block);
        if cx.regs(|regs| regs.dcount > 0) {
            if !is_right {
                cx.regs(|regs| regs.transfer_flag(DCRCFAIL));
                return Err(Halt::Failed);
            }
            sdio::read_wait(cx).await?;
        }
    }
    while !cx.regs(|regs| regs.is_stored()) {
        rising().await;
    }
    Ok(if is_right { DATAEND } else { DCRCFAIL })
}

/// Write a word to the receive FIFO, after which the block `goes_on` or not.
fn fifo_put(cx: &Cx<Regs>, word: u32, goes_on: bool) -> Result<(), Halt> {
    cx.regs(|regs| {
        if regs.dctrl & FIFORST != 0 {
            return Ok(());
        }
        if regs.overread > 0 {
            regs.overread -= 1;
            return Ok(());
        }
        if regs.fifo.len() == FIFO {
            regs.transfer_flag(RXOVERR);
            return Err(Halt::Failed);
        }
        regs.fifo.push_back(word);
        regs.is_stalled = goes_on && regs.fifo.len() == FIFO && regs.has_flow_control();
        Ok(())
    })
}

/// Drive the data lines in use to `bits`, D0 the lowest.
fn lines_set(cx: &Cx<Regs>, bits: u8) {
    cx.regs(|regs| {
        let lines = regs.lines();
        for (line, drive) in regs.wanted.data[..lines].iter_mut().enumerate() {
            *drive = if bits >> line & 1 != 0 { Drive::High } else { Drive::Low };
        }
    });
}

/// End an aborted block: the interface "sends a last data bit followed by an
/// end bit".
async fn cut(cx: &Cx<Regs>) -> Result<(), Halt> {
    rising().await;
    lines_set(cx, u8::MAX);
    rising().await;
    cx.regs(|regs| regs.wanted.data = [Drive::HighZ; 8]);
    Err(Halt::Aborted { resets: false })
}

/// The word that goes out, and the bytes of the transfer that have.
#[derive(Default)]
struct Shift {
    word: u32,
    count: u32,
}

impl Shift {
    fn needs_word(&self) -> bool {
        self.count.is_multiple_of(4)
    }
}

/// Send all blocks. Returns the flag that this ends with.
async fn send(cx: &Cx<Regs>, block: u32) -> Result<u32, Halt> {
    let mut shift = Shift::default();
    while cx.regs(|regs| regs.dcount) > 0 {
        // "The DPSM remains in the Wait_S state for at least two clock
        // periods".
        let timeout = timeout(cx);
        let (mut waited, mut is_told) = (0, false);
        let mut is_busy = false;
        while waited < 2
            || is_busy
            || is_held(cx)
            || shift.needs_word() && cx.regs(|regs| regs.fifo.is_empty())
        {
            rising().await;
            waited += 1;
            if is_aborted(cx, BLOCKS) {
                return Err(Halt::Aborted { resets: true });
            }
            // A card that resumes may still be busy: "The DPSM either goes to
            // the Wait_S state when SDMMC_D0 does not signal busy, or goes to
            // the Busy state".
            is_busy = shift.count == 0 && !d0(cx);
            if is_busy && waited >= timeout {
                cx.regs(|regs| regs.transfer_flag(DTIMEOUT));
                return Err(Halt::Failed);
            }
            if is_held(cx) {
                // The DPSM's Wait_S state sets DBCKEND with the IDMA too. Table
                // 285 and the steps to suspend in section 31.6.1 have it only
                // with IDMAEN = 0, and the model goes by those.
                if !cx.regs(|regs| std::mem::replace(&mut is_told, true) || regs.has_idma()) {
                    cx.regs(|regs| regs.flags |= DBCKEND);
                }
                if cx.regs(|regs| regs.is_flushed()) {
                    return Ok(DHOLD);
                }
                continue;
            }
            if waited >= 2 && cx.regs(|regs| regs.has_failed() && regs.fifo.is_empty()) {
                cx.regs(|regs| regs.transfer_flag(TXUNDERR));
                return Err(Halt::Failed);
            }
        }
        block_send(cx, block, &mut shift).await?;
        let is_good = status(cx).await?;
        let mut waited = 0;
        loop {
            rising().await;
            waited += 1;
            if d0(cx) {
                break;
            }
            if waited >= timeout {
                cx.regs(|regs| regs.transfer_flag(DTIMEOUT));
                return Err(Halt::Failed);
            }
        }
        let is_last = cx.regs(|regs| regs.dcount) == 0;
        if !is_good {
            if is_last {
                return Ok(DCRCFAIL);
            }
            cx.regs(|regs| regs.transfer_flag(DCRCFAIL));
            return Err(Halt::Failed);
        }
    }
    // Table 285: DATAEND needs DTHOLD = 0, and DHOLD does not need a DATACOUNT
    // above 0. The DPSM's Wait_S state has both that and "the transfer is
    // completed normally".
    Ok(if is_held(cx) { DHOLD } else { DATAEND })
}

fn is_held(cx: &Cx<Regs>) -> bool {
    cx.regs(|regs| regs.is_holding())
}

/// Send a block with its start bit, CRC and end bit, and release the lines.
async fn block_send(cx: &Cx<Regs>, block: u32, shift: &mut Shift) -> Result<(), Halt> {
    let lines = cx.regs(|regs| regs.lines());
    lines_set(cx, 0);
    rising().await;
    let mut crcs = [0; 8];
    for left in (0..block).rev() {
        if shift.needs_word() {
            let Some(word) = cx.regs(|regs| regs.fifo.pop_front()) else {
                underrun(cx);
                while !cx.regs(|regs| regs.is_aborted) {
                    rising().await;
                }
                return cut(cx).await;
            };
            shift.word = word;
        }
        let byte = (shift.word >> (8 * (shift.count % 4))) as u8;
        shift.count += 1;
        let dcount = cx.regs(|regs| {
            regs.dcount -= 1;
            regs.dcount
        });
        for cycle in (0..8 / lines).rev() {
            let bits = byte >> (cycle * lines) & (u8::MAX >> (8 - lines));
            lines_set(cx, bits);
            crcs_take(&mut crcs, bits);
            if cycle == 0 && left > 0 && shift.needs_word() {
                cx.regs(|regs| {
                    regs.is_stalled = regs.fifo.is_empty() && regs.has_flow_control();
                });
            }
            rising().await;
            if is_aborted(cx, u64::from(dcount) * (8 / lines as u64) + cycle as u64) {
                return cut(cx).await;
            }
        }
    }
    for index in 0..16 {
        lines_set(cx, crcs_bits(&crcs, index));
        rising().await;
        if cx.regs(|regs| regs.dcount > 0) && is_aborted(cx, BLOCKS) {
            return cut(cx).await;
        }
    }
    lines_set(cx, u8::MAX);
    rising().await;
    cx.regs(|regs| {
        regs.wanted.data = [Drive::HighZ; 8];
        regs.period_after_block();
    });
    Ok(())
}

/// The FIFO is empty within a block. What is on the lines then, nobody says.
fn underrun(cx: &Cx<Regs>) {
    cx.regs(|regs| {
        regs.transfer_flag(TXUNDERR);
        regs.is_over = true;
        let lines = regs.lines();
        regs.wanted.data[..lines].fill(Drive::Unknown);
    });
}

/// Receive the CRC status of a block: whether it is "non-erroneous
/// transmission", 010.
async fn status(cx: &Cx<Regs>) -> Result<bool, Halt> {
    let mut waited = 0;
    loop {
        rising().await;
        waited += 1;
        if !d0(cx) {
            break;
        }
        if waited == STATUS {
            cx.regs(|regs| regs.transfer_flag(DTIMEOUT));
            return Err(Halt::Failed);
        }
    }
    let mut token = 0;
    for _ in 0..4 {
        rising().await;
        token = token << 1 | u8::from(d0(cx));
    }
    Ok(token == 0b0101)
}
