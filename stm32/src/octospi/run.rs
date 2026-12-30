//! What an OCTOSPI does over time: the jobs that its registers give it.

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;

use super::command::{Format, Stopped, Wires};
use super::{APMS, CSBOUND, FIFO, Job, PMM, Regs, SIOO, SMF, TCEN, TOF, Waiting, field, reg};

/// Do the jobs, one after the other.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    cx.access(Regs::rest);
    loop {
        let Some(job) = cx.regs(|regs| regs.job.take()) else {
            cx.written().await;
            continue;
        };
        // From an edge of the clock, which may only start.
        cx.until(cx.now() + 1).await;
        let mut wires = Wires::new(&cx);
        // A job that is stopped is over too, as `finish` finds.
        let _: Result<(), Stopped> = match job {
            Job::Indirect { format, address, bytes } => {
                indirect(&mut wires, &format, address, bytes).await
            }
            Job::Polling { format, address, bytes } => {
                polling(&mut wires, &format, address, bytes).await
            }
            Job::MemoryMapped { format } => memory_mapped(&mut wires, &format).await,
        };
        // A read of OCTOSPI_DR gets what there is, before an abort flushes it.
        cx.regs(|regs| regs.running = false);
        answer(&cx).await;
        cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.finish()));
    }
}

/// Answer the access that the bus waits for, if it can be.
async fn answer(cx: &Cx<Regs>) {
    let answer = cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.answer()));
    if let Some(answer) = answer {
        let access = cx.deferred().await;
        cx.answer(access, answer);
    }
}

/// Whether a command that goes on at `address` has to end there, at an NCS
/// boundary, "each time the LSB address is equal to 0xF" with a CSBOUND of 4
/// (section 28.4.7).
fn is_boundary(cx: &Cx<Regs>, address: Option<u32>) -> bool {
    let bound = cx.regs(|regs| field(regs.get(reg::DCR3), CSBOUND));
    bound > 0 && address.is_some_and(|address| u64::from(address).is_multiple_of(1 << bound))
}

/// The interface ends a read early, to go on with another command.
fn split(wires: &Wires) {
    if wires.rests_high() {
        let by = "an OCTOSPI's read in clock mode 3 that is split may lose a byte (ES0587 rev 6 \
                  section 2.3.2)";
        wires.cx.access(|_, bus| bus.report(Finding::erratum(bus.time(), by)));
    }
}

/// Carry out a command of indirect mode, or several if NCS boundaries split it.
async fn indirect(
    wires: &mut Wires<'_>,
    format: &Format,
    mut address: Option<u32>,
    mut left: Option<u64>,
) -> Result<(), Stopped> {
    loop {
        wires.select().await;
        let result = indirect_part(wires, format, &mut address, &mut left).await;
        wires.deselect().await;
        result?;
        if left == Some(0) {
            return Ok(());
        }
        if format.reads {
            split(wires);
        }
    }
}

/// Carry out a command until its data are through or it is split, and count
/// `address` and `left` on.
async fn indirect_part(
    wires: &mut Wires<'_>,
    format: &Format,
    address: &mut Option<u32>,
    left: &mut Option<u64>,
) -> Result<(), Stopped> {
    let cx = wires.cx;
    wires.phases(format, *address, true).await?;
    let mut is_first = true;
    while *left != Some(0) {
        if !std::mem::take(&mut is_first) && is_boundary(cx, *address) {
            return Ok(());
        }
        // Section 28.4.20: "When the FIFO stays full during a read operation,
        // or if the FIFO stays empty during a write operation, the operation
        // stalls and CLK stays low".
        let is_blocked = |regs: &mut Regs| {
            if format.reads { regs.fifo.len() == FIFO } else { regs.fifo.is_empty() }
        };
        if cx.regs(is_blocked) {
            wires.stall().await;
            while cx.regs(is_blocked) {
                wires.check()?;
                cx.written().await;
            }
            wires.resume();
        }
        if format.reads {
            let byte = wires.byte_in(format.data).await?;
            cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.fifo.push_back(byte)));
        } else {
            let byte = cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.fifo.pop_front()));
            wires.byte_out(byte.expect("the FIFO is not empty"), format.data).await?;
        }
        answer(cx).await;
        *address = address.map(|address| address.wrapping_add(1));
        *left = left.map(|left| left - 1);
    }
    Ok(())
}

/// Read the status again and again, until it matches with APMS set.
async fn polling(
    wires: &mut Wires<'_>,
    format: &Format,
    address: Option<u32>,
    bytes: u32,
) -> Result<(), Stopped> {
    let cx = wires.cx;
    loop {
        wires.select().await;
        let status = status_read(wires, format, address, bytes).await;
        wires.deselect().await;
        let (status, is_over) = (status?, cx.now());
        let matches = cx.access(|regs, bus| {
            regs.noting(bus, |regs, _| {
                regs.status = Some((status, true));
                let matches = regs.is_match(status);
                regs.flags |= if matches { SMF } else { 0 };
                matches && regs.cr & APMS != 0
            })
        });
        if matches {
            return Ok(());
        }
        // Section 28.7.13: PIR has the "number of CLK cycles between a read".
        let interval = u64::from(cx.regs(|regs| regs.get(reg::PIR))) * wires.period();
        while cx.now() < is_over + interval {
            wires.check()?;
            first([cx.until(is_over + interval), cx.written()]).await;
        }
        wires.check()?;
    }
}

/// Read the status once, its first byte the lowest.
async fn status_read(
    wires: &mut Wires<'_>,
    format: &Format,
    address: Option<u32>,
    bytes: u32,
) -> Result<u32, Stopped> {
    wires.phases(format, address, true).await?;
    let mut status = 0;
    for index in 0..bytes {
        status |= u32::from(wires.byte_in(format.data).await?) << (8 * index);
    }
    Ok(status)
}

/// Read the memory for the accesses to it, and what follows them, until the
/// interface is stopped.
async fn memory_mapped(wires: &mut Wires<'_>, format: &Format) -> Result<(), Stopped> {
    let cx = wires.cx;
    loop {
        wires.check()?;
        let Some(address) = cx.regs(Regs::read_start) else {
            cx.written().await;
            continue;
        };
        wires.select().await;
        let result = stream(wires, format, address).await;
        wires.deselect().await;
        if result? == Ended::Timeout {
            cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.flags |= TOF));
        }
    }
}

/// Why a read of memory-mapped mode ended.
#[derive(PartialEq, Eq)]
enum Ended {
    /// An access is to another address, or the memory is at its end.
    Over,
    /// The NCS boundary.
    Boundary,
    /// The timeout of OCTOSPI_LPTR.
    Timeout,
}

/// Read the memory from `address` on into the FIFO, for as long as it has room
/// and the accesses follow.
async fn stream(
    wires: &mut Wires<'_>,
    format: &Format,
    mut address: u32,
) -> Result<Ended, Stopped> {
    let cx = wires.cx;
    // Section 28.4.15: with SIOO, "the instruction is sent only for the first
    // command following a write to OCTOSPI_CCR."
    let instructs = cx.regs(|regs| {
        let was_sent = std::mem::replace(&mut regs.is_instruction_sent, true);
        regs.get(reg::CCR) & SIOO == 0 || !was_sent
    });
    wires.phases(format, Some(address), instructs).await?;
    let start = address;
    loop {
        if !cx.regs(|regs| regs.reads_on(address)) {
            return Ok(Ended::Over);
        }
        if address != start && is_boundary(cx, Some(address)) {
            split(wires);
            return Ok(Ended::Boundary);
        }
        if cx.regs(|regs| regs.fifo.len() == FIFO) {
            wires.stall().await;
            if is_timed_out(wires).await? {
                split(wires);
                return Ok(Ended::Timeout);
            }
            wires.resume();
            continue;
        }
        let byte = wires.byte_in(format.data).await?;
        cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.fifo.push_back(byte)));
        answer(cx).await;
        address += 1;
    }
}

/// Wait until the FIFO has room or an access is to another address, but with
/// TCEN no longer than the timeout. Returns whether that has passed.
///
/// Section 28.7.18: OCTOSPI_LPTR has "how many CLK cycles the OCTOSPI waits
/// after the clock becomes inactive and until it raises the NCS".
async fn is_timed_out(wires: &Wires<'_>) -> Result<bool, Stopped> {
    let cx = wires.cx;
    let timeout = cx.regs(|regs| {
        (regs.cr & TCEN != 0).then(|| u64::from(regs.get(reg::LPTR)) * wires.period())
    });
    let ends = timeout.map(|timeout| cx.now() + timeout);
    loop {
        wires.check()?;
        if !cx.regs(|regs| regs.fifo.len() == FIFO && !regs.has_missed()) {
            return Ok(false);
        }
        if ends.is_some_and(|ends| cx.now() >= ends) {
            return Ok(true);
        }
        first(ends.map(|ends| cx.until(ends)).into_iter().chain([cx.written()])).await;
    }
}

impl Regs {
    /// Whether `status` matches OCTOSPI_PSMAR under OCTOSPI_PSMKR: section
    /// 28.4.10.
    fn is_match(&self, status: u32) -> bool {
        let mask = self.get(reg::PSMKR);
        let equal = !(status ^ self.get(reg::PSMAR)) & mask;
        if self.cr & PMM == 0 { equal == mask } else { equal != 0 }
    }

    /// Whether the access that the bus waits for is one for which the read that
    /// goes on is of no use.
    fn has_missed(&self) -> bool {
        matches!(self.waiting, Some(Waiting::Memory(address, _)) if !self.has_next(address))
    }

    /// Whether a read of memory-mapped mode goes on with the byte at `address`.
    fn reads_on(&mut self, address: u32) -> bool {
        u64::from(address) < self.window_bytes() && !self.has_missed()
    }

    /// Where the next read of memory-mapped mode starts, if one does: at the
    /// address that the bus waits for, or after what the FIFO has.
    fn read_start(&mut self) -> Option<u32> {
        if let (true, Some(Waiting::Memory(address, _))) = (self.has_missed(), self.waiting) {
            self.fifo.clear();
            self.head = address;
        }
        let next = self.head + self.fifo.len() as u32;
        (self.fifo.len() < FIFO && self.reads_on(next)).then_some(next)
    }
}
