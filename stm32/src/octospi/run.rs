//! What an OCTOSPI does over time: the jobs that its registers give it.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::{Finding, PeripheralFault};

use super::command::{Format, Stopped, Unit, Wires};
use super::{APMS, CSBOUND, Job, PMM, Regs, SIOO, SMF, TCEN, TOF, Waiting, field, reg};
use crate::octospim;

/// Do the jobs, one after the other.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    cx.access(|regs, bus| {
        regs.pins.release(bus);
        regs.rest(bus);
        octospim::disable(regs.index, bus);
    });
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
            Job::MemoryMapped => memory_mapped(&mut wires).await,
            Job::FreeRunning => wires.run_free().await,
        };
        // A read of OCTOSPI_DR gets what there is, before an abort flushes it.
        cx.regs(|regs| regs.running = false);
        answer(&cx).await;
        cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.finish()));
    }
}

/// Answer the access that the bus waits for, if it can be.
async fn answer(cx: &Cx<Regs>) {
    let answer = cx.access(|regs, bus| regs.noting(bus, Regs::answer));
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

/// End a command for the refresh of the memory or for the other OCTOSPI, which
/// has `moved` data.
///
/// Section 28.4.7: "The refresh value must be greater than the minimal
/// transaction size in terms of number of cycles", and so must MAXTRAN.
fn cut_split(wires: &Wires, moved: bool) -> Result<(), Stopped> {
    if moved {
        return Ok(());
    }
    wires.cx.fault(PeripheralFault::Undefined {
        what: "an OCTOSPI's or HSPI's REFRESH or MAXTRAN (DCR4, DCR3) that is too short for a \
               command with data",
    });
    Err(Stopped)
}

/// The interface ends a read early, to go on with another command.
fn split(wires: &Wires, format: &Format) {
    if format.reads && !format.is_double && wires.rests_high() {
        let by = "an OCTOSPI's or HSPI's read in clock mode 3 that is split may lose a byte \
                  (ES0587 rev 6 section 2.3.2)";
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
        wires.select(format).await?;
        let result = indirect_part(wires, format, &mut address, &mut left).await;
        wires.deselect(format).await;
        result?;
        if left == Some(0) {
            return Ok(());
        }
        split(wires, format);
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
    let even = address.map(|address| address & !(format.unit() as u32 - 1));
    wires.phases(format, even, true).await?;
    let (mut is_first, mut moved) = (true, false);
    while *left != Some(0) {
        if !std::mem::take(&mut is_first) && is_boundary(cx, *address) {
            return Ok(());
        }
        if wires.is_cut(format) {
            return cut_split(wires, moved);
        }
        // The bytes of the next unit: one of two at an odd address, or at the
        // end.
        let first = address.map_or(0, |address| address as usize % format.unit());
        let bytes = left.unwrap_or(u64::MAX).min((format.unit() - first) as u64);
        let count = bytes as usize;
        // Section 28.4.20: "When the FIFO stays full during a read operation,
        // or if the FIFO stays empty during a write operation, the operation
        // stalls and CLK stays low".
        let is_blocked = |regs: &mut Regs| {
            if format.reads {
                regs.fifo.len() + count > regs.interface.fifo
            } else {
                regs.fifo.len() < count
            }
        };
        if cx.regs(is_blocked) {
            wires.stall().await;
            while cx.regs(is_blocked) {
                wires.check()?;
                let cut = wires.cut_at();
                if cut.is_some_and(|at| cx.now() >= at) {
                    return Ok(());
                }
                written_or_at(cx, cut).await;
            }
            wires.resume();
            if wires.is_cut(format) {
                return Ok(());
            }
        }
        if format.reads {
            let data = wires.data_in(format).await?;
            cx.access(|regs, bus| {
                regs.noting(bus, |regs, _| regs.fifo.extend(data.into_iter().flatten()));
            });
        } else {
            let data =
                cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.unit_take(first, count)));
            wires.data_out(format, data).await?;
        }
        answer(cx).await;
        *address = address.map(|address| address.wrapping_add(count as u32));
        *left = left.map(|left| left - bytes);
        moved = true;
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
        wires.select(format).await?;
        let status = status_read(wires, format, address, bytes).await;
        wires.deselect(format).await;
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
    let (mut status, mut read) = (0, 0);
    while read < bytes {
        for byte in wires.data_in(format).await?.into_iter().flatten() {
            status |= u32::from(byte) << (8 * read);
            read += 1;
        }
    }
    Ok(status)
}

/// Read and write the memory for the accesses to it, and read what follows
/// them, until the interface is stopped.
async fn memory_mapped(wires: &mut Wires<'_>) -> Result<(), Stopped> {
    let cx = wires.cx;
    loop {
        wires.check()?;
        let (address, format) = if let Some(address) = cx.regs(|regs| regs.write_start()) {
            (address, cx.regs(|regs| regs.write_format()))
        } else if let Some(address) = cx.regs(Regs::read_start) {
            (address, cx.regs(|regs| regs.format()))
        } else {
            cx.written().await;
            continue;
        };
        let format = match format {
            Ok(format) => format,
            // The access that asked for it has checked it, but MSEL may change
            // while BUSY is set.
            Err(fault) => {
                cx.fault(fault);
                return Err(Stopped);
            }
        };
        wires.select(&format).await?;
        let result = if format.reads {
            stream(wires, &format, address).await
        } else {
            write_stream(wires, &format, address).await
        };
        wires.deselect(&format).await;
        cx.regs(Regs::write_note);
        if result? == Ended::Timeout {
            cx.access(|regs, bus| regs.noting(bus, |regs, _| regs.flags |= TOF));
        }
    }
}

/// Why a command of memory-mapped mode ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Ended {
    /// An access is to another address, or the memory is at its end.
    Over,
    /// The NCS boundary, the refresh of the memory, or the other OCTOSPI.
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
            split(wires, format);
            return Ok(Ended::Boundary);
        }
        if wires.is_cut(format) {
            cut_split(wires, address != start)?;
            split(wires, format);
            return Ok(Ended::Boundary);
        }
        let is_blocked = |regs: &mut Regs| {
            regs.fifo.len() + format.unit() > regs.interface.fifo
                && !regs.is_writing
                && !regs.has_missed()
        };
        if cx.regs(is_blocked) {
            wires.stall().await;
            if let Some(ended) = wait_end(wires, is_blocked).await? {
                split(wires, format);
                return Ok(ended);
            }
            wires.resume();
            continue;
        }
        let (data, wrong) = wires.data_ahead(format).await?;
        cx.access(|regs, bus| {
            regs.noting(bus, |regs, _| {
                // A write may have taken the FIFO meanwhile.
                if !regs.is_writing {
                    regs.fifo.extend(data.into_iter().flatten());
                    let wrong = wrong.into_iter();
                    regs.wrong.extend(wrong.map(|(byte, it)| (address + byte as u32, it)));
                }
            });
        });
        answer(cx).await;
        address += format.unit() as u32;
    }
}

/// Write what the FIFO has to the memory, from `address` on, for as long as the
/// accesses follow.
async fn write_stream(
    wires: &mut Wires<'_>,
    format: &Format,
    mut address: u32,
) -> Result<Ended, Stopped> {
    let cx = wires.cx;
    let unit = format.unit();
    wires.phases(format, Some(address & !(unit as u32 - 1)), true).await?;
    let start = address;
    loop {
        let is_waiting = |regs: &mut Regs| regs.write_step(address, unit) == Step::Wait;
        let mut waited = None;
        if cx.regs(is_waiting) {
            wires.stall().await;
            cx.regs(Regs::write_note);
            waited = wait_end(wires, is_waiting).await?;
        }
        let count = match cx.regs(|regs| regs.write_step(address, unit)) {
            Step::Over => return Ok(Ended::Over),
            Step::Send(count) => count,
            // The first bytes of a cycle, whose others do not come.
            Step::Wait => match cx.regs(|regs| regs.fifo.len()) {
                0 => return Ok(waited.unwrap_or(Ended::Timeout)),
                held => held,
            },
        };
        if address != start && is_boundary(cx, Some(address)) {
            return Ok(Ended::Boundary);
        }
        wires.resume();
        if wires.is_cut(format) && waited != Some(Ended::Boundary) {
            cut_split(wires, address != start)?;
            return Ok(Ended::Boundary);
        }
        let first = address as usize % unit;
        let data = cx.access(|regs, bus| {
            regs.noting(bus, |regs, _| {
                regs.head += count as u32;
                regs.unit_take(first, count)
            })
        });
        address += count as u32;
        wires.data_out(format, data).await?;
        answer(cx).await;
        if first + count < unit {
            // The memory is past the byte that was left out.
            return Ok(waited.unwrap_or(Ended::Over));
        }
    }
}

/// What a command that writes the memory does next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Step {
    /// Send so many bytes.
    Send(usize),
    /// Wait for more.
    Wait,
    /// End, as what comes next needs another command.
    Over,
}

/// Wait for an access, or for the other OCTOSPI to ask for the bus, until `at`
/// at the latest if that is given.
async fn written_or_at(cx: &Cx<Regs>, at: Option<u64>) {
    let bus = cx.regs(|regs| regs.bus_changed).map(|net| cx.changed(net));
    first(at.map(|at| cx.until(at)).into_iter().chain(bus).chain([cx.written()])).await;
}

/// Wait while the interface `is_blocked`, but with TCEN no longer than the
/// timeout, and no longer than the refresh of the memory or the other OCTOSPI
/// allows. Returns which
/// of them has passed.
///
/// Section 28.7.18: OCTOSPI_LPTR has "how many CLK cycles the OCTOSPI waits
/// after the clock becomes inactive and until it raises the NCS".
async fn wait_end(
    wires: &Wires<'_>,
    is_blocked: impl Fn(&mut Regs) -> bool,
) -> Result<Option<Ended>, Stopped> {
    let cx = wires.cx;
    let timeout = cx.regs(|regs| {
        (regs.cr & TCEN != 0).then(|| u64::from(regs.get(reg::LPTR)) * wires.period())
    });
    let timeout = timeout.map(|timeout| (cx.now() + timeout, Ended::Timeout));
    loop {
        let cut = wires.cut_at().map(|at| (at, Ended::Boundary));
        let ends = timeout.into_iter().chain(cut).min_by_key(|&(at, _)| at);
        wires.check()?;
        if !cx.regs(&is_blocked) {
            return Ok(None);
        }
        if let Some((_, ended)) = ends.filter(|&(at, _)| cx.now() >= at) {
            return Ok(Some(ended));
        }
        written_or_at(cx, ends.map(|(at, _)| at)).await;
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
        matches!(self.waiting, Some(Waiting::Memory(address, ..)) if !self.has_next(address))
    }

    /// Whether a read of memory-mapped mode goes on with the byte at `address`.
    fn reads_on(&mut self, address: u32) -> bool {
        !self.is_writing && u64::from(address) < self.window_bytes() && !self.has_missed()
    }

    /// Where the next read of memory-mapped mode starts, if one does: at the
    /// address that the bus waits for, or after what the FIFO has.
    fn read_start(&mut self) -> Option<u32> {
        if let Some(Waiting::Memory(address, ..)) = self.waiting
            && (self.is_writing || self.has_missed())
        {
            self.memory_read_from(address);
        }
        let next = self.head + self.fifo.len() as u32;
        (self.fifo.len() < self.interface.fifo && self.reads_on(next)).then_some(next)
    }

    /// Where the next write of memory-mapped mode starts, if there is one.
    fn write_start(&self) -> Option<u32> {
        (self.is_writing && !self.fifo.is_empty()).then_some(self.head)
    }

    /// What a write of memory-mapped mode does that has come to `address`, with
    /// `unit` bytes in a cycle of CLK.
    fn write_step(&self, address: u32, unit: usize) -> Step {
        let next = self.head + self.fifo.len() as u32;
        let goes_on = match self.waiting {
            None => true,
            Some(Waiting::MemoryWrite(address, ..)) => address == next,
            Some(_) => false,
        };
        let needed = unit - address as usize % unit;
        match self.fifo.len() {
            0 if goes_on => Step::Wait,
            0 => Step::Over,
            _ if self.head != address => Step::Over,
            held if held >= needed => Step::Send(needed),
            _ if goes_on => Step::Wait,
            held => Step::Send(held),
        }
    }

    /// Note that what was taken from the FIFO is in the memory.
    fn write_note(&mut self) {
        self.is_sending = self.is_writing && !self.fifo.is_empty();
    }

    /// Take the `count` next bytes of a write from the FIFO, of which the first
    /// is number `first` of its cycle of CLK.
    fn unit_take(&mut self, first: usize, count: usize) -> Unit {
        let mut unit = Unit::default();
        for byte in &mut unit[first..first + count] {
            *byte = self.fifo.pop_front();
        }
        unit
    }
}
