//! The lines of the SAI: MCLK, and the frames of each block as a master or a
//! slave.
//!
//! The lines change at one edge of SCK and are read at the other, as CKSTR has
//! it. A master counts the kernel clock for both. A slave acts as the edges of
//! SCK come, without the kernel clock, like the shift register that it has.

use std::future::{Future, poll_fn};
use std::pin::pin;
use std::task::Poll;

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, NetId, Square};
use microsim_core::sim::{Time, first};
use microsim_core::units::Frequency;

use super::{AFSDET, BY, Block, Format, LFSDET, Regs, SYNCHRONOUS, fastest, is_low};
use crate::{supply, u5};

/// Run both blocks.
pub(super) async fn behaviour(cx: Cx<Regs>) {
    let mut clocks = [0, 1].map(|index| Box::pin(mclk(cx, index)));
    let mut blocks = [0, 1].map(|index| Box::pin(block(cx, index)));
    poll_fn(|context| {
        // MCLK starts with a block, and ends with it.
        for clock in &mut clocks {
            let _: Poll<()> = clock.as_mut().poll(context);
        }
        for block in &mut blocks {
            let _: Poll<()> = block.as_mut().poll(context);
        }
        for clock in &mut clocks {
            let _: Poll<()> = clock.as_mut().poll(context);
        }
        Poll::<()>::Pending
    })
    .await;
}

/// Wait until the block is as `is` has it, by a write or by another of the
/// futures.
async fn when(cx: Cx<Regs>, index: usize, is: impl Fn(&Block) -> bool) {
    let mut written = pin!(cx.written());
    poll_fn(|context| {
        loop {
            if cx.regs(|regs| is(&regs.blocks[index])) {
                return Poll::Ready(());
            }
            if written.as_mut().poll(context).is_pending() {
                return Poll::Pending;
            }
            written.set(cx.written());
        }
    })
    .await;
}

/// Make MCLK while the registers have it. It starts at an edge of the kernel
/// clock, and ends after a whole period: "there are no spurs" (section 69.4.8).
async fn mclk(cx: Cx<Regs>, index: usize) {
    let driver = cx.regs(|regs| regs.blocks[index].pins.mclk);
    cx.drive(driver, Drive::Low);
    loop {
        when(cx, index, Block::has_mclk).await;
        cx.until(cx.now() + 1).await;
        let (since, cycles) = (cx.now(), cx.regs(|regs| regs.blocks[index].mclk_cycles()));
        let (hz, from) = cx.nets(|_, clock| (clock.hz(), clock.time_of_edge(since)));
        let square = Square::new(Frequency::from_hz(hz), from);
        let divider = u32::try_from(cycles).expect("MCKDIV has six bits");
        cx.drive(driver, Drive::Clock(square.divided_by(divider)));
        cx.regs(|regs| regs.blocks[index].mclk_since = Some(since));
        when(cx, index, |block| !block.has_mclk()).await;
        let end = since + (cx.now() - since + 1).next_multiple_of(cycles);
        // At the end itself the next rising edge would come first, and last for
        // no time at all. An undivided clock has no cycle before it.
        cx.until(end - u64::from(cycles > 1)).await;
        cx.drive(driver, Drive::Low);
        cx.until(end).await;
        cx.access(|regs, bus| {
            regs.blocks[index].mclk_since = None;
            regs.note(bus);
        });
    }
}

async fn block(cx: Cx<Regs>, index: usize) {
    loop {
        when(cx, index, Block::is_enabled).await;
        let mut lines = Lines::new(cx, index);
        if cx.regs(|regs| regs.blocks[index].is_master()) {
            lines.master().await;
        } else {
            lines.slave().await;
        }
        cx.access(|regs, bus| regs.stop(index, bus));
    }
}

/// The frames of a block while it is enabled.
struct Lines {
    cx: Cx<Regs>,
    index: usize,
    format: Format,
    receives: bool,
    /// The time of the last edge at which SD was read.
    read_at: Option<Time>,
}

impl Lines {
    fn new(cx: Cx<Regs>, index: usize) -> Lines {
        let (format, receives) = cx.regs(|regs| {
            let block = &regs.blocks[index];
            (Format::of(block), block.receives())
        });
        Lines { cx, index, format, receives, read_at: None }
    }

    fn block<T>(&self, access: impl FnOnce(&mut Block) -> T) -> T {
        self.cx.regs(|regs| access(&mut regs.blocks[self.index]))
    }

    /// Change the block, with what follows from it.
    fn change<T>(&self, change: impl FnOnce(&mut Block) -> T) -> T {
        self.cx.access(|regs, bus| {
            let result = change(&mut regs.blocks[self.index]);
            regs.note(bus);
            result
        })
    }

    fn ends(&self) -> bool {
        self.block(|block| block.ends)
    }

    fn time(&self) -> Time {
        self.cx.access(|_, bus| bus.moment())
    }

    /// Put `bit` of a frame on SD, if the block sends, or what SD has between
    /// two frames.
    fn shift(&self, bit: Option<u32>) {
        let Some(bit) = bit.filter(|_| !self.receives) else { return };
        let level = self.change(|block| block.bit_send(bit));
        let drive = match level {
            Some(true) => Drive::High,
            Some(false) => Drive::Low,
            None => Drive::HighZ,
        };
        self.cx.drive(self.block(|block| block.pins.sd), drive);
    }

    /// Read `bit` of a frame from SD, if the block receives.
    fn read(&mut self, bit: Option<u32>) {
        let Some(bit) = bit.filter(|_| self.receives) else { return };
        let (sd, is_read) = self.block(|block| (block.pins.sd_in, block.bit_is_read(bit)));
        let level = is_read && self.level(sd) == Some(true);
        if is_read {
            self.read_at = Some(self.time());
        }
        self.change(|block| block.bit_take(bit, level));
    }

    /// What `net` carries, where a level that is neither high nor low is a
    /// finding.
    fn level(&self, net: NetId) -> Option<bool> {
        let level = self.cx.level(net);
        if let Some(finding) = Finding::unclear_input(level, net, self.time(), BY) {
            self.cx.report(finding);
        }
        level.bit()
    }

    /// Report a change of `net` within `setup` before or `hold` after `edge`,
    /// once the latter is over.
    fn input_check(&self, net: NetId, edge: Time, setup: Time, hold: Time) {
        let finding = self.cx.nets(|nets, _| {
            let change = nets.changes_in(net, ..edge + hold).next_back()?;
            if change.time >= edge {
                Some(Finding::hold_time(net, change.time, BY))
            } else if change.time + setup > edge {
                Some(Finding::setup_time(net, change.time, BY))
            } else {
                None
            }
        });
        if let Some(finding) = finding {
            self.cx.report(finding);
        }
    }

    /// Check SD at the edge where it was last read: tsu(SD) and th(SD) of
    /// DS14216 rev 5 table 137 and DS13086 rev 10 table 151.
    fn sd_check(&mut self, setup: Time, hold: Time) {
        if let Some(edge) = self.read_at.take() {
            self.input_check(self.block(|block| block.pins.sd_in), edge, setup, hold);
        }
    }

    // ---- a master ----

    async fn master(&mut self) {
        let cx = self.cx;
        let (pins, cycles, mclk_cycles, since) = self.block(|block| {
            (block.pins.clone(), block.sck_cycles(), block.mclk_cycles(), block.mclk_since)
        });
        // SCK has the edges of MCLK, where there is one.
        let mut edge = cx.now() + 1;
        if let Some(since) = since.filter(|&since| since < edge) {
            edge = since + (edge - since).next_multiple_of(mclk_cycles);
        }
        // DS13086 rev 10 table 151 and DS14216 rev 5 table 137: th(SD_A_MR).
        let hold = cx.access(|_, bus| if u5::is_u585(bus) { 1 } else { 2 });
        let Format { bits, early, active_high, samples_rising, .. } = self.format;
        let started = edge;
        let level = |high| if high { Drive::High } else { Drive::Low };
        // The bit of the frame under way, and whether the next one follows.
        let (mut bit, mut follows) = (None::<u32>, false);
        loop {
            cx.until(edge).await;
            bit = match bit.map(|bit| bit + 1) {
                Some(bit) if bit < bits => Some(bit),
                // A frame has started with its FS.
                _ if follows && (early || !self.ends()) => Some(0),
                _ => None,
            };
            // A frame follows if the block was not disabled before its FS, and
            // the first also waits for a sample.
            let is_due = match bit {
                None => self.receives || self.block(|block| !block.fifo.is_empty()),
                Some(bit) => bit + 1 == bits,
            };
            follows = is_due && !self.ends();
            if bit.is_none() {
                if self.ends() {
                    return;
                }
                // SCK runs for a cycle before the first FS.
                follows &= edge > started;
                if follows && !early {
                    (bit, follows) = (Some(0), false);
                }
            }
            let sync = match bit {
                Some(bit) => self.format.sync_at(bit, follows),
                None => follows,
            };
            cx.drive(pins.sck, level(!samples_rising));
            cx.drive(pins.fs, level(sync == active_high));
            self.shift(bit);
            cx.until(edge + cycles.div_ceil(2)).await;
            cx.drive(pins.sck, level(samples_rising));
            self.read(bit);
            edge += cycles;
            cx.until(edge).await;
            self.sd_check(Time::from_ns(4), Time::from_ns(hold));
        }
    }

    // ---- a slave ----

    async fn slave(&mut self) {
        let cx = self.cx;
        // The nets of SCK and FS, and the cycles of an SCK that does not come
        // from a pin.
        let (sck, fs, cycles) = cx.regs(|regs| {
            let (block, other) = (&regs.blocks[self.index], &regs.blocks[1 - self.index]);
            let source = if block.cr1 & SYNCHRONOUS != 0 { other } else { block };
            match source.is_master() {
                true => (source.pins.sck_out, source.pins.fs_out, Some(source.sck_cycles())),
                false => (source.pins.sck_in, source.pins.fs_in, None),
            }
        });
        let Format { early, active_high, samples_rising, .. } = self.format;
        let is_active = |high: bool| high == active_high;
        let mut sck_was = cx.level(sck).bit();
        let mut track = Track {
            format: self.format,
            was_active: cx.level(fs).bit().is_none_or(is_active),
            bit: None,
            follows: false,
            is_due: false,
        };
        // When FS was last read, and when SCK last had an edge at which the
        // lines change.
        let (mut fs_read_at, mut shifted_at) = (None, None);
        // When the frame is over if the master stops with it. "the one that is
        // the master must be disabled first" (section 69.4.15), and then no
        // edge ends the last bit of this block.
        let mut over = None;
        loop {
            let end = over.filter(|_| self.ends()).map(|over| cx.until(over));
            let waits = [cx.changed(sck), cx.changed(fs), cx.written()];
            first(waits.into_iter().chain(end)).await;
            let is_over = track.bit.is_none() || over.is_some_and(|over| cx.now() >= over);
            if is_over && self.ends() {
                return;
            }
            let level = cx.level(sck).bit();
            if level.is_none() && cycles.is_some() {
                // The other block has stopped, and released SCK.
                continue;
            }
            // FS comes after the edge at which it changes, and with it the
            // frame if it is not early.
            let starts = !early && cx.level(fs).bit().is_some_and(is_active);
            if level == sck_was {
                if level == Some(!samples_rising) && track.start(starts) {
                    self.shift(track.bit);
                }
                continue;
            }
            let was = std::mem::replace(&mut sck_was, level);
            let (Some(_), Some(high)) = (was, self.level(sck)) else { continue };
            if high == samples_rising {
                let active = self.level(fs).map(is_active);
                fs_read_at = Some(self.time());
                let flags = track.read(active, self.ends());
                self.change(|block| block.flags |= flags);
                self.read(track.bit);
                let is_last = track.bit == Some(self.format.bits - 1);
                over = cycles.filter(|_| is_last).map(|cycles| cx.now() + cycles);
                continue;
            }
            over = None;
            self.sd_check(Time::from_ns(3), Time::from_ns(1));
            if let Some(edge) = fs_read_at.take().filter(|_| cycles.is_none()) {
                self.input_check(fs, edge, Time::from_ps(2_500), Time::from_ns(1));
            }
            self.period_check(sck, shifted_at.replace(self.time()));
            if track.shift() {
                if self.ends() {
                    return;
                }
                self.rest();
            }
            track.start(starts);
            self.shift(track.bit);
        }
    }

    /// Have SD as between two frames.
    fn rest(&self) {
        self.cx.access(|regs, bus| regs.outputs_rest(self.index, bus));
    }

    /// Report an SCK that is faster than DS14216 rev 5 table 137 has it, or
    /// than half of the APB clock: "PCLK APB frequency must be higher than
    /// twice the bit rate clock frequency" (RM0456 rev 7 section 69.4.4).
    fn period_check(&self, sck: NetId, last: Option<Time>) {
        let Some(last) = last else { return };
        let period = self.time() - last;
        let limit = self.cx.access(|regs, bus| {
            let is_low = is_low(supply::vdd(bus));
            fastest(regs.blocks[self.index].cr1, is_low, u5::is_u585(bus)).min(regs.pclk(bus) / 2)
        });
        // To the picosecond of a clock that is just that fast.
        if u128::from(period.as_ps() + 1) * u128::from(limit) < 1_000_000_000_000 {
            self.cx.report(Finding::clock_frequency(sck, self.time(), BY));
        }
    }
}

/// Where a slave is in the frames, by FS.
struct Track {
    format: Format,
    /// Whether FS was active at the last edge that reads: "The start of the
    /// frame is edge sensitive" (section 69.4.6).
    was_active: bool,
    /// The bit of the frame under way.
    bit: Option<u32>,
    /// FS has announced a frame, which starts with the next bit.
    follows: bool,
    /// A frame is over, and the next one is to start with this bit.
    is_due: bool,
}

impl Track {
    /// Go on to the next bit, and return whether the frame is over with none
    /// that follows.
    fn shift(&mut self) -> bool {
        let is_over = self.bit == Some(self.format.bits - 1);
        self.bit = self.bit.map(|bit| bit + 1).filter(|_| !is_over);
        self.is_due = is_over && !self.format.early;
        is_over
    }

    /// Start a frame if FS announced it, or if it is between two frames and FS
    /// `is_active` now, and was not. Returns whether it did.
    fn start(&mut self, is_active: bool) -> bool {
        let starts = self.bit.is_none() && (is_active && !self.was_active || self.follows);
        if starts {
            self.bit = Some(0);
            (self.follows, self.is_due) = (false, false);
        }
        starts
    }

    /// Take FS at an edge that reads, unless nobody can tell its level, and
    /// return the flags that it sets.
    fn read(&mut self, active: Option<bool>, ends: bool) -> u32 {
        let active = active.unwrap_or(self.was_active);
        let begins = !std::mem::replace(&mut self.was_active, active) && active;
        let is_late = std::mem::take(&mut self.is_due);
        // The bit with which FS comes.
        let first = if self.format.early { self.format.bits - 1 } else { 0 };
        let is_first = self.bit == Some(first);
        if self.bit.is_some() && !is_first {
            return if begins { AFSDET } else { 0 };
        }
        let is_late = if self.format.early {
            self.follows = begins;
            is_first && !begins && !ends
        } else {
            self.bit.is_none() && is_late
        };
        if is_late { LFSDET } else { 0 }
    }
}
