//! The USB as a host: its port, and the frame scheduler of section 71.4.6.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_proto::usb::Speed;
use microsim_proto::usb::packet::DataPid;

use super::endpoint::{Endpoint, Failure, NAK, VALID, Way};
use super::{
    DDISC, ERR, HOST, L2RES, PDWN, RST_DCON, Regs, SOF, SUSPEN, USBRST, WKUP, memory, undefined,
};
use crate::full_speed::host::transaction_time;
use crate::full_speed::{FRAME, pid};

pub mod bus;

/// The directions of the channels. That of channel n that transmits is at 2n,
/// and its other one after it, which is the order that the host serves them in.
const SLOTS: usize = 16;

fn slot_channel(slot: usize) -> (usize, Way) {
    (slot / 2, if slot.is_multiple_of(2) { Way::Tx } else { Way::Rx })
}

/// The port and the scheduler.
#[derive(Clone, Debug, Default)]
pub struct Host {
    /// That of the device on the bus.
    pub speed: Option<Speed>,
    /// The device has been reset, from when on there are frames.
    is_enabled: bool,
    /// The bus is suspended, or not yet resumed.
    is_quiet: bool,
    /// The host is sending, or waits for an answer.
    is_busy: bool,
    /// When the next frame starts.
    frame_due: Option<Time>,
    /// The periodic ones that have yet to have their turn in this frame.
    periodic: [bool; SLOTS],
    /// Where the round of the others goes on.
    next: usize,
    /// The one whose transaction is on the bus.
    runs: Option<usize>,
    /// Firmware has disabled it since.
    is_aborted: bool,
    /// How many transactions have failed in a row.
    failures: [u8; SLOTS],
}

/// What the host does next.
enum Next {
    Reset,
    Resume,
    /// The start of the frame with this number.
    Frame(u16),
    Transaction(Job),
    /// Nothing before then, if nothing changes.
    Wait(Option<Time>),
}

/// A transaction to do.
struct Job {
    slot: usize,
    /// The channel as the scheduler found it.
    channel: Endpoint,
    /// The data to send. Without any the host asks for some.
    data: Option<(DataPid, Vec<u8>)>,
}

/// How a transaction ended.
#[derive(Clone, Copy)]
enum Outcome {
    /// As it should, with this many bytes if it was for some.
    Done(Option<usize>),
    /// The same of an isochronous one whose data has an error.
    Damaged(usize),
    /// With data that the host already had.
    Repeated,
    /// With the status NAK or STALL.
    Refused(u32),
    Failed(Failure),
}

impl Job {
    fn way(&self) -> Way {
        slot_channel(self.slot).1
    }

    /// The index of its buffer descriptor.
    fn descriptor(&self) -> usize {
        let (n, way) = slot_channel(self.slot);
        2 * n + self.channel.descriptor(way)
    }
}

impl Regs {
    /// Whether it is a host whose transceiver is on.
    pub(super) fn is_hosting(&self) -> bool {
        self.cntr & (HOST | PDWN) == HOST
    }

    // ---- the port ----

    fn port_connect(&mut self, speed: Speed) {
        self.host = Host { speed: Some(speed), ..Host::default() };
        self.istr |= RST_DCON;
    }

    fn port_disconnect(&mut self, cycle: u64) {
        self.port_stop(cycle);
        self.istr |= RST_DCON | DDISC;
    }

    /// There is no device any more, or no host.
    fn port_stop(&mut self, cycle: u64) {
        self.host = Host::default();
        self.suspend_settle(cycle);
    }

    /// The reset is over, by the host itself.
    fn port_enable(&mut self, now: Time) {
        self.host.is_enabled = true;
        self.frames_resume(now);
    }

    /// Have frames start again.
    fn frames_resume(&mut self, now: Time) {
        self.host.is_quiet = false;
        self.host.frame_due = Some(now + FRAME);
    }

    /// Firmware has reset the channels with the bus.
    pub(super) fn channels_reset(&mut self) {
        let host = &mut self.host;
        (host.is_enabled, host.is_aborted, host.failures) = (false, true, [0; SLOTS]);
    }

    /// Have a suspend take effect if nothing is on the bus: "if any USB
    /// transaction is on-going at the time SUSPEN is set, suspend is entered at
    /// the end of the current transaction".
    pub(super) fn suspend_settle(&mut self, cycle: u64) {
        if self.cntr & SUSPEN != 0 && self.suspended_at.is_none() && !self.host.is_busy {
            self.suspended_at = Some(cycle);
            self.host.is_quiet = true;
        }
    }

    /// Something is on the suspended bus. Firmware answers it with L2RES.
    fn host_wake(&mut self) {
        self.istr |= WKUP;
        self.cntr &= !SUSPEN;
        self.suspended_at = None;
        self.sleeps &= !self.clock.runs;
    }

    /// Check a change of SUSPEN or L2RES, which has been made.
    pub(super) fn resume_check(&self, sets: u32, clears: u32) -> Result<(), PeripheralFault> {
        let is_suspended = self.host.is_quiet || clears & SUSPEN != 0;
        if self.host.speed.is_none() {
            return Ok(());
        }
        if sets & L2RES != 0 && !is_suspended {
            return undefined("L2RES of USB_CNTR in host mode on a bus that is not suspended");
        }
        if clears & SUSPEN != 0 && self.cntr & L2RES == 0 {
            return undefined("SUSPEN of USB_CNTR cleared in host mode without L2RES");
        }
        Ok(())
    }

    /// Take a write of USB_CHEPnR.
    pub(super) fn channel_write(&mut self, n: usize, value: u32) -> Result<(), PeripheralFault> {
        self.endpoints[n].channel_write(value)?;
        if let Some(slot) = self.host.runs {
            let (runs, way) = slot_channel(slot);
            self.host.is_aborted |= runs == n && self.endpoints[n].status(way) != VALID;
        }
        Ok(())
    }

    // ---- the scheduler ----

    fn host_next(&mut self, speed: Speed, cx: &BusCx) -> Result<Next, PeripheralFault> {
        self.host.is_busy = false;
        self.suspend_settle(cx.cycle);
        let next = self.host_choose(speed, cx)?;
        self.host.is_busy = !matches!(next, Next::Wait(_));
        Ok(next)
    }

    fn host_choose(&mut self, speed: Speed, cx: &BusCx) -> Result<Next, PeripheralFault> {
        let now = cx.time();
        if !self.clock.runs {
            return Ok(Next::Wait(None));
        }
        if self.cntr & USBRST != 0 {
            return Ok(Next::Reset);
        }
        if self.cntr & L2RES != 0 {
            return Ok(Next::Resume);
        }
        if !self.host.is_enabled {
            if (0..SLOTS).any(|slot| self.is_ready(slot)) {
                return undefined("a channel of the USB for a device that has not been reset");
            }
            return Ok(Next::Wait(None));
        }
        if self.host.is_quiet {
            return Ok(Next::Wait(None));
        }
        let end = self.host.frame_due.expect("there are frames");
        if end <= now {
            return Ok(Next::Frame(self.frame_start(end)));
        }
        let job = self.job_take(speed, end - now, cx)?;
        Ok(job.map_or(Next::Wait(Some(end)), Next::Transaction))
    }

    /// Start the frame that is due at `due`, and return its number.
    ///
    /// It starts with "all periodic channels which were active (STAT bits
    /// VALID) at the start of frame", and the others follow "from CH#1 to
    /// CH#8".
    fn frame_start(&mut self, due: Time) -> u16 {
        self.istr |= SOF;
        self.frames.number = (self.frames.number + 1) & 0x7FF;
        self.endpoints.iter_mut().for_each(Endpoint::channel_retry);
        let is_periodic = |slot| self.is_ready(slot) && self.endpoints[slot / 2].is_periodic();
        self.host.periodic = std::array::from_fn(is_periodic);
        self.host.next = 0;
        self.host.frame_due = Some(due + FRAME);
        self.frames.number
    }

    /// Whether firmware has enabled the channel's direction.
    fn is_ready(&self, slot: usize) -> bool {
        let (n, way) = slot_channel(slot);
        self.endpoints[n].status(way) == VALID
    }

    /// Take the next transaction that fits in the rest of the frame.
    fn job_take(
        &mut self,
        speed: Speed,
        rest: Time,
        cx: &BusCx,
    ) -> Result<Option<Job>, PeripheralFault> {
        while let Some(slot) = self.host.periodic.iter().position(|&waits| waits) {
            self.host.periodic[slot] = false;
            if self.is_ready(slot) {
                // One that does not fit waits for the next frame.
                if let Some(job) = self.job(slot, speed, rest, cx)? {
                    return Ok(Some(job));
                }
            }
        }
        for slot in (0..SLOTS).map(|n| (self.host.next + n) % SLOTS) {
            if !self.is_ready(slot) || self.endpoints[slot / 2].is_periodic() {
                continue;
            }
            let (n, way) = slot_channel(slot);
            // A double-buffered one waits for firmware to take a buffer.
            if self.endpoints[n].answer(way)? != NAK {
                // "Pending transactions which have not been serviced ahead of
                // the security window" are for the next frame.
                let job = self.job(slot, speed, rest, cx)?;
                if job.is_some() {
                    self.host.next = (slot + 1) % SLOTS;
                }
                return Ok(job);
            }
        }
        Ok(None)
    }

    /// The transaction of the channel's direction at `slot`, if it takes no
    /// more time than `rest`.
    fn job(
        &mut self,
        slot: usize,
        speed: Speed,
        rest: Time,
        cx: &BusCx,
    ) -> Result<Option<Job>, PeripheralFault> {
        let (n, way) = slot_channel(slot);
        let channel = self.endpoints[n];
        channel.answer(way)?;
        let mut job = Job { slot, channel, data: None };
        let is_isochronous = channel.is_isochronous();
        let most = if is_isochronous { memory::SIZE } else { memory::MAX_PACKET };
        self.memory_follow(cx);
        let bytes = if way == Way::Tx {
            let data = self.memory.packet(job.descriptor(), most)?;
            let bytes = data.len();
            if is_isochronous {
                memory::isochronous_check(bytes)?;
            }
            if channel.is_setup() && bytes != 8 {
                return undefined("a SETUP of the USB whose data is not eight bytes");
            }
            let toggle = !channel.is_setup() && !is_isochronous && channel.toggle(way);
            job.data = Some((pid(toggle), data));
            bytes
        } else {
            self.memory.room(job.descriptor())?.min(most)
        };
        if transaction_time(speed, bytes as u32) > rest {
            return Ok(None);
        }
        (self.host.runs, self.host.is_aborted) = (Some(slot), false);
        Ok(Some(job))
    }

    /// The transaction has ended. What firmware has disabled in the meantime
    /// stays as it is: "it is regularly terminated on the USB but the relative
    /// VTRX interrupt is not generated".
    fn job_end(&mut self, job: &Job, outcome: Outcome, now: Time) {
        self.host.runs = None;
        let failures = &mut self.host.failures[job.slot];
        *failures = match outcome {
            Outcome::Failed(_) => failures.saturating_add(1),
            _ => 0,
        };
        let is_third = *failures >= 3;
        if matches!(outcome, Outcome::Failed(_) | Outcome::Damaged(_)) {
            self.istr |= ERR;
        }
        if self.host.is_aborted {
            return;
        }
        let way = job.way();
        let channel = &mut self.endpoints[job.slot / 2];
        match outcome {
            Outcome::Done(None) => channel.channel_ended(way),
            Outcome::Done(Some(count)) => {
                self.memory.count_set(job.descriptor(), count, now);
                channel.channel_ended(way);
            }
            Outcome::Damaged(count) => {
                self.memory.count_set(job.descriptor(), count, now);
                channel.channel_ended(way);
                channel.channel_failed(way, Failure::Data, false);
            }
            Outcome::Repeated => {}
            Outcome::Refused(answer) => channel.channel_refused(way, answer),
            Outcome::Failed(failure) => channel.channel_failed(way, failure, is_third),
        }
    }
}
