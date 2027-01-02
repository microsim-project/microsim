//! Host mode: the port, the channels and the two request queues, with
//! their registers. RM0456 rev 7 sections 72.7, 72.15.20 to 72.15.31 and
//! 72.16.4.

use std::collections::VecDeque;

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::usb::packet::DataPid;
use microsim_proto::usb::{Speed, TestMode};

use super::fifo::{self, Entry, Status, Transmit, words};
use super::registers::{
    CMOD, DISCINT, DMAEN, FDMOD, FHMOD, FORCEHOSTPD, HCINT, HPRTINT, IPXFR, NPTXFE, PHYLPC, PTXFE,
    PTXFELVL, RXFLVL, SOF, STPPCLK, TXFELVL, WKUPINT, known_check, reg, test_mode,
};
use super::{Regs, Variant, undefined, unmodelled};
use crate::full_speed::CLOCK_HZ;
use crate::gate::{self, Hold};

pub(super) mod bus;

/// Section 72.7.4: "Each request queue can hold up to 8 entries."
const REQUESTS: usize = 8;

/// Section 72.15.4 of FHMOD and FDMOD: "the application must wait at least 25
/// ms before the change takes effect."
const MODE_CHANGE: Time = Time::from_ms(25);

/// How long a halt takes once it is at the front of its queue.
// TODO: measure on hardware. No document has it.
const HALT: Time = Time::from_us(1);

// OTG_HCFG, section 72.15.21.
pub const FSLSPCS: u32 = 0b11;
const FSLSS: u32 = 1 << 2;
/// Of the OTG_HS.
pub const MHZ_60: u32 = 0b00;
pub const MHZ_48: u32 = 0b01;
pub const MHZ_6: u32 = 0b10;

/// A frame, and a microframe at high speed.
const FRAME: Time = Time::from_ms(1);
const MICROFRAME: Time = Time::from_us(125);

// OTG_HFIR, section 72.15.22.
pub const RLDCTRL: u32 = 1 << 16;
const FRIVL: u32 = 0xFFFF;
const HFIR_RESET: u32 = 0xEA60;

/// FRNUM of OTG_HFNUM, section 72.15.23, which is the last before 0.
const LAST_FRAME: u16 = 0x3FFF;

// OTG_HPRT, section 72.15.27.
const PSPD_FULL: u32 = 0b01 << 17;
const PSPD_LOW: u32 = 0b10 << 17;
pub const PTCTL: u32 = 0b1111 << 13;
pub const PPWR: u32 = 1 << 12;
pub const PRST: u32 = 1 << 8;
pub const PSUSP: u32 = 1 << 7;
pub const PRES: u32 = 1 << 6;
pub const PENCHNG: u32 = 1 << 3;
pub const PENA: u32 = 1 << 2;
pub const PCDET: u32 = 1 << 1;
pub const PCSTS: u32 = 1 << 0;

// OTG_HCCHARx, section 72.15.28.
pub const CHENA: u32 = 1 << 31;
pub const CHDIS: u32 = 1 << 30;
pub const ODDFRM: u32 = 1 << 29;
const DAD_SHIFT: u32 = 22;
const MCNT: u32 = 0b11 << 20;
const EPTYP_SHIFT: u32 = 18;
pub const LSDEV: u32 = 1 << 17;
pub const EPDIR: u32 = 1 << 15;
const EPNUM_SHIFT: u32 = 11;
const MPSIZ: u32 = 0x7FF;

// OTG_HCINTx, section 72.15.29.
pub const XFRC: u32 = 1 << 0;
pub const CHH: u32 = 1 << 1;
pub const STALL: u32 = 1 << 3;
pub const NAK: u32 = 1 << 4;
pub const ACK: u32 = 1 << 5;
pub const TXERR: u32 = 1 << 7;
pub const BBERR: u32 = 1 << 8;
pub const FRMOR: u32 = 1 << 9;
pub const DTERR: u32 = 1 << 10;
const HCINT_BITS: u32 = XFRC | CHH | STALL | NAK | ACK | TXERR | BBERR | FRMOR | DTERR;
/// Of the OTG_HS, section 73.14.33: with its DMA.
pub const AHBERR: u32 = 1 << 2;
/// Of the OTG_HS too, at high speed.
pub const NYET: u32 = 1 << 6;
const HS_HCINT_BITS: u32 = NYET | AHBERR;

// OTG_HCTSIZx, section 72.15.31.
pub const DOPNG: u32 = 1 << 31;
/// DPID of DATA0, DATA2, DATA1, and a SETUP or MDATA.
pub const DATA0: u32 = 0b00;
pub const DATA2: u32 = 0b01;
pub const DATA1: u32 = 0b10;
pub const SETUP: u32 = 0b11;
pub const MDATA: u32 = 0b11;

/// The registers of a channel, from [`reg::HCCHAR0`] on.
pub const HCSPLT: u32 = 0x04;
/// COMPLSPLT, XACTPOS, HUBADDR and PRTADDR, section 73.14.32.
const SPLIT: u32 = 0x1_FFFF;
pub const HCINTX: u32 = 0x08;
pub const HCINTMSK: u32 = 0x0C;
pub const HCTSIZ: u32 = 0x10;
pub const HCDMA: u32 = 0x14;

/// The two request queues, each with its transmit FIFO.
const NON_PERIODIC: usize = 0;
const PERIODIC: usize = 1;

/// What a request asks for.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Work {
    In,
    /// An OUT or a SETUP, with its data.
    Out(Vec<u8>),
    /// Ask an OUT endpoint whether it has room.
    Ping,
    Halt,
}

/// An entry of a request queue.
#[derive(Clone, Debug)]
pub struct Request {
    pub channel: usize,
    pub work: Work,
    /// ODDFRM as it was written.
    odd: bool,
    posted: Time,
}

/// A request queue, with the data in its transmit FIFO.
#[derive(Clone, Debug, Default)]
struct Queue {
    requests: VecDeque<Request>,
    /// The start of a packet that is not yet whole, and its channel.
    partial: Option<(usize, Vec<u8>)>,
}

impl Queue {
    /// The words of its data, with those of the packet `busy`.
    fn words(&self, busy: Option<&Request>) -> u32 {
        let of = |request: &Request| match &request.work {
            Work::Out(data) => words(data.len()),
            Work::In | Work::Ping | Work::Halt => 0,
        };
        let partial = self.partial.as_ref().map_or(0, |(_, data)| words(data.len()));
        self.requests.iter().chain(busy).map(of).sum::<u32>() + partial
    }

    /// Take back all of channel `n`.
    fn remove(&mut self, n: usize) {
        self.requests.retain(|request| request.channel != n);
        self.partial.take_if(|(channel, _)| *channel == n);
    }

    /// Lose the data in the FIFO, with the requests to send it.
    fn flush(&mut self) {
        let has_data = |work: &Work| matches!(work, Work::Out(data) if !data.is_empty());
        self.requests.retain(|request| !has_data(&request.work));
        self.partial = None;
    }
}

/// A host channel.
#[derive(Clone, Copy, Debug, Default)]
pub struct Channel {
    /// OTG_HCCHARx without CHENA and CHDIS.
    config: u32,
    is_enabled: bool,
    /// CHDIS.
    disables: bool,
    /// Its halt is in the queue or in the receive FIFO.
    is_halting: bool,
    flags: u32,
    mask: u32,
    /// DOPNG: what is next for its endpoint is a PING.
    pings: bool,
    /// DPID, PKTCNT and XFRSIZ.
    pid: u32,
    packets: u32,
    bytes: u32,
    /// PKTCNT as firmware wrote it.
    count: u32,
    /// Its transfer is complete or has failed, so that what is still asked of
    /// it does nothing.
    is_over: bool,
    /// OTG_HCTSIZx has been written since the last OUT transfer.
    is_sized: bool,
    /// OTG_HCSPLTx and OTG_HCDMAx of the OTG_HS, the former without SPLITEN.
    split: u32,
    pub dma: u32,
}

impl Channel {
    fn is_in(&self) -> bool {
        self.config & EPDIR != 0
    }

    fn kind(&self) -> u32 {
        self.config >> EPTYP_SHIFT & 0b11
    }

    fn is_isochronous(&self) -> bool {
        self.kind() == 0b01
    }

    /// Whether it sends a SETUP, whose DPID is MDATA for other channels.
    fn is_setup(&self) -> bool {
        self.pid == SETUP && self.kind() == 0
    }

    /// Its queue: isochronous and interrupt transfers are periodic.
    fn queue(&self) -> usize {
        (self.kind() & 1) as usize
    }

    fn most(&self) -> u32 {
        self.config & MPSIZ
    }

    /// MCNT, the transactions that it may have in a frame.
    fn burst(&self) -> u32 {
        if self.queue() == PERIODIC { (self.config & MCNT) >> MCNT.trailing_zeros() } else { 1 }
    }

    /// The PID of the next packet of an isochronous OUT, by USB 2.0 figure
    /// 5-12.
    fn burst_pid(&self) -> u32 {
        match (self.packets, self.count) {
            (2.., _) => MDATA,
            (_, 2) => DATA1,
            (_, 3) => DATA2,
            _ => DATA0,
        }
    }

    /// Whether it still has something to ask for.
    fn goes_on(&self) -> bool {
        self.is_enabled && !self.is_over && !self.is_halting
    }

    /// The address and the endpoint of its device.
    fn target(&self) -> (u8, u8) {
        ((self.config >> DAD_SHIFT & 0x7F) as u8, (self.config >> EPNUM_SHIFT & 0xF) as u8)
    }

    /// OTG_HCTSIZx.
    fn size(&self) -> u32 {
        let ping = if self.pings { DOPNG } else { 0 };
        ping | self.pid << 29 | self.packets << 19 | self.bytes
    }

    /// Take a value of OTG_HCTSIZx.
    fn size_set(&mut self, value: u32) {
        self.pings = value & DOPNG != 0;
        self.pid = value >> 29 & 0b11;
        self.packets = value >> 19 & 0x3FF;
        self.count = self.packets;
        self.bytes = value & 0x7_FFFF;
        self.is_sized = true;
    }

    /// End its transfer, with a last `flag`.
    pub(super) fn end(&mut self, flag: u32) {
        self.flags |= flag;
        self.is_over = true;
    }

    fn halted(&mut self) {
        (self.is_enabled, self.disables, self.is_halting) = (false, false, false);
        self.flags |= CHH;
    }
}

/// What the host has on its port.
#[derive(Clone, Copy, Debug, Default)]
pub struct Port {
    /// PPWR.
    pub is_powered: bool,
    /// The speed of the device that is connected.
    speed: Option<Speed>,
    /// PENA.
    is_enabled: bool,
    /// PRST, PSUSP and PRES.
    resets: bool,
    suspended: bool,
    resumes: bool,
    /// The host has stopped for PSUSP, and only listens.
    is_quiet: bool,
    /// The levels of D+ and D- do not say whether the device is there, as in a
    /// reset and at high speed.
    is_blind: bool,
    /// The bus is at high speed, where it is not once it is suspended.
    is_fast: bool,
    /// PTCTL.
    test: u32,
    /// PCDET and PENCHNG.
    flags: u32,
}

impl Port {
    /// Whether the bus is at high speed.
    pub fn is_fast(&self) -> bool {
        self.is_fast
    }
}

/// How a transaction has ended.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// The data of an OUT or a SETUP has got there.
    Sent {
        is_acknowledged: bool,
    },
    Received {
        pid: DataPid,
        data: Vec<u8>,
    },
    /// The device has room for the next packet, by its answer to a PING.
    Ready,
    /// The data of an OUT has got there, and there is no room for more.
    Nyet,
    Nak,
    Stall,
    /// More data than MPSIZ.
    Babble,
    /// No answer, or one with an error.
    Failed,
}

/// Host mode.
#[derive(Clone)]
pub struct Host {
    /// CMOD: the OTG is a host.
    pub is_on: bool,
    /// When a change of the mode takes effect.
    pub mode_due: Option<Time>,
    /// FSLSPCS.
    hcfg: u32,
    hfir: u32,
    /// OTG_HFIR has been written since the port was enabled.
    is_timed: bool,
    haintmsk: u32,
    /// OTG_HPTXFSIZ.
    periodic: u32,
    pub port: Port,
    channels: Vec<Channel>,
    queues: [Queue; 2],
    /// How many requests there have been.
    requested: u64,
    /// The request on the bus, and its queue.
    busy: Option<(usize, Request)>,
    /// FRNUM, and when the frame ends.
    frame: u16,
    frame_end: Option<Time>,
}

impl Host {
    /// The host after a reset, with `hcfg`.
    pub(super) fn new(variant: &Variant, hcfg: u32) -> Host {
        Host {
            is_on: false,
            mode_due: None,
            hcfg,
            hfir: HFIR_RESET,
            is_timed: false,
            haintmsk: 0,
            periodic: variant.hptxfsiz,
            port: Port::default(),
            channels: vec![Channel::default(); variant.channels],
            queues: Default::default(),
            requested: 0,
            busy: None,
            frame: LAST_FRAME,
            frame_end: None,
        }
    }

    /// What a soft reset keeps: FSLSPCS of OTG_HCFG (section 72.15.5).
    pub(super) fn reset(&self, variant: &Variant) -> Host {
        Host::new(variant, self.hcfg & FSLSPCS)
    }

    /// Have the next frame get the number 0, by FCRST of OTG_GRSTCTL.
    pub fn frame_reset(&mut self) {
        self.frame = LAST_FRAME;
    }

    /// Have the next frame start an interval after `now`, with the PHY's clock
    /// at `phy_hz`.
    fn frames_restart(&mut self, now: Time, phy_hz: u64) {
        self.frame_end = Some(now + self.interval(phy_hz));
    }

    /// Whether nothing is in its FIFOs.
    pub fn is_empty(&self) -> bool {
        self.queues.iter().enumerate().all(|(n, queue)| queue.words(self.busy_in(n)) == 0)
    }

    /// Whether a channel is enabled, or something is in its FIFOs.
    pub fn is_transferring(&self) -> bool {
        self.channels.iter().any(|channel| channel.is_enabled) || !self.is_empty()
    }

    /// Whether the device on the port is at high speed.
    fn is_high_speed(&self) -> bool {
        self.port.speed == Some(Speed::High)
    }

    /// Whether the port is in use and its clock has to run.
    pub fn is_awake(&self) -> bool {
        self.port.speed.is_some() && !self.port.suspended
    }

    fn busy_in(&self, queue: usize) -> Option<&Request> {
        self.busy.as_ref().filter(|(other, _)| *other == queue).map(|(_, request)| request)
    }

    /// The free entries of a queue.
    fn slots(&self, queue: usize) -> usize {
        let held = self.queues[queue].requests.len() + usize::from(self.busy_in(queue).is_some());
        REQUESTS.saturating_sub(held)
    }

    /// The clock that FSLSPCS has the host count frames with, of a PHY at
    /// `phy_hz`.
    fn clock(&self, phy_hz: u64) -> u64 {
        let is_slow = self.hcfg & FSLSPCS == MHZ_6 && !self.is_high_speed();
        if is_slow { CLOCK_HZ / 8 } else { phy_hz }
    }

    /// How long a frame is. "If no value is programmed, the core calculates the
    /// value" (section 72.15.22).
    fn interval(&self, phy_hz: u64) -> Time {
        if !self.is_timed {
            return if self.is_high_speed() { MICROFRAME } else { FRAME };
        }
        let clocks = u64::from(self.hfir & FRIVL);
        Time::from_ps(
            (u128::from(clocks) * 1_000_000_000_000 / u128::from(self.clock(phy_hz))) as u64,
        )
    }

    /// When the next frame starts, if the host sends any.
    pub fn frame_due(&self) -> Option<Time> {
        let runs = self.port.is_enabled && !self.port.suspended && self.port.test == 0;
        self.frame_end.filter(|_| runs)
    }

    /// When the next halt is done.
    pub fn halt_due(&self) -> Option<Time> {
        self.halts().map(|(_, end)| end).min()
    }

    /// The halts that are at the front of their queue, with their end.
    fn halts(&self) -> impl Iterator<Item = (usize, Time)> + '_ {
        let front = |(n, queue): (usize, &Queue)| {
            let request = queue.requests.front()?;
            (request.work == Work::Halt).then_some((n, request.posted + HALT))
        };
        // "The OTG_FS host does not interrupt the transaction that has already
        // been started on the USB."
        self.queues.iter().enumerate().filter(|(n, _)| self.busy_in(*n).is_none()).filter_map(front)
    }

    /// Lose the requests, as the port is not enabled. Halts stay.
    fn requests_drop(&mut self) {
        for queue in &mut self.queues {
            queue.requests.retain(|request| request.work == Work::Halt);
            queue.partial = None;
        }
    }

    /// The port is not enabled any more, if it was.
    fn port_disable(&mut self) {
        if std::mem::take(&mut self.port.is_enabled) {
            self.port.flags |= PENCHNG;
        }
        self.port.suspended = false;
        self.port.is_quiet = false;
        self.frame_end = None;
        self.is_timed = false;
        self.requests_drop();
    }

    /// Nothing is left of the device that was connected.
    fn device_lose(&mut self) {
        self.port_disable();
        self.busy = None;
        (self.port.speed, self.port.resumes, self.port.test) = (None, false, 0);
        (self.port.is_blind, self.port.is_fast) = (false, false);
    }

    /// OTG_HAINT.
    fn channel_interrupts(&self) -> u32 {
        let bits = self.channels.iter().enumerate();
        bits.filter(|(_, channel)| channel.flags & channel.mask != 0)
            .fold(0, |all, (n, _)| all | 1 << n)
    }
}

/// The PID that a DPID other than that of a SETUP stands for.
fn data_pid(dpid: u32) -> DataPid {
    match dpid {
        DATA0 => DataPid::Data0,
        DATA2 => DataPid::Data2,
        DATA1 => DataPid::Data1,
        _ => DataPid::MData,
    }
}

/// The channel and the register at an offset.
fn channel_register(offset: u32) -> (usize, u32) {
    (((offset - reg::HCCHAR0) / reg::STRIDE) as usize, offset % reg::STRIDE)
}

impl Regs {
    // ---- the mode ----

    /// Whether the OTG is a host that has power.
    pub(super) fn is_hosting(&self) -> bool {
        self.host.is_on && self.is_powered() && self.host.port.is_powered
    }

    /// Take the mode that OTG_GUSBCFG and the ID pin ask for. One that firmware
    /// forces, by `is_forced`, takes its time.
    pub(super) fn mode_follow(
        &mut self,
        is_forced: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let wants = match (self.gusbcfg & FHMOD != 0, self.gusbcfg & FDMOD != 0) {
            (true, true) => return undefined("FHMOD and FDMOD of OTG_GUSBCFG both set"),
            (is_host, is_device) => is_host || !is_device && self.is_cable_host(cx),
        };
        if wants == self.host.is_on {
            self.host.mode_due = None;
        } else if is_forced {
            self.host.mode_due = Some(cx.time() + MODE_CHANGE);
        } else if self.host.mode_due.is_none() {
            return self.mode_change(cx);
        }
        self.attach(cx)
    }

    /// Be a host, or a device again.
    pub(super) fn mode_change(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let host = &mut self.host;
        (host.is_on, host.mode_due) = (!host.is_on, None);
        // The model's choice: what was in the FIFOs is of the other mode.
        *host = Host { is_on: host.is_on, ..host.reset(self.variant) };
        self.receive.flush();
        self.transmit.iter_mut().for_each(Transmit::flush);
        self.attach(cx)
    }

    /// Have what the host needs on the bus, as the registers now say.
    pub(super) fn host_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // Section 72.7: "the integrated pulldown resistors are automatically
        // set on the DP/DM lines".
        let pulls = if self.variant.is_hs {
            // Section 73.14.18 of FORCEHOSTPD: "If the ID pin functions are
            // enabled, the host mode pull-downs on DP and DM activate
            // automatically. However, whenever that is not the case, yet host
            // mode is required, this bit must be used".
            self.gccfg & FORCEHOSTPD != 0 || self.host.is_on && self.is_cable_host(cx)
        } else {
            self.host.is_on && self.is_powered()
        };
        for driver in self.wires.pull_downs {
            cx.drive(driver, if pulls { Drive::PullDown } else { Drive::HighZ });
        }
        let hosts = self.is_hosting();
        if std::mem::replace(&mut self.hosts, hosts) != hosts {
            if hosts {
                self.clock_follow(cx).or_else(undefined)?;
                self.wires.phy.supply_check(cx)?;
            } else {
                self.host.device_lose();
            }
            let hold = match hosts {
                true => Hold::Unstoppable("stopping the clock of the OTG while it is a host"),
                false => Hold::Idle,
            };
            gate::hold_tell(self.gate, hold, cx);
        }
        Ok(())
    }

    // ---- the port ----

    /// Take a device at `speed`, with the lines at `levels`.
    fn port_connect(&mut self, speed: Speed, levels: [Level; 2]) -> Result<(), PeripheralFault> {
        if !levels.contains(&Level::Low) {
            return undefined(
                "a device on the port of the OTG_HS without pull-downs on D+ and D- (FORCEHOSTPD \
                 of OTG_GCCFG)",
            );
        }
        let port = &mut self.host.port;
        port.speed = Some(speed);
        port.flags |= PCDET;
        Ok(())
    }

    fn port_disconnect(&mut self) {
        self.host.device_lose();
        self.gintsts |= DISCINT;
    }

    /// The reset is over, and the device still there, with the bus at `speed`.
    fn port_enable(&mut self, now: Time, speed: Speed) {
        self.host.port.speed = Some(speed);
        self.port_fast_set(speed == Speed::High);
        let phy_hz = self.phy_hz();
        let host = &mut self.host;
        host.port.is_enabled = true;
        host.port.flags |= PENCHNG;
        host.frames_restart(now, phy_hz);
    }

    /// The bus is at high speed from here on, or not any more.
    fn port_fast_set(&mut self, is_fast: bool) {
        (self.host.port.is_fast, self.host.port.is_blind) = (is_fast, is_fast);
    }

    /// Whether the FSLSS of OTG_HCFG lets the host ask for high speed.
    fn has_fast_port(&self) -> bool {
        self.variant.is_hs && self.host.hcfg & FSLSS == 0
    }

    /// The test mode of the port.
    fn port_test(&self) -> Option<TestMode> {
        test_mode(self.host.port.test)
    }

    /// The device has started a remote wakeup.
    fn port_wake(&mut self) {
        let port = &mut self.host.port;
        (port.suspended, port.is_quiet, port.resumes) = (false, false, true);
        self.gintsts |= WKUPINT;
    }

    /// Start a frame, and return the number that its SOF has.
    fn frame_start(&mut self) -> u16 {
        let phy_hz = self.phy_hz();
        let host = &mut self.host;
        // What was for the frame that ends is late.
        let odd = host.frame % 2 == 1;
        let queue = &mut host.queues[PERIODIC];
        let is_late = |request: &Request| request.odd == odd && request.work != Work::Halt;
        let late: Vec<_> =
            queue.requests.iter().filter(|request| is_late(request)).cloned().collect();
        queue.requests.retain(|request| !is_late(request));
        for Request { channel, .. } in late {
            self.host.channels[channel].end(FRMOR);
            self.gintsts |= IPXFR;
            self.channel_over(channel);
        }
        let host = &mut self.host;
        host.frame = if host.frame == LAST_FRAME { 0 } else { host.frame + 1 };
        let (end, interval) = (host.frame_end, host.interval(phy_hz));
        host.frame_end = end.map(|end| end + interval);
        self.gintsts |= SOF;
        self.bus.sofs = self.bus.sofs.wrapping_add(1);
        // FRNUM "increments when a new SOF is transmitted", so that at high
        // speed its lowest three bits are those of the microframe.
        if host.is_high_speed() { host.frame >> 3 } else { host.frame & 0x7FF }
    }

    // ---- requests ----

    fn post(&mut self, n: usize, work: Work, cx: &BusCx) -> Result<(), PeripheralFault> {
        let channel = &self.host.channels[n];
        let (queue, odd) = (channel.queue(), channel.config & ODDFRM != 0);
        // Section 72.16.4: "The application must ensure that at least one free
        // space is available".
        // With the DMA "the application does not need to check for space", and
        // the halt waits for it.
        let waits = self.has_dma() && work == Work::Halt;
        if self.host.slots(queue) == 0 && !waits {
            return undefined("a request to the OTG with its request queue full");
        }
        let request = Request { channel: n, work, odd, posted: cx.time() };
        self.host.queues[queue].requests.push_back(request);
        self.host.requested += 1;
        Ok(())
    }

    /// Take the next request that the bus has the time for at `now`, where
    /// `bits` is how long a transaction with so many bytes takes.
    fn request_take(&mut self, now: Time, bits: impl Fn(u32) -> Time) -> Option<Request> {
        let host = &self.host;
        let end = host.frame_due()?;
        // Section 72.7.4: "the host processes the periodic request queue first,
        // followed by the nonperiodic request queue."
        let queue = [PERIODIC, NON_PERIODIC].into_iter().find(|&queue| {
            let Some(request) = host.queues[queue].requests.front() else { return false };
            let channel = &host.channels[request.channel];
            let (count, has_space) = match &request.work {
                Work::In => (channel.most(), self.receive.has_host_space(channel.most() as usize)),
                Work::Out(data) => (data.len() as u32, true),
                Work::Ping => (0, true),
                Work::Halt => return false,
            };
            let is_due = queue == NON_PERIODIC || request.odd == (host.frame % 2 == 1);
            is_due && has_space && now + bits(count) <= end
        })?;
        let request = self.host.queues[queue].requests.pop_front()?;
        self.host.busy = Some((queue, request.clone()));
        Some(request)
    }

    /// A request is only waiting for space in the receive FIFO, which reading
    /// it makes.
    fn waits_for_space(&self) -> bool {
        self.host.frame_due().is_some()
            && self.host.queues.iter().filter_map(|queue| queue.requests.front()).any(|request| {
                let most = self.host.channels[request.channel].most() as usize;
                request.work == Work::In && !self.receive.has_host_space(most)
            })
    }

    /// The transaction on the bus is over.
    fn request_end(&mut self, outcome: Outcome) {
        let Some((queue, request)) = self.host.busy.take() else { return };
        let (n, has_dma) = (request.channel, self.has_dma());
        let is_high_speed = self.host.is_high_speed();
        let channel = &mut self.host.channels[n];
        if has_dma && outcome == Outcome::Nak && !channel.is_in() && queue == NON_PERIODIC {
            channel.flags |= NAK;
            self.request_again(Some(request), queue, n);
            return;
        }
        // With the DMA, once it has come to what is in the receive FIFO.
        let mut halts_later = false;
        match outcome {
            Outcome::Sent { .. } | Outcome::Nyet => {
                channel.flags |= match outcome {
                    Outcome::Nyet => NYET,
                    Outcome::Sent { is_acknowledged: true } => ACK,
                    _ => 0,
                };
                channel.packets = channel.packets.saturating_sub(1);
                channel.pid = if channel.pid == DATA1 { DATA0 } else { DATA1 };
                if channel.is_isochronous() {
                    channel.pid = channel.burst_pid();
                }
                // "In DMA mode" the host "automatically sets the DOPING bit".
                channel.pings = outcome == Outcome::Nyet && has_dma;
                if channel.packets == 0 {
                    channel.end(XFRC);
                    channel.is_enabled &= channel.is_halting || has_dma;
                } else if outcome == Outcome::Nyet && has_dma {
                    self.request_again(None, queue, n);
                    return;
                } else if outcome == Outcome::Nyet {
                    // "It does not continue any transaction for a specific
                    // endpoint, drops all posted or fetched OUT requests".
                    channel.is_over = true;
                }
            }
            Outcome::Ready => {
                channel.flags |= ACK;
                channel.pings = false;
            }
            Outcome::Received { pid, .. }
                if !channel.is_isochronous() && pid != data_pid(channel.pid) =>
            {
                channel.is_over |= has_dma;
                self.receive.push(Entry::of(Status::ToggleError, n));
                halts_later = has_dma;
            }
            Outcome::Received { pid, data } => {
                // The PID says how many isochronous packets follow in a
                // microframe (USB 2.0 figure 5-11).
                let is_last = match (channel.is_isochronous() && is_high_speed, pid) {
                    (true, pid) => pid == DataPid::Data0,
                    _ => (data.len() as u32) < channel.most(),
                };
                channel.packets = channel.packets.saturating_sub(1);
                if !channel.is_isochronous() {
                    channel.flags |= ACK;
                    channel.pid ^= DATA1;
                }
                self.receive.push(Entry { pid, data, ..Entry::of(Status::Data, n) });
                if is_last || channel.packets == 0 {
                    channel.is_over = true;
                    self.receive.push(Entry::of(Status::DataDone, n));
                }
                halts_later = has_dma;
            }
            Outcome::Nak if channel.is_in() && has_dma && queue == PERIODIC => channel.end(NAK),
            Outcome::Failed if channel.is_in() && has_dma => channel.end(TXERR),
            // An IN is asked for again with a new request.
            Outcome::Nak if channel.is_in() => channel.flags |= NAK,
            Outcome::Failed if channel.is_in() => channel.flags |= TXERR,
            Outcome::Nak => channel.end(NAK),
            Outcome::Failed => channel.end(TXERR),
            Outcome::Stall => channel.end(STALL),
            Outcome::Babble => channel.end(BBERR),
        }
        if channel.is_over {
            let is_others = |request: &Request| request.channel != n || request.work == Work::Halt;
            self.host.queues[queue].requests.retain(is_others);
            if !halts_later {
                self.channel_over(n);
            }
        }
    }

    /// Have the DMA's OUT channel `n` go on after a NAK or a NYET, with the
    /// `request` that the device did not take.
    ///
    /// Section 73.15.5, "NAK and NYET handling with internal DMA": "the core
    /// takes care of rewinding the buffer pointers and re-initializing the
    /// Channel", and "automatically issues a ping token". The model keeps what
    /// it has fetched. The others have a turn before it is sent again.
    fn request_again(&mut self, request: Option<Request>, queue: usize, n: usize) {
        let is_high_speed = self.host.is_high_speed();
        let channel = &mut self.host.channels[n];
        if !channel.is_enabled || channel.is_halting {
            return;
        }
        let requests = &mut self.host.queues[queue].requests;
        let (own, others): (Vec<_>, Vec<_>) =
            requests.drain(..).partition(|request| request.channel == n);
        // A SETUP has no PING (USB 2.0 section 8.5.1).
        channel.pings = is_high_speed && !channel.is_setup();
        let own = request.into_iter().filter(|request| request.work != Work::Ping).chain(own);
        let ping = Request { channel: n, work: Work::Ping, odd: false, posted: Time::ZERO };
        requests.extend(others.into_iter().chain(channel.pings.then_some(ping)).chain(own));
    }

    /// With the DMA a channel whose transfer is over halts by itself, which is
    /// at once for an OUT, and for an IN after what it has received.
    pub(super) fn channel_over(&mut self, n: usize) {
        let channel = &mut self.host.channels[n];
        if self.gahbcfg & DMAEN == 0 || !channel.is_enabled || channel.is_halting {
            return;
        }
        if channel.is_in() {
            channel.is_halting = true;
            self.receive.push(Entry::of(Status::Halted, n));
        } else {
            channel.halted();
            self.channel_clear(n);
        }
    }

    /// The channel for which the DMA has to ask for a transaction that needs no
    /// data from the memory: an IN, or an OUT that is empty.
    pub(super) fn request_due(&self) -> Option<usize> {
        let host = &self.host;
        let is_due = |&n: &usize| {
            let channel = &host.channels[n];
            let queue = channel.queue();
            let waiting = host.queues[queue].requests.iter().chain(host.busy_in(queue));
            let asked = waiting.filter(|request| request.channel == n).count() as u32;
            // "In high-bandwidth transfers, the OTG_HS host writes consecutive
            // writes up to MC times."
            let wants = if channel.is_in() { channel.packets.min(channel.burst()) } else { 1 };
            let needs_no_data = channel.is_in() || channel.pings || channel.bytes == 0;
            channel.goes_on() && needs_no_data && asked < wants && host.slots(queue) > 0
        };
        (0..host.channels.len()).filter(|_| host.port.is_enabled).find(is_due)
    }

    /// Ask for it.
    pub(super) fn request_post(&mut self, n: usize, cx: &BusCx) -> Result<(), PeripheralFault> {
        let channel = &self.host.channels[n];
        let work = match (channel.is_in(), channel.pings) {
            (true, _) => Work::In,
            (false, true) => Work::Ping,
            (false, false) => Work::Out(Vec::new()),
        };
        self.post(n, work, cx)
    }

    /// The bytes of the next packet of OUT channel `n` that the DMA can fetch.
    pub(super) fn host_packet_due(&self, n: usize) -> Option<u32> {
        let (host, channel) = (&self.host, &self.host.channels[n]);
        let (queue, size) = (channel.queue(), channel.most().min(channel.bytes));
        let goes_on = host.port.is_enabled && channel.goes_on() && !channel.pings;
        let wants = goes_on && !channel.is_in() && size > 0;
        let fits = host.slots(queue) > 0 && self.fifo_free(queue) >= words(size as usize);
        (wants && fits).then_some(size)
    }

    /// Whether the DMA goes on with the packet of channel `n` that it is
    /// fetching.
    pub(super) fn host_goes_on(&self, n: usize) -> bool {
        self.host.port.is_enabled && self.host.channels[n].goes_on()
    }

    pub(super) fn channels_count(&self) -> usize {
        self.host.channels.len()
    }

    pub(super) fn channel_mut(&mut self, n: usize) -> &mut Channel {
        &mut self.host.channels[n]
    }

    /// The device still sends at the end of the frame: section 72.16.4,
    /// "Handling babble conditions".
    fn port_babble(&mut self) {
        self.host_receive_flushed().expect("no transaction is on the bus");
        self.receive.flush();
        self.host.port_disable();
    }

    /// Finish the halts that are due at `now`.
    pub(super) fn halts_end(&mut self, now: Time) {
        let due: Vec<_> = self.host.halts().filter(|&(_, end)| end <= now).collect();
        for (queue, _) in due {
            let Some(request) = self.host.queues[queue].requests.pop_front() else { continue };
            let channel = &mut self.host.channels[request.channel];
            if channel.is_in() {
                // "The core generates a CHH interrupt as soon as the halt
                // status is popped from the receive FIFO."
                self.receive.push(Entry::of(Status::Halted, request.channel));
            } else {
                channel.halted();
            }
        }
    }

    /// Do what reading a status word of host mode does.
    pub(super) fn host_status_popped(&mut self, entry: &Entry) {
        let has_dma = self.has_dma();
        let channel = &mut self.host.channels[entry.endpoint];
        match entry.status {
            Status::DataDone => {
                channel.flags |= XFRC;
                if has_dma && !channel.is_halting {
                    channel.halted();
                    return;
                }
                // Section 72.16.4 has firmware disable a channel of the
                // periodic ones only with packets left.
                if channel.queue() == PERIODIC && channel.packets == 0 {
                    channel.is_enabled &= channel.is_halting;
                }
            }
            Status::ToggleError => {
                channel.flags |= DTERR;
                if has_dma && !channel.is_halting {
                    channel.halted();
                }
            }
            Status::Halted => channel.halted(),
            _ => {}
        }
    }

    /// The application has read a packet of data.
    pub(super) fn host_packet_read(&mut self, entry: &Entry) {
        let channel = &mut self.host.channels[entry.endpoint];
        channel.bytes = channel.bytes.saturating_sub(entry.data.len() as u32);
    }

    /// Write a word to the transmit FIFO of channel `n`'s type.
    pub(super) fn host_data_write(
        &mut self,
        n: usize,
        word: u32,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let is_open = |channel: &&Channel| channel.is_enabled && !channel.is_in();
        let Some(channel) = self.host.channels.get(n).filter(is_open).copied() else {
            return undefined("a write to the FIFO of a channel of the OTG that is no OUT");
        };
        if channel.bytes == 0 {
            return undefined("more data to a channel of the OTG than its XFRSIZ");
        }
        let queue = channel.queue();
        if self.fifo_free(queue) == 0 {
            return undefined("a write to a full transmit FIFO of the OTG");
        }
        let (by, mut data) = self.host.queues[queue].partial.take().unwrap_or((n, Vec::new()));
        if by != n {
            return undefined("a packet to the OTG with that of another channel not yet whole");
        }
        data.extend(word.to_le_bytes());
        let size = channel.most().min(channel.bytes);
        if (data.len() as u32) < size {
            self.host.queues[queue].partial = Some((n, data));
            return Ok(());
        }
        data.truncate(size as usize);
        self.host.channels[n].bytes -= size;
        // A device that has gone, or a packet before this one that failed.
        if !self.host.port.is_enabled || channel.is_over || channel.is_halting {
            return Ok(());
        }
        // "The OTG_FS host automatically writes an entry (OUT request) to the
        // periodic/nonperiodic request queue, along with the last 32-bit word
        // write of a packet."
        self.post(n, Work::Out(data), cx)
    }

    // ---- the FIFOs ----

    /// The place and size of a transmit FIFO: OTG_HNPTXFSIZ or OTG_HPTXFSIZ.
    fn fifo_config(&self, queue: usize) -> u32 {
        if queue == PERIODIC { self.host.periodic } else { self.transmit[0].config }
    }

    fn fifo_free(&self, queue: usize) -> u32 {
        let held = self.host.queues[queue].words(self.host.busy_in(queue));
        (self.fifo_config(queue) >> 16).saturating_sub(held)
    }

    /// OTG_HNPTXSTS or OTG_HPTXSTS.
    pub(super) fn queue_status(&self, queue: usize) -> u32 {
        let host = &self.host;
        let waiting = host.queues[queue].requests.front();
        let top = host.busy_in(queue).or(waiting).map_or(0, |request| {
            let kind = match &request.work {
                Work::Halt => 0b11,
                Work::Out(data) if data.is_empty() => 0b01,
                Work::In | Work::Out(_) | Work::Ping => 0b00,
            };
            let odd = u32::from(queue == PERIODIC && request.odd);
            odd << 31 | (request.channel as u32) << 27 | kind << 25
        });
        top | (host.slots(queue) as u32) << 16 | self.fifo_free(queue)
    }

    /// Flush the transmit FIFOs that TXFNUM says.
    pub(super) fn host_flush(&mut self, which: u32) -> Result<(), PeripheralFault> {
        let queues = match which {
            0 => NON_PERIODIC..=NON_PERIODIC,
            1 => PERIODIC..=PERIODIC,
            0b1_0000 => NON_PERIODIC..=PERIODIC,
            _ => return undefined("a flush of a transmit FIFO that the OTG has not"),
        };
        for queue in queues {
            if self.host.busy_in(queue).is_some_and(|request| matches!(request.work, Work::Out(_)))
            {
                return undefined("a flush of a transmit FIFO of the OTG that it is sending from");
            }
            self.host.queues[queue].flush();
        }
        Ok(())
    }

    /// The receive FIFO is flushed, and with it the halts that it had.
    pub(super) fn host_receive_flushed(&mut self) -> Result<(), PeripheralFault> {
        let host = &mut self.host;
        if host.busy.as_ref().is_some_and(|(_, request)| request.work == Work::In) {
            return undefined("a flush of the receive FIFO of the OTG as it receives");
        }
        for (n, channel) in host.channels.iter_mut().enumerate() {
            let is_queued = |request: &Request| request.channel == n && request.work == Work::Halt;
            channel.is_halting &=
                host.queues.iter().flat_map(|queue| &queue.requests).any(is_queued);
        }
        Ok(())
    }

    /// Check the FIFOs that a channel uses.
    fn host_fifos_check(&self, channel: &Channel) -> Result<(), PeripheralFault> {
        fifo::receive_check(&self.receive, self.variant.words)?;
        if channel.is_in() {
            return Ok(());
        }
        let queue = channel.queue();
        let other = self.fifo_config(1 - queue);
        let config = self.fifo_config(queue);
        if self.has_dma() && config >> 16 < words(channel.most().min(channel.bytes) as usize) {
            return undefined("a transmit FIFO of the OTG_HS too small for a packet, with its DMA");
        }
        fifo::transmit_check(config, &self.receive, self.variant.words, [other].into_iter())
    }

    // ---- the registers ----

    /// The flags of OTG_GINTSTS in host mode.
    pub(super) fn host_status(&self) -> u32 {
        let bit = |is_set, bit| if is_set { bit } else { 0 };
        let host = &self.host;
        let has_room = |queue, completely| {
            let (free, depth) = (self.fifo_free(queue), self.fifo_config(queue) >> 16);
            let least = if completely { depth } else { depth.div_ceil(2) };
            host.slots(queue) > 0 && free >= least
        };
        self.gintsts
            | CMOD
            | bit(has_room(NON_PERIODIC, self.gahbcfg & TXFELVL != 0), NPTXFE)
            | bit(has_room(PERIODIC, self.gahbcfg & PTXFELVL != 0), PTXFE)
            | bit(host.channel_interrupts() & host.haintmsk != 0, HCINT)
            | bit(host.port.flags != 0, HPRTINT)
            | bit(self.receive.first().is_some(), RXFLVL)
    }

    pub(super) fn host_read(&self, offset: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        let host = &self.host;
        Ok(match offset {
            reg::HPTXFSIZ => host.periodic,
            reg::HCFG => host.hcfg,
            reg::HFIR => host.hfir,
            reg::HFNUM => self.frame_number(cx),
            reg::HPTXSTS => self.queue_status(PERIODIC),
            reg::HAINT => host.channel_interrupts(),
            reg::HAINTMSK => host.haintmsk,
            reg::HPRT => self.port_read(cx),
            reg::HCCHAR0..reg::HOST_END => {
                let (n, which) = channel_register(offset);
                let Some(channel) = host.channels.get(n) else {
                    return if n < 16 { Ok(0) } else { Err(self.names.no_model(offset)) };
                };
                let bit = |is_set, bit| if is_set { bit } else { 0 };
                match which {
                    0 => {
                        let enabled = bit(channel.is_enabled, CHENA);
                        channel.config | enabled | bit(channel.disables, CHDIS)
                    }
                    HCINTX => channel.flags,
                    HCINTMSK => channel.mask,
                    HCTSIZ => channel.size(),
                    HCSPLT => channel.split,
                    HCDMA => channel.dma,
                    _ => return Err(self.names.no_model(offset)),
                }
            }
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// OTG_HFNUM.
    fn frame_number(&self, cx: &BusCx) -> u32 {
        let host = &self.host;
        let left = host.frame_due().map_or(Time::ZERO, |end| end.max(cx.time()) - cx.time());
        let clocks =
            u128::from(left.as_ps()) * u128::from(host.clock(self.phy_hz())) / 1_000_000_000_000;
        (clocks as u32) << 16 | u32::from(host.frame)
    }

    fn port_read(&self, cx: &BusCx) -> u32 {
        let port = &self.host.port;
        let [dp, dm] = self.wires.phy.connection.levels(cx.nets, cx.time());
        let speed = match port.speed {
            Some(Speed::Full) if port.is_enabled => PSPD_FULL,
            Some(Speed::Low) if port.is_enabled => PSPD_LOW,
            // At high speed too.
            _ => 0,
        } | port.test << PTCTL.trailing_zeros();
        let bits = [
            (dm == Level::High, 1 << 11),
            (dp == Level::High, 1 << 10),
            (port.is_powered, PPWR),
            (port.resets, PRST),
            (port.suspended, PSUSP),
            (port.resumes, PRES),
            (port.is_enabled, PENA),
            (port.speed.is_some(), PCSTS),
        ];
        let set = bits.into_iter().filter(|(is_set, _)| *is_set);
        set.fold(speed | port.flags, |value, (_, bit)| value | bit)
    }

    pub(super) fn host_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let host = &mut self.host;
        match offset {
            reg::HPTXFSIZ if host.queues[PERIODIC].words(host.busy_in(PERIODIC)) != 0 => {
                return undefined(
                    "a write to the size of a transmit FIFO of the OTG with data in it",
                );
            }
            reg::HPTXFSIZ => host.periodic = value,
            reg::HCFG
                if self.variant.is_hs
                    && host.port.speed.is_some()
                    && (host.hcfg ^ value) & FSLSS != 0 =>
            {
                // "Do not make changes to this field after initial
                // programming."
                return undefined("FSLSS of OTG_HCFG changed with a device on the port");
            }
            reg::HCFG if value & !(FSLSS | FSLSPCS) != 0 => {
                return unmodelled("a reserved bit of OTG_HCFG");
            }
            reg::HCFG if self.variant.is_hs => host.hcfg = value,
            // FSLSS is read-only.
            reg::HCFG => host.hcfg = value & FSLSPCS,
            reg::HFIR => return self.interval_write(value),
            reg::HFNUM | reg::HPTXSTS | reg::HAINT => {}
            reg::HAINTMSK => host.haintmsk = value & 0xFFFF,
            reg::HPRT => return self.port_write(value, cx),
            reg::HCCHAR0..reg::HOST_END => return self.channel_write(offset, value, cx),
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    fn interval_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let host = &mut self.host;
        if value & !(RLDCTRL | FRIVL) != 0 {
            return unmodelled("a reserved bit of OTG_HFIR");
        }
        if value & FRIVL == 0 {
            return undefined("a frame of the OTG without length (FRIVL of OTG_HFIR)");
        }
        // "Do not change the value of this field after the initial
        // configuration, unless the RLDCTRL bit is set."
        let is_changed = host.is_timed && value & FRIVL != host.hfir & FRIVL;
        if is_changed && value & RLDCTRL == 0 {
            return undefined("FRIVL of OTG_HFIR changed again without RLDCTRL");
        }
        host.hfir = value;
        host.is_timed = host.port.is_enabled;
        Ok(())
    }

    /// A write to OTG_HPRT.
    fn port_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.test_write(value)?;
        let host = &mut self.host;
        host.port.flags &= !value;
        if value & PENA != 0 {
            host.port_disable();
        }
        let port = &mut host.port;
        let resets = value & PRST != 0;
        if resets && !port.resets {
            port.resumes = false;
            host.port_disable();
        }
        let port = &mut host.port;
        port.resets = resets;
        let (suspends, resumes) = (value & PSUSP != 0, value & PRES != 0);
        if resumes && !port.resumes && !resets {
            if !std::mem::take(&mut port.suspended) {
                return undefined("PRES of OTG_HPRT on a port that is not suspended");
            }
            port.is_quiet = false;
        } else if suspends && !port.suspended && !resumes && !port.resumes && !resets {
            if port.is_enabled {
                port.suspended = true;
            } else {
                // TinyUSB writes it along with the flags, before it powers the
                // port.
                let by = "PSUSP of OTG_HPRT on a port that is not enabled";
                cx.report(Finding::undefined_register(cx.time(), by));
            }
        }
        port.resumes = resumes && !resets;
        port.is_powered = value & PPWR != 0;
        self.host_follow(cx)
    }

    /// Take PTCTL of a write to OTG_HPRT, whose test mode lasts for as long as
    /// the port has power.
    // TODO: measure on hardware how the OTG_HS leaves one. USB 2.0 section
    // 11.24.2.13 has a hub do so by its reset.
    fn test_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let port = &mut self.host.port;
        let (test, old) = ((value & PTCTL) >> PTCTL.trailing_zeros(), port.test);
        if value & PPWR == 0 && old != 0 {
            return Ok(());
        }
        if old != 0 && (test != old || value & (PRST | PSUSP | PRES) != 0) {
            return undefined("a test mode of the OTG_HS (PTCTL of OTG_HPRT) left with PPWR set");
        }
        if test != 0 && (!self.variant.is_hs || test_mode(test).is_none()) {
            return unmodelled("Test_Force_Enable of the OTG_HS, or a reserved PTCTL of OTG_HPRT");
        }
        if test != 0 && !(port.is_enabled && port.is_fast) {
            return undefined(
                "a test mode (PTCTL of OTG_HPRT) on a port that is not at high speed",
            );
        }
        port.test = test;
        Ok(())
    }

    fn channel_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (n, which) = channel_register(offset);
        let (is_hs, is_high_speed) = (self.variant.is_hs, self.host.is_high_speed());
        let Some(channel) = self.host.channels.get_mut(n) else {
            // ST's HAL stops 16 channels.
            return if n < 16 { Ok(()) } else { Err(self.names.no_model(offset)) };
        };
        match which {
            0 => return self.characteristics_write(n, value, cx),
            HCINTX => channel.flags &= !value,
            // ST's HAL and TinyUSB set bits that other chips have.
            HCINTMSK => channel.mask = value & (HCINT_BITS | if is_hs { HS_HCINT_BITS } else { 0 }),
            HCTSIZ if value & DOPNG != 0 && !is_high_speed => {
                return undefined("a PING, which is of high speed (DOPNG of OTG_HCTSIZx)");
            }
            HCTSIZ if !channel.is_enabled => channel.size_set(value),
            HCTSIZ if value & DOPNG != 0 => return self.ping_write(n, value, cx),
            // TinyUSB clears DOPNG after the ACK, which has done so.
            HCTSIZ if value == channel.size() => {}
            HCTSIZ => {
                return undefined("a write to OTG_HCTSIZx of a channel that is enabled");
            }
            HCSPLT if value >> 31 != 0 => {
                return unmodelled("a split transaction (SPLITEN of OTG_HCSPLTx)");
            }
            HCSPLT if is_hs => {
                known_check(value, SPLIT, "a reserved bit of OTG_HCSPLTx")?;
                channel.split = value;
            }
            HCDMA if is_hs => channel.dma = value,
            HCSPLT | HCDMA => {}
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// A write to OTG_HCTSIZx with DOPNG for a channel that is enabled.
    ///
    /// Section 73.15.5: "the application can send a ping token either by
    /// setting the DOPING bit in OTG_HCTSIZx before enabling the channel or by
    /// just writing the OTG_HCTSIZx register with the DOPING bit set when the
    /// channel is already enabled."
    fn ping_write(&mut self, n: usize, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let has_dma = self.has_dma();
        let host = &mut self.host;
        let channel = &mut host.channels[n];
        let queue = &host.queues[channel.queue()];
        let is_own = |request: &Request| request.channel == n;
        let is_busy = host.busy.as_ref().is_some_and(|(_, request)| is_own(request))
            || queue.requests.iter().any(is_own)
            || queue.partial.as_ref().is_some_and(|(of, _)| *of == n);
        if has_dma || is_busy || channel.is_halting {
            return undefined("DOPNG of OTG_HCTSIZx set on a channel that is still at work");
        }
        channel.size_set(value);
        channel.is_over = false;
        let channel = *channel;
        self.channel_check(&channel, cx)?;
        self.host.channels[n].is_sized = false;
        if self.host.port.is_enabled { self.post(n, Work::Ping, cx) } else { Ok(()) }
    }

    /// A write to OTG_HCCHARx.
    fn characteristics_write(
        &mut self,
        n: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & 1 << 16 != 0 {
            return unmodelled("a reserved bit of OTG_HCCHARx");
        }
        let channel = &mut self.host.channels[n];
        channel.config = value & !(CHENA | CHDIS);
        channel.disables = channel.is_halting;
        match (value & CHENA != 0, value & CHDIS != 0) {
            (true, false) if channel.is_halting => {
                undefined("a channel of the OTG enabled before it is halted")
            }
            (true, false) => self.channel_enable(n, cx),
            (true, true) if channel.is_halting => Ok(()),
            (true, true) => {
                (channel.is_enabled, channel.disables, channel.is_halting) = (true, true, true);
                self.channel_clear(n);
                self.post(n, Work::Halt, cx)
            }
            // "By programming the OTG_HCCHARx register with the CHDIS bit set
            // to 1 which automatically clears the CHENA bit to 0", to flush its
            // requests.
            (false, true) => {
                (channel.is_enabled, channel.disables, channel.is_halting) = (false, true, false);
                self.channel_clear(n);
                Ok(())
            }
            (false, false) => Ok(()),
        }
    }

    /// Take back the requests of channel `n`.
    fn channel_clear(&mut self, n: usize) {
        self.host.queues.iter_mut().for_each(|queue| queue.remove(n));
    }

    /// CHENA of OTG_HCCHARx: each write of it asks for an IN.
    fn channel_enable(&mut self, n: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let channel = self.host.channels[n];
        if !channel.is_enabled {
            self.channel_check(&channel, cx)?;
            let channel = &mut self.host.channels[n];
            (channel.is_enabled, channel.is_over) = (true, false);
            channel.is_sized &= channel.is_in();
        } else if channel.is_over || !channel.is_in() && !self.waits_for_empty(n) {
            return Ok(());
        }
        if self.has_dma() {
            // It asks for what the transfer needs by itself.
            self.dma_fetch_drop(n);
            return Ok(());
        }
        if !self.host.port.is_enabled {
            // Its device has gone, and firmware is yet to hear of it.
            return Ok(());
        }
        match channel.is_in() {
            true => self.post(n, Work::In, cx),
            false if channel.pings => self.post(n, Work::Ping, cx),
            false if channel.bytes == 0 => self.post(n, Work::Out(Vec::new()), cx),
            false => Ok(()),
        }
    }

    /// Whether OUT channel `n` has yet to send a packet without data, which a
    /// PING went before.
    fn waits_for_empty(&self, n: usize) -> bool {
        let (host, channel) = (&self.host, &self.host.channels[n]);
        let queue = channel.queue();
        let mut waiting = host.queues[queue].requests.iter().chain(host.busy_in(queue));
        let is_asked = waiting.any(|request| request.channel == n);
        channel.goes_on() && channel.bytes == 0 && !channel.pings && !is_asked
    }

    /// Check what firmware asks of a channel that it enables.
    fn channel_check(&self, channel: &Channel, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let most = channel.most();
        if most == 0 || channel.packets == 0 {
            return undefined("a channel of the OTG enabled without MPSIZ or PKTCNT");
        }
        let is_high_speed = self.host.is_high_speed();
        let is_burst = is_high_speed && channel.is_isochronous();
        let fits = match channel.pid {
            _ if is_burst && !channel.is_in() => channel.pid == channel.burst_pid(),
            DATA2 => is_burst,
            SETUP => channel.is_setup() && !channel.is_in(),
            _ => true,
        };
        if !fits {
            return undefined("a channel of the OTG with a DPID that its type has not");
        }
        if channel.pings && (channel.is_in() || channel.queue() == PERIODIC || channel.is_setup()) {
            return undefined("DOPNG of OTG_HCTSIZx on a channel that is no bulk or control OUT");
        }
        if !channel.is_in() {
            if !channel.is_sized {
                return unmodelled(
                    "an OUT of the OTG enabled again without a write to OTG_HCTSIZx",
                );
            }
            if channel.packets != channel.bytes.div_ceil(most).max(1) {
                return undefined("an OUT of the OTG whose PKTCNT does not fit XFRSIZ");
            }
        }
        if channel.queue() == PERIODIC {
            let burst = channel.burst();
            match burst {
                0 => {
                    let by = "MCNT of OTG_HCCHARx at 0 for a periodic endpoint, which \"yields \
                              undefined results\" (RM0456 rev 7 section 72.15.28)";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                2.. if !is_high_speed => {
                    return undefined(
                        "more than one transaction in a frame (MCNT of OTG_HCCHARx) below high \
                         speed",
                    );
                }
                _ => {}
            }
            let is_more = channel.packets > burst.max(1);
            if !channel.is_in() && is_more {
                return unmodelled("a periodic OUT of the OTG with more packets than MCNT");
            }
            if (self.has_dma() || is_burst) && is_more {
                return unmodelled(
                    "a periodic IN with more packets than MCNT, with the OTG_HS's DMA or \
                     isochronous at high speed",
                );
            }
        }
        match self.host.port.speed {
            Some(Speed::Full | Speed::High) if channel.config & LSDEV != 0 => {
                return unmodelled("a low-speed device behind a hub (LSDEV of OTG_HCCHARx)");
            }
            Some(Speed::Low) if channel.is_isochronous() => {
                return undefined("an isochronous transfer at low speed");
            }
            _ => {}
        }
        // FSLSPCS is for full and low speed.
        if self.host.port.is_enabled && !is_high_speed {
            let (speed, clock) = (self.host.port.speed, self.host.hcfg & FSLSPCS);
            // Section 73.14.24 has 00 reserved at full speed. ST's HAL leaves
            // it so with PHYLPC clear, and so does Linux, for which it is a PHY
            // at 30 or 60 MHz. 01 is for one "running at 48 MHz".
            let is_fast = self.variant.is_hs && self.gusbcfg & PHYLPC == 0;
            let fits = if is_fast { MHZ_60 } else { MHZ_48 };
            if clock != fits && !(clock == MHZ_6 && speed == Some(Speed::Low)) {
                return undefined(
                    "a transfer of the OTG without the FSLSPCS of OTG_HCFG for its speed",
                );
            }
        }
        self.host_fifos_check(channel)
    }

    /// Whether the host needs its clock, which STPPCLK alone may stop.
    pub(super) fn host_needs_clock(&self) -> bool {
        self.hosts && self.host.port.speed.is_some() && self.pcgcctl & STPPCLK == 0
    }

    /// Check what the host needs to send.
    fn host_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        self.wires.phy.host_check(cx)?;
        self.ahb_check(cx)
    }
}
