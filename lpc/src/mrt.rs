//! The multi-rate timer, MRT: UM11126 rev 2.8 chapter 26.
//!
//! Four channels count the bus clock down from a value less one. A channel is
//! at 0 for a clock, in which it sets its flag, and then starts again or, in
//! one-shot mode, is idle. The interrupt is requested from the next clock edge
//! on. The channels stand still while SYSCON has the clock of the MRT off and
//! in deep-sleep mode, where one that counts is a finding.
//!
//! MODCFG has its number of channels and of bits after reset, by table 564 and
//! the SVD. By table 559 it is 0 then. IRQ_FLAG is 0 after reset by table 559,
//! where table 566 has 3 for its bit 0.
//!
//! Not modelled, and faults: the one-shot stall mode, of which the manual does
//! not say whether it sets the flag, and the reserved mode.
// TODO: measure on hardware the clocks from the write of INTVALn to the flag,
// and from the flag to the interrupt.

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Reset, WaitFor};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused, Requests};
use crate::clocks::RESERVED;
use crate::power::LowPower;
use crate::syscon::Gate;

/// Table 559.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "INTVAL0", offset: 0x00, reset: Some(0) },
    Modelled { name: "TIMER0", offset: 0x04, reset: Some(IDLE) },
    Modelled { name: "CTRL0", offset: 0x08, reset: Some(0) },
    Modelled { name: "STAT0", offset: 0x0C, reset: Some(0) },
    Modelled { name: "INTVAL1", offset: 0x10, reset: Some(0) },
    Modelled { name: "TIMER1", offset: 0x14, reset: Some(IDLE) },
    Modelled { name: "CTRL1", offset: 0x18, reset: Some(0) },
    Modelled { name: "STAT1", offset: 0x1C, reset: Some(0) },
    Modelled { name: "INTVAL2", offset: 0x20, reset: Some(0) },
    Modelled { name: "TIMER2", offset: 0x24, reset: Some(IDLE) },
    Modelled { name: "CTRL2", offset: 0x28, reset: Some(0) },
    Modelled { name: "STAT2", offset: 0x2C, reset: Some(0) },
    Modelled { name: "INTVAL3", offset: 0x30, reset: Some(0) },
    Modelled { name: "TIMER3", offset: 0x34, reset: Some(IDLE) },
    Modelled { name: "CTRL3", offset: 0x38, reset: Some(0) },
    Modelled { name: "STAT3", offset: 0x3C, reset: Some(0) },
    Modelled { name: "MODCFG", offset: MODCFG, reset: Some(SIZE) },
    Modelled { name: "IDLE_CH", offset: IDLE_CH, reset: Some(0) },
    Modelled { name: "IRQ_FLAG", offset: IRQ_FLAG, reset: Some(0) },
];

/// The registers of a channel, each of which has 16 bytes.
const INTVAL: u32 = 0x0;
const TIMER: u32 = 0x4;
const CTRL: u32 = 0x8;
const STAT: u32 = 0xC;
const CHANNELS: usize = 4;

const MODCFG: u32 = 0xF0;
const IDLE_CH: u32 = 0xF4;
const IRQ_FLAG: u32 = 0xF8;

/// INTVALn (table 560).
const IVALUE: u32 = 0xFF_FFFF;
const LOAD: u32 = 1 << 31;
/// TIMERn of an idle channel (table 561).
const IDLE: u32 = 0xFF_FFFF;
/// CTRLn (table 562).
const INTEN: u32 = 1 << 0;
const MODE: u32 = 3 << 1;
const ONE_SHOT: u32 = 1 << 1;
/// STATn (table 563).
const INTFLAG: u32 = 1 << 0;
const RUN: u32 = 1 << 1;
const INUSE: u32 = 1 << 2;
/// MODCFG (table 564): NOC and NOB, which only read, and MULTITASK.
const SIZE: u32 = 0x17 << 4 | 0x3;
const MULTITASK: u32 = 1 << 31;
/// Where IDLE_CH has the channel, and what it has if none is idle (table 565).
const CHAN_AT: u32 = 4;
const NO_CHANNEL: u32 = 0xF;

/// The bit of the MRT in AHBCLKCTRL1.
const GATE: Gate = Gate::new(1, 0);

/// A channel that counts.
#[derive(Clone, Copy)]
struct Count {
    /// The cycle in which it is at 0.
    zero_at: u64,
    /// It has set the flag for that.
    is_flagged: bool,
}

#[derive(Clone, Copy, Default)]
struct Channel {
    /// IVALUE.
    interval: u32,
    /// INTEN and MODE.
    control: u32,
    /// None while the channel is idle.
    count: Option<Count>,
    flag: bool,
    in_use: bool,
}

impl Channel {
    /// Start to count from `interval` less one at the cycle `now`.
    fn start(&mut self, now: u64) {
        let count = |interval: u64| Count { zero_at: now + interval - 1, is_flagged: false };
        self.count = (self.interval != 0).then(|| count(self.interval.into()));
        self.sync(now);
    }

    /// Do what is due up to the cycle `now`.
    fn sync(&mut self, now: u64) {
        let Some(count) = &mut self.count else { return };
        if count.zero_at <= now && !count.is_flagged {
            (self.flag, count.is_flagged) = (true, true);
        }
        if count.zero_at >= now {
            return;
        }
        if self.control & MODE == ONE_SHOT || self.interval == 0 {
            self.count = None;
            return;
        }
        let interval = u64::from(self.interval);
        let intervals = (now - count.zero_at).div_ceil(interval);
        count.zero_at += intervals * interval;
        count.is_flagged = count.zero_at == now;
        self.flag |= intervals > 1 || count.is_flagged;
    }

    /// The cycle in which the interrupt is due that the channel does not
    /// request yet, or an earlier one to ask again.
    fn due(&self) -> Option<u64> {
        let count = self.count.filter(|_| self.control & INTEN != 0 && !self.flag)?;
        Some(count.zero_at + u64::from(count.is_flagged))
    }
}

pub(crate) struct Mrt {
    irq: u32,
    channels: [Channel; CHANNELS],
    multitask: bool,
    /// The cycle from which the clock is off, if it is.
    stopped_at: Option<u64>,
    requests: Requests,
}

impl Mrt {
    /// An MRT that requests the interrupt `irq`.
    pub fn new(irq: u32) -> Mrt {
        let channels = [Channel::default(); CHANNELS];
        Mrt { irq, channels, multitask: false, stopped_at: None, requests: Requests::default() }
    }

    fn sync(&mut self, cycle: u64) {
        for channel in &mut self.channels {
            channel.sync(cycle);
        }
    }

    fn idle_channel(&mut self) -> u32 {
        let multitask = self.multitask;
        let is_idle = |channel: &Channel| {
            channel.count.is_none() && !channel.flag && !(multitask && channel.in_use)
        };
        match self.channels.iter().position(is_idle) {
            Some(idle) => {
                self.channels[idle].in_use = multitask;
                idle as u32
            }
            None => NO_CHANNEL,
        }
    }

    fn channel_read(&self, channel: usize, register: u32, cycle: u64) -> u32 {
        let channel = &self.channels[channel];
        match register {
            INTVAL => channel.interval,
            TIMER => channel.count.map_or(IDLE, |count| (count.zero_at - cycle) as u32),
            CTRL => channel.control,
            STAT => {
                let bits = [
                    (channel.flag, INTFLAG),
                    (channel.count.is_some(), RUN),
                    (channel.in_use, INUSE),
                ];
                bits.into_iter().filter(|(is_set, _)| *is_set).map(|(_, bit)| bit).sum()
            }
            _ => unreachable!("a register has four bytes"),
        }
    }

    fn channel_write(
        &mut self,
        channel: usize,
        register: u32,
        value: u32,
        cycle: u64,
    ) -> Result<(), Refused> {
        let channel = &mut self.channels[channel];
        match register {
            INTVAL if value & !(IVALUE | LOAD) != 0 => return Err(Refused::Unmodelled(RESERVED)),
            INTVAL => {
                channel.interval = value & IVALUE;
                if channel.count.is_none() || value & LOAD != 0 {
                    channel.start(cycle);
                }
            }
            TIMER => return Err(Refused::Unmodelled("a write to a register that is only read")),
            CTRL if value & !(INTEN | MODE) != 0 => return Err(Refused::Unmodelled(RESERVED)),
            CTRL if value & MODE > ONE_SHOT => {
                return Err(Refused::Unmodelled("the one-shot stall mode or the reserved one"));
            }
            CTRL => channel.control = value,
            STAT => {
                channel.flag &= value & INTFLAG == 0;
                channel.in_use &= value & INUSE == 0;
            }
            _ => unreachable!("a register has four bytes"),
        }
        Ok(())
    }
}

/// The channel whose registers are at `offset`, and which of them it is.
fn channel_register(offset: u32) -> Option<(usize, u32)> {
    let channel = offset as usize / 16;
    (channel < CHANNELS).then_some((channel, offset % 16))
}

impl Block for Mrt {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.sync(cx.cycle);
        if let Some((channel, register)) = channel_register(offset) {
            return Ok(self.channel_read(channel, register, cx.cycle));
        }
        Ok(match offset {
            MODCFG => SIZE | if self.multitask { MULTITASK } else { 0 },
            IDLE_CH => self.idle_channel() << CHAN_AT,
            IRQ_FLAG => {
                (0..).zip(&self.channels).map(|(n, channel)| u32::from(channel.flag) << n).sum()
            }
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.sync(cx.cycle);
        if let Some((channel, register)) = channel_register(offset) {
            return self.channel_write(channel, register, value, cx.cycle);
        }
        match offset {
            MODCFG if value & !(MULTITASK | 0x1FF) != 0 => {
                return Err(Refused::Unmodelled(RESERVED));
            }
            MODCFG => {
                self.multitask = value & MULTITASK != 0;
                for channel in &mut self.channels {
                    channel.in_use &= self.multitask;
                }
            }
            IDLE_CH => return Err(Refused::Unmodelled("a write to a register that is only read")),
            IRQ_FLAG if value >> CHANNELS != 0 => return Err(Refused::Unmodelled(RESERVED)),
            IRQ_FLAG => {
                for (n, channel) in self.channels.iter_mut().enumerate() {
                    channel.flag &= value >> n & 1 == 0;
                }
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Mrt::new(self.irq);
    }

    /// "It is recommended that the MRT counters are stopped before entering in
    /// deep-sleep mode" (section 26.3).
    fn sleep(&mut self, _: LowPower, cx: &mut BusCx) -> Result<(), Refused> {
        if self.channels.iter().any(|channel| channel.count.is_some()) {
            cx.report(Finding::clock_stopped(cx.time(), "MRT"));
        }
        Ok(())
    }

    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        *self = Mrt::new(self.irq);
        Ok(())
    }

    fn poll(&mut self, cx: &mut BusCx) {
        let is_on = cx.shared::<Shared>().has_bus_clock(GATE);
        if let Some(stopped_at) = self.stopped_at.filter(|_| is_on) {
            for count in self.channels.iter_mut().filter_map(|channel| channel.count.as_mut()) {
                count.zero_at += cx.cycle - stopped_at;
            }
            self.stopped_at = None;
        }
        if self.stopped_at.is_none() {
            self.sync(cx.cycle);
        }
        if !is_on {
            self.stopped_at.get_or_insert(cx.cycle);
        }
        let requests = |channel: &Channel| channel.flag && channel.control & INTEN != 0;
        self.requests.set(cx.cycle, self.channels.iter().any(requests).into());
    }

    fn waits(&self, _: &BusCx) -> Vec<WaitFor> {
        let due = self.channels.iter().filter_map(Channel::due).min();
        due.filter(|_| self.stopped_at.is_none()).map(WaitFor::Cycle).into_iter().collect()
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle)) << self.irq
    }
}
