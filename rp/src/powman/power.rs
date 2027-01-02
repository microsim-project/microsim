//! The power states: RP2350 datasheet sections 6.2 and 6.4.
//!
//! The switched core, the XIP memories and the two halves of the SRAM have a
//! power domain each. A write of REQ of STATE moves the chip to another state.
//! Domains of the SRAM go off and come back at once. The switched core goes off
//! once both processors sleep, and comes back when a pin or the alarm of the
//! always-on timer asks for it. It starts in the boot ROM then, as after a
//! reset. A Hazard3 need not sleep with msleep.POWERDOWN for that, as the Pico
//! SDK does not have it do so.
//!
//! A memory without power loses what it holds, which then reads as zero where
//! the chip has it "completely undefined" (section 6.5.5). An access to the
//! SRAM while its domain is off, or on its way there or back, is a fault.
//!
//! The pads hold what they do over a power-down, and are isolated after it
//! (section 9.7).
//!
//! An invalid request does nothing but set BAD_SW_REQ. Sections 6.2.3.1 and the
//! description of that bit say so, where that of STATE has the domains powered
//! up that it asks for.
//!
//! # Timing
//!
//! Each domain has a sequencer that takes eight steps up or down (tables 102 to
//! 105), of the length that POW_DELAY gives. The datasheet does not say in
//! which order the domains go. Here the SRAM goes off before the switched core
//! and the XIP memories, and comes back after them, when the processors run
//! already. Those two go at the same time, as do both halves of the SRAM.
//!
//! Not modelled, and faults: a pin as a wake-up whose pad has its input
//! disabled, a power-down while processor 1 is held in reset, a POW_FASTDIV of
//! 0, and the regulator staying in its low-power mode as the switched core
//! comes back. There is no debugger that asks for power.
// TODO: measure on hardware: the time that each move takes, whether an invalid
// request powers domains up, what a processor has to do to count as asleep, and
// what LAST_SWCORE_PWRUP reads after a reset (the model: bit 0).

use std::ops::Bound;
use std::task::Waker;

use microsim_core::peripheral::{Area, BusCx, Guard, MemoryRequest, Reset, WaitFor, WaitRequest};
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;

use super::supply::Supply;
use super::timer::Timer;
use crate::Shared;
use crate::pad::{Latch, Pad};

/// The domains, by their bits in REQ and CURRENT, which are set for one that is
/// off.
const SWCORE: u32 = 1 << 3;
const XIP: u32 = 1 << 2;
const SRAM0: u32 = 1 << 1;
const SRAM1: u32 = 1 << 0;

/// The first and the last address of each half of the SRAM (section 6.5.5).
const SRAM0_AREA: (u32, u32) = (0x2000_0000, 0x2003_FFFF);
const SRAM1_AREA: (u32, u32) = (0x2004_0000, 0x2008_1FFF);
const NO_POWER: &str = "an access to an SRAM whose power domain is off or changing (STATE of \
                        POWMAN)";

/// Of STATE (table 524).
const CHANGING: u32 = 1 << 13;
const WAITING: u32 = 1 << 12;
const BAD_SW_REQ: u32 = 1 << 10;
const PWRUP_WHILE_WAITING: u32 = 1 << 9;
const REQ_IGNORED: u32 = 1 << 8;
/// What a write of 1 clears.
pub(super) const FLAGS: u32 = PWRUP_WHILE_WAITING | REQ_IGNORED;
const REQ: u32 = 4;

/// Of SEQ_CFG (table 523): what can be written, and what the sequencer uses.
const SEQ_CFG_BITS: u32 = 0x11F3;
pub(super) const SEQ_CFG_RESET: u32 = USING_FAST_POWCK | 0x11F0;
const USING_FAST_POWCK: u32 = 1 << 20;
const USING_BOD_LP: u32 = 1 << 17;
const USE_FAST_POWCK: u32 = 1 << 12;
const USE_BOD_HP: u32 = 1 << 7;
const USE_BOD_LP: u32 = 1 << 6;
const USE_VREG_HP: u32 = 1 << 5;
const USE_VREG_LP: u32 = 1 << 4;
const HW_PWRUP_SRAM: u32 = SRAM0 | SRAM1;

const FASTDIV_BITS: u32 = 0x7FF;
pub(super) const FASTDIV_RESET: u32 = 0x40;
pub(super) const DELAY_RESET: u32 = 0x2011;

/// Of PWRUP0 to PWRUP3 (tables 545 to 548).
const RAW_STATUS: u32 = 1 << 10;
pub(super) const STATUS: u32 = 1 << 9;
const EDGE: u32 = 1 << 8;
const HIGH_RISING: u32 = 1 << 7;
const ENABLE: u32 = 1 << 6;
const SOURCE: u32 = 0x3F;
const CONFIG: u32 = 0x1FF;
pub(super) const PWRUP_RESET: u32 = 0x3F;

/// Of CURRENT_PWRUP_REQ and LAST_SWCORE_PWRUP (tables 549 and 550): the chip's
/// reset, PWRUP0 to PWRUP3 from bit 1 on, and the alarm.
const BY_RESET: u32 = 1 << 0;
const BY_ALARM: u32 = 1 << 6;

/// How many steps a domain's sequencer takes: IS_PD, and then bits 1 to 8.
const STEPS: u64 = 8;
const PS: u64 = 1_000_000_000_000;

/// What the findings of a wake-up pin name.
const BY: &str = "a wake-up of the power manager";

/// The number of the wait for the first wake-up pin among the power manager's.
const PINS_WAIT: u64 = 2;

/// Where the chip is on its way to another state.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Steady,
    /// The switched core goes off once the processors sleep.
    Waiting,
    /// It does, once the always-on timer runs from the LPOSC.
    Leaving,
    /// It is off, and the domains that go off with it are at the time `from`.
    Down {
        from: Time,
        /// The domains that were off before.
        was: u32,
    },
    /// It comes back at the time `at`.
    Rising {
        at: Time,
    },
    /// The domains of the SRAM have changed at the time `at`.
    Changing {
        at: Time,
    },
}

/// One of PWRUP0 to PWRUP3.
#[derive(Clone, Copy)]
struct Pin {
    config: u32,
    /// The edge that is latched.
    edge: bool,
    /// Its bit in CURRENT_PWRUP_REQ.
    requests: bool,
}

pub(super) struct Power {
    /// The domains that are off.
    current: u32,
    /// Those that are on the way to be.
    to: u32,
    phase: Phase,
    /// REQ, and the flags of STATE.
    request: u32,
    flags: u32,
    /// The processors that sleep, as [`crate::clocks::Clocks`] has them.
    asleep: [Option<u32>; 2],
    seq_cfg: u32,
    /// The sequencer's clock is `clk_ref` while the switched core is on.
    fast: bool,
    bod_lp: bool,
    pub(super) fastdiv: u32,
    pub(super) delay: u32,
    pins: [Pin; 4],
    last: u32,
    /// What the pads of both banks held as the switched core went off, the QSPI
    /// bank's first.
    latches: Vec<Latch>,
}

impl Default for Power {
    /// As after a reset of the whole chip, with every domain on.
    fn default() -> Power {
        Power {
            current: 0,
            to: 0,
            phase: Phase::Steady,
            request: 0,
            flags: 0,
            asleep: [None; 2],
            seq_cfg: SEQ_CFG_RESET & SEQ_CFG_BITS,
            fast: true,
            bod_lp: false,
            fastdiv: FASTDIV_RESET,
            delay: DELAY_RESET,
            pins: [Pin { config: PWRUP_RESET, edge: false, requests: false }; 4],
            last: BY_RESET,
            latches: Vec::new(),
        }
    }
}

/// The pad that SOURCE of a wake-up selects: "An invalid selection will be
/// ignored".
fn pad(config: u32, shared: &Shared) -> Option<Pad> {
    match (config & SOURCE) as usize {
        gpio @ 0..48 => shared.bank0.get(gpio).copied(),
        48 => Some(shared.qspi[1]),
        data @ 49..53 => Some(shared.qspi[data - 47]),
        53 => Some(shared.qspi[0]),
        _ => None,
    }
}

impl Power {
    /// "POWMAN register writes are ignored until the transition completes."
    pub(super) fn ignores_writes(&self) -> bool {
        !matches!(self.phase, Phase::Steady | Phase::Waiting)
    }

    pub(super) fn state(&self) -> u32 {
        let phase = match self.phase {
            Phase::Steady => 0,
            Phase::Waiting => WAITING,
            _ => CHANGING,
        };
        // "After the STATE.CHANGING flag is cleared STATE.CURRENT is updated."
        let current = match self.phase {
            Phase::Down { was, .. } => was,
            _ => self.current,
        };
        phase | self.flags | self.request << REQ | current
    }

    pub(super) fn seq_cfg(&self) -> u32 {
        let fast = if self.fast { USING_FAST_POWCK } else { 0 };
        let bod = if self.bod_lp { USING_BOD_LP } else { 0 };
        self.seq_cfg | fast | bod
    }

    pub(super) fn seq_cfg_set(&mut self, bits: u32) -> Result<(), &'static str> {
        if bits & USE_VREG_HP == 0 {
            return Err("a power-up that leaves the regulator in its low-power mode (SEQ_CFG)");
        }
        self.seq_cfg = bits & SEQ_CFG_BITS;
        Ok(())
    }

    pub(super) fn fastdiv_set(&mut self, bits: u32) -> Result<(), &'static str> {
        match bits & FASTDIV_BITS {
            0 => Err("a POW_FASTDIV of 0"),
            divisor => {
                self.fastdiv = divisor;
                Ok(())
            }
        }
    }

    /// PWRUP0 to PWRUP3, by `index`.
    pub(super) fn pin(&self, index: usize, cx: &mut BusCx) -> u32 {
        let Pin { config, edge, requests } = self.pins[index];
        let pad = pad(config, cx.shared()).filter(|_| config & ENABLE != 0);
        let high = pad.is_some_and(|pad| pad.input(BY, cx));
        let raw = if high { RAW_STATUS } else { 0 };
        config | raw | if edge || requests { STATUS } else { 0 }
    }

    /// "Set to 0 to disable the wakeup source and clear a pending wakeup event.
    /// If using edge detect a latched edge needs to be cleared by writing 1 to
    /// the status register also" (table 545).
    pub(super) fn pin_set(&mut self, index: usize, bits: u32) {
        let pin = &mut self.pins[index];
        pin.config = bits & CONFIG;
        pin.edge &= bits & STATUS == 0;
        let enabled = bits & ENABLE != 0;
        pin.requests = enabled && (pin.requests || pin.edge && bits & EDGE != 0);
    }

    /// CURRENT_PWRUP_REQ.
    pub(super) fn requests(&self, timer: &Timer) -> u32 {
        let pins = (0..4).filter(|&pin| self.pins[pin].requests);
        let pins = pins.fold(0, |requests, pin| requests | 1 << (pin + 1));
        pins | if timer.powers_up() { BY_ALARM } else { 0 }
    }

    /// LAST_SWCORE_PWRUP.
    pub(super) fn last(&self) -> u32 {
        self.last
    }

    /// The sources STATE_REQ_IGNORED and PWRUP_WHILE_WAITING of INTR (table
    /// 556).
    pub(super) fn intr(&self) -> u32 {
        (self.flags & FLAGS) >> 6
    }

    /// The core that `cx` has has gone to sleep, or woken.
    pub(super) fn sleep(&mut self, sleeps: bool, cx: &BusCx) {
        let resets = cx.shared::<Shared>().core_1_resets;
        self.asleep[cx.core()] = sleeps.then_some(resets);
    }

    /// Take the write of `bits` to STATE.
    pub(super) fn request(&mut self, bits: u32, timer: &Timer, cx: &mut BusCx) {
        self.flags &= !(bits & FLAGS);
        let to = bits >> REQ & 0xF;
        if to == self.current {
            // Which cancels a request that waits.
            (self.request, self.to, self.phase) = (to, to, Phase::Steady);
            self.flags &= !BAD_SW_REQ;
            return;
        }
        if self.requests(timer) != 0 {
            self.flags |= REQ_IGNORED;
            return;
        }
        self.request = to;
        self.flags &= !BAD_SW_REQ;
        let (up, down) = (self.current & !to, to & !self.current);
        if up != 0 && down != 0 || to & (SWCORE | XIP) == XIP {
            self.flags |= BAD_SW_REQ;
            return;
        }
        self.to = to;
        if down & SWCORE != 0 {
            self.phase = Phase::Waiting;
        } else {
            self.phase = Phase::Changing { at: cx.time() + self.srams_take(up | down, cx) };
            self.srams_lose(down, cx);
        }
    }

    /// How long the halves of the SRAM among `domains` take to go on or off.
    ///
    /// SRAM_STEP is "measured in units of the powman tick period": that of the
    /// LPOSC, which "is not divided", or of `clk_ref` after the divider.
    fn srams_take(&self, domains: u32, cx: &BusCx) -> Time {
        if domains & (SRAM0 | SRAM1) == 0 {
            return Time::ZERO;
        }
        let clocks = &cx.shared::<Shared>().clocks;
        let (hz, divisor) = match clocks.ref_hz(cx.time()).ok().filter(|_| self.fast) {
            Some(hz) => (hz, self.fastdiv),
            None => (clocks.start.lposc_hz.unwrap_or(1), 1),
        };
        let steps = STEPS * u64::from(self.delay >> 8 & 0xFF).max(1);
        Time::from_ps(steps * u64::from(divisor) * PS / hz.max(1))
    }

    /// How long the switched core and the XIP memories among `domains` take.
    fn core_takes(&self, domains: u32, cx: &BusCx) -> Time {
        let of = |domain, at: u32| match domains & domain {
            0 => 0,
            _ => STEPS * u64::from(self.delay >> at & 0xF).max(1),
        };
        let hz = cx.shared::<Shared>().clocks.start.lposc_hz.unwrap_or(1);
        Time::from_ps(of(SWCORE, 0).max(of(XIP, 4)) * PS / hz)
    }

    /// The halves of the SRAM among `domains` lose their power.
    fn srams_lose(&self, domains: u32, cx: &mut BusCx) {
        for (domain, (first, last)) in [(SRAM0, SRAM0_AREA), (SRAM1, SRAM1_AREA)] {
            if domains & domain != 0 {
                cx.memory(MemoryRequest::PowerOffPart { addr: first, len: last - first + 1 });
            }
        }
        self.srams_guard(cx);
    }

    /// Have each access fault to a half of the SRAM that is off, or not yet on.
    fn srams_guard(&self, cx: &mut BusCx) {
        let off = self.current | self.to;
        let area = match (off & SRAM0 != 0, off & SRAM1 != 0) {
            (false, false) => None,
            (true, false) => Some(SRAM0_AREA),
            (false, true) => Some(SRAM1_AREA),
            (true, true) => Some((SRAM0_AREA.0, SRAM1_AREA.1)),
        };
        let addr = SRAM0_AREA.0;
        // One for the data, which a DMA reads too, and one for the code.
        let (own_code, read_only, what) = (false, Vec::new(), NO_POWER);
        let guard = area.map(|area| Guard { private: Some(area), own_code, read_only, what });
        cx.memory(MemoryRequest::Guard { addr, guard });
        let (read, write, execute) = (true, true, false);
        let area = area.map(|(first, last)| Area { first, last, read, write, execute, what });
        cx.memory(MemoryRequest::Restrict { addr, areas: area.into_iter().collect() });
    }

    /// Whether no move to another state is under way.
    pub(super) fn is_steady(&self) -> bool {
        self.phase == Phase::Steady
    }

    /// When there is something to do next, if nothing outside comes before.
    pub(super) fn next_at(&self, timer: &Timer, now: Time) -> Option<Time> {
        match self.phase {
            Phase::Steady | Phase::Waiting => None,
            Phase::Leaving => (!timer.runs_from_xosc()).then_some(now),
            Phase::Down { from, .. } => Some(from).filter(|&from| from > now),
            Phase::Rising { at } | Phase::Changing { at } => Some(at),
        }
    }

    /// Go on with the move to another state, as far as it has come by now.
    pub(super) fn follow(
        &mut self,
        timer: &mut Timer,
        supply: &mut Supply,
        waker: Option<&Waker>,
        cx: &mut BusCx,
    ) -> Result<(), &'static str> {
        let now = cx.time();
        let asleep = self.phase == Phase::Waiting && self.is_asleep(cx)?;
        match self.phase {
            Phase::Waiting if self.requests(timer) != 0 => {
                self.flags |= FLAGS;
                (self.request, self.to, self.phase) = (self.current, self.current, Phase::Steady);
            }
            Phase::Waiting if asleep => {
                self.pins_check(cx)?;
                timer.lposc_take(now);
                self.phase = Phase::Leaving;
            }
            Phase::Leaving if !timer.runs_from_xosc() => {
                let uses = [USE_VREG_LP, USE_BOD_LP].map(|bit| self.seq_cfg & bit != 0);
                supply.low_enter(uses, now, cx)?;
                let down = self.to & !self.current;
                let takes = self.srams_take(down, cx) + self.core_takes(down, cx);
                self.srams_lose(down, cx);
                self.bod_lp |= self.seq_cfg & USE_BOD_LP != 0;
                self.phase = Phase::Down { from: now + takes, was: self.current };
                self.current = self.to;
                let Shared { qspi, bank0, .. } = cx.shared::<Shared>();
                let pads = qspi.iter().chain(bank0);
                self.latches = pads.map(|pad| pad.latched(cx.nets)).collect();
                // The blocks that lose their memory with the XIP domain go by
                // the cause.
                let off = self.to & XIP != 0;
                cx.hold_in_reset(if off { Reset::Shutdown } else { Reset::Standby });
            }
            Phase::Down { from, .. } if now >= from => {
                self.pins_look(from, waker, cx);
                let requests = self.requests(timer);
                if requests != 0 {
                    self.last = requests;
                    // A half of the SRAM whose bit is set does not change.
                    self.to = self.current & self.seq_cfg & HW_PWRUP_SRAM;
                    self.request = self.to;
                    self.phase = Phase::Rising { at: now + self.core_takes(self.current, cx) };
                }
            }
            Phase::Rising { at } if now >= at => {
                supply.low_exit(self.seq_cfg & USE_BOD_HP != 0, now, cx)?;
                self.current &= !(SWCORE | XIP);
                self.fast = self.seq_cfg & USE_FAST_POWCK != 0;
                self.bod_lp &= self.seq_cfg & USE_BOD_HP == 0;
                self.phase = match self.current & !self.to {
                    0 => Phase::Steady,
                    up => Phase::Changing { at: now + self.srams_take(up, cx) },
                };
                cx.reset_release();
            }
            Phase::Changing { at } if now >= at => {
                (self.current, self.phase) = (self.to, Phase::Steady);
                self.srams_guard(cx);
            }
            _ => {}
        }
        Ok(())
    }

    /// Whether both processors sleep.
    fn is_asleep(&mut self, cx: &BusCx) -> Result<bool, &'static str> {
        let shared = cx.shared::<Shared>();
        // A reset wakes core 1.
        self.asleep[1] = self.asleep[1].filter(|&resets| resets == shared.core_1_resets);
        let [core_0, core_1] = self.asleep.map(|core| core.is_some());
        if core_0 && shared.core_1_held {
            return Err("a power-down while processor 1 is held in reset");
        }
        Ok(core_0 && core_1)
    }

    /// The pins that are to wake the chip, and the place of each.
    fn pins<'a>(&'a self, shared: &'a Shared) -> impl Iterator<Item = (usize, Pad)> + 'a {
        let enabled = self.pins.iter().enumerate().filter(|(_, pin)| pin.config & ENABLE != 0);
        enabled.filter_map(|(index, pin)| Some((index, pad(pin.config, shared)?)))
    }

    fn pins_check(&self, cx: &BusCx) -> Result<(), &'static str> {
        match self.pins(cx.shared()).all(|(_, pad)| pad.input_enabled()) {
            true => Ok(()),
            false => Err("a wake-up from a pin whose pad has its input disabled"),
        }
    }

    /// Latch what the wake-up pins have had since `from`, when the chip was
    /// powered down: "The wakeups are not enabled until the power sequencer
    /// completes the power down operation" (section 6.2.3.2). Have the chip
    /// look again when one changes.
    fn pins_look(&mut self, from: Time, waker: Option<&Waker>, cx: &mut BusCx) {
        let pins: Vec<(usize, Pad)> = self.pins(cx.shared()).collect();
        for (index, pad) in pins {
            let config = self.pins[index].config;
            let wanted = config & HIGH_RISING != 0;
            let is = pad.input(BY, cx) == wanted;
            let since = (Bound::Excluded(from), Bound::Included(cx.moment()));
            let mut changes = cx.nets.reading_changes_in(pad.reads, since);
            let came = changes.any(|change| (change.to == Level::High) == wanted);
            let pin = &mut self.pins[index];
            pin.edge |= config & EDGE != 0 && came;
            pin.requests |= if config & EDGE != 0 { pin.edge } else { is || came };
            if let Some(waker) = waker {
                let (wait, on) = (PINS_WAIT + index as u64, WaitFor::Net(pad.net));
                cx.wait(WaitRequest::Cancel(wait, on));
                cx.wait(WaitRequest::Wait(wait, on, waker.clone()));
            }
        }
    }

    /// The chip is reset after `cause`, with the processors awake. Any but the
    /// power-down and the watchdog's has every domain on again (table 560).
    pub(super) fn chip_reset(&mut self, cause: Reset, cx: &mut BusCx) {
        self.asleep = [None; 2];
        match cause {
            Reset::Standby | Reset::Shutdown => {
                let Shared { qspi, bank0, .. } = cx.shared_mut::<Shared>();
                for (pad, latch) in qspi.iter_mut().chain(bank0).zip(self.latches.drain(..)) {
                    pad.latch_keep(latch);
                }
                // The tasks that follow the peripherals' lines have put the
                // pins back to what they did before them.
                Shared::settle_all(cx);
            }
            Reset::Watchdog => {}
            _ => {
                let off = self.current | self.to;
                *self = Power::default();
                if off != 0 {
                    self.srams_guard(cx);
                }
            }
        }
    }
}
