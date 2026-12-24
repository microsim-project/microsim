//! The real-time clock counter, RTC. SLAU445I chapter 15, and SLASE59F
//! section 6.10.11.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out the counter from the edges of its
//! clock since they last looked, at each access and when the function wakes
//! for the next overflow.
//!
//! # Counter
//!
//! RTCCNT counts the rising edges of the clock that RTCSS selects, divided by
//! the predivider that RTCPS selects, section 15.2.2. On the MSP430FR2433 the
//! device-specific clock, 01b, is SMCLK, and 11b is the VLO, SLASE59F table
//! 6-7. 00b stops the counter, which keeps its value. The counter counts from
//! 0 to the shadow register's value, and the divided clock's next edge after
//! that is the overflow: it clears the counter, loads the shadow register
//! from RTCMOD and sets RTCIFG, sections 15.2.1 and 15.2.3. A period is so
//! RTCMOD + 1 cycles of the divided clock, as figure 15-2 shows the counter at
//! the shadow's 4000h before 0000h. With RTCMOD 0 the counter overflows at
//! each cycle.
//!
//! RTCSR clears the counter and the predivider at once, and the divided
//! clock's next edge loads the shadow register from RTCMOD, which that edge
//! then counts with, section 15.2.1 and table 15-2. So the first overflow
//! after RTCSR comes RTCMOD + 1 cycles of the divided clock after it.
//!
//! # Interrupts
//!
//! RTCIFG requests the RTC's interrupt with RTCIE set. A read of RTCIV gives
//! 02h while RTCIFG is set, and clears it, section 15.2.4 and table 15-3. The
//! core entering the handler does not clear it.
//!
//! # Clocks and low-power modes
//!
//! SMCLK runs in AM and LPM0, section 15.1, and with SMCLKOFF set only on the
//! RTC's request, section 3.2.12. The VLO runs in AM, LPM0 and LPM3. The
//! counter counts in a clock domain of its own, so it overflows at its clock's
//! edges, whatever MCLK (see [`crate::bcs::Counting`]). It goes on with SMCLK
//! as it changes, or as SMCLKOFF or SMCLKREQEN change, which the clock system
//! signals: see [`crate::bcs::CLOCK_CHANGED`]. An overflow on SMCLK from the
//! DCO before the FLL has locked is a finding, as its time is not known: see
//! [`crate::fr2xx::cs`].
//!
//! # Resets
//!
//! The registers reset only with a brownout, `-{0}` in figures 15-3 to 15-6,
//! which [`Depth::Brownout`] stands for, and keep their values through a PUC,
//! a POR and a BOR.
//!
//! # LPM3.5 and LPM4.5
//!
//! The RTC is on the RTC LDO, which keeps its supply in LPM3.5, SLAU445I
//! section 1.4.3, and the chip enters LPM3.5 rather than LPM4.5 while it
//! counts (see [`crate::fr2xx::pmm`]). It goes on counting the VLO there, which
//! runs in LPM3.5, SLASE59F table 6-1, and an overflow with RTCIE set wakes
//! the chip, "The corresponding interrupt flag in the RTC is set", SLAU445I
//! section 1.4.3.2: the RTC drives a net of the chip's high for it, which the
//! reset logic follows (see [`crate::fr2xx::reset`]). In LPM4.5 "the RTC LDO
//! and the connected modules are switched off", so the registers are as after
//! a brownout once the chip wakes.
//!
//! After LPM3.5 "the state of the I/Os and the modules connected to the RTC
//! LDO are locked and remain unchanged until you clear the LOCKLPM5 bit",
//! section 1.4.3.2, and section 1.4.3.3 has firmware set the registers "exactly
//! the same way as they were configured before" meanwhile. So the counter
//! counts on, and reads see it, but neither document says what a write does
//! then: a write, or a read of RTCIV, which clears RTCIFG, faults until
//! LOCKLPM5 is cleared.
//!
//! # Not modelled, or not settled
//!
//! A fault, as not modelled: XT1CLK, which has no model, the counter counting
//! through a reset that leaves it alone, and the overflow's trigger of
//! Timer0_A3's CCI1B and of the ADC, SLASE59F section 6.10.11, which have no
//! input for it.
//!
//! A fault, as the documents leave it unsettled:
//!
//! - counting before RTCSR or an overflow has loaded the shadow register, whose
//!   value after a brownout SLAU445I does not give,
//! - a change of RTCSS or RTCPS while the counter counts, without RTCSR in the
//!   same write, as "An unexpected interrupt may happen during the clock source
//!   change", section 15.2.2,
//! - LPM3 and LPM4 while the counter counts SMCLK with SMCLKREQEN set, as
//!   section 3.2.12 has a peripheral's request keep its clock in any mode, and
//!   section 15.1 has SMCLK "functional in AM and LPM0 only",
//! - LPM4 while the counter counts the VLO, as SLAU445I section 15.1 has the
//!   RTC count "in AM and all LPMs except LPM4.5", and SLASE59F section 6.10.11
//!   and table 6-1 have it off in LPM4,
//! - LPM3.5 while the counter counts SMCLK, which is off in LPM3.5, SLASE59F
//!   table 6-1, and while RTCIFG requests the interrupt, as neither document
//!   says whether a flag that is set already wakes the chip,
//! - a byte read of RTCIV's upper byte, which may or may not clear RTCIFG, and
//!   writes of RTCIV and RTCCNT, whose bits are read-only, tables 15-3 and
//!   15-5.

// TODO: measure on an MSP430FR2433 whether the edge of the divided clock
// after RTCSR counts, whether RTCSR clears the predivider, and at which edge
// of the period RTCIFG is set: as the counter reaches the shadow's value, or
// as it goes to 0 from it.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::Peripheral as Description;

use super::cs::{Line, csctl8};
use super::sys::{Depth, Shared, depth};
use super::{read_lane, write_lane};
use crate::bcs::{CLOCK_CHANGED, Counting, Tick};

/// RTCCTL's bits. SLAU445I section 15.3.1, table 15-2.
pub mod ctl {
    pub const RTCSS: u16 = 0x3000;
    pub const RTCSS_SMCLK: u16 = 0x1000;
    pub const RTCSS_XT1CLK: u16 = 0x2000;
    pub const RTCSS_VLOCLK: u16 = 0x3000;
    pub const RTCPS: u16 = 0x0700;
    pub const RTCSR: u16 = 0x0040;
    pub const RTCIE: u16 = 0x0002;
    pub const RTCIFG: u16 = 0x0001;
}

/// The registers' offsets. Table 15-1.
mod offset {
    pub const RTCCTL: u32 = 0x00;
    pub const RTCIV: u32 = 0x04;
    pub const RTCMOD: u32 = 0x08;
    pub const RTCCNT: u32 = 0x0C;
}

/// RTCMOD after a brownout. Table 15-4.
const RTCMOD_RESET: u16 = 0xBEEF;

/// What the RTC is named as among those that count a clock.
pub const WHO: &str = "the RTC";

/// The low-power mode's bits, SR's bits 7:4 shifted down.
mod mode {
    pub const OSCOFF: u32 = 0b0010;
    pub const SCG1: u32 = 0b1000;
}

/// The RTC's registers, the shadow register and the predivider.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    /// The interrupt's vector.
    vector: u32,
    /// RTCCTL, without RTCSR, which reads as 0.
    ctl: u16,
    modulo: u16,
    count: u16,
    /// The shadow register, unless nothing has loaded it since a brownout.
    shadow: Option<u16>,
    /// RTCSR has cleared the counter, and the next cycle of the divided
    /// clock loads the shadow register.
    reload: bool,
    /// The edges of the clock since the predivider last let one through.
    prescale: u64,
    /// The time up to which the counter is worked out. None until the chip
    /// runs.
    at: Option<Time>,
    /// The low-power mode.
    mode: u32,
    /// The clock that RTCSS selects, as the clock system last gave it, and
    /// whether SMCLKOFF stops SMCLK without the RTC's request.
    source: (Option<Tick>, bool),
    /// The counter counted as a reset came that left it alone.
    through_reset: bool,
    /// The counter's clock domain.
    counting: Counting,
    /// LOCKLPM5's net, which is low while it lets the RTC go.
    lock: NetId,
    /// The driver of the net that wakes the chip from LPM3.5.
    wake: DriverId,
    /// The chip has been in LPM3.5, and LOCKLPM5 may hold the registers.
    held: bool,
}

pub type Rtc = Async<Regs>;

/// The RTC `description`, as after a brownout, which LOCKLPM5's net `lock`
/// holds after LPM3.5, and which wakes the chip from LPM3.5 with `wake`.
pub fn new(description: &Description, (lock, wake): (NetId, DriverId)) -> Result<Rtc, String> {
    let interrupt = description.interrupts.iter().find(|i| i.name == "global");
    let Some(vector) = interrupt.map(|i| i.number) else {
        return Err(format!("{} has no interrupt global", description.name));
    };
    let regs = Regs {
        base: description.base.unwrap_or(0),
        vector,
        ctl: 0,
        modulo: RTCMOD_RESET,
        count: 0,
        shadow: None,
        reload: false,
        prescale: 0,
        at: None,
        mode: 0,
        source: (None, false),
        through_reset: false,
        counting: Counting::default(),
        lock,
        wake,
        held: false,
    };
    Ok(Async::new(regs, behaviour))
}

/// Start once the chip runs, or at once in LPM3.5, then keep the counter
/// worked out: again after a write, after the core sleeps or wakes, after its
/// clock changes, and at the next overflow.
async fn behaviour(cx: Cx<Regs>) {
    let standby = matches!(cx.last_reset(), Some((Reset::Standby, _)));
    if standby && cx.running_since().is_none() {
        cx.access(Regs::follow);
    } else {
        cx.running().await;
        cx.access(Regs::start);
    }
    loop {
        let wake = cx.access(|regs, bus| {
            regs.catch_up(bus);
            regs.counting.follow(regs.clock(), bus);
            regs.next_overflow().map(|time| bus.clock.edge_at_or_after(time))
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// The clock that RTCSS selects, if it is SMCLK or the VLO.
    fn line(&self) -> Option<Line> {
        match self.ctl & ctl::RTCSS {
            ctl::RTCSS_SMCLK => Some(Line::Smclk),
            ctl::RTCSS_VLOCLK => Some(Line::Vlo),
            _ => None,
        }
    }

    /// The predivider that RTCPS selects. Table 15-2.
    fn divider(&self) -> u64 {
        [1, 10, 100, 1000, 16, 64, 256, 1024][usize::from((self.ctl & ctl::RTCPS) >> 8)]
    }

    /// The clock that the counter counts, while it runs. SMCLK runs unless
    /// SCG1 stops it, or SMCLKOFF does without the RTC's request.
    fn clock(&self) -> Option<Tick> {
        let line = self.line().filter(|_| self.at.is_some())?;
        let (tick, gated) = self.source;
        let runs = match line {
            Line::Smclk => self.mode & mode::SCG1 == 0 && !gated,
            _ => true,
        };
        tick.filter(|_| runs)
    }

    /// Take the clock that RTCSS selects as the clock system gives it.
    fn retime(&mut self, cx: &BusCx) {
        let clocks = &cx.shared::<Shared>().clocks;
        let requested = clocks.requests & csctl8::SMCLKREQEN != 0;
        self.source = (self.line().map(|line| clocks.get(line)), !requested && clocks.smclk_off);
    }

    /// Start working the counter out, as the chip starts to run.
    fn start(&mut self, cx: &mut BusCx) {
        self.at = Some(cx.time());
        if self.through_reset {
            cx.fault(PeripheralFault::Unmodelled {
                what: "the RTC counting through a reset, which leaves it alone",
            });
            return;
        }
        self.follow(cx);
    }

    /// Take the clock that RTCSS selects, have the clock system signal a
    /// change of it, and stop waking the chip.
    fn follow(&mut self, cx: &mut BusCx) {
        cx.drive(self.wake, Drive::HighZ);
        self.retime(cx);
        let counted = self.line();
        if cx.shared::<Shared>().clocks.counted_by(WHO) != counted {
            cx.shared_mut::<Shared>().clocks.follow(WHO, counted, self.base);
        }
    }

    /// The cycles of the divided clock from now to the next overflow, unless
    /// nothing has loaded the shadow register.
    fn cycles_to_overflow(&self) -> Option<u64> {
        let shadow = if self.reload { self.modulo } else { self.shadow? };
        Some(u64::from(shadow - self.count) + 1)
    }

    /// The time of the next overflow, if the counter counts.
    fn next_overflow(&self) -> Option<Time> {
        let (clock, at) = (self.clock()?, self.at?);
        let edges = (self.cycles_to_overflow()? - 1) * self.divider();
        Some(clock.nth_after(at, self.divider() - self.prescale + edges))
    }

    /// Work the counter out up to `cx`'s time, each overflow in turn.
    fn catch_up(&mut self, cx: &mut BusCx) {
        let to = cx.time();
        while let Some(time) = self.next_overflow().filter(|&time| time <= to) {
            if self.line() == Some(Line::Smclk)
                && !cx.shared::<Shared>().clocks.known_at(Line::Smclk, time)
            {
                cx.report(Finding::unknown_frequency(time, "the RTC"));
            }
            (self.at, self.prescale) = (Some(time), 0);
            (self.count, self.shadow, self.reload) = (0, Some(self.modulo), false);
            self.ctl |= ctl::RTCIFG;
            if self.ctl & ctl::RTCIE != 0 && cx.shared::<Shared>().asleep_in_lpmx5() {
                cx.shared_mut::<Shared>().wake_from_lpmx5(time);
                cx.drive(self.wake, Drive::High);
            }
        }
        let Some(at) = self.at else { return };
        if let Some(clock) = self.clock().filter(|_| self.cycles_to_overflow().is_some()) {
            let edges = self.prescale + clock.edges_between(at, to);
            let cycles = edges / self.divider();
            self.prescale = edges % self.divider();
            if cycles > 0 && std::mem::take(&mut self.reload) {
                self.shadow = Some(self.modulo);
            }
            self.count += cycles as u16;
        }
        self.at = Some(at.max(to));
    }

    /// Fault for an access that would change the RTC, if LOCKLPM5 holds it
    /// after LPM3.5.
    fn check_held(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        self.held &= cx.nets.level(self.lock) != Level::Low;
        match self.held {
            true => Err(PeripheralFault::Undefined {
                what: "a write to the RTC, or a read of RTCIV, while LOCKLPM5 holds it after \
                       LPM3.5, which SLAU445I section 1.4.3.2 says \"remain[s] unchanged\"",
            }),
            false => Ok(()),
        }
    }

    /// The offset of the register at `addr`, which the chip maps the RTC's
    /// registers to.
    fn offset(&self, addr: u32) -> u32 {
        (addr - self.base) & !1
    }

    fn write_ctl(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & ctl::RTCSS == ctl::RTCSS_XT1CLK {
            return Err(PeripheralFault::Unmodelled { what: "the RTC counting XT1CLK" });
        }
        let reset = value & ctl::RTCSR != 0;
        let selects = value & ctl::RTCSS != 0;
        let changed = (value ^ self.ctl) & (ctl::RTCSS | ctl::RTCPS) != 0;
        if self.line().is_some() && selects && changed && !reset {
            return Err(PeripheralFault::Undefined {
                what: "a change of the RTC's clock or predivider while it counts, without RTCSR, \
                       which SLAU445I section 15.2.2 says may cause an unexpected interrupt",
            });
        }
        if selects && !reset && !self.reload && self.shadow.is_none() {
            return Err(PeripheralFault::Undefined {
                what: "the RTC counting before RTCSR or an overflow has loaded its shadow \
                       register, whose value after a reset SLAU445I does not give",
            });
        }
        let kept = ctl::RTCIFG;
        self.ctl = self.ctl & kept | value & (ctl::RTCSS | ctl::RTCPS | ctl::RTCIE);
        if reset {
            (self.count, self.prescale, self.reload) = (0, 0, true);
        }
        self.follow(cx);
        Ok(())
    }

    /// RTCIV, clearing RTCIFG. Table 15-3.
    fn clear_iv(&mut self) -> u16 {
        let iv = if self.ctl & ctl::RTCIFG != 0 { 0x02 } else { 0 };
        self.ctl &= !ctl::RTCIFG;
        iv
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx);
        let offset = self.offset(addr);
        let value = match offset {
            offset::RTCCTL => self.ctl,
            offset::RTCIV if size == Size::Byte && addr & 1 != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "a read of RTCIV_H, which SLAU445I does not say clears RTCIFG or not",
                });
            }
            offset::RTCIV => {
                self.check_held(cx)?;
                self.clear_iv()
            }
            offset::RTCMOD => self.modulo,
            offset::RTCCNT => self.count,
            _ => unreachable!("the chip maps the RTC's registers only"),
        };
        Ok(read_lane(value, addr, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx);
        self.check_held(cx)?;
        match self.offset(addr) {
            offset::RTCCTL => self.write_ctl(write_lane(self.ctl, addr, size, value), cx),
            offset::RTCMOD => {
                self.modulo = write_lane(self.modulo, addr, size, value);
                Ok(())
            }
            offset::RTCIV => Err(PeripheralFault::Undefined {
                what: "a write to RTCIV, which SLAU445I table 15-3 makes read-only",
            }),
            _ => Err(PeripheralFault::Undefined {
                what: "a write to RTCCNT, which SLAU445I table 15-5 makes read-only",
            }),
        }
    }
}

impl Registers for Regs {
    /// SMCLK changed, or whether it runs, [`CLOCK_CHANGED`]: work the counter
    /// out up to now, and go on counting the new clock. SLAU445I section 15.2.2
    /// asks for RTCSR with a change of RTCSS or RTCPS only, and says nothing
    /// against a change of the clock that RTCSS selects.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == CLOCK_CHANGED && self.at.is_some() {
            self.catch_up(cx);
            self.retime(cx);
        }
        Ok(())
    }

    /// RTCIFG requests the interrupt with RTCIE set. Section 15.2.4.
    fn interrupts(&self, _: u64) -> u64 {
        let requests = self.ctl & ctl::RTCIE != 0 && self.ctl & ctl::RTCIFG != 0;
        u64::from(requests) << self.vector
    }

    /// The low-power mode may stop SMCLK, and what SLAU445I and SLASE59F
    /// leave unsettled faults: see the module's documentation.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let mode = mode.unwrap_or(0);
        if mode == self.mode {
            return Ok(false);
        }
        let requests = cx.shared::<Shared>().clocks.requests;
        let lpm35 = cx.shared::<Shared>().enters_lpmx5(mode) && self.line().is_some();
        let pending = self.ctl & (ctl::RTCIE | ctl::RTCIFG) == ctl::RTCIE | ctl::RTCIFG;
        match self.line() {
            Some(Line::Smclk) if lpm35 => {
                return Err(PeripheralFault::Undefined {
                    what: "LPM3.5 while the RTC counts SMCLK, which SLASE59F table 6-1 has off \
                           in LPM3.5",
                });
            }
            _ if lpm35 && pending => {
                return Err(PeripheralFault::Undefined {
                    what: "LPM3.5 while RTCIFG requests the RTC's interrupt, which the documents \
                           do not say wakes the chip or not",
                });
            }
            _ if lpm35 => {}
            Some(Line::Smclk) if mode & mode::SCG1 != 0 && requests & csctl8::SMCLKREQEN != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "LPM3 or LPM4 while the RTC counts SMCLK with SMCLKREQEN set, which \
                           SLAU445I section 3.2.12 keeps SMCLK for and section 15.1 does not",
                });
            }
            Some(Line::Vlo) if mode & mode::OSCOFF != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "LPM4 while the RTC counts the VLO, which SLAU445I section 15.1 has it \
                           count in and SLASE59F section 6.10.11 does not",
                });
            }
            _ => {}
        }
        self.catch_up(cx);
        self.mode = mode;
        Ok(true)
    }

    /// The registers reset with a brownout only, `-{0}`: a PUC, a POR and a
    /// BOR leave them alone. LPM4.5 takes their supply, and in LPM3.5 the RTC
    /// counts on.
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if depth(cause).is_ok_and(|depth| depth == Depth::Brownout) || cause == Reset::Shutdown {
            self.clone_from(initial);
            return;
        }
        if cause == Reset::Standby {
            (self.mode, self.held) = (0, true);
            self.counting = Counting::default();
            return;
        }
        self.through_reset = self.line().is_some();
        (self.at, self.mode) = (None, 0);
        // The reset has the domain follow MCLK again.
        self.counting = Counting::default();
    }
}
