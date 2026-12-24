//! CTC, the clock calibration controller of the PY32F07x: PY32F07X Reference
//! Manual V0.2 ("RM") chapter 9.
//!
//! It counts the PLL's clock between the pulses of a reference, and trims the
//! HSI, which the PLL runs from, until as many fit as should. With CNTEN, the
//! first pulse starts the counter from RLVALUE. It counts down to 0 and then up
//! to 128 × CKLIM, where it stops. Each pulse after that captures it, starts it
//! again, and judges it (section 9.3.4):
//!
//! - below 3 × CKLIM: CKOKIF, and a step of TRIMVALUE from CKLIM on
//! - below 128 × CKLIM: CKWARNIF, and two steps
//! - above that, while it counts down: CKERR
//!
//! It steps TRIMVALUE only with AUTOTRIM, up while it counts down. A step
//! beyond 0 or 127 stays there and sets TRIMERR. The counter sets EREFIF as it
//! gets to 0, and REFMISS as it stops. REFMISS comes back after it was cleared
//! while the counter stands there, as the note in section 9.4.3 has it.
//!
//! TRIMVALUE changes the HSI whether or not the CTC counts, as section 9.3.5
//! says: see [`crate::rcc::calibration`]. A pulse is counted at the time of its
//! edge, without the delay of the synchroniser, which RM does not give.
//!
//! A finding: pulses of SYNC or of the LSE, after REFPSC, at more than the
//! 48 kHz of section 9.3.2.
//!
//! Not modelled, and a fault:
//!
//! - CNTEN with REFSEL at the USB device's SOF, which has no model, or
//!   reserved, or with CKLIM or RLVALUE at 0
//! - SWREFPUL in the write that sets CNTEN
//! - a pulse while the PLL is off or not locked
//! - a change of CTC_CTL1 while CNTEN is set, which section 9.4.2 rules out
//! - stopping the CTC's clock, and Stop mode, with CNTEN set
// TODO: check on hardware: what the first pulse leaves in REFCAP (the model:
// what was there), whether EREFIF needs a pulse as the counter is at 0, as
// section 9.4.3 could be read (the model: no), the first pulse of a divided
// reference (the model: after as many edges as REFPSC divides by), and whether
// TRIMVALUE acts with CTCEN clear (the model: yes).

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Cursor, Drive, DriverId, Edges, Electrical, Level, NetId, Nets};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::rcc::calibration::{LSE_CLOCK, MIDDLE, PLL_CLOCK, TRIM};

/// Offsets of the registers.
pub mod reg {
    pub const CTL0: u32 = 0x00;
    pub const CTL1: u32 = 0x04;
    pub const SR: u32 = 0x08;
    pub const INTC: u32 = 0x0C;
}

// CTC_CTL0 (section 9.4.1). TRIMVALUE is at bit 8.
pub const TRIMVALUE: u32 = 0x7F << 8;
pub const SWREFPUL: u32 = 1 << 7;
pub const AUTOTRIM: u32 = 1 << 6;
pub const CNTEN: u32 = 1 << 5;
/// EREFIE, ERRIE, CKWARNIE and CKOKIE, at the places of their flags in CTC_SR
/// and of what clears those in CTC_INTC.
const ENABLES: u32 = 0b1111;

// CTC_CTL1 (section 9.4.2). CKLIM is at bit 16, and RLVALUE at bit 0.
pub const REFPOL: u32 = 1 << 31;
pub const REFSEL: u32 = 0b11 << 28;
pub const REFPSC: u32 = 0b111 << 24;
const CTL1_BITS: u32 = REFPOL | REFSEL | REFPSC | 0x00FF_FFFF;
const CTL1_RESET: u32 = 0x2022_BB7F;

// CTC_SR (section 9.4.3). REFCAP is at bit 16.
pub const REFDIR: u32 = 1 << 15;
pub const TRIMERR: u32 = 1 << 10;
pub const REFMISS: u32 = 1 << 9;
pub const CKERR: u32 = 1 << 8;
pub const EREFIF: u32 = 1 << 3;
pub const ERRIF: u32 = 1 << 2;
pub const CKWARNIF: u32 = 1 << 1;
pub const CKOKIF: u32 = 1 << 0;

/// The registers, with the reset values of section 9.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTL0", offset: reg::CTL0, reset: Some(MIDDLE << 8) },
    ModelledRegister { name: "CTL1", offset: reg::CTL1, reset: Some(CTL1_RESET) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(REFDIR) },
    ModelledRegister { name: "INTC", offset: reg::INTC, reset: Some(0) },
];

/// The signals that a pin can carry.
pub const SIGNALS: &[(&str, Direction)] = &[("SYNC", Direction::In)];

/// The least time between pulses, a period of 48 kHz.
const LEAST_PERIOD: Time = Time::from_ps(1_000_000_000_000 / 48_000);

/// Add the CTC, with its trim of the HSI, the signals [`TRIM`].
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the CTC has one interrupt") };
    let now = cx.sim.now();
    let trim_drivers = TRIM.map(|signal| {
        let net = cx.signal(signal);
        // Nothing outside the chip loads the net.
        cx.sim.add_driver(net, Electrical::PLACEHOLDER)
    });
    // RCC may read it before the CTC first runs.
    for (driver, drive) in trim_drivers.into_iter().zip(levels(MIDDLE)) {
        cx.sim.nets_mut().drive(driver, drive, now);
    }
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        pll: cx.signal(PLL_CLOCK),
        references: [cx.signal(&format!("{name}_SYNC")), cx.signal(LSE_CLOCK)],
        trim_drivers,
        control: 0,
        trim: MIDDLE,
        driven: None,
        ctl1: CTL1_RESET,
        sr: REFDIR,
        reference: None,
        counter: None,
        interrupted_before: false,
        changed_at: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Count, and trim, as the reference and the PLL's clock go on.
async fn behaviour(cx: Cx<Regs>) {
    let pll = cx.regs(|regs| regs.pll);
    loop {
        let wake = cx.access(|regs, bus| {
            regs.catch_up(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let reference = cx.regs(|regs| regs.reference.map(|reference| reference.net));
        first(
            [cx.written(), cx.clock_changed()]
                .into_iter()
                .chain(wake.map(|cycle| cx.until(cycle)))
                .chain(reference.map(|net| cx.changed(net)))
                .chain(reference.map(|_| cx.wave_changed(pll))),
        )
        .await;
    }
}

/// The reference, while CNTEN is set.
#[derive(Clone, Copy)]
struct Reference {
    net: NetId,
    /// How far its edges were followed.
    seen: Cursor,
    /// The edges since the last pulse, for REFPSC.
    edges: u32,
    /// When the last pulse was.
    pulsed: Option<Time>,
}

/// The counter, since the first pulse.
#[derive(Clone, Copy)]
struct Counter {
    /// The PLL's clocks since the last pulse, up to `until`.
    clocks: u64,
    until: Time,
}

/// Where the counter is.
struct Position {
    count: u32,
    falls: bool,
}

/// The registers, and the counter behind them.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// The net of the PLL's clock.
    pll: NetId,
    /// The nets of the references, by REFSEL.
    references: [NetId; 2],
    trim_drivers: [DriverId; 7],
    /// AUTOTRIM, CNTEN and the enables of CTC_CTL0.
    control: u32,
    /// TRIMVALUE, and as it was last driven.
    trim: u32,
    driven: Option<u32>,
    ctl1: u32,
    sr: u32,
    reference: Option<Reference>,
    counter: Option<Counter>,
    /// The interrupt request before its last change, and the cycle of that.
    interrupted_before: bool,
    changed_at: u64,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

const RESERVED: &str = "a reserved bit of a CTC register";

/// The levels of [`TRIM`] with TRIMVALUE at `trim`.
fn levels(trim: u32) -> impl Iterator<Item = Drive> {
    (0..).map(move |bit| if trim >> bit & 1 != 0 { Drive::High } else { Drive::Low })
}

/// The rising edges of the clock on `net` at `time`, if it carries one, and
/// when it stops being that one.
fn clock_at(nets: &Nets, net: NetId, time: Time) -> (Option<Edges>, Time) {
    let (span, wave) = nets.wave_at(net, time);
    (wave.edges_to(Level::High), span.end)
}

impl Regs {
    fn reload(&self) -> u64 {
        u64::from(self.ctl1 & 0xFFFF)
    }

    fn limit(&self) -> u32 {
        self.ctl1 >> 16 & 0xFF
    }

    /// The clocks from a pulse until the counter is at 0. The first loads
    /// RLVALUE, as section 9.3.5 has RLVALUE one less than the clocks of a
    /// period, for a pulse that comes at 0.
    fn to_zero(&self) -> u64 {
        self.reload() + 1
    }

    /// The clocks from a pulse until the counter stops.
    fn whole(&self) -> u64 {
        self.to_zero() + u64::from(128 * self.limit())
    }

    fn position(&self, counter: Counter) -> Position {
        let (clocks, zero) = (counter.clocks.clamp(1, self.whole()), self.to_zero());
        // Either way it fits RLVALUE or 128 × CKLIM.
        Position { count: clocks.abs_diff(zero) as u32, falls: clocks <= zero }
    }

    /// Do what is due by the cycle being processed. The next cycle at which
    /// the counter sets a flag.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        self.noting(cx.cycle, |regs| regs.follow(cx))?;
        if self.driven != Some(self.trim) {
            self.driven = Some(self.trim);
            for (&driver, drive) in self.trim_drivers.iter().zip(levels(self.trim)) {
                cx.drive(driver, drive);
            }
        }
        let Some(counter) = self.counter else { return Ok(None) };
        let marks = [self.to_zero(), self.whole()];
        let Some(mark) = marks.into_iter().find(|&mark| mark > counter.clocks) else {
            return Ok(None);
        };
        let (edges, _) = clock_at(cx.nets, self.pll, cx.time());
        let time = edges.and_then(|edges| edges.nth_after(counter.until, mark - counter.clocks));
        Ok(time.map(|time| cx.clock.edge_at_or_after(time)))
    }

    /// Follow the reference and the counter up to now.
    fn follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        if let Some(mut reference) = self.reference {
            let falling = self.ctl1 & REFPOL != 0;
            let changes = cx.nets.changes_since(reference.net, &mut reference.seen, now);
            let edges: Vec<Time> = changes
                .filter(|change| match falling {
                    // A reference that starts low has no edge there.
                    true => (change.from, change.to) == (Level::High, Level::Low),
                    false => change.to == Level::High,
                })
                .map(|change| change.time)
                .collect();
            for edge in edges {
                reference.edges += 1;
                if reference.edges < 1 << ((self.ctl1 & REFPSC) >> 24) {
                    continue;
                }
                reference.edges = 0;
                if let Some(last) = reference.pulsed.replace(edge)
                    && edge - last < LEAST_PERIOD
                {
                    let (kind, by) = (FindingKind::ClockFrequency, "the CTC's reference");
                    cx.report(Finding { kind, net: None, time: edge, by, component: () });
                }
                self.pulse(edge, cx.nets)?;
            }
            self.reference = Some(reference);
        }
        self.advance(now, cx.nets);
        Ok(())
    }

    /// Count up to `time`.
    fn advance(&mut self, time: Time, nets: &Nets) {
        let Some(mut counter) = self.counter else { return };
        let before = counter.clocks;
        while counter.until < time {
            // Only the edges after `until` are left, so the clock from there
            // on.
            let (edges, end) = clock_at(nets, self.pll, counter.until);
            let to = end.min(time);
            counter.clocks += edges.map_or(0, |edges| edges.between(counter.until, to));
            counter.until = to;
        }
        self.counter = Some(counter);
        let zero = self.to_zero();
        if before < zero && counter.clocks >= zero {
            self.sr |= EREFIF;
        }
        if counter.clocks >= self.whole() {
            self.sr |= REFMISS | ERRIF;
        }
    }

    /// A pulse of the reference, or SWREFPUL, at `time`.
    fn pulse(&mut self, time: Time, nets: &Nets) -> Result<(), PeripheralFault> {
        if clock_at(nets, self.pll, time).0.is_none() {
            return refused("a pulse of the CTC's reference while the PLL does not run");
        }
        self.advance(time, nets);
        if let Some(counter) = self.counter {
            self.judge(self.position(counter));
        }
        self.counter = Some(Counter { clocks: 0, until: time });
        Ok(())
    }

    /// Capture the counter, set the flags for where it is, and trim: section
    /// 9.3.4.
    fn judge(&mut self, Position { count, falls }: Position) {
        self.sr = self.sr & 0x7FFF | count << 16 | if falls { REFDIR } else { 0 };
        let limit = self.limit();
        let step = match count {
            _ if count >= 128 * limit => {
                // If it counted up, it has stopped and set REFMISS.
                if falls {
                    self.sr |= CKERR | ERRIF;
                }
                0
            }
            _ if count >= 3 * limit => {
                self.sr |= CKWARNIF;
                2
            }
            _ => {
                self.sr |= CKOKIF;
                u32::from(count >= limit)
            }
        };
        if self.control & AUTOTRIM == 0 {
            return;
        }
        let trim = if falls { Some(self.trim + step) } else { self.trim.checked_sub(step) };
        self.trim = trim.filter(|&trim| trim <= 127).unwrap_or_else(|| {
            self.sr |= TRIMERR | ERRIF;
            if falls { 127 } else { 0 }
        });
    }

    // ---- the interrupt ----

    fn interrupts_now(&self) -> bool {
        self.sr & self.control & ENABLES != 0
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        if self.interrupts_now() != before && self.changed_at != cycle {
            (self.interrupted_before, self.changed_at) = (before, cycle);
        }
        result
    }

    // ---- registers ----

    fn write_ctl0(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(TRIMVALUE | SWREFPUL | AUTOTRIM | CNTEN | ENABLES) != 0 {
            return refused(RESERVED);
        }
        let starts = value & !self.control & CNTEN != 0;
        if starts {
            if value & SWREFPUL != 0 {
                return refused("SWREFPUL in the write of CTC_CTL0 that sets CNTEN");
            }
            if self.limit() == 0 || self.reload() == 0 {
                return refused("the CTC with CKLIM or RLVALUE at 0 in CTC_CTL1");
            }
            let net = match (self.ctl1 & REFSEL) >> 28 {
                0b10 => return refused("the USB device's SOF as the CTC's reference (REFSEL)"),
                0b11 => return refused("a reserved REFSEL in CTC_CTL1"),
                select => self.references[select as usize],
            };
            let seen = cx.nets.cursor(net, cx.time());
            self.reference = Some(Reference { net, seen, edges: 0, pulsed: None });
        }
        // Read-only with AUTOTRIM.
        if self.control & AUTOTRIM == 0 {
            self.trim = (value & TRIMVALUE) >> 8;
        }
        self.control = value & (AUTOTRIM | CNTEN | ENABLES);
        let hold = if value & CNTEN != 0 {
            if value & SWREFPUL != 0 {
                self.pulse(cx.time(), cx.nets)?;
            }
            Hold::Unstoppable("stopping the clock of a CTC that counts")
        } else {
            (self.reference, self.counter) = (None, None);
            Hold::Idle
        };
        cx.shared_mut::<Shared>().gates.set_hold(self.gate, hold);
        Ok(())
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CTL0 => self.write_ctl0(value, cx)?,
            reg::CTL1 => {
                if value & !CTL1_BITS != 0 {
                    return refused(RESERVED);
                }
                if value != self.ctl1 && self.control & CNTEN != 0 {
                    return undefined("a change of CTC_CTL1 while CNTEN is set");
                }
                self.ctl1 = value;
            }
            // Read-only.
            reg::SR => {}
            reg::INTC => {
                if value & !ENABLES != 0 {
                    return refused(RESERVED);
                }
                self.sr &= !value;
                if value & ERRIF != 0 {
                    self.sr &= !(TRIMERR | REFMISS | CKERR);
                }
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// The offset of the register that an access is to.
    fn check_access(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the CTC with its clock disabled in RCC_APBENR1");
        }
        if size != Size::Word {
            return refused("a byte or half-word access to a CTC register");
        }
        Ok(addr - self.base)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.check_access(addr, size, cx)?;
        self.catch_up(cx)?;
        match offset {
            reg::CTL0 => Ok(self.control | self.trim << 8),
            reg::CTL1 => Ok(self.ctl1),
            reg::SR => Ok(self.sr),
            // Write-only.
            reg::INTC => Ok(0),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.check_access(addr, size, cx)?;
        self.catch_up(cx)?;
        self.noting(cx.cycle, |regs| regs.write_register(offset, value, cx))?;
        self.catch_up(cx)?;
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.control & CNTEN != 0 {
            return undefined("Stop mode, which stops the PLL, with the CTC's CNTEN set");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.set_hold(self.gate, Hold::Idle);
        let driven = self.driven;
        self.clone_from(initial);
        self.driven = driven;
        self.catch_up(cx)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
