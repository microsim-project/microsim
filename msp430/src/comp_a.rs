//! Comparator_A+ of the MSP430G2xx. SLAU144K chapter 21, and SLAS735J's
//! "Comparator_A+" table.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function wakes when the comparison, the
//! settings or the supply changes, and when the output is due to follow.
//!
//! # Comparison
//!
//! With CAON set, CAOUT is high while the + terminal is more positive than
//! the − terminal, and with it clear, CAOUT is low (section 21.2.1). P2CA4
//! and P2CA0 select the input of one side, CA0 to CA2 or none, and P2CA3 to
//! P2CA1 that of the other, CA1 to CA7 or none (table 21-3). The first side
//! is the + terminal and the second the − terminal, and CAEX exchanges them
//! and inverts the output (section 21.2.2), so that CAOUT is high while the
//! first side is above the second either way. CAREFx = 1 or 2 puts VCAREF,
//! 0.25 or 0.5 VCC (table 21-2), on the first side with CARSEL clear and on
//! the second with it set, whatever CAEX, in place of the pin that P2CAx
//! selects.
//!
//! SLAS735J gives only typical values, at VCC = 3 V: the parameters
//! V(Ref025) and V(Ref050) of the chip's description, the voltages at the
//! reference's taps then, which the model scales with VCC, and V(offset),
//! ±10 mV. Where the comparator switches is so known only to within the
//! offset of the middle: the model switches CAOUT high once the first side
//! is V(offset) above the second, and low once it is V(offset) below, like
//! a wide hysteresis. Inputs that rest within that band are a finding, as
//! the output there is either: as the comparator turns on, as the inputs
//! that it compares change, and as CACTL2 is read. So CAEX, which "allows
//! the user to determine or compensate for the comparator input offset
//! voltage", changes nothing in the model. A comparator against VCAREF
//! follows a change of VCC of more than 1 mV.
//!
//! An input with no connection, or on a pin that floats or is at a voltage
//! nobody knows, is a finding, and leaves CAOUT as it was, as SLAU144K warns
//! that "floating levels may cause unexpected interrupts". So is an input
//! outside SLAS735J's common-mode range V(IC), 0 to VCC − 1 V, as the
//! comparator turns on, as its inputs change, as CAOUT switches and as
//! CACTL2 is read.
//!
//! CAOUT follows the comparison t(response) after it changes, SLAS735J's
//! 120 ns, or 1.5 µs with the output filter that CAF selects (section
//! 21.2.4): the parameters t(response)(CAF=0) and t(response)(CAF=1) of the
//! chip's description. A comparison that changes back within it changes
//! nothing. For that the comparator times itself in a clock domain of its
//! own, which has an edge when the output is due, whatever MCLK, and in
//! LPM4 too, and follows MCLK otherwise.
//!
//! # Pins and outputs
//!
//! Each bit y of CAPD disables the buffers of the pin of CAy, and so does
//! P2CAx selecting it, whatever CAPD (section 21.2.6): the comparator drives
//! a net of its own for each, named like `COMP_A.CA3.AE`, which the pin's
//! port reads (see [`crate::port`]). CAOUT is a net of its own too,
//! `COMP_A.CAOUT`, which the ports drive P1.3, P1.7 and P3.7 from where
//! PxSEL gives them to it (SLAS735J tables 17, 19 and 23), and which is
//! Timer0_A3's capture input CCI1B (table 12, see [`crate::timer_a`]).
//!
//! # Interrupts and resets
//!
//! CAIFG is set on the rising edge of CAOUT, or on the falling edge with
//! CAIES set, and with CAIE set requests the interrupt `global`. Entering
//! its handler clears it (section 21.2.7). Figure 21-5 has CAIES choose
//! between CAOUT and its inverse as the clock of CAIFG's flip-flop, so a
//! change of CAIES that makes that clock rise sets CAIFG, as the section's
//! note says it "might", "even when the comparator is disabled". The
//! registers are "00h with POR" (table 21-1) and keep their values through
//! a PUC.
//!
//! # Faults
//!
//! Not modelled, and a fault: CASHORT, whose sample-and-hold needs the
//! resistance of the switches, which SLAU144K gives only as "2 to 10 kΩ",
//! the diode reference, CAREFx = 3, whose voltage depends on the
//! temperature (SLAS735J figures 21 and 22), VCAREF on the side of a pin
//! that P2CAx selects, which routes it out to the pin (section 21.2.2), and
//! a word access to the byte registers.

// TODO: measure on an MSP430G2553 where in V(offset) the comparator
// switches, whether CAEX moves it, what CAOUT reads during t(response)
// after CAON is set, and which changes of CAIES set CAIFG, with CAON set
// and clear. Check too whether clearing CAON sets CAIFG with CAIES set, as
// CAOUT falls: the model sets it.

use std::sync::Arc;

use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Rails};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_desc::Peripheral as Description;

use crate::reset;

/// CACTL1's bits. SLAU144K section 21.3.1, table 21-2.
pub mod ctl1 {
    #[cfg(test)]
    pub const CAEX: u8 = 0x80;
    pub const CARSEL: u8 = 0x40;
    pub const CAREF: u8 = 0x30;
    pub const CAON: u8 = 0x08;
    pub const CAIES: u8 = 0x04;
    pub const CAIE: u8 = 0x02;
    pub const CAIFG: u8 = 0x01;
}

/// CACTL2's bits. SLAU144K section 21.3.2, table 21-3.
pub mod ctl2 {
    pub const CASHORT: u8 = 0x80;
    pub const P2CA4: u8 = 0x40;
    /// P2CA3 to P2CA1.
    pub const P2CA321: u8 = 0x38;
    pub const P2CA0: u8 = 0x04;
    pub const CAF: u8 = 0x02;
    pub const CAOUT: u8 = 0x01;
}

/// The voltage at which SLAS735J gives V(Ref025) and V(Ref050).
const REFERENCE_VCC: f64 = 3.0;

/// How far VCC moves before a comparator against VCAREF follows it.
const SUPPLY_STEP: f64 = 0.001;

/// The frequency of the comparator's own clock, while the output is due to
/// follow: any, as only its first edge, at that time, matters.
const OWN_HZ: u64 = 1_000_000;

/// What reads of the inputs are reported as.
const BY: &str = "Comparator_A+'s input";
const BY_BAND: &str = "Comparator_A+, whose inputs differ by less than V(offset)";
const BY_RANGE: &str = "Comparator_A+'s input outside V(IC), 0 to VCC - 1 V";

/// The chip's values of SLAS735J's parameters.
#[derive(Clone, Copy, Debug)]
pub struct Params {
    /// V(Ref025) and V(Ref050), in volts at VCC = 3 V.
    pub reference: [f64; 2],
    /// V(offset), in volts: the half width of the band.
    pub offset: f64,
    /// t(response) without and with the filter.
    pub response: [Time; 2],
}

/// What the comparator is connected to.
#[derive(Debug)]
pub struct Wiring {
    /// The net of the pin of each of CA0 to CA7, if the package bonds it.
    pub pins: [Option<NetId>; 8],
    /// The driver of each pin's analog enable, if a pad carries it.
    pub enables: [Option<DriverId>; 8],
    /// The driver of CAOUT's net.
    pub out: DriverId,
    /// The comparator proper, which the registers aim at its inputs.
    pub crossing: InputId,
    /// Two comparators on VCC, a step below it and a step above, so that a
    /// change of it wakes the function.
    pub supply: [InputId; 2],
    pub rails: Rails,
}

/// What one side of the comparator is connected to.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Side {
    /// A pin's net, or `None` for a pad that the package does not bond.
    Pin(usize, Option<NetId>),
    /// VCAREF, in volts.
    Reference(f64),
    /// No connection.
    Open,
}

/// What a comparator compares: a net against a voltage above another, and
/// whether the first side is above the second when it reads low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Aim {
    net: NetId,
    against: NetId,
    volts: Voltage,
    inverted: bool,
}

#[derive(Clone, Debug)]
pub struct Regs {
    /// The addresses of CACTL1, CACTL2 and CAPD.
    addresses: [u32; 3],
    vector: u32,
    wiring: Arc<Wiring>,
    params: Params,
    /// CACTL1, CACTL2 without CAOUT, and CAPD.
    ctl1: u8,
    ctl2: u8,
    capd: u8,
    /// The comparison: whether the first side is above the second.
    above: bool,
    /// CAOUT.
    out: bool,
    /// When CAOUT is due to follow the comparison, which it differs from.
    due: Option<Time>,
    /// What the crossing compares, and since when.
    aimed: Option<Aim>,
    aimed_at: Time,
    /// The voltages of the inputs were known when last looked at.
    clear: bool,
    /// The comparator has turned on, or its inputs have changed, since the
    /// function last looked.
    fresh: bool,
    /// The time due for which the domain has its own clock, if it has.
    own: Option<Time>,
}

pub type CompA = Async<Regs>;

/// The Comparator_A+ `description`, connected as `wiring` says, with
/// `params`.
pub fn new(description: &Description, wiring: Wiring, params: Params) -> Result<CompA, String> {
    let name = &description.name;
    let address = |register: &str| {
        let found = description.registers.iter().find(|r| r.name == register);
        found.map(|r| r.address).ok_or(format!("{name} has no register {register}"))
    };
    let addresses = [address("CACTL1")?, address("CACTL2")?, address("CAPD")?];
    let interrupt = description.interrupts.iter().find(|i| i.name == "global");
    let vector = interrupt.map(|i| i.number).ok_or(format!("{name} has no interrupt global"))?;
    let regs = Regs {
        addresses,
        vector,
        wiring: Arc::new(wiring),
        params,
        ctl1: 0,
        ctl2: 0,
        capd: 0,
        above: false,
        out: false,
        due: None,
        aimed: None,
        aimed_at: Time::ZERO,
        clear: true,
        fresh: false,
        own: None,
    };
    Ok(Async::new(regs, behaviour).between_edges())
}

/// Catch up, drive CAOUT and the analog enables, and again when something
/// that matters changes.
async fn behaviour(cx: Cx<Regs>) {
    let wiring = cx.regs(|regs| Arc::clone(&regs.wiring));
    let (mut enabled, mut out) = ([None; 8], None);
    loop {
        let wake = cx.access(|regs, bus| match regs.catch_up(bus) {
            Ok(()) => Some(regs.follow(bus)),
            Err(fault) => {
                bus.fault(fault);
                None
            }
        });
        let Some(wake) = wake else { return };
        let (enables, high, aimed) = cx.regs(|regs| (regs.analog(), regs.out, regs.aimed));
        for (y, driver) in wiring.enables.iter().enumerate() {
            let (Some(driver), on) = (*driver, enables & 1 << y != 0) else { continue };
            if enabled[y] != Some(on) {
                enabled[y] = Some(on);
                cx.pass_on(driver, if on { Drive::High } else { Drive::Low });
            }
        }
        if out != Some(high) {
            out = Some(high);
            cx.pass_on(wiring.out, if high { Drive::High } else { Drive::Low });
        }
        let nets = aimed.map(|aim| [aim.net, wiring.rails.vcc]).into_iter().flatten();
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        let waits = waits.chain(wake.map(|cycle| cx.until(cycle)));
        first(waits.chain(nets.map(|net| cx.changed(net)))).await;
    }
}

impl Regs {
    fn on(&self) -> bool {
        self.ctl1 & ctl1::CAON != 0
    }

    /// The side that VCAREF is on, 0 or 1, if CAREFx puts it on one.
    fn reference_side(&self) -> Option<usize> {
        let on = matches!((self.ctl1 & ctl1::CAREF) >> 4, 1 | 2);
        on.then_some(usize::from(self.ctl1 & ctl1::CARSEL != 0))
    }

    /// The pin that P2CAx selects for side `side`, CAy as y.
    fn selected(&self, side: usize) -> Option<usize> {
        let ctl2 = self.ctl2;
        match side {
            0 => match (ctl2 & ctl2::P2CA4 != 0, ctl2 & ctl2::P2CA0 != 0) {
                (false, false) => None,
                (false, true) => Some(0),
                (true, false) => Some(1),
                (true, true) => Some(2),
            },
            _ => Some(usize::from((ctl2 & ctl2::P2CA321) >> 3)).filter(|&y| y != 0),
        }
    }

    /// The pins whose buffers are disabled, one bit each: those of CAPD,
    /// and those that P2CAx selects.
    fn analog(&self) -> u8 {
        let selected = [0, 1].into_iter().filter_map(|side| self.selected(side));
        selected.fold(self.capd, |bits, y| bits | 1 << y)
    }

    /// VCC, in volts.
    fn vcc(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let rails = self.wiring.rails;
        cx.nets.voltage(rails.vcc, rails.gnd).ok_or(PeripheralFault::Unmodelled {
            what: "Comparator_A+ with no voltage known for VCC",
        })
    }

    /// What side `side` is connected to.
    fn side(&self, side: usize, cx: &BusCx) -> Result<Side, PeripheralFault> {
        if self.reference_side() == Some(side) {
            let tap = usize::from((self.ctl1 & ctl1::CAREF) >> 4 == 2);
            let volts = self.params.reference[tap] / REFERENCE_VCC * self.vcc(cx)?;
            return Ok(Side::Reference(volts));
        }
        Ok(match self.selected(side) {
            Some(y) => Side::Pin(y, self.wiring.pins[y]),
            None => Side::Open,
        })
    }

    /// What the crossing compares, by the comparison so far, for the sides
    /// `sides`, if both are connected to something.
    fn aim_at(&self, sides: [Side; 2]) -> Option<Aim> {
        let gnd = self.wiring.rails.gnd;
        // How far the first side has to be above the second to change the
        // comparison.
        let band = if self.above { -self.params.offset } else { self.params.offset };
        let (net, against, volts, inverted) = match sides {
            [Side::Pin(_, Some(a)), Side::Pin(_, Some(b))] => (a, b, band, false),
            [Side::Pin(_, Some(a)), Side::Reference(volts)] => (a, gnd, volts + band, false),
            [Side::Reference(volts), Side::Pin(_, Some(b))] => (b, gnd, volts - band, true),
            _ => return None,
        };
        let volts = Voltage::from_uv((volts * 1e6).round() as i64);
        Some(Aim { net, against, volts, inverted })
    }

    /// Where a comparator that compares nothing is aimed: at what never
    /// changes.
    fn resting(&self) -> Aim {
        let gnd = self.wiring.rails.gnd;
        Aim { net: gnd, against: gnd, volts: Voltage::from_volts(1), inverted: false }
    }

    /// Have the crossing compare `aim`, so that it wakes the function.
    fn aim(&mut self, aim: Aim, cx: &mut BusCx) {
        if self.aimed != Some(aim) {
            (self.aimed, self.aimed_at) = (Some(aim), cx.time());
            cx.aim_crossing(self.wiring.crossing, aim.net, aim.against, aim.volts);
        }
    }

    /// Have the comparators on VCC a step either side of it.
    fn watch_supply(&self, vcc: f64, cx: &mut BusCx) {
        let rails = self.wiring.rails;
        for (crossing, step) in self.wiring.supply.into_iter().zip([-SUPPLY_STEP, SUPPLY_STEP]) {
            let volts = Voltage::from_uv(((vcc + step) * 1e6).round() as i64);
            cx.aim_crossing(crossing, rails.vcc, rails.gnd, volts);
        }
    }

    /// Set CAOUT to `out`, and CAIFG on the edge that CAIES selects.
    fn set_out(&mut self, out: bool) {
        if out != self.out {
            self.out = out;
            if out != (self.ctl1 & ctl1::CAIES != 0) {
                self.ctl1 |= ctl1::CAIFG;
            }
        }
    }

    /// Bring CAOUT and the comparison up to the time being processed.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        if self.due.is_some_and(|due| due <= now) {
            self.due = None;
            self.set_out(self.above);
        }
        if !self.on() {
            self.aim(self.resting(), cx);
            return Ok(());
        }
        let sides = [self.side(0, cx)?, self.side(1, cx)?];
        if sides.iter().any(|side| matches!(side, Side::Reference(_))) {
            self.watch_supply(self.vcc(cx)?, cx);
        }
        let fresh = std::mem::take(&mut self.fresh);
        let Some(aim) = self.aim_at(sides) else {
            if fresh {
                self.report_open(sides, cx);
            }
            self.aim(self.resting(), cx);
            return Ok(());
        };
        let level = cx.nets.crossing(aim.net, aim.against, aim.volts.as_volts());
        let was_clear =
            std::mem::replace(&mut self.clear, matches!(level, Level::High | Level::Low));
        if !self.clear {
            if was_clear {
                cx.report(match level {
                    Level::Floating => Finding::floating_input(aim.net, now, BY),
                    _ => Finding::unknown_input(aim.net, now, BY),
                });
            }
            self.aim(aim, cx);
            return Ok(());
        }
        let above = (level == Level::High) != aim.inverted;
        if above != self.above {
            self.above = above;
            // The crossing knows when, between two cycles, once it reads so.
            let (crossed, reads) = cx.nets.reading_stretch_at(self.wiring.crossing, now);
            let since = if reads == level { crossed.max(self.aimed_at).min(now) } else { now };
            self.due = match self.due {
                Some(_) => None,
                None => Some(since + self.response()),
            };
            if self.due.is_some_and(|due| due <= now) {
                self.due = None;
                self.set_out(above);
            }
            self.check_range(sides, cx)?;
        }
        self.aim(self.aim_at(sides).expect("both sides are connected"), cx);
        if fresh {
            self.check(sides, cx)?;
        }
        Ok(())
    }

    /// t(response), as CAF selects it.
    fn response(&self) -> Time {
        self.params.response[usize::from(self.ctl2 & ctl2::CAF != 0)]
    }

    /// Report the sides in `sides` that have no connection, as floating.
    fn report_open(&self, sides: [Side; 2], cx: &mut BusCx) {
        let time = cx.time();
        for side in sides {
            match side {
                Side::Open | Side::Pin(_, None) => {
                    let kind = FindingKind::FloatingInput;
                    cx.report(Finding { kind, net: None, time, by: BY, component: () });
                }
                _ => {}
            }
        }
    }

    /// The voltage of side `side` above the chip's ground, if it is known.
    fn volts(&self, side: Side, cx: &BusCx) -> Option<f64> {
        match side {
            Side::Pin(_, Some(net)) => cx.nets.voltage(net, self.wiring.rails.gnd),
            Side::Reference(volts) => Some(volts),
            _ => None,
        }
    }

    /// Report inputs that rest within the band, or outside V(IC).
    fn check(&self, sides: [Side; 2], cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let [a, b] = sides.map(|side| self.volts(side, cx));
        if let (Some(a), Some(b)) = (a, b)
            && (a - b).abs() < self.params.offset
        {
            let net = sides.iter().find_map(|side| match side {
                Side::Pin(_, net) => *net,
                _ => None,
            });
            let kind = FindingKind::UnknownInput;
            cx.report(Finding { kind, net, time: cx.time(), by: BY_BAND, component: () });
        }
        self.check_range(sides, cx)
    }

    /// Report the pins in `sides` outside V(IC), 0 to VCC − 1 V. SLAS735J
    /// "Comparator_A+".
    fn check_range(&self, sides: [Side; 2], cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let vcc = self.vcc(cx)?;
        for side in sides {
            let Side::Pin(_, Some(net)) = side else { continue };
            if self.volts(side, cx).is_some_and(|volts| !(0.0..=vcc - 1.0).contains(&volts)) {
                cx.report(Finding::unknown_input(net, cx.time(), BY_RANGE));
            }
        }
        Ok(())
    }

    /// Give the domain a clock of its own while CAOUT is due to follow, with
    /// an edge then, and have it follow MCLK otherwise. The cycle to wake
    /// at, once the domain has its own clock.
    fn follow(&mut self, cx: &mut BusCx) -> Option<u64> {
        if self.own == self.due {
            return self.due.map(|due| cx.clock.edge_at_or_after(due));
        }
        self.own = self.due;
        let source = match self.due {
            Some(due) => OscillatorSource::Own { hz: OWN_HZ, first: due },
            None => OscillatorSource::Chip,
        };
        // The switch comes once the poll is over, and wakes the function.
        cx.switch_oscillator(cx.domain(), source);
        None
    }

    /// Check what a write sets up, before it takes effect.
    fn check_write(&self) -> Result<(), PeripheralFault> {
        if self.ctl2 & ctl2::CASHORT != 0 {
            return Err(PeripheralFault::Unmodelled { what: "Comparator_A+'s CASHORT" });
        }
        if self.ctl1 & ctl1::CAREF == ctl1::CAREF {
            return Err(PeripheralFault::Unmodelled {
                what: "Comparator_A+'s diode reference, CAREFx = 3",
            });
        }
        if self.reference_side().is_some_and(|side| self.selected(side).is_some()) {
            return Err(PeripheralFault::Unmodelled {
                what: "VCAREF routed out to the pin that P2CAx selects on its side",
            });
        }
        Ok(())
    }

    /// Have `new` take effect: the comparator off, or on with what it
    /// compares, and CAIFG set if CAIES makes CAIFG's clock rise.
    fn apply(&mut self, new: Regs) {
        let clock = |regs: &Regs| regs.out != (regs.ctl1 & ctl1::CAIES != 0);
        let rises = !clock(self) && clock(&new);
        let inputs =
            |regs: &Regs| (regs.ctl1 & !(ctl1::CAIES | ctl1::CAIE | ctl1::CAIFG), regs.ctl2);
        let changed = inputs(self) != inputs(&new);
        let turned_on = !self.on() && new.on();
        *self = new;
        if rises {
            self.ctl1 |= ctl1::CAIFG;
        }
        if !self.on() {
            (self.above, self.due) = (false, None);
            self.set_out(false);
        } else if turned_on {
            (self.above, self.due, self.clear) = (false, None, true);
        }
        self.fresh |= self.on() && changed;
    }

    /// The register at `addr`, 0 to 2 for CACTL1, CACTL2 and CAPD, if the
    /// access may be made.
    fn register(&self, addr: u32, size: Size) -> Result<usize, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Undefined {
                what: "a word access to Comparator_A+'s byte registers",
            });
        }
        let found = self.addresses.iter().position(|&at| at == addr);
        found.ok_or(PeripheralFault::BadDataAddress { addr })
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = self.register(addr, size)?;
        self.catch_up(cx)?;
        let value = match register {
            0 => self.ctl1,
            1 => {
                if self.on() {
                    let sides = [self.side(0, cx)?, self.side(1, cx)?];
                    if self.aim_at(sides).is_some() {
                        self.check(sides, cx)?;
                    }
                }
                self.ctl2 | if self.out { ctl2::CAOUT } else { 0 }
            }
            _ => self.capd,
        };
        Ok(value.into())
    }

    /// A write that sets up what is not modelled faults, and changes
    /// nothing.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = self.register(addr, size)?;
        self.catch_up(cx)?;
        let value = value as u8;
        let mut new = self.clone();
        match register {
            0 => new.ctl1 = value,
            // "Writing this bit has no effect."
            1 => new.ctl2 = value & !ctl2::CAOUT,
            _ => new.capd = value,
        }
        new.check_write()?;
        self.apply(new);
        Ok(())
    }
}

impl Registers for Regs {
    /// CAIFG with CAIE set requests `global`. Section 21.2.7.
    fn interrupts(&self, _: u64) -> u64 {
        let both = ctl1::CAIE | ctl1::CAIFG;
        u64::from(self.ctl1 & both == both) << self.vector
    }

    /// Entering its handler clears CAIFG.
    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        if vector != self.vector || self.ctl1 & ctl1::CAIFG == 0 {
            return false;
        }
        self.ctl1 &= !ctl1::CAIFG;
        true
    }

    /// The registers are "00h with POR", table 21-1, and keep their values
    /// through a PUC. A reset has the domain follow MCLK again.
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if reset::por(cause) {
            self.clone_from(initial);
            return;
        }
        self.own = None;
        self.aimed = None;
    }
}

#[cfg(test)]
mod tests;
