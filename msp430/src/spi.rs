//! The SPI mode of USCI_A and USCI_B: UCSYNC set, with UCMODEx 0 for 3-pin
//! SPI and 1 or 2 for 4-pin SPI. SLAU144K chapter 16.
//!
//! [`Spi`] is what [`crate::usci_a`] and [`crate::usci_b`] hand their SPI
//! mode to: it shifts characters out and in, from the registers that its
//! USCI keeps, see [`Registers`].
//!
//! eUSCI's SPI works as USCI's, SLAU445I chapter 23, but that a UCBRx of 0
//! divides BRCLK by 1, and an odd UCBRx makes UCxCLK's high phase a BRCLK
//! longer than its low phase, section 23.3.6.
//!
//! # Master
//!
//! With UCMST set, a write to UCxTXBUF clears UCxTXIFG, and the character
//! moves to the shift register at the next edge of BRCLK, or at the end of
//! the last character, which sets UCxTXIFG again (sections 16.3.3 and
//! 16.3.8.1). UCxCLK then makes a cycle for each bit, of UCBRx BRCLKs, half
//! of them high and half low, from its inactive level, which UCCKPL selects
//! (section 16.3.6). With UCCKPH clear, each bit goes out on UCxSIMO at the
//! first edge of its cycle and UCxSOMI is sampled at the second, and with it
//! set, the first bit goes out as the character moves to the shift register,
//! UCxSOMI is sampled at the first edge and the next bit goes out at the
//! second (section 16.4.1, figure 16-4). After the last cycle the
//! character goes to UCxRXBUF, which sets UCxRXIFG, and UCOE if the last
//! was not read. A read of UCxRXBUF clears both (sections 16.3.4 and
//! 16.4.6). UCxSIMO keeps its last bit.
//!
//! In 4-pin mode, UCxSTE in the master-inactive state (table 16-1) sets
//! UCFE, aborts the character and lets go of UCxSIMO and UCxCLK. A character
//! in UCxTXBUF goes out once UCxSTE is master-active again (section
//! 16.3.3.1).
//!
//! # Slave
//!
//! With UCMST clear, the edges of UCxCLK shift the character instead, on the
//! same edges, and UCxSOMI carries it. A write to UCxTXBUF moves the
//! character to the shift register at once if it is empty
//! (section 16.3.4). A character that the master clocks with nothing in
//! the shift register goes out as a level nobody knows. In 4-pin mode, the
//! slave lets go of UCxSOMI and ignores UCxCLK while UCxSTE is
//! slave-inactive (section 16.3.4.1).
//!
//! # Signals
//!
//! UCxSIMO, UCxSOMI and UCxCLK are driven on nets of their own, named like
//! `USCI_B0.CLK`, which the ports drive their pins from (see
//! [`crate::port`]), and float while the module does not drive them. The
//! inputs are read from the pins that the ports give USCI. With UCLISTEN
//! set, the receiver takes what the transmitter sends (section 16.4.5).
//!
//! A sample of an input that floats, or that has no level the module knows,
//! or whose pin its port has not given USCI, makes the character unknown:
//! a read of UCxRXBUF then is a finding. So is a write to UCxTXBUF before
//! UCxTXIFG is set, which "may result in erroneous data transmission"
//! (section 16.3.8.1), and a change of UCxCLK or UCxSTE in slave mode to a
//! level nobody knows.
//!
//! SLAZ440K USCI40: a USCI_A slave with UCCKPH set sends each character
//! after its first shifted by a bit, and is undefined then.
//!
//! Not modelled, and a fault: a slave's UCxSTE that turns slave-inactive in the
//! middle of a character, which "halts" it until when SLAU144K does not say. A
//! UCBRx of 0 is undefined and faults.

// TODO: measure on an MSP430G2553 how many cycles of BRCLK after a write to
// UCxTXBUF the first edge of UCxCLK comes, when in the last cycle UCxRXIFG is
// set, what UCxSIMO is before the first character, and what UCxCLK's duty
// cycle is with an odd UCBRx. The model has the first edge half a cycle
// after the character moves to the shift register at the next edge of
// BRCLK, the flag at the end of the last cycle, UCxSIMO unknown, and half of
// UCBRx BRCLKs high.

use std::ops::Bound;
use std::sync::Arc;

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::{Finding, FindingKind, PeripheralFault};
use microsim_desc::{Chip, Pad};

use crate::bcs::Tick;
use crate::port::{self, Pin, Pins};
use crate::uart::flags;

/// UCxCTL0's bits in SPI mode. SLAU144K section 16.4.1.
pub mod ctl0 {
    pub const UCCKPH: u8 = 0x80;
    pub const UCCKPL: u8 = 0x40;
    pub const UCMSB: u8 = 0x20;
    pub const UC7BIT: u8 = 0x10;
    pub const UCMST: u8 = 0x08;
    pub const UCMODE: u8 = 0x06;
    pub const UCMODE_STE_HIGH: u8 = 0x02;
    pub const UCSYNC: u8 = 0x01;
}

/// UCxSTAT's bits in SPI mode. SLAU144K section 16.4.5.
pub mod stat {
    pub const UCLISTEN: u8 = 0x80;
    pub const UCFE: u8 = 0x40;
    pub const UCOE: u8 = 0x20;
    pub const UCBUSY: u8 = 0x01;
}

/// What findings name as having noticed them.
const BY: &str = "a USCI's SPI receiver";

/// The level of `signal` at its pin now, if it has a plain one.
fn level_now(signal: &Signal, cx: &BusCx) -> Option<bool> {
    match cx.nets.reading_at(signal.pin?.input, cx.time()) {
        Level::High => Some(true),
        Level::Low => Some(false),
        _ => None,
    }
}

/// A signal of the SPI: its name, like `USCI_B0.CLK`, as its port gives
/// its pin, and the pin that carries it, if the package bonds one.
#[derive(Clone, Debug)]
pub struct Signal {
    pub name: String,
    pub pin: Option<Pin>,
}

impl Signal {
    /// The signal `signal` of the USCI `peripheral` of `device`, on its pin
    /// in `pins`.
    pub fn of(device: &Chip, peripheral: &str, signal: &str, pins: &Pins) -> Signal {
        let carries = |pad: &&Pad| {
            let mut functions = pad.functions.iter();
            functions.any(|f| f.peripheral.as_deref() == Some(peripheral) && f.signal == signal)
        };
        let pin = device.pads.iter().find(carries).and_then(|pad| pins.get(&pad.name)).copied();
        Signal { name: format!("{peripheral}.{signal}"), pin }
    }
}

/// The signals of an SPI.
#[derive(Clone, Debug)]
pub struct Signals {
    pub clk: Signal,
    pub simo: Signal,
    pub somi: Signal,
    pub ste: Signal,
}

impl Signals {
    /// The SPI signals of the USCI `peripheral` of `device`, on their pins
    /// in `pins`.
    pub fn of(device: &Chip, peripheral: &str, pins: &Pins) -> Signals {
        let signal = |name| Signal::of(device, peripheral, name, pins);
        Signals {
            clk: signal("CLK"),
            simo: signal("SIMO"),
            somi: signal("SOMI"),
            ste: signal("STE"),
        }
    }
}

/// The drivers of an SPI's outputs.
#[derive(Clone, Copy, Debug)]
pub struct Drivers {
    pub clk: DriverId,
    pub simo: DriverId,
    pub somi: DriverId,
}

impl Drivers {
    /// Drive `outputs`, where they differ from `driven`.
    pub fn drive(
        &self,
        outputs: Outputs,
        driven: &mut Option<Outputs>,
        drive: impl Fn(DriverId, Drive),
    ) {
        let was = driven.replace(outputs);
        let changed =
            |pick: fn(&Outputs) -> Drive| was.is_none_or(|was| pick(&was) != pick(&outputs));
        if changed(|o| o.clk) {
            drive(self.clk, outputs.clk);
        }
        if changed(|o| o.simo) {
            drive(self.simo, outputs.simo);
        }
        if changed(|o| o.somi) {
            drive(self.somi, outputs.somi);
        }
    }
}

/// What the SPI drives its outputs with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Outputs {
    pub clk: Drive,
    pub simo: Drive,
    pub somi: Drive,
}

/// Which module the SPI is part of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    /// USCI, SLAU144K chapter 16.
    Usci,
    /// eUSCI, SLAU445I chapter 23.
    Eusci,
}

/// The registers that the SPI's module keeps for it.
pub struct Registers<'a> {
    pub ctl0: u8,
    pub br: u16,
    pub stat: &'a mut u8,
    pub rxbuf: &'a mut u8,
    pub txbuf: u8,
    /// UCRXIFG and UCTXIFG, as [`flags`] has them.
    pub flags: &'a mut u8,
    pub family: Family,
    /// BRCLK is stopped, as SCG1 stops SMCLK.
    pub halted: bool,
}

impl Registers<'_> {
    fn master(&self) -> bool {
        self.ctl0 & ctl0::UCMST != 0
    }

    fn four_pin(&self) -> bool {
        self.ctl0 & ctl0::UCMODE != 0
    }

    fn bits(&self) -> usize {
        if self.ctl0 & ctl0::UC7BIT != 0 { 7 } else { 8 }
    }

    fn listen(&self) -> bool {
        *self.stat & stat::UCLISTEN != 0
    }

    /// Whether the clock edge `k` of a character, counting from 1, is one
    /// that samples the input. Section 16.4.1.
    fn captures(&self, k: usize) -> bool {
        (k % 2 == 1) == (self.ctl0 & ctl0::UCCKPH != 0)
    }

    /// The half BRCLKs from the start of a character in master mode to its
    /// clock edge `k`, counting from 1: half of UCBRx for each. eUSCI's
    /// UCBRx of 0 divides by 1, and an odd one makes the high phase "one
    /// BRCLK cycle longer than the low phase". SLAU144K section 16.3.6,
    /// SLAU445I section 23.3.6.
    fn edge_halves(&self, k: u64) -> u64 {
        let br = u64::from(self.br.max(1));
        if self.family == Family::Usci || br % 2 == 0 || br == 1 {
            return k * br;
        }
        // The first phase of a cycle is at UCCKPL's inactive level.
        let first = if self.ctl0 & ctl0::UCCKPL != 0 { br / 2 + 1 } else { br / 2 };
        let cycle = (k - 1) / 2 * br;
        2 * (cycle + if k % 2 == 1 { first } else { br })
    }

    /// Whether `level` of UCxSTE makes the module active. Table 16-1.
    fn active(&self, level: bool) -> bool {
        let high = self.ctl0 & ctl0::UCMODE == ctl0::UCMODE_STE_HIGH;
        level == (high != self.master())
    }
}

/// A sample of an input that had no level the receiver knows.
#[derive(Clone, Copy, Debug)]
struct Unclear {
    net: Option<NetId>,
    time: Time,
    level: Level,
}

/// The character in the shift register.
#[derive(Clone, Debug)]
struct Shift {
    /// The bits that go out, in order, unless UCxTXBUF gave none.
    out: Option<Vec<bool>>,
    /// The bits that came in.
    received: Vec<bool>,
    unclear: Option<Unclear>,
    /// The clock edges of the character so far.
    edges: usize,
    /// When it moved to the shift register: in master mode an edge of
    /// BRCLK.
    start: Time,
}

#[derive(Clone, Debug)]
pub struct Spi {
    signals: Arc<Signals>,
    /// When UCxTXBUF was written, while it holds a character that has not
    /// gone to the shift register.
    pending: Option<Time>,
    shift: Option<Shift>,
    /// UCxRXBUF holds a character that has not been read.
    unread: bool,
    /// The character in UCxRXBUF had a sample with no level known.
    rx_unclear: Option<Unclear>,
    /// BRCLK in master mode, unless it has no oscillator.
    clock: Option<Tick>,
    /// The time up to which UCxCLK and UCxSTE have been looked at.
    seen: Time,
    /// The level of the data output.
    data: Drive,
    /// UCxSTE lets the module work, always in 3-pin mode.
    active: bool,
    /// Running: UCSWRST is clear in SPI mode.
    on: bool,
    /// The module is a USCI_A, whose slave with UCCKPH set SLAZ440K USCI40
    /// says sends each character after its first shifted by a bit.
    usci40: bool,
    /// A slave has sent a character since UCSWRST was cleared.
    sent: bool,
}

impl Spi {
    /// An SPI on `signals`. `usci40` is whether SLAZ440K USCI40 applies to
    /// it.
    pub fn new(signals: Signals, usci40: bool) -> Spi {
        Spi {
            signals: Arc::new(signals),
            pending: None,
            shift: None,
            unread: false,
            rx_unclear: None,
            clock: None,
            seen: Time::ZERO,
            data: Drive::Unknown,
            active: false,
            on: false,
            usci40,
            sent: false,
        }
    }

    /// Check what `regs` set up, as UCSWRST is cleared.
    pub fn check(regs: &Registers) -> Result<(), PeripheralFault> {
        if !regs.master() {
            return Ok(());
        }
        if regs.br == 0 && regs.family == Family::Usci {
            return Err(PeripheralFault::Undefined {
                what: "a UCBRx of 0, which SLAU144K section 16.3.6 divides BRCLK by",
            });
        }
        Ok(())
    }

    /// Start, as UCSWRST is cleared, with BRCLK `clock`.
    pub fn start(&mut self, regs: &mut Registers, clock: Option<Tick>, cx: &mut BusCx) {
        self.stop();
        (self.on, self.sent) = (true, false);
        self.clock = clock.filter(|_| regs.master());
        self.seen = cx.time();
        self.active = match regs.four_pin() {
            false => true,
            true => self.ste(cx).is_some_and(|level| regs.active(level)),
        };
        if regs.master() && !self.active {
            *regs.stat |= stat::UCFE;
        }
    }

    /// Stop, as UCSWRST is set.
    pub fn stop(&mut self) {
        (self.pending, self.shift, self.unread, self.rx_unclear) = (None, None, false, None);
        (self.clock, self.data, self.active, self.on) = (None, Drive::Unknown, false, false);
    }

    /// Go on with BRCLK `clock`, as it changes between characters, which a
    /// master counts and a slave, `master` false, has not.
    pub fn retime(&mut self, clock: Option<Tick>, master: bool) {
        if self.on {
            self.clock = clock.filter(|_| master);
        }
    }

    pub fn busy(&self) -> bool {
        self.pending.is_some() || self.shift.as_ref().is_some_and(|shift| shift.edges > 0)
    }

    /// Whether the master has work that needs BRCLK.
    pub fn needs_clock(&self, regs: &Registers) -> bool {
        regs.master() && (self.pending.is_some() || self.shift.is_some())
    }

    /// What the outputs are driven with.
    pub fn outputs(&self, regs: &Registers) -> Outputs {
        let released = Outputs { clk: Drive::HighZ, simo: Drive::HighZ, somi: Drive::HighZ };
        match (self.on && self.active, regs.master()) {
            (false, _) => released,
            (true, true) => {
                let edges = self.shift.as_ref().map_or(0, |shift| shift.edges);
                let high = (regs.ctl0 & ctl0::UCCKPL != 0) != (edges % 2 == 1);
                let clk = if high { Drive::High } else { Drive::Low };
                Outputs { clk, simo: self.data, ..released }
            }
            (true, false) => Outputs { somi: self.data, ..released },
        }
    }

    /// The nets of the pins whose changes the module looks at.
    pub fn watched(&self, regs: &Registers) -> Vec<NetId> {
        self.watched_pins(regs).into_iter().map(|pin| pin.net).collect()
    }

    /// The pins whose changes the module looks at.
    fn watched_pins(&self, regs: &Registers) -> Vec<Pin> {
        let mut pins = Vec::new();
        if self.on && regs.four_pin() {
            pins.extend(self.signals.ste.pin);
        }
        if self.on && !regs.master() {
            pins.extend(self.signals.clk.pin);
        }
        pins
    }

    /// UCxSTE's level now, if it has a plain one.
    fn ste(&self, cx: &BusCx) -> Option<bool> {
        level_now(&self.signals.ste, cx)
    }

    /// UCxCLK's level at its pin now, if it has a plain one.
    pub fn clk(&self, cx: &BusCx) -> Option<bool> {
        level_now(&self.signals.clk, cx)
    }

    /// Whether UCxSTE holds the module inactive while it runs.
    pub fn held(&self) -> bool {
        self.on && !self.active
    }

    /// The time of the master's next step: the next clock edge, or the
    /// character in UCxTXBUF going to the shift register.
    fn next_master(&self, regs: &Registers) -> Option<Time> {
        let clock = self.clock.filter(|_| self.on && self.active && !regs.halted)?;
        match (&self.shift, self.pending) {
            (Some(shift), _) => {
                let halves = regs.edge_halves(shift.edges as u64 + 1);
                Some(clock.halves_after(shift.start, halves))
            }
            (None, Some(written)) => Some(clock.nth_after(written, 1)),
            (None, None) => None,
        }
    }

    /// The first change after the module last looked of a pin it watches,
    /// with the net and the level.
    fn next_change(&self, regs: &Registers, cx: &BusCx) -> Option<(Time, NetId, Level)> {
        let changes = self.watched_pins(regs).into_iter().filter_map(|Pin { net, input }| {
            let window = (Bound::Excluded(self.seen), Bound::Unbounded);
            let mut changes = cx.nets.reading_changes_in(input, window);
            changes.next().map(|change| (change.time, net, change.to))
        });
        changes.min_by_key(|&(time, _, _)| time)
    }

    /// The time of the next step, if it is known yet.
    pub fn next(&self, regs: &Registers, cx: &BusCx) -> Option<Time> {
        let change = self.next_change(regs, cx).map(|(time, _, _)| time);
        [self.next_master(regs), change].into_iter().flatten().min()
    }

    /// Work the module out up to `cx`'s time, each step in turn.
    pub fn catch_up<S: port::Shared>(
        &mut self,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let to = cx.time();
        loop {
            let master = self.next_master(regs).filter(|&time| time <= to);
            let change = self.next_change(regs, cx).filter(|&(time, _, _)| time <= to);
            match (master, change) {
                (Some(time), Some(change)) if change.0 < time => {
                    self.changed::<S>(change, regs, cx)?;
                }
                (Some(time), _) => self.step_master::<S>(time, regs, cx),
                (None, Some(change)) => self.changed::<S>(change, regs, cx)?,
                (None, None) => return Ok(()),
            }
        }
    }

    fn step_master<S: port::Shared>(&mut self, time: Time, regs: &mut Registers, cx: &mut BusCx) {
        match self.shift {
            Some(_) => self.edge::<S>(time, regs, cx),
            None => self.load(time, regs, cx),
        }
    }

    /// See to a change of UCxSTE or UCxCLK at a pin.
    fn changed<S: port::Shared>(
        &mut self,
        (time, net, level): (Time, NetId, Level),
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.seen = time;
        let high = match level {
            Level::High => true,
            Level::Low => false,
            _ => {
                if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
                    cx.report(finding);
                }
                return Ok(());
            }
        };
        let names = &self.signals;
        let ste = names.ste.pin.map(|pin| pin.net);
        let name = if Some(net) == ste { &names.ste.name } else { &names.clk.name };
        if !cx.shared::<S>().inputs().contains(name) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change at an SPI's UCxCLK or UCxSTE pin while its port has not given \
                       it to USCI",
            });
        }
        if Some(net) == ste && regs.four_pin() {
            return self.ste_changed(regs.active(high), regs);
        }
        if self.active {
            self.edge::<S>(time, regs, cx);
        }
        Ok(())
    }

    /// See to UCxSTE making the module `active` or not. Sections 16.3.3.1
    /// and 16.3.4.1.
    fn ste_changed(&mut self, active: bool, regs: &mut Registers) -> Result<(), PeripheralFault> {
        if active == self.active {
            return Ok(());
        }
        self.active = active;
        if active {
            return Ok(());
        }
        if regs.master() {
            *regs.stat |= stat::UCFE;
            self.shift = None;
        } else if self.shift.as_ref().is_some_and(|shift| shift.edges > 0) {
            return Err(PeripheralFault::Unmodelled {
                what: "a slave's UCxSTE turning inactive in the middle of a character, which \
                       SLAU144K section 16.3.4.1 halts",
            });
        }
        Ok(())
    }

    /// Move the character in UCxTXBUF to the shift register at `time`,
    /// which sets UCxTXIFG, or start one with nothing to send.
    fn load(&mut self, time: Time, regs: &mut Registers, cx: &mut BusCx) {
        let out = self.pending.take().map(|_| {
            let mut bits: Vec<bool> = (0..regs.bits()).map(|k| regs.txbuf >> k & 1 != 0).collect();
            if regs.ctl0 & ctl0::UCMSB != 0 {
                bits.reverse();
            }
            *regs.flags |= flags::TX;
            bits
        });
        let slave = !regs.master() && out.is_some();
        if slave && self.sent && self.usci40 && regs.ctl0 & ctl0::UCCKPH != 0 {
            cx.fault(PeripheralFault::Undefined {
                what: "a USCI_A SPI slave with UCCKPH set sending a character after its first, \
                       which SLAZ440K USCI40 says goes out shifted by a bit",
            });
        }
        self.sent |= slave;
        let shift = Shift { out, received: Vec::new(), unclear: None, edges: 0, start: time };
        self.shift = Some(shift);
        if !regs.captures(1) {
            return;
        }
        self.data = self.bit(0);
    }

    /// The level of bit `i` of the character in the shift register.
    fn bit(&self, i: usize) -> Drive {
        match self.shift.as_ref().and_then(|shift| shift.out.as_ref()) {
            Some(bits) if bits[i] => Drive::High,
            Some(_) => Drive::Low,
            None => Drive::Unknown,
        }
    }

    /// The level of the input at `time`, as the receiver samples it.
    fn sample<S: port::Shared>(
        &self,
        time: Time,
        regs: &Registers,
        cx: &BusCx,
    ) -> Result<bool, Unclear> {
        if regs.listen() {
            return match self.data {
                Drive::High => Ok(true),
                Drive::Low => Ok(false),
                _ => Err(Unclear { net: None, time, level: Level::Unknown }),
            };
        }
        let input = if regs.master() { &self.signals.somi } else { &self.signals.simo };
        let given = cx.shared::<S>().inputs().contains(&input.name);
        let Some(Pin { net, input }) = input.pin.filter(|_| given) else {
            return Err(Unclear { net: None, time, level: Level::Floating });
        };
        match cx.nets.reading_at(input, time) {
            Level::High => Ok(true),
            Level::Low => Ok(false),
            level => Err(Unclear { net: Some(net), time, level }),
        }
    }

    /// See to a clock edge of the character at `time`.
    fn edge<S: port::Shared>(&mut self, time: Time, regs: &mut Registers, cx: &mut BusCx) {
        if self.shift.is_none() {
            self.load(time, regs, cx);
        }
        let shift = self.shift.as_mut().expect("a character is under way");
        shift.edges += 1;
        let k = shift.edges;
        if regs.captures(k) {
            let sample = self.sample::<S>(time, regs, cx);
            let shift = self.shift.as_mut().expect("a character is under way");
            match sample {
                Ok(bit) => shift.received.push(bit),
                Err(unclear) => {
                    shift.received.push(false);
                    shift.unclear = shift.unclear.or(Some(unclear));
                }
            }
        } else if (k - 1) / 2 + usize::from(regs.captures(1)) < regs.bits() {
            self.data = self.bit((k - 1) / 2 + usize::from(regs.captures(1)));
        }
        if k == 2 * regs.bits() {
            self.received(time, regs, cx);
        }
    }

    /// See to the end of the character at `time`: it goes to UCxRXBUF, and
    /// the next one from UCxTXBUF to the shift register. Sections 16.3.3
    /// and 16.3.4.
    fn received(&mut self, time: Time, regs: &mut Registers, cx: &mut BusCx) {
        let shift = self.shift.take().expect("a character is under way");
        let mut bits = shift.received;
        if regs.ctl0 & ctl0::UCMSB != 0 {
            bits.reverse();
        }
        *regs.rxbuf = bits.iter().rev().fold(0, |byte, &bit| byte << 1 | u8::from(bit));
        self.rx_unclear = shift.unclear;
        if self.unread {
            *regs.stat |= stat::UCOE;
        }
        self.unread = true;
        *regs.flags |= flags::RX;
        if self.pending.is_some() || !regs.master() {
            self.load(time, regs, cx);
            if !regs.master() && self.shift.as_ref().is_some_and(|s| s.out.is_none()) {
                self.shift = None;
            }
        }
    }

    /// A write to UCxTXBUF, which clears UCxTXIFG. In slave mode the
    /// character moves to the shift register at once if it is empty.
    pub fn write_txbuf(&mut self, regs: &mut Registers, cx: &mut BusCx) {
        if self.pending.is_some() {
            cx.report(Finding::busy(cx.time(), "a USCI's SPI transmitter"));
        }
        self.pending = Some(cx.time());
        *regs.flags &= !flags::TX;
        if !regs.master() && self.shift.is_none() {
            self.load(cx.time(), regs, cx);
        }
    }

    /// A read of UCxRXBUF, which clears UCxRXIFG and UCOE. A character with
    /// a sample of no known level is a finding.
    pub fn read_rxbuf(&mut self, regs: &mut Registers, cx: &mut BusCx) -> u8 {
        if let Some(Unclear { net, time, level }) = self.rx_unclear {
            let finding = match net {
                Some(net) => Finding::unclear_input(level, net, time, BY),
                None => {
                    let kind = FindingKind::FloatingInput;
                    Some(Finding { kind, net: None, time, by: BY, component: () })
                }
            };
            if let Some(finding) = finding {
                cx.report(finding);
            }
        }
        *regs.stat &= !stat::UCOE;
        self.unread = false;
        *regs.flags &= !flags::RX;
        *regs.rxbuf
    }
}
