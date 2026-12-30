//! GPIO, the ports P0 and P1.
//!
//! 4413_417 v1.11 section 6.9. The pins are in [`crate::pads`]. A write
//! reaches them at the edge that ends it, and IN reads their level at the start
//! of the cycle of the read.
//!
//! IN reads 0 for a pin whose input buffer is disconnected, of which the
//! document only says that the value is not valid. Reading a pin that floats,
//! or whose level lies between the thresholds, is a finding, if something is
//! connected to it.
//!
//! A pin whose sense mechanism waits for its level sets its bit in LATCH, for
//! a pulse of any length too, from the next edge of the clock. The pin whose
//! level it is must not float.
// TODO: measure on hardware how long a pulse must be to be sensed, and how old
// the level is that IN reads.
//!
//! What is a fault: reserved values of PIN_CNF, and using a pin as a GPIO that
//! the UICR gives to the NFC antenna or to the reset. "The GPIO function on
//! those pins will also be disabled" (section 6.14.3).

use std::ops::Bound;

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::net::Level;
use microsim_core::sim::{Time, first};

use crate::Shared;
use crate::interface::{Block, Io, Model, Refused};
use crate::pads::{self, PORT, Pin, pin_change};

const OUT: u32 = 0x504;
const OUTSET: u32 = 0x508;
const OUTCLR: u32 = 0x50C;
const IN: u32 = 0x510;
const DIR: u32 = 0x514;
const DIRSET: u32 = 0x518;
const DIRCLR: u32 = 0x51C;
const LATCH: u32 = 0x520;
const DETECTMODE: u32 = 0x524;
const PIN_CNF: u32 = 0x700;
const PIN_CNF_END: u32 = PIN_CNF + 4 * PORT as u32;

#[derive(Clone)]
pub(crate) struct Gpio {
    /// 0 for P0, 1 for P1.
    port: usize,
    latch: u32,
    detectmode: u32,
    /// The pins whose DETECT signal is high.
    detect: u32,
    /// Up to when the levels of the pins have been looked at.
    seen: Time,
}

impl Gpio {
    pub fn new(port: usize) -> Gpio {
        Gpio { port, latch: 0, detectmode: 0, detect: 0, seen: Time::ZERO }
    }

    fn pins<'a>(&self, bus: &'a BusCx) -> &'a [Pin] {
        bus.shared::<Shared>().pads.port(self.port)
    }

    /// A word with a bit for each pin.
    fn bits(&self, bus: &BusCx, bit: impl Fn(&Pin) -> bool) -> u32 {
        let pins = self.pins(bus).iter().enumerate();
        pins.fold(0, |bits, (n, pin)| bits | u32::from(bit(pin)) << n)
    }

    fn out(&self, bus: &BusCx) -> u32 {
        self.bits(bus, |pin| pin.out)
    }

    fn dir(&self, bus: &BusCx) -> u32 {
        self.bits(bus, |pin| pin.cnf & pads::DIR != 0)
    }

    fn out_write(&self, value: u32, bus: &mut BusCx) {
        let changed = self.out(bus) ^ value;
        for n in (0..self.pins(bus).len()).filter(|n| changed >> n & 1 != 0) {
            pin_change(bus, self.port * PORT + n, |pin| pin.out = value >> n & 1 != 0);
        }
    }

    fn cnf_write(&self, n: usize, cnf: u32, bus: &mut BusCx) -> Result<(), Refused> {
        if Pin::is_reserved_cnf(cnf) {
            return Err(Refused::Undefined("a reserved value of PIN_CNF"));
        }
        if let Some(by) = self.pins(bus)[n].reserved
            && cnf != pads::RESET
        {
            return Err(Refused::Unmodelled(by));
        }
        pin_change(bus, self.port * PORT + n, |pin| pin.cnf = cnf);
        Ok(())
    }

    fn dir_write(&self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let changed = self.dir(bus) ^ value;
        for n in (0..self.pins(bus).len()).filter(|n| changed >> n & 1 != 0) {
            let cnf = self.pins(bus)[n].cnf;
            self.cnf_write(n, cnf ^ pads::DIR, bus)?;
        }
        Ok(())
    }

    fn levels(&self, bus: &mut BusCx) -> u32 {
        let time = bus.time();
        let mut value = 0;
        let mut findings = Vec::new();
        for (n, pin) in self.pins(bus).iter().enumerate() {
            let Some((net, input)) = pin.input().filter(|_| pin.is_connected()) else { continue };
            const BY: &str = "a GPIO's IN";
            match bus.nets.reading_at(input, time) {
                Level::High => value |= 1 << n,
                Level::Floating if bus.nets.component_count(net) > 1 => {
                    findings.push(Finding::floating_input(net, time, BY));
                }
                Level::Unknown | Level::Conflict => {
                    findings.push(Finding::unknown_input(net, time, BY));
                }
                Level::Floating | Level::Low => {}
            }
        }
        findings.into_iter().for_each(|finding| bus.report(finding));
        value
    }

    /// Look at the levels of the pins that are sensed since the last time.
    fn sense(&mut self, bus: &mut BusCx) {
        let now = bus.time();
        let mut findings = Vec::new();
        let mut met = 0;
        self.detect = 0;
        for (n, pin) in self.pins(bus).iter().enumerate() {
            let (Some(level), Some((net, input))) = (pin.sensed(), pin.input()) else { continue };
            let since = (Bound::Excluded(self.seen), Bound::Included(now));
            let mut changes = bus.nets.reading_changes_in(input, since);
            if changes.any(|change| change.to == level) {
                met |= 1 << n;
            }
            let (since, reads) = bus.nets.reading_stretch_at(input, now);
            if reads == level {
                self.detect |= 1 << n;
            }
            let by = "a GPIO's sense mechanism";
            findings.extend(Finding::unclear_input(reads, net, since, by));
        }
        findings.into_iter().for_each(|finding| bus.report(finding));
        self.latch |= met | self.detect;
        self.seen = now;
    }
}

impl Model for Gpio {
    fn task(&mut self, _: u32, _: &mut Io) -> Result<(), Refused> {
        unreachable!("the ports have no tasks")
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            OUT | OUTSET | OUTCLR => self.out(io.bus),
            IN => self.levels(io.bus),
            DIR | DIRSET | DIRCLR => self.dir(io.bus),
            LATCH => {
                self.sense(io.bus);
                self.latch
            }
            DETECTMODE => self.detectmode,
            PIN_CNF..PIN_CNF_END => {
                let pin = self.pins(io.bus).get((offset - PIN_CNF) as usize / 4);
                pin.ok_or(Refused::NoModel)?.cnf
            }
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        let bus = &mut *io.bus;
        match offset {
            OUT => self.out_write(value, bus),
            OUTSET => self.out_write(self.out(bus) | value, bus),
            OUTCLR => self.out_write(self.out(bus) & !value, bus),
            DIR => self.dir_write(value, bus)?,
            DIRSET => self.dir_write(self.dir(bus) | value, bus)?,
            DIRCLR => self.dir_write(self.dir(bus) & !value, bus)?,
            // "If the CPU performs a clear operation on a bit in the LATCH
            // register when the associated PINx.DETECT signal is high, the bit
            // in the LATCH register will not be cleared."
            LATCH => {
                self.sense(bus);
                self.latch = self.latch & !value | self.detect;
            }
            DETECTMODE if value > 1 => {
                return Err(Refused::Undefined("a reserved value of DETECTMODE"));
            }
            DETECTMODE => self.detectmode = value,
            PIN_CNF..PIN_CNF_END => {
                let n = (offset - PIN_CNF) as usize / 4;
                if n >= self.pins(bus).len() {
                    return Err(Refused::NoModel);
                }
                // What it sensed until now.
                self.sense(bus);
                self.cnf_write(n, value, bus)?;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// Table of section 5.3.6.8: every reset resets the GPIO, but a wake-up
    /// from System OFF.
    fn reset(&mut self, initial: &Self, _: Reset, bus: &mut BusCx) {
        self.clone_from(initial);
        for n in 0..self.pins(bus).len() {
            pin_change(bus, self.port * PORT + n, |pin| {
                (pin.cnf, pin.out, pin.reserved) = (pads::RESET, false, None);
            });
        }
    }
}

/// Sense the pins as their levels change.
pub(crate) async fn run(cx: Cx<Block<Gpio>>) {
    loop {
        let nets: Vec<_> = cx.access(|block, bus| {
            block.drive(bus, |port, io| {
                port.sense(io.bus);
                Ok(())
            });
            let sensed = block.model.pins(bus).iter().filter(|pin| pin.sensed().is_some());
            sensed.filter_map(|pin| Some(pin.input()?.0)).collect()
        });
        first(nets.into_iter().map(|net| cx.changed(net)).chain([cx.written()])).await;
    }
}
