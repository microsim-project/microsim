//! GPIO, the ports P0 and P1.
//!
//! 4413_417 v1.11 section 6.9. The pins are in [`crate::pads`]. A write
//! reaches them at the edge that ends it. IN reads their level a cycle before
//! the read, as on an nRF52840-QIAA-D: there the load after a store to OUTSET
//! did not see the new level yet, and one a cycle later did.
//!
//! IN reads 0 for a pin whose input buffer is disconnected, of which the
//! document only says that the value is not valid. It reads the pin if a
//! peripheral has it as an input, as it did there with the GPIOTE. Reading a
//! pin that floats, or whose level lies between the thresholds, is a finding,
//! if something is connected to it.
//!
//! A pin whose sense mechanism waits for its level sets its bit in LATCH, for
//! a pulse of any length too, from the next edge of the clock. The DETECT
//! signal goes high once the level has been there for a cycle. On that chip a
//! pulse of one cycle set LATCH without a PORT event, and one of two cycles
//! gave both. The pin whose level it is must not float.
//!
//! PORT comes with the first port whose signal is high, and not for the other
//! meanwhile, also as on that chip.
//!
//! What is a fault: reserved values of PIN_CNF, and using a pin as a GPIO that
//! the UICR gives to the NFC antenna or to the reset. "The GPIO function on
//! those pins will also be disabled" (section 6.14.3).
//!
//! The document does not say what the GPIO of the reset pin does. Here it can
//! be an input, which reads the pin. Adafruit's boot loader, which many boards
//! come with, reads it so at each start, and would not start a program if it
//! did not read as high. As an output it is a fault.
// TODO: measure on hardware what the GPIO of the reset pin does.

use std::ops::Bound;

use microsim_core::Finding;
use microsim_core::peripheral::{BusCx, Reset, Signal};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Level, NetId};

use crate::Shared;
use crate::interface::{DETECT, Io, Model, Refused};
use crate::pads::{self, PORT, Pin, Reserved, pin_change};

const OUT: u32 = 0x504;
const OUTSET: u32 = 0x508;
const OUTCLR: u32 = 0x50C;
const IN: u32 = 0x510;
const DIR: u32 = 0x514;
const DIRSET: u32 = 0x518;
const DIRCLR: u32 = 0x51C;
const LATCH: u32 = 0x520;
const DETECTMODE: u32 = 0x524;
/// DETECTMODE: the DETECT signal is LDETECT.
const LDETECT: u32 = 1;
const PIN_CNF: u32 = 0x700;
const PIN_CNF_END: u32 = PIN_CNF + 4 * PORT as u32;

#[derive(Clone)]
pub(crate) struct Gpio {
    /// 0 for P0, 1 for P1.
    port: usize,
    /// The addresses of the GPIOTE and of POWER, which hear of DETECT.
    gpiote: u32,
    power: u32,
    latch: u32,
    detectmode: u32,
    /// The pins at the level that they are sensed for, and those of them whose
    /// DETECT signal is high, as they have been for a cycle.
    high: u32,
    detect: u32,
    /// The cycle at which a pin may have been at its level for long enough.
    held: Option<u64>,
    /// The cycle from which the pins have settled, after a change of what the
    /// chip does with them.
    settled: u64,
    /// Up to when the levels of the pins have been looked at.
    seen: Time,
}

impl Gpio {
    pub fn new(port: usize, gpiote: u32, power: u32) -> Gpio {
        Gpio {
            port,
            gpiote,
            power,
            latch: 0,
            detectmode: 0,
            high: 0,
            detect: 0,
            held: None,
            settled: 0,
            seen: Time::ZERO,
        }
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
            && (by != Reserved::Reset || cnf & pads::DIR != 0)
        {
            return Err(by.refused());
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
        let time = bus.clock.time_of_edge(bus.cycle.saturating_sub(1));
        let mut value = 0;
        let mut findings = Vec::new();
        for (n, pin) in self.pins(bus).iter().enumerate() {
            let Some((net, input)) = pin.input().filter(|_| pin.is_read()) else { continue };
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

    /// Tell the GPIOTE of a rising edge of the DETECT signal, or POWER in
    /// System OFF, where the GPIOTE has no supply.
    fn detect_tell(&self, bus: &mut BusCx) {
        let to = if is_off(bus) { self.power } else { self.gpiote };
        bus.peripheral_signal(to, Signal { number: DETECT, data: [to, 0] });
    }

    /// Whether the DETECT signal is high, or LDETECT if that is in its place.
    fn signal(&self) -> bool {
        [self.detect, self.latch][self.detectmode as usize] != 0
    }

    /// The DETECT signal may have changed, or has a rising edge in any case if
    /// it `rises`.
    fn signal_update(&self, rises: bool, bus: &mut BusCx) {
        let signal = self.signal();
        let bit = 1 << self.port;
        let detect = &mut bus.shared_mut::<Shared>().detect;
        let before = *detect;
        *detect = before & !bit | if signal { bit } else { 0 };
        if signal && before & !bit == 0 && (rises || before & bit == 0) {
            self.detect_tell(bus);
        }
    }

    /// Look at the levels of the pins that are sensed since the last time.
    fn sense(&mut self, bus: &mut BusCx) {
        if bus.cycle < self.settled {
            return;
        }
        let now = bus.time();
        let before = bus.clock.time_of_edge(bus.cycle.saturating_sub(1));
        let mut findings = Vec::new();
        let mut met = 0;
        (self.high, self.detect) = (0, 0);
        for (n, pin) in self.pins(bus).iter().enumerate() {
            let (Some(level), Some((net, input))) = (pin.sensed(), pin.input()) else { continue };
            let since = (Bound::Excluded(self.seen), Bound::Included(now));
            let mut changes = bus.nets.reading_changes_in(input, since);
            if changes.any(|change| change.to == level) {
                met |= 1 << n;
            }
            let (since, reads) = bus.nets.reading_stretch_at(input, now);
            if reads == level {
                self.high |= 1 << n;
                self.detect |= u32::from(since <= before) << n;
            }
            let by = "a GPIO's sense mechanism";
            findings.extend(Finding::unclear_input(reads, net, since, by));
        }
        findings.into_iter().for_each(|finding| bus.report(finding));
        self.latch |= met | self.high;
        self.seen = now;
        self.held = (self.high != self.detect).then_some(bus.cycle + 1);
        // "Setting the system to System OFF while DETECT is high will cause a
        // wakeup from System OFF reset" (section 6.10.2). There is no clock
        // there that a pulse could fall between two edges of.
        if is_off(bus) {
            if met | self.high != 0 || self.signal() {
                self.detect_tell(bus);
            }
        } else {
            self.signal_update(false, bus);
        }
    }
}

/// Whether the chip is in System OFF.
fn is_off(bus: &BusCx) -> bool {
    let is_off = bus.last_reset().is_some_and(|(cause, _)| cause == Reset::Standby);
    is_off && bus.running_since().is_none()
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
                self.latch = self.latch & !value | self.high;
                // "If one or more bits in the LATCH register are 1 after the
                // CPU has performed a clear operation on the LATCH register, a
                // rising edge will be generated on the LDETECT signal."
                self.signal_update(self.detectmode == LDETECT && value != 0, bus);
            }
            DETECTMODE if value > 1 => {
                return Err(Refused::Undefined("a reserved value of DETECTMODE"));
            }
            DETECTMODE => {
                self.sense(bus);
                self.detectmode = value;
                self.signal_update(false, bus);
            }
            PIN_CNF..PIN_CNF_END => {
                let n = (offset - PIN_CNF) as usize / 4;
                if n >= self.pins(bus).len() {
                    return Err(Refused::NoModel);
                }
                // What it sensed until now.
                self.sense(bus);
                self.cnf_write(n, value, bus)?;
                if self.pins(bus)[n].sensed().is_none() {
                    self.high &= !(1 << n);
                    self.detect &= !(1 << n);
                    self.signal_update(false, bus);
                }
                self.settled = bus.cycle + 1;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn next(&self, io: &Io) -> Option<u64> {
        let settled = (io.bus.cycle < self.settled).then_some(self.settled);
        settled.into_iter().chain(self.held).min()
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.held = None;
        self.sense(io.bus);
        Ok(())
    }

    fn nets(&self, bus: &BusCx) -> Vec<NetId> {
        let sensed = self.pins(bus).iter().filter(|pin| pin.sensed().is_some());
        sensed.filter_map(|pin| Some(pin.input()?.0)).collect()
    }

    fn wake(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.sense(io.bus);
        Ok(())
    }

    /// Table of section 5.3.6.8: every reset resets the GPIO, but a wake-up
    /// from System OFF. What the peripherals share is reset with the chip, so
    /// that the pins go back to how they were.
    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        if cause == Reset::Standby {
            let kept = bus.shared::<Shared>().kept.clone();
            for (n, kept) in kept.iter().flat_map(|kept| kept.port(self.port)).enumerate() {
                pin_change(bus, self.port * PORT + n, |pin| pin.restore(kept));
            }
            let signal = u8::from(self.signal()) << self.port;
            bus.shared_mut::<Shared>().detect |= signal;
            return;
        }
        self.clone_from(initial);
        for n in 0..self.pins(bus).len() {
            pin_change(bus, self.port * PORT + n, Pin::reset);
        }
    }
}
