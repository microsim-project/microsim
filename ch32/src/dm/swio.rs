//! SWIO, the single wire of the debug interface: chapter 2 of the QingKeV2
//! Debug Manual V1.0.
//!
//! The debugger sends each bit as a low level, short for a 1 and long for a 0,
//! and then a high one. A packet has a start bit, 1 for a new packet and 0 for
//! one that goes to the last address again, in a new packet the address and
//! whether it writes, and 32 bits of data. A longer high level, the stop bit,
//! ends it. A longer low one resets the interface.
//!
//! The manual does not say how the chip sends the data of a read. As ch32fun's
//! programmer for the ESP32-S2 has it, the debugger starts each bit with a
//! short low level and lets go of the wire, and the chip holds it low for a 0.
//!
//! The times are in periods of the interface's clock, the HSI divided by 3
//! (section 2.4). HSITRIM, which changes that by up to 4%, is left out. In
//! Standby mode, or with the HSI off, the chip does not answer: ch32fun's
//! example standby_autowake says that it cannot be programmed then. Nor does it
//! once SWCFG in AFIO_PCFR1 has turned the interface off.
//!
//! A packet that ends early, or in which the HSI starts or stops or the chip is
//! reset, has no effect. The next one after a reset does.
//! Not modelled, and a fault: the parity bit, which may follow the data, as the
//! manual does not say over which bits it is. The one that minichlink sends has
//! none.
// TODO: measure on hardware how long the chip holds the wire for a 0, what a
// packet that ends early does, and what the parity bit covers.

use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::{Context, Description, Pin, Shared, Taken};

use super::{OUTPUT, Regs, TDIV};

/// What findings about the wire are by.
const BY: &str = "the debug interface's SWIO";

/// The chip's side of the wire.
#[derive(Clone, Copy)]
pub struct Wire {
    pin: Pin,
    driver: DriverId,
    /// The place of its clock in [`Shared::own_clocks`], and the frequency.
    clock: usize,
    hz: u64,
}

impl Wire {
    /// The wire of the debug module `name`.
    pub fn new(name: &str, chip: &Description, cx: &mut Context) -> Wire {
        let net = cx.pin("PD1");
        let pin = cx.input(net, chip.inputs.of_pad("PD1"));
        let driver = cx.sim.driver_add(net, cx.pad_drivers.of("PD1"));
        let hz = cx.hsi.rate.hz / 3;
        Wire { pin, driver, clock: cx.own_clock(name, hz), hz }
    }
}

/// The limits of the levels at one speed, in periods of the clock: section 2.2.
/// The manual gives ranges with gaps between them.
struct Timing {
    /// The longest low level of a 1.
    one: u64,
    /// The shortest low level of a 0.
    zero: u64,
    /// The longest low level of a 0. One beyond it resets the interface:
    /// section 2.4 has 32 times the time base, which is a period or two.
    reset: u64,
    /// The longest high level within a packet.
    gap: u64,
    /// The shortest high level that is a stop bit. CPBR's SOPN has "at least 8
    /// times the time base", which is less than this.
    stop: u64,
    /// The edge of the clock, from the start of a bit, at which the chip lets
    /// go of the wire after a 0. No document says. PicoRVD, which debugs real
    /// chips at the normal speed, has "~800 ns" in its `singlewire.pio`, and
    /// has the next packet begin 3072 ns after the last bit of a read. 2250 ns
    /// of that are the stop bit, so the chip lets go within 822 ns.
    hold: u64,
}

const NORMAL: Timing = Timing { one: 4, zero: 6, reset: 64, gap: 16, stop: 18, hold: 6 };
const FAST: Timing = Timing { one: 2, zero: 4, reset: 32, gap: 8, stop: 10, hold: 5 };

/// How the wire left the packet.
enum End {
    /// The stop bit came.
    Stop,
    /// It broke off: wait for the wire to be idle.
    Broken,
}

/// Take packets, for as long as the chip has its supply.
pub async fn behaviour(cx: Cx<Regs>, wire: Wire) {
    cx.access(|_, bus| {
        let domain = bus.shared::<Shared>().own_clocks[wire.clock];
        let first = bus.time() + Time::from_ps(1_000_000_000_000 / wire.hz);
        bus.oscillator_switch(domain, OscillatorSource::Own { hz: wire.hz, first });
    });
    let mut port = Port { cx, wire };
    loop {
        // A reset of the chip, which starts this again, is none of the wire.
        if !port.cx.regs(|regs| regs.is_idle) {
            port.idle().await;
            port.cx.regs(|regs| regs.is_idle = true);
        }
        loop {
            // The wire is high, or nothing drives it.
            while port.level() != Level::Low {
                port.cx.changed(wire.pin.net).await;
            }
            port.cx.regs(|regs| regs.is_idle = false);
            match port.packet().await {
                Ok(End::Stop) => {}
                Ok(End::Broken) => break,
                Err(fault) => {
                    port.cx.fault(fault);
                    break;
                }
            }
        }
    }
}

/// Where a packet is.
#[derive(Clone, Copy)]
enum Place {
    Start,
    /// The address and the bit that says whether it writes, so far, and how
    /// many bits that is.
    Address {
        bits: u32,
        count: u32,
    },
    /// The data so far, and how many bits that is.
    Write {
        address: u8,
        data: u32,
        count: u32,
    },
    /// What the register had, and how many bits the debugger has of it.
    Read {
        data: u32,
        count: u32,
    },
}

struct Port {
    cx: Cx<Regs>,
    wire: Wire,
}

impl Port {
    fn level(&self) -> Level {
        self.cx.nets(|nets, _| nets.reading(self.wire.pin.input))
    }

    fn timing(&self) -> &'static Timing {
        if self.cx.regs(|regs| regs.config & TDIV == 0) { &FAST } else { &NORMAL }
    }

    /// Whether the interface has its clock and its pin.
    fn is_on(&self) -> bool {
        self.cx.access(|_, bus| {
            let now = bus.time();
            let shared = bus.shared::<Shared>();
            shared.clocks.hsi_ready_at.is_some_and(|at| at <= now)
                && shared.inputs[&'D'].reserved[1] == Some(Taken::Debug)
        })
    }

    /// Wait until the wire has not been low for as long as a stop bit.
    async fn idle(&self) {
        loop {
            let stop = self.cx.now() + self.timing().stop;
            let until = if self.level() == Level::Low { None } else { Some(stop) };
            if !self.changed(until).await {
                return;
            }
        }
    }

    /// Wait for what the chip reads to change, until the cycle `until` at most.
    /// Returns whether it did. The net also changes as who drives it does.
    async fn changed(&self, until: Option<u64>) -> bool {
        let level = self.level();
        while self.level() == level {
            let change = self.cx.changed(self.wire.pin.net);
            let waits = [change].into_iter().chain(until.map(|cycle| self.cx.until(cycle)));
            if first(waits).await.0 != 0 {
                return false;
            }
        }
        true
    }

    /// Take a packet, whose first bit has just begun.
    async fn packet(&mut self) -> Result<End, PeripheralFault> {
        let timing = self.timing();
        let mut place = Place::Start;
        loop {
            if !self.is_on() {
                return Ok(End::Broken);
            }
            let sends_zero = match place {
                Place::Read { data, count } if count < 32 => data << count >> 31 == 0,
                _ => false,
            };
            let has_output = self.cx.regs(|regs| regs.config & OUTPUT != 0);
            let Some((bit, rose)) = self.bit(timing, sends_zero && has_output).await else {
                return Ok(End::Broken);
            };
            place = self.take(place, bit)?;
            // The high level after the bit.
            if !self.changed(Some(rose + timing.stop)).await {
                // Without its clock the interface does not see the stop bit.
                return if self.is_on() { self.stop(place) } else { Ok(End::Broken) };
            }
            if self.is_unclear() {
                return Ok(End::Broken);
            }
            let high = self.cx.now() - rose;
            if !(1..=timing.gap).contains(&high) {
                self.broke_protocol();
                return Ok(End::Broken);
            }
        }
    }

    /// Take a bit, whose low level has just begun, and hold that if the chip
    /// `sends_zero`. Returns it and the cycle in which the wire rose, or `None`
    /// if it is none.
    async fn bit(&self, timing: &Timing, sends_zero: bool) -> Option<(bool, u64)> {
        let began = self.cx.now();
        if sends_zero {
            self.cx.drive(self.wire.driver, Drive::Low);
            self.cx.clocks(timing.hold).await;
            self.cx.drive(self.wire.driver, Drive::HighZ);
            let released = self.cx.now();
            // The wire shows it only after this.
            self.cx.clocks(1).await;
            if self.level() == Level::High {
                return Some((false, released));
            }
        }
        while self.level() == Level::Low {
            let end = began + timing.reset + 1;
            if self.cx.now() >= end {
                self.cx.access(|regs, _| regs.wire_reset());
                return None;
            }
            self.changed(Some(end)).await;
        }
        if self.is_unclear() {
            return None;
        }
        let rose = self.cx.now();
        let low = rose - began;
        if (1..=timing.one).contains(&low) {
            Some((true, rose))
        } else if low >= timing.zero {
            Some((false, rose))
        } else {
            self.broke_protocol();
            None
        }
    }

    /// Whether the wire has no clear level in a packet, which is a finding.
    fn is_unclear(&self) -> bool {
        let time = self.cx.access(|_, bus| bus.time());
        let finding = Finding::unclear_input(self.level(), self.wire.pin.net, time, BY);
        let is_unclear = finding.is_some();
        finding.into_iter().for_each(|finding| self.cx.report(finding));
        is_unclear
    }

    /// Report a level whose length is in none of the manual's ranges.
    fn broke_protocol(&self) {
        let time = self.cx.access(|_, bus| bus.time());
        self.cx.report(Finding::protocol(self.wire.pin.net, time, BY));
    }

    /// Take the next bit of the packet.
    fn take(&self, place: Place, bit: bool) -> Result<Place, PeripheralFault> {
        let refused = |what| Err(PeripheralFault::Unmodelled { what });
        match place {
            Place::Start if bit => Ok(Place::Address { bits: 0, count: 0 }),
            Place::Start => match self.cx.regs(|regs| regs.last) {
                Some((address, writes)) => self.data(address, writes),
                None => refused("a bypass packet on SWIO before any new packet"),
            },
            Place::Address { bits, count: 7 } => {
                let address = bits as u8;
                self.cx.regs(|regs| regs.last = Some((address, bit)));
                self.data(address, bit)
            }
            Place::Address { bits, count } => {
                Ok(Place::Address { bits: bits << 1 | u32::from(bit), count: count + 1 })
            }
            Place::Write { count: 32, .. } | Place::Read { count: 32, .. } => {
                refused("a parity bit on SWIO")
            }
            Place::Write { address, data, count } => {
                Ok(Place::Write { address, data: data << 1 | u32::from(bit), count: count + 1 })
            }
            Place::Read { data, count } => Ok(Place::Read { data, count: count + 1 }),
        }
    }

    /// The start of the data of a packet.
    fn data(&self, address: u8, writes: bool) -> Result<Place, PeripheralFault> {
        if writes {
            return Ok(Place::Write { address, data: 0, count: 0 });
        }
        let data = self.cx.access(|regs, bus| regs.debugger_read(address, bus))?;
        Ok(Place::Read { data, count: 0 })
    }

    /// The packet is over: write what it has.
    fn stop(&self, place: Place) -> Result<End, PeripheralFault> {
        self.cx.regs(|regs| regs.is_idle = true);
        if let Place::Write { address, data, count: 32 } = place {
            self.cx.access(|regs, bus| regs.debugger_write(address, data, bus))?;
        }
        Ok(End::Stop)
    }
}
