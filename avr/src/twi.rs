//! The 2-wire serial interface (TWI) of the megaAVR chips, as master and as
//! slave.
//!
//! DS40002061B chapter 22 gives it for the ATmega328P and 168P, DS40002211A
//! chapter 24 for the ATmega2560 and Atmel-7766J chapter 20 for the
//! ATmega32U4. They agree, and the sections cited are DS40002061B's unless
//! they say otherwise.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`]. While TWEN is set the TWI has SCL and SDA, which
//! it pulls low or lets go, and the port's pull-ups still follow PORTx
//! (table 14-7: DDOE and PVOE are TWEN, DDOV is SCL_OUT or SDA_OUT, PVOV is
//! 0). It reads the lines at the pins.
//!
//! # As master
//!
//! The TWI acts when the firmware clears TWINT by writing it with a one, or
//! as TWSTA is written while it is idle, and does what tables 22-2 and 22-3
//! give for the status code it is in and the TWSTA and TWSTO written. Once
//! that is done, TWINT is set, the status code is in TWSR from the next
//! cycle, and SCL stays low until TWINT is cleared (section 22.5.5). A STOP
//! does not set TWINT, and clears TWSTO (section 22.7.1). TWSR reads 0xF8,
//! no relevant state, while TWINT is clear (section 22.7.5).
//!
//! A byte out, address or data, goes MSB first, and the master reads the
//! acknowledge in the ninth clock. A byte in is acknowledged if TWEA is set
//! as its ninth clock begins (section 22.9.2). TWDR has the byte on the bus
//! once it is over (section 22.9.4). Writing TWDR while TWINT is clear sets
//! TWWC, and is dropped. Writing it while TWINT is set clears TWWC.
//!
//! # As slave
//!
//! While it is not master, the TWI follows other devices' transfers, from
//! their START to their STOP. It acknowledges an address byte if TWEA is set
//! as its ninth clock begins and the address is its own: the seven bits of
//! TWAR, where TWAMR does not mask them (section 22.9.6), or 0, the general
//! call, if TWGCE is set (section 22.5.4). TWDR has the address byte, and
//! TWINT is set with status 0x60, 0x70 or 0xA8 (tables 22-4 and 22-5).
//!
//! As slave receiver, the TWI acknowledges a data byte if TWEA is set as its
//! ninth clock begins, and has it in TWDR with status 0x80 or 0x90, or 0x88
//! or 0x98 if it did not acknowledge it. A STOP or repeated START while it
//! is addressed is status 0xA0. As slave transmitter, it sends TWDR, and
//! reads the master's acknowledge: status 0xB8, or 0xC0 for none, or 0xC8 if
//! TWEA was clear as the ninth clock began, which made it the last byte.
//! After 0x88, 0x98, 0xA0, 0xC0 and 0xC8, clearing TWINT leaves the TWI not
//! addressed, and with TWSTA it sends a START once the bus is free.
//!
//! In the silicon revisions with the erratum of DS80000855C section 2.3.1, the
//! first bit of a byte may change too shortly before SCL rises without "a delay
//! between setting TWDR and TWCR", which the model takes to be 1 µs. Less is a
//! finding, and the byte goes out as it should.
//!
//! # Interrupts
//!
//! TWINT requests the TWI interrupt while TWIE is set, from the cycle after
//! it rises. Entering the handler does not clear it (section 22.9.2).
//! Clearing TWEN releases both lines, and ends whatever the TWI was doing.
//!
//! # High-speed mode
//!
//! The ATtiny48 and 88 have the TWI by doc8008H chapter 15, and TWHS in TWHSR.
//! It counts SCL's period in the chip's undivided clock, which "is exactly two
//! times higher than the I/O clock" (section 15.11.7), so that the period is
//! half as many cycles of the CPU's. An odd number of them makes SCL low for
//! one more than high. With another CLKPS than 1 the TWI faults as it uses the
//! bus. It does too as a master with TWBR below 10, which "must be 10, or
//! higher" there (section 15.6.2).
//!
//! # Timing
//!
//! SCL's period is 16 + 2 × TWBR × the prescaler of TWPS cycles of the CPU's
//! clock (section 22.5.2, table 22-7). The model splits it in halves, SCL
//! low for one and high for the other. The low half counts from SCL falling,
//! or from the clearing of TWINT while the master held SCL low. The high
//! half counts from SCL reading high, so that a slave that holds SCL low
//! stretches the clock (section 22.4). SDA changes a cycle after SCL falls,
//! and the master reads SDA when it reads SCL high.
//!
//! A START pulls SDA low with SCL high, and SCL a half later, and waits for
//! a half since the last STOP: table 29-14 has the TWI meet the bus free time
//! between them. A repeated START lets SDA and then SCL go, and pulls SDA low
//! a half after SCL reads high, and SCL a half after that. A STOP pulls SDA
//! low, lets SCL go, and lets SDA go a half after SCL reads high.
//!
//! As slave, the TWI reads SDA as SCL rises, and changes SDA a cycle after
//! SCL falls. It holds SCL low while TWINT is set (section 22.5.5), from the
//! fall that ends a byte's ninth clock, or for status 0xA0 from SCL's next
//! fall: it does not pull SCL low after a STOP. As slave transmitter, it puts
//! a byte's first bit on SDA as TWINT is cleared, and lets SCL go a cycle
//! later.
// TODO: measure on hardware how the period splits into SCL's low and high
// times, when SDA changes after SCL falls, when the master reads SDA, and
// the hold and set-up times of START, repeated START and STOP. An even split
// at 400 kHz gives a low time of 1.25 µs, under Fast-mode's 1.3 µs. As
// slave: when SDA changes after SCL falls, when SCL is let go after TWINT is
// cleared, and whether status 0xA0 after a STOP pulls SCL low.
//!
//! # In the sleep modes other than idle
//!
//! "The clock system to the TWI is turned off", but with TWEA set it answers
//! its address by SCL (sections 22.7.3 and 22.7.4). That wakes the chip if
//! TWIE is set, and the TWI holds SCL low from then until TWINT is cleared.
//! What TWDR has is undefined after such a wake (section 22.9.4), so reading
//! it faults, and so does sending it as slave transmitter, until the
//! firmware writes it or another byte is received.
//!
//! A master at work holds SCL and SDA as they are, with its clock stopped, and
//! goes on after the wake. That is a finding.
//!
//! If another interrupt wakes the chip while the TWI receives an address, "the
//! TWI aborts operation and return to it's idle state" in DS40002065A section
//! 22.5.4, DS40002211A section 24.5.4 and Atmel-7766J section 20.5.4. It does
//! not acknowledge the address then, and waits for the next START.
//! DS40002061B has that removed, and does not say what happens instead, so it
//! faults on the ATmega328P.
//!
//! It also faults to go to sleep while the TWI receives an address, is
//! addressed as slave, or has a START that waits for the bus.
//!
//! # Lines at an unclear level
//!
//! Lines that float, or are at a level nobody knows, when the TWI reads
//! them, are a finding: the bus needs pull-ups, inside the AVR or outside
//! (section 22.5.1).
//!
//! # Not modelled
//!
//! These fault: losing arbitration (status 0x38, and 0x68, 0x78 and 0xB0 for
//! being addressed then), bus errors (status 0x00), what the tables do not
//! list, such as TWSTA with TWINT cleared in master receiver mode before the
//! last byte, or TWSTO in a slave mode, TWSTA where tables 22-4 and 22-5
//! leave it open, writing TWSTA or TWSTO while the TWI is busy with the bus,
//! being addressed while a START of the TWI's waits for the bus, the general
//! call address with the read bit, and reading TWDR while a byte is shifted,
//! which section 22.9.4 does not define, or after another device's transfer,
//! which may or may not have passed through it.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::layout::{Layout, ModelledRegister};
use crate::{Shared, power, sleep};

#[cfg(test)]
mod tests;

// Data-space addresses, as on the ATmega328P (section 22.9).
pub const TWBR: u16 = 0xB8;
pub const TWSR: u16 = 0xB9;
pub const TWAR: u16 = 0xBA;
pub const TWDR: u16 = 0xBB;
pub const TWCR: u16 = 0xBC;
pub const TWAMR: u16 = 0xBD;

/// The registers the model implements, with their values after reset
/// (section 22.9).
pub const REGISTERS: [ModelledRegister; 6] = [
    ModelledRegister { name: "TWBR", bytes: &[TWBR], reset: Some(0x00) },
    ModelledRegister { name: "TWSR", bytes: &[TWSR], reset: Some(0xF8) },
    ModelledRegister { name: "TWAR", bytes: &[TWAR], reset: Some(0xFE) },
    ModelledRegister { name: "TWDR", bytes: &[TWDR], reset: Some(0xFF) },
    ModelledRegister { name: "TWCR", bytes: &[TWCR], reset: Some(0x00) },
    ModelledRegister { name: "TWAMR", bytes: &[TWAMR], reset: Some(0x00) },
];

/// TWHSR, which the ATtiny48 and 88 have, where doc8008H section 15.11.7 has
/// it. The ATmega328P has nothing at this address.
const TWHSR: u16 = 0xBE;
pub const TWHSR_REGISTER: ModelledRegister =
    ModelledRegister { name: "TWHSR", bytes: &[TWHSR], reset: Some(0x00) };
/// TWI High Speed Enable. The other bits are reserved.
const TWHS: u8 = 1;
/// The least TWBR of a master on a chip with TWHSR.
const LEAST_TWBR: u8 = 10;

// TWCR's bits, section 22.9.2. Bit 1 is reserved, and reads as 0.
pub const TWINT: u8 = 1 << 7;
pub const TWEA: u8 = 1 << 6;
pub const TWSTA: u8 = 1 << 5;
pub const TWSTO: u8 = 1 << 4;
pub const TWWC: u8 = 1 << 3;
pub const TWEN: u8 = 1 << 2;
pub const TWIE: u8 = 1;

/// TWCR's bits that the firmware writes and reads back.
const CONTROL: u8 = TWEA | TWSTA | TWSTO | TWEN | TWIE;

// TWSR's prescaler bits, section 22.9.3. Bit 2 is reserved, and reads as 0.
const TWPS: u8 = 0b11;

/// The status codes of tables 22-2 to 22-6.
pub mod status {
    pub const START: u8 = 0x08;
    pub const REPEATED_START: u8 = 0x10;
    pub const MT_SLA_ACK: u8 = 0x18;
    pub const MT_SLA_NACK: u8 = 0x20;
    pub const MT_DATA_ACK: u8 = 0x28;
    pub const MT_DATA_NACK: u8 = 0x30;
    pub const MR_SLA_ACK: u8 = 0x40;
    pub const MR_SLA_NACK: u8 = 0x48;
    pub const MR_DATA_ACK: u8 = 0x50;
    pub const MR_DATA_NACK: u8 = 0x58;
    pub const SR_SLA_ACK: u8 = 0x60;
    pub const SR_GCALL_ACK: u8 = 0x70;
    pub const SR_DATA_ACK: u8 = 0x80;
    pub const SR_DATA_NACK: u8 = 0x88;
    pub const SR_GCALL_DATA_ACK: u8 = 0x90;
    pub const SR_GCALL_DATA_NACK: u8 = 0x98;
    pub const SR_STOP: u8 = 0xA0;
    pub const ST_SLA_ACK: u8 = 0xA8;
    pub const ST_DATA_ACK: u8 = 0xB8;
    pub const ST_DATA_NACK: u8 = 0xC0;
    pub const ST_LAST_DATA: u8 = 0xC8;
    pub const NONE: u8 = 0xF8;
}

/// How long a slave transmitter with the erratum of DS80000855C section 2.3.1
/// has to wait between the writes of TWDR and TWCR.
///
/// The document asks for "a delay", and has the TWI work without one at up to 2
/// MHz. Two writes are at least two cycles apart, which is 1 µs there.
// TODO: measure on a revision D how long the delay has to be.
const SETUP: Time = Time::from_us(1);

/// What the TWI reports itself as, in findings.
const BY: &str = "the TWI";

/// The TWI's drivers on the nets that its pins follow, and the inputs that
/// read the pins.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// High while TWEN is set: the pins are the TWI's.
    pub enabled: DriverId,
    /// Low to pull SCL low, and not driven to let it go.
    pub scl: DriverId,
    /// Low to pull SDA low, and not driven to let it go.
    pub sda: DriverId,
    pub scl_in: InputId,
    pub sda_in: InputId,
}

/// What clearing TWINT, or writing TWSTA while idle, has the TWI do: tables
/// 22-2 and 22-3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Action {
    Start,
    RepeatedStart,
    Stop,
    StopStart,
    /// Send TWDR as SLA+R/W.
    Address,
    /// Send TWDR as data.
    Send,
    Receive,
}

/// TWEN was cleared, or the TWI faulted, which ends what it was doing.
struct Stopped;

/// A START or STOP, where a byte could begin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Condition {
    Start,
    Stop,
}

/// What a slave sees on the bus: SCL rising, with SDA then, SCL falling, or
/// a condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Event {
    Rise(bool),
    Fall,
    Condition(Condition),
}

/// A byte, or a START or STOP in its place.
enum Frame {
    Byte(u8),
    Condition(Condition),
}

/// An address that the TWI answers as slave.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Match {
    /// Its own, for a master receiver or a master transmitter.
    Own {
        read: bool,
    },
    General,
}

/// The TWI's registers and state.
#[derive(Clone, Debug)]
pub struct Regs {
    wires: Wires,
    layout: Layout,
    vector: u32,
    twbr: u8,
    twps: u8,
    twar: u8,
    twamr: u8,
    twdr: u8,
    /// TWEA, TWSTA, TWSTO, TWEN and TWIE.
    control: u8,
    twint: bool,
    twwc: bool,
    /// The status code while TWINT is set.
    status: u8,
    /// The cycle at which TWINT last rose.
    raised_at: u64,
    /// What the TWI does next, once it is free to.
    pending: Option<Action>,
    /// Whether the TWI is busy with the bus: TWINT is clear and it acts.
    busy: bool,
    /// Whether a byte is being shifted, so that TWDR is in flux.
    shifting: bool,
    /// Whether the TWI is addressed as slave.
    addressed: bool,
    /// Whether bytes of a transfer the TWI was not addressed in have passed
    /// since TWDR last had a byte of its own.
    foreign: bool,
    /// Whether the chip is in a sleep mode other than idle.
    asleep: bool,
    /// Whether the chip aborts the receiving of an address as another interrupt
    /// wakes it: see [`placed`].
    wake_aborts: bool,
    /// Whether it did so, until the slave has heard of it.
    aborted: bool,
    /// Whether the TWI woke the chip since TWDR last had a byte that is
    /// defined.
    woke: bool,
    /// The cycle of the TWI's last STOP.
    stopped_at: Option<u64>,
    /// TWHS, on a chip with TWHSR.
    twhs: Option<bool>,
    /// Whether it has the erratum of [`SETUP`].
    short_setup: bool,
    /// When TWDR was last written, since TWINT was last set.
    loaded: Option<Time>,
}

pub type Twi = Async<Regs>;

/// The TWI with its registers where `layout` has them, requesting `vector`,
/// on `wires`. Whether another interrupt that wakes the chip aborts the
/// receiving of an address is `wake_aborts`. Without, that faults. With
/// `high_speed` it has TWHSR. With `short_setup` the first bit that a slave
/// transmitter sends may come too late for SCL: see [`SETUP`].
pub fn placed(
    wires: Wires,
    layout: Layout,
    vector: u32,
    wake_aborts: bool,
    high_speed: bool,
    short_setup: bool,
) -> Twi {
    let regs = Regs {
        wires,
        layout,
        vector,
        twbr: 0,
        twps: 0,
        twar: 0xFE,
        twamr: 0,
        twdr: 0xFF,
        control: 0,
        twint: false,
        twwc: false,
        status: status::NONE,
        raised_at: 0,
        pending: None,
        busy: false,
        shifting: false,
        addressed: false,
        foreign: false,
        asleep: false,
        wake_aborts,
        aborted: false,
        woke: false,
        stopped_at: None,
        twhs: high_speed.then_some(false),
        short_setup,
        loaded: None,
    };
    Async::new(regs, behaviour)
}

async fn behaviour(cx: Cx<Regs>) {
    let wires = cx.regs(|regs| regs.wires);
    let nets = cx.nets(|nets, _| (nets.input_net(wires.scl_in), nets.input_net(wires.sda_in)));
    let (scl, sda) = nets;
    loop {
        if !cx.regs(|regs| regs.enabled()) {
            cx.written().await;
            continue;
        }
        if let Some(action) = cx.regs(|regs| regs.pending.take()) {
            if let Err(fault) = cx.access(|regs, bus| regs.master_check(bus)) {
                cx.fault(fault);
                continue;
            }
            cx.regs(|regs| regs.busy = true);
            let mut master = Master::new(&cx, wires, scl);
            // Clearing TWEN stops the master where it is, and has let the
            // bus go.
            let _ = master.act(action).await;
            cx.regs(|regs| {
                regs.busy = false;
                regs.shifting = false;
            });
            continue;
        }
        let (_, was_sda) = cx.access(|regs, bus| regs.lines(bus));
        first([cx.written(), cx.changed(scl), cx.changed(sda)]).await;
        let (scl_high, sda_high) = cx.access(|regs, bus| regs.lines(bus));
        // Another device's START: SDA falls while SCL is high.
        if was_sda && scl_high && !sda_high {
            if let Err(fault) = cx.access(|regs, bus| regs.high_speed_check(bus)) {
                cx.fault(fault);
                continue;
            }
            // A fault or the clearing of TWEN ends the transfer, and the
            // latter has let the bus go.
            let _ = Slave::new(&cx, wires, nets).serve().await;
            cx.regs(|regs| {
                regs.addressed = false;
                regs.shifting = false;
            });
        }
    }
}

/// What `input` reads now. A line that floats, or is at a level nobody
/// knows, is a finding, and counts as high.
fn read(cx: &Cx<Regs>, input: InputId) -> Level {
    let (level, net, time) = cx.nets(|nets, clock| {
        let time = clock.time_of_edge(cx.now());
        (nets.reading_at(input, time), nets.input_net(input), time)
    });
    if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
        cx.report(finding);
    }
    level
}

/// The master's side of the bus, while it acts.
struct Master<'a> {
    cx: &'a Cx<Regs>,
    wires: Wires,
    scl: NetId,
    /// How long SCL is low and high in a period, in cycles.
    low: u64,
    high: u64,
    /// The cycle SCL fell at, or TWINT was cleared at, while the master
    /// holds it low.
    fell: u64,
}

impl<'a> Master<'a> {
    fn new(cx: &'a Cx<Regs>, wires: Wires, scl: NetId) -> Master<'a> {
        let (low, high) = cx.regs(|regs| regs.period());
        Master { cx, wires, scl, low, high, fell: cx.now() }
    }

    /// Wait until `cycle`, unless TWEN is cleared first.
    async fn until(&self, cycle: u64) -> Result<(), Stopped> {
        while self.cx.now() < cycle {
            first([self.cx.until(cycle), self.cx.written()]).await;
            self.check()?;
        }
        Ok(())
    }

    fn check(&self) -> Result<(), Stopped> {
        if self.cx.regs(|regs| regs.enabled()) { Ok(()) } else { Err(Stopped) }
    }

    /// Pull SDA low, or let it go.
    fn sda(&self, high: bool) {
        self.cx.drive(self.wires.sda, if high { Drive::HighZ } else { Drive::Low });
    }

    fn pull_scl(&mut self) {
        self.cx.drive(self.wires.scl, Drive::Low);
        self.fell = self.cx.now();
    }

    /// Let SCL go, and wait until it reads high: a slave may hold it low.
    /// Returns the cycle it read high.
    async fn scl_release(&self) -> Result<u64, Stopped> {
        self.cx.drive(self.wires.scl, Drive::HighZ);
        loop {
            let level = self.read(self.wires.scl_in);
            if level != Level::Low {
                return Ok(self.cx.now());
            }
            first([self.cx.changed(self.scl), self.cx.written()]).await;
            self.check()?;
        }
    }

    fn read(&self, input: InputId) -> Level {
        read(self.cx, input)
    }

    /// One clock with SDA at `out`, or let go for `None`: SDA set a cycle
    /// after SCL fell, SCL let go a half after it fell, and pulled low a
    /// half after it read high. Returns SDA as the master read it. With
    /// `arbitration`, SDA low where the master let it go is losing
    /// arbitration.
    async fn clock(&mut self, out: Option<bool>, arbitration: bool) -> Result<bool, Stopped> {
        self.until(self.fell + 1).await?;
        self.sda(out.unwrap_or(true));
        self.until(self.fell + self.low).await?;
        let high = self.scl_release().await?;
        let bit = self.read(self.wires.sda_in) != Level::Low;
        if arbitration && out == Some(true) && !bit {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "losing arbitration on the bus (TWI status 0x38)",
            });
        }
        self.until(high + self.high).await?;
        self.pull_scl();
        Ok(bit)
    }

    /// Send a byte, and return whether it was acknowledged.
    async fn send(&mut self, byte: u8) -> Result<bool, Stopped> {
        self.cx.regs(|regs| regs.shifting = true);
        let mut seen = 0;
        for bit in (0..8).rev() {
            let bit = self.clock(Some(byte >> bit & 1 != 0), true).await?;
            seen = seen << 1 | u8::from(bit);
        }
        let acknowledged = !self.clock(None, false).await?;
        self.cx.regs(|regs| {
            regs.twdr = seen;
            regs.foreign = false;
            regs.shifting = false;
        });
        Ok(acknowledged)
    }

    /// Take a byte, and acknowledge it if TWEA is set as its ninth clock
    /// begins. Returns whether it was acknowledged.
    async fn receive(&mut self) -> Result<bool, Stopped> {
        self.cx.regs(|regs| regs.shifting = true);
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.clock(None, false).await?);
        }
        self.until(self.fell + 1).await?;
        let acknowledge = self.cx.regs(|regs| regs.control & TWEA != 0);
        self.clock(Some(!acknowledge), false).await?;
        self.cx.regs(|regs| {
            regs.twdr = byte;
            regs.foreign = false;
            regs.shifting = false;
        });
        Ok(acknowledge)
    }

    /// A START from an idle bus.
    async fn start(&mut self) -> Result<(), Stopped> {
        if let Some(stopped) = self.cx.regs(|regs| regs.stopped_at) {
            self.until(stopped + self.low).await?;
        }
        if self.read(self.wires.scl_in) == Level::Low || self.read(self.wires.sda_in) == Level::Low
        {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "a START on a bus that another device holds low",
            });
        }
        self.sda(false);
        let at = self.cx.now();
        self.until(at + self.high).await?;
        self.pull_scl();
        Ok(())
    }

    async fn repeated_start(&mut self) -> Result<(), Stopped> {
        self.until(self.fell + 1).await?;
        self.sda(true);
        self.until(self.fell + self.low).await?;
        let high = self.scl_release().await?;
        self.until(high + self.high).await?;
        if self.read(self.wires.sda_in) == Level::Low {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "losing arbitration on the bus (TWI status 0x38)",
            });
        }
        self.sda(false);
        self.until(high + 2 * self.high).await?;
        self.pull_scl();
        Ok(())
    }

    async fn stop(&mut self) -> Result<(), Stopped> {
        self.until(self.fell + 1).await?;
        self.sda(false);
        self.until(self.fell + self.low).await?;
        let high = self.scl_release().await?;
        self.until(high + self.high).await?;
        self.sda(true);
        let now = self.cx.now();
        self.cx.regs(|regs| {
            regs.control &= !TWSTO;
            regs.stopped_at = Some(now);
        });
        Ok(())
    }

    /// Do `action`, and set TWINT with the status it ends in.
    async fn act(&mut self, action: Action) -> Result<(), Stopped> {
        let status = match action {
            Action::Start => {
                self.start().await?;
                status::START
            }
            Action::RepeatedStart => {
                self.repeated_start().await?;
                status::REPEATED_START
            }
            Action::Stop => {
                self.stop().await?;
                return Ok(());
            }
            Action::StopStart => {
                self.stop().await?;
                self.start().await?;
                status::START
            }
            Action::Address => {
                let address = self.cx.regs(|regs| regs.twdr);
                let acknowledged = self.send(address).await?;
                match (address & 1 != 0, acknowledged) {
                    (false, true) => status::MT_SLA_ACK,
                    (false, false) => status::MT_SLA_NACK,
                    (true, true) => status::MR_SLA_ACK,
                    (true, false) => status::MR_SLA_NACK,
                }
            }
            Action::Send => {
                let byte = self.cx.regs(|regs| regs.twdr);
                if self.send(byte).await? { status::MT_DATA_ACK } else { status::MT_DATA_NACK }
            }
            Action::Receive => {
                if self.receive().await? {
                    status::MR_DATA_ACK
                } else {
                    status::MR_DATA_NACK
                }
            }
        };
        let now = self.cx.now();
        self.cx.regs(|regs| regs.raise(status, now));
        Ok(())
    }
}

/// The slave's side of the bus, from another device's START to its STOP.
struct Slave<'a> {
    cx: &'a Cx<Regs>,
    wires: Wires,
    /// SCL and SDA.
    nets: (NetId, NetId),
    /// SCL and SDA as the slave last saw them, high or not.
    seen: (bool, bool),
    /// The cycle SCL last fell at.
    fell: u64,
}

impl<'a> Slave<'a> {
    /// The slave as SDA has fallen for a START, with SCL high.
    fn new(cx: &'a Cx<Regs>, wires: Wires, nets: (NetId, NetId)) -> Slave<'a> {
        Slave { cx, wires, nets, seen: (true, false), fell: cx.now() }
    }

    fn check(&self) -> Result<(), Stopped> {
        if self.cx.regs(|regs| regs.enabled() && !regs.aborted) { Ok(()) } else { Err(Stopped) }
    }

    /// Whether `input` reads high now: see [`read`].
    fn high(&self, input: InputId) -> bool {
        read(self.cx, input) != Level::Low
    }

    /// The next thing to happen on the bus.
    async fn event(&mut self) -> Result<Event, Stopped> {
        loop {
            let (scl, sda) = (self.high(self.wires.scl_in), self.high(self.wires.sda_in));
            let (was_scl, was_sda) = std::mem::replace(&mut self.seen, (scl, sda));
            if scl != was_scl {
                if scl {
                    return Ok(Event::Rise(sda));
                }
                self.fell = self.cx.now();
                return Ok(Event::Fall);
            }
            if scl && sda != was_sda {
                let condition = if sda { Condition::Stop } else { Condition::Start };
                return Ok(Event::Condition(condition));
            }
            let (scl, sda) = self.nets;
            first([self.cx.changed(scl), self.cx.changed(sda), self.cx.written()]).await;
            self.check()?;
        }
    }

    /// A START or STOP within a byte, which is a bus error.
    fn bus_error(&self) -> Stopped {
        self.cx.fault(PeripheralFault::Unmodelled {
            what: "a START or STOP within a byte, a bus error (TWI status 0x00)",
        });
        Stopped
    }

    async fn rise(&mut self) -> Result<bool, Stopped> {
        match self.event().await? {
            Event::Rise(bit) => Ok(bit),
            _ => Err(self.bus_error()),
        }
    }

    async fn fall(&mut self) -> Result<(), Stopped> {
        match self.event().await? {
            Event::Fall => Ok(()),
            _ => Err(self.bus_error()),
        }
    }

    /// Wait until `cycle`, unless TWEN is cleared first.
    async fn until(&self, cycle: u64) -> Result<(), Stopped> {
        while self.cx.now() < cycle {
            first([self.cx.until(cycle), self.cx.written()]).await;
            self.check()?;
        }
        Ok(())
    }

    /// Pull SDA low, or let it go, a cycle after SCL fell.
    async fn put(&self, high: bool) -> Result<(), Stopped> {
        self.until(self.fell + 1).await?;
        self.sda(high);
        Ok(())
    }

    fn sda(&self, high: bool) {
        self.cx.drive(self.wires.sda, if high { Drive::HighZ } else { Drive::Low });
    }

    fn scl(&self, high: bool) {
        self.cx.drive(self.wires.scl, if high { Drive::HighZ } else { Drive::Low });
    }

    /// Wait for TWINT to be cleared.
    async fn hold(&self) -> Result<(), Stopped> {
        while self.cx.regs(|regs| regs.twint) {
            self.cx.written().await;
            self.check()?;
        }
        Ok(())
    }

    /// The bits of a byte as SCL rises, with `out` on SDA. While TWINT is
    /// set, SCL is held low from its first fall. A START or STOP before the
    /// first bit's clock falls is in the byte's place.
    async fn byte(&mut self, out: Option<u8>) -> Result<Frame, Stopped> {
        let mut byte = 0;
        let mut bits = 0;
        let mut fell = false;
        loop {
            match self.event().await? {
                Event::Rise(bit) => {
                    if bits == 0 {
                        self.cx.regs(|regs| regs.shifting = true);
                    }
                    byte = byte << 1 | u8::from(bit);
                    bits += 1;
                    fell = false;
                    if bits == 8 {
                        return Ok(Frame::Byte(byte));
                    }
                }
                Event::Fall => {
                    fell = true;
                    if bits == 0 && self.cx.regs(|regs| regs.twint) {
                        self.scl(false);
                        self.hold().await?;
                        self.scl(true);
                    } else if let Some(out) = out {
                        self.put(out >> (7 - bits) & 1 != 0).await?;
                    }
                }
                Event::Condition(condition) if bits <= 1 && !fell => {
                    self.cx.regs(|regs| regs.shifting = false);
                    return Ok(Frame::Condition(condition));
                }
                Event::Condition(_) => return Err(self.bus_error()),
            }
        }
    }

    /// End a byte's ninth clock, as SCL has fallen: hold SCL low, set
    /// TWINT with `status` and `twdr`, and let SDA go.
    async fn byte_end(&self, twdr: u8, status: u8) -> Result<(), Stopped> {
        self.scl(false);
        let now = self.cx.now();
        self.cx.regs(|regs| {
            regs.twdr = twdr;
            regs.foreign = false;
            regs.woke = regs.asleep;
            regs.shifting = false;
            regs.raise(status, now);
        });
        self.put(true).await
    }

    /// Acknowledge a byte in its ninth clock, as it begins.
    async fn acknowledge(&mut self, acknowledge: bool) -> Result<(), Stopped> {
        self.put(!acknowledge).await?;
        self.rise().await?;
        self.fall().await
    }

    /// Follow a transfer that the TWI is not addressed in to its end.
    async fn follow(&mut self) -> Result<Condition, Stopped> {
        self.cx.regs(|regs| {
            regs.addressed = false;
            regs.foreign = true;
            regs.shifting = false;
        });
        loop {
            if let Event::Condition(condition) = self.event().await? {
                return Ok(condition);
            }
        }
    }

    /// Serve the bus from a START to a STOP.
    async fn serve(&mut self) -> Result<(), Stopped> {
        loop {
            let ended = match self.transfer().await {
                Err(Stopped) if self.cx.regs(|regs| std::mem::take(&mut regs.aborted)) => {
                    self.sda(true);
                    self.follow().await
                }
                ended => ended,
            };
            if ended? == Condition::Stop {
                break;
            }
        }
        let now = self.cx.now();
        self.cx.regs(|regs| regs.stopped_at = Some(now));
        Ok(())
    }

    /// Take what follows a START, up to the next START or STOP.
    async fn transfer(&mut self) -> Result<Condition, Stopped> {
        let address = match self.byte(None).await? {
            Frame::Byte(address) => address,
            Frame::Condition(condition) => return Ok(condition),
        };
        self.fall().await?;
        let matched =
            self.cx.access(|regs, bus| regs.answer(address).map_err(|fault| bus.fault(fault)).ok());
        match matched.ok_or(Stopped)? {
            None => self.follow().await,
            Some(Match::Own { read: true }) => self.transmit(address).await,
            Some(Match::Own { read: false }) => self.receive(address, false).await,
            Some(Match::General) => self.receive(address, true).await,
        }
    }

    /// Slave receiver mode, from the ninth clock of the address: table
    /// 22-4.
    async fn receive(&mut self, address: u8, general: bool) -> Result<Condition, Stopped> {
        use status::*;
        self.acknowledge(true).await?;
        let mut status = if general { SR_GCALL_ACK } else { SR_SLA_ACK };
        self.byte_end(address, status).await?;
        loop {
            self.hold().await?;
            self.scl(true);
            if matches!(status, SR_DATA_NACK | SR_GCALL_DATA_NACK) {
                return self.follow().await;
            }
            let byte = match self.byte(None).await? {
                Frame::Byte(byte) => byte,
                Frame::Condition(condition) => {
                    let now = self.cx.now();
                    self.cx.regs(|regs| {
                        regs.addressed = false;
                        regs.raise(SR_STOP, now);
                    });
                    return Ok(condition);
                }
            };
            self.fall().await?;
            let acknowledge = self.cx.regs(|regs| regs.control & TWEA != 0);
            self.acknowledge(acknowledge).await?;
            status = match (general, acknowledge) {
                (false, true) => SR_DATA_ACK,
                (false, false) => SR_DATA_NACK,
                (true, true) => SR_GCALL_DATA_ACK,
                (true, false) => SR_GCALL_DATA_NACK,
            };
            self.byte_end(byte, status).await?;
        }
    }

    /// Slave transmitter mode, from the ninth clock of the address: table
    /// 22-5.
    async fn transmit(&mut self, address: u8) -> Result<Condition, Stopped> {
        use status::*;
        self.acknowledge(true).await?;
        self.byte_end(address, ST_SLA_ACK).await?;
        loop {
            self.hold().await?;
            let byte = self.cx.access(|regs, bus| {
                if regs.woke {
                    bus.fault(PeripheralFault::Undefined {
                        what: "the TWI sending TWDR as a sleep mode left it",
                    });
                    return Err(Stopped);
                }
                regs.shifting = true;
                Ok(regs.twdr)
            })?;
            self.sda(byte & 0x80 != 0);
            self.until(self.cx.now() + 1).await?;
            self.scl(true);
            let Frame::Byte(seen) = self.byte(Some(byte)).await? else {
                return Err(self.bus_error());
            };
            self.fall().await?;
            let last = self.cx.regs(|regs| regs.control & TWEA == 0);
            self.put(true).await?;
            let acknowledged = !self.rise().await?;
            self.fall().await?;
            let status = match (acknowledged, last) {
                (false, _) => ST_DATA_NACK,
                (true, true) => ST_LAST_DATA,
                (true, false) => ST_DATA_ACK,
            };
            self.byte_end(seen, status).await?;
            if status != ST_DATA_ACK {
                self.hold().await?;
                self.scl(true);
                return self.follow().await;
            }
        }
    }
}

impl Regs {
    fn enabled(&self) -> bool {
        self.control & TWEN != 0
    }

    /// How long SCL is low and high in a period, in cycles of the CPU's clock:
    /// section 22.5.2 and table 22-7, and doc8008H section 15.6.2 for TWHS.
    fn period(&self) -> (u64, u64) {
        let prescaler = [1, 4, 16, 64][usize::from(self.twps)];
        let half = 8 + u64::from(self.twbr) * prescaler;
        if self.twhs == Some(true) { (half.div_ceil(2), half / 2) } else { (half, half) }
    }

    /// Whether the TWI can use the bus as master.
    fn master_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.twhs.is_some() && self.twbr < LEAST_TWBR {
            return Err(PeripheralFault::Undefined {
                what: "the TWI as a master with TWBR below 10",
            });
        }
        self.high_speed_check(cx)
    }

    /// Whether the TWI has the clock it needs for TWHS.
    fn high_speed_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.twhs == Some(true) && cx.shared::<Shared>().clkps != 1 {
            return Err(PeripheralFault::Undefined {
                what: "the TWI's high-speed mode with a system clock that is not divided by two \
                       (TWHSR TWHS, CLKPR)",
            });
        }
        Ok(())
    }

    fn raise(&mut self, status: u8, cycle: u64) {
        self.twint = true;
        self.loaded = None;
        self.status = status;
        self.raised_at = cycle;
    }

    /// What clearing TWINT in the status code it holds does, with `value`
    /// written to TWCR: tables 22-2 and 22-3.
    fn action(&self, value: u8) -> Result<Action, PeripheralFault> {
        use status::*;
        let start = value & TWSTA != 0;
        let stop = value & TWSTO != 0;
        let action = match (self.status, start, stop) {
            (START | REPEATED_START, false, false) => Some(Action::Address),
            (MT_SLA_ACK | MT_SLA_NACK | MT_DATA_ACK | MT_DATA_NACK, false, false) => {
                Some(Action::Send)
            }
            (MR_SLA_ACK | MR_DATA_ACK, false, false) => Some(Action::Receive),
            (
                MT_SLA_ACK | MT_SLA_NACK | MT_DATA_ACK | MT_DATA_NACK | MR_SLA_NACK | MR_DATA_NACK,
                start,
                stop,
            ) => match (start, stop) {
                (true, false) => Some(Action::RepeatedStart),
                (false, true) => Some(Action::Stop),
                (true, true) => Some(Action::StopStart),
                (false, false) => None,
            },
            _ => None,
        };
        action.ok_or(PeripheralFault::Unmodelled {
            what: "clearing TWINT with TWSTA and TWSTO as tables 22-2 and 22-3 do not list for \
                   the TWI's status",
        })
    }

    /// Whether SCL and SDA read high now, for watching the bus while the
    /// TWI waits.
    fn lines(&self, cx: &mut BusCx) -> (bool, bool) {
        let time = cx.time();
        let high = |input| cx.nets.reading_at(input, time) != Level::Low;
        (high(self.wires.scl_in), high(self.wires.sda_in))
    }

    /// Whether the TWI answers `address` as slave, as its ninth clock
    /// begins: section 22.5.4, and section 22.9.6 for TWAMR.
    fn answer(&mut self, address: u8) -> Result<Option<Match>, PeripheralFault> {
        if self.control & TWEA == 0 {
            return Ok(None);
        }
        let read = address & 1 != 0;
        let matched = if self.twar & 1 != 0 && address >> 1 == 0 {
            if read {
                return Err(PeripheralFault::Unmodelled {
                    what: "the general call address with the read bit, for the TWI as slave",
                });
            }
            Match::General
        } else if (address ^ self.twar) & !self.twamr & !1 == 0 {
            Match::Own { read }
        } else {
            return Ok(None);
        };
        if self.pending.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "the TWI addressed as slave while a START of its own waits for the bus",
            });
        }
        self.addressed = true;
        Ok(Some(matched))
    }

    /// What clearing TWINT in a slave mode does, with `value` written to
    /// TWCR: a START once the bus is free, or nothing on the bus (tables
    /// 22-4 and 22-5).
    fn slave_action(&self, value: u8) -> Result<Option<Action>, PeripheralFault> {
        use status::*;
        let start = value & TWSTA != 0;
        if value & TWSTO != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing TWINT with TWSTO in a slave mode, which tables 22-4 and 22-5 do \
                       not list",
            });
        }
        match self.status {
            SR_DATA_NACK | SR_GCALL_DATA_NACK | SR_STOP | ST_DATA_NACK | ST_LAST_DATA => {
                Ok(start.then_some(Action::Start))
            }
            // The tables have TWSTA as "X" here, and do not say what it does
            // later.
            _ if start => Err(PeripheralFault::Unmodelled {
                what: "clearing TWINT with TWSTA while the TWI is addressed as slave",
            }),
            _ => Ok(None),
        }
    }

    /// TWEN changed: take the pins, or give them back with the bus let go.
    fn switch(&mut self, cx: &mut BusCx) {
        let enabled = self.enabled();
        cx.drive(self.wires.enabled, if enabled { Drive::High } else { Drive::HighZ });
        cx.drive(self.wires.scl, Drive::HighZ);
        cx.drive(self.wires.sda, Drive::HighZ);
        if !enabled {
            self.pending = None;
            self.busy = false;
            self.shifting = false;
            self.addressed = false;
        }
    }

    // ---- registers ----

    fn twcr(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        self.control | bit(self.twint, TWINT) | bit(self.twwc, TWWC)
    }

    fn twsr(&self, cycle: u64) -> u8 {
        // Section 22.5.5: TWSR has the status "In the next clock cycle"
        // after TWINT is set.
        let status = if self.twint && cycle > self.raised_at { self.status } else { status::NONE };
        status | self.twps
    }

    fn twcr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let was = self.control;
        let asked = value & (TWSTA | TWSTO);
        if (self.busy || self.addressed && !self.twint) && asked & !was != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "writing TWSTA or TWSTO while the TWI is busy with the bus",
            });
        }
        self.control = value & CONTROL;
        if (was ^ value) & TWEN != 0 {
            self.switch(cx);
        }
        if !self.enabled() {
            return Ok(());
        }
        if self.twint && value & TWINT != 0 {
            self.setup_check(cx);
            self.pending = if self.status >= status::SR_SLA_ACK {
                self.slave_action(value)?
            } else {
                Some(self.action(value)?)
            };
            self.twint = false;
            self.status = status::NONE;
        } else if !self.twint
            && !self.busy
            && !self.addressed
            && self.pending.is_none()
            && value & TWSTA != 0
        {
            if self.status != status::NONE || value & TWSTO != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "TWSTA with TWSTO while the TWI is idle",
                });
            }
            self.pending = Some(Action::Start);
        }
        Ok(())
    }

    /// Report a slave transmitter's byte that TWDR has had for less than
    /// [`SETUP`] as TWINT is cleared, in a chip with the erratum.
    fn setup_check(&self, cx: &mut BusCx) {
        let sends = matches!(self.status, status::ST_SLA_ACK | status::ST_DATA_ACK);
        let is_late = self.loaded.is_some_and(|loaded| cx.time() < loaded + SETUP);
        if self.short_setup && sends && is_late {
            let (kind, time) = (FindingKind::Erratum, cx.time());
            let by = "the TWI as slave transmitter, with TWCR written within 1 µs of TWDR";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
    }

    fn twdr_write(&mut self, value: u8, cx: &BusCx) {
        // Section 22.9.2: TWWC "is set when attempting to write to the TWI
        // Data Register – TWDR when TWINT is low. This flag is cleared by
        // writing the TWDR Register when TWINT is high."
        if self.twint {
            self.twdr = value;
            self.loaded = Some(cx.time());
            (self.foreign, self.woke) = (false, false);
            self.twwc = false;
        } else {
            self.twwc = true;
        }
    }

    fn twdr_read(&self) -> Result<u8, PeripheralFault> {
        if self.shifting {
            return Err(PeripheralFault::Undefined {
                what: "reading TWDR while the TWI shifts a byte",
            });
        }
        if self.foreign {
            return Err(PeripheralFault::Undefined {
                what: "reading TWDR after another device's transfer, which may have passed \
                       through it",
            });
        }
        if self.woke {
            return Err(PeripheralFault::Undefined {
                what: "reading TWDR after the TWI woke the chip",
            });
        }
        Ok(self.twdr)
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.twint && self.control & TWIE != 0 && self.raised_at < cycle;
        u64::from(requested) << self.vector
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = match self.layout.model(addr as u16) {
            TWBR => self.twbr,
            TWSR => self.twsr(cx.cycle),
            TWAR => self.twar,
            TWDR => self.twdr_read()?,
            TWCR => self.twcr(),
            TWAMR => self.twamr,
            TWHSR => u8::from(self.twhs == Some(true)),
            _ => unreachable!("not a TWI register: {addr:#x}"),
        };
        Ok(u32::from(value))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = value as u8;
        match self.layout.model(addr as u16) {
            TWBR => self.twbr = value,
            // The status bits are read-only, and bit 2 reads as 0.
            TWSR => self.twps = value & TWPS,
            TWAR => self.twar = value,
            TWDR => self.twdr_write(value, cx),
            TWCR => self.twcr_write(value, cx)?,
            // Bit 0 reads as 0.
            TWAMR => self.twamr = value & !1,
            TWHSR => self.twhs = Some(value & TWHS != 0),
            _ => unreachable!("not a TWI register: {addr:#x}"),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    /// Entering the handler leaves TWINT set (section 22.9.2).
    fn acknowledge(&mut self, _: u32, _: &mut BusCx) -> bool {
        false
    }

    /// See the module's "In the sleep modes other than idle".
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.asleep = sleep::stops_io(mode);
        if !self.enabled() {
            return Ok(false);
        }
        if self.busy {
            if self.asleep {
                cx.report(Finding::clock_stopped(cx.time(), "the TWI as a master at work"));
            }
            if let Some(domain) = cx.shared::<Shared>().twi_clock {
                cx.gate(domain, !self.asleep);
            }
            return Ok(false);
        }
        let receiving = self.shifting || self.addressed && !self.twint;
        let what = match (self.asleep, receiving) {
            (true, _) if receiving || self.pending.is_some() => {
                "a sleep mode that stops clkI/O with the TWI at work"
            }
            (true, _) if self.addressed => {
                "a sleep mode that stops clkI/O with the TWI addressed as slave"
            }
            (false, true) if self.wake_aborts => {
                self.aborted = true;
                return Ok(true);
            }
            (false, true) => "another interrupt waking the chip while the TWI receives an address",
            _ => return Ok(false),
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// See `power.rs`.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == power::STOP && self.enabled() {
            return Err(PeripheralFault::Unmodelled {
                what: "stopping the clock of the TWI while it is enabled (PRR PRTWI, TWCR TWEN)",
            });
        }
        Ok(())
    }
}
