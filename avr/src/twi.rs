//! The 2-wire serial interface (TWI) of the megaAVR chips, as master.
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
//! # Transfers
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
//! TWINT requests the TWI interrupt while TWIE is set, from the cycle after
//! it rises. Entering the handler does not clear it (section 22.9.2).
//! Clearing TWEN releases both lines, and ends whatever the TWI was doing.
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
// TODO: measure on hardware how the period splits into SCL's low and high
// times, when SDA changes after SCL falls, when the master reads SDA, and
// the hold and set-up times of START, repeated START and STOP. An even split
// at 400 kHz gives a low time of 1.25 µs, under Fast-mode's 1.3 µs.
//!
//! Lines that float, or are at a level nobody knows, when the master reads
//! them, are a finding: the bus needs pull-ups, inside the AVR or outside
//! (section 22.5.1).
//!
//! # Not modelled
//!
//! These fault: slave mode, and so a START by another device while TWEN is
//! set, losing arbitration (status 0x38), bus errors (status 0x00), what the
//! tables do not list, such as TWSTA with TWINT cleared in master receiver
//! mode before the last byte, writing TWSTA or TWSTO while the TWI is busy
//! with the bus, and reading TWDR while a byte is shifted, which section
//! 22.9.4 does not define.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::layout::{Layout, ModelledRegister};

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

/// The status codes of tables 22-2, 22-3 and 22-6.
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
    pub const NONE: u8 = 0xF8;
}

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

/// TWEN was cleared, which ends what the TWI was doing.
struct Stopped;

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
    /// The cycle of the TWI's last STOP.
    stopped_at: Option<u64>,
}

pub type Twi = Async<Regs>;

/// The TWI with its registers where `layout` has them, requesting `vector`,
/// on `wires`.
pub fn placed(wires: Wires, layout: Layout, vector: u32) -> Twi {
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
        stopped_at: None,
    };
    Async::new(regs, behaviour)
}

async fn behaviour(cx: Cx<Regs>) {
    let wires = cx.regs(|regs| regs.wires);
    let (scl, sda) =
        cx.nets(|nets, _| (nets.input_net(wires.scl_in), nets.input_net(wires.sda_in)));
    loop {
        if !cx.regs(|regs| regs.enabled()) {
            cx.written().await;
            continue;
        }
        if let Some(action) = cx.regs(|regs| regs.pending.take()) {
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
        first([cx.written(), cx.changed(scl), cx.changed(sda)]).await;
        cx.access(|regs, bus| {
            if let Err(fault) = regs.watch(bus) {
                bus.fault(fault);
            }
        });
    }
}

/// The master's side of the bus, while it acts.
struct Master<'a> {
    cx: &'a Cx<Regs>,
    wires: Wires,
    scl: NetId,
    /// Half of SCL's period, in cycles.
    half: u64,
    /// The cycle SCL fell at, or TWINT was cleared at, while the master
    /// holds it low.
    fell: u64,
}

impl<'a> Master<'a> {
    fn new(cx: &'a Cx<Regs>, wires: Wires, scl: NetId) -> Master<'a> {
        let half = cx.regs(|regs| regs.half_period());
        Master { cx, wires, scl, half, fell: cx.now() }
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
    async fn release_scl(&self) -> Result<u64, Stopped> {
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

    /// What `input` reads now. A line that floats, or is at a level nobody
    /// knows, is a finding, and counts as high.
    fn read(&self, input: InputId) -> Level {
        let (level, net, time) = self.cx.nets(|nets, clock| {
            let time = clock.time_of_edge(self.cx.now());
            (nets.reading_at(input, time), nets.input_net(input), time)
        });
        if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
            self.cx.report(finding);
        }
        level
    }

    /// One clock with SDA at `out`, or let go for `None`: SDA set a cycle
    /// after SCL fell, SCL let go a half after it fell, and pulled low a
    /// half after it read high. Returns SDA as the master read it. With
    /// `arbitration`, SDA low where the master let it go is losing
    /// arbitration.
    async fn clock(&mut self, out: Option<bool>, arbitration: bool) -> Result<bool, Stopped> {
        self.until(self.fell + 1).await?;
        self.sda(out.unwrap_or(true));
        self.until(self.fell + self.half).await?;
        let high = self.release_scl().await?;
        let bit = self.read(self.wires.sda_in) != Level::Low;
        if arbitration && out == Some(true) && !bit {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "losing arbitration on the bus (TWI status 0x38)",
            });
        }
        self.until(high + self.half).await?;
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
            regs.shifting = false;
        });
        Ok(acknowledge)
    }

    /// A START from an idle bus.
    async fn start(&mut self) -> Result<(), Stopped> {
        if let Some(stopped) = self.cx.regs(|regs| regs.stopped_at) {
            self.until(stopped + self.half).await?;
        }
        if self.read(self.wires.scl_in) == Level::Low || self.read(self.wires.sda_in) == Level::Low
        {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "a START on a bus that another device holds low",
            });
        }
        self.sda(false);
        let at = self.cx.now();
        self.until(at + self.half).await?;
        self.pull_scl();
        Ok(())
    }

    async fn repeated_start(&mut self) -> Result<(), Stopped> {
        self.until(self.fell + 1).await?;
        self.sda(true);
        self.until(self.fell + self.half).await?;
        let high = self.release_scl().await?;
        self.until(high + self.half).await?;
        if self.read(self.wires.sda_in) == Level::Low {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "losing arbitration on the bus (TWI status 0x38)",
            });
        }
        self.sda(false);
        self.until(high + 2 * self.half).await?;
        self.pull_scl();
        Ok(())
    }

    async fn stop(&mut self) -> Result<(), Stopped> {
        self.until(self.fell + 1).await?;
        self.sda(false);
        self.until(self.fell + self.half).await?;
        let high = self.release_scl().await?;
        self.until(high + self.half).await?;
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

impl Regs {
    fn enabled(&self) -> bool {
        self.control & TWEN != 0
    }

    /// Half of SCL's period, in cycles of the CPU's clock: section 22.5.2
    /// and table 22-7.
    fn half_period(&self) -> u64 {
        let prescaler = [1, 4, 16, 64][usize::from(self.twps)];
        8 + u64::from(self.twbr) * prescaler
    }

    fn raise(&mut self, status: u8, cycle: u64) {
        self.twint = true;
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

    /// Look at the bus while the TWI waits: another device's START is slave
    /// mode, or another master's, neither of which is modelled.
    fn watch(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let time = cx.time();
        let scl = cx.nets.reading_at(self.wires.scl_in, time);
        let sda_net = cx.nets.input_net(self.wires.sda_in);
        let falling = cx
            .nets
            .history(sda_net)
            .last()
            .is_some_and(|&(changed, level)| changed == time && level == Level::Low);
        let ours = self.twint || self.busy;
        if !ours && scl == Level::High && falling {
            return Err(PeripheralFault::Unmodelled {
                what: "another device's START on the bus, for the TWI as slave or another master",
            });
        }
        Ok(())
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

    fn write_twcr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let was = self.control;
        let asked = value & (TWSTA | TWSTO);
        if self.busy && asked & !was != 0 {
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
            self.pending = Some(self.action(value)?);
            self.twint = false;
            self.status = status::NONE;
        } else if !self.twint && !self.busy && self.pending.is_none() && value & TWSTA != 0 {
            if self.status != status::NONE || value & TWSTO != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "TWSTA with TWSTO while the TWI is idle",
                });
            }
            self.pending = Some(Action::Start);
        }
        Ok(())
    }

    fn write_twdr(&mut self, value: u8) {
        // Section 22.9.2: TWWC "is set when attempting to write to the TWI
        // Data Register – TWDR when TWINT is low. This flag is cleared by
        // writing the TWDR Register when TWINT is high."
        if self.twint {
            self.twdr = value;
            self.twwc = false;
        } else {
            self.twwc = true;
        }
    }

    fn read_twdr(&self) -> Result<u8, PeripheralFault> {
        if self.shifting {
            return Err(PeripheralFault::Undefined {
                what: "reading TWDR while the TWI shifts a byte",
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
            TWDR => self.read_twdr()?,
            TWCR => self.twcr(),
            TWAMR => self.twamr,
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
            TWDR => self.write_twdr(value),
            TWCR => self.write_twcr(value, cx)?,
            // Bit 0 reads as 0.
            TWAMR => self.twamr = value & !1,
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
}
