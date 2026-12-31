//! The two-wire interface (TWI) of the ATtiny441 and 841, which is a slave
//! only.
//!
//! Doc8495H chapter 20 gives it, and the sections cited are its. The
//! ATtiny828's and 1634's are the same but for TWHNM, which they do not have
//! (doc8371A chapter 16, doc8303H chapter 14). It has nothing of the megaAVR
//! chips' TWI (`twi.rs`) but the bus.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`]. While TWEN is set the TWI has SCL and SDA, which it pulls low
//! or lets go (table 10-4), and the port's pull-ups still follow PUEx. TWHNM
//! selects the thresholds of its inputs (table 25-10).
//!
//! # Operation
//!
//! After a START the slave takes the address byte. If it is the slave's, the
//! slave sets TWASIF, with TWAS set and the direction in TWDIR, and holds SCL
//! low, before the acknowledge. The address is TWSA's, where TWSAM does not
//! mask it, or that of TWSAM too with TWAE, or 0, the general call, with bit 0
//! of TWSA, or any with TWPME (sections 20.5.1, 20.5.4 and 20.5.5). For any
//! other it waits for the next START.
//!
//! A byte that it receives sets TWDIF and holds SCL likewise before the
//! acknowledge. As transmitter, it holds SCL with TWDIF set as it needs the
//! first byte, and after the master's acknowledge of each, which TWRA has: see
//! figure 20-11.
//!
//! The firmware answers with a command in TWSCRB. It clears the flags, lets SCL
//! go and does what table 20-2 gives, which begins with the acknowledge of TWAA
//! if one is due. Writing a one to the flag that is set is the same as the
//! command 11: the acknowledge "is also executed" (section 20.5.2), and the
//! flag no longer holds SCL. In smart mode, TWSME, reading TWSD does it.
//!
//! After an address that is not acknowledged, a byte sent that the master did
//! not acknowledge and the command 10, the slave waits for a START (figure
//! 20-11, S1).
//!
//! A STOP sets TWASIF with TWAS clear if TWSIE is set. So the description of
//! TWSIE has it, while that of TWASIF names TWASIE for the same: the model
//! takes the former, as it defines the bit. The flag is only set if the "system
//! clock is faster than the minimum bus free time between STOP and START"
//! (section 20.5.3), which is tBUF of table 25-10, and so not in a sleep mode
//! other than idle.
//!
//! A START or STOP that does not follow a multiple of nine bits, or a STOP
//! right after a START, sets TWBE (sections 20.4.1 and 20.5.3). The slave goes
//! on as after any other.
//!
//! # TWSD
//!
//! It "can only be accessed when the SCL line is held low by the slave, i.e.
//! when TWCH is set" (section 20.5.6), and faults at any other time.
//!
//! The section ends with "Accessing TWSD will clear the slave interrupt flags
//! and the TWCH bit". Without smart mode that contradicts tables 20-1 and 20-2,
//! by which the command after the access acts by the flags. The model has the
//! access clear them only in smart mode. There a write of a byte to send clears
//! TWDIF, and so sends it.
//!
//! # Sleep
//!
//! The slave works in every sleep mode (section 20.2). In those other than idle
//! only an address match wakes the chip (table 7-1, note 2), so TWDIF requests
//! no interrupt.
//!
//! # Timing
//!
//! The slave changes SDA a cycle after SCL falls, and lets SCL go a cycle after
//! it has set SDA for an answer. It holds SCL from the fall that ends the bit
//! before. If a STOP has set TWASIF, that is SCL's next fall, as a slave
//! stretches the clock "after it detects a low level on the line" (section
//! 20.3.7).
// TODO: measure on hardware when SDA changes after SCL falls, with TWSHE and
// without, and when SCL is let go after an answer. The datasheet gives TWSHE's
// hold time no value, so that the model has none for it: tHD;DAT of table 25-10
// is from 0 to 0.9 us.
//!
//! # Lines at an unclear level
//!
//! Lines that float, or are between the thresholds, when the slave reads them
//! in a transfer, are a finding.
//!
//! # Not modelled
//!
//! These fault: a collision (TWC), what the datasheet leaves open, such as a
//! command with no flag set or the reserved command 01, a command in smart mode
//! while an acknowledge is due, which table 20-1 leaves to the reading of TWSD,
//! the general call address with the read bit, and clearing TWEN while the
//! slave holds SCL. The input filter is not modelled.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId, Threshold, Thresholds};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::layout::{Layout, ModelledRegister};
use crate::{power, sleep, ulp_erratum};

#[cfg(test)]
mod tests;

// Data-space addresses, as on the ATtiny841 (section 20.5).
const TWSD: u16 = 0xA0;
const TWSAM: u16 = 0xA1;
const TWSA: u16 = 0xA2;
const TWSSRA: u16 = 0xA3;
const TWSCRB: u16 = 0xA4;
const TWSCRA: u16 = 0xA5;

/// The registers the model implements, with their values after reset (section
/// 20.5).
pub const REGISTERS: [ModelledRegister; 6] = [
    ModelledRegister { name: "TWSD", bytes: &[TWSD], reset: Some(0) },
    ModelledRegister { name: "TWSAM", bytes: &[TWSAM], reset: Some(0) },
    ModelledRegister { name: "TWSA", bytes: &[TWSA], reset: Some(0) },
    ModelledRegister { name: "TWSSRA", bytes: &[TWSSRA], reset: Some(0) },
    ModelledRegister { name: "TWSCRB", bytes: &[TWSCRB], reset: Some(0) },
    ModelledRegister { name: "TWSCRA", bytes: &[TWSCRA], reset: Some(0) },
];

// TWSCRA's bits, section 20.5.1. Bit 6 is reserved, and reads as 0.
const TWSHE: u8 = 1 << 7;
const TWDIE: u8 = 1 << 5;
const TWASIE: u8 = 1 << 4;
const TWEN: u8 = 1 << 3;
const TWSIE: u8 = 1 << 2;
const TWPME: u8 = 1 << 1;
const TWSME: u8 = 1;
const CONTROL: u8 = TWSHE | TWDIE | TWASIE | TWEN | TWSIE | TWPME | TWSME;

// TWSCRB's, section 20.5.2. Bits 7 to 4 are reserved, and TWCMD reads as 0.
const TWHNM: u8 = 1 << 3;
const TWAA: u8 = 1 << 2;
const TWCMD: u8 = 0b11;

// TWSSRA's, section 20.5.3.
const TWDIF: u8 = 1 << 7;
const TWASIF: u8 = 1 << 6;
const TWCH: u8 = 1 << 5;
const TWRA: u8 = 1 << 4;
const TWBE: u8 = 1 << 2;
const TWDIR: u8 = 1 << 1;
const TWAS: u8 = 1;

/// TWSA0, which has the slave answer the general call.
const GENERAL_CALL: u8 = 1;
/// TWAE of TWSAM.
const TWAE: u8 = 1;

/// tBUF, the least bus free time between a STOP and a START, table 25-10.
const BUS_FREE: Time = Time::from_ns(1_300);

/// VIL and VIH of SCL and SDA in table 25-10, without TWHNM and with it.
pub const THRESHOLDS: [Thresholds; 2] = [
    Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) },
    Thresholds { low: Threshold::of_supply(0.4), high: Threshold::of_supply(0.5) },
];

/// What the TWI reports itself as, in findings.
const BY: &str = "the TWI";

/// The TWI's drivers on the nets that its pins follow, and the inputs that read
/// the pins.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// High while TWEN is set: the pins are the TWI's.
    pub enabled: DriverId,
    /// Low to pull SCL low, and not driven to let it go.
    pub scl: DriverId,
    /// Low to pull SDA low, and not driven to let it go.
    pub sda: DriverId,
    /// The inputs of SCL, at each of [`THRESHOLDS`].
    pub scl_in: [InputId; 2],
    /// The inputs of SDA, likewise.
    pub sda_in: [InputId; 2],
}

/// How the firmware answered a flag that holds SCL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Answer {
    /// Whether to pull SDA low for the acknowledge, if one is due.
    acknowledge: bool,
    /// Whether to wait for the next START: the command 10.
    complete: bool,
}

/// What ends the slave's part in a transfer.
enum End {
    /// A START, or a repeated one.
    Start,
    Stop,
    /// TWEN was cleared, or the slave faulted.
    Stopped,
}

/// SCL rising, with SDA then, or falling.
enum Edge {
    Rise(bool),
    Fall,
}

/// The TWI's registers and state.
#[derive(Clone, Debug)]
pub struct Regs {
    wires: Wires,
    layout: Layout,
    vector: u32,
    /// Whether TWSCRB has TWHNM.
    has_twhnm: bool,
    /// TWSCRA.
    control: u8,
    /// TWHNM and TWAA of TWSCRB.
    action: u8,
    /// TWDIF, TWASIF, TWRA, TWBE, TWDIR and TWAS of TWSSRA.
    status: u8,
    twsa: u8,
    twsam: u8,
    twsd: u8,
    /// The cycle at which TWDIF or TWASIF last rose.
    raised_at: u64,
    /// The answer to the last flag, once there is one.
    answer: Option<Answer>,
    /// Whether the chip is in a sleep mode other than idle.
    asleep: bool,
}

pub type TwiSlave = Async<Regs>;

/// The TWI with its registers where `layout` has them, requesting `vector`, on
/// `wires`. TWSCRB has TWHNM if `has_twhnm`: the ATtiny828 has a reserved bit
/// in its place (doc8371A section 19.5.2).
pub fn placed(wires: Wires, layout: Layout, vector: u32, has_twhnm: bool) -> TwiSlave {
    let regs = Regs {
        wires,
        layout,
        vector,
        has_twhnm,
        control: 0,
        action: 0,
        status: 0,
        twsa: 0,
        twsam: 0,
        twsd: 0,
        raised_at: 0,
        answer: None,
        asleep: false,
    };
    Async::new(regs, behaviour)
}

async fn behaviour(cx: Cx<Regs>) {
    let wires = cx.regs(|regs| regs.wires);
    loop {
        while !cx.regs(|regs| regs.enabled()) {
            cx.written().await;
        }
        Slave::new(&cx, wires).serve().await;
    }
}

/// The slave's side of the bus while TWEN is set.
struct Slave<'a> {
    cx: &'a Cx<Regs>,
    wires: Wires,
    /// SCL and SDA.
    nets: (NetId, NetId),
    /// SCL and SDA as the slave last saw them.
    seen: (Level, Level),
    /// How often SCL has risen since the last START, if the slave saw one.
    bits: Option<u64>,
    /// The cycle SCL last fell at.
    fell: u64,
}

impl<'a> Slave<'a> {
    fn new(cx: &'a Cx<Regs>, wires: Wires) -> Slave<'a> {
        let (nets, seen) = cx.nets(|nets, clock| {
            let time = clock.time_of_edge(cx.now());
            let level = |[input, _]: [InputId; 2]| nets.reading_at(input, time);
            let net = |[input, _]: [InputId; 2]| nets.input_net(input);
            ((net(wires.scl_in), net(wires.sda_in)), (level(wires.scl_in), level(wires.sda_in)))
        });
        Slave { cx, wires, nets, seen, bits: None, fell: cx.now() }
    }

    /// Serve the bus until TWEN is cleared.
    async fn serve(&mut self) {
        let mut started = false;
        loop {
            let ended = if started { self.transfer().await } else { Ok(()) };
            // Once its part is over, the slave waits for the next START.
            let end = match ended {
                Ok(()) => self.ended().await,
                Err(end) => end,
            };
            match end {
                End::Start => started = true,
                End::Stop => started = false,
                End::Stopped => return,
            }
        }
    }

    /// Follow the bus to the next START or STOP.
    async fn ended(&mut self) -> End {
        loop {
            if let Err(end) = self.edge().await {
                return end;
            }
        }
    }

    fn check(&self) -> Result<(), End> {
        if self.cx.regs(|regs| regs.enabled()) { Ok(()) } else { Err(End::Stopped) }
    }

    /// What the line of `inputs` reads now, which was `seen`. That it has begun
    /// to float, or to be at a level nobody knows, is a finding.
    fn level(&self, inputs: [InputId; 2], seen: Level) -> Level {
        let input = inputs[usize::from(self.cx.regs(|regs| regs.action & TWHNM != 0))];
        let (level, net, time) = self.cx.nets(|nets, clock| {
            let time = clock.time_of_edge(self.cx.now());
            (nets.reading_at(input, time), nets.input_net(input), time)
        });
        let finding = Finding::unclear_input(level, net, time, BY);
        if let Some(finding) = finding.filter(|_| level != seen) {
            self.cx.report(finding);
        }
        level
    }

    /// The next edge of SCL, unless a START or STOP comes first. A line at an
    /// unclear level counts as high.
    async fn edge(&mut self) -> Result<Edge, End> {
        loop {
            let (was_scl, was_sda) = self.seen;
            let scl = self.level(self.wires.scl_in, was_scl);
            let sda = self.level(self.wires.sda_in, was_sda);
            self.seen = (scl, sda);
            let [was_scl, was_sda, scl, sda] =
                [was_scl, was_sda, scl, sda].map(|level| level != Level::Low);
            if scl != was_scl {
                self.cx.access(|_, bus| ulp_erratum::check(self.nets.0, bus));
                if scl {
                    self.bits = self.bits.map(|bits| bits + 1);
                    return Ok(Edge::Rise(sda));
                }
                self.fell = self.cx.now();
                return Ok(Edge::Fall);
            }
            if scl && sda != was_sda {
                return Err(self.condition(sda));
            }
            let (scl, sda) = self.nets;
            first([self.cx.changed(scl), self.cx.changed(sda), self.cx.written()]).await;
            self.check()?;
        }
    }

    /// A STOP, or a START.
    ///
    /// SCL has risen for it, except for a STOP right after a START, so that
    /// there is a bit more than the bytes and their acknowledges have.
    fn condition(&mut self, stop: bool) -> End {
        let is_error = self.bits.is_some_and(|bits| bits % 9 != 1);
        self.bits = (!stop).then_some(0);
        let now = self.cx.now();
        let cycle = self.cx.nets(|_, clock| clock.longest_cycle(now, now + 1));
        self.cx.regs(|regs| {
            regs.status |= if is_error { TWBE } else { 0 };
            if stop && regs.control & TWSIE != 0 && !regs.asleep && cycle < BUS_FREE {
                regs.status &= !TWAS;
                regs.raise(TWASIF, now);
            }
        });
        if stop { End::Stop } else { End::Start }
    }

    async fn rise(&mut self) -> Result<bool, End> {
        loop {
            if let Edge::Rise(bit) = self.edge().await? {
                return Ok(bit);
            }
        }
    }

    async fn fall(&mut self) -> Result<(), End> {
        while !matches!(self.edge().await?, Edge::Fall) {}
        Ok(())
    }

    /// Wait until `cycle`, unless TWEN is cleared first.
    async fn until(&self, cycle: u64) -> Result<(), End> {
        while self.cx.now() < cycle {
            first([self.cx.until(cycle), self.cx.written()]).await;
            self.check()?;
        }
        Ok(())
    }

    fn sda(&self, high: bool) {
        self.cx.drive(self.wires.sda, if high { Drive::HighZ } else { Drive::Low });
    }

    fn scl(&self, high: bool) {
        self.cx.drive(self.wires.scl, if high { Drive::HighZ } else { Drive::Low });
    }

    /// Let SDA be `high`, a cycle after SCL fell.
    async fn put(&self, high: bool) -> Result<(), End> {
        self.until(self.fell + 1).await?;
        self.sda(high);
        Ok(())
    }

    /// One clock with SDA let go or pulled low since SCL was. Returns SDA as
    /// SCL rose.
    async fn clock(&mut self, high: bool) -> Result<bool, End> {
        let bit = self.rise().await?;
        if high && !bit {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "a collision, SDA held low where the TWI sends a one or does not \
                       acknowledge (TWSSRA TWC)",
            });
            return Err(End::Stopped);
        }
        self.fall().await?;
        Ok(bit)
    }

    /// Hold SCL low, which has fallen, while a flag is set. Returns the answer.
    async fn hold(&self) -> Result<Answer, End> {
        self.scl(false);
        self.put(true).await?;
        loop {
            if let Some(answer) = self.cx.regs(|regs| regs.answer.take()) {
                return Ok(answer);
            }
            // Reading TWSD in smart mode is an answer, but not a write.
            if self.cx.regs(|regs| regs.control & TWSME != 0) {
                first([self.cx.written(), self.cx.clocks(1)]).await;
            } else {
                self.cx.written().await;
            }
            self.check()?;
        }
    }

    /// Set `flag` as SCL has fallen, and wait for the answer to it.
    async fn ask(&self, flag: u8) -> Result<Answer, End> {
        let now = self.cx.now();
        self.cx.regs(|regs| regs.raise(flag, now));
        self.hold().await
    }

    /// Let SCL go with SDA at `high`, which it is set to a cycle before.
    async fn release(&self, high: bool) -> Result<(), End> {
        self.sda(high);
        self.until(self.cx.now() + 1).await?;
        self.scl(true);
        Ok(())
    }

    /// A byte from the master, up to the fall that ends its eighth bit.
    async fn byte(&mut self) -> Result<u8, End> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.rise().await?);
            self.fall().await?;
        }
        Ok(byte)
    }

    /// The ninth clock of a byte from the master, by `answer`.
    async fn acknowledge(&mut self, answer: Answer) -> Result<(), End> {
        self.release(!answer.acknowledge).await?;
        self.clock(!answer.acknowledge).await?;
        Ok(())
    }

    /// Take what follows a START. The slave has no more part in the transfer
    /// once this returns.
    async fn transfer(&mut self) -> Result<(), End> {
        self.fall().await?;
        // From a STOP, which TWASIF may still tell of.
        if self.cx.regs(|regs| regs.is_holding()) {
            self.hold().await?;
            self.scl(true);
        }
        self.cx.regs(|regs| regs.answer = None);
        let address = self.byte().await?;
        let matched = self
            .cx
            .access(|regs, bus| regs.address_match(address).map_err(|fault| bus.fault(fault)));
        if !matched.map_err(|()| End::Stopped)? {
            return Ok(());
        }
        let answer = self.ask(TWASIF).await?;
        self.acknowledge(answer).await?;
        if !answer.acknowledge || answer.complete {
            self.put(true).await
        } else if address & 1 != 0 {
            self.transmit().await
        } else {
            self.receive().await
        }
    }

    /// A master write, from the fall that ends the address's acknowledge.
    async fn receive(&mut self) -> Result<(), End> {
        loop {
            self.put(true).await?;
            let byte = self.byte().await?;
            self.cx.regs(|regs| regs.twsd = byte);
            let answer = self.ask(TWDIF).await?;
            self.acknowledge(answer).await?;
            if answer.complete {
                return self.put(true).await;
            }
        }
    }

    /// A master read, from the fall that ends the address's acknowledge.
    async fn transmit(&mut self) -> Result<(), End> {
        let mut acknowledged = true;
        loop {
            let answer = self.ask(TWDIF).await?;
            if answer.complete || !acknowledged {
                self.scl(true);
                return Ok(());
            }
            let byte = self.cx.regs(|regs| regs.twsd);
            let bit = |bit: u8| byte << bit & 0x80 != 0;
            self.release(bit(0)).await?;
            for next in 1..=8 {
                self.clock(bit(next - 1)).await?;
                self.put(next == 8 || bit(next)).await?;
            }
            acknowledged = !self.rise().await?;
            self.fall().await?;
            self.cx.regs(|regs| {
                regs.status = regs.status & !TWRA | if acknowledged { 0 } else { TWRA };
            });
        }
    }
}

impl Regs {
    fn enabled(&self) -> bool {
        self.control & TWEN != 0
    }

    /// Whether a flag is set that holds SCL low, TWCH.
    fn is_holding(&self) -> bool {
        self.status & (TWDIF | TWASIF) != 0
    }

    fn raise(&mut self, flag: u8, cycle: u64) {
        self.status |= flag;
        self.raised_at = cycle;
        self.answer = None;
    }

    /// Whether `address` with its direction is the slave's, sections 20.5.1,
    /// 20.5.4 and 20.5.5. If so TWSD, TWDIR and TWAS have it.
    fn address_match(&mut self, address: u8) -> Result<bool, PeripheralFault> {
        let (mask, second) =
            if self.twsam & TWAE != 0 { (0, Some(self.twsam)) } else { (self.twsam, None) };
        let is = |own: u8, mask: u8| (address ^ own) & !mask & !1 == 0;
        let is_own = is(self.twsa, mask) || second.is_some_and(|own| is(own, 0));
        let is_general = self.twsa & GENERAL_CALL != 0 && address >> 1 == 0;
        if !(is_own || is_general || self.control & TWPME != 0) {
            return Ok(false);
        }
        if is_general && address & 1 != 0 {
            return Err(PeripheralFault::Undefined {
                what: "the general call address with the read bit, for the TWI",
            });
        }
        self.twsd = address;
        self.status &= !TWDIR;
        self.status |= TWAS | if address & 1 != 0 { TWDIR } else { 0 };
        Ok(true)
    }

    /// Whether an acknowledge of the slave's is due: for an address, or a byte
    /// from the master.
    fn is_acknowledge_due(&self) -> bool {
        self.status & TWASIF != 0 && self.status & TWAS != 0
            || self.status & TWDIF != 0 && self.status & TWDIR == 0
    }

    /// Answer the flag that is set, which clears it: table 20-2. The command 10
    /// has no acknowledge action for a master read, so that its address is not
    /// acknowledged.
    fn answer(&mut self, complete: bool) {
        let acknowledge = self.is_acknowledge_due()
            && self.action & TWAA == 0
            && !(complete && self.status & TWDIR != 0);
        self.answer = Some(Answer { acknowledge, complete });
        self.status &= !(TWDIF | TWASIF);
    }

    /// TWEN changed: take the pins, or give them back with the bus let go.
    fn switch(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let enabled = self.enabled();
        if !enabled && self.is_holding() {
            return Err(PeripheralFault::Undefined {
                what: "disabling the TWI while it holds SCL low (TWSCRA TWEN, TWSSRA TWCH)",
            });
        }
        cx.drive(self.wires.enabled, if enabled { Drive::High } else { Drive::HighZ });
        cx.drive(self.wires.scl, Drive::HighZ);
        cx.drive(self.wires.sda, Drive::HighZ);
        self.answer = None;
        Ok(())
    }

    fn command_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & TWHNM != 0 && !self.has_twhnm {
            return Err(PeripheralFault::Undefined {
                what: "a write of the reserved bit 3 of TWSCRB, which other chips have as TWHNM",
            });
        }
        self.action = value & (TWHNM | TWAA);
        let what = match value & TWCMD {
            0b00 => return Ok(()),
            0b01 => "the reserved command 01 to the TWI (TWSCRB TWCMD)",
            _ if !self.is_holding() => {
                "a command to the TWI with neither TWDIF nor TWASIF set (TWSCRB TWCMD)"
            }
            _ if self.control & TWSME != 0 && self.is_acknowledge_due() => {
                "a command to the TWI in smart mode for a byte it has not acknowledged (TWSCRB \
                 TWCMD, TWSCRA TWSME)"
            }
            command => {
                self.answer(command == 0b10);
                return Ok(());
            }
        };
        Err(PeripheralFault::Undefined { what })
    }

    fn status_write(&mut self, value: u8) {
        self.status &= !(value & TWBE);
        if value & self.status & (TWDIF | TWASIF) != 0 {
            self.answer(false);
        }
    }

    /// An access to TWSD, which only the reading of a byte that the slave is to
    /// acknowledge, or the writing of one to send, is described for in smart
    /// mode.
    fn data_access(&mut self, write: bool) -> Result<(), PeripheralFault> {
        if !self.is_holding() {
            return Err(PeripheralFault::Undefined {
                what: "accessing TWSD while the TWI does not hold SCL low (TWSSRA TWCH)",
            });
        }
        if self.control & TWSME != 0 {
            let reads = self.is_acknowledge_due();
            let writes = self.status & TWDIF != 0 && self.status & TWDIR != 0;
            if write && !writes || !write && !reads {
                return Err(PeripheralFault::Undefined {
                    what: "writing TWSD in smart mode with no byte to send, or reading it with \
                           none to acknowledge (TWSCRA TWSME)",
                });
            }
            self.answer(false);
        }
        Ok(())
    }

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let data = self.status & TWDIF != 0 && self.control & TWDIE != 0 && !self.asleep;
        let address = self.status & TWASIF != 0 && self.control & TWASIE != 0;
        u64::from((data || address) && self.raised_at < cycle) << self.vector
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = match self.layout.model(addr as u16) {
            TWSD => {
                self.data_access(false)?;
                self.twsd
            }
            TWSAM => self.twsam,
            TWSA => self.twsa,
            TWSSRA => self.status | if self.is_holding() { TWCH } else { 0 },
            TWSCRB => self.action,
            TWSCRA => self.control,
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
            TWSD => {
                self.data_access(true)?;
                self.twsd = value;
            }
            TWSAM => self.twsam = value,
            TWSA => self.twsa = value,
            TWSSRA => self.status_write(value),
            TWSCRB => self.command_write(value)?,
            TWSCRA => {
                let was = std::mem::replace(&mut self.control, value & CONTROL);
                if (was ^ value) & TWEN != 0 {
                    self.switch(cx)?;
                }
            }
            _ => unreachable!("not a TWI register: {addr:#x}"),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    /// Entering the handler leaves the flags set, which only what section
    /// 20.5.3 gives clears.
    fn acknowledge(&mut self, _: u32, _: &mut BusCx) -> bool {
        false
    }

    /// See the module's "Sleep".
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.asleep = sleep::stops_io(mode);
        Ok(false)
    }

    /// See `power.rs`.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal == power::STOP && self.enabled() {
            return Err(PeripheralFault::Unmodelled {
                what: "stopping the clock of the TWI while it is enabled (PRR PRTWI, TWSCRA TWEN)",
            });
        }
        Ok(())
    }
}
