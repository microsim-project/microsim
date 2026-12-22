//! The STM8S's I2C interface, as master, with 7-bit addresses. RM0016 rev
//! 14, chapter 21.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`]. While PE is set, the interface drives the nets
//! `I2C.SCL` and `I2C.SDA`, which the ports give the pins that carry them
//! (see [`crate::gpio`]): low, or released high, which a true open-drain pad
//! leaves to the bus's pull-up. It reads the lines at those pins. Which
//! pins those are, the AFR bits of OPT2 decide (see [`crate::remap`]):
//! setting PE with SCL or SDA on no pin is not modelled, and a fault.
//!
//! # Timing
//!
//! In cycles of fMASTER, from CCR in CCRL and CCRH (section 21.7.11): SCL is
//! low for CCR and high for CCR in standard mode, low for 2 × CCR and high
//! for CCR in fast mode with DUTY clear, and low for 16 × CCR and high for 9
//! × CCR with DUTY set. The low time counts from SCL falling, and the high
//! time from its release. TRISE cycles after the release, the master looks
//! at SCL: if a slave still holds it low, the high time stops counting until
//! SCL is high again (section 21.4.2, "SCL master clock generation"). SDA
//! changes a hold time after SCL falls: the cycles that make 300 ns at FREQR
//! MHz, at least one, as "The device must internally provide a hold time of
//! at least 300 ns for the SDA signal" (DS6120 rev 15 table 44, note 4). The
//! master reads SDA when it sees SCL high.
//!
//! A START begins with SDA falling while SCL is high, and SCL falls a high
//! time later. It waits for the bus to be free: BUSY clear, and a low time
//! since the last STOP. A repeated START releases SDA, then SCL, and pulls
//! SDA low a high time after SCL rose, and SCL a high time after that. A
//! STOP pulls SDA low, releases SCL, and releases SDA a high time after SCL
//! rose. After the master held SCL low waiting for the registers, SDA
//! changes at once, and SCL rises as long after it as in a clock without
//! that wait.
// TODO: measure on hardware: the hold time of SDA after SCL falls, when the
// master samples SDA in the high period, the START's hold time and the STOP's
// and repeated START's set-up times, the bus free time before a START, and
// whether TRISE delays the check of SCL from the release, as the model has
// it, and when SDA changes and SCL rises after the master held SCL low for
// SB, ADDR, BTF or AF.
//!
//! # Transfers
//!
//! Setting START sends a START, sets SB and MSL, and clears START (section
//! 21.4.2). SCL stays low until SB is cleared, by a read of SR1 and then a
//! write of DR with the address, which goes out at once. After its
//! acknowledge, ADDR is set, and TRA if the address's LSB is 0. SCL stays low
//! until a read of SR1 and then of SR3 clears ADDR. Then:
//!
//! - A master transmitter sets TXE, and waits with SCL low for a byte in DR. A
//!   byte written while the shift register is empty goes into it at once, and
//!   TXE stays set. One written while a byte goes out waits in DR, with TXE
//!   clear, and moves to the shift register after that byte's acknowledge,
//!   which sets TXE. A byte that ends with nothing in DR sets BTF, and SCL
//!   stays low until DR is written after a read of SR1.
//! - A master receiver clocks bytes in, one after the other, and answers each
//!   with an acknowledge if ACK is set at its ninth clock, or, with POS, was
//!   set as its first clock began. After the ninth clock the byte goes to DR
//!   and sets RXNE, or if RXNE is still set, stays in the shift register and
//!   sets BTF, and SCL stays low until DR is read after a read of SR1, which
//!   moves the byte to DR.
//!
//! A STOP or START asked for in CR2 comes after the byte under way, or at
//! once while SCL is held low: a master receiver of one byte asks for it as
//! ADDR is cleared, before the byte (section 21.4.2, "Closing the
//! communication"). A STOP clears MSL, TRA, TXE and STOP, and BTF in
//! transmission (section 21.7.7).
//! A NACK sets AF, and SCL stays low until STOP or START is set (section
//! 21.4.3). BUSY is set while either line is low, and cleared by a STOP on
//! the bus, whatever drives it, and even with PE clear (section 21.7.9).
// TODO: check on hardware whether BTF is set while a master transmitter
// waits for its first byte after ADDR, as section 21.4.2 does not say, and
// whether a master receiver begins its first byte as ADDR is cleared.
//!
//! The interrupt is the event interrupt, SB, ADDR or BTF with ITEVTEN, or TXE
//! or RXNE with ITEVTEN and ITBUFEN, and the error interrupt, AF with
//! ITERREN, from the cycle after the flag rises (section 21.6). Both share
//! the I2C's vector.
//!
//! The registers work only while the I2C's gate in CLK_PCKENR1 is open.
//! Closing it with PE set faults, as the I2C catches up with the bus from
//! what its pins did, which it would miss without its clock: see
//! [`crate::gate`].
//!
//! Halt mode stops fMASTER. RM0016 rev 14 section 21.5 table 48: "It is
//! forbidden to enter Halt mode while a communication is on going", and in
//! master mode "Communication is frozen until the CPU is woken up". HALT
//! with BUSY or MSL set is a finding, and the transfer goes on as the chip
//! wakes.
//!
//! Not modelled, and a fault: slave mode, which a START by another device
//! while PE is set would need, 10-bit addresses, PEC (PECR), the software
//! reset (SWRST), Halt mode with the I2C enabled but idle, which wakes the
//! chip on its address, and with ITEVTEN as a master, which sets WUFH, a
//! change of the lines while Halt mode froze a transfer, reserved bits, FREQR
//! other than fMASTER in MHz or below the mode's least, CCR below its least or
//! below 9 in standard mode, where the flags' clearing sequences need extra
//! cycles (section 21.7.7, note 8), TRISE as long as the high time, changing
//! CCR or TRISE with PE set, clearing PE during a transfer, writing CR2 before
//! START or STOP is cleared (section 21.7.2, note), START, STOP, ACK or POS
//! with PE clear, STOP outside a transfer, writing DR other than for an address
//! or as a transmitter, or with TXE clear, and on the bus, another device
//! pulling SCL low in its high period or changing SDA while SCL is high.
//! Clearing sequences that skip their read of SR1 are undefined.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Cursor, Drive, DriverId, Level};
use microsim_core::sim::{Time, first, join};
use microsim_core::{Finding, PeripheralFault};
use std::ops::Bound;

use crate::description::ModelledRegister;
use crate::gate::{Gate, Hold};
use crate::remap::{Pin, Route};

const CR1: u32 = 0x00;
const CR2: u32 = 0x01;
const FREQR: u32 = 0x02;
const OARL: u32 = 0x03;
const OARH: u32 = 0x04;
const DR: u32 = 0x06;
const SR1: u32 = 0x07;
const SR2: u32 = 0x08;
const SR3: u32 = 0x09;
const ITR: u32 = 0x0A;
const CCRL: u32 = 0x0B;
const CCRH: u32 = 0x0C;
const TRISER: u32 = 0x0D;
const PECR: u32 = 0x0E;

/// The I2C's registers. RM0016 rev 14 table 51, and DS6120 rev 15 table 8.
/// SR3's BUSY follows the bus.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: CR1, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: CR2, reset: Some(0x00) },
    ModelledRegister { name: "FREQR", offset: FREQR, reset: Some(0x00) },
    ModelledRegister { name: "OARL", offset: OARL, reset: Some(0x00) },
    ModelledRegister { name: "OARH", offset: OARH, reset: Some(0x00) },
    ModelledRegister { name: "DR", offset: DR, reset: Some(0x00) },
    ModelledRegister { name: "SR1", offset: SR1, reset: Some(0x00) },
    ModelledRegister { name: "SR2", offset: SR2, reset: Some(0x00) },
    ModelledRegister { name: "SR3", offset: SR3, reset: None },
    ModelledRegister { name: "ITR", offset: ITR, reset: Some(0x00) },
    ModelledRegister { name: "CCRL", offset: CCRL, reset: Some(0x00) },
    ModelledRegister { name: "CCRH", offset: CCRH, reset: Some(0x00) },
    ModelledRegister { name: "TRISER", offset: TRISER, reset: Some(0x02) },
];

/// The variants of the I2C, which differ in whether they have PECR.
pub fn variant(variant: Option<&str>) -> Option<bool> {
    match variant? {
        "with_pec" => Some(true),
        "without_pec" => Some(false),
        _ => None,
    }
}

// I2C_CR1's bits. Section 21.7.1. NOSTRETCH and ENGC are for slave mode.
const PE: u8 = 1 << 0;
const CR1_RESERVED: u8 = 0b0011_1110;

// I2C_CR2's bits. Section 21.7.2.
const SWRST: u8 = 1 << 7;
const CR2_RESERVED: u8 = 0b0111_0000;
const POS: u8 = 1 << 3;
const ACK: u8 = 1 << 2;
const STOP: u8 = 1 << 1;
const START: u8 = 1 << 0;

// I2C_SR1's bits. Section 21.7.7.
const TXE: u8 = 1 << 7;
const RXNE: u8 = 1 << 6;
const BTF: u8 = 1 << 2;
const ADDR: u8 = 1 << 1;
const SB: u8 = 1 << 0;

// I2C_SR2's bits. Section 21.7.8. Only AF is ever set: WUFH, OVR, ARLO and
// BERR need Halt, slave mode or another controller.
const AF: u8 = 1 << 2;
const SR2_FLAGS: u8 = 0b0010_1111;

// I2C_SR3's bits. Section 21.7.9.
const TRA: u8 = 1 << 2;
const BUSY: u8 = 1 << 1;
const MSL: u8 = 1 << 0;

// I2C_ITR's bits. Section 21.7.10.
const ITBUFEN: u8 = 1 << 2;
const ITEVTEN: u8 = 1 << 1;
const ITERREN: u8 = 1 << 0;
const ITR_RESERVED: u8 = 0b1111_1000;

// I2C_CCRH's bits. Section 21.7.12.
const FS: u8 = 1 << 7;
const DUTY: u8 = 1 << 6;
const CCRH_RESERVED: u8 = 0b0011_0000;

/// ADDCONF in I2C_OARH, which "must always be written as '1'" (section
/// 21.7.5), and its reserved bits.
const ADDCONF: u8 = 1 << 6;
const OARH_RESERVED: u8 = 0b0011_1001;

/// What the I2C reports itself as, in findings.
const BY: &str = "an I2C master";

/// The I2C's drivers on its output nets, and the pins it reads, by the AFR
/// bits of OPT2: see [`crate::remap`].
#[derive(Clone, Debug)]
pub struct Pins {
    pub scl: DriverId,
    pub sda: DriverId,
    /// The pins that carry I2C_SCL and I2C_SDA.
    pub scl_pin: Route,
    pub sda_pin: Route,
}

/// The I2C's drivers, and the pins it reads with the AFR bits the FLASH
/// loaded, which it reads through their inputs.
#[derive(Clone, Copy, Debug)]
struct Wires {
    scl: DriverId,
    sda: DriverId,
    scl_pin: Pin,
    sda_pin: Pin,
}

/// The I2C's registers and flags.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    /// Whether the variant has PECR.
    pec: bool,
    gate: Gate,
    irq: u32,
    routes: Pins,
    pins: Wires,
    /// The AFR bits put I2C_SCL or I2C_SDA on no pin.
    unrouted: bool,
    cr1: u8,
    cr2: u8,
    freqr: u8,
    oarl: u8,
    oarh: u8,
    itr: u8,
    ccrl: u8,
    ccrh: u8,
    trise: u8,
    /// DR as a read gives it.
    dr: u8,
    /// A byte waiting in DR for the shift register, while TXE is clear.
    waiting: Option<u8>,
    /// A transmitter's next byte, in the shift register, or a receiver's
    /// byte held there while BTF is set.
    shift: Option<u8>,
    /// The address written after SB, until it goes out.
    address: Option<u8>,
    /// A master transmitter waits for a byte with the shift register empty,
    /// so that a write of DR goes straight to it.
    awaiting: bool,
    sb: bool,
    addr: bool,
    btf: bool,
    txe: bool,
    rxne: bool,
    /// SR2's flags.
    sr2: u8,
    msl: bool,
    tra: bool,
    /// SR1 was read since the last access that a clearing sequence ends.
    sr1_read: bool,
    /// The bus: BUSY, the levels of the lines as last seen, and how far the
    /// changes of SCL and SDA are taken.
    busy: bool,
    scl_level: Level,
    sda_level: Level,
    seen: [Cursor; 2],
    /// The cycle of the last STOP on the bus.
    free_at: u64,
    /// The master is on the bus, from its START to its STOP.
    own: bool,
    /// The gate is held, as PE was set at the last register access.
    held: bool,
    /// Halt mode froze a transfer, from this time on.
    frozen_from: Option<Time>,
    /// Counts PE being set or cleared, so that a transfer can tell.
    enabled: u64,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    requested_before: bool,
    changed_at: u64,
}

pub type I2c = Async<Regs>;

/// The I2C at `base`, with PECR if `pec`, behind `gate`, requesting IRQ
/// `irq`, on `pins`. None if I2C_SCL or I2C_SDA is on no pin with the option
/// bytes as shipped.
pub fn new(base: u32, pec: bool, gate: Gate, irq: u32, pins: Pins) -> Option<I2c> {
    let wires = Wires {
        scl: pins.scl,
        sda: pins.sda,
        scl_pin: pins.scl_pin.at(0)?,
        sda_pin: pins.sda_pin.at(0)?,
    };
    let regs = Regs {
        base,
        pec,
        gate,
        irq,
        routes: pins,
        pins: wires,
        unrouted: false,
        cr1: 0,
        cr2: 0,
        freqr: 0,
        oarl: 0,
        oarh: 0,
        itr: 0,
        ccrl: 0,
        ccrh: 0,
        trise: 0x02,
        dr: 0,
        waiting: None,
        shift: None,
        address: None,
        awaiting: false,
        sb: false,
        addr: false,
        btf: false,
        txe: false,
        rxne: false,
        sr2: 0,
        msl: false,
        tra: false,
        sr1_read: false,
        busy: false,
        scl_level: Level::Floating,
        sda_level: Level::Floating,
        seen: [Cursor::START; 2],
        free_at: 0,
        own: false,
        held: false,
        frozen_from: None,
        enabled: 0,
        requested_before: false,
        changed_at: 0,
    };
    Some(Async::new(regs, behaviour))
}

async fn behaviour(cx: Cx<Regs>) {
    join(control(&cx), monitor(&cx)).await;
}

/// Follow the bus for BUSY.
async fn monitor(cx: &Cx<Regs>) {
    // Every pin either line can be on: which it is, the AFR bits decide.
    let nets: Vec<_> = cx.regs(|regs| {
        let pins = regs.routes.scl_pin.pins().chain(regs.routes.sda_pin.pins());
        pins.map(|pin| pin.net).collect()
    });
    loop {
        first(nets.iter().map(|&net| cx.changed(net))).await;
        cx.access(|regs, bus| {
            if let Err(fault) = regs.watch_bus(bus) {
                bus.fault(fault);
            }
        });
    }
}

/// Wait for START with PE set, and run the transfers that follow, until a
/// STOP or until PE is cleared.
async fn control(cx: &Cx<Regs>) {
    loop {
        while !cx.regs(|regs| regs.cr1 & PE != 0 && regs.cr2 & START != 0) {
            cx.written().await;
        }
        let mut master = Master::new(cx);
        if let Err(Stopped::Faulted) = master.run().await {
            std::future::pending::<()>().await;
        }
    }
}

/// Why the master stopped short.
enum Stopped {
    /// PE was cleared.
    Disabled,
    /// Something the model does not cover, now a fault.
    Faulted,
}

/// What the master does after a transfer.
#[derive(Clone, Copy)]
enum Next {
    Stop,
    Start,
}

/// A master's line: its driver, and the pin it reads.
#[derive(Clone, Copy)]
struct Line {
    driver: DriverId,
    pin: Pin,
}

/// The master during one run from START to STOP, with its timing in cycles
/// of fMASTER.
struct Master<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the run began.
    enabled: u64,
    scl: Line,
    sda: Line,
    low: u64,
    high: u64,
    trise: u64,
    hold: u64,
    /// When the master last pulled SCL low.
    low_at: u64,
    /// When the master last changed SDA with SCL low.
    sda_at: u64,
}

impl<'a> Master<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        let (regs_timing, enabled, pins) = cx.regs(|regs| (regs.timing(), regs.enabled, regs.pins));
        let Timing { low, high, trise, hold } = regs_timing;
        Master {
            cx,
            enabled,
            scl: Line { driver: pins.scl, pin: pins.scl_pin },
            sda: Line { driver: pins.sda, pin: pins.sda_pin },
            low,
            high,
            trise,
            hold,
            low_at: 0,
            sda_at: 0,
        }
    }

    /// Whether PE is still set, as when the run began.
    fn check(&self) -> Result<(), Stopped> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) {
            Ok(())
        } else {
            Err(Stopped::Disabled)
        }
    }

    fn fault(&self, fault: PeripheralFault) -> Stopped {
        self.cx.fault(fault);
        Stopped::Faulted
    }

    fn unmodelled(&self, what: &'static str) -> Stopped {
        self.fault(PeripheralFault::Unmodelled { what })
    }

    /// Change the registers at the cycle being processed.
    fn update<T>(&self, change: impl FnOnce(&mut Regs) -> T) -> T {
        self.cx.access(|regs, bus| regs.noting(bus.cycle, change))
    }

    /// Wait until `cycle`.
    async fn until(&self, cycle: u64) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.now() >= cycle {
                return Ok(());
            }
            first([self.cx.until(cycle), self.cx.written()]).await;
        }
    }

    /// Wait until the registers say `done`, holding SCL low meanwhile.
    async fn stretch<T>(&self, done: impl Fn(&mut Regs) -> Option<T>) -> Result<T, Stopped> {
        loop {
            self.check()?;
            if let Some(result) = self.update(&done) {
                return Ok(result);
            }
            self.cx.written().await;
        }
    }

    /// Wait for STOP or START, holding SCL low.
    async fn request(&self) -> Result<Next, Stopped> {
        self.stretch(Regs::requested).await
    }

    /// Drive a line low, or release it high.
    fn drive(&self, line: Line, high: bool) {
        self.cx.drive(line.driver, if high { Drive::High } else { Drive::Low });
    }

    /// The level of a line now, as a bit. A floating line, as without a
    /// pull-up, or one at a level nobody knows is a finding, and reads as 0
    /// if the finding is allowed.
    fn level(&self, line: Line) -> Result<bool, Stopped> {
        let now = self.cx.now();
        let (level, time) =
            self.cx.nets(|nets, clock| (nets.reading(line.pin.input), clock.time_of_edge(now)));
        if let Some(finding) = Finding::unclear_input(level, line.pin.net, time, BY) {
            self.cx.report(finding);
        }
        Ok(level == Level::High)
    }

    fn scl_low(&mut self) {
        self.drive(self.scl, false);
        self.low_at = self.cx.now();
    }

    /// Drive SDA to `bit` a hold time after SCL fell, or at once if the
    /// master held SCL low for longer, waiting for the registers.
    async fn set_sda(&mut self, bit: bool) -> Result<(), Stopped> {
        self.until(self.low_at + self.hold).await?;
        self.drive(self.sda, bit);
        self.sda_at = self.cx.now();
        Ok(())
    }

    /// Release SCL at the end of the low time, and return the cycle at
    /// which the high time ends: a high time after the release, or later by
    /// as long as a slave held SCL low past TRISE.
    ///
    /// After the master held SCL low waiting for the registers, it releases
    /// SCL as long after SDA changed as in a clock without that wait.
    async fn scl_high(&self) -> Result<u64, Stopped> {
        let release = (self.low_at + self.low).max(self.sda_at + self.low - self.hold);
        self.until(release).await?;
        self.drive(self.scl, true);
        self.until(release + self.trise).await?;
        if self.level(self.scl)? {
            return Ok(release + self.high);
        }
        loop {
            self.check()?;
            first([self.cx.changed(self.scl.pin.net), self.cx.written()]).await;
            if self.level(self.scl)? {
                return Ok(self.cx.now() + self.high - self.trise);
            }
        }
    }

    /// Keep SCL high until `until`, with SDA at `sda`, watching that nobody
    /// else pulls SCL low or changes SDA, which would be another controller
    /// or a misplaced START or STOP.
    ///
    /// A change the master has just driven reaches the pin through its port
    /// within the cycle, so SDA has until the next cycle to settle.
    async fn hold_high(&self, until: u64, sda: bool) -> Result<(), Stopped> {
        let settled = self.cx.now() + 1;
        loop {
            self.check()?;
            let now = self.cx.now();
            if now < settled && self.level(self.sda)? != sda {
                let changes =
                    [self.cx.changed(self.scl.pin.net), self.cx.changed(self.sda.pin.net)];
                first(changes.into_iter().chain([self.cx.until(settled), self.cx.written()])).await;
                continue;
            }
            if !self.level(self.scl)? {
                return Err(self.unmodelled(
                    "another device pulling SCL low in its high period, which only another \
                     I2C controller does",
                ));
            }
            if self.level(self.sda)? != sda {
                return Err(self.unmodelled(
                    "another device changing SDA while SCL is high: a START or STOP, or \
                     arbitration with another I2C controller",
                ));
            }
            if self.cx.now() >= until {
                return Ok(());
            }
            let changes = [self.cx.changed(self.scl.pin.net), self.cx.changed(self.sda.pin.net)];
            first(changes.into_iter().chain([self.cx.until(until), self.cx.written()])).await;
        }
    }

    /// One clock with SDA at `bit` from a hold time after SCL fell, ending
    /// with SCL low again. Returns SDA as the master read it.
    async fn clock(&mut self, bit: bool) -> Result<bool, Stopped> {
        self.set_sda(bit).await?;
        let end = self.scl_high().await?;
        let read = self.level(self.sda)?;
        self.hold_high(end, read).await?;
        self.scl_low();
        Ok(read)
    }

    /// Send a byte. Returns whether the slave acknowledged it.
    async fn send(&mut self, byte: u8) -> Result<bool, Stopped> {
        for index in (0..8).rev() {
            let bit = byte >> index & 1 != 0;
            if bit && !self.clock(bit).await? {
                return Err(self.unmodelled(
                    "another device pulling SDA low while the I2C master sends a 1, which is \
                     arbitration with another controller",
                ));
            }
            if !bit {
                self.clock(bit).await?;
            }
        }
        Ok(!self.clock(true).await?)
    }

    /// Wait for the bus to be free, and send a START. Sets SB and MSL.
    async fn start(&mut self) -> Result<(), Stopped> {
        loop {
            self.check()?;
            let (busy, free_at) = self.cx.access(|regs, bus| {
                if let Err(fault) = regs.watch_bus(bus) {
                    bus.fault(fault);
                }
                (regs.busy, regs.free_at)
            });
            let free = free_at + self.low;
            if !busy && self.cx.now() >= free {
                break;
            }
            // Waiting for a cycle that has passed would wake at once, again
            // and again.
            let lines = [self.cx.changed(self.scl.pin.net), self.cx.changed(self.sda.pin.net)];
            let free = (self.cx.now() < free).then(|| self.cx.until(free));
            first(lines.into_iter().chain([self.cx.written()]).chain(free)).await;
        }
        if !self.level(self.scl)? || !self.level(self.sda)? {
            return Err(self.unmodelled("a START while another device holds the I2C bus"));
        }
        self.update(|regs| regs.own = true);
        self.drive(self.sda, false);
        let start = self.cx.now();
        self.hold_high(start + self.high, false).await?;
        self.scl_low();
        self.update(Regs::started);
        Ok(())
    }

    /// A repeated START, from SCL low after a ninth clock. Sets SB.
    async fn repeated_start(&mut self) -> Result<(), Stopped> {
        self.set_sda(true).await?;
        let end = self.scl_high().await?;
        self.hold_high(end, true).await?;
        self.drive(self.sda, false);
        let start = self.cx.now();
        self.hold_high(start + self.high, false).await?;
        self.scl_low();
        self.update(Regs::started);
        Ok(())
    }

    /// A STOP, from SCL low after a ninth clock.
    async fn stop(&mut self) -> Result<(), Stopped> {
        self.set_sda(false).await?;
        let end = self.scl_high().await?;
        self.hold_high(end, false).await?;
        self.drive(self.sda, true);
        self.cx.access(|regs, bus| regs.noting(bus.cycle, |regs| regs.stopped(bus.cycle)));
        Ok(())
    }

    /// From START to STOP: the transfers that START and repeated STARTs
    /// begin.
    async fn run(&mut self) -> Result<(), Stopped> {
        let requirement = self.cx.nets(|_, clock| clock.hz());
        if let Err(fault) = self.cx.regs(|regs| regs.check_timing(requirement)) {
            return Err(self.fault(fault));
        }
        self.start().await?;
        while let Next::Start = self.transfer().await? {
            self.repeated_start().await?;
        }
        self.stop().await
    }

    /// One transfer: the address, and the bytes that follow it.
    async fn transfer(&mut self) -> Result<Next, Stopped> {
        let address = self.stretch(|regs| regs.address.take()).await?;
        if address & 0xF8 == 0xF0 {
            return Err(self.unmodelled("10-bit addresses (a header 11110xx in DR)"));
        }
        let read = address & 1 != 0;
        if !self.send(address).await? {
            self.update(|regs| regs.sr2 |= AF);
            return self.request().await;
        }
        self.update(|regs| {
            regs.addr = true;
            regs.tra = !read;
        });
        self.stretch(|regs| (!regs.addr).then_some(())).await?;
        if read { self.receive().await } else { self.transmit().await }
    }

    /// A master transmitter's bytes, until STOP or START.
    async fn transmit(&mut self) -> Result<Next, Stopped> {
        loop {
            let byte = match self.stretch(Regs::next_byte).await? {
                Ok(byte) => byte,
                Err(next) => return Ok(next),
            };
            if !self.send(byte).await? {
                self.update(|regs| {
                    regs.sr2 |= AF;
                    regs.awaiting = false;
                });
                return self.request().await;
            }
            if let Some(next) = self.update(Regs::sent) {
                return Ok(next);
            }
        }
    }

    /// A master receiver's bytes, until STOP or START.
    async fn receive(&mut self) -> Result<Next, Stopped> {
        loop {
            let latched = self.cx.regs(|regs| regs.cr2 & ACK != 0);
            let mut byte = 0;
            for _ in 0..8 {
                byte = byte << 1 | u8::from(self.clock(true).await?);
            }
            let ack = self.cx.regs(
                |regs| {
                    if regs.cr2 & POS != 0 { latched } else { regs.cr2 & ACK != 0 }
                },
            );
            self.clock(!ack).await?;
            let held = self.update(|regs| regs.received(byte));
            if held {
                self.stretch(|regs| (!regs.btf || regs.cr2 & (STOP | START) != 0).then_some(()))
                    .await?;
            }
            if let Some(next) = self.update(Regs::requested) {
                return Ok(next);
            }
        }
    }
}

/// A master's timing in cycles of fMASTER.
struct Timing {
    low: u64,
    high: u64,
    trise: u64,
    hold: u64,
}

impl Regs {
    fn ccr(&self) -> u64 {
        u64::from(self.ccrh & 0x0F) << 8 | u64::from(self.ccrl)
    }

    /// SCL's low and high times, TRISE and the hold time of SDA.
    fn timing(&self) -> Timing {
        let ccr = self.ccr();
        let (low, high) = match (self.ccrh & FS != 0, self.ccrh & DUTY != 0) {
            (false, _) => (ccr, ccr),
            (true, false) => (2 * ccr, ccr),
            (true, true) => (16 * ccr, 9 * ccr),
        };
        let hold = (3 * u64::from(self.freqr)).div_ceil(10).max(1);
        Timing { low, high, trise: u64::from(self.trise & 0x3F), hold }
    }

    /// Check the clock settings as a START is about to go out, with
    /// fMASTER at `hz`. Sections 21.4.2, 21.7.3 and 21.7.11.
    fn check_timing(&self, hz: u64) -> Result<(), PeripheralFault> {
        let freq = u64::from(self.freqr & 0x3F);
        if !(1..=24).contains(&freq) {
            return Err(PeripheralFault::Unmodelled { what: "FREQR outside 1 to 24 MHz" });
        }
        if freq * 1_000_000 != hz {
            return Err(PeripheralFault::Unmodelled { what: "FREQR other than fMASTER in MHz" });
        }
        let fast = self.ccrh & FS != 0;
        if fast && freq < 4 {
            return Err(PeripheralFault::Unmodelled { what: "fast mode with fMASTER below 4 MHz" });
        }
        let least = if fast && self.ccrh & DUTY != 0 { 1 } else { 4 };
        if self.ccr() < least {
            return Err(PeripheralFault::Unmodelled {
                what: "CCR below its least, 4, or 1 with DUTY",
            });
        }
        if !fast && self.ccr() < 9 {
            return Err(PeripheralFault::Unmodelled {
                what: "standard mode with CCR below 9, where the flags' clearing sequences need \
                       extra cycles (RM0016 rev 14 section 21.7.7, note 8)",
            });
        }
        let timing = self.timing();
        if timing.trise >= timing.high {
            return Err(PeripheralFault::Unmodelled { what: "TRISE as long as SCL's high time" });
        }
        Ok(())
    }

    // ---- what the master does ----

    /// A START went out: SB and MSL, and START cleared.
    fn started(&mut self) {
        self.sb = true;
        self.msl = true;
        self.tra = false;
        self.txe = false;
        self.btf = false;
        self.awaiting = false;
        self.cr2 &= !START;
    }

    /// A STOP went out at `cycle`.
    fn stopped(&mut self, cycle: u64) {
        if self.tra {
            self.btf = false;
        }
        self.msl = false;
        self.tra = false;
        self.txe = false;
        self.awaiting = false;
        self.waiting = None;
        self.cr2 &= !STOP;
        self.own = false;
        self.free_at = cycle;
    }

    /// The STOP or START that CR2 asks for, if any.
    fn requested(&mut self) -> Option<Next> {
        if self.cr2 & STOP != 0 {
            Some(Next::Stop)
        } else if self.cr2 & START != 0 {
            Some(Next::Start)
        } else {
            None
        }
    }

    /// A master transmitter's next byte, once the shift register has one,
    /// or what CR2 asks for instead.
    fn next_byte(&mut self) -> Option<Result<u8, Next>> {
        if let Some(byte) = self.shift.take() {
            self.awaiting = false;
            return Some(Ok(byte));
        }
        self.requested().map(Err)
    }

    /// A byte went out with an acknowledge. The byte waiting in DR moves to
    /// the shift register and sets TXE, or BTF is set. Returns what CR2 asks
    /// for.
    fn sent(&mut self) -> Option<Next> {
        if let Some(next) = self.requested() {
            return Some(next);
        }
        match self.waiting.take() {
            Some(byte) => {
                self.shift = Some(byte);
                self.txe = true;
            }
            None => {
                self.btf = true;
                self.awaiting = true;
            }
        }
        None
    }

    /// A byte came in: to DR with RXNE, or held with BTF. Returns whether
    /// it is held.
    fn received(&mut self, byte: u8) -> bool {
        if self.rxne {
            self.shift = Some(byte);
            self.btf = true;
            return true;
        }
        self.dr = byte;
        self.rxne = true;
        false
    }

    // ---- the bus ----

    /// The chip wakes from Halt mode, and a frozen transfer goes on. The
    /// lines may not have changed meanwhile: the I2C would catch up with
    /// changes that its stopped clock missed.
    fn thaw(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Some(from) = self.frozen_from.take() else {
            return Ok(());
        };
        let now = cx.time();
        let lines = [self.pins.scl_pin.input, self.pins.sda_pin.input];
        let changed = lines.iter().any(|&input| {
            cx.nets
                .reading_changes_in(input, (Bound::Excluded(from), Bound::Included(now)))
                .next()
                .is_some()
        });
        if changed {
            return Err(PeripheralFault::Unmodelled {
                what: "the I2C bus changing while Halt mode froze a transfer",
            });
        }
        Ok(())
    }

    /// Take the changes of the lines up to now: BUSY, and a START by
    /// another device.
    fn watch_bus(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.wire(cx);
        let now = cx.time();
        let mut changes = Vec::new();
        for (pin, sda) in [(self.pins.scl_pin, false), (self.pins.sda_pin, true)] {
            let seen = &mut self.seen[usize::from(sda)];
            for change in cx.nets.reading_changes_since(pin.input, seen, now) {
                changes.push((change.time, sda, change.to));
            }
        }
        changes.sort_by_key(|&(time, sda, _)| (time, sda));
        for (time, sda, level) in changes {
            if level == Level::Low {
                self.busy = true;
            }
            if !sda {
                self.scl_level = level;
                continue;
            }
            let previous = std::mem::replace(&mut self.sda_level, level);
            if self.scl_level != Level::High {
                continue;
            }
            match (previous, level) {
                (Level::High, Level::Low) if !self.own && self.cr1 & PE != 0 => {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a START by another device, which needs I2C slave mode",
                    });
                }
                (Level::Low, Level::High) => {
                    self.busy = false;
                    self.free_at = cx.clock.edge_at_or_after(time);
                }
                _ => {}
            }
        }
        Ok(())
    }

    // ---- registers ----

    fn sr1(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.txe, TXE)
            | bit(self.rxne, RXNE)
            | bit(self.btf, BTF)
            | bit(self.addr, ADDR)
            | bit(self.sb, SB)
    }

    fn sr3(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.tra, TRA) | bit(self.busy, BUSY) | bit(self.msl, MSL)
    }

    fn request_interrupt(&self) -> bool {
        let on = |bits: u8| self.itr & bits == bits;
        let event = self.sb || self.addr || self.btf;
        let buffer = self.txe || self.rxne;
        (on(ITEVTEN) && event)
            || (on(ITEVTEN | ITBUFEN) && buffer)
            || (on(ITERREN) && self.sr2 & AF != 0)
    }

    /// Change something at `cycle`, keeping the interrupt request from
    /// before for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.request_interrupt();
        let result = change(self);
        if self.request_interrupt() != before && self.changed_at != cycle {
            self.requested_before = before;
            self.changed_at = cycle;
        }
        result
    }

    /// A clearing sequence's last access, which needs a read of SR1 before
    /// it. Section 21.7.7.
    fn after_sr1(&mut self, what: &'static str) -> Result<(), PeripheralFault> {
        if !std::mem::take(&mut self.sr1_read) {
            return Err(PeripheralFault::Undefined { what });
        }
        Ok(())
    }

    fn write_cr1(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & CR1_RESERVED != 0 {
            return Err(PeripheralFault::Unmodelled { what: "setting a reserved bit of CR1" });
        }
        let (was_on, on) = (self.cr1 & PE != 0, value & PE != 0);
        if was_on && !on && self.own {
            // Section 21.7.1, note: "the peripheral is disabled at the end of
            // the current communication".
            return Err(PeripheralFault::Unmodelled { what: "clearing PE during a transfer" });
        }
        self.cr1 = value;
        if on != was_on {
            self.enabled += 1;
            let drive = if on { Drive::High } else { Drive::HighZ };
            cx.drive(self.pins.scl, drive);
            cx.drive(self.pins.sda, drive);
        }
        if !on {
            // Sections 21.7.2, 21.7.7 to 21.7.9: cleared "when PE=0".
            self.cr2 &= !(POS | ACK | START);
            (self.sb, self.addr, self.btf, self.txe, self.rxne) =
                (false, false, false, false, false);
            (self.sr2, self.msl, self.tra) = (0, false, false);
            (self.waiting, self.shift, self.address, self.awaiting) = (None, None, None, false);
        }
        Ok(())
    }

    fn write_cr2(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & SWRST != 0 {
            return Err(PeripheralFault::Unmodelled { what: "the software reset (CR2.SWRST)" });
        }
        if value & CR2_RESERVED != 0 {
            return Err(PeripheralFault::Unmodelled { what: "setting a reserved bit of CR2" });
        }
        if self.cr2 & (START | STOP) != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "writing CR2 before the hardware cleared START or STOP, which may ask for \
                       a second one (RM0016 rev 14 section 21.7.2, note)",
            });
        }
        if self.cr1 & PE == 0 && value & (START | STOP | ACK | POS) != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "setting START, STOP, ACK or POS with PE clear, which clears them",
            });
        }
        if value & STOP != 0 && !self.msl {
            return Err(PeripheralFault::Unmodelled { what: "STOP outside a transfer as master" });
        }
        self.cr2 = value;
        Ok(())
    }

    fn write_dr(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.sb {
            self.after_sr1("an address written to DR without a read of SR1 after SB")?;
            self.sb = false;
            self.address = Some(value);
            self.dr = value;
            return Ok(());
        }
        if !(self.msl && self.tra && !self.addr) {
            return Err(PeripheralFault::Unmodelled {
                what: "writing DR other than for an address or as a master transmitter",
            });
        }
        if self.btf {
            self.after_sr1("DR written to clear BTF without a read of SR1 before")?;
            self.btf = false;
        }
        self.dr = value;
        if self.awaiting {
            // Section 21.7.7: "TXE cannot be cleared by writing the first data
            // in transmission or by writing a data when the BTF bit is set".
            self.awaiting = false;
            self.shift = Some(value);
            return Ok(());
        }
        if !self.txe {
            return Err(PeripheralFault::Unmodelled {
                what: "writing DR while TXE is clear, over the byte waiting to be sent",
            });
        }
        self.waiting = Some(value);
        self.txe = false;
        Ok(())
    }

    fn read_dr(&mut self, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        let value = self.dr;
        if self.btf && !self.tra {
            self.after_sr1("DR read to clear BTF without a read of SR1 before")?;
            self.btf = false;
            if let Some(byte) = self.shift.take() {
                self.dr = byte;
            }
            cx.wake();
        } else if self.rxne {
            self.rxne = false;
            self.sr1_read = false;
        }
        Ok(value)
    }

    fn read_sr3(&mut self, cx: &mut BusCx) -> u8 {
        let value = self.sr3();
        // Section 21.7.9, note: "Reading I2C_SR3 after reading I2C_SR1 clears
        // the ADDR flag, even if the ADDR flag was set after reading
        // I2C_SR1."
        if std::mem::take(&mut self.sr1_read) && self.addr {
            self.addr = false;
            if self.tra {
                self.txe = true;
                self.awaiting = true;
            }
            cx.wake();
        }
        value
    }

    /// A register that section 21.7 allows to change only with PE clear.
    fn while_disabled(&self, old: u8, new: u8, what: &'static str) -> Result<(), PeripheralFault> {
        if self.cr1 & PE != 0 && old != new {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            CR1 => self.write_cr1(value, cx)?,
            CR2 => self.write_cr2(value)?,
            FREQR => {
                if value & 0xC0 != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "setting a reserved bit of FREQR",
                    });
                }
                self.freqr = value;
            }
            OARL => self.oarl = value,
            OARH => {
                if value & OARH_RESERVED != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "setting a reserved bit of OARH",
                    });
                }
                if value & ADDCONF == 0 {
                    return Err(PeripheralFault::Undefined {
                        what: "I2C_OARH written with ADDCONF clear, which RM0016 rev 14 section \
                               21.7.5 says must always be written as 1",
                    });
                }
                self.oarh = value;
            }
            DR => self.write_dr(value)?,
            // Read-only.
            SR1 | SR3 => {}
            // WUFH, OVR, AF, ARLO and BERR are rc_w0.
            SR2 => self.sr2 &= value | !SR2_FLAGS,
            ITR => {
                if value & ITR_RESERVED != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "setting a reserved bit of ITR",
                    });
                }
                self.itr = value;
            }
            CCRL => {
                self.while_disabled(self.ccrl, value, "changing CCR with PE set")?;
                self.ccrl = value;
            }
            CCRH => {
                if value & CCRH_RESERVED != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "setting a reserved bit of CCRH",
                    });
                }
                self.while_disabled(self.ccrh, value, "changing CCR with PE set")?;
                self.ccrh = value;
            }
            TRISER => {
                if value & 0xC0 != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "setting a reserved bit of TRISER",
                    });
                }
                self.while_disabled(self.trise, value, "changing TRISE with PE set")?;
                self.trise = value;
            }
            PECR if self.pec => return Err(PeripheralFault::Unmodelled { what: "PEC (PECR)" }),
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        }
        Ok(())
    }

    fn read_register(&mut self, offset: u32, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        Ok(match offset {
            CR1 => self.cr1,
            CR2 => self.cr2,
            FREQR => self.freqr,
            OARL => self.oarl,
            OARH => self.oarh,
            DR => self.read_dr(cx)?,
            SR1 => {
                self.sr1_read = true;
                self.sr1()
            }
            SR2 => self.sr2,
            SR3 => self.read_sr3(cx),
            ITR => self.itr,
            CCRL => self.ccrl,
            CCRH => self.ccrh,
            TRISER => self.trise,
            PECR if self.pec => return Err(PeripheralFault::Unmodelled { what: "PEC (PECR)" }),
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        })
    }

    /// Check an access, which has to be a byte, with the gate open, and
    /// bring BUSY up to now.
    fn prepare(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "an access wider than a byte" });
        }
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "an access with the I2C's clock gated off in CLK_PCKENR1",
            });
        }
        self.watch_bus(cx)?;
        Ok(addr - self.base)
    }

    /// Hold the gate while PE is set.
    fn hold_gate(&mut self, cx: &mut BusCx) {
        let on = self.cr1 & PE != 0;
        if on != self.held {
            self.held = on;
            let hold = Hold::Unstoppable("stopping the I2C's clock with PE set");
            self.gate.hold(cx, if on { hold } else { Hold::Idle });
        }
    }
}

impl Regs {
    /// Look up the pins with the AFR bits the FLASH loaded. One on no pin
    /// keeps its last, which [`Regs::unrouted`] keeps the interface from
    /// using.
    fn wire(&mut self, cx: &BusCx) {
        let (scl, sda) = (self.routes.scl_pin.now(cx), self.routes.sda_pin.now(cx));
        self.unrouted = scl.is_none() || sda.is_none();
        self.pins.scl_pin = scl.unwrap_or(self.pins.scl_pin);
        self.pins.sda_pin = sda.unwrap_or(self.pins.sda_pin);
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let cycle = cx.cycle;
        let result = self.noting(cycle, |regs| {
            let offset = regs.prepare(addr, size, cx)?;
            regs.read_register(offset, cx)
        });
        result.map(u32::from)
    }

    /// A write that sets up what is not modelled faults, and changes
    /// nothing. The pins are looked up again, as a write is what makes the
    /// interface use them.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.wire(cx);
        let cycle = cx.cycle;
        let result = self.noting(cycle, |regs| {
            let offset = regs.prepare(addr, size, cx)?;
            if offset == CR1 && value as u8 & PE != 0 && regs.unrouted {
                return Err(PeripheralFault::Unmodelled {
                    what: "the I2C enabled with I2C_SCL or I2C_SDA on no pin, as the AFR bits of \
                           OPT2 have it",
                });
            }
            regs.write_register(offset, value as u8, cx)
        });
        self.hold_gate(cx);
        result
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.request_interrupt() } else { self.requested_before };
        u64::from(requested) << self.irq
    }

    /// Halt mode stops fMASTER, and freezes a transfer until the chip
    /// wakes, which is a finding. See the module's documentation.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() {
            return self.thaw(cx).map(|()| false);
        }
        if self.cr1 & PE == 0 {
            return Ok(false);
        }
        self.watch_bus(cx)?;
        if !self.busy && !self.msl {
            return Err(PeripheralFault::Unmodelled {
                what: "Halt mode with the I2C enabled and idle, which RM0016 rev 14 table 48 \
                       has wake the chip on its address as a slave",
            });
        }
        if self.msl && self.itr & ITEVTEN != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "Halt mode with an I2C master's ITEVTEN set, which RM0016 rev 14 table 48 \
                       has set WUFH and wake the chip",
            });
        }
        cx.report(Finding::clock_stopped(cx.time(), "I2C"));
        self.frozen_from = Some(cx.time());
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
