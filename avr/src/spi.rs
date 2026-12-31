//! The SPI of the megaAVR chips, as master or slave.
//!
//! DS40002061B chapter 19 gives it for the ATmega328P and 168P, DS40002211A
//! chapter 21 for the ATmega2560, Atmel-7766J chapter 17 for the ATmega32U4
//! and Atmel-7799E chapter 17 for the ATmega16U2. They agree, and the
//! sections cited are DS40002061B's unless they say otherwise.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`]. The SPI takes its pins over through nets of the
//! chip's own, as section 14.3.1's tables 14-4 and 14-5 override them (see
//! [`crate::gpio`]). As master it drives the port values of SCK and MOSI,
//! whose directions DDRx keeps deciding, and forces MISO to be an input. As
//! slave it forces SCK, MOSI and SS to be inputs, and drives the port value
//! of MISO (table 19-1).
//!
//! A byte goes out and comes in through one 8-bit shift register (figures
//! 19-1 and 19-2), MSB first, or LSB first with DORD. After a byte the shift
//! register holds what came in, which a slave sends back if SPDR is not
//! written. What comes in goes to the receive buffer too, which a read of
//! SPDR reads, and SPIF is set (section 19.2). A byte that comes in before
//! the last is read replaces it ("Otherwise, the first byte is lost"). CPHA
//! clear samples at the leading edge of SCK and sets up the next bit at the
//! trailing one. CPHA set sets up at the leading edge and samples at the
//! trailing one (table 19-2).
//!
//! SPIF requests the STC interrupt while SPIE is set, from the cycle after it
//! rises. Entering the handler clears it, and so does an access to SPDR after
//! a read of SPSR that found it set. WCOL is cleared the same way (section
//! 19.5.2).
//!
//! # Master
//!
//! A write to SPDR starts a byte at once ("writing a byte to the SPI Data
//! Register starts the SPI clock generator"), with SCK at the system clock
//! divided by 2 to 128 as SPR1, SPR0 and SPI2X select (table 19-5). Its first
//! edge comes half a period after the write, and the byte ends, with SPIF
//! set, 8 periods after it. With CPHA clear MOSI has the first bit from the
//! write. The master samples MISO at the time of each sampling edge: a
//! floating MISO, or one at a level nobody knows, is a finding. SCK idles at
//! CPOL's level. MOSI is at a level nobody knows from the start until the
//! first byte, and keeps the last bit of a byte until the next.
// TODO: measure on hardware, or against Microchip's simulator, when the
// first edge of SCK follows the write of SPDR and when SPIF rises against
// the last edge. The model: half a period after the write, and at the end of
// the eighth period.
//!
//! An SS pin that DDRx makes an input, driven low while the SPI is master,
//! makes it a slave: MSTR is cleared and SPIF set (section 19.3.2). Such a
//! pin that floats, or is at a level nobody knows, is a finding. As an
//! output, SS does nothing to the SPI.
//!
//! # Slave
//!
//! A slave is selected while SS is low (section 19.3.1). It takes each edge
//! of SCK at the time it changed, and samples MOSI as it was just before
//! that edge. Between bytes MISO has the first bit of the shift register,
//! and during one each bit from the edge that sets it up. SS going high
//! resets the shift logic and drops a byte that is under way. SCK low or
//! high for less than 2 cycles of the system clock, faster than the fosc/4
//! of section 19.5.2, is a finding.
// TODO: measure on hardware when a slave's MISO changes after the edge of
// SCK that sets it up. The model: at the time of the edge.
//!
//! Sections 19.2 and 19.3.1 have a deselected slave's MISO "tri-stated", and
//! "all pins are inputs". Table 14-4 overrides MISO's direction only while
//! the SPI is master, so a slave would go on driving it with DDRx set. No
//! hardware test settles which: a deselected slave drives MISO's port value
//! to a level nobody knows, so that a pin DDRx makes an output drives that,
//! and anything reading it gets a finding.
//!
//! # In the sleep modes other than idle
//!
//! "In SPI Slave mode, the control logic will sample the incoming signal of the
//! SCK pin" (section 19.2), and clkI/O, which clocks it, is stopped (sections
//! 9.1.2 and 10.1). A slave holds its shift register and MISO. Once clkI/O runs
//! again, SCK at another level than before is one edge, and the edges that came
//! and went are lost, which is a finding if SS was low. SS going high resets
//! the shift logic "immediately" (section 19.3.1), so in sleep too. A slave
//! that is deselected as the chip goes to sleep and selected as it wakes has
//! its MISO at a level nobody knows until then.
// TODO: measure on hardware whether a slave selected in sleep drives MISO, and
// whether SS going high resets one while its input is clamped to ground
// (section 14.2.5).
//!
//! # Not modelled
//!
//! These fault: reading SPDR before a byte came in, which
//! section 19.5.3 leaves undefined, writing SPDR with SPE clear, changing
//! SPCR other than SPIE during a byte, SS pulled low during a master's byte,
//! and a slave's byte that starts with SCK away from CPOL's idle level. A
//! write to SPDR during a byte sets WCOL and does nothing else: section 19.2
//! has that bytes to send "cannot be written to the SPI Data Register before
//! the entire shift cycle is completed".

use std::ops::Bound;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Change, Drive, DriverId, InputId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::layout::{Layout, ModelledRegister};
use crate::{power, remap, scl_erratum, sleep};

#[cfg(test)]
mod tests;

// Data-space addresses, as on the ATmega328P (section 19.5).
pub const SPCR: u16 = 0x4C;
pub const SPSR: u16 = 0x4D;
pub const SPDR: u16 = 0x4E;

/// The registers the model implements. Section 19.5.3 leaves SPDR's value
/// after reset undefined.
pub const REGISTERS: [ModelledRegister; 3] = [
    ModelledRegister { name: "SPCR", bytes: &[SPCR], reset: Some(0) },
    ModelledRegister { name: "SPSR", bytes: &[SPSR], reset: Some(0) },
    ModelledRegister { name: "SPDR", bytes: &[SPDR], reset: None },
];

// SPCR's bits, section 19.5.1.
pub const SPIE: u8 = 1 << 7;
pub const SPE: u8 = 1 << 6;
pub const DORD: u8 = 1 << 5;
pub const MSTR: u8 = 1 << 4;
pub const CPOL: u8 = 1 << 3;
pub const CPHA: u8 = 1 << 2;
const SPR: u8 = 0b11;

// SPSR's bits, section 19.5.2. Bits 5 to 1 are reserved, and read as 0.
pub const SPIF: u8 = 1 << 7;
pub const WCOL: u8 = 1 << 6;
pub const SPI2X: u8 = 1;

/// What the SPI reports itself as, in findings.
const BY: &str = "the SPI";

/// The SPI's drivers on the nets that its pins follow, and the inputs that
/// read the pins.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// The port values of SCK and MOSI, which a master drives.
    pub sck: DriverId,
    pub mosi: DriverId,
    /// The port value of MISO, which a slave drives.
    pub miso: DriverId,
    /// High while the SPI is master: MISO is an input.
    pub master: DriverId,
    /// High while the SPI is slave: SCK, MOSI and SS are inputs.
    pub slave: DriverId,
    pub sck_in: InputId,
    pub mosi_in: InputId,
    pub miso_in: InputId,
    pub ss_in: InputId,
    /// High while DDRx makes SS an output, as the port reports it.
    pub ss_output: NetId,
}

/// What a slave is doing.
#[derive(Clone, Copy, Debug)]
struct Slave {
    /// The edges of the byte under way: 0 between bytes, up to 16.
    edges: u8,
    /// The bits shifted in so far.
    received: u8,
    /// The time of the last change of SCK taken.
    seen: Time,
    /// SCK's level after that change.
    sck: Level,
    /// The time of the last edge of SCK.
    last_edge: Option<Time>,
    /// What MISO has while the slave is selected.
    miso: Drive,
    /// What the driver on MISO was last asked to do.
    driven: Drive,
    /// When the chip went into a sleep mode that stops clkI/O, while it is in
    /// one.
    slept: Option<Time>,
}

/// What the SPI is set to be.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Off,
    Master,
    Slave,
}

/// The SPI's registers and state.
#[derive(Clone, Debug)]
pub struct Regs {
    wires: Wires,
    /// The pins that SPIMAP in REMAP moves it from and to, on a chip that has
    /// it.
    sets: Option<[Wires; 2]>,
    layout: Layout,
    vector: u32,
    spcr: u8,
    spi2x: bool,
    spif: bool,
    wcol: bool,
    /// SPIF and WCOL as a read of SPSR found them: an access to SPDR clears
    /// those.
    seen: u8,
    /// The shift register.
    shift: u8,
    /// The receive buffer, once a byte came in.
    received: Option<u8>,
    /// The cycle a master's byte started, while it is under way.
    started: Option<u64>,
    slave: Slave,
    /// The cycle at which SPIF last rose.
    raised_at: u64,
}

pub type Spi = Async<Regs>;

/// The SPI with its registers where `layout` has them, requesting `vector`,
/// on the first wires, or on the one that REMAP selects where there are two
/// (`remap.rs`).
pub fn placed((wires, other): (Wires, Option<Wires>), layout: Layout, vector: u32) -> Spi {
    let slave = Slave {
        edges: 0,
        received: 0,
        seen: Time::ZERO,
        sck: Level::Floating,
        last_edge: None,
        miso: Drive::Unknown,
        driven: Drive::HighZ,
        slept: None,
    };
    let regs = Regs {
        wires,
        sets: other.map(|other| [wires, other]),
        layout,
        vector,
        spcr: 0,
        spi2x: false,
        spif: false,
        wcol: false,
        seen: 0,
        shift: 0,
        received: None,
        started: None,
        slave,
        raised_at: 0,
    };
    Async::new(regs, behaviour)
}

async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wires = cx.regs(|regs| regs.wires);
        let (sck, ss) =
            cx.nets(|nets, _| (nets.input_net(wires.sck_in), nets.input_net(wires.ss_in)));
        match cx.regs(|regs| regs.mode()) {
            Mode::Off => cx.written().await,
            Mode::Master if cx.regs(|regs| regs.started.is_some()) => master_byte(&cx).await,
            Mode::Master => {
                first([cx.written(), cx.changed(ss), cx.changed(wires.ss_output)]).await;
                cx.access(Regs::ss_check);
            }
            Mode::Slave => {
                first([cx.written(), cx.changed(sck), cx.changed(ss)]).await;
                cx.access(|regs, bus| {
                    if let Err(fault) = regs.catch_up(bus) {
                        bus.fault(fault);
                    }
                });
            }
        }
    }
}

/// Shift a master's byte, from the cycle it started, and end it with SPIF
/// set and what came in in the receive buffer.
async fn master_byte(cx: &Cx<Regs>) {
    let (wires, spcr, start, out, half) = cx.regs(|regs| {
        (regs.wires, regs.spcr, regs.started.unwrap_or(0), regs.shift, regs.half_period())
    });
    let ss = cx.nets(|nets, _| nets.input_net(wires.ss_in));
    let idle = spcr & CPOL != 0;
    let cpha = spcr & CPHA != 0;
    let order = |index: u64| if spcr & DORD != 0 { index } else { 7 - index };
    let bit = |index: u64| drive_of(out >> order(index) & 1 != 0);
    if !cpha {
        cx.drive(wires.mosi, bit(0));
    }
    let mut samples = [0; 8];
    for edge in 1..=16 {
        let cycle = start + edge * half;
        while cx.now() < cycle {
            first([cx.until(cycle), cx.changed(ss), cx.changed(wires.ss_output)]).await;
            if cx.access(|regs, bus| regs.ss_selects(bus.nets, bus.time())) {
                cx.regs(|regs| regs.started = None);
                cx.fault(PeripheralFault::Unmodelled {
                    what: "SS pulled low during a byte of the SPI as master",
                });
                return;
            }
        }
        let leading = edge % 2 == 1;
        cx.drive(wires.sck, drive_of(leading != idle));
        let index = (edge - 1) / 2;
        if leading == cpha {
            if cpha {
                cx.drive(wires.mosi, bit(index));
            } else if index < 7 {
                cx.drive(wires.mosi, bit(index + 1));
            }
        } else {
            samples[index as usize] = cycle;
        }
    }
    let received = cx.nets(|nets, clock| {
        let mut received = 0;
        for (index, &cycle) in samples.iter().enumerate() {
            let time = clock.time_of_edge(cycle);
            let level = nets.reading_at(wires.miso_in, time);
            if let Some(finding) =
                Finding::unclear_input(level, nets.input_net(wires.miso_in), time, BY)
            {
                cx.report(finding);
            }
            received |= u8::from(level == Level::High) << order(index as u64);
        }
        received
    });
    let now = cx.now();
    cx.regs(|regs| {
        regs.started = None;
        regs.receive(received, now);
    });
}

/// A bit as a drive.
fn drive_of(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// A cycle of the system clock, at the cycle being processed.
fn cycle_time(clock: &Clock, cycle: u64) -> Time {
    clock.time_of_edge(cycle + 1) - clock.time_of_edge(cycle)
}

impl Regs {
    fn mode(&self) -> Mode {
        match (self.spcr & SPE != 0, self.spcr & MSTR != 0) {
            (false, _) => Mode::Off,
            (true, true) => Mode::Master,
            (true, false) => Mode::Slave,
        }
    }

    /// Half a period of a master's SCK, in cycles of the system clock: the
    /// division of table 19-5 halved.
    fn half_period(&self) -> u64 {
        let division = match (self.spi2x, self.spcr & SPR) {
            (false, 0b00) => 4,
            (false, 0b01) => 16,
            (false, 0b10) => 64,
            (false, _) => 128,
            (true, 0b00) => 2,
            (true, 0b01) => 8,
            (true, 0b10) => 32,
            (true, _) => 64,
        };
        division / 2
    }

    fn busy(&self) -> bool {
        self.started.is_some() || self.slave.edges != 0
    }

    /// Put a byte that came in in the shift register and the receive
    /// buffer, and set SPIF.
    fn receive(&mut self, byte: u8, cycle: u64) {
        self.shift = byte;
        self.received = Some(byte);
        self.raise(cycle);
    }

    fn raise(&mut self, cycle: u64) {
        self.spif = true;
        self.raised_at = cycle;
    }

    fn spsr(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.spif, SPIF) | bit(self.wcol, WCOL) | bit(self.spi2x, SPI2X)
    }

    /// An access to SPDR, which clears the flags a read of SPSR found set.
    fn access_spdr(&mut self) {
        if self.seen & SPIF != 0 {
            self.spif = false;
        }
        if self.seen & WCOL != 0 {
            self.wcol = false;
        }
        self.seen = 0;
    }

    // ---- SS ----

    /// Whether SS, as an input, selects the SPI at `time`: as master
    /// whether it makes it a slave, as slave whether it is selected. As an
    /// output, it never does. A floating SS, or one at a level nobody
    /// knows, is a finding, and selects nothing.
    fn ss_selects_reporting(
        &self,
        nets: &Nets,
        time: Time,
        report: &mut impl FnMut(Finding<()>),
    ) -> bool {
        if self.mode() == Mode::Master && nets.level_at(self.wires.ss_output, time) == Level::High {
            return false;
        }
        let level = nets.reading_at(self.wires.ss_in, time);
        if let Some(finding) =
            Finding::unclear_input(level, nets.input_net(self.wires.ss_in), time, BY)
        {
            report(finding);
        }
        level == Level::Low
    }

    /// [`Regs::ss_selects_reporting`], without the findings.
    fn ss_selects(&self, nets: &Nets, time: Time) -> bool {
        self.ss_selects_reporting(nets, time, &mut |_| {})
    }

    /// A master whose SS is an input driven low becomes a slave, with SPIF
    /// set (section 19.3.2).
    fn ss_check(&mut self, cx: &mut BusCx) {
        if self.mode() != Mode::Master {
            return;
        }
        let mut findings = Vec::new();
        let selected =
            self.ss_selects_reporting(cx.nets, cx.time(), &mut |finding| findings.push(finding));
        for finding in findings {
            cx.report(finding);
        }
        if selected {
            self.spcr &= !MSTR;
            self.raise(cx.cycle);
            self.switch(cx);
        }
    }

    // ---- slave ----

    /// The bit of the shift register that goes out first.
    fn first_out(&self) -> Drive {
        let first = if self.spcr & DORD != 0 { 0 } else { 7 };
        drive_of(self.shift >> first & 1 != 0)
    }

    /// Take the edges of SCK up to now, and drive MISO as the selection
    /// says.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.mode() != Mode::Slave || self.slave.slept.is_some() {
            return Ok(());
        }
        let now = cx.time();
        let unseen = (Bound::Excluded(self.slave.seen), Bound::Included(now));
        for Change { time, to: level, .. } in cx.nets.reading_changes_in(self.wires.sck_in, unseen)
        {
            self.slave.seen = time;
            let previous = std::mem::replace(&mut self.slave.sck, level);
            if level != previous {
                self.edge(time, level, previous, cx)?;
            }
        }
        let mut findings = Vec::new();
        let selected =
            self.ss_selects_reporting(cx.nets, now, &mut |finding| findings.push(finding));
        for finding in findings {
            cx.report(finding);
        }
        if !selected && self.slave.edges != 0 {
            // Section 19.3.1: "the SPI slave will immediately reset the send
            // and receive logic, and drop any partially received data".
            self.slave.edges = 0;
            self.slave.miso = self.first_out();
        }
        let drive = if selected { self.slave.miso } else { Drive::Unknown };
        if drive != self.slave.driven {
            self.slave.driven = drive;
            cx.drive(self.wires.miso, drive);
        }
        Ok(())
    }

    /// Take what became of SCK and SS since `slept`, as clkI/O runs again. See
    /// the module's "In the sleep modes other than idle".
    fn wake(&mut self, slept: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let asleep = (Bound::Excluded(slept), Bound::Included(now));
        let edges = cx.nets.reading_changes_in(self.wires.sck_in, asleep);
        let mut unseen = edges.filter(|change| self.ss_selects(cx.nets, change.time));
        let lost = unseen.nth(1).map(|change| change.time);
        let mut selects = cx.nets.reading_changes_in(self.wires.ss_in, asleep);
        let deselected = selects.any(|change| change.to != Level::Low);
        if let Some(time) = lost {
            cx.report(Finding::clock_stopped(time, "the SPI as a selected slave"));
        }
        if deselected {
            self.slave.edges = 0;
            self.slave.miso = self.first_out();
        }
        self.slave.seen = now;
        self.slave.last_edge = None;
        let level = cx.nets.reading_at(self.wires.sck_in, now);
        let previous = std::mem::replace(&mut self.slave.sck, level);
        if level != previous {
            self.edge(now, level, previous, cx)?;
        }
        self.catch_up(cx)
    }

    /// A change of SCK at `time` from `previous` to `level`.
    fn edge(
        &mut self,
        time: Time,
        level: Level,
        previous: Level,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let mut findings = Vec::new();
        let selected =
            self.ss_selects_reporting(cx.nets, time, &mut |finding| findings.push(finding));
        let sck = cx.nets.input_net(self.wires.sck_in);
        if selected && let Some(finding) = Finding::unclear_input(level, sck, time, BY) {
            findings.push(finding);
        }
        for finding in findings {
            cx.report(finding);
        }
        if selected {
            scl_erratum::check(sck, cx);
        }
        let plain = |level: Level| matches!(level, Level::High | Level::Low);
        if !selected || !plain(level) || !plain(previous) {
            return Ok(());
        }
        // Section 19.2 asks for SCK low and high "Longer than 2 CPU clock
        // cycles", but section 19.5.2 has a slave "only ensured to work at
        // fosc/4 or lower", whose halves are 2 cycles. Only shorter halves
        // break both.
        if let Some(last) = self.slave.last_edge
            && time - last < cycle_time(cx.clock, cx.cycle) * 2
        {
            cx.report(Finding::clock_frequency(sck, time, BY));
        }
        self.slave.last_edge = Some(time);
        let leading = (level == Level::High) != (self.spcr & CPOL != 0);
        if self.slave.edges == 0 {
            if !leading {
                return Err(PeripheralFault::Unmodelled {
                    what: "a byte of the SPI as slave that starts with SCK away from CPOL's idle \
                           level",
                });
            }
            self.slave.received = 0;
        }
        self.slave.edges += 1;
        let order = |index: u8| if self.spcr & DORD != 0 { index } else { 7 - index };
        let index = (self.slave.edges - 1) / 2;
        let shift = self.shift;
        let bit = |index: u8| drive_of(shift >> order(index) & 1 != 0);
        let cpha = self.spcr & CPHA != 0;
        if leading == cpha {
            if cpha {
                self.slave.miso = bit(index);
            } else if index < 7 {
                self.slave.miso = bit(index + 1);
            }
        } else {
            let mosi = cx.nets.input_net(self.wires.mosi_in);
            let level = cx.nets.reading_before(self.wires.mosi_in, time);
            if let Some(finding) = Finding::unclear_input(level, mosi, time, BY) {
                cx.report(finding);
            }
            self.slave.received |= u8::from(level == Level::High) << order(index);
        }
        if self.slave.edges == 16 {
            self.slave.edges = 0;
            self.receive(self.slave.received, cx.cycle);
            self.slave.miso = self.first_out();
        }
        Ok(())
    }

    // ---- pins ----

    /// SPE or MSTR changed: take the pins over as the mode has them (table
    /// 19-1). A master's SCK idles at CPOL's level, and its MOSI is at a
    /// level nobody knows until the first byte. A slave starts between
    /// bytes.
    fn switch(&mut self, cx: &mut BusCx) {
        let mode = self.mode();
        let on = |set: bool| if set { Drive::High } else { Drive::HighZ };
        cx.drive(self.wires.master, on(mode == Mode::Master));
        cx.drive(self.wires.slave, on(mode == Mode::Slave));
        let (sck, mosi) = match mode {
            Mode::Master => (drive_of(self.spcr & CPOL != 0), Drive::Unknown),
            _ => (Drive::HighZ, Drive::HighZ),
        };
        cx.drive(self.wires.sck, sck);
        cx.drive(self.wires.mosi, mosi);
        self.started = None;
        self.slave.edges = 0;
        self.slave.driven = Drive::HighZ;
        cx.drive(self.wires.miso, Drive::HighZ);
        if mode == Mode::Slave {
            let now = cx.time();
            self.slave.seen = now;
            self.slave.sck = cx.nets.reading_at(self.wires.sck_in, now);
            self.slave.last_edge = None;
            self.slave.miso = self.first_out();
        }
    }

    // ---- registers ----

    fn spcr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let changed = self.spcr ^ value;
        if self.busy() && changed & !SPIE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "changing SPCR other than SPIE during a byte of the SPI",
            });
        }
        let mode = self.mode();
        self.spcr = value;
        if self.mode() != mode {
            self.switch(cx);
        } else if self.mode() == Mode::Master && changed & CPOL != 0 {
            cx.drive(self.wires.sck, drive_of(value & CPOL != 0));
        } else if self.mode() == Mode::Slave && changed & DORD != 0 && self.slave.edges == 0 {
            self.slave.miso = self.first_out();
        }
        self.ss_check(cx);
        Ok(())
    }

    fn spdr_write(&mut self, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        self.access_spdr();
        if self.spcr & SPE == 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "writing SPDR with the SPI disabled (SPCR SPE)",
            });
        }
        if self.busy() {
            // Section 19.5.2: "The WCOL bit is set if the SPI Data Register
            // (SPDR) is written during a data transfer."
            self.wcol = true;
            return Ok(());
        }
        self.shift = value;
        match self.mode() {
            Mode::Master => self.started = Some(cycle),
            _ => self.slave.miso = self.first_out(),
        }
        Ok(())
    }

    fn spdr_read(&mut self) -> Result<u8, PeripheralFault> {
        self.access_spdr();
        self.received.ok_or(PeripheralFault::Undefined {
            what: "reading SPDR before a byte came in (section 19.5.3: undefined)",
        })
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.spif && self.spcr & SPIE != 0 && self.raised_at < cycle;
        u64::from(requested) << self.vector
    }

    /// Entering the handler clears SPIF (section 19.5.2).
    pub fn acknowledge(&mut self, vector: u32) -> bool {
        vector == self.vector && std::mem::take(&mut self.spif)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.catch_up(cx)?;
        let value = match self.layout.model(addr as u16) {
            SPCR => self.spcr,
            SPSR => {
                let spsr = self.spsr();
                self.seen = spsr & (SPIF | WCOL);
                spsr
            }
            SPDR => self.spdr_read()?,
            _ => unreachable!("not an SPI register: {addr:#x}"),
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
        self.catch_up(cx)?;
        let value = value as u8;
        match self.layout.model(addr as u16) {
            SPCR => self.spcr_write(value, cx)?,
            // Only SPI2X can be written: SPIF and WCOL are read-only, and
            // the reserved bits read as 0.
            SPSR => self.spi2x = value & SPI2X != 0,
            SPDR => self.spdr_write(value, cx.cycle)?,
            _ => unreachable!("not an SPI register: {addr:#x}"),
        }
        self.catch_up(cx)
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        Regs::acknowledge(self, vector)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let raised = self.spif;
        if let Some(slept) = self.slave.slept.take() {
            self.wake(slept, cx)?;
        }
        if sleep::stops_io(mode) && self.mode() == Mode::Slave {
            self.catch_up(cx)?;
            self.slave.slept = Some(cx.time());
        }
        Ok(self.spif != raised)
    }

    /// See `power.rs` and `remap.rs`.
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some((sets, other)) = self.sets.zip(remap::moved(signal)) {
            if self.mode() != Mode::Off {
                return Err(PeripheralFault::Undefined {
                    what: "moving the pins of the enabled SPI (REMAP SPIMAP)",
                });
            }
            self.wires = sets[usize::from(other)];
        }
        match self.mode() {
            Mode::Master if signal == power::STOP => {
                cx.report(Finding::clock_stopped(cx.time(), "an enabled SPI"));
            }
            Mode::Slave if signal == power::STOP => {
                return Err(PeripheralFault::Unmodelled {
                    what: "stopping the clock of the SPI as a slave (PRR PRSPI, SPCR SPE, MSTR)",
                });
            }
            _ => {}
        }
        Ok(())
    }
}
