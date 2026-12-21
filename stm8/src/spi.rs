//! The STM8S's SPI, in full-duplex mode, as master or slave. RM0016 rev 14,
//! chapter 20.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`]. The SPI drives the nets `SPI.SCK`, `SPI.MOSI`
//! and `SPI.MISO`, which the ports give the pins that carry them (see
//! [`crate::gpio`]), and reads those pins and NSS's, whatever their ports
//! do with them. Which pins those are, the AFR bits of OPT2 decide (see
//! [`crate::remap`]): enabling the SPI with SCK, MOSI or MISO on no pin is not
//! modelled, and a fault. While SPE is clear it drives none of them. As master
//! it drives SCK and MOSI and reads MISO. As slave it reads SCK and MOSI, and
//! drives MISO while it is selected (section 20.3.2, note).
//!
//! A byte goes out of the Tx buffer and comes into the Rx buffer through an
//! 8-bit shift register, MSB first, or LSB first with LSBFIRST (section
//! 20.3.1). TXE is set when the Tx buffer moves to the shift register, and
//! RXNE "on the last sampling clock edge" (section 20.3.5). A byte that
//! arrives with RXNE or OVR set is lost, and sets OVR (section 20.3.9). A
//! read of DR clears RXNE, and one of SR after it clears OVR. CPHA clear
//! samples the first edge of each bit and shifts the next at the second.
//! CPHA set shifts at the first edge and samples at the second.
//!
//! # Master
//!
//! SCK runs at fMASTER / 2^(BR + 1), so each half of its period is 2^BR
//! cycles. It idles at CPOL's level from SPE on. A byte written to DR while
//! the SPI is idle starts 2 cycles after the write, when BSY is set ("a 2
//! CPU clock period delay between the write operation to SPI_DR and the BSY
//! bit setting", section 20.3.5, note 1), and its first edge comes a half
//! period later. With CPHA clear, MOSI has the first bit from the start. A
//! byte waiting in the Tx buffer as one ends starts at once, so that BSY
//! stays set. The master reads MISO as it was at the sampling edge, with
//! the changes that reached it at that edge, and has the bit a cycle later:
//! a floating MISO, or one at a level nobody knows, is a finding. MOSI is at
//! a level nobody knows from SPE until the first byte, and keeps the last
//! bit of a byte until the next.
// TODO: measure on hardware when the first edge of SCK follows the write
// of DR, what MOSI does before the first byte, and when RXNE rises against
// the last sampling edge. The model: a half period after BSY rises,
// unknown, and a cycle after.
//!
//! The internal NSS is SSI with SSM set, and the NSS pin without (section
//! 20.3.1). A master whose internal NSS is low sets MODF, which clears SPE
//! and MSTR and releases the pins (section 20.3.9). MODF stays set until an
//! access to SR is followed by a write to CR1, and until then SPE and MSTR
//! cannot be set.
//!
//! # Slave
//!
//! A slave is selected while its internal NSS is low. It takes each edge
//! of the SCK pin at the time it changed, and samples MOSI as it was just
//! before that edge. The first edge of a byte moves the Tx buffer to the
//! shift register and sets BSY, which the last clears. Between bytes MISO
//! has the first bit of the Tx buffer, and during one the bits of the shift
//! register, each from the edge that shifts it. A byte for which DR was not
//! written puts a level nobody knows on MISO, as "The software must have
//! written the data to be sent before the SPI master device initiates the
//! transfer" (section 20.3.5). SCK edges closer than a cycle of fMASTER, the
//! slave's highest frequency of fMASTER / 2 (section 20.2), are a finding.
// TODO: measure on hardware when a slave's MISO changes after SCK, and
// what it has between bytes. The model: at the cycle that sees the edge,
// and the first bit of the Tx buffer.
//!
//! The interrupt is TXE & TXIE, RXNE & RXIE, OVR or MODF with ERRIE, from
//! the cycle after the flag rises (section 20.3.11).
//!
//! The registers work only while the SPI's gate in CLK_PCKENR1 is open.
//! Closing it while a master has SPE set is a finding. Behind a closed gate
//! or in Halt mode, which stops fMASTER, a master holds where it was, and
//! "communication resumes when the device is woken up" (section 20.3.10
//! table 45). Stopping a slave's clock faults, as table 45 has a slave go on
//! detecting SCK in Halt mode, which the model does not. See
//! [`crate::gate`]. A mode fault that the NSS pin causes clears SPE between
//! register accesses, which cannot change what the gate holds, so that
//! holds until the next access to the SPI's registers.
//!
//! Not modelled, and a fault: CRC, 1-line bidirectional mode (BDM),
//! receive-only mode (RXONLY), the wakeup from Halt, which is not modelled,
//! reserved bits, writing DR with SPE or TXE clear, changing CPOL or CPHA
//! with SPE set, changing BR, LSBFIRST or MSTR during a byte, changing MSTR
//! with SPE set, clearing SPE during a byte or with one waiting, a slave
//! deselected during a byte, and a slave's byte that starts with SCK away
//! from CPOL's idle level. Hardware NSS on a chip whose option bytes put NSS
//! on no pin, and a read of RXCRCR or TXCRCR, whose reset values the sources
//! disagree on, are undefined.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time};
use microsim_core::{Finding, PeripheralFault};

use crate::description::ModelledRegister;
use crate::gate::{Gate, Hold};
use crate::remap::Route;

const CR1: u32 = 0x00;
const CR2: u32 = 0x01;
const ICR: u32 = 0x02;
const SR: u32 = 0x03;
const DR: u32 = 0x04;
const CRCPR: u32 = 0x05;
const RXCRCR: u32 = 0x06;
const TXCRCR: u32 = 0x07;

/// The SPI's registers, from RM0016 rev 14 section 20.4 and table 47.
///
/// DS6120 rev 15, DS7147 rev 10, DS5855 rev 16 and DS5839 rev 13 give them in
/// table 8 or 9. RM0016 has RXCRCR and TXCRCR reset to 0x00 (sections 20.4.7
/// and 20.4.8), the datasheets to 0xFF.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: CR1, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: CR2, reset: Some(0x00) },
    ModelledRegister { name: "ICR", offset: ICR, reset: Some(0x00) },
    ModelledRegister { name: "SR", offset: SR, reset: Some(TXE) },
    ModelledRegister { name: "DR", offset: DR, reset: Some(0x00) },
    ModelledRegister { name: "CRCPR", offset: CRCPR, reset: Some(0x07) },
    ModelledRegister { name: "RXCRCR", offset: RXCRCR, reset: None },
    ModelledRegister { name: "TXCRCR", offset: TXCRCR, reset: None },
];

// SPI_CR1's bits. Section 20.4.1.
const LSBFIRST: u8 = 1 << 7;
const SPE: u8 = 1 << 6;
const BR: u8 = 0b111 << 3;
const MSTR: u8 = 1 << 2;
const CPOL: u8 = 1 << 1;
const CPHA: u8 = 1 << 0;

// SPI_CR2's bits. Section 20.4.2. BDOE does nothing without BDM.
const SSM: u8 = 1 << 1;
const SSI: u8 = 1 << 0;
const CR2_UNMODELLED: &[(u8, &str)] = &[
    (1 << 7, "1-line bidirectional mode (CR2.BDM)"),
    (0b11 << 4, "CRC (CR2.CRCEN, CRCNEXT)"),
    (1 << 3, "setting a reserved bit of CR2"),
    (1 << 2, "receive-only mode (CR2.RXONLY)"),
];

// SPI_ICR's bits. Section 20.4.3. WKIE does nothing, as WKUP is only set
// in Halt mode, which is not modelled.
const TXIE: u8 = 1 << 7;
const RXIE: u8 = 1 << 6;
const ERRIE: u8 = 1 << 5;
const ICR_RESERVED: u8 = 0x0F;

// SPI_SR's bits. Section 20.4.4. CRCERR and WKUP are never set.
const BSY: u8 = 1 << 7;
const OVR: u8 = 1 << 6;
const MODF: u8 = 1 << 5;
const TXE: u8 = 1 << 1;
const RXNE: u8 = 1 << 0;

/// What the SPI reports itself as, in findings.
const BY: &str = "the SPI";

/// The SPI's drivers on its output nets, and the pins it reads, by the AFR
/// bits of OPT2: see [`crate::remap`].
#[derive(Clone, Debug)]
pub struct Pins {
    pub sck: DriverId,
    pub mosi: DriverId,
    pub miso: DriverId,
    /// The pins that carry SPI_SCK, SPI_MOSI and SPI_MISO, and SPI_NSS.
    pub sck_pin: Route,
    pub mosi_pin: Route,
    pub miso_pin: Route,
    pub nss_pin: Route,
}

/// The SPI's drivers, and the nets of the pins it reads with the AFR bits
/// the FLASH loaded.
#[derive(Clone, Copy, Debug)]
struct Wires {
    sck: DriverId,
    mosi: DriverId,
    miso: DriverId,
    sck_pin: NetId,
    mosi_pin: NetId,
    miso_pin: NetId,
    /// The pin that carries SPI_NSS, if one does.
    nss_pin: Option<NetId>,
}

/// What a slave is doing.
#[derive(Clone, Copy, Debug)]
struct Slave {
    /// The edges of the byte under way: 0 between bytes, up to 16.
    edges: u8,
    /// The byte being shifted out, if DR was written for it.
    out: Option<u8>,
    /// The bits shifted in so far.
    received: u8,
    /// The time of the last change of the SCK pin taken.
    seen: Time,
    /// SCK's level after that change.
    sck: Level,
    /// The time of the last edge of SCK.
    last_edge: Option<Time>,
    /// What MISO has, while the slave is selected.
    miso: Drive,
    /// What the driver on MISO was last asked to do.
    driven: Drive,
}

/// The SPI's registers and flags.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    gate: Gate,
    irq: u32,
    routes: Pins,
    pins: Wires,
    /// The AFR bits put SPI_SCK, SPI_MOSI or SPI_MISO on no pin.
    unrouted: bool,
    cr1: u8,
    cr2: u8,
    icr: u8,
    crcpr: u8,
    /// The Tx buffer, while TXE is clear.
    tdr: Option<u8>,
    /// The cycle of the last write to DR.
    written_at: u64,
    /// The Rx buffer.
    rdr: u8,
    rxne: bool,
    ovr: bool,
    /// DR was read since OVR was set: a read of SR clears it.
    ovr_read: bool,
    modf: bool,
    /// SR was accessed since MODF was set: a write to CR1 clears it.
    modf_seen: bool,
    /// A master's byte is under way, or the next is about to start.
    shifting: bool,
    slave: Slave,
    /// What stopping its clock does to the SPI, as of the last register
    /// access.
    held: Hold,
    /// Counts SPE being set or cleared, so that what runs can tell that it
    /// changed.
    enabled: u64,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    requested_before: bool,
    changed_at: u64,
}

pub type Spi = Async<Regs>;

/// The SPI at `base`, behind `gate`, requesting IRQ `irq`, on `pins`. None
/// if SPI_SCK, SPI_MOSI or SPI_MISO is on no pin with the option bytes as
/// shipped.
pub fn new(base: u32, gate: Gate, irq: u32, pins: Pins) -> Option<Spi> {
    let wires = Wires {
        sck: pins.sck,
        mosi: pins.mosi,
        miso: pins.miso,
        sck_pin: pins.sck_pin.at(0)?,
        mosi_pin: pins.mosi_pin.at(0)?,
        miso_pin: pins.miso_pin.at(0)?,
        nss_pin: pins.nss_pin.at(0),
    };
    let slave = Slave {
        edges: 0,
        out: None,
        received: 0,
        seen: Time::ZERO,
        sck: Level::Floating,
        last_edge: None,
        miso: Drive::Unknown,
        driven: Drive::HighZ,
    };
    let regs = Regs {
        base,
        gate,
        irq,
        routes: pins,
        pins: wires,
        unrouted: false,
        cr1: 0,
        cr2: 0,
        icr: 0,
        crcpr: 0x07,
        tdr: None,
        written_at: 0,
        rdr: 0,
        rxne: false,
        ovr: false,
        ovr_read: false,
        modf: false,
        modf_seen: false,
        shifting: false,
        slave,
        held: Hold::Idle,
        enabled: 0,
        requested_before: false,
        changed_at: 0,
    };
    Some(Async::new(regs, behaviour))
}

/// What the SPI is set to be.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Off,
    Master,
    Slave,
}

async fn behaviour(cx: Cx<Regs>) {
    loop {
        let (mode, enabled) = cx.regs(|regs| (regs.mode(), regs.enabled));
        match mode {
            Mode::Off => cx.written().await,
            Mode::Master if cx.regs(|regs| regs.has_byte()) => {
                // Clearing SPE, or MODF, stops the bytes.
                let _: Result<(), Disabled> = Shifter::new(&cx).run().await;
            }
            Mode::Master => {
                let nss = cx.regs(|regs| regs.hardware_nss());
                first(std::iter::once(cx.written()).chain(nss.map(|net| cx.changed(net)))).await;
                cx.access(|regs, bus| regs.noting(bus.cycle, |regs| regs.check_nss(bus)));
            }
            Mode::Slave => {
                let pins = cx.regs(|regs| regs.pins);
                let nss = cx.regs(|regs| regs.hardware_nss());
                let waits = [cx.written(), cx.changed(pins.sck_pin)];
                first(waits.into_iter().chain(nss.map(|net| cx.changed(net)))).await;
                if cx.regs(|regs| regs.enabled == enabled) {
                    cx.access(|regs, bus| {
                        let result = regs.noting(bus.cycle, |regs| regs.catch_up(bus));
                        if let Err(fault) = result {
                            bus.fault(fault);
                        }
                    });
                }
            }
        }
    }
}

/// SPE was cleared, so the bytes stopped short.
struct Disabled;

/// The master during a run of bytes, with the settings of CR1, which do
/// not change while it is busy.
struct Shifter<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the run began.
    enabled: u64,
    pins: Wires,
    nss: Option<NetId>,
    /// Half a period of SCK, in cycles of fMASTER.
    half: u64,
    /// SCK's idle level, CPOL.
    idle: bool,
    cpha: bool,
    lsb_first: bool,
}

impl<'a> Shifter<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        let (cr1, enabled, pins, nss) =
            cx.regs(|regs| (regs.cr1, regs.enabled, regs.pins, regs.hardware_nss()));
        Shifter {
            cx,
            enabled,
            pins,
            nss,
            half: 1 << ((cr1 & BR) >> 3),
            idle: cr1 & CPOL != 0,
            cpha: cr1 & CPHA != 0,
            lsb_first: cr1 & LSBFIRST != 0,
        }
    }

    /// Whether SPE is still set, as when the run began.
    fn check(&self) -> Result<(), Disabled> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) { Ok(()) } else { Err(Disabled) }
    }

    /// Wait until `cycle`, watching hardware NSS for a mode fault.
    async fn until(&self, cycle: u64) -> Result<(), Disabled> {
        loop {
            self.check()?;
            if self.cx.now() >= cycle {
                return Ok(());
            }
            let waits = [self.cx.until(cycle), self.cx.written()];
            first(waits.into_iter().chain(self.nss.map(|net| self.cx.changed(net)))).await;
            self.cx.access(|regs, bus| regs.noting(bus.cycle, |regs| regs.check_nss(bus)));
        }
    }

    fn drive(&self, driver: DriverId, high: bool) {
        self.cx.drive(driver, if high { Drive::High } else { Drive::Low });
    }

    /// MISO as it was at the edge of `cycle`, which has passed, as a bit:
    /// with every change that reached it at that edge. A floating MISO, or
    /// one at a level nobody knows, is a finding, and reads as 0 if the
    /// finding is allowed.
    fn miso_at(&self, cycle: u64) -> bool {
        let (level, time) = self.cx.nets(|nets, clock| {
            let time = clock.time_of_edge(cycle);
            (nets.level_at(self.pins.miso_pin, time), time)
        });
        if let Some(finding) = Finding::unclear_input(level, self.pins.miso_pin, time, BY) {
            self.cx.report(finding);
        }
        level == Level::High
    }

    /// Send bytes while the Tx buffer has them: the first 2 cycles after
    /// the write to DR, and each that follows as the one before ends.
    async fn run(&self) -> Result<(), Disabled> {
        let mut start = self.cx.regs(|regs| regs.written_at) + 2;
        loop {
            self.until(start).await?;
            let Some(out) = self.cx.access(|regs, bus| regs.noting(bus.cycle, Regs::take_byte))
            else {
                break;
            };
            self.byte(start, out).await?;
            start += 16 * self.half;
        }
        self.cx.access(|regs, bus| regs.noting(bus.cycle, |regs| regs.shifting = false));
        Ok(())
    }

    /// Shift one byte, starting at `start`, out of `out`, and put what
    /// comes in in the Rx buffer a cycle after its last sampling edge.
    async fn byte(&self, start: u64, out: u8) -> Result<(), Disabled> {
        let order = |index: u64| if self.lsb_first { index } else { 7 - index };
        let bit = |index: u64| out >> order(index) & 1 != 0;
        let mut received = 0;
        if !self.cpha {
            self.drive(self.pins.mosi, bit(0));
        }
        for edge in 1..=16 {
            let cycle = start + edge * self.half;
            self.until(cycle).await?;
            let leading = edge % 2 == 1;
            self.drive(self.pins.sck, leading != self.idle);
            // The bit of this period of SCK.
            let index = (edge - 1) / 2;
            if leading == self.cpha {
                if self.cpha {
                    self.drive(self.pins.mosi, bit(index));
                } else if index < 7 {
                    self.drive(self.pins.mosi, bit(index + 1));
                }
                continue;
            }
            self.until(cycle + 1).await?;
            received |= u8::from(self.miso_at(cycle)) << order(index);
            if index == 7 {
                self.cx.access(|regs, bus| regs.noting(bus.cycle, |regs| regs.receive(received)));
            }
        }
        Ok(())
    }
}

/// The level a net had just before `time`, leaving out a change at `time`
/// itself.
fn level_before(nets: &Nets, net: NetId, time: Time) -> Level {
    let history = nets.history(net);
    let index = history.partition_point(|&(changed, _)| changed < time);
    history[index.saturating_sub(1)].1
}

/// A bit as a drive.
fn drive_of(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// A cycle of fMASTER, at the cycle being processed.
fn cycle_time(clock: &Clock, cycle: u64) -> Time {
    clock.time_of_edge(cycle + 1) - clock.time_of_edge(cycle)
}

impl Regs {
    fn mode(&self) -> Mode {
        match (self.cr1 & SPE != 0, self.cr1 & MSTR != 0) {
            (false, _) => Mode::Off,
            (true, true) => Mode::Master,
            (true, false) => Mode::Slave,
        }
    }

    /// Look up the pins with the AFR bits the FLASH loaded. One on no pin
    /// keeps its last, which [`Regs::unrouted`] keeps the SPI from using.
    fn wire(&mut self, cx: &BusCx) {
        let [sck, mosi, miso] =
            [&self.routes.sck_pin, &self.routes.mosi_pin, &self.routes.miso_pin]
                .map(|route| route.now(cx));
        self.unrouted = sck.is_none() || mosi.is_none() || miso.is_none();
        self.pins.sck_pin = sck.unwrap_or(self.pins.sck_pin);
        self.pins.mosi_pin = mosi.unwrap_or(self.pins.mosi_pin);
        self.pins.miso_pin = miso.unwrap_or(self.pins.miso_pin);
        self.pins.nss_pin = self.routes.nss_pin.now(cx);
    }

    /// The NSS pin, while the SPI is enabled and takes its internal NSS
    /// from it.
    fn hardware_nss(&self) -> Option<NetId> {
        if self.mode() == Mode::Off || self.cr2 & SSM != 0 {
            return None;
        }
        self.pins.nss_pin
    }

    fn txe(&self) -> bool {
        self.tdr.is_none()
    }

    fn busy(&self) -> bool {
        self.shifting || self.slave.edges != 0
    }

    /// Whether a master has a byte to send.
    fn has_byte(&self) -> bool {
        self.mode() == Mode::Master && self.tdr.is_some()
    }

    /// Move the Tx buffer to the shift register, which sets TXE, if a
    /// master has a byte to send.
    fn take_byte(&mut self) -> Option<u8> {
        if !self.has_byte() {
            return None;
        }
        self.shifting = true;
        self.tdr.take()
    }

    /// Put a received byte in the Rx buffer, or lose it with OVR set
    /// (section 20.3.9).
    fn receive(&mut self, byte: u8) {
        if self.rxne || self.ovr {
            self.ovr = true;
            return;
        }
        self.rdr = byte;
        self.rxne = true;
    }

    fn sr(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.busy(), BSY)
            | bit(self.ovr, OVR)
            | bit(self.modf, MODF)
            | bit(self.txe(), TXE)
            | bit(self.rxne, RXNE)
    }

    // ---- interrupts ----

    fn request(&self) -> bool {
        let on = |bits: u8| self.icr & bits != 0;
        (self.txe() && on(TXIE))
            || (self.rxne && on(RXIE))
            || ((self.ovr || self.modf) && on(ERRIE))
    }

    /// Change something at `cycle`, keeping the interrupt request from
    /// before for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.request();
        let result = change(self);
        if self.request() != before && self.changed_at != cycle {
            self.requested_before = before;
            self.changed_at = cycle;
        }
        result
    }

    // ---- NSS ----

    /// The level of the NSS pin at `time`, as the internal NSS. A floating
    /// pin, or one at a level nobody knows, is a finding, and selects
    /// nothing if the finding is allowed.
    fn nss_at(&self, nets: &Nets, time: Time, report: &mut impl FnMut(Finding<()>)) -> bool {
        let Some(net) = self.pins.nss_pin else { return true };
        let level = nets.level_at(net, time);
        if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
            report(finding);
        }
        level != Level::Low
    }

    /// The internal NSS at `time`: SSI with SSM, the NSS pin without.
    fn internal_nss(&self, nets: &Nets, time: Time, report: &mut impl FnMut(Finding<()>)) -> bool {
        if self.cr2 & SSM != 0 {
            return self.cr2 & SSI != 0;
        }
        self.nss_at(nets, time, report)
    }

    /// A master whose internal NSS is low: MODF, and SPE and MSTR cleared
    /// (section 20.3.9).
    fn check_nss(&mut self, cx: &mut BusCx) {
        if self.mode() != Mode::Master {
            return;
        }
        let mut findings = Vec::new();
        let high = self.internal_nss(cx.nets, cx.time(), &mut |finding| findings.push(finding));
        for finding in findings {
            cx.report(finding);
        }
        if !high {
            self.modf = true;
            self.modf_seen = false;
            self.cr1 &= !(SPE | MSTR);
            self.switch(false, cx);
        }
    }

    // ---- slave ----

    /// What a slave's MISO has between bytes: the first bit of the Tx
    /// buffer, or a level nobody knows.
    fn first_out(&self) -> Drive {
        let first = if self.cr1 & LSBFIRST != 0 { 0 } else { 7 };
        self.tdr.map_or(Drive::Unknown, |byte| drive_of(byte >> first & 1 != 0))
    }

    /// Take the edges of SCK up to now, and drive MISO as the selection
    /// says.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let changes: Vec<(Time, Level)> = cx
            .nets
            .history(self.pins.sck_pin)
            .iter()
            .copied()
            .filter(|&(time, _)| time > self.slave.seen && time <= now)
            .collect();
        for (time, level) in changes {
            self.slave.seen = time;
            let previous = std::mem::replace(&mut self.slave.sck, level);
            if level == previous {
                continue;
            }
            self.edge(time, level, previous, cx)?;
        }
        let mut findings = Vec::new();
        let high = self.internal_nss(cx.nets, now, &mut |finding| findings.push(finding));
        for finding in findings {
            cx.report(finding);
        }
        if high && self.slave.edges != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the SPI deselected as slave in the middle of a byte",
            });
        }
        let drive = if high { Drive::HighZ } else { self.slave.miso };
        if drive != self.slave.driven {
            self.slave.driven = drive;
            cx.drive(self.pins.miso, drive);
        }
        Ok(())
    }

    /// A change of the SCK pin at `time` from `previous` to `level`.
    fn edge(
        &mut self,
        time: Time,
        level: Level,
        previous: Level,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let mut findings = Vec::new();
        let high = self.internal_nss(cx.nets, time, &mut |finding| findings.push(finding));
        let selected = !high;
        if selected
            && let Some(finding) = Finding::unclear_input(level, self.pins.sck_pin, time, BY)
        {
            findings.push(finding);
        }
        for finding in findings {
            cx.report(finding);
        }
        let plain = |level: Level| matches!(level, Level::High | Level::Low);
        if !selected || !plain(level) || !plain(previous) {
            return Ok(());
        }
        if let Some(last) = self.slave.last_edge
            && time - last < cycle_time(cx.clock, cx.cycle)
        {
            cx.report(Finding::clock_frequency(self.pins.sck_pin, time, BY));
        }
        self.slave.last_edge = Some(time);
        let idle = self.cr1 & CPOL != 0;
        let leading = (level == Level::High) != idle;
        if self.slave.edges == 0 {
            if !leading {
                return Err(PeripheralFault::Unmodelled {
                    what: "a slave byte that starts with SCK away from CPOL's idle level",
                });
            }
            // The first edge moves the Tx buffer to the shift register.
            self.slave.out = self.tdr.take();
            self.slave.received = 0;
        }
        self.slave.edges += 1;
        let lsb_first = self.cr1 & LSBFIRST != 0;
        let order = |index: u8| if lsb_first { index } else { 7 - index };
        let index = (self.slave.edges - 1) / 2;
        let out = self.slave.out;
        let bit =
            |index: u8| out.map_or(Drive::Unknown, |byte| drive_of(byte >> order(index) & 1 != 0));
        let cpha = self.cr1 & CPHA != 0;
        if leading == cpha {
            if cpha {
                self.slave.miso = bit(index);
            } else if index < 7 {
                self.slave.miso = bit(index + 1);
            }
        } else {
            let level = level_before(cx.nets, self.pins.mosi_pin, time);
            if let Some(finding) = Finding::unclear_input(level, self.pins.mosi_pin, time, BY) {
                cx.report(finding);
            }
            self.slave.received |= u8::from(level == Level::High) << order(index);
            if index == 7 {
                self.receive(self.slave.received);
            }
        }
        if self.slave.edges == 16 {
            self.slave.edges = 0;
            self.slave.out = None;
            self.slave.miso = self.first_out();
        }
        Ok(())
    }

    // ---- pins ----

    /// SPE set or cleared: drive or release the pins. A
    /// master's SCK idles at CPOL's level and MOSI is at a level nobody
    /// knows (section 20.3.1, "Clock phase and clock polarity"). A slave
    /// drives MISO while it is selected.
    fn switch(&mut self, on: bool, cx: &mut BusCx) {
        self.enabled += 1;
        self.shifting = false;
        let master = on && self.cr1 & MSTR != 0;
        let (sck, mosi) = match master {
            true => (drive_of(self.cr1 & CPOL != 0), Drive::Unknown),
            false => (Drive::HighZ, Drive::HighZ),
        };
        cx.drive(self.pins.sck, sck);
        cx.drive(self.pins.mosi, mosi);
        cx.drive(self.pins.miso, Drive::HighZ);
        self.slave.driven = Drive::HighZ;
        self.slave.edges = 0;
        if on && !master {
            let now = cx.time();
            self.slave.seen = now;
            self.slave.sck = cx.nets.level_at(self.pins.sck_pin, now);
            self.slave.last_edge = None;
            self.slave.miso = self.first_out();
        }
    }

    // ---- registers ----

    /// A change that section 20.4.1 rules out while SPE is set.
    fn while_disabled(&self, changed: u8, what: &'static str) -> Result<(), PeripheralFault> {
        if self.cr1 & SPE != 0 && changed != 0 {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    /// A change that section 20.4.1 rules out "when the communication is
    /// ongoing".
    fn while_idle(&self, changed: u8, what: &'static str) -> Result<(), PeripheralFault> {
        if (self.busy() || (self.tdr.is_some() && self.cr1 & SPE != 0)) && changed != 0 {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    fn write_cr1(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let changed = self.cr1 ^ value;
        let stays_on = self.cr1 & value & SPE != 0;
        // Section 20.3.1, note 1: "Prior to changing the CPOL/CPHA bits the
        // SPI must be disabled by resetting the SPE bit."
        self.while_disabled(changed & (CPOL | CPHA), "changing CPOL or CPHA while SPE is set")?;
        self.while_idle(
            changed & (BR | MSTR | LSBFIRST),
            "changing BR, MSTR or LSBFIRST during a byte",
        )?;
        if stays_on && changed & MSTR != 0 {
            return Err(PeripheralFault::Unmodelled { what: "changing MSTR while SPE is set" });
        }
        if changed & SPE != 0 && value & SPE == 0 && (self.busy() || self.tdr.is_some()) {
            // Section 20.3.8: disabling the SPI during a transfer "can cause
            // the current transfer to be corrupted".
            return Err(PeripheralFault::Unmodelled {
                what: "clearing SPE during a byte, or with one waiting in DR",
            });
        }
        let mut value = value;
        if self.modf {
            if self.modf_seen {
                self.modf = false;
                self.modf_seen = false;
            } else {
                // Section 20.3.9: "hardware does not allow you to set the SPE
                // and MSTR bits while the MODF bit is set".
                value &= !(SPE | MSTR);
            }
        }
        if value & SPE != 0 && self.unrouted {
            return Err(PeripheralFault::Unmodelled {
                what: "the SPI enabled with SPI_SCK, SPI_MOSI or SPI_MISO on no pin, as the AFR \
                       bits of OPT2 have it",
            });
        }
        if value & SPE != 0 && self.cr2 & SSM == 0 && self.pins.nss_pin.is_none() {
            return Err(PeripheralFault::Undefined {
                what: "the SPI enabled with hardware NSS (SSM clear) on a chip whose option \
                       bytes put SPI_NSS on no pin",
            });
        }
        let was_on = self.cr1 & SPE != 0;
        self.cr1 = value;
        let on = value & SPE != 0;
        if on != was_on {
            self.switch(on, cx);
        }
        self.check_nss(cx);
        Ok(())
    }

    fn write_cr2(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some(&(_, what)) = CR2_UNMODELLED.iter().find(|&&(bits, _)| value & bits != 0) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        if value & SSM == 0 && self.cr1 & SPE != 0 && self.pins.nss_pin.is_none() {
            return Err(PeripheralFault::Undefined {
                what: "the SPI enabled with hardware NSS (SSM clear) on a chip whose option \
                       bytes put SPI_NSS on no pin",
            });
        }
        self.cr2 = value;
        self.check_nss(cx);
        Ok(())
    }

    fn write_sr(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if (self.ovr && value & OVR == 0) || (self.modf && value & MODF == 0) {
            return Err(PeripheralFault::Undefined {
                what: "writing 0 to SPI_SR.OVR or MODF, which RM0016 rev 14 section 20.4.4 \
                       marks rc_w0, but section 20.3.9 clears by a sequence of accesses",
            });
        }
        self.modf_seen |= self.modf;
        Ok(())
    }

    fn read_dr(&mut self) -> u8 {
        self.rxne = false;
        self.ovr_read |= self.ovr;
        self.rdr
    }

    fn write_dr(&mut self, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        if self.cr1 & SPE == 0 {
            return Err(PeripheralFault::Unmodelled { what: "writing DR while SPE is clear" });
        }
        if !self.txe() {
            // Section 20.3.5: "Otherwise, it will overwrite the data which was
            // previously written in the Tx buffer."
            return Err(PeripheralFault::Unmodelled {
                what: "writing DR while TXE is clear, over the byte waiting to be sent",
            });
        }
        self.tdr = Some(value);
        self.written_at = cycle;
        if self.mode() == Mode::Slave && self.slave.edges == 0 {
            self.slave.miso = self.first_out();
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
            CR2 => self.write_cr2(value, cx)?,
            ICR => {
                if value & ICR_RESERVED != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "setting a reserved bit of ICR",
                    });
                }
                self.icr = value;
            }
            SR => self.write_sr(value)?,
            DR => self.write_dr(value, cx.cycle)?,
            CRCPR => self.crcpr = value,
            // Read-only.
            RXCRCR | TXCRCR => {}
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        }
        Ok(())
    }

    fn read_register(&mut self, offset: u32) -> Result<u8, PeripheralFault> {
        Ok(match offset {
            CR1 => self.cr1,
            CR2 => self.cr2,
            ICR => self.icr,
            SR => {
                if self.ovr_read {
                    // Section 20.3.9: "Clearing the OVR bit is done by a read
                    // access to the SPI_DR register followed by a read access
                    // to the SPI_SR register."
                    self.ovr = false;
                    self.ovr_read = false;
                }
                self.modf_seen |= self.modf;
                self.sr()
            }
            DR => self.read_dr(),
            CRCPR => self.crcpr,
            RXCRCR | TXCRCR => {
                return Err(PeripheralFault::Undefined {
                    what: "a read of SPI_RXCRCR or TXCRCR, which RM0016 rev 14 says reset to \
                           0x00 and the datasheets to 0xFF",
                });
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        })
    }

    /// Check an access, which has to be a byte, with the gate open, and
    /// bring a slave up to now.
    fn prepare(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "an access wider than a byte" });
        }
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "an access with the SPI's clock gated off in CLK_PCKENR1",
            });
        }
        if self.mode() == Mode::Slave {
            self.catch_up(cx)?;
        }
        Ok(addr - self.base)
    }
}

impl Regs {
    /// Tell the gate what stopping its clock does to the SPI, at a
    /// register access.
    fn hold_gate(&mut self, cx: &mut BusCx) {
        let hold = self.hold();
        if hold != self.held {
            self.held = hold;
            self.gate.hold(cx, hold);
        }
    }

    /// What stopping its clock does to the SPI. See [`crate::gate`].
    fn hold(&self) -> Hold {
        match self.mode() {
            Mode::Off => Hold::Idle,
            Mode::Master => Hold::Working("SPI"),
            Mode::Slave => Hold::Unstoppable("stopping the SPI's clock in slave mode"),
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let cycle = cx.cycle;
        let result = self.noting(cycle, |regs| {
            let offset = regs.prepare(addr, size, cx)?;
            regs.read_register(offset)
        });
        self.hold_gate(cx);
        result.map(u32::from)
    }

    /// A write that sets up what is not modelled faults, and changes
    /// nothing. The pins are looked up again, as a write is what makes the
    /// SPI use them.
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
            regs.write_register(offset, value as u8, cx)
        });
        self.hold_gate(cx);
        result
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.request() } else { self.requested_before };
        u64::from(requested) << self.irq
    }

    /// Halt mode stops fMASTER: a master holds, and a slave faults, as the
    /// model does not have it go on in Halt mode and wake the chip. RM0016
    /// rev 14 section 20.3.10 table 45.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        match (mode, self.hold()) {
            (Some(_), Hold::Unstoppable(what)) => Err(PeripheralFault::Unmodelled { what }),
            _ => Ok(false),
        }
    }
}

#[cfg(test)]
mod tests;
