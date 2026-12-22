//! SPI, the serial peripheral interface of the STM32C0 and G0, as a
//! controller: RM0490 rev 6 chapter 27 and RM0444 rev 6 chapter 35, in
//! Motorola mode. The sections cited are RM0490's.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function shifts frames out on the
//! signals `<name>_SCK` and `<name>_MOSI` and in from `<name>_MISO`, which
//! the GPIO ports route to pins in alternate-function mode.
//!
//! Frames (sections 27.5.6 and 27.5.9): a frame has DS + 1 bits, 4 to 16,
//! shifted MSB first, or LSB first with LSBFIRST. Its bits come from
//! TXFIFO, one byte for a frame of up to 8 bits and two, the low one first,
//! for a longer one. SPIx_DR takes a byte, or a half-word that holds two
//! frames of up to 8 bits ("data packing"). A word access to a register
//! covers it and the 16 bits after it, so it acts as a half-word one. TXFIFO
//! and RXFIFO hold four bytes each. The controller starts a frame once TXFIFO
//! holds one, with SPE and MSTR set, and frames follow each other while TXFIFO
//! has more. Each received frame goes to RXFIFO, or is lost with OVR set if it
//! does not fit. TXE is set while TXFIFO holds two bytes or fewer, and RXNE
//! while RXFIFO holds a byte with FRXTH, or two bytes without. BSY is set
//! from when TXFIFO takes data until the last frame ends. FTLVL and FRLVL
//! give the FIFOs' levels, in quarters.
//!
//! Timing: SCK runs at fPCLK / 2^(BR + 1), so each half of its period is
//! 2^BR PCLK periods. A frame starts the cycle after its data is in
//! TXFIFO, or as the frame before it ends. With CPHA clear, MOSI has the
//! first bit from the start, and each bit lasts a period, captured at the
//! leading edge of SCK and shifted at the trailing one. With CPHA set, the
//! first half period is idle, and each bit is shifted at a leading edge and
//! captured at the trailing edge that follows. The controller reads MISO
//! as it was at the capture edge, with the changes that reached it at that
//! edge, and has the bit a cycle later. A frame goes to RXFIFO once its
//! last bit is in: at the frame's last edge, or the cycle after with CPHA,
//! as that edge captures it. A floating MISO, or one at a level nobody
//! knows, is a finding, and the bit reads as 0 if it is allowed.
//! MOSI is at a level nobody knows from SPE until the first frame, and
//! keeps the last bit of a frame until the next one.
// TODO: measure on hardware how many cycles pass from the write of SPIx_DR
// to the first edge of SCK, what MOSI does between frames and before the
// first, and when the controller samples MISO. The model: the cycle after
// the write, a half period of SCK later with CPHA set; the last bit, and
// unknown before the first; at the capture edge. Not checked: tsu(MI) and
// th(MI) of DS13867 table 62, as MISO comes through the GPIO, which passes
// signals on at clock edges.
//!
//! NSS (section 27.5.5): with SSM, SSI gives the internal NSS, and the
//! NSS pin is free. A controller whose internal NSS is low sets MODF,
//! which clears SPE and MSTR (section 27.5.11). Without SSM, and with SSOE,
//! the controller drives NSS low while SPE is set.
//!
//! The interrupt is TXE & TXEIE, RXNE & RXNEIE, or OVR or MODF with ERRIE,
//! from the edge after the flag rises (table 136).
//!
//! DMA (section 27.5.9): TXE with TXDMAEN requests a write of SPIx_DR on the
//! signal `<name>_TX_DMA`, and RXNE with RXDMAEN a read on `<name>_RX_DMA`,
//! which the DMAMUX routes to the DMA (see [`crate::dmamux`]). The DMA's
//! access has the size of its channel's PSIZE, so a half-word packs two
//! frames of up to 8 bits, as it does from the CPU.
//!
//! Not modelled, and a fault: target mode, I2S, CRC, an odd number of packed
//! frames by DMA (LDMA_TX, LDMA_RX), TI mode, NSS pulse mode, half-duplex
//! (BIDIMODE) and receive-only mode (RXONLY), hardware NSS as an input of a
//! controller, which is for more than one controller, changes that sections
//! 27.5.6 and 27.9 rule out while SPE is set or a frame is under way,
//! clearing SPE before the transfer ends, a write to SPIx_DR that TXFIFO has
//! no room for, a read that RXFIFO has too little for, and a byte access to
//! SPIx_DR with frames over 8 bits or to another register (section 27.9).

use std::collections::VecDeque;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::dmamux::Requests;
use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const SR: u32 = 0x08;
    pub const DR: u32 = 0x0C;
    pub const CRCPR: u32 = 0x10;
    pub const RXCRCR: u32 = 0x14;
    pub const TXCRCR: u32 = 0x18;
    pub const I2SCFGR: u32 = 0x1C;
    pub const I2SPR: u32 = 0x20;
}

// SPIx_CR1, section 27.9.1.
pub const CPHA: u32 = 1 << 0;
pub const CPOL: u32 = 1 << 1;
pub const MSTR: u32 = 1 << 2;
pub const BR: u32 = 0b111 << 3;
pub const SPE: u32 = 1 << 6;
pub const LSBFIRST: u32 = 1 << 7;
pub const SSI: u32 = 1 << 8;
pub const SSM: u32 = 1 << 9;
pub const RXONLY: u32 = 1 << 10;
pub const CRCL: u32 = 1 << 11;
pub const CRCNEXT: u32 = 1 << 12;
pub const CRCEN: u32 = 1 << 13;
pub const BIDIOE: u32 = 1 << 14;
pub const BIDIMODE: u32 = 1 << 15;

// SPIx_CR2, section 27.9.2.
pub const RXDMAEN: u32 = 1 << 0;
pub const TXDMAEN: u32 = 1 << 1;
pub const SSOE: u32 = 1 << 2;
pub const NSSP: u32 = 1 << 3;
pub const FRF: u32 = 1 << 4;
pub const ERRIE: u32 = 1 << 5;
pub const RXNEIE: u32 = 1 << 6;
pub const TXEIE: u32 = 1 << 7;
pub const DS: u32 = 0xF << 8;
pub const FRXTH: u32 = 1 << 12;
pub const LDMA_RX: u32 = 1 << 13;
pub const LDMA_TX: u32 = 1 << 14;

// SPIx_SR, section 27.9.3.
pub const RXNE: u32 = 1 << 0;
pub const TXE: u32 = 1 << 1;
pub const MODF: u32 = 1 << 5;
pub const OVR: u32 = 1 << 6;
pub const BSY: u32 = 1 << 7;
pub const FRLVL: u32 = 0b11 << 9;
pub const FTLVL: u32 = 0b11 << 11;

/// I2SMOD in SPIx_I2SCFGR (section 27.9.8).
const I2SMOD: u32 = 1 << 11;

/// The bytes each FIFO holds: 32 bits (table 135).
const FIFO: usize = 4;

/// The bits of SPIx_CR1 whose features the model refuses, with what they
/// are.
const CR1_REFUSED: &[(u32, &str)] = &[
    (BIDIMODE | BIDIOE, "SPI half-duplex mode (BIDIMODE)"),
    (CRCEN | CRCNEXT, "SPI CRC (CRCEN, CRCNEXT)"),
    (RXONLY, "SPI receive-only mode (RXONLY)"),
];

/// The bits of SPIx_CR2 whose features the model refuses, with what they
/// are.
const CR2_REFUSED: &[(u32, &str)] = &[
    (LDMA_TX | LDMA_RX, "SPI DMA with an odd number of packed frames (LDMA_TX, LDMA_RX)"),
    (FRF, "SPI TI mode (FRF)"),
    (NSSP, "SPI NSS pulse mode (NSSP)"),
];

/// The registers of SPI1, with the reset values of section 27.9.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0x0700) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "CRCPR", offset: reg::CRCPR, reset: Some(0x0007) },
    ModelledRegister { name: "RXCRCR", offset: reg::RXCRCR, reset: Some(0) },
    ModelledRegister { name: "TXCRCR", offset: reg::TXCRCR, reset: Some(0) },
    ModelledRegister { name: "I2SCFGR", offset: reg::I2SCFGR, reset: Some(0) },
    ModelledRegister { name: "I2SPR", offset: reg::I2SPR, reset: Some(0x0002) },
];

pub type Spi = Async<Regs>;

/// Add an SPI interface, with its SCK, MOSI, MISO and NSS signals.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let mut output = |signal: &str| {
        let net = cx.signal(&format!("{name}_{signal}"));
        cx.sim.add_driver(net, INTERNAL)
    };
    let (sck, mosi, nss) = (output("SCK"), output("MOSI"), output("NSS"));
    let miso = cx.signal(&format!("{name}_MISO"));
    let &[irq] = description.interrupts.as_slice() else { panic!("SPI1 has one interrupt") };
    let pins = Pins { sck, mosi, nss, miso };
    let requests = Requests::add(name, cx);
    let regs = Regs::new(description, cx.gate(name), irq, pins, requests);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Wait for a frame to send, and send it and those that follow it.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        while !cx.regs(|regs| regs.has_frame()) {
            cx.written().await;
        }
        // Clearing SPE, or MODF, stops the frames, and the pins with them.
        let _: Result<(), Disabled> = Shifter::new(&cx).run().await;
    }
}

/// SPE was cleared, so the frames stopped short.
struct Disabled;

/// The controller during a run of frames, with the settings of SPIx_CR1
/// and SPIx_CR2, which do not change while it is busy.
struct Shifter<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the run began.
    enabled: u64,
    pins: Pins,
    /// Half a period of SCK, in cycles of HCLK.
    half: u64,
    /// SCK's idle level, CPOL.
    idle: bool,
    cpha: bool,
    lsb_first: bool,
    bits: u32,
}

impl<'a> Shifter<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        let (cr1, bits, pclk, enabled, pins) =
            cx.regs(|regs| (regs.cr1, regs.bits(), regs.pclk, regs.enabled, regs.pins));
        Shifter {
            cx,
            enabled,
            pins,
            half: pclk << ((cr1 & BR) >> 3),
            idle: cr1 & CPOL != 0,
            cpha: cr1 & CPHA != 0,
            lsb_first: cr1 & LSBFIRST != 0,
            bits,
        }
    }

    /// Whether SPE is still set, as when the run began.
    fn check(&self) -> Result<(), Disabled> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) { Ok(()) } else { Err(Disabled) }
    }

    /// Wait until `cycle`.
    async fn until(&self, cycle: u64) -> Result<(), Disabled> {
        loop {
            self.check()?;
            if self.cx.now() >= cycle {
                return Ok(());
            }
            first([self.cx.until(cycle), self.cx.written()]).await;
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
            (nets.level_at(self.pins.miso, time), time)
        });
        let finding = Finding::unclear_input(level, self.pins.miso, time, "an SPI controller");
        if let Some(finding) = finding {
            self.cx.report(finding);
        }
        level == Level::High
    }

    /// Send frames while TXFIFO has them, from the cycle after now.
    async fn run(&self) -> Result<(), Disabled> {
        let mut start = self.cx.now() + 1;
        loop {
            self.until(start).await?;
            let Some(out) = self.cx.access(|regs, bus| {
                let frame = regs.noting(bus.cycle, Regs::take_frame);
                regs.drive_requests(bus);
                frame
            }) else {
                break;
            };
            let received = self.frame(start, out).await?;
            self.cx.access(|regs, bus| {
                regs.noting(bus.cycle, |regs| regs.receive(received));
                regs.drive_requests(bus);
            });
            start += 2 * u64::from(self.bits) * self.half;
        }
        self.cx.access(|regs, bus| regs.noting(bus.cycle, |regs| regs.shifting = false));
        Ok(())
    }

    /// Shift one frame, starting at `start`, which is now, out of `out`,
    /// and return what came in. Returns once the last bit is in: at the
    /// last edge of the frame, or the cycle after with CPHA, as that edge
    /// captures it.
    async fn frame(&self, start: u64, out: u16) -> Result<u16, Disabled> {
        let mut received = 0;
        // The last capture, whose bit is read once its cycle has passed.
        let mut captured: Option<(u32, u64)> = None;
        let mut read = |captured: &mut Option<(u32, u64)>| {
            if let Some((shift, cycle)) = captured.take()
                && self.miso_at(cycle)
            {
                received |= 1 << shift;
            }
        };
        for index in 0..self.bits {
            let shift = if self.lsb_first { index } else { self.bits - 1 - index };
            let bit = out >> shift & 1 != 0;
            let leading = start + (2 * u64::from(index) + 1) * self.half;
            let trailing = leading + self.half;
            if !self.cpha {
                // The trailing edge of the bit before shifted this one.
                self.drive(self.pins.mosi, bit);
            }
            self.until(leading).await?;
            read(&mut captured);
            self.drive(self.pins.sck, !self.idle);
            if self.cpha {
                self.drive(self.pins.mosi, bit);
            } else {
                captured = Some((shift, leading));
            }
            self.until(trailing).await?;
            read(&mut captured);
            self.drive(self.pins.sck, self.idle);
            if self.cpha {
                captured = Some((shift, trailing));
            }
        }
        if let Some((_, cycle)) = captured {
            self.until(cycle + 1).await?;
            read(&mut captured);
        }
        Ok(received)
    }
}

/// The controller's drivers on SCK, MOSI and NSS, and the MISO signal.
#[derive(Clone, Copy)]
struct Pins {
    sck: DriverId,
    mosi: DriverId,
    nss: DriverId,
    miso: NetId,
}

/// The registers, the FIFOs and the flags.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    pins: Pins,
    requests: Requests,
    cr1: u32,
    cr2: u32,
    crcpr: u32,
    i2scfgr: u32,
    i2spr: u32,
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    /// A frame is under way, or the next one is about to start.
    shifting: bool,
    ovr: bool,
    /// SPIx_DR was read since OVR was set: a read of SPIx_SR clears it.
    ovr_read: bool,
    modf: bool,
    /// SPIx_SR was accessed since MODF was set: a write to SPIx_CR1 clears
    /// it.
    modf_seen: bool,
    /// HCLK cycles per PCLK period, from when SPE was set.
    pclk: u64,
    /// Counts SPE being set or cleared, so that a run of frames can tell
    /// that SPE was cleared since it began.
    enabled: u64,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    requested_before: bool,
    changed_at: u64,
}

impl Regs {
    fn new(
        description: &PeripheralDescription,
        gate: Gate,
        irq: u32,
        pins: Pins,
        requests: Requests,
    ) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            irq,
            pins,
            requests,
            cr1: 0,
            cr2: 0x0700,
            crcpr: 0x0007,
            i2scfgr: 0,
            i2spr: 0x0002,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            shifting: false,
            ovr: false,
            ovr_read: false,
            modf: false,
            modf_seen: false,
            pclk: 1,
            enabled: 0,
            requested_before: false,
            changed_at: 0,
        }
    }

    /// The bits of a frame, from DS.
    fn bits(&self) -> u32 {
        ((self.cr2 & DS) >> 8) + 1
    }

    /// The bytes a frame takes in the FIFOs.
    fn frame_bytes(&self) -> usize {
        if self.bits() > 8 { 2 } else { 1 }
    }

    fn running(&self) -> bool {
        self.cr1 & (SPE | MSTR) == SPE | MSTR
    }

    /// Whether the controller has a frame to send.
    fn has_frame(&self) -> bool {
        self.running() && self.tx.len() >= self.frame_bytes()
    }

    /// Move the next frame from TXFIFO to the shift register, if there is
    /// one to send.
    fn take_frame(&mut self) -> Option<u16> {
        if !self.has_frame() {
            return None;
        }
        self.shifting = true;
        let low = self.tx.pop_front().expect("a frame is there");
        let high = if self.frame_bytes() == 2 { self.tx.pop_front().expect("a frame") } else { 0 };
        Some(u16::from_le_bytes([low, high]))
    }

    /// Put a received frame in RXFIFO, or lose it with OVR set (section
    /// 27.5.11).
    fn receive(&mut self, frame: u16) {
        let bytes = frame.to_le_bytes();
        let bytes = &bytes[..self.frame_bytes()];
        if self.ovr || self.rx.len() + bytes.len() > FIFO {
            self.ovr = true;
            return;
        }
        self.rx.extend(bytes);
    }

    fn txe(&self) -> bool {
        self.tx.len() <= FIFO / 2
    }

    fn rxne(&self) -> bool {
        let threshold = if self.cr2 & FRXTH != 0 { 1 } else { 2 };
        self.rx.len() >= threshold
    }

    fn busy(&self) -> bool {
        self.shifting || (self.running() && !self.tx.is_empty())
    }

    /// A FIFO's level as FTLVL and FRLVL give it: empty, a quarter, a
    /// half, or full, which section 27.9.3 says FTLVL is above a half.
    fn level(fifo: &VecDeque<u8>) -> u32 {
        fifo.len().min(3) as u32
    }

    fn sr(&self) -> u32 {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        bit(self.rxne(), RXNE)
            | bit(self.txe(), TXE)
            | bit(self.modf, MODF)
            | bit(self.ovr, OVR)
            | bit(self.busy(), BSY)
            | Regs::level(&self.rx) << 9
            | Regs::level(&self.tx) << 11
    }

    // ---- interrupts ----

    fn request(&self) -> bool {
        let on = |bits: u32| self.cr2 & bits != 0;
        (self.txe() && on(TXEIE))
            || (self.rxne() && on(RXNEIE))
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

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.request() } else { self.requested_before };
        if requested { 1 << self.irq } else { 0 }
    }

    /// Drive the DMA requests that changed: TXE with TXDMAEN, and RXNE with
    /// RXDMAEN (section 27.5.9).
    fn drive_requests(&mut self, cx: &mut BusCx) {
        let on = |bit: u32| self.cr2 & bit != 0;
        let levels = [self.txe() && on(TXDMAEN), self.rxne() && on(RXDMAEN)];
        for (driver, drive) in self.requests.changes(levels) {
            cx.drive(driver, drive);
        }
    }

    // ---- pins ----

    /// Drive the pins as SPE, MSTR and NSS's settings ask, outside a frame:
    /// SCK idle, MOSI unknown, and NSS low with SSOE, while SPE is set.
    /// Otherwise the pins are released (section 27.5.9, "Communication
    /// diagrams", note 1).
    fn enable_pins(&mut self, on: bool, cx: &mut BusCx) {
        let (sck, mosi, nss) = if on {
            let level = |high: bool| if high { Drive::High } else { Drive::Low };
            let nss = if self.cr2 & SSOE != 0 { Drive::Low } else { Drive::HighZ };
            (level(self.cr1 & CPOL != 0), Drive::Unknown, nss)
        } else {
            (Drive::HighZ, Drive::HighZ, Drive::HighZ)
        };
        cx.drive(self.pins.sck, sck);
        cx.drive(self.pins.mosi, mosi);
        cx.drive(self.pins.nss, nss);
    }

    // ---- registers ----

    fn read_register(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::SR => {
                if self.ovr_read {
                    // Section 27.5.11: "Clearing the OVR bit is done by a read
                    // access to the SPI_DR register followed by a read access
                    // to the SPI_SR register."
                    self.ovr = false;
                    self.ovr_read = false;
                }
                let sr = self.sr();
                self.modf_seen |= self.modf;
                sr
            }
            reg::DR => self.read_dr(size)?,
            reg::CRCPR => self.crcpr,
            reg::RXCRCR | reg::TXCRCR => {
                return Err(PeripheralFault::Unmodelled { what: "the SPI CRC registers" });
            }
            reg::I2SCFGR => self.i2scfgr,
            reg::I2SPR => self.i2spr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Take a byte from RXFIFO, or two for a half-word.
    fn read_dr(&mut self, size: Size) -> Result<u32, PeripheralFault> {
        let bytes = if size == Size::Byte { 1 } else { 2 };
        if bytes < self.frame_bytes() {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte read of SPIx_DR with frames of more than 8 bits",
            });
        }
        if self.rx.len() < bytes {
            return Err(PeripheralFault::Unmodelled {
                what: "reading SPIx_DR with too little in RXFIFO",
            });
        }
        let low = self.rx.pop_front().expect("RXFIFO has it");
        let high = if bytes == 2 { self.rx.pop_front().expect("RXFIFO has it") } else { 0 };
        self.ovr_read |= self.ovr;
        Ok(u32::from(u16::from_le_bytes([low, high])))
    }

    /// Put a byte in TXFIFO, or two for a half-word.
    fn write_dr(&mut self, value: u32, size: Size) -> Result<(), PeripheralFault> {
        let bytes = if size == Size::Byte { 1 } else { 2 };
        if bytes < self.frame_bytes() {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte write to SPIx_DR with frames of more than 8 bits",
            });
        }
        if self.tx.len() + bytes > FIFO {
            return Err(PeripheralFault::Unmodelled { what: "writing SPIx_DR with TXFIFO full" });
        }
        // Section 27.9.4: "Unused bits are ignored when writing to the
        // register".
        let mask = (1u32 << self.bits()) - 1;
        let value = if bytes == 2 && self.frame_bytes() == 1 {
            value & (mask | mask << 8)
        } else {
            value & mask
        };
        self.tx.extend(&(value as u16).to_le_bytes()[..bytes]);
        Ok(())
    }

    /// A change that section 27.9 allows only while SPE is clear.
    fn while_disabled(&self, changed: u32, what: &'static str) -> Result<(), PeripheralFault> {
        if self.cr1 & SPE != 0 && changed != 0 {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    /// A change that section 27.9 allows only while no frame is under way.
    fn while_idle(&self, changed: u32, what: &'static str) -> Result<(), PeripheralFault> {
        if self.busy() && changed != 0 {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    fn write_cr1(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some(&(_, what)) = CR1_REFUSED.iter().find(|&&(bits, _)| value & bits != 0) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        let changed = self.cr1 ^ value;
        // Section 27.5.6: "Prior to changing the CPOL/CPHA bits the SPI must
        // be disabled by resetting the SPE bit."
        self.while_disabled(changed & (CPOL | CPHA), "changing CPOL or CPHA while SPE is set")?;
        self.while_idle(
            changed & (BR | MSTR | LSBFIRST),
            "changing BR, MSTR or LSBFIRST while SPI is busy",
        )?;
        if changed & SPE != 0 && value & SPE == 0 && self.busy() {
            // Section 27.5.9: when "the SPI is disabled at the master
            // transmitter while a frame transaction is ongoing or next data
            // frame is stored in TXFIFO, the SPI behavior is not guaranteed."
            return Err(PeripheralFault::Unmodelled {
                what: "clearing SPE while a frame is under way or waits in TXFIFO",
            });
        }
        let mut value = value;
        if self.modf {
            if self.modf_seen {
                self.modf = false;
                self.modf_seen = false;
            } else {
                // Section 27.5.11: "hardware does not allow the SPE and MSTR
                // bits to be set while the MODF bit is set".
                value &= !(SPE | MSTR);
            }
        }
        if value & SPE != 0 && value & MSTR == 0 {
            return Err(PeripheralFault::Unmodelled { what: "SPI target mode (SPE without MSTR)" });
        }
        if value & SPE != 0 && value & SSM == 0 && self.cr2 & SSOE == 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "hardware NSS as an input of an SPI controller (SSM and SSOE clear)",
            });
        }
        let was_on = self.cr1 & SPE != 0;
        self.cr1 = value;
        if value & (SPE | MSTR | SSM) == SPE | MSTR | SSM && value & SSI == 0 {
            self.mode_fault();
        }
        let on = self.cr1 & SPE != 0;
        if on != was_on {
            self.switch(on, cx);
        }
        Ok(())
    }

    /// A controller whose internal NSS is low: MODF, and SPE and MSTR
    /// cleared (section 27.5.11).
    fn mode_fault(&mut self) {
        self.modf = true;
        self.modf_seen = false;
        self.cr1 &= !(SPE | MSTR);
    }

    /// SPE set or cleared: hold PCLK for the shifter, and drive or release
    /// the pins.
    fn switch(&mut self, on: bool, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.hold_pclk(on);
        shared.gates.hold(self.gate, on);
        self.pclk = shared.clocks.apb_divider();
        self.enabled += 1;
        self.shifting = false;
        self.enable_pins(on, cx);
    }

    fn write_cr2(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & 1 << 15 != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of SPIx_CR2" });
        }
        if let Some(&(_, what)) = CR2_REFUSED.iter().find(|&&(bits, _)| value & bits != 0) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        // Section 27.9.2: "If software attempts to write one of the “Not
        // used” values, they are forced to the value “0111” (8-bit)".
        let value = if value & DS < 3 << 8 { value & !DS | 7 << 8 } else { value };
        let changed = self.cr2 ^ value;
        self.while_disabled(changed & SSOE, "changing SSOE while SPE is set")?;
        self.while_idle(changed & DS, "changing DS while SPI is busy")?;
        self.cr2 = value;
        Ok(())
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CR1 => self.write_cr1(value, cx)?,
            reg::CR2 => self.write_cr2(value)?,
            // The flags are read-only but for CRCERR, which only CRC sets.
            reg::SR => self.modf_seen |= self.modf,
            reg::DR => self.write_dr(value, size)?,
            reg::CRCPR => self.crcpr = value,
            reg::RXCRCR | reg::TXCRCR => {}
            reg::I2SCFGR => {
                if value & I2SMOD != 0 {
                    return Err(PeripheralFault::Unmodelled { what: "I2S mode (I2SMOD)" });
                }
                self.i2scfgr = value;
            }
            reg::I2SPR => self.i2spr = value,
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// The offset of the register an access is to. A word covers a 16-bit
    /// register and the 16 bits after it, which section 27.9's accesses by
    /// words take.
    fn check_access(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "an SPI interface with its clock disabled in RCC",
            });
        }
        let offset = addr - self.base;
        if offset & 3 != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to a reserved half of an SPI register",
            });
        }
        if size == Size::Byte && offset != reg::DR {
            // Section 27.9: "The peripheral registers can be accessed by
            // half-words (16-bit) or words (32-bit). SPI_DR in addition can
            // be accessed by 8-bit access."
            return Err(PeripheralFault::Unmodelled {
                what: "a byte access to an SPI register other than DR",
            });
        }
        Ok(offset)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let result = self
            .check_access(addr, size, cx)
            .and_then(|offset| self.noting(cx.cycle, |regs| regs.read_register(offset, size)));
        self.drive_requests(cx);
        result
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let result = self.check_access(addr, size, cx).and_then(|offset| {
            if size == Size::Word && value >> 16 != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved bit of an SPI register",
                });
            }
            let cycle = cx.cycle;
            self.noting(cycle, |regs| regs.write_register(offset, value, size, cx))
        });
        self.drive_requests(cx);
        result
    }
}

/// Each access drives the DMA requests that it changes.
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().release(self.gate);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
