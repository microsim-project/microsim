//! SPI, the serial peripheral interface of the STM32C0, G0 and F3, as a
//! controller and as a target.
//!
//! RM0490 rev 6 chapter 27, RM0444 rev 6 chapter 35 and RM0316 rev 10 chapter
//! 30 describe it. The sections cited are RM0490's. The F3's differences are
//! at [`f3_add`].
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function shifts frames over the signals
//! `<name>_SCK`, `<name>_MOSI`, `<name>_MISO` and `<name>_NSS`, which the GPIO
//! ports route to pins in alternate-function mode. It drives those, and reads
//! the pins from the same names with `_IN` (see [`input_signal`]). What follows
//! has it as a controller in Motorola mode, the module `target` as a target,
//! with MSTR clear, and the module `ti` in TI mode, with FRF.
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
//! keeps the last bit of a frame until the next one. SCK cannot get faster than
//! the datasheets allow, which is half of the fastest PCLK (DS13867 rev 4 table
//! 62 and DS12232 rev 5 table 72).
// TODO: measure on hardware how many cycles pass from the write of SPIx_DR
// to the first edge of SCK, what MOSI does between frames and before the
// first, and when the controller samples MISO. The model: the cycle after
// the write, a half period of SCK later with CPHA set; the last bit, and
// unknown before the first; at the capture edge. Not checked: tsu(MI) and
// th(MI) of DS13867 table 62, as MISO comes through the GPIO, which passes
// signals on at clock edges.
//!
//! Directions (section 27.5.2): with RXONLY a controller only receives, and
//! releases MOSI. With BIDIMODE it uses MOSI alone, to send with BIDIOE and
//! to receive without. When it sends there, nothing goes to RXFIFO. When it
//! only receives, it does not wait for TXFIFO: frames follow each other from
//! SPE on, until SPE or RXONLY is cleared. The frame that is under way then
//! still comes in, with the pins held and BSY set until the cycle after its
//! end. That has to be before its last bit starts, as section 27.5.9 warns of
//! an "additional “dummy” data reading" after it, so later it is a fault.
//! Before its first bit is sampled, with RXNE just risen, it is a finding, as
//! BSY may stay set then (ES0568 rev 4 section 2.10.1, ES0418 rev 6 section
//! 2.14.1). If that is allowed, BSY clears as usual.
//!
//! NSS (section 27.5.5): with SSM, SSI gives the internal NSS, and the
//! NSS pin is free. A controller whose internal NSS is low sets MODF,
//! which clears SPE and MSTR (section 27.5.11). Without SSM, and with SSOE,
//! the controller drives NSS low while SPE is set. Without either, NSS is an
//! input, and low is a mode fault as with SSI. An NSS that floats is a finding.
//!
//! NSS pulses (section 27.5.12): with NSSP and without CPHA, an NSS that the
//! controller drives is high outside frames. It falls a period of SCK before
//! the edge that samples the first bit, rises a period after the one that
//! samples the last, and stays high for a period before the next frame, as
//! figure 293 has it. BSY stays set until then.
// TODO: check on hardware when BSY clears with NSS pulses, and what NSSP does
// with SSM set, where NSS has no pulses. Section 27.5.12 asks only for a
// controller with CPHA clear, so the model leaves the time for them between
// frames.
//!
//! The interrupt is TXE & TXEIE, RXNE & RXNEIE, or OVR, MODF, FRE or CRCERR
//! with ERRIE, from the edge after the flag rises (table 136).
//!
//! DMA (section 27.5.9): TXE with TXDMAEN requests a write of SPIx_DR on the
//! signal `<name>_TX_DMA`, and RXNE with RXDMAEN a read on `<name>_RX_DMA`,
//! which the DMAMUX routes to the DMA (see [`crate::dmamux`]), or on the F3
//! the DMA's fixed rows (see [`crate::dma`]). The DMA's
//! access has the size of its channel's PSIZE, so a half-word packs two
//! frames of up to 8 bits, as it does from the CPU. For an odd number of those,
//! LDMA_TX has the last half-word that the DMA writes send its low byte alone,
//! and LDMA_RX has RXNE rise with one byte for the last that it reads. The
//! model looks at what the channel has left as the SPI's registers or FIFOs
//! change, so the channel has to be enabled before SPE, as section 27.5.9 has
//! it.
// TODO: check on hardware what the high byte of the last half-word that the DMA
// reads has with LDMA_RX. The model gives 0.
//!
//! RCC may stop the clock of an SPI. A controller with frames to shift stands
//! still until the clock is back, which is a finding, and then goes on where it
//! was. With an APB prescaler above 1 that is a fault, as PCLK need not have an
//! edge where the controller goes on. So it is for a target with SPE set, as no
//! document says what one does with an SCK that runs meanwhile.
//!
//! A read of SPIx_DR that RXFIFO has too little for is a finding, as no
//! document says what it gives. Allowed, the missing bytes read as 0.
// TODO: check on hardware what a read of an empty RXFIFO gives.
//!
//! CRC (section 27.5.14): with CRCEN each data frame goes into SPIx_TXCRCR as
//! it goes out, and into SPIx_RXCRCR as it comes in, MSB first, with the
//! polynomial in SPIx_CRCPR. Both start at 0 as CRCEN is set. With CRCNEXT,
//! SPIx_TXCRCR goes out in a frame after those in TXFIFO, on a controller and
//! a target alike. The frame that comes in meanwhile goes to RXFIFO, and sets
//! CRCERR if it is not SPIx_RXCRCR. The first data frame after it starts both
//! CRCs again. A fault: CRCEN with frames other than of 8 or 16 bits, a CRC of
//! another length than the frames, an even polynomial, LSBFIRST, TI mode, a
//! receive-only mode or the DMA, and CRCNEXT once the last frame has ended.
//!
//! I2S (section 27.7): with I2SMOD, SPI1 of the C0 and G0 works as the module
//! [`i2s`] describes. It divides I2S1's kernel clock, which RCC allows to be
//! SYSCLK only, and with the AHB prescaler at 1, so that its cycles are HCLK's.
//! A target's CK may be up to 15 MHz as it sends and 48 MHz as it receives on
//! the C0 (DS13867 rev 4 table 63), and up to 64 × 192 kHz on the G0 (DS12232
//! rev 5 table 73). A fault: ASTRTEN, the other kernel clocks, a change of the
//! AHB prescaler while I2SE is set, and I2S on the F3, whose clock is its own.
//!
//! Not modelled, and a fault: frames of 4 and 5 bits in TI mode,
//! changes that sections 27.5.6 and 27.9 rule out while SPE is set or a frame
//! is under way, a change of the direction then, except to end RXONLY, clearing
//! SPE before a frame that a controller sends or a target only receives ends,
//! or with more in TXFIFO, setting it before the last frame of a receive-only
//! mode has, a write to SPIx_DR with TXE clear or in a receive-only mode, and a
//! byte access to SPIx_DR with frames over 8 bits or to another register
//! (section 27.9).

#[cfg(feature = "stm32f4")]
pub mod f4;
pub mod i2s;
mod target;
mod ti;
#[cfg(feature = "stm32u5")]
pub mod u5;

use std::collections::VecDeque;

use i2s::I2s;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, PeripheralFault};
use target::Target;

use crate::clocks::{Apb, apb_of};
use crate::dmamux::{Progress, Requests, request_line, request_of};
use crate::gate::{Gate, Hold};
use crate::{
    Context, Description, Direction, Model, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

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
pub const CRCNEXT: u32 = 1 << 12;
pub const CRCEN: u32 = 1 << 13;
pub const CRCL: u32 = 1 << 11;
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
pub const CRCERR: u32 = 1 << 4;
pub const MODF: u32 = 1 << 5;
pub const OVR: u32 = 1 << 6;
pub const BSY: u32 = 1 << 7;
pub const FRE: u32 = 1 << 8;
#[cfg(test)]
pub const FRLVL: u32 = 0b11 << 9;
#[cfg(test)]
pub const FTLVL: u32 = 0b11 << 11;

/// The bytes each FIFO holds: 32 bits (table 135).
const FIFO: usize = 4;

/// What reads of the inputs are reported as.
const BY: &str = "an SPI controller";

/// The model of an SPI interface, with its I2S registers where the
/// interface has I2S.
pub const MODEL: Model =
    Model { add, registers: REGISTERS, signals: SIGNALS, optional: I2S_REGISTERS, unraised: &[] };

/// The model of the G0's SPIs, which are as the C0's, but for an SPI without
/// I2S: see [`Regs::write_absent_i2s`].
pub(crate) const G0_MODEL: Model = Model { add: g0_add, ..MODEL };

/// The registers of an SPI interface, with the reset values of section 27.9,
/// but for those of I2S.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0x0700) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "CRCPR", offset: reg::CRCPR, reset: Some(0x0007) },
    ModelledRegister { name: "RXCRCR", offset: reg::RXCRCR, reset: Some(0) },
    ModelledRegister { name: "TXCRCR", offset: reg::TXCRCR, reset: Some(0) },
];

/// The registers of I2S, which an interface without I2S lacks: section 27.9
/// and RM0444 rev 6 table 205.
pub const I2S_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "I2SCFGR", offset: reg::I2SCFGR, reset: Some(0) },
    ModelledRegister { name: "I2SPR", offset: reg::I2SPR, reset: Some(0x0002) },
];

/// The signals of an SPI interface that the model has. I2S mode uses them for
/// its own, which share their pads: CK is SCK, WS NSS, SD MOSI and MCK MISO.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("SCK", Direction::Both),
    ("MOSI", Direction::Both),
    ("MISO", Direction::Both),
    ("NSS", Direction::Both),
];

/// Add an SPI interface of the STM32C0 or G0, with its SCK, MOSI, MISO and NSS
/// signals.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    variant_add(description, Variant::C0G0, Apb::One, false, cx);
}

/// Add an SPI interface of the STM32G0, whose SPIx_I2SCFGR and SPIx_I2SPR read
/// as 0 and ignore writes where it has no I2S.
fn g0_add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    variant_add(description, Variant::C0G0, Apb::One, true, cx);
}

/// Add an SPI interface of the STM32F3, on its APB.
///
/// RM0316 rev 10 chapter 30 has the C0's SPI, with SPIx_I2SCFGR bit 12
/// reserved. DocID026415 rev 5 table 74 allows a slower SCK than fPCLK / 2,
/// and ES0261 rev 5 does not have BSY stay set as SPE is cleared after RXNE
/// rises.
pub fn f3_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let apb = apb_of(chip, name).expect("an SPI is on an APB");
    let fast = matches!(name.as_str(), "SPI1" | "SPI4");
    variant_add(description, Variant::F3 { fast }, apb, false, cx);
}

/// The SPIs that share this model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Variant {
    /// The STM32C0's and G0's.
    C0G0,
    /// The STM32F3's: SPI1 and SPI4, which `fast` marks, may have an SCK up to
    /// 24 MHz, and SPI2 and SPI3 up to 18 MHz (DocID026415 rev 5 table 74).
    F3 { fast: bool },
}

/// Add an SPI interface. With `absent_i2s`, SPIx_I2SCFGR and SPIx_I2SPR of
/// one without I2S read as 0 and ignore writes.
fn variant_add(
    description: &PeripheralDescription,
    variant: Variant,
    apb: Apb,
    absent_i2s: bool,
    cx: &mut Context,
) {
    let name = &description.name;
    let output = |signal: &str| {
        let net = cx.signal(&format!("{name}_{signal}"));
        cx.sim.driver_add(net, INTERNAL)
    };
    let [sck, mosi, miso, nss] = ["SCK", "MOSI", "MISO", "NSS"].map(output);
    let input = |signal: &str| cx.signal(&format!("{name}_{}", input_signal(signal)));
    let [sck_in, mosi_in, miso_in, nss_in] = ["SCK", "MOSI", "MISO", "NSS"].map(input);
    let &[irq] = description.interrupts.as_slice() else {
        panic!("an SPI interface has one interrupt")
    };
    let pins = Pins { sck, mosi, miso, nss, sck_in, mosi_in, miso_in, nss_in };
    let requests = Requests::add(name, cx);
    let mut regs = Regs::new(description, cx.gate(name), irq, pins, requests, variant);
    regs.apb = apb;
    regs.absent_i2s = absent_i2s && !regs.has_i2s;
    if absent_i2s {
        // DS12232 rev 5 table 73: CK up to 64 × Fs, which is "Fsmax = 192 kHz".
        regs.i2s_fastest = [64 * 192_000; 2];
    }
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Wait for a frame to shift, and shift it and those that follow it.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        if cx.regs(|regs| regs.i2s.is_on()) {
            i2s::run(&cx).await;
            continue;
        }
        if cx.regs(|regs| regs.has_frame()) {
            // Clearing SPE, or MODF, stops the frames, and the pins with them.
            let _: Result<(), Disabled> = Shifter::new(&cx).run().await;
            continue;
        }
        if cx.regs(|regs| regs.is_target()) {
            target::follow(&cx).await;
            continue;
        }
        let nss = cx.regs(|regs| regs.watched_nss());
        if nss.is_some_and(|net| cx.level(net) == Level::Low) {
            cx.access(Regs::nss_check);
            continue;
        }
        let nss_changed = nss.map(|net| cx.changed(net));
        if first(nss_changed.into_iter().chain([cx.written()])).await.0 == 0 && nss.is_some() {
            cx.access(Regs::nss_check);
        }
    }
}

/// SPE was cleared, so the frames stopped short.
struct Disabled;

/// The controller during a run of frames, with the settings of SPIx_CR1
/// and SPIx_CR2 that do not change while it is busy.
struct Shifter<'a> {
    cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the run began.
    enabled: u64,
    pins: Pins,
    /// Half a period of SCK, in cycles of HCLK.
    half: u64,
    /// Whether the frames are those of TI mode.
    ti: bool,
    /// SCK's idle level, CPOL.
    idle: bool,
    cpha: bool,
    lsb_first: bool,
    bits: u32,
    /// The NSS signal, if a low level on it is a mode fault.
    nss: Option<NetId>,
    /// Whether NSS has a pulse between frames, and the time for one.
    pulses: bool,
    /// Whether the controller drives NSS.
    drives_nss: bool,
}

impl<'a> Shifter<'a> {
    fn new(cx: &'a Cx<Regs>) -> Self {
        let (format, bits, half, enabled) =
            cx.regs(|regs| (regs.format(), regs.bits(), regs.half(), regs.enabled));
        let (pins, nss) = cx.regs(|regs| (regs.pins, regs.watched_nss()));
        let (pulses, drives_nss) = cx.regs(|regs| (regs.pulses(), regs.drives_nss()));
        Shifter {
            cx,
            enabled,
            pins,
            nss,
            pulses,
            drives_nss,
            half,
            ti: cx.regs(|regs| regs.ti()),
            idle: format & CPOL != 0,
            cpha: format & CPHA != 0,
            lsb_first: format & LSBFIRST != 0,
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
            // First, as a change of NSS at `cycle` counts.
            let nss = self.nss.map(|net| self.cx.changed(net));
            let others = [self.cx.until(cycle), self.cx.written()];
            if first(nss.into_iter().chain(others)).await.0 == 0 && self.nss.is_some() {
                self.cx.access(Regs::nss_check);
            }
        }
    }

    fn drive(&self, driver: DriverId, high: bool) {
        self.cx.drive(driver, if high { Drive::High } else { Drive::Low });
    }

    /// `input` as it was at the edge of `cycle`, which has passed, as a bit:
    /// with every change that reached it at that edge. One that floats, or
    /// is at a level nobody knows, is a finding, and reads as 0 if the
    /// finding is allowed.
    fn bit_at(&self, input: NetId, cycle: u64) -> bool {
        let (level, time) = self.cx.nets(|nets, clock| {
            let time = clock.time_of_edge(cycle);
            (nets.level_at(input, time), time)
        });
        if let Some(finding) = Finding::unclear_input(level, input, time, BY) {
            self.cx.report(finding);
        }
        level == Level::High
    }

    /// Shift frames while there are any, from the cycle after now: while
    /// TXFIFO has them, or until a receive-only mode ends.
    async fn run(&self) -> Result<(), Disabled> {
        let end = if self.ti { self.ti_run().await? } else { self.motorola_run().await? };
        if self.cx.regs(|regs| regs.stopping) {
            // The pins are released after the last edge of SCK, not with it.
            self.until(end + 1).await?;
        }
        self.cx.access(|regs, bus| {
            regs.noting(bus, |regs, _| regs.shifting = false);
            if regs.stopping {
                regs.switch(false, bus);
            }
            regs.tell_gate(bus);
        });
        Ok(())
    }

    /// Take the next frame, if there is one.
    fn take(&self) -> Option<Frame> {
        self.cx.access(|regs, bus| {
            let frame = regs.noting(bus, |regs, _| regs.frame_take());
            regs.drive_requests(bus);
            frame
        })
    }

    /// Put what a frame received, if it did, in RXFIFO. SCK sampled its last
    /// bit at the cycle `sampled`, and the next frame starts at `next`.
    fn received(&self, frame: Option<u16>, sampled: u64, next: u64) {
        self.cx.access(|regs, bus| {
            regs.sampled = sampled;
            regs.frame_start = next;
            if let Some(frame) = frame {
                regs.noting(bus, |regs, _| regs.receive(frame));
                regs.drive_requests(bus);
            }
        });
    }

    /// Shift frames in Motorola mode while there are any, and return when the
    /// last ended, with its NSS pulse.
    async fn motorola_run(&self) -> Result<u64, Disabled> {
        let mut start = self.cx.now() + 1;
        loop {
            self.until(start).await?;
            let Some(frame) = self.take() else { return Ok(start) };
            if self.pulses {
                self.pulse(false);
                start += self.half;
            }
            self.cx.access(|regs, _| regs.frame_start = start);
            self.until(start).await?;
            let received = self.frame(start, frame).await?;
            let end = start + 2 * u64::from(self.bits) * self.half;
            // NSS rises half a period after the frame, and falls a period
            // later.
            start = if self.pulses { end + 3 * self.half } else { end };
            let sampled = if self.cpha { end } else { end - self.half };
            let next = if self.pulses { start + self.half } else { start };
            self.received(frame.input.map(|_| received), sampled, next);
            if self.pulses {
                self.until(end + self.half).await?;
                self.pulse(true);
            }
        }
    }

    /// Drive NSS, if the controller does.
    fn pulse(&self, high: bool) {
        if self.drives_nss {
            self.drive(self.pins.nss, high);
        }
    }

    /// Shift one frame, starting at `start`, which is now, and return what
    /// came in. Returns once the last bit is in: at the last edge of the frame,
    /// or the cycle after with CPHA, as that edge captures it.
    async fn frame(&self, start: u64, Frame { out, input }: Frame) -> Result<u16, Disabled> {
        let mut received = 0;
        // The last capture, whose bit is read once its cycle has passed.
        let mut captured: Option<(u32, u64)> = None;
        let mut read = |captured: &mut Option<(u32, u64)>| {
            if let Some((shift, cycle)) = captured.take()
                && input.is_some_and(|input| self.bit_at(input, cycle))
            {
                received |= 1 << shift;
            }
        };
        for index in 0..self.bits {
            let shift = if self.lsb_first { index } else { self.bits - 1 - index };
            let shift_out = || {
                if let Some(out) = out {
                    self.drive(self.pins.mosi, out >> shift & 1 != 0);
                }
            };
            let leading = start + (2 * u64::from(index) + 1) * self.half;
            let trailing = leading + self.half;
            if !self.cpha {
                // The trailing edge of the bit before shifted this one.
                shift_out();
            }
            self.until(leading).await?;
            read(&mut captured);
            self.drive(self.pins.sck, !self.idle);
            if self.cpha {
                shift_out();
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

/// A frame to shift.
#[derive(Clone, Copy)]
struct Frame {
    /// What goes out on MOSI, or None in a receive-only mode.
    out: Option<u16>,
    /// The signal that comes in, or None if none does: MISO, or MOSI in
    /// half-duplex mode.
    input: Option<NetId>,
}

/// The drivers on the pins, and the signals that read them.
#[derive(Clone, Copy)]
struct Pins {
    sck: DriverId,
    mosi: DriverId,
    miso: DriverId,
    nss: DriverId,
    sck_in: NetId,
    mosi_in: NetId,
    miso_in: NetId,
    nss_in: NetId,
}

/// The registers, the FIFOs and the flags.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was last told: see [`Regs::tell_gate`].
    told: Hold,
    irq: u32,
    pins: Pins,
    requests: Requests,
    variant: Variant,
    apb: Apb,
    /// The signals of its DMA requests, TX first.
    request_signals: [String; 2],
    /// The DMAMUX's lines of its DMA requests, on a chip with a DMAMUX.
    lines: [Option<u32>; 2],
    cr1: u32,
    cr2: u32,
    crc: Crc,
    /// Whether the interface has I2S, and with it SPIx_I2SCFGR and
    /// SPIx_I2SPR, as its description says.
    has_i2s: bool,
    /// Whether SPIx_I2SCFGR and SPIx_I2SPR of an interface without I2S read
    /// as 0 and ignore writes: see [`Regs::write_absent_i2s`].
    absent_i2s: bool,
    i2s: I2s,
    /// The fastest CK of an I2S target that sends, and of one that receives,
    /// in hertz.
    i2s_fastest: [u64; 2],
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    /// A frame is under way, or the next one is about to start.
    shifting: bool,
    /// The cycle at which the controller's frame started, or between two when
    /// the next starts.
    frame_start: u64,
    /// The cycle at which SCK sampled the last bit of the controller's last
    /// frame.
    sampled: u64,
    /// SPE was cleared in a receive-only mode, or as a target, whose last
    /// frame is still under way.
    stopping: bool,
    target: Target,
    /// The cycle at which the chip last went into Stop mode, which stops the
    /// SPI's clock.
    slept_at: Option<u64>,
    /// The cycle at which RXNE last rose.
    rxne_rose: Option<u64>,
    /// The DMA channel that reads SPIx_DR has one item left.
    last_received: bool,
    ovr: bool,
    /// SPIx_DR was read since OVR was set: a read of SPIx_SR clears it.
    ovr_read: bool,
    /// A target in TI mode found NSS high within a frame.
    fre: bool,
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
        variant: Variant,
    ) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            told: Hold::Idle,
            irq,
            pins,
            requests,
            variant,
            apb: Apb::One,
            request_signals: ["TX", "RX"].map(|request| request_of(&description.name, request)),
            lines: ["TX", "RX"].map(|request| match variant {
                Variant::C0G0 => {
                    let line = request_line(&description.name, request);
                    Some(line.expect("an SPI has two request lines"))
                }
                Variant::F3 { .. } => None,
            }),
            cr1: 0,
            cr2: 0x0700,
            crc: Crc::RESET,
            has_i2s: description.register("I2SCFGR").is_some(),
            absent_i2s: false,
            i2s: I2s::RESET,
            // DS13867 rev 4 table 63: "Slave TX" 15 MHz, "Slave RX" 48 MHz.
            i2s_fastest: [15_000_000, 48_000_000],
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            shifting: false,
            frame_start: 0,
            sampled: 0,
            stopping: false,
            target: Target::IDLE,
            slept_at: None,
            rxne_rose: None,
            last_received: false,
            ovr: false,
            ovr_read: false,
            fre: false,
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

    /// Whether the frames are those of TI mode.
    fn ti(&self) -> bool {
        self.cr2 & FRF != 0
    }

    /// CPOL, CPHA and LSBFIRST of SPIx_CR1, all clear in TI mode, which does
    /// not use them (section 27.9.1).
    fn format(&self) -> u32 {
        if self.ti() { 0 } else { self.cr1 & (CPOL | CPHA | LSBFIRST) }
    }

    /// Half a period of the controller's SCK, in cycles of HCLK.
    fn half(&self) -> u64 {
        self.pclk << ((self.cr1 & BR) >> 3)
    }

    /// Whether the settings have the SPI send: not in either receive-only
    /// mode, RXONLY or BIDIMODE without BIDIOE.
    fn sends(&self) -> bool {
        self.cr1 & RXONLY == 0 && self.cr1 & (BIDIMODE | BIDIOE) != BIDIMODE
    }

    /// The signal that comes in: MISO, MOSI in half-duplex mode, and none
    /// while that sends (section 27.9.1, BIDIOE: "transmit-only mode").
    fn input(&self) -> Option<NetId> {
        match (self.cr1 & BIDIMODE != 0, self.cr1 & BIDIOE != 0) {
            (false, _) => Some(self.pins.miso_in),
            (true, false) => Some(self.pins.mosi_in),
            (true, true) => None,
        }
    }

    /// Whether the controller has a frame to shift: one in TXFIFO, or in a
    /// receive-only mode always.
    fn has_frame(&self) -> bool {
        self.running() && (!self.sends() || self.has_out())
    }

    /// Whether there is a frame to send: one in TXFIFO, or the CRC.
    fn has_out(&self) -> bool {
        self.tx.len() >= self.frame_bytes() || self.cr1 & CRCNEXT != 0
    }

    /// Take the next frame, if there is one, from TXFIFO to the shift
    /// register if it sends.
    fn frame_take(&mut self) -> Option<Frame> {
        if !self.has_frame() {
            return None;
        }
        self.shifting = true;
        let out = if self.sends() { self.next_out() } else { None };
        Some(Frame { out, input: self.input() })
    }

    /// Take the next frame that goes out, if there is one: from TXFIFO, or
    /// once that is empty the CRC with CRCNEXT (section 27.5.14).
    ///
    /// Taking CRCNEXT clears it, which the section does not say. The first data
    /// frame after the CRC's starts the CRCs again from 0: "The SPIx_TXCRC and
    /// SPIx_RXCRC values are cleared automatically when new data is sampled
    /// after a CRC phase."
    // TODO: check on hardware when CRCNEXT clears.
    fn next_out(&mut self) -> Option<u16> {
        let data = self.tx.len() >= self.frame_bytes();
        let crc = !data && self.crcnext();
        let after_crc = std::mem::replace(&mut self.crc.in_frame, crc);
        if self.crc.in_frame {
            self.cr1 &= !CRCNEXT;
            return Some(self.crc.sent);
        }
        if after_crc {
            (self.crc.sent, self.crc.received) = (0, 0);
        }
        if !data {
            return None;
        }
        let frame = self.frame_pop();
        if self.cr1 & CRCEN != 0 {
            self.crc.sent = crc_step(self.crc.sent, frame, self.bits(), self.crc.polynomial);
        }
        Some(frame)
    }

    /// Take a frame from TXFIFO, which has one.
    fn frame_pop(&mut self) -> u16 {
        let low = self.tx.pop_front().expect("a frame is there");
        let two = self.frame_bytes() == 2;
        let high = if two { self.tx.pop_front().expect("a frame") } else { 0 };
        u16::from_le_bytes([low, high])
    }

    /// Put a received frame in RXFIFO, or lose it with OVR set (section
    /// 27.5.11).
    fn receive(&mut self, frame: u16) {
        if self.cr1 & CRCEN != 0 {
            if self.crc.in_frame {
                // Section 27.5.11: "set if the value received in the shift
                // register does not match the receiver SPIx_RXCRCR value".
                self.crc.error |= frame != self.crc.received;
            } else {
                let polynomial = self.crc.polynomial;
                self.crc.received = crc_step(self.crc.received, frame, self.bits(), polynomial);
            }
        }
        let bytes = frame.to_le_bytes();
        let bytes = &bytes[..self.frame_bytes()];
        if self.ovr || self.rx.len() + bytes.len() > FIFO {
            self.ovr = true;
            return;
        }
        self.rx.extend(bytes);
    }

    fn txe(&self) -> bool {
        if self.i2s.is_selected() {
            return self.i2s.txe();
        }
        self.tx.len() <= FIFO / 2
    }

    fn rxne(&self) -> bool {
        if self.i2s.is_selected() {
            return self.i2s.rxne();
        }
        // Section 27.5.9, "Communication diagrams", note 8: LDMA_RX changes the
        // threshold to 8 bits "when the last data frame is processed".
        let last = self.last_received && self.packs_odd(LDMA_RX | RXDMAEN);
        let threshold = if self.cr2 & FRXTH != 0 || last { 1 } else { 2 };
        self.rx.len() >= threshold
    }

    /// Whether a frame is under way or about to be.
    fn busy(&self) -> bool {
        self.shifting
            || self.target.in_frame()
            || (self.running() && (!self.sends() || !self.tx.is_empty() || self.crcnext()))
    }

    /// Whether CRCNEXT waits for the CRC to go out.
    fn crcnext(&self) -> bool {
        self.cr1 & CRCNEXT != 0
    }

    /// A FIFO's level as FTLVL and FRLVL give it: empty, a quarter, a
    /// half, or full, which section 27.9.3 says FTLVL is above a half.
    fn level(fifo: &VecDeque<u8>) -> u32 {
        fifo.len().min(3) as u32
    }

    fn sr(&self) -> u32 {
        if self.i2s.is_selected() {
            return self.i2s.sr();
        }
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        let busy = if self.is_target() { self.target_busy() } else { self.busy() };
        bit(self.rxne(), RXNE)
            | bit(self.txe(), TXE)
            | bit(self.crc.error, CRCERR)
            | bit(self.modf, MODF)
            | bit(self.ovr, OVR)
            | bit(self.fre, FRE)
            | bit(busy, BSY)
            | Regs::level(&self.rx) << 9
            | Regs::level(&self.tx) << 11
    }

    // ---- interrupts ----

    fn request(&self) -> bool {
        if self.i2s.is_selected() {
            return self.i2s.request(self.cr2);
        }
        let on = |bits: u32| self.cr2 & bits != 0;
        (self.txe() && on(TXEIE))
            || (self.rxne() && on(RXNEIE))
            || ((self.ovr || self.modf || self.fre || self.crc.error) && on(ERRIE))
    }

    /// Change something at `cx.cycle`, keeping the interrupt request from
    /// before for that cycle: a flag requests the interrupt from the next.
    /// See how far the DMA is, too.
    fn noting<T>(&mut self, cx: &mut BusCx, change: impl FnOnce(&mut Self, &mut BusCx) -> T) -> T {
        let (before, rxne) = (self.request(), self.rxne());
        self.last_received = self.last_to_receive(cx);
        let result = change(self, cx);
        if self.request() != before && self.changed_at != cx.cycle {
            self.requested_before = before;
            self.changed_at = cx.cycle;
        }
        if self.rxne() && !rxne {
            self.rxne_rose = Some(cx.cycle);
        }
        result
    }

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.request() } else { self.requested_before };
        if requested { 1 << self.irq } else { 0 }
    }

    /// Drive the DMA requests that changed: TXE with TXDMAEN, and RXNE with
    /// RXDMAEN (section 27.5.9). Tell the gate, too.
    fn drive_requests(&mut self, cx: &mut BusCx) {
        let on = |bit: u32| self.cr2 & bit != 0;
        let levels = [self.txe() && on(TXDMAEN), self.rxne() && on(RXDMAEN)];
        for (driver, drive) in self.requests.changes(levels) {
            cx.drive(driver, drive);
        }
        self.tell_gate(cx);
    }

    /// Tell the gate what closing it would do to the SPI now, if that changed.
    fn tell_gate(&mut self, cx: &mut BusCx) {
        let hold = if self.i2s.is_on() {
            Hold::Unstoppable("stopping the clock of an I2S interface with I2SE set")
        } else if self.is_target() {
            Hold::Unstoppable("stopping the clock of an SPI target with SPE set")
        } else if !self.busy() {
            Hold::Idle
        } else if self.pclk > 1 {
            Hold::Unstoppable("stopping the clock of a busy SPI with an APB prescaler above 1")
        } else {
            Hold::Working(BY)
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    /// Whether SPIx_CR2 has `bits`, LDMA_TX or LDMA_RX with the DMA enable that
    /// belongs to it, and frames of up to 8 bits, without which section 27.9.2
    /// has them do nothing.
    fn packs_odd(&self, bits: u32) -> bool {
        self.cr2 & bits == bits && self.frame_bytes() == 1
    }

    /// Whether the DMA channel that reads SPIx_DR has one item left, besides
    /// one that it is moving.
    fn last_to_receive(&self, cx: &BusCx) -> bool {
        let Some(progress) = self.progress(1, cx) else { return false };
        match progress.serving {
            Some(serving) => serving.left == 1,
            None => progress.left == 1,
        }
    }

    /// What the DMA channel that serves request `request`, 0 for TX and 1
    /// for RX, has done.
    fn progress(&self, request: usize, cx: &BusCx) -> Option<Progress> {
        let routes = &cx.shared::<Shared>().dma;
        routes.progress(&self.request_signals[request], self.lines[request])
    }

    /// The bytes of an access to SPIx_DR: one for a half-word that is the last
    /// of the DMA channel that serves request `request`, 0 for TX and 1 for
    /// RX, if `bits` say that it moves an odd number of frames (section
    /// 27.5.9, "Packing with DMA").
    fn access_bytes(&self, size: Size, request: usize, bits: u32, cx: &BusCx) -> usize {
        let serving = self.progress(request, cx).and_then(|progress| progress.serving);
        let odd = self.packs_odd(bits) && serving.is_some_and(|serving| serving.last);
        if size == Size::Byte || odd { 1 } else { 2 }
    }

    // ---- pins ----

    /// Whether a controller drives NSS (section 27.5.5), which it always does
    /// in TI mode.
    fn drives_nss(&self) -> bool {
        self.ti() || (self.cr2 & SSOE != 0 && self.cr1 & SSM == 0)
    }

    /// Whether a controller has the pulses of NSSP, which "has no meaning if
    /// CPHA = ’1’, or FRF = ’1’" (section 27.9.2).
    fn pulses(&self) -> bool {
        self.cr2 & (NSSP | FRF) == NSSP && self.cr1 & CPHA == 0
    }

    /// Drive a controller's pins as NSS's settings ask, outside a frame: SCK
    /// idle, MOSI unknown if it sends, and NSS low, or high with NSS pulses, if
    /// it drives that, while SPE is set. Otherwise the pins are released
    /// (section 27.5.9, "Communication diagrams", note 1).
    fn pins_enable(&mut self, on: bool, cx: &mut BusCx) {
        let (sck, mosi, nss) = if on {
            let level = |high: bool| if high { Drive::High } else { Drive::Low };
            let nss = if self.drives_nss() { level(self.pulses()) } else { Drive::HighZ };
            (level(self.format() & CPOL != 0), self.idle_mosi(), nss)
        } else {
            (Drive::HighZ, Drive::HighZ, Drive::HighZ)
        };
        cx.drive(self.pins.sck, sck);
        cx.drive(self.pins.mosi, mosi);
        cx.drive(self.pins.nss, nss);
    }

    /// What MOSI has outside a frame, before the first or as the direction
    /// changes.
    fn idle_mosi(&self) -> Drive {
        if self.sends() { Drive::Unknown } else { Drive::HighZ }
    }

    /// The NSS signal, while a low level on it is a mode fault: with SPE and
    /// MSTR, and without SSM and SSOE (section 27.5.5).
    fn watched_nss(&self) -> Option<NetId> {
        let watched = self.running() && self.cr1 & SSM == 0 && !self.drives_nss();
        watched.then_some(self.pins.nss_in)
    }

    /// Take a mode fault if NSS is low and must not be. A floating NSS, or
    /// one at a level nobody knows, is a finding, and high if it is allowed.
    fn nss_check(&mut self, cx: &mut BusCx) {
        let Some(nss) = self.watched_nss() else { return };
        let level = cx.nets.level(nss);
        if let Some(finding) = Finding::unclear_input(level, nss, cx.time(), BY) {
            cx.report(finding);
        }
        if level == Level::Low {
            self.noting(cx, |regs, _| regs.mode_fault());
            self.switch(false, cx);
        }
    }

    // ---- registers ----

    fn register_read(
        &mut self,
        offset: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::SR if self.i2s.is_selected() => {
                let sr = self.i2s.sr();
                self.i2s.sr_read();
                sr
            }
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
                self.fre = false;
                sr
            }
            reg::DR => self.dr_read(size, cx)?,
            reg::CRCPR => u32::from(self.crc.polynomial),
            reg::RXCRCR | reg::TXCRCR => {
                if self.sr() & BSY != 0 {
                    // Sections 27.9.6 and 27.9.7: "A read to this register when
                    // the BSY Flag is set could return an incorrect value."
                    let what = "SPIx_RXCRCR or SPIx_TXCRCR with BSY set";
                    cx.report(Finding::undefined_register(cx.time(), what));
                }
                let received = offset == reg::RXCRCR;
                u32::from(if received { self.crc.received } else { self.crc.sent })
            }
            reg::I2SCFGR if self.has_i2s => self.i2s.cfgr,
            reg::I2SPR if self.has_i2s => self.i2s.pr,
            reg::I2SCFGR | reg::I2SPR if self.absent_i2s => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    /// Take a byte from RXFIFO, or two for a half-word. What RXFIFO does not
    /// have is a finding, and reads as 0. ST's HAL makes such a read at the end
    /// of HAL_SPI_Transmit, to clear OVR, and ignores the value.
    fn dr_read(&mut self, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.i2s.is_selected() {
            Self::i2s_size_check(size)?;
            // Section 27.9.4: it resets to 0.
            return Ok(u32::from(self.i2s.dr_read().unwrap_or(0)));
        }
        let bytes = self.access_bytes(size, 1, LDMA_RX | RXDMAEN, cx);
        if bytes < self.frame_bytes() {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte read of SPIx_DR with frames of more than 8 bits",
            });
        }
        if self.rx.len() < bytes {
            cx.report(Finding::undefined_register(cx.time(), "SPIx_DR with too little in RXFIFO"));
        }
        let low = self.rx.pop_front().unwrap_or(0);
        let high = if bytes == 2 { self.rx.pop_front().unwrap_or(0) } else { 0 };
        self.ovr_read |= self.ovr;
        Ok(u32::from(u16::from_le_bytes([low, high])))
    }

    /// Put a byte in TXFIFO, or two for a half-word.
    fn dr_write(&mut self, value: u32, size: Size, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.i2s.is_selected() {
            Self::i2s_size_check(size)?;
            return self.i2s.dr_write(value as u16);
        }
        let bytes = self.access_bytes(size, 0, LDMA_TX | TXDMAEN, cx);
        if bytes < self.frame_bytes() {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte write to SPIx_DR with frames of more than 8 bits",
            });
        }
        if !self.sends() {
            // Section 27.5.9 has TXFIFO work in a receive-only mode without
            // CRC, but no document says what becomes of its data.
            return Err(PeripheralFault::Unmodelled {
                what: "writing SPIx_DR in a receive-only mode",
            });
        }
        if !self.txe() {
            // Section 27.5.9: with TXE clear "the TXFIFO is considered as
            // full", so it "can only store up to three" frames of up to 8 bits.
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

    /// Section 27.7.1: "The I2S uses the same SPI register for data transfer
    /// (SPIx_DR) in 16-bit wide mode."
    fn i2s_size_check(size: Size) -> Result<(), PeripheralFault> {
        if size == Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "a byte access to SPI_DR in I2S mode",
            });
        }
        Ok(())
    }

    /// A change that section 27.9 allows only while SPE is clear.
    fn while_disabled(&self, changed: u32, what: &'static str) -> Result<(), PeripheralFault> {
        if (self.cr1 & SPE != 0 || self.stopping) && changed != 0 {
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

    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.i2s.is_selected() && value & SPE != 0 {
            // Section 27.7.1: "The SPIx_CR1 register and all CRC registers are
            // not used in the I2S mode."
            return Err(PeripheralFault::Unmodelled { what: "setting SPE in I2S mode" });
        }
        if value & (RXONLY | BIDIMODE) == RXONLY | BIDIMODE {
            // Section 27.5.7: they "cannot be set at the same time".
            return Err(PeripheralFault::Unmodelled { what: "RXONLY together with BIDIMODE" });
        }
        let changed = self.cr1 ^ value;
        // Section 27.5.6: "Prior to changing the CPOL/CPHA bits the SPI must
        // be disabled by resetting the SPE bit."
        self.while_disabled(changed & (CPOL | CPHA), "changing CPOL or CPHA while SPE is set")?;
        // Section 27.9.1 has both "written only when SPI is disabled".
        self.while_disabled(changed & (CRCEN | CRCL), "changing CRCEN or CRCL while SPE is set")?;
        self.crcnext_check(value)?;
        self.while_idle(
            changed & (BR | MSTR | LSBFIRST),
            "changing BR, MSTR or LSBFIRST while SPI is busy",
        )?;
        // Clearing RXONLY ends receive-only mode with the frame (section
        // 27.5.2), but no document says what the others do to one.
        self.while_idle(
            changed & (BIDIMODE | BIDIOE) | value & !self.cr1 & RXONLY,
            "changing the direction of the transfer (BIDIMODE, BIDIOE, RXONLY) while SPI is busy",
        )?;
        if value & SPE != 0 && self.stopping {
            return Err(PeripheralFault::Unmodelled {
                what: "setting SPE before the last frame since it was cleared has ended",
            });
        }
        self.end_check(changed & !value, cx)?;
        let target = self.is_target();
        let unfinished = match target {
            true => (self.target_busy() && !self.sends()) || !self.tx.is_empty(),
            false => self.sends() && self.busy(),
        };
        if changed & SPE != 0 && value & SPE == 0 && unfinished {
            // Section 27.5.9: when "the SPI is disabled at the master
            // transmitter while a frame transaction is ongoing or next data
            // frame is stored in TXFIFO, the SPI behavior is not guaranteed."
            // It says nothing of a target.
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
        self.crc_check(value, self.cr2, self.crc.polynomial)?;
        if changed & value & CRCEN != 0 {
            // Sections 27.9.6 and 27.9.7 reset the CRCs "when the CRCEN bit in
            // SPIx_CR1 register is written to 1". That has to be as it is set,
            // as the write that sets CRCNEXT keeps it.
            self.crc.restart();
        }
        let was_on = self.cr1 & SPE != 0;
        self.cr1 = value;
        let software = value & (SPE | MSTR | SSM) == SPE | MSTR | SSM && !self.ti();
        if software && value & SSI == 0 {
            self.mode_fault();
        }
        let on = self.cr1 & SPE != 0;
        if on && was_on && changed & MSTR != 0 {
            // As section 27.5.4 has a node take over the bus.
            self.switch(false, cx);
            self.switch(true, cx);
        } else if on == was_on {
            if self.running() && changed & (BIDIMODE | BIDIOE | RXONLY) != 0 {
                cx.drive(self.pins.mosi, self.idle_mosi());
            }
        } else if value & SPE == 0 && (self.shifting || (target && self.target_busy())) {
            // Section 27.5.9: in a receive-only mode SPE is cleared "while the
            // last data frame is ongoing", which still comes in. For a target
            // that sends, see its module.
            self.stopping = true;
        } else {
            self.switch(on, cx);
        }
        self.nss_check(cx);
        if changed & (SPE | MSTR | BR) != 0 && self.running() {
            let hz = cx.shared::<Shared>().clocks.hclk() / (2 * self.half());
            self.sck_check(hz, BY, cx)?;
        }
        Ok(())
    }

    /// Check an SCK of `hz` against DocID026415 rev 5 table 74 on the
    /// STM32F3, whose fastest PCLK / 2 is faster than it allows: up to 18 MHz,
    /// and on SPI1 and SPI4 up to 24 MHz with VDD at 2.7 V or more. The model
    /// does not know VDD, so that range is a fault there.
    fn sck_check(&self, hz: u64, by: &'static str, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Variant::F3 { fast } = self.variant else { return Ok(()) };
        if hz > 24_000_000 || (hz > 18_000_000 && !fast) {
            cx.report(Finding::clock_frequency(self.pins.sck_in, cx.time(), by));
        } else if hz > 18_000_000 {
            return Err(PeripheralFault::Unmodelled {
                what: "an SCK above 18 MHz on SPI1 or SPI4, which DocID026415 table 74 allows \
                       only with VDD at 2.7 V or more",
            });
        }
        Ok(())
    }

    /// Check when in a frame a receive-only mode ends, with the bits `cleared`
    /// in SPIx_CR1.
    ///
    /// Section 27.5.9: "This must occur in specific time window within last
    /// data frame transaction just between the sampling time of its first bit
    /// and before its last bit transfer starts".
    fn end_check(&self, cleared: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.shifting || self.sends() || cleared & (SPE | RXONLY) == 0 {
            return Ok(());
        }
        let bit = 2 * self.half();
        if cx.cycle >= self.frame_start + u64::from(self.bits() - 1) * bit {
            return Err(PeripheralFault::Unmodelled {
                what: "ending a receive-only mode (SPE, RXONLY) once the last bit of a frame \
                       has started",
            });
        }
        let first = self.frame_start + if self.format() & CPHA != 0 { bit } else { bit / 2 };
        // With no edge that samples since.
        let rose = self.rxne_rose.is_some_and(|cycle| cycle >= self.sampled);
        // ES0261 rev 5 has no such erratum for the STM32F3.
        if cleared & SPE != 0 && cx.cycle < first && rose && self.variant == Variant::C0G0 {
            cx.report(Finding::erratum(
                cx.time(),
                "BSY may stay set as SPE is cleared after RXNE rises and before SCK samples the \
                 next bit (ES0568 rev 4 section 2.10.1, ES0418 rev 6 section 2.14.1)",
            ));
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
        shared.clocks.pclk_hold(on);
        self.pclk = shared.clocks.divider(self.apb);
        self.enabled += 1;
        self.shifting = false;
        self.stopping = false;
        self.pins_enable(on && self.running(), cx);
        self.target_switch(cx);
        self.tell_gate(cx);
    }

    /// Check the CRC of SPIx_CR1 `cr1`, SPIx_CR2 `cr2` and SPIx_CRCPR
    /// `polynomial`, while SPE and CRCEN are set, against what section 27.5.14
    /// describes and the model has.
    ///
    /// The section has CRC only for frames of 8 and 16 bits, and "No even
    /// values are supported" of the polynomial. It has a CRC of 16 bits take
    /// two frames of 8 bits, without saying which half goes first, and says
    /// nothing of one of 8 bits with frames of 16 bits, of the order with
    /// LSBFIRST, or of TI mode but that CPHA has to be set. The model has
    /// neither the receive-only modes, where RXFIFO holds a single frame, nor
    /// the CRC that the DMA sends and checks on its own.
    // TODO: check on hardware the order of a CRC of 16 bits in frames of 8
    // bits, what a CRC of 8 bits does with frames of 16, and the CRC with
    // LSBFIRST.
    fn crc_check(&self, cr1: u32, cr2: u32, polynomial: u16) -> Result<(), PeripheralFault> {
        if cr1 & (SPE | CRCEN) != SPE | CRCEN {
            return Ok(());
        }
        let bits = ((cr2 & DS) >> 8) + 1;
        let crc_bits = if cr1 & CRCL != 0 { 16 } else { 8 };
        let receive_only = cr1 & RXONLY != 0 || cr1 & (BIDIMODE | BIDIOE) == BIDIMODE;
        let what = if bits != 8 && bits != 16 {
            "an SPI's CRC (CRCEN) with frames other than of 8 or 16 bits"
        } else if bits != crc_bits {
            "an SPI's CRC (CRCEN) with a length (CRCL) other than that of the frames"
        } else if polynomial & 1 == 0 {
            "an SPI's CRC (CRCEN) with an even SPIx_CRCPR"
        } else if cr1 & LSBFIRST != 0 {
            "an SPI's CRC (CRCEN) with LSBFIRST set"
        } else if cr2 & FRF != 0 {
            "an SPI's CRC (CRCEN) in TI mode (FRF)"
        } else if receive_only {
            "an SPI's CRC (CRCEN) in a receive-only mode (RXONLY, BIDIMODE without BIDIOE)"
        } else if cr2 & (TXDMAEN | RXDMAEN) != 0 {
            "an SPI's CRC (CRCEN) with the DMA (TXDMAEN, RXDMAEN)"
        } else {
            return Ok(());
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// Check a write of `value` to SPIx_CR1 that sets CRCNEXT.
    ///
    /// Section 27.5.14 has CRCNEXT "set before the end of the last data frame
    /// transaction", and it does nothing without CRCEN. Setting it once the
    /// last frame has ended is a fault, as the section does not say whether the
    /// CRC then follows.
    fn crcnext_check(&self, value: u32) -> Result<(), PeripheralFault> {
        if value & !self.cr1 & CRCNEXT == 0 {
            return Ok(());
        }
        let what = if value & CRCEN == 0 {
            "CRCNEXT without CRCEN"
        } else if !(self.shifting || self.target.in_frame() || !self.tx.is_empty()) {
            "setting CRCNEXT once the last frame has ended"
        } else {
            return Ok(());
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    fn cr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & 1 << 15 != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of SPIx_CR2" });
        }
        // Section 27.9.2: "If software attempts to write one of the “Not
        // used” values, they are forced to the value “0111” (8-bit)".
        let value = if value & DS < 3 << 8 { value & !DS | 7 << 8 } else { value };
        let changed = self.cr2 ^ value;
        self.while_disabled(changed & SSOE, "changing SSOE while SPE is set")?;
        self.while_disabled(changed & NSSP, "changing NSSP while SPE is set")?;
        self.while_disabled(changed & FRF, "changing FRF while SPE is set")?;
        if value & FRF != 0 && value & DS < 5 << 8 {
            return Err(PeripheralFault::Unmodelled {
                what: "TI mode (FRF) with frames of 4 or 5 bits",
            });
        }
        let odd = changed & (LDMA_TX | LDMA_RX);
        self.while_disabled(odd, "changing LDMA_TX or LDMA_RX while SPE is set")?;
        self.while_idle(changed & DS, "changing DS while SPI is busy")?;
        self.crc_check(self.cr1, value, self.crc.polynomial)?;
        self.cr2 = value;
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CR1 => self.cr1_write(value, cx)?,
            reg::CR2 => self.cr2_write(value)?,
            // The flags are read-only, but for CRCERR, which writing 0 clears
            // (section 27.9.3).
            reg::SR => {
                self.modf_seen |= self.modf;
                self.crc.error &= value & CRCERR != 0;
            }
            reg::DR => self.dr_write(value, size, cx)?,
            reg::CRCPR => {
                // Section 27.5.14: "the change on-fly of the polynomial value
                // [...] can not be performed during a CRC calculation", as the
                // CRC unit's section has it.
                let changed = value != u32::from(self.crc.polynomial);
                let on = self.cr1 & (SPE | CRCEN) == SPE | CRCEN;
                if changed && on {
                    return Err(PeripheralFault::Unmodelled {
                        what: "changing SPIx_CRCPR while SPE and CRCEN are set",
                    });
                }
                self.crc.polynomial = value as u16;
            }
            reg::RXCRCR | reg::TXCRCR => {}
            reg::I2SCFGR if self.has_i2s => i2s::cfgr_write(self, value, cx)?,
            reg::I2SPR if self.has_i2s => i2s::pr_write(self, value)?,
            reg::I2SCFGR | reg::I2SPR if self.absent_i2s => Self::write_absent_i2s(value)?,
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// Take a write to SPIx_I2SCFGR or SPIx_I2SPR of an interface without
    /// I2S, on the G0: SPI2 of the G071. A revision B STM32G071 on a
    /// NUCLEO-G071RB reads both as 0 and ignores writes to them (ENG-1147,
    /// 2026-12-22). ST's HAL clears I2SMOD at each HAL_SPI_Init, which then
    /// does nothing. Anything else asks for I2S where there is none, and is a
    /// fault.
    fn write_absent_i2s(value: u32) -> Result<(), PeripheralFault> {
        match value {
            0 => Ok(()),
            _ => Err(PeripheralFault::Unmodelled {
                what: "a write other than 0 to SPIx_I2SCFGR or SPIx_I2SPR of an SPI without I2S, \
                       which ignores it",
            }),
        }
    }

    /// The offset of the register an access is to. A word covers a 16-bit
    /// register and the 16 bits after it, which section 27.9's accesses by
    /// words take.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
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
            .access_check(addr, size, cx)
            .and_then(|offset| self.noting(cx, |regs, cx| regs.register_read(offset, size, cx)));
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
        let result = self.access_check(addr, size, cx).and_then(|offset| {
            if size == Size::Word && value >> 16 != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "a reserved bit of an SPI register",
                });
            }
            self.noting(cx, |regs, cx| regs.register_write(offset, value, size, cx))
        });
        self.drive_requests(cx);
        result
    }
}

/// I2S on the C0 and G0: RM0490 rev 6 section 27.7. It divides I2S1's kernel
/// clock, which RCC allows to be SYSCLK only.
impl i2s::Host for Regs {
    fn i2s(&self) -> &I2s {
        &self.i2s
    }

    fn i2s_mut(&mut self) -> &mut I2s {
        &mut self.i2s
    }

    fn i2s_pins(&self) -> i2s::Pins {
        let Pins { sck, mosi, miso, nss, sck_in, mosi_in, nss_in, .. } = self.pins;
        i2s::Pins { sck, mosi, miso, nss, sck_in, mosi_in, nss_in }
    }

    fn enabled(&self) -> u64 {
        self.enabled
    }

    /// SYSCLK, which [`i2s::Host::check_start`] has as HCLK.
    fn i2s_clock(&self) -> u64 {
        1
    }

    /// The F3's I2S has its own clock (RM0316 rev 10 section 9.2.6), which the
    /// model lacks.
    fn models_i2s(&self) -> bool {
        self.variant == Variant::C0G0
    }

    fn spi_on(&self) -> bool {
        self.cr1 & SPE != 0 || self.stopping
    }

    /// Section 27.9.8, with ASTRTEN. RM0316 rev 10 section 30.9.8 has bits
    /// 15:12 reserved on the F3.
    fn cfgr_bits(&self) -> u32 {
        match self.variant {
            Variant::C0G0 => 0x1FBF,
            Variant::F3 { .. } => 0xFBF,
        }
    }

    /// I2S1 runs on SYSCLK, whose cycles are HCLK's with the AHB prescaler
    /// at 1.
    fn check_start(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if cx.shared::<Shared>().hpre != 1 {
            return Err(PeripheralFault::Unmodelled {
                what: "I2S on SYSCLK with an AHB prescaler above 1 (RCC_CFGR HPRE)",
            });
        }
        Ok(())
    }

    fn fastest_target_ck(&self, sends: bool) -> u64 {
        self.i2s_fastest[usize::from(!sends)]
    }

    fn i2s_change<T>(&mut self, cx: &mut BusCx, change: impl FnOnce(&mut I2s) -> T) -> T {
        let result = self.noting(cx, |regs, _| change(&mut regs.i2s));
        self.drive_requests(cx);
        result
    }

    fn i2s_clock_hold(&mut self, on: bool, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().clocks.sysclk_hold(on);
        self.enabled += 1;
    }

    fn tell_gate(&mut self, cx: &mut BusCx) {
        Regs::tell_gate(self, cx);
    }
}

/// Each access drives the DMA requests that it changes.
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.i2s.is_on() {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with I2SE set, whose clock it stops",
            });
        }
        if mode.is_some() {
            self.slept_at = Some(cx.cycle);
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        if self.cr1 & SPE != 0 || self.stopping {
            shared.clocks.pclk_hold(false);
        }
        if self.i2s.is_on() {
            shared.clocks.sysclk_hold(false);
        }
        self.clone_from(initial);
        Ok(())
    }
}

/// The CRCs of section 27.5.14, and what is to become of them.
#[derive(Clone)]
struct Crc {
    /// SPIx_CRCPR.
    polynomial: u16,
    /// SPIx_TXCRCR and SPIx_RXCRCR.
    sent: u16,
    received: u16,
    /// The flag CRCERR.
    error: bool,
    /// The frame under way, or the last, is the CRC's.
    in_frame: bool,
}

impl Crc {
    const RESET: Crc =
        Crc { polynomial: 0x0007, sent: 0, received: 0, error: false, in_frame: false };

    /// Take CRCEN being set.
    fn restart(&mut self) {
        (self.sent, self.received, self.in_frame) = (0, 0, false);
    }
}

/// `crc` with the frame `data` of `bits` bits added, MSB first.
fn crc_step(crc: u16, data: u16, bits: u32, polynomial: u16) -> u16 {
    let mask = u16::MAX >> (16 - bits);
    let mut crc = (crc ^ data) & mask;
    for _ in 0..bits {
        let carry = crc >> (bits - 1) & 1 != 0;
        crc = crc << 1 & mask;
        if carry {
            crc ^= polynomial & mask;
        }
    }
    crc
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests;
