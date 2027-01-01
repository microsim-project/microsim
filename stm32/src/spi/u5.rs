//! The SPI of the STM32U5 series, as a controller and as a target.
//!
//! The sections cited are those of RM0456 rev 7, whose chapter 68 describes
//! it, unless they name another document.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], the module `controller` shifts frames with MASTER
//! set, and the module `target` follows a controller with MASTER clear. They
//! drive the signals `<name>_SCK`, `<name>_MOSI`, `<name>_MISO`, `<name>_NSS`
//! and `<name>_RDY`, and read the pins from the same names with `_IN` (see
//! [`crate::input_signal`]). IOSWP swaps MOSI and MISO.
//!
//! Instances (table 696): SPI1 and SPI2 have frames of 4 to 32 bits, FIFOs of
//! 16 bytes and a CRC polynomial of 5 to 33 bits. SPI3 has frames of 8 or 16
//! bits, FIFOs of 8 bytes, a polynomial of 9 or 17 bits and no CTSIZE.
//!
//! FIFOs (section 68.4.12): a frame takes one byte of a FIFO for each 8 bits or
//! part of them. An access to SPI_TXDR or SPI_RXDR has as many frames as fit in
//! it. Writes past TSIZE are discarded, and reads give 0 for frames that are
//! not there. TXP is set while TxFIFO has room for a packet of FTHLV + 1
//! frames, or for what TSIZE leaves, and RXP while RxFIFO holds a packet. A
//! packet may take half of a FIFO.
//!
//! A transfer begins with CSTART, and ends with EOT at the edge of SCK that
//! captures the last bit of the last of TSIZE frames, or of the CRC after them.
//! With TSIZE at 0 it goes on until CSUSP. SCK stops between frames while
//! TxFIFO is empty, and with MASRX while RxFIFO is full, until SUSP is cleared.
//! The next transfer needs SPE cleared and set, as section 68.4.12 has it
//! "recommended". A CSTART without that is a fault.
// TODO: measure on hardware where in a frame MASRX stops SCK: "usually … when a
// few bits from the next data frame are already transferred". The model stops
// between frames.
//!
//! The flags that software clears stay as SPE is set again, but for OVR, UDR,
//! CRCE and EOT.
// Section 68.8.6 says of all flags that they "are not cleared automatically when
// the SPI is reenabled", and then of these four that each "is cleared when SPI
// is re-enabled". The model takes the latter, the more specific.
// TODO: check on hardware.
//!
//! Timing: SCK runs at the kernel clock that RCC selects / 2^(MBR + 1), PCLK
//! after a reset. A transfer starts the cycle after CSTART,
//! or after the data are in TxFIFO. With CPHA clear, MOSI has the first bit
//! from the start and SCK its first edge half a period later. With CPHA set,
//! that edge shifts the first bit out. MISO is read as it was at the capture
//! edge, and the received frame is in RxFIFO a cycle later. MIDI adds periods
//! between frames.
// TODO: measure on hardware how many cycles pass from CSTART or the write of
// SPI_TXDR to the first edge of SCK, and what MOSI has between frames. The model
// has it unknown until the first frame, and then at the last bit.
// Not checked: the setup and hold times of DS14216 rev 5 table 136, as the pins
// come through the GPIO, which passes signals on at clock edges.
//!
//! NSS (section 68.4.7): SSM has SSI give the level that the SPI sees, which is
//! active if it is SSIOP. A controller that sees an active NSS sets MODF and
//! loses MASTER and SPE. With SSOE and without SSM it drives NSS active from
//! CSTART until half a period of SCK after its last edge, and MSSI periods more
//! before the first. SSOM has it pulse inactive between frames, for one period
//! less than MIDI.
// TODO: check on hardware that a mode fault does not need SPE, of which section
// 68.5.2 says nothing. Then, when NSS goes inactive: section 68.8.4 has it "with
// EOT flag", which is before the last edge of SCK with CPHA clear.
//!
//! The CRC (section 68.5.3) is in the module `crc`.
//!
//! DMA (section 68.4.14): TXP and RXP request a whole packet each, and after
//! EOT RXDMAEN requests what is left in RxFIFO.
//!
//! TI mode is in the module `ti`.
//!
//! Findings, from ES0587 rev 6: CRCSIZE below 7 without CRCEN and with TSIZE,
//! as a last frame comes in (section 2.18.1), MODFIE as a mode fault comes
//! (section 2.18.2), and SPE cleared after EOT before the outputs are done
//! (section 2.18.7). An SCK faster than DS14216 rev 5 table 136 allows is one,
//! too, and so is an input that floats.
// Not in the model: section 2.18.5, SPE set at the instant that NSS becomes
// active, which leaves SPE set.
//!
//! Triggers (section 68.4.15): with TRIGEN an edge of the trigger that
//! SPI_AUTOCR's TRIGSEL selects sets CSTART. It does nothing during a transfer,
//! and after one the fault is that of CSTART.
// TODO: check on hardware that a trigger during a transfer has no effect after
// it, which no document says.
//!
//! RDY (section 68.4.8): with RDIOM a controller starts no frame while its
//! target is not ready, at the level that RDIOP says. The level that a target
//! drives RDY with is unknown.
// The section calls the logic of a target's RDY "rather complex" and
// "pessimistic", and does not give it.
// TODO: measure on hardware where in a frame RDY stops SCK. The section has a
// frame suspended in its middle "occasionally", "despite the frame still can be
// completed without any constraint". The model stops between frames.
//!
//! Stop mode (section 68.4.15): a controller asks for its kernel clock from
//! CSTART or the trigger until EOT or SUSP and the outputs after it, and a
//! target, which SCK clocks, only until the change of a flag has requested the
//! interrupt.
// TODO: measure on hardware how long a target in Stop mode takes to raise a
// flag. It asks for the APB clock, which the model takes as one edge of the
// kernel clock.
//! A target there with RDIOM is a finding, from ES0587 rev 6 section 2.18.6.
//! CSUSP with TRIGEN, which has the SPI "blocked" (section 2.18.4), is a fault,
//! and so is a target in TI mode.
//!
//! With BPASS SCK is the kernel clock, which the model follows if that is a
//! PCLK below HCLK by an even factor.
//!
//! Not modelled, and a fault: BPASS on another kernel clock, a trigger for a
//! target, RCC closing the gate while a trigger is awaited, the CRC with
//! LSBFRST, a packet of more than half a FIFO, access to the FIFOs by less than
//! a frame, a write to SPI_TXDR with SPE clear, with TxFIFO full or in a
//! receive-only mode, and changes of TSIZE, HDDIR and the CRC's bits in SPI_CR1
//! while SPE is set.

mod controller;
mod crc;
mod target;
mod ti;

use std::collections::VecDeque;

use controller::Shifter;
use crc::Crc;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Finding, PeripheralFault};
use target::Target;

use crate::clocks::{Apb, apb_of};
use crate::comp::{COMP1, COMP2};
use crate::dmamux::Requests;
use crate::gate::{self, Gate, Hold, InStop, is_unclocked};
use crate::rtc::{ALARM_TRIGGERS, WAKE_UP};
use crate::trigger::{Input, Triggers};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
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
    pub const CFG1: u32 = 0x08;
    pub const CFG2: u32 = 0x0C;
    pub const IER: u32 = 0x10;
    pub const SR: u32 = 0x14;
    pub const IFCR: u32 = 0x18;
    pub const AUTOCR: u32 = 0x1C;
    pub const TXDR: u32 = 0x20;
    pub const RXDR: u32 = 0x30;
    pub const CRCPOLY: u32 = 0x40;
    pub const TXCRC: u32 = 0x44;
    pub const RXCRC: u32 = 0x48;
    pub const UDRDR: u32 = 0x4C;
}

// SPI_CR1, section 68.8.1.
pub const SPE: u32 = 1 << 0;
pub const MASRX: u32 = 1 << 8;
pub const CSTART: u32 = 1 << 9;
pub const CSUSP: u32 = 1 << 10;
pub const HDDIR: u32 = 1 << 11;
pub const SSI: u32 = 1 << 12;
pub const CRC33_17: u32 = 1 << 13;
pub const RCRCINI: u32 = 1 << 14;
pub const TCRCINI: u32 = 1 << 15;
pub const IOLOCK: u32 = 1 << 16;
const CR1_BITS: u32 = SPE | 0x1_FF00;

// SPI_CFG1, section 68.8.3.
pub const DSIZE: u32 = 0x1F;
pub const FTHLV: u32 = 0xF << 5;
pub const UDRCFG: u32 = 1 << 9;
pub const RXDMAEN: u32 = 1 << 14;
pub const TXDMAEN: u32 = 1 << 15;
pub const CRCSIZE: u32 = 0x1F << 16;
pub const CRCEN: u32 = 1 << 22;
pub const MBR: u32 = 0b111 << 28;
pub const BPASS: u32 = 1 << 31;
const CFG1_BITS: u32 = 0xF05F_C3FF;
/// DSIZE, CRCSIZE and FTHLV as SPI3 has them: their low three bits fixed to 1,
/// and their high ones reserved.
const LIMITED_FIXED: u32 = 0b111 << 16 | 0b111;
const LIMITED_RESERVED: u32 = 1 << 20 | 0b11 << 7 | 1 << 4;

// SPI_CFG2, section 68.8.4.
pub const MSSI: u32 = 0xF;
pub const MIDI: u32 = 0xF << 4;
pub const RDIOM: u32 = 1 << 13;
pub const RDIOP: u32 = 1 << 14;
pub const IOSWP: u32 = 1 << 15;
pub const COMM: u32 = 0b11 << 17;
pub const SP: u32 = 0b111 << 19;
pub const MASTER: u32 = 1 << 22;
pub const LSBFRST: u32 = 1 << 23;
pub const CPHA: u32 = 1 << 24;
pub const CPOL: u32 = 1 << 25;
pub const SSM: u32 = 1 << 26;
pub const SSIOP: u32 = 1 << 28;
pub const SSOE: u32 = 1 << 29;
pub const SSOM: u32 = 1 << 30;
pub const AFCNTR: u32 = 1 << 31;
const CFG2_BITS: u32 = 0xF7FE_E0FF;

// SPI_SR, section 68.8.6. SPI_IER has the same bits up to MODF, but SUSP and
// TXC go with EOTIE. SPI_IFCR has those of the flags in `CLEARED`.
pub const RXP: u32 = 1 << 0;
pub const TXP: u32 = 1 << 1;
pub const DXP: u32 = 1 << 2;
pub const EOT: u32 = 1 << 3;
pub const TXTF: u32 = 1 << 4;
pub const UDR: u32 = 1 << 5;
pub const OVR: u32 = 1 << 6;
pub const CRCE: u32 = 1 << 7;
pub const TIFRE: u32 = 1 << 8;
pub const MODF: u32 = 1 << 9;
pub const SUSP: u32 = 1 << 11;
pub const TXC: u32 = 1 << 12;
pub const RXPLVL: u32 = 0b11 << 13;
pub const RXWNE: u32 = 1 << 15;
const IER_BITS: u32 = 0x3FF;

// SPI_AUTOCR, section 68.8.8.
pub const TRIGSEL: u32 = 0xF << 16;
pub const TRIGPOL: u32 = 1 << 20;
pub const TRIGEN: u32 = 1 << 21;
const AUTOCR_BITS: u32 = 0x3F << 16;

/// The triggers of SPI1 and SPI2 that have a model, by TRIGSEL: table 699.
const TRIGGERS: &[(u32, Input)] = &[
    (0, Input::Signal("GPDMA1_CH0_TC")),
    (1, Input::Signal("GPDMA1_CH1_TC")),
    (2, Input::Signal("GPDMA1_CH2_TC")),
    (3, Input::Signal("GPDMA1_CH3_TC")),
    (4, Input::Exti(4)),
    (5, Input::Exti(9)),
    (6, Input::Signal("LPTIM1_CH1")),
    (7, Input::Signal("LPTIM2_CH1")),
    (8, Input::Signal(COMP1)),
    (9, Input::Signal(COMP2)),
    (10, Input::Signal(ALARM_TRIGGERS[0])),
    (11, Input::Signal(WAKE_UP)),
];

/// Those of SPI3: table 700.
const SPI3_TRIGGERS: &[(u32, Input)] = &[
    (0, Input::Signal("LPDMA1_CH0_TC")),
    (1, Input::Signal("LPDMA1_CH1_TC")),
    (2, Input::Signal("LPDMA1_CH2_TC")),
    (3, Input::Signal("LPDMA1_CH3_TC")),
    (4, Input::Exti(4)),
    (5, Input::Exti(8)),
    (6, Input::Signal("LPTIM1_CH1")),
    (7, Input::Signal("LPTIM3_CH1")),
    (8, Input::Signal(COMP1)),
    (9, Input::Signal(COMP2)),
    (10, Input::Signal(ALARM_TRIGGERS[0])),
    (11, Input::Signal(WAKE_UP)),
];

/// The DMA requests, in the order of [`Requests`].
const TX: usize = 0;
const RX: usize = 1;

/// What reads of the inputs are reported as, of a controller and of a target.
const BY: &str = "an SPI controller";
const BY_TARGET: &str = "an SPI target";

/// The signals of an SPI interface that the model has.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("SCK", Direction::Both),
    ("MOSI", Direction::Both),
    ("MISO", Direction::Both),
    ("NSS", Direction::Both),
    ("RDY", Direction::Both),
];

/// The registers, with their reset values.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CFG1", offset: reg::CFG1, reset: Some(CFG1_RESET) },
    ModelledRegister { name: "CFG2", offset: reg::CFG2, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXC | TXP) },
    ModelledRegister { name: "IFCR", offset: reg::IFCR, reset: Some(0) },
    ModelledRegister { name: "AUTOCR", offset: reg::AUTOCR, reset: Some(0) },
    ModelledRegister { name: "TXDR", offset: reg::TXDR, reset: Some(0) },
    ModelledRegister { name: "RXDR", offset: reg::RXDR, reset: Some(0) },
    ModelledRegister { name: "CRCPOLY", offset: reg::CRCPOLY, reset: Some(CRCPOLY_RESET) },
    ModelledRegister { name: "TXCRC", offset: reg::TXCRC, reset: Some(0) },
    ModelledRegister { name: "RXCRC", offset: reg::RXCRC, reset: Some(0) },
    ModelledRegister { name: "UDRDR", offset: reg::UDRDR, reset: Some(0) },
];
const CFG1_RESET: u32 = 7 << 16 | 7;
const CRCPOLY_RESET: u32 = 0x107;

/// Add an SPI interface with its signals, on the APB whose enable register
/// gates it. SPI3 is the one with a limited set of features.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let apb = apb_of(chip, name).expect("an SPI interface is on an APB");
    let [sck, mosi, miso, nss, rdy] = ["SCK", "MOSI", "MISO", "NSS", "RDY"].map(|signal| {
        let net = cx.signal(&format!("{name}_{signal}"));
        let driver = cx.sim.driver_add(net, INTERNAL);
        Pin { driver, input: cx.signal(&format!("{name}_{}", input_signal(signal))) }
    });
    let sck_out = cx.signal(&format!("{name}_SCK"));
    let requests = Requests::add(name, cx);
    let is_limited = name == "SPI3";
    let inputs = if is_limited { SPI3_TRIGGERS } else { TRIGGERS };
    let triggers = Triggers::new(description.base, "an SPI's trigger", inputs, cx);
    let &[irq] = description.interrupts.as_slice() else {
        panic!("an SPI interface has one interrupt")
    };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        told: Hold::Idle,
        in_stop: InStop::default(),
        irq,
        pins: Pins { sck, mosi, miso, nss, rdy, sck_out },
        requests,
        triggers,
        apb,
        is_limited,
        cr1: 0,
        tsize: 0,
        cfg1: CFG1_RESET,
        cfg2: 0,
        ier: 0,
        flags: 0,
        autocr: 0,
        crcpoly: CRCPOLY_RESET,
        udrdr: 0,
        tx: VecDeque::new(),
        rx: VecDeque::new(),
        owed: [0; 2],
        written: 0,
        begun: 0,
        done: 0,
        in_crc: false,
        is_over: false,
        suspending: false,
        pulsed: false,
        shifting: false,
        closing: false,
        crc: Crc::default(),
        target: Target::IDLE,
        pclk: 1,
        enabled: 0,
        requested_before: false,
        changed_at: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

/// Shift a transfer once it is started, or follow a controller.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        cx.access(|regs, bus| {
            if let Err(fault) = regs.noting(bus, Regs::trigger_take) {
                bus.fault(fault);
            }
        });
        let (is_started, is_due) = cx.regs(|regs| (regs.is_started(), regs.is_due(cx.now())));
        let is_unclocked = cx.access(|_, bus| is_unclocked(bus));
        if is_started && !is_unclocked {
            // Clearing SPE, or a mode fault, stops the frames, and the pins
            // with them.
            let _: Result<(), controller::Disabled> = Shifter::new(&cx).run().await;
            continue;
        }
        if cx.regs(|regs| regs.is_target()) {
            target::follow(&cx).await;
            continue;
        }
        let nss = cx.regs(|regs| regs.watched_nss());
        let nets = nss.into_iter().chain(cx.regs(|regs| regs.triggers.net()));
        let changes = nets.map(|net| cx.changed(net));
        let edge = (is_started || is_due).then(|| cx.until(cx.now() + 1));
        if first(changes.chain([cx.written()]).chain(edge)).await.0 == 0 && nss.is_some() {
            cx.access(Regs::nss_check);
        }
    }
}

/// A pin: the driver on it, and the signal that reads it.
#[derive(Clone, Copy)]
struct Pin {
    driver: DriverId,
    input: NetId,
}

#[derive(Clone, Copy)]
struct Pins {
    sck: Pin,
    mosi: Pin,
    miso: Pin,
    nss: Pin,
    rdy: Pin,
    /// What SCK's driver drives.
    sck_out: NetId,
}

/// A frame that the shift register takes.
#[derive(Clone, Copy)]
struct Frame {
    /// What goes out: None in a receive-only mode, or if nobody knows what an
    /// underrun has a target send.
    out: Option<u32>,
    bits: u32,
}

/// The registers, the FIFOs and the flags.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was last told: see [`Regs::tell_gate`].
    told: Hold,
    /// What it does in Stop mode, as the gate knows it.
    in_stop: InStop,
    irq: u32,
    pins: Pins,
    requests: Requests,
    triggers: Triggers,
    /// The APB it is on.
    apb: Apb,
    is_limited: bool,
    cr1: u32,
    tsize: u32,
    cfg1: u32,
    cfg2: u32,
    ier: u32,
    /// The flags of SPI_SR that stay until they are cleared.
    flags: u32,
    autocr: u32,
    crcpoly: u32,
    udrdr: u32,
    /// The FIFOs, by frames.
    tx: VecDeque<u32>,
    rx: VecDeque<u32>,
    /// The frames that the DMA may still move for the packet that TXP or RXP
    /// requested.
    owed: [usize; 2],
    /// The frames since SPE was set that were written to TxFIFO, that began and
    /// that ended, but for the CRC's.
    written: u32,
    begun: u32,
    done: u32,
    /// The frame of the CRC has begun.
    in_crc: bool,
    /// The transfer has ended or was suspended by CSUSP, so that the next needs
    /// SPE cleared.
    is_over: bool,
    /// CSUSP was set, and takes effect after the frame.
    suspending: bool,
    /// NSS has the pulse of the next frame in TI mode, which CSUSP does not
    /// keep any more.
    pulsed: bool,
    /// A frame is under way.
    shifting: bool,
    /// EOT is set, and the outputs have not finished.
    closing: bool,
    crc: Crc,
    target: Target,
    /// Cycles of the SPI's clock domain per kernel clock cycle, from when SPE
    /// was set: HCLK cycles per PCLK period, or 1 on another kernel clock.
    pclk: u64,
    /// Counts SPE being set or cleared, so that a run of frames can tell that
    /// SPE was cleared since it began.
    enabled: u64,
    /// The interrupt request before its last change, and the cycle of that
    /// change.
    requested_before: bool,
    changed_at: u64,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    // ---- the settings ----

    fn is_on(&self) -> bool {
        self.cr1 & SPE != 0
    }

    fn is_master(&self) -> bool {
        self.cfg2 & MASTER != 0
    }

    fn is_target(&self) -> bool {
        self.is_on() && !self.is_master()
    }

    /// Whether a controller has a transfer to go on with.
    fn is_started(&self) -> bool {
        self.is_on() && self.is_master() && self.cr1 & CSTART != 0 && !self.is_over
    }

    /// The bits of a frame of data.
    fn bits(&self) -> u32 {
        (self.cfg1 & DSIZE) + 1
    }

    /// The bits of the CRC's frame.
    fn crc_bits(&self) -> u32 {
        ((self.cfg1 & CRCSIZE) >> 16) + 1
    }

    /// The bytes a frame takes in the FIFOs.
    fn frame_bytes(&self) -> usize {
        self.bits().div_ceil(8) as usize
    }

    fn fifo_bytes(&self) -> usize {
        if self.is_limited { 8 } else { 16 }
    }

    /// The frames that a FIFO holds: "up to five 24-bit frames" in 16 bytes
    /// (section 68.4.12).
    fn capacity(&self) -> usize {
        self.fifo_bytes() / self.frame_bytes()
    }

    /// The frames of a packet.
    fn packet(&self) -> usize {
        ((self.cfg1 & FTHLV) >> 5) as usize + 1
    }

    fn has_crc(&self) -> bool {
        self.cfg1 & CRCEN != 0
    }

    /// Whether COMM, and HDDIR in half-duplex mode, have it send, and receive.
    fn sends(&self) -> bool {
        match (self.cfg2 & COMM) >> 17 {
            0b00 | 0b01 => true,
            0b10 => false,
            _ => self.cr1 & HDDIR != 0,
        }
    }

    fn receives(&self) -> bool {
        match (self.cfg2 & COMM) >> 17 {
            0b00 | 0b10 => true,
            0b01 => false,
            _ => self.cr1 & HDDIR == 0,
        }
    }

    /// The pins of MOSI and MISO, as IOSWP has them.
    fn mosi(&self) -> Pin {
        if self.cfg2 & IOSWP == 0 { self.pins.mosi } else { self.pins.miso }
    }

    fn miso(&self) -> Pin {
        if self.cfg2 & IOSWP == 0 { self.pins.miso } else { self.pins.mosi }
    }

    /// The pin that it sends on, and the one that it receives on.
    ///
    /// Section 68.4.4: in half-duplex mode a controller has MOSI for both, and
    /// a target MISO.
    fn out_pin(&self) -> Pin {
        if self.is_master() { self.mosi() } else { self.miso() }
    }

    fn in_pin(&self) -> Pin {
        let is_half = self.cfg2 & COMM == COMM;
        if self.is_master() == is_half { self.mosi() } else { self.miso() }
    }

    /// Where in a frame of `bits` the bit is that goes over the line as number
    /// `index`.
    fn shift(&self, index: u32, bits: u32) -> u32 {
        if self.format() & LSBFRST != 0 { index } else { bits - 1 - index }
    }

    /// Whether a controller drives NSS.
    fn drives_nss(&self) -> bool {
        self.is_master() && self.format() & (SSM | SSOE) == SSOE
    }

    /// A level of NSS, active or not, as SSIOP has it.
    fn nss_level(&self, active: bool) -> Drive {
        if active == (self.format() & SSIOP != 0) { Drive::High } else { Drive::Low }
    }

    fn is_active(&self, nss: Level) -> bool {
        nss == if self.format() & SSIOP != 0 { Level::High } else { Level::Low }
    }

    /// Whether SSI has the internal NSS active, with SSM.
    fn is_selected_by_ssi(&self) -> bool {
        (self.cr1 & SSI != 0) == (self.format() & SSIOP != 0)
    }

    // ---- the frames ----

    /// Whether every frame of the transfer has begun.
    fn is_complete(&self) -> bool {
        self.tsize > 0 && self.begun == self.tsize && (!self.has_crc() || self.in_crc)
    }

    /// Count a frame of data that begins, if TSIZE limits them.
    fn count_begun(&mut self) {
        self.begun += u32::from(self.tsize > 0);
    }

    /// Whether the next frame is the CRC's.
    fn is_crc_next(&self) -> bool {
        self.has_crc() && self.begun == self.tsize && !self.in_crc
    }

    /// The frame of the CRC, if it begins now.
    fn crc_frame(&self) -> Frame {
        let bits = self.crc_bits();
        Frame { out: self.sends().then(|| self.crc.outgoing(bits)), bits }
    }

    /// The last bit of `frame` was captured, and `received` came in.
    fn frame_end(&mut self, frame: Frame, received: Option<u32>, cx: &mut BusCx) {
        if self.in_crc {
            // Section 68.5.2: CRCE "is set if the value received in the shift
            // register does not match the receiver SPI_RXCRC value".
            if received.is_some_and(|received| received != self.crc.expected(frame.bits)) {
                self.flags |= CRCE;
            }
            self.transfer_end(cx);
            return;
        }
        self.done += u32::from(self.tsize > 0);
        if self.has_crc() {
            self.crc.add(frame.out, received, frame.bits);
        }
        let is_last = self.tsize > 0 && self.done == self.tsize;
        if let Some(received) = received {
            if is_last && !self.has_crc() && self.crc_bits() < 8 {
                let by = "the last data an SPI receives may be corrupted with CRCSIZE below 7 \
                          and CRCEN clear (ES0587 rev 6 section 2.18.1)";
                cx.report(Finding::erratum(cx.time(), by));
            }
            // Section 68.5.2: "The newly received value is discarded and all
            // data transmitted subsequently are lost."
            if self.flags & OVR != 0 || self.rx.len() == self.capacity() {
                self.flags |= OVR;
            } else {
                self.rx.push_back(received);
            }
        }
        if is_last && !self.has_crc() {
            self.transfer_end(cx);
        }
    }

    /// TSIZE frames, and the CRC, are through: section 68.8.1 has CSTART
    /// cleared "when end of transfer (EOT) flag is set".
    fn transfer_end(&mut self, cx: &mut BusCx) {
        self.flags |= EOT;
        self.over(cx);
    }

    /// The transfer is over, and took what triggers came during it.
    fn over(&mut self, cx: &mut BusCx) {
        if let Err(fault) = self.triggers.take(cx) {
            cx.fault(fault);
        }
        self.cr1 &= !CSTART;
        self.is_over = true;
    }

    // ---- the triggers ----

    /// Watch the trigger that SPI_AUTOCR selects, if SPE and TRIGEN are set.
    fn trigger_select(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let is_on = self.is_on() && self.autocr & TRIGEN != 0;
        if is_on && !self.is_master() {
            // Section 68.8.1 has CSTART as the "master transfer start".
            return refused("the trigger of an SPI target (SPI_AUTOCR TRIGEN)");
        }
        let id = (self.autocr & TRIGSEL) >> TRIGSEL.trailing_zeros();
        self.triggers.select(is_on.then_some((id, self.autocr & TRIGPOL != 0)), cx)
    }

    /// Take the trigger's edges up to now, between transfers, one of which sets
    /// CSTART.
    fn trigger_take(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.triggers.take(cx)? {
            return Ok(());
        }
        self.start_check()?;
        self.cr1 |= CSTART;
        Ok(())
    }

    /// A fault if a controller cannot start a transfer after the last.
    fn start_check(&self) -> Result<(), PeripheralFault> {
        if self.is_over || self.flags & SUSP != 0 {
            return refused(
                "setting an SPI's CSTART after a transfer without clearing SUSP and SPE",
            );
        }
        Ok(())
    }

    // ---- the flags ----

    /// The frames that TSIZE leaves to write to SPI_TXDR.
    fn to_write(&self) -> usize {
        if self.tsize == 0 { usize::MAX } else { (self.tsize - self.written) as usize }
    }

    /// Section 68.8.6: "TXP is set despite SPI TxFIFO becomes inaccessible when
    /// SPI is reset or disabled". Section 68.4.12: a last incomplete packet has
    /// it follow "the number of remaining data".
    fn txp(&self) -> bool {
        let needed = self.packet().min(self.to_write());
        !self.is_on() || needed > 0 && self.tx.len() + needed <= self.capacity()
    }

    fn rxp(&self) -> bool {
        self.rx.len() >= self.packet()
    }

    /// Section 68.8.6: with TSIZE it is EOT, and otherwise set while "TxFIFO
    /// becomes empty and there is no activity on the bus".
    fn txc(&self) -> bool {
        if !self.is_on() {
            return true;
        }
        if self.tsize > 0 {
            return self.flags & EOT != 0;
        }
        let receiving = self.is_started() && !self.sends();
        self.tx.is_empty() && !self.shifting && !receiving
    }

    /// RXWNE and RXPLVL: whether RxFIFO holds four bytes, and the frames past
    /// the last four.
    fn level(&self) -> u32 {
        let bytes = self.rx.len() * self.frame_bytes();
        let frames = if self.bits() > 16 { 0 } else { bytes % 4 / self.frame_bytes() };
        let word = if bytes >= 4 { RXWNE } else { 0 };
        word | (frames as u32) << RXPLVL.trailing_zeros()
    }

    fn sr(&self) -> u32 {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        let left = if self.is_limited || !self.is_on() { 0 } else { self.tsize - self.done };
        let sr = self.flags | self.level() | left << 16;
        sr | bit(self.txp(), TXP)
            | bit(self.rxp(), RXP)
            | bit(self.txp() && self.rxp(), DXP)
            | bit(self.txc(), TXC)
    }

    /// Section 68.7: "When SPI is disabled, all the pending interrupt requests
    /// are blocked", but for that of MODF, which section 2.18.2 of ES0587 rev 6
    /// has blocked too.
    fn request(&self) -> bool {
        let mut enabled = self.ier;
        if enabled & EOT != 0 {
            enabled |= SUSP | TXC;
        }
        self.is_on() && self.sr() & 0xFFFF & enabled != 0
    }

    /// Change something at `cx.cycle`, keeping the interrupt request from
    /// before for that cycle: a flag requests the interrupt from the next.
    /// Drive the DMA requests that changed, and tell the gate.
    fn noting<T>(&mut self, cx: &mut BusCx, change: impl FnOnce(&mut Self, &mut BusCx) -> T) -> T {
        let before = self.request();
        let result = change(self, cx);
        if self.request() != before && self.changed_at != cx.cycle {
            self.requested_before = before;
            self.changed_at = cx.cycle;
        }
        self.drive_requests(cx);
        self.tell_gate(cx);
        result
    }

    /// Request the DMA for the rest of the packets that TXP and RXP have it
    /// move, and after the transfer for the rest of RxFIFO.
    fn drive_requests(&mut self, cx: &mut BusCx) {
        let enabled = if self.is_on() { self.cfg1 } else { 0 };
        if enabled & TXDMAEN == 0 || !self.sends() {
            self.owed[TX] = 0;
        } else if self.owed[TX] == 0 && self.txp() {
            self.owed[TX] = self.packet().min(self.to_write());
        }
        if enabled & RXDMAEN == 0 {
            self.owed[RX] = 0;
        } else if self.owed[RX] == 0 {
            let is_through = self.tsize > 0 && self.done == self.tsize;
            self.owed[RX] = match self.rxp() {
                true => self.packet(),
                false if is_through => self.rx.len(),
                false => 0,
            };
        }
        for (driver, drive) in self.requests.changes(self.owed.map(|frames| frames > 0)) {
            cx.drive(driver, drive);
        }
    }

    /// Tell the gate what closing it would do to the SPI now, if that changed.
    fn tell_gate(&mut self, cx: &mut BusCx) {
        let hold = if self.is_target() {
            Hold::Unstoppable("stopping the clock of an SPI target with SPE set")
        } else if !self.is_started() && !self.closing {
            match self.triggers.net() {
                // Section 68.4.15 has it ask for its clock at the trigger.
                Some(_) if !self.is_over => {
                    Hold::Unstoppable("stopping the clock of an SPI that waits for its trigger")
                }
                _ => Hold::Idle,
            }
        } else if self.pclk > 1 {
            Hold::Unstoppable("stopping the clock of a busy SPI with an APB prescaler above 1")
        } else {
            Hold::Working(BY)
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
        self.clock_ask(cx);
    }

    /// Tell the gate whether the SPI works in Stop mode, and needs its clock:
    /// section 68.4.15.
    fn clock_ask(&mut self, cx: &mut BusCx) {
        let is_shifting = self.is_started() || self.closing;
        let waits = self.triggers.net().is_some();
        let works = self.is_target() || is_shifting || waits || self.is_on() && self.is_over;
        let asks = works && (is_shifting || self.changes_request(cx.cycle));
        let since = self.in_stop.asks.unwrap_or(cx.time());
        let told = InStop { works, asks: asks.then_some(since), ..InStop::default() };
        gate::in_stop_tell(self.gate, &mut self.in_stop, told, cx);
    }

    /// Whether the interrupt request changes at the edge after `cycle`.
    fn changes_request(&self, cycle: u64) -> bool {
        self.changed_at >= cycle && self.request() != self.requested_before
    }

    /// Whether it asks for its clock at `cycle` until the interrupt request has
    /// changed.
    fn is_due(&self, cycle: u64) -> bool {
        self.in_stop.asks.is_some() && self.changes_request(cycle)
    }

    // ---- pins ----

    /// Drive the pins as they are outside a transfer.
    ///
    /// Section 68.8.4: AFCNTR has a controller keep them while SPE is clear.
    fn rest_pins(&mut self, cx: &mut BusCx) {
        let held = self.is_master() && (self.is_on() || self.cfg2 & AFCNTR != 0);
        let when = |held: bool, drive: Drive| if held { drive } else { Drive::HighZ };
        let idle = if self.format() & CPOL != 0 { Drive::High } else { Drive::Low };
        cx.drive(self.pins.sck.driver, when(held, idle));
        cx.drive(self.pins.nss.driver, when(held && self.drives_nss(), self.nss_level(false)));
        // Section 68.4.13: the data line "can immediately change its level
        // depending on the actual TxFIFO content".
        cx.drive(self.mosi().driver, when(held && self.sends(), Drive::Unknown));
        cx.drive(self.miso().driver, Drive::HighZ);
        cx.drive(self.pins.rdy.driver, when(!self.is_master(), Drive::Unknown));
    }

    /// The RDY signal, if RDIOM has a controller wait for its target to be
    /// ready.
    fn rdy(&self) -> Option<NetId> {
        (self.format() & RDIOM != 0).then_some(self.pins.rdy.input)
    }

    /// Whether the target is ready, or a controller does not ask. An RDY that
    /// floats, or is at a level nobody knows, is a finding, and not ready if it
    /// is allowed.
    fn is_ready(&self, cx: &mut BusCx) -> bool {
        let Some(net) = self.rdy() else { return true };
        let level = cx.nets.level(net);
        if let Some(finding) = Finding::unclear_input(level, net, cx.time(), BY) {
            cx.report(finding);
        }
        level == if self.cfg2 & RDIOP == 0 { Level::High } else { Level::Low }
    }

    /// The NSS signal, while an active level on it is a mode fault: with
    /// MASTER, and without SSM and SSOE (section 68.4.7).
    fn watched_nss(&self) -> Option<NetId> {
        let watched = self.is_master() && self.format() & (SSM | SSOE) == 0;
        watched.then_some(self.pins.nss.input)
    }

    /// Take a mode fault if the controller sees NSS active. An NSS that floats,
    /// or is at a level nobody knows, is a finding with SPE set, and inactive
    /// if it is allowed.
    fn nss_check(&mut self, cx: &mut BusCx) {
        let is_fault = if let Some(net) = self.watched_nss() {
            let level = cx.nets.level(net);
            if self.is_on()
                && let Some(finding) = Finding::unclear_input(level, net, cx.time(), BY)
            {
                cx.report(finding);
            }
            self.is_active(level)
        } else {
            self.is_master() && self.format() & SSM != 0 && self.is_selected_by_ssi()
        };
        if is_fault {
            self.noting(cx, Regs::mode_fault);
        }
    }

    /// Section 68.5.2: MODF is set, SPE and MASTER are cleared, and IOLOCK too
    /// (section 68.8.6).
    fn mode_fault(&mut self, cx: &mut BusCx) {
        if self.ier & MODF != 0 {
            let by = "MODF does not request the interrupt that MODFIE enables (ES0587 rev 6 \
                      section 2.18.2)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        let was_on = self.is_on();
        // No trigger can set CSTART without SPE.
        if let Err(fault) = self.triggers.select(None, cx) {
            cx.fault(fault);
        }
        self.flags |= MODF;
        self.cr1 &= !(SPE | IOLOCK);
        // While it is known which pins it drove.
        self.rest_pins(cx);
        self.cfg2 &= !MASTER;
        if was_on { self.switch(cx) } else { self.rest_pins(cx) }
    }

    /// SPE was set or cleared: section 68.8.1 has the FIFOs flushed, the CRC
    /// initialised and the state machine reset as it is cleared.
    fn switch(&mut self, cx: &mut BusCx) {
        let on = self.is_on();
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.pclk_hold(on);
        // On another kernel clock it counts each cycle of its clock domain.
        self.pclk = match shared.gates.on_own_clock(self.gate) {
            true => 1,
            false => shared.clocks.divider(self.apb),
        };
        self.enabled += 1;
        self.cr1 &= !CSTART;
        if on {
            self.flags &= !(OVR | UDR | CRCE | EOT);
        }
        self.tx.clear();
        self.rx.clear();
        (self.written, self.begun, self.done) = (0, 0, 0);
        self.owed = [0; 2];
        (self.in_crc, self.is_over, self.suspending) = (false, false, false);
        (self.shifting, self.closing, self.pulsed) = (false, false, false);
        self.crc_reset();
        let sck = cx.nets.level(self.pins.sck.input);
        self.target = Target::new(cx.time(), sck);
        self.rest_pins(cx);
    }

    fn crc_reset(&mut self) {
        let full = self.cr1 & CRC33_17 != 0;
        let polynomial = if self.is_limited {
            u64::from(self.crcpoly & 0xFFFF) | u64::from(full) << 16
        } else {
            u64::from(self.crcpoly) | u64::from(full) << 32
        };
        self.crc = Crc::new(polynomial, self.cr1 & TCRCINI != 0, self.cr1 & RCRCINI != 0);
    }

    // ---- registers ----

    /// A fault if SPE cannot be set with the settings as they are.
    fn settings_check(&self) -> Result<(), PeripheralFault> {
        if self.bits() < 8 && self.rdy().is_some() {
            // Section 68.8.4: "the RDIOM bit must be kept at zero".
            return refused("an SPI's RDY signal (SPI_CFG2 RDIOM) with DSIZE below 8 bits");
        }
        if self.bits() < 4 {
            return refused("an SPI's DSIZE below 3, which is \"not used\"");
        }
        if 2 * self.packet() * self.frame_bytes() > self.fifo_bytes() {
            // Section 68.4.12.
            return refused("an SPI's packet (FTHLV and DSIZE) of more than half of the FIFO");
        }
        if !self.has_crc() {
            return Ok(());
        }
        if self.is_ti() {
            return refused("an SPI's CRC (CRCEN) in TI mode");
        }
        let most = if self.is_limited { 0x3FF } else { 0xFFFF };
        if self.tsize == 0 || self.tsize == most {
            // Section 68.5.3: "The length of the transfer must be defined by
            // TSIZE", which "cannot be set to 0xFFFF".
            return refused("an SPI's CRC with TSIZE at 0 or its most");
        }
        if !self.crc_bits().is_multiple_of(self.bits()) {
            return refused("an SPI's CRCSIZE that is no multiple of DSIZE");
        }
        if self.crc.degree() < self.bits() {
            return refused("an SPI's CRC polynomial that is not longer than DSIZE");
        }
        if self.format() & LSBFRST != 0 {
            // No document says in which order the bits enter the CRC.
            return refused("an SPI's CRC (CRCEN) with LSBFRST set");
        }
        Ok(())
    }

    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CR1_BITS != 0 {
            return refused(RESERVED);
        }
        let was_on = self.is_on();
        let mut value = value;
        if self.flags & MODF != 0 {
            // Section 68.8.1: SPE "cannot be set when MODF error flag is
            // active".
            value &= !(SPE | CSTART);
        }
        let on = value & SPE != 0;
        let changed = self.cr1 ^ value;
        if was_on && on && changed & (HDDIR | TCRCINI | RCRCINI | CRC33_17) != 0 {
            return refused("changing HDDIR, TCRCINI, RCRCINI or CRC33_17 while SPE is set");
        }
        let starts = value & !self.cr1 & CSTART != 0;
        if starts && !(was_on && on) {
            // Section 68.8.1: "This bit can be set by software if SPI is
            // enabled only".
            return refused("setting an SPI's CSTART with SPE clear");
        }
        if starts && self.is_master() {
            self.start_check()?;
        }
        if value & CSUSP != 0 && !(on && self.is_started()) {
            return refused("setting an SPI's CSUSP without a controller's transfer under way");
        }
        let is_triggered = self.autocr & TRIGEN != 0;
        if value & CSUSP != 0 && is_triggered && cx.shared::<Shared>().oscillators_stopped {
            return refused(
                "an SPI's CSUSP set in Stop mode with TRIGEN, which blocks it (ES0587 rev 6 \
                 section 2.18.4)",
            );
        }
        // SPE protects IOLOCK, and only hardware clears it.
        let lock = if was_on { self.cr1 & IOLOCK } else { (self.cr1 | value) & IOLOCK };
        let kept = if was_on && !on { 0 } else { lock | self.cr1 & CSTART };
        let old = self.cr1;
        self.cr1 = value & !(CSUSP | IOLOCK) | kept;
        self.suspending |= value & CSUSP != 0;
        if !on {
            // While SPE is clear the CRC has its initial values.
            self.crc_reset();
        }
        if on && !was_on {
            self.crc_reset();
            if let Err(fault) = self.settings_check() {
                self.cr1 = old;
                return Err(fault);
            }
        }
        if !on && was_on && (self.closing || self.flags & EOT != 0 && self.target.in_frame()) {
            let by = "clearing SPE right after EOT cuts the SPI's outputs short (ES0587 rev 6 \
                      section 2.18.7)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        if on != was_on {
            self.switch(cx);
            if on && self.is_master() && self.cfg1 & BPASS != 0 && !self.pclk.is_multiple_of(2) {
                return refused(
                    "an SPI's BPASS with a kernel clock whose high time the model does not follow",
                );
            }
            self.trigger_select(cx)?;
        } else if !on {
            self.rest_pins(cx);
        }
        self.nss_check(cx);
        Ok(())
    }

    fn cfg1_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !CFG1_BITS != 0 || self.is_limited && value & LIMITED_RESERVED != 0 {
            return refused(RESERVED);
        }
        // Section 68.8.3: "write protected when SPI is enabled, except TXDMAEN
        // and RXDMAEN bits".
        let writable = if self.is_on() { TXDMAEN | RXDMAEN } else { u32::MAX };
        self.cfg1 = self.cfg1 & !writable | value & writable;
        if self.is_limited {
            self.cfg1 |= LIMITED_FIXED;
        }
        Ok(())
    }

    fn cfg2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !CFG2_BITS != 0 {
            return refused(RESERVED);
        }
        if self.is_on() || self.cr1 & IOLOCK != 0 {
            return Ok(());
        }
        if value & SP > ti::TI {
            // Section 68.8.4: "others: reserved, must not be used".
            return refused(RESERVED);
        }
        if value & (AFCNTR | MASTER) == AFCNTR {
            return refused("the pins of an SPI target with SPE clear (SPI_CFG2 AFCNTR)");
        }
        self.cfg2 = value;
        self.rest_pins(cx);
        self.nss_check(cx);
        Ok(())
    }

    /// Put the frames of an access in TxFIFO, the lowest first.
    fn txdr_write(&mut self, value: u32, size: Size) -> Result<(), PeripheralFault> {
        if !self.is_on() {
            return refused("writing SPI_TXDR while SPE is clear");
        }
        if !self.sends() {
            return refused("writing SPI_TXDR in a receive-only mode");
        }
        let count = self.frames_of(size)?.min(self.to_write());
        if self.tx.len() + count > self.capacity() {
            return refused("writing SPI_TXDR with TxFIFO full");
        }
        for index in 0..count {
            // Section 68.8.9: "Unused bits are ignored", as no shift takes
            // them.
            self.tx.push_back(value >> (8 * self.frame_bytes() * index));
        }
        self.owed[TX] = self.owed[TX].saturating_sub(count);
        if self.tsize > 0 {
            self.written += count as u32;
        }
        if self.tsize > 0 && count > 0 && self.written == self.tsize {
            // Section 68.8.6: "TXTF setting clears the TXPIE and DXPIE masks".
            self.flags |= TXTF;
            self.ier &= !(TXP | DXP);
        }
        Ok(())
    }

    /// Take the frames of an access from RxFIFO, or zeros for those that it
    /// does not have (section 68.4.12).
    fn rxdr_read(&mut self, size: Size) -> Result<u32, PeripheralFault> {
        if !self.is_on() {
            // Section 68.8.1: "receive data register is read zero".
            return Ok(0);
        }
        let count = self.frames_of(size)?;
        self.owed[RX] = self.owed[RX].saturating_sub(count);
        let width = 8 * self.frame_bytes();
        let frames = self.rx.drain(..count.min(self.rx.len()));
        Ok(frames.enumerate().fold(0, |value, (index, frame)| value | frame << (width * index)))
    }

    /// The frames that an access of `size` to a data register has.
    fn frames_of(&self, size: Size) -> Result<usize, PeripheralFault> {
        let bytes = match size {
            Size::Byte => 1,
            Size::Half => 2,
            Size::Word => 4,
        };
        match bytes / self.frame_bytes() {
            // Section 68.4.12: "FIFO data accesses of less than the configured
            // data size are forbidden."
            0 => refused("an access to SPI_TXDR or SPI_RXDR of less than a frame"),
            count => Ok(count),
        }
    }

    fn register_read(&mut self, offset: u32, size: Size) -> Result<u32, PeripheralFault> {
        // Section 68.8.11: SPI3 has only the low halves of the CRC's registers
        // and of SPI_UDRDR.
        let wide = if self.is_limited { 0xFFFF } else { u32::MAX };
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.tsize,
            reg::CFG1 => self.cfg1,
            reg::CFG2 => self.cfg2,
            reg::IER => self.ier,
            reg::SR => self.sr(),
            reg::AUTOCR => self.autocr,
            reg::IFCR | reg::TXDR => 0,
            reg::RXDR => self.rxdr_read(size)?,
            reg::CRCPOLY => self.crcpoly & wide,
            reg::TXCRC => self.crc.sent() & wide,
            reg::RXCRC => self.crc.received() & wide,
            reg::UDRDR => self.udrdr & wide,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::CR1 => return self.cr1_write(value, cx),
            reg::CR2 => {
                if value >> 16 != 0 || self.is_limited && value >> 10 != 0 {
                    return refused(RESERVED);
                }
                if self.is_on() && value != self.tsize {
                    // Section 68.8.2: "the SPI must be disabled".
                    return refused("changing an SPI's TSIZE while SPE is set");
                }
                self.tsize = value;
            }
            reg::CFG1 => return self.cfg1_write(value),
            reg::CFG2 => return self.cfg2_write(value, cx),
            reg::IER if value & !IER_BITS != 0 => return refused(RESERVED),
            reg::IER => self.ier = value,
            // Embassy writes 1 to every bit, of which the reserved ones have no
            // flag to clear.
            reg::IFCR => self.flags &= !value,
            reg::AUTOCR if value & !AUTOCR_BITS != 0 => return refused(RESERVED),
            reg::AUTOCR => {
                // Section 68.8.8: TRIGPOL and TRIGSEL "can be written only when
                // SPE = 0".
                let writable = if self.is_on() { TRIGEN } else { u32::MAX };
                let old = self.autocr;
                self.autocr = old & !writable | value & writable;
                if self.autocr != old {
                    return self.trigger_select(cx);
                }
            }
            // SPE protects these two (sections 68.8.11 and 68.8.14).
            reg::CRCPOLY | reg::UDRDR if self.is_on() => {}
            reg::TXDR => return self.txdr_write(value, size),
            reg::CRCPOLY => self.crcpoly = value,
            reg::UDRDR => self.udrdr = value,
            // Section 68.8.10: "Writing to the register is ignored."
            reg::RXDR | reg::SR | reg::TXCRC | reg::RXCRC => {}
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// The offset of the register an access is to.
    fn access_check(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("an SPI interface with its clock disabled in RCC");
        }
        let offset = addr - self.base;
        if size != Size::Word && !matches!(offset, reg::TXDR | reg::RXDR) {
            return refused("a byte or halfword access to an SPI register other than the data's");
        }
        Ok(offset)
    }
}

/// The fault of a reserved bit.
const RESERVED: &str = "a reserved bit of an SPI register";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.access_check(addr, size, cx)?;
        self.noting(cx, |regs, _| regs.register_read(offset, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate.kernel_check(cx)?;
        let offset = self.access_check(addr, size, cx)?;
        self.noting(cx, |regs, cx| regs.register_write(offset, value, size, cx))
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.request() } else { self.requested_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() || cx.shared::<Shared>().standby.is_some() || !self.is_target() {
            return Ok(false);
        }
        if self.is_ti() {
            // Section 68.5.1: "the clock generator is used to define the time"
            // at which it releases MISO.
            return refused("Stop mode with an SPI target in TI mode, whose clock it stops");
        }
        if self.format() & RDIOM != 0 {
            let by = "an SPI target with RDIOM set may stall in Stop mode if SCK stops as it is \
                      not ready (ES0587 rev 6 section 2.18.6)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        self.target.is_timed = false;
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        shared.gates.in_stop_set(self.gate, InStop::default());
        if self.is_on() {
            shared.clocks.pclk_hold(false);
        }
        self.clone_from(initial);
        self.triggers.select(None, cx)
    }
}

#[cfg(test)]
mod tests;
