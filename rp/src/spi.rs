//! An SPI controller, an Arm PL022: RP2040 datasheet section 4.4.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Spi`], and what happens over time is the frames on the
//! line, one after the other. SCK, CSn and TX are nets inside the chip,
//! which pins with the SPI as their function follow (see [`crate::pad`]).
//! The SPI samples the pins that are its RX itself, at each capture edge.
//!
//! # What is modelled
//!
//! The master in the Motorola SPI frame format, with each clock polarity
//! and phase and data of 4 to 16 bits, through the FIFOs, and the
//! transmit, receive, receive timeout and receive overrun interrupts.
//! The DREQs of the FIFOs pace the DMA (see [`crate::dreq`]): TX carries
//! the words the transmit FIFO has room for, and RX those the receive FIFO
//! holds, while the SPI and the DMA for the FIFO are enabled. A core's
//! access to a FIFO while a busy DMA channel is paced by its DREQ faults.
//!
//! A fault when selected: slave mode, loopback, the TI and Microwire frame
//! formats, the reserved data sizes, a clock prescale divisor of less than
//! 2, and a change of the format, the bit rate or the enable while a frame
//! is on the line.
//!
//! # Timing model
//!
//! A bit lasts CPSDVSR × (1 + SCR) periods of `clk_peri` (section
//! 4.4.3.6.1), two halves of whole periods, as CPSDVSR is even. A frame of
//! n bits counts in halves from CSn going low (sections 4.4.3.10 to
//! 4.4.3.13). Bit i, from the MSB, is propagated at half 2i + 1 and
//! captured at half 2i + 2. With SPH 0, SCK leaves its idle level at the
//! captures and returns at the propagations; with SPH 1, the other way
//! round. TX goes low half a bit after the last capture, at half 2n + 1,
//! and CSn high another half later. With SPH 1 a word in the transmit FIFO at
//! the last capture follows at once, with CSn held low.
//!
//! SCK has the idle level that SPO gives it while the SPI is enabled, and is
//! low while it is not.
//!
//! The RP2040's TX is always driven, and low between frames. The RP2350's is
//! released between them by nSSPOE, from CSn going high to it going low, but
//! where another word follows.
//!
//! The SPI is in the clock domain of `clk_peri` (see [`crate::clocks`]),
//! and counts its cycles. A frame starts two cycles after the first edge of
//! `clk_peri` at or after the write that gives the empty transmit FIFO a word,
//! or that enables the SPI with one there, or with the next pulse of the
//! prescaler, which divides `clk_peri` by half of CPSDVSR from the SPI's
//! enabling. CSn stays high for half a bit between frames. An interrupt that is
//! raised at an edge of `clk_peri` is requested from its next.
//!
//! The two cycles, the prescaler's pulses, the half bit, the level of TX after
//! the last bit and that of SCK while the SPI is disabled are an RP2040 B1's,
//! measured at two to eight cycles to a bit. Sections 4.4.3.10 to 4.4.3.13 do
//! not give them. That the start takes as long after the SPI is enabled and
//! that SCK is low again once the SPI is disabled is the model's choice.
//!
//! The system clock can change without an SPI noticing. If `clk_peri`
//! changes or stops, what is left of a frame on the line goes at the new
//! speed, or waits, and that is a finding. So is enabling an SPI while
//! `clk_peri` is stopped, or giving it a word to send then: the registers
//! are on the system clock and hold it, and nothing is sent until `clk_peri`
//! runs.
// TODO: measure on hardware where the 32 bits of the receive timeout begin.

use std::collections::VecDeque;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{self, first, join};

use crate::bus::{Block, Bus, Modelled, Refused};
use crate::clocks::gates::To;
use crate::dreq::Dreq;
use crate::{Shared, clocks};

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

const SSPCR0: u32 = 0x000;
const SSPCR1: u32 = 0x004;
const SSPDR: u32 = 0x008;
const SSPSR: u32 = 0x00C;
const SSPCPSR: u32 = 0x010;
const SSPIMSC: u32 = 0x014;
const SSPRIS: u32 = 0x018;
const SSPMIS: u32 = 0x01C;
const SSPICR: u32 = 0x020;
const SSPDMACR: u32 = 0x024;

/// The identification registers and what they read as (tables 528 to
/// 535).
const IDS: [(&str, u32, u32); 8] = [
    ("SSPPERIPHID0", 0xFE0, 0x22),
    ("SSPPERIPHID1", 0xFE4, 0x10),
    ("SSPPERIPHID2", 0xFE8, 0x34),
    ("SSPPERIPHID3", 0xFEC, 0x00),
    ("SSPPCELLID0", 0xFF0, 0x0D),
    ("SSPPCELLID1", 0xFF4, 0xF0),
    ("SSPPCELLID2", 0xFF8, 0x05),
    ("SSPPCELLID3", 0xFFC, 0xB1),
];

/// The registers the model implements.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "SSPCR0", offset: SSPCR0, reset: Some(0) },
    Modelled { name: "SSPCR1", offset: SSPCR1, reset: Some(0) },
    Modelled { name: "SSPDR", offset: SSPDR, reset: None },
    Modelled { name: "SSPSR", offset: SSPSR, reset: Some(TNF | TFE) },
    Modelled { name: "SSPCPSR", offset: SSPCPSR, reset: Some(0) },
    Modelled { name: "SSPIMSC", offset: SSPIMSC, reset: Some(0) },
    Modelled { name: "SSPRIS", offset: SSPRIS, reset: Some(TX) },
    Modelled { name: "SSPMIS", offset: SSPMIS, reset: Some(0) },
    Modelled { name: "SSPICR", offset: SSPICR, reset: Some(0) },
    Modelled { name: "SSPDMACR", offset: SSPDMACR, reset: Some(0) },
    Modelled { name: IDS[0].0, offset: IDS[0].1, reset: Some(IDS[0].2) },
    Modelled { name: IDS[1].0, offset: IDS[1].1, reset: Some(IDS[1].2) },
    Modelled { name: IDS[2].0, offset: IDS[2].1, reset: Some(IDS[2].2) },
    Modelled { name: IDS[3].0, offset: IDS[3].1, reset: Some(IDS[3].2) },
    Modelled { name: IDS[4].0, offset: IDS[4].1, reset: Some(IDS[4].2) },
    Modelled { name: IDS[5].0, offset: IDS[5].1, reset: Some(IDS[5].2) },
    Modelled { name: IDS[6].0, offset: IDS[6].1, reset: Some(IDS[6].2) },
    Modelled { name: IDS[7].0, offset: IDS[7].1, reset: Some(IDS[7].2) },
];

/// The FIFOs' depth: "8-locations deep" each (sections 4.4.2.4 and
/// 4.4.2.5).
const DEPTH: usize = 8;
/// The level at which the FIFOs' interrupts change: "four or more valid
/// entries in the receive FIFO" and "four or fewer valid entries in the
/// transmit FIFO" (DDI0194H sections 3.4.1 and 3.4.2).
const HALF: usize = 4;

// SSPCR0 (table 518).
const SCR: u32 = 8;
const SPH: u32 = 1 << 7;
const SPO: u32 = 1 << 6;
const FRF: u32 = 3 << 4;
const DSS: u32 = 0xF;

// SSPDMACR (table 527).
const TXDMAE: u32 = 1 << 1;
const RXDMAE: u32 = 1 << 0;

// SSPCR1 (table 519).
const MS: u32 = 1 << 2;
const SSE: u32 = 1 << 1;
const LBM: u32 = 1 << 0;

// SSPSR (table 521).
const BSY: u32 = 1 << 4;
const RFF: u32 = 1 << 3;
const RNE: u32 = 1 << 2;
const TNF: u32 = 1 << 1;
const TFE: u32 = 1 << 0;

// The interrupts, as in SSPIMSC, SSPRIS, SSPMIS and SSPICR (tables 523
// to 526).
const TX: u32 = 1 << 3;
const RX: u32 = 1 << 2;
const RT: u32 = 1 << 1;
const ROR: u32 = 1 << 0;
const INTERRUPTS: u32 = 0xF;

/// The cycles of `clk_peri` from a word's arrival in the empty transmit FIFO to
/// its frame, for the "Synchronization registers and handshaking logic" between
/// the two clocks (section 4.4.2.9).
const TO_START: u64 = 2;
/// The cycles of `clk_peri` from the SPI's enabling to the first pulse of its
/// prescaler. Any other as many pulses later would do as well.
const PRESCALER: u64 = 1;
/// The receive timeout: "a fixed 32 bit period" (DDI0194H section
/// 3.4.4), in halves of a bit.
const TIMEOUT: u64 = 64;

/// Whether a `clk_peri` of `peri` hertz is too fast for an SPI with a system
/// clock of `sys`: "The frequency of SSPCLK must be less than or equal to
/// that of PCLK" (section 4.4.3.4).
pub(crate) fn too_fast(peri: u64, sys: u64) -> bool {
    peri > sys
}

/// Why an SPI refuses clocks that are [`too_fast`].
pub(crate) const TOO_FAST: &str = "a clk_peri faster than clk_sys";

/// TX between the frames on the RP2040: "arbitrarily forced LOW", with nSSPOE
/// "not connected to the pad" (section 4.4.3.10).
#[cfg(feature = "rp2040")]
pub(crate) const TX_DRIVEN: Drive = Drive::Low;

/// TX between the frames on the RP2350, whose pad nSSPOE controls (RP2350
/// datasheet, section 12.3.1). It "is forced HIGH" then, "making the transmit
/// pad high impedance", for a master too (DDI0194H section 2.3.10).
// TODO: measure on hardware: sections 12.3.4.10 to 12.3.4.14 of the RP2350's
// datasheet say that nSSPOE is "not connected to the pad in RP2350", in the
// words of the RP2040's.
#[cfg(feature = "rp2350")]
pub(crate) const TX_RELEASED: Drive = Drive::HighZ;

/// An SPI's outputs to the pads, nets inside the chip with the SPI's
/// drivers on them, and its DREQs.
#[derive(Clone, Copy)]
pub(crate) struct Outputs {
    sck: (NetId, DriverId),
    csn: (NetId, DriverId),
    tx: (NetId, DriverId),
    /// What TX is between frames.
    tx_idle: Drive,
    /// DREQ_SPIn_TX and DREQ_SPIn_RX (table 120).
    pub dreqs: [Dreq; 2],
}

impl Outputs {
    /// The outputs of SPI `index`, idle as after reset, and its DREQs,
    /// with no words. `tx_idle` is what TX is between frames: see
    /// [`TX_DRIVEN`] and [`TX_RELEASED`].
    pub(crate) fn new(sim: &mut sim::Builder, index: usize, tx_idle: Drive) -> Outputs {
        let mut output = |name: &str, idle: Drive| {
            let net = sim.net_add(format!("SPI{index}_{name}"));
            let driver = sim.driver_add(net, INTERNAL);
            sim.drive(driver, idle);
            (net, driver)
        };
        let (sck, csn) = (output("SCK", Drive::Low), output("CSN", Drive::High));
        let tx = output("TX", tx_idle);
        let dreqs = ["TX", "RX"].map(|fifo| Dreq::new(sim, &format!("DREQ_SPI{index}_{fifo}"), 0));
        Outputs { sck, csn, tx, tx_idle, dreqs }
    }

    /// The net of SCK, CSn or TX, for the pin whose role in table 280 is
    /// `role`: 1 for CSn, 2 for SCK and 3 for TX.
    pub(crate) fn of_role(&self, role: usize) -> NetId {
        [self.csn, self.sck, self.tx][role - 1].0
    }
}

/// A frame on the line, and what its halves are counted with.
#[derive(Clone, Copy)]
struct Frame {
    /// The cycle of `clk_peri` at which CSn went low for it, or the frame
    /// before it ended.
    start: u64,
    /// The periods of `clk_peri` in half a bit.
    half: u64,
    /// The word sent, and its number of bits.
    data: u16,
    bits: u32,
    sph: bool,
    spo: bool,
}

/// The cycle of `clk_peri` that is `halves` halves of a bit from the start of
/// `frame`.
fn edge(frame: &Frame, halves: u64) -> u64 {
    frame.start + halves * frame.half
}

#[derive(Clone)]
pub(crate) struct Spi {
    /// 0 for SPI0 and 1 for SPI1.
    index: usize,
    /// The number of its interrupt.
    interrupt: u32,
    outputs: Outputs,
    cr0: u32,
    cr1: u32,
    cpsr: u32,
    imsc: u32,
    dmacr: u32,
    /// The raw interrupt status.
    ris: u32,
    /// The interrupts among them that were raised at the cycle
    /// `raised_at`.
    fresh: u32,
    raised_at: u64,
    tx: VecDeque<u16>,
    /// The cycle of `clk_peri` from which the SPI sends what `tx` holds.
    ready_at: u64,
    /// The cycle of `clk_peri` that the prescaler counts from.
    enabled_at: u64,
    rx: VecDeque<u16>,
    /// The words the DREQs last carried, TX's and RX's.
    offered: [usize; 2],
    /// A frame is on the line, from CSn going low to it going high.
    sending: bool,
    /// The cycle at which the receive timeout ends.
    timeout_at: Option<u64>,
}

impl Spi {
    pub(crate) fn new(index: usize, interrupt: u32, outputs: Outputs) -> Spi {
        Spi {
            index,
            interrupt,
            outputs,
            cr0: 0,
            cr1: 0,
            cpsr: 0,
            imsc: 0,
            dmacr: 0,
            ris: TX,
            fresh: 0,
            raised_at: 0,
            tx: VecDeque::new(),
            ready_at: 0,
            enabled_at: 0,
            rx: VecDeque::new(),
            offered: [0; 2],
            sending: false,
            timeout_at: None,
        }
    }

    /// Tell the clocks whether the SPI is enabled.
    fn share(&self, cx: &mut BusCx) {
        let (bit, shared) = (1 << self.index, cx.shared::<Shared>());
        let enabled = if self.cr1 & SSE != 0 { bit } else { 0 };
        if shared.spis_enabled & bit != enabled {
            cx.shared_mut::<Shared>().spis_enabled ^= bit;
        }
    }

    /// Raise interrupts in the raw status at `cycle`.
    fn raise(&mut self, interrupts: u32, cycle: u64) {
        let new = interrupts & !self.ris;
        if self.raised_at != cycle {
            (self.fresh, self.raised_at) = (0, cycle);
        }
        self.fresh |= new;
        self.ris |= new;
    }

    /// Have the transmit and receive interrupts, and the DREQs, as the
    /// FIFOs are at this cycle.
    fn update(&mut self, cx: &mut BusCx) {
        let flag = |set: bool, flag: u32| if set { flag } else { 0 };
        let levels = flag(self.tx.len() <= HALF, TX) | flag(self.rx.len() >= HALF, RX);
        self.raise(levels, cx.cycle);
        self.ris = self.ris & !(TX | RX) | levels;
        // "All request signals are deasserted if the PrimeCell SSP is
        // disabled, or the DMA enable signal is cleared" (section
        // 4.4.3.16).
        let enabled = |dmae: u32| self.cr1 & SSE != 0 && self.dmacr & dmae != 0;
        let words = [
            if enabled(TXDMAE) { DEPTH - self.tx.len() } else { 0 },
            if enabled(RXDMAE) { self.rx.len() } else { 0 },
        ];
        for (index, dreq) in self.outputs.dreqs.iter().enumerate() {
            if words[index] != self.offered[index] {
                dreq.offer(words[index], cx);
            }
        }
        self.offered = words;
    }

    /// Refuse a core's access to the FIFO with the DREQ `dreq`, 0 for TX
    /// and 1 for RX, while a busy DMA channel is paced by it: "the user
    /// must not access a FIFO which is currently being serviced by the
    /// DMA" (section 2.5.3.2).
    fn check_served(&self, dreq: usize, cx: &BusCx) -> Result<(), Refused> {
        if !cx.outside() && self.outputs.dreqs[dreq].served(cx.nets) {
            return Err(Refused::Unmodelled("a core's access to an SPI FIFO that the DMA serves"));
        }
        Ok(())
    }

    /// Whether the model has the SPI as `cr0`, `cr1` and `cpsr` set it
    /// up.
    fn check(cr0: u32, cr1: u32, cpsr: u32, cx: &BusCx) -> Result<(), Refused> {
        let what = if cr1 & MS != 0 {
            "slave mode (MS)"
        } else if cr1 & LBM != 0 {
            "loopback (LBM)"
        } else if cr0 & FRF == 1 << 4 {
            "the TI synchronous serial frame format (FRF)"
        } else if cr0 & FRF == 2 << 4 {
            "the National Microwire frame format (FRF)"
        } else if cr0 & FRF == FRF {
            // "Reserved, undefined operation" (table 518).
            "a reserved frame format (FRF)"
        } else if cr1 & SSE == 0 {
            return Ok(());
        } else if cr0 & DSS < 3 {
            // "Reserved, undefined operation" (table 518).
            "a reserved data size (DSS)"
        } else if cpsr < 2 {
            // "Must be an even number from 2-254" (table 522).
            "a clock prescale divisor (CPSDVSR) of less than 2"
        } else {
            let (clocks, now) = (cx.shared::<Shared>().clocks, cx.time());
            let sys = clocks.sys_hz(now).expect("the system clock runs");
            if !clocks.peri_hz(now).is_some_and(|peri| too_fast(peri, sys)) {
                return Ok(());
            }
            TOO_FAST
        };
        Err(Refused::Unmodelled(what))
    }

    /// The name that findings know the SPI by.
    fn name(&self) -> &'static str {
        ["SPI0", "SPI1"][self.index]
    }

    /// Report an SPI that is enabled, or given work, while `clk_peri` is
    /// stopped.
    fn needs_clock(&self, cx: &mut BusCx) {
        if self.cr1 & SSE != 0 {
            clocks::needs_peri(cx, To::Spi(self.index), self.name());
        }
    }

    /// The edge of `clk_peri` at which the frame of a word that arrives now in
    /// the empty transmit FIFO can start: once it is through to that clock,
    /// with the next pulse of the prescaler, one in half of CPSDVSR.
    fn ready_from(&self, cx: &BusCx) -> u64 {
        let (at, period) = (cx.next_edge() + TO_START, u64::from(self.cpsr / 2).max(1));
        self.enabled_at + at.saturating_sub(self.enabled_at).next_multiple_of(period)
    }

    /// The edge of `clk_peri` at which the frame of the next word of the
    /// transmit FIFO can start, if the SPI is enabled and has one.
    fn due(&mut self, cx: &BusCx) -> Option<u64> {
        (self.cr1 & SSE != 0 && !self.tx.is_empty()).then(|| cx.next_edge().max(self.ready_at))
    }

    /// The frame of the next word of the transmit FIFO, starting at this
    /// cycle, if the SPI is enabled and has one.
    fn next(&mut self, cx: &mut BusCx) -> Option<Frame> {
        if self.cr1 & SSE == 0 || cx.cycle < self.ready_at {
            return None;
        }
        let data = self.tx.pop_front()?;
        self.update(cx);
        (self.sending, self.timeout_at) = (true, None);
        Some(Frame {
            start: cx.cycle,
            half: u64::from(self.cpsr / 2) * u64::from(1 + (self.cr0 >> SCR & 0xFF)),
            data,
            bits: (self.cr0 & DSS) + 1,
            sph: self.cr0 & SPH != 0,
            spo: self.cr0 & SPO != 0,
        })
    }

    /// The level of RX: the OR of the pins with it as their function
    /// (section 2.19.2).
    fn sample(&self, cx: &mut BusCx) -> bool {
        let by = ["SPI0's receive data", "SPI1's receive data"][self.index];
        let mut high = false;
        for pin in 0..cx.shared::<Shared>().bank0.len() {
            let pad = cx.shared::<Shared>().bank0[pin];
            if pad.receives_for_spi() != Some(self.index) {
                continue;
            }
            high |= pad.input(by, cx);
        }
        high
    }

    /// Take in the word `data`, received at its last capture.
    fn received(&mut self, data: u16, cx: &mut BusCx) {
        // The receive timeout "is deasserted [...] if new data is
        // received" (DDI0194H section 3.4.4).
        self.ris &= !RT;
        if self.rx.len() == DEPTH {
            // "Data is over-written in the receive shift register, but
            // not the FIFO" (DDI0194H section 3.4.3).
            self.raise(ROR, cx.cycle);
        } else {
            self.rx.push_back(data);
        }
        self.update(cx);
    }

    /// End the frame `frame`, whose CSn goes high at this cycle.
    fn ended(&mut self, frame: &Frame) {
        self.sending = false;
        self.timeout_at = Some(edge(frame, 2 * u64::from(frame.bits) + 2 + TIMEOUT));
    }

    /// The cycle the receive timeout ends at. A timeout that has ended
    /// raises its interrupt, if the receive FIFO is not empty.
    fn idle(&mut self, cx: &BusCx) -> Option<u64> {
        if self.timeout_at.is_some_and(|at| at <= cx.cycle) {
            self.timeout_at = None;
            if !self.rx.is_empty() {
                self.raise(RT, cx.cycle);
            }
        }
        self.timeout_at
    }

    /// Have TX as it is between frames.
    fn tx_rest(&self, cx: &mut BusCx) {
        let Outputs { tx: (_, driver), tx_idle, .. } = self.outputs;
        if cx.nets.drive_of(driver) != tx_idle {
            cx.drive(driver, tx_idle);
        }
    }

    /// Drive SCK idle between frames, at the level SPO gives it, or low while
    /// the SPI is disabled.
    fn rest(&self, cx: &mut BusCx) {
        let (_, driver) = self.outputs.sck;
        let drive = match self.cr1 & SSE != 0 && self.cr0 & SPO != 0 {
            true => Drive::High,
            false => Drive::Low,
        };
        if !self.sending && cx.nets.drive_of(driver) != drive {
            cx.drive(driver, drive);
        }
    }
}

/// Drive `driver` high or low, if it does not already.
fn set(cx: &Cx<Bus<Spi>>, (_, driver): (NetId, DriverId), high: bool) {
    let drive = if high { Drive::High } else { Drive::Low };
    if cx.nets(|nets, _| nets.drive_of(driver)) != drive {
        cx.drive(driver, drive);
    }
}

/// Send the words of the transmit FIFO and receive as many, for as long as
/// the chip runs.
pub(crate) async fn run(cx: Cx<Bus<Spi>>) {
    // The clock first, to go by the frame that was on the line before.
    let watch = clocks::peri_watch(
        &cx,
        |spi| To::Spi(spi.index),
        |spi: &Spi| spi.sending.then(|| spi.name()),
    );
    join(watch, transfer(&cx)).await;
}

/// Send the frames, one after the other.
async fn transfer(cx: &Cx<Bus<Spi>>) {
    loop {
        let Some(due) = cx.access(|spi, bus| spi.block.due(bus)) else {
            let timeout = cx.access(|spi, bus| {
                spi.block.tx_rest(bus);
                spi.block.idle(bus)
            });
            let mut waits = vec![cx.written()];
            waits.extend(timeout.map(|cycle| cx.until(cycle)));
            first(waits).await;
            continue;
        };
        if due > cx.now() {
            first([cx.until(due), cx.written()]).await;
            continue;
        }
        if let Some(frame) = cx.access(|spi, bus| spi.block.next(bus)) {
            send(cx, frame).await;
        }
    }
}

/// Send the frame `frame`, and with SPH 1 those that follow it at once,
/// and wait out the time between frames.
async fn send(cx: &Cx<Bus<Spi>>, mut frame: Frame) {
    let outputs = cx.regs(|spi| spi.block.outputs);
    let until = async |frame: &Frame, halves: u64| cx.until(edge(frame, halves)).await;
    set(cx, outputs.csn, false);
    // "The nSSPOE line is driven LOW, enabling the master SSPTXD output pad"
    // (DDI0194H section 2.3.10).
    set(cx, outputs.tx, false);
    loop {
        let (bits, active) = (frame.bits, !frame.spo);
        let mut data = 0;
        for bit in 0..bits {
            let halves = 2 * u64::from(bit);
            until(&frame, halves + 1).await;
            // "The data is now captured on the rising and propagated on
            // the falling edges" with SPO 0 and SPH 0, and the other way
            // round with SPH 1 (sections 4.4.3.10 and 4.4.3.11). SPO
            // inverts SCK (sections 4.4.3.12 and 4.4.3.13).
            set(cx, outputs.tx, frame.data >> (bits - 1 - bit) & 1 != 0);
            set(cx, outputs.sck, active == frame.sph);
            until(&frame, halves + 2).await;
            set(cx, outputs.sck, active != frame.sph);
            let high = cx.access(|spi, bus| spi.block.sample(bus));
            data = data << 1 | u16::from(high);
        }
        let last = 2 * u64::from(bits);
        let next = cx.access(|spi, bus| {
            spi.block.received(data, bus);
            // "For continuous back-to-back transfers, the SSPFSSOUT pin
            // is held LOW between successive data words" with SPH 1
            // (section 4.4.3.11).
            if frame.sph { spi.block.next(bus) } else { None }
        });
        if let Some(next) = next {
            frame = next;
            continue;
        }
        until(&frame, last + 1).await;
        set(cx, outputs.tx, false);
        set(cx, outputs.sck, frame.spo);
        // "the SSPFSSOUT line is returned to its idle HIGH state one
        // SSPCLKOUT period after the last bit has been captured" (section
        // 4.4.3.10).
        until(&frame, last + 2).await;
        set(cx, outputs.csn, true);
        cx.access(|spi, bus| {
            // It stays enabled through a continuous transfer (figure 99 of the
            // RP2350's datasheet).
            if spi.block.tx.is_empty() {
                spi.block.tx_rest(bus);
            }
            spi.block.ended(&frame);
        });
        // With SPH 0 "the SSPFSSOUT signal must be pulsed HIGH between
        // each data word transfer" (section 4.4.3.10). For how long, the
        // datasheet does not say.
        until(&frame, last + 3).await;
        return;
    }
}

impl Block for Spi {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            SSPCR0 => Ok(self.cr0),
            SSPCR1 => Ok(self.cr1),
            SSPDR => {
                self.check_served(1, cx)?;
                // The reset value of the data is "undef" (table 520), and
                // nothing says what an empty FIFO reads as.
                let empty = "a read of SSPDR with the receive FIFO empty";
                let data = self.rx.pop_front().ok_or(Refused::Unmodelled(empty))?;
                // The receive timeout "is deasserted if the receive FIFO
                // becomes empty by subsequent reads" (DDI0194H section
                // 3.4.4).
                if self.rx.is_empty() {
                    self.ris &= !RT;
                }
                self.update(cx);
                Ok(u32::from(data))
            }
            SSPSR => {
                let flag = |set: bool, flag: u32| if set { flag } else { 0 };
                // BSY: "SSP is currently transmitting and/or receiving a
                // frame or the transmit FIFO is not empty" (table 521).
                Ok(flag(self.sending || !self.tx.is_empty(), BSY)
                    | flag(self.rx.len() == DEPTH, RFF)
                    | flag(!self.rx.is_empty(), RNE)
                    | flag(self.tx.len() < DEPTH, TNF)
                    | flag(self.tx.is_empty(), TFE))
            }
            SSPCPSR => Ok(self.cpsr),
            SSPIMSC => Ok(self.imsc),
            SSPRIS => Ok(self.ris),
            SSPMIS => Ok(self.ris & self.imsc),
            // Write-clear in table 526, which does not say what a read
            // returns.
            SSPICR => Err(Refused::Unmodelled("a read of the write-only SSPICR")),
            SSPDMACR => Ok(self.dmacr),
            _ => match IDS.iter().find(|&&(_, id, _)| id == offset) {
                Some(&(_, _, value)) => Ok(value),
                None => Err(Refused::NoModel),
            },
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let on_the_line = |changes: bool| match changes && self.sending {
            true => Err(Refused::Unmodelled(
                "a change of the format or the bit rate while a frame is on the line",
            )),
            false => Ok(()),
        };
        match offset {
            SSPCR0 => {
                let cr0 = value & 0xFFFF;
                on_the_line(cr0 != self.cr0)?;
                Spi::check(cr0, self.cr1, self.cpsr, cx)?;
                self.cr0 = cr0;
                self.rest(cx);
            }
            SSPCR1 => {
                let cr1 = value & 0xF;
                if self.sending && cr1 & SSE == 0 {
                    return Err(Refused::Unmodelled(
                        "disabling the SPI while a frame is on the line",
                    ));
                }
                on_the_line(cr1 != self.cr1)?;
                Spi::check(self.cr0, cr1, self.cpsr, cx)?;
                let enables = cr1 & !self.cr1 & SSE != 0;
                self.cr1 = cr1;
                self.share(cx);
                self.rest(cx);
                if enables {
                    self.enabled_at = cx.next_edge() + PRESCALER;
                    self.ready_at = self.ready_from(cx);
                    self.needs_clock(cx);
                }
                self.update(cx);
            }
            SSPDR => {
                self.check_served(0, cx)?;
                if self.tx.len() == DEPTH {
                    let full = "a write to SSPDR with the transmit FIFO full";
                    return Err(Refused::Unmodelled(full));
                }
                // "Unused bits at the top are ignored by transmit logic"
                // (table 520).
                if self.tx.is_empty() {
                    self.ready_at = self.ready_from(cx);
                    self.needs_clock(cx);
                }
                self.tx.push_back(value as u16);
                self.update(cx);
            }
            SSPCPSR => {
                // "The least significant bit always returns zero on reads"
                // (table 522).
                let cpsr = value & 0xFE;
                on_the_line(cpsr != self.cpsr)?;
                Spi::check(self.cr0, self.cr1, cpsr, cx)?;
                self.cpsr = cpsr;
            }
            SSPIMSC => self.imsc = value & INTERRUPTS,
            SSPICR => self.ris &= !(value & (RT | ROR)),
            SSPDMACR => {
                self.dmacr = value & (TXDMAE | RXDMAE);
                self.update(cx);
            }
            // Read-only in tables 521, 524, 525 and 528 to 535, which do
            // not say what a write does.
            SSPSR | SSPRIS | SSPMIS => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            _ if IDS.iter().any(|&(_, id, _)| id == offset) => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self) {
        *self = Spi::new(self.index, self.interrupt, self.outputs);
    }

    /// An interrupt raised at one edge of `clk_peri` is requested from the
    /// next.
    ///
    /// "A combined interrupt output is generated as an OR function of the
    /// individual interrupt requests" (section 4.4.2.7).
    fn interrupts(&self, cycle: u64) -> u64 {
        let fresh = if self.raised_at == cycle { self.fresh } else { 0 };
        if self.ris & self.imsc & !fresh != 0 { 1 << self.interrupt } else { 0 }
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests;
