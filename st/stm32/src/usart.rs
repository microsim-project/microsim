//! USART, as on the STM32C0 and other families with the same block:
//! RM0490 rev 6 section 26. Asynchronous mode, 8 data bits, no parity, one or
//! two stop bits, oversampling by 16, with the FIFOs disabled.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and what happens over time is a transmitter and
//! a receiver side by side. Its pins are the signals `<name>_TX` and
//! `<name>_RX`, which the GPIO ports route to pins in alternate-function
//! mode.
//!
//! RM0490 rev 6 table 124 gives each instance the full or the basic feature
//! set. What the model covers is the same in both, except that only the full
//! set has the prescaler (USART_PRESC) and REACK.
//!
//! # Timing model
//!
//! The kernel clock is PCLK: HCLK, the chip's clock, divided by the APB
//! prescaler (see [`crate::clocks`]). A bit lasts USARTDIV × prescaler
//! kernel cycles (RM0490 rev 6 section 26.5.7: with oversampling by 16, baud =
//! clock / USARTDIV), which the model counts in HCLK cycles. When HCLK
//! changes, the bits stretch or shrink with it; the APB prescaler cannot
//! change while the USART is enabled.
//!
//! Transmitter (section 26.5.5): enabling it (UE and TE) drives TX high
//! and sends an idle frame, ten (or eleven) bits of high. A byte written
//! to TDR while nothing is being sent goes straight into the shift
//! register: its start bit begins at the edge of the write, and TXE stays
//! set. A byte written while a frame (or the idle frame) is going out
//! waits in TDR, with TXE clear, until that frame ends. At the end of a
//! data frame with nothing waiting, TC is set. Disabling the transmitter
//! hands the pin back to the port's configuration (section 26.5.2).
//!
//! Receiver (section 26.5.6): RX is sampled at kernel edges, each sample
//! seeing the level RX had just before the edge, as an input register
//! does. Sample 1 of a start bit is the first edge that sees RX low after
//! high. Samples are 1/16 of a bit apart, counted from there, rounded down
//! to kernel edges, which are every APB-prescaler HCLK edges from sample
//! 1 on. The start bit
//! needs at least two of samples 3, 5 and 7 low and two of 8, 9 and 10
//! low, or the receiver goes back to waiting; a bit is the majority of
//! its samples 8, 9 and 10. Any sample out of step with its bit's value
//! sets NE. The stop bit voting low sets FE. The byte moves to RDR, and
//! RXNE is set, at sample 10 of the stop bit with one stop bit, and at the
//! end of the first stop bit with two. If RXNE is still set then, the byte
//! is lost and ORE is set.
//!
//! A flag raised at one kernel edge requests the interrupt from the next
//! edge on. The interrupt is TXE & TXEIE, TC & TCIE, RXNE & RXNEIE, ORE &
//! (RXNEIE | EIE), or FE & EIE.
//!
//! DMA (section 26.5.19): TXE with DMAT requests a write of TDR on the signal
//! `<name>_TX_DMA`, and RXNE with DMAR a read of RDR on `<name>_RX_DMA`,
//! which the DMAMUX routes to the DMA (see [`crate::dmamux`]). The write or
//! read clears the flag, and so the request. With DMAR, a frame with noise
//! or a framing error sets its flag but not RXNE, so the DMA does not take
//! it (USART_CR3 DDRE = 0).
//!
//! The registers take words (section 26.8), and a byte or half-word access is
//! the word that the APB bridge makes of it (see [`crate::apb`]).
// TODO: measure on hardware: the phase of the transmitter's bit clock
// against a TDR write or TE being set; when TEACK and REACK follow TE and
// RE (the model: at once); whether RXNE rises at sample 10 or at the end
// of a single stop bit; the receiver's sample phase against the falling
// edge, and which HCLK edges the PCLK edges are when the APB prescaler
// divides; whether FE raises the interrupt with EIE outside DMA mode (the
// register description says it does, table 133 says "in multibuffer
// communication").
//!
//! Not modelled, and a fault when selected: the FIFOs, parity, 7- and
//! 9-bit words, oversampling by 8, one-bit sampling, the receiver timeout,
//! idle-line detection (IDLEIE; IDLE always reads 0), character match,
//! mute mode, break characters, auto baud rate, LIN, IrDA, smartcard,
//! synchronous, half-duplex and RS-485 modes, hardware flow control,
//! disabling DMA on a reception error (DDRE), inverted or swapped pins, MSB
//! first, wake-up from Stop, a kernel clock other than PCLK, and disabling
//! the transmitter or the USART while it is sending.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::join;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time};
use microsim_core::{Finding, PeripheralFault};

use crate::apb::Word;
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
    pub const CR3: u32 = 0x08;
    pub const BRR: u32 = 0x0C;
    pub const GTPR: u32 = 0x10;
    pub const RTOR: u32 = 0x14;
    pub const RQR: u32 = 0x18;
    pub const ISR: u32 = 0x1C;
    pub const ICR: u32 = 0x20;
    pub const RDR: u32 = 0x24;
    pub const TDR: u32 = 0x28;
    pub const PRESC: u32 = 0x2C;
}

// USART_CR1, FIFOs disabled.
pub const UE: u32 = 1 << 0;
pub const RE: u32 = 1 << 2;
pub const TE: u32 = 1 << 3;
pub const RXNEIE: u32 = 1 << 5;
pub const TCIE: u32 = 1 << 6;
pub const TXEIE: u32 = 1 << 7;
/// What the model supports in CR1: the enables and interrupt enables
/// above, and PEIE, PS and WAKE, which do nothing without parity or mute
/// mode.
const CR1_MODELLED: u32 = UE | RE | TE | RXNEIE | TCIE | TXEIE | 1 << 8 | 1 << 9 | 1 << 11;
/// What the rest of CR1 is, for the fault.
const CR1_UNMODELLED: &[(u32, &str)] = &[
    (1 << 1, "USART wake-up from Stop mode (UESM)"),
    (1 << 4, "USART idle-line detection (IDLEIE)"),
    (1 << 10, "USART parity (PCE)"),
    (1 << 12 | 1 << 28, "USART word lengths other than 8 bits (M)"),
    (1 << 13, "USART mute mode (MME)"),
    (1 << 14, "USART character match (CMIE)"),
    (1 << 15, "USART oversampling by 8 (OVER8)"),
    (0x3FF << 16, "USART driver enable timing (DEAT, DEDT)"),
    (1 << 26, "USART receiver timeout (RTOIE)"),
    (1 << 27, "USART end of block (EOBIE)"),
    (0x7 << 29, "USART FIFOs (FIFOEN, TXFEIE, RXFFIE)"),
];

// USART_CR2: STOP.
const STOP: u32 = 0b11 << 12;
const STOP_1: u32 = 0b00 << 12;
const STOP_2: u32 = 0b10 << 12;

// USART_CR3.
pub const EIE: u32 = 1 << 0;
pub const DMAR: u32 = 1 << 6;
pub const DMAT: u32 = 1 << 7;

// USART_ISR, FIFOs disabled.
pub const FE: u32 = 1 << 1;
pub const NE: u32 = 1 << 2;
pub const ORE: u32 = 1 << 3;
pub const RXNE: u32 = 1 << 5;
pub const TC: u32 = 1 << 6;
pub const TXE: u32 = 1 << 7;
pub const BUSY: u32 = 1 << 16;
pub const TEACK: u32 = 1 << 21;
pub const REACK: u32 = 1 << 22;

// USART_RQR.
const RXFRQ: u32 = 1 << 3;

// USART_ICR: the clear bits that exist on some instance. Those of
// features the model lacks have nothing to clear.
const ICR_BITS: u32 = 0x0012_3BFF;

/// Index into `Regs::raised_at`.
#[derive(Clone, Copy)]
enum Flag {
    Txe,
    Tc,
    Rxne,
    Ore,
    Fe,
}

/// The registers of a USART. ISR resets to TXE and TC, as with the FIFO off.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "GTPR", offset: reg::GTPR, reset: Some(0) },
    ModelledRegister { name: "RTOR", offset: reg::RTOR, reset: Some(0) },
    ModelledRegister { name: "RQR", offset: reg::RQR, reset: Some(0) },
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0x0000_00C0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "RDR", offset: reg::RDR, reset: Some(0) },
    ModelledRegister { name: "TDR", offset: reg::TDR, reset: Some(0) },
    ModelledRegister { name: "PRESC", offset: reg::PRESC, reset: Some(0) },
];

pub type Usart = Async<Regs>;

/// Add a USART, with its TX and RX signals.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let full = match description.variant.as_deref() {
        Some("full") => true,
        Some("basic") => false,
        other => panic!("{name} is neither a full nor a basic USART: {other:?}"),
    };
    let tx_signal = cx.signal(&format!("{name}_TX"));
    let tx = cx.sim.add_driver(tx_signal, INTERNAL);
    let rx = cx.signal(&format!("{name}_RX"));
    let requests = Requests::add(name, cx);
    let &[irq] = description.interrupts.as_slice() else { panic!("a USART has one interrupt") };
    let regs = Regs::new(description, full, cx.gate(name), irq, tx, rx, requests);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
}

async fn behaviour(cx: Cx<Regs>) {
    join(transmit(&cx), receive(&cx)).await;
}

async fn transmit(cx: &Cx<Regs>) {
    let tx = cx.regs(|regs| regs.tx);
    loop {
        while cx.regs(|regs| !regs.idle_frame && regs.tdr.is_none()) {
            cx.written().await;
        }
        if cx.regs(|regs| std::mem::take(&mut regs.idle_frame)) {
            let (bit, stop_bits) = cx.regs(|regs| (regs.bit_cycles(), regs.stop_bits()));
            cx.clocks((9 + stop_bits) * bit).await;
        }
        let mut sent = false;
        loop {
            let now = cx.now();
            let Some((byte, bit, stop_bits)) = cx.regs(|regs| regs.load_shifter(now)) else {
                break;
            };
            drive_requests(cx);
            sent = true;
            cx.drive(tx, Drive::Low);
            cx.clocks(bit).await;
            for index in 0..8 {
                cx.drive(tx, if byte >> index & 1 != 0 { Drive::High } else { Drive::Low });
                cx.clocks(bit).await;
            }
            cx.drive(tx, Drive::High);
            cx.clocks(stop_bits * bit).await;
        }
        let now = cx.now();
        cx.regs(|regs| regs.transmitter_idle(sent, now));
    }
}

async fn receive(cx: &Cx<Regs>) {
    let rx = cx.regs(|regs| regs.rx);
    loop {
        // Find a falling edge since the receiver started looking.
        let first = loop {
            let found = cx.nets(|nets, clock| cx.regs(|regs| regs.start_edge(nets, clock)));
            if let Some(first) = found {
                break first;
            }
            cx.changed(rx).await;
        };
        let (epoch, div, pclk) =
            cx.regs(|regs| (regs.rx_epoch, regs.kernel_cycles(), regs.apb_divider));
        let sample = |bit: u64, k: u64| first + (16 * bit + k - 1) * div / 16 * pclk;
        // A floating line reads as low, but on hardware it would be noise.
        // A line nobody knows the level of reads as low too.
        let level_at = |cycle: u64| {
            let (time, level) = cx.nets(|nets, clock| {
                let time = clock.time_of_edge(cycle);
                (time, level_before(nets, rx, time))
            });
            if let Some(finding) = Finding::unclear_input(level, rx, time, "a USART receiver") {
                cx.report(finding);
            }
            level == Level::High
        };
        let still_on = || cx.regs(|regs| regs.rx_epoch == epoch);

        cx.until(sample(0, 10)).await;
        if !still_on() {
            continue;
        }
        let lows = |samples: [u64; 3]| samples.iter().filter(|&&k| !level_at(sample(0, k))).count();
        let (early, late) = (lows([3, 5, 7]), lows([8, 9, 10]));
        if early < 2 || late < 2 {
            cx.regs(|regs| regs.search_from = sample(0, 10));
            continue;
        }
        let mut noise = early < 3 || late < 3;
        cx.regs(|regs| regs.busy = true);

        // Data bits 1 to 8, then the stop bit.
        let mut byte = 0u8;
        let mut stop = true;
        let mut aborted = false;
        for bit in 1..=9 {
            cx.until(sample(bit, 10)).await;
            if !still_on() {
                aborted = true;
                break;
            }
            let highs = [8, 9, 10].iter().filter(|&&k| level_at(sample(bit, k))).count();
            noise |= highs == 1 || highs == 2;
            let high = highs >= 2;
            if bit <= 8 {
                byte |= u8::from(high) << (bit - 1);
            } else {
                stop = high;
            }
        }
        if aborted {
            continue;
        }
        let decided = sample(9, 10);
        if cx.regs(|regs| regs.stop_bits()) == 2 {
            // The end of the first stop bit.
            cx.until(first + 10 * div * pclk).await;
            if !still_on() {
                continue;
            }
        }
        let now = cx.now();
        cx.regs(|regs| {
            regs.search_from = decided;
            regs.receive(byte, noise, !stop, now);
        });
        drive_requests(cx);
    }
}

/// Drive the DMA requests that changed.
fn drive_requests(cx: &Cx<Regs>) {
    for (driver, drive) in cx.regs(Regs::request_changes) {
        cx.drive(driver, drive);
    }
}

/// The level a net had just before `time`, leaving out a change at `time`
/// itself, so that a sample does not depend on what else happens at the
/// same instant.
fn level_before(nets: &Nets, net: NetId, time: Time) -> Level {
    let history = nets.history(net);
    let index = history.partition_point(|&(changed, _)| changed < time);
    history[index.saturating_sub(1)].1
}

/// The registers and flags.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    /// The full feature set, rather than the basic one.
    full: bool,
    gate: Gate,
    /// HCLK cycles per PCLK cycle, read from the clock tree when UE is set.
    /// The clock tree keeps it while UE is.
    apb_divider: u64,
    irq: u32,
    tx: DriverId,
    rx: NetId,
    requests: Requests,
    cr1: u32,
    cr2: u32,
    cr3: u32,
    brr: u32,
    presc: u32,
    txe: bool,
    tc: bool,
    rxne: bool,
    ore: bool,
    ne: bool,
    fe: bool,
    busy: bool,
    /// The byte waiting in TDR while TXE is clear.
    tdr: Option<u8>,
    /// What was last written to TDR, for reading back.
    tdr_value: u32,
    rdr: u32,
    /// The transmitter is sending an idle frame or a data frame.
    tx_busy: bool,
    /// An idle frame is due: the transmitter was just enabled.
    idle_frame: bool,
    /// Counts the times the receiver was disabled, so that a frame being
    /// received then is dropped.
    rx_epoch: u64,
    /// The receiver looks for a falling edge from this cycle on.
    search_from: u64,
    /// The cycle at which each flag was last set.
    raised_at: [u64; 5],
}

impl Regs {
    fn new(
        description: &PeripheralDescription,
        full: bool,
        gate: Gate,
        irq: u32,
        tx: DriverId,
        rx: NetId,
        requests: Requests,
    ) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            full,
            gate,
            apb_divider: 1,
            irq,
            tx,
            rx,
            requests,
            cr1: 0,
            cr2: 0,
            cr3: 0,
            brr: 0,
            presc: 0,
            // ISR reset value 0x0000_00C0: TXE and TC.
            txe: true,
            tc: true,
            rxne: false,
            ore: false,
            ne: false,
            fe: false,
            busy: false,
            tdr: None,
            tdr_value: 0,
            rdr: 0,
            tx_busy: false,
            idle_frame: false,
            rx_epoch: 0,
            search_from: 0,
            raised_at: [0; 5],
        }
    }

    fn transmitter_on(&self) -> bool {
        self.cr1 & (UE | TE) == UE | TE
    }

    fn receiver_on(&self) -> bool {
        self.cr1 & (UE | RE) == UE | RE
    }

    fn raise(&mut self, flag: Flag, cycle: u64) {
        self.raised_at[flag as usize] = cycle;
    }

    fn stop_bits(&self) -> u64 {
        if self.cr2 & STOP == STOP_2 { 2 } else { 1 }
    }

    /// The prescaler's division factor (RM0490 rev 6 section 26.8.14).
    fn prescaler(&self) -> u64 {
        match self.presc & 0xF {
            0 => 1,
            n @ 1..=6 => 2 * u64::from(n),
            7 => 16,
            n @ 8..=11 => 1 << (n - 3),
            // "Remaining combinations: Reserved": divided by 256.
            _ => 256,
        }
    }

    /// Kernel cycles per bit.
    fn kernel_cycles(&self) -> u64 {
        u64::from(self.brr) * self.prescaler()
    }

    /// HCLK cycles per bit.
    fn bit_cycles(&self) -> u64 {
        self.kernel_cycles() * self.apb_divider
    }

    // ---- what the transmitter and receiver do ----

    /// Move the byte in TDR to the shift register, which sets TXE. Returns
    /// it with the frame's timing.
    fn load_shifter(&mut self, cycle: u64) -> Option<(u8, u64, u64)> {
        let byte = self.tdr.take()?;
        self.txe = true;
        self.raise(Flag::Txe, cycle);
        self.tx_busy = true;
        Some((byte, self.bit_cycles(), self.stop_bits()))
    }

    /// The transmitter has nothing more to send.
    fn transmitter_idle(&mut self, sent: bool, cycle: u64) {
        self.tx_busy = false;
        if sent {
            self.tc = true;
            self.raise(Flag::Tc, cycle);
        }
    }

    /// Sample 1 of a start bit: the first edge after RX fell, if it fell
    /// since the receiver started looking and the receiver is on.
    fn start_edge(&self, nets: &Nets, clock: &Clock) -> Option<u64> {
        if !self.receiver_on() {
            return None;
        }
        let [.., (_, previous), (changed, level)] = *nets.history(self.rx) else { return None };
        let edge = clock.edge_at_or_after(changed + Time::from_ps(1));
        (level == Level::Low && previous == Level::High && edge >= self.search_from).then_some(edge)
    }

    fn receive(&mut self, byte: u8, noise: bool, frame_error: bool, cycle: u64) {
        self.busy = false;
        if self.rxne {
            self.ore = true;
            self.raise(Flag::Ore, cycle);
            return;
        }
        self.ne |= noise;
        if frame_error {
            self.fe = true;
            self.raise(Flag::Fe, cycle);
        }
        // Section 26.8.3, DDRE = 0: "The corresponding error flag is set but
        // RXNE is kept 0 preventing from overrun. As a consequence, the DMA
        // request is not asserted, so the erroneous data is not transferred".
        if self.cr3 & DMAR != 0 && (noise || frame_error) {
            return;
        }
        self.rdr = u32::from(byte);
        self.rxne = true;
        self.raise(Flag::Rxne, cycle);
    }

    /// The DMA requests whose level changed since they were last driven,
    /// with their new drives: TXE with DMAT, and RXNE with DMAR.
    fn request_changes(&mut self) -> Vec<(DriverId, Drive)> {
        let levels = [self.txe && self.cr3 & DMAT != 0, self.rxne && self.cr3 & DMAR != 0];
        self.requests.changes(levels)
    }

    // ---- registers ----

    fn isr(&self) -> u32 {
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        bit(self.fe, FE)
            | bit(self.ne, NE)
            | bit(self.ore, ORE)
            | bit(self.rxne, RXNE)
            | bit(self.tc, TC)
            | bit(self.txe, TXE)
            | bit(self.busy, BUSY)
            | bit(self.transmitter_on(), TEACK)
            | bit(self.full && self.receiver_on(), REACK)
    }

    /// The flags after UE is cleared: "all the USART_ISR status flags are
    /// reset" (RM0490 rev 6 section 26.8.1), to their reset values.
    fn reset_flags(&mut self) {
        (self.txe, self.tc, self.rxne, self.ore, self.ne, self.fe, self.busy) =
            (true, true, false, false, false, false, false);
        self.tdr = None;
    }

    fn write_cr1(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some(&(_, what)) = CR1_UNMODELLED.iter().find(|&&(bits, _)| value & bits != 0) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        debug_assert_eq!(value & !CR1_MODELLED, 0);
        let (was_sending, was_receiving) = (self.transmitter_on(), self.receiver_on());
        let old = std::mem::replace(&mut self.cr1, value);
        let (sending, receiving) = (self.transmitter_on(), self.receiver_on());
        if (sending || receiving) && self.brr < 16 {
            self.cr1 = old;
            return Err(PeripheralFault::Unmodelled {
                what: "a USART with USARTDIV below 16 (RM0490 rev 6 section 26.5.7)",
            });
        }
        if was_sending && !sending {
            if self.tx_busy || self.tdr.is_some() {
                self.cr1 = old;
                return Err(PeripheralFault::Unmodelled {
                    what: "disabling the USART transmitter while it is sending",
                });
            }
            // The pin goes back to the port's configuration, and "if TE
            // bit is reset and no transmission is on going, the TC bit is
            // set immediately".
            cx.drive(self.tx, Drive::HighZ);
            if !self.tc {
                self.tc = true;
                self.raise(Flag::Tc, cx.cycle);
            }
        }
        if !was_sending && sending {
            cx.drive(self.tx, Drive::High);
            self.idle_frame = true;
            self.tx_busy = true;
        }
        if was_receiving && !receiving {
            self.rx_epoch += 1;
            self.busy = false;
        }
        if receiving && !was_receiving {
            // "Receiver is enabled and begins searching for a start bit".
            self.search_from = cx.cycle;
        }
        if old & UE != 0 && value & UE == 0 {
            self.reset_flags();
        }
        if (old ^ value) & UE != 0 {
            let shared = cx.shared_mut::<Shared>();
            shared.clocks.hold_pclk(value & UE != 0);
            shared.gates.hold(self.gate, value & UE != 0);
            self.apb_divider = shared.clocks.apb_divider();
        }
        Ok(())
    }

    /// Registers and fields that can only be written while UE is clear.
    fn while_disabled(
        &self,
        old: u32,
        new: u32,
        what: &'static str,
    ) -> Result<(), PeripheralFault> {
        if self.cr1 & UE != 0 && old != new {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    fn check_access(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a USART with its clock disabled in RCC",
            });
        }
        Ok(())
    }

    // ---- interrupts ----

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let on = |set: bool, enabled: bool, flag: Flag| {
            set && enabled && self.raised_at[flag as usize] < cycle
        };
        let cr1 = |bits: u32| self.cr1 & bits != 0;
        let eie = self.cr3 & EIE != 0;
        let requested = on(self.txe, cr1(TXEIE), Flag::Txe)
            || on(self.tc, cr1(TCIE), Flag::Tc)
            || on(self.rxne, cr1(RXNEIE), Flag::Rxne)
            || on(self.ore, cr1(RXNEIE) || eie, Flag::Ore)
            || on(self.fe, eie, Flag::Fe);
        if requested { 1 << self.irq } else { 0 }
    }
}

impl Regs {
    fn read_register(&mut self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check_access(cx)?;
        Ok(match addr - self.base {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::CR3 => self.cr3,
            reg::BRR => self.brr,
            reg::GTPR | reg::RTOR | reg::RQR | reg::ICR => 0,
            reg::ISR => self.isr(),
            reg::RDR => {
                self.rxne = false;
                self.rdr
            }
            reg::TDR => self.tdr_value,
            reg::PRESC => self.presc,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    #[expect(clippy::too_many_lines, reason = "one match over the USART's registers")]
    fn write_register(
        &mut self,
        addr: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check_access(cx)?;
        match addr - self.base {
            reg::CR1 => self.write_cr1(value, cx)?,
            reg::CR2 => {
                if value & !STOP != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "this USART_CR2 setting (only STOP is modelled)",
                    });
                }
                if value & STOP != STOP_1 && value & STOP != STOP_2 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "USART 0.5 or 1.5 stop bits (smartcard mode)",
                    });
                }
                self.while_disabled(self.cr2, value, "changing USART_CR2 while UE is set")?;
                self.cr2 = value;
            }
            reg::CR3 => {
                if value & !(EIE | DMAR | DMAT) != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "this USART_CR3 setting (only EIE, DMAR and DMAT are modelled)",
                    });
                }
                self.cr3 = value;
            }
            reg::BRR => {
                let value = value & 0xFFFF;
                self.while_disabled(self.brr, value, "changing USART_BRR while UE is set")?;
                self.brr = value;
            }
            reg::GTPR | reg::RTOR => {
                if value != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "USART guard time, IrDA prescaler or receiver timeout",
                    });
                }
            }
            reg::RQR => {
                if value & !RXFRQ != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "this USART_RQR request (only RXFRQ is modelled)",
                    });
                }
                if value & RXFRQ != 0 {
                    self.rxne = false;
                }
            }
            // Read-only.
            reg::ISR | reg::RDR => {}
            reg::ICR => {
                if value & !ICR_BITS != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a reserved bit of USART_ICR",
                    });
                }
                self.fe &= value & FE == 0;
                self.ne &= value & NE == 0;
                self.ore &= value & ORE == 0;
                self.tc &= value & TC == 0;
            }
            reg::TDR => {
                if !self.transmitter_on() {
                    return Err(PeripheralFault::Unmodelled {
                        what: "writing USART_TDR while the transmitter is disabled",
                    });
                }
                if !self.txe {
                    // "This register must be written only when TXE/TXFNF = 1."
                    return Err(PeripheralFault::Unmodelled {
                        what: "writing USART_TDR while TXE is clear",
                    });
                }
                self.tdr_value = value & 0x1FF;
                self.tdr = Some(value as u8);
                self.txe = false;
                self.tc = false;
            }
            reg::PRESC => {
                if !self.full && value != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the prescaler of a USART with the basic feature set",
                    });
                }
                let value = value & 0xF;
                self.while_disabled(self.presc, value, "changing USART_PRESC while UE is set")?;
                self.presc = value;
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Regs {
    fn drive_requests(&mut self, cx: &mut BusCx) {
        for (driver, drive) in self.request_changes() {
            cx.drive(driver, drive);
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let word = Word::of(addr, size);
        let value = self.read_register(word.addr, cx).map(|value| word.read(value));
        self.drive_requests(cx);
        value
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let word = Word::of(addr, size);
        let reserved = if word.addr - self.base == reg::ICR { !ICR_BITS } else { 0 };
        let written = self.write_register(word.addr, word.written_but(value, reserved), cx);
        self.drive_requests(cx);
        written
    }
}

/// Each access drives the DMA requests that it changes. A byte or half-word
/// access is the word that the APB bridge makes of it.
impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }
}

#[cfg(test)]
mod tests;
