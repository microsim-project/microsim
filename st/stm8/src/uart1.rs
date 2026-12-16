//! UART1, in asynchronous mode with 8 data bits, no parity, and one or two
//! stop bits. RM0016 rev 14, chapter 22.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and what happens over time is a transmitter and
//! a receiver side by side. The transmitter drives the net `UART1.TX`,
//! which the port gives the pin that carries it (see [`crate::gpio`]). The
//! receiver reads the pin that carries UART1_RX, whatever its port does
//! with it (section 11.7.1).
//!
//! # Timing model
//!
//! A bit lasts UART_DIV cycles of fMASTER, the chip's clock (section
//! 22.3.4), and UART_DIV is what BRR1 and BRR2 held at the last write to
//! BRR1, which updates the baud counters.
//!
//! Transmitter (section 22.3.2): setting TEN drives TX high, waits a bit
//! time ("When TEN is set there is a 1 bit-time delay before the
//! transmission starts", note 2 of section 22.7.6) and sends an idle frame,
//! which "will include the stop bits": 10 bits of high with one stop bit,
//! 11 with two. A byte written to DR while nothing is being sent goes
//! straight into the shift register: its start bit begins at the edge of
//! the write, and TXE is set at once. A byte written while a frame, or the
//! idle frame, is going out waits in the TDR, with TXE clear, until that
//! frame ends. At the end of a data frame with nothing waiting, TC is set.
//! Clearing TEN gives the pin back to its port.
//!
//! Receiver (section 22.3.3): RX is sampled 16 times a bit, at fMASTER
//! edges, each sample seeing the level RX had just before the edge, as an
//! input register does. Sample 1 of a start bit is the first edge that sees
//! RX low after high. Samples are 1/16 of a bit apart, counted from there
//! and rounded down to edges. The start bit needs at least two of samples
//! 3, 5 and 7 low and two of 8, 9 and 10 low (figure 117), or the receiver
//! goes back to waiting. A bit is the majority of its samples 8, 9 and 10
//! (table 53). A sample out of step with its bit's value sets NF. The stop
//! bit voting low sets FE. The byte moves to the RDR, and RXNE is set, at
//! sample 10 of the stop bit with one stop bit, and at the end of the first
//! stop bit with two. If RXNE is still set then, the byte is lost and OR is
//! set, without NF or FE (note 4 of section 22.7.1).
//!
//! An idle line is "an entire frame of '1's" (section 22.3.1): 10 bits of
//! high with one stop bit, 11 with two. It counts from the end of the last
//! frame received, or from RX's last rising edge if that is later, and is
//! decided as a frame is: IDLE is set where RXNE would be for a frame that
//! started there. It does not set RXNE, which is set when data reaches DR
//! (section 22.7.1). IDLE "will not be set again until the RXNE bit has been
//! set" (note 1 of section 22.7.1), so it needs a byte received since the
//! last idle line, and the receiver enabled since that byte.
//!
//! OR, NF, FE and IDLE are cleared by a read of SR that sees them followed
//! by a read of DR, and TC by a read of SR that sees it followed by a write
//! of DR, or by writing 0 to it. A read of DR clears RXNE.
//!
//! A flag raised at one cycle requests its interrupt from the next cycle
//! on. The transmitter's interrupt is TXE & TIEN or TC & TCIEN, the
//! receiver's (RXNE or OR) & RIEN or IDLE & ILIEN.
// TODO: measure on hardware: whether the bit time after TEN comes before
// the idle frame, or is the start of it; the phase of the transmitter's
// bit clock against a write of DR; whether RXNE rises at sample 10 or at
// the end of a single stop bit; the receiver's sample phase against the
// falling edge, and whether it needs three high samples before it, as
// figure 117 shows; when IDLE is set, and from where the idle frame
// counts; whether an idle frame sets RXNE, as "the same procedure as a data
// received character" (section 22.3.3) might mean.
//!
//! The registers work only while the gate in CLK_PCKENR1 is open, and the
//! gate stays open while the transmitter or the receiver is enabled: see
//! [`crate::gate`].
//!
//! Not modelled, and a fault when selected: 9-bit words, parity, the
//! UARTD low-power stop, mute mode, break characters, LIN, smartcard, IrDA, half-duplex and
//! synchronous modes, 1.5 stop bits, BRR1 = 0, which stops the UART's
//! clock, changing the baud rate or the stop bits while
//! the UART is enabled, disabling the transmitter while it sends, and
//! reserved bits.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::join;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time};
use microsim_core::{Fault, Finding};

use crate::description::ModelledRegister;
use crate::gate::Gate;

const SR: u32 = 0x00;
const DR: u32 = 0x01;
const BRR1: u32 = 0x02;
const BRR2: u32 = 0x03;
const CR1: u32 = 0x04;
const CR2: u32 = 0x05;
const CR3: u32 = 0x06;
const CR4: u32 = 0x07;
const CR5: u32 = 0x08;
const GTR: u32 = 0x09;
const PSCR: u32 = 0x0A;

/// UART1's registers. RM0016 rev 14, table 61, and DS6120 rev 15 and
/// DS7147 rev 10, table 8. DR's reset value is undefined.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SR", offset: SR, reset: Some(0xC0) },
    ModelledRegister { name: "DR", offset: DR, reset: None },
    ModelledRegister { name: "BRR1", offset: BRR1, reset: Some(0x00) },
    ModelledRegister { name: "BRR2", offset: BRR2, reset: Some(0x00) },
    ModelledRegister { name: "CR1", offset: CR1, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: CR2, reset: Some(0x00) },
    ModelledRegister { name: "CR3", offset: CR3, reset: Some(0x00) },
    ModelledRegister { name: "CR4", offset: CR4, reset: Some(0x00) },
    ModelledRegister { name: "CR5", offset: CR5, reset: Some(0x00) },
    ModelledRegister { name: "GTR", offset: GTR, reset: Some(0x00) },
    ModelledRegister { name: "PSCR", offset: PSCR, reset: Some(0x00) },
];

// UART1_SR's bits. Section 22.7.1.
const TXE: u8 = 1 << 7;
const TC: u8 = 1 << 6;
const RXNE: u8 = 1 << 5;
const IDLE: u8 = 1 << 4;
const OR: u8 = 1 << 3;
const NF: u8 = 1 << 2;
const FE: u8 = 1 << 1;

/// UART1_CR1's bits that the model does not have, with what they select.
/// Section 22.7.5. R8, T8, WAKE, PS and PIEN do nothing without 9-bit
/// words, mute mode or parity.
const CR1_UNMODELLED: &[(u8, &str)] = &[
    (1 << 5, "the UART1 low-power stop (UART1_CR1.UARTD)"),
    (1 << 4, "UART1 9-bit words (UART1_CR1.M)"),
    (1 << 2, "UART1 parity (UART1_CR1.PCEN)"),
];

// UART1_CR2's bits. Section 22.7.6.
const TIEN: u8 = 1 << 7;
const TCIEN: u8 = 1 << 6;
const RIEN: u8 = 1 << 5;
const ILIEN: u8 = 1 << 4;
const TEN: u8 = 1 << 3;
const REN: u8 = 1 << 2;
const CR2_UNMODELLED: &[(u8, &str)] = &[
    (1 << 1, "UART1 mute mode (UART1_CR2.RWU)"),
    (1 << 0, "UART1 break characters (UART1_CR2.SBK)"),
];

/// UART1_CR3's STOP field, and its values for one and two stop bits.
/// Section 22.7.7. CPOL, CPHA and LBCL do nothing without CLKEN.
const STOP: u8 = 0b11 << 4;
const STOP_1: u8 = 0b00 << 4;
const STOP_2: u8 = 0b10 << 4;
const CR3_UNMODELLED: &[(u8, &str)] = &[
    (1 << 7, "setting a reserved bit of UART1_CR3"),
    (1 << 6, "UART1 LIN mode (UART1_CR3.LINEN)"),
    (1 << 3, "UART1 synchronous mode (UART1_CR3.CLKEN)"),
];

/// UART1_CR4's bits other than ADD, which does nothing without mute mode.
/// Section 22.7.8.
const CR4_UNMODELLED: &[(u8, &str)] = &[
    (1 << 7, "setting a reserved bit of UART1_CR4"),
    (0b111 << 4, "UART1 LIN break detection (UART1_CR4.LBDIEN, LBDL, LBDF)"),
];

/// UART1_CR5's bits. Section 22.7.9.
const CR5_UNMODELLED: &[(u8, &str)] = &[
    (0b1100_0001, "setting a reserved bit of UART1_CR5"),
    (0b0011_1110, "UART1 smartcard, half-duplex or IrDA mode (UART1_CR5)"),
];

/// The first of `unmodelled` that `value` sets, as a fault.
fn refuse(value: u8, unmodelled: &[(u8, &'static str)]) -> Result<(), Fault> {
    match unmodelled.iter().find(|&&(bits, _)| value & bits != 0) {
        Some(&(_, what)) => Err(Fault::Unmodelled { what }),
        None => Ok(()),
    }
}

/// Index into `Regs::raised_at`.
#[derive(Clone, Copy)]
enum Flag {
    Txe,
    Tc,
    Rxne,
    Or,
    Idle,
}

/// UART1's registers and flags.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    gate: Gate,
    /// The transmitter's IRQ and the receiver's.
    irqs: [u32; 2],
    /// The driver on the net `UART1.TX`.
    tx: DriverId,
    /// The net of the pin that carries UART1_RX.
    rx: NetId,
    cr1: u8,
    cr2: u8,
    cr3: u8,
    cr4: u8,
    gtr: u8,
    pscr: u8,
    brr1: u8,
    brr2: u8,
    /// UART_DIV as the baud counters have it, from the last write to BRR1.
    div: u16,
    /// BRR2 was written after the last write to BRR1.
    brr2_after_brr1: bool,
    txe: bool,
    tc: bool,
    rxne: bool,
    or: bool,
    nf: bool,
    fe: bool,
    idle: bool,
    /// A byte reached DR since the last idle line, so that the next one
    /// sets IDLE.
    idle_armed: bool,
    /// The cycle at which the last frame received ended, after its stop
    /// bits.
    frame_end: u64,
    /// The flags the last read of SR saw, which a read or write of DR then
    /// clears.
    seen: u8,
    /// The byte waiting in the TDR while TXE is clear.
    tdr: Option<u8>,
    /// The RDR, undefined until a byte arrives.
    rdr: Option<u8>,
    /// The transmitter is sending the idle frame or a data frame.
    tx_busy: bool,
    /// The idle frame is due: the transmitter was just enabled.
    idle_frame: bool,
    /// Counts the times the receiver was disabled, so that a frame being
    /// received then is dropped.
    rx_epoch: u64,
    /// The receiver looks for a falling edge from this cycle on.
    search_from: u64,
    /// The cycle at which each flag was last set.
    raised_at: [u64; 5],
}

pub type Uart1 = Async<Regs>;

/// UART1 at `base`, behind `gate`, requesting the transmitter's and the
/// receiver's IRQs `irqs`. It drives `tx`, a driver on the net `UART1.TX`,
/// and reads `rx`, the net of the pin that carries UART1_RX.
pub fn new(base: u32, gate: Gate, irqs: [u32; 2], tx: DriverId, rx: NetId) -> Uart1 {
    let regs = Regs {
        base,
        gate,
        irqs,
        tx,
        rx,
        cr1: 0,
        cr2: 0,
        cr3: 0,
        cr4: 0,
        gtr: 0,
        pscr: 0,
        brr1: 0,
        brr2: 0,
        div: 0,
        brr2_after_brr1: false,
        // SR resets to 0xC0: TXE and TC.
        txe: true,
        tc: true,
        rxne: false,
        or: false,
        nf: false,
        fe: false,
        idle: false,
        idle_armed: false,
        frame_end: 0,
        seen: 0,
        tdr: None,
        rdr: None,
        tx_busy: false,
        idle_frame: false,
        rx_epoch: 0,
        search_from: 0,
        raised_at: [0; 5],
    };
    Async::new(regs, behaviour)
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
            // The bit time after TEN, then the idle frame.
            cx.clocks((1 + 9 + stop_bits) * bit).await;
        }
        let mut sent = false;
        loop {
            let now = cx.now();
            let Some((byte, bit, stop_bits)) = cx.regs(|regs| regs.load_shifter(now)) else {
                break;
            };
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
        // Find a falling edge since the receiver started looking, and set
        // IDLE if the line stays high for a frame first.
        let first = loop {
            let (found, idle_at) = cx.nets(|nets, clock| {
                cx.regs(|regs| (regs.start_edge(nets, clock), regs.idle_at(nets, clock)))
            });
            if let Some(first) = found {
                break first;
            }
            match idle_at {
                Some(at) if at <= cx.now() => cx.regs(|regs| regs.idle_line(at)),
                Some(at) => {
                    microsim_core::sim::first([cx.changed(rx), cx.until(at)]).await;
                }
                None => cx.changed(rx).await,
            }
        };
        let (epoch, div) = cx.regs(|regs| (regs.rx_epoch, regs.bit_cycles()));
        let sample = |bit: u64, k: u64| first + (16 * bit + k - 1) * div / 16;
        // A floating line reads as low, but on hardware it would be noise.
        // A line nobody knows the level of reads as low too.
        let level_at = |cycle: u64| {
            let (time, level) = cx.nets(|nets, clock| {
                let time = clock.time_of_edge(cycle);
                (time, level_before(nets, rx, time))
            });
            if let Some(finding) = Finding::unclear_input(level, rx, time, "UART1's receiver") {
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
            cx.until(first + 10 * div).await;
            if !still_on() {
                continue;
            }
        }
        let now = cx.now();
        cx.regs(|regs| {
            regs.search_from = decided;
            regs.frame_end = first + (9 + regs.stop_bits()) * div;
            regs.receive(byte, noise, !stop, now);
        });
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

impl Regs {
    fn transmitter_on(&self) -> bool {
        self.cr2 & TEN != 0
    }

    fn receiver_on(&self) -> bool {
        self.cr2 & REN != 0
    }

    fn raise(&mut self, flag: Flag, cycle: u64) {
        self.raised_at[flag as usize] = cycle;
    }

    fn stop_bits(&self) -> u64 {
        if self.cr3 & STOP == STOP_2 { 2 } else { 1 }
    }

    /// Cycles of fMASTER per bit. Section 22.3.4.
    fn bit_cycles(&self) -> u64 {
        u64::from(self.div)
    }

    /// The cycles from a frame's start to the edge at which the receiver
    /// decides it: sample 10 of the stop bit with one stop bit, and the end
    /// of the first stop bit with two.
    fn decided_after(&self) -> u64 {
        let div = self.bit_cycles();
        if self.stop_bits() == 2 { 10 * div } else { (16 * 9 + 9) * div / 16 }
    }

    // ---- what the transmitter and receiver do ----

    /// Move the byte in the TDR to the shift register, which sets TXE.
    /// Returns it with the frame's timing.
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

    /// The cycle at which IDLE is set if RX stays high, if a byte reached
    /// DR since the last idle line and RX is high now.
    fn idle_at(&self, nets: &Nets, clock: &Clock) -> Option<u64> {
        if !self.idle_armed || !self.receiver_on() {
            return None;
        }
        let &(changed, level) = nets.history(self.rx).last()?;
        if level != Level::High {
            return None;
        }
        // The first edge that samples RX high.
        let high_from = clock.edge_at_or_after(changed + Time::from_ps(1));
        Some(self.frame_end.max(high_from) + self.decided_after())
    }

    /// RX stayed high for a frame: an idle line.
    fn idle_line(&mut self, cycle: u64) {
        self.idle = true;
        self.idle_armed = false;
        self.raise(Flag::Idle, cycle);
    }

    fn receive(&mut self, byte: u8, noise: bool, frame_error: bool, cycle: u64) {
        if self.rxne {
            self.or = true;
            self.raise(Flag::Or, cycle);
            return;
        }
        self.rdr = Some(byte);
        self.rxne = true;
        self.idle_armed = true;
        self.raise(Flag::Rxne, cycle);
        self.nf |= noise;
        self.fe |= frame_error;
    }

    // ---- registers ----

    fn sr(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.txe, TXE)
            | bit(self.tc, TC)
            | bit(self.rxne, RXNE)
            | bit(self.idle, IDLE)
            | bit(self.or, OR)
            | bit(self.nf, NF)
            | bit(self.fe, FE)
    }

    fn write_sr(&mut self, value: u8) -> Result<(), Fault> {
        if self.rxne && value & RXNE == 0 {
            return Err(Fault::Undefined {
                what: "clearing UART1_SR.RXNE by writing 0, which RM0016 rev 14 section \
                       22.3.3 allows and section 22.7.1 allows only on UART2 and UART3",
            });
        }
        // TC is rc_w0, the rest read-only.
        self.tc &= value & TC != 0;
        Ok(())
    }

    fn read_dr(&mut self) -> Result<u8, Fault> {
        let value = self
            .rdr
            .ok_or(Fault::Undefined { what: "UART1_DR read before UART1 received a byte" })?;
        self.rxne = false;
        let seen = std::mem::take(&mut self.seen);
        self.or &= seen & OR == 0;
        self.nf &= seen & NF == 0;
        self.fe &= seen & FE == 0;
        self.idle &= seen & IDLE == 0;
        Ok(value)
    }

    fn write_dr(&mut self, value: u8) -> Result<(), Fault> {
        if !self.transmitter_on() {
            return Err(Fault::Unmodelled {
                what: "writing UART1_DR while the transmitter is disabled",
            });
        }
        if !self.txe {
            return Err(Fault::Unmodelled {
                what: "writing UART1_DR while TXE is clear, over the byte waiting to be sent",
            });
        }
        if self.seen & TC != 0 {
            self.tc = false;
        }
        self.seen &= !TC;
        self.tdr = Some(value);
        self.txe = false;
        Ok(())
    }

    /// Check that the baud counters can run, when the transmitter or the
    /// receiver starts. Section 22.7.3. UART_DIV is at least 16, as section
    /// 22.3.4 requires, with any BRR1 but 0.
    fn check_baud_rate(&self) -> Result<(), Fault> {
        if self.brr1 == 0 {
            return Err(Fault::Unmodelled {
                what: "UART1 with its clock disabled by UART1_BRR1 = 0",
            });
        }
        if self.brr2_after_brr1 {
            return Err(Fault::Undefined {
                what: "a UART1_BRR2 written after UART1_BRR1, which RM0016 rev 14 says the \
                       baud counters take only at a write to BRR1",
            });
        }
        Ok(())
    }

    fn write_cr2(&mut self, value: u8, cx: &mut BusCx) -> Result<(), Fault> {
        refuse(value, CR2_UNMODELLED)?;
        let (was_sending, was_receiving) = (self.transmitter_on(), self.receiver_on());
        let (sending, receiving) = (value & TEN != 0, value & REN != 0);
        if (sending || receiving) && !(was_sending || was_receiving) {
            self.check_baud_rate()?;
        }
        if was_sending && !sending && (self.tx_busy || self.tdr.is_some()) {
            // Note 1 of section 22.3.2: this corrupts the frame being sent.
            return Err(Fault::Unmodelled {
                what: "disabling the UART1 transmitter while it is sending",
            });
        }
        self.cr2 = value;
        if was_sending && !sending {
            // The pin goes back to its port.
            cx.drive(self.tx, Drive::HighZ);
        }
        if !was_sending && sending {
            cx.drive(self.tx, Drive::High);
            self.idle_frame = true;
            self.tx_busy = true;
        }
        if was_receiving && !receiving {
            self.rx_epoch += 1;
            self.idle_armed = false;
        }
        if receiving && !was_receiving {
            // "Receiver is enabled and begins searching for a start bit".
            self.search_from = cx.cycle;
        }
        self.gate.hold(cx, sending || receiving);
        Ok(())
    }

    /// A register that cannot change while the transmitter or the receiver
    /// is enabled.
    fn while_disabled(&self, old: u8, new: u8, what: &'static str) -> Result<(), Fault> {
        if (self.transmitter_on() || self.receiver_on()) && old != new {
            return Err(Fault::Unmodelled { what });
        }
        Ok(())
    }

    fn write_register(&mut self, offset: u32, value: u8, cx: &mut BusCx) -> Result<(), Fault> {
        match offset {
            SR => self.write_sr(value)?,
            DR => self.write_dr(value)?,
            BRR1 => {
                let what = "changing the UART1 baud rate while UART1 is enabled";
                self.while_disabled(self.brr1, value, what)?;
                self.brr1 = value;
                // Section 22.7.3: a write to BRR1 updates the baud counters.
                self.div = u16::from(self.brr2 & 0xF0) << 8
                    | u16::from(value) << 4
                    | u16::from(self.brr2 & 0x0F);
                self.brr2_after_brr1 = false;
            }
            BRR2 => {
                let what = "changing the UART1 baud rate while UART1 is enabled";
                self.while_disabled(self.brr2, value, what)?;
                self.brr2 = value;
                self.brr2_after_brr1 = true;
            }
            CR1 => {
                refuse(value, CR1_UNMODELLED)?;
                self.cr1 = value;
            }
            CR2 => self.write_cr2(value, cx)?,
            CR3 => {
                refuse(value, CR3_UNMODELLED)?;
                match value & STOP {
                    STOP_1 | STOP_2 => {}
                    0b11_0000 => {
                        return Err(Fault::Unmodelled { what: "UART1 1.5 stop bits (smartcard)" });
                    }
                    _ => return Err(Fault::Unmodelled { what: "the reserved UART1 STOP value" }),
                }
                let what = "changing the UART1 stop bits while UART1 is enabled";
                self.while_disabled(self.cr3 & STOP, value & STOP, what)?;
                self.cr3 = value;
            }
            CR4 => {
                refuse(value, CR4_UNMODELLED)?;
                self.cr4 = value;
            }
            CR5 => refuse(value, CR5_UNMODELLED)?,
            GTR => self.gtr = value,
            PSCR => self.pscr = value,
            _ => return Err(Fault::BadDataAddress { addr: self.base + offset }),
        }
        Ok(())
    }

    /// Check an access, which has to be a byte, with the gate open.
    fn check_access(&self, size: Size, cx: &BusCx) -> Result<(), Fault> {
        if size != Size::Byte {
            return Err(Fault::Unmodelled { what: "an access to UART1 wider than a byte" });
        }
        if !self.gate.is_on(cx) {
            return Err(Fault::Unmodelled {
                what: "UART1 with its clock gated off in CLK_PCKENR1",
            });
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        self.check_access(size, cx)?;
        let value = match addr - self.base {
            SR => {
                let sr = self.sr();
                self.seen = sr & (TC | IDLE | OR | NF | FE);
                sr
            }
            DR => self.read_dr()?,
            BRR1 => self.brr1,
            BRR2 => self.brr2,
            CR1 => self.cr1,
            CR2 => self.cr2,
            CR3 => self.cr3,
            CR4 => self.cr4,
            CR5 => 0,
            GTR => self.gtr,
            PSCR => self.pscr,
            _ => return Err(Fault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    /// A write that sets up what is not modelled faults, and changes
    /// nothing.
    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        self.check_access(size, cx)?;
        self.write_register(addr - self.base, value as u8, cx)
    }

    fn interrupts(&self, cycle: u64) -> u32 {
        let on = |set: bool, enabled: u8, flag: Flag| {
            set && self.cr2 & enabled != 0 && self.raised_at[flag as usize] < cycle
        };
        let [tx, rx] = self.irqs;
        let transmitter = on(self.txe, TIEN, Flag::Txe) || on(self.tc, TCIEN, Flag::Tc);
        let receiver = on(self.rxne, RIEN, Flag::Rxne)
            || on(self.or, RIEN, Flag::Or)
            || on(self.idle, ILIEN, Flag::Idle);
        u32::from(transmitter) << tx | u32::from(receiver) << rx
    }
}

#[cfg(test)]
mod tests;
