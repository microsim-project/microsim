//! The STM8S's UART1, UART2 and UART3, in asynchronous mode with 8 or 9
//! data bits, with or without parity, and one or two stop bits. RM0016 rev
//! 14, chapter 22.
//!
//! The three differ in their registers and in what else they can do
//! (section 22.1, table 52), and each is a [`Kind`]. UART2 adds CR6, for LIN
//! slave mode, and moves GTR and PSCR up a byte (table 62). UART3 has CR6
//! too, but no CR5, GTR or PSCR, and no synchronous mode (table 63). On
//! UART2 and UART3, writing 0 to RXNE clears it (section 22.7.1). In
//! asynchronous mode they work alike.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and what happens over time is a transmitter and
//! a receiver side by side. The transmitter of UART*n* drives the net
//! `UARTn.TX`, which the port gives the pin that carries it (see
//! [`crate::gpio`]). The receiver reads the pin that carries UART*n*_RX,
//! whatever its port does with it (section 11.7.1).
//!
//! # Frames
//!
//! A frame is a start bit, the data bits with the lowest first, and the stop
//! bits. M in CR1 selects 8 or 9 data bits, the ninth sent from T8 and
//! received into R8 (sections 22.3.2 and 22.3.3). With PCEN set, the last
//! data bit is the parity bit, which makes the number of ones in the data
//! bits even, or odd with PS set (section 22.3.6, table 57). The parity bit
//! is sent in place of DR's bit 7, or of T8, and received into DR's bit 7, or
//! into R8: "the parity bit remains in the MSB" (note of section 22.3.7).
//! A frame received with the wrong parity sets PE with RXNE. M cannot change
//! while the UART is enabled ("The M bit must not be modified during a data
//! transfer", section 22.7.5). PCEN and PS take effect "after the current
//! byte": the transmitter takes them, and T8, when a byte moves to the shift
//! register, and the receiver at a start bit.
// TODO: measure on hardware: whether T8 is taken when the byte moves to the
// shift register or when the ninth bit goes out; whether PE rises with RXNE
// or at the parity bit; whether a received parity bit stays in DR's bit 7
// with M clear; what a write of R8 does; and how many stop bits 9-bit words
// have with STOP = 10.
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
//! which "will include the stop bits": a frame's length of high. A byte
//! written to DR while nothing is being sent goes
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
//! set, without NF, FE or PE (note 4 of section 22.7.1).
//!
//! An idle line is "an entire frame of '1's" (section 22.3.1). It counts
//! from the end of the last
//! frame received, or from RX's last rising edge if that is later, and is
//! decided as a frame is: IDLE is set where RXNE would be for a frame that
//! started there. It does not set RXNE, which is set when data reaches DR
//! (section 22.7.1). IDLE "will not be set again until the RXNE bit has been
//! set" (note 1 of section 22.7.1), so it needs a byte received since the
//! last idle line, and the receiver enabled since that byte.
//!
//! OR, NF, FE, PE and IDLE are cleared by a read of SR that sees them followed
//! by a read of DR, and TC by a read of SR that sees it followed by a write
//! of DR, or by writing 0 to it. A read of DR clears RXNE.
//!
//! A flag raised at one cycle requests its interrupt from the next cycle
//! on. The transmitter's interrupt is TXE & TIEN or TC & TCIEN, the
//! receiver's (RXNE or OR) & RIEN, IDLE & ILIEN or PE & PIEN.
// TODO: measure on hardware: whether the bit time after TEN comes before
// the idle frame, or is the start of it; the phase of the transmitter's
// bit clock against a write of DR; whether RXNE rises at sample 10 or at
// the end of a single stop bit; the receiver's sample phase against the
// falling edge, and whether it needs three high samples before it, as
// figure 117 shows; when IDLE is set, and from where the idle frame
// counts; whether an idle frame sets RXNE, as "the same procedure as a data
// received character" (section 22.3.3) might mean.
//!
//! The registers work only while the UART's gate in CLK_PCKENR1 is open, and
//! the gate stays open while the transmitter or the receiver is enabled: see
//! [`crate::gate`].
//!
//! Not modelled, and a fault when selected: the UARTD low-power stop, mute
//! mode, break characters, LIN, smartcard, IrDA, half-duplex and synchronous
//! modes, 1.5 stop bits, 9-bit words with two stop bits, BRR1 = 0, which
//! stops the UART's clock, changing the baud rate, the word length or the
//! stop bits while the UART is enabled, disabling the transmitter while it
//! sends, writing R8, reserved bits, and the bits that a kind does not have.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::join;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{Clock, Time};
use microsim_core::{Finding, PeripheralFault};

use crate::description::ModelledRegister;
use crate::gate::Gate;

/// A kind of UART: the STM8S's UART1, UART2 or UART3. RM0016 rev 14
/// section 22.1, table 52.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Uart1,
    Uart2,
    Uart3,
}

/// UART1's registers. RM0016 rev 14 table 61, and DS6120 rev 15 and DS7147
/// rev 10 table 8. DR's reset value is undefined.
const UART1_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SR", offset: 0x00, reset: Some(0xC0) },
    ModelledRegister { name: "DR", offset: 0x01, reset: None },
    ModelledRegister { name: "BRR1", offset: 0x02, reset: Some(0x00) },
    ModelledRegister { name: "BRR2", offset: 0x03, reset: Some(0x00) },
    ModelledRegister { name: "CR1", offset: 0x04, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: 0x05, reset: Some(0x00) },
    ModelledRegister { name: "CR3", offset: 0x06, reset: Some(0x00) },
    ModelledRegister { name: "CR4", offset: 0x07, reset: Some(0x00) },
    ModelledRegister { name: "CR5", offset: 0x08, reset: Some(0x00) },
    ModelledRegister { name: "GTR", offset: 0x09, reset: Some(0x00) },
    ModelledRegister { name: "PSCR", offset: 0x0A, reset: Some(0x00) },
];

/// UART2's registers. RM0016 rev 14 table 62, and DS5855 rev 16 table 8.
const UART2_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SR", offset: 0x00, reset: Some(0xC0) },
    ModelledRegister { name: "DR", offset: 0x01, reset: None },
    ModelledRegister { name: "BRR1", offset: 0x02, reset: Some(0x00) },
    ModelledRegister { name: "BRR2", offset: 0x03, reset: Some(0x00) },
    ModelledRegister { name: "CR1", offset: 0x04, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: 0x05, reset: Some(0x00) },
    ModelledRegister { name: "CR3", offset: 0x06, reset: Some(0x00) },
    ModelledRegister { name: "CR4", offset: 0x07, reset: Some(0x00) },
    ModelledRegister { name: "CR5", offset: 0x08, reset: Some(0x00) },
    ModelledRegister { name: "CR6", offset: 0x09, reset: Some(0x00) },
    ModelledRegister { name: "GTR", offset: 0x0A, reset: Some(0x00) },
    ModelledRegister { name: "PSCR", offset: 0x0B, reset: Some(0x00) },
];

/// UART3's registers. RM0016 rev 14 table 63, and DS5839 rev 13 table 9.
const UART3_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SR", offset: 0x00, reset: Some(0xC0) },
    ModelledRegister { name: "DR", offset: 0x01, reset: None },
    ModelledRegister { name: "BRR1", offset: 0x02, reset: Some(0x00) },
    ModelledRegister { name: "BRR2", offset: 0x03, reset: Some(0x00) },
    ModelledRegister { name: "CR1", offset: 0x04, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: 0x05, reset: Some(0x00) },
    ModelledRegister { name: "CR3", offset: 0x06, reset: Some(0x00) },
    ModelledRegister { name: "CR4", offset: 0x07, reset: Some(0x00) },
    ModelledRegister { name: "CR6", offset: 0x09, reset: Some(0x00) },
];

impl Kind {
    /// The kind that the kind file `kind` describes, such as `"uart2"`.
    pub fn of(kind: &str) -> Option<Kind> {
        match kind {
            "uart1" => Some(Kind::Uart1),
            "uart2" => Some(Kind::Uart2),
            "uart3" => Some(Kind::Uart3),
            _ => None,
        }
    }

    /// The registers that the model implements.
    pub fn registers(self) -> &'static [ModelledRegister] {
        match self {
            Kind::Uart1 => UART1_REGISTERS,
            Kind::Uart2 => UART2_REGISTERS,
            Kind::Uart3 => UART3_REGISTERS,
        }
    }

    /// The one of `texts`, which name UART1, UART2 and UART3 in turn, that
    /// names this kind.
    fn pick(self, texts: [&'static str; 3]) -> &'static str {
        texts[self as usize]
    }
}

/// A UART register, wherever its kind puts it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Sr,
    Dr,
    Brr1,
    Brr2,
    Cr1,
    Cr2,
    Cr3,
    Cr4,
    Cr5,
    Cr6,
    Gtr,
    Pscr,
}

impl Register {
    /// The register at `offset` in a UART of kind `kind`: [`Kind::registers`]
    /// as a match.
    #[expect(
        clippy::match_same_arms,
        reason = "one arm per register, in the order of the register map"
    )]
    fn at(kind: Kind, offset: u32) -> Option<Register> {
        use Kind::{Uart1, Uart2, Uart3};
        let register = match (offset, kind) {
            (0x00, _) => Register::Sr,
            (0x01, _) => Register::Dr,
            (0x02, _) => Register::Brr1,
            (0x03, _) => Register::Brr2,
            (0x04, _) => Register::Cr1,
            (0x05, _) => Register::Cr2,
            (0x06, _) => Register::Cr3,
            (0x07, _) => Register::Cr4,
            (0x08, Uart1 | Uart2) => Register::Cr5,
            (0x09, Uart1) => Register::Gtr,
            (0x09, Uart2 | Uart3) => Register::Cr6,
            (0x0A, Uart1) => Register::Pscr,
            (0x0A, Uart2) => Register::Gtr,
            (0x0B, Uart2) => Register::Pscr,
            _ => return None,
        };
        Some(register)
    }
}

// UART_SR's bits. Section 22.7.1.
const TXE: u8 = 1 << 7;
const TC: u8 = 1 << 6;
const RXNE: u8 = 1 << 5;
const IDLE: u8 = 1 << 4;
const OR: u8 = 1 << 3;
const NF: u8 = 1 << 2;
const FE: u8 = 1 << 1;
const PE: u8 = 1 << 0;

// UART_CR1's bits. Section 22.7.5. WAKE does nothing without mute mode.
const R8: u8 = 1 << 7;
const T8: u8 = 1 << 6;
const M: u8 = 1 << 4;
const PCEN: u8 = 1 << 2;
const PS: u8 = 1 << 1;
const PIEN: u8 = 1 << 0;
const CR1_UNMODELLED: &[(u8, &str)] = &[(1 << 5, "the low-power stop (CR1.UARTD)")];

// UART_CR2's bits. Section 22.7.6.
const TIEN: u8 = 1 << 7;
const TCIEN: u8 = 1 << 6;
const RIEN: u8 = 1 << 5;
const ILIEN: u8 = 1 << 4;
const TEN: u8 = 1 << 3;
const REN: u8 = 1 << 2;
const CR2_UNMODELLED: &[(u8, &str)] =
    &[(1 << 1, "mute mode (CR2.RWU)"), (1 << 0, "break characters (CR2.SBK)")];

/// UART_CR3's STOP field, and its values for one and two stop bits.
/// Section 22.7.7. CPOL, CPHA and LBCL do nothing without CLKEN.
const STOP: u8 = 0b11 << 4;
const STOP_1: u8 = 0b00 << 4;
const STOP_2: u8 = 0b10 << 4;
const CR3_UNMODELLED: &[(u8, &str)] = &[
    (1 << 7, "setting a reserved bit of CR3"),
    (1 << 6, "LIN mode (CR3.LINEN)"),
    (1 << 3, "synchronous mode (CR3.CLKEN)"),
];
/// UART3's CR3, whose bits 3 to 0 are "not available for UART3", section
/// 22.7.7.
const UART3_CR3_UNMODELLED: &[(u8, &str)] = &[
    (1 << 7, "setting a reserved bit of CR3"),
    (1 << 6, "LIN mode (CR3.LINEN)"),
    (0b1111, "setting CR3.CLKEN, CPOL, CPHA or LBCL, which UART3 does not have"),
];

/// UART_CR4's bits other than ADD, which does nothing without mute mode.
/// Section 22.7.8.
const CR4_UNMODELLED: &[(u8, &str)] = &[
    (1 << 7, "setting a reserved bit of CR4"),
    (0b111 << 4, "LIN break detection (CR4.LBDIEN, LBDL, LBDF)"),
];

/// UART1_CR5's bits. Section 22.7.9.
const UART1_CR5_UNMODELLED: &[(u8, &str)] = &[
    (0b1100_0001, "setting a reserved bit of CR5"),
    (0b0011_1110, "smartcard, half-duplex or IrDA mode (CR5)"),
];
/// UART2_CR5's bits. Section 22.7.9: HDSEL "is not available for UART2 and
/// UART3".
const UART2_CR5_UNMODELLED: &[(u8, &str)] = &[
    (0b1100_0001, "setting a reserved bit of CR5"),
    (1 << 3, "setting CR5.HDSEL, which UART2 does not have"),
    (0b0011_0110, "smartcard or IrDA mode (CR5)"),
];

/// UART_CR6's bits other than LHDF and LSF, which are rc_w0 and stay clear
/// without LIN slave mode. Section 22.7.10.
const CR6_UNMODELLED: &[(u8, &str)] = &[
    (0b0100_1000, "setting a reserved bit of CR6"),
    (0b1011_0100, "LIN slave mode (CR6.LDUM, LSLV, LASE, LHDIEN)"),
];

/// The first of `unmodelled` that `value` sets, as a fault.
fn refuse(value: u8, unmodelled: &[(u8, &'static str)]) -> Result<(), PeripheralFault> {
    match unmodelled.iter().find(|&&(bits, _)| value & bits != 0) {
        Some(&(_, what)) => Err(PeripheralFault::Unmodelled { what }),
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
    Pe,
}

/// A frame's data bits: 8 or 9, the last of them a parity bit if `parity`.
/// RM0016 rev 14 section 22.3.6, table 57.
#[derive(Clone, Copy, Debug)]
struct Format {
    data_bits: u64,
    parity: Parity,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Parity {
    None,
    Even,
    Odd,
}

impl Format {
    /// The parity bit's mask, the frame's last data bit.
    fn msb(self) -> u16 {
        1 << (self.data_bits - 1)
    }

    /// The data bits that go out for `word`, the byte in DR with T8 above
    /// it, with the parity bit in place of the last of them.
    fn send(self, word: u16) -> u16 {
        let word = word & ((self.msb() << 1) - 1);
        let rest = word & !self.msb();
        let even = rest.count_ones().is_multiple_of(2);
        match self.parity {
            Parity::None => word,
            Parity::Even => rest | if even { 0 } else { self.msb() },
            Parity::Odd => rest | if even { self.msb() } else { 0 },
        }
    }

    /// Whether the data bits received, `word`, have the right parity.
    fn parity_holds(self, word: u16) -> bool {
        match self.parity {
            Parity::None => true,
            Parity::Even => word.count_ones().is_multiple_of(2),
            Parity::Odd => !word.count_ones().is_multiple_of(2),
        }
    }
}

/// A UART's registers and flags.
#[derive(Clone, Debug)]
pub struct Regs {
    kind: Kind,
    base: u32,
    gate: Gate,
    /// The transmitter's IRQ and the receiver's.
    irqs: [u32; 2],
    /// The driver on the net `UARTn.TX`.
    tx: DriverId,
    /// The net of the pin that carries UARTn_RX.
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
    pe: bool,
    idle: bool,
    /// The ninth bit of the last word received with 9-bit words, CR1.R8.
    r8: bool,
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
    /// The chip is in Halt mode, which stops the receiver's clock.
    halted: bool,
    /// The receiver looks for a falling edge from this cycle on.
    search_from: u64,
    /// The cycle at which each flag was last set.
    raised_at: [u64; 6],
}

pub type Uart = Async<Regs>;

/// A UART of kind `kind` at `base`, behind `gate`, requesting the transmitter's
/// and the receiver's IRQs `irqs`.
///
/// It drives `tx`, a driver on the net `UARTn.TX`, and reads `rx`, the net
/// of the pin that carries UARTn_RX.
pub fn new(kind: Kind, base: u32, gate: Gate, irqs: [u32; 2], tx: DriverId, rx: NetId) -> Uart {
    let regs = Regs {
        kind,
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
        pe: false,
        idle: false,
        r8: false,
        idle_armed: false,
        frame_end: 0,
        seen: 0,
        tdr: None,
        rdr: None,
        tx_busy: false,
        idle_frame: false,
        rx_epoch: 0,
        halted: false,
        search_from: 0,
        raised_at: [0; 6],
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
            let (bit, frame_bits) = cx.regs(|regs| (regs.bit_cycles(), regs.frame_bits()));
            // The bit time after TEN, then the idle frame.
            cx.clocks((1 + frame_bits) * bit).await;
        }
        let mut sent = false;
        loop {
            let now = cx.now();
            let Some((word, data_bits, bit, stop_bits)) = cx.regs(|regs| regs.load_shifter(now))
            else {
                break;
            };
            sent = true;
            cx.drive(tx, Drive::Low);
            cx.clocks(bit).await;
            for index in 0..data_bits {
                cx.drive(tx, if word >> index & 1 != 0 { Drive::High } else { Drive::Low });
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
            awake(cx).await;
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
        let (epoch, div, format) =
            cx.regs(|regs| (regs.rx_epoch, regs.bit_cycles(), regs.format()));
        let sample = |bit: u64, k: u64| first + (16 * bit + k - 1) * div / 16;
        // A floating line reads as low, but on hardware it would be noise.
        // A line nobody knows the level of reads as low too.
        let level_at = |cycle: u64| {
            let (time, level) = cx.nets(|nets, clock| {
                let time = clock.time_of_edge(cycle);
                (time, level_before(nets, rx, time))
            });
            if let Some(finding) = Finding::unclear_input(level, rx, time, "a UART's receiver") {
                cx.report(finding);
            }
            level == Level::High
        };
        let still_on = || cx.regs(|regs| regs.rx_epoch == epoch);

        until_awake(cx, sample(0, 10)).await;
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

        // The data bits, then the stop bit.
        let mut word = 0u16;
        let mut stop = true;
        let mut aborted = false;
        for bit in 1..=format.data_bits + 1 {
            until_awake(cx, sample(bit, 10)).await;
            if !still_on() {
                aborted = true;
                break;
            }
            let highs = [8, 9, 10].iter().filter(|&&k| level_at(sample(bit, k))).count();
            noise |= highs == 1 || highs == 2;
            let high = highs >= 2;
            if bit <= format.data_bits {
                word |= u16::from(high) << (bit - 1);
            } else {
                stop = high;
            }
        }
        if aborted {
            continue;
        }
        let decided = sample(format.data_bits + 1, 10);
        if cx.regs(|regs| regs.stop_bits()) == 2 {
            // The end of the first stop bit.
            until_awake(cx, first + (format.data_bits + 2) * div).await;
            if !still_on() {
                continue;
            }
        }
        let now = cx.now();
        cx.regs(|regs| {
            regs.search_from = decided;
            regs.frame_end = first + regs.frame_bits() * div;
            regs.receive(word, format, noise, !stop, now);
        });
    }
}

/// Wait for `cycle`, and then as [`awake`].
async fn until_awake(cx: &Cx<Regs>, cycle: u64) {
    cx.until(cycle).await;
    awake(cx).await;
}

/// Stop the machine if the chip is in Halt mode, where the receiver has
/// something to do that the model cannot stop, and then never return.
async fn awake(cx: &Cx<Regs>) {
    if cx.regs(|regs| regs.halted) {
        cx.fault(PeripheralFault::Unmodelled {
            what: "the receiver in Halt mode, which stops its clock",
        });
        std::future::pending::<()>().await;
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

    fn data_bits(&self) -> u64 {
        if self.cr1 & M != 0 { 9 } else { 8 }
    }

    /// The bits of a frame: the start bit, the data bits and the stop bits.
    fn frame_bits(&self) -> u64 {
        1 + self.data_bits() + self.stop_bits()
    }

    /// The format of a frame that starts now.
    fn format(&self) -> Format {
        let parity = match (self.cr1 & PCEN != 0, self.cr1 & PS != 0) {
            (false, _) => Parity::None,
            (true, false) => Parity::Even,
            (true, true) => Parity::Odd,
        };
        Format { data_bits: self.data_bits(), parity }
    }

    /// Cycles of fMASTER per bit. Section 22.3.4.
    fn bit_cycles(&self) -> u64 {
        u64::from(self.div)
    }

    /// The cycles from a frame's start to the edge at which the receiver
    /// decides it: sample 10 of the stop bit with one stop bit, and the end
    /// of the first stop bit with two.
    fn decided_after(&self) -> u64 {
        let (div, stop_bit) = (self.bit_cycles(), 1 + self.data_bits());
        if self.stop_bits() == 2 { (stop_bit + 1) * div } else { (16 * stop_bit + 9) * div / 16 }
    }

    // ---- what the transmitter and receiver do ----

    /// Move the byte in the TDR, with T8 above it, to the shift register,
    /// which sets TXE. Returns the data bits to send, how many there are,
    /// and the frame's timing.
    fn load_shifter(&mut self, cycle: u64) -> Option<(u16, u64, u64, u64)> {
        let byte = self.tdr.take()?;
        self.txe = true;
        self.raise(Flag::Txe, cycle);
        self.tx_busy = true;
        let format = self.format();
        let word = u16::from(self.cr1 & T8 != 0) << 8 | u16::from(byte);
        Some((format.send(word), format.data_bits, self.bit_cycles(), self.stop_bits()))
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

    /// The receiver decided a frame whose data bits, in `format`, are
    /// `word`.
    fn receive(&mut self, word: u16, format: Format, noise: bool, frame_error: bool, cycle: u64) {
        if self.rxne {
            self.or = true;
            self.raise(Flag::Or, cycle);
            return;
        }
        self.rdr = Some(word as u8);
        if format.data_bits == 9 {
            self.r8 = word & 1 << 8 != 0;
        }
        self.rxne = true;
        self.idle_armed = true;
        self.raise(Flag::Rxne, cycle);
        self.nf |= noise;
        self.fe |= frame_error;
        if !format.parity_holds(word) {
            self.pe = true;
            self.raise(Flag::Pe, cycle);
        }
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
            | bit(self.pe, PE)
    }

    fn write_sr(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if self.rxne && value & RXNE == 0 {
            if self.kind == Kind::Uart1 {
                return Err(PeripheralFault::Undefined {
                    what: "clearing UART1_SR.RXNE by writing 0, which RM0016 rev 14 section \
                           22.3.3 allows and section 22.7.1 allows only on UART2 and UART3",
                });
            }
            self.rxne = false;
        }
        // TC is rc_w0, and RXNE on UART2 and UART3. The rest are read-only.
        self.tc &= value & TC != 0;
        Ok(())
    }

    fn read_dr(&mut self) -> Result<u8, PeripheralFault> {
        let what = self.kind.pick([
            "UART1_DR read before UART1 received a byte",
            "UART2_DR read before UART2 received a byte",
            "UART3_DR read before UART3 received a byte",
        ]);
        let value = self.rdr.ok_or(PeripheralFault::Undefined { what })?;
        self.rxne = false;
        let seen = std::mem::take(&mut self.seen);
        self.or &= seen & OR == 0;
        self.nf &= seen & NF == 0;
        self.fe &= seen & FE == 0;
        self.pe &= seen & PE == 0;
        self.idle &= seen & IDLE == 0;
        Ok(value)
    }

    fn write_dr(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if !self.transmitter_on() {
            return Err(PeripheralFault::Unmodelled {
                what: "writing DR while the transmitter is disabled",
            });
        }
        if !self.txe {
            return Err(PeripheralFault::Unmodelled {
                what: "writing DR while TXE is clear, over the byte waiting to be sent",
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
    fn check_baud_rate(&self) -> Result<(), PeripheralFault> {
        if self.brr1 == 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the UART's clock disabled by BRR1 = 0",
            });
        }
        if self.brr2_after_brr1 {
            return Err(PeripheralFault::Undefined {
                what: self.kind.pick([
                    "a UART1_BRR2 written after UART1_BRR1, which RM0016 rev 14 says the \
                     baud counters take only at a write to BRR1",
                    "a UART2_BRR2 written after UART2_BRR1, which RM0016 rev 14 says the \
                     baud counters take only at a write to BRR1",
                    "a UART3_BRR2 written after UART3_BRR1, which RM0016 rev 14 says the \
                     baud counters take only at a write to BRR1",
                ]),
            });
        }
        Ok(())
    }

    fn write_cr2(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        refuse(value, CR2_UNMODELLED)?;
        let (was_sending, was_receiving) = (self.transmitter_on(), self.receiver_on());
        let (sending, receiving) = (value & TEN != 0, value & REN != 0);
        if (sending || receiving) && !(was_sending || was_receiving) {
            self.check_baud_rate()?;
            if self.cr1 & M != 0 && self.stop_bits() == 2 {
                return Err(PeripheralFault::Undefined {
                    what: "9-bit words with two stop bits, which RM0016 rev 14 section 22.7.5 \
                           says have one stop bit, and section 22.3.2 the configured stop bits",
                });
            }
        }
        if was_sending && !sending && (self.tx_busy || self.tdr.is_some()) {
            // Note 1 of section 22.3.2: this corrupts the frame being sent.
            return Err(PeripheralFault::Unmodelled {
                what: "disabling the transmitter while it is sending",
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

    fn write_cr1(&mut self, value: u8) -> Result<(), PeripheralFault> {
        refuse(value, CR1_UNMODELLED)?;
        if (value & R8 != 0) != self.r8 {
            return Err(PeripheralFault::Undefined {
                what: "writing CR1.R8, which the receiver sets, and which RM0016 rev 14 \
                       section 22.7.5 marks rw without saying what a write does",
            });
        }
        let what = "changing the word length while the UART is enabled";
        self.while_disabled(self.cr1 & M, value & M, what)?;
        self.cr1 = value & !R8;
        Ok(())
    }

    /// A register that cannot change while the transmitter or the receiver
    /// is enabled.
    fn while_disabled(&self, old: u8, new: u8, what: &'static str) -> Result<(), PeripheralFault> {
        if (self.transmitter_on() || self.receiver_on()) && old != new {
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
        let Some(register) = Register::at(self.kind, offset) else {
            return Err(PeripheralFault::BadDataAddress { addr: self.base + offset });
        };
        match register {
            Register::Sr => self.write_sr(value)?,
            Register::Dr => self.write_dr(value)?,
            Register::Brr1 => {
                let what = "changing the baud rate while the UART is enabled";
                self.while_disabled(self.brr1, value, what)?;
                self.brr1 = value;
                // Section 22.7.3: a write to BRR1 updates the baud counters.
                self.div = u16::from(self.brr2 & 0xF0) << 8
                    | u16::from(value) << 4
                    | u16::from(self.brr2 & 0x0F);
                self.brr2_after_brr1 = false;
            }
            Register::Brr2 => {
                let what = "changing the baud rate while the UART is enabled";
                self.while_disabled(self.brr2, value, what)?;
                self.brr2 = value;
                self.brr2_after_brr1 = true;
            }
            Register::Cr1 => self.write_cr1(value)?,
            Register::Cr2 => self.write_cr2(value, cx)?,
            Register::Cr3 => {
                let unmodelled = match self.kind {
                    Kind::Uart1 | Kind::Uart2 => CR3_UNMODELLED,
                    Kind::Uart3 => UART3_CR3_UNMODELLED,
                };
                refuse(value, unmodelled)?;
                match value & STOP {
                    STOP_1 | STOP_2 => {}
                    0b11_0000 => {
                        return Err(PeripheralFault::Unmodelled {
                            what: "1.5 stop bits (smartcard)",
                        });
                    }
                    _ => {
                        return Err(PeripheralFault::Unmodelled {
                            what: "the reserved STOP value",
                        });
                    }
                }
                let what = "changing the stop bits while the UART is enabled";
                self.while_disabled(self.cr3 & STOP, value & STOP, what)?;
                self.cr3 = value;
            }
            Register::Cr4 => {
                refuse(value, CR4_UNMODELLED)?;
                self.cr4 = value;
            }
            Register::Cr5 => match self.kind {
                Kind::Uart2 => refuse(value, UART2_CR5_UNMODELLED)?,
                _ => refuse(value, UART1_CR5_UNMODELLED)?,
            },
            Register::Cr6 => refuse(value, CR6_UNMODELLED)?,
            Register::Gtr => self.gtr = value,
            Register::Pscr => self.pscr = value,
        }
        Ok(())
    }

    /// Check an access, which has to be a byte, with the gate open.
    fn check_access(&self, size: Size, cx: &BusCx) -> Result<(), PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "an access wider than a byte" });
        }
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "an access with the UART's clock gated off in CLK_PCKENR1",
            });
        }
        Ok(())
    }

    fn read_register(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u8, PeripheralFault> {
        self.check_access(size, cx)?;
        let Some(register) = Register::at(self.kind, addr - self.base) else {
            return Err(PeripheralFault::BadDataAddress { addr });
        };
        let value = match register {
            Register::Sr => {
                let sr = self.sr();
                self.seen = sr & (TC | IDLE | OR | NF | FE | PE);
                sr
            }
            Register::Dr => self.read_dr()?,
            Register::Brr1 => self.brr1,
            Register::Brr2 => self.brr2,
            Register::Cr1 => self.cr1 | if self.r8 { R8 } else { 0 },
            Register::Cr2 => self.cr2,
            Register::Cr3 => self.cr3,
            Register::Cr4 => self.cr4,
            // No bit of CR5 or CR6 is ever set.
            Register::Cr5 | Register::Cr6 => 0,
            Register::Gtr => self.gtr,
            Register::Pscr => self.pscr,
        };
        Ok(value)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.read_register(addr, size, cx).map(u32::from)
    }

    /// A write that sets up what is not modelled faults, and changes
    /// nothing.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check_access(size, cx)
            .and_then(|()| self.write_register(addr - self.base, value as u8, cx))
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let on = |set: bool, enabled: u8, flag: Flag| {
            set && self.cr2 & enabled != 0 && self.raised_at[flag as usize] < cycle
        };
        let [tx, rx] = self.irqs;
        let transmitter = on(self.txe, TIEN, Flag::Txe) || on(self.tc, TCIEN, Flag::Tc);
        let parity_error =
            self.pe && self.cr1 & PIEN != 0 && self.raised_at[Flag::Pe as usize] < cycle;
        let receiver = on(self.rxne, RIEN, Flag::Rxne)
            || on(self.or, RIEN, Flag::Or)
            || on(self.idle, ILIEN, Flag::Idle)
            || parity_error;
        u64::from(transmitter) << tx | u64::from(receiver) << rx
    }

    /// Halt mode stops fMASTER, which the model cannot stop under a frame
    /// being sent. A receiver that is on hears of it, and faults if it has
    /// anything to do while the chip halts, as "the UART stops
    /// transmitting/receiving until Halt mode is exited", RM0016 rev 14
    /// section 22.5 table 59.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && (self.tx_busy || self.tdr.is_some()) {
            return Err(PeripheralFault::Unmodelled {
                what: "Halt mode while the transmitter sends",
            });
        }
        self.halted = mode.is_some();
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
