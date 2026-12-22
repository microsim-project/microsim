//! The I2C mode of USCI_B: UCMODEx = 3 with UCSYNC set. SLAU144K chapter
//! 17.
//!
//! [`I2c`] is what [`crate::usci_b`] hands its I2C mode to: it follows the
//! bus, and takes part in it as master or slave, from the registers that
//! its USCI keeps, see [`Registers`].
//!
//! # Bus
//!
//! SCL and SDA are open-drain: the module pulls them low or lets them go, on
//! nets of their own named like `USCI_B0.SCL`, which the port drives the
//! pins from (see [`crate::port`]), so that a pull-up on the board makes them
//! high. The module follows the bus at the pins that the port gives it. SDA
//! falling while SCL is high is a START, which sets UCBBUSY and clears
//! UCSTPIFG, UCNACKIFG and UCGC, and SDA rising while SCL is high a STOP,
//! which clears UCBBUSY and UCSTTIFG and, in slave mode, sets UCSTPIFG
//! (section 17.3.2, tables 17-1 and 17-7). A bit is taken at each rising
//! edge of SCL, MSB first, and a ninth clock carries the acknowledge.
//! UCSCLLOW is set while another device holds SCL low that the module has
//! let go, or while the module holds it to wait for the CPU (section
//! 17.3.5.1).
//!
//! # Master
//!
//! With UCMST set, UCTXSTT makes a START once the bus is free, and sends
//! the address in UCBxI2CSA, 7 or 10 bits as UCSLA10 selects, with R/W from
//! UCTR. A transmitter's START sets UCBxTXIFG and discards UCBxTXBUF
//! (figure 17-12). A 10-bit
//! address is two bytes, and for a receiver a repeated START and the first
//! byte again with R/W set (figure 17-14). The slave's acknowledge of the
//! address clears UCTXSTT, and its NACK sets UCNACKIFG and clears UCTXSTT
//! and UCBxTXIFG (sections 17.3.4.2.1 to 17.3.4.2.3).
//!
//! A transmitter sends the character in UCBxTXBUF, which sets UCBxTXIFG as it
//! moves to the shift register, and after each acknowledge the next, or
//! holds SCL low until UCBxTXBUF is written. UCTXSTP makes a STOP after the
//! next acknowledge, or at once while the master waits for UCBxTXBUF, and
//! UCTXSTT a repeated START. A NACK sets UCNACKIFG, clears UCBxTXIFG,
//! discards UCBxTXBUF and UCTXSTT, and holds SCL low until UCTXSTP or
//! UCTXSTT is set.
//!
//! A receiver takes characters and acknowledges each, and the character goes
//! to UCBxRXBUF at the end of its acknowledge, which sets UCBxRXIFG. With
//! UCTXSTP or UCTXSTT set by the end of a character's last bit, the master
//! answers it with a NACK and then makes the STOP or repeated START. A
//! character whose last bit comes while UCBxRXBUF has not been read waits,
//! with SCL low, until it is read.
//!
//! SCL makes a cycle of UCBRx BRCLKs for each bit, half of them low and half
//! high (section 17.3.5). The master changes SDA in the middle of the low
//! half, lets SCL go at its end and counts the high half from when SCL is
//! high, so that a slave that holds SCL low stretches the clock. A device
//! that pulls SCL low during the high half starts the low half then
//! (figure 17-16). A START holds SDA low for a high half before SCL falls,
//! a repeated START lets SDA go in the low half and pulls it low after a high
//! half, and a STOP pulls SDA low in the low half and lets it go after a
//! high half. A START comes at least a high half after the last STOP.
//!
//! With UCMM set, a master that lets SDA go for a bit of the address or a
//! character and finds it low has lost arbitration: it sets UCALIFG,
//! clears UCMST and goes on as a slave, which may find its own address in
//! the rest of the byte (section 17.3.4.2.4).
//!
//! # Slave
//!
//! With UCMST clear, the module compares the address after each START with
//! UCBxI2COA, 7 or 10 bits as UCA10 selects, and the general call, address
//! 0, if UCGCEN is set, which also sets UCGC. A match sets UCSTTIFG.
//!
//! As a receiver, R/W clear, it clears UCTR, acknowledges the address, and
//! puts each character in UCBxRXBUF, which sets UCBxRXIFG, and acknowledges
//! it. A character that ends while UCBxRXBUF has not been read waits, with
//! SCL low, until it is read. UCTXNACK answers the next character with a
//! NACK and clears itself, and set while the character waits it lets the
//! bus go and puts the character in UCBxRXBUF over the one not read
//! (section 17.3.4.1.2).
//!
//! As a transmitter, R/W set, it sets UCTR and UCBxTXIFG, discards UCBxTXBUF
//! and holds SCL low until UCBxTXBUF is written, then acknowledges the
//! address and sends the character, which sets UCBxTXIFG as it moves to the
//! shift register. After each acknowledge of the master it sends the next,
//! or holds SCL low until UCBxTXBUF is written. After a NACK it lets the bus
//! go (section 17.3.4.1.1). A 10-bit slave is a receiver after the two
//! bytes of its address, and a transmitter after a repeated START with the
//! first byte and R/W set (section 17.3.4.1.3).
//!
//! The slave changes SDA at the first edge of MCLK after SCL falls, and
//! when it waits for the CPU it changes SDA as the CPU serves it and lets
//! SCL go 250 ns after, SLAS735J's tSU,DAT.
//!
//! # Errata
//!
//! SLAZ440K USCI25: a NACK while UCTXSTT is set and UCTXSTP clear leaves a
//! transmitter's UCBxTXIFG set. At the NACK of the address, which SLAU144K
//! says clears it, UCBxTXIFG then holds no defined value: a read is a
//! finding, and an enabled UCBxTXIE faults. USCI35: a repeated START with
//! SCL above 50 kHz and up to 100 kHz, standard mode, is a finding of its
//! setup time. These are undefined: USCI22, a 10-bit master receiver's
//! repeated START after a NACK of the second address byte; USCI26 and
//! USCI34, a START that waits for another device to free the bus; and
//! USCI30, a read of UCBxRXBUF from the fall of SCL after the 6th bit of the
//! next character to the fall after the 7th.
//!
//! USCI20, undefined too: a master transmitter with UCMM set waits for
//! UCBxTXBUF after an acknowledge in which, once it let SCL go, another
//! device held SCL low and SDA fell, a slave that stretched a NACK and then
//! gave an ACK. UCMM stands in for the erratum's two masters generating
//! SCL. USCI29, undefined: UCBxTXIFG cleared by a NACK, or UCSTPIFG,
//! UCSTTIFG or UCNACKIFG cleared by a START or STOP, while the flag and its
//! enable are set and the core's handler for it has not started since the
//! flag was set. SLAZ440K gives the window as "~6 CPU clock cycles" after
//! the request, but the model knows neither GIE nor how far the core is, so
//! it faults whenever such a clear comes before the handler starts.
//!
//! # Interrupts
//!
//! UCALIFG, UCNACKIFG, UCSTTIFG and UCSTPIFG with their enables in
//! UCBxI2CIE request the receive interrupt, and UCBxRXIFG and UCBxTXIFG the
//! transmit interrupt (section 17.3.7.4, SLAS735J table 5), which
//! [`crate::sfr`] routes.
//!
//! # What faults
//!
//! Two changes of SCL or of SDA less than SLAS735J's 600 ns apart, which the
//! input filter may take as a spike, are a finding, as is a level of SCL or
//! SDA that is neither high nor low. So is a write to UCBxTXBUF while it
//! still holds a character.
//!
//! Section 17.3.1 says that setting UCSWRST in I2C mode clears UCBxTXIFG,
//! and section 17.3.7.1 that it sets it: after that UCBxTXIFG holds no
//! defined value until the module or the CPU changes it. Section
//! 17.3.4.1.1 says that a slave transmitter's acknowledge of its address
//! clears UCSTTIFG, and figure 17-9 that the STOP does: from that
//! acknowledge UCSTTIFG holds no defined value until a STOP or a write of
//! UCBxSTAT. A read of either is a finding, and enabling its interrupt
//! faults.
//!
//! Not modelled, and a fault: a UCBRx that is odd, which section 17.3.5
//! does not say how it shares between the halves, a START or STOP of
//! another device in the middle of the master's transfer, which section
//! 17.3.4.2.4 does not allow, another device pulling SCL low while the
//! master makes a repeated START or STOP, UCTXSTP or UCTXSTT set while a
//! master receiver waits for UCBxRXBUF to be read, and clearing UCSWRST
//! while SCL or SDA is low or before the port gives USCI the pins. What
//! SLAU144K leaves open faults too: a UCBRx below 4, or below 8 with UCMM
//! set, which section 17.3.5 rules out, an SCL above SLAS735J's 400 kHz,
//! a master that loses arbitration with UCMM clear, UCTXSTP set with no
//! transfer, UCTXSTT set while the last UCTXSTP is still to be made, which
//! "might affect" it, a slave with UCTR set when UCSWRST is cleared, a
//! change of UCTR in slave mode, and a clear of UCTXSTT or UCTXSTP by
//! software.
//!
//! Not checked: the timing of another master on the bus.

// TODO: measure on an MSP430G2553 how many BRCLKs after UCTXSTT the START
// comes, which decides whether a character written to UCBxTXBUF as soon as
// UCTXSTT is set is discarded, how long the START holds SDA low, where in the
// low half the master changes SDA, when UCBxRXIFG and UCBxTXIFG are set within
// a byte, where a slave transmitter holds SCL for UCBxTXBUF, and how soon after
// SCL falls a slave changes SDA. The model's choices are in the module's
// documentation.

use std::collections::VecDeque;
use std::ops::Bound;
use std::sync::Arc;

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::bcs::Tick;
use crate::sfr::{IE2, IFG2, Shared};
use crate::spi::Signal;

/// UCBxCTL0's bits in I2C mode. SLAU144K section 17.4.1.
pub mod ctl0 {
    pub const UCA10: u8 = 0x80;
    pub const UCSLA10: u8 = 0x40;
    pub const UCMM: u8 = 0x20;
    pub const UCMST: u8 = 0x08;
}

/// UCBxCTL1's bits in I2C mode. SLAU144K section 17.4.2.
pub mod ctl1 {
    pub const UCTR: u8 = 0x10;
    pub const UCTXNACK: u8 = 0x08;
    pub const UCTXSTP: u8 = 0x04;
    pub const UCTXSTT: u8 = 0x02;
    /// The bits that the CPU changes while UCSWRST is clear.
    pub const OPERATING: u8 = UCTR | UCTXNACK | UCTXSTP | UCTXSTT;
}

/// UCBxSTAT's bits in I2C mode. SLAU144K section 17.4.5.
pub mod stat {
    pub const UCSCLLOW: u8 = 0x40;
    pub const UCGC: u8 = 0x20;
    pub const UCBBUSY: u8 = 0x10;
    pub const UCNACKIFG: u8 = 0x08;
    pub const UCSTPIFG: u8 = 0x04;
    pub const UCSTTIFG: u8 = 0x02;
    pub const UCALIFG: u8 = 0x01;
    /// The bits that are read and written, with bit 7, which is unused.
    pub const WRITABLE: u8 = 0x80 | UCGC | UCNACKIFG | UCSTPIFG | UCSTTIFG | UCALIFG;
    /// The flags that request the state change interrupt.
    pub const FLAGS: u8 = UCNACKIFG | UCSTPIFG | UCSTTIFG | UCALIFG;
    /// The flags that SLAZ440K USCI29 is about.
    pub const USCI29: u8 = UCNACKIFG | UCSTPIFG | UCSTTIFG;
}

/// UCBxI2CIE's UCSTTIE. SLAU144K section 17.4.10.
pub const UCSTTIE: u8 = 0x02;

/// UCBxI2COA's UCGCEN. SLAU144K section 17.4.8.
const UCGCEN: u16 = 0x8000;

/// The shortest time between changes of SCL or SDA that the input filter
/// is sure to pass: SLAS735J's tSP, 50 to 600 ns.
const SPIKE: Time = Time::from_ns(600);

/// How long after it changes SDA a slave that held SCL low for the CPU
/// lets it go: SLAS735J's tSU,DAT.
const SETUP: Time = Time::from_ns(250);

/// The fastest SCL, SLAS735J's fSCL.
const SCL_MAX_HZ: u64 = 400_000;

/// What findings name as having noticed them.
const BY: &str = "a USCI's I2C module";

/// The slowest SCL above which SLAZ440K USCI35 says a repeated START's
/// setup and hold times can be violated, and the fastest of standard mode,
/// to which it applies.
const USCI35_HZ: (u64, u64) = (50_000, 100_000);

/// The lines of the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Line {
    Scl = 0,
    Sda = 1,
}

/// The drivers of the module's SCL and SDA.
#[derive(Clone, Copy, Debug)]
pub struct Drivers {
    pub scl: DriverId,
    pub sda: DriverId,
}

impl Drivers {
    /// Drive `outputs`, where they differ from `driven`.
    pub fn drive(
        &self,
        outputs: [Drive; 2],
        driven: &mut Option<[Drive; 2]>,
        drive: impl Fn(DriverId, Drive),
    ) {
        let was = driven.replace(outputs);
        for (k, driver) in [self.scl, self.sda].into_iter().enumerate() {
            if was.is_none_or(|was| was[k] != outputs[k]) {
                drive(driver, outputs[k]);
            }
        }
    }
}

/// The registers that the I2C module's USCI keeps for it.
pub struct Registers<'a> {
    pub ctl0: &'a mut u8,
    pub ctl1: &'a mut u8,
    pub br: u16,
    pub stat: &'a mut u8,
    pub i2cie: u8,
    pub rxbuf: &'a mut u8,
    pub txbuf: u8,
    pub i2coa: u16,
    pub i2csa: u16,
    /// BRCLK is stopped, as SCG1 stops SMCLK.
    pub halted: bool,
}

impl Registers<'_> {
    fn master(&self) -> bool {
        *self.ctl0 & ctl0::UCMST != 0
    }

    fn multi(&self) -> bool {
        *self.ctl0 & ctl0::UCMM != 0
    }

    fn ctl1(&self, bits: u8) -> bool {
        *self.ctl1 & bits != 0
    }

    /// The BRCLKs of each half of SCL's cycle.
    fn half(&self) -> u64 {
        u64::from(self.br / 2)
    }
}

/// When a master's step comes, after the last.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Delay {
    /// The first edge of BRCLK, and a high half after the last STOP.
    First,
    /// Half of the low half.
    Mid,
    /// The rest of the low half.
    Rest,
    /// A high half.
    High,
}

/// What a master does at a step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Act {
    /// Pull SDA low, or let it go.
    Sda(bool),
    /// Pull SCL low.
    Pull,
    /// Let SCL go, and wait for it to be high.
    Rise,
}

/// What a master puts on the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Symbol {
    Start,
    Restart,
    Stop,
    /// A bit, with SDA let go for `true` and to be read for `None`.
    Bit(Option<bool>),
}

impl Symbol {
    fn steps(self) -> &'static [(Delay, Act)] {
        match self {
            Symbol::Start => &[(Delay::First, Act::Sda(true)), (Delay::High, Act::Pull)],
            Symbol::Restart => &[
                (Delay::Mid, Act::Sda(false)),
                (Delay::Rest, Act::Rise),
                (Delay::High, Act::Sda(true)),
                (Delay::High, Act::Pull),
            ],
            Symbol::Stop => &[
                (Delay::Mid, Act::Sda(true)),
                (Delay::Rest, Act::Rise),
                (Delay::High, Act::Sda(false)),
            ],
            Symbol::Bit(Some(false)) => {
                &[(Delay::Mid, Act::Sda(true)), (Delay::Rest, Act::Rise), (Delay::High, Act::Pull)]
            }
            Symbol::Bit(_) => {
                &[(Delay::Mid, Act::Sda(false)), (Delay::Rest, Act::Rise), (Delay::High, Act::Pull)]
            }
        }
    }
}

/// What a master's byte is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Address,
    Transmit,
    Receive,
}

/// What a master or slave waits for, with SCL low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stall {
    /// UCBxTXBUF to be written.
    TxEmpty,
    /// UCBxRXBUF to be read.
    RxFull,
    /// UCTXSTP or UCTXSTT, after a NACK.
    Nacked,
    /// UCBxTXBUF to be written, to acknowledge the slave's address.
    Addressed,
}

/// What comes after the first byte of the address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Planned {
    Address(u8),
    Restart,
}

/// A master's transfer.
#[derive(Clone, Debug)]
struct Master {
    symbol: Symbol,
    step: usize,
    /// The time the steps count from: the last step, or SCL turning high.
    reference: Time,
    /// SCL has been let go, but is not high yet.
    rising: bool,
    stall: Option<Stall>,
    kind: Kind,
    /// The byte that goes out, or the bits that came in.
    byte: u8,
    /// The bits of the byte so far, the acknowledge the ninth.
    bits: u8,
    /// The byte was acknowledged, or is to be.
    ack: bool,
    transmitter: bool,
    /// What remains of the address after this byte.
    plan: VecDeque<Planned>,
    /// The slave answered the second byte of a 10-bit receiver's address
    /// with a NACK, after which SLAZ440K USCI22 rules out a repeated START.
    nacked_10_bit: bool,
    /// With UCMM set, SDA fell in the acknowledge of the master's byte while
    /// another device held SCL low after the master let it go: SLAZ440K
    /// USCI20's slave that stretches a NACK and then answers with an ACK.
    ack_late: bool,
}

impl Master {
    fn new(symbol: Symbol, reference: Time) -> Master {
        Master {
            symbol,
            step: 0,
            reference,
            rising: false,
            stall: None,
            kind: Kind::Address,
            byte: 0,
            bits: 0,
            ack: false,
            transmitter: false,
            plan: VecDeque::new(),
            nacked_10_bit: false,
            ack_late: false,
        }
    }

    /// The symbol for the next bit of the byte.
    fn bit(&self) -> Symbol {
        match (self.kind, self.bits) {
            (Kind::Receive, 8) => Symbol::Bit(Some(!self.ack)),
            (Kind::Receive, _) | (_, 8) => Symbol::Bit(None),
            _ => Symbol::Bit(Some(self.byte >> (7 - self.bits) & 1 != 0)),
        }
    }

    fn next(&mut self, symbol: Symbol, reference: Time) {
        (self.symbol, self.step, self.reference, self.stall) = (symbol, 0, reference, None);
    }
}

/// Where a slave is in a transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Slave {
    /// Not addressed, until the next START.
    Idle,
    /// Taking the address: its first byte, or a 10-bit address's second.
    Address(u8),
    Receiving,
    Transmitting,
}

#[derive(Clone, Debug)]
pub struct I2c {
    signals: Arc<[Signal; 2]>,
    /// The masks of UCBxRXIFG and UCBxTXIFG in IFG2.
    flags: (u8, u8),
    /// Running: UCSWRST is clear in I2C mode.
    on: bool,
    /// BRCLK in master mode, unless it has no oscillator.
    clock: Option<Tick>,
    /// For each line, the time up to which its changes have been seen, and
    /// whether there was one at that time.
    seen: [(Time, bool); 2],
    /// The levels of SCL and SDA, high or not.
    bus: [bool; 2],
    /// The module pulls SCL or SDA low.
    pull: [bool; 2],
    /// UCBBUSY.
    busy: bool,
    /// When the last STOP was.
    stopped: Option<Time>,
    /// The bits of the byte on the bus since a START, and how many rising
    /// edges of SCL it has had, the ninth the acknowledge's.
    byte: u8,
    count: u8,
    /// The acknowledge of the byte, at the ninth rising edge.
    acked: bool,
    /// SCL rose since it last fell.
    rose: bool,
    master: Option<Master>,
    slave: Slave,
    /// The slave's full 10-bit address came since the last STOP.
    tenbit: bool,
    /// The slave acknowledged its address as a transmitter, so that the
    /// next character is its first.
    first: bool,
    /// The slave answered the character with a NACK.
    nacked: bool,
    /// The slave waits for the CPU.
    stall: Option<Stall>,
    /// The slave's changes of SCL and SDA still to come.
    steps: Vec<(Time, Line, bool)>,
    /// The character in the slave's transmit shift register.
    out: u8,
    /// UCBxTXBUF holds a character that has not gone to the shift
    /// register.
    pending: bool,
    /// UCBxRXBUF holds a character that has not been read.
    unread: bool,
    /// UCSTTIFG holds no defined value.
    stt_unsettled: bool,
    /// The vectors of the receive and transmit interrupts.
    vectors: (u32, u32),
    /// When UCBxTXIFG, and each flag of UCBxSTAT by its bit, was last set.
    tx_set: Time,
    stat_set: [Time; 8],
}

impl I2c {
    /// The I2C module on SCL and SDA, `signals`, whose flags in IFG2 are
    /// `flags`, receive and transmit, and whose interrupts are `vectors`.
    pub fn new(signals: [Signal; 2], flags: (u8, u8), vectors: (u32, u32)) -> I2c {
        I2c {
            signals: Arc::new(signals),
            flags,
            on: false,
            clock: None,
            seen: [(Time::ZERO, false); 2],
            bus: [true; 2],
            pull: [false; 2],
            busy: false,
            stopped: None,
            byte: 0,
            count: 0,
            acked: false,
            rose: false,
            master: None,
            slave: Slave::Idle,
            tenbit: false,
            first: false,
            nacked: false,
            stall: None,
            steps: Vec::new(),
            out: 0,
            pending: false,
            unread: false,
            stt_unsettled: false,
            vectors,
            tx_set: Time::ZERO,
            stat_set: [Time::ZERO; 8],
        }
    }

    /// UCBxTXIFG was set at `time`, outside the module.
    pub fn tx_set(&mut self, time: Time) {
        self.tx_set = time;
    }

    /// Set UCBxTXIFG.
    fn set_tx(&mut self, cx: &mut BusCx) {
        self.tx_set = cx.time();
        flag(cx, self.flags.1, true);
    }

    /// Set the flags `bits` of UCBxSTAT at `time`.
    fn set_stat(&mut self, bits: u8, time: Time, regs: &mut Registers) {
        *regs.stat |= bits;
        for bit in (0..8).filter(|bit| bits & 1 << bit != 0) {
            self.stat_set[bit] = time;
        }
    }

    /// SLAZ440K USCI29: one of `bits` of UCBxSTAT, or UCBxTXIFG with `tx`,
    /// clears itself at `time` while it requests its interrupt, and the
    /// core's handler for it has not started since the flag was set. The
    /// core enters a handler in 6 cycles, and the window is "~6 CPU clock
    /// cycles" after the request, but GIE is not known here: any such clear
    /// faults.
    fn usci29(
        &self,
        bits: u8,
        tx: bool,
        time: Time,
        regs: &Registers,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let taken = |vector: u32, set: Time| {
            let entered = shared.entered.get(vector as usize).copied().flatten();
            entered.is_some_and(|at| at >= set && time >= at)
        };
        let requesting = *regs.stat & regs.i2cie & bits & stat::USCI29;
        let mut stat = (0..8).filter(|bit| requesting & 1 << bit != 0);
        let stat = stat.any(|bit| !taken(self.vectors.0, self.stat_set[bit]));
        let mask = self.flags.1;
        let tx = tx
            && shared.sfr[IFG2] & shared.sfr[IE2] & mask != 0
            && !taken(self.vectors.1, self.tx_set);
        if stat || tx {
            return Err(PeripheralFault::Undefined {
                what: "an I2C flag that clears itself while it requests its interrupt, before the \
                       core takes it, which SLAZ440K USCI29 says can call TRAPINT",
            });
        }
        Ok(())
    }

    /// Check what the registers set up, as UCSWRST is cleared with BRCLK
    /// `clock`.
    pub fn check(
        &self,
        regs: &Registers,
        clock: Option<Tick>,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        if regs.master() {
            let least = if regs.multi() { 8 } else { 4 };
            if regs.br < least {
                return Err(PeripheralFault::Undefined {
                    what: "a UCBRx below 4, or below 8 with UCMM set, which SLAU144K section \
                           17.3.5 gives as the fastest bit clock",
                });
            }
            if regs.br % 2 == 1 {
                return Err(PeripheralFault::Unmodelled {
                    what: "an odd UCBRx in I2C mode, which SLAU144K section 17.3.5 does not say \
                           how it shares between SCL's halves",
                });
            }
            if clock.is_some_and(|clock| clock.hz > SCL_MAX_HZ * u64::from(regs.br)) {
                return Err(PeripheralFault::Undefined {
                    what: "an SCL above SLAS735J's fSCL of 400 kHz",
                });
            }
        } else if regs.ctl1(ctl1::UCTR) {
            return Err(PeripheralFault::Undefined {
                what: "an I2C slave with UCTR set, which SLAU144K section 17.3.4.1 says must be \
                       cleared",
            });
        }
        if regs.ctl1(ctl1::UCTXNACK | ctl1::UCTXSTP | ctl1::UCTXSTT) {
            return Err(PeripheralFault::Undefined {
                what: "UCTXNACK, UCTXSTP or UCTXSTT set while UCSWRST held USCI in reset",
            });
        }
        let given = |signal: &Signal| cx.shared::<Shared>().inputs.contains(&signal.name);
        if !self.signals.iter().all(|signal| signal.pin.is_some() && given(signal)) {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing UCSWRST in I2C mode before the port gives USCI SCL and SDA",
            });
        }
        let high = |signal: &Signal| {
            signal.pin.is_some_and(|pin| cx.nets.reading_at(pin.input, cx.time()) == Level::High)
        };
        if !self.signals.iter().all(high) {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing UCSWRST in I2C mode while SCL or SDA is not high, which leaves \
                       UCBBUSY open",
            });
        }
        Ok(())
    }

    /// Start, as UCSWRST is cleared, with BRCLK `clock`.
    pub fn start(&mut self, regs: &Registers, clock: Option<Tick>, cx: &BusCx) {
        self.stop();
        self.on = true;
        self.clock = clock.filter(|_| regs.master());
        self.seen = [(cx.time(), false); 2];
    }

    /// Stop, as UCSWRST is set: the module lets the bus go.
    pub fn stop(&mut self) {
        let signals = Arc::clone(&self.signals);
        *self = I2c::new((*signals).clone(), self.flags, self.vectors);
    }

    /// Whether the master needs BRCLK.
    pub fn needs_clock(&self, regs: &Registers) -> bool {
        self.on && (self.master.is_some() || regs.master() && regs.ctl1(ctl1::UCTXSTT))
    }

    /// What SCL and SDA are driven with.
    pub fn outputs(&self) -> [Drive; 2] {
        self.pull.map(|pull| if pull && self.on { Drive::Low } else { Drive::HighZ })
    }

    /// The nets of the pins whose changes the module looks at.
    pub fn watched(&self) -> Vec<NetId> {
        match self.on {
            true => self.signals.iter().filter_map(|signal| Some(signal.pin?.net)).collect(),
            false => Vec::new(),
        }
    }

    /// UCBBUSY and UCSCLLOW, as UCBxSTAT reads them.
    pub fn status(&self) -> u8 {
        let held = !self.bus[Line::Scl as usize] && !self.pull[Line::Scl as usize];
        let waiting =
            self.stall.is_some() || self.master.as_ref().is_some_and(|m| m.stall.is_some());
        let mut status = 0;
        if self.busy {
            status |= stat::UCBBUSY;
        }
        if self.on && (held || waiting) {
            status |= stat::UCSCLLOW;
        }
        status
    }

    /// Whether UCSTTIFG holds no defined value.
    pub fn stt_unsettled(&self) -> bool {
        self.stt_unsettled
    }

    /// UCBxSTAT was written, which gives UCSTTIFG a value.
    pub fn stat_written(&mut self) {
        self.stt_unsettled = false;
    }

    // ---- time ----

    /// The time of the master's next step, if it is known yet.
    fn next_master(&self, regs: &Registers) -> Option<Time> {
        let master = self.master.as_ref()?;
        let clock = self.clock.filter(|_| !regs.halted)?;
        if master.rising || master.stall.is_some() {
            return None;
        }
        let (delay, _) = master.symbol.steps()[master.step];
        let half = regs.half();
        let mid = (half / 2).max(1);
        let after =
            |n: u64| if n == 0 { master.reference } else { clock.nth_after(master.reference, n) };
        Some(match delay {
            Delay::First if self.busy => return None,
            Delay::First => {
                let free = self.stopped.map(|stopped| clock.nth_after(stopped, half));
                after(1).max(free.unwrap_or(Time::ZERO))
            }
            Delay::Mid => after(mid),
            Delay::Rest => after(half - mid),
            Delay::High => after(half),
        })
    }

    /// The first change after the module last looked of a pin it watches,
    /// with the line and the level.
    fn next_change(&self, cx: &BusCx) -> Option<(Time, Line, Level)> {
        let lines = [Line::Scl, Line::Sda];
        let changes = lines.into_iter().filter(|_| self.on).filter_map(|line| {
            let input = self.signals[line as usize].pin?.input;
            let seen = self.seen[line as usize].0;
            let window = (Bound::Excluded(seen), Bound::Unbounded);
            let mut changes = cx.nets.reading_changes_in(input, window);
            changes.next().map(|change| (change.time, line, change.to))
        });
        changes.min_by_key(|&(time, _, _)| time)
    }

    /// The time of the next step, if it is known yet.
    pub fn next(&self, regs: &Registers, cx: &BusCx) -> Option<Time> {
        let change = self.next_change(cx).map(|(time, _, _)| time);
        let step = self.steps.iter().map(|&(time, _, _)| time).min();
        [self.next_master(regs), change, step].into_iter().flatten().min()
    }

    /// Work the module out up to `cx`'s time, each step in turn: changes of
    /// the pins first, then the slave's steps, then the master's.
    pub fn catch_up(
        &mut self,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let to = cx.time();
        loop {
            let change = self.next_change(cx).filter(|&(time, _, _)| time <= to);
            let step = self.steps.iter().copied().filter(|&(time, _, _)| time <= to);
            let step = step.min_by_key(|&(time, _, _)| time);
            let master = self.next_master(regs).filter(|&time| time <= to);
            let earliest =
                [change.map(|c| c.0), step.map(|s| s.0), master].into_iter().flatten().min();
            let Some(time) = earliest else { return Ok(()) };
            if let Some(change) = change.filter(|change| change.0 == time) {
                self.changed(change, regs, cx)?;
            } else if let Some((time, line, pull)) = step.filter(|step| step.0 == time) {
                self.steps.retain(|&step| step != (time, line, pull));
                self.pull[line as usize] = pull;
            } else {
                self.step_master(time, regs, cx)?;
            }
        }
    }

    // ---- the bus ----

    /// See to a change of SCL or SDA at a pin.
    fn changed(
        &mut self,
        (time, line, level): (Time, Line, Level),
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (seen, changed_before) = self.seen[line as usize];
        self.seen[line as usize] = (time, true);
        let signal = &self.signals[line as usize];
        let net = signal.pin.expect("a watched line has a pin").net;
        if !cx.shared::<Shared>().inputs.contains(&signal.name) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change at an I2C module's SCL or SDA pin while its port has not given \
                       it to USCI",
            });
        }
        let high = match level {
            Level::High => true,
            Level::Low => false,
            _ => {
                if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
                    cx.report(finding);
                }
                return Ok(());
            }
        };
        if changed_before && time - seen < SPIKE {
            cx.report(Finding::pulse_duration(net, time, BY));
        }
        if high == self.bus[line as usize] {
            return Ok(());
        }
        self.bus[line as usize] = high;
        let scl = self.bus[Line::Scl as usize];
        match (line, high) {
            (Line::Sda, false) if scl => self.started(time, regs, cx),
            (Line::Sda, true) if scl => self.stopped(time, regs, cx),
            (Line::Sda, false) => {
                self.sda_fell(regs);
                Ok(())
            }
            (Line::Sda, true) => Ok(()),
            (Line::Scl, true) => self.rise(time, regs),
            (Line::Scl, false) => self.fall(time, regs, cx),
        }
    }

    /// SDA fell while SCL is low. In the acknowledge of a byte that a master
    /// with UCMM set sends, after it let SCL go, that is SLAZ440K USCI20's
    /// conditions 2 and 3: a slave that stretched the low half while it gave
    /// a NACK, and gives an ACK.
    fn sda_fell(&mut self, regs: &Registers) {
        let Some(master) = self.master.as_mut() else { return };
        let ack = matches!(master.symbol, Symbol::Bit(_)) && master.bits == 8;
        if ack && master.rising && master.kind != Kind::Receive && regs.multi() {
            master.ack_late = true;
        }
    }

    /// A START, or a repeated START.
    fn started(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let expected = self
            .master
            .as_ref()
            .is_none_or(|master| matches!(master.symbol, Symbol::Start | Symbol::Restart));
        if !expected {
            return Err(PeripheralFault::Unmodelled {
                what: "a START of another device in the middle of the master's transfer, which \
                       SLAU144K section 17.3.4.2.4 does not allow",
            });
        }
        if self.master.as_ref().is_some_and(|m| m.symbol == Symbol::Start && m.step == 0) {
            return Err(usci26());
        }
        self.busy = true;
        self.usci29(stat::UCSTPIFG | stat::UCNACKIFG, false, time, regs, cx)?;
        *regs.stat &= !(stat::UCSTPIFG | stat::UCNACKIFG | stat::UCGC);
        (self.byte, self.count, self.rose) = (0, 0, false);
        self.slave = Slave::Address(1);
        self.release_slave();
        Ok(())
    }

    /// A STOP.
    fn stopped(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.master.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "a STOP of another device in the middle of the master's transfer, which \
                       SLAU144K section 17.3.4.2.4 does not allow",
            });
        }
        (self.busy, self.stopped) = (false, Some(time));
        self.usci29(stat::UCSTTIFG, false, time, regs, cx)?;
        *regs.stat &= !stat::UCSTTIFG;
        self.stt_unsettled = false;
        if !regs.master() {
            self.set_stat(stat::UCSTPIFG, time, regs);
        }
        (self.slave, self.tenbit) = (Slave::Idle, false);
        self.release_slave();
        Ok(())
    }

    /// A rising edge of SCL, at which a bit is taken.
    fn rise(&mut self, time: Time, regs: &mut Registers) -> Result<(), PeripheralFault> {
        let sda = self.bus[Line::Sda as usize];
        match self.count {
            0..8 => self.byte = self.byte << 1 | u8::from(sda),
            8 => self.acked = !sda,
            _ => {}
        }
        self.count = (self.count + 1).min(9);
        self.rose = true;
        if self.master.as_ref().is_some_and(|master| master.rising) {
            return self.master_rose(time, regs);
        }
        Ok(())
    }

    /// A falling edge of SCL, which ends a bit.
    fn fall(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.master.is_some() && !self.pull[Line::Scl as usize] {
            self.synchronise(time, regs, cx)?;
        }
        if !std::mem::take(&mut self.rose) {
            return Ok(());
        }
        if self.master.is_some() {
            if self.count == 8 && matches!(self.slave, Slave::Address(_)) {
                self.slave = Slave::Idle;
            }
        } else {
            match self.count {
                1..8 => self.slave_bit(time, cx),
                8 => self.end_of_byte(time, regs, cx)?,
                _ => self.end_of_acknowledge(time, regs, cx),
            }
        }
        if self.count == 9 {
            (self.byte, self.count) = (0, 0);
        }
        Ok(())
    }

    // ---- slave ----

    /// Let SDA go, and forget the slave's steps.
    fn release_slave(&mut self) {
        if self.master.is_none() {
            self.steps.clear();
            self.pull = [false; 2];
            self.stall = None;
        }
    }

    /// Change SDA at the first edge of MCLK after `time`.
    fn slave_sda(&mut self, time: Time, pull: bool, cx: &BusCx) {
        let at = cx.clock.time_of_edge(cx.clock.edge_at_or_after(time + Time::from_ps(1)));
        self.steps.push((at, Line::Sda, pull));
    }

    /// Hold SCL low from the first edge of MCLK after `time`, to wait for
    /// the CPU.
    fn slave_stall(&mut self, time: Time, stall: Stall, cx: &BusCx) {
        let at = cx.clock.time_of_edge(cx.clock.edge_at_or_after(time + Time::from_ps(1)));
        self.steps.push((at, Line::Scl, true));
        self.stall = Some(stall);
    }

    /// Stop waiting for the CPU at `cx`'s time: change SDA now, and let SCL
    /// go after SLAS735J's tSU,DAT.
    fn slave_resume(&mut self, pull_sda: bool, cx: &BusCx) {
        let now = cx.time();
        self.steps.retain(|&(_, line, _)| line != Line::Scl);
        self.steps.push((now, Line::Sda, pull_sda));
        let at = cx.clock.time_of_edge(cx.clock.edge_at_or_after(now + SETUP));
        self.steps.push((at, Line::Scl, false));
        self.stall = None;
    }

    /// The level of bit `k` of the slave's character, MSB first: pulled low
    /// for 0.
    fn out_bit(&self, k: u8) -> bool {
        self.out >> (7 - k) & 1 == 0
    }

    /// The fall of SCL after bit `count` of a byte.
    fn slave_bit(&mut self, time: Time, cx: &BusCx) {
        if self.slave == Slave::Transmitting {
            let pull = self.out_bit(self.count);
            self.slave_sda(time, pull, cx);
        }
    }

    /// The fall of SCL after the eighth bit of a byte.
    fn end_of_byte(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let byte = self.byte;
        match self.slave {
            Slave::Idle => {}
            Slave::Address(1) => self.address(byte, time, regs, cx)?,
            Slave::Address(_) => match byte == regs.i2coa as u8 {
                true => {
                    self.tenbit = true;
                    self.matched(false, time, regs, cx)?;
                }
                false => self.slave = Slave::Idle,
            },
            Slave::Receiving if self.unread => self.slave_stall(time, Stall::RxFull, cx),
            Slave::Receiving => {
                self.deliver(byte, regs, cx);
                let nack = regs.ctl1(ctl1::UCTXNACK);
                self.nacked = nack;
                self.slave_sda(time, !nack, cx);
            }
            Slave::Transmitting => self.slave_sda(time, false, cx),
        }
        Ok(())
    }

    /// The first byte of an address, `byte`, at `time`.
    fn address(
        &mut self,
        byte: u8,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let read = byte & 1 != 0;
        let general = byte == 0 && regs.i2coa & UCGCEN != 0;
        let own = if *regs.ctl0 & ctl0::UCA10 == 0 {
            u16::from(byte >> 1) == regs.i2coa & 0x7F
        } else if byte & 0xF8 == 0xF0 && u16::from(byte >> 1 & 3) == regs.i2coa >> 8 & 3 {
            if !read {
                self.slave = Slave::Address(2);
                self.slave_sda(time, true, cx);
                return Ok(());
            }
            self.tenbit
        } else {
            false
        };
        if own {
            return self.matched(read, time, regs, cx);
        }
        if general {
            *regs.stat |= stat::UCGC;
            return self.matched(false, time, regs, cx);
        }
        self.slave = Slave::Idle;
        Ok(())
    }

    /// The slave's address came at `time`, for it to transmit or to
    /// receive.
    fn matched(
        &mut self,
        transmit: bool,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.set_stat(stat::UCSTTIFG, time, regs);
        self.stt_unsettled = false;
        if transmit {
            *regs.ctl1 |= ctl1::UCTR;
            self.set_tx(cx);
            self.pending = false;
            self.slave = Slave::Transmitting;
            self.slave_stall(time, Stall::Addressed, cx);
        } else {
            *regs.ctl1 &= !ctl1::UCTR;
            self.slave = Slave::Receiving;
            self.slave_sda(time, true, cx);
        }
        Ok(())
    }

    /// The fall of SCL after the acknowledge.
    fn end_of_acknowledge(&mut self, time: Time, regs: &mut Registers, cx: &mut BusCx) {
        match self.slave {
            Slave::Address(_) => self.slave_sda(time, false, cx),
            Slave::Receiving => {
                self.slave_sda(time, false, cx);
                if std::mem::take(&mut self.nacked) {
                    *regs.ctl1 &= !ctl1::UCTXNACK;
                    self.slave = Slave::Idle;
                }
            }
            Slave::Transmitting if std::mem::take(&mut self.first) => {
                let pull = self.out_bit(0);
                self.slave_sda(time, pull, cx);
            }
            Slave::Transmitting if !self.acked => {
                self.slave = Slave::Idle;
                self.slave_sda(time, false, cx);
            }
            Slave::Transmitting if self.pending => {
                self.load(regs, cx);
                let pull = self.out_bit(0);
                self.slave_sda(time, pull, cx);
            }
            Slave::Transmitting => self.slave_stall(time, Stall::TxEmpty, cx),
            Slave::Idle => {}
        }
    }

    /// Move the character in UCBxTXBUF to the slave's shift register,
    /// which sets UCBxTXIFG.
    fn load(&mut self, regs: &Registers, cx: &mut BusCx) {
        (self.out, self.pending) = (regs.txbuf, false);
        self.set_tx(cx);
    }

    /// Put a character in UCBxRXBUF, which sets UCBxRXIFG.
    fn deliver(&mut self, byte: u8, regs: &mut Registers, cx: &mut BusCx) {
        *regs.rxbuf = byte;
        self.unread = true;
        flag(cx, self.flags.0, true);
    }

    // ---- master ----

    /// Do the master's step at `time`.
    fn step_master(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let master = self.master.as_mut().expect("a master has a step");
        let (_, act) = master.symbol.steps()[master.step];
        master.reference = time;
        master.step += 1;
        match act {
            Act::Sda(pull) => {
                if master.symbol == Symbol::Start && !self.bus.iter().all(|&high| high) {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a START while SCL or SDA is held low",
                    });
                }
                self.pull[Line::Sda as usize] = pull;
                let start = matches!(master.symbol, Symbol::Start | Symbol::Restart) && pull;
                if start && master.plan.is_empty() {
                    master.transmitter = regs.ctl1(ctl1::UCTR);
                    master.plan = plan(regs);
                    if master.transmitter {
                        (self.pending, self.tx_set) = (false, cx.time());
                        flag(cx, self.flags.1, true);
                    }
                }
            }
            Act::Pull => self.pull[Line::Scl as usize] = true,
            Act::Rise => {
                master.rising = true;
                self.pull[Line::Scl as usize] = false;
                return Ok(());
            }
        }
        let master = self.master.as_ref().expect("a master has a step");
        if master.step == master.symbol.steps().len() {
            self.symbol_done(time, regs, cx)?;
        }
        Ok(())
    }

    /// SCL turned high at `time`, after the master let it go: the high half
    /// counts from now, and a bit is taken.
    fn master_rose(&mut self, time: Time, regs: &mut Registers) -> Result<(), PeripheralFault> {
        let sda = self.bus[Line::Sda as usize];
        let master = self.master.as_mut().expect("a master is rising");
        (master.rising, master.reference) = (false, time);
        let Symbol::Bit(level) = master.symbol else { return Ok(()) };
        match (master.kind, master.bits, level) {
            (Kind::Receive, 0..8, _) => master.byte = master.byte << 1 | u8::from(sda),
            (Kind::Receive, _, _) => {}
            (_, 8, _) => master.ack = !sda,
            (_, _, Some(true)) if !sda => return self.lost(regs),
            _ => {}
        }
        Ok(())
    }

    /// Another device pulled SCL low at `time` while the master had let it
    /// go: in the high half the low half starts now.
    fn synchronise(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let master = self.master.as_mut().expect("a master is synchronising");
        if master.rising || master.stall.is_some() || master.step == 0 {
            return Ok(());
        }
        match master.symbol.steps()[master.step] {
            (Delay::High, Act::Pull) => self.step_master(time, regs, cx),
            (Delay::High, Act::Sda(_)) => Err(PeripheralFault::Unmodelled {
                what: "another device pulling SCL low while the master makes a repeated START \
                       or a STOP",
            }),
            _ => Ok(()),
        }
    }

    /// The master lost arbitration.
    fn lost(&mut self, regs: &mut Registers) -> Result<(), PeripheralFault> {
        if !regs.multi() {
            return Err(PeripheralFault::Undefined {
                what: "a master that loses arbitration with UCMM clear, which SLAU144K section \
                       17.4.1 says has no other master",
            });
        }
        *regs.stat |= stat::UCALIFG;
        *regs.ctl0 &= !ctl0::UCMST;
        self.master = None;
        self.pull = [false; 2];
        Ok(())
    }

    /// The master finished its symbol at `time`.
    fn symbol_done(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let master = self.master.as_mut().expect("a master finished a symbol");
        match master.symbol {
            Symbol::Start | Symbol::Restart => {
                if master.symbol == Symbol::Restart {
                    self.check_restart(time, regs, cx);
                }
                self.next_planned(time, regs, cx)
            }
            Symbol::Stop => {
                self.master = None;
                *regs.ctl1 &= !ctl1::UCTXSTP;
                Ok(())
            }
            Symbol::Bit(_) => {
                master.bits += 1;
                match (master.kind, master.bits) {
                    (Kind::Receive, 8) => self.receive_decision(time, regs),
                    (_, 9) => self.byte_done(time, regs, cx),
                    _ => {
                        let symbol = master.bit();
                        master.next(symbol, time);
                        Ok(())
                    }
                }
            }
        }
    }

    /// Report a repeated START made at `time` with an SCL that SLAZ440K
    /// USCI35 says can violate its setup and hold times.
    fn check_restart(&self, time: Time, regs: &Registers, cx: &mut BusCx) {
        let (Some(clock), Some(pin)) = (self.clock, self.signals[Line::Scl as usize].pin) else {
            return;
        };
        let hz = clock.hz / u64::from(regs.br.max(1));
        if hz > USCI35_HZ.0 && hz <= USCI35_HZ.1 {
            let by = "a USCI's repeated START, with SCL above 50 kHz (SLAZ440K USCI35)";
            cx.report(Finding::setup_time(pin.net, time, by));
        }
    }

    /// Start the master's next byte of `kind`, `byte`, at `time`.
    fn begin(&mut self, kind: Kind, byte: u8, time: Time) {
        let master = self.master.as_mut().expect("a master begins a byte");
        (master.kind, master.byte, master.bits, master.ack) = (kind, byte, 0, false);
        master.ack_late = false;
        let symbol = master.bit();
        master.next(symbol, time);
    }

    /// Go on with what remains of the address.
    fn next_planned(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let master = self.master.as_mut().expect("a master is addressing");
        match master.plan.pop_front() {
            Some(Planned::Address(byte)) => self.begin(Kind::Address, byte, time),
            Some(Planned::Restart) => master.next(Symbol::Restart, time),
            None => {
                *regs.ctl1 &= !ctl1::UCTXSTT;
                return match master.transmitter {
                    true => self.transmit_next(time, regs, cx),
                    false => {
                        self.begin(Kind::Receive, 0, time);
                        Ok(())
                    }
                };
            }
        }
        Ok(())
    }

    /// The master took the last bit of a character at `time`: it answers
    /// with a NACK if UCTXSTP or UCTXSTT is set, once UCBxRXBUF has been
    /// read.
    fn receive_decision(&mut self, time: Time, regs: &Registers) -> Result<(), PeripheralFault> {
        let unread = self.unread;
        let master = self.master.as_mut().expect("a master is receiving");
        if unread {
            master.stall = Some(Stall::RxFull);
            return Ok(());
        }
        master.ack = !regs.ctl1(ctl1::UCTXSTP | ctl1::UCTXSTT);
        let symbol = master.bit();
        master.next(symbol, time);
        Ok(())
    }

    /// The acknowledge of the master's byte ended at `time`.
    fn byte_done(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let master = self.master.as_mut().expect("a master finished a byte");
        match master.kind {
            Kind::Address | Kind::Transmit if !master.ack => self.nack(time, regs, cx),
            Kind::Address => self.next_planned(time, regs, cx),
            Kind::Transmit => self.transmit_next(time, regs, cx),
            Kind::Receive => {
                let (byte, ack) = (master.byte, master.ack);
                self.deliver(byte, regs, cx);
                match ack {
                    true => self.begin(Kind::Receive, 0, time),
                    false => self.end(time, regs),
                }
                Ok(())
            }
        }
    }

    /// The slave answered with a NACK: UCNACKIFG, and SCL held low until
    /// UCTXSTP or UCTXSTT.
    fn nack(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let restart = regs.ctl1(ctl1::UCTXSTT) && !regs.ctl1(ctl1::UCTXSTP);
        let master = self.master.as_mut().expect("a master was answered");
        let address = master.kind == Kind::Address;
        master.nacked_10_bit = address && master.plan.front() == Some(&Planned::Restart);
        let transmitter = master.transmitter;
        self.set_stat(stat::UCNACKIFG, time, regs);
        *regs.ctl1 &= !ctl1::UCTXSTT;
        self.pending = false;
        let tx = self.flags.1;
        match (restart && transmitter, address) {
            (false, _) => {
                self.usci29(0, true, time, regs, cx)?;
                flag(cx, tx, false);
            }
            // SLAZ440K USCI25: "TXIFG is not reset after a NACK is received
            // if the master is configured to send a restart".
            (true, false) => {}
            // SLAU144K says the NACK of the address clears it, and USCI25,
            // with UCTXSTT still set from the START, that it does not.
            (true, true) => {
                let shared = cx.shared_mut::<Shared>();
                if shared.sfr[IE2] & tx != 0 {
                    return Err(PeripheralFault::Undefined {
                        what: "UCBxTXIE set at a NACK of the address, which SLAU144K says \
                               clears UCBxTXIFG and SLAZ440K USCI25 says does not",
                    });
                }
                shared.undefined[IFG2] |= tx;
            }
        }
        let master = self.master.as_mut().expect("a master was answered");
        master.stall = Some(Stall::Nacked);
        master.reference = time;
        if regs.ctl1(ctl1::UCTXSTP) {
            self.end(time, regs);
        }
        Ok(())
    }

    /// A STOP if UCTXSTP is set, or else a repeated START.
    fn end(&mut self, time: Time, regs: &Registers) {
        let master = self.master.as_mut().expect("a master ends");
        match regs.ctl1(ctl1::UCTXSTP) {
            true => master.next(Symbol::Stop, time),
            false => {
                master.plan.clear();
                master.next(Symbol::Restart, time);
            }
        }
    }

    /// After an acknowledge, the transmitter's next: a STOP, a repeated
    /// START, the character in UCBxTXBUF, or a wait for it.
    fn transmit_next(
        &mut self,
        time: Time,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if regs.ctl1(ctl1::UCTXSTP | ctl1::UCTXSTT) {
            self.end(time, regs);
        } else if self.pending {
            self.pending = false;
            self.set_tx(cx);
            self.begin(Kind::Transmit, regs.txbuf, time);
        } else {
            let master = self.master.as_mut().expect("a master transmits");
            (master.stall, master.reference) = (Some(Stall::TxEmpty), time);
            if master.ack_late {
                return Err(PeripheralFault::Undefined {
                    what: "a multi-master transmitter waiting for UCBxTXBUF after its slave held \
                           SCL low through the acknowledge and turned its NACK into an ACK, \
                           which SLAZ440K USCI20 says can upset the bus",
                });
            }
        }
        Ok(())
    }

    /// Go on after the master waited for the CPU, at `cx`'s time.
    fn resume_master(
        &mut self,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let Some(master) = self.master.as_ref() else { return Ok(()) };
        let ending = regs.ctl1(ctl1::UCTXSTP | ctl1::UCTXSTT);
        match master.stall {
            Some(Stall::TxEmpty) if ending || self.pending => self.transmit_next(now, regs, cx),
            Some(Stall::Nacked) if master.nacked_10_bit && !regs.ctl1(ctl1::UCTXSTP) && ending => {
                Err(PeripheralFault::Undefined {
                    what: "a repeated START after a NACK of a 10-bit receiver's second address \
                           byte, after which SLAZ440K USCI22 says the master may receive \
                           without sending it",
                })
            }
            Some(Stall::Nacked) if ending => {
                self.end(now, regs);
                Ok(())
            }
            Some(Stall::RxFull) if ending => Err(PeripheralFault::Unmodelled {
                what: "UCTXSTP or UCTXSTT set while an I2C master receiver waits for UCBxRXBUF \
                       to be read",
            }),
            Some(Stall::RxFull) if !self.unread => self.receive_decision(now, regs),
            _ => Ok(()),
        }
    }

    // ---- the CPU ----

    /// A write of UCBxCTL1 that changed `old`'s UCTR, UCTXNACK, UCTXSTP or
    /// UCTXSTT.
    pub fn write_ctl1(
        &mut self,
        old: u8,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let new = *regs.ctl1;
        let cleared = old & !new;
        if cleared & (ctl1::UCTXSTT | ctl1::UCTXSTP) != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a clear of UCTXSTT or UCTXSTP by software, which the I2C module clears",
            });
        }
        let set = new & !old;
        if !regs.master() {
            if (old ^ new) & ctl1::UCTR != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "a change of UCTR in I2C slave mode, which the module sets and clears",
                });
            }
            if set & ctl1::UCTXNACK != 0 && self.stall == Some(Stall::RxFull) {
                let byte = self.byte;
                self.deliver(byte, regs, cx);
                self.nacked = true;
                self.slave_resume(false, cx);
            }
            return Ok(());
        }
        if set & ctl1::UCTXSTT != 0 && old & ctl1::UCTXSTP != 0 {
            return Err(PeripheralFault::Undefined {
                what: "UCTXSTT set before the last UCTXSTP was made, which SLAU144K section \
                       17.3.4.2.2 says might affect that transfer",
            });
        }
        if set & ctl1::UCTXSTT != 0 && self.master.is_none() && self.busy {
            return Err(usci26());
        }
        if set & ctl1::UCTXSTT != 0 && self.master.is_none() {
            self.master = Some(Master::new(Symbol::Start, cx.time()));
            return Ok(());
        }
        if set & ctl1::UCTXSTP != 0 && self.master.is_none() && new & ctl1::UCTXSTT == 0 {
            return Err(PeripheralFault::Undefined {
                what: "UCTXSTP set while the I2C master makes no transfer",
            });
        }
        self.resume_master(regs, cx)
    }

    /// A write to UCBxTXBUF, which clears UCBxTXIFG, or moves the character
    /// to the shift register of a slave that waits for it.
    pub fn write_txbuf(
        &mut self,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.pending {
            cx.report(Finding::busy(cx.time(), "a USCI's I2C transmitter"));
        }
        self.pending = true;
        flag(cx, self.flags.1, false);
        match self.stall {
            Some(Stall::Addressed) => {
                self.load(regs, cx);
                self.first = true;
                if *regs.stat & stat::UCSTTIFG != 0 {
                    if regs.i2cie & UCSTTIE != 0 {
                        return Err(unsettled_stt());
                    }
                    self.stt_unsettled = true;
                }
                self.slave_resume(true, cx);
                Ok(())
            }
            Some(Stall::TxEmpty) => {
                self.load(regs, cx);
                let pull = self.out_bit(0);
                self.slave_resume(pull, cx);
                Ok(())
            }
            _ => self.resume_master(regs, cx),
        }
    }

    /// A read of UCBxRXBUF, which clears UCBxRXIFG, and lets a character
    /// that waits for it go on. Whether the module has to work again.
    pub fn read_rxbuf(
        &mut self,
        regs: &mut Registers,
        cx: &mut BusCx,
    ) -> Result<(u8, bool), PeripheralFault> {
        let receiving = match &self.master {
            Some(master) => master.kind == Kind::Receive,
            None => self.slave == Slave::Receiving,
        };
        let seventh = self.count == 6 && !self.rose || self.count == 7 && self.rose;
        if self.unread && receiving && seventh {
            return Err(PeripheralFault::Undefined {
                what: "a read of UCBxRXBUF during the 7th bit of the next character, which \
                       SLAZ440K USCI30 says can upset the bus",
            });
        }
        let value = *regs.rxbuf;
        self.unread = false;
        flag(cx, self.flags.0, false);
        if self.stall == Some(Stall::RxFull) {
            let byte = self.byte;
            self.deliver(byte, regs, cx);
            let nack = regs.ctl1(ctl1::UCTXNACK);
            self.nacked = nack;
            self.slave_resume(!nack, cx);
            return Ok((value, true));
        }
        let waiting = self.master.as_ref().is_some_and(|m| m.stall == Some(Stall::RxFull));
        self.resume_master(regs, cx)?;
        Ok((value, waiting))
    }
}

/// Set or clear `mask` in IFG2, which gives it a value.
fn flag(cx: &mut BusCx, mask: u8, set: bool) {
    let shared = cx.shared_mut::<Shared>();
    shared.undefined[IFG2] &= !mask;
    match set {
        true => shared.sfr[IFG2] |= mask,
        false => shared.sfr[IFG2] &= !mask,
    }
}

/// The fault of UCTXSTT while another device has the bus. SLAZ440K USCI26
/// and USCI34.
fn usci26() -> PeripheralFault {
    PeripheralFault::Undefined {
        what: "a START that waits for another device to free the bus, which SLAZ440K USCI26 \
               says may come sooner after its STOP than tBUF, and USCI34 may lose UCBxTXBUF in",
    }
}

/// The fault of an interrupt from UCSTTIFG while it holds no defined value.
pub fn unsettled_stt() -> PeripheralFault {
    PeripheralFault::Unmodelled {
        what: "UCSTTIE with UCSTTIFG set after a slave transmitter acknowledged its address, \
               which SLAU144K section 17.3.4.1.1 clears there and figure 17-9 at the STOP",
    }
}

/// The address bytes a master sends, as UCBxI2CSA, UCSLA10 and UCTR give
/// them: a 10-bit receiver's with a repeated START. Sections 17.3.3 and
/// 17.3.4.2.3.
fn plan(regs: &Registers) -> VecDeque<Planned> {
    let read = u8::from(!regs.ctl1(ctl1::UCTR));
    let address = regs.i2csa & 0x3FF;
    if *regs.ctl0 & ctl0::UCSLA10 == 0 {
        return VecDeque::from([Planned::Address((address as u8 & 0x7F) << 1 | read)]);
    }
    let first = 0xF0 | (address >> 7) as u8 & 0x06;
    let mut plan = VecDeque::from([Planned::Address(first), Planned::Address(address as u8)]);
    if read == 1 {
        plan.extend([Planned::Restart, Planned::Address(first | 1)]);
    }
    plan
}

#[cfg(test)]
mod tests;
