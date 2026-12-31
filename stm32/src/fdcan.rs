//! FDCAN1, the CAN controller of the STM32U5: RM0456 rev 7 chapter 70.
//!
//! It takes part in the traffic of a CAN bus with the classic frames of CAN 2.0
//! and, with FDOE, those of CAN FD. The bits on the bus are
//! [`microsim_proto::can`]'s, on the kernel clock that FDCAN1SEL in RCC_CCIPR1
//! selects, divided by FDCAN_CKDIV. The firmware programs the bit timing, the
//! filters and the modes with INIT and CCE set in FDCAN_CCCR. Once it clears
//! INIT, the controller waits for 11 recessive bits and takes part.
//!
//! The message RAM at 0x4000_AC00 has the filters, the two Rx FIFOs, the Tx
//! event FIFO and the three Tx buffers, a FIFO or a queue. It powers up with
//! nothing known in it, so that a read of a word that was never written is a
//! finding, by the controller too. PWR_CR2's PRAMPDS has it lose what it holds
//! in Stop mode.
//!
//! The controller has bus monitoring, restricted operation, both loop-back
//! modes, no automatic retransmission with DAR, the transmit pause, the clock
//! stop request, the timestamp and timeout counters, and both interrupt lines.
//!
//! Where the manual leaves something open or contradicts itself, the model
//! has:
//!
//! - INIT takes effect at once, though "there can be a delay until the value
//!   written to INIT can be read back" (section 70.4.6).
//! - TXP, PXHD and NISO need INIT and CCE to change, as the other settings do.
//! - A bit time of up to 385 time quanta, the valid values of its segments,
//!   where section 70.4.7 has "the range of 4 to 81" too. One of 3 is a fault.
//! - Without the enable of a buffer in FDCAN_TXBTIE or FDCAN_TXBCIE, its
//!   transmission does not set TC, nor its cancellation TCF.
//! - A frame that overwrites the oldest in a full Rx FIFO does not set RFnL.
//! - A frame that ended in an error leaves what arrived of it in the element at
//!   the put index, but does not set HPM.
//! - The bytes that a frame lacks in the last word of its data are 0.
//! - A frame of CAN FD has up to 64 bytes, as its element in the message RAM
//!   has, where section 70.3.4 has those after the eighth sent as 0xCC and
//!   discarded as they arrive.
//! - A Tx buffer with RTR sends a classic remote frame, by note 2 of table 724.
//!   Section 70.3.4 speaks of remote frames of CAN FD, which there are none of.
//! - A frame without a bit rate switch has no data phase: no transceiver delay
//!   compensation, and its errors in LEC.
//! - The protocol exception and the errors of a frame that has switched its
//!   rate are PXE and DLEC with PED, wherever in the frame the latter are.
//! - A write of a byte or a half-word to the message RAM fills its word with
//!   copies, as section 2.1.12 has it for the registers on an APB.
//! - The wrap-around of a timestamp from TIM3 does not set TSW, and enabling
//!   its interrupt is a fault. Section 70.4.8 has a wrap-around for "the
//!   timestamp counter value", and does not say whether that is TIM3's too.
//! - A level that TX in FDCAN_TEST puts on the pin is there at once, though
//!   "there can be a delay of several APB clock periods" (section 70.4.4).
//! - In a queue, a standard identifier goes before an extended one that starts
//!   with the same 11 bits, as it would on the bus.
// TODO: measure these on hardware, and what else no document says: what TEC,
// REC and EP read during bus off, whether its recovery sets PEA, whether a
// queue that gets empty sets TFE, what ESI has in the Tx event of a classic
// frame, or with ESI set in the Tx buffer, how the delay that TDCV has is
// rounded, and what a write of a byte to the message RAM does.
//!
//! Not modelled, and a fault: the timestamp and timeout counters over a frame
//! that switches its bit rate, with bits of two lengths, edge filtering (EFBI),
//! which has the erratum of ES0587 rev 6 section 2.19.1, the sample point on
//! the pin (TX at 01 in FDCAN_TEST), a transmission in restricted operation
//! mode, on which sections 70.3.4 and 70.4.6 disagree, a change of the
//! loop-back mode while INIT is clear, Stop mode then, and accesses to the
//! registers that are not of a word. The model never misses the message RAM, so
//! MRAF, WDI and ARA are never set. An access to a reserved address is a fault.

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::can::{
    BitTiming, Compensation, Connection, Counters, CrcField, ErrorKind, Flexible, Pins,
};

use crate::apb::Word;
use crate::clocks::{Apb, apb_of};
use crate::gate::{Gate, Hold, Kernel};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared, timer,
};

mod bus;
mod memory;
mod receive;
mod time;
mod transmit;

use memory::Memory;
use receive::Fifo;
use time::Time;
use transmit::Transmit;

pub mod reg {
    pub const CREL: u32 = 0x000;
    pub const ENDN: u32 = 0x004;
    pub const DBTP: u32 = 0x00C;
    pub const TEST: u32 = 0x010;
    pub const RWD: u32 = 0x014;
    pub const CCCR: u32 = 0x018;
    pub const NBTP: u32 = 0x01C;
    pub const TSCC: u32 = 0x020;
    pub const TSCV: u32 = 0x024;
    pub const TOCC: u32 = 0x028;
    pub const TOCV: u32 = 0x02C;
    pub const ECR: u32 = 0x040;
    pub const PSR: u32 = 0x044;
    pub const TDCR: u32 = 0x048;
    pub const IR: u32 = 0x050;
    pub const IE: u32 = 0x054;
    pub const ILS: u32 = 0x058;
    pub const ILE: u32 = 0x05C;
    pub const RXGFC: u32 = 0x080;
    pub const XIDAM: u32 = 0x084;
    pub const HPMS: u32 = 0x088;
    pub const RXF0S: u32 = 0x090;
    pub const RXF0A: u32 = 0x094;
    pub const RXF1S: u32 = 0x098;
    pub const RXF1A: u32 = 0x09C;
    pub const TXBC: u32 = 0x0C0;
    pub const TXFQS: u32 = 0x0C4;
    pub const TXBRP: u32 = 0x0C8;
    pub const TXBAR: u32 = 0x0CC;
    pub const TXBCR: u32 = 0x0D0;
    pub const TXBTO: u32 = 0x0D4;
    pub const TXBCF: u32 = 0x0D8;
    pub const TXBTIE: u32 = 0x0DC;
    pub const TXBCIE: u32 = 0x0E0;
    pub const TXEFS: u32 = 0x0E4;
    pub const TXEFA: u32 = 0x0E8;
    pub const CKDIV: u32 = 0x100;
}

// FDCAN_CCCR, section 70.4.6.
pub const INIT: u32 = 1 << 0;
pub const CCE: u32 = 1 << 1;
pub const ASM: u32 = 1 << 2;
pub const CSA: u32 = 1 << 3;
pub const CSR: u32 = 1 << 4;
pub const MON: u32 = 1 << 5;
pub const DAR: u32 = 1 << 6;
pub const TEST: u32 = 1 << 7;
pub const FDOE: u32 = 1 << 8;
pub const BRSE: u32 = 1 << 9;
pub const PXHD: u32 = 1 << 12;
pub const EFBI: u32 = 1 << 13;
pub const TXP: u32 = 1 << 14;
pub const NISO: u32 = 1 << 15;
/// What takes both INIT and CCE to change.
const SETTINGS: u32 = DAR | FDOE | BRSE | PXHD | EFBI | TXP | NISO;
/// What takes them to be set, but not to be cleared.
const MODES: u32 = ASM | MON | TEST;

// FDCAN_TEST, section 70.4.4.
pub const LBCK: u32 = 1 << 4;
const TX: u32 = 0b11 << 5;
const TX_SAMPLES: u32 = 0b01 << 5;
const TX_DOMINANT: u32 = 0b10 << 5;
pub const RX: u32 = 1 << 7;

// FDCAN_NBTP, section 70.4.7.
const NTSEG2: u32 = 0x7F;
const NTSEG1: u32 = 0xFF << 8;
const NBRP: u32 = 0x1FF << 16;
const NSJW: u32 = 0x7F << 25;

// FDCAN_DBTP, section 70.4.3.
const DSJW: u32 = 0xF;
const DTSEG2: u32 = 0xF << 4;
const DTSEG1: u32 = 0x1F << 8;
const DBRP: u32 = 0x1F << 16;
pub const TDC: u32 = 1 << 23;

// FDCAN_TDCR, section 70.4.14.
const TDCF: u32 = 0x7F;
const TDCO: u32 = 0x7F << 8;
/// "the maximum value (127 × mtq)" of their sum (section 70.3.4).
const MOST: u32 = 127;

// FDCAN_TSCC and FDCAN_TOCC, sections 70.4.8 and 70.4.10.
pub const TSS: u32 = 0b11;
const TSS_INTERNAL: u32 = 0b01;
const TSS_EXTERNAL: u32 = 0b10;
const TCP: u32 = 0xF << 16;
pub const ETOC: u32 = 1 << 0;
const TOS: u32 = 0b11 << 1;
const TOP: u32 = 0xFFFF << 16;

// FDCAN_IR, section 70.4.15. FDCAN_IE has the bits at the same places.
pub const RF0N: u32 = 1 << 0;
pub const RF0F: u32 = 1 << 1;
pub const RF0L: u32 = 1 << 2;
pub const RF1L: u32 = 1 << 5;
pub const HPM: u32 = 1 << 6;
pub const TC: u32 = 1 << 7;
pub const TCF: u32 = 1 << 8;
pub const TFE: u32 = 1 << 9;
pub const TEFN: u32 = 1 << 10;
pub const TEFF: u32 = 1 << 11;
pub const TEFL: u32 = 1 << 12;
pub const TSW: u32 = 1 << 13;
pub const TOO: u32 = 1 << 15;
pub const ELO: u32 = 1 << 16;
pub const EP: u32 = 1 << 17;
pub const EW: u32 = 1 << 18;
pub const BO: u32 = 1 << 19;
pub const PEA: u32 = 1 << 21;
pub const PED: u32 = 1 << 22;
const FLAGS: u32 = 0xFF_FFFF;

/// The flags of each group of FDCAN_ILS, from RXFIFO0 to PERR (section
/// 70.4.17).
const GROUPS: [u32; 7] =
    [0b111, 0b111 << 3, 0b111 << 6, 0b1111 << 9, 0b111 << 13, 0b11 << 16, 0b11_1111 << 18];

// FDCAN_RXGFC, section 70.4.19.
const RRFE: u32 = 1 << 0;
const RRFS: u32 = 1 << 1;
const ANFE: u32 = 0b11 << 2;
const ANFS: u32 = 0b11 << 4;
const F1OM: u32 = 1 << 8;
const F0OM: u32 = 1 << 9;
const LSS: u32 = 0x1F << 16;
const LSE: u32 = 0xF << 24;

/// TFQM in FDCAN_TXBC, section 70.4.26.
pub const TFQM: u32 = 1 << 24;

/// The bits of the registers that have one for each Tx buffer.
const BUFFERS: u32 = 0b111;

// The values of ACT in FDCAN_PSR, section 70.4.13.
const SYNCHRONIZING: u32 = 0;
const IDLE: u32 = 1;
const RECEIVER: u32 = 2;
const TRANSMITTER: u32 = 3;

// The bits of FDCAN_PSR on the last frame of CAN FD (section 70.4.13).
pub const RESI: u32 = 1 << 11;
pub const RBRS: u32 = 1 << 12;
pub const REDL: u32 = 1 << 13;
pub const PXE: u32 = 1 << 14;

// The values of LEC and DLEC.
const BIT0: u32 = 5;
const NO_CHANGE: u32 = 7;

/// The error count from which EW is set.
const WARNING: u16 = 96;

const CREL: u32 = 0x3214_1218;
const ENDN: u32 = 0x8765_4321;

/// Where the message RAM is (table 6), and the last address of its block.
const RAM: u32 = 0x4000_AC00;
const RAM_LAST: u32 = 0x4000_AFFF;

/// The signals of the model.
pub const SIGNALS: &[(&str, Direction)] = &[("TX", Direction::Out), ("RX", Direction::In)];

/// A register that keeps what is written to it.
struct Stored {
    offset: u32,
    bits: u32,
    reset: u32,
    /// It "is only writable if" INIT and CCE are set.
    protected: bool,
}

const fn stored(offset: u32, bits: u32, reset: u32, protected: bool) -> Stored {
    Stored { offset, bits, reset, protected }
}

const STORED: &[Stored] = &[
    stored(reg::DBTP, TDC | DBRP | DTSEG1 | DTSEG2 | DSJW, 0x0A33, true),
    stored(reg::RWD, 0xFF, 0, true),
    stored(reg::NBTP, NSJW | NBRP | NTSEG1 | NTSEG2, 0x0600_0A03, true),
    stored(reg::TSCC, TCP | TSS, 0, true),
    stored(reg::TOCC, TOP | TOS | ETOC, 0xFFFF_0000, true),
    stored(reg::TDCR, TDCO | TDCF, 0, true),
    stored(reg::IE, FLAGS, 0, false),
    stored(reg::ILS, 0x7F, 0, false),
    stored(reg::ILE, 0b11, 0, false),
    stored(reg::RXGFC, LSE | LSS | F0OM | F1OM | ANFS | ANFE | RRFS | RRFE, 0, true),
    stored(reg::XIDAM, 0x1FFF_FFFF, 0x1FFF_FFFF, true),
    stored(reg::TXBC, TFQM, 0, true),
    stored(reg::TXBTIE, BUFFERS, 0, false),
    stored(reg::TXBCIE, BUFFERS, 0, false),
    stored(reg::CKDIV, 0xF, 0, true),
];

/// The registers the model has, for the description's tests.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CREL", offset: reg::CREL, reset: Some(CREL) },
    ModelledRegister { name: "ENDN", offset: reg::ENDN, reset: Some(ENDN) },
    ModelledRegister { name: "DBTP", offset: reg::DBTP, reset: Some(0x0A33) },
    ModelledRegister { name: "TEST", offset: reg::TEST, reset: None },
    ModelledRegister { name: "RWD", offset: reg::RWD, reset: Some(0) },
    ModelledRegister { name: "CCCR", offset: reg::CCCR, reset: Some(INIT) },
    ModelledRegister { name: "NBTP", offset: reg::NBTP, reset: Some(0x0600_0A03) },
    ModelledRegister { name: "TSCC", offset: reg::TSCC, reset: Some(0) },
    ModelledRegister { name: "TSCV", offset: reg::TSCV, reset: Some(0) },
    ModelledRegister { name: "TOCC", offset: reg::TOCC, reset: Some(0xFFFF_0000) },
    ModelledRegister { name: "TOCV", offset: reg::TOCV, reset: Some(0xFFFF) },
    ModelledRegister { name: "ECR", offset: reg::ECR, reset: Some(0) },
    ModelledRegister { name: "PSR", offset: reg::PSR, reset: Some(0x0707) },
    ModelledRegister { name: "TDCR", offset: reg::TDCR, reset: Some(0) },
    ModelledRegister { name: "IR", offset: reg::IR, reset: Some(0) },
    ModelledRegister { name: "IE", offset: reg::IE, reset: Some(0) },
    ModelledRegister { name: "ILS", offset: reg::ILS, reset: Some(0) },
    ModelledRegister { name: "ILE", offset: reg::ILE, reset: Some(0) },
    ModelledRegister { name: "RXGFC", offset: reg::RXGFC, reset: Some(0) },
    ModelledRegister { name: "XIDAM", offset: reg::XIDAM, reset: Some(0x1FFF_FFFF) },
    ModelledRegister { name: "HPMS", offset: reg::HPMS, reset: Some(0) },
    ModelledRegister { name: "RXF0S", offset: reg::RXF0S, reset: Some(0) },
    ModelledRegister { name: "RXF0A", offset: reg::RXF0A, reset: Some(0) },
    ModelledRegister { name: "RXF1S", offset: reg::RXF1S, reset: Some(0) },
    ModelledRegister { name: "RXF1A", offset: reg::RXF1A, reset: Some(0) },
    ModelledRegister { name: "TXBC", offset: reg::TXBC, reset: Some(0) },
    ModelledRegister { name: "TXFQS", offset: reg::TXFQS, reset: Some(3) },
    ModelledRegister { name: "TXBRP", offset: reg::TXBRP, reset: Some(0) },
    ModelledRegister { name: "TXBAR", offset: reg::TXBAR, reset: Some(0) },
    ModelledRegister { name: "TXBCR", offset: reg::TXBCR, reset: Some(0) },
    ModelledRegister { name: "TXBTO", offset: reg::TXBTO, reset: Some(0) },
    ModelledRegister { name: "TXBCF", offset: reg::TXBCF, reset: Some(0) },
    ModelledRegister { name: "TXBTIE", offset: reg::TXBTIE, reset: Some(0) },
    ModelledRegister { name: "TXBCIE", offset: reg::TXBCIE, reset: Some(0) },
    ModelledRegister { name: "TXEFS", offset: reg::TXEFS, reset: Some(0) },
    ModelledRegister { name: "TXEFA", offset: reg::TXEFA, reset: Some(0) },
    ModelledRegister { name: "CKDIV", offset: reg::CKDIV, reset: Some(0) },
];

const RESERVED: &str = "setting a reserved bit in an FDCAN register";

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The value of `field` in `register`.
fn field(register: u32, field: u32) -> u32 {
    (register & field) >> field.trailing_zeros()
}

/// The registers, and what the controller knows.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// The APB that clocks it.
    apb: Apb,
    /// What the gate was told last.
    told: Hold,
    /// The vectors of IT0 and IT1.
    irqs: [u32; 2],
    connection: Connection,
    rx: NetId,
    /// The address of TIM3_CNT, for timestamps.
    tim3: Option<u32>,
    /// How often it left the bus or went back to it.
    turns: u64,
    stored: [u32; STORED.len()],
    cccr: u32,
    /// FDCAN_TEST without RX.
    test: u32,
    ir: u32,
    counters: Counters,
    /// CEL in FDCAN_ECR.
    logged: u8,
    /// LEC in FDCAN_PSR.
    last_error: u32,
    /// DLEC in FDCAN_PSR.
    last_data_error: u32,
    /// RESI, RBRS, REDL and PXE in FDCAN_PSR.
    last_flexible: u32,
    /// TDCV in FDCAN_PSR.
    compensation: u32,
    /// The frame under way has switched its bit rate, and nothing has ended it.
    is_fast: bool,
    /// ACT in FDCAN_PSR.
    activity: u32,
    hpms: u32,
    received: [Fifo; 2],
    transmit: Transmit,
    events: Fifo,
    time: Time,
    memory: Memory,
}

/// Add an FDCAN.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[it0, it1] = description.interrupts.as_slice() else {
        panic!("an FDCAN has two interrupts")
    };
    let [tx, rx] = ["TX", "RX"].map(|signal| cx.signal(&format!("{name}_{signal}")));
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        apb: apb_of(chip, name).unwrap_or(Apb::One),
        told: Hold::Idle,
        irqs: [it0, it1],
        connection: Connection::new(cx.sim, Pins { tx, rx }, "an FDCAN"),
        rx,
        tim3: chip.peripheral("TIM3").map(|tim3| tim3.base + timer::reg::CNT),
        turns: 0,
        stored: std::array::from_fn(|index| STORED[index].reset),
        cccr: INIT,
        test: 0,
        ir: 0,
        counters: Counters::default(),
        logged: 0,
        last_error: NO_CHANGE,
        last_data_error: NO_CHANGE,
        last_flexible: 0,
        compensation: 0,
        is_fast: false,
        activity: SYNCHRONIZING,
        hpms: 0,
        received: [Fifo::default(); 2],
        transmit: Transmit::default(),
        events: Fifo::default(),
        time: Time::RESET,
        memory: Memory::new(),
    };
    let last = description.base + description.size - 1;
    let id = cx.builder.peripheral(name, description.base, last, Async::new(regs, bus::behaviour));
    cx.builder.claim(id, RAM, RAM_LAST);
}

impl Regs {
    /// A register of [`STORED`].
    fn get(&self, offset: u32) -> u32 {
        let index = STORED.iter().position(|stored| stored.offset == offset);
        self.stored[index.expect("a register that keeps its value")]
    }

    /// Whether it takes part in the traffic, or waits to.
    fn takes_part(&self) -> bool {
        self.cccr & INIT == 0
    }

    /// Whether the protected registers can be written.
    fn is_configurable(&self) -> bool {
        self.cccr & (INIT | CCE) == INIT | CCE
    }

    fn loops_back(&self) -> bool {
        self.test & LBCK != 0
    }

    /// Change something at `cx.cycle`, after what the time until then did.
    fn noting<T>(&mut self, cx: &mut BusCx, change: impl FnOnce(&mut Self, &mut BusCx) -> T) -> T {
        self.memory.follow(cx.shared::<Shared>().u5.pram_losses);
        self.time_settle(cx.cycle);
        let result = change(self, cx);
        self.timeout_follow();
        let what = "stopping the clock of an FDCAN with FDCAN_CCCR's INIT clear";
        let hold = if self.takes_part() { Hold::Unstoppable(what) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
        result
    }

    // ---- the clock ----

    /// What FDCAN_CKDIV divides the kernel clock by (section 70.4.37).
    fn divider(&self) -> u32 {
        (2 * self.get(reg::CKDIV)).max(1)
    }

    fn timing(&self) -> BitTiming {
        let nbtp = self.get(reg::NBTP);
        BitTiming {
            prescaler: self.divider() * (field(nbtp, NBRP) + 1),
            before_sample: field(nbtp, NTSEG1) + 1,
            after_sample: field(nbtp, NTSEG2) + 1,
            jump_width: field(nbtp, NSJW) + 1,
        }
    }

    /// The timing of the data phase (section 70.4.3).
    fn data_timing(&self) -> BitTiming {
        let dbtp = self.get(reg::DBTP);
        BitTiming {
            prescaler: self.divider() * (field(dbtp, DBRP) + 1),
            before_sample: field(dbtp, DTSEG1) + 1,
            after_sample: field(dbtp, DTSEG2) + 1,
            jump_width: field(dbtp, DSJW) + 1,
        }
    }

    fn data_check(&self) -> Result<(), PeripheralFault> {
        let (data, nominal) = (self.data_timing(), self.timing());
        if data.quanta() < 4 {
            return undefined("an FDCAN with a data bit time of less than 4 time quanta");
        }
        if data.prescaler * data.quanta() > nominal.prescaler * nominal.quanta() {
            // "The data phase bit rate must be higher than or equal to the
            // nominal bit rate."
            return undefined("an FDCAN with a data phase slower than the nominal bit rate");
        }
        Ok(())
    }

    /// What the node has for CAN FD, with FDOE (sections 70.3.4 and 70.4.6).
    fn flexible(&self) -> Option<Flexible> {
        let compensation = Compensation {
            quantum: self.divider(),
            offset: field(self.get(reg::TDCR), TDCO),
            least: field(self.get(reg::TDCR), TDCF),
            most: MOST,
        };
        let is_compensated = self.get(reg::DBTP) & TDC != 0;
        (self.cccr & FDOE != 0).then(|| Flexible {
            data: self.data_timing(),
            crc: if self.cccr & NISO != 0 { CrcField::Bosch } else { CrcField::Iso },
            has_exceptions: self.cccr & PXHD == 0,
            compensation: is_compensated.then_some(compensation),
        })
    }

    /// The frame under way switches its bit rate.
    fn data_phase(&mut self) -> Result<(), PeripheralFault> {
        self.is_fast = true;
        self.data_check()?;
        if self.get(reg::TSCC) & TSS == TSS_INTERNAL || self.get(reg::TOCC) & ETOC != 0 {
            // "In CAN FD mode, the internal timestamp counter TCP does not
            // provide a constant time base" (section 70.4.8).
            return refused(
                "the timestamp or timeout counter of an FDCAN over a frame with a bit rate switch",
            );
        }
        let is_compensated = self.activity == TRANSMITTER && self.get(reg::DBTP) & TDC != 0;
        let data = self.data_timing();
        let limit = 6 * data.prescaler * data.quanta();
        if is_compensated && self.compensation * self.divider() >= limit {
            // Section 70.3.4: the sum "has to be lower than 6-bit times in the
            // data phase".
            return undefined("an FDCAN's delay compensation of 6 data bit times or more");
        }
        Ok(())
    }

    // ---- FDCAN_CCCR ----

    fn cccr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(SETTINGS | MODES | CSR | CSA | CCE | INIT) != 0 {
            return refused(RESERVED);
        }
        let old = self.cccr;
        // Section 70.3.4: with CSA set, "A write access to the INIT bit has no
        // effect". CCE "can only be set/cleared while the INIT bit" is set, and
        // "is automatically cleared when the INIT bit is cleared".
        let init = if old & CSA != 0 { INIT } else { value & INIT };
        let cce = if init & old != 0 { value & CCE } else { 0 };
        let is_configurable = self.is_configurable();
        let settings = if is_configurable { value } else { old } & SETTINGS;
        let modes = if is_configurable { value } else { value & old } & MODES;
        let csa = if value & CSR != 0 { old & CSA } else { 0 };
        let new = init | cce | settings | modes | value & CSR | csa;
        if new & EFBI != 0 {
            return refused("edge filtering (FDCAN_CCCR EFBI, ES0587 rev 6 section 2.19.1)");
        }
        if new & TEST == 0 {
            self.test_write(0)?;
        }
        self.cccr = new;
        if new & !old & CCE != 0 {
            self.status_reset();
        }
        match (old & INIT != 0, init != 0) {
            (true, false) => self.start(cx)?,
            (false, true) => self.stop(),
            _ => {}
        }
        if init != 0 {
            self.clock_stop();
        }
        Ok(())
    }

    /// Reset what CCE does as it is set (section 70.3.4).
    fn status_reset(&mut self) {
        self.hpms = 0;
        self.received = [Fifo::default(); 2];
        self.transmit = Transmit::default();
        self.events = Fifo::default();
        self.time.timeout_preset(self.get(reg::TOCC));
    }

    /// INIT is cleared: the controller goes on the bus.
    fn start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let timing = self.timing();
        if timing.quanta() < 4 {
            return undefined("an FDCAN with a bit time of less than 4 time quanta (FDCAN_NBTP)");
        }
        if self.cccr & (FDOE | BRSE) == FDOE | BRSE {
            self.data_check()?;
        }
        let clocks = &cx.shared::<Shared>().clocks;
        let pclk = clocks.hclk() / clocks.divider(self.apb);
        if cx.clock.hz() > pclk * u64::from(self.divider()) {
            // Section 70.3.3: "fdcan_tq_ck ≤ fdcan_pclk".
            return undefined("an FDCAN with a time quanta clock above its APB clock");
        }
        if self.cccr & ASM != 0 && self.loops_back() {
            return undefined("an FDCAN in restricted operation mode and a loop-back mode");
        }
        if self.get(reg::TOCC) & (ETOC | TOP) == ETOC {
            return undefined("an FDCAN's timeout counter with a period of 0 (FDCAN_TOCC TOP)");
        }
        if self.is_monitoring() {
            // "In bus monitoring mode, the FDCAN_TXBRP register is held in
            // reset state."
            self.transmit.pending = 0;
        }
        let unit = field(self.get(reg::TSCC), TCP) + 1;
        let bit = u64::from(timing.prescaler) * u64::from(timing.quanta());
        self.time.start(cx.cycle, bit * u64::from(unit));
        self.turns += 1;
        Ok(())
    }

    /// INIT is set: the controller leaves the bus at once.
    fn stop(&mut self) {
        self.time.stop();
        self.activity = SYNCHRONIZING;
        self.is_fast = false;
        // "TDCV[6:0] is cleared when the INIT is set" (section 70.3.4).
        self.compensation = 0;
        _ = self.transmission_end(false);
        self.turns += 1;
    }

    /// Acknowledge a request to stop the clocks, if there is one, with the bus
    /// idle or INIT set (section 70.3.4).
    fn clock_stop(&mut self) {
        if self.cccr & CSR != 0 && self.transmit.pending == 0 {
            if self.takes_part() {
                self.cccr |= INIT;
                self.stop();
            }
            self.cccr |= CSA;
        }
    }

    /// Whether it is in bus monitoring mode, which with LBCK is internal
    /// loop-back mode.
    fn is_monitoring(&self) -> bool {
        self.cccr & MON != 0 && !self.loops_back()
    }

    // ---- FDCAN_TEST ----

    fn test_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & TX == TX_SAMPLES {
            return refused("the sample point on the pin FDCAN_TX (FDCAN_TEST TX)");
        }
        if self.takes_part() && (value ^ self.test) & LBCK != 0 {
            return refused("a change of the loop-back mode of an FDCAN with INIT clear");
        }
        self.test = value & (LBCK | TX);
        Ok(())
    }

    /// The bit that TX in FDCAN_TEST puts on the pin, if it does: "10: Dominant
    /// (0) level at pin FDCANx_TX", "11: Recessive (1)" (section 70.4.4).
    fn forced(&self) -> Option<bool> {
        match self.test & TX {
            TX_DOMINANT => Some(false),
            TX => Some(true),
            _ => None,
        }
    }

    /// RX in FDCAN_TEST.
    fn rx_read(&self, cx: &mut BusCx) -> u32 {
        let level = cx.nets.level(self.rx);
        if let Some(finding) = Finding::unclear_input(level, self.rx, cx.time(), "an FDCAN") {
            cx.report(finding);
        }
        if level == Level::High { RX } else { 0 }
    }

    // ---- errors ----

    /// FDCAN_ECR without CEL (section 70.4.12).
    fn ecr(&self) -> u32 {
        let Counters { transmit, receive } = self.counters;
        // During bus off REC counts the recessive sequences.
        let is_passive = receive >= 128 && !self.counters.is_bus_off();
        let rec = if is_passive { 127 } else { u32::from(receive) & 0x7F };
        u32::from(is_passive) << 15 | rec << 8 | u32::from(transmit.min(255))
    }

    fn psr(&self) -> u32 {
        let [warning, passive, off] = self.states().map(u32::from);
        self.compensation << 16
            | self.last_flexible
            | self.last_data_error << 8
            | off << 7
            | warning << 6
            | passive << 5
            | self.activity << 3
            | self.last_error
    }

    /// EW, EP and BO.
    fn states(&self) -> [bool; 3] {
        let Counters { transmit, receive } = self.counters;
        let is_recovering = self.counters.is_bus_off();
        let is_warning = transmit >= WARNING || !is_recovering && u16::from(receive) >= WARNING;
        [is_warning, self.counters.is_passive(), is_recovering]
    }

    /// The error counters have changed.
    fn counted(&mut self, new: Counters) {
        let (old, states) = (self.counters, self.states());
        self.counters = new;
        for ((flag, before), after) in [EW, EP, BO].into_iter().zip(states).zip(self.states()) {
            self.ir |= if after != before { flag } else { 0 };
        }
        if old.is_bus_off() {
            if new.is_bus_off() {
                // "each time a sequence of 11 recessive bits has been
                // monitored, a bit0 error code is written to LEC" (section
                // 70.4.13).
                self.error_code_set(BIT0);
            }
            return;
        }
        if new.transmit > old.transmit || new.receive > old.receive {
            self.error_log();
        }
        if new.is_bus_off() {
            // "If the device enters bus-off, it sets the INIT bit of its own"
            // (the same).
            self.counters.receive = 0;
            self.cccr |= INIT;
            self.stop();
        }
    }

    /// Count an error in CEL (section 70.4.12).
    fn error_log(&mut self) {
        match self.logged.checked_add(1) {
            Some(count) => self.logged = count,
            None => self.ir |= ELO,
        }
    }

    /// A frame is through without an error.
    fn frame_end(&mut self) {
        if std::mem::take(&mut self.is_fast) {
            self.last_data_error = 0;
        } else {
            self.last_error = 0;
        }
    }

    fn error_code_set(&mut self, code: u32) {
        self.last_error = code;
        self.ir |= PEA;
    }

    fn error(&mut self, kind: ErrorKind) {
        let code = match kind {
            ErrorKind::Stuff => 1,
            ErrorKind::Form => 2,
            ErrorKind::Acknowledgement => 3,
            ErrorKind::Bit { recessive: true } => 4,
            ErrorKind::Bit { recessive: false } => BIT0,
            ErrorKind::Crc => 6,
        };
        // "When a frame in FDCAN format has reached the data phase with the BRS
        // flag set, the next CAN event (error or valid frame) is shown in
        // DLEC[2:0] instead of LEC[2:0]" (section 70.4.13).
        if std::mem::take(&mut self.is_fast) {
            self.last_data_error = code;
            self.ir |= PED;
        } else {
            self.error_code_set(code);
        }
        if self.cccr & ASM != 0 {
            // The counters stand still, but not CEL, and the controller waits
            // for the bus to be idle.
            self.error_log();
            self.activity = SYNCHRONIZING;
        }
    }

    // ---- accesses ----

    /// Check an access, and say what it is to.
    fn target(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<Target, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("an FDCAN with its clock disabled in RCC");
        }
        if addr < RAM {
            return match size {
                Size::Word => Ok(Target::Register(addr - self.base)),
                _ => refused("an access to a register of an FDCAN that is not of a word"),
            };
        }
        let offset = addr - RAM;
        if offset >= memory::SIZE {
            return refused("an address beyond the message RAM of the FDCAN1 (section 70.3.6)");
        }
        Ok(Target::Memory(offset))
    }

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CREL => CREL,
            reg::ENDN => ENDN,
            reg::CCCR => self.cccr,
            reg::TEST => self.test | self.rx_read(cx),
            // The counter in WDV has WDC after each access to the message RAM,
            // which is always ready.
            reg::RWD => self.get(offset) * 0x101,
            reg::TSCV if self.stamps_from_tim3() => {
                if cx.shared::<Shared>().gates.kernel(self.gate) == Some(Kernel::Off) {
                    return refused("reading FDCAN_TSCV with the kernel clock of the FDCAN off");
                }
                // "TSC[15:0] reflects the external timestamp counter value"
                // (section 70.4.9), which the task reads.
                cx.defer()?;
                0
            }
            reg::TSCV => self.time.stamp.into(),
            reg::TOCV => self.time.timeout.into(),
            reg::ECR => self.ecr() | u32::from(std::mem::take(&mut self.logged)) << 16,
            reg::PSR => {
                let psr = self.psr();
                (self.last_error, self.last_data_error) = (NO_CHANGE, NO_CHANGE);
                self.last_flexible = 0;
                psr
            }
            reg::IR => self.ir,
            reg::HPMS => self.hpms,
            reg::RXF0S => self.received[0].status(self.ir & RF0L != 0),
            reg::RXF1S => self.received[1].status(self.ir & RF1L != 0),
            reg::TXEFS => self.events.status(self.ir & TEFL != 0),
            reg::RXF0A => self.received[0].acknowledged,
            reg::RXF1A => self.received[1].acknowledged,
            reg::TXEFA => self.events.acknowledged,
            reg::TXFQS => self.transmit.status(self.is_queue()),
            reg::TXBRP => self.transmit.pending,
            // The requests are taken at once.
            reg::TXBAR => 0,
            reg::TXBCR => self.transmit.cancelling,
            reg::TXBTO => self.transmit.occurred,
            reg::TXBCF => self.transmit.cancelled,
            _ => match STORED.iter().position(|stored| stored.offset == offset) {
                Some(index) => self.stored[index],
                None => return Err(self.names.no_model(offset)),
            },
        })
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if let Some(index) = STORED.iter().position(|stored| stored.offset == offset) {
            return self.stored_write(index, value);
        }
        match offset {
            reg::CCCR => self.cccr_write(value, cx),
            reg::TEST if value & !(RX | TX | LBCK) != 0 => refused(RESERVED),
            reg::TEST if self.cccr & TEST == 0 => Ok(()),
            reg::TEST => self.test_write(value),
            // With TIM3's, "A write access has no impact" (section 70.4.9), and
            // this is 0 anyway.
            reg::TSCV => {
                self.time.stamp = 0;
                Ok(())
            }
            reg::TOCV => {
                if field(self.get(reg::TOCC), TOS) == 0 {
                    self.time.timeout_preset(self.get(reg::TOCC));
                }
                Ok(())
            }
            reg::IR if value & !FLAGS != 0 => refused(RESERVED),
            reg::IR => {
                self.ir &= !value;
                Ok(())
            }
            reg::RXF0A => self.received[0].acknowledge(value),
            reg::RXF1A => self.received[1].acknowledge(value),
            reg::TXEFA => self.events.acknowledge(value),
            reg::TXBAR | reg::TXBCR if value & !BUFFERS != 0 => refused(RESERVED),
            // Section 70.3.4: they "can be written only when the CCE bit is
            // cleared".
            reg::TXBAR | reg::TXBCR if self.cccr & CCE != 0 => Ok(()),
            reg::TXBAR => self.transmissions_add(value),
            reg::TXBCR => {
                self.transmissions_cancel(value);
                Ok(())
            }
            // Read-only.
            reg::CREL
            | reg::ENDN
            | reg::ECR
            | reg::PSR
            | reg::HPMS
            | reg::RXF0S
            | reg::RXF1S
            | reg::TXFQS
            | reg::TXBRP
            | reg::TXBTO
            | reg::TXBCF
            | reg::TXEFS => Ok(()),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn stored_write(&mut self, index: usize, mut value: u32) -> Result<(), PeripheralFault> {
        let Stored { offset, bits, protected, .. } = STORED[index];
        if offset == reg::RWD {
            // WDV is read-only.
            value &= !0xFF00;
        }
        if offset == reg::TXBTIE {
            // Embassy writes ones to all of it, and tested that on an
            // STM32U545.
            value &= BUFFERS;
        }
        if value & !bits != 0 {
            return refused(RESERVED);
        }
        if protected && !self.is_configurable() {
            return Ok(());
        }
        self.stored[index] = value;
        if self.stamps_from_tim3() && self.get(reg::IE) & TSW != 0 {
            return refused("the wrap-around interrupt of timestamps from TIM3 (FDCAN_IE TSWE)");
        }
        if offset == reg::TSCC && value & TSS != TSS_INTERNAL {
            // "Timestamp counter value always 0x0000".
            self.time.stamp = 0;
        }
        Ok(())
    }
}

/// What an access is to.
enum Target {
    /// The register at this offset.
    Register(u32),
    /// The message RAM, at this offset.
    Memory(u32),
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let target = self.target(addr, size, cx)?;
        self.noting(cx, |regs, cx| match target {
            Target::Register(offset) => regs.register_read(offset, cx),
            Target::Memory(offset) => {
                let word = regs.memory.read(offset / 4, "the message RAM of the FDCAN1", cx);
                let mask = u32::MAX >> (32 - 8 * size.bytes());
                Ok(word >> (8 * (offset % 4)) & mask)
            }
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate.kernel_check(cx)?;
        let target = self.target(addr, size, cx)?;
        self.noting(cx, |regs, cx| match target {
            Target::Register(offset) => regs.register_write(offset, value, cx),
            Target::Memory(offset) => {
                if regs.transmit.is_pending_at(offset / 4) {
                    return undefined("a write to a Tx buffer of an FDCAN with a pending request");
                }
                regs.memory.write(offset / 4, Word::of(addr, size).written(value));
                Ok(())
            }
        })
    }
}

impl Registers for Regs {
    /// Section 70.4.17: "0 indicates that the interrupt is assigned to
    /// interrupt line fdcan1_intr0_it, 1" to fdcan1_intr1_it.
    ///
    /// EINT0 in FDCAN_ILE enables line 0 by that section and its own name. The
    /// text of its values in section 70.4.18 has line 1, and the other way
    /// around for EINT1. ST's HAL has it as here.
    fn interrupts(&self, _: u64) -> u64 {
        let requests = self.ir & self.get(reg::IE);
        let mut lines = 0;
        for (group, flags) in GROUPS.into_iter().enumerate() {
            if requests & flags != 0 {
                lines |= 1 << (self.get(reg::ILS) >> group & 1);
            }
        }
        let requested = lines & self.get(reg::ILE);
        let vectors = self.irqs.iter().enumerate();
        vectors.map(|(line, irq)| u64::from(requested >> line & 1) << irq).sum()
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.takes_part() {
            return refused("Stop mode with INIT in FDCAN_CCCR clear");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        // The reset is not the memory's.
        *self = Regs { memory: self.memory.clone(), ..initial.clone() };
        Ok(())
    }
}

#[cfg(test)]
mod tests;
