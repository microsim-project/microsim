//! CAN, the controller of the PY32F072: PY32F07X Reference Manual V0.2 ("RM")
//! chapter 33, and its Chinese version V0.7, which is newer.
//!
//! The bits on the bus are [`microsim_proto::can`]'s, on the clock that CANSEL
//! in RCC_CCIPR selects: the PLL's or the HSE. [`bus`] joins the two, and
//! [`buffers`] has the messages and the filters.
//!
//! CAN_MCR's RESET takes the controller off the bus. Clearing it lets the
//! controller take part once it has seen 11 recessive bits. The bit timing and
//! the filters can only be written while it is set. It holds the bits that
//! table 33-5 says it resets, so setting one of those then is a fault.
//!
//! Firmware writes a message to CAN_TBUF. With TBSEL clear that is the primary
//! buffer, PTB, which TPE sends. With TBSEL set it is a slot of the secondary
//! buffer, STB, which has three: TSNEXT fills it, and TSONE or TSALL sends. The
//! PTB goes first, but does not stop a message that has started. TPA and TSA
//! cancel what has not started, and what has if it then loses arbitration or
//! meets an error. RETLIM and REALIM limit how often a message is sent again.
//! One that has reached its limit is dropped, and sets neither TPIF nor TSIF.
//!
//! CAN_RBUF has the oldest of up to three messages that passed a filter.
//!
//! Bus off sets RESET. Once firmware clears that, the controller recovers with
//! 128 times 11 recessive bits, which RECNT counts, and BUSOFF is set until
//! then. Writing 1 to BUSOFF clears TECNT and RECNT, so that a write that keeps
//! the bit as it reads starts the recovery anew.
//!
//! With RBALL set, messages with errors are stored too, and no filter applies.
//! With CAN_TSNCR's ROP set, nothing is sent. With its CES clear, an error is
//! not signalled or counted, and the controller waits for the bus to be idle.
//!
//! [`time`] has time-triggered CAN and the time stamps.
//!
//! Firmware that Puya's documents leave undefined is a fault, such as sending a
//! message that was not written, or comparing a message with a filter that was
//! not. RBUF beyond the data of a message has "garbage data that needs to be
//! ignored" (V0.7 section 33.3.7), here 0xA5 bytes.
//!
//! The registers need the controller's clock: "Before using the CAN module, the
//! CAN communication clock needs to be set" (section 33.3.3). An access without
//! it is a fault, as is a change of the clock while the controller takes part,
//! by Stop mode too. An HCLK below 0.75 times that clock is an erratum finding,
//! by section 4 of Puya's application note AN1033E V1.7. That is not about the
//! PY32F072-E ([`f072_e_add`]), whose controller is the same otherwise by the
//! PY32F07X-E Reference Manual V0.2 chapter 33.
//!
//! Not modelled, and a fault:
//!
//! - CAN_SCMS's FSTIM, which provokes errors in the memory: the memory has none
//!   here, so that the rest of CAN_SCMS reads as 0
//! - what a message lacks that RBALL stored because of its error
//! - CAN FD, by the FDF bit of a message
//!
//! STBY is a bit without an effect, as no pad has the signal.
// TODO: check on hardware what the manuals leave open, and the model decides:
// - The flags set without their enable, but for EPIF, of which the manual says
//   that it needs EPIE.
// - RIF is set for a message that is stored, and not for one that ROM drops.
// - A flag stays clear once cleared, until another message sets it, while the
//   buffer is still as full.
// - The codes of TSTAT_L and TSTAT_H, which are those of Puya's HAL, and that
//   TSTAT_L and HANDLE_L are 0 while nothing is being sent.
// - The PTB keeps its message once it is sent, and a slot of the STB does not.
// - TSALL sends the messages that are filled in while it is set too.
// - The limits of RETLIM and REALIM count apart, for each message.
// - The recovery from bus off starts as RESET is cleared, and not before.
// - KOER and ALC cannot be written, though the table has KOER as "rw".
// - With RESET set, the PTB can be written.
// - With RBALL set the filters are off. "The filter set is normally disabled"
//   may also ask firmware to do that. RIF is set for a message with an error,
//   and with TTEN set it has a time stamp.
// - With ROP set, what is asked for waits until it is clear.
// - With CES clear, an error sets KOER and BEIF still, and a message is sent
//   again as RETLIM has it.
// - AIF and TEIF request no interrupt, as they have no enable.
// - The synchronisation between the clocks takes no time.

use std::collections::VecDeque;

use microsim_core::chip::OscillatorSource;
use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{NetId, Square};
use microsim_core::{Finding, PeripheralFault};
use microsim_proto::can::{
    BitTiming, Connection, Counters, ErrorKind, Fragment, Frame, Mode, Pins,
};
use microsim_stm32::gate::{Gate, Hold};
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::rcc::CANSEL;
use crate::rcc::calibration::{HSE_CLOCK, PLL_CLOCK};

mod buffers;
mod bus;
#[cfg(test)]
mod tests;
mod time;

use buffers::{Filter, Received, Transmit, Written};
use time::{Schedule, TTTR_RESET};

/// Offsets of the registers.
///
/// The English manual's sections 33.4.16 and 33.4.17 are lost in its register
/// map. RBUF and TBUF are where V0.7 and Puya's header have them.
pub mod reg {
    pub const TSNCR: u32 = 0x00;
    pub const ACBTR: u32 = 0x04;
    pub const RLSSP: u32 = 0x10;
    pub const IFR: u32 = 0x14;
    pub const IER: u32 = 0x18;
    pub const TSR: u32 = 0x1C;
    pub const MCR: u32 = 0x28;
    pub const WECR: u32 = 0x2C;
    pub const REFMSG: u32 = 0x30;
    pub const TTCR: u32 = 0x34;
    pub const TTTR: u32 = 0x38;
    pub const SCMS: u32 = 0x3C;
    pub const ACFCR: u32 = 0x44;
    /// The ID of the filter that ACFADR selects, then its FORMAT and TYPE.
    pub const ACFC: u32 = 0x48;
    pub const ACFM: u32 = 0x58;
    /// A message, as section 33.3.7 lays it out.
    pub const RBUF: u32 = 0x70;
    pub const TBUF: u32 = 0x94;
    pub const END: u32 = 0xB8;
}

/// The words of a message and of a filter, from their first (section 33.3.7).
pub mod llc {
    pub const ID: u32 = 0x00;
    pub const FORMAT: u32 = 0x04;
    pub const TYPE: u32 = 0x08;
    /// Not in the manual. Puya's HAL sets it in the filters' masks.
    pub const ACCEPTANCE: u32 = 0x0C;
    pub const CYCLE_TIME: u32 = 0x18;
    pub const DATA: u32 = 0x1C;
}

// CAN_TSNCR (section 33.4.1).
pub const ROP: u32 = 1 << 17;
pub const CES: u32 = 1 << 16;
const TSNCR_RESET: u32 = 0x0201_0801;

// CAN_ACBTR (section 33.4.2). AC_SEG_1 is at bit 0.
const ACBTR_BITS: u32 = 0x7F7F_01FF;
const ACBTR_RESET: u32 = 0x0505_0008;

// CAN_RLSSP (section 33.4.3).
const RETLIM: u32 = 28;
const REALIM: u32 = 24;
pub const PRESC: u32 = 0x1F;
const RLSSP_BITS: u32 = 0x7700_001F;
const RLSSP_RESET: u32 = 0x7700_0000;

// CAN_IFR, and the enables in CAN_IER (sections 33.4.4 and 33.4.5).
pub const EWARN: u32 = 1 << 31;
pub const EPASS: u32 = 1 << 30;
pub const WTIF: u32 = 1 << 13;
pub const TEIF: u32 = 1 << 12;
pub const TTIF: u32 = 1 << 11;
pub const EPIF: u32 = 1 << 10;
pub const ALIF: u32 = 1 << 9;
pub const BEIF: u32 = 1 << 8;
pub const RIF: u32 = 1 << 7;
pub const ROIF: u32 = 1 << 6;
pub const RFIF: u32 = 1 << 5;
pub const RAFIF: u32 = 1 << 4;
pub const TPIF: u32 = 1 << 3;
pub const TSIF: u32 = 1 << 2;
pub const EIF: u32 = 1 << 1;
pub const AIF: u32 = 1 << 0;
const IFR_BITS: u32 = 0x3FFF;
/// The enables. AIF and TEIF have none.
const IER_BITS: u32 = 0x2FFE;
const IER_RESET: u32 = 0x0004_68FE;

// CAN_MCR (section 33.4.7).
pub const SACK: u32 = 1 << 31;
pub const ROM: u32 = 1 << 30;
pub const ROV: u32 = 1 << 29;
pub const RREL: u32 = 1 << 28;
pub const RBALL: u32 = 1 << 27;
const RSTAT: u32 = 24;
pub const TSNEXT: u32 = 1 << 22;
pub const TSMODE: u32 = 1 << 21;
pub const TTTBM: u32 = 1 << 20;
pub const TSFF: u32 = 1 << 18;
const TSSTAT: u32 = 16;
pub const TBSEL: u32 = 1 << 15;
pub const LOM: u32 = 1 << 14;
pub const STBY: u32 = 1 << 13;
pub const TPE: u32 = 1 << 12;
pub const TPA: u32 = 1 << 11;
pub const TSONE: u32 = 1 << 10;
pub const TSALL: u32 = 1 << 9;
pub const TSA: u32 = 1 << 8;
pub const RESET: u32 = 1 << 7;
pub const LBME: u32 = 1 << 6;
pub const LBMI: u32 = 1 << 5;
pub const BUSOFF: u32 = 1 << 0;
const MCR_RESET: u32 = 0x0090_0080;
/// Bit 23 is reserved, and reads as 1.
const MCR_RESERVED_ONE: u32 = 1 << 23;
const MCR_RESERVED: u32 = 0x0008_001E;
/// What firmware sets and hardware leaves alone.
const MCR_KEPT: u32 = SACK | ROM | RBALL | TSMODE | TTTBM | TBSEL | LOM | STBY | LBME | LBMI;
/// Those of the bits that RESET holds at 0 (table 33-5). LOM and STBY are not
/// in the table.
const MCR_HELD: u32 = SACK | RBALL | TBSEL | LBME | LBMI;
/// What RESET holds too, and what starts something.
const MCR_ACTS: u32 = RREL | TSNEXT | TPE | TPA | TSONE | TSALL | TSA;

// CAN_WECR (section 33.4.8). EWL is at bit 0.
const KOER: u32 = 13;
const ALC: u32 = 8;
const AFWL: u32 = 4;
const EWL_RESET: u32 = 0xB;
const WECR_RESET: u32 = 0x1B;

// CAN_SCMS (section 33.4.12).
const FSTIM: u32 = 0b1110;

// CAN_ACFCR (section 33.4.13). ACFADR is at bit 0.
const AE: u32 = 16;
const ACFCR_BITS: u32 = 0x0FFF_000F;

/// The registers, with the reset values of section 33.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "TSNCR", offset: reg::TSNCR, reset: Some(TSNCR_RESET) },
    ModelledRegister { name: "ACBTR", offset: reg::ACBTR, reset: Some(ACBTR_RESET) },
    ModelledRegister { name: "RLSSP", offset: reg::RLSSP, reset: Some(RLSSP_RESET) },
    ModelledRegister { name: "IFR", offset: reg::IFR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(IER_RESET) },
    ModelledRegister { name: "TSR", offset: reg::TSR, reset: Some(0) },
    ModelledRegister { name: "MCR", offset: reg::MCR, reset: Some(MCR_RESET) },
    ModelledRegister { name: "WECR", offset: reg::WECR, reset: Some(WECR_RESET) },
    ModelledRegister { name: "REFMSG", offset: reg::REFMSG, reset: Some(0) },
    ModelledRegister { name: "TTCR", offset: reg::TTCR, reset: Some(0) },
    ModelledRegister { name: "TTTR", offset: reg::TTTR, reset: Some(TTTR_RESET) },
    ModelledRegister { name: "SCMS", offset: reg::SCMS, reset: Some(0) },
    ModelledRegister { name: "ACFCR", offset: reg::ACFCR, reset: Some(1 << AE) },
    ModelledRegister { name: "ACFC", offset: reg::ACFC, reset: None },
    ModelledRegister { name: "ACFM", offset: reg::ACFM, reset: None },
];

/// PY32F072 Datasheet V1.3 table 3-2.
pub const SIGNALS: &[(&str, Direction)] = &[("RX", Direction::In), ("TX", Direction::Out)];

const FILTERS: usize = 12;

/// The messages that the receive buffer has room for (section 33.3.5).
const RECEIVES: usize = 3;

/// The transmit error count that TECNT ends at.
const MOST: u16 = 255;

/// The one from which a node is bus off.
const BUS_OFF: u16 = 256;

const RESERVED: PeripheralFault =
    PeripheralFault::Unmodelled { what: "a reserved bit of a CAN register" };
const NOT_IN_RESET: &str = "a write of CAN_ACBTR, PRESC or a filter with CAN_MCR's RESET clear";
const IN_COMMUNICATION: &str = "a change of LOM, LBME or LBMI in CAN_MCR during a frame";
const NO_CLOCK: &str = "CAN without the clock that CANSEL in RCC_CCIPR selects";

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The registers, and what is behind them.
#[derive(Clone)]
pub struct Regs {
    /// AN1033E is about the chip.
    has_an1033: bool,
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    connection: Connection,
    /// The nets of the PLL's clock and of the HSE.
    sources: [NetId; 2],
    /// The place of its clock in [`Shared::own_clocks`], and what that runs as.
    clock: usize,
    runs: Option<Square>,
    /// How often the controller has left the bus or gone back to it.
    turns: u64,
    /// ROP and CES.
    restricted: bool,
    signals_errors: bool,
    acbtr: u32,
    rlssp: u32,
    ifr: u32,
    ier: u32,
    /// The bits of CAN_MCR in [`MCR_KEPT`].
    mcr: u32,
    reset: bool,
    bus_off: bool,
    /// A loopback mode was left without a software reset after it.
    looped: bool,
    /// A frame is under way.
    in_frame: bool,
    ewarn: bool,
    epass: bool,
    tecnt: u16,
    recnt: u8,
    koer: u32,
    alc: u8,
    afwl: u32,
    ewl: u32,
    time: Schedule,
    transmit: Transmit,
    received: VecDeque<Received>,
    /// ROV.
    overflowed: bool,
    acfcr: u32,
    filters: [Filter; FILTERS],
    /// The interrupt request before its last change, and the cycle of that.
    interrupted_before: bool,
    changed_at: u64,
}

/// Add the CAN controller.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(true, description, cx);
}

/// Add that of the PY32F072-E.
pub fn f072_e_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(false, description, cx);
}

fn add_with(has_an1033: bool, description: &PeripheralDescription, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("CAN has one interrupt") };
    let [tx, rx] = ["TX", "RX"].map(|signal| cx.signal(&format!("{name}_{signal}")));
    let regs = Regs {
        has_an1033,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        connection: Connection::new(cx.sim, Pins { tx, rx }, "the CAN controller"),
        sources: [PLL_CLOCK, HSE_CLOCK].map(|signal| cx.signal(signal)),
        // Any frequency will do: its clock gives it another before it runs.
        clock: cx.own_clock(name, 1_000_000),
        runs: None,
        turns: 0,
        restricted: false,
        signals_errors: true,
        acbtr: ACBTR_RESET,
        rlssp: RLSSP_RESET,
        ifr: 0,
        ier: IER_RESET & IER_BITS,
        mcr: MCR_RESET & MCR_KEPT,
        reset: true,
        bus_off: false,
        looped: false,
        in_frame: false,
        ewarn: false,
        epass: false,
        tecnt: 0,
        recnt: 0,
        koer: 0,
        alc: 0,
        afwl: 1,
        ewl: EWL_RESET,
        time: Schedule::default(),
        transmit: Transmit::default(),
        received: VecDeque::new(),
        overflowed: false,
        acfcr: 1 << AE,
        filters: [Filter::default(); FILTERS],
        interrupted_before: false,
        changed_at: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, bus::behaviour));
}

impl Regs {
    // ---- the clock ----

    /// The net of the clock that CANSEL selects.
    fn source(&self, cx: &BusCx) -> NetId {
        self.sources[usize::from(cx.shared::<Shared>().ccipr & CANSEL != 0)]
    }

    /// Have its clock run as the one that CANSEL selects, or say what is wrong
    /// with that. While the controller takes part it cannot change.
    fn clock_follow(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        let now = cx.time();
        let (_, wave) = cx.nets.wave_at(self.source(cx), now);
        let clock = wave.clock().filter(|clock| clock.from() <= now);
        if clock != self.runs {
            if !self.reset {
                return Err(
                    "a change of the CAN controller's clock while CAN_MCR's RESET is clear",
                );
            }
            let domain = cx.shared::<Shared>().own_clocks[self.clock];
            match clock {
                Some(clock) => {
                    let hz = clock.hz().ok_or("a CAN clock of no whole number of hertz")?;
                    let source = OscillatorSource::Phased { hz, phase: clock.from(), lead: None };
                    cx.oscillator_switch(domain, source);
                }
                None => cx.oscillator_stop(domain),
            }
            self.runs = clock;
        }
        if clock.is_some() { Ok(()) } else { Err(NO_CLOCK) }
    }

    fn timing(&self) -> BitTiming {
        BitTiming {
            prescaler: (self.rlssp & PRESC) + 1,
            // The first of AC_SEG_1's two more is the quantum of the edge.
            before_sample: (self.acbtr & 0x1FF) + 1,
            after_sample: (self.acbtr >> 16 & 0x7F) + 1,
            jump_width: (self.acbtr >> 24) + 1,
        }
    }

    /// Say whether RCC may stop its clock.
    fn hold(&self, cx: &mut BusCx) {
        let what = "stopping the clock of a CAN controller whose RESET in CAN_MCR is clear";
        let hold = if self.reset { Hold::Idle } else { Hold::Unstoppable(what) };
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
    }

    // ---- taking part ----

    /// RESET is cleared: the controller goes on the bus.
    fn start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let BitTiming { before_sample, after_sample, .. } = self.timing();
        // Table 33-1, of the values in the register.
        if before_sample < after_sample + 1 {
            return undefined("CAN with AC_SEG_1 of CAN_ACBTR below AC_SEG_2 + 1");
        }
        let hz = self.runs.and_then(Square::hz).unwrap_or(0);
        if self.has_an1033 && 4 * cx.chip_clock().hz() < 3 * hz {
            let by = "AN1033E section 4, HCLK below 0.75 times the CAN clock";
            cx.report(Finding::erratum(cx.time(), by));
        }
        self.reset = false;
        self.turns += 1;
        Ok(())
    }

    /// RESET is set: the controller leaves the bus at once, with what table
    /// 33-5 says is reset.
    fn stop(&mut self) {
        self.reset = true;
        self.turns += 1;
        (self.in_frame, self.looped, self.overflowed) = (false, false, false);
        self.mcr &= !MCR_HELD;
        self.ifr &= EIF;
        (self.koer, self.alc, self.ewl) = (0, 0, EWL_RESET);
        self.received.clear();
        self.time.stop();
        self.transmit.reset();
        self.errors_compare();
    }

    /// The node's counters, with which it starts.
    fn counters(&self) -> Counters {
        let transmit = if self.bus_off { BUS_OFF } else { self.tecnt };
        Counters { transmit, receive: self.recnt }
    }

    fn mode(&self) -> Mode {
        Mode {
            internal: self.mcr & LBMI != 0,
            acknowledges_itself: self.mcr & (LBME | SACK) == LBME | SACK,
            silent: self.mcr & LOM != 0,
            ..Mode::default()
        }
    }

    /// The counters have changed on the bus.
    fn counted(&mut self, counters: Counters) {
        if self.bus_off && counters.is_bus_off() {
            // Section 33.3.13: "the TECNT value remains unchanged and RECNT is
            // used to count the recovery sequence".
            self.recnt = counters.receive;
            return;
        }
        (self.tecnt, self.recnt) = (counters.transmit.min(MOST), counters.receive);
        if counters.is_bus_off() {
            (self.bus_off, self.recnt) = (true, 0);
            self.stop();
            self.ifr |= EIF;
        }
        self.errors_compare();
    }

    /// Set EWARN and EPASS as the counters have it, and what follows from a
    /// change of them.
    fn errors_compare(&mut self) {
        let limit = (self.ewl + 1) * 8;
        let recnt = if self.bus_off { 0 } else { self.recnt };
        let ewarn = u32::from(self.tecnt.max(recnt.into())) >= limit;
        if std::mem::replace(&mut self.ewarn, ewarn) != ewarn {
            self.ifr |= EIF;
        }
        let epass = Counters { transmit: self.tecnt, receive: recnt }.is_passive();
        if std::mem::replace(&mut self.epass, epass) != epass && self.ier & EPIF != 0 {
            self.ifr |= EPIF;
        }
    }

    /// The controller has recovered from bus off.
    fn recovered(&mut self) {
        self.bus_off = false;
        self.ifr |= EIF;
    }

    fn error(&mut self, kind: ErrorKind) {
        self.koer = match kind {
            ErrorKind::Bit { .. } => 1,
            ErrorKind::Form => 2,
            ErrorKind::Stuff => 3,
            ErrorKind::Acknowledgement => 4,
            ErrorKind::Crc => 5,
        };
        self.ifr |= BEIF;
    }

    // ---- receiving ----

    /// A message has arrived, or the controller has heard its own.
    fn receive(&mut self, frame: Frame, own: bool) -> Result<(), PeripheralFault> {
        if self.mcr & RBALL != 0 {
            return self.store(frame.into(), own, false);
        }
        let enabled = |n: &usize| self.acfcr >> (AE as usize + n) & 1 != 0;
        let mut passes = false;
        for n in (0..FILTERS).filter(enabled) {
            passes |= self.filters[n].passes(&frame)?;
        }
        if passes { self.store(frame.into(), own, false) } else { Ok(()) }
    }

    /// Store a message in the receive buffer, which with RBALL may be the part
    /// of one that arrived before the error that KOER has.
    fn store(
        &mut self,
        fragment: Fragment,
        own: bool,
        damaged: bool,
    ) -> Result<(), PeripheralFault> {
        if self.received.len() == RECEIVES {
            // V0.7 section 33.4.4: "On overflow, ROIF and RFIF are set at the
            // same time".
            self.ifr |= ROIF | RFIF;
            self.overflowed = true;
            if self.mcr & ROM != 0 {
                return Ok(());
            }
            self.received.pop_front();
        }
        let koer = if damaged { self.koer } else { 0 };
        let cycle_time = self.time.stamp();
        self.received.push_back(Received { fragment, own, koer, cycle_time });
        self.ifr |= RIF;
        if self.received.len() >= self.almost_full() {
            self.ifr |= RAFIF;
        }
        if self.received.len() == RECEIVES {
            self.ifr |= RFIF;
        }
        Ok(())
    }

    /// "AFWL=0 is meaningless and is treated as AFWL=1" (section 33.4.8).
    fn almost_full(&self) -> usize {
        self.afwl.max(1) as usize
    }

    /// RSTAT, whose codes only Puya's HAL has: the manual describes SACK there.
    fn rstat(&self) -> u32 {
        match self.received.len() {
            0 => 0b00,
            RECEIVES => 0b11,
            len if len >= self.almost_full() => 0b10,
            _ => 0b01,
        }
    }

    // ---- the interrupt ----

    fn interrupts_now(&self) -> bool {
        self.ifr & self.ier != 0
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        if self.interrupts_now() != before && self.changed_at != cycle {
            (self.interrupted_before, self.changed_at) = (before, cycle);
        }
        result
    }

    // ---- registers ----

    fn mcr(&self) -> u32 {
        let flag = |set: bool, bit: u32| if set { bit } else { 0 };
        self.mcr
            | MCR_RESERVED_ONE
            | flag(self.overflowed, ROV)
            | self.rstat() << RSTAT
            | self.transmit.bits(self.time.pointer())
            | flag(self.reset, RESET)
            | flag(self.bus_off, BUSOFF)
    }

    /// Write CAN_MCR. A write acts as if on the bits from the left column to
    /// the right of what the bits need: the reset first, then the modes and the
    /// buffers, and then what sends and cancels.
    fn mcr_write(&mut self, new: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if new & MCR_RESERVED != 0 {
            return Err(RESERVED);
        }
        let was_reset = self.reset;
        if new & RESET != 0 {
            if !was_reset {
                self.stop();
            } else if new & (MCR_HELD | MCR_ACTS) != 0 {
                return undefined("setting a bit of CAN_MCR that its RESET holds at 0");
            }
        }
        let held = if self.reset { MCR_HELD } else { 0 };
        self.modes_write(new & MCR_KEPT & !held)?;
        if new & BUSOFF != 0 {
            self.counters_clear()?;
        }
        if self.reset {
            if new & RESET == 0 {
                self.start(cx)?;
                self.modes_write(new & MCR_KEPT)?;
            } else {
                return Ok(());
            }
        }
        if new & RREL != 0 {
            self.received.pop_front();
            self.overflowed = false;
        }
        // Section 33.4.7: what sends is held at 0 in these.
        let sends = !self.bus_off && self.mcr & (LOM | LBME) != LOM;
        if !sends {
            self.transmit.withdraw();
        }
        if self.transmit.is_slotted() {
            // Section 33.3.18.1: what is left is "fixed to 0 and ignored".
            return Ok(());
        }
        if new & TSNEXT != 0 {
            self.transmit.fill(new & TBSEL != 0)?;
        }
        if sends {
            self.transmit.request(new)?;
        }
        if self.transmit.abort(new) {
            self.ifr |= AIF;
        }
        Ok(())
    }

    /// Write the bits of [`MCR_KEPT`].
    fn modes_write(&mut self, mut new: u32) -> Result<(), PeripheralFault> {
        let changed = new ^ self.mcr;
        if changed & (LOM | LBME | LBMI) != 0 && self.in_frame {
            return undefined(IN_COMMUNICATION);
        }
        if new & (LBME | LBMI) == LBME | LBMI {
            return undefined("both loopback modes of CAN_MCR at once");
        }
        if changed & TSMODE != 0 && !self.transmit.is_empty() {
            return undefined("a change of CAN_MCR's TSMODE with a message in the STB");
        }
        self.set_slotted(self.time.is_enabled() && new & TTTBM != 0)?;
        if self.transmit.is_slotted() {
            new &= !TBSEL;
        }
        // "STBY cannot be set to 1 if TPE=1, TSONE=1 or TSALL=1."
        if changed & new & STBY != 0 && self.transmit.is_requested() {
            new &= !STBY;
        }
        // Section 33.3.15: "in addition to clearing the mode bit, a software
        // reset of the CAN controller is required".
        self.looped |= changed & !new & (LBME | LBMI) != 0;
        self.transmit.by_priority = new & TSMODE != 0;
        self.mcr = new;
        Ok(())
    }

    /// BUSOFF is written as 1.
    fn counters_clear(&mut self) -> Result<(), PeripheralFault> {
        if !self.reset && !self.bus_off {
            return unmodelled("writing 1 to CAN_MCR's BUSOFF while the controller takes part");
        }
        (self.tecnt, self.recnt) = (0, 0);
        // The recovery counts anew.
        self.turns += u64::from(!self.reset);
        self.errors_compare();
        Ok(())
    }

    fn wecr(&self) -> u32 {
        u32::from(self.tecnt) << 24
            | u32::from(self.recnt) << 16
            | self.koer << KOER
            | u32::from(self.alc) << ALC
            | self.afwl << AFWL
            | self.ewl
    }

    fn wecr_write(&mut self, new: u32) -> Result<(), PeripheralFault> {
        let (afwl, ewl) = (new >> AFWL & 0xF, new & 0xF);
        if afwl as usize > RECEIVES {
            return undefined("an AFWL of CAN_WECR above the receive buffer's three slots");
        }
        if self.reset && ewl != self.ewl {
            return undefined("a change of CAN_WECR's EWL, which CAN_MCR's RESET holds");
        }
        (self.afwl, self.ewl) = (afwl, ewl);
        self.errors_compare();
        Ok(())
    }

    /// The filter that ACFADR selects.
    fn filter(&mut self) -> &mut Filter {
        &mut self.filters[self.acfcr as usize & 0xF]
    }

    fn acfcr_write(&mut self, new: u32) -> Result<(), PeripheralFault> {
        if new & !ACFCR_BITS != 0 {
            return Err(RESERVED);
        }
        if (new ^ self.acfcr) >> AE != 0 && !self.reset {
            return undefined(NOT_IN_RESET);
        }
        // "The value of ACFADR>ACF_NUMBER-1 is nonsensical and is automatically
        // treated as the value ACF_NUMBER-1".
        self.acfcr = new & !0xF | (new & 0xF).min(FILTERS as u32 - 1);
        Ok(())
    }

    fn register(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        let flag = |set: bool, bit: u32| if set { bit } else { 0 };
        Ok(match offset {
            reg::TSNCR => {
                TSNCR_RESET & !CES | flag(self.signals_errors, CES) | flag(self.restricted, ROP)
            }
            reg::ACBTR => self.acbtr,
            reg::RLSSP => self.rlssp,
            reg::IFR => self.ifr | flag(self.ewarn, EWARN) | flag(self.epass, EPASS),
            reg::IER => self.ier | IER_RESET & !IER_BITS,
            reg::TSR => self.transmit.status()?,
            reg::MCR => self.mcr(),
            reg::WECR => self.wecr(),
            reg::REFMSG => self.time.refmsg(),
            reg::TTCR => self.ttcr(),
            reg::TTTR => self.time.tttr(),
            reg::SCMS => 0,
            reg::ACFCR => self.acfcr,
            reg::ACFC..reg::ACFM => self.filter().code.read(offset - reg::ACFC)?,
            reg::ACFM..0x68 => self.filter().mask.read(offset - reg::ACFM)?,
            reg::TBUF..reg::END => self.written().read(offset - reg::TBUF)?,
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// The message in CAN_TBUF.
    fn written(&mut self) -> &mut Written {
        if self.transmit.is_slotted() {
            self.transmit.written_slot(self.time.pointer())
        } else {
            self.transmit.written(self.mcr & TBSEL != 0)
        }
    }

    fn tbuf_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        if self.transmit.is_slotted() {
            self.transmit.slot_write(self.time.pointer(), offset, value)
        } else {
            self.transmit.write(self.mcr & TBSEL != 0, offset, value)
        }
    }

    /// Write CAN_TSNCR. The rest of it is the version, and reserved.
    fn tsncr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let restricted = value & ROP != 0;
        // "ROP cannot be changed while a transmission is active."
        if restricted != self.restricted && self.transmit.is_sending() {
            return undefined("a change of CAN_TSNCR's ROP while a message is being sent");
        }
        (self.restricted, self.signals_errors) = (restricted, value & CES != 0);
        Ok(())
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::TSNCR => self.tsncr_write(value)?,
            reg::ACBTR | reg::RLSSP => {
                let (register, bits, fixed) = match offset {
                    reg::ACBTR => (&mut self.acbtr, ACBTR_BITS, ACBTR_BITS),
                    _ => (&mut self.rlssp, RLSSP_BITS, PRESC),
                };
                if value & !bits != 0 {
                    return Err(RESERVED);
                }
                if (value ^ *register) & fixed != 0 && !self.reset {
                    return undefined(NOT_IN_RESET);
                }
                *register = value;
                self.transmit.most_errors = attempts(self.rlssp >> RETLIM);
                self.transmit.most_losses = attempts(self.rlssp >> REALIM);
            }
            reg::IFR => self.ifr &= !(value & IFR_BITS),
            reg::IER if value & !(IER_BITS | IER_RESET) != 0 => return Err(RESERVED),
            reg::IER => self.ier = value & IER_BITS,
            // The table has it as "rw", but it tells of what is sent.
            reg::TSR => return undefined("a write of CAN_TSR"),
            reg::MCR => {
                self.mcr_write(value, cx)?;
                self.hold(cx);
            }
            reg::WECR => self.wecr_write(value)?,
            reg::REFMSG => self.time.refmsg_write(value)?,
            reg::TTCR => self.ttcr_write(value, cx.cycle)?,
            reg::TTTR => self.tttr_write(value, cx.cycle)?,
            reg::SCMS if value & FSTIM != 0 => return unmodelled("CAN_SCMS's FSTIM"),
            // A 1 clears ACFA, and the rest is read-only.
            reg::SCMS => {}
            reg::ACFCR => self.acfcr_write(value)?,
            reg::ACFC..0x68 if !self.reset => return undefined(NOT_IN_RESET),
            reg::ACFC..reg::ACFM => self.filter().code.write(offset - reg::ACFC, value)?,
            reg::ACFM..0x68 => self.filter().mask.write(offset - reg::ACFM, value)?,
            reg::RBUF..reg::TBUF => return undefined("a write of CAN_RBUF"),
            reg::TBUF..reg::END => self.tbuf_write(offset - reg::TBUF, value)?,
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// Check an access, and return its offset.
    fn access_check(&mut self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return unmodelled("CAN with its clock disabled in RCC_APBENR1");
        }
        self.clock_follow(cx).or_else(undefined)?;
        Ok(addr - self.base)
    }
}

/// The attempts that RETLIM or REALIM allow: "111: no limit, 110: 7 attempts,
/// ..., 000: 1 attempt" (section 33.4.3).
fn attempts(limit: u32) -> Option<u32> {
    Some(limit & 0b111).filter(|&limit| limit < 0b111).map(|limit| limit + 1)
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.access_check(addr, cx)?;
        match (offset, size) {
            // Puya's HAL reads the data a byte at a time.
            (reg::RBUF..reg::TBUF, _) => {
                let Some(received) = self.received.front() else {
                    return undefined("a read of CAN_RBUF without a message in it");
                };
                let word = received.read((offset - reg::RBUF) & !3)?;
                Ok(word >> (8 * (offset % 4)))
            }
            (_, Size::Word) => self.register(offset),
            _ => undefined("a read of less than a word of a CAN register"),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.access_check(addr, cx)?;
        if size != Size::Word {
            return undefined("a write of less than a word of a CAN register");
        }
        self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx))
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        let domain = cx.shared::<Shared>().own_clocks[self.clock];
        cx.oscillator_stop(domain);
        self.clone_from(initial);
        Ok(())
    }
}
