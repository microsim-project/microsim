//! TIM1, the 16-bit advanced control timer, and TIM2 and TIM3, the 16-bit
//! general purpose timers: RM0016 rev 14, chapters 17 and 18.
//!
//! Chapter 18 refers to TIM1's chapter 17 for the details, and TIM2 and TIM3
//! have a subset of TIM1.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which catch up in [`Regs::sync`] before every
//! access, and the function wakes at each event of the counter, drives the
//! channels' outputs, and watches the inputs that capture.
//!
//! # Time base
//!
//! The prescaler counts fMASTER, and the counter starts one cycle after CEN
//! is set (section 17.3) and steps once every PSC + 1 cycles on TIM1, a
//! 16-bit PSC (section 17.3.3), and every 2^PSC cycles on TIM2 and TIM3,
//! with four bits (section 18.2).
//!
//! TIM2 and TIM3 count up. TIM1 counts up or down, as DIR says, or up and
//! down with CMS set (sections 17.3.4 to 17.3.6):
//!
//! - Counting up, the counter goes from 0 to ARR, and from ARR back to 0, the
//!   overflow.
//! - Counting down, it goes from ARR to 0, and from 0 back to ARR, the
//!   underflow.
//! - Centre-aligned, it goes up from 0 to ARR, the overflow, and down from ARR
//!   to 0, the underflow, so that a period is 2 × ARR steps. At ARR it already
//!   counts down, and at 0 up, as figure 71 shows. DIR reads the direction.
//!
//! On TIM1, the repetition counter counts the overflows and underflows down
//! from RCR, and only the one that finds it at 0 is an update event, which
//! reloads it (section 17.3.7). An update event, from the counter unless
//! UDIS is set, or by UG, sets UIF (unless URS is set, for UG) and loads the
//! active PSC, ARR with preload (ARPE) and CCRi with preload (OCiPE) from
//! their registers. ARR is loaded before the counter takes it at an
//! underflow.
//!
//! The 16-bit registers take two writes, the high byte first: a write of the
//! high byte holds back the update of the active register until the low byte
//! is written (sections 17.3.2 and 17.5.1). TIM1's PSCR takes its value as
//! PSCRL is written (section 17.3.3). A read of CNTRH buffers CNTRL until
//! CNTRL is read (section 17.3.1), and so does a read of CCRiH in capture
//! mode, which leaves CCRi as it is until CCRiL is read (section 17.5). The
//! counter takes each write at once.
//!
//! # Channels
//!
//! TIM1 has four channels, TIM2 three and TIM3 two (sections 17.2 and 18.1).
//! A channel's output, OCi, is OCiREF, inverted if CCiP is set, while CCiE
//! is set. It is driven on a net of its own, named like `TIM2.CH1`, which
//! the port of its pin routes (see [`crate::gpio`]). With the output
//! disabled the timer leaves the net undriven, and the pin is the port's.
//! TIM1's outputs, and the complementary outputs OC1N to OC3N on nets like
//! `TIM1.CH1N`, follow table 38 and the break instead: see below. OCiREF
//! follows OCiM
//! (section 17.7.9): it keeps its level, goes active, inactive or toggles
//! when the counter matches CCRi, is forced, or follows the comparison in
//! PWM mode 1 or 2: in mode 1 active while CNT < CCRi counting up, and
//! while CNT ≤ CCRi counting down (section 17.5.7). A match sets CCiIF in
//! any output mode, in centre-aligned mode only in the directions CMS
//! selects. On TIM1, with CCRi above ARR, CCiIF is set at the overflow, or
//! at the underflow counting down (section 17.7.6, CC1IF).
//!
//! In input mode, a channel captures the counter in CCRi at the edges of its
//! input that CCiP selects, every 2^ICiPSC edges, once CCiE is set (section
//! 17.5.3). Each channel reads its own pin or that of the other channel of
//! its pair, CC1 and CC2 or CC3 and CC4 (CCiS). Without a filter, an edge
//! is seen at the first cycle of fMASTER after it. A capture sets CCiIF,
//! and CCiOF if CCiIF was already set. Reading CCRiL clears CCiIF.
//!
//! ICiF selects a filter: "N events are needed to validate a transition on
//! the output", sampled at fSAMPLING, fMASTER or a fraction of it (sections
//! 17.7.9 and 18.6.8, IC1F). The model samples on the cycles of fMASTER
//! that are multiples of fSAMPLING's divider, each sample reading the input
//! as it was just before, and the filter's output, TIiF, takes a new level
//! at the Nth sample in a row that reads it, which is when the edge is
//! seen. A pulse that fewer samples catch is lost. The filter starts at
//! its input's level as the channel starts to capture.
// TODO: measure on hardware: how many cycles an edge takes to be captured,
// which the input's synchroniser adds; where fSAMPLING's samples fall
// against fMASTER's cycles, and what a filter starts from; how long after
// UG the counter steps;
// at which cycle a channel's output changes against the counter; and whether
// the repetition counter counts while UDIS is set.
//!
//! # TIM1's encoder interface and external clock
//!
//! With SMS = 001 to 011 in TIM1_SMCR, the encoder modes, the counter counts
//! the transitions of TI1FP1 and TI2FP2, TI1 and TI2 through their filters
//! and inverted with CC1P and CC2P, while CEN is set (section 17.5.10). Mode
//! 1 counts on TI2's, mode 2 on TI1's and mode 3 on both, each up or down by
//! the other input's level as table 37 gives, and every transition sets DIR,
//! which firmware cannot write then. The count pulses take the place of
//! fMASTER: the prescaler divides them, and the counter goes between 0 and
//! ARR, with an update event at each overflow and underflow. A transition is
//! seen when a capture would see it.
//!
//! In external clock mode 1, SMS = 111, each active edge of TRGI sets TIF
//! and, while CEN is set, is a count pulse in the place of fMASTER (section
//! 17.4.3). TS selects TRGI: TI1F_ED, an edge at each transition of TI1F,
//! or the rises of TI1FP1 or TI2FP2. DIR counts up or down as firmware sets
//! it.
//!
//! The reset, gated and trigger modes, SMS = 100 to 110, take TRGI from TS
//! in the same way, and the counter counts fMASTER through the prescaler
//! (section 17.4.5). In reset mode each active edge of TRGI re-initialises
//! the counter and the prescaler as UG does, with an update event unless
//! UDIS is set, whether CEN is set or not. In gated mode the counter counts
//! while CEN is set and TRGI is high, and stops, keeping its count, while
//! TRGI is low. In trigger mode an active edge of TRGI sets CEN, which
//! starts the counter a CK_PSC cycle later, as a write of CEN does. Each
//! active edge sets TIF, and in gated mode both edges do (section 17.7.6,
//! TIF), with CEN clear too. As the procedures of section 17.4.5 say, the
//! channel of TRGI's input need not be set up: with CCiS at 00 it reads its
//! pin unfiltered.
// TODO: measure on hardware: how many cycles after an edge of TRGI the
// counter resets, starts or stops, which section 17.4.5 puts down to "the
// resynchronization circuit". Section 17.4.5 has reset mode update the
// registers only with URS clear, while section 17.7.1, URS and UDIS, has
// URS select only whether UIF is set, which the model follows.
//!
//! # TIM1's external trigger input
//!
//! ETR, with ECE set in TIM1_ETR, clocks the counter in external clock mode
//! 2, or is TRGI with TS = 111 (sections 17.4.4 and 17.7.4). ETP selects the
//! active edge, the prescaler ETPS passes on every 2^ETPS-th active edge as
//! ETRP, and the filter ETF, with the table of IC1F, makes ETRF of it,
//! sampling as an input capture filter does. A rise of ETRF is a count
//! pulse in the place of fMASTER while the counter counts: with CEN set, and
//! in gated mode while TRGI is high, so that trigger mode on TI1 or TI2 can
//! start a counter that ETR clocks (section 17.4.5). ETRF as TRGI acts as
//! TI1FP1 does. Active edges of ETRP less than four cycles of fMASTER apart
//! are a finding, as ETRP "must be, at most, 1/4 of fMASTER frequency"
//! (section 17.7.4, ETPS).
//!
//! Not modelled, and a fault: external clock mode 2 with the encoder modes,
//! with external clock mode 1, or with ETRF as TRGI, which section 17.7.4,
//! ECE, rules out, the prescaler with the filter or with gated mode on ETRF,
//! where ETRP's level after the prescaler would matter, which the manual
//! does not give, changing TIM1_ETR while the counter runs on it or to run
//! on it, and stopping TIM1's clock while ETR is in use.
// TODO: measure on hardware how many cycles after an edge of ETR the
// counter steps, which section 17.4.4 puts down to "the resynchronization
// circuit on the external trigger signal (ETRP)", and the duty of ETRP with
// the prescaler on.
//!
//! Where the pin carries a clock ([`Drive::Clock`]), its pulses are counted
//! without a wake at each.
//!
//! With the counter enabled, encoder mode needs CC1S and CC2S at 01, as
//! figure 80 has them, edge-aligned counting, and the pins of TI1 and TI2,
//! and external clock mode 1 the CCiS at 01 and the pin of its input, or
//! they fault. The reset, gated and trigger modes need the pin of their
//! input, and its channel with CCiS at 01, or at 00 with bits 7:4 of its
//! CCMRi clear, IC1F's in input mode, or they fault. So do gated mode on
//! TI1F_ED, which section 17.7.3, SMS, rules out, changing SMCR, IC1F or
//! IC2F while the counter runs, and stopping TIM1's clock in any of these
//! modes.
//!
//! A flag raised at one cycle requests its interrupt from the next cycle
//! on: the update interrupt for UIF & UIE, and TIM1's TIF & TIE, and the
//! capture/compare one for any CCiIF & CCiIE.
//!
//! # TIM1's outputs and break
//!
//! With MOE set in TIM1_BKR, a channel with only CCiE set drives OCi as
//! above, one with only CCiNE drives OCiN from OCiREF, not complemented,
//! and the output not enabled is left undriven, or with OSSR set held at
//! its inactive level. With both set, OCi is OCiREF and OCiN its
//! complement, and each goes active only a dead time, from DTR, after it is
//! to, so that a shorter pulse is lost (sections 17.5.7 and 17.7.31, figures
//! 73 to 75). CCiP and CCiNP select the polarities. With MOE clear, the
//! outputs are left undriven, or with OSSI set, for a channel in use, held
//! at their inactive levels and then, after the dead time and two cycles
//! more, at the levels of OISi and OISiN. Channel 4 takes OIS4 at once
//! (section 17.5.8, figures 77 and 78). The outputs act only in output mode.
//!
//! With BKE set, BKIN at its active level, low or with BKP high, clears MOE
//! and sets BIF from the first cycle after it, and while it stays there MOE
//! cannot be set and BIF cannot be cleared. BG clears MOE and sets BIF too.
//! With AOE, the next update event sets MOE again if BKIN is not active
//! (section 17.5.8). BIF & BIE requests the update interrupt.
// TODO: measure on hardware: how much longer the dead time is after MOE
// falls, how soon a break acts on the outputs, and which outputs OSSI holds
// with MOE clear for a channel with CCiE and CCiNE clear, where table 38
// says any and section 17.7.30, OSSI, those with CCiE set.
//!
//! The registers work only while the gate in CLK_PCKENR1 is open. Closing it
//! while the counter runs is a finding, and the timer holds until the gate
//! opens, as it does in Halt mode, which stops fMASTER (RM0016 rev 14
//! section 10.2.2): see [`crate::gate`]. Stopping the clock of a timer with
//! a channel that captures faults, as the model would see the input's edges
//! that the timer missed, and so does stopping TIM1's with BKE set, as the
//! break acts "even if no clock is provided to the timer" (section 17.5.8).
//!
//! Not modelled, and a fault when selected: OPM, which TIM2 and TIM3 lack
//! but whose bit stops the counter (section 18.6.1), changing ICiF while
//! CCiE is set, a counter or CCRi written while the other byte's write makes it
//! pass ARR, ARR written below the counter without preload, ARR = 0, which
//! blocks the counter, changing CCiS while CCiE is set, which the hardware does
//! not take, writing CCRi in capture mode, where it is read-only, a capture
//! from a channel without a pin, and reserved bits and values. On TIM1 too:
//! the internal triggers (ITRi), MSM, TS outside the reset, gated, trigger
//! and external clock modes, a TRGI whose channel has CCiS at 10, ETR on a
//! chip that has it on no pin with the AFR bits the FLASH loaded, and a
//! capture from TRC, the
//! preloaded control bits (CCPC and COMS) and COMG, the write protection
//! that a first write of LOCK other than 0 selects, the break input on a
//! chip whose BKIN is on no pin without a remap, idle levels that make
//! both outputs of a channel active, clearing OCiREF on ETR (OCiCE),
//! switching to centre-aligned mode while the counter runs, changing CMS
//! and DIR at once, and writing the counter while it runs in centre-aligned
//! mode (section 17.3.6). A later write of LOCK leaves it at 0, as the
//! hardware does (section 17.7.30).

use std::iter;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Change, Drive, DriverId, Edges, InputId, Level, NetId, Nets, Wave};
use microsim_core::sim::{Clock, Time, first};
use microsim_core::{Finding, PeripheralFault};
use output::{Control, Output};

use crate::description::ModelledRegister;
use crate::gate::{Gate, Hold};
use crate::remap::{Pin, Route};
use crate::tim4::Layout;

mod output;

/// A register of the timers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Cr1,
    Cr2,
    Smcr,
    Etr,
    Ier,
    Sr1,
    Sr2,
    Egr,
    /// CCMR1 to CCMR4, by channel.
    Ccmr(usize),
    Ccer1,
    Ccer2,
    Cntrh,
    Cntrl,
    /// TIM2's and TIM3's PSCR.
    Pscr,
    /// TIM1's PSCRH and PSCRL.
    Pscrh,
    Pscrl,
    Arrh,
    Arrl,
    Rcr,
    /// CCR1H to CCR4H, by channel.
    Ccrh(usize),
    Ccrl(usize),
    Bkr,
    Dtr,
    Oisr,
}

use Register::*;

/// TIM1's registers, by offset. RM0016 rev 14 table 39.
const TIM1: [(&str, Register, u8); 32] = [
    ("CR1", Cr1, 0x00),
    ("CR2", Cr2, 0x00),
    ("SMCR", Smcr, 0x00),
    ("ETR", Etr, 0x00),
    ("IER", Ier, 0x00),
    ("SR1", Sr1, 0x00),
    ("SR2", Sr2, 0x00),
    ("EGR", Egr, 0x00),
    ("CCMR1", Ccmr(0), 0x00),
    ("CCMR2", Ccmr(1), 0x00),
    ("CCMR3", Ccmr(2), 0x00),
    ("CCMR4", Ccmr(3), 0x00),
    ("CCER1", Ccer1, 0x00),
    ("CCER2", Ccer2, 0x00),
    ("CNTRH", Cntrh, 0x00),
    ("CNTRL", Cntrl, 0x00),
    ("PSCRH", Pscrh, 0x00),
    ("PSCRL", Pscrl, 0x00),
    ("ARRH", Arrh, 0xFF),
    ("ARRL", Arrl, 0xFF),
    ("RCR", Rcr, 0x00),
    ("CCR1H", Ccrh(0), 0x00),
    ("CCR1L", Ccrl(0), 0x00),
    ("CCR2H", Ccrh(1), 0x00),
    ("CCR2L", Ccrl(1), 0x00),
    ("CCR3H", Ccrh(2), 0x00),
    ("CCR3L", Ccrl(2), 0x00),
    ("CCR4H", Ccrh(3), 0x00),
    ("CCR4L", Ccrl(3), 0x00),
    ("BKR", Bkr, 0x00),
    ("DTR", Dtr, 0x00),
    ("OISR", Oisr, 0x00),
];

/// TIM2's registers in the compact layout, by offset. RM0016 rev 14 table
/// 40.
const TIM2: [(&str, Register, u8); 21] = [
    ("CR1", Cr1, 0x00),
    ("IER", Ier, 0x00),
    ("SR1", Sr1, 0x00),
    ("SR2", Sr2, 0x00),
    ("EGR", Egr, 0x00),
    ("CCMR1", Ccmr(0), 0x00),
    ("CCMR2", Ccmr(1), 0x00),
    ("CCMR3", Ccmr(2), 0x00),
    ("CCER1", Ccer1, 0x00),
    ("CCER2", Ccer2, 0x00),
    ("CNTRH", Cntrh, 0x00),
    ("CNTRL", Cntrl, 0x00),
    ("PSCR", Pscr, 0x00),
    ("ARRH", Arrh, 0xFF),
    ("ARRL", Arrl, 0xFF),
    ("CCR1H", Ccrh(0), 0x00),
    ("CCR1L", Ccrl(0), 0x00),
    ("CCR2H", Ccrh(1), 0x00),
    ("CCR2L", Ccrl(1), 0x00),
    ("CCR3H", Ccrh(2), 0x00),
    ("CCR3L", Ccrl(2), 0x00),
];

/// TIM3's registers, by offset. RM0016 rev 14 table 41.
const TIM3: [(&str, Register, u8); 17] = [
    ("CR1", Cr1, 0x00),
    ("IER", Ier, 0x00),
    ("SR1", Sr1, 0x00),
    ("SR2", Sr2, 0x00),
    ("EGR", Egr, 0x00),
    ("CCMR1", Ccmr(0), 0x00),
    ("CCMR2", Ccmr(1), 0x00),
    ("CCER1", Ccer1, 0x00),
    ("CNTRH", Cntrh, 0x00),
    ("CNTRL", Cntrl, 0x00),
    ("PSCR", Pscr, 0x00),
    ("ARRH", Arrh, 0xFF),
    ("ARRL", Arrl, 0xFF),
    ("CCR1H", Ccrh(0), 0x00),
    ("CCR1L", Ccrl(0), 0x00),
    ("CCR2H", Ccrh(1), 0x00),
    ("CCR2L", Ccrl(1), 0x00),
];

/// The modelled registers of a table of registers by offset, with the
/// offsets after CR1 moved up by `gap`.
const fn modelled<const N: usize>(
    table: [(&'static str, Register, u8); N],
    gap: u32,
) -> [ModelledRegister; N] {
    let mut registers = [ModelledRegister { name: "", offset: 0, reset: None }; N];
    let mut index = 0;
    while index < N {
        let (name, _, reset) = table[index];
        let offset = if index == 0 { 0 } else { index as u32 + gap };
        registers[index] = ModelledRegister { name, offset, reset: Some(reset) };
        index += 1;
    }
    registers
}

const TIM1_REGISTERS: [ModelledRegister; 32] = modelled(TIM1, 0);
const TIM2_COMPACT: [ModelledRegister; 21] = modelled(TIM2, 0);
const TIM2_SPACED: [ModelledRegister; 21] = modelled(TIM2, 2);
const TIM3_REGISTERS: [ModelledRegister; 17] = modelled(TIM3, 0);

/// Which of the timers, and where its registers are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// TIM1, the advanced control timer.
    Tim1,
    /// TIM2, whose registers after CR1 are two bytes further on in the
    /// spaced layout, as TIM4's: "In some STM8S and STM8AF devices, TIM2
    /// register locations at offset 0x01 and 0x02 are reserved" (RM0016 rev
    /// 14 section 18.6). A variant of the kind file names the layout.
    Tim2(Layout),
    /// TIM3, without TIM2's third channel.
    Tim3,
}

impl Kind {
    /// The timer's name: "TIM1", "TIM2" or "TIM3".
    pub fn name(self) -> &'static str {
        match self {
            Kind::Tim1 => "TIM1",
            Kind::Tim2(_) => "TIM2",
            Kind::Tim3 => "TIM3",
        }
    }

    /// The kind of the kind file `kind` with variant `variant`.
    pub fn of(kind: &str, variant: Option<&str>) -> Option<Kind> {
        match kind {
            "tim1" => Some(Kind::Tim1),
            "tim2" => Layout::of(variant).map(Kind::Tim2),
            "tim3" => Some(Kind::Tim3),
            _ => None,
        }
    }

    /// The registers the model implements, where the kind has them.
    pub fn registers(self) -> &'static [ModelledRegister] {
        match self {
            Kind::Tim1 => &TIM1_REGISTERS,
            Kind::Tim2(Layout::Compact) => &TIM2_COMPACT,
            Kind::Tim2(Layout::Spaced) => &TIM2_SPACED,
            Kind::Tim3 => &TIM3_REGISTERS,
        }
    }

    /// The number of channels. RM0016 rev 14 sections 17.2 and 18.1.
    pub fn channels(self) -> usize {
        match self {
            Kind::Tim1 => 4,
            Kind::Tim2(_) => 3,
            Kind::Tim3 => 2,
        }
    }

    /// The number of channels with a complementary output, the first ones.
    /// Section 17.2.
    pub fn complementary(self) -> usize {
        match self {
            Kind::Tim1 => 3,
            Kind::Tim2(_) | Kind::Tim3 => 0,
        }
    }

    /// The name of channel `index`'s signal, such as `"TIM2.CH1"`, for the
    /// timer named `timer`.
    pub fn signal(timer: &str, index: usize) -> String {
        format!("{timer}.CH{}", index + 1)
    }

    /// The name of channel `index`'s complementary signal, such as
    /// `"TIM1.CH1N"`, for the timer named `timer`.
    pub fn complementary_signal(timer: &str, index: usize) -> String {
        format!("{timer}.CH{}N", index + 1)
    }

    /// The register at `offset`.
    fn register(self, offset: u32) -> Option<Register> {
        let (table, gap): (&[(&str, Register, u8)], u32) = match self {
            Kind::Tim1 => (&TIM1, 0),
            Kind::Tim2(Layout::Compact) => (&TIM2, 0),
            Kind::Tim2(Layout::Spaced) => (&TIM2, 2),
            Kind::Tim3 => (&TIM3, 0),
        };
        let index = match offset {
            0 => 0,
            _ => usize::try_from(offset.checked_sub(gap)?).ok().filter(|&index| index > 0)?,
        };
        table.get(index).map(|&(_, register, _)| register)
    }

    /// What a fault names the timer as.
    fn faults(self) -> Faults {
        match self {
            Kind::Tim1 => Faults {
                reserved: "setting a reserved bit of TIM1",
                gated: "TIM1 with its clock gated off in CLK_PCKENR1",
                wide: "an access to TIM1 wider than a byte",
                one_pulse: "TIM1's one-pulse mode (OPM)",
            },
            Kind::Tim2(_) | Kind::Tim3 => Faults {
                reserved: "setting a reserved bit of TIM2 or TIM3",
                gated: "TIM2 or TIM3 with its clock gated off in CLK_PCKENR1",
                wide: "an access to TIM2 or TIM3 wider than a byte",
                one_pulse: "TIM2 and TIM3's one-pulse mode bit (OPM)",
            },
        }
    }
}

/// The faults that name the timer.
struct Faults {
    reserved: &'static str,
    gated: &'static str,
    wide: &'static str,
    one_pulse: &'static str,
}

// TIMx_CR1's bits. Sections 17.7.1 and 18.6.1. CMS and DIR are TIM1's.
const ARPE: u8 = 1 << 7;
const CMS: u8 = 0b11 << 5;
const DIR: u8 = 1 << 4;
const OPM: u8 = 1 << 3;
const URS: u8 = 1 << 2;
const UDIS: u8 = 1 << 1;
const CEN: u8 = 1 << 0;
/// UIE, UIF and UG, bit 0 of TIMx_IER, TIMx_SR1 and TIMx_EGR. Sections
/// 17.7.5, 17.7.6 and 17.7.8.
const UPDATE: u8 = 1 << 0;
/// TIM1's COMIE, COMIF and COMG, TIE, TIF and TG, and BIE, BIF and BG.
const COM: u8 = 1 << 5;
const TRIGGER: u8 = 1 << 6;
const BREAK: u8 = 1 << 7;

/// CCiIE, CCiIF, CCiOF and CCiG: bit i + 1 of TIMx_IER, TIMx_SR1, TIMx_SR2
/// and TIMx_EGR for channel i from 0.
const fn channel_bit(channel: usize) -> u8 {
    1 << (channel + 1)
}

// TIMx_CCMRi's fields. Sections 17.7.9 and 18.6.8. OCiCE is TIM1's.
const OCCE: u8 = 1 << 7;
const CCS: u8 = 0b11;
const OCM: u8 = 0b111 << 4;
const OCPE: u8 = 1 << 3;
const ICPSC: u8 = 0b11 << 2;
const ICF: u8 = 0b1111 << 4;

// OCiM's modes. Section 17.7.9.
const FROZEN: u8 = 0b000;
const ACTIVE_ON_MATCH: u8 = 0b001;
const INACTIVE_ON_MATCH: u8 = 0b010;
const TOGGLE: u8 = 0b011;
const FORCE_INACTIVE: u8 = 0b100;
const FORCE_ACTIVE: u8 = 0b101;
const PWM1: u8 = 0b110;
const PWM2: u8 = 0b111;

// CCiE and CCiP, and TIM1's CCiNE and CCiNP, in a channel's half of
// TIMx_CCER1 or TIMx_CCER2. Sections 17.7.13 and 18.6.11.
const CCE: u8 = 1 << 0;
const CCP: u8 = 1 << 1;
const CCNE: u8 = 1 << 2;
const CCNP: u8 = 1 << 3;

// TIM1_SMCR's fields. Section 17.7.3.
const MSM: u8 = 1 << 7;
const TS: u8 = 0b111 << 4;
const SMS: u8 = 0b111;
// TIM1_ETR's bits. Section 17.7.4.
const ETP: u8 = 1 << 7;
const ECE: u8 = 1 << 6;
const ETPS: u8 = 0b11 << 4;
const ETF: u8 = 0b1111;

// TIM1_CR2's bits. Section 17.7.2. MMS selects TRGO, which nothing modelled
// takes.
const MMS: u8 = 0b111 << 4;
const COMS: u8 = 1 << 2;
const CCPC: u8 = 1 << 0;

// TIM1_BKR's bits. Section 17.7.30.
const MOE: u8 = 1 << 7;
const AOE: u8 = 1 << 6;
const BKP: u8 = 1 << 5;
const BKE: u8 = 1 << 4;
const OSSR: u8 = 1 << 3;
const OSSI: u8 = 1 << 2;
const LOCK: u8 = 0b11;

/// What a finding of the input capture names as having noticed it.
const BY: &str = "a timer's input capture";
/// What reports ETRP faster than ETR's input allows.
const BY_ETR: &str = "TIM1's external trigger (ETRP)";

/// A capture/compare channel.
#[derive(Clone, Debug)]
struct Channel {
    ccmr: u8,
    /// CCiE and CCiP, as bits 0 and 1.
    ccer: u8,
    /// CCRi as firmware reads and writes it: the preload register.
    ccr: u16,
    /// The active register, which the counter is compared with, and which
    /// a capture fills.
    ccr_now: u16,
    /// The high byte of a write of CCRi, until the low byte comes.
    ccr_high: Option<u8>,
    /// CCRiH was read in capture mode, and CCRi waits for CCRiL to be read.
    frozen: bool,
    /// OCiREF.
    reference: bool,
    /// Edges counted by the input prescaler.
    edges: u32,
    /// The filtered input, TIiF, while the channel captures through a
    /// filter.
    filtered: Option<Filtered>,
    /// OCi, and OCiN on the channels that have it.
    main: Output,
    complementary: Option<Output>,
}

/// The output of a channel's input filter, TIiF: its level, and the first
/// cycle from which a sample may begin to change it. No sample taken before
/// that does.
#[derive(Clone, Copy, Debug)]
struct Filtered {
    level: Level,
    from: u64,
}

/// Count pulses that a clock on a pin gives, which are not looked at one by
/// one: how many there are by a cycle, and the cycle of the n-th, follow from
/// the clock. A pulse is at the first cycle after its edge.
#[derive(Clone, Copy, Debug)]
struct Pulses {
    /// TI1 or TI2, by index, or none for ETR.
    source: Option<usize>,
    pin: Pin,
    /// What the pin reads, and its active edges, of which every `every`-th is
    /// a pulse. There were `before` since the last pulse.
    wave: Wave,
    edges: Edges,
    every: u64,
    before: u64,
    /// The time after which the edges have not been counted.
    from: Time,
    /// The last cycle by which the pin carries nothing else.
    until: u64,
}

impl Pulses {
    /// The cycle of the `n`-th pulse to come, counting from 1.
    fn nth(&self, n: u64, clock: &Clock) -> Option<u64> {
        let time = self.edges.nth_after(self.from, n * self.every - self.before)?;
        Some(clock.edge_at_or_after(time + Time::from_ps(1)))
    }
}

/// fSAMPLING's divider of fMASTER, and the samples N in a row at a new level
/// that change the filter's output, for ICiF in `ccmr`, if it filters.
/// Sections 17.7.9 and 18.6.8, IC1F.
fn filter(ccmr: u8) -> Option<(u64, u32)> {
    filter_of((ccmr & ICF) >> 4)
}

/// As [`filter`], for the four bits of ICiF or of ETF, which share their
/// table (section 17.7.4, ETF).
fn filter_of(code: u8) -> Option<(u64, u32)> {
    let (divider, samples) = match code {
        0b0000 => return None,
        0b0001 => (1, 2),
        0b0010 => (1, 4),
        0b0011 => (1, 8),
        0b0100 => (2, 6),
        0b0101 => (2, 8),
        0b0110 => (4, 6),
        0b0111 => (4, 8),
        0b1000 => (8, 6),
        0b1001 => (8, 8),
        0b1010 => (16, 5),
        0b1011 => (16, 6),
        0b1100 => (16, 8),
        0b1101 => (32, 5),
        0b1110 => (32, 6),
        _ => (32, 8),
    };
    Some((divider, samples))
}

impl Channel {
    fn output(&self) -> bool {
        self.ccmr & CCS == 0
    }

    fn mode(&self) -> u8 {
        (self.ccmr & OCM) >> 4
    }

    fn enabled(&self) -> bool {
        self.ccer & CCE != 0
    }

    /// OCiREF in PWM mode, or as it is, with the counter at `cnt` counting
    /// down if `down`. Section 17.7.9, OC1M.
    fn compare(&mut self, cnt: u16, down: bool) {
        let ccr = self.ccr_now;
        match self.mode() {
            PWM1 => self.reference = if down { cnt <= ccr } else { cnt < ccr },
            PWM2 => self.reference = if down { cnt > ccr } else { cnt >= ccr },
            _ => {}
        }
    }
}

/// The timer's registers and counter.
#[derive(Clone, Debug)]
pub struct Regs {
    kind: Kind,
    base: u32,
    gate: Gate,
    /// The update and the capture/compare IRQs.
    irqs: [u32; 2],
    /// CR1 without DIR, which `down` holds.
    cr1: u8,
    cr2: u8,
    ier: u8,
    sr1: u8,
    sr2: u8,
    cnt: u16,
    /// The counter counts down: DIR, which the hardware sets in
    /// centre-aligned mode.
    down: bool,
    /// CNTRL as the read of CNTRH buffered it.
    cnt_low: Option<u8>,
    /// The preload registers, as firmware reads and writes them.
    psc: u16,
    arr: u16,
    /// The high byte of a write of PSCR or ARR, until the low byte comes.
    psc_high: Option<u8>,
    arr_high: Option<u8>,
    /// The active registers, which the counter uses.
    psc_now: u16,
    arr_now: u16,
    /// RCR, and the repetition counter.
    rcr: u8,
    repetitions: u8,
    bkr: u8,
    dtr: u8,
    oisr: u8,
    /// LOCK, as the first write of BKR left it.
    lock: Option<u8>,
    /// The break input is at its active level, with BKE set.
    breaking: bool,
    /// MOE as the outputs last took it.
    moe_was: bool,
    channels: Vec<Channel>,
    /// The pins of TI1 to TI4, which the channels' inputs read, and of
    /// BKIN, by the AFR bits.
    routes: Pins,
    /// The pins of TI1 to TI4 with the AFR bits the FLASH loaded, which the
    /// timer reads through their inputs.
    pins: [Option<Pin>; 4],
    /// The pin of BKIN with them.
    bkin: Option<Pin>,
    /// The cycle at which each flag of TIMx_SR1 that is set went from clear.
    raised_at: [u64; 8],
    /// The cycle of the counter's next tick while it runs.
    next_tick: Option<u64>,
    /// CK_PSC cycles the prescaler had counted when the counter stopped,
    /// or in encoder mode, the count pulses since the counter's last step.
    prescaled: u64,
    /// TIM1_SMCR.
    smcr: u8,
    /// In encoder mode and external clock mode 1, the levels of TI1F and
    /// TI2F as last taken, high if set.
    levels: Option<[bool; 2]>,
    /// The cycle up to which the inputs' edges were looked at.
    seen: u64,
    /// The cycle up to which the count pulses of a clock on a pin were
    /// counted, which can be the one before `seen`: see [`Pulses`].
    pulsed: u64,
    /// When an input was last found unclear, for a finding once.
    unclear: Option<Time>,
    /// TIM1_ETR.
    etr: u8,
    /// The pin of ETR, with the AFR bits the FLASH loaded.
    etr_pin: Option<Pin>,
    /// The output of ETR's filter, while ETR is in use through one.
    etr_filtered: Option<Filtered>,
    /// ETRF, after ETP's polarity, high if set, while ETR is in use and
    /// without its prescaler.
    etrf: Option<bool>,
    /// The active edges of ETR that its prescaler has counted since the last
    /// of ETRP.
    etr_edges: u32,
    /// The cycle of the last active edge of ETRP, and whether it came too
    /// soon after the one before it.
    etrp_at: Option<u64>,
    etrp_fast: bool,
    /// Findings to report.
    findings: Vec<Finding<()>>,
}

pub type Timer = Async<Regs>;

/// The pins a timer reads, by the AFR bits of OPT2: see [`crate::remap`].
#[derive(Clone, Debug, Default)]
pub struct Pins {
    /// Those of TI1 to TI4, which the channels' inputs read.
    pub inputs: [Route; 4],
    /// That of TIM1's BKIN.
    pub bkin: Route,
    /// That of TIM1's ETR.
    pub etr: Route,
}

/// The timer `kind` at `base`, behind `gate`, requesting the update and
/// capture/compare IRQs `irqs`.
///
/// It drives `drivers`: one on the net of each channel's output, then one on
/// the net of each complementary output. It reads `pins`.
pub fn new(
    kind: Kind,
    base: u32,
    gate: Gate,
    irqs: [u32; 2],
    drivers: [&[DriverId]; 2],
    pins: Pins,
) -> Timer {
    let [main, complementary] = drivers;
    assert_eq!(main.len(), kind.channels(), "a driver for each channel");
    assert_eq!(complementary.len(), kind.complementary(), "one for each complementary output");
    let channel = |(index, &driver): (usize, &DriverId)| Channel {
        ccmr: 0,
        ccer: 0,
        ccr: 0,
        ccr_now: 0,
        ccr_high: None,
        frozen: false,
        reference: false,
        edges: 0,
        filtered: None,
        main: Output::new(driver),
        complementary: complementary.get(index).map(|&driver| Output::new(driver)),
    };
    let regs = Regs {
        kind,
        base,
        gate,
        irqs,
        cr1: 0,
        cr2: 0,
        ier: 0,
        sr1: 0,
        sr2: 0,
        cnt: 0,
        down: false,
        cnt_low: None,
        psc: 0,
        arr: 0xFFFF,
        psc_high: None,
        arr_high: None,
        psc_now: 0,
        arr_now: 0xFFFF,
        rcr: 0,
        repetitions: 0,
        bkr: 0,
        dtr: 0,
        oisr: 0,
        lock: None,
        breaking: false,
        moe_was: false,
        channels: main.iter().enumerate().map(channel).collect(),
        routes: pins,
        pins: [None; 4],
        bkin: None,
        raised_at: [0; 8],
        next_tick: None,
        prescaled: 0,
        smcr: 0,
        levels: None,
        seen: 0,
        pulsed: 0,
        unclear: None,
        etr: 0,
        etr_pin: None,
        etr_filtered: None,
        etrf: None,
        etr_edges: 0,
        etrp_at: None,
        etrp_fast: false,
        findings: Vec::new(),
    };
    Async::new(regs, behaviour)
}

/// Wake at each event of the counter, at each change of an input that
/// captures, and when a raised flag starts to request its interrupt. Drive
/// the channels' outputs as they are then.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        // The inputs are taken in at an edge of fMASTER, with all that has
        // changed by then.
        cx.edge().await;
        let (wake, inputs, drives) = cx.access(|regs, bus| {
            regs.sync(bus.cycle, bus.nets, bus.clock);
            (regs.next_wake(bus.cycle, bus.nets, bus.clock), regs.inputs(), regs.drives(bus.cycle))
        });
        for (driver, drive) in drives {
            cx.drive(driver, drive);
        }
        for finding in cx.regs(|regs| std::mem::take(&mut regs.findings)) {
            cx.report(finding);
        }
        let cycle = cx.now();
        for &pin in &inputs {
            let (time, level) = cx
                .nets(|nets, clock| nets.reading_stretch_at(pin.input, clock.time_of_edge(cycle)));
            if cx.regs(|regs| regs.unclear.is_none_or(|seen| seen < time))
                && let Some(finding) = Finding::unclear_input(level, pin.net, time, BY)
            {
                cx.regs(|regs| regs.unclear = Some(time));
                cx.report(finding);
            }
        }
        // The edges of a clock are at cycles that `wake` has, if they matter.
        // They are at others once fMASTER changes.
        let clock = (!inputs.is_empty()).then(|| cx.clock_changed());
        let changes = inputs.into_iter().map(|pin| cx.wave_changed(pin.net));
        let waits = iter::once(cx.written()).chain(clock).chain(changes);
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// Cycles per counter tick. Sections 17.3.3 and 18.2.
    fn period(&self) -> u64 {
        match self.kind {
            Kind::Tim1 => u64::from(self.psc_now) + 1,
            Kind::Tim2(_) | Kind::Tim3 => 1 << self.psc_now,
        }
    }

    fn centre_aligned(&self) -> bool {
        self.cr1 & CMS != 0
    }

    /// The direction of the counter's next tick: centre-aligned, up from 0
    /// and down from ARR.
    fn next_down(&self) -> bool {
        match self.centre_aligned() {
            true if self.cnt == 0 => false,
            true if self.cnt >= self.arr_now => true,
            _ => self.down,
        }
    }

    /// The ticks from the next to the counter's overflow or underflow,
    /// counting down if `down`.
    fn ticks_to_end(&self, down: bool) -> u64 {
        let (cnt, arr) = (u64::from(self.cnt), u64::from(self.arr_now));
        match (self.centre_aligned(), down) {
            (false, false) => arr - cnt + 1,
            (false, true) => cnt + 1,
            (true, false) => arr - cnt,
            (true, true) => cnt,
        }
    }

    // ---- counting ----

    /// The next event of the counter: the cycle of the tick, and the ticks
    /// to it from the next. It is the overflow or underflow, or a match of
    /// a channel in output mode. With `pulses`, they clock the counter.
    fn next_event(&self, pulses: Option<&Pulses>, clock: &Clock) -> Option<(u64, u64)> {
        match pulses {
            Some(_) if !self.counting() => return None,
            None if self.next_tick.is_none() => return None,
            _ => {}
        }
        let down = self.next_down();
        let (cnt, arr) = (self.cnt, self.arr_now);
        let matches = self.channels.iter().filter(|c| c.output()).filter_map(|c| {
            let ccr = c.ccr_now;
            match down {
                false => (ccr > cnt && ccr <= arr).then(|| u64::from(ccr - cnt)),
                true => (ccr < cnt).then(|| u64::from(cnt - ccr)),
            }
        });
        let end = self.ticks_to_end(down);
        let ticks = matches.chain(iter::once(end)).min().expect("the end is one");
        let at = match pulses {
            Some(pulses) => pulses.nth(ticks * self.period() - self.prescaled, clock)?,
            None => self.next_tick? + (ticks - 1) * self.period(),
        };
        Some((at, ticks))
    }

    /// Count the ticks up to `cycle`, which comes before the next event.
    fn advance(&mut self, cycle: u64) {
        if let Some(next) = self.next_tick
            && next <= cycle
        {
            let ticks = (cycle - next) / self.period() + 1;
            self.step(ticks);
            self.next_tick = Some(next + ticks * self.period());
        }
    }

    /// Step the counter by `ticks` ticks, which do not reach its next event.
    fn step(&mut self, ticks: u64) {
        self.down = self.next_down();
        match self.down {
            false => self.cnt += ticks as u16,
            true => self.cnt -= ticks as u16,
        }
    }

    // ---- a clock on a pin ----

    /// The count pulses after cycle `pulsed`, if they are the edges of a clock
    /// that can be counted by arithmetic, for a look up to cycle `to`.
    ///
    /// It has to clock the counter through ETR, or through TI1 or TI2 in
    /// external clock mode 1, and do nothing else: not go through a filter or
    /// be captured. TI1F_ED has a pulse at both edges, which are followed. So
    /// are those of a clock too fast for each pulse to be seen, or for ETRP.
    fn pulses(&self, nets: &Nets, clock: &Clock, to: u64) -> Option<Pulses> {
        let ti1_ed = (self.smcr & TS) >> 4 == 0b100;
        let (source, pin, inverted, every) = if self.etr & ECE != 0
            || self.external_clock() && self.etr_trgi()
        {
            let every = 1 << ((self.etr & ETPS) >> 4);
            let pin = self.etr_input().filter(|_| self.etr_filtered.is_none())?;
            (None, pin, self.etr & ETP != 0, every)
        } else {
            let index = self.trigger().filter(|_| self.external_clock() && !ti1_ed)?;
            let pin = self.listened(index).flatten()?;
            let captured = (0..self.channels.len()).any(|i| self.input(i).flatten() == Some(pin));
            if captured || self.channels[index].filtered.is_some() {
                return None;
            }
            (Some(index), pin, self.channels[index].ccer & CCP != 0, 1)
        };
        let from = clock.time_of_edge(self.pulsed);
        let (times, wave) = nets.reading_wave_at(pin.input, from);
        // As the clock starts, its level can change without an edge of its own.
        if times.start >= from {
            return None;
        }
        let edges = wave.edges_to(if inverted { Level::Low } else { Level::High })?;
        let half = wave.clock()?.half_period().as_ps();
        let cycle = clock.longest_cycle(self.pulsed, to.max(self.pulsed + 1)).as_ps();
        let slow = match source {
            Some(_) => half >= cycle,
            // Section 17.7.4, ETPS: ETRP at most at a quarter of fMASTER.
            None => half.saturating_mul(2 * every) >= 4 * cycle,
        };
        let until = match times.end {
            end if end >= clock.time_of_edge(to) => u64::MAX,
            end => clock.edge_at_or_after(end + Time::from_ps(1)) - 1,
        };
        let before = u64::from(self.etr_edges);
        let from = from - Time::from_ps(1);
        let pulses = Pulses { source, pin, wave, edges, every, before, from, until };
        (slow && until > self.pulsed).then_some(pulses)
    }

    /// Take `pulses` up to `cycle`, and give how many there are, which the
    /// counter has yet to count.
    fn take_pulses(&mut self, pulses: &Pulses, cycle: u64, clock: &Clock) -> u64 {
        let last = clock.time_of_edge(cycle) - Time::from_ps(1);
        let edges = pulses.before + pulses.edges.between(pulses.from, last);
        let count = edges / pulses.every;
        self.pulsed = cycle;
        let high = pulses.wave.at(last) == Level::High;
        match pulses.source {
            Some(index) => {
                if let Some(levels) = &mut self.levels {
                    levels[index] = high;
                }
            }
            None => {
                self.etr_edges = (edges % pulses.every) as u32;
                self.etrf = self.etrf.map(|_| high != (self.etr & ETP != 0));
            }
        }
        if count > 0 {
            let at = |n| pulses.nth(n, clock).expect("the pulse was counted");
            if pulses.source.is_none() {
                self.etrp(at(1), pulses.pin.net, clock);
                if count > 1 {
                    (self.etrp_at, self.etrp_fast) = (Some(at(count)), false);
                }
            }
            if self.external_clock() {
                self.raise(TRIGGER, at(1));
            }
        }
        count
    }

    /// Count `pulses` up to `cycle`, which comes before the next event.
    fn advance_pulses(&mut self, pulses: &Pulses, cycle: u64, clock: &Clock) {
        let counting = self.counting();
        let count = self.take_pulses(pulses, cycle, clock);
        if counting {
            let count = self.prescaled + count;
            self.prescaled = count % self.period();
            self.step(count / self.period());
        }
    }

    /// The next of `pulses` if it does more than count: with TIF clear and
    /// TIE set it requests the interrupt, and too soon after the last it is a
    /// finding.
    fn next_pulse(&self, pulses: &Pulses, clock: &Clock) -> Option<u64> {
        let requests = self.external_clock() && self.ier & !self.sr1 & TRIGGER != 0;
        let last = self.etrp_at.filter(|_| pulses.source.is_none());
        let at = pulses.nth(1, clock)?;
        (requests || last.is_some_and(|last| at < last + 4)).then_some(at)
    }

    /// Catch up with every event of the counter, every change of the break
    /// input and every edge of an input at or before `cycle`, in the order
    /// they came.
    pub fn sync(&mut self, cycle: u64, nets: &Nets, clock: &Clock) {
        self.start_filters(nets, clock);
        loop {
            let pulses = self.pulses(nets, clock, cycle);
            let pulses = pulses.as_ref();
            // The cycle up to which the pulses are counted, and not followed.
            let until = pulses.map_or(0, |pulses| pulses.until.min(cycle));
            let last = if pulses.is_some() { until } else { cycle };
            let event = self.next_event(pulses, clock).filter(|&(at, _)| at <= last);
            let brake = self.next_break(nets, clock, cycle);
            let edges = self.next_edges(nets, clock, cycle, pulses);
            let etr = self.next_etr(nets, clock, cycle, pulses);
            // The inputs' changes at the same cycle go together, as the
            // cycle they come at is all that is seen of them.
            let brake_at = brake.map(|(at, ..)| at);
            let change = brake_at.into_iter().chain(edges.as_ref().map(|e| e.0)).chain(etr).min();
            match (event, change) {
                // An input's change comes before a count pulse at its cycle,
                // as it can start the counter.
                (Some((at, ticks)), _)
                    if change.is_none_or(|change| at + u64::from(until > 0) <= change) =>
                {
                    if let Some(pulses) = pulses {
                        self.take_pulses(pulses, at, clock);
                        self.prescaled = 0;
                    }
                    self.tick(at, ticks);
                }
                (_, Some(at)) => {
                    self.advance(at);
                    if let Some(pulses) = pulses {
                        self.advance_pulses(pulses, until.min(at - 1), clock);
                    }
                    // Whether the clock's pulses at this cycle are left.
                    let left = at <= until;
                    if let Some((_, onset, active)) = brake.filter(|b| b.0 == at) {
                        self.change_break(at, onset, active);
                    }
                    if let Some((_, edges)) = edges.filter(|e| e.0 == at) {
                        for (channel, count) in edges.into_iter().enumerate() {
                            for _ in 0..count {
                                self.edge(channel, at);
                            }
                        }
                        self.change_filters(at, nets, clock);
                        let clocked = pulses.filter(|_| left).and_then(|p| p.source);
                        self.encode(at, nets, clock, clocked);
                    }
                    if etr == Some(at) {
                        self.change_etr(at, nets, clock);
                    }
                    self.seen = at;
                    self.pulsed = if left { at - 1 } else { at };
                }
                _ => {
                    self.advance(cycle);
                    if let Some(pulses) = pulses {
                        self.advance_pulses(pulses, until, clock);
                    }
                    self.settle_filters(cycle, nets, clock);
                    (self.seen, self.pulsed) = (cycle, cycle);
                    return;
                }
            }
        }
    }

    /// The tick at `cycle` that is an event, `ticks` ticks from the next.
    fn tick(&mut self, cycle: u64, ticks: u64) {
        let down = self.next_down();
        let end = ticks == self.ticks_to_end(down);
        // Whether the end is an overflow, in centre-aligned mode at ARR.
        let overflow = end && !down;
        let arr = self.arr_now;
        self.down = down;
        match (end, self.centre_aligned(), down) {
            (false, _, false) => self.cnt += ticks as u16,
            (false, _, true) => self.cnt -= ticks as u16,
            (true, false, false) => {
                self.cnt = 0;
                self.counter_end(cycle);
            }
            (true, false, true) => {
                // Section 17.3.5: "the auto-reload is updated before the
                // counter is reloaded".
                self.counter_end(cycle);
                self.cnt = self.arr_now;
            }
            (true, true, _) => {
                self.cnt = if down { 0 } else { arr };
                self.counter_end(cycle);
            }
        }
        if self.centre_aligned() {
            self.down = self.next_down();
        }
        if self.next_tick.is_some() {
            self.next_tick = Some(cycle + self.period());
        }
        let (cnt, down, cms) = (self.cnt, self.down, self.cr1 & CMS);
        // Section 17.7.1, CMS: in centre-aligned mode 1 the flags are set
        // counting down, in mode 2 counting up, and in mode 3 both ways.
        let flags = match cms >> 5 {
            0b00 | 0b11 => true,
            0b01 => down,
            _ => !down,
        };
        for index in 0..self.channels.len() {
            let channel = &mut self.channels[index];
            if !channel.output() {
                continue;
            }
            if cnt == channel.ccr_now {
                match channel.mode() {
                    ACTIVE_ON_MATCH => channel.reference = true,
                    INACTIVE_ON_MATCH => channel.reference = false,
                    TOGGLE => channel.reference = !channel.reference,
                    _ => {}
                }
                if flags {
                    self.raise(channel_bit(index), cycle);
                }
            } else if self.kind == Kind::Tim1
                && channel.ccr_now > arr
                && end
                && (overflow || cms == 0)
            {
                // Section 17.7.6, CC1IF: "When the contents of TIMx_CCRi are
                // greater than the contents of TIMx_ARR, the CCiIF bit goes
                // high on the counter overflow (in up-counting and
                // up/down-counting modes) or underflow (in down-counting
                // mode)". Figure 71 sets it at the overflow whatever CMS is.
                self.raise(channel_bit(index), cycle);
            }
            self.channels[index].compare(cnt, down);
        }
        self.refresh(cycle);
    }

    /// An overflow or underflow at `cycle`, which is an update event unless
    /// UDIS is set, once the repetition counter has run down. Section
    /// 17.3.7.
    fn counter_end(&mut self, cycle: u64) {
        if self.repetitions > 0 {
            self.repetitions -= 1;
            return;
        }
        self.repetitions = self.rcr;
        if self.cr1 & UDIS == 0 {
            self.update();
            self.raise(UPDATE, cycle);
        }
    }

    /// An update event: the active registers take the preload values, but
    /// those whose high byte waits for its low byte. Without preload, ARR
    /// and CCRi hold theirs already.
    fn update(&mut self) {
        // Section 17.5.8: "If the AOE bit in the TIM1_BKR register is set,
        // the MOE bit is automatically set again at the next UEV", unless
        // the break input is active.
        if self.bkr & AOE != 0 && !self.breaking {
            self.bkr |= MOE;
        }
        self.psc_now = self.psc;
        if self.arr_high.is_none() {
            self.arr_now = self.arr;
        }
        for channel in &mut self.channels {
            if channel.output() && channel.ccr_high.is_none() {
                channel.ccr_now = channel.ccr;
            }
        }
    }

    /// Set `flag` of TIMx_SR1 at `cycle`. One that is set already goes on
    /// requesting its interrupt.
    fn raise(&mut self, flag: u8, cycle: u64) {
        if self.sr1 & flag == 0 {
            self.sr1 |= flag;
            self.raised_at[flag.trailing_zeros() as usize] = cycle;
        }
    }

    /// What stopping the timer's clock does to it. See [`crate::gate`].
    fn hold(&self) -> Hold {
        if self.break_input().is_some() {
            Hold::Unstoppable("stopping TIM1's clock with its break enabled (BKE)")
        } else if self.etr_used() {
            Hold::Unstoppable("stopping TIM1's clock with its external trigger (ETR) in use")
        } else if self.encoder_mode() {
            Hold::Unstoppable("stopping TIM1's clock in encoder mode")
        } else if self.external_clock() {
            Hold::Unstoppable("stopping TIM1's clock in external clock mode 1")
        } else if self.trigger().is_some() {
            Hold::Unstoppable("stopping TIM1's clock in its reset, gated or trigger mode")
        } else if (0..self.channels.len()).any(|index| self.input(index).is_some()) {
            Hold::Unstoppable("stopping the clock of a timer with a channel that captures")
        } else if self.cr1 & CEN != 0 {
            Hold::Working(self.kind.name())
        } else {
            Hold::Idle
        }
    }

    // ---- inputs ----

    /// The pin channel `index` captures from, while it captures.
    fn input(&self, index: usize) -> Option<Option<Pin>> {
        let channel = &self.channels[index];
        if channel.output() || !channel.enabled() {
            return None;
        }
        // CCiS = 01 maps ICi on its own TIi, and 10 on the other input of
        // its pair: CC1 on TI2, CC2 on TI1, CC3 on TI4 and CC4 on TI3.
        // Sections 17.7.9 to 17.7.12.
        let pin = match channel.ccmr & CCS {
            0b01 => index,
            _ => index ^ 1,
        };
        Some(self.pins[pin])
    }

    /// Whether TIM1 is in one of the encoder modes, SMS = 001 to 011.
    /// Section 17.7.3.
    fn encoder_mode(&self) -> bool {
        (1..=3).contains(&(self.smcr & SMS))
    }

    /// Whether TIM1 is in external clock mode 1, SMS = 111.
    fn external_clock(&self) -> bool {
        self.smcr & SMS == 0b111
    }

    /// Whether TIM1 is in its reset, gated or trigger mode, SMS = 100 to
    /// 110.
    fn triggered(&self) -> bool {
        (0b100..=0b110).contains(&(self.smcr & SMS))
    }

    /// In the reset, gated, trigger and external clock modes, SMS = 100 to
    /// 111, the input that TS selects for TRGI: 0 for TI1F_ED and TI1FP1, 1
    /// for TI2FP2. Section 17.7.3.
    fn trigger(&self) -> Option<usize> {
        match (self.smcr & SMS, (self.smcr & TS) >> 4) {
            (0b100..=0b111, 0b100 | 0b101) => Some(0),
            (0b100..=0b111, 0b110) => Some(1),
            _ => None,
        }
    }

    /// Whether the slave mode controller reads TI1 or TI2, by `index`: in
    /// encoder mode both, and otherwise the one TS selects for TRGI.
    fn slaved(&self, index: usize) -> bool {
        (self.encoder_mode() && index < 2) || self.trigger() == Some(index)
    }

    /// TRGI's level, TI1FP1, TI2FP2 or ETRF as TS selects it, high if set.
    fn trgi(&self) -> bool {
        if self.etr_trgi() {
            return self.etrf == Some(true);
        }
        let (Some(index), Some(levels)) = (self.trigger(), self.levels) else { return false };
        levels[index] != (self.channels[index].ccer & CCP != 0)
    }

    /// Whether TRGI is ETRF, TS = 111, in a mode that reads TRGI.
    fn etr_trgi(&self) -> bool {
        (self.smcr & SMS) >= 0b100 && (self.smcr & TS) >> 4 == 0b111
    }

    /// Whether ETR is in use: in external clock mode 2, with ECE set, or as
    /// TRGI. Section 17.7.4.
    fn etr_used(&self) -> bool {
        self.etr & ECE != 0 || self.etr_trgi()
    }

    /// The pin of ETR, while ETR is in use.
    fn etr_input(&self) -> Option<Pin> {
        self.etr_pin.filter(|_| self.etr_used())
    }

    /// Whether the counter counts the pulses it is given: with CEN set, and
    /// in gated mode while TRGI is high.
    fn counting(&self) -> bool {
        self.cr1 & CEN != 0 && (self.smcr & SMS != 0b101 || self.trgi())
    }

    /// The pin channel `index`'s input stage reads, while the channel
    /// captures, or while the slave mode controller reads it with CCiS =
    /// 01, or in the reset, gated and trigger modes with CCiS = 00 too.
    fn listened(&self, index: usize) -> Option<Option<Pin>> {
        let ccs = self.channels[index].ccmr & CCS;
        let mapped = ccs == 0b01 || (ccs == 0b00 && self.triggered());
        let slaved = self.slaved(index) && mapped;
        self.input(index).or_else(|| slaved.then(|| self.pins[index]))
    }

    /// The pins of the inputs that capture or that the encoder reads, and of
    /// the break input while it is enabled.
    fn inputs(&self) -> Vec<Pin> {
        let pins = (0..self.channels.len()).filter_map(|index| self.listened(index).flatten());
        let mut pins: Vec<_> = pins.collect();
        // The channels that share an input are of a pair, next to each
        // other.
        pins.dedup();
        pins.extend(self.break_input());
        pins.extend(self.etr_input());
        pins
    }

    // ---- break ----

    /// The pin of the break input, while BKE enables it.
    fn break_input(&self) -> Option<Pin> {
        self.bkin.filter(|_| self.bkr & BKE != 0)
    }

    /// Whether `level` on BKIN is the break's active one: low, or high with
    /// BKP set. Section 17.7.30.
    fn break_level(&self, level: Level) -> bool {
        level == if self.bkr & BKP != 0 { Level::High } else { Level::Low }
    }

    /// The first cycle after the changes seen and at or before `cycle` at
    /// which the enabled break input goes active or inactive, with whether
    /// it went active then and whether it is active after it.
    fn next_break(&self, nets: &Nets, clock: &Clock, cycle: u64) -> Option<(u64, bool, bool)> {
        let input = self.break_input()?.input;
        let (from, to) = (clock.time_of_edge(self.seen), clock.time_of_edge(cycle));
        let mut changes = nets.reading_changes_in(input, from..to);
        let Change { time, to: level, .. } =
            changes.find(|change| self.break_level(change.to) != self.breaking)?;
        let at = clock.edge_at_or_after(time + Time::from_ps(1));
        let last = nets.reading_before(input, clock.time_of_edge(at));
        Some((at, self.break_level(level), self.break_level(last)))
    }

    /// The break input at `cycle`: it went active if `onset`, and is active
    /// after it if `active`.
    fn change_break(&mut self, cycle: u64, onset: bool, active: bool) {
        if onset {
            self.brake(cycle);
        }
        self.breaking = active;
    }

    /// A break at `cycle`, from BKIN or BG: MOE clears and BIF is set.
    /// Section 17.5.8.
    fn brake(&mut self, cycle: u64) {
        self.bkr &= !MOE;
        self.raise(BREAK, cycle);
        self.refresh(cycle);
    }

    /// Take the break input as it is at `cycle`, after BKE or BKP changed:
    /// it acts on its level (section 17.5.8).
    fn sample_break(&mut self, nets: &Nets, clock: &Clock, cycle: u64) {
        let active = self.break_input().is_some_and(|pin| {
            self.break_level(nets.reading_at(pin.input, clock.time_of_edge(cycle)))
        });
        if active && !self.breaking {
            self.brake(cycle);
        }
        self.breaking = active;
    }

    // ---- outputs ----

    /// Aim the channels' outputs at what OCiREF, CCERi, BKR and OISR make
    /// them, from `cycle` on. RM0016 rev 14 table 38 and section 17.5.8.
    fn refresh(&mut self, cycle: u64) {
        let moe = self.main_outputs();
        let falls = self.moe_was && !moe;
        self.moe_was = moe;
        // Section 17.5.8: "because of the resynchronization on MOE, the
        // deadtime duration is a bit longer than usual (around two 2 ck_tim
        // clock cycles)" while MOE is clear.
        // TODO: measure on hardware how much longer the dead time is after
        // MOE falls.
        let resync = if moe { 0 } else { 2 };
        let dead_time = output::dead_time(self.dtr) + resync;
        let (bkr, oisr) = (self.bkr, self.oisr);
        for (index, channel) in self.channels.iter_mut().enumerate() {
            let ccer = channel.ccer;
            // OISi and OISiN are levels, high if set (section 17.7.32), and
            // active as the polarity makes them.
            let idle = |bit: usize, polarity: u8| (oisr & 1 << bit != 0) != (ccer & polarity != 0);
            let control = Control {
                moe,
                ossi: bkr & OSSI != 0,
                ossr: bkr & OSSR != 0,
                enabled: ccer & CCE != 0,
                enabled_n: ccer & CCNE != 0,
                reference: channel.reference,
                idle: idle(2 * index, CCP),
                idle_n: idle(2 * index + 1, CCNP),
                dead_time,
            };
            let [(main, delay), (complementary, delay_n)] = match channel.output() {
                true => output::targets(control, channel.complementary.is_some()),
                false => [(None, 0); 2],
            };
            channel.main.aim(main, delay, cycle);
            if let Some(output) = &mut channel.complementary {
                if falls {
                    channel.main.restart(cycle);
                    output.restart(cycle);
                }
                output.aim(complementary, delay_n, cycle);
            }
        }
    }

    /// The first cycle after the edges seen and at or before `cycle` at
    /// which a capturing input has an edge of its polarity, or a filter's
    /// output changes, with the edges of each channel then. The edges among
    /// `pulses` are left out.
    fn next_edges(
        &self,
        nets: &Nets,
        clock: &Clock,
        cycle: u64,
        pulses: Option<&Pulses>,
    ) -> Option<(u64, Vec<u32>)> {
        // An edge at a time from that of cycle `seen` on is seen after it,
        // and one before the time of `cycle` by then.
        let (from, to) = (clock.time_of_edge(self.seen), clock.time_of_edge(cycle));
        let wanted = |index: usize| {
            let falling = self.channels[index].ccer & CCP != 0;
            if falling { (Level::High, Level::Low) } else { (Level::Low, Level::High) }
        };
        let edges = |index: usize| {
            let input = self.input(index).flatten()?.input;
            if self.channels[index].filtered.is_some() {
                return None;
            }
            let wanted = wanted(index);
            let edges = nets.reading_changes_in(input, from..to);
            let edges = edges.filter(move |change| (change.from, change.to) == wanted);
            Some(edges.map(move |change| clock.edge_at_or_after(change.time + Time::from_ps(1))))
        };
        let flip = |index: usize| {
            self.next_flip(index, nets, clock, cycle).filter(|&(at, _)| at > self.seen)
        };
        // A change either way of an unfiltered TI1 or TI2 that the slave
        // mode controller reads.
        let encoded = |index: usize| {
            let input = self.slaved(index).then(|| self.listened(index))???.input;
            if self.channels[index].filtered.is_some() {
                return None;
            }
            let from = match pulses.filter(|pulses| pulses.source == Some(index)) {
                Some(pulses) => from.max(clock.time_of_edge(pulses.until.min(cycle))),
                None => from,
            };
            let change = nets.reading_changes_in(input, from..to).next()?;
            Some(clock.edge_at_or_after(change.time + Time::from_ps(1)))
        };
        let unfiltered = (0..self.channels.len()).filter_map(|i| edges(i)?.next());
        let filtered = (0..self.channels.len()).filter_map(|i| flip(i).map(|(at, _)| at));
        let encoded = (0..self.channels.len()).filter_map(encoded);
        let earliest = unfiltered.chain(filtered).chain(encoded).min()?;
        let counts = (0..self.channels.len())
            .map(|index| match (edges(index), flip(index)) {
                _ if self.input(index).is_none() => 0,
                (Some(cycles), _) => cycles.filter(|&at| at == earliest).count() as u32,
                (None, Some((at, level))) if at == earliest => {
                    let before = self.channels[index].filtered.map(|filter| filter.level);
                    u32::from(before.map(|before| (before, level)) == Some(wanted(index)))
                }
                (None, _) => 0,
            })
            .collect();
        Some((earliest, counts))
    }

    /// Start the filters of the channels that capture through one, and stop
    /// those of the others. A filter starts at its input's level, from the
    /// cycle after the edges seen.
    fn start_filters(&mut self, nets: &Nets, clock: &Clock) {
        let seen = self.seen;
        for index in 0..self.channels.len() {
            let input = self.listened(index).flatten().map(|pin| pin.input);
            let channel = &mut self.channels[index];
            match (input, filter(channel.ccmr)) {
                (Some(input), Some(_)) if channel.filtered.is_none() => {
                    let level = nets.reading_before(input, clock.time_of_edge(seen + 1));
                    channel.filtered = Some(Filtered { level, from: seen + 1 });
                }
                (Some(_), Some(_)) => {}
                _ => channel.filtered = None,
            }
        }
        self.start_etr(nets, clock);
        let clocked = self.encoder_mode() || self.trigger().is_some();
        self.levels = match clocked {
            true => Some(self.levels.unwrap_or_else(|| self.encoded(seen, nets, clock))),
            false => None,
        };
    }

    /// Start ETR's filter and ETRF, while ETR is in use, after the changes
    /// seen, or stop them.
    fn start_etr(&mut self, nets: &Nets, clock: &Clock) {
        let Some(pin) = self.etr_input() else {
            (self.etr_filtered, self.etrf, self.etr_edges, self.etrp_at) = (None, None, 0, None);
            return;
        };
        let from = self.seen + 1;
        let read = |cycle| nets.reading_before(pin.input, clock.time_of_edge(cycle));
        if filter_of(self.etr & ETF).is_some() && self.etr_filtered.is_none() {
            self.etr_filtered = Some(Filtered { level: read(from), from });
        }
        // Without the prescaler, ETRF is ETR through the filter and ETP. With
        // it, only its active edges are known.
        if self.etr & ETPS == 0 && self.etrf.is_none() {
            let level = self.etr_filtered.map_or_else(|| read(self.seen), |filter| filter.level);
            self.etrf = Some((level == Level::High) != (self.etr & ETP != 0));
        }
    }

    /// The first cycle after the changes seen and at or before `cycle` at
    /// which ETR, while it is in use, changes, or its filter's output does.
    /// The changes among `pulses` are left out.
    fn next_etr(
        &self,
        nets: &Nets,
        clock: &Clock,
        cycle: u64,
        pulses: Option<&Pulses>,
    ) -> Option<u64> {
        let input = self.etr_input()?.input;
        let pulses = pulses.filter(|pulses| pulses.source.is_none());
        let counted = pulses.map_or(0, |pulses| pulses.until.min(cycle));
        let from = clock.time_of_edge(self.seen.max(counted));
        let to = clock.time_of_edge(cycle);
        let change = nets.reading_changes_in(input, from..to).next();
        let change = change.map(|change| clock.edge_at_or_after(change.time + Time::from_ps(1)));
        let flip = self.next_etr_flip(nets, clock, cycle).map(|(at, _)| at);
        let flip = flip.filter(|&at| at > self.seen);
        change.into_iter().chain(flip).min()
    }

    /// Act on the changes of ETR seen at `cycle`, the first after those seen
    /// before. Section 17.4.4, figure 47.
    ///
    /// ETP selects the active edge, and the prescaler, ETPS, makes ETRP of
    /// every 2^ETPS-th. ETRP's active edges must come at most at a quarter
    /// of fMASTER (section 17.7.4, ETPS), or it is a finding. Without a
    /// filter, ETRF is ETRP, and with one, which ETR's prescaler must be off
    /// for, ETRF takes a new level as an input capture filter does.
    fn change_etr(&mut self, cycle: u64, nets: &Nets, clock: &Clock) {
        let Some(pin) = self.etr_input() else { return };
        let from = clock.time_of_edge(self.seen.max(self.pulsed));
        let to = clock.time_of_edge(cycle);
        let inverted = self.etr & ETP != 0;
        let active = if inverted { Level::Low } else { Level::High };
        let changes: Vec<Change> = nets.reading_changes_in(pin.input, from..to).collect();
        for change in changes {
            let rise = change.to == active && change.from != active;
            if rise {
                self.etr_edges = (self.etr_edges + 1) % (1 << ((self.etr & ETPS) >> 4));
                if self.etr_edges != 0 {
                    continue;
                }
                self.etrp(cycle, pin.net, clock);
            }
            if self.etr_filtered.is_some() {
                continue;
            }
            match self.etrf {
                Some(_) => self.change_etrf(cycle, change.to == active),
                None if rise => self.etrf_edge(cycle, true),
                None => {}
            }
        }
        if let Some((at, level)) = self.next_etr_flip(nets, clock, cycle)
            && at == cycle
        {
            self.etr_filtered = Some(Filtered { level, from: cycle + 1 });
            self.change_etrf(cycle, (level == Level::High) != inverted);
        }
    }

    /// An active edge of ETRP at `cycle`, a finding if it comes less than
    /// four cycles of fMASTER after the one before it.
    fn etrp(&mut self, cycle: u64, net: NetId, clock: &Clock) {
        let fast = self.etrp_at.is_some_and(|last| cycle - last < 4);
        if fast && !self.etrp_fast {
            let time = clock.time_of_edge(cycle);
            self.findings.push(Finding::clock_frequency(net, time, BY_ETR));
        }
        self.etrp_fast = fast;
        self.etrp_at = Some(cycle);
    }

    /// ETRF at `cycle`, high if `high`, acting if it changed.
    fn change_etrf(&mut self, cycle: u64, high: bool) {
        if self.etrf != Some(high) {
            self.etrf = Some(high);
            self.etrf_edge(cycle, high);
        }
    }

    /// An edge of ETRF at `cycle`, a rise, its active edge, if `rise`. As
    /// TRGI, it is a trigger as an edge of TI1 or TI2 would be. In external
    /// clock mode 2 a rise is a count pulse, while the counter counts.
    fn etrf_edge(&mut self, cycle: u64, rise: bool) {
        if self.etr_trgi() && (rise || self.smcr & SMS == 0b101) {
            self.trigger_edge(cycle);
        }
        if self.etr & ECE != 0 && rise && self.counting() {
            self.pulse(cycle);
        }
    }

    /// The levels of TI1F and TI2F at `cycle`, the filters' outputs, or
    /// without a filter what the inputs read just before it.
    fn encoded(&self, cycle: u64, nets: &Nets, clock: &Clock) -> [bool; 2] {
        [0, 1].map(|index| {
            let level = match (self.channels[index].filtered, self.pins[index]) {
                (Some(filtered), _) => filtered.level,
                (None, Some(pin)) => nets.reading_before(pin.input, clock.time_of_edge(cycle)),
                (None, None) => Level::Low,
            };
            level == Level::High
        })
    }

    /// Act on the transitions of TI1F and TI2F at `cycle` that the slave
    /// mode controller reads.
    ///
    /// In encoder mode, each transition of TI1FP1 or TI2FP2 sets DIR, as
    /// table 37 of RM0016 rev 14 section 17.5.10 says, whichever input the
    /// counter counts on, and one on an input it counts on is a count
    /// pulse. That is while CEN is set. Otherwise TRGI has an active edge
    /// at each transition of TI1F for TI1F_ED, and at the rises of TI1FP1
    /// and TI2FP2, and in gated mode at both edges: see [`Self::trigger_edge`].
    /// The prescaler divides the pulses. Those of input `clocked` are
    /// counted elsewhere.
    // TODO: check on hardware what TI1 and TI2 changing at the same cycle
    // do, which table 37 assumes they do not. The model takes TI1's
    // transition first.
    fn encode(&mut self, cycle: u64, nets: &Nets, clock: &Clock, clocked: Option<usize>) {
        let Some(mut levels) = self.levels else { return };
        let now = self.encoded(cycle, nets, clock);
        for index in 0..2 {
            if levels[index] == now[index] || clocked == Some(index) {
                continue;
            }
            levels[index] = now[index];
            self.levels = Some(levels);
            // TIiFPi is TIiF, inverted with CCiP (figure 64).
            let polarity = |index: usize| self.channels[index].ccer & CCP != 0;
            let (ti1, ti2) = (levels[0] != polarity(0), levels[1] != polarity(1));
            if let Some(trigger) = self.trigger() {
                let active = match (self.smcr & SMS, (self.smcr & TS) >> 4) {
                    (0b101, _) | (_, 0b100) => true,
                    _ => [ti1, ti2][trigger],
                };
                if trigger == index && active {
                    self.trigger_edge(cycle);
                }
                continue;
            }
            if self.cr1 & CEN == 0 {
                continue;
            }
            // Table 37: on TI1, up on a rise with TI2FP2 low and on a fall
            // with it high, and on TI2, up on a rise with TI1FP1 high and on
            // a fall with it low.
            let up = if index == 0 { ti1 != ti2 } else { ti1 == ti2 };
            self.down = !up;
            let counted = match self.smcr & SMS {
                0b001 => index == 1,
                0b010 => index == 0,
                _ => true,
            };
            if counted {
                self.pulse(cycle);
            }
        }
    }

    /// An active edge of TRGI at `cycle`, which sets TIF. Sections 17.4.3
    /// and 17.4.5.
    ///
    /// In reset mode it re-initialises the counter and the prescaler as UG
    /// does. In gated mode, where both edges are active, the counter
    /// counts from it while CEN is set and TRGI is high, and stops while
    /// TRGI is low. In trigger mode it sets CEN, which starts the counter.
    /// In external clock mode 1 it is a count pulse while CEN is set.
    fn trigger_edge(&mut self, cycle: u64) {
        self.raise(TRIGGER, cycle);
        match self.smcr & SMS {
            0b100 => {
                self.generate_update(cycle);
                self.refresh(cycle);
            }
            0b101 if self.cr1 & CEN == 0 => {}
            0b101 if self.trgi() => self.start_counter(cycle),
            0b101 => self.stop_counter(cycle),
            0b110 if self.cr1 & CEN == 0 => {
                self.cr1 |= CEN;
                self.start_counter(cycle);
            }
            0b110 => {}
            _ if self.cr1 & CEN != 0 => self.pulse(cycle),
            _ => {}
        }
    }

    /// Start the counter at `cycle` on fMASTER, if it is stopped: it steps a
    /// CK_PSC cycle later, less what the prescaler had counted. Section 17.3.
    fn start_counter(&mut self, cycle: u64) {
        // In external clock mode 2, ETRF clocks the counter.
        if self.next_tick.is_none() && self.etr & ECE == 0 {
            self.next_tick = Some(cycle + self.period() - self.prescaled);
        }
    }

    /// Stop the counter at `cycle`, keeping what the prescaler has counted.
    fn stop_counter(&mut self, cycle: u64) {
        if let Some(next) = self.next_tick.take() {
            self.prescaled = cycle + self.period() - next;
        }
    }

    /// A count pulse at `cycle`, which the prescaler divides.
    fn pulse(&mut self, cycle: u64) {
        self.prescaled += 1;
        if self.prescaled == self.period() {
            self.prescaled = 0;
            self.tick(cycle, 1);
        }
    }

    /// Change the output of each filter that changes at `cycle`.
    fn change_filters(&mut self, cycle: u64, nets: &Nets, clock: &Clock) {
        for index in 0..self.channels.len() {
            if let Some((at, level)) = self.next_flip(index, nets, clock, cycle)
                && at == cycle
            {
                self.channels[index].filtered = Some(Filtered { level, from: cycle + 1 });
            }
        }
    }

    /// The first cycle up to `cycle` at which the output of channel `index`'s
    /// filter changes, with its new level.
    ///
    /// The filter samples its input at fSAMPLING, on the cycles of fMASTER
    /// that are multiples of its divider, and changes its output once N
    /// samples in a row read a new level. A sample at a cycle reads what
    /// the input read just before it, as an edge without a filter is seen
    /// at the cycle after it.
    fn next_flip(
        &self,
        index: usize,
        nets: &Nets,
        clock: &Clock,
        cycle: u64,
    ) -> Option<(u64, Level)> {
        let channel = &self.channels[index];
        let input = self.listened(index).flatten()?.input;
        channel.filtered?.sample(filter(channel.ccmr)?, input, nets, clock, cycle).ok()
    }

    /// As [`Self::next_flip`], for ETR's filter.
    fn next_etr_flip(&self, nets: &Nets, clock: &Clock, cycle: u64) -> Option<(u64, Level)> {
        let input = self.etr_input()?.input;
        self.etr_filtered?.sample(filter_of(self.etr & ETF)?, input, nets, clock, cycle).ok()
    }

    /// The filters in use, with how each samples and its input. The last is
    /// ETR's.
    fn filters(&mut self) -> impl Iterator<Item = (&mut Filtered, (u64, u32), InputId)> {
        let inputs: [_; 4] = std::array::from_fn(|index| {
            (index < self.channels.len()).then(|| self.listened(index).flatten()).flatten()
        });
        let etr = self.etr_input();
        let channels = self.channels.iter_mut().zip(inputs).filter_map(|(channel, pin)| {
            Some((channel.filtered.as_mut()?, filter(channel.ccmr)?, pin?.input))
        });
        let etf = filter_of(self.etr & ETF);
        let etr = self.etr_filtered.as_mut().and_then(|filter| Some((filter, etf?, etr?.input)));
        channels.chain(etr)
    }

    /// Note how far the filters have come by `cycle`, by which none changes
    /// its output any more.
    fn settle_filters(&mut self, cycle: u64, nets: &Nets, clock: &Clock) {
        for (filter, sampling, input) in self.filters() {
            if let Err(from) = filter.sample(sampling, input, nets, clock, cycle) {
                filter.from = from;
            }
        }
    }
}

impl Filtered {
    /// Take the samples up to cycle `to`, one every `divider` cycles, of
    /// `input`. The first cycle at which `samples` in a row have read a new
    /// level, with that level, or else the first cycle from which a sample may
    /// still begin to change the output.
    fn sample(
        self,
        (divider, samples): (u64, u32),
        input: InputId,
        nets: &Nets,
        clock: &Clock,
        to: u64,
    ) -> Result<(u64, Level), u64> {
        let align = |cycle: u64| cycle.next_multiple_of(divider);
        let read = |sample: u64| nets.reading_before(input, clock.time_of_edge(sample));
        let mut sample = align(self.from);
        while sample <= to {
            let new = read(sample);
            if new == self.level {
                // The first sample that can read otherwise is the first
                // after the input's next change.
                let times = clock.time_of_edge(sample)..clock.time_of_edge(to);
                let change = nets.reading_changes_in(input, times).next();
                sample = align(change.map_or(to + 1, |change| {
                    clock.edge_at_or_after(change.time + Time::from_ps(1))
                }));
                continue;
            }
            let last = sample + u64::from(samples - 1) * divider;
            let run = (1..samples).map(|k| sample + u64::from(k) * divider);
            match run.take_while(|&at| at <= to).find(|&at| read(at) != new) {
                Some(broken) => sample = broken,
                None if last <= to => return Ok((last, new)),
                None => break,
            }
        }
        Err(sample)
    }

    /// The first cycle at which the output can change, as `input` reads so far
    /// and stays. The samples to come decide whether it does: those of a clock
    /// too fast for the filter never pass it, so that there is no saying when
    /// it next changes.
    fn earliest(
        self,
        (divider, samples): (u64, u32),
        input: InputId,
        nets: &Nets,
        clock: &Clock,
    ) -> Option<u64> {
        let mut sample = self.from.next_multiple_of(divider);
        let time = clock.time_of_edge(sample);
        if nets.reading_before(input, time) == self.level {
            let change = nets.reading_changes_in(input, time..).next()?;
            let seen = clock.edge_at_or_after(change.time + Time::from_ps(1));
            sample = seen.next_multiple_of(divider);
        }
        Some(sample + u64::from(samples - 1) * divider)
    }
}

impl Regs {
    /// An edge of channel `index`'s input at `cycle`, which the input
    /// prescaler counts.
    fn edge(&mut self, index: usize, cycle: u64) {
        let channel = &mut self.channels[index];
        channel.edges += 1;
        let every = 1 << ((channel.ccmr & ICPSC) >> 2);
        if channel.edges.is_multiple_of(every) {
            self.capture(index, cycle);
        }
    }

    /// Capture the counter in CCRi of channel `index` at `cycle`.
    fn capture(&mut self, index: usize, cycle: u64) {
        let bit = channel_bit(index);
        if self.sr1 & bit != 0 {
            self.sr2 |= bit;
        }
        let channel = &mut self.channels[index];
        channel.ccr_now = self.cnt;
        if !channel.frozen {
            channel.ccr = self.cnt;
        }
        self.raise(bit, cycle);
    }

    // ---- waking ----

    /// The cycle after `cycle` at which something happens without a
    /// register access: the counter's next event, a change of an input that
    /// is seen then, the earliest change of a filter's output, a raised flag
    /// that starts to request its interrupt, or an output at the end of its
    /// dead time. The timer must be synced to `cycle`.
    fn next_wake(&mut self, cycle: u64, nets: &Nets, clock: &Clock) -> Option<u64> {
        let end = clock.time_of_edge(cycle);
        let pulses = self.pulses(nets, clock, cycle);
        let pulses = pulses.as_ref();
        let clocked = pulses.map(|pulses| pulses.pin);
        let followed = self.inputs().into_iter().filter(|&pin| Some(pin) != clocked);
        let changes = followed.filter_map(|pin| {
            let change = nets.reading_changes_in(pin.input, end..).next()?;
            Some(clock.edge_at_or_after(change.time + Time::from_ps(1)))
        });
        let flips = self
            .filters()
            .filter_map(|(filter, sampling, input)| filter.earliest(sampling, input, nets, clock))
            .min();
        let enabled = self.sr1 & self.ier;
        let pending = (0..8)
            .filter(|&bit| enabled & 1 << bit != 0 && self.raised_at[bit] >= cycle)
            .map(|bit| self.raised_at[bit] + 1);
        let outputs =
            self.channels.iter().flat_map(|c| iter::once(&c.main).chain(&c.complementary));
        let dead_times = outputs.filter_map(|output| output.pending(cycle));
        let pulse = pulses.and_then(|pulses| self.next_pulse(pulses, clock));
        let event = self.next_event(pulses, clock).map(|(at, _)| at);
        let next = event.into_iter().chain(pulse).chain(changes).chain(flips);
        next.chain(pending).chain(dead_times).min()
    }

    /// Whether the main outputs are enabled: MOE on TIM1, which TIM2 and
    /// TIM3 lack.
    fn main_outputs(&self) -> bool {
        self.kind != Kind::Tim1 || self.bkr & MOE != 0
    }

    /// The drivers of the outputs whose drive changes at `cycle`, with the
    /// new drive.
    fn drives(&mut self, cycle: u64) -> Vec<(DriverId, Drive)> {
        let mut changed = Vec::new();
        for channel in &mut self.channels {
            let polarities = [channel.ccer & CCP != 0, channel.ccer & CCNP != 0];
            let outputs = iter::once(&mut channel.main).chain(&mut channel.complementary);
            for (output, polarity) in outputs.zip(polarities) {
                let drive = output.drive(cycle, polarity);
                if drive != output.driven {
                    output.driven = drive;
                    changed.push((output.driver, drive));
                }
            }
        }
        changed
    }

    // ---- registers ----

    fn unmodelled(&self, what: &'static str) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what })
    }

    /// Fault if `value` sets a bit outside `bits`.
    fn reserved(&self, value: u8, bits: u8) -> Result<(), PeripheralFault> {
        match value & !bits {
            0 => Ok(()),
            _ => self.unmodelled(self.kind.faults().reserved),
        }
    }

    /// The bits of the channels' flags in TIMx_SR1 and TIMx_SR2.
    fn channel_bits(&self) -> u8 {
        (0..self.channels.len()).map(channel_bit).fold(0, |bits, bit| bits | bit)
    }

    /// The bits of TIMx_IER, TIMx_SR1 and TIMx_EGR.
    fn event_bits(&self) -> u8 {
        let tim1 = if self.kind == Kind::Tim1 { BREAK | TRIGGER | COM } else { 0 };
        UPDATE | self.channel_bits() | tim1
    }

    #[expect(clippy::too_many_lines, reason = "one match over the timer's registers")]
    fn write_register(
        &mut self,
        register: Register,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match register {
            Cr1 => self.write_cr1(value, cx)?,
            Cr2 => {
                self.reserved(value, MMS | COMS | CCPC)?;
                if value & (COMS | CCPC) != 0 {
                    return self.unmodelled("TIM1's preloaded control bits (CCPC and COMS)");
                }
                self.cr2 = value;
            }
            Smcr => self.write_smcr(value)?,
            Etr => self.write_etr(value)?,
            Ier => {
                self.reserved(value, self.event_bits())?;
                self.ier = value;
            }
            // rc_w0: writing 0 clears a flag. Other bits are left alone, as
            // firmware commonly clears a flag by writing its complement.
            Sr1 => {
                // Section 17.5.8: "the status flag BIF cannot be cleared"
                // while the break input is active.
                let kept = if self.breaking { BREAK } else { 0 };
                self.sr1 &= value | kept | !self.event_bits();
            }
            Sr2 => self.sr2 &= value | !self.channel_bits(),
            Egr => {
                self.reserved(value, self.event_bits())?;
                if value & COM != 0 {
                    return self.unmodelled("TIM1's commutation event (COMG)");
                }
                if value & UPDATE != 0 {
                    self.generate_update(cx.cycle);
                }
                for index in 0..self.channels.len() {
                    if value & channel_bit(index) != 0 {
                        self.generate_capture_compare(index, cx.cycle);
                    }
                }
                // Section 17.7.8, TG: "The TIF flag is set".
                if value & TRIGGER != 0 {
                    self.raise(TRIGGER, cx.cycle);
                }
                // Section 17.7.8, BG: "The MOE bit is cleared and BIF flag is
                // set".
                if value & BREAK != 0 {
                    self.brake(cx.cycle);
                }
            }
            Ccmr(index) => self.write_ccmr(index, value)?,
            Ccer1 => {
                let bits = self.ccer_bits();
                self.reserved(value, bits | bits << 4)?;
                self.write_ccer(0, value & 0x0F)?;
                self.write_ccer(1, value >> 4)?;
            }
            Ccer2 => {
                let bits = self.ccer_bits();
                let fourth = if self.kind == Kind::Tim1 { (CCE | CCP) << 4 } else { 0 };
                self.reserved(value, bits | fourth)?;
                self.write_ccer(2, value & 0x0F)?;
                self.write_ccer(3, value >> 4)?;
            }
            Cntrh => self.write_cnt(u16::from(value) << 8 | self.cnt & 0xFF)?,
            Cntrl => self.write_cnt(self.cnt & 0xFF00 | u16::from(value))?,
            Pscr => {
                // RM0016 rev 14 section 18.6.15 gives PSC[3:0] and calls bits
                // 7:3 reserved. Section 18.2 has four bits, to divide by up to
                // 32768.
                self.reserved(value, 0x0F)?;
                self.psc = value.into();
            }
            Pscrh => self.psc_high = Some(value),
            Pscrl => {
                let high = self.psc_high.take().unwrap_or((self.psc >> 8) as u8);
                self.psc = u16::from(high) << 8 | u16::from(value);
            }
            Arrh => self.arr_high = Some(value),
            Arrl => {
                let high = self.arr_high.take().unwrap_or((self.arr >> 8) as u8);
                let arr = u16::from(high) << 8 | u16::from(value);
                if arr == 0 {
                    return self.unmodelled("an auto-reload value of 0, which blocks the counter");
                }
                self.arr = arr;
                if self.cr1 & ARPE == 0 {
                    self.load_arr()?;
                }
            }
            // Section 17.7.21: the repetition counter takes RCR at the next
            // update event.
            Rcr => self.rcr = value,
            Ccrh(index) => {
                if !self.channels[index].output() {
                    return self.unmodelled("writing CCRi of a timer channel in capture mode");
                }
                self.channels[index].ccr_high = Some(value);
            }
            Ccrl(index) => {
                let (cnt, down) = (self.cnt, self.down);
                let channel = &mut self.channels[index];
                if !channel.output() {
                    return self.unmodelled("writing CCRi of a timer channel in capture mode");
                }
                let high = channel.ccr_high.take().unwrap_or((channel.ccr >> 8) as u8);
                channel.ccr = u16::from(high) << 8 | u16::from(value);
                if channel.ccmr & OCPE == 0 {
                    channel.ccr_now = channel.ccr;
                    channel.compare(cnt, down);
                }
            }
            Bkr => {
                // Section 17.7.30, LOCK: "The LOCK bits can be written only
                // once after reset. Once the TIM1_BKR register has been
                // written, their content is frozen until the next reset."
                if *self.lock.get_or_insert(value & LOCK) != 0 {
                    return self.unmodelled("TIM1's write protection (LOCK)");
                }
                if value & BKE != 0 && self.bkin.is_none() {
                    return self.unmodelled("TIM1's break input without a pin");
                }
                let old = self.bkr;
                // Section 17.5.8: "the MOE bit cannot be set while the break
                // input is active".
                let moe = if self.breaking { 0 } else { MOE };
                self.bkr = value & !LOCK & (moe | !MOE);
                if (old ^ self.bkr) & (BKE | BKP) != 0 {
                    self.sample_break(cx.nets, cx.clock, cx.cycle);
                }
            }
            Dtr => self.dtr = value,
            Oisr => {
                self.reserved(value, 0x7F)?;
                self.oisr = value;
            }
        }
        Ok(())
    }

    /// The bits of a channel's half of TIMx_CCERi.
    fn ccer_bits(&self) -> u8 {
        match self.kind {
            Kind::Tim1 => CCE | CCP | CCNE | CCNP,
            Kind::Tim2(_) | Kind::Tim3 => CCE | CCP,
        }
    }

    /// ARR without preload: the active register takes it at once.
    fn load_arr(&mut self) -> Result<(), PeripheralFault> {
        if self.arr < self.cnt {
            return self.unmodelled("a timer's ARR set below its counter without preload");
        }
        self.arr_now = self.arr;
        Ok(())
    }

    fn write_cr1(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let faults = self.kind.faults();
        match self.kind {
            Kind::Tim1 => self.reserved(value, ARPE | CMS | DIR | OPM | URS | UDIS | CEN)?,
            Kind::Tim2(_) | Kind::Tim3 => self.reserved(value, ARPE | OPM | URS | UDIS | CEN)?,
        }
        if value & OPM != 0 {
            return self.unmodelled(faults.one_pulse);
        }
        let (old_centre, new_centre) = (self.centre_aligned(), value & CMS != 0);
        if self.cr1 & CMS != value & CMS && !old_centre {
            // Section 17.7.1, CMS: "It is not allowed to switch from
            // edge-aligned mode to center-aligned mode while the counter is
            // enabled (CEN = 1)".
            if self.cr1 & CEN != 0 {
                return self
                    .unmodelled("switching TIM1 to centre-aligned mode while the counter runs");
            }
            // Section 17.3.6: "the DIR and CMS bits must not be changed at
            // the same time by the software".
            if (value & DIR != 0) != self.down {
                return self.unmodelled("changing TIM1's CMS and DIR at once");
            }
        }
        if value & ARPE == 0 && self.arr != self.arr_now {
            self.load_arr()?;
        }
        // DIR is read-only in centre-aligned and encoder mode (section
        // 17.7.1).
        if !new_centre && !self.encoder_mode() {
            self.down = value & DIR != 0;
        }
        let old = std::mem::replace(&mut self.cr1, value & !DIR);
        let cycle = cx.cycle;
        match (old & CEN != 0, value & CEN != 0) {
            // In encoder mode and external clock mode 1 the count pulses
            // clock the counter, and in gated mode it counts only while
            // TRGI is high.
            (false, true) if self.encoder_mode() || self.external_clock() => {}
            (false, true) if self.smcr & SMS == 0b101 && !self.trgi() => {}
            (false, true) => self.start_counter(cycle),
            (true, false) => self.stop_counter(cycle),
            _ => {}
        }
        Ok(())
    }

    fn write_smcr(&mut self, value: u8) -> Result<(), PeripheralFault> {
        self.reserved(value, MSM | TS | SMS)?;
        if value & MSM != 0 {
            return self.unmodelled("TIM1's master/slave mode (MSM)");
        }
        match (value & SMS, (value & TS) >> 4) {
            (0b100..=0b111, 0b000..=0b011) => {
                return self.unmodelled("TIM1's internal triggers (ITRi)");
            }
            // Section 17.7.3, SMS: "Trigger gated mode must not be used if
            // TI1F_ED is selected as the trigger input (TS = 100)".
            (0b101, 0b100) => return self.unmodelled("TIM1's gated mode on TI1F_ED"),
            (0b100..=0b111, _) | (_, 0b000) => {}
            _ => return self.unmodelled("TIM1's trigger selection (TS) without a trigger mode"),
        }
        // Section 17.7.3, TS: "These bits must only be changed when they are
        // not used".
        if value != self.smcr && self.cr1 & CEN != 0 {
            return self.unmodelled("changing TIM1's SMCR while the counter runs");
        }
        self.smcr = value;
        Ok(())
    }

    /// TIM1_ETR. The model starts ETR's filter and prescaler again, so a
    /// change while the counter runs on ETR faults.
    fn write_etr(&mut self, value: u8) -> Result<(), PeripheralFault> {
        let used = self.etr_used() || value & ECE != 0;
        if value != self.etr && used && self.cr1 & CEN != 0 {
            return self.unmodelled("changing TIM1's ETR while the counter runs");
        }
        self.etr = value;
        (self.etr_filtered, self.etrf, self.etr_edges) = (None, None, 0);
        Ok(())
    }

    /// What ETR needs, in use: its pin, external clock mode 2 without the
    /// encoder modes and external clock mode 1 (section 17.7.4, ECE) and
    /// without ETRF as TRGI, which section 17.7.4 rules out, and ETRF's
    /// level where it matters, which is not known with ETR's prescaler: for
    /// a filter, and for gated mode on ETRF.
    fn check_etr(&self) -> Result<(), PeripheralFault> {
        if !self.etr_used() {
            return Ok(());
        }
        let ece = self.etr & ECE != 0;
        let prescaled = self.etr & ETPS != 0;
        let what = if self.etr_pin.is_none() {
            "TIM1's external trigger (ETR) without a pin"
        } else if ece && self.encoder_mode() {
            "TIM1's external clock mode 2 in encoder mode"
        } else if ece && self.external_clock() {
            "TIM1's external clock modes 1 and 2 at once"
        } else if ece && self.etr_trgi() {
            "TIM1's external clock mode 2 with ETRF as TRGI"
        } else if prescaled && self.etr & ETF != 0 {
            "TIM1's ETR prescaler and filter at once"
        } else if prescaled && self.etr_trgi() && self.smcr & SMS == 0b101 {
            "TIM1's gated mode on ETRF with ETR's prescaler"
        } else {
            return Ok(());
        };
        self.unmodelled(what)
    }

    /// That encoder mode and external clock mode 1 with the counter enabled
    /// have what the model needs: in encoder mode, edge-aligned counting
    /// (section 17.7.1, CMS: "Encoder mode ... must be disabled in
    /// center-aligned mode"), channels 1 and 2 mapped on TI1 and TI2, as
    /// figure 80 has them, and the pins of TI1 and TI2. In external clock
    /// mode 1, the channel of the input mapped on it, as step 1 of section
    /// 17.4.3's procedure has it, and its pin.
    ///
    /// The reset, gated and trigger modes need the pin of TRGI's input, with
    /// the counter enabled or not, and its channel either mapped on it or
    /// with CCiS = 00 and the bits of the filter, bits 7:4 of CCMRi in input
    /// mode, clear, as section 17.4.5's procedures leave CCiS and set ICiF.
    fn check_slave_mode(&self) -> Result<(), PeripheralFault> {
        if let Some(index) = self.trigger().filter(|_| self.triggered()) {
            if self.pins[index].is_none() {
                return self.unmodelled(
                    "TIM1's reset, gated or trigger mode without the pin of TI1 or TI2",
                );
            }
            let ccmr = self.channels[index].ccmr;
            return match ccmr & CCS {
                0b01 => Ok(()),
                0b00 if ccmr & ICF == 0 => Ok(()),
                _ => self.unmodelled(
                    "TIM1's TRGI from a channel on the other input or in output mode with OCiM set",
                ),
            };
        }
        if self.cr1 & CEN == 0 {
            return Ok(());
        }
        if let Some(index) = self.trigger().filter(|_| self.external_clock()) {
            if self.channels[index].ccmr & CCS != 0b01 {
                return self
                    .unmodelled("TIM1's external clock mode 1 with CC1S or CC2S other than 01");
            }
            if self.pins[index].is_none() {
                return self
                    .unmodelled("TIM1's external clock mode 1 without the pin of TI1 or TI2");
            }
            return Ok(());
        }
        if !self.encoder_mode() {
            return Ok(());
        }
        if self.centre_aligned() {
            return self.unmodelled("TIM1's encoder mode in centre-aligned mode");
        }
        if self.channels[..2].iter().any(|channel| channel.ccmr & CCS != 0b01) {
            return self.unmodelled("TIM1's encoder mode with CC1S or CC2S other than 01");
        }
        if self.pins[..2].contains(&None) {
            return self.unmodelled("TIM1's encoder mode without the pin of TI1 or TI2");
        }
        Ok(())
    }

    fn write_cnt(&mut self, cnt: u16) -> Result<(), PeripheralFault> {
        if cnt > self.arr_now {
            return self.unmodelled("a timer's counter set above its ARR");
        }
        if self.centre_aligned() && self.cr1 & CEN != 0 {
            // Section 17.3.6: "Writing to the counter while running in
            // center-aligned mode is not recommended as it can lead to
            // unexpected results."
            return self.unmodelled("writing TIM1's counter while it runs centre-aligned");
        }
        self.cnt = cnt;
        Ok(())
    }

    fn write_ccmr(&mut self, index: usize, value: u8) -> Result<(), PeripheralFault> {
        let (cnt, down) = (self.cnt, self.down);
        let tim1 = self.kind == Kind::Tim1;
        let channel = &self.channels[index];
        if channel.enabled() && value & CCS != channel.ccmr & CCS {
            return self.unmodelled("changing a timer channel's CCiS while CCiE is set");
        }
        match value & CCS {
            0b00 if tim1 => {
                if value & OCCE != 0 {
                    return self.unmodelled("clearing TIM1's OCiREF on ETR (OCiCE)");
                }
                // OCiFE acts only on a trigger, which the faults of SMCR rule
                // out (section 17.7.9).
            }
            0b00 => self.reserved(value, OCM | OCPE | CCS)?,
            _ if channel.enabled() && value & ICF != channel.ccmr & ICF => {
                return self.unmodelled("changing a timer channel's ICiF while CCiE is set");
            }
            _ if self.slaved(index) && self.cr1 & CEN != 0 && value & ICF != channel.ccmr & ICF => {
                return self.unmodelled(
                    "changing TIM1's IC1F or IC2F while its slave mode controller reads it",
                );
            }
            0b01 => {}
            0b10 if tim1 || index < 2 => {}
            0b11 if tim1 && index < 2 => {
                return self.unmodelled("TIM1's capture from TRC, the trigger");
            }
            _ => return self.unmodelled("a reserved CCiS of a timer channel"),
        }
        let channel = &mut self.channels[index];
        channel.ccmr = value;
        if channel.output() {
            if value & OCPE == 0 {
                channel.ccr_now = channel.ccr;
            }
            match channel.mode() {
                FORCE_INACTIVE => channel.reference = false,
                FORCE_ACTIVE => channel.reference = true,
                FROZEN | ACTIVE_ON_MATCH | INACTIVE_ON_MATCH | TOGGLE => {}
                PWM1 | PWM2 => channel.compare(cnt, down),
                _ => unreachable!("OCiM has three bits"),
            }
        }
        Ok(())
    }

    /// The bits of channel `index`'s half of TIMx_CCERi, if it has one.
    /// Clearing CCiE resets the input prescaler (section 17.7.9).
    fn write_ccer(&mut self, index: usize, bits: u8) -> Result<(), PeripheralFault> {
        let Some(channel) = self.channels.get_mut(index) else { return Ok(()) };
        channel.ccer = bits;
        if !channel.enabled() {
            channel.edges = 0;
        }
        Ok(())
    }

    /// UG: clear the counter and the prescaler, with an update event unless
    /// UDIS is set, which sets UIF unless URS is set too. Counting down,
    /// the counter takes ARR. The repetition counter takes RCR. Sections
    /// 17.3.7 and 17.7.8.
    fn generate_update(&mut self, cycle: u64) {
        if self.cr1 & UDIS == 0 {
            self.update();
            if self.cr1 & URS == 0 {
                self.raise(UPDATE, cycle);
            }
        }
        self.repetitions = self.rcr;
        self.cnt = if self.down && !self.centre_aligned() { self.arr_now } else { 0 };
        self.prescaled = 0;
        if self.next_tick.is_some() {
            self.next_tick = Some(cycle + self.period());
        }
        let (cnt, down) = (self.cnt, self.down);
        for channel in &mut self.channels {
            if channel.output() {
                channel.compare(cnt, down);
            }
        }
    }

    /// CCiG: set CCiIF, and capture the counter in input mode. Section
    /// 17.7.8.
    fn generate_capture_compare(&mut self, index: usize, cycle: u64) {
        if self.channels[index].output() {
            self.raise(channel_bit(index), cycle);
        } else {
            self.capture(index, cycle);
        }
    }

    /// The bits of channel `index`'s half of TIMx_CCERi, or 0 without it.
    fn ccer(&self, index: usize) -> u8 {
        self.channels.get(index).map_or(0, |channel| channel.ccer)
    }

    #[expect(
        clippy::match_same_arms,
        reason = "one arm per register, in the order of the register map"
    )]
    fn read_register(&mut self, register: Register) -> u8 {
        match register {
            Cr1 => self.cr1 | if self.down { DIR } else { 0 },
            Cr2 => self.cr2,
            Smcr => self.smcr,
            Etr => self.etr,
            Ier => self.ier,
            Sr1 => self.sr1,
            Sr2 => self.sr2,
            Egr => 0,
            Ccmr(index) => self.channels[index].ccmr,
            Ccer1 => self.ccer(0) | self.ccer(1) << 4,
            Ccer2 => self.ccer(2) | self.ccer(3) << 4,
            Cntrh => {
                self.cnt_low = Some(self.cnt as u8);
                (self.cnt >> 8) as u8
            }
            Cntrl => self.cnt_low.take().unwrap_or(self.cnt as u8),
            Pscr => self.psc as u8,
            Pscrh => self.psc_high.unwrap_or((self.psc >> 8) as u8),
            Pscrl => self.psc as u8,
            Arrh => self.arr_high.unwrap_or((self.arr >> 8) as u8),
            Arrl => self.arr as u8,
            Rcr => self.rcr,
            Ccrh(index) => {
                let channel = &mut self.channels[index];
                if !channel.output() {
                    channel.frozen = true;
                }
                channel.ccr_high.unwrap_or((channel.ccr >> 8) as u8)
            }
            Ccrl(index) => {
                let channel = &mut self.channels[index];
                let low = channel.ccr as u8;
                if !channel.output() {
                    channel.frozen = false;
                    channel.ccr = channel.ccr_now;
                    self.sr1 &= !channel_bit(index);
                }
                low
            }
            Bkr => self.bkr,
            Dtr => self.dtr,
            Oisr => self.oisr,
        }
    }

    /// The register at `addr`, after checking the access.
    fn register(&self, addr: u32, size: Size, cx: &BusCx) -> Result<Register, PeripheralFault> {
        let faults = self.kind.faults();
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: faults.wide });
        }
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled { what: faults.gated });
        }
        self.kind.register(addr - self.base).ok_or(PeripheralFault::BadDataAddress { addr })
    }

    /// With MOE clear and OSSI set, that no channel in use with a
    /// complementary output has both outputs at an active idle level. Section
    /// 17.5.8: "OCi and OCiN cannot be driven to their active level
    /// together", and table 38 assumes "that OISi and OISiN do not
    /// correspond with OCi and OCiN in active state".
    fn check_idle_states(&self) -> Result<(), PeripheralFault> {
        let both = |(index, channel): (usize, &Channel)| {
            let active = |bit: usize, polarity: u8| {
                (self.oisr & 1 << bit != 0) != (channel.ccer & polarity != 0)
            };
            channel.output()
                && channel.complementary.is_some()
                && channel.ccer & (CCE | CCNE) != 0
                && active(2 * index, CCP)
                && active(2 * index + 1, CCNP)
        };
        let idle = !self.main_outputs() && self.bkr & OSSI != 0;
        match idle && self.channels.iter().enumerate().any(both) {
            true => self.unmodelled("TIM1's OISi and OISiN both at the active level with OSSI"),
            false => Ok(()),
        }
    }

    /// The pin a channel that captures reads, which it must have.
    fn check_pins(&self) -> Result<(), PeripheralFault> {
        match (0..self.channels.len()).any(|index| self.input(index) == Some(None)) {
            true => self.unmodelled("a capture from a timer channel without a pin"),
            false => Ok(()),
        }
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let register = self.register(addr, size, cx)?;
        self.sync(cx.cycle, cx.nets, cx.clock);
        Ok(self.read_register(register).into())
    }

    /// The pins are looked up again, as a write is what makes the timer use
    /// them.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = self.register(addr, size, cx)?;
        self.sync(cx.cycle, cx.nets, cx.clock);
        self.pins = self.routes.inputs.each_ref().map(|route| route.now(cx));
        self.bkin = self.routes.bkin.now(cx);
        self.etr_pin = self.routes.etr.now(cx);
        self.write_register(register, value as u8, cx)?;
        self.gate.hold(cx, self.hold());
        self.refresh(cx.cycle);
        self.check_pins()?;
        self.check_slave_mode()?;
        self.check_etr()?;
        self.check_idle_states()
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = |bits: u8| {
            let pending = self.sr1 & self.ier & bits;
            (0..8).any(|bit| pending & 1 << bit != 0 && self.raised_at[bit] < cycle)
        };
        let [update, capture_compare] = self.irqs;
        // DS6120 rev 15 table 10: TIM1's update vector is for "update/
        // overflow/underflow/trigger/break".
        let update = if requested(UPDATE | TRIGGER | BREAK) { 1 << update } else { 0 };
        let channels = if requested(self.channel_bits()) { 1 << capture_compare } else { 0 };
        update | channels
    }

    /// Halt mode stops fMASTER (RM0016 rev 14 section 10.2.2): the timer
    /// holds, unless it does what the model cannot stop.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        match (mode, self.hold()) {
            (Some(_), Hold::Unstoppable(what)) => Err(PeripheralFault::Unmodelled { what }),
            _ => Ok(false),
        }
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod tim1_tests;

#[cfg(test)]
mod tim1_output_tests;
