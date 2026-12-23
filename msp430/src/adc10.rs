//! The ADC10 of the MSP430G2x53. SLAU144K chapter 22, and SLAS735J's
//! "10-Bit ADC" tables.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out each conversion from the time it
//! was triggered, at each access and when the function wakes for the next
//! step. The function also drives the analog enables and makes the data
//! transfer controller's writes.
//!
//! # Conversions
//!
//! A rising edge of the sample input SHI starts a conversion, with ENC and
//! ADC10ON set (section 22.2.5). SHSx selects ADC10SC, set by software, or
//! Timer0_A3's OUT1, OUT0 or OUT2, and ISSH inverts a timer's output.
//! Sampling starts at the first edge of ADC10CLK after SHI rises, lasts the
//! 4, 8, 16 or 64 cycles of ADC10CLK that ADC10SHTx selects, and the
//! conversion takes 13 more (figure 22-3). The input is read as sampling
//! ends, and the result is in ADC10MEM, with ADC10IFG set, as the
//! conversion ends. The ADC10 counts ADC10CLK's source in a clock domain of
//! its own, so these come at its edges, whatever MCLK (see
//! [`crate::bcs::Counting`]). It follows MCLK while it counts MCLK, and
//! while a write of the DTC's is due, which comes at an edge of MCLK.
//!
//! ADC10CLK is ADC10OSC, ACLK, MCLK or SMCLK, as ADC10SSELx selects,
//! divided by 1 to 8 as ADC10DIVx does (section 22.2.1.1). ADC10OSC runs at
//! fADC10OSC, a parameter of the chip's description that SLAS735J gives as
//! 3.7 to 6.3 MHz, and starts as SHI rises. An fADC10CLK outside SLAS735J's
//! 0.45 to 6.3 MHz, or 1.5 MHz with ADC10SR set, is a finding.
//!
//! CONSEQx selects the mode (section 22.2.6): one conversion of the channel
//! INCHx selects, a sequence from it down to A0, or either repeatedly. With
//! MSC set, the first edge of SHI starts a sequence or repeats, and each
//! conversion starts the next as it ends (section 22.2.6.5). Without it,
//! each needs an edge. With a timer's output as SHI, a single conversion or
//! sequence needs ENC toggled before the next. Clearing ENC stops a
//! repeated conversion at the end of the current one, and a sequence at the
//! end of the sequence. It stops a single conversion at once, as it does
//! any with CONSEQx = 0, and ADC10MEM then holds no defined value (section
//! 22.2.6.6). ADC10BUSY is set from SHI's edge to the end of the conversion,
//! and in a sequence until its end.
//!
//! # Inputs and references
//!
//! A0 to A7 are the pins of P1, and INCHx = 8 and 9 are the pins of VeREF+
//! and VREF-/VeREF-. INCHx = 10 is the temperature sensor, and 11 VMID,
//! half of VCC, as are 12 to 15 on a chip without A12 to A15 (figure 22-1,
//! note A). The input's voltage is
//! that of its net against the chip's ground. A floating input, or one at a
//! voltage nobody knows, is a finding, and leaves ADC10MEM without a
//! defined value. The result is the nearest code to
//! `1023 × (VIN − VR−) / (VR+ − VR−)`, between 0 and 03FFh (section
//! 22.2.1), right-justified, or left-justified in 2s complement with
//! ADC10DF set.
//!
//! SREFx selects the references: VR+ is VCC, the internal reference or the
//! pin of VeREF+, buffered or not, and VR− is VSS or the pin of
//! VREF-/VeREF-. The internal reference is the parameter VREF+(1.5V) or
//! VREF+(2.5V) of the chip's description, as REF2_5V selects. Using it with
//! REFON clear, within the longest tREFON of setting REFON, 30 µs by
//! SLAS735J, or with VCC below its VCC,REF+ of 2.2 V or 2.9 V faults, as does
//! a VR+ not above VR−, and VMID sampled for less than tVMID(sample), 1220
//! ns. These times are parameters of the chip's description.
//!
//! REFBURST set keeps the reference buffer on only while the ADC10 samples
//! and converts (section 22.2.3), which changes nothing but the current the
//! chip draws, and that is not modelled. With VR+ through the buffer, the
//! internal reference or the buffered VeREF+, sampling then has to last
//! tREFBURST, `SR × VRef − 0.5 µs` (section 22.2.5): less faults.
//!
//! REFOUT with REFON puts the internal reference on the pin of VREF+ while the
//! buffer is on, through the resistance that SLAS735J's load regulation comes
//! to. More than its ILD,VREF+ of 1 mA is a finding. The pin is at a level
//! nobody knows until the reference has settled, this chip's tREFON after
//! REFON was set and
//! tREFBURST after the buffer came on or changed its voltage. It is also
//! without the analog enable of the pin, with which table 18 of SLAS735J has
//! VREF+ on it. The ADC10 itself converts against the reference as it is
//! without a load, which is a few codes off at the largest one.
//!
//! The temperature sensor reads the temperature that
//! [`Config::temperature`](crate::chip::Config::temperature) gives, its
//! errors included, so that the sensor's voltage is the typical one at it:
//! 3.55 mV/°C from 0.986 V at 0 °C (SLAU144K figure 22-13, SLAS735J
//! TCSENSOR). The documents give only typical values, and "The temperature
//! sensor offset error is large" (section 22.2.8): a test sets the
//! temperature that the sensor reads, not that of the die. The sensor is read
//! as sampling ends. The calibration in segment A, CAL_ADC_15T30 and the
//! others, is what
//! [`Config::adc10_calibrated`](crate::chip::Config::adc10_calibrated)
//! gives, the chip's own readings at 30 °C and 85 °C. Sampling the sensor
//! for less than tSensor(sample), 30 µs by SLAS735J, faults. Selecting it
//! "automatically turns on the on-chip reference generator", but leaves
//! the references as for any channel (section 22.2.8).
//!
//! Each bit of ADC10AE0 and ADC10AE1 makes its pin analog (section
//! 22.2.2.1): the ADC10 drives a net of its own for each, named like
//! `ADC10.A3.AE`, which the pin's port reads to disable the pin's buffers
//! (see [`crate::port`]). Setting a bit of a channel that no pad carries
//! faults, as "the analog enable bit of not implemented channels should not
//! be programmed to 1" (tables 22-6 and 22-7).
//!
//! # Data transfer controller
//!
//! With ADC10DTC1 = n, not 0, a write to ADC10SA starts the DTC, which
//! writes each result as a word, from ADC10SA up, n of them a block
//! (section 22.2.7). ADC10IFG is set at the end of each block, and not for
//! each result. In two-block mode, ADC10TB set, a second block follows the
//! first, and ADC10B1 says which is full. ADC10CT set starts again at
//! ADC10SA after the last block. The write is a cycle of MCLK after the
//! result, and halts the CPU for that cycle while it is active: the core
//! skips a cycle for it before its next instruction (see [`crate::chip`]).
//!
//! In LPM2 to LPM4, MCLK is off, and "the DTC temporarily restarts MCLK,
//! sourced with DCOCLK, only during a transfer" (section 22.2.7.4): the
//! write is then made as in LPM0, at a cycle of MCLK from the DCO. In LPM3
//! and LPM4, which turn the DCO off, that is the cycle after the DCO's
//! wake-up time (see [`crate::bcs`]), which table 22-2 allows "to start the
//! DCOCLK". SLAU144K has
//! flash written only by an instruction (section 7.3.3), so a DTC write to
//! flash or the information memory is undefined.
//!
//! # Interrupts and resets
//!
//! ADC10IFG with ADC10IE set requests the interrupt `global`, and entering
//! its handler clears ADC10IFG (section 22.2.10). The registers are "00h
//! with POR", table 22-3, and keep their values through a PUC. ADC10MEM is
//! unchanged by any reset, and SLAU144K gives ADC10SA as 200h in table 22-3
//! and as 0h in table 22-11: neither holds a defined value until written.
//!
//! # Faults
//!
//! Not modelled, and a fault: the temperature sensor without a temperature
//! for it to read, ISSH with ADC10SC as SHI, a clock source without an
//! oscillator or whose crystal is starting, a DTC transfer in LPM2 to LPM4 with
//! MCLK from LFXT1 or the VLO, one to anywhere but RAM and flash, and a
//! conversion going on through a PUC. The basic clock module faults when ACLK
//! or SMCLK changes while the ADC10 counts it, and the ADC10 does when MCLK
//! does.
//!
//! What SLAU144K leaves unsettled faults too: a change of the bits that
//! "can be modified only when ENC = 0" while ENC is set, a change of
//! CONSEQx to another mode while ENC is set, ADC10SC set with ENC clear or
//! with a timer as SHI, a trigger while sampling or converting without
//! MSC, or with ADC10ON clear, the clock stopped by a low-power mode while
//! it samples or converts, "the operation does not complete, and any result
//! is invalid" (section 22.2.1.1), a write to the DTC's registers while
//! ADC10BUSY is set, a change of ADC10DTC1 or ADC10TB while the DTC
//! transfers, ADC10FETCH, which "should normally be reset", a write to
//! ADC10SA in two-block mode with ADC10B1 set, a write to ADC10MEM, and a
//! byte write to a 16-bit register.

// TODO: measure on an MSP430G2553 how long after SHI rises sampling starts,
// whether ADC10OSC's first edge comes a period after it starts, when
// ADC10SC reads as 0 again, what ADC10BUSY reads between repeated
// conversions, which code a voltage half way between two gives, how many
// cycles of MCLK after a result the DTC writes it and what PxIN reads of a
// pin that ADC10AE0 makes analog.

use std::collections::VecDeque;
use std::ops::{Bound, Range};
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Change, Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Measured, Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault, Voltage};
use microsim_desc::Peripheral as Description;

use crate::bcs::{Counting, Line, Tick};
use crate::reset;
use crate::sfr::Shared;

/// ADC10CTL0's bits. SLAU144K section 22.3.1, table 22-4.
pub mod ctl0 {
    pub const SREF: u16 = 0xE000;
    pub const SHT: u16 = 0x1800;
    pub const ADC10SR: u16 = 0x0400;
    pub const REFOUT: u16 = 0x0200;
    pub const REFBURST: u16 = 0x0100;
    pub const MSC: u16 = 0x0080;
    pub const REF2_5V: u16 = 0x0040;
    pub const REFON: u16 = 0x0020;
    pub const ADC10ON: u16 = 0x0010;
    pub const ADC10IE: u16 = 0x0008;
    pub const ADC10IFG: u16 = 0x0004;
    pub const ENC: u16 = 0x0002;
    pub const ADC10SC: u16 = 0x0001;
    /// The bits that "can be modified only when ENC = 0".
    pub const LOCKED: u16 =
        SREF | SHT | ADC10SR | REFOUT | REFBURST | MSC | REF2_5V | REFON | ADC10ON;
}

/// ADC10CTL1's bits. SLAU144K section 22.3.2, table 22-5.
pub mod ctl1 {
    pub const INCH: u16 = 0xF000;
    pub const SHS: u16 = 0x0C00;
    pub const ADC10DF: u16 = 0x0200;
    pub const ISSH: u16 = 0x0100;
    pub const DIV: u16 = 0x00E0;
    pub const SSEL: u16 = 0x0018;
    pub const CONSEQ: u16 = 0x0006;
    pub const BUSY: u16 = 0x0001;
    /// The bits that "can be modified only when ENC = 0".
    pub const LOCKED: u16 = INCH | SHS | ADC10DF | ISSH | DIV | SSEL;
}

/// ADC10DTC0's bits. SLAU144K section 22.3.6, table 22-9.
pub mod dtc0 {
    pub const TB: u8 = 0x08;
    pub const CT: u8 = 0x04;
    pub const B1: u8 = 0x02;
    pub const FETCH: u8 = 0x01;
}

/// The bits of the sleep mode, as the chip gives it: CPUOFF, OSCOFF, SCG0
/// and SCG1 shifted down. See [`crate::chip`].
mod mode {
    pub const CPUOFF: u32 = 0b0001;
    pub const OSCOFF: u32 = 0b0010;
    pub const SCG0: u32 = 0b0100;
    pub const SCG1: u32 = 0b1000;
}

/// The cycles of ADC10CLK that ADC10SHTx selects. Table 22-4.
const SAMPLE: [u64; 4] = [4, 8, 16, 64];

/// The cycles of ADC10CLK that a conversion takes after sampling.
/// Figure 22-3.
const CONVERT: u64 = 13;

/// The code of a full-scale input. Section 22.2.1.
const FULL_SCALE: f64 = 1023.0;

/// fADC10CLK's range for the specified linearity, with ADC10SR clear and
/// set, in Hz. SLAS735J "10-Bit ADC, Timing Parameters".
const FADC10CLK: [std::ops::RangeInclusive<u64>; 2] = [450_000..=6_300_000, 450_000..=1_500_000];

/// VCC,REF+, the least VCC for the internal reference at 1.5 V and 2.5 V.
/// SLAS735J "10-Bit ADC, Built-In Voltage Reference".
const VCC_REF: [f64; 2] = [2.2, 2.9];

/// tREFBURST, the reference buffer's settling time at `volts` with ADC10SR
/// clear or set: "tREFBURST = SR × VRef − 0.5 µs", where SR is "~1 µs/V when
/// ADC10SR = 0 and ~2 µs/V when ADC10SR = 1". SLAU144K section 22.2.5 gives
/// it for an external reference, and SLAS735J's tREFBURST, 2 µs for the
/// internal reference at 2.5 V with ADC10SR = 0, agrees with it.
fn t_refburst(volts: f64, sr: bool) -> Time {
    let us_per_volt = if sr { 2.0 } else { 1.0 };
    let ns = (us_per_volt * volts - 0.5) * 1000.0;
    Time::from_ns(ns.max(0.0).round() as u64)
}

/// The output VREF+ of the reference buffer.
///
/// SLAS735J "10-Bit ADC, Built-In Voltage Reference" has its load regulation as
/// ±2 LSB for a change of 100 µA, and ILD,VREF+ as ±1 mA. That is 29 Ω at most
/// at 1.5 V, which is taken at 2.5 V too, where it is 49 Ω.
pub const VREF_OUTPUT: Electrical = {
    let ohms = 2.0 * 1.5 / FULL_SCALE / 100e-6;
    let (low, high, pull_down, pull_up) = (ohms, ohms, ohms, ohms);
    Electrical { low, high, pull_down, pull_up, max_sink: 1e-3, max_source: 1e-3 }
};

/// The temperature sensor's typical voltage at `celsius`: "VTEMP =
/// 0.00355(TEMPC) + 0.986", SLAU144K figure 22-13, whose slope is SLAS735J's
/// TCSENSOR, 3.55 mV/°C typically.
fn sensor_volts(celsius: f64) -> f64 {
    0.00355 * celsius + 0.986
}

/// Who counts ACLK or SMCLK, for the basic clock module.
const WHO: &str = "the ADC10";

/// What reads of the inputs are reported as.
const BY: &str = "an ADC10 input";

/// A register of the ADC10.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Ctl0,
    Ctl1,
    Mem,
    Sa,
    Dtc0,
    Dtc1,
    Ae0,
    Ae1,
}

impl Register {
    fn named(name: &str) -> Option<Register> {
        Some(match name {
            "ADC10CTL0" => Register::Ctl0,
            "ADC10CTL1" => Register::Ctl1,
            "ADC10MEM" => Register::Mem,
            "ADC10SA" => Register::Sa,
            "ADC10DTC0" => Register::Dtc0,
            "ADC10DTC1" => Register::Dtc1,
            "ADC10AE0" => Register::Ae0,
            "ADC10AE1" => Register::Ae1,
            _ => return None,
        })
    }

    /// Whether it is one of the 16-bit registers.
    fn word(self) -> bool {
        matches!(self, Register::Ctl0 | Register::Ctl1 | Register::Mem | Register::Sa)
    }
}

/// What the ADC10 is connected to.
#[derive(Clone, Debug)]
pub struct Wiring {
    /// The net of each channel's pin, A0 to A15, where a pad carries it.
    pub channels: [Option<NetId>; 16],
    /// The nets of the pins of VeREF+ and of VREF-/VeREF-.
    pub veref_plus: Option<NetId>,
    pub vref_minus: Option<NetId>,
    /// The driver of the pin of VREF+, and the channel that the pin carries
    /// too, whose analog enable it needs.
    pub vref_output: Option<(DriverId, u16)>,
    /// The chip's supply, which VCC and VSS are, and VMID half of.
    pub rails: Rails,
    /// SHI's sources for SHSx = 1 to 3: Timer0_A3's OUT1, OUT0 and OUT2.
    pub triggers: [Option<NetId>; 3],
    /// The addresses of the chip's RAM, where the DTC may write.
    pub ram: Range<u32>,
    /// The addresses of its flash and information memory.
    pub flash: Vec<Range<u32>>,
}

/// The parameters that the chip's description gives the ADC10.
#[derive(Clone, Debug)]
pub struct Params {
    /// fADC10OSC, in Hz.
    pub osc_hz: u64,
    /// The internal reference with REF2_5V clear and set, in volts.
    pub vref: [f64; 2],
    /// The temperature that the temperature sensor reads, in °C, if given.
    pub temperature: Option<Measured<f64>>,
    /// tREFON, the internal reference's settling time: this chip's, and the
    /// longest, which a conversion has to wait for.
    pub refon: [Time; 2],
    /// tVMID(sample) and tSensor(sample), the least sample times of VMID and
    /// of the temperature sensor.
    pub vmid_sample: Time,
    pub sensor_sample: Time,
}

/// Where a conversion is.
#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Idle,
    /// Waiting for an edge of SHI to convert `channel`, as the next of a
    /// sequence if `busy`.
    Next {
        channel: u16,
        busy: bool,
    },
    /// Converting `channel`: sampling from `start` until `sampled`, and
    /// done at `done`. `code` is what was sampled, once it has been, and
    /// None if the input had no voltage the ADC10 knows.
    Converting {
        channel: u16,
        start: Time,
        sampled: Time,
        done: Time,
        code: Option<Option<u16>>,
    },
}

/// A write of the DTC's, due at an edge of MCLK.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Transfer {
    at: Time,
    addr: u16,
    value: u16,
    /// It ends a block, which sets ADC10IFG, and ADC10B1 as given.
    ends_block: Option<bool>,
}

/// The data transfer controller's state. Section 22.2.7.
#[derive(Clone, Debug, Default)]
struct Dtc {
    /// It writes the results, since ADC10SA was written.
    active: bool,
    /// The internal address pointer and transfer counter.
    pointer: u16,
    left: u8,
    /// It fills the second block, in two-block mode.
    second: bool,
    b1: bool,
    pending: VecDeque<Transfer>,
}

/// The ADC10's registers.
#[derive(Clone, Debug)]
pub struct Regs {
    /// Each register's address.
    registers: Vec<(u32, Register)>,
    vector: u32,
    wiring: Arc<Wiring>,
    params: Params,
    /// ADC10CTL0, without ADC10SC, and ADC10CTL1, without ADC10BUSY.
    ctl0: u16,
    ctl1: u16,
    /// The last result, if it holds a defined value.
    mem: Option<u16>,
    sa: Option<u16>,
    dtc0: u8,
    dtc1: u8,
    ae0: u8,
    ae1: u8,
    /// The bits of ADC10AE0 and ADC10AE1 whose channels a pad carries,
    /// ADC10AE1 in the upper byte.
    analog: u16,
    /// When REFON was set, while it is.
    refon_since: Option<Time>,
    /// When the reference buffer last came on or changed its voltage, while it
    /// drives VREF+.
    buffer_since: Option<Time>,
    /// The core's sleep mode.
    mode: u32,
    /// ADC10CLK's source and divider for the conversion going on, and the
    /// clock the basic clock module gives it on.
    clock: Option<(Tick, u64, Option<Line>)>,
    state: State,
    /// A trigger may start a conversion: ENC has been set since a single
    /// conversion or sequence that a timer triggered.
    armed: bool,
    /// The time up to which SHI's edges have been looked at.
    edges_at: Time,
    dtc: Dtc,
    /// The DTC's writes while the CPU was active, which halt it.
    halts: u64,
    /// A conversion or a DTC write went on through a PUC.
    through_puc: bool,
    /// The ADC10's clock domain.
    counting: Counting,
}

pub type Adc10 = Async<Regs>;

/// The ADC10 `description`, connected as `wiring` says, with `params`.
///
/// It drives the analog enable of each channel y that `enables` has a
/// driver for, which bit y of ADC10AE0 and ADC10AE1 sets: ADC10AE1's bits 4
/// to 7 are A12 to A15.
pub fn new(
    description: &Description,
    wiring: Wiring,
    params: Params,
    enables: Vec<(u16, DriverId)>,
) -> Result<Adc10, String> {
    let name = &description.name;
    let mut registers = Vec::new();
    for register in &description.registers {
        let Some(which) = Register::named(&register.name) else {
            return Err(format!("{name} has a register {} that the ADC10 has not", register.name));
        };
        registers.push((register.address, which));
    }
    let interrupt = description.interrupts.iter().find(|i| i.name == "global");
    let vector = interrupt.map(|i| i.number).ok_or(format!("{name} has no interrupt global"))?;
    let analog = enables.iter().fold(0, |bits, &(bit, _)| bits | 1 << bit);
    let regs = Regs {
        registers,
        vector,
        wiring: Arc::new(wiring),
        params,
        ctl0: 0,
        ctl1: 0,
        mem: None,
        sa: None,
        dtc0: 0,
        dtc1: 0,
        ae0: 0,
        ae1: 0,
        analog,
        refon_since: None,
        buffer_since: None,
        mode: 0,
        clock: None,
        state: State::Idle,
        armed: false,
        edges_at: Time::ZERO,
        dtc: Dtc::default(),
        halts: 0,
        through_puc: false,
        counting: Counting::default(),
    };
    Ok(Async::new(regs, move |cx| behaviour(cx, enables.clone())))
}

/// Start once the chip runs, then keep the conversions worked out, drive
/// the analog enables and VREF+ and make the DTC's writes: again after a write,
/// after the core sleeps or wakes, after its clock changes, at the next step of
/// a conversion, at an edge of a timer's SHI, when a write is due and when the
/// reference on VREF+ has settled.
async fn behaviour(cx: Cx<Regs>, enables: Vec<(u16, DriverId)>) {
    cx.running().await;
    cx.access(Regs::start);
    let mut driven = vec![None; enables.len()];
    let output = cx.regs(|regs| regs.wiring.vref_output);
    let mut on_vref = Drive::HighZ;
    loop {
        let caught_up = cx.access(|regs, bus| {
            match regs.catch_up(bus).and_then(|()| regs.reference_output(bus)) {
                Ok((vref, settled)) => {
                    let switched = regs.follow(bus);
                    let wake = regs.next_step().map(|time| bus.clock.edge_at_or_after(time));
                    let transfer = regs.dtc.pending.front().copied();
                    let transfer = transfer.map(|transfer| {
                        (transfer.at <= bus.time(), bus.clock.edge_at_or_after(transfer.at))
                    });
                    let settled = settled.map(|time| bus.clock.edge_at_or_after(time));
                    let wakes = [wake, settled].into_iter().flatten().min();
                    Some((wakes, (regs.enabled(), vref), regs.trigger(), transfer, switched))
                }
                Err(fault) => {
                    bus.fault(fault);
                    None
                }
            }
        });
        // After a fault the conversion cannot go on.
        let Some((wake, (analog, vref), trigger, transfer, switched)) = caught_up else { return };
        for (&(bit, driver), driven) in enables.iter().zip(&mut driven) {
            let on = analog & 1 << bit != 0;
            if *driven != Some(on) {
                *driven = Some(on);
                cx.drive(driver, if on { Drive::High } else { Drive::Low });
            }
        }
        if let Some((driver, _)) = output
            && on_vref != vref
        {
            on_vref = vref;
            cx.drive(driver, vref);
        }
        if transfer.is_some_and(|(due, _)| due) {
            let transfer = cx.regs(|regs| regs.dtc.pending.front().copied());
            let transfer = transfer.expect("a write is due");
            if !cx.access(Regs::writes_ram) {
                continue;
            }
            let result =
                cx.bus_write(transfer.addr.into(), Size::Half, transfer.value.into()).await;
            cx.access(|regs, bus| regs.transferred(result.is_ok(), bus));
            continue;
        }
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        let waits = waits.chain(wake.map(|cycle| cx.until(cycle)));
        let waits = waits.chain(transfer.map(|(_, cycle)| cx.until(cycle)));
        let (which, ()) = first(waits.chain(trigger.map(|net| cx.changed(net)))).await;
        // A switch of its own domain changes the clock too.
        if which == 1 && !switched {
            cx.access(|regs, bus| {
                if regs.counts_mclk() {
                    bus.fault(PeripheralFault::Unmodelled {
                        what: "a change of MCLK while the ADC10 converts with it as ADC10CLK",
                    });
                }
            });
        }
    }
}

impl Regs {
    /// The DTC's writes while the CPU was active, each of which halts it
    /// for a cycle of MCLK. Section 22.2.7.
    pub fn halts(&self) -> u64 {
        self.halts
    }

    fn enc(&self) -> bool {
        self.ctl0 & ctl0::ENC != 0
    }

    fn conseq(&self) -> u16 {
        (self.ctl1 & ctl1::CONSEQ) >> 1
    }

    fn shs(&self) -> u16 {
        (self.ctl1 & ctl1::SHS) >> 10
    }

    fn inch(&self) -> u16 {
        self.ctl1 >> 12
    }

    fn busy(&self) -> bool {
        matches!(self.state, State::Converting { .. } | State::Next { busy: true, .. })
    }

    /// The bits of ADC10AE0 and ADC10AE1 that are set, ADC10AE1 in the
    /// upper byte.
    fn enabled(&self) -> u16 {
        u16::from(self.ae1) << 8 | u16::from(self.ae0)
    }

    /// The net of the timer's output that is SHI, if one is and a trigger
    /// may come.
    fn trigger(&self) -> Option<NetId> {
        let shs = usize::from(self.shs());
        let waiting = matches!(self.state, State::Idle | State::Next { .. });
        let ignored = !waiting && self.ctl0 & ctl0::MSC != 0 && self.conseq() != 0;
        if shs == 0 || !self.enc() || !self.armed || ignored {
            return None;
        }
        self.wiring.triggers[shs - 1]
    }

    /// Have the ADC10's clock domain follow ADC10CLK's source while a
    /// conversion counts one that is not MCLK and no write of the DTC's is
    /// due, and MCLK otherwise. Returns whether the domain switches.
    fn follow(&mut self, bus: &mut BusCx) -> bool {
        let converting = matches!(self.state, State::Converting { .. });
        let own = converting && !self.counts_mclk() && self.dtc.pending.is_empty();
        let tick = self.clock.map(|(source, ..)| source).filter(|_| own);
        self.counting.follow(tick, bus)
    }

    /// Whether the conversion going on counts MCLK.
    fn counts_mclk(&self) -> bool {
        matches!(self.state, State::Converting { .. }) && (self.ctl1 & ctl1::SSEL) >> 3 == 2
    }

    /// Start working the conversions out, as the chip starts to run.
    fn start(&mut self, cx: &mut BusCx) {
        self.edges_at = cx.time();
        if self.through_puc {
            cx.fault(PeripheralFault::Unmodelled {
                what: "the ADC10 converting or transferring through a PUC, which leaves its \
                       registers alone",
            });
        }
    }

    /// The time of the next step of the conversion going on.
    fn next_step(&self) -> Option<Time> {
        match self.state {
            State::Converting { sampled, code: None, .. } => Some(sampled),
            State::Converting { done, .. } => Some(done),
            _ => None,
        }
    }

    /// The first edge of SHI from a timer after the last looked at, up to
    /// `to`, that triggers.
    fn next_edge(&self, to: Time, cx: &mut BusCx) -> Option<Time> {
        let net = self.trigger()?;
        let rising = if self.ctl1 & ctl1::ISSH != 0 { Level::Low } else { Level::High };
        let window = (Bound::Excluded(self.edges_at), Bound::Included(to));
        for Change { time, from, to: level } in cx.nets.changes_in(net, window) {
            match level {
                Level::High | Level::Low if level == rising && from != Level::Floating => {
                    return Some(time);
                }
                Level::High | Level::Low => {}
                _ => cx.report(Finding::unknown_input(net, time, BY)),
            }
        }
        None
    }

    /// Work the conversions out up to `cx`'s time: each step and each edge
    /// of SHI, in turn.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let to = cx.time();
        loop {
            let step = self.next_step().filter(|&time| time <= to);
            let edge = self.next_edge(to, cx);
            match (step, edge) {
                (Some(step), Some(edge)) if edge < step => self.edge(edge, cx)?,
                (Some(step), _) => self.step(step, cx)?,
                (None, Some(edge)) => self.edge(edge, cx)?,
                (None, None) => break,
            }
        }
        self.edges_at = self.edges_at.max(to);
        Ok(())
    }

    /// SHI rose at `time`, from a timer's output.
    fn edge(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.edges_at = time;
        self.triggered(time, cx)
    }

    /// SHI rose at `time`: convert, if ENC and the mode let it.
    fn triggered(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let channel = match self.state {
            State::Idle => self.inch(),
            State::Next { channel, .. } => channel,
            State::Converting { .. } if self.ctl0 & ctl0::MSC != 0 && self.conseq() != 0 => {
                return Ok(());
            }
            State::Converting { .. } => {
                return Err(PeripheralFault::Undefined {
                    what: "a trigger of the ADC10 while it samples or converts, with MSC clear",
                });
            }
        };
        if self.ctl0 & ctl0::ADC10ON == 0 {
            return Err(PeripheralFault::Undefined {
                what: "a trigger of the ADC10 with ADC10ON clear",
            });
        }
        let (source, divider, line) = self.source(time, cx)?;
        let hz = source.hz / divider;
        let sr = usize::from(self.ctl0 & ctl0::ADC10SR != 0);
        if !FADC10CLK[sr].contains(&hz) {
            let by = "the ADC10's ADC10CLK, outside SLAS735J's fADC10CLK";
            let kind = FindingKind::ClockFrequency;
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        self.clock = Some((source, divider, line));
        if let Some(line) = line {
            cx.shared_mut::<Shared>().clocks.count(WHO, Some(line));
        }
        let start = source.nth_after(time, divider);
        self.sample(channel, start);
        Ok(())
    }

    /// Start sampling `channel` at `start`, an edge of ADC10CLK.
    fn sample(&mut self, channel: u16, start: Time) {
        let (source, divider, _) = self.clock.expect("the ADC10 has its clock");
        let cycles = SAMPLE[usize::from((self.ctl0 & ctl0::SHT) >> 11)];
        let sampled = source.nth_after(start, cycles * divider);
        let done = source.nth_after(sampled, CONVERT * divider);
        self.state = State::Converting { channel, start, sampled, done, code: None };
    }

    /// ADC10CLK's source as ADC10SSELx selects it, from SHI's edge at
    /// `time`, with ADC10DIVx's divider and the line of ACLK or SMCLK.
    fn source(&self, time: Time, cx: &BusCx) -> Result<(Tick, u64, Option<Line>), PeripheralFault> {
        let divider = u64::from((self.ctl1 & ctl1::DIV) >> 5) + 1;
        let ssel = (self.ctl1 & ctl1::SSEL) >> 3;
        let stopped = [0, mode::OSCOFF, mode::CPUOFF, mode::SCG1][usize::from(ssel)];
        if self.mode & stopped != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a conversion of the ADC10 with its clock stopped by a low-power mode",
            });
        }
        let line = match ssel {
            0 => return Ok((Tick { hz: self.params.osc_hz, phase: time }, divider, None)),
            1 => Line::Aclk,
            2 => {
                let mclk = cx.chip_clock();
                let phase = mclk.time_of_edge(mclk.edge_at_or_after(time));
                return Ok((Tick { hz: mclk.hz(), phase }, divider, None));
            }
            _ => Line::Smclk,
        };
        let Some(tick) = cx.shared::<Shared>().clocks.get(line) else {
            return Err(PeripheralFault::Unmodelled {
                what: "the ADC10 counting a clock that has no oscillator",
            });
        };
        if tick.phase > time {
            return Err(PeripheralFault::Unmodelled {
                what: "the ADC10 counting a clock whose crystal is starting",
            });
        }
        Ok((tick, divider, Some(line)))
    }

    /// The next step of the conversion, due at `time`: the end of sampling,
    /// or of the conversion.
    fn step(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let State::Converting { channel, start, sampled, done, code } = self.state else {
            unreachable!("only a conversion has steps");
        };
        match code {
            None => {
                let code = Some(self.convert(channel, start..sampled, cx)?);
                self.state = State::Converting { channel, start, sampled, done, code };
                Ok(())
            }
            Some(code) => self.done(channel, code, time, cx),
        }
    }

    /// The voltage of `net` against VSS, if it has one the ADC10 knows. A
    /// floating input and one at a voltage nobody knows are findings.
    fn volts(&self, net: NetId, cx: &mut BusCx) -> Option<f64> {
        let volts = cx.nets.voltage(net, self.wiring.rails.gnd);
        if volts.is_none() {
            let time = cx.time();
            match cx.nets.level(net) {
                Level::Floating => cx.report(Finding::floating_input(net, time, BY)),
                _ => cx.report(Finding::unknown_input(net, time, BY)),
            }
        }
        volts
    }

    /// VCC, which a source holds.
    fn vcc(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let rails = self.wiring.rails;
        let vcc = cx.nets.voltage(rails.vcc, rails.gnd);
        vcc.ok_or(PeripheralFault::Unmodelled { what: "the ADC10 with no voltage known for VCC" })
    }

    /// The voltage of a pin, which `net` is, if a pad carries it.
    fn pin(&self, net: Option<NetId>, cx: &mut BusCx) -> Result<Option<f64>, PeripheralFault> {
        let Some(net) = net else {
            return Err(PeripheralFault::Undefined {
                what: "an ADC10 channel or reference that no pad of the chip carries",
            });
        };
        Ok(self.volts(net, cx))
    }

    /// The voltage of `channel`, sampled over `sample`. Table 22-5.
    fn input(
        &self,
        channel: u16,
        sample: Range<Time>,
        cx: &mut BusCx,
    ) -> Result<Option<f64>, PeripheralFault> {
        let wiring = Arc::clone(&self.wiring);
        match channel {
            0..=7 => self.pin(wiring.channels[usize::from(channel)], cx),
            8 => self.pin(wiring.veref_plus, cx),
            9 => self.pin(wiring.vref_minus, cx),
            10 => self.sensor(sample, cx),
            12..=15 if wiring.channels[usize::from(channel)].is_some() => {
                self.pin(wiring.channels[usize::from(channel)], cx)
            }
            _ if sample.end - sample.start < self.params.vmid_sample => {
                Err(PeripheralFault::Undefined {
                    what: "VMID sampled for less than its tVMID(sample)",
                })
            }
            _ => Ok(Some(self.vcc(cx)? / 2.0)),
        }
    }

    /// The temperature sensor's voltage, sampled over `sample`. SLAU144K
    /// section 22.2.8: "the sample period must be greater than 30 µs".
    fn sensor(&self, sample: Range<Time>, cx: &BusCx) -> Result<Option<f64>, PeripheralFault> {
        let temperature = self.params.temperature.as_ref();
        let Some(celsius) = temperature.and_then(|given| cx.measure(given, sample.end)) else {
            return Err(PeripheralFault::Unmodelled {
                what: "the ADC10's temperature sensor without a temperature for it to read \
                       (Config::temperature, or the Die of a part built by name)",
            });
        };
        if sample.end - sample.start < self.params.sensor_sample {
            return Err(PeripheralFault::Undefined {
                what: "the temperature sensor sampled for less than its tSensor(sample)",
            });
        }
        Ok(Some(sensor_volts(celsius)))
    }

    /// VR+ and VR−, as SREFx selects them. Table 22-4.
    fn references(&self, cx: &mut BusCx) -> Result<[Option<f64>; 2], PeripheralFault> {
        let sref = self.ctl0 >> 13;
        let wiring = Arc::clone(&self.wiring);
        let plus = match sref & 0b11 {
            0 => Some(self.vcc(cx)?),
            1 => Some(self.internal(cx)?),
            _ => self.pin(wiring.veref_plus, cx)?,
        };
        let minus = match sref & 0b100 {
            0 => Some(0.0),
            _ => self.pin(wiring.vref_minus, cx)?,
        };
        Ok([plus, minus])
    }

    /// The internal reference, which has to be on, settled, and powered.
    fn internal(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let Some(since) = self.refon_since else {
            return Err(PeripheralFault::Undefined {
                what: "a conversion against the ADC10's internal reference with REFON clear",
            });
        };
        if cx.time() < since + self.params.refon[1] {
            return Err(PeripheralFault::Undefined {
                what: "a conversion against the ADC10's internal reference within the longest \
                       tREFON of setting REFON",
            });
        }
        self.reference(cx)
    }

    /// The internal reference, which is on, at the voltage that REF2_5V
    /// selects, if VCC is high enough for it.
    fn reference(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let high = usize::from(self.ctl0 & ctl0::REF2_5V != 0);
        if self.vcc(cx)? < VCC_REF[high] {
            return Err(PeripheralFault::Undefined {
                what: "the ADC10's internal reference with VCC below SLAS735J's VCC,REF+",
            });
        }
        Ok(self.params.vref[high])
    }

    /// What the reference buffer drives VREF+ with now, and when that changes
    /// as it settles. SLAU144K section 22.2.3.1.
    fn reference_output(&mut self, cx: &BusCx) -> Result<(Drive, Option<Time>), PeripheralFault> {
        let on = ctl0::REFON | ctl0::REFOUT;
        let burst = self.ctl0 & ctl0::REFBURST != 0;
        let converting = matches!(self.state, State::Converting { .. });
        let (Some(refon), Some((_, channel)), true) = (
            self.refon_since,
            self.wiring.vref_output,
            self.ctl0 & on == on && (!burst || converting),
        ) else {
            self.buffer_since = None;
            return Ok((Drive::HighZ, None));
        };
        let volts = self.params.vref[usize::from(self.ctl0 & ctl0::REF2_5V != 0)];
        let buffer = *self.buffer_since.get_or_insert(cx.time());
        let settles = t_refburst(volts, self.ctl0 & ctl0::ADC10SR != 0);
        let settled = (refon + self.params.refon[0]).max(buffer + settles);
        if cx.time() < settled {
            return Ok((Drive::Unknown, Some(settled)));
        }
        let volts = Voltage::from_uv((self.reference(cx)? * 1e6).round() as i64);
        let connected = self.enabled() & 1 << channel != 0;
        Ok((if connected { Drive::Voltage(volts) } else { Drive::Unknown }, None))
    }

    /// With REFBURST set, the reference buffer that VR+ comes through is on
    /// only while the ADC10 samples and converts, and sampling has to last
    /// tREFBURST, for the buffer to settle at `plus`. Section 22.2.5.
    fn check_burst(&self, plus: f64, sample: Time) -> Result<(), PeripheralFault> {
        // SREFx = x01 is the internal reference and x11 the buffered VeREF+.
        let buffered = (self.ctl0 >> 13) & 0b01 != 0;
        if self.ctl0 & ctl0::REFBURST == 0 || !buffered {
            return Ok(());
        }
        if sample < t_refburst(plus, self.ctl0 & ctl0::ADC10SR != 0) {
            return Err(PeripheralFault::Undefined {
                what: "a conversion with REFBURST set, sampled for less than SLAU144K's \
                       tREFBURST, which the reference buffer takes to settle",
            });
        }
        Ok(())
    }

    /// The code that `channel`, sampled over `sample`, converts to, if its
    /// voltage and the references' are known. Section 22.2.1.
    fn convert(
        &self,
        channel: u16,
        sample: Range<Time>,
        cx: &mut BusCx,
    ) -> Result<Option<u16>, PeripheralFault> {
        let sampled_for = sample.end - sample.start;
        let vin = self.input(channel, sample, cx)?;
        let [Some(plus), Some(minus)] = self.references(cx)? else { return Ok(None) };
        self.check_burst(plus, sampled_for)?;
        let Some(vin) = vin else { return Ok(None) };
        if plus <= minus {
            return Err(PeripheralFault::Undefined {
                what: "an ADC10 conversion with VR+ not above VR-",
            });
        }
        let code = (FULL_SCALE * (vin - minus) / (plus - minus)).round();
        Ok(Some(code.clamp(0.0, FULL_SCALE) as u16))
    }

    /// The conversion of `channel` is done at `time`, with `code`: load
    /// ADC10MEM, and carry on as the mode says. Figures 22-5 to 22-8.
    fn done(
        &mut self,
        channel: u16,
        code: Option<u16>,
        time: Time,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.mem = code;
        self.loaded(code.unwrap_or(0), time, cx)?;
        let (msc, enc, inch) = (self.ctl0 & ctl0::MSC != 0, self.enc(), self.inch());
        let next = match self.conseq() {
            0 => None,
            1 => (channel > 0).then(|| (channel - 1, true)),
            2 => enc.then_some((channel, false)),
            _ if channel == 0 => enc.then_some((inch, false)),
            _ => Some((channel - 1, true)),
        };
        // Without MSC, an edge of SHI starts the next, and none comes with
        // ENC clear.
        let next = next.filter(|_| msc || enc);
        match next {
            Some((channel, _)) if msc => self.sample(channel, time),
            Some((channel, busy)) => self.state = State::Next { channel, busy },
            None => {
                self.state = State::Idle;
                if self.shs() != 0 && self.conseq() < 2 {
                    self.armed = false;
                }
            }
        }
        if !matches!(self.state, State::Converting { .. }) {
            self.stop_counting(cx);
        }
        Ok(())
    }

    /// Stop counting a clock, between conversions.
    fn stop_counting(&mut self, cx: &mut BusCx) {
        if self.clock.take().is_some_and(|(_, _, line)| line.is_some()) {
            cx.shared_mut::<Shared>().clocks.count(WHO, None);
        }
    }

    /// ADC10MEM was loaded with `value` at `time`: set ADC10IFG, or have
    /// the DTC write it.
    fn loaded(&mut self, value: u16, time: Time, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.dtc1 == 0 {
            self.ctl0 |= ctl0::ADC10IFG;
            return Ok(());
        }
        let value = self.format(value);
        if !self.dtc.active {
            return Ok(());
        }
        let start = time + self.dco_start(cx)?;
        let dtc = &mut self.dtc;
        let mclk = cx.chip_clock();
        let at = mclk.time_of_edge(mclk.edge_at_or_after(start) + 1);
        let addr = dtc.pointer;
        dtc.pointer = dtc.pointer.wrapping_add(2);
        dtc.left -= 1;
        let mut ends_block = None;
        if dtc.left == 0 {
            let (two, ct) = (self.dtc0 & dtc0::TB != 0, self.dtc0 & dtc0::CT != 0);
            let last = !two || dtc.second;
            ends_block = Some(two && !dtc.second);
            dtc.second = two && !dtc.second;
            dtc.left = self.dtc1;
            if last && ct {
                dtc.pointer = self.sa.unwrap_or(0);
            } else if last {
                dtc.active = false;
            }
        }
        dtc.pending.push_back(Transfer { at, addr, value, ends_block });
        Ok(())
    }

    /// How long the DCO takes to start for a DTC write: its wake-up time in
    /// LPM3 and LPM4, which turn it off, with MCLK from the DCO, and no time
    /// otherwise. See [`crate::bcs`].
    fn dco_start(&self, cx: &BusCx) -> Result<Time, PeripheralFault> {
        let off = mode::CPUOFF | mode::SCG0 | mode::SCG1;
        let clocks = &cx.shared::<Shared>().clocks;
        if self.mode & off != off || !clocks.mclk_dco {
            return Ok(Time::ZERO);
        }
        clocks.dco_wake.ok_or(PeripheralFault::Unmodelled {
            what: "a DTC write of the ADC10's in LPM3 or LPM4 with the DCO at a frequency for \
                   which SLAS735J figure 15 gives no wake-up time",
        })
    }

    /// Whether the DTC's first pending write goes to RAM. One to flash, which
    /// SLAU144K section 7.3.3 has written only by an instruction, is
    /// undefined, and one elsewhere faults.
    fn writes_ram(&mut self, cx: &mut BusCx) -> bool {
        let addr = u32::from(self.dtc.pending.front().expect("a write is pending").addr);
        let within = |range: &Range<u32>| range.contains(&addr) || range.contains(&(addr + 1));
        if self.wiring.ram.contains(&addr) && self.wiring.ram.contains(&(addr + 1)) {
            return true;
        }
        self.dtc.pending.pop_front();
        cx.fault(match self.wiring.flash.iter().any(within) {
            true => PeripheralFault::Undefined {
                what: "a DTC write of the ADC10's to flash, which SLAU144K section 7.3.3 has \
                       written only by an instruction",
            },
            false => PeripheralFault::Unmodelled {
                what: "a DTC write of the ADC10's to an address outside RAM and flash",
            },
        });
        false
    }

    /// The DTC's first pending write was made, `ok` if something took it.
    fn transferred(&mut self, ok: bool, cx: &mut BusCx) {
        let transfer = self.dtc.pending.pop_front().expect("a write was pending");
        if !ok {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a DTC write of the ADC10's to an address that nothing takes",
            });
            return;
        }
        let both = mode::CPUOFF | mode::SCG1;
        if self.mode & both == both && !cx.shared::<Shared>().clocks.mclk_dco {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a DTC write of the ADC10's in LPM2 to LPM4 with MCLK from LFXT1 or the \
                       VLO, for which the DTC restarts MCLK from the DCO",
            });
            return;
        }
        if self.mode & mode::CPUOFF == 0 {
            self.halts += 1;
        }
        if let Some(b1) = transfer.ends_block {
            self.ctl0 |= ctl0::ADC10IFG;
            self.dtc.b1 = b1;
        }
    }

    /// ADC10MEM as it reads with `code` in it, as ADC10DF says. Table 22-8.
    fn format(&self, code: u16) -> u16 {
        match self.ctl1 & ctl1::ADC10DF {
            0 => code,
            _ => (code ^ 0x200) << 6,
        }
    }

    // ---- access ----

    /// The register at `addr`, and whether the access is a byte's of a
    /// 16-bit register.
    fn register(&self, addr: u32, size: Size) -> Result<(Register, bool), PeripheralFault> {
        let found = self.registers.iter().find(|&&(at, _)| at == addr);
        let register = found.map(|&(_, register)| register);
        let register = register.ok_or(PeripheralFault::BadDataAddress { addr })?;
        match (register.word(), size) {
            (true, Size::Byte) => Ok((register, true)),
            (true, Size::Half) | (false, Size::Byte) => Ok((register, false)),
            _ => Err(PeripheralFault::Undefined {
                what: "a word access to one of the ADC10's byte registers",
            }),
        }
    }

    /// Write ADC10CTL0 at `cx`'s time.
    fn write_ctl0(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.enc() && (value ^ self.ctl0) & ctl0::LOCKED != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a change of ADC10CTL0's bits that SLAU144K says can be modified only when \
                       ENC = 0, with ENC set",
            });
        }
        if value & ctl0::REFOUT != 0 && self.wiring.vref_output.is_none() {
            return Err(PeripheralFault::Undefined {
                what: "REFOUT of the ADC10 without a pin for VREF+",
            });
        }
        if (value ^ self.ctl0) & ctl0::REF2_5V != 0 {
            self.buffer_since = None;
        }
        let (was, enc) = (self.enc(), value & ctl0::ENC != 0);
        if value & ctl0::REFON == 0 {
            self.refon_since = None;
        } else if self.refon_since.is_none() {
            self.refon_since = Some(cx.time());
        }
        self.ctl0 = value & !ctl0::ADC10SC;
        match (was, enc) {
            (false, true) => (self.armed, self.edges_at) = (true, cx.time()),
            (true, false) => self.disabled(cx),
            _ => {}
        }
        if value & ctl0::ADC10SC == 0 {
            return Ok(());
        }
        if !enc || self.shs() != 0 {
            return Err(PeripheralFault::Undefined {
                what: "ADC10SC set with ENC clear, or with a timer's output as SHI",
            });
        }
        self.triggered(cx.time(), cx)
    }

    /// ENC was cleared: stop as the mode says. Section 22.2.6.6.
    fn disabled(&mut self, cx: &mut BusCx) {
        match self.state {
            State::Idle => {}
            State::Next { .. } => self.state = State::Idle,
            State::Converting { .. } if self.conseq() == 0 => {
                self.state = State::Idle;
                self.mem = None;
            }
            // A repeated conversion stops when it is done, and a sequence
            // at its end.
            State::Converting { .. } => return,
        }
        self.stop_counting(cx);
    }

    /// Write ADC10CTL1.
    fn write_ctl1(&mut self, value: u16, cx: &BusCx) -> Result<(), PeripheralFault> {
        let changed = value ^ self.ctl1;
        if self.enc() && changed & ctl1::LOCKED != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a change of ADC10CTL1's bits that SLAU144K says can be modified only when \
                       ENC = 0, with ENC set",
            });
        }
        if self.enc() && changed & ctl1::CONSEQ != 0 && value & ctl1::CONSEQ != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a change of the ADC10's CONSEQx to another mode than 0 with ENC set",
            });
        }
        if value & ctl1::ISSH != 0 && value & ctl1::SHS == 0 {
            return Err(PeripheralFault::Unmodelled { what: "ISSH with ADC10SC as SHI" });
        }
        self.ctl1 = value & !ctl1::BUSY;
        if changed & (ctl1::SHS | ctl1::ISSH) != 0 {
            self.edges_at = cx.time();
        }
        Ok(())
    }

    /// Write one of the DTC's registers, which may not change while the
    /// ADC10 is busy. Section 22.2.7.
    fn write_dtc(&mut self, register: Register, value: u16) -> Result<(), PeripheralFault> {
        if self.busy() {
            return Err(PeripheralFault::Undefined {
                what: "a write to the ADC10's DTC registers while ADC10BUSY is set",
            });
        }
        let byte = value as u8;
        match register {
            Register::Dtc0 => {
                if byte & dtc0::FETCH != 0 {
                    return Err(PeripheralFault::Undefined {
                        what: "ADC10FETCH, which SLAU144K says should normally be reset",
                    });
                }
                if self.dtc.active && (byte ^ self.dtc0) & dtc0::TB != 0 {
                    return Err(PeripheralFault::Undefined {
                        what: "a change of ADC10TB while the DTC transfers",
                    });
                }
                self.dtc0 = byte & (dtc0::TB | dtc0::CT);
            }
            Register::Dtc1 if byte == 0 => {
                (self.dtc1, self.dtc.active, self.dtc.b1) = (0, false, false);
            }
            Register::Dtc1 if self.dtc.active && byte != self.dtc1 => {
                return Err(PeripheralFault::Undefined {
                    what: "a change of ADC10DTC1 while the DTC transfers",
                });
            }
            Register::Dtc1 => self.dtc1 = byte,
            _ => self.write_sa(value)?,
        }
        Ok(())
    }

    /// Write ADC10SA, which starts the DTC. Figures 22-10 and 22-12.
    fn write_sa(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let two = self.dtc0 & dtc0::TB != 0;
        if self.dtc1 != 0 && two && self.dtc.b1 {
            return Err(PeripheralFault::Undefined {
                what: "a write to ADC10SA in two-block mode with ADC10B1 set",
            });
        }
        let sa = value & !1;
        self.sa = Some(sa);
        if self.dtc1 != 0 {
            let pending = std::mem::take(&mut self.dtc.pending);
            let b1 = self.dtc.b1;
            self.dtc =
                Dtc { active: true, pointer: sa, left: self.dtc1, second: false, b1, pending };
        }
        Ok(())
    }

    /// Write ADC10AE0 or ADC10AE1, of which only the bits of channels that
    /// pads carry may be set. Tables 22-6 and 22-7.
    fn write_ae(&mut self, register: Register, value: u8) -> Result<(), PeripheralFault> {
        let (shift, bits) = match register {
            Register::Ae0 => (0, &mut self.ae0),
            _ => (8, &mut self.ae1),
        };
        if u16::from(value) << shift & !self.analog != 0 {
            return Err(PeripheralFault::Undefined {
                what: "an analog enable of the ADC10 for a channel that no pad carries",
            });
        }
        *bits = value;
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (register, byte) = self.register(addr, size)?;
        self.catch_up(cx)?;
        let time = cx.time();
        let value = match register {
            Register::Ctl0 => self.ctl0,
            Register::Ctl1 => self.ctl1 | u16::from(self.busy()),
            Register::Mem => {
                if self.mem.is_none() {
                    cx.report(Finding::undefined_register(time, "the ADC10's ADC10MEM"));
                }
                self.format(self.mem.unwrap_or(0))
            }
            Register::Sa => {
                if self.sa.is_none() {
                    cx.report(Finding::undefined_register(time, "the ADC10's ADC10SA"));
                }
                self.sa.unwrap_or(0)
            }
            Register::Dtc0 => u16::from(self.dtc0 | if self.dtc.b1 { dtc0::B1 } else { 0 }),
            Register::Dtc1 => self.dtc1.into(),
            Register::Ae0 => self.ae0.into(),
            Register::Ae1 => self.ae1.into(),
        };
        Ok(u32::from(if byte { value & 0xFF } else { value }))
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
        let (register, byte) = self.register(addr, size)?;
        if byte {
            return Err(PeripheralFault::Undefined {
                what: "a byte write to a 16-bit peripheral's register, which SLAU144K section \
                       1.4.3 does not settle",
            });
        }
        self.catch_up(cx)?;
        let value = value as u16;
        let mut new = self.clone();
        match register {
            Register::Ctl0 => new.write_ctl0(value, cx)?,
            Register::Ctl1 => new.write_ctl1(value, cx)?,
            Register::Mem => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to ADC10MEM, which SLAU144K table 22-8 makes read-only",
                });
            }
            Register::Sa | Register::Dtc0 | Register::Dtc1 => new.write_dtc(register, value)?,
            Register::Ae0 | Register::Ae1 => new.write_ae(register, value as u8)?,
        }
        *self = new;
        Ok(())
    }
}

impl Registers for Regs {
    /// ADC10IFG with ADC10IE set requests `global`. Section 22.2.10.
    fn interrupts(&self, _: u64) -> u64 {
        let both = ctl0::ADC10IE | ctl0::ADC10IFG;
        u64::from(self.ctl0 & both == both) << self.vector
    }

    /// Entering its handler clears ADC10IFG.
    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        if vector != self.vector || self.ctl0 & ctl0::ADC10IFG == 0 {
            return false;
        }
        self.ctl0 &= !ctl0::ADC10IFG;
        true
    }

    /// A mode that stops ADC10CLK's source while the ADC10 samples or
    /// converts faults. See [`crate::chip`] for the bits.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.catch_up(cx)?;
        self.mode = mode.unwrap_or(0);
        let ssel = (self.ctl1 & ctl1::SSEL) >> 3;
        let stops = [0, mode::OSCOFF, mode::CPUOFF, mode::SCG1][usize::from(ssel)];
        if matches!(self.state, State::Converting { .. }) && self.mode & stops != 0 {
            return Err(PeripheralFault::Undefined {
                what: "ADC10CLK stopped by a low-power mode while the ADC10 samples or converts, \
                       which SLAU144K section 22.2.1.1 says leaves the result invalid",
            });
        }
        Ok(false)
    }

    /// The registers are "00h with POR", SLAU144K table 22-3: a PUC leaves
    /// them alone. ADC10MEM is unchanged by both.
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if reset::por(cause) {
            let halts = self.halts;
            self.clone_from(initial);
            self.halts = halts;
            return;
        }
        let converting = matches!(self.state, State::Converting { .. });
        self.through_puc = converting || !self.dtc.pending.is_empty();
        self.mode = 0;
        // The reset has the domain follow MCLK again.
        self.counting = Counting::default();
    }
}

#[cfg(test)]
mod tests;
