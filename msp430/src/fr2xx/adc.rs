//! The 10-bit ADC of the MSP430FR2433. SLAU445I chapter 21, and SLASE59F
//! sections 5.11.8 and 6.10.12.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work out each conversion from the time it was
//! triggered, at each access and when the function wakes for its next step.
//!
//! # Conversions
//!
//! Setting ADCSC with ADCENC and ADCON set starts a conversion, section
//! 21.2.5. In pulse sample mode, ADCSHP set, sampling starts at the first edge
//! of ADCCLK after it, lasts the 4 to 1024 cycles of ADCCLK that ADCSHTx
//! selects, and the conversion takes 12 more with 10 bits and 10 with 8, as
//! ADCRES says (table 21-5, figure 21-6, and SLASE59F table 5-21's tCONVERT of
//! 12 × 1 / fADCCLK). The input is read as sampling ends, and the result is in
//! ADCMEM0, with ADCIFG0 set, as the conversion ends. The ADC counts its clock
//! in a clock domain of its own, so these come at its edges, whatever MCLK (see
//! [`crate::bcs::Counting`]).
//!
//! ADCCLK is MODCLK, ACLK or SMCLK, as ADCSSELx selects, divided by the 1, 4 or
//! 64 of ADCPDIVx and the 1 to 8 of ADCDIVx (section 21.2.1.1). MODCLK runs at
//! fMODOSC, a parameter of the chip's description. An fADCCLK outside SLASE59F
//! table 5-21's 0.45 to 5.5 MHz is a finding, and so is a conversion on SMCLK
//! from the DCO that ends before the FLL has locked, as its time is not known.
//!
//! ADCCONSEQx selects the mode (section 21.2.7): one conversion of the channel
//! that ADCINCHx selects, a sequence from it down to A0, or either repeatedly.
//! With ADCMSC set, the first ADCSC starts a sequence or repeats, and each
//! conversion starts the next as it ends (section 21.2.7.5), and an ADCSC
//! meanwhile is ignored. Without it, each conversion needs an ADCSC. Clearing
//! ADCENC stops a repeated conversion at the end of the current one, and a
//! sequence at the end of the sequence. It stops a single conversion at once,
//! as it does any with ADCCONSEQx = 0, and ADCMEM0 then holds no defined value
//! (section 21.2.7.6). ADCBUSY is set from ADCSC to the end of the conversion,
//! and in a sequence until its end. ADCINCHx reads as the channel being
//! converted in a sequence (table 21-8).
//!
//! # Inputs and references
//!
//! A0 to A7 are the pins of P1, channel 14 is DVSS and 15 DVCC (SLASE59F table
//! 6-15). The pins of VEREF+ and VEREF- are those of A0 and A2. A pin is read
//! only with its ADCPCTLx set in SYSCFG2, which drives a net of the ADC's for
//! it, named like `ADC.A1.AE` (see [`crate::fr2xx::sys`]). The input's voltage
//! is that of its net against the chip's ground. A floating input, or one at a
//! voltage nobody knows, is a finding, and leaves ADCMEM0 without a defined
//! value. The result is `NADC = 1024 × (Vin − VR−) / (VR+ − VR−)`, rounded
//! down, and full scale, 03FFh, at VR+ and above (section 21.2.1), or 256 ×
//! with 8 bits. ADCSREFx selects VR+ as AVCC or the pin of VEREF+, and VR− as
//! AVSS or the pin of VEREF-.
//!
//! ADCSREFx = x01b selects the internal 1.5-V reference as VR+, and channel 13
//! converts it, both of which PMMCTL2's INTREFEN has to have on for the longest
//! tSETTLE(REF) of the chip's description, 30 µs by SLAU445I section 21.2.3.1
//! (see [`crate::fr2xx::pmm`]). SLAU445I does not say whether ADCSREFx turns
//! the reference on by itself: without INTREFEN, either faults. The
//! reference's voltage is the parameter VREF(1.5V).
//!
//! PMMCTL2's EXTREFEN puts the buffered 1.2-V reference on P1.4/A4/VREF+, which
//! "only works when the ADC is selected as the function on this pin", SLAU445I
//! section 2.2.8: the ADC drives the pin while EXTREFEN, which needs INTREFEN,
//! and A4's ADCPCTLx are set. It is at a level nobody knows until the
//! reference has settled, the chip's tSETTLE(REF) after INTREFEN, the time
//! behind REFGENRDY, and at the parameter VREF+ after, SLASE59F table 5-12,
//! whose test condition is EXTREFEN = 1. Neither document gives its load
//! regulation: the output is stiff, and more than the 1 mA that it "supports"
//! is a finding. Channel 4 converts it as it does any pin.
//!
//! Channel 12 is the temperature sensor, which PMMCTL2's TSENSOREN turns on.
//! It reads the temperature that
//! [`Config::temperature`](crate::fr2xx::chip::Config::temperature) gives, its
//! errors included, so that the sensor's voltage is the typical one at it:
//! 913 mV at 0 °C and 3.35 mV/°C more for each degree above, SLASE59F table
//! 5-22, which gives only typical values. The test sets the temperature that
//! the sensor reads, not that of the die. The sensor is read as sampling ends,
//! which has to last tSENSOR(sample), 30 µs, or less faults. The calibration
//! in the device descriptors is what
//! [`Config::descriptors`](crate::fr2xx::chip::Config::descriptors) gives. A
//! conversion of the sensor without TSENSOREN faults, and so does one without
//! INTREFEN, which SLAU445I does not say the sensor needs or not, and TI's
//! examples set with TSENSOREN. Sampling it while the chip is in LPM3 faults
//! too: SLAZ664S ADC50 has the results "erroneous" on ACLK, the one clock that
//! the model converts on in LPM3, and tSENSOR(sample) is 100 µs there.
//!
//! The sampling time that the source's resistance needs, SLASE59F table 5-21's
//! tSample, is not checked, and neither is tADCON, which the 4 cycles of ADCCLK
//! that sampling takes at least are longer than.
//!
//! # Window comparator and interrupts
//!
//! As a conversion ends, the window comparator sets ADCHIIFG if the result is
//! above ADCHI, ADCLOIFG if it is below ADCLO, and ADCINIFG otherwise, each in
//! ADCDF's format (section 21.2.7.7). A result written while the last is unread
//! sets ADCOVIFG. Reading ADCMEM0 clears ADCIFG0. Each flag with its enable in
//! ADCIE requests the interrupt `global`, and ADCIV gives the highest of them,
//! from ADCOVIFG down to ADCIFG0, and clears it, but for ADCIFG0. Writing ADCIV
//! clears them all (section 21.2.7.10.1). Changing ADCDF or ADCRES "resets the
//! threshold registers", to values that SLAU445I does not give: until both are
//! written again, a read of them is a finding, and so is the window
//! comparator's result, see below.
//!
//! # Low-power modes and resets
//!
//! A conversion goes on in LPM0, and in LPM3 on ACLK. The registers are `-(0)`,
//! reset by a POR, and keep their values through a PUC (figures 21-21 to
//! 21-33). ADCMEM0 holds no defined value after power-on.
//!
//! # Not modelled, or not settled
//!
//! A fault, as not modelled: the buffered VEREF+,
//! whose buffer's settling time SLASE59F does not give, the RTC's event and
//! TA1.1B as SHI (SLASE59F table 6-16), ADCISSH, and a conversion going on
//! through a PUC. The clock system faults at a change of ACLK or SMCLK while a
//! conversion counts it, which SLAU445I does not cover: a conversion takes its
//! clock as it starts.
//!
//! A fault, as the documents leave it unsettled:
//!
//! - a conversion before ADCSHTx is written, whose reset value table 21-2 and
//!   figure 21-21 give as 1h and the note of table 21-3 as 0h for a 10-bit ADC,
//!   and a read of ADCSHTx before then, which is a finding,
//! - extended sample mode, ADCSHP clear, with ADCSC as SHI, for which SLAU445I
//!   does not say how long ADCSC stays set,
//! - ADCSSELx = 10b, which table 21-4 gives as SMCLK and SLASE59F table 6-7
//!   does not, ADCPDIVx = 11b, ADCRES's upper bit, which table 21-5 says is not
//!   valid on a 10-bit ADC, and ADCCTL2's bit 0, which "Must be written as 0",
//! - a change of a field that "can be modified only when ADCENC = 0" with
//!   ADCENC set or a conversion going on, but for ADCCONSEQx set to 0, which
//!   section 21.2.7.6 allows; this takes in clearing ADCON within a conversion,
//!   after which "the value of the conversion register and the value of the
//!   interrupt flags are unpredictable",
//! - ADCSC with ADCENC clear, with ADCON clear, or while a conversion goes on
//!   without ADCMSC, which sets ADCTOVIFG and which SLAU445I does not say ends
//!   the conversion or not,
//! - a byte write to ADCCTL2's upper byte, which SLAZ664S ADC63 says may reset
//!   ADCHI and ADCLO,
//! - the window comparator with a threshold that changing ADCDF or ADCRES has
//!   reset, if one of its interrupts is enabled, and a read of ADCIFG or ADCIV
//!   after it compared so, until ADCIFG or ADCIV is written,
//! - a byte write to a threshold whose other byte is not known,
//! - a byte read of ADCMEM0's or ADCIV's upper byte, which may or may not clear
//!   their flags, and a write to ADCMEM0, which "corrupts the results", table
//!   21-6,
//! - LPM3 while the ADC converts on SMCLK, which SLASE59F table 6-1 has off in
//!   LPM3 and SLAU445I section 3.2.12 keeps on the request of a peripheral with
//!   SMCLKREQEN, or on MODCLK, which table 6-1 has off in LPM3 and section
//!   3.2.15.1 keeps on the ADC's request, and LPM4 while it converts, which
//!   table 6-1 has the ADC off in.

// TODO: measure on an MSP430FR2433 how long after ADCSC sampling starts, when
// ADCSC reads as 0 again, whether the window comparator's flags come a cycle of
// ADCCLK after ADCIFG0, as section 21.2.5 has it need "one additional ADCCLK
// cycle", whether a result equal to a threshold sets ADCINIFG, which code a
// voltage between two gives, and what ADCSHTx is after a POR.

use std::ops::{Range, RangeInclusive};
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Measured, Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault, Voltage};
use microsim_desc::Peripheral as Description;

use super::cs::{Line, csctl8};
use super::sys::{Depth, Shared, depth};
use super::{lane_read, lane_write};
use crate::bcs::{Counting, Tick};

/// ADCCTL0's bits. SLAU445I section 21.3.1, table 21-3.
pub mod ctl0 {
    pub const ADCSHT: u16 = 0x0F00;
    pub const ADCMSC: u16 = 0x0080;
    pub const ADCON: u16 = 0x0010;
    pub const ADCENC: u16 = 0x0002;
    pub const ADCSC: u16 = 0x0001;
    /// The bits that "can be modified only when ADCENC = 0".
    pub const LOCKED: u16 = ADCSHT | ADCMSC | ADCON;
    pub(super) const WRITABLE: u16 = LOCKED | ADCENC | ADCSC;
}

/// ADCCTL1's bits. SLAU445I section 21.3.2, table 21-4.
pub mod ctl1 {
    pub const ADCSHS: u16 = 0x0C00;
    pub const ADCSHP: u16 = 0x0200;
    pub const ADCISSH: u16 = 0x0100;
    pub const ADCDIV: u16 = 0x00E0;
    pub const ADCSSEL: u16 = 0x0018;
    pub const ADCCONSEQ: u16 = 0x0006;
    #[cfg(test)]
    pub const ADCBUSY: u16 = 0x0001;
    /// The bits that "can be modified only when ADCENC = 0", but for
    /// ADCCONSEQx, which may be set to 0.
    pub const LOCKED: u16 = ADCSHS | ADCSHP | ADCISSH | ADCDIV | ADCSSEL;
    pub(super) const WRITABLE: u16 = LOCKED | ADCCONSEQ;
}

/// ADCCTL2's bits. SLAU445I section 21.3.3, table 21-5.
pub mod ctl2 {
    pub const ADCPDIV: u16 = 0x0300;
    pub const ADCRES: u16 = 0x0030;
    /// ADCRES's lower bit, 10 bits rather than 8.
    pub const ADCRES_10: u16 = 0x0010;
    pub const ADCDF: u16 = 0x0008;
    pub const ADCSR: u16 = 0x0004;
    /// Bit 0, "Reserved. Must be written as 0."
    pub const RESERVED: u16 = 0x0001;
    pub(super) const WRITABLE: u16 = ADCPDIV | ADCRES | ADCDF | ADCSR | RESERVED;
}

/// ADCMCTL0's bits. SLAU445I section 21.3.6, table 21-8.
pub mod mctl0 {
    pub const ADCSREF: u16 = 0x0070;
    pub const ADCINCH: u16 = 0x000F;
}

/// The bits of ADCIE and ADCIFG. SLAU445I tables 21-13 and 21-14.
pub mod ifg {
    pub const ADCIFG0: u16 = 0x0001;
    pub const ADCINIFG: u16 = 0x0002;
    pub const ADCLOIFG: u16 = 0x0004;
    pub const ADCHIIFG: u16 = 0x0008;
    pub const ADCOVIFG: u16 = 0x0010;
    pub const ADCTOVIFG: u16 = 0x0020;
    pub const ALL: u16 = 0x003F;
    /// The window comparator's.
    pub const WINDOW: u16 = ADCINIFG | ADCLOIFG | ADCHIIFG;
}

/// The registers' offsets. Table 21-2.
mod offset {
    pub const ADCCTL0: u32 = 0x00;
    pub const ADCCTL1: u32 = 0x02;
    pub const ADCCTL2: u32 = 0x04;
    pub const ADCLO: u32 = 0x06;
    pub const ADCHI: u32 = 0x08;
    pub const ADCMCTL0: u32 = 0x0A;
    pub const ADCMEM0: u32 = 0x12;
    pub const ADCIE: u32 = 0x1A;
    pub const ADCIFG: u32 = 0x1C;
    pub const ADCIV: u32 = 0x1E;
}

/// ADCIV's values for the flags, from the highest priority. Table 21-15.
const VECTORS: [(u16, u16); 6] = [
    (ifg::ADCOVIFG, 0x02),
    (ifg::ADCTOVIFG, 0x04),
    (ifg::ADCHIIFG, 0x06),
    (ifg::ADCLOIFG, 0x08),
    (ifg::ADCINIFG, 0x0A),
    (ifg::ADCIFG0, 0x0C),
];

/// The cycles of ADCCLK that ADCSHTx selects. Table 21-3.
const SAMPLE: [u64; 16] =
    [4, 8, 16, 32, 64, 96, 128, 192, 256, 384, 512, 768, 1024, 1024, 1024, 1024];

/// The predividers that ADCPDIVx selects, but for the reserved 11b. Table
/// 21-5.
const PREDIVIDE: [u64; 3] = [1, 4, 64];

/// fADCCLK's range for the specified linearity, in Hz. SLASE59F table 5-21.
const FADCCLK: RangeInclusive<u64> = 450_000..=5_500_000;

/// ADCCTL0's ADCSHTx after a POR as table 21-2 and figure 21-21 give it, which
/// the note of table 21-3 does not.
const ADCSHT_RESET: u16 = 0x0100;

/// ADCHI after a POR. Table 21-9.
const ADCHI_RESET: u16 = 0x03FF;

/// What the ADC is named as among those that count a clock, and in findings.
const WHO: &str = "the ADC";

/// What reads of the inputs are reported as.
const BY: &str = "an ADC input";

/// The low-power mode's bits, SR's bits 7:4 shifted down.
mod mode {
    pub const OSCOFF: u32 = 0b0010;
    pub const SCG1: u32 = 0b1000;
    /// LPM3's: CPUOFF, SCG0 and SCG1.
    pub const LPM3: u32 = 0b1101;
}

/// The temperature sensor's voltage at 0 °C, VSENSOR, and its slope,
/// TCSENSOR, both typical. SLASE59F table 5-22.
const VSENSOR: f64 = 0.913;
const TCSENSOR: f64 = 0.003_35;

/// The temperature sensor's voltage at `celsius`, as SLASE59F table 5-22 note
/// 2 computes it: `VSENSE = TCSENSOR × (Temperature, °C) + VSENSOR`.
fn sensor_volts(celsius: f64) -> f64 {
    TCSENSOR * celsius + VSENSOR
}

/// The parameters that the chip's description gives the ADC, and the
/// temperature that the test gives its sensor.
#[derive(Clone, Debug)]
pub struct Params {
    /// The internal 1.5-V reference, in volts.
    pub vref: f64,
    /// The longest tSETTLE(REF), which a conversion against the reference has
    /// to wait for after INTREFEN.
    pub settle: Time,
    /// tSENSOR(sample)'s minimum in active mode and the LPMs above LPM3.
    pub sensor_sample: Time,
    /// This chip's tSETTLE(REF), after which VREF+ is at its voltage.
    pub ready: Time,
    /// VREF+, the 1.2-V reference on A4, in volts.
    pub vref_plus: f64,
    /// The temperature that the temperature sensor reads, in °C, if given.
    pub temperature: Option<Measured<f64>>,
}

/// A pin that the ADC reads, and the net of its analog enable.
#[derive(Clone, Copy, Debug)]
pub struct Input {
    pub pin: NetId,
    pub enable: NetId,
}

/// The output of the 1.2-V reference on A4.
#[derive(Clone, Copy, Debug)]
pub struct Output {
    /// The driver of the pin, see [`VREF_OUTPUT`].
    pub driver: DriverId,
    /// The net of A4's analog enable.
    pub enable: NetId,
    /// `PMM.EXTREFEN`'s net, high while PMMCTL2's EXTREFEN is set.
    pub extref: NetId,
}

/// The output VREF+ of the 1.2-V reference: stiff, as SLASE59F gives no load
/// regulation, and good for 1 mA, SLAU445I section 2.2.8.
pub const VREF_OUTPUT: Electrical = {
    let ohms = 1.0;
    let (low, high, pull_down, pull_up) = (ohms, ohms, ohms, ohms);
    Electrical { low, high, pull_down, pull_up, max_sink: 1e-3, max_source: 1e-3 }
};

/// What the ADC is connected to.
#[derive(Clone, Debug)]
pub struct Wiring {
    /// The pin of each channel, A0 to A15, where a pad carries it.
    pub channels: [Option<Input>; 16],
    /// The pins of VEREF+ and VEREF-.
    pub veref_plus: Option<Input>,
    pub veref_minus: Option<Input>,
    /// The output of VREF+, where a pad carries it.
    pub vref_output: Option<Output>,
    /// The chip's supply, which AVCC and AVSS are.
    pub rails: Rails,
}

/// The clock that ADCSSELx selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Modclk,
    Aclk,
    Smclk,
}

/// Where a conversion is.
#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Idle,
    /// Waiting for ADCSC to convert `channel`, as the next of a sequence if
    /// `busy`.
    Next {
        channel: u16,
        busy: bool,
    },
    /// Converting `channel`: sampling from `start` until `sampled`, and done
    /// at `done`. `code` is what was sampled, once it has been, and None if
    /// the input had no voltage the ADC knows.
    Converting {
        channel: u16,
        start: Time,
        sampled: Time,
        done: Time,
        code: Option<Option<u16>>,
    },
}

/// The ADC's registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    /// The interrupt's vector.
    vector: u32,
    wiring: Arc<Wiring>,
    /// ADCCTL0, without ADCSC, which reads as 0.
    ctl0: u16,
    /// ADCSHTx has been written since a POR.
    sht_known: bool,
    /// ADCCTL1, without ADCBUSY.
    ctl1: u16,
    ctl2: u16,
    /// ADCLO and ADCHI, unless changing ADCDF or ADCRES reset them.
    lo: Option<u16>,
    hi: Option<u16>,
    mctl0: u16,
    /// The last result, as a code, if it holds a defined value.
    mem: Option<u16>,
    /// The last result has not been read.
    unread: bool,
    ie: u16,
    ifg: u16,
    /// The window comparator compared with a threshold that is not known, and
    /// its flags are not known.
    window_unknown: bool,
    /// A sequence has ended, and ADCINCHx reads as a channel that SLAU445I
    /// does not give, until ADCMCTL0 is written.
    sequenced: bool,
    /// ADCCLK's source, its divider and which clock it is, while the ADC
    /// converts.
    clock: Option<(Tick, u64, Source)>,
    state: State,
    /// A conversion went on as a PUC came, which leaves it alone.
    through_reset: bool,
    /// The ADC's clock domain.
    counting: Counting,
    params: Arc<Params>,
    /// The low-power mode that the chip is in, SR's bits from CPUOFF.
    mode: u32,
    /// The temperature sensor is being sampled, and the chip has been in LPM3
    /// while it was.
    sensor_in_lpm3: bool,
}

pub type Adc = Async<Regs>;

/// The ADC `description`, connected as `wiring` says.
pub fn new(description: &Description, wiring: Wiring, params: Params) -> Result<Adc, String> {
    let interrupt = description.interrupts.iter().find(|i| i.name == "global");
    let Some(vector) = interrupt.map(|i| i.number) else {
        return Err(format!("{} has no interrupt global", description.name));
    };
    let regs = Regs {
        base: description.base.unwrap_or(0),
        vector,
        wiring: Arc::new(wiring),
        ctl0: ADCSHT_RESET,
        sht_known: false,
        ctl1: 0,
        ctl2: ctl2::ADCRES_10,
        lo: Some(0),
        hi: Some(ADCHI_RESET),
        mctl0: 0,
        mem: None,
        unread: false,
        ie: 0,
        ifg: 0,
        window_unknown: false,
        sequenced: false,
        clock: None,
        state: State::Idle,
        through_reset: false,
        counting: Counting::default(),
        params: Arc::new(params),
        mode: 0,
        sensor_in_lpm3: false,
    };
    Ok(Async::new(regs, behaviour))
}

/// Start once the chip runs, then keep the conversions worked out: again after
/// a write, after the core sleeps or wakes, after its clock changes, and at
/// the next step of a conversion.
async fn behaviour(cx: Cx<Regs>) {
    cx.running().await;
    cx.access(Regs::start);
    let output = cx.regs(|regs| regs.wiring.vref_output);
    let mut on_vref = Drive::HighZ;
    loop {
        let wake = cx.access(|regs, bus| match regs.catch_up(bus) {
            Ok(()) => {
                regs.counting.follow(regs.tick(), bus);
                let (vref, settled) = regs.reference_output(bus);
                let wake = [regs.next_step(), settled].into_iter().flatten().min();
                Some((wake.map(|time| bus.clock.edge_at_or_after(time)), vref))
            }
            Err(fault) => {
                bus.fault(fault);
                None
            }
        });
        // After a fault the conversion cannot go on.
        let Some((wake, vref)) = wake else { return };
        if let Some(output) = output
            && vref != on_vref
        {
            on_vref = vref;
            cx.drive(output.driver, vref);
        }
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        let waits = waits.chain(wake.map(|cycle| cx.until(cycle)));
        let watched = output.into_iter().flat_map(|output| [output.enable, output.extref]);
        first(waits.chain(watched.map(|net| cx.changed(net)))).await;
    }
}

impl Regs {
    fn enc(&self) -> bool {
        self.ctl0 & ctl0::ADCENC != 0
    }

    fn conseq(&self) -> u16 {
        (self.ctl1 & ctl1::ADCCONSEQ) >> 1
    }

    fn inch(&self) -> u16 {
        self.mctl0 & mctl0::ADCINCH
    }

    fn busy(&self) -> bool {
        matches!(self.state, State::Converting { .. } | State::Next { busy: true, .. })
    }

    fn converting(&self) -> bool {
        matches!(self.state, State::Converting { .. })
    }

    /// The result's bits, 10 or 8, as ADCRES selects.
    fn bits(&self) -> u32 {
        if self.ctl2 & ctl2::ADCRES_10 != 0 { 10 } else { 8 }
    }

    fn signed(&self) -> bool {
        self.ctl2 & ctl2::ADCDF != 0
    }

    /// The clock that the ADC's domain has the edges of: ADCCLK's source,
    /// while it converts.
    fn tick(&self) -> Option<Tick> {
        self.clock.filter(|_| self.converting()).map(|(tick, ..)| tick)
    }

    /// What VREF+ is driven with now, and when that changes as the reference
    /// settles: the 1.2-V reference while EXTREFEN and A4's ADCPCTLx are set.
    fn reference_output(&self, cx: &BusCx) -> (Drive, Option<Time>) {
        let Some(output) = self.wiring.vref_output else { return (Drive::HighZ, None) };
        let on = |net| cx.nets.level(net) == Level::High;
        let since = cx.shared::<Shared>().reference.since;
        let (Some(since), true, true) = (since, on(output.extref), on(output.enable)) else {
            return (Drive::HighZ, None);
        };
        let ready = since + self.params.ready;
        match cx.time() < ready {
            true => (Drive::Unknown, Some(ready)),
            false => (Drive::Voltage(Voltage::from(self.params.vref_plus)), None),
        }
    }

    /// Start working the conversions out, as the chip starts to run.
    fn start(&mut self, cx: &mut BusCx) {
        if self.through_reset {
            cx.fault(PeripheralFault::Unmodelled {
                what: "the ADC converting through a PUC, which leaves its registers alone",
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

    /// Work the conversions out up to `cx`'s time, each step in turn.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        while let Some(time) = self.next_step().filter(|&time| time <= cx.time()) {
            self.step(time, cx)?;
        }
        Ok(())
    }

    /// ADCSC was set at `time`: convert, if ADCENC and the mode let it.
    fn triggered(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let msc = self.ctl0 & ctl0::ADCMSC != 0;
        let channel = match self.state {
            State::Idle => self.inch(),
            State::Next { channel, .. } => channel,
            State::Converting { .. } if msc && self.conseq() != 0 => return Ok(()),
            State::Converting { .. } => {
                return Err(PeripheralFault::Undefined {
                    what: "ADCSC set while the ADC samples or converts without ADCMSC, which \
                           sets ADCTOVIFG and which SLAU445I does not say ends the conversion",
                });
            }
        };
        if self.ctl0 & ctl0::ADCON == 0 {
            return Err(PeripheralFault::Undefined { what: "ADCSC set with ADCON clear" });
        }
        if self.ctl1 & ctl1::ADCSHP == 0 {
            return Err(PeripheralFault::Undefined {
                what: "extended sample mode with ADCSC as SHI, for which SLAU445I does not say \
                       how long ADCSC stays set",
            });
        }
        if !self.sht_known {
            return Err(PeripheralFault::Undefined {
                what: "a conversion before ADCSHTx is written, whose reset value SLAU445I table \
                       21-2 gives as 1h and the note of table 21-3 as 0h for a 10-bit ADC",
            });
        }
        let (tick, divider, source) = self.source(cx)?;
        if !FADCCLK.contains(&(tick.hz / divider)) {
            let by = "the ADC's ADCCLK, outside SLASE59F's fADCCLK";
            let kind = FindingKind::ClockFrequency;
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        self.clock = Some((tick, divider, source));
        let line = match source {
            Source::Modclk => None,
            Source::Aclk => Some(Line::Aclk),
            Source::Smclk => Some(Line::Smclk),
        };
        cx.shared_mut::<Shared>().clocks.count(WHO, line);
        self.sample(channel, tick.nth_after(time, divider));
        Ok(())
    }

    /// Start sampling `channel` at `start`, an edge of ADCCLK.
    fn sample(&mut self, channel: u16, start: Time) {
        let (tick, divider, _) = self.clock.expect("the ADC has its clock");
        let cycles = SAMPLE[usize::from((self.ctl0 & ctl0::ADCSHT) >> 8)];
        let sampled = tick.nth_after(start, cycles * divider);
        let convert = if self.bits() == 10 { 12 } else { 10 };
        let done = tick.nth_after(sampled, convert * divider);
        self.state = State::Converting { channel, start, sampled, done, code: None };
        self.sensor_in_lpm3 = channel == 12 && self.mode & mode::LPM3 == mode::LPM3;
    }

    /// ADCCLK's source as ADCSSELx selects it, with the dividers of ADCPDIVx
    /// and ADCDIVx. SMCLK runs unless SMCLKOFF stops it without SMCLKREQEN.
    fn source(&self, cx: &BusCx) -> Result<(Tick, u64, Source), PeripheralFault> {
        let predivider = PREDIVIDE[usize::from((self.ctl2 & ctl2::ADCPDIV) >> 8)];
        let divider = predivider * (u64::from((self.ctl1 & ctl1::ADCDIV) >> 5) + 1);
        let clocks = &cx.shared::<Shared>().clocks;
        let source = match (self.ctl1 & ctl1::ADCSSEL) >> 3 {
            0 => return Ok((clocks.modclk, divider, Source::Modclk)),
            1 => Source::Aclk,
            _ => Source::Smclk,
        };
        if source == Source::Smclk && clocks.smclk_off && clocks.requests & csctl8::SMCLKREQEN == 0
        {
            return Err(PeripheralFault::Undefined {
                what: "a conversion on SMCLK, which SMCLKOFF stops, which SLAU445I section \
                       21.2.1.1 says leaves the result invalid",
            });
        }
        let line = if source == Source::Aclk { Line::Aclk } else { Line::Smclk };
        Ok((clocks.get(line), divider, source))
    }

    /// The next step of the conversion, due at `time`: the end of sampling, or
    /// of the conversion.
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

    /// The voltage of `net` against AVSS, if it has one the ADC knows. A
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

    /// AVCC, which a source holds.
    fn vcc(&self, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let rails = self.wiring.rails;
        let vcc = cx.nets.voltage(rails.vcc, rails.gnd);
        vcc.ok_or(PeripheralFault::Unmodelled { what: "the ADC with no voltage known for AVCC" })
    }

    /// The voltage of the pin `input`, which a pad has to carry and ADCPCTLx
    /// make analog.
    fn pin(&self, input: Option<Input>, cx: &mut BusCx) -> Result<Option<f64>, PeripheralFault> {
        let Some(input) = input else {
            return Err(PeripheralFault::Undefined {
                what: "an ADC channel or reference that no pad of the chip carries",
            });
        };
        if cx.nets.level(input.enable) != Level::High {
            return Err(PeripheralFault::Undefined {
                what: "an ADC input or reference on a pin that ADCPCTLx in SYSCFG2 does not make \
                       analog",
            });
        }
        Ok(self.volts(input.pin, cx))
    }

    /// The voltage of `channel`, sampled over `sample`. SLASE59F table 6-15.
    fn input(
        &self,
        channel: u16,
        sample: Range<Time>,
        cx: &mut BusCx,
    ) -> Result<Option<f64>, PeripheralFault> {
        match channel {
            0..=9 => self.pin(self.wiring.channels[usize::from(channel)], cx),
            12 => self.sensor(sample, cx),
            13 => Ok(Some(self.internal(
                "the ADC's channel 13 without PMMCTL2's INTREFEN, which SLAU445I section 2.2.8 \
                 has make the reference available to it",
                cx,
            )?)),
            14 => Ok(Some(0.0)),
            15 => Ok(Some(self.vcc(cx)?)),
            _ => Err(PeripheralFault::Undefined {
                what: "ADCINCHx 1010b or 1011b, which SLASE59F table 6-15 has as not used",
            }),
        }
    }

    /// The internal 1.5-V reference, which PMMCTL2's INTREFEN has to have on
    /// for the longest tSETTLE(REF). Without INTREFEN, the fault is
    /// `without`.
    fn internal(&self, without: &'static str, cx: &BusCx) -> Result<f64, PeripheralFault> {
        let Some(since) = cx.shared::<Shared>().reference.since else {
            return Err(PeripheralFault::Undefined { what: without });
        };
        if cx.time() < since + self.params.settle {
            return Err(PeripheralFault::Undefined {
                what: "the ADC's internal 1.5-V reference within the longest tSETTLE(REF) of \
                       PMMCTL2's INTREFEN, 30 µs by SLAU445I section 21.2.3.1",
            });
        }
        Ok(self.params.vref)
    }

    /// The temperature sensor's voltage, sampled over `sample`: the typical
    /// one at the temperature that the test gives. SLASE59F table 5-22, and
    /// SLAU445I section 21.2.7.8.
    fn sensor(&self, sample: Range<Time>, cx: &BusCx) -> Result<Option<f64>, PeripheralFault> {
        let reference = cx.shared::<Shared>().reference;
        if !reference.sensor {
            return Err(PeripheralFault::Undefined {
                what: "the ADC's temperature sensor with PMMCTL2's TSENSOREN clear, which \
                       SLAU445I section 2.2.9 says \"must be set to turn on the sensor\"",
            });
        }
        if reference.since.is_none() {
            return Err(PeripheralFault::Undefined {
                what: "the ADC's temperature sensor without PMMCTL2's INTREFEN, which SLAU445I \
                       does not say the sensor needs or not",
            });
        }
        if self.sensor_in_lpm3 {
            return Err(PeripheralFault::Undefined {
                what: "the ADC's temperature sensor sampled in LPM3 on ACLK, which SLAZ664S \
                       ADC50 says may give erroneous results",
            });
        }
        if sample.end - sample.start < self.params.sensor_sample {
            return Err(PeripheralFault::Undefined {
                what: "the ADC's temperature sensor sampled for less than its tSENSOR(sample)",
            });
        }
        let temperature = self.params.temperature.as_ref();
        let Some(celsius) = temperature.and_then(|given| cx.measure(given, sample.end)) else {
            return Err(PeripheralFault::Unmodelled {
                what: "the ADC's temperature sensor without a temperature for it to read \
                       (Config::temperature, or the Die of a part built by name)",
            });
        };
        Ok(Some(sensor_volts(celsius)))
    }

    /// VR+ and VR−, as ADCSREFx selects them. Table 21-8.
    fn references(&self, cx: &mut BusCx) -> Result<[Option<f64>; 2], PeripheralFault> {
        let sref = (self.mctl0 & mctl0::ADCSREF) >> 4;
        let plus = match sref & 0b11 {
            0 => Some(self.vcc(cx)?),
            1 => Some(self.internal(
                "the ADC's ADCSREFx = x01b without PMMCTL2's INTREFEN, which SLAU445I does not \
                 say turns the reference on",
                cx,
            )?),
            2 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the ADC's buffered VEREF+, whose buffer's settling time SLASE59F does \
                           not give",
                });
            }
            _ => self.pin(self.wiring.veref_plus, cx)?,
        };
        let minus = match sref & 0b100 {
            0 => Some(0.0),
            _ => self.pin(self.wiring.veref_minus, cx)?,
        };
        Ok([plus, minus])
    }

    /// The code that `channel` converts to, if its voltage and the
    /// references' are known. Section 21.2.1.
    fn convert(
        &self,
        channel: u16,
        sample: Range<Time>,
        cx: &mut BusCx,
    ) -> Result<Option<u16>, PeripheralFault> {
        let vin = self.input(channel, sample, cx)?;
        let [Some(plus), Some(minus)] = self.references(cx)? else { return Ok(None) };
        let Some(vin) = vin else { return Ok(None) };
        if plus <= minus {
            return Err(PeripheralFault::Undefined {
                what: "an ADC conversion with VR+ not above VR-",
            });
        }
        let codes = f64::from(1u16 << self.bits());
        let code = (codes * (vin - minus) / (plus - minus)).floor();
        Ok(Some(code.clamp(0.0, codes - 1.0) as u16))
    }

    /// The conversion of `channel` is done at `time`, with `code`: load
    /// ADCMEM0, have the window comparator compare it, and carry on as the
    /// mode says. Figures 21-10 to 21-17.
    fn done(
        &mut self,
        channel: u16,
        code: Option<u16>,
        time: Time,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let smclk = matches!(self.clock, Some((_, _, Source::Smclk)));
        if smclk && !cx.shared::<Shared>().clocks.known_at(Line::Smclk, time) {
            cx.report(Finding::unknown_frequency(time, WHO));
        }
        if self.unread {
            self.ifg |= ifg::ADCOVIFG;
        }
        (self.mem, self.unread) = (code, true);
        self.ifg |= ifg::ADCIFG0;
        self.compare(code)?;
        let (msc, enc, inch) = (self.ctl0 & ctl0::ADCMSC != 0, self.enc(), self.inch());
        let next = match self.conseq() {
            0 => None,
            1 => (channel > 0).then(|| (channel - 1, true)),
            2 => enc.then_some((channel, false)),
            _ if channel == 0 => enc.then_some((inch, false)),
            _ => Some((channel - 1, true)),
        };
        // Without ADCMSC, ADCSC starts the next, which ADCENC has to be set
        // for.
        let next = next.filter(|_| msc || enc);
        match next {
            Some((channel, _)) if msc => self.sample(channel, time),
            Some((channel, busy)) => self.state = State::Next { channel, busy },
            None => {
                self.state = State::Idle;
                self.sequenced = self.conseq() & 1 != 0;
            }
        }
        if !self.converting() {
            self.stop_counting(cx);
        }
        Ok(())
    }

    /// Have the window comparator compare `code`, in ADCDF's format, with
    /// ADCLO and ADCHI. Section 21.2.7.7.
    fn compare(&mut self, code: Option<u16>) -> Result<(), PeripheralFault> {
        let (Some(code), Some(lo), Some(hi)) = (code, self.lo, self.hi) else {
            if self.ie & ifg::WINDOW != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "the ADC's window comparator with a result or a threshold that is not \
                           known, as changing ADCDF or ADCRES resets the thresholds",
                });
            }
            self.window_unknown = true;
            return Ok(());
        };
        let value = self.format(code);
        let (above, below) = match self.signed() {
            true => ((value as i16) > (hi as i16), (value as i16) < (lo as i16)),
            false => (value > hi, value < lo),
        };
        if above {
            self.ifg |= ifg::ADCHIIFG;
        }
        if below {
            self.ifg |= ifg::ADCLOIFG;
        }
        if !above && !below {
            self.ifg |= ifg::ADCINIFG;
        }
        Ok(())
    }

    /// Stop counting a clock, between conversions.
    fn stop_counting(&mut self, cx: &mut BusCx) {
        if self.clock.take().is_some() {
            cx.shared_mut::<Shared>().clocks.count(WHO, None);
        }
    }

    /// ADCMEM0 as it reads with `code` in it, as ADCDF says: right-justified,
    /// or left-justified in 2s complement. Tables 21-6 and 21-7.
    fn format(&self, code: u16) -> u16 {
        let bits = self.bits();
        match self.signed() {
            true => (code ^ 1 << (bits - 1)) << (16 - bits),
            false => code,
        }
    }

    /// The bits of ADCLO and ADCHI that ADCDF and ADCRES leave writable.
    /// Tables 21-9 to 21-12.
    fn threshold_bits(&self) -> u16 {
        let bits = self.bits();
        match self.signed() {
            true => !((1 << (16 - bits)) - 1),
            false => (1 << bits) - 1,
        }
    }

    /// Whether a field that "can be modified only when ADCENC = 0" may change.
    fn locked(&self) -> bool {
        self.enc() || self.busy()
    }

    // ---- writes ----

    /// Write ADCCTL0 at `cx`'s time.
    fn ctl0_write(&mut self, value: u16, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let value = value & ctl0::WRITABLE;
        if self.locked() && (value ^ self.ctl0) & ctl0::LOCKED != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a change of ADCSHTx, ADCMSC or ADCON with ADCENC set or a conversion \
                       going on, which SLAU445I table 21-3 does not allow",
            });
        }
        let (was, enc) = (self.enc(), value & ctl0::ADCENC != 0);
        self.ctl0 = value & !ctl0::ADCSC;
        if was && !enc {
            self.disabled(cx);
        }
        if value & ctl0::ADCSC == 0 {
            return Ok(());
        }
        if !enc || self.ctl1 & ctl1::ADCSHS != 0 {
            return Err(PeripheralFault::Undefined {
                what: "ADCSC set with ADCENC clear, or with another SHI than ADCSC",
            });
        }
        self.triggered(cx.time(), cx)
    }

    /// ADCENC was cleared: stop as the mode says. Section 21.2.7.6.
    fn disabled(&mut self, cx: &mut BusCx) {
        match self.state {
            State::Idle => {}
            State::Next { .. } => self.state = State::Idle,
            State::Converting { .. } if self.conseq() == 0 => {
                self.state = State::Idle;
                self.mem = None;
            }
            // A repeated conversion stops when it is done, and a sequence at
            // its end.
            State::Converting { .. } => return,
        }
        self.stop_counting(cx);
    }

    /// Write ADCCTL1.
    fn ctl1_write(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let value = value & ctl1::WRITABLE;
        let changed = value ^ self.ctl1;
        if self.locked() && changed & ctl1::LOCKED != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a change of ADCCTL1's bits with ADCENC set or a conversion going on, which \
                       SLAU445I table 21-4 does not allow",
            });
        }
        if self.locked() && changed & ctl1::ADCCONSEQ != 0 && value & ctl1::ADCCONSEQ != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a change of ADCCONSEQx to another mode than 0 with ADCENC set or a \
                       conversion going on",
            });
        }
        if value & ctl1::ADCSSEL == 0x0010 {
            return Err(PeripheralFault::Undefined {
                what: "ADCSSELx = 10b, which SLAU445I table 21-4 gives as SMCLK and SLASE59F \
                       table 6-7 does not",
            });
        }
        if matches!(value & ctl1::ADCSHS, 0x0400 | 0x0800) {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC's event or TA1.1B as the ADC's SHI, SLASE59F table 6-16",
            });
        }
        if value & ctl1::ADCISSH != 0 {
            return Err(PeripheralFault::Unmodelled { what: "ADCISSH, which inverts SHI" });
        }
        self.ctl1 = value;
        Ok(())
    }

    /// Write ADCCTL2 with `value`, the whole register after the access.
    fn ctl2_write(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let value = value & ctl2::WRITABLE;
        if self.locked() && value != self.ctl2 {
            return Err(PeripheralFault::Undefined {
                what: "a change of ADCCTL2 with ADCENC set or a conversion going on, which \
                       SLAU445I table 21-5 does not allow",
            });
        }
        let what = if value & ctl2::ADCPDIV == ctl2::ADCPDIV {
            "ADCPDIVx = 11b, which SLAU445I table 21-5 reserves"
        } else if value & ctl2::ADCRES & !ctl2::ADCRES_10 != 0 {
            "ADCRES's upper bit, which SLAU445I table 21-5 says is not valid on a 10-bit ADC"
        } else if value & ctl2::RESERVED != 0 {
            "ADCCTL2's bit 0, which SLAU445I table 21-5 says must be written as 0"
        } else {
            ""
        };
        if !what.is_empty() {
            return Err(PeripheralFault::Undefined { what });
        }
        // "Changing the ADCDF or ADCRES bit resets the threshold registers",
        // to values that SLAU445I does not give. Section 21.2.7.7.
        if (value ^ self.ctl2) & (ctl2::ADCDF | ctl2::ADCRES) != 0 {
            (self.lo, self.hi) = (None, None);
        }
        self.ctl2 = value;
        Ok(())
    }

    /// Write ADCMCTL0 with `value`.
    fn mctl0_write(&mut self, value: u16) -> Result<(), PeripheralFault> {
        let value = value & (mctl0::ADCSREF | mctl0::ADCINCH);
        if self.locked() && value != self.mctl0 {
            return Err(PeripheralFault::Undefined {
                what: "a change of ADCMCTL0 with ADCENC set or a conversion going on, which \
                       SLAU445I table 21-8 does not allow",
            });
        }
        (self.mctl0, self.sequenced) = (value, false);
        Ok(())
    }

    /// The threshold `old` after an access of `size` at `addr` writes `value`
    /// to it.
    fn threshold(
        &self,
        old: Option<u16>,
        (addr, size): (u32, Size),
        value: u32,
    ) -> Result<Option<u16>, PeripheralFault> {
        let old = match (old, size) {
            (Some(old), _) => old,
            (None, Size::Byte) => {
                return Err(PeripheralFault::Undefined {
                    what: "a byte write to ADCLO or ADCHI while its other byte is not known, as \
                           changing ADCDF or ADCRES resets it",
                });
            }
            (None, _) => 0,
        };
        Ok(Some(lane_write(old, addr, size, value) & self.threshold_bits()))
    }

    // ---- reads ----

    /// ADCCTL0, whose ADCSHTx a read of which before it is written is a
    /// finding.
    fn ctl0_read(&self, addr: u32, size: Size, cx: &mut BusCx) -> u16 {
        if !self.sht_known && (size != Size::Byte || addr & 1 != 0) {
            let by = "the ADC's ADCSHTx, whose reset value SLAU445I tables 21-2 and 21-3 differ on";
            cx.report(Finding::undefined_register(cx.time(), by));
        }
        self.ctl0
    }

    /// ADCMCTL0, whose ADCINCHx reads as the channel being converted in a
    /// sequence. Table 21-8.
    fn mctl0_read(&self, cx: &mut BusCx) -> u16 {
        if self.conseq() & 1 == 0 {
            return self.mctl0;
        }
        let channel = match self.state {
            State::Next { channel, .. } | State::Converting { channel, .. } => channel,
            State::Idle if self.sequenced => {
                let by = "the ADC's ADCINCHx after a sequence, which SLAU445I does not give";
                cx.report(Finding::undefined_register(cx.time(), by));
                return self.mctl0;
            }
            State::Idle => return self.mctl0,
        };
        self.mctl0 & !mctl0::ADCINCH | channel
    }

    /// ADCMEM0, reading which clears ADCIFG0. Table 21-14.
    fn mem_read(&mut self, cx: &mut BusCx) -> u16 {
        if self.mem.is_none() {
            cx.report(Finding::undefined_register(cx.time(), "the ADC's ADCMEM0"));
        }
        self.ifg &= !ifg::ADCIFG0;
        self.unread = false;
        self.format(self.mem.unwrap_or(0))
    }

    /// ADCIV, clearing the flag it gives but for ADCIFG0. Section
    /// 21.2.7.10.1.
    fn iv_read(&mut self) -> u16 {
        let pending = self.ie & self.ifg;
        let Some(&(flag, iv)) = VECTORS.iter().find(|&&(flag, _)| pending & flag != 0) else {
            return 0;
        };
        if flag != ifg::ADCIFG0 {
            self.ifg &= !flag;
        }
        iv
    }

    /// The window comparator's flags have to be known for ADCIFG and ADCIV
    /// to be read.
    fn window_known(&self) -> Result<(), PeripheralFault> {
        if self.window_unknown {
            return Err(PeripheralFault::Undefined {
                what: "a read of ADCIFG or ADCIV after the window comparator compared with a \
                       threshold that changing ADCDF or ADCRES reset",
            });
        }
        Ok(())
    }

    /// Whether the clock of the conversion going on runs in `mode`. See the
    /// module's documentation.
    fn runs_in(&self, mode: u32) -> Result<(), PeripheralFault> {
        let Some((_, _, source)) = self.clock.filter(|_| self.converting()) else { return Ok(()) };
        if mode & mode::OSCOFF != 0 {
            return Err(PeripheralFault::Undefined {
                what: "LPM4 while the ADC converts, which SLASE59F table 6-1 has the ADC off in",
            });
        }
        match source {
            Source::Smclk if mode & mode::SCG1 != 0 => Err(PeripheralFault::Undefined {
                what: "LPM3 while the ADC converts on SMCLK, which SLASE59F table 6-1 has off in \
                       LPM3 and SLAU445I section 3.2.12 keeps on a request with SMCLKREQEN",
            }),
            Source::Modclk if mode & mode::SCG1 != 0 => Err(PeripheralFault::Undefined {
                what: "LPM3 while the ADC converts on MODCLK, which SLASE59F table 6-1 has off in \
                       LPM3 and SLAU445I section 3.2.15.1 keeps on the ADC's request",
            }),
            _ => Ok(()),
        }
    }

    /// The offset of the register at `addr`, which the chip maps the ADC's
    /// registers to.
    fn offset(&self, addr: u32) -> u32 {
        (addr - self.base) & !1
    }
}

/// The threshold `value`, a read of which while it is not known is a finding
/// `by`.
fn threshold(value: Option<u16>, by: &'static str, cx: &mut BusCx) -> u16 {
    if value.is_none() {
        cx.report(Finding::undefined_register(cx.time(), by));
    }
    value.unwrap_or(0)
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx)?;
        let upper = size == Size::Byte && addr & 1 != 0;
        let value = match self.offset(addr) {
            offset::ADCCTL0 => self.ctl0_read(addr, size, cx),
            offset::ADCCTL1 => self.ctl1 | u16::from(self.busy()),
            offset::ADCCTL2 => self.ctl2,
            offset::ADCLO => threshold(self.lo, "the ADC's ADCLO, which ADCDF or ADCRES reset", cx),
            offset::ADCHI => threshold(self.hi, "the ADC's ADCHI, which ADCDF or ADCRES reset", cx),
            offset::ADCMCTL0 => self.mctl0_read(cx),
            offset::ADCMEM0 | offset::ADCIV if upper => {
                return Err(PeripheralFault::Undefined {
                    what: "a byte read of the upper byte of ADCMEM0 or ADCIV, which SLAU445I does \
                           not say clears their flags or not",
                });
            }
            offset::ADCMEM0 => self.mem_read(cx),
            offset::ADCIE => self.ie,
            offset::ADCIFG => {
                self.window_known()?;
                self.ifg
            }
            offset::ADCIV => {
                self.window_known()?;
                self.iv_read()
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(lane_read(value, addr, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx)?;
        let upper = size != Size::Byte || addr & 1 != 0;
        let mut new = self.clone();
        match self.offset(addr) {
            offset::ADCCTL0 => {
                new.sht_known |= upper;
                new.ctl0_write(lane_write(self.ctl0, addr, size, value), cx)?;
            }
            offset::ADCCTL1 => new.ctl1_write(lane_write(self.ctl1, addr, size, value))?,
            offset::ADCCTL2 if size == Size::Byte && addr & 1 != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "a byte write to ADCCTL2's upper byte, which SLAZ664S ADC63 says may \
                           reset ADCHI and ADCLO",
                });
            }
            offset::ADCCTL2 => new.ctl2_write(lane_write(self.ctl2, addr, size, value))?,
            offset::ADCLO => new.lo = self.threshold(self.lo, (addr, size), value)?,
            offset::ADCHI => new.hi = self.threshold(self.hi, (addr, size), value)?,
            offset::ADCMCTL0 => new.mctl0_write(lane_write(self.mctl0, addr, size, value))?,
            offset::ADCMEM0 => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to ADCMEM0, which SLAU445I table 21-6 says corrupts the results",
                });
            }
            offset::ADCIE => new.ie = lane_write(self.ie, addr, size, value) & ifg::ALL,
            offset::ADCIFG => {
                new.ifg = lane_write(self.ifg, addr, size, value) & ifg::ALL;
                new.window_unknown = false;
            }
            offset::ADCIV => (new.ifg, new.window_unknown) = (0, false),
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        *self = new;
        Ok(())
    }
}

impl Registers for Regs {
    /// Each flag with its enable requests the interrupt. Section 21.2.7.10.
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.ie & self.ifg & ifg::ALL != 0) << self.vector
    }

    /// A mode that stops ADCCLK while the ADC converts faults: see the
    /// module's documentation.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.catch_up(cx)?;
        let mode = mode.unwrap_or(0);
        self.runs_in(mode)?;
        self.mode = mode;
        if let State::Converting { channel: 12, code: None, .. } = self.state {
            self.sensor_in_lpm3 |= mode & mode::LPM3 == mode::LPM3;
        }
        Ok(false)
    }

    /// The registers are `-(0)`, reset by a POR: a PUC leaves them alone.
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if !matches!(depth(cause), Ok(Depth::Puc)) {
            self.clone_from(initial);
            return;
        }
        self.through_reset = self.busy();
        self.mode = 0;
        // The reset has the domain follow MCLK again.
        self.counting = Counting::default();
    }
}
