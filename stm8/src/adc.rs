//! ADC1 and ADC2, the 10-bit analog/digital converters.
//!
//! RM0016 rev 14 chapter 24, with the limits of DS6120 rev 15 table 45,
//! DS7147 rev 10 table 45, DS5855 rev 16 table 44 and DS5839 rev 13 table
//! 44, which agree.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which convert in [`Regs::sync`] before every
//! access, and the function wakes as each conversion samples and ends.
//!
//! # Conversions
//!
//! The first write of ADON to ADC_CR1 powers the ADC up, and a second one
//! starts a conversion, unless it changes another bit of the register too
//! (section 24.5.1 and 24.11.4). A conversion takes 14 cycles of fADC, which
//! is fMASTER divided by 2, 3, 4, 6, 8, 10, 12 or 18 as SPSEL selects
//! (sections 24.5.2 and 24.5.9). It samples for the first 3 of them: tS is
//! 0.75 µs at 4 MHz and 0.5 µs at 6 MHz (DS6120 table 45). It ends by
//! putting the result in ADC_DRH and ADC_DRL and setting EOC (section
//! 24.5.4). With CONT, the next conversion starts as one ends, and clearing
//! CONT lets the one under way end. A change of the channel during a
//! conversion starts it again (section 24.5.3).
// TODO: measure on hardware how many cycles of fMASTER pass between the
// write of ADON and the start of the conversion (the model: none), and
// whether clearing CONT stops the conversion under way.
//!
//! The result is the code of V, the voltage of the selected channel's pin
//! as the sampling ends, whatever its port does, in steps of 1 LSB = (VREF+
//! − VREF-) / 1024 from VREF-: the ideal transfer curve of DS6120 figure
//! 42, which rounds down. VREF+ and VREF- are the pins of that name, on a
//! package that has them, and VDDA and VSSA otherwise, or VDD and VSS on a
//! package without those (RM0016 table 72). A pin that floats, or is at a
//! voltage nobody knows, is a finding, and leaves ADC_DR undefined, which
//! reading it is another.
//!
//! ALIGN puts the result's 8 upper bits in ADC_DRH and its 2 lower ones in
//! bits 1:0 of ADC_DRL, or with ALIGN set its 8 lower bits in ADC_DRL and
//! its 2 upper ones in bits 1:0 of ADC_DRH (section 24.8). Reading the first
//! of the two, ADC_DRH or with ALIGN ADC_DRL, holds the other as it is until
//! that is read, so that the bytes come from one result: the "in-built data
//! coherency" of section 24.2. Reading the other first faults. Section 24.9
//! orders the reads that way, and section 24.8 has LDW read ADC_DRL first,
//! where PM0044 rev 3 section 6.6 has it read the lower address first,
//! ADC_DRH.
// TODO: measure on hardware what the bytes read in the other order, and
// whether LDW reads them coherently with ALIGN.
//!
//! The interrupt is EOC & EOCIE, from the edge after EOC rises (section
//! 24.7). Software clears EOC by writing 0.
//!
//! # Pins
//!
//! While the ADC is on, "the digital input and output stages of the
//! selected channel are disabled independently on the GPIO pin
//! configuration" (section 24.5.1), and the TD bits of ADC_TDRH and
//! ADC_TDRL disable the Schmitt trigger of a channel's input (section
//! 24.11.9). The ports read the bits of those pins in IDR as 0: see
//! [`crate::gpio`]. An output, a pull-up or an interrupt on the pin of the
//! selected channel while the ADC is on faults, as section 24.5.1 does not
//! say what is left of them.
// TODO: measure on hardware what IDR reads of a pin whose input the ADC
// disables (the model: 0), and whether its pull-up stays.
//!
//! # Limits
//!
//! - fADC above 4 MHz, or 6 MHz with VDDA at 4.5 V or more, is a finding, and
//!   below 1 MHz a fault. DS6120 table 45 states the conditions on VDD, DS5839
//!   on VDDA, which the STM8S103 bonds to VDD.
//! - A conversion that starts within the 7 µs of tSTAB of powering the ADC up
//!   is a finding: "If an external trigger occurs before tSTAB elapses, the
//!   result will not be accurate" (section 24.5.7). Section 24.5.9 has tSTAB
//!   equal to a conversion, DS6120 table 45 7 µs, which the model takes.
//! - VREF+ outside 2.75 V to VDDA, VREF- outside VSSA to VSSA + 0.5 V (RM0016
//!   table 72), a pin outside VREF- to VREF+ (DS5855 table 44), and a reference
//!   that is on no net or at a voltage nobody knows fault.
//!
//! # Clocks and low-power modes
//!
//! The registers work only while the gate in CLK_PCKENR2 is open. Closing
//! it during a conversion is a finding, and the conversion holds until the
//! gate opens: see [`crate::gate`]. Halt and Active-halt mode switch ADC1,
//! the ADC "with extended features", off, which clears ADON and drops a
//! conversion under way (table 73). Table 73 does not say what they do to
//! ADC2, so entering them with ADC2 on faults. Wait mode changes nothing.
//!
//! # Not modelled
//!
//! A fault: scan mode, buffered continuous mode, the external trigger
//! (EXTTRIG), changing SPSEL with the ADC on, whose next result section
//! 24.11.4 has firmware drop, setting EOC by software, the analog
//! watchdog's registers, ADC_HTR, ADC_LTR, ADC_AWSR and ADC_AWCR, the data
//! buffers, ADC2's AWDIE, which section 24.11.3 says it lacks and table 78
//! gives it, reserved bits, and accesses wider than a byte. Section 24.11.6
//! says that ADC2 lacks ADC_CR3 too, which table 78 gives it: the model's
//! has the bits of ADC1's. The analog watchdog, which is on in
//! single and continuous mode (section 24.5.6), never sets AWD with the
//! thresholds of reset, from 0 to 0x3FF. RM0016 resets ADC_HTRH to 0xFF and
//! ADC_HTRL to 0x03, with HT\[9:2\] in ADC_HTRH, and DS6120 table 8 resets
//! them to 0x03 and 0xFF, as if HT\[9:8\] were.
// TODO: settle on hardware which of the two layouts ADC_HTR and ADC_LTR
// have, and model the analog watchdog.

use std::collections::BTreeSet;
use std::iter;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::description::{ModelledRegister, PeripheralDescription};
use crate::gate::{Gate, Hold};
use crate::halt;
use crate::remap::Route;
use crate::shared::Shared;
use crate::unmodelled::Unmodelled;

// The offsets from ADC_CSR. Section 24.12.
const CSR: u32 = 0x00;
const CR1: u32 = 0x01;
const CR2: u32 = 0x02;
const CR3: u32 = 0x03;
const DRH: u32 = 0x04;
const DRL: u32 = 0x05;
const TDRH: u32 = 0x06;
const TDRL: u32 = 0x07;

// ADC_CSR's bits. Section 24.11.3.
const EOC: u8 = 1 << 7;
const AWD: u8 = 1 << 6;
const EOCIE: u8 = 1 << 5;
const AWDIE: u8 = 1 << 4;
const CH: u8 = 0x0F;
// ADC_CR1's bits. Section 24.11.4.
const SPSEL: u8 = 0b111 << 4;
const CONT: u8 = 1 << 1;
const ADON: u8 = 1 << 0;
// ADC_CR2's bits. Section 24.11.5.
const EXTTRIG: u8 = 1 << 6;
const EXTSEL: u8 = 0b11 << 4;
const ALIGN: u8 = 1 << 3;
const SCAN: u8 = 1 << 1;
// ADC_CR3's bits. Section 24.11.6.
const DBUF: u8 = 1 << 7;
const OVR: u8 = 1 << 6;

/// The cycles of fADC a conversion takes. Section 24.5.9.
const CONVERSION: u64 = 14;
/// The cycles of fADC a conversion samples for, at its start: tS. DS6120
/// rev 15 table 45.
const SAMPLING: u64 = 3;
/// fADC's least, and its most, or with VDDA at [`FAST_VDDA`] or more its
/// most then. DS6120 rev 15 table 45.
const MIN_HZ: u64 = 1_000_000;
const MAX_HZ: u64 = 4_000_000;
const FAST_HZ: u64 = 6_000_000;
const FAST_VDDA: f64 = 4.5;
/// VREF+'s least, and VREF-'s most above VSSA. RM0016 rev 14 table 72.
const MIN_VREF_PLUS: f64 = 2.75;
const MAX_VREF_MINUS: f64 = 0.5;

/// Which of the two ADCs a peripheral is, as its kind names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// ADC1, with the extended features of section 24.3, and ADC_CSR 0x20
    /// after the data buffers at its base.
    Adc1,
    /// ADC2, with ADC_CSR at its base.
    Adc2,
}

impl Kind {
    /// The ADC that the kind file `kind` describes.
    pub fn of(kind: &str) -> Option<Kind> {
        match kind {
            "adc1" => Some(Kind::Adc1),
            "adc2" => Some(Kind::Adc2),
            _ => None,
        }
    }

    /// The offset of ADC_CSR from the base. Section 24.12.
    fn csr(self) -> u32 {
        match self {
            Kind::Adc1 => 0x20,
            Kind::Adc2 => 0x00,
        }
    }

    /// The registers the model implements, at their offsets from the base.
    pub fn registers(self) -> &'static [ModelledRegister] {
        match self {
            Kind::Adc1 => ADC1,
            Kind::Adc2 => ADC2,
        }
    }
}

const ADC1: &[ModelledRegister] = &[
    ModelledRegister { name: "CSR", offset: 0x20 + CSR, reset: Some(0x00) },
    ModelledRegister { name: "CR1", offset: 0x20 + CR1, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: 0x20 + CR2, reset: Some(0x00) },
    ModelledRegister { name: "CR3", offset: 0x20 + CR3, reset: Some(0x00) },
    ModelledRegister { name: "DRH", offset: 0x20 + DRH, reset: None },
    ModelledRegister { name: "DRL", offset: 0x20 + DRL, reset: None },
    ModelledRegister { name: "TDRH", offset: 0x20 + TDRH, reset: Some(0x00) },
    ModelledRegister { name: "TDRL", offset: 0x20 + TDRL, reset: Some(0x00) },
];

const ADC2: &[ModelledRegister] = &[
    ModelledRegister { name: "CSR", offset: CSR, reset: Some(0x00) },
    ModelledRegister { name: "CR1", offset: CR1, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: CR2, reset: Some(0x00) },
    ModelledRegister { name: "CR3", offset: CR3, reset: Some(0x00) },
    ModelledRegister { name: "DRH", offset: DRH, reset: None },
    ModelledRegister { name: "DRL", offset: DRL, reset: None },
    ModelledRegister { name: "TDRH", offset: TDRH, reset: Some(0x00) },
    ModelledRegister { name: "TDRL", offset: TDRL, reset: Some(0x00) },
];

/// The nets of the ADC's reference and of its analog supply, each if the
/// board puts its pin on one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Supplies {
    pub vref_plus: Option<NetId>,
    pub vref_minus: Option<NetId>,
    pub vdda: Option<NetId>,
    pub vssa: Option<NetId>,
}

/// A conversion under way, in cycles of fMASTER.
#[derive(Clone, Copy, Debug)]
struct Conversion {
    /// The pin of its channel.
    net: NetId,
    /// Where its sampling ends.
    sample: u64,
    /// Where it ends.
    end: u64,
    /// Once sampled, its result, if the voltage is known.
    result: Option<Option<u16>>,
}

/// The ADC's registers, and the conversion under way.
#[derive(Clone, Debug)]
pub struct Regs {
    /// The address of ADC_CSR.
    base: u32,
    kind: Kind,
    gate: Gate,
    irq: u32,
    /// The pins that carry AIN0 to AIN15.
    channels: Vec<Route>,
    supplies: Supplies,
    /// tSTAB, how long the ADC takes to power up.
    t_stab: Time,
    /// The registers the model leaves out, which fault naming themselves.
    unmodelled: Unmodelled,
    /// ADC_CSR but for EOC.
    csr: u8,
    cr1: u8,
    cr2: u8,
    tdr: u16,
    eoc: bool,
    /// The cycle at which EOC was last set.
    raised_at: u64,
    /// When the ADC was powered up, while it is on.
    powered: Option<Time>,
    conversion: Option<Conversion>,
    /// The last result, if a conversion has ended, and if its voltage was
    /// known.
    dr: Option<Option<u16>>,
    /// The byte of ADC_DR that reading the other one holds.
    held: Option<u8>,
}

pub type Adc = Async<Regs>;

/// The ADC of `kind` that `description` describes, behind `gate`, requesting
/// IRQ `irq`, with AIN0 to AIN15 on the pins of `channels` and its reference
/// and supply on `supplies`. It takes `t_stab` to power up.
pub fn new(
    description: &PeripheralDescription,
    kind: Kind,
    gate: Gate,
    irq: u32,
    channels: Vec<Route>,
    supplies: Supplies,
    t_stab: Time,
) -> Adc {
    let regs = Regs {
        base: description.base + kind.csr(),
        kind,
        gate,
        irq,
        channels,
        supplies,
        t_stab,
        unmodelled: Unmodelled::new(description),
        csr: 0,
        cr1: 0,
        cr2: 0,
        tdr: 0,
        eoc: false,
        raised_at: 0,
        powered: None,
        conversion: None,
        dr: None,
        held: None,
    };
    Async::new(regs, behaviour)
}

/// Wake as each conversion samples and ends, and when EOC starts to request
/// the interrupt.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            if let Err(fault) = regs.sync(bus) {
                // The run stops: wait for nothing more.
                regs.conversion = None;
                bus.fault(fault);
            }
            regs.next_wake(bus.cycle)
        });
        first(iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// A fault for what the model leaves out.
fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    fn name(&self) -> &'static str {
        match self.kind {
            Kind::Adc1 => "ADC1",
            Kind::Adc2 => "ADC2",
        }
    }

    /// fMASTER's cycles per cycle of fADC. Section 24.11.4.
    fn divider(&self) -> u64 {
        [2, 3, 4, 6, 8, 10, 12, 18][usize::from((self.cr1 & SPSEL) >> 4)]
    }

    /// The pin of the selected channel, if one carries it.
    fn selected(&self, cx: &BusCx) -> Option<NetId> {
        Some(self.channels[usize::from(self.csr & CH)].now(cx)?.net)
    }

    // ---- conversions ----

    /// Take every step of the conversions due by `cx.cycle`.
    pub fn sync(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        while let Some(mut conversion) = self.conversion {
            if conversion.result.is_none() && conversion.sample <= cx.cycle {
                conversion.result = Some(self.sample(conversion.net, cx)?);
                self.conversion = Some(conversion);
            }
            if conversion.end > cx.cycle {
                return Ok(());
            }
            self.dr = conversion.result;
            self.eoc = true;
            self.raised_at = conversion.end;
            self.conversion = None;
            if self.cr1 & CONT != 0 {
                self.start(conversion.end, cx)?;
            }
        }
        self.gate.hold(cx, Hold::Idle);
        Ok(())
    }

    /// Start a conversion of the selected channel at `cycle`.
    fn start(&mut self, cycle: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(net) = self.selected(cx) else {
            return unmodelled("an ADC conversion of a channel that no pin carries");
        };
        let hz = cx.clock.nominal_hz() / self.divider();
        if hz < MIN_HZ {
            return unmodelled(
                "an ADC conversion with fADC below 1 MHz, the least of DS6120 rev 15",
            );
        }
        let fast = self.volts(self.supplies.vdda, self.supplies.vssa, cx)? >= FAST_VDDA;
        if hz > if fast { FAST_HZ } else { MAX_HZ } {
            cx.report(Finding::clock_frequency(net, cx.time(), "an ADC's fADC"));
        }
        let powered = self.powered.expect("a conversion starts with the ADC on");
        if cx.time() < powered + self.t_stab {
            cx.report(Finding::setup_time(net, cx.time(), "an ADC conversion within tSTAB"));
        }
        let cycles = |count| cycle + count * self.divider();
        let (sample, end) = (cycles(SAMPLING), cycles(CONVERSION));
        self.conversion = Some(Conversion { net, sample, end, result: None });
        self.gate.hold(cx, Hold::Working(self.name()));
        Ok(())
    }

    /// The voltage of `net` against `against`, which a fault refuses if it
    /// is not known.
    fn volts(
        &self,
        net: Option<NetId>,
        against: Option<NetId>,
        cx: &BusCx,
    ) -> Result<f64, PeripheralFault> {
        let volts = net.zip(against).and_then(|(net, against)| cx.nets.voltage(net, against));
        volts.ok_or(PeripheralFault::Unmodelled {
            what: "an ADC conversion with its reference or supply on no net or at no known voltage",
        })
    }

    /// The code of the voltage of the pin on `net`, if it is known.
    fn sample(&self, net: NetId, cx: &mut BusCx) -> Result<Option<u16>, PeripheralFault> {
        let Supplies { vref_plus, vref_minus, vdda, vssa } = self.supplies;
        let reference = self.volts(vref_plus, vref_minus, cx)?;
        let (plus, minus) = (self.volts(vref_plus, vssa, cx)?, self.volts(vref_minus, vssa, cx)?);
        if plus < MIN_VREF_PLUS || plus > self.volts(vdda, vssa, cx)? {
            return unmodelled("an ADC conversion with VREF+ outside 2.75 V to VDDA");
        }
        if !(0.0..=MAX_VREF_MINUS).contains(&minus) {
            return unmodelled("an ADC conversion with VREF- outside VSSA to VSSA + 0.5 V");
        }
        let Some(volts) = vref_minus.and_then(|minus| cx.nets.voltage(net, minus)) else {
            let by = "an ADC conversion";
            cx.report(match cx.nets.level(net) {
                Level::Floating => Finding::floating_input(net, cx.time(), by),
                _ => Finding::unknown_input(net, cx.time(), by),
            });
            return Ok(None);
        };
        if !(0.0..=reference).contains(&volts) {
            return unmodelled("an ADC conversion of a pin outside VREF- to VREF+");
        }
        Ok(Some(((volts / reference * 1024.0) as u16).min(0x3FF)))
    }

    /// The cycle after `cycle` at which the conversion samples or ends, or
    /// at which [`Regs::interrupts`] can change without an access.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let conversion = self.conversion.map(|conversion| match conversion.result {
            None => conversion.sample,
            Some(_) => conversion.end,
        });
        let pending = (self.eoc && self.csr & EOCIE != 0 && self.raised_at >= cycle)
            .then_some(self.raised_at + 1);
        conversion.into_iter().chain(pending).min()
    }

    // ---- pins ----

    /// Tell the ports which pins the ADC takes, and refuse to take one that
    /// a port drives, pulls up or has an interrupt on. Section 24.5.1.
    fn take_pins(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let sampled = if self.cr1 & ADON != 0 { self.selected(cx) } else { None };
        if sampled.is_some_and(|net| cx.shared::<Shared>().ports_use.contains(&net)) {
            return unmodelled(
                "the ADC on with an output, a pull-up or an interrupt on the pin of its channel",
            );
        }
        let disabled =
            self.channels.iter().enumerate().filter(|(channel, _)| self.tdr >> channel & 1 != 0);
        let inputs: BTreeSet<NetId> =
            disabled.filter_map(|(_, route)| Some(route.now(cx)?.net)).chain(sampled).collect();
        let shared = cx.shared::<Shared>();
        if shared.adc_sampled != sampled || shared.adc_inputs != inputs {
            let shared = cx.shared_mut::<Shared>();
            shared.adc_sampled = sampled;
            shared.adc_inputs = inputs;
        }
        Ok(())
    }

    // ---- registers ----

    fn write_csr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let flags = match self.kind {
            Kind::Adc1 => EOC | AWD | EOCIE | AWDIE | CH,
            Kind::Adc2 => EOC | EOCIE | CH,
        };
        if value & !flags != 0 {
            return unmodelled(
                "ADC2's ADC_CSR.AWDIE, which RM0016 rev 14 section 24.11.3 says it lacks and \
                 table 78 gives it",
            );
        }
        if value & EOC != 0 && !self.eoc {
            return unmodelled("setting ADC_CSR.EOC by software");
        }
        self.eoc &= value & EOC != 0;
        let channel = (self.csr ^ value) & CH != 0;
        // AWD is never set, as is AWD.
        self.csr = value & (EOCIE | AWDIE | CH);
        if channel {
            self.take_pins(cx)?;
            // Section 24.5.3: the conversion starts again.
            if self.conversion.take().is_some() {
                self.start(cx.cycle, cx)?;
            }
        }
        Ok(())
    }

    fn write_cr1(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(SPSEL | CONT | ADON) != 0 {
            return unmodelled("setting a reserved bit of ADC_CR1");
        }
        let on = self.cr1 & ADON != 0;
        if on && (self.cr1 ^ value) & SPSEL != 0 {
            return unmodelled(
                "changing ADC_CR1.SPSEL with the ADC on, whose next result RM0016 rev 14 section \
                 24.11.4 has firmware ignore",
            );
        }
        let old = std::mem::replace(&mut self.cr1, value);
        match (on, value & ADON != 0) {
            (false, true) => {
                self.powered = Some(cx.time());
                self.take_pins(cx)?;
            }
            (true, false) => self.power_down(cx)?,
            // Section 24.11.4: ADON again, and nothing else, starts a
            // conversion.
            (true, true) if old == value => {
                if self.conversion.is_some() {
                    return unmodelled("ADC_CR1.ADON set again during a conversion");
                }
                self.start(cx.cycle, cx)?;
            }
            _ => {}
        }
        Ok(())
    }

    /// Clear ADON: drop the conversion under way, and give the pins back.
    fn power_down(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.cr1 &= !ADON;
        self.powered = None;
        self.conversion = None;
        self.gate.hold(cx, Hold::Idle);
        self.take_pins(cx)
    }

    fn write_cr2(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & !(EXTTRIG | EXTSEL | ALIGN | SCAN) != 0 {
            return unmodelled("setting a reserved bit of ADC_CR2");
        }
        if value & SCAN != 0 {
            return unmodelled("ADC scan mode (ADC_CR2.SCAN)");
        }
        if value & EXTTRIG != 0 {
            return unmodelled("an ADC's external trigger (ADC_CR2.EXTTRIG)");
        }
        self.cr2 = value;
        Ok(())
    }

    fn write_cr3(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & !(DBUF | OVR) != 0 {
            return unmodelled("setting a reserved bit of ADC_CR3");
        }
        if value & DBUF != 0 {
            return unmodelled("ADC buffered continuous mode (ADC_CR3.DBUF)");
        }
        // OVR is never set, and writing 0 clears it.
        Ok(())
    }

    /// A byte of ADC_DR, its high one if `high`. Section 24.8 and 24.9.
    fn read_dr(&mut self, high: bool, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        let right = self.cr2 & ALIGN != 0;
        let Some(result) = self.dr else {
            cx.report(Finding::undefined_register(cx.time(), "ADC_DR before a conversion"));
            return Ok(0);
        };
        let Some(code) = result else {
            let by = "ADC_DR after a conversion of an unknown voltage";
            cx.report(Finding::undefined_register(cx.time(), by));
            return Ok(0);
        };
        let (upper, lower) = match right {
            true => ((code >> 8) as u8, code as u8),
            false => ((code >> 2) as u8, (code & 0b11) as u8),
        };
        // The byte to read first: the high one, or with ALIGN the low one.
        if high != right {
            self.held = Some(if high { lower } else { upper });
            return Ok(if high { upper } else { lower });
        }
        self.held.take().ok_or(PeripheralFault::Unmodelled {
            what: "reading ADC_DRH and ADC_DRL in the order RM0016 rev 14 section 24.9 rules out",
        })
    }

    fn check(&self, size: Size, cx: &BusCx) -> Result<(), PeripheralFault> {
        if size != Size::Byte {
            return unmodelled("an access to an ADC wider than a byte");
        }
        if !self.gate.is_on(cx) {
            return unmodelled("an ADC with its clock gated off in CLK_PCKENR2");
        }
        Ok(())
    }

    /// The offset of `addr` from ADC_CSR, if it is a register the model
    /// implements.
    fn offset(&self, addr: u32) -> Option<u32> {
        let offset = addr.checked_sub(self.base)?;
        (CSR..=TDRL).contains(&offset).then_some(offset)
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let Some(offset) = self.offset(addr) else { return Err(self.unmodelled.fault(addr)) };
        self.check(size, cx)?;
        self.sync(cx)?;
        let value = match offset {
            CSR => self.csr | if self.eoc { EOC } else { 0 },
            CR1 => self.cr1,
            CR2 => self.cr2,
            CR3 => 0,
            DRH => self.read_dr(true, cx)?,
            DRL => self.read_dr(false, cx)?,
            TDRH => (self.tdr >> 8) as u8,
            _ => self.tdr as u8,
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(offset) = self.offset(addr) else { return Err(self.unmodelled.fault(addr)) };
        self.check(size, cx)?;
        self.sync(cx)?;
        let value = value as u8;
        match offset {
            CSR => self.write_csr(value, cx),
            CR1 => self.write_cr1(value, cx),
            CR2 => self.write_cr2(value),
            CR3 => self.write_cr3(value),
            // Read-only. Sections 24.11.7 and 24.11.8.
            DRH | DRL => Ok(()),
            TDRH => {
                self.tdr = self.tdr & 0x00FF | u16::from(value) << 8;
                self.take_pins(cx)
            }
            _ => {
                self.tdr = self.tdr & 0xFF00 | u16::from(value);
                self.take_pins(cx)
            }
        }
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.eoc && self.csr & EOCIE != 0 && self.raised_at < cycle;
        if requested { 1 << self.irq } else { 0 }
    }

    /// Halt and Active-halt mode switch ADC1 off. Table 73.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if !matches!(mode, Some(halt::HALT | halt::ACTIVE_HALT)) || self.cr1 & ADON == 0 {
            return Ok(false);
        }
        if self.kind == Kind::Adc2 {
            return unmodelled(
                "Halt or Active-halt mode with ADC2 on, which RM0016 rev 14 table 73 does not \
                 describe",
            );
        }
        self.sync(cx)?;
        self.power_down(cx)?;
        Ok(true)
    }
}

#[cfg(test)]
mod tests;
