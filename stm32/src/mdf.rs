//! MDF1 and ADF1, the digital filters of the STM32U5 for sigma-delta
//! modulators: RM0456 rev 7 chapters 39 and 40.
//!
//! They make samples of the stream of bits that a modulator such as a digital
//! microphone or a current sensor sends. The clock generator CKGEN divides the
//! kernel clock that MDF1SEL in RCC_CCIPR2 or ADF1SEL in RCC_CCIPR3 selects
//! into the processing clock, and that into the clock on CCK0 and CCK1. A
//! serial interface SITFx takes the bits with that clock, with one from
//! outside, or from a Manchester code: see `serial`. A filter decimates them
//! with a CIC filter, and scales, reshapes and high-passes what that gives: see
//! `chain`. Its samples go to a FIFO of four.
//!
//! The ADF, for audio, has one of each, a CIC filter of the fourth or fifth
//! order, and the sound activity detector SAD, which compares the samples with
//! a threshold or with the noise around: see `sad`.
//!
//! The MDF, for motors and sensors too, has two on the STM32U545, and each of
//! the filters takes the bits of any interface, or the results of ADC1. It has
//! also CIC filters of lower orders, the integrator, the offset compensation
//! OEC, and the detectors OLD and SCD, with break signals to TIM1 and TIM8: see
//! `watch`. Its filters can share one data register, the interleaved transfer.
//!
//! All the modes of acquisition have a model, and so have the discarded samples
//! (NBDIS), the skipped bits (SKPDLY), the triggers, TRGO, the interrupts and
//! the DMA requests. The ADF works in Stop 0 to Stop 2 with its kernel clock on
//! MSIK and ADF1AMEN in RCC_SRDAMR set, and the MDF in Stop 0 and Stop 1.
//!
//! Where the manual leaves something open or contradicts itself, the model
//! has:
//!
//! - The reshape filter is fitted to its frequency response in figure 370, and
//!   the high-pass filter to its cut-off frequencies, as the manual has no
//!   coefficients. Their samples may differ from the chip's in the last bits.
//! - A gain below 0 dB rounds down, and so does INTDIV.
//! - Each ACTIVE flag follows its enable bit after two cycles of HCLK and two
//!   of the processing clock, and so does a new gain or offset. The pulse of
//!   TRGO is as long.
//! - A trigger starts or stops what it is for two cycles of the processing
//!   clock later.
//! - NBDIS counts with each start of an acquisition in the window mode too, as
//!   figure 376 has it.
//! - A sample is in the data register as soon as it is in the FIFO, without the
//!   wait states of sections 39.4.13 and 40.4.11. It is 16 bits wide at the
//!   upper half-word.
//! - The sound detector takes the samples that are not discarded. It computes
//!   the noise level of its learning phase in all modes, and has 16 bits below
//!   the point for it.
//! - With DETCFG clear, the detector's event is the start of a detection, as
//!   section 40.4.10 has it. The description of the bit has MONITOR instead.
//! - CCK0 and CCK1 are high for half of their period, also with an odd divider.
//! - A short circuit has one equal bit more than SCDT, as the description of
//!   SCDT has it. Figure 334 has as many as SCDT.
//! - OLDF and SCDF are set again with each sample or bit while their condition
//!   holds.
//! - The counters of a snapshot start at 1 for the first sample or bit, and are
//!   0 before that, as the sample is.
//! - The OLD does not get the bits that SKPDLY skips, and the SCD does, as
//!   figure 335 has the former after DLY.
//! - ADC1's results arrive at once.
//! - Of the triggers of the ADF, EXTI line 15 is the only one, as table 391 has
//!   it. Section 16.3.5 has the MDF as another.
// TODO: measure these on hardware.
//!
//! Not modelled, and a fault: a clock on the pin AUDIOCLK, an enable bit that
//! changes before its ACTIVE flag has followed it, a block enabled without the
//! processing clock, a change of HCLK while it is the kernel clock, a sum of
//! the integrator that 24 bits do not hold, the OLD with CICMOD at 1xx or as
//! the trigger of a window, ADCITF2, which the chip does not connect, and
//! interleaved filters that differ or are not in a synchronous mode.

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::dmamux::Requests;
use crate::gate::{self, Gate, Hold, InStop};
use crate::trigger::{Input, Triggers};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

mod chain;
mod filter;
mod sad;
mod serial;
mod watch;

use filter::{Filter, Mode};
use sad::Sad;
use serial::Serial;
use watch::{Old, Scd};

pub mod reg {
    pub const GCR: u32 = 0x00;
    pub const CKGCR: u32 = 0x04;
    /// The registers of interface and filter 0, up to DFLTDR.
    pub const SITFCR: u32 = 0x80;
    pub const BSMXCR: u32 = 0x84;
    pub const DFLTCR: u32 = 0x88;
    pub const DFLTCICR: u32 = 0x8C;
    pub const DFLTRSFR: u32 = 0x90;
    pub const DFLTINTR: u32 = 0x94;
    pub const OLDCR: u32 = 0x98;
    pub const OLDTHLR: u32 = 0x9C;
    pub const OLDTHHR: u32 = 0xA0;
    pub const DLYCR: u32 = 0xA4;
    pub const SCDCR: u32 = 0xA8;
    pub const DFLTIER: u32 = 0xAC;
    pub const DFLTISR: u32 = 0xB0;
    pub const OECCR: u32 = 0xB4;
    pub const SADCR: u32 = 0xB8;
    pub const SADCFGR: u32 = 0xBC;
    pub const SADSDLVR: u32 = 0xC0;
    pub const SADANLVR: u32 = 0xC4;
    pub const SNPSDR: u32 = 0xEC;
    pub const DFLTDR: u32 = 0xF0;
    /// From the registers of one filter to those of the next.
    pub const FILTER: u32 = 0x80;
}

/// The bit of every ACTIVE flag, and of SKPBF.
pub const ACTIVE: u32 = 1 << 31;

// MDF_GCR, sections 39.8.1 and 40.8.1.
const TRGO: u32 = 1 << 0;
const ILVNB: u32 = 0b1111 << 4;

// MDF_CKGCR, sections 39.8.2 and 40.8.2.
pub const CKGDEN: u32 = 1 << 0;
pub const CCK0EN: u32 = 1 << 1;
pub const CCK1EN: u32 = 1 << 2;
pub const CKGMOD: u32 = 1 << 4;
pub const CCK0DIR: u32 = 1 << 5;
pub const CCK1DIR: u32 = 1 << 6;
pub const TRGSENS: u32 = 1 << 8;
pub const TRGSRC: u32 = 0b1111 << 12;
pub const CCKDIV: u32 = 0b1111 << 16;
pub const PROCDIV: u32 = 0x7F << 24;
const CKGCR_LIVE: u32 = CKGDEN | CCK0EN | CCK1EN;
const CKGCR_BITS: u32 =
    PROCDIV | CCKDIV | TRGSRC | TRGSENS | CCK1DIR | CCK0DIR | CKGMOD | CKGCR_LIVE;

const BY: &str = "an MDF or ADF";
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The signals of the trigger outputs, and that of the sound detection.
pub const ADF_TRGO: &str = "ADF1_TRGO";
pub const MDF_TRGO: &str = "MDF1_TRGO";
pub const DETECTION_SIGNAL: &str = "ADF1_SAD_DET";
/// The break signals of the MDF, mdf_break0 to mdf_break3.
pub const BREAKS: [&str; 4] = ["MDF1_BREAK0", "MDF1_BREAK1", "MDF1_BREAK2", "MDF1_BREAK3"];
/// It changes with each result of ADC1 that is for the MDF, which
/// [`Shared::adc_data`] has.
pub const ADC_SIGNAL: &str = "ADC1_DAT";

/// The inputs of the trigger multiplexers of the ADF by TRGSRC: table 391.
const ADF_TRIGGERS: &[(u32, Input)] = &[(0, Input::Signal(ADF_TRGO)), (2, Input::Exti(15))];
/// Those of the MDF: table 370. An input of 1 is the OLD of the filter.
const MDF_TRIGGERS: &[(u32, Input)] = &[
    (0, Input::Signal(MDF_TRGO)),
    (2, Input::Signal("TIM1_TRGO")),
    (3, Input::Signal("TIM1_TRGO2")),
    (4, Input::Signal("TIM8_TRGO")),
    (5, Input::Signal("TIM8_TRGO2")),
    (6, Input::Signal("TIM3_TRGO")),
    (7, Input::Signal("TIM4_TRGO")),
    (8, Input::Signal("TIM16_CH1")),
    (9, Input::Signal("TIM6_TRGO")),
    (10, Input::Signal("TIM7_TRGO")),
    (11, Input::Signal(DETECTION_SIGNAL)),
    (12, Input::Exti(11)),
    (13, Input::Exti(15)),
    (14, Input::Signal("LPTIM1_CH1")),
    (15, Input::Signal(ADF_TRGO)),
];
/// TRGSRC of the MDF for the event of a filter's own OLD.
const BY_OLD: u32 = 1;

/// The signals of the model of the ADF.
pub const ADF_SIGNALS: &[(&str, Direction)] =
    &[("CCK0", Direction::Both), ("CCK1", Direction::Both), ("SDI0", Direction::In)];
/// Those of the MDF with two filters.
pub const MDF_SIGNALS: &[(&str, Direction)] = &[
    ("CCK0", Direction::Both),
    ("CCK1", Direction::Both),
    ("CKI0", Direction::In),
    ("CKI1", Direction::In),
    ("SDI0", Direction::In),
    ("SDI1", Direction::In),
];

/// The registers the model of the ADF has, for the description's tests.
pub const ADF_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "GCR", offset: reg::GCR, reset: Some(0) },
    ModelledRegister { name: "CKGCR", offset: reg::CKGCR, reset: Some(0) },
    ModelledRegister { name: "SITF0CR", offset: reg::SITFCR, reset: Some(0x1F00) },
    ModelledRegister { name: "BSMX0CR", offset: reg::BSMXCR, reset: Some(0) },
    ModelledRegister { name: "DFLT0CR", offset: reg::DFLTCR, reset: Some(0) },
    ModelledRegister { name: "DFLT0CICR", offset: reg::DFLTCICR, reset: Some(0) },
    ModelledRegister { name: "DFLT0RSFR", offset: reg::DFLTRSFR, reset: Some(0) },
    ModelledRegister { name: "DLY0CR", offset: reg::DLYCR, reset: Some(0) },
    ModelledRegister { name: "DFLT0IER", offset: reg::DFLTIER, reset: Some(0) },
    ModelledRegister { name: "DFLT0ISR", offset: reg::DFLTISR, reset: Some(0) },
    ModelledRegister { name: "SADCR", offset: reg::SADCR, reset: Some(0) },
    ModelledRegister { name: "SADCFGR", offset: reg::SADCFGR, reset: Some(0) },
    ModelledRegister { name: "SADSDLVR", offset: reg::SADSDLVR, reset: Some(0) },
    ModelledRegister { name: "SADANLVR", offset: reg::SADANLVR, reset: Some(0) },
    ModelledRegister { name: "DFLT0DR", offset: reg::DFLTDR, reset: None },
];

/// Those of the MDF with two filters.
pub const MDF_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "GCR", offset: reg::GCR, reset: Some(0) },
    ModelledRegister { name: "CKGCR", offset: reg::CKGCR, reset: Some(0) },
    ModelledRegister { name: "SITF0CR", offset: reg::SITFCR, reset: Some(0x1F00) },
    ModelledRegister { name: "BSMX0CR", offset: reg::BSMXCR, reset: Some(0) },
    ModelledRegister { name: "DFLT0CR", offset: reg::DFLTCR, reset: Some(0) },
    ModelledRegister { name: "DFLT0CICR", offset: reg::DFLTCICR, reset: Some(0) },
    ModelledRegister { name: "DFLT0RSFR", offset: reg::DFLTRSFR, reset: Some(0) },
    ModelledRegister { name: "DFLT0INTR", offset: reg::DFLTINTR, reset: Some(0) },
    ModelledRegister { name: "OLD0CR", offset: reg::OLDCR, reset: Some(0) },
    ModelledRegister { name: "OLD0THLR", offset: reg::OLDTHLR, reset: Some(0) },
    ModelledRegister { name: "OLD0THHR", offset: reg::OLDTHHR, reset: Some(0) },
    ModelledRegister { name: "DLY0CR", offset: reg::DLYCR, reset: Some(0) },
    ModelledRegister { name: "SCD0CR", offset: reg::SCDCR, reset: Some(0) },
    ModelledRegister { name: "DFLT0IER", offset: reg::DFLTIER, reset: Some(0) },
    ModelledRegister { name: "DFLT0ISR", offset: reg::DFLTISR, reset: Some(0) },
    ModelledRegister { name: "OEC0CR", offset: reg::OECCR, reset: Some(0) },
    ModelledRegister { name: "SNPS0DR", offset: reg::SNPSDR, reset: Some(0) },
    ModelledRegister { name: "DFLT0DR", offset: reg::DFLTDR, reset: None },
    ModelledRegister { name: "SITF1CR", offset: reg::SITFCR + reg::FILTER, reset: Some(0x1F00) },
    ModelledRegister { name: "BSMX1CR", offset: reg::BSMXCR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "DFLT1CR", offset: reg::DFLTCR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "DFLT1CICR", offset: reg::DFLTCICR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "DFLT1RSFR", offset: reg::DFLTRSFR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "DFLT1INTR", offset: reg::DFLTINTR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "OLD1CR", offset: reg::OLDCR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "OLD1THLR", offset: reg::OLDTHLR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "OLD1THHR", offset: reg::OLDTHHR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "DLY1CR", offset: reg::DLYCR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "SCD1CR", offset: reg::SCDCR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "DFLT1IER", offset: reg::DFLTIER + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "DFLT1ISR", offset: reg::DFLTISR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "OEC1CR", offset: reg::OECCR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "SNPS1DR", offset: reg::SNPSDR + reg::FILTER, reset: Some(0) },
    ModelledRegister { name: "DFLT1DR", offset: reg::DFLTDR + reg::FILTER, reset: None },
];

const RESERVED: &str = "setting a reserved bit in an MDF or ADF register";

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

/// `new` for a register with the value `old`, of whose bits only `live` may
/// change while what it is for is active: sections 39.4.15 and 40.4.13.
fn protected(old: u32, new: u32, live: u32, is_active: bool) -> u32 {
    if is_active { old & !live | new & live } else { new }
}

/// An enable bit, and the ACTIVE flag that follows it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Enable {
    is_on: bool,
    is_active: bool,
    /// The cycle at which the flag follows.
    due: Option<u64>,
}

impl Enable {
    fn is_active(self) -> bool {
        self.is_active
    }

    /// Whether neither the bit nor the flag is set.
    fn is_off(self) -> bool {
        !self.is_on && !self.is_active
    }

    fn due(self) -> Option<u64> {
        self.due
    }

    fn flag(self) -> u32 {
        if self.is_active { ACTIVE } else { 0 }
    }

    /// Write the bit, whose flag follows at the cycle `at`. Returns whether the
    /// bit changed.
    fn write(&mut self, is_on: bool, at: u64) -> Result<bool, PeripheralFault> {
        if is_on == self.is_on {
            return Ok(false);
        }
        if self.due.is_some() {
            return refused(
                "a change of an enable bit of an MDF or ADF before its ACTIVE flag has followed the last",
            );
        }
        (self.is_on, self.due) = (is_on, Some(at));
        Ok(true)
    }

    /// Have the flag follow if that is due by `cycle`, and return it if it did.
    fn take(&mut self, cycle: u64) -> Option<bool> {
        self.due.take_if(|due| *due <= cycle)?;
        self.is_active = self.is_on;
        Some(self.is_on)
    }
}

/// A clock pin, CCK0 or CCK1.
#[derive(Clone)]
struct ClockPin {
    driver: DriverId,
    out: NetId,
    input: NetId,
    /// The cycle of its first rising edge, while it has the clock.
    since: Option<u64>,
}

/// Which of the two it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Adf,
    Mdf,
}

/// A filter, with the serial interface that has its registers beside it, and
/// what watches the filter's input.
#[derive(Clone)]
struct Path {
    serial: Serial,
    filter: Filter,
    old: Old,
    scd: Scd,
    request: Requests<1>,
}

impl Path {
    /// Whether the bit of any of it is set.
    fn is_on(&self) -> bool {
        [self.serial.enable, self.filter.enable, self.old.enable, self.scd.enable]
            .into_iter()
            .any(|enable| enable.is_on)
    }

    /// BSMXACTIVE, "a logical OR between OLDACTIVE, DFLTACTIVE, and SCDACTIVE".
    fn bsmx_flag(&self) -> u32 {
        self.filter.enable.flag() | self.old.enable.flag() | self.scd.enable.flag()
    }

    /// The serial interface has lost its clock, or has it again.
    fn silence(&mut self, is_silent: bool) {
        self.serial.is_silent = is_silent;
        if is_silent {
            self.filter.flags |= filter::CKABF;
        }
    }

    /// Check what the OLD runs with: it "can be used only if the CIC filter is
    /// configured in motor and sensing mode".
    fn old_check(&self) -> Result<(), PeripheralFault> {
        if !self.filter.is_split() {
            return undefined(
                "the out-of-limit detector of the MDF without CICMOD at 0xx (MDF_OLDxCR OLDEN)",
            );
        }
        self.filter.source_check()
    }

    /// Whether something takes the bits of the interface that BSSEL selects.
    fn takes_bits(&self) -> bool {
        let takes = self.filter.runs && self.filter.enable.is_active();
        takes && !self.filter.is_on_adc() || self.scd.enable.is_active() || {
            self.old.enable.is_active() && !self.filter.is_on_adc()
        }
    }
}

/// The registers, and what the blocks know.
#[derive(Clone)]
pub struct Regs {
    kind: Kind,
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was told last.
    told: Hold,
    in_stop: InStop,
    /// The interrupt of each filter.
    irqs: Vec<u32>,
    /// ILVNB, and the filter whose sample MDF_DFLT0DR has next.
    ilvnb: u32,
    turn: usize,
    ckgcr: u32,
    clock: Enable,
    /// The cycle from which the dividers of the processing clock count.
    clock_since: u64,
    /// The same for that of the clock on the pins, once it has started.
    pins_since: Option<u64>,
    /// The cycle at which a trigger starts that.
    pins_start_at: Option<u64>,
    pins: [ClockPin; 2],
    /// The trigger of CKGEN, and then for each filter those that start it and
    /// end its window.
    triggers: Vec<Triggers>,
    trgo: DriverId,
    /// When the pulse of TRGO ends.
    trgo_until: Option<u64>,
    paths: Vec<Path>,
    /// The break signals of the MDF, and which are high.
    breaks: Vec<DriverId>,
    breaks_high: u32,
    /// Where the results of ADC1 come, if they do.
    adc: Option<NetId>,
    /// The sound detector of the ADF.
    sad: Sad,
    /// What ADF_SADSDLVR and ADF_SADANLVR show.
    levels: [u32; 2],
    detection: Option<DriverId>,
    /// What that is driven with.
    detects: bool,
}

/// Add an ADF.
pub fn adf_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add(Kind::Adf, description, cx);
}

/// Add an MDF.
pub fn mdf_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add(Kind::Mdf, description, cx);
}

/// Add either, with a filter for each of its interrupts.
fn add(kind: Kind, description: &PeripheralDescription, cx: &mut Context) {
    let name = &description.name;
    let pins = ["CCK0", "CCK1"].map(|pin| {
        let signal = format!("{name}_{pin}");
        let (out, input) = (cx.signal(&signal), cx.signal(&input_signal(&signal)));
        ClockPin { driver: cx.sim.driver_add(out, INTERNAL), out, input, since: None }
    });
    let (trgo, inputs) = match kind {
        Kind::Adf => (ADF_TRGO, ADF_TRIGGERS),
        Kind::Mdf => (MDF_TRGO, MDF_TRIGGERS),
    };
    let count = description.interrupts.len();
    let triggers = 0..=2 * count as u32;
    // A key of its own for the lines of EXTI that each is on.
    let triggers = triggers.map(|index| Triggers::new(description.base + index, BY, inputs, cx));
    let triggers = triggers.collect();
    let mut driver = |signal: &str| {
        let net = cx.signal(signal);
        cx.sim.driver_add(net, INTERNAL)
    };
    let trgo = driver(trgo);
    let detection = (kind == Kind::Adf).then(|| driver(DETECTION_SIGNAL));
    let breaks = match kind {
        Kind::Adf => vec![],
        Kind::Mdf => BREAKS.into_iter().map(driver).collect(),
    };
    let paths = (0..count).map(|index| {
        let cki = (kind == Kind::Mdf).then(|| cx.signal(&format!("{name}_CKI{index}")));
        Path {
            serial: Serial::new(cx.signal(&format!("{name}_SDI{index}")), cki),
            filter: Filter::default(),
            old: Old::default(),
            scd: Scd::default(),
            request: Requests::named(name, [&format!("FLT{index}")], cx),
        }
    });
    let paths = paths.collect();
    let regs = Regs {
        kind,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        told: Hold::Idle,
        in_stop: InStop::default(),
        irqs: description.interrupts.clone(),
        ilvnb: 0,
        turn: 0,
        ckgcr: 0,
        clock: Enable::default(),
        clock_since: 0,
        pins_since: None,
        pins_start_at: None,
        pins,
        triggers,
        trgo,
        trgo_until: None,
        paths,
        breaks,
        breaks_high: 0,
        adc: (kind == Kind::Mdf).then(|| cx.signal(ADC_SIGNAL)),
        sad: Sad::default(),
        levels: [0; 2],
        detection,
        detects: false,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, serial::behaviour));
}

impl Regs {
    // ---- the clocks ----

    /// The cycles of the kernel clock in one of the processing clock.
    fn divider(&self) -> u64 {
        u64::from(field(self.ckgcr, PROCDIV)) + 1
    }

    /// The same in one of the clock on the pins.
    fn pins_divider(&self) -> u64 {
        self.divider() * (u64::from(field(self.ckgcr, CCKDIV)) + 1)
    }

    /// The cycle two cycles of the processing clock after its first edge at or
    /// after `cycle`.
    fn processed(&self, cycle: u64) -> u64 {
        let edges = cycle.saturating_sub(self.clock_since).next_multiple_of(self.divider());
        self.clock_since + edges + 2 * self.divider()
    }

    /// When something that is written now arrives at the processing clock: "two
    /// periods of AHB clock and two periods of adf_proc_ck".
    fn synchronised(&self, cx: &BusCx) -> u64 {
        let hclk = cx.shared::<Shared>().clocks.hclk();
        let time = cx.time() + Time::from_ps(2_000_000_000_000 / hclk);
        self.processed(cx.clock.edge_at_or_after(time))
    }

    /// Do what is due by the cycle being processed. Returns the next cycle at
    /// which something is.
    fn catch_up(&mut self, cx: &mut BusCx) -> Option<u64> {
        let now = cx.cycle;
        let is_due = |at: &mut Option<u64>| at.take_if(|at| *at <= now).is_some();
        self.clock.take(now);
        if is_due(&mut self.pins_start_at) {
            self.pins_since = Some(now);
        }
        if is_due(&mut self.trgo_until) {
            cx.drive(self.trgo, Drive::Low);
        }
        if self.sad.enable.take(now).is_some() {
            self.sad.start();
        }
        for index in 0..self.paths.len() {
            self.path_catch_up(index, cx);
        }
        self.note(cx);
        let own = [self.clock.due(), self.sad.enable.due(), self.pins_start_at, self.trgo_until];
        let paths = self.paths.iter().flat_map(|path| {
            let enables = [path.serial.enable, path.old.enable, path.scd.enable].map(Enable::due);
            enables.into_iter().chain([path.filter.due()])
        });
        own.into_iter().chain(paths).flatten().min()
    }

    /// The same for path `index`.
    fn path_catch_up(&mut self, index: usize, cx: &mut BusCx) {
        let now = cx.cycle;
        let is_due = |at: &mut Option<u64>| at.take_if(|at| *at <= now).is_some();
        let path = &mut self.paths[index];
        if let Some(is_active) = path.serial.enable.take(now) {
            path.serial.is_silent = false;
            if is_active && path.serial.has_absence() {
                path.silence(true);
            }
        }
        if path.old.enable.take(now).is_some() {
            path.old.start();
        }
        if path.scd.enable.take(now).is_some() {
            path.scd.start();
        }
        let filter = &mut path.filter;
        let is_on = filter.enable.take(now) == Some(true);
        if is_on && matches!(filter.mode(), Mode::Continuous | Mode::Single | Mode::Snapshot) {
            filter.start();
        }
        if let Some((code, _)) = filter.scale.take_if(|(_, at)| *at <= now) {
            filter.cicr = filter.cicr & !filter::SCALE | code;
        }
        if let Some((offset, _)) = filter.offset_next.take_if(|(_, at)| *at <= now) {
            filter.offset = offset;
        }
        if let Some((_, sample)) = filter.reshaping.take_if(|(until, _)| *until <= now)
            && let Some(sample) = sample
        {
            let sample = filter.finish(sample);
            self.sample_take(index, sample, cx);
        }
        let filter = &mut self.paths[index].filter;
        if is_due(&mut filter.starts_at) {
            if filter.mode() == Mode::Snapshot {
                filter.snapshot_take();
            } else if !filter.runs {
                filter.start();
            }
        }
        if is_due(&mut filter.ends_at) {
            filter.end();
        }
    }

    /// Act on what a write or a block has changed: drive what comes from it,
    /// and tell the gate what the MDF or ADF needs.
    fn note(&mut self, cx: &mut BusCx) {
        for index in 0..self.paths.len() {
            let path = &mut self.paths[index];
            let asks = path.filter.requests_follow();
            let level = if index <= self.ilvnb as usize && self.ilvnb != 0 {
                let is_first = index == 0 && self.paths[0].filter.cr & filter::DMAEN != 0;
                is_first && self.interleaves()
            } else {
                asks
            };
            for (driver, drive) in self.paths[index].request.changes([level]) {
                cx.drive(driver, drive);
            }
        }
        let breaks =
            self.paths.iter().fold(0, |all, path| all | path.old.breaks() | path.scd.breaks());
        let changed = std::mem::replace(&mut self.breaks_high, breaks) ^ breaks;
        for (index, &driver) in self.breaks.iter().enumerate() {
            if changed >> index & 1 != 0 {
                let is_high = breaks >> index & 1 != 0;
                cx.drive(driver, if is_high { Drive::High } else { Drive::Low });
            }
        }
        let detects = self.sad.enable.is_active() && self.sad.state == sad::State::Detect;
        if let Some(detection) = self.detection
            && std::mem::replace(&mut self.detects, detects) != detects
        {
            cx.drive(detection, if detects { Drive::High } else { Drive::Low });
        }
        let is_on = !self.clock.is_off() || self.pins.iter().any(|pin| pin.since.is_some());
        let hold = match is_on {
            true => Hold::Unstoppable("stopping the clock of an MDF or ADF with CKGDEN set"),
            false => Hold::Idle,
        };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
        let asks = is_on.then(|| self.in_stop.asks.unwrap_or(cx.time()));
        let told = InStop { works: is_on, asks, ..InStop::default() };
        gate::in_stop_tell(self.gate, &mut self.in_stop, told, cx);
    }

    // ---- the samples ----

    /// Whether path `index` takes the bits of the interface `serial` at the
    /// rising edges of the clock, or at the falling ones.
    ///
    /// "If this bitfield selects a not instantiated input, the MDF selects the
    /// valid stream bsx_f having the higher index number."
    fn selects(&self, index: usize, serial: usize, is_falling: bool) -> bool {
        let last = 2 * self.paths.len() as u32 - 1;
        self.paths[index].filter.bssel.min(last) == 2 * serial as u32 + u32::from(is_falling)
    }

    /// Which of the two streams of the interface `serial` a path selects.
    fn streams(&self, serial: usize) -> [bool; 2] {
        [false, true].map(|is_falling| {
            (0..self.paths.len()).any(|index| self.selects(index, serial, is_falling))
        })
    }

    /// Whether anything takes the bits of a stream now.
    fn stream_is_taken(&self, serial: usize, is_falling: bool) -> bool {
        (0..self.paths.len())
            .any(|index| self.selects(index, serial, is_falling) && self.paths[index].takes_bits())
    }

    /// Take a bit of the interface `serial` from its stream at the rising edge
    /// of the clock, or from that at the falling one.
    fn bit_take(&mut self, serial: usize, is_falling: bool, is_high: bool, cx: &mut BusCx) {
        for index in 0..self.paths.len() {
            if !self.selects(index, serial, is_falling) {
                continue;
            }
            let path = &mut self.paths[index];
            path.scd.push(is_high);
            if path.scd.is_met() {
                path.filter.flags |= filter::SCDF;
            }
            if !path.filter.is_on_adc() {
                self.input_take(index, if is_high { 1 } else { -1 }, cx);
            }
        }
    }

    /// Take a result of ADC1.
    fn result_take(&mut self, cx: &mut BusCx) {
        let result = cx.shared::<Shared>().adc_data;
        for index in 0..self.paths.len() {
            if self.paths[index].filter.is_on_adc() {
                self.input_take(index, result.into(), cx);
            }
        }
    }

    /// Take a sample of the input of a filter.
    fn input_take(&mut self, index: usize, sample: i32, cx: &mut BusCx) {
        let divider = self.divider();
        let path = &mut self.paths[index];
        // DLY is before both CIC filters in figure 335.
        if path.filter.skips() {
            return;
        }
        let was_met = path.old.limits.is_met;
        if path.old.push(sample) && path.old.limits.is_met {
            let flag = |is: bool, flag: u32| if is { flag } else { 0 };
            let limits = path.old.limits;
            path.filter.flags |= filter::OLDF
                | flag(limits.is_above, filter::THHF)
                | flag(limits.is_below, filter::THLF);
            if !was_met && self.kind == Kind::Mdf && self.is_started_by_old(index) {
                self.start_ask(index, cx);
            }
        }
        let filter = &mut self.paths[index].filter;
        if let Some(sample) = filter.push(sample, cx.cycle, divider) {
            self.sample_take(index, sample, cx);
        }
    }

    /// Take a sample that a filter gives.
    fn sample_take(&mut self, index: usize, sample: i32, cx: &mut BusCx) {
        let filter = &mut self.paths[index].filter;
        if filter.discards() {
            return;
        }
        let sample = match filter.integrate(sample) {
            Ok(Some(sample)) => sample,
            Ok(None) => return,
            Err(fault) => return cx.fault(fault),
        };
        match filter.mode() {
            Mode::Single | Mode::TriggeredSingle => filter.end(),
            Mode::Snapshot => return filter.show(sample),
            _ => {}
        }
        if self.sad.enable.is_active()
            && let Some(frame) = self.sad.push(sample)
        {
            // "To refresh this value, SDLVLF must be cleared."
            if filter.flags & filter::SDLVLF == 0 {
                self.levels = [self.sad.sound, self.sad.noise()];
            }
            filter.flags |= filter::SDLVLF;
            if frame.is_event {
                filter.flags |= filter::SDDETF;
            }
        }
        if self.sad.captures() {
            filter.keep(sample);
        }
    }

    // ---- the interleaved-transfer mode ----

    /// The filters that work in the interleaved-transfer mode.
    fn interleaved(&self) -> &[Path] {
        if self.ilvnb == 0 { &[] } else { &self.paths[..=self.ilvnb as usize] }
    }

    /// Whether MDF_DFLT0DR has samples of the interleaved filters: "when all
    /// the RXFIFOs working in interleaved-transfer mode are not empty", and
    /// until each has given one. "When one of the filter [...] is disabled, the
    /// data transfer [...] is stopped immediately".
    fn interleaves(&self) -> bool {
        let filters = || self.interleaved().iter().map(|path| &path.filter);
        filters().all(|filter| filter.enable.is_on)
            && (self.turn > 0 || filters().all(|filter| !filter.fifo.is_empty()))
    }

    /// Check what the interleaved filters have in common: section 39.4.13.
    fn interleaved_check(&self, index: usize) -> Result<(), PeripheralFault> {
        let filter = &self.paths[index].filter;
        if !matches!(filter.mode(), Mode::TriggeredContinuous | Mode::TriggeredSingle) {
            return undefined(
                "an interleaved filter of an MDF without a synchronous mode (MDF_GCR ILVNB)",
            );
        }
        let common = |filter: &Filter| {
            let cr = filter.cr & !(filter::FTH | filter::DMAEN);
            (cr, filter.cicr & !filter::SCALE, filter.rsfr, filter.intr)
        };
        let others = self.interleaved().iter().map(|path| &path.filter);
        if others.filter(|other| other.enable.is_on).any(|other| common(other) != common(filter)) {
            return undefined(
                "interleaved filters of an MDF with other configurations (MDF_GCR ILVNB)",
            );
        }
        Ok(())
    }

    // ---- the triggers ----

    /// Take the edges of trigger `index` up to now.
    fn trigger_take(&mut self, index: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.triggers[index].take(cx)? {
            return Ok(());
        }
        let at = self.processed(cx.cycle);
        if index == 0 {
            if self.pins_since.is_none() {
                self.pins_start_at.get_or_insert(at);
            }
            return Ok(());
        }
        let (path, ends) = ((index - 1) / 2, index.is_multiple_of(2));
        if !ends {
            self.start_ask(path, cx);
            return Ok(());
        }
        let filter = &mut self.paths[path].filter;
        if filter.runs || filter.starts_at.is_some() {
            filter.ends_at.get_or_insert(at);
        }
        Ok(())
    }

    /// Have a trigger start a filter, or take its snapshot.
    fn start_ask(&mut self, index: usize, cx: &BusCx) {
        let at = self.processed(cx.cycle);
        let filter = &mut self.paths[index].filter;
        if !filter.runs || filter.mode() == Mode::Snapshot {
            filter.starts_at.get_or_insert(at);
        }
    }

    /// Whether the event of its own OLD triggers a filter.
    fn is_started_by_old(&self, index: usize) -> bool {
        let filter = &self.paths[index].filter;
        filter.enable.is_on
            && field(filter.cr, TRGSRC) == BY_OLD
            && matches!(
                filter.mode(),
                Mode::TriggeredContinuous | Mode::TriggeredSingle | Mode::Snapshot
            )
    }

    /// What TRGSRC and TRGSENS in `register` select. The fields are at the same
    /// places in MDF_CKGCR and MDF_DFLTxCR. For TRGO, "the sensitivity is
    /// forced to falling edge".
    fn trigger_of(register: u32) -> (u32, bool) {
        let source = field(register, TRGSRC);
        (source, source == 0 || register & TRGSENS != 0)
    }

    // ---- the registers ----

    fn ckgcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(CKGCR_BITS | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let value = value & !ACTIVE;
        let value = protected(self.ckgcr, value, CKGCR_LIVE, self.clock.is_active());
        for (enable, direction) in [(CCK0EN, CCK0DIR), (CCK1EN, CCK1DIR)] {
            if value & enable != 0 && value & direction == 0 {
                return undefined("the clock of an MDF or ADF on a pin that is an input (CCKyDIR)");
            }
        }
        let is_on = value & CKGDEN != 0;
        // A block that was disabled before is inactive by the time that the
        // clock stops, as CKGACTIVE takes as long as its flag. ST's HAL counts
        // on that.
        if !is_on && (self.sad.enable.is_on || self.paths.iter().any(Path::is_on)) {
            return undefined(
                "clearing CKGDEN of an MDF or ADF with an interface, a filter, a detector or its SAD enabled",
            );
        }
        let was_on = self.ckgcr & CKGDEN != 0;
        if is_on && !was_on && self.clock.is_off() {
            self.clock_since = cx.cycle;
        }
        // The flag goes down by the clock of before.
        let at = self.synchronised(cx);
        self.clock.write(is_on, at)?;
        self.ckgcr = value;
        if is_on && !was_on {
            self.clock.due = Some(self.synchronised(cx));
            self.clock_start(cx)?;
        } else if !is_on {
            (self.pins_since, self.pins_start_at) = (None, None);
            self.triggers[0].select(None, cx)?;
        }
        for (enable, pin) in [(CCK0EN, 0), (CCK1EN, 1)] {
            if value & enable != 0 {
                // DS14216 rev 5 table 120: fCCKO.
                let hz = cx.clock.hz() / self.pins_divider();
                self.frequency_check(self.pins[pin].out, hz, 25_000_000, cx);
            }
        }
        Ok(())
    }

    /// CKGDEN is set.
    fn clock_start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let hclk = cx.shared::<Shared>().clocks.hclk();
        if hclk * self.divider() < cx.clock.hz() {
            return undefined(
                "an MDF or ADF with a processing clock faster than HCLK (RM0456 rev 7 table 393)",
            );
        }
        if self.ckgcr & CKGMOD == 0 {
            self.pins_since = Some(self.clock_since);
            return Ok(());
        }
        let (source, falling) = Regs::trigger_of(self.ckgcr);
        // "000x: TRGO selected".
        let source = if source == 1 { 0 } else { source };
        self.triggers[0].select(Some((source, falling || source == 0)), cx)
    }

    fn frequency_check(&self, net: NetId, hz: u64, fastest: u64, cx: &mut BusCx) {
        if hz > fastest {
            cx.report(Finding::clock_frequency(net, cx.time(), BY));
        }
    }

    /// Refuse to set an enable bit without the processing clock.
    fn clock_check(&self) -> Result<(), PeripheralFault> {
        if self.ckgcr & CKGDEN == 0 {
            return undefined(
                "enabling a block of an MDF or ADF without its processing clock (CKGDEN)",
            );
        }
        Ok(())
    }

    fn sitfcr_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & !(serial::SITFCR_BITS | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let at = self.synchronised(cx);
        let serial = &mut self.paths[index].serial;
        let is_active = serial.enable.is_active();
        let value = protected(serial.cr, value & !ACTIVE, serial::SITFEN, is_active);
        let is_on = value & serial::SITFEN != 0;
        if serial.enable.write(is_on, at)? && is_on {
            self.clock_check()?;
            let source = self.paths[index].serial.check(value, self.ckgcr)?;
            if let serial::Source::Generator(pin) = source {
                // DS14216 rev 5 tables 120 and 121: fCCKOLF.
                let hz = cx.clock.hz() / self.pins_divider();
                self.frequency_check(self.pins[pin].out, hz, 5_000_000, cx);
            }
        }
        self.paths[index].serial.cr = value;
        Ok(())
    }

    fn bsmxcr_write(&mut self, index: usize, value: u32) -> Result<(), PeripheralFault> {
        if value & !(filter::BSSEL | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let path = &mut self.paths[index];
        let value = protected(path.filter.bssel, value & !ACTIVE, 0, path.bsmx_flag() != 0);
        if self.kind == Kind::Adf && value > 1 {
            return undefined("a reserved bitstream of an ADF (ADF_BSMX0CR BSSEL)");
        }
        path.filter.bssel = value;
        Ok(())
    }

    fn dfltcr_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let snapshot = if self.kind == Kind::Mdf { filter::SNPSFMT } else { 0 };
        if value & !(filter::CR_BITS | snapshot | filter::DFLTRUN | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let at = self.synchronised(cx);
        let filter = &mut self.paths[index].filter;
        let was_on = filter.enable.is_on;
        let is_on = value & filter::DFLTEN != 0;
        filter.enable.write(is_on, at)?;
        if !filter.enable.is_active() {
            filter.cr = value & (filter::CR_BITS | snapshot) & !filter::DFLTEN;
        }
        let [start, end] = [1, 2].map(|trigger| 2 * index + trigger);
        if !is_on {
            filter.reset();
            if index < self.interleaved().len() {
                self.turn = 0;
            }
            self.triggers[start].select(None, cx)?;
            return self.triggers[end].select(None, cx);
        }
        let mode = filter.mode();
        if was_on {
            // "To trigger a new acquisition, the application must: [...] Set
            // again DFLTEN to 1."
            if mode == Mode::Single && filter.enable.is_active() && !filter.runs {
                filter.starts_at.get_or_insert(at);
            }
            return Ok(());
        }
        self.clock_check()?;
        self.paths[index].filter.check(self.kind)?;
        if index < self.interleaved().len() {
            self.interleaved_check(index)?;
        }
        self.triggers_select(index, cx)
    }

    /// Have a filter's triggers watch what its mode needs.
    fn triggers_select(&mut self, index: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let filter = &self.paths[index].filter;
        if matches!(filter.mode(), Mode::Continuous | Mode::Single) {
            return Ok(());
        }
        let is_window = filter.mode() == Mode::Window;
        let (source, falling) = Regs::trigger_of(filter.cr);
        if self.kind == Kind::Mdf && source == BY_OLD {
            if is_window {
                return undefined(
                    "the out-of-limit detector as the trigger of a window (MDF_DFLTxCR TRGSRC)",
                );
            }
            return Ok(());
        }
        self.triggers[2 * index + 1].select(Some((source, falling)), cx)?;
        if is_window {
            self.triggers[2 * index + 2].select(Some((source, !falling)), cx)?;
        }
        Ok(())
    }

    fn cicr_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & !filter::CICR_BITS != 0 {
            return refused(RESERVED);
        }
        Filter::scale_check(value)?;
        let at = self.synchronised(cx);
        let path = &mut self.paths[index];
        let filter = &mut path.filter;
        if !filter.enable.is_active() {
            filter.cicr = value;
            return if path.old.enable.is_off() { Ok(()) } else { path.old_check() };
        }
        let code = value & filter::SCALE;
        // "If the application attempts to write a new gain value while the
        // previous one is not yet applied, this new gain value is ignored."
        if code != filter.cicr & filter::SCALE && filter.scale.is_none() {
            filter.scale = Some((code, at));
        }
        Ok(())
    }

    /// MDF_OLDxCR, and with `is_scd` MDF_SCDxCR.
    fn detector_write(
        &mut self,
        index: usize,
        is_scd: bool,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let bits = if is_scd { watch::SCDCR_BITS } else { watch::OLDCR_BITS };
        if value & !(bits | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let at = self.synchronised(cx);
        let path = &mut self.paths[index];
        let (cr, enable) = match is_scd {
            true => (&mut path.scd.cr, &mut path.scd.enable),
            false => (&mut path.old.cr, &mut path.old.enable),
        };
        // OLDEN and SCDEN are the same bit.
        *cr = protected(*cr, value & !ACTIVE, watch::OLDEN, enable.is_active());
        let is_on = value & watch::OLDEN != 0;
        if enable.write(is_on, at)? && is_on {
            self.clock_check()?;
            if !is_scd {
                self.paths[index].old_check()?;
            }
        }
        Ok(())
    }

    fn oeccr_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if !filter::is_signed_26(value) {
            return refused(RESERVED);
        }
        let value = value & filter::SIGNED_26;
        let at = self.synchronised(cx);
        let filter = &mut self.paths[index].filter;
        if !filter.enable.is_active() {
            filter.offset = value;
        } else if filter.offset != value && filter.offset_next.is_none() {
            filter.offset_next = Some((value, at));
        }
        Ok(())
    }

    fn sadcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(sad::SADCR_BITS | SADST | ACTIVE) != 0 {
            return refused(RESERVED);
        }
        let is_active = self.sad.enable.is_active();
        let value = protected(self.sad.cr, value & sad::SADCR_BITS, sad::SADEN, is_active);
        let is_on = value & sad::SADEN != 0;
        if self.sad.enable.write(is_on, self.synchronised(cx))? && is_on {
            self.clock_check()?;
            if value & sad::HYSTEN != 0 && field(value, sad::SADMOD) > 1 {
                return undefined("the hysteresis of a SAD with SADMOD at 1x (ADF_SADCR HYSTEN)");
            }
            if field(self.sad.cfgr, sad::SNTHR) > 9 {
                return undefined("a reserved threshold of a SAD (ADF_SADCFGR SNTHR)");
            }
        }
        self.sad.cr = value;
        Ok(())
    }

    /// What a write to one half of a register leaves in the other. A flag there
    /// is not cleared, nor is a pulse of TRGO started.
    fn half_kept(&self, offset: u32) -> u32 {
        let (index, register) = self.place(offset);
        let value = match register {
            reg::DFLTISR => 0,
            reg::GCR => self.ilvnb << 4,
            _ => self.register(offset).unwrap_or(0),
        };
        let is_on = register == reg::DFLTCR && self.paths[index].filter.enable.is_on;
        value | u32::from(is_on)
    }

    /// The path that has the register at `offset`, and where that is in the
    /// first path. A register that is not of a path has the first one.
    fn place(&self, offset: u32) -> (usize, u32) {
        let index = (offset / reg::FILTER).saturating_sub(1) as usize;
        // One of the first path, which no filter or ADF has.
        let is_there = index < self.paths.len();
        if is_there { (index, offset - index as u32 * reg::FILTER) } else { (0, NOWHERE) }
    }

    /// Whether the register at `register` of a path is one of the MDF alone, or
    /// of the ADF.
    fn is_absent(&self, register: u32) -> bool {
        match register {
            reg::DFLTINTR
            | reg::OLDCR
            | reg::OLDTHLR
            | reg::OLDTHHR
            | reg::SCDCR
            | reg::OECCR
            | reg::SNPSDR => self.kind == Kind::Adf,
            reg::SADCR | reg::SADCFGR | reg::SADSDLVR | reg::SADANLVR => self.kind == Kind::Mdf,
            _ => false,
        }
    }

    /// MDF_DFLTxISR.
    fn isr(&self, index: usize) -> u32 {
        let filter = &self.paths[index].filter;
        let flag = |is: bool, flag: u32| if is { flag } else { 0 };
        let is_full = if index >= self.interleaved().len() {
            filter.is_at_threshold()
        } else {
            // "only the FTHF of RXFIFO0 is available", and it "is released when
            // the first data is read".
            index == 0 && self.turn == 0 && self.interleaves()
        };
        filter.flags | flag(!filter.fifo.is_empty(), filter::RXNEF) | flag(is_full, filter::FTHF)
    }

    /// The flags that an interrupt enable register has, without FTHF.
    fn events(&self) -> u32 {
        let own = match self.kind {
            Kind::Adf => filter::SDLVLF | filter::SDDETF,
            Kind::Mdf => filter::SSDRF | filter::SSOVRF | filter::OLDF | filter::SCDF,
        };
        own | filter::RFOVRF | filter::CKABF | filter::SATF | filter::DOVRF
    }

    /// What a register reads as, but for MDF_DFLTxDR.
    fn register(&self, offset: u32) -> Option<u32> {
        let (index, register) = self.place(offset);
        if self.is_absent(register) {
            return None;
        }
        let (path, sad) = (&self.paths[index], &self.sad);
        let filter = &path.filter;
        Some(match register {
            reg::GCR => self.ilvnb << 4 | u32::from(self.trgo_until.is_some()),
            reg::CKGCR => self.ckgcr | self.clock.flag(),
            reg::SITFCR => path.serial.cr | path.serial.enable.flag(),
            reg::BSMXCR => filter.bssel | path.bsmx_flag(),
            reg::DFLTCR => {
                filter.cr | filter.enable.flag() | if filter.runs { filter::DFLTRUN } else { 0 }
            }
            reg::DFLTCICR => filter.cicr,
            reg::DFLTRSFR => filter.rsfr,
            reg::DFLTINTR => filter.intr,
            reg::OLDCR => path.old.cr | path.old.enable.flag(),
            reg::OLDTHLR => path.old.thresholds[0],
            reg::OLDTHHR => path.old.thresholds[1],
            reg::DLYCR => filter.skpdly | if filter.skips > 0 { ACTIVE } else { 0 },
            reg::SCDCR => path.scd.cr | path.scd.enable.flag(),
            reg::DFLTIER => filter.ier,
            reg::DFLTISR => self.isr(index),
            reg::OECCR => filter.offset,
            reg::SNPSDR => filter.snapshot,
            reg::SADCR => sad.cr | (sad.state as u32) << 4 | sad.enable.flag(),
            reg::SADCFGR => sad.cfgr,
            reg::SADSDLVR => self.levels[0],
            reg::SADANLVR => self.levels[1],
            _ => return None,
        })
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (index, register) = self.place(offset);
        if self.is_absent(register) {
            return Err(self.names.no_model(offset));
        }
        match register {
            reg::GCR => self.gcr_write(value, cx),
            reg::CKGCR => self.ckgcr_write(value, cx),
            reg::SITFCR => self.sitfcr_write(index, value, cx),
            reg::BSMXCR => self.bsmxcr_write(index, value),
            reg::DFLTCR => self.dfltcr_write(index, value, cx),
            reg::DFLTCICR => self.cicr_write(index, value, cx),
            reg::OLDCR | reg::SCDCR => {
                self.detector_write(index, register == reg::SCDCR, value, cx)
            }
            reg::OECCR => self.oeccr_write(index, value, cx),
            reg::SADCR => self.sadcr_write(value, cx),
            reg::SADCFGR if value & !sad::SADCFGR_BITS != 0 => refused(RESERVED),
            reg::SADCFGR => {
                let is_active = self.sad.enable.is_active();
                self.sad.cfgr = protected(self.sad.cfgr, value, 0, is_active);
                Ok(())
            }
            // Read-only.
            reg::SADSDLVR | reg::SADANLVR | reg::SNPSDR | reg::DFLTDR => Ok(()),
            _ => self.path_write(index, register, value).unwrap_or_else(|| {
                // The registers of a filter that the chip lacks are these too.
                Err(self.names.no_model(offset))
            }),
        }
    }

    fn gcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let ilvnb = if self.kind == Kind::Mdf { ILVNB } else { 0 };
        if value & !(TRGO | ilvnb) != 0 {
            return refused(RESERVED);
        }
        let is_active = self.paths[0].filter.enable.is_active();
        let count = protected(self.ilvnb, field(value, ILVNB), 0, is_active);
        if count as usize >= self.paths.len() {
            return undefined("more interleaved filters than an MDF has (MDF_GCR ILVNB)");
        }
        if count != self.ilvnb {
            (self.ilvnb, self.turn) = (count, 0);
        }
        // "Write 0 has no effect."
        if value & TRGO != 0 && self.trgo_until.is_none() {
            self.clock_check()?;
            self.trgo_until = Some(self.synchronised(cx));
            cx.drive(self.trgo, Drive::High);
        }
        Ok(())
    }

    /// Write a register of a path that needs nothing else. Returns `None` if
    /// there is none at `register`.
    fn path_write(
        &mut self,
        index: usize,
        register: u32,
        value: u32,
    ) -> Option<Result<(), PeripheralFault>> {
        let events = self.events();
        let path = &mut self.paths[index];
        let filter = &mut path.filter;
        let bits = match register {
            reg::DFLTRSFR => filter::RSFR_BITS,
            reg::DFLTINTR => filter::INTR_BITS,
            reg::OLDTHLR | reg::OLDTHHR if filter::is_signed_26(value) => u32::MAX,
            reg::OLDTHLR | reg::OLDTHHR => filter::SIGNED_26,
            reg::DLYCR => filter::SKPDLY | ACTIVE,
            reg::DFLTIER => events | filter::FTHF,
            reg::DFLTISR => u32::MAX,
            _ => return None,
        };
        if value & !bits != 0 {
            return Some(refused(RESERVED));
        }
        let (is_active, watches) = (filter.enable.is_active(), path.old.enable.is_active());
        match register {
            reg::DFLTRSFR => filter.rsfr = protected(filter.rsfr, value, 0, is_active),
            reg::DFLTINTR => filter.intr = protected(filter.intr, value, 0, is_active),
            reg::OLDTHLR | reg::OLDTHHR => {
                let threshold = &mut path.old.thresholds[usize::from(register == reg::OLDTHHR)];
                *threshold = protected(*threshold, value & filter::SIGNED_26, 0, watches);
            }
            reg::DLYCR => {
                if filter.skips == 0 {
                    filter.skpdly = value & !ACTIVE;
                    filter.skips = filter.skpdly;
                }
            }
            reg::DFLTIER => filter.ier = value,
            _ => {
                let limits = filter::THHF | filter::THLF;
                let more = if value & filter::OLDF != 0 { limits } else { 0 };
                filter.flags &= !(value & events | more);
                // "If no clock transition is detected on the serial interface,
                // the hardware immediately sets the CKABF flag to 1."
                let is_silent = path.serial.is_silent;
                path.silence(is_silent);
            }
        }
        Some(Ok(()))
    }

    fn offset(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("an MDF or ADF with its clock disabled in RCC");
        }
        // "All the ADF registers must be accessed either in word (32-bit) or
        // half-word (16-bit) formats" (section 40.8).
        if size == Size::Byte {
            return undefined("an access to a register of an MDF or ADF that is of a byte");
        }
        Ok(addr - self.base)
    }

    /// Take a sample from the FIFO of filter `index`, or from those that are
    /// interleaved in turn.
    fn sample_read(&mut self, index: usize, is_half: Option<bool>) -> Result<u32, PeripheralFault> {
        if is_half == Some(false) {
            return undefined("a read of the lower half-word of DFLTxDR");
        }
        let count = self.interleaved().len();
        if index > 0 && index < count {
            return undefined("a read of the data register of an interleaved filter of an MDF");
        }
        let from = if count > 0 && index == 0 { self.turn } else { index };
        let Some(sample) = self.paths[from].filter.fifo.pop_front() else {
            return undefined("a read of DFLTxDR without a sample");
        };
        if count > 0 && index == 0 {
            self.turn = (self.turn + 1) % count;
        }
        let value = (sample << 8) as u32;
        Ok(if is_half.is_some() { value >> 16 } else { value })
    }
}

/// SADST in ADF_SADCR, which is read-only.
const SADST: u32 = 0b11 << 4;
/// A register that [`Regs::place`] does not find.
const NOWHERE: u32 = 0x7C;

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.offset(addr, size, cx)?;
        let (word, shift) = (offset & !0b11, 8 * (offset & 0b11));
        let (index, register) = self.place(word);
        if register == reg::DFLTDR {
            let is_upper = (size == Size::Half).then_some(shift != 0);
            let value = self.sample_read(index, is_upper)?;
            self.note(cx);
            return Ok(value);
        }
        let value = self.register(word).ok_or_else(|| self.names.no_model(word))?;
        Ok(if size == Size::Half { value >> shift & 0xFFFF } else { value })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate.kernel_check(cx)?;
        let offset = self.offset(addr, size, cx)?;
        let (word, shift) = (offset & !0b11, 8 * (offset & 0b11));
        let value = if size == Size::Half {
            self.half_kept(word) & !(0xFFFF << shift) | value << shift
        } else {
            value
        };
        self.register_write(word, value, cx)?;
        self.note(cx);
        Ok(())
    }
}

impl Registers for Regs {
    /// Sections 39.6 and 40.6.
    fn interrupts(&self, _: u64) -> u64 {
        self.irqs.iter().enumerate().fold(0, |lines, (index, irq)| {
            let asks = self.isr(index) & self.paths[index].filter.ier != 0;
            lines | u64::from(asks) << irq
        })
    }

    fn sleep(&mut self, _: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        // RCC refuses a Stop mode in which the ADF cannot work.
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let gates = &mut cx.shared_mut::<Shared>().gates;
        gates.hold_set(self.gate, Hold::Idle);
        gates.in_stop_set(self.gate, InStop::default());
        for trigger in &mut self.triggers {
            trigger.select(None, cx)?;
        }
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
