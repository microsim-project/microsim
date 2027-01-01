//! The analog comparator of DS40002211A chapter 25, DS40002061B, DS40002065A
//! and Atmel-7766J chapter 23, and Atmel-7799E chapter 22.
//!
//! It compares AIN0, or the bandgap reference with ACBG, against a negative
//! input. On the ATmega640 and ATmega48 families that is AIN1, or with ACME set
//! and ADEN clear a pin of the ADC's multiplexer (table 25-1), so that there
//! the comparator is part of [the ADC's model](crate::adc). So it is on the
//! ATmega32U4, which has the bandgap reference in place of AIN1 (Atmel-7766J
//! table 23-2). The ATmega16U2 has no ADC. Its
//! comparator is [`Regs`], a peripheral of its own, whose ACMUX selects AIN1 to
//! AIN6 (Atmel-7799E table 22-2). So is the ATtiny2313A's, which has AIN1 alone
//! and no ACMUX (doc8246B chapter 17), and that of the ATtiny4 and 9, which has
//! no bandgap reference either: ACBG is a reserved bit (DS40002060A section
//! 13.1.1). The sections below are DS40002211A's,
//! and Atmel-7799E's section 22.2.1 and DS40002061B's section 23.3.2 say the
//! same of ACSR.
//!
//! The comparison is high while the positive input is above the negative one.
//! It reaches the synchroniser tACID after the inputs cross, the parameter of
//! the chip's description (DS40002211A section 31.1, Atmel-7799E section
//! 26.2). The synchroniser "introduces a delay of 1 - 2 clock cycles" (section
//! 25.2.2): ACO follows at the second edge of the chip's clock at or after
//! that. A change that the comparison takes back before then does not reach
//! ACO. ACI is set as ACO changes as ACIS selects: either way, falling or
//! rising (table 25-2). It is set at the edge after ACO's, as on an Elegoo
//! Mega 2560 (`tests/firmware/analog.c`). The interrupt is requested while ACI
//! and ACIE are set, and entering its handler clears ACI.
//!
//! The datasheets give tACID as a typical value alone. On the Elegoo Mega the
//! delay depends on how the inputs cross, as an RC delay at the input does,
//! which the model of the nets does not have: ACO followed a rise to VCC within
//! about 60 ns, and a fall to GND through the ADC's multiplexer after about
//! 300 ns. The ATmega2560's description has the 60 ns as the minimum.
//!
//! With an input whose voltage nobody knows the comparison is low, and what
//! uses it is a finding: a read of ACSR, ACIE, a timer that captures ACO or an
//! ADC that ACI triggers. The comparator is on from reset, where firmware that
//! does not need it leaves it, and its pins have other uses, in which they
//! float until a peripheral drives them. A floating pin that nothing else is on
//! is no finding, as with the ports: firmware that reads ACSR for its other
//! bits sees ACO, whatever it is. ACD switches
//! the comparator off, and its comparison is low: ACO falls as for any change
//! of it, and sets ACI as ACIS selects. The Elegoo Mega has ACO still set as
//! ACD is set, and clear with ACI set a millisecond later. Clearing ACD lets
//! the comparison through again in the same way.
// TODO: measure on hardware whether clearing ACD sets ACI.
//!
//! The bandgap reference is VBG, the parameter of the chip's description. ACBG
//! switches it on, and reading ACO within tBG of that, with neither the ADC nor
//! the brown-out detector keeping it on, is a finding (section 12.3.1, and
//! Atmel-7799E section 10.3.1).
//!
//! ACIC has Timer/Counter1 capture ACO in place of ICP1, through nets of the
//! chip's own that the comparator drives with ACO and ACIC: see
//! [`crate::timer16`].
//!
//! The ATtiny261A, 461A and 861A have AIN0 to AIN2, of which ACM2:0 of ACSRB
//! select both inputs, and ACME in the place of ACIC, in ACSRA (doc8197C
//! section 14.2). Their timers select ACO with bits of their own (see
//! [`crate::edge_detector`]).
//!
//! The ATtiny87 and 167 have their inputs the other way round: AIN1 is the
//! positive one, or with ACME set and ADEN clear a pin of the ADC's
//! multiplexer, and AIN0 the negative one. In the place of ACBG, ACIRS puts a
//! part of the ADC's 2.56 V reference on the negative input (DS40002167A
//! section 18.1).
//!
//! The ATtiny102 and 104 have ACPMUX in ACSRB, which puts the bandgap reference
//! on the positive input in place of AIN0 once ACBG has enabled it (doc42505D
//! section 18.4). Without ACBG there is no positive input. No time is given for
//! the reference to start. ACOE has the pin of ACO be an output with ACO's
//! level, whatever DDRx and the USART's RXD have it be: DDOE of table 14-9 is
//! garbled there, and DDOV and PVOE are ACOE alone. An ACO that nobody knows is
//! an unknown level on the pin.
// TODO: measure on an ATtiny104 the pin of ACO with RXEN0, and when it changes
// against the bit ACO.
//!
//! Reading ACO is a finding where the datasheet does not say what it is: with
//! the bandgap reference on both inputs, with a negative input that is not
//! defined, or with the reference on the negative input and nothing to switch
//! it on.
//!
//! DIDR1 disables the digital inputs of the comparator's pins (see
//! [`crate::didr`]).
//!
//! Not modelled, and a fault: the outputs of the ATtiny441 and 841, and the
//! hysteresis that HSEL of ACSRB switches on, whose level the datasheet gives
//! without saying how it lies about the crossing, and ACIC on a chip without a
//! Timer/Counter1 to capture it. What section 25.2.2 warns can raise an
//! interrupt is a fault too: a change of ACD or ACIS while ACIE is set. A write
//! that sets ACIE changes them before it is. The reserved ACIS 01 and the
//! reserved bits and inputs of ACMUX fault as well.
//!
//! The tests of what the ADC's comparator shares with [`Regs`] are with the
//! ADC's.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::didr::{self, Didr};
use crate::layout::{Layout, ModelledRegister};
use crate::ulp_erratum;

pub const ACSR: u16 = 0x50;
pub const ACMUX: u16 = 0x7D;
/// Where doc8197C chapter 21 has it. No other device's comparator or ADC has
/// anything there.
pub const ACSRB: u16 = 0x29;
pub const DIDR1: u16 = 0x7F;
/// Where doc8495H chapter 28 has the second comparator of the ATtiny441 and
/// 841, whose ACSR0A and ACSR0B are the first's ACSR and ACSRB here. No other
/// device's comparator or ADC has anything there.
pub const ACSR1A: u16 = 0x2C;
pub const ACSR1B: u16 = 0x2D;

// ACSR, section 25.2.2.
const ACD: u8 = 1 << 7;
const ACBG: u8 = 1 << 6;
const ACO: u8 = 1 << 5;
const ACI: u8 = 1 << 4;
const ACIE: u8 = 1 << 3;
const ACIC: u8 = 1 << 2;
const ACIS: u8 = 0b11;

/// ACIS's modes (table 25-2).
const TOGGLE: u8 = 0b00;
const RESERVED: u8 = 0b01;
const FALLING: u8 = 0b10;

/// ACMUX's CMUX2:0 (Atmel-7799E section 22.2.2).
const CMUX: u8 = 0b111;

/// ACSRB's bits (doc8197C section 14.2.2).
const HSEL: u8 = 1 << 7;
const HLEV: u8 = 1 << 6;
const ACM: u8 = 0b111;

// ACSR0B and ACSR1B, doc8495H sections 14.1.2 and 15.1.2, but for HSEL and
// HLEV.
const ACOE: u8 = 1 << 4;
const ACNMUX: u8 = 0b11 << 2;
const ACNMUX_ADC: u8 = 0b01 << 2;
const ACPMUX: u8 = 0b11;
const ACME1: u8 = 1 << 2;

// ACSRB of the ATtiny102 and 104, doc42505D section 18.4.2.
const ACOE_102: u8 = 1 << 1;
const ACPMUX_102: u8 = 1 << 0;

/// The bits of ACSRB that are "reserved for QTouch, always write as zero" on
/// the ATtiny1634, the ATtiny20 and the ATtiny40: ACLP, ACCE, ACIRS1 and ACIRS0
/// (doc8303H section 18.2.2, doc8235F and doc8263B section 14.2.2).
const QTOUCH: u8 = 0b0010_1011;

const ACSR_REGISTER: ModelledRegister =
    ModelledRegister { name: "ACSR", bytes: &[ACSR], reset: None };
const DIDR1_REGISTER: ModelledRegister =
    ModelledRegister { name: "DIDR1", bytes: &[DIDR1], reset: Some(0) };

/// The registers of a comparator that shares the ADC's multiplexer. ACO has no
/// value after reset, so ACSR's reset is not checked.
pub const WITH_ADC: [ModelledRegister; 2] = [ACSR_REGISTER, DIDR1_REGISTER];

/// That of one whose inputs DIDR0 of the ADC disables too.
pub const WITHOUT_DIDR1: [ModelledRegister; 1] = [ACSR_REGISTER];

/// Those of one that selects both of its inputs with ACSRB. The bits of the
/// ADC's channels that DIDR0 has no place for are in its DIDR1.
pub const WITH_ACSRB: [ModelledRegister; 3] = [
    ModelledRegister { name: "ACSRA", bytes: &[ACSR], reset: None },
    ModelledRegister { name: "ACSRB", bytes: &[ACSRB], reset: Some(0) },
    DIDR1_REGISTER,
];

/// Those of the ATtiny441 and 841's two.
pub const TWO: [ModelledRegister; 4] = [
    ModelledRegister { name: "ACSR0A", bytes: &[ACSR], reset: None },
    ModelledRegister { name: "ACSR0B", bytes: &[ACSRB], reset: Some(0) },
    ModelledRegister { name: "ACSR1A", bytes: &[ACSR1A], reset: None },
    ModelledRegister { name: "ACSR1B", bytes: &[ACSR1B], reset: Some(0) },
];

/// The registers of a comparator with a multiplexer of its own.
pub const REGISTERS: [ModelledRegister; 3] = [
    ACSR_REGISTER,
    ModelledRegister { name: "ACMUX", bytes: &[ACMUX], reset: Some(0) },
    DIDR1_REGISTER,
];

/// Those of the ATtiny4 and 9, whose DIDR0 is the others' DIDR1.
pub const WITH_DIDR0: [ModelledRegister; 2] =
    [ACSR_REGISTER, ModelledRegister { name: "DIDR0", bytes: &[DIDR1], reset: Some(0) }];

/// The registers of a comparator that compares AIN0 and AIN1 alone. Its DIDR is
/// the others' DIDR1.
pub const WITHOUT_ACMUX: [ModelledRegister; 2] =
    [ACSR_REGISTER, ModelledRegister { name: "DIDR", bytes: &[DIDR1], reset: Some(0) }];

/// What reads the inputs, in findings.
const BY: &str = "the analog comparator";

/// The nets of a comparator, but for its inputs.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// The crossing that `Nets::crossing_add_movable` registered for it.
    pub crossing: InputId,
    pub gnd: NetId,
}

/// The negative input of a comparator, as the registers select it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Negative {
    Net(NetId),
    /// The bandgap reference, in volts, as on the ATmega32U4, which has no
    /// AIN1 (Atmel-7766J table 23-2).
    Bandgap(f64),
    /// A voltage from the ADC's internal reference, as ACIRS of the ATtiny87
    /// and 167 selects.
    Reference(f64),
    /// One that the datasheet does not give.
    Unknown,
}

/// The inputs of a comparator, as the registers select them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Inputs {
    /// The positive input, unless it is the bandgap reference.
    pub positive: NetId,
    pub negative: Negative,
}

/// The bandgap reference, as the chip's parameters have it for the run.
#[derive(Clone, Copy, Debug)]
pub struct Bandgap {
    /// VBG, in volts.
    pub volts: f64,
    /// tBG, how long it takes to start.
    pub start_up: Time,
    /// Whether it is on whatever the peripherals do, as it is while the
    /// brown-out detector is enabled.
    pub always_on: bool,
}

impl Bandgap {
    /// Report a use of the reference by `by` before it has started, on `since`
    /// a peripheral switched it on.
    pub(crate) fn check(&self, since: Option<Time>, by: &'static str, cx: &mut BusCx) {
        if self.always_on {
            return;
        }
        let since = since.expect("the bandgap is on while it is used");
        if cx.time() < since + self.start_up {
            let (kind, time) = (FindingKind::SetupTime, cx.time());
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
    }
}

/// The drivers of the nets through which a timer follows the comparator: high
/// while ACIC is set, on a chip that has it, and while ACO is from the edge
/// before.
///
/// An ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/analog-edges.c`)
/// captures ACO in the cycle in which ACSR first reads it changed, as it
/// captures ICP1 in the cycle in which PINx would. The input capture's
/// synchroniser samples its source half a cycle before an edge, so that the net
/// changes an edge before ACO does.
#[derive(Clone, Copy, Debug)]
pub struct Capture {
    pub acic: Option<DriverId>,
    pub aco: DriverId,
}

/// The parameters of a comparator, as the chip's have them for the run.
#[derive(Clone, Copy, Debug)]
pub struct Parameters {
    /// The reference that ACBG selects, if there is one.
    pub bandgap: Option<Bandgap>,
    /// tACID, from a crossing of the inputs to the synchroniser.
    pub delay: Time,
}

/// What the comparator compares: `net` against `volts` above `against`, high
/// at or above it, or the other way round if `inverted`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Aim {
    net: NetId,
    against: NetId,
    volts: f64,
    inverted: bool,
}

/// ACSR, and the comparison behind it.
#[derive(Clone, Debug)]
pub struct Comparator {
    vector: u32,
    wires: Wires,
    /// The reference that ACBG selects. Without one the bit is reserved.
    bandgap: Option<Bandgap>,
    /// tACID, from a crossing to the synchroniser.
    delay: Time,
    acd: bool,
    /// Bit 6 of ACSR, which is ACBG, or with `has_acirs` ACIRS.
    acbg: bool,
    has_acirs: bool,
    aci: bool,
    acie: bool,
    acis: u8,
    /// When ACBG was set, while it is.
    pub(crate) acbg_since: Option<Time>,
    /// What the crossing reads.
    aimed: Option<Aim>,
    /// The comparison when last looked at, and whether the inputs had known
    /// voltages then.
    compared: bool,
    clear: bool,
    /// Whether inputs without a known voltage have been a finding since they
    /// last had one.
    reported: bool,
    /// The edge at which ACO takes a comparison.
    syncing: Option<(u64, bool)>,
    /// The edge at which ACI is set after a change of ACO.
    flagging: Option<u64>,
    aco: bool,
    /// Whether ACO has taken the comparison since the reset.
    started: bool,
    /// The driver of the net that is high while ACI is set, which triggers the
    /// ADC, and whether it drives it high.
    trigger: Option<DriverId>,
    triggering: bool,
    /// Bit 2 of ACSR, which is ACIC, or with `has_acme` ACME.
    bit2: bool,
    has_acme: bool,
    /// The drivers of the nets that a timer follows, where one can, and what
    /// they were last asked to do: ACIC, then ACO.
    capture: Option<Capture>,
    capturing: Option<(bool, bool)>,
    /// The output, with ACSRB, on a chip that has the model's.
    output: Option<Output>,
    /// Whether the comparison was of two inputs with known voltages, or the
    /// comparator off, when last looked at.
    known: bool,
}

/// The output of the ATtiny102 and 104's comparator, and their ACSRB.
#[derive(Clone, Copy, Debug)]
struct Output {
    /// The driver of the net that has the pin while it is driven.
    driver: DriverId,
    driven: Drive,
    acoe: bool,
    acpmux: bool,
}

impl Comparator {
    /// The comparator as reset, with its interrupt at `vector`.
    pub(crate) fn new(vector: u32, wires: Wires, bandgap: Option<Bandgap>, delay: Time) -> Self {
        Comparator {
            vector,
            wires,
            bandgap,
            delay,
            acd: false,
            acbg: false,
            has_acirs: false,
            aci: false,
            acie: false,
            acis: TOGGLE,
            acbg_since: None,
            aimed: None,
            compared: false,
            clear: true,
            reported: false,
            syncing: None,
            flagging: None,
            aco: false,
            started: false,
            trigger: None,
            triggering: false,
            bit2: false,
            has_acme: false,
            capture: None,
            capturing: None,
            output: None,
            known: true,
        }
    }

    /// The comparator with ACOE and ACPMUX in ACSRB, and its output through
    /// `driver`, if there is one.
    pub(crate) fn with_output(mut self, driver: Option<DriverId>) -> Self {
        self.output = driver.map(|driver| Output {
            driver,
            driven: Drive::HighZ,
            acoe: false,
            acpmux: false,
        });
        self
    }

    /// Read ACSRB, on a chip with the output.
    pub(crate) fn acsrb_read(&self) -> u8 {
        self.output.map_or(0, |output| {
            let bit = |set: bool, bit: u8| if set { bit } else { 0 };
            bit(output.acoe, ACOE_102) | bit(output.acpmux, ACPMUX_102)
        })
    }

    /// Write ACSRB, on a chip with the output. Its reserved bits read as zero.
    pub(crate) fn acsrb_write(&mut self, value: u8) {
        if let Some(output) = &mut self.output {
            output.acoe = value & ACOE_102 != 0;
            output.acpmux = value & ACPMUX_102 != 0;
        }
    }

    /// Whether the bandgap reference is to be the positive input: with ACBG, or
    /// with ACPMUX on a chip that has it.
    fn selects_bandgap(&self) -> bool {
        self.output.map_or(self.acbg && !self.has_acirs, |output| output.acpmux)
    }

    /// The comparator with Timer/Counter1 capturing it through `capture`,
    /// where it can.
    pub(crate) fn with_capture(mut self, capture: Option<Capture>) -> Self {
        self.capture = capture;
        self
    }

    /// The comparator with ACME in the place of ACIC.
    pub(crate) fn with_acme(mut self, has_acme: bool) -> Self {
        self.has_acme = has_acme;
        self
    }

    /// The comparator with ACIRS in the place of ACBG.
    pub(crate) fn with_acirs(mut self, has_acirs: bool) -> Self {
        self.has_acirs = has_acirs;
        self
    }

    /// Whether ACIRS is set, on a chip that has it.
    pub(crate) fn acirs(&self) -> bool {
        self.has_acirs && self.acbg
    }

    /// The comparator with ACD set, as the ATtiny441's second resets to
    /// (doc8495H section 15.1.1).
    pub(crate) fn with_acd(mut self) -> Self {
        self.acd = true;
        self
    }

    /// Whether ACME is set, on a chip that has it in ACSRA.
    pub(crate) fn acme(&self) -> bool {
        self.has_acme && self.bit2
    }

    /// The comparator with ACI triggering the ADC through `trigger`.
    pub(crate) fn with_trigger(mut self, trigger: DriverId) -> Self {
        self.trigger = Some(trigger);
        self
    }

    /// Drive the ADC's trigger as ACI is, the output as ACO is, and
    /// Timer/Counter1's nets as ACIC and ACO are.
    pub(crate) fn drive(&mut self, cx: &mut BusCx) {
        let level = |high: bool| if high { Drive::High } else { Drive::Low };
        if let Some(driver) = self.trigger.filter(|_| self.aci != self.triggering) {
            cx.drive(driver, level(self.aci));
            self.triggering = self.aci;
        }
        if let Some(output) = &mut self.output {
            let drive = match output.acoe {
                true if self.known => level(self.aco),
                true => Drive::Unknown,
                false => Drive::HighZ,
            };
            if drive != output.driven {
                output.driven = drive;
                cx.drive(output.driver, drive);
            }
        }
        let Some(capture) = self.capture else { return };
        let (acic, aco) = self.capturing.unzip();
        if let Some(driver) = capture.acic.filter(|_| acic != Some(self.bit2)) {
            cx.drive(driver, level(self.bit2));
        }
        let next = match self.syncing {
            Some((edge, compared)) if edge <= cx.cycle + 1 => compared,
            _ => self.aco,
        };
        if aco != Some(next) {
            cx.drive(capture.aco, level(next));
        }
        self.capturing = Some((self.bit2, next));
    }

    pub(crate) fn interrupts(&self) -> u64 {
        u64::from(self.aci && self.acie) << self.vector
    }

    /// Entering the handler of `vector` clears ACI, if it is the comparator's.
    pub(crate) fn acknowledge(&mut self, vector: u32) -> bool {
        let ours = vector == self.vector;
        if ours {
            self.aci = false;
        }
        ours
    }

    /// ACO takes the comparison `level` at the edge `edge`, which may set ACI
    /// at the next, as late as `now`.
    fn take(&mut self, level: bool, edge: u64, now: u64) {
        let changed = std::mem::replace(&mut self.aco, level) != level;
        let event = match self.acis {
            TOGGLE => true,
            FALLING => !level,
            _ => level,
        };
        if changed && event {
            self.flagging = Some(edge + 1);
            self.flag(now);
        }
    }

    /// Set ACI if it is due by the edge `now`.
    fn flag(&mut self, now: u64) {
        if let Some(edge) = self.flagging
            && edge <= now
        {
            self.flagging = None;
            self.aci = true;
        }
    }

    /// What the registers have the comparator compare of `inputs`, or `None`
    /// with ACD, with the bandgap reference on both inputs, with a negative
    /// input that nobody knows or with the bandgap reference selected and off.
    fn aim(&self, inputs: Inputs) -> Option<Aim> {
        if self.acd {
            return None;
        }
        let Inputs { positive: net, negative } = inputs;
        let gnd = self.wires.gnd;
        let selected = self.selects_bandgap();
        if selected && !self.acbg {
            return None;
        }
        let positive = self.bandgap.filter(|_| selected);
        match (positive, negative) {
            (Some(Bandgap { volts, .. }), Negative::Net(net)) => {
                Some(Aim { net, against: gnd, volts, inverted: true })
            }
            (None, Negative::Net(against)) => {
                Some(Aim { net, against, volts: 0.0, inverted: false })
            }
            (None, Negative::Bandgap(volts)) | (_, Negative::Reference(volts)) => {
                Some(Aim { net, against: gnd, volts, inverted: false })
            }
            (Some(_), Negative::Bandgap(_)) | (_, Negative::Unknown) => None,
        }
    }

    /// Catch up: take a due comparison to ACO, and a due ACI, aim the
    /// crossing as the registers say, and see whether the comparison has
    /// changed. Returns the edge at which ACO or ACI changes next, if one is
    /// still to come. The ADC follows ACI if `triggers`.
    fn compare(&mut self, inputs: Inputs, triggers: bool, cx: &mut BusCx) -> Option<u64> {
        if let Some((edge, level)) = self.syncing
            && edge <= cx.cycle
        {
            self.syncing = None;
            self.take(level, edge, cx.cycle);
        }
        self.flag(cx.cycle);
        let aim = self.aim(inputs);
        let gnd = self.wires.gnd;
        let target = aim.unwrap_or(Aim { net: gnd, against: gnd, volts: 1.0, inverted: false });
        let moved = self.aimed != Some(target);
        if moved {
            self.aimed = Some(target);
            self.reported = false;
            let volts = Voltage::from_mv((target.volts * 1000.0).round() as i64);
            cx.crossing_aim(self.wires.crossing, target.net, target.against, volts);
        }
        // Switched off, the comparison is low.
        let compared = aim.is_some_and(|aim| self.comparison(aim, cx));
        self.known = self.acd || aim.is_some() && self.clear;
        let is_output = self.output.is_some_and(|output| output.acoe);
        let is_used = triggers || is_output || self.acie || self.is_captured();
        if let Some(aim) = aim.filter(|_| is_used) {
            self.unknown_report(aim, cx);
        }
        if !self.started {
            (self.started, self.compared, self.aco) = (true, compared, compared);
            return None;
        }
        if compared != self.compared {
            self.compared = compared;
            let crossing = self.wires.crossing;
            let since =
                if moved { cx.time() } else { cx.nets.reading_stretch_at(crossing, cx.time()).0 };
            let edge = cx.clock.edge_at_or_after(since + self.delay) + 1;
            self.syncing = (compared != self.aco).then_some((edge, compared));
            if edge <= cx.cycle {
                self.syncing = None;
                self.take(compared, edge, cx.cycle);
            }
        }
        let syncing = self.syncing.map(|(edge, _)| edge);
        // Timer/Counter1 sees ACO's change an edge early: see [`Capture`].
        let early = syncing.filter(|_| self.capture.is_some()).map(|edge| edge - 1);
        let early = early.filter(|&edge| edge > cx.cycle);
        [early.or(syncing), self.flagging].into_iter().flatten().min()
    }

    /// Whether a timer captures ACO, or may do: those that select it with bits
    /// of their own have no ACIC.
    fn is_captured(&self) -> bool {
        self.capture.is_some_and(|capture| capture.acic.is_none() || self.bit2)
    }

    /// Whether `aim` is high now. With an input whose voltage nobody knows it
    /// is not.
    fn comparison(&mut self, aim: Aim, cx: &mut BusCx) -> bool {
        let level = cx.nets.crossing(aim.net, aim.against, aim.volts);
        self.clear = matches!(level, Level::High | Level::Low);
        self.reported &= !self.clear;
        match level {
            Level::High => !aim.inverted,
            Level::Low => aim.inverted,
            _ => false,
        }
    }

    /// Report the inputs of `aim` whose voltage nobody knows, once until they
    /// have one again, but not a floating pin that nothing else is on.
    fn unknown_report(&mut self, aim: Aim, cx: &mut BusCx) {
        [aim.net, aim.against].into_iter().for_each(|net| ulp_erratum::check(net, cx));
        if self.clear || std::mem::replace(&mut self.reported, true) {
            return;
        }
        let gnd = self.wires.gnd;
        let unknown = [aim.net, aim.against].into_iter().filter(|&net| net != gnd);
        for net in unknown.filter(|&net| cx.nets.voltage(net, gnd).is_none()) {
            match cx.nets.level(net) {
                Level::Floating if !cx.nets.is_shared(net) => {}
                Level::Floating => cx.report(Finding::floating_input(net, cx.time(), BY)),
                _ => cx.report(Finding::unknown_input(net, cx.time(), BY)),
            }
        }
    }

    /// Read ACSR, with `inputs` selected and the bandgap reference on since
    /// `bandgap_since`.
    pub(crate) fn read(
        &mut self,
        inputs: Inputs,
        bandgap_since: Option<Time>,
        cx: &mut BusCx,
    ) -> u8 {
        if !self.acd {
            self.check(inputs, bandgap_since, cx);
            if let Some(aim) = self.aim(inputs) {
                self.unknown_report(aim, cx);
            }
        }
        self.bits()
    }

    /// Report an ACO that has no defined value for what the inputs are, or for
    /// the bandgap reference not being up yet.
    ///
    /// The bandgap reference on the negative input does not switch it on by
    /// Atmel-7766J section 8.8.1, which has only ACBG, the ADC and the
    /// brown-out detector do so. The ATmega32U4 resets to it, so that reading
    /// ACSR for its other bits is no finding while AIN0 floats, and ACO is
    /// noise anyway.
    fn check(&self, inputs: Inputs, bandgap_since: Option<Time>, cx: &mut BusCx) {
        let undefined = |by| Finding::undefined_register(cx.time(), by);
        if self.aim(inputs).is_none() {
            cx.report(undefined("the analog comparator's ACO without two inputs it can compare"));
            return;
        }
        let Some(bandgap) = self.bandgap else { return };
        let positive_only = !self.acbg && matches!(inputs.negative, Negative::Bandgap(_));
        if positive_only && bandgap_since.is_none() && !bandgap.always_on {
            if self.clear {
                cx.report(undefined("the analog comparator's ACO with the bandgap reference off"));
            }
        } else if self.selects_bandgap() || positive_only && self.clear {
            let by = "the analog comparator's ACO with the bandgap within tBG";
            bandgap.check(bandgap_since, by, cx);
        }
    }

    /// ACSR as it reads.
    pub(crate) fn bits(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.acd, ACD)
            | bit(self.acbg, ACBG)
            | bit(self.aco, ACO)
            | bit(self.aci, ACI)
            | bit(self.acie, ACIE)
            | bit(self.bit2, ACIC)
            | self.acis
    }

    /// Write ACSR.
    pub(crate) fn write(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        let (acd, acis) = (value & ACD != 0, value & ACIS);
        if acis == RESERVED {
            return undefined("the analog comparator's reserved ACIS 01");
        }
        if !self.has_acme && value & ACIC != 0 && self.capture.is_none() {
            return unmodelled("the analog comparator as Timer/Counter1's input capture (ACIC)");
        }
        if self.acie && (acd != self.acd || acis != self.acis) {
            return undefined("a change of the analog comparator's ACD or ACIS with ACIE set");
        }
        if value & ACI != 0 {
            self.aci = false;
        }
        let acbg = value & ACBG != 0 && (self.bandgap.is_some() || self.has_acirs);
        if acbg && !self.acbg {
            self.acbg_since = Some(cx.time());
        }
        if !acbg {
            self.acbg_since = None;
        }
        (self.acd, self.acbg, self.acie, self.acis) = (acd, acbg, value & ACIE != 0, acis);
        self.bit2 = value & ACIC != 0;
        Ok(())
    }
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// ACSRB, which selects the inputs of a comparator with three pins, by number:
/// AIN0 to AIN2.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Acsrb(u8);

impl Acsrb {
    pub(crate) fn read(self) -> u8 {
        self.0
    }

    pub(crate) fn write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & HSEL != 0 {
            return unmodelled("the analog comparator's hysteresis (ACSRB HSEL)");
        }
        self.0 = value & (HLEV | ACM);
        Ok(())
    }

    /// The positive and the negative input (doc8197C table 14-1).
    pub(crate) fn pins(self) -> (usize, usize) {
        match self.0 & ACM {
            0b000 => (0, 1),
            0b001 => (0, 2),
            0b010 => (1, 0),
            0b011 => (1, 2),
            0b100 => (2, 0),
            _ => (2, 1),
        }
    }

    /// The positive input where the ADC's multiplexer selects the negative one,
    /// but for ACM 001, which table 14-1 leaves out.
    pub(crate) fn positive(self) -> Option<usize> {
        (self.0 & ACM != 0b001).then_some(self.pins().0)
    }
}

/// ACSR0B and ACSR1B of the ATtiny441 and 841, which select the inputs of their
/// comparators (doc8495H sections 14.1.2 and 15.1.2).
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Selection(u8);

impl Selection {
    pub(crate) fn read(self) -> u8 {
        self.0
    }

    /// Write that of the comparator `index`.
    ///
    /// Neither document says how the output drives its pin: table 10-4 has it
    /// as an analog output, which DDRx has no part in.
    // TODO: measure what ACOEn does with DDRx clear, and when the pin changes
    // against ACOn.
    pub(crate) fn write(&mut self, index: usize, value: u8) -> Result<(), PeripheralFault> {
        if value & HSEL != 0 {
            return unmodelled("the analog comparator's hysteresis (ACSRnB HSELn)");
        }
        if value & ACOE != 0 {
            return unmodelled("the analog comparator's output on its pin (ACSRnB ACOEn)");
        }
        if index == 0 && (value & ACPMUX != 0 || value & ACNMUX > ACNMUX_ADC) {
            return undefined(
                "a reserved input of the analog comparator (ACSR0B or ACSRB ACNMUX, ACPMUX1:0)",
            );
        }
        self.0 = value & (HLEV | if index == 0 { ACNMUX } else { ACME1 });
        Ok(())
    }

    /// Write ACSRB of the ATtiny828, which is ACSR0B without ACOE0, whose bit
    /// reads as zero (doc8371A section 14.1.2).
    pub(crate) fn single_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        self.write(0, value & !ACOE)
    }

    /// Write ACSRB of the ATtiny1634, the ATtiny20 or the ATtiny40, whose ACME
    /// is where ACSR1B has ACME1 (doc8303H section 18.2.2, doc8235F and
    /// doc8263B section 14.2.2).
    pub(crate) fn acme_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & HSEL != 0 {
            return unmodelled("the analog comparator's hysteresis (ACSRB HSEL)");
        }
        if value & QTOUCH != 0 {
            return unmodelled(
                "the hardware for capacitive touch sensing (ACSRB ACLP, ACCE, ACIRS1:0)",
            );
        }
        self.0 = value & (HLEV | ACME1);
        Ok(())
    }

    /// ACME of that ACSRB.
    pub(crate) fn acme(self) -> bool {
        self.0 & ACME1 != 0
    }

    /// Whether the ADC's multiplexer has the negative input of the comparator
    /// `index`, with the ADC enabled if `aden`. Table 14-4 has it so for the
    /// first whatever ADEN is, and table 15-5 for the second only with ADEN
    /// clear.
    pub(crate) fn is_multiplexed(self, index: usize, aden: bool) -> bool {
        if index == 0 { self.0 & ACNMUX == ACNMUX_ADC } else { self.0 & ACME1 != 0 && !aden }
    }
}

/// The registers of a peripheral with one comparator or more, by their index.
pub(crate) trait Compares: Registers {
    fn comparator(&mut self, index: usize) -> &mut Comparator;

    /// The inputs that the registers select.
    fn inputs(&self, index: usize) -> Inputs;

    /// Whether ACI of the comparator `index` triggers the ADC.
    fn triggers_adc(&self, _: usize) -> bool {
        false
    }
}

/// Compare with the comparator `index`, and again when an input, the settings
/// or ACO's synchroniser changes something.
pub(crate) async fn behaviour<R: Compares>(cx: &Cx<R>, index: usize) {
    loop {
        let (wake, net) = cx.access(|regs, bus| {
            let (inputs, triggers) = (regs.inputs(index), regs.triggers_adc(index));
            let comparator = regs.comparator(index);
            let wake = comparator.compare(inputs, triggers, bus);
            comparator.drive(bus);
            (wake, comparator.aimed.map(|aim| aim.net))
        });
        let waits = [Some(cx.written()), net.map(|net| cx.changed(net)), wake.map(|c| cx.until(c))];
        first(waits.into_iter().flatten()).await;
    }
}

/// The registers of a comparator that does not share the ADC's multiplexer.
#[derive(Clone, Debug)]
pub struct Regs {
    layout: Layout,
    comparator: Comparator,
    ain0: NetId,
    /// The nets of AIN1 on, which ACMUX selects from.
    negatives: Vec<NetId>,
    cmux: u8,
    didr1: Didr,
}

pub type Ac = Async<Regs>;

/// The comparator with its registers where a device has them.
///
/// Its interrupt is at `vector`, and it compares the first of `inputs`, AIN0,
/// with one of the others, AIN1 on, as `parameters` have it. Timer/Counter1
/// captures it through `capture`, where it can. DIDR1 disables `didr1`. On the
/// ATtiny2313A, which AIN1 alone and a bandgap reference tell, it is not known
/// what an interrupt on such a pin sees (doc8246B section 17.1.2 and table
/// 10-7).
pub fn placed(
    layout: Layout,
    vector: u32,
    wires: Wires,
    inputs: &[NetId],
    didr1: didr::Bits,
    parameters: Parameters,
    capture: Option<Capture>,
) -> Ac {
    let Parameters { bandgap, delay } = parameters;
    let comparator = Comparator::new(vector, wires, bandgap, delay).with_capture(capture);
    let (ain0, negatives) = (inputs[0], inputs[1..].to_vec());
    let regs = Regs { layout, comparator, ain0, negatives, cmux: 0, didr1: Didr::new(didr1) };
    Async::new(regs, async |cx: Cx<Regs>| {
        cx.access(|regs, bus| {
            if regs.comparator.bandgap.is_none() {
                didr::external_interrupts_keep(bus);
            } else if regs.negatives.len() == 1 {
                didr::interrupts_undecided(bus);
            }
            regs.didr1.start(bus);
        });
        behaviour(&cx, 0).await;
    })
}

impl Compares for Regs {
    fn comparator(&mut self, _: usize) -> &mut Comparator {
        &mut self.comparator
    }

    fn inputs(&self, _: usize) -> Inputs {
        let negative = Negative::Net(self.negatives[usize::from(self.cmux)]);
        Inputs { positive: self.ain0, negative }
    }
}

impl Regs {
    /// Select the negative input (Atmel-7799E table 22-2).
    fn acmux_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        if value & !CMUX != 0 {
            return undefined("the reserved bits of ACMUX");
        }
        if usize::from(value) >= self.negatives.len() {
            return undefined("a reserved input of the analog comparator (CMUX2:0)");
        }
        self.cmux = value;
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(match self.layout.model(addr as u16) {
            ACSR => self.comparator.read(self.inputs(0), self.comparator.acbg_since, cx),
            ACMUX => self.cmux,
            DIDR1 => self.didr1.read(),
            addr => unreachable!("not a comparator register: {addr:#x}"),
        }))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = value as u8;
        match self.layout.model(addr as u16) {
            ACSR => {
                let written = self.comparator.write(value, cx);
                self.comparator.drive(cx);
                written
            }
            ACMUX => self.acmux_write(value),
            DIDR1 => self.didr1.write(value, cx),
            addr => unreachable!("not a comparator register: {addr:#x}"),
        }
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        self.comparator.interrupts()
    }

    /// Entering the handler clears ACI (Atmel-7799E section 22.2.1).
    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        self.comparator.acknowledge(vector)
    }
}

#[cfg(test)]
mod tests;
