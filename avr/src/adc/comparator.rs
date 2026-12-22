//! The analog comparator of DS40002211A chapter 25.
//!
//! It compares AIN0, or the bandgap reference with ACBG, against AIN1, or with
//! ACME and ADEN clear a pin of the ADC's multiplexer (table 25-1).
//!
//! The comparison is high while the positive input is above the negative one.
//! A synchroniser takes it to ACO, which "introduces a delay of 1 - 2 clock
//! cycles" (section 25.2.2): ACO follows a change at the second edge of the
//! chip's clock at or after it. A change that the comparison takes back before
//! then does not reach ACO. ACI is set as ACO changes as ACIS selects: either
//! way, falling or rising (table 25-2). The interrupt is requested while ACI
//! and ACIE are set, and entering its handler clears ACI.
// TODO: measure on hardware how many cycles after a change of the inputs ACO
// and ACI follow it.
//!
//! An input whose voltage nobody knows is a finding, and the comparison low. A
//! floating pin that nothing else is on is not, as with the ports: firmware
//! that reads ACSR for its other bits sees ACO, whatever it is. ACD switches
//! the comparator off. ACO is then 0, and takes the comparison again when ACD
//! is cleared, neither of them setting ACI.
// TODO: measure on hardware what ACO reads with ACD set, and whether setting
// or clearing ACD sets ACI.
//!
//! The bandgap reference is VBG, the parameter of the chip's description. ACBG
//! switches it on, and reading ACO within tBG of that, with neither the ADC nor
//! the brown-out detector keeping it on, is a finding (section 12.3.1).
//!
//! Not modelled, and a fault: the comparator as Timer/Counter1's input capture
//! (ACIC), and disabling the digital inputs of AIN0 and AIN1 (DIDR1). What
//! section 25.2.2 warns can raise an interrupt is a fault too: a change of ACD
//! or ACIS while ACIE is set. A write that sets ACIE changes them before it is.
//! The reserved ACIS 01 faults as well.
//!
//! The tests are with the ADC's.

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};

use super::{Regs, undefined, unmodelled};
use crate::layout::ModelledRegister;

pub const ACSR: u16 = 0x50;
pub const DIDR1: u16 = 0x7F;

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

/// The registers the comparator has. ACO has no value after reset, so ACSR's
/// reset is not checked.
pub const REGISTERS: [ModelledRegister; 2] = [
    ModelledRegister { name: "ACSR", bytes: &[ACSR], reset: None },
    ModelledRegister { name: "DIDR1", bytes: &[DIDR1], reset: Some(0) },
];

/// What reads the inputs, in findings.
const BY: &str = "the analog comparator";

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
    acd: bool,
    acbg: bool,
    aci: bool,
    acie: bool,
    acis: u8,
    /// When ACBG was set, while it is.
    pub(super) acbg_since: Option<Time>,
    /// What the crossing reads.
    aimed: Option<Aim>,
    /// The comparison when last looked at, and whether the inputs had known
    /// voltages then.
    compared: bool,
    clear: bool,
    /// The edge at which ACO takes a comparison.
    syncing: Option<(u64, bool)>,
    aco: bool,
    /// Whether ACO has taken the comparison since the reset.
    started: bool,
}

impl Comparator {
    /// The comparator as reset, with its interrupt at `vector`.
    pub(super) fn new(vector: u32) -> Self {
        Comparator {
            vector,
            acd: false,
            acbg: false,
            aci: false,
            acie: false,
            acis: TOGGLE,
            acbg_since: None,
            aimed: None,
            compared: false,
            clear: true,
            syncing: None,
            aco: false,
            started: false,
        }
    }

    pub(super) fn interrupts(&self) -> u64 {
        u64::from(self.aci && self.acie) << self.vector
    }

    /// Entering the handler of `vector` clears ACI, if it is the comparator's.
    pub(super) fn acknowledge(&mut self, vector: u32) -> bool {
        let ours = vector == self.vector;
        if ours {
            self.aci = false;
        }
        ours
    }

    /// ACO takes the comparison `level`, which may set ACI.
    fn take(&mut self, level: bool) {
        let changed = std::mem::replace(&mut self.aco, level) != level;
        let event = match self.acis {
            TOGGLE => true,
            FALLING => !level,
            _ => level,
        };
        if changed && event {
            self.aci = true;
        }
    }
}

/// Compare, and again when an input, the settings or ACO's synchroniser
/// changes something.
pub(super) async fn behaviour(cx: &Cx<Regs>) {
    loop {
        let wake = match cx.access(Regs::compare) {
            Ok(wake) => wake,
            Err(fault) => return cx.fault(fault),
        };
        let net = cx.regs(|regs| regs.comparator.aimed.map(|aim| aim.net));
        let waits = [Some(cx.written()), net.map(|net| cx.changed(net)), wake.map(|c| cx.until(c))];
        first(waits.into_iter().flatten()).await;
    }
}

impl Regs {
    /// What the registers have the comparator compare, or `None` with ACD.
    fn aim(&self) -> Option<Aim> {
        let comparator = &self.comparator;
        if comparator.acd {
            return None;
        }
        let negative = if self.acme && !self.aden {
            let pin = u8::from(self.mux5) << 3 | self.admux & 0b111;
            self.wires.inputs[usize::from(pin)]
        } else {
            self.wires.ain[1]
        };
        Some(if comparator.acbg {
            let (against, volts) = (self.wires.rails.gnd, self.references.vbg);
            Aim { net: negative, against, volts, inverted: true }
        } else {
            Aim { net: self.wires.ain[0], against: negative, volts: 0.0, inverted: false }
        })
    }

    /// Catch up: take a due comparison to ACO, aim the crossing as the
    /// registers say, and see whether the comparison has changed. Returns the
    /// edge at which ACO takes it, if it is still to come.
    fn compare(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        if let Some((edge, level)) = self.comparator.syncing
            && edge <= cx.cycle
        {
            self.comparator.syncing = None;
            self.comparator.take(level);
        }
        let aim = self.aim();
        let gnd = self.wires.rails.gnd;
        let target = aim.unwrap_or(Aim { net: gnd, against: gnd, volts: 1.0, inverted: false });
        let moved = self.comparator.aimed != Some(target);
        if moved {
            self.comparator.aimed = Some(target);
            let volts = Voltage::from_mv((target.volts * 1000.0).round() as i64);
            cx.aim_crossing(self.wires.crossing, target.net, target.against, volts);
        }
        let comparator = &mut self.comparator;
        let Some(aim) = aim else {
            // Switched off: ACO is 0 without an event, and takes the comparison
            // again without one when it is switched on.
            (comparator.started, comparator.syncing, comparator.aco) = (false, None, false);
            return Ok(None);
        };
        let compared = self.comparison(aim, cx);
        let comparator = &mut self.comparator;
        if !comparator.started {
            (comparator.started, comparator.compared, comparator.aco) = (true, compared, compared);
            return Ok(None);
        }
        if compared != comparator.compared {
            comparator.compared = compared;
            let crossing = self.wires.crossing;
            let since =
                if moved { cx.time() } else { cx.nets.reading_stretch_at(crossing, cx.time()).0 };
            let edge = cx.clock.edge_at_or_after(since) + 1;
            comparator.syncing = (compared != comparator.aco).then_some((edge, compared));
            if edge <= cx.cycle {
                comparator.syncing = None;
                comparator.take(compared);
            }
        }
        Ok(comparator.syncing.map(|(edge, _)| edge))
    }

    /// Whether `aim` is high now. An input whose voltage nobody knows is a
    /// finding, once until it is known again, but not a floating pin that
    /// nothing else is on.
    fn comparison(&mut self, aim: Aim, cx: &mut BusCx) -> bool {
        let level = cx.nets.crossing(aim.net, aim.against, aim.volts);
        let clear = matches!(level, Level::High | Level::Low);
        let was_clear = std::mem::replace(&mut self.comparator.clear, clear);
        match level {
            Level::High => return !aim.inverted,
            Level::Low => return aim.inverted,
            _ => {}
        }
        if was_clear {
            let gnd = self.wires.rails.gnd;
            let unknown = [aim.net, aim.against].into_iter().filter(|&net| net != gnd);
            for net in unknown.filter(|&net| cx.nets.voltage(net, gnd).is_none()) {
                match cx.nets.level(net) {
                    Level::Floating if !cx.nets.is_shared(net) => {}
                    Level::Floating => cx.report(Finding::floating_input(net, cx.time(), BY)),
                    _ => cx.report(Finding::unknown_input(net, cx.time(), BY)),
                }
            }
        }
        false
    }

    pub(super) fn read_acsr(&self, cx: &mut BusCx) -> u8 {
        let comparator = &self.comparator;
        if comparator.acbg && !comparator.acd {
            self.check_bandgap("the analog comparator's ACO with the bandgap within tBG", cx);
        }
        self.read_acsr_bits()
    }

    /// ACSR as it reads.
    pub(super) fn read_acsr_bits(&self) -> u8 {
        let comparator = &self.comparator;
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(comparator.acd, ACD)
            | bit(comparator.acbg, ACBG)
            | bit(comparator.aco, ACO)
            | bit(comparator.aci, ACI)
            | bit(comparator.acie, ACIE)
            | comparator.acis
    }

    pub(super) fn write_acsr(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        let comparator = &mut self.comparator;
        let (acd, acis) = (value & ACD != 0, value & ACIS);
        if acis == RESERVED {
            return undefined("the analog comparator's reserved ACIS 01");
        }
        if value & ACIC != 0 {
            return unmodelled("the analog comparator as Timer/Counter1's input capture (ACIC)");
        }
        if comparator.acie && (acd != comparator.acd || acis != comparator.acis) {
            return undefined("a change of the analog comparator's ACD or ACIS with ACIE set");
        }
        if value & ACI != 0 {
            comparator.aci = false;
        }
        let acbg = value & ACBG != 0;
        if acbg && !comparator.acbg {
            comparator.acbg_since = Some(cx.time());
        }
        if !acbg {
            comparator.acbg_since = None;
        }
        (comparator.acd, comparator.acbg, comparator.acie, comparator.acis) =
            (acd, acbg, value & ACIE != 0, acis);
        Ok(())
    }
}
