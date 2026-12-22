//! The analog comparator of DS40002211A chapter 25 and Atmel-7799E chapter 22.
//!
//! It compares AIN0, or the bandgap reference with ACBG, against a negative
//! input. On the ATmega640 family that is AIN1, or with ACME and ADEN clear a
//! pin of the ADC's multiplexer (table 25-1), so that there the comparator is
//! part of [the ADC's model](crate::adc). The ATmega16U2 has no ADC. Its
//! comparator is [`Regs`], a peripheral of its own, whose ACMUX selects AIN1 to
//! AIN6 (Atmel-7799E table 22-2). The sections below are DS40002211A's, and
//! Atmel-7799E's section 22.2.1 says the same of ACSR.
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
//! the brown-out detector keeping it on, is a finding (section 12.3.1, and
//! Atmel-7799E section 10.3.1).
//!
//! Not modelled, and a fault: the comparator as Timer/Counter1's input capture
//! (ACIC), and disabling the digital inputs of the comparator's pins (DIDR1).
//! What section 25.2.2 warns can raise an interrupt is a fault too: a change of
//! ACD or ACIS while ACIE is set. A write that sets ACIE changes them before it
//! is. The reserved ACIS 01 and the reserved bits and inputs of ACMUX fault as
//! well.
//!
//! The tests of what the ADC's comparator shares with [`Regs`] are with the
//! ADC's.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{InputId, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::layout::{Layout, ModelledRegister};

pub const ACSR: u16 = 0x50;
pub const ACMUX: u16 = 0x7D;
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

/// ACMUX's CMUX2:0 (Atmel-7799E section 22.2.2).
const CMUX: u8 = 0b111;

const ACSR_REGISTER: ModelledRegister =
    ModelledRegister { name: "ACSR", bytes: &[ACSR], reset: None };
const DIDR1_REGISTER: ModelledRegister =
    ModelledRegister { name: "DIDR1", bytes: &[DIDR1], reset: Some(0) };

/// The registers of a comparator that shares the ADC's multiplexer. ACO has no
/// value after reset, so ACSR's reset is not checked.
pub const WITH_ADC: [ModelledRegister; 2] = [ACSR_REGISTER, DIDR1_REGISTER];

/// The registers of a comparator with a multiplexer of its own.
pub const REGISTERS: [ModelledRegister; 3] = [
    ACSR_REGISTER,
    ModelledRegister { name: "ACMUX", bytes: &[ACMUX], reset: Some(0) },
    DIDR1_REGISTER,
];

/// What reads the inputs, in findings.
const BY: &str = "the analog comparator";

/// The nets of a comparator, but for its negative input.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    pub ain0: NetId,
    /// The crossing that `Nets::add_movable_crossing` registered for it.
    pub crossing: InputId,
    pub gnd: NetId,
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
    bandgap: Bandgap,
    acd: bool,
    acbg: bool,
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
    /// The edge at which ACO takes a comparison.
    syncing: Option<(u64, bool)>,
    aco: bool,
    /// Whether ACO has taken the comparison since the reset.
    started: bool,
}

impl Comparator {
    /// The comparator as reset, with its interrupt at `vector`.
    pub(crate) fn new(vector: u32, wires: Wires, bandgap: Bandgap) -> Self {
        Comparator {
            vector,
            wires,
            bandgap,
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

    /// What the registers have the comparator compare with `negative`, or
    /// `None` with ACD.
    fn aim(&self, negative: NetId) -> Option<Aim> {
        if self.acd {
            return None;
        }
        Some(if self.acbg {
            let (against, volts) = (self.wires.gnd, self.bandgap.volts);
            Aim { net: negative, against, volts, inverted: true }
        } else {
            Aim { net: self.wires.ain0, against: negative, volts: 0.0, inverted: false }
        })
    }

    /// Catch up: take a due comparison to ACO, aim the crossing as the
    /// registers say, and see whether the comparison has changed. Returns the
    /// edge at which ACO takes it, if it is still to come.
    fn compare(&mut self, negative: NetId, cx: &mut BusCx) -> Option<u64> {
        if let Some((edge, level)) = self.syncing
            && edge <= cx.cycle
        {
            self.syncing = None;
            self.take(level);
        }
        let aim = self.aim(negative);
        let gnd = self.wires.gnd;
        let target = aim.unwrap_or(Aim { net: gnd, against: gnd, volts: 1.0, inverted: false });
        let moved = self.aimed != Some(target);
        if moved {
            self.aimed = Some(target);
            let volts = Voltage::from_mv((target.volts * 1000.0).round() as i64);
            cx.aim_crossing(self.wires.crossing, target.net, target.against, volts);
        }
        let Some(aim) = aim else {
            // Switched off: ACO is 0 without an event, and takes the comparison
            // again without one when it is switched on.
            (self.started, self.syncing, self.aco) = (false, None, false);
            return None;
        };
        let compared = self.comparison(aim, cx);
        if !self.started {
            (self.started, self.compared, self.aco) = (true, compared, compared);
            return None;
        }
        if compared != self.compared {
            self.compared = compared;
            let crossing = self.wires.crossing;
            let since =
                if moved { cx.time() } else { cx.nets.reading_stretch_at(crossing, cx.time()).0 };
            let edge = cx.clock.edge_at_or_after(since) + 1;
            self.syncing = (compared != self.aco).then_some((edge, compared));
            if edge <= cx.cycle {
                self.syncing = None;
                self.take(compared);
            }
        }
        self.syncing.map(|(edge, _)| edge)
    }

    /// Whether `aim` is high now. An input whose voltage nobody knows is a
    /// finding, once until it is known again, but not a floating pin that
    /// nothing else is on.
    fn comparison(&mut self, aim: Aim, cx: &mut BusCx) -> bool {
        let level = cx.nets.crossing(aim.net, aim.against, aim.volts);
        let clear = matches!(level, Level::High | Level::Low);
        let was_clear = std::mem::replace(&mut self.clear, clear);
        match level {
            Level::High => return !aim.inverted,
            Level::Low => return aim.inverted,
            _ => {}
        }
        if was_clear {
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
        false
    }

    /// Read ACSR, with the bandgap reference on since `bandgap_since`.
    pub(crate) fn read(&self, bandgap_since: Option<Time>, cx: &mut BusCx) -> u8 {
        if self.acbg && !self.acd {
            let by = "the analog comparator's ACO with the bandgap within tBG";
            self.bandgap.check(bandgap_since, by, cx);
        }
        self.bits()
    }

    /// ACSR as it reads.
    pub(crate) fn bits(&self) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        bit(self.acd, ACD)
            | bit(self.acbg, ACBG)
            | bit(self.aco, ACO)
            | bit(self.aci, ACI)
            | bit(self.acie, ACIE)
            | self.acis
    }

    /// Write ACSR.
    pub(crate) fn write(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        let (acd, acis) = (value & ACD != 0, value & ACIS);
        if acis == RESERVED {
            return undefined("the analog comparator's reserved ACIS 01");
        }
        if value & ACIC != 0 {
            return unmodelled("the analog comparator as Timer/Counter1's input capture (ACIC)");
        }
        if self.acie && (acd != self.acd || acis != self.acis) {
            return undefined("a change of the analog comparator's ACD or ACIS with ACIE set");
        }
        if value & ACI != 0 {
            self.aci = false;
        }
        let acbg = value & ACBG != 0;
        if acbg && !self.acbg {
            self.acbg_since = Some(cx.time());
        }
        if !acbg {
            self.acbg_since = None;
        }
        (self.acd, self.acbg, self.acie, self.acis) = (acd, acbg, value & ACIE != 0, acis);
        Ok(())
    }
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The registers of a peripheral with a comparator.
pub(crate) trait Compares: Registers {
    fn comparator(&mut self) -> &mut Comparator;

    /// The net of the negative input that the registers select.
    fn negative(&self) -> NetId;
}

/// Compare, and again when an input, the settings or ACO's synchroniser
/// changes something.
pub(crate) async fn behaviour<R: Compares>(cx: &Cx<R>) {
    loop {
        let (wake, net) = cx.access(|regs, bus| {
            let negative = regs.negative();
            let comparator = regs.comparator();
            (comparator.compare(negative, bus), comparator.aimed.map(|aim| aim.net))
        });
        let waits = [Some(cx.written()), net.map(|net| cx.changed(net)), wake.map(|c| cx.until(c))];
        first(waits.into_iter().flatten()).await;
    }
}

/// The registers of a comparator with a multiplexer of its own.
#[derive(Clone, Debug)]
pub struct Regs {
    layout: Layout,
    comparator: Comparator,
    /// The nets of AIN1 to AIN6.
    negatives: [NetId; 6],
    cmux: u8,
}

pub type Ac = Async<Regs>;

/// The comparator with its registers where a device has them and its
/// interrupt at `vector`, comparing `wires` with one of `negatives`, AIN1 to
/// AIN6, and with `bandgap` for the positive input.
pub fn placed(
    layout: Layout,
    vector: u32,
    wires: Wires,
    negatives: [NetId; 6],
    bandgap: Bandgap,
) -> Ac {
    let comparator = Comparator::new(vector, wires, bandgap);
    let regs = Regs { layout, comparator, negatives, cmux: 0 };
    Async::new(regs, async |cx: Cx<Regs>| behaviour(&cx).await)
}

impl Compares for Regs {
    fn comparator(&mut self) -> &mut Comparator {
        &mut self.comparator
    }

    fn negative(&self) -> NetId {
        self.negatives[usize::from(self.cmux)]
    }
}

impl Regs {
    /// Select the negative input (Atmel-7799E table 22-2).
    fn write_acmux(&mut self, value: u8) -> Result<(), PeripheralFault> {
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
            ACSR => self.comparator.read(self.comparator.acbg_since, cx),
            ACMUX => self.cmux,
            DIDR1 => 0,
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
            ACSR => self.comparator.write(value, cx),
            ACMUX => self.write_acmux(value),
            DIDR1 if value != 0 => {
                unmodelled("disabling the digital inputs of AIN0 to AIN6 (DIDR1)")
            }
            DIDR1 => Ok(()),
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
