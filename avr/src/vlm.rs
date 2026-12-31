//! The VCC level monitor of the ATtiny4, 5, 9 and 10, DS40002060A sections
//! 9.2.2 and 9.4.2.
//!
//! It "compares the voltage level at the VCC pin against fixed trigger levels",
//! of which VLM2:0 select one. Below VLM2 and VLM3 it sets VLMF, which requests
//! the interrupt while VLMIE is set. VLMF is cleared as VCC rises above the
//! level or another one is selected. Below VLM1L and VLM1H it "generates a
//! regular Power-On Reset", which the reset logic sees to (see `power_on.rs`).
//! It hears of the level through a net that is high while the monitor compares
//! VCC with it.
//!
//! The levels, and how long the comparison takes to settle once a level is
//! selected, are the parameters of the chip's description. Until then the
//! monitor does nothing, and a read of VLMCSR with VLM2 or VLM3 is a finding.
//!
//! What the datasheet leaves open is a fault:
//!
//! - VLM2:0 of 101, 110 and 111, which are "Not allowed".
//! - A zero written to VLMF while it is set and the level stays. It clears the
//!   flag by section 9.2.2, while section 9.4.2 has the bit read-only, and
//!   neither says whether a VCC that is still too low sets it again.
//! - A second interrupt for a VLMF that has stayed set since the first. "A VLM
//!   interrupt is generated every time the VLMF flag is set" (section 9.4.2),
//!   which does not say whether one that stays set requests it again.
// TODO: measure both on an ATtiny10.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::layout::ModelledRegister;

pub const VLMCSR: u16 = 0x54;

// VLMCSR, section 9.4.2.
const VLMF: u8 = 1 << 7;
const VLMIE: u8 = 1 << 6;
const VLM: u8 = 0b111;

/// The levels of table 9-4 that reset the chip, VLM1L and VLM1H, by VLM2:0
/// from 1 on.
pub(crate) const RESETS: usize = 2;

/// The registers the model implements.
pub const REGISTERS: [ModelledRegister; 1] =
    [ModelledRegister { name: "VLMCSR", bytes: &[VLMCSR], reset: Some(0) }];

/// A trigger level.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Trigger {
    /// The comparator that reads VCC against it.
    pub input: InputId,
    /// How long the comparison takes to settle.
    pub settling: Time,
}

/// What the monitor compares, and what it tells the reset logic.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Wires {
    pub vcc: NetId,
    /// VLM1L, VLM1H, VLM2 and VLM3, by VLM2:0 from 1 on.
    pub triggers: [Trigger; 4],
    /// The drivers of the nets that are high while the monitor compares VCC
    /// with VLM1L and VLM1H.
    pub resets: [DriverId; RESETS],
}

/// VLMCSR.
#[derive(Clone, Debug)]
pub(crate) struct Regs {
    vector: u32,
    wires: Wires,
    flag: bool,
    /// Whether the interrupt was taken since VLMF was set or VLMIE clear.
    taken: bool,
    /// Whether it was taken again.
    retaken: bool,
    enabled: bool,
    /// VLM2:0.
    level: u8,
    /// When the level was selected.
    since: Time,
}

pub(crate) type Vlm = Async<Regs>;

/// The monitor, with its interrupt at `vector`.
pub(crate) fn placed(vector: u32, wires: Wires) -> Vlm {
    let regs = Regs {
        vector,
        wires,
        flag: false,
        taken: false,
        retaken: false,
        enabled: false,
        level: 0,
        since: Time::ZERO,
    };
    Async::new(regs, behaviour)
}

/// Compare VCC with the level, once that has settled, and again as either
/// changes.
async fn behaviour(cx: Cx<Regs>) {
    let vcc = cx.regs(|regs| regs.wires.vcc);
    loop {
        let (written, changed) = (cx.written(), cx.changed(vcc));
        let settled = cx.access(Regs::compare);
        first(
            [Some(written), Some(changed), settled.map(|edge| cx.until(edge))]
                .into_iter()
                .flatten(),
        )
        .await;
    }
}

impl Regs {
    /// The selected level, unless the monitor is off, and whether it resets the
    /// chip.
    fn trigger(&self) -> Option<(Trigger, bool)> {
        let index = usize::from(self.level).checked_sub(1)?;
        Some((self.wires.triggers[index], index < RESETS))
    }

    /// Whether the comparison has yet to settle.
    fn is_settling(&self, cx: &BusCx) -> bool {
        self.trigger().is_some_and(|(trigger, _)| cx.time() < self.since + trigger.settling)
    }

    /// Set or clear VLMF, or have the reset logic compare. Returns the edge at
    /// which the comparison has settled, if it has not yet.
    fn compare(&mut self, cx: &mut BusCx) -> Option<u64> {
        if self.retaken {
            let what = "a second interrupt of the VCC level monitor for a VLMF that stays set";
            cx.fault(PeripheralFault::Undefined { what });
        }
        let (trigger, resets) = self.trigger()?;
        if self.is_settling(cx) {
            return Some(cx.clock.edge_at_or_after(self.since + trigger.settling));
        }
        let level = cx.nets.reading(trigger.input);
        if !matches!(level, Level::High | Level::Low) {
            let what = "the VCC level monitor with no voltage known for VCC";
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        if resets {
            cx.drive(self.wires.resets[usize::from(self.level) - 1], Drive::High);
        } else {
            self.flag_set(level == Level::Low);
        }
        None
    }

    fn flag_set(&mut self, flag: bool) {
        self.flag = flag;
        self.taken &= flag;
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, _: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        if self.is_settling(cx) && usize::from(self.level) > RESETS {
            let (kind, time) = (FindingKind::SetupTime, cx.time());
            let by = "VLMCSR's VLMF before the VCC level monitor has settled";
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        Ok(u32::from(bit(self.flag, VLMF) | bit(self.enabled, VLMIE) | self.level))
    }

    fn write(
        &mut self,
        _: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = value as u8;
        let level = value & VLM;
        if usize::from(level) > self.wires.triggers.len() {
            let what = "a trigger level of the VCC level monitor that is not allowed (VLM2:0)";
            return Err(PeripheralFault::Undefined { what });
        }
        if level != self.level {
            (self.level, self.since) = (level, cx.time());
            self.flag_set(false);
            for driver in self.wires.resets {
                cx.drive(driver, Drive::Low);
            }
        } else if self.flag && value & VLMF == 0 {
            let what = "a zero written to VLMF with VCC still below the level";
            return Err(PeripheralFault::Undefined { what });
        }
        self.enabled = value & VLMIE != 0;
        self.taken &= self.enabled;
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.flag && self.enabled) << self.vector
    }

    /// Entering the handler does not clear VLMF, as nothing says that it does.
    fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
        let ours = vector == self.vector;
        if ours {
            // The function faults, as a fault here is not named after this.
            self.retaken = std::mem::replace(&mut self.taken, true);
        }
        ours
    }
}
