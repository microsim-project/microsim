//! The wake-up events WKUP1 to WKUP8 of the STM32U5: RM0456 rev 7 sections 10.3
//! and 10.10.6 to 10.10.19.
//!
//! PWR_WUCR3's WUSELx selects one of three pins for each event, or an internal
//! source (table 97), and PWR_WUCR2's WUPPx the polarity. Both "must be
//! configured when WUPENx = 0". PWR_WUCR1's WUPENx enables it, and PWR_WUSR has
//! its flag, WUFx, whatever mode the chip is in. PWR_WUSCR clears the flag, and
//! so does clearing WUPENx.
//!
//! The model takes "Detection on high level (rising edge)" as on the STM32G071,
//! which was measured: a pin that is at its active level as it is enabled sets
//! its flag at once, and one that stays there does not set it again. A pin is
//! read by its thresholds whatever its GPIO is set to.
// TODO: measure on hardware: both on the STM32U545.
//!
//! The flags of WKUP7 and WKUP8 with WUSELx at 3 are the interrupt requests of
//! the RTC and of the TAMP: each stays set until "all internal wake-up source
//! are cleared" (section 10.10.18).
//!
//! Refused are the early interrupt of the IWDG, which is WKUP5's internal
//! source, WKUP6's, which are the secure interrupts of the RTC, a polarity for
//! an internal source, and a pin that the package does not have.

use std::collections::BTreeMap;
use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::{Level, NetId};

use super::refused;
use crate::pwr::wake_up::WakeUpPins;
use crate::pwr::{RTC_WAKES, TAMP_WAKES};
use crate::{Context, Description, InternalWakeUps, Pin};

/// The bits of WUPENx, WUPPx, WUFx and CWUFx.
const WKUP: u32 = 0xFF;
/// WUSELx of every event.
const WUSEL: u32 = 0xFFFF;
/// WUSELx of an internal source.
const INTERNAL: u32 = 0b11;

/// The bits of WKUP5 to WKUP8, which have internal sources.
const WKUP5: u32 = 4;
const WKUP6: u32 = 5;
const WKUP7: u32 = 6;
const WKUP8: u32 = 7;

/// The numbers of PWR's waits for the pins' nets, from the first on, and for
/// the internal sources.
const FIRST_PIN_WAIT: u64 = 1;
const LINE_WAIT: u64 = FIRST_PIN_WAIT + 8;

/// The wake-up events.
pub struct WakeUp {
    pins: WakeUpPins,
    /// The pins by event, 0 for WKUP1, and WUSELx, for those that the package
    /// has.
    sources: BTreeMap<(u32, u32), Pin>,
    /// The nets of the RTC's and the TAMP's interrupt requests, and the bits of
    /// their events.
    lines: [(u32, NetId); 2],
    /// PWR_WUCR1 to PWR_WUCR3.
    pub enabled: u32,
    pub low: u32,
    pub selected: u32,
    /// WUFx of the pins.
    flags: u32,
}

impl WakeUp {
    pub fn new(chip: &Description, cx: &mut Context) -> WakeUp {
        let input = |pad: &String| {
            let mut name = pad.strip_prefix('P')?.chars();
            let inputs = cx.shared.inputs.get(&name.next()?)?;
            inputs.pads.get(name.as_str().parse::<usize>().ok()?).copied()
        };
        let sources = chip.wake_up_sources.iter().filter_map(|(&(number, source), pad)| {
            let pad = pad.as_ref()?;
            let pin = input(pad);
            let pin = pin.unwrap_or_else(|| panic!("no port before PWR has the pin {pad}"));
            Some(((number - 1, source), pin))
        });
        let sources = sources.collect();
        WakeUp {
            pins: WakeUpPins::new((0..8).map(|bit| (bit, None))),
            sources,
            lines: [(WKUP7, cx.signal(RTC_WAKES)), (WKUP8, cx.signal(TAMP_WAKES))],
            enabled: 0,
            low: 0,
            selected: 0,
            flags: 0,
        }
    }

    /// WUSELx of the event `bit`.
    fn selection(&self, bit: u32) -> u32 {
        self.selected >> (2 * bit) & INTERNAL
    }

    /// Take a new PWR_WUCR1.
    pub fn enabled_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !WKUP != 0 {
            return refused("setting a reserved bit of PWR_WUCR1");
        }
        let starts = (0..8).filter(|bit| (value & !self.enabled) >> bit & 1 != 0);
        let mut carriers = Vec::new();
        for bit in starts {
            let source = self.selection(bit);
            let pin = self.sources.get(&(bit, source)).copied();
            match (source, bit) {
                (INTERNAL, WKUP5) => {
                    return refused("the IWDG's early interrupt as a wake-up source (WUSEL5)");
                }
                (INTERNAL, WKUP6) => {
                    return refused("the RTC's secure interrupts as a wake-up source (WUSEL6)");
                }
                (INTERNAL, WKUP7 | WKUP8) if self.low >> bit & 1 != 0 => {
                    return refused("a low polarity for an internal wake-up source (PWR_WUCR2)");
                }
                (INTERNAL, WKUP7 | WKUP8) => {}
                (INTERNAL, _) => return refused("a reserved wake-up source (PWR_WUCR3)"),
                _ if pin.is_none() => {
                    return refused("a wake-up pin that the package does not have (PWR_WUCR3)");
                }
                _ => {}
            }
            carriers.push((bit, pin));
        }
        for (bit, pin) in carriers {
            self.pins.carrier_set(bit, pin, FIRST_PIN_WAIT, cx);
        }
        self.pins.enable(value, cx);
        self.flags |= self.pins.active(self.low) & !self.enabled;
        self.flags &= value;
        self.enabled = value;
        Ok(())
    }

    /// Take a new PWR_WUCR2.
    ///
    /// ST's `HAL_PWR_EnableWakeUpPin` writes WUSELx to it too, from bit 8 on,
    /// where its bits are reserved.
    pub fn low_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(WKUP | WUSEL << 8) != 0 {
            return refused("setting a reserved bit of PWR_WUCR2");
        }
        let value = value & WKUP;
        if (value ^ self.low) & self.enabled != 0 {
            return refused("another polarity for a wake-up event that is enabled (PWR_WUCR2)");
        }
        self.low = value;
        Ok(())
    }

    /// Take a new PWR_WUCR3.
    pub fn selected_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !WUSEL != 0 {
            return refused("setting a reserved bit of PWR_WUCR3");
        }
        let changes = value ^ self.selected;
        if (0..8).any(|bit| self.enabled >> bit & 1 != 0 && changes >> (2 * bit) & INTERNAL != 0) {
            return refused("another source for a wake-up event that is enabled (PWR_WUCR3)");
        }
        self.selected = value;
        Ok(())
    }

    /// Take a write of PWR_WUSCR.
    pub fn flags_clear(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !WKUP != 0 {
            return refused("setting a reserved bit of PWR_WUSCR");
        }
        self.flags &= !value;
        Ok(())
    }

    /// Whether WKUP7 is enabled with the RTC as its source, and WKUP8 with
    /// TAMP.
    pub fn internal(&self) -> InternalWakeUps {
        let has = |bit| self.enabled >> bit & 1 != 0 && self.selection(bit) == INTERNAL;
        InternalWakeUps { rtc: has(WKUP7), tamp: has(WKUP8) }
    }

    /// PWR_WUSR.
    pub fn status(&self, cx: &BusCx) -> u32 {
        let lines = self.lines.iter().filter(|&&(bit, net)| {
            let is_selected = self.enabled >> bit & 1 != 0 && self.selection(bit) == INTERNAL;
            is_selected && cx.nets.level(net) == Level::High
        });
        lines.fold(self.flags, |bits, (bit, _)| bits | 1 << bit)
    }

    /// Set the flags of the pins that went to their active level up to now.
    pub fn read(&mut self, cx: &mut BusCx) {
        self.flags |= self.pins.read(self.low, cx);
    }

    /// Have the chip poll PWR when a pin or an internal source changes.
    pub fn watch(&self, waker: &Waker, cx: &mut BusCx) {
        self.pins.watch(FIRST_PIN_WAIT, waker, cx);
        for (wait, (_, net)) in (LINE_WAIT..).zip(self.lines) {
            cx.wait(WaitRequest::Cancel(wait, WaitFor::Net(net)));
            cx.wait(WaitRequest::Wait(wait, WaitFor::Net(net), waker.clone()));
        }
    }

    /// Put the registers back.
    pub fn clear(&mut self) {
        (self.enabled, self.low, self.selected, self.flags) = (0, 0, 0, 0);
        self.pins.clear();
    }
}

#[cfg(test)]
mod tests;
