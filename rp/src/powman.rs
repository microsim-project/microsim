//! The RP2350's power manager: RP2350 datasheet section 6.4.
//!
//! What the boot ROM reads and writes as it starts has a model: the cause of
//! the last chip-level reset in CHIP_RESET, the scratch registers and the boot
//! vector, which hold over a reset by the watchdog, and BOOTDIS. Every power
//! domain is on, and stays so.
//!
//! A write to a register up to offset 0xAC needs a password in its top half,
//! at the aliases for atomic access too. One without is ignored, and sets
//! BADPASSWD.
//!
//! Not modelled, and faults: the regulator's and the brownout detector's
//! settings, any change of the power state and what wakes the chip from one,
//! the always-on timer, the interrupts, and the chip-level resets that WDSEL
//! has the watchdog do.

use microsim_core::peripheral::{BusCx, Reset};

use crate::bus::{Block, Modelled, Refused};

const BADPASSWD: u32 = 0x00;
const CHIP_RESET: u32 = 0x2C;
const WDSEL: u32 = 0x30;
const STATE: u32 = 0x38;
const TIMER: u32 = 0x88;
const PWRUP0: u32 = 0x8C;
const PWRUP3: u32 = 0x98;
const BOOTDIS: u32 = 0xA8;
/// "All registers with address offsets up to and including 0x000000ac are
/// password protected."
const PROTECTED: u32 = 0xAC;
/// SCRATCH0 to SCRATCH7, and BOOT0 to BOOT3 after them.
const SCRATCH0: u32 = 0xB0;
const BOOT3: u32 = 0xDC;

const PASSWORD: u32 = 0x5AFE;

/// Of CHIP_RESET (table 521).
const HAD_WATCHDOG_RESET_PSM: u32 = 1 << 28;
const HAD_RUN_LOW: u32 = 1 << 18;
const HAD_POR: u32 = 1 << 16;
const RESCUE_FLAG: u32 = 1 << 4;
const DOUBLE_TAP: u32 = 1 << 0;

/// Of STATE (table 524): PWRUP_WHILE_WAITING and REQ_IGNORED, which nothing
/// sets here, and REQ. Its coding is "0 = powered up".
const STATE_FLAGS: u32 = 0b11 << 8;
const REQ: u32 = 0xF << 4;

/// Of TIMER (table 544).
const ALARM: u32 = 1 << 6;
const PWRUP_ON_ALARM: u32 = 1 << 5;

/// Of PWRUP0 to PWRUP3 (tables 545 to 548).
const PWRUP_STATUS: u32 = 1 << 9;
const PWRUP_ENABLE: u32 = 1 << 6;
const PWRUP_BITS: u32 = 0x1FF;
const PWRUP_RESET: u32 = 0x3F;

/// Of BOOTDIS (table 552).
const NOW: u32 = 1 << 0;
const NEXT: u32 = 1 << 1;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "BADPASSWD", offset: BADPASSWD, reset: Some(0) },
    // It says which reset was the last.
    Modelled { name: "CHIP_RESET", offset: CHIP_RESET, reset: None },
    Modelled { name: "WDSEL", offset: WDSEL, reset: Some(0) },
    // Table 524 has CURRENT with every domain off, as before the power-up.
    Modelled { name: "STATE", offset: STATE, reset: None },
    Modelled { name: "TIMER", offset: TIMER, reset: Some(0) },
    Modelled { name: "PWRUP0", offset: PWRUP0, reset: Some(PWRUP_RESET) },
    Modelled { name: "PWRUP1", offset: 0x90, reset: Some(PWRUP_RESET) },
    Modelled { name: "PWRUP2", offset: 0x94, reset: Some(PWRUP_RESET) },
    Modelled { name: "PWRUP3", offset: PWRUP3, reset: Some(PWRUP_RESET) },
    Modelled { name: "BOOTDIS", offset: BOOTDIS, reset: Some(0) },
    Modelled { name: "SCRATCH0", offset: SCRATCH0, reset: Some(0) },
    Modelled { name: "SCRATCH1", offset: 0xB4, reset: Some(0) },
    Modelled { name: "SCRATCH2", offset: 0xB8, reset: Some(0) },
    Modelled { name: "SCRATCH3", offset: 0xBC, reset: Some(0) },
    Modelled { name: "SCRATCH4", offset: 0xC0, reset: Some(0) },
    Modelled { name: "SCRATCH5", offset: 0xC4, reset: Some(0) },
    Modelled { name: "SCRATCH6", offset: 0xC8, reset: Some(0) },
    Modelled { name: "SCRATCH7", offset: 0xCC, reset: Some(0) },
    Modelled { name: "BOOT0", offset: 0xD0, reset: Some(0) },
    Modelled { name: "BOOT1", offset: 0xD4, reset: Some(0) },
    Modelled { name: "BOOT2", offset: 0xD8, reset: Some(0) },
    Modelled { name: "BOOT3", offset: BOOT3, reset: Some(0) },
];

pub(crate) struct Powman {
    bad_password: bool,
    /// The HAD bit of CHIP_RESET for the last reset, and DOUBLE_TAP.
    ///
    /// RESCUE_FLAG is never set, as a rescue reset comes from the debugger.
    had: u32,
    double_tap: u32,
    pwrup_on_alarm: u32,
    pwrup: [u32; 4],
    bootdis: u32,
    /// SCRATCH0 to SCRATCH7, and BOOT0 to BOOT3.
    scratch: [u32; 12],
}

impl Default for Powman {
    /// As after power-on.
    fn default() -> Powman {
        Powman {
            bad_password: false,
            had: HAD_POR,
            double_tap: 0,
            pwrup_on_alarm: 0,
            pwrup: [PWRUP_RESET; 4],
            bootdis: 0,
            scratch: [0; 12],
        }
    }
}

impl Block for Powman {
    fn password_check(&mut self, offset: u32, data: u32) -> Result<bool, Refused> {
        let right = offset > PROTECTED || data >> 16 == PASSWORD;
        self.bad_password |= !right;
        Ok(right)
    }

    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            BADPASSWD => u32::from(self.bad_password),
            CHIP_RESET => self.had | self.double_tap,
            WDSEL | STATE => 0,
            TIMER => self.pwrup_on_alarm,
            PWRUP0..=PWRUP3 => self.pwrup[(offset - PWRUP0) as usize / 4],
            BOOTDIS => self.bootdis,
            SCRATCH0..=BOOT3 => self.scratch[(offset - SCRATCH0) as usize / 4],
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        // Without the password.
        let bits = value & 0xFFFF;
        match offset {
            BADPASSWD => self.bad_password &= bits & 1 == 0,
            CHIP_RESET => self.double_tap = bits & DOUBLE_TAP,
            WDSEL if bits == 0 => {}
            WDSEL => {
                let what = "a chip-level reset by the watchdog, which WDSEL of POWMAN selects";
                return Err(Refused::Unmodelled(what));
            }
            // "PDxip", "PDcore" and the SRAMs are powered already.
            STATE if bits & REQ == 0 => {}
            STATE => return Err(Refused::Unmodelled("a power domain that is powered down")),
            TIMER if bits & !(ALARM | PWRUP_ON_ALARM) == 0 => {
                self.pwrup_on_alarm = bits & PWRUP_ON_ALARM;
            }
            TIMER => return Err(Refused::Unmodelled("the always-on timer")),
            PWRUP0..=PWRUP3 if bits & PWRUP_ENABLE == 0 => {
                self.pwrup[(offset - PWRUP0) as usize / 4] = bits & PWRUP_BITS;
            }
            PWRUP0..=PWRUP3 => {
                return Err(Refused::Unmodelled(
                    "a pin that wakes the chip from a low-power state",
                ));
            }
            BOOTDIS => self.bootdis = self.bootdis & !(bits & NOW) | bits & NEXT,
            SCRATCH0..=BOOT3 => self.scratch[(offset - SCRATCH0) as usize / 4] = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn clears(&self, offset: u32) -> u32 {
        match offset {
            BADPASSWD | BOOTDIS => 1,
            CHIP_RESET => RESCUE_FLAG,
            STATE => STATE_FLAGS,
            TIMER => ALARM,
            PWRUP0..=PWRUP3 => PWRUP_STATUS,
            _ => 0,
        }
    }

    /// RESETS has no reset for the power manager.
    fn reset(&mut self) {}

    /// Table 560 has what each reset does. The watchdog's is the one of the
    /// power-on state machine, as WDSEL selects no other. It leaves everything
    /// but the cause, and BOOTDIS is for "the next PSM reset". RUN leaves
    /// DOUBLE_TAP, with which the boot ROM recognises two presses of a button.
    fn chip_reset(&mut self, cause: Reset, _: &mut BusCx) {
        match cause {
            Reset::Watchdog => {
                self.had = HAD_WATCHDOG_RESET_PSM;
                if self.bootdis & NEXT != 0 {
                    self.bootdis = NOW;
                }
            }
            Reset::PowerOn => *self = Powman::default(),
            _ => {
                let double_tap = self.double_tap;
                *self = Powman { had: HAD_RUN_LOW, double_tap, ..Powman::default() };
            }
        }
    }
}
