//! The RP2350's power manager: RP2350 datasheet section 6.4.
//!
//! What the boot ROM reads and writes as it starts has a model: the cause of
//! the last chip-level reset in CHIP_RESET, the scratch registers and the boot
//! vector, which hold over a reset by the watchdog, and BOOTDIS. Every power
//! domain is on, and stays so. The always-on timer has a model too, see
//! [`timer`], with its alarm's interrupt.
//!
//! A write to a register up to offset 0xAC needs a password in its top half,
//! at the aliases for atomic access too. One without is ignored, and sets
//! BADPASSWD.
//!
//! Not modelled, and faults: the regulator's and the brownout detector's
//! settings, any change of the power state and what wakes the chip from one,
//! the sources of the other interrupts, and the chip-level resets that WDSEL
//! has the watchdog do.
// TODO: check on hardware that IRQ_TIMER has the alarm alone and IRQ_POW the
// rest, as their names say. The datasheet does not.

mod timer;

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused, Requests};
use crate::wake::Wake;

const BADPASSWD: u32 = 0x00;
const CHIP_RESET: u32 = 0x2C;
const WDSEL: u32 = 0x30;
const STATE: u32 = 0x38;
const PWRUP0: u32 = 0x8C;
const PWRUP3: u32 = 0x98;
const BOOTDIS: u32 = 0xA8;
/// "All registers with address offsets up to and including 0x000000ac are
/// password protected."
const PROTECTED: u32 = 0xAC;
/// SCRATCH0 to SCRATCH7, and BOOT0 to BOOT3 after them.
const SCRATCH0: u32 = 0xB0;
const BOOT3: u32 = 0xDC;
const INTR: u32 = 0xE0;
const INTE: u32 = 0xE4;
const INTF: u32 = 0xE8;
const INTS: u32 = 0xEC;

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

/// Of PWRUP0 to PWRUP3 (tables 545 to 548).
const PWRUP_STATUS: u32 = 1 << 9;
const PWRUP_ENABLE: u32 = 1 << 6;
const PWRUP_BITS: u32 = 0x1FF;
const PWRUP_RESET: u32 = 0x3F;

/// Of BOOTDIS (table 552).
const NOW: u32 = 1 << 0;
const NEXT: u32 = 1 << 1;

/// Of INTR, INTE, INTF and INTS (tables 556 to 559): all four sources, and the
/// alarm of the timer.
const SOURCES: u32 = 0xF;
const TIMER_SOURCE: u32 = 1 << 1;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "BADPASSWD", offset: BADPASSWD, reset: Some(0) },
    // It says which reset was the last.
    Modelled { name: "CHIP_RESET", offset: CHIP_RESET, reset: None },
    Modelled { name: "WDSEL", offset: WDSEL, reset: Some(0) },
    // Table 524 has CURRENT with every domain off, as before the power-up.
    Modelled { name: "STATE", offset: STATE, reset: None },
    Modelled { name: "LPOSC_FREQ_KHZ_INT", offset: 0x50, reset: Some(0x20) },
    Modelled { name: "LPOSC_FREQ_KHZ_FRAC", offset: 0x54, reset: Some(0xC49C) },
    Modelled { name: "XOSC_FREQ_KHZ_INT", offset: 0x58, reset: Some(0x2EE0) },
    Modelled { name: "XOSC_FREQ_KHZ_FRAC", offset: 0x5C, reset: Some(0) },
    Modelled { name: "SET_TIME_63TO48", offset: 0x60, reset: Some(0) },
    Modelled { name: "SET_TIME_47TO32", offset: 0x64, reset: Some(0) },
    Modelled { name: "SET_TIME_31TO16", offset: 0x68, reset: Some(0) },
    Modelled { name: "SET_TIME_15TO0", offset: 0x6C, reset: Some(0) },
    Modelled { name: "READ_TIME_UPPER", offset: 0x70, reset: Some(0) },
    Modelled { name: "READ_TIME_LOWER", offset: 0x74, reset: Some(0) },
    Modelled { name: "ALARM_TIME_63TO48", offset: 0x78, reset: Some(0) },
    Modelled { name: "ALARM_TIME_47TO32", offset: 0x7C, reset: Some(0) },
    Modelled { name: "ALARM_TIME_31TO16", offset: 0x80, reset: Some(0) },
    Modelled { name: "ALARM_TIME_15TO0", offset: 0x84, reset: Some(0) },
    Modelled { name: "TIMER", offset: 0x88, reset: Some(0) },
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
    Modelled { name: "INTR", offset: INTR, reset: Some(0) },
    Modelled { name: "INTE", offset: INTE, reset: Some(0) },
    Modelled { name: "INTF", offset: INTF, reset: Some(0) },
    Modelled { name: "INTS", offset: INTS, reset: Some(0) },
];

pub(crate) struct Powman {
    bad_password: bool,
    /// The HAD bit of CHIP_RESET for the last reset, and DOUBLE_TAP.
    ///
    /// RESCUE_FLAG is never set, as a rescue reset comes from the debugger.
    had: u32,
    double_tap: u32,
    timer: timer::Timer,
    pwrup: [u32; 4],
    bootdis: u32,
    /// SCRATCH0 to SCRATCH7, and BOOT0 to BOOT3.
    scratch: [u32; 12],
    inte: u32,
    intf: u32,
    /// The numbers of IRQ_POW and IRQ_TIMER, and which of them it requests.
    interrupts: [u32; 2],
    requests: Requests,
    wake: Wake,
}

impl Powman {
    /// As after power-on, with its interrupts IRQ_POW and IRQ_TIMER of the
    /// numbers `interrupts`.
    pub(crate) fn new(interrupts: [u32; 2]) -> Powman {
        Powman {
            bad_password: false,
            had: HAD_POR,
            double_tap: 0,
            timer: timer::Timer::default(),
            pwrup: [PWRUP_RESET; 4],
            bootdis: 0,
            scratch: [0; 12],
            inte: 0,
            intf: 0,
            interrupts,
            requests: Requests::default(),
            wake: Wake::default(),
        }
    }

    /// The registers as after power-on.
    fn restore(&mut self) {
        let (interrupts, wake) = (self.interrupts, std::mem::take(&mut self.wake));
        *self = Powman { wake, ..Powman::new(interrupts) };
    }

    fn intr(&self) -> u32 {
        if self.timer.has_fired() { TIMER_SOURCE } else { 0 }
    }

    fn ints(&self) -> u32 {
        self.intr() & self.inte | self.intf
    }

    /// Work the timer out up to `cx.cycle`, and have the interrupts follow it
    /// and the chip poll the block when it has something to do.
    fn settle(&mut self, cx: &mut BusCx) {
        self.timer.settle(cx.time(), cx);
        let ints = self.ints();
        let lines = [ints & !TIMER_SOURCE, ints & TIMER_SOURCE].map(|ints| u32::from(ints != 0));
        self.requests.set(cx.cycle, lines[0] | lines[1] << 1);
        let next = self.timer.next_at().map(|at| cx.clock.edge_at_or_after(at).max(cx.cycle + 1));
        self.wake.set(next, cx);
    }
}

impl Block for Powman {
    fn password_check(&mut self, offset: u32, data: u32) -> Result<bool, Refused> {
        let right = offset > PROTECTED || data >> 16 == PASSWORD;
        self.bad_password |= !right;
        Ok(right)
    }

    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.settle(cx);
        Ok(match offset {
            BADPASSWD => u32::from(self.bad_password),
            CHIP_RESET => self.had | self.double_tap,
            WDSEL | STATE => 0,
            timer::FIRST..=timer::LAST => self.timer.read(offset, cx.time())?,
            PWRUP0..=PWRUP3 => self.pwrup[(offset - PWRUP0) as usize / 4],
            BOOTDIS => self.bootdis,
            SCRATCH0..=BOOT3 => self.scratch[(offset - SCRATCH0) as usize / 4],
            INTR => self.intr(),
            INTE => self.inte,
            INTF => self.intf,
            INTS => self.ints(),
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.settle(cx);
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
            timer::FIRST..=timer::LAST => self.timer.write(offset, bits, cx.time(), cx)?,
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
            INTE => self.inte = value & SOURCES,
            INTF => self.intf = value & SOURCES,
            // The timer's source is cleared in TIMER.
            INTR => {}
            INTS => return Err(Refused::Unmodelled("a write to a read-only register")),
            _ => return Err(Refused::NoModel),
        }
        self.settle(cx);
        Ok(())
    }

    fn clears(&self, offset: u32) -> u32 {
        match offset {
            BADPASSWD | BOOTDIS => 1,
            CHIP_RESET => RESCUE_FLAG,
            STATE => STATE_FLAGS,
            timer::LAST => timer::ALARM,
            PWRUP0..=PWRUP3 => PWRUP_STATUS,
            _ => 0,
        }
    }

    /// RESETS has no reset for the power manager.
    fn reset(&mut self) {}

    fn poll(&mut self, cx: &mut BusCx) {
        self.settle(cx);
        let shared = cx.shared::<Shared>();
        if shared.clocks.is_dormant(cx.time()) {
            match self.timer.wakes_at() {
                Ok(at) if at != shared.timer_wakes_at => {
                    cx.shared_mut::<Shared>().timer_wakes_at = at;
                }
                Ok(_) => {}
                Err(what) => cx.fault(PeripheralFault::Unmodelled { what }),
            }
        }
    }

    fn waker_set(&mut self, waker: Waker) {
        self.wake.waker_set(waker);
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = self.requests.at(cycle);
        let line = |index: usize| u64::from(requests >> index & 1) << self.interrupts[index];
        line(0) | line(1)
    }

    /// Table 560 has what each reset does. The watchdog's is the one of the
    /// power-on state machine, as WDSEL selects no other. It leaves everything
    /// but the cause, and BOOTDIS is for "the next PSM reset". RUN leaves
    /// DOUBLE_TAP, with which the boot ROM recognises two presses of a button.
    fn chip_reset(&mut self, cause: Reset, _: &mut BusCx) {
        self.wake.chip_reset();
        match cause {
            Reset::Watchdog => {
                self.had = HAD_WATCHDOG_RESET_PSM;
                if self.bootdis & NEXT != 0 {
                    self.bootdis = NOW;
                }
            }
            Reset::PowerOn => self.restore(),
            _ => {
                let double_tap = self.double_tap;
                self.restore();
                (self.had, self.double_tap) = (HAD_RUN_LOW, double_tap);
            }
        }
    }
}
