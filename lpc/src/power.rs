//! What the boot ROM's `set_lowpower_mode` is told of a low-power mode: UM11126
//! rev 2.8 chapter 14.
//!
//! NXP's `fsl_power.c` fills the structure `LPC_LOWPOWER_T` and calls the ROM,
//! whose stand-in, `rom/rom.c`, hands its words to [`crate::rom`] and then goes
//! into deep sleep. [`crate::pmc`] has the modes.
//!
//! The voltages do nothing here. Nor do the RAMs to retain in deep-sleep mode,
//! where a RAM keeps what it holds either way, and that no DMA may reach them,
//! as none may be at work.
//!
//! In deep power-down mode, the only wake-up sources are the RTC, the OS event
//! timer and the wake-up pins, and "All others bits are ignored" (section
//! 14.4.5.3).
//!
//! Not modelled, and faults: power-down mode, the service of the Flexcomm
//! interfaces by the DMAs in deep-sleep mode (HWWAKE), a wake-up timer that the
//! ROM sets, which NXP's code does not use, and a wake-up source that
//! deep-sleep mode does not have by table 323.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::clocks::{Function, RESERVED};

/// The words of the structure.
pub(crate) const WORDS: usize = 15;

const CFG: usize = 0;
const PDCTRL0: usize = 1;
const SRAMRETCTRL: usize = 2;
/// Two words each.
const WAKEUPSRC: usize = 6;
const WAKEUPINT: usize = 8;
const HWWAKE: usize = 10;
const WAKEUPIOSRC: usize = 11;
const TIMERCFG: usize = 12;
const TIMERCOUNT: usize = 13;
const POWERCYCLE: usize = 14;

/// CFG: LPMODE, and after it SELCLOCK, SELMEMSUPPLY, MEMLOWPOWERMODE and
/// LDODEEPSLEEPREF, which do nothing here.
const LPMODE: u32 = 3;
const CFG_BITS: u32 = 0x3F;

/// The wake-up sources that deep-sleep mode has (table 323).
const DEEP_SLEEP_SOURCES: u64 = 0x0C1D_807F_393F_EDFF;

/// The RTC and the OS event timer as wake-up sources (table 323).
pub(crate) const WAKEUP_RTC: u64 = 1 << 29;
pub(crate) const WAKEUP_OS_EVENT_TIMER: u64 = 1 << 38;

/// The RAMs, by the bits of SRAMRETCTRL (table 331): their addresses and sizes.
pub(crate) const RAMS: [(u32, u32); 15] = [
    (0x0400_0000, 0x4000), // RAM_X0
    (0x0400_4000, 0x2000),
    (0x0400_6000, 0x1000),
    (0x0400_7000, 0x1000),
    (0x2000_0000, 0x8000), // RAM_00
    (0x2000_8000, 0x8000),
    (0x2001_0000, 0x1_0000), // RAM_10
    (0x2002_0000, 0x1_0000), // RAM_20
    (0x2003_0000, 0x8000),   // RAM_30
    (0x2003_8000, 0x8000),
    (0x2004_0000, 0x1000), // RAM_40
    (0x2004_1000, 0x1000),
    (0x2004_2000, 0x1000),
    (0x2004_3000, 0x1000),
    (0x4010_0000, 0x4000), // RAM_USB
];
/// RAM_X0, RAM_X1 and RAM_00, which "cannot be retained during deep power-down
/// because they are used by the Boot ROM" (section 14.4.5.2).
const BOOT_RAMS: u32 = 1 << 0 | 1 << 1 | 1 << 4;
/// The regulator that keeps the memories, in PDCTRL0.
const OFF_LDOMEM: u32 = 1 << 16;
/// The bits of WAKEUPIOCTRL (table 305): two for the edges of each of the
/// wake-up pins, and one for its pull.
pub(crate) const WAKEUPIOCTRL: u32 = 0xFFF;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Mode {
    DeepSleep,
    DeepPowerDown,
}

/// A low-power mode, as the firmware configures it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct LowPower {
    pub mode: Mode,
    /// The analog blocks that are off, by the bits of PDRUNCFG0 and those that
    /// are reserved there (table 321).
    pub off: u32,
    /// The RAMs that keep what they hold, by the numbers of [`RAMS`].
    pub retained: u32,
    /// The wake-up sources, by the numbers of their interrupts.
    pub sources: u64,
    /// What WAKEUPIOCTRL has in deep power-down mode.
    pub pins: u32,
}

impl LowPower {
    /// The mode that the `words` of the structure ask for.
    pub fn new(words: [u32; WORDS]) -> Result<LowPower, &'static str> {
        let double = |at: usize| u64::from(words[at + 1]) << 32 | u64::from(words[at]);
        let (sources, interrupts) = (double(WAKEUPSRC), double(WAKEUPINT));
        let (off, retained, pins) = (words[PDCTRL0], words[SRAMRETCTRL], words[WAKEUPIOSRC]);
        let mode = match words[CFG] & LPMODE {
            1 => Mode::DeepSleep,
            2 => return Err("power-down mode"),
            3 => Mode::DeepPowerDown,
            _ => return Err("a low-power mode that the boot ROM does not have"),
        };
        if words[CFG] & !CFG_BITS != 0 || retained >> RAMS.len() != 0 || pins & !WAKEUPIOCTRL != 0 {
            return Err(RESERVED);
        }
        if words[HWWAKE] != 0 {
            return Err("the service of the DMAs in deep-sleep mode (hardware_wake_ctrl)");
        }
        if words[TIMERCFG] | words[TIMERCOUNT] != 0 {
            return Err("a wake-up timer that the boot ROM sets (TIMERCFG)");
        }
        if words[POWERCYCLE] != 0 {
            return Err("a low-power mode that is called off (POWERCYCLE)");
        }
        if mode == Mode::DeepPowerDown {
            if retained & BOOT_RAMS != 0 {
                return Err("retaining RAM_X0, RAM_X1 or RAM_00 in deep power-down mode");
            }
            if retained != 0 && off & OFF_LDOMEM != 0 {
                return Err("retaining a RAM without its regulator (LDOMEM)");
            }
            return Ok(LowPower { mode, off, retained, sources, pins });
        }
        if sources & !DEEP_SLEEP_SOURCES != 0 {
            return Err("a wake-up source that deep-sleep mode does not have");
        }
        if sources != interrupts {
            return Err("wake-up sources that are not the interrupts of the CPU");
        }
        Ok(LowPower { mode, off, retained, sources, pins })
    }

    /// Whether `function` has a clock in the mode, whether the PMC has gone
    /// into it yet or not.
    pub fn has_clock(self, function: Function, cx: &BusCx) -> bool {
        let clocks = cx.shared::<Shared>().clocks.in_deep_sleep(self.off);
        clocks.function(function, cx.time()).is_some()
    }
}

/// Whether the registers of the core's supply are reset after `cause` as they
/// are at power-on. After deep power-down mode, the core voltage rises past
/// "the Power-ON-Reset (POR) trip point" again (section 13.3.6.6).
pub(crate) fn is_power_on(cause: Reset) -> bool {
    matches!(cause, Reset::PowerOn | Reset::Standby)
}

/// Have `source` wake the chip, if that is in deep power-down mode and the
/// firmware has it as a wake-up source.
pub(crate) fn wake(source: u64, cx: &mut BusCx) {
    let Shared { power_down, woken_by, .. } = cx.shared::<Shared>();
    let wakes = power_down.is_some_and(|mode| mode.sources & source != 0);
    if wakes && woken_by & source == 0 {
        cx.shared_mut::<Shared>().woken_by |= source;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The words of deep-sleep mode with the RTC as its wake-up source, and
    /// with `changes`.
    fn words(changes: &[(usize, u32)]) -> [u32; WORDS] {
        let mut words = [0; WORDS];
        (words[CFG], words[WAKEUPSRC], words[WAKEUPINT]) = (1, 1 << 29, 1 << 29);
        changes.iter().for_each(|&(at, value)| words[at] = value);
        words
    }

    #[test]
    fn deep_sleep_mode_powers_the_blocks_down_that_pdctrl0_names() {
        let mode = LowPower::new(words(&[(PDCTRL0, 0x30)])).unwrap();
        assert_eq!((mode.mode, mode.off), (Mode::DeepSleep, 0x30));
    }

    #[test]
    fn what_has_no_model_is_refused() {
        for (at, value) in [
            (CFG, 0),
            (CFG, 2),
            (CFG, 0x41),
            (SRAMRETCTRL, 1 << 15),
            (HWWAKE, 1),
            (TIMERCFG, 1),
            (TIMERCOUNT, 1),
            (POWERCYCLE, 1),
            (WAKEUPINT, 0),
        ] {
            assert!(LowPower::new(words(&[(at, value)])).is_err(), "word {at}: {value:#x}");
        }
    }

    /// UM11126 rev 2.8 table 323, the column of deep-sleep mode: "NO" for the
    /// secure violations, as it is for the sources that are reserved.
    #[test]
    fn only_the_sources_of_deep_sleep_mode_can_wake_from_it() {
        let taken = |bit: usize| {
            let (word, mask) = (bit / 32, 1 << (bit % 32));
            let mut words = words(&[(WAKEUPSRC, 0), (WAKEUPINT, 0)]);
            (words[WAKEUPSRC + word], words[WAKEUPINT + word]) = (mask, mask);
            LowPower::new(words).is_ok()
        };
        let refused: Vec<usize> = (0..64).filter(|&bit| !taken(bit)).collect();
        assert_eq!(
            refused,
            [9, 12, 22, 23, 25, 26, 30, 31, 39, 40, 41, 42, 43, 44, 45, 46, 49, 53, 54, 55, 56, 57]
                .into_iter()
                .chain(60..64)
                .collect::<Vec<_>>()
        );
    }
}
