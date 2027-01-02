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
//! Not modelled, and faults: power-down and deep power-down mode, the service
//! of the Flexcomm interfaces by the DMAs in deep-sleep mode (HWWAKE), a
//! wake-up timer that the ROM sets, which NXP's code does not use, and a
//! wake-up source that the mode does not have by table 323.

use microsim_core::peripheral::BusCx;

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
const TIMERCFG: usize = 12;
const TIMERCOUNT: usize = 13;
const POWERCYCLE: usize = 14;

/// CFG: LPMODE, and after it SELCLOCK, SELMEMSUPPLY, MEMLOWPOWERMODE and
/// LDODEEPSLEEPREF, which do nothing here.
const LPMODE: u32 = 3;
const CFG_BITS: u32 = 0x3F;

/// The wake-up sources that deep-sleep mode has (table 323).
const DEEP_SLEEP_SOURCES: u64 = 0x0C1D_807F_393F_EDFF;

/// The bits of SRAMRETCTRL (table 322).
const RAMS: u32 = 0x7FFF;

/// Deep-sleep mode, as the firmware configures it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct LowPower {
    /// The analog blocks that are off, by the bits of PDRUNCFG0 and those that
    /// are reserved there (table 321).
    pub off: u32,
}

impl LowPower {
    /// The mode that the `words` of the structure ask for.
    pub fn new(words: [u32; WORDS]) -> Result<LowPower, &'static str> {
        let double = |at: usize| u64::from(words[at + 1]) << 32 | u64::from(words[at]);
        let (sources, interrupts) = (double(WAKEUPSRC), double(WAKEUPINT));
        match words[CFG] & LPMODE {
            1 => {}
            2 => return Err("power-down mode"),
            3 => return Err("deep power-down mode"),
            _ => return Err("a low-power mode that the boot ROM does not have"),
        }
        if words[CFG] & !CFG_BITS != 0 || words[SRAMRETCTRL] & !RAMS != 0 {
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
        if sources & !DEEP_SLEEP_SOURCES != 0 {
            return Err("a wake-up source that deep-sleep mode does not have");
        }
        if sources != interrupts {
            return Err("wake-up sources that are not the interrupts of the CPU");
        }
        Ok(LowPower { off: words[PDCTRL0] })
    }

    /// Whether `function` has a clock in the mode, whether the PMC has gone
    /// into it yet or not.
    pub fn has_clock(self, function: Function, cx: &BusCx) -> bool {
        let clocks = cx.shared::<Shared>().clocks.in_deep_sleep(self.off);
        clocks.function(function, cx.time()).is_some()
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
        assert_eq!(LowPower::new(words(&[(PDCTRL0, 0x30)])), Ok(LowPower { off: 0x30 }));
    }

    #[test]
    fn what_has_no_model_is_refused() {
        for (at, value) in [
            (CFG, 0),
            (CFG, 2),
            (CFG, 3),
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
