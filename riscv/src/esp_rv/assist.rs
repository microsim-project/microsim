//! What of the Debug Assistant (ASSIST_DEBUG) belongs to the core: the monitor
//! of the stack pointer, and the log of the PC for the next reset.
//!
//! ESP32-C3 TRM 1.4, chapter 17. The monitors of memory regions and the log of
//! the bus have no model.

use microsim_core::ComponentFault;
use microsim_core::chip::Chip;
use microsim_core::peripheral::{Reset, Size};

/// Where a chip has the Debug Assistant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// The address of its registers. The core takes the accesses to those that
    /// it has, and the chip's peripheral there gets the others.
    pub base: u32,
    /// Its source of the interrupt matrix.
    pub source: u32,
    /// The address of SYSTEM_CPU_PERI_CLK_EN_REG, with
    /// SYSTEM_CPU_PERI_RST_EN_REG after it, which gate its clock and hold it in
    /// reset. The peripheral there has to answer [`Chip::peek`]. Without them
    /// it always runs.
    pub gate: Option<u32>,
}

const MONTR_ENA: u32 = 0x00;
const INTR_RAW: u32 = 0x04;
const INTR_ENA: u32 = 0x08;
const INTR_CLR: u32 = 0x0C;
const SP_MIN: u32 = 0x38;
const SP_MAX: u32 = 0x3C;
const SP_PC: u32 = 0x40;
const RCD_EN: u32 = 0x44;
const RCD_PDEBUGPC: u32 = 0x48;

/// SYSTEM_CLK_EN_ASSIST_DEBUG, and SYSTEM_RST_EN_ASSIST_DEBUG.
const GATE_BIT: u32 = 1 << 6;

/// The bits for the SP below its lower bound, and above its upper one, in the
/// registers that enable a monitor and those of the interrupts.
const BELOW: u32 = 1 << 8;
const ABOVE: u32 = 1 << 9;

/// The registers that the core has.
#[derive(Clone, Copy, Debug)]
pub(super) struct Assist {
    config: Config,
    /// The monitors that are on, [`BELOW`] and [`ABOVE`].
    monitors: u32,
    raw: u32,
    enabled: u32,
    min: u32,
    max: u32,
    /// The PC of the instruction that took the SP out of its bounds.
    sp_pc: u32,
    pc_log: PcLog,
}

impl Assist {
    pub fn new(config: Config) -> Assist {
        Assist {
            config,
            monitors: 0,
            raw: 0,
            enabled: 0,
            min: 0,
            max: u32::MAX,
            sp_pc: 0,
            pc_log: PcLog::default(),
        }
    }

    /// The CPU is reset while it is at `pc`.
    pub fn reset(&mut self, pc: u32) {
        self.pc_log.reset(pc);
        *self = Assist { pc_log: self.pc_log, ..Assist::new(self.config) };
    }

    /// The sources of the interrupt matrix that it requests an interrupt by.
    #[inline]
    pub fn sources(&self) -> u64 {
        u64::from(self.raw & self.enabled != 0) << self.config.source
    }

    /// The instruction at `pc` has left the SP at `sp`. Section 17.3.2.
    ///
    /// An interrupt that is cleared while the SP is out of its bounds comes
    /// again, as on an ESP32-C3 of revision 0.4. There it came a few
    /// instructions later than here.
    // TODO: measure on hardware how long after the instruction the interrupt
    // comes, and whether a monitor that is turned on while the SP is out of its
    // bounds requests one at once, as here.
    #[inline]
    pub fn sp_check(&mut self, sp: u32, pc: u32) {
        if self.monitors == 0 {
            return;
        }
        let below = if sp < self.min { BELOW } else { 0 };
        let above = if sp > self.max { ABOVE } else { 0 };
        let found = (below | above) & self.monitors & !self.raw;
        if found != 0 {
            self.raw |= found;
            self.sp_pc = pc;
        }
    }

    /// The offset of `addr` in its registers, if the core has the one there.
    #[inline]
    pub fn offset(&self, addr: u32) -> Option<u32> {
        let offset = addr.checked_sub(self.config.base)?;
        matches!(offset & !3, MONTR_ENA..=INTR_CLR | SP_MIN..=RCD_PDEBUGPC).then_some(offset)
    }

    /// Whether the clock runs, and nothing holds it in reset, at `cycle`.
    fn is_on(&self, chip: &Chip, cycle: u64) -> bool {
        self.config.gate.is_none_or(|gate| {
            let bit = |addr| chip.peek(addr, Size::Word, cycle).map(|word| word & GATE_BIT != 0);
            bit(gate) == Some(true) && bit(gate + 4) == Some(false)
        })
    }

    fn on_check(&self, chip: &Chip, cycle: u64) -> Result<(), ComponentFault> {
        if self.is_on(chip, cycle) {
            return Ok(());
        }
        let what = "an access to ASSIST_DEBUG while its clock is off or it is held in reset \
                    (SYSTEM_CPU_PERI_CLK_EN_REG and SYSTEM_CPU_PERI_RST_EN_REG)";
        Err(ComponentFault::Undefined { what })
    }

    /// Read the word at `offset`, by the instruction at `pc`.
    pub fn read(
        &mut self,
        offset: u32,
        pc: u32,
        chip: &Chip,
        cycle: u64,
    ) -> Result<u32, ComponentFault> {
        if offset < RCD_EN {
            self.on_check(chip, cycle)?;
        }
        Ok(match offset {
            MONTR_ENA => self.monitors,
            INTR_RAW => self.raw,
            INTR_ENA => self.enabled,
            INTR_CLR => {
                let what = "a read of ASSIST_DEBUG_CORE_0_INTR_CLR_REG";
                return Err(ComponentFault::Undefined { what });
            }
            SP_MIN => self.min,
            SP_MAX => self.max,
            SP_PC => self.sp_pc,
            _ => self.pc_log.read(offset - RCD_EN, pc, chip),
        })
    }

    /// Write the word at `offset`.
    pub fn write(
        &mut self,
        offset: u32,
        value: u32,
        chip: &Chip,
        cycle: u64,
    ) -> Result<(), ComponentFault> {
        if offset < RCD_EN {
            self.on_check(chip, cycle)?;
        }
        let monitors = || {
            if value & !(BELOW | ABOVE) == 0 {
                return Ok(value);
            }
            let what = "a monitor of ASSIST_DEBUG other than those of the SP";
            Err(ComponentFault::Unmodelled { what })
        };
        match offset {
            MONTR_ENA => self.monitors = monitors()?,
            INTR_ENA => self.enabled = monitors()?,
            INTR_CLR => self.raw &= !value,
            SP_MIN => self.min = value,
            SP_MAX => self.max = value,
            RCD_EN => {
                self.pc_log.clear(chip);
                self.pc_log.enable = value & PcLog::ON;
            }
            _ => {
                let what = "a write to a read-only register of ASSIST_DEBUG";
                return Err(ComponentFault::Undefined { what });
            }
        }
        Ok(())
    }

    /// The core writes `value` to `addr`, where the chip has something else. If
    /// that is the register that resets this, it does.
    // TODO: measure on hardware whether it resets the log of the PC too.
    #[inline]
    pub fn write_elsewhere(&mut self, addr: u32, value: u32) {
        if self.config.gate.is_some_and(|gate| addr == gate + 4) && value & GATE_BIT != 0 {
            *self = Assist { pc_log: self.pc_log, ..Assist::new(self.config) };
        }
    }
}

/// The log of the PC that the Debug Assistant keeps. Section 17.4.2.
#[derive(Clone, Copy, Debug, Default)]
struct PcLog {
    /// RECORDEN in bit 0 and PDEBUGEN in bit 1.
    enable: u32,
    /// The PC at the last reset of the CPU that there was one logged at.
    pc: u32,
    /// The cycle of the last reset that cleared that.
    cleared: u64,
}

impl PcLog {
    /// Both bits: the CPU gives its PC, and the register follows it.
    const ON: u32 = 3;

    /// "When the CPU resets, ASSIST_DEBUG_CORE_0_RCD_EN_REG will reset, while
    /// ASSIST_DEBUG_CORE_0_RCD_PDEBUGPC_REG will not."
    fn reset(&mut self, pc: u32) {
        match self.enable {
            PcLog::ON => self.pc = pc,
            // "Only when ASSIST_DEBUG_CORE_0_RCD_PDEBUGEN is 1, the PC signal
            // is valid, otherwise, it is always 0."
            1 => self.pc = 0,
            _ => {}
        }
        self.enable = 0;
    }

    /// Lose the PC if the whole chip was reset. The boot ROM prints the saved
    /// PC if it is not 0. It does after resets by software and by watchdogs,
    /// and not after power-on.
    fn clear(&mut self, chip: &Chip) {
        if let Some((Reset::PowerOn | Reset::External | Reset::BrownOut, cycle)) = chip.last_reset()
            && cycle != self.cleared
        {
            (self.pc, self.cleared) = (0, cycle);
        }
    }

    fn read(&mut self, offset: u32, pc: u32, chip: &Chip) -> u32 {
        self.clear(chip);
        match (offset, self.enable) {
            (0, enable) => enable,
            (_, PcLog::ON) => pc,
            (_, 1) => 0,
            _ => self.pc,
        }
    }
}
