//! The permission control (PMS). TRM 1.4 chapter 14.
//!
//! It gives SRAM 0 to the CPU or to the cache (section 14.4.2.1). While the
//! cache has it, an access of the CPU's to it is a fault.
//!
//! It also has the permissions of the CPU to the SRAM and the RTC fast memory
//! in the privileged environment (section 14.4), which is where the CPU always
//! is, as the choice of the other has no model. An access that they refuse is a
//! fault, where the chip gives 0, or drops the write, and requests an
//! interrupt. So the registers of
//! the monitors, which report that interrupt, can be written and never have
//! something to report.
//!
//! The other permissions, those of the ROM, the peripherals, the DMA and the
//! unprivileged environment, have no model. They are those after a reset, by
//! which every access is allowed, and writing another value than that is a
//! fault.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{Area, BusCx, Guard, MemoryRequest};

use crate::Shared;
use crate::block::{Block, Model, Refused};
use crate::registers::Registers;

const INTERNAL_SRAM_USAGE_0: u32 = 0x018;
const INTERNAL_SRAM_USAGE_1: u32 = 0x01C;
/// SRAM 0 is the CPU's, in PMS_INTERNAL_SRAM_USAGE_1_REG (register 14.6).
const CPU: u32 = 1;
const RESERVED: u32 = 7 << 1;

/// PMS_CORE_X_IRAM0_DRAM0_DMA_SPLIT_LINE_CONSTRAIN_n_REG, of which the first
/// is the lock.
const SPLIT_0: u32 = 0x090;
const SPLIT_1: u32 = 0x094;
const SPLIT_5: u32 = 0x0A4;
const IRAM0_0: u32 = 0x0A8;
const IRAM0_2: u32 = 0x0B0;
const IRAM0_MONITOR_0: u32 = 0x0B4;
const IRAM0_MONITOR_1: u32 = 0x0B8;
const DRAM0_0: u32 = 0x0C0;
const DRAM0_1: u32 = 0x0C4;
const DRAM0_MONITOR_0: u32 = 0x0C8;
const DRAM0_MONITOR_1: u32 = 0x0CC;
const PIF_0: u32 = 0x0D8;
const PIF_9: u32 = 0x0FC;
const PIF_10: u32 = 0x100;
const PIF_MONITOR_0: u32 = 0x130;
const PIF_MONITOR_1: u32 = 0x134;

/// The bits of the registers of the permissions that have a model: those of the
/// privileged environment, and not of the ROM (registers 14.30, 14.34, 14.46
/// and 14.47).
// Table 14.4-6 has the permissions of the data bus the other way around, with
// bits 13 to 12 for the privileged environment. Register 14.34, the SVD and
// ESP-IDF have bits 1 to 0, and so does an ESP32-C3 of revision 0.4.
const MODELLED: [(u32, u32); 4] =
    [(IRAM0_2, 0x7FFF), (DRAM0_1, 0xFF), (PIF_9, 0x7FF), (PIF_10, 0x3F)];

/// The blocks of SRAM 1 (table 14.4-3).
const BLOCK: u32 = 0x2_0000;
const SRAM1: u32 = 3 * BLOCK;
const SRAM0: u32 = 0x4000;
const RTC_FAST: u32 = 0x2000;

/// The addresses of the memories.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Memories {
    pub sram0: u32,
    /// SRAM 1 on the instruction bus.
    pub iram: u32,
    /// SRAM 1 on the data bus.
    pub dram: u32,
    pub rtc_fast: u32,
}

#[derive(Clone)]
pub(crate) struct Sensitive {
    registers: Registers,
    memories: Memories,
}

/// The lock register of the register at `offset` (table 14.8-1).
fn lock_of(offset: u32) -> Option<u32> {
    Some(match offset {
        INTERNAL_SRAM_USAGE_1 => INTERNAL_SRAM_USAGE_0,
        SPLIT_1..=SPLIT_5 => SPLIT_0,
        IRAM0_2 => IRAM0_0,
        IRAM0_MONITOR_1 => IRAM0_MONITOR_0,
        DRAM0_1 => DRAM0_0,
        DRAM0_MONITOR_1 => DRAM0_MONITOR_0,
        PIF_9 | PIF_10 => PIF_0,
        PIF_MONITOR_1 => PIF_MONITOR_0,
        _ => return None,
    })
}

/// The permissions of a memory on one bus.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Permissions {
    read: bool,
    write: bool,
    execute: bool,
}

impl Permissions {
    /// From a field of the instruction bus, or of the data bus, which has no
    /// bit to execute: "X/W/R" and "W/R" (tables 14.4-6 and 14.4-7).
    fn of_sram(field: u32) -> Permissions {
        Permissions { read: field & 1 != 0, write: field & 2 != 0, execute: field & 4 != 0 }
    }

    /// From a field of the RTC fast memory: "X/R/W" (table 14.4-10).
    fn of_rtc_fast(field: u32) -> Permissions {
        Permissions { read: field & 2 != 0, write: field & 1 != 0, execute: field & 4 != 0 }
    }

    /// The addresses from `first` to before `end`, if there are any and
    /// something is not allowed there.
    fn area(self, first: u32, end: u32, what: &'static str) -> Option<Area> {
        let Permissions { read, write, execute } = self;
        let is_open = read && write && execute;
        (first < end && !is_open).then(|| Area { first, last: end - 1, read, write, execute, what })
    }
}

/// The offset in SRAM 1 of the split line that `value` of its register
/// configures, if it does as section 14.4.2.2 has it: the category of its block
/// is 1 or 2, that of the blocks before it 0 and that of those after it 3.
fn split_line(value: u32) -> Option<u32> {
    let categories = [value & 3, value >> 2 & 3, value >> 4 & 3];
    let block = categories.iter().position(|&category| category != 0)?;
    let is_split = matches!(categories[block], 1 | 2);
    let after = &categories[block + 1..];
    (is_split && after.iter().all(|&category| category == 3))
        .then(|| block as u32 * BLOCK + ((value >> 14 & 0xFF) << 9))
}

impl Sensitive {
    pub fn new(registers: Registers, memories: Memories) -> Sensitive {
        Sensitive { registers, memories }
    }

    fn is_cache(&self) -> bool {
        self.registers.of(INTERNAL_SRAM_USAGE_1) & CPU == 0
    }

    /// The permissions of SRAM 1 that are not those after a reset.
    fn sram1_areas(&self) -> Result<Vec<Area>, Refused> {
        let (iram0, dram0) = (self.registers.of(IRAM0_2), self.registers.of(DRAM0_1));
        if iram0 & 0xFFF == 0xFFF && dram0 & 0xFF == 0xFF {
            return Ok(Vec::new());
        }
        let lines = [0, 1, 2, 3, 4].map(|n| split_line(self.registers.of(SPLIT_1 + 4 * n)));
        let [Some(main), Some(iram_0), Some(iram_1), Some(dram_0), Some(dram_1)] = lines else {
            return Err(Refused::Undefined("a split line of SRAM 1 (PMS) that is in no block"));
        };
        let lines = [iram_0, iram_1, main, dram_0, dram_1];
        if !lines.is_sorted() {
            return Err(Refused::Undefined("split lines of SRAM 1 (PMS) that are out of order"));
        }
        let what = "an access to SRAM 1 that the permission control (PMS) refuses";
        let instruction = |n| Permissions::of_sram(iram0 >> (3 * n));
        // The data bus does not fetch.
        let data = |n| Permissions { execute: true, ..Permissions::of_sram(dram0 >> (2 * n)) };
        let on_bus = |base: u32, first: u32, end, permissions: Permissions| {
            permissions.area(base + first, base + end, what)
        };
        let Memories { iram, dram, .. } = self.memories;
        let areas = [
            on_bus(iram, 0, iram_0, instruction(0)),
            on_bus(iram, iram_0, iram_1, instruction(1)),
            on_bus(iram, iram_1, main, instruction(2)),
            on_bus(iram, main, SRAM1, instruction(3)),
            on_bus(dram, 0, main, data(0)),
            on_bus(dram, main, dram_0, data(1)),
            on_bus(dram, dram_0, dram_1, data(2)),
            on_bus(dram, dram_1, SRAM1, data(3)),
        ];
        Ok(areas.into_iter().flatten().collect())
    }

    /// The areas of SRAM 1, SRAM 0 and the RTC fast memory where something is
    /// not allowed, each with the address of the memory.
    fn areas(&self) -> Result<[(u32, Vec<Area>); 3], Refused> {
        let Memories { sram0, dram, rtc_fast, .. } = self.memories;
        let sram0_permissions = Permissions::of_sram(self.registers.of(IRAM0_2) >> 12);
        let what = "an access to SRAM 0 that the permission control (PMS) refuses";
        let sram0_area = sram0_permissions.area(sram0, sram0 + SRAM0, what);
        // "The word offset from the RTC FAST Memory base address".
        let split = rtc_fast + (self.registers.of(PIF_9) & 0x7FF) * 4;
        let fields = self.registers.of(PIF_10);
        let (lower, higher) =
            (Permissions::of_rtc_fast(fields), Permissions::of_rtc_fast(fields >> 3));
        let what = "an access to the RTC fast memory that the permission control (PMS) refuses";
        let rtc_areas =
            [lower.area(rtc_fast, split, what), higher.area(split, rtc_fast + RTC_FAST, what)];
        Ok([
            (dram, self.sram1_areas()?),
            (sram0, sram0_area.into_iter().collect()),
            (rtc_fast, rtc_areas.into_iter().flatten().collect()),
        ])
    }

    /// Write a register that has part of a permission.
    fn permission_set(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        let kept = self.registers.get(offset)?;
        let modelled = MODELLED.iter().find(|&&(register, _)| register == offset);
        if let Some((_, mask)) = modelled
            && (value ^ kept) & !mask != 0
        {
            return Err(UNMODELLED);
        }
        self.registers.set(offset, value)?;
        self.areas().map(|_| ())
    }
}

const UNMODELLED: Refused =
    Refused::Unmodelled("a permission (PMS) other than the CPU's to the SRAM and RTC memory");

impl Model for Sensitive {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        self.registers.get(offset)
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let kept = self.registers.get(offset)?;
        if lock_of(offset).is_some_and(|lock| self.registers.of(lock) & 1 != 0) {
            return Ok(());
        }
        match offset {
            INTERNAL_SRAM_USAGE_0
            | SPLIT_0
            | IRAM0_0
            | IRAM0_MONITOR_0
            | DRAM0_0
            | DRAM0_MONITOR_0
            | PIF_0
            | PIF_MONITOR_0 => {
                self.registers.set(offset, kept | value & 1)?;
            }
            INTERNAL_SRAM_USAGE_1 => {
                // Its bits 3 to 1 are reserved, with "0x7" as their value after
                // a reset, which the boot ROM keeps. An ESP32-C3 of revision
                // 0.4 stopped after they were cleared, as if the CPU had no
                // SRAM 1.
                if value & RESERVED != RESERVED {
                    let what = "a write of 0 to the reserved bits of \
                                PMS_INTERNAL_SRAM_USAGE_1_REG";
                    return Err(Refused::Undefined(what));
                }
                self.registers.set(offset, value & 0xF)?;
                bus.shared_mut::<Shared>().cache_has_sram0 = self.is_cache();
            }
            SPLIT_1..=SPLIT_5 => self.permission_set(offset, value & 0x3F_FFFF)?,
            IRAM0_2 | DRAM0_1 | PIF_9 | PIF_10 => self.permission_set(offset, value)?,
            IRAM0_MONITOR_1 | DRAM0_MONITOR_1 | PIF_MONITOR_1 => {
                self.registers.set(offset, value & 3)?;
            }
            _ if value == kept => {}
            _ => return Err(UNMODELLED),
        }
        Ok(())
    }

    /// A reset of the CPU alone. The locks hold "until the next CPU reset"
    /// (section 14.8).
    // Measured on an ESP32-C3 of revision 0.4 for the permissions and the split
    // lines. ESP-IDF relies on it: it restarts the chip with such a reset,
    // after which the boot ROM and the boot loader write to what was code.
    fn signal(&mut self, _: [u32; 2], bus: &mut BusCx) {
        self.registers.reset();
        bus.shared_mut::<Shared>().cache_has_sram0 = self.is_cache();
    }
}

/// Keep the CPU out of SRAM 0 while the cache has it, and have the memories
/// take only what the permissions allow.
pub(crate) async fn run(cx: Cx<Block<Sensitive>>) {
    let what = "an access of the CPU's to SRAM 0 while the cache has it";
    let mut is_cache = None;
    let mut areas = None;
    loop {
        let (now, addr) = cx.regs(|block| (block.model.is_cache(), block.model.memories.sram0));
        if is_cache != Some(now) {
            is_cache = Some(now);
            let what = now.then_some(what);
            cx.access(|_, bus| {
                let guard =
                    |what| Guard { private: None, own_code: true, read_only: Vec::new(), what };
                bus.memory(MemoryRequest::Guard { addr, guard: what.map(guard) });
                bus.memory(MemoryRequest::ForbidCode { addr, what });
            });
        }
        let now = cx.regs(|block| block.model.areas().ok());
        if let Some(now) = now.filter(|now| areas.as_ref() != Some(now)) {
            cx.access(|_, bus| {
                for (addr, areas) in now.clone() {
                    bus.memory(MemoryRequest::Restrict { addr, areas });
                }
            });
            areas = Some(now);
        }
        cx.written().await;
    }
}
