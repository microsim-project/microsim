//! The permission control (PMS). TRM 1.4 chapter 14.
//!
//! It has one model: PMS_INTERNAL_SRAM_USAGE_CPU_CACHE, which gives SRAM 0 to
//! the CPU or to the cache (section 14.4.2.1). The cache needs it, and while it
//! has it, an access of the CPU's to it is a fault.
//!
//! The permissions themselves have none: they are those after a reset, by which
//! every access is allowed. Writing another value than that is a fault.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Guard, MemoryRequest};

use crate::Shared;
use crate::block::{Block, Model, Refused};
use crate::registers::Registers;

const INTERNAL_SRAM_USAGE_0: u32 = 0x018;
const INTERNAL_SRAM_USAGE_1: u32 = 0x01C;
/// SRAM 0 is the CPU's, in PMS_INTERNAL_SRAM_USAGE_1_REG (register 14.6).
const CPU: u32 = 1;

#[derive(Clone)]
pub(crate) struct Sensitive {
    registers: Registers,
    /// The address of SRAM 0.
    sram0: u32,
}

impl Sensitive {
    pub fn new(registers: Registers, sram0: u32) -> Sensitive {
        Sensitive { registers, sram0 }
    }

    fn is_cache(&self) -> bool {
        self.registers.of(INTERNAL_SRAM_USAGE_1) & CPU == 0
    }
}

impl Model for Sensitive {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        self.registers.get(offset)
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let kept = self.registers.get(offset)?;
        match offset {
            INTERNAL_SRAM_USAGE_0 => self.registers.set(offset, kept | value & 1)?,
            INTERNAL_SRAM_USAGE_1 if self.registers.of(INTERNAL_SRAM_USAGE_0) != 0 => {}
            INTERNAL_SRAM_USAGE_1 => {
                // "0x7" is the reset value of its bits 3 to 1, which are
                // reserved. The boot ROM writes 0 to them.
                self.registers.set(offset, value & 0xF)?;
                bus.shared_mut::<Shared>().cache_has_sram0 = self.is_cache();
            }
            _ if value == kept => {}
            _ => return Err(Refused::Unmodelled("the permission control (PMS)")),
        }
        Ok(())
    }
}

/// Keep the CPU out of SRAM 0 while the cache has it.
pub(crate) async fn run(cx: Cx<Block<Sensitive>>) {
    let what = "an access of the CPU's to SRAM 0 while the cache has it";
    let mut is_cache = None;
    loop {
        let (now, addr) = cx.regs(|block| (block.model.is_cache(), block.model.sram0));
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
        cx.written().await;
    }
}
