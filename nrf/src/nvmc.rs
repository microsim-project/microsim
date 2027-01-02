//! NVMC, the controller of the flash and of the UICR, which is flash too.
//!
//! 4413_417 v1.11 section 4.3.
//!
//! A write to either memory writes a word to it once CONFIG enables that, and
//! only takes ones to zeros. ERASEPAGE and ERASEALL erase. Each takes its time,
//! the longest that section 4.3.10.1 gives. The core waits if it runs code from
//! the flash meanwhile, and here also if it reads from the flash or the UICR,
//! of which the document does not speak.
//!
//! What a write to the UICR configures takes effect at the next reset.
//!
//! When the flash answers the core, and what the cache does to that, is in
//! [`crate::wait_states`].
//!
//! # What has no model, and faults
//!
//! The partial erase, whose page has undefined contents until it is complete,
//! and ERASEUICR, which the access port protection can block. The ACL, which
//! shares the addresses, is in [`crate::acl`].
//!
//! # What is a fault
//!
//! What the document does not define: a write to the memories without
//! CONFIG.WEN, writing a word more than nWRITE times, an erase without it or of
//! an address that is not that of a page, changing CONFIG or starting an erase
//! during an operation, a write when READYNEXT is 0, and a reset during an
//! operation. So is a write or an erase while the supply is below the threshold
//! of the power-fail comparator, which hangs the core (4413_679 v1.4 section
//! 3.47, erratum 242).
//!
//! Code in flash that waits for READYNEXT hangs on the chip, but not here
//! (4413_679 v1.4 section 3.43, erratum 233).

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::Ordering::Relaxed;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Cx, Registers as Behaviour};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::Time;

use crate::Shared;
use crate::acl::Acl;
use crate::unmodelled::Registers;
use crate::wait_states::{CACHE, CHANGES, Counters, PROFILE};

const READY: u32 = 0x400;
const READYNEXT: u32 = 0x408;
const CONFIG: u32 = 0x504;
const ERASEPAGE: u32 = 0x508;
const ERASEALL: u32 = 0x50C;
const ERASEUICR: u32 = 0x514;
const ICACHECNF: u32 = 0x540;
const IHIT: u32 = 0x548;
const IMISS: u32 = 0x54C;

/// WEN of CONFIG.
const WEN: u32 = 1;
const EEN: u32 = 2;

/// CACHEEN and CACHEPROFEN of ICACHECNF.
const CACHEEN: u32 = CACHE;
const CACHEPROFEN: u32 = 1 << 8;

/// Section 4.2: the flash has pages of 4 kB.
pub(crate) const PAGE: u32 = 0x1000;

/// tWRITE.
const WRITE_TIME: Time = Time::from_us(41);
/// tERASEPAGE.
const ERASE_PAGE_TIME: Time = Time::from_ms(85);
/// tERASEALL.
const ERASE_ALL_TIME: Time = Time::from_ms(169);
/// nWRITE, "Number of times a 32-bit word can be written before erase".
const WRITES: u32 = 2;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Operation {
    Write { address: u32, value: u32 },
    ErasePage { address: u32 },
    EraseAll,
}

impl Operation {
    fn time(self) -> Time {
        match self {
            Operation::Write { .. } => WRITE_TIME,
            Operation::ErasePage { .. } => ERASE_PAGE_TIME,
            Operation::EraseAll => ERASE_ALL_TIME,
        }
    }
}

/// A memory that the NVMC writes, by its first address and its size.
pub(crate) type Area = (u32, u32);

#[derive(Clone)]
pub(crate) struct Nvmc {
    registers: Registers,
    flash: Area,
    uicr: Area,
    config: u32,
    icachecnf: u32,
    /// The operation under way.
    operation: Option<Operation>,
    /// The write that follows it.
    next: Option<Operation>,
    /// The core waits for the end of the operation.
    waiting: bool,
    /// A reset came during an operation.
    interrupted: bool,
    /// How often the words were written since their last erase. Those that are
    /// not here were not, or only by whoever loaded them.
    writes: BTreeMap<u32, u32>,
    acl: Acl,
    /// What the cache counts, which [`crate::wait_states`] does.
    counters: Arc<Counters>,
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// 4413_679 v1.4 section 3.47, erratum 242: a write or an erase "when POFWARN
/// is asserted" hangs the core.
fn pofwarn_check(bus: &BusCx) -> Result<(), PeripheralFault> {
    if bus.shared::<Shared>().pofwarn {
        return undefined("a write or an erase by the NVMC during POFWARN (erratum 242)");
    }
    Ok(())
}

fn is_in(address: u32, (first, size): Area) -> bool {
    (first..first + size).contains(&address)
}

impl Nvmc {
    pub fn new(registers: Registers, flash: Area, uicr: Area, counters: Arc<Counters>) -> Nvmc {
        Nvmc {
            registers,
            flash,
            uicr,
            config: 0,
            icachecnf: 0,
            operation: None,
            next: None,
            waiting: false,
            interrupted: false,
            writes: BTreeMap::new(),
            acl: Acl::default(),
            counters,
        }
    }

    /// Tell the flash how it is to answer the core.
    fn flash_tell(&self, bus: &mut BusCx) {
        let changes = if self.config == 0 { 0 } else { CHANGES };
        let profile = if self.icachecnf & CACHEPROFEN == 0 { 0 } else { PROFILE };
        let control = self.icachecnf & CACHEEN | changes | profile;
        bus.memory(MemoryRequest::WaitStates { addr: self.flash.0, control });
    }

    fn is_memory(&self, address: u32) -> bool {
        is_in(address, self.flash) || is_in(address, self.uicr)
    }

    fn memory_write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        bus: &BusCx,
    ) -> Result<(), PeripheralFault> {
        // "Byte or half-word-aligned writes will result in a hard fault."
        if size != Size::Word || !address.is_multiple_of(4) {
            let what = "a write of fewer than 32 bits to the flash or the UICR, a hard fault,";
            return Err(PeripheralFault::Unmodelled { what });
        }
        // Section 4.6: "EasyDMA is not able to access flash." 4413_679 v1.4
        // section 3.21, erratum 184: a debugger's "operation fails or takes
        // longer time than specified" unless it halts the core.
        if bus.outside() {
            let what = "a write to the flash by a debugger";
            return Err(PeripheralFault::Unmodelled { what });
        }
        pofwarn_check(bus)?;
        if self.config != WEN {
            return undefined("a write to the flash or the UICR without CONFIG.WEN");
        }
        self.acl.check((address, 4), bus.cycle)?;
        let write = Some(Operation::Write { address, value });
        match (self.operation, self.next) {
            (None, _) => self.operation = write,
            (Some(Operation::Write { .. }), None) => self.next = write,
            _ => return undefined("a write to the flash or the UICR while READYNEXT is 0"),
        }
        Ok(())
    }

    fn erase(&mut self, operation: Operation, bus: &BusCx) -> Result<(), PeripheralFault> {
        pofwarn_check(bus)?;
        if self.config != EEN {
            return undefined("an erase without CONFIG.WEN set to Een");
        }
        if self.operation.is_some() {
            return undefined("an erase while the NVMC is busy");
        }
        let area = match operation {
            Operation::ErasePage { address } => (address, PAGE),
            _ => self.flash,
        };
        self.acl.check(area, bus.cycle)?;
        self.operation = Some(operation);
        Ok(())
    }

    /// Take note that the word at `address`, which holds `held`, is written.
    fn writes_count(&mut self, address: u32, held: u32) -> Result<(), PeripheralFault> {
        let writes = self.writes.entry(address).or_insert(u32::from(held != !0));
        *writes += 1;
        if *writes > WRITES {
            return undefined("a third write to a word of the flash or the UICR since its erase");
        }
        Ok(())
    }

    /// The operation is over: change the memory, which held `held` at the
    /// address of a write.
    fn finish(&mut self, operation: Operation, held: u32, bus: &mut BusCx) {
        let mut erase = |(addr, len): Area| {
            bus.memory(MemoryRequest::Erase { addr, len });
            self.writes.retain(|&word, _| !is_in(word, (addr, len)));
        };
        match operation {
            // "The NVMC is only able to write 0 to bits in flash memory that
            // are erased (set to 1)."
            Operation::Write { address, value } => {
                let data = (held & value).to_le_bytes().to_vec();
                bus.memory(MemoryRequest::Program { addr: address, data });
            }
            Operation::ErasePage { address } => erase((address, PAGE)),
            Operation::EraseAll => {
                erase(self.flash);
                erase(self.uicr);
            }
        }
        for (first, _) in [self.flash, self.uicr] {
            bus.memory(MemoryRequest::Open(first));
        }
        self.operation = self.next.take();
    }
}

impl MemoryMapped for Nvmc {
    /// The memories answer themselves, but not during an operation.
    fn read(&mut self, address: u32, size: Size, bus: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_memory(address) {
            bus.defer()?;
            self.waiting = true;
            return Ok(0);
        }
        if size != Size::Word {
            return undefined("an access of fewer than 32 bits");
        }
        Ok(match address - self.registers.base {
            READY => u32::from(self.operation.is_none()),
            READYNEXT => u32::from(match self.operation {
                None => true,
                Some(Operation::Write { .. }) => self.next.is_none(),
                Some(_) => false,
            }),
            CONFIG => self.config,
            ICACHECNF => self.icachecnf,
            // They count while CACHEPROFEN is set.
            IHIT => self.counters.hits.load(Relaxed),
            IMISS => self.counters.misses.load(Relaxed),
            ERASEPAGE | ERASEALL | ERASEUICR => {
                return undefined("a read of a register that starts an erase");
            }
            offset => {
                let read = self.acl.read(offset);
                return read.ok_or_else(|| self.registers.no_model(address));
            }
        })
    }

    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        bus: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_memory(address) {
            return self.memory_write(address, size, value, bus);
        }
        if size != Size::Word {
            return undefined("an access of fewer than 32 bits");
        }
        match address - self.registers.base {
            CONFIG if self.operation.is_some() => {
                undefined("a write of CONFIG while the NVMC is busy")
            }
            CONFIG if value > EEN => undefined("a reserved value of CONFIG"),
            CONFIG => {
                self.config = value;
                self.flash_tell(bus);
                Ok(())
            }
            // "Attempts to erase pages that are outside the code area may
            // result in undesirable behavior".
            ERASEPAGE if !is_in(value, self.flash) || !value.is_multiple_of(PAGE) => {
                undefined("an ERASEPAGE that is not the address of a page of the flash")
            }
            ERASEPAGE => self.erase(Operation::ErasePage { address: value }, bus),
            // "No operation", and of the counters "Register is writable, but
            // only to '0'."
            ERASEALL | ERASEUICR if value == 0 => Ok(()),
            IHIT if value == 0 => {
                self.counters.hits.store(0, Relaxed);
                Ok(())
            }
            IMISS if value == 0 => {
                self.counters.misses.store(0, Relaxed);
                Ok(())
            }
            ERASEALL if value == 1 => self.erase(Operation::EraseAll, bus),
            ERASEALL => undefined("a reserved value of ERASEALL"),
            ICACHECNF => {
                self.icachecnf = value & (CACHEEN | CACHEPROFEN);
                self.flash_tell(bus);
                Ok(())
            }
            IHIT | IMISS => undefined("a write of other than 0 to a counter of the cache"),
            offset => {
                let write = self.acl.write(offset, value, self.flash, bus.cycle);
                write.unwrap_or_else(|| Err(self.registers.no_model(address)))
            }
        }
    }
}

impl Behaviour for Nvmc {
    fn reset(&mut self, initial: &Self, _: Reset, bus: &mut BusCx) {
        let writes = std::mem::take(&mut self.writes);
        *self = Nvmc { interrupted: self.operation.is_some(), writes, ..initial.clone() };
        self.counters.hits.store(0, Relaxed);
        self.counters.misses.store(0, Relaxed);
        self.flash_tell(bus);
    }
}

/// Run the operations that the registers start.
pub(crate) async fn run(cx: Cx<Nvmc>) {
    if cx.regs(|nvmc| nvmc.interrupted) {
        cx.fault(PeripheralFault::Undefined {
            what: "the contents of the flash after a reset during a write or an erase",
        });
    }
    loop {
        if let Some(operation) = cx.regs(|nvmc| nvmc.operation) {
            perform(&cx, operation).await;
        } else if cx.regs(|nvmc| std::mem::take(&mut nvmc.waiting)) {
            let access = cx.deferred().await;
            let answer = cx.bus_read(access.addr, access.size).await;
            cx.answer(access, Ok(answer.expect("the memories are open")));
        } else {
            cx.written().await;
        }
    }
}

async fn perform(cx: &Cx<Nvmc>, operation: Operation) {
    let mut held = 0;
    if let Operation::Write { address, .. } = operation {
        held = cx.bus_read(address, Size::Word).await.expect("the memories are open");
        if let Err(fault) = cx.regs(|nvmc| nvmc.writes_count(address, held)) {
            cx.fault(fault);
        }
    }
    let end = cx.access(|nvmc, bus| {
        for (first, _) in [nvmc.flash, nvmc.uicr] {
            bus.memory(MemoryRequest::Close(first));
        }
        bus.clock.edge_at_or_after(bus.time() + operation.time())
    });
    cx.until(end).await;
    cx.access(|nvmc, bus| nvmc.finish(operation, held, bus));
}
