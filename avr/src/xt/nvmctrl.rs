//! The controller of the non-volatile memories, which the program writes flash,
//! the EEPROM and the user row through. DS40002204A chapter 9.
//!
//! A store to one of these memories goes to the page buffer, which they share,
//! as "a binary AND operation between the new and the previous content". It
//! leaves its address in ADDR, which says what the next command is for. A
//! command, written to CTRLA under CCP, then writes the page of ADDR, erases
//! it, or does both. In the EEPROM and the user row it does so to the bytes
//! that were stored alone.
//!
//! An operation on flash halts the CPU. During one on the EEPROM the program
//! runs on, and a load from the EEPROM or the user row waits for it. The times
//! are parameters of the chip's description, tPROG.
//!
//! The page buffer is cleared by a reset, after every operation, by the command
//! PBC and as the chip sleeps. An operation in progress as the chip goes to
//! standby or power-down mode keeps the clock on until it is over (section
//! 9.3.5): see [`super::chip`].
//!
//! # Sections
//!
//! The fuses BOOTEND and APPEND divide flash into the sections BOOT, APPCODE
//! and APPDATA. Code can only write to a section after its own, and code in
//! APPDATA not to the EEPROM either. With both fuses at 0, as shipped, all of
//! flash is BOOT, so the program cannot write it. A command against that sets
//! WRERROR and does nothing else, as does one after stores to different
//! memories or sections.
//!
//! BOOTLOCK, once the program has left the BOOT section, has that read as 0,
//! for loads and fetches: the chip's memory does that.
//!
//! # After a power-on reset
//!
//! On a chip with the fuse TOUTDIS, that fuse at 0 and PA0 not the UPDI pin,
//! EEBUSY and FBUSY are set for 768 cycles of OSCULP32K after a power-on reset.
//! They have to read 0 "before the page buffer can be filled or NVM commands
//! can be issued" (DS40002205A section 6.10.4.5), so that either faults.
//!
//! # Errata
//!
//! With [`Erratum::NvmctrlCommand`] CTRLA may hold anything after a reset. A
//! read of it before the first write is a finding, and gives 0.
//!
//! # Not modelled
//!
//! These fault: the command CHER, which erases the program that gives it, and a
//! reset during an operation, which aborts it.
//!
//! # Not settled
//!
//! - Whether a load from flash waits while the EEPROM is written. "Reading any
//!   of the arrays while a write or erase is in progress will result in a bus
//!   wait" (section 9.3.2.1), but "the CPU can continue executing code", which
//!   comes from flash. In the model it does not wait.
//! - What WRERROR leaves in the page buffer. The model clears it.
//! - Whether EEREADY is set before the first command. "This flag is set
//!   continuously as long as the EEPROM is not busy" (section 9.5.5), but "the
//!   interrupt must not be enabled before triggering an NVM command, as the
//!   EEREADY flag will not be set" (section 9.5.4). Enabling it before faults.
//! - Whether chips without the fuse TOUTDIS reject writes after a power-on
//!   reset too, if PA0 is not the UPDI pin. Section 9.3.2.5 of their datasheets
//!   says so, but names that fuse, and gives no time. In the model they do not.
// TODO: test these on an ATtiny1614.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Signal, Size};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::description::{Description, Memories, ModelledRegister};
use super::errata::{Errata, Erratum};
use super::fuses::Selected;
use super::temp::Temp;

/// CTRLA, which CCP protects with the signature SPM.
pub const CTRLA: u32 = 0x00;
pub const CTRLB: u32 = 0x01;
const STATUS: u32 = 0x02;
const INTCTRL: u32 = 0x03;
const INTFLAGS: u32 = 0x04;
const DATA: u32 = 0x06;
const ADDR: u32 = 0x08;

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTRLA", offset: CTRLA, reset: Some(0) },
    ModelledRegister { name: "CTRLB", offset: CTRLB, reset: Some(0) },
    ModelledRegister { name: "STATUS", offset: STATUS, reset: Some(0) },
    ModelledRegister { name: "INTCTRL", offset: INTCTRL, reset: Some(0) },
    // EEREADY is set while the EEPROM is not busy.
    ModelledRegister { name: "INTFLAGS", offset: INTFLAGS, reset: None },
    ModelledRegister { name: "DATA", offset: DATA, reset: Some(0) },
    ModelledRegister { name: "ADDR", offset: ADDR, reset: Some(0) },
];

/// The commands. Section 9.5.1.
const CMD: u8 = 0b111;
const NONE: u8 = 0;
const WP: u8 = 1;
const ER: u8 = 2;
const ERWP: u8 = 3;
const PBC: u8 = 4;
const CHER: u8 = 5;
const EEER: u8 = 6;

/// The bits of CTRLB. Section 9.5.2.
pub const BOOTLOCK: u8 = 1 << 1;
const APCWP: u8 = 1 << 0;
/// The bits of STATUS. Section 9.5.3.
const WRERROR: u8 = 1 << 2;
const EEBUSY: u8 = 1 << 1;
const FBUSY: u8 = 1 << 0;

/// For how long PBC halts the CPU. Section 9.3.2.4.4.
const CLEAR_CYCLES: u64 = 7;

/// The core tells the controller where the instruction is that writes to it:
/// its byte address in flash.
const LOCATED: u32 = 0;
/// The core has gone to sleep in idle mode.
pub const SLEPT: Signal = Signal { number: 1, data: [0; 2] };

/// What tells the controller that the instruction at the word `pc` writes to
/// it.
pub fn located(pc: u32) -> Signal {
    Signal { number: LOCATED, data: [pc * 2, 0] }
}

/// How long the operations take. Table 36-38.
#[derive(Clone, Copy, Debug)]
pub struct Times {
    pub write: Time,
    pub erase: Time,
    pub erase_write: Time,
    pub eeprom_erase: Time,
}

/// The sections of flash. Section 9.3.1.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Section {
    Boot,
    Code,
    Data,
}

/// Where the sections end, as offsets in flash. Those that the fuses do not
/// divide off are empty.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sections {
    pub boot: u32,
    pub code: u32,
}

impl Sections {
    fn of(self, offset: u32) -> Section {
        if offset < self.boot {
            Section::Boot
        } else if offset < self.code {
            Section::Code
        } else {
            Section::Data
        }
    }
}

/// What a store or a command is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Area {
    Flash(Section),
    Eeprom,
    UserRow,
}

/// An operation in progress.
#[derive(Clone, Debug)]
struct Operation {
    /// What of each memory it erases, then what it writes.
    erases: Vec<(u32, u32)>,
    programs: Vec<(u32, Vec<u8>)>,
    ends: Time,
    halts: bool,
}

/// The registers and the page buffer.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    irq: u32,
    memories: Memories,
    page: u16,
    sections: Sections,
    times: Times,
    /// The page buffer, and which bytes of it were stored to.
    buffer: Vec<(u8, bool)>,
    /// What the stores since it was cleared were to, and whether that is
    /// several things.
    stored: Option<(Area, bool)>,
    temp: Temp,
    ctrla: u8,
    /// Whether CTRLA may hold another value than `ctrla`, as nothing has
    /// written it since the reset.
    is_doubtful: bool,
    ctrlb: u8,
    error: bool,
    enabled: bool,
    /// A command was given since the last reset.
    commanded: bool,
    data: u16,
    addr: u16,
    /// Where the instruction is that writes to the controller.
    from: u32,
    operation: Option<Operation>,
    /// The CPU waits for the operation.
    waits: bool,
    /// The cycle at which the last operation ended.
    ended: u64,
    /// The last reset came during an operation.
    aborted: bool,
    /// The time since the power-on reset in which writes are blocked is not
    /// over.
    blocked: bool,
}

pub type Nvmctrl = Async<Regs>;

/// The controller at `base` of the memories of `device`, whose sections the
/// fuses have `selected`, requesting `irq`. `block` is for how long it blocks
/// writes after a power-on reset.
pub fn new(
    base: u16,
    irq: u32,
    device: &Description,
    selected: &Selected,
    times: Times,
    block: Option<Time>,
    errata: Errata,
) -> Nvmctrl {
    let regs = Regs {
        base: base.into(),
        irq,
        memories: device.memories,
        page: device.page,
        sections: selected.sections,
        times,
        buffer: vec![(0xFF, false); device.page.into()],
        stored: None,
        temp: Temp::default(),
        ctrla: 0,
        is_doubtful: errata.has(Erratum::NvmctrlCommand),
        ctrlb: 0,
        error: false,
        enabled: false,
        commanded: false,
        data: 0,
        addr: 0,
        from: 0,
        operation: None,
        waits: false,
        ended: 0,
        aborted: false,
        blocked: false,
    };
    Async::new(regs, move |cx: Cx<Regs>| async move {
        cx.access(Regs::check);
        if let (Some(block), None | Some((Reset::PowerOn, _))) = (block, cx.last_reset()) {
            cx.regs(|regs| regs.blocked = true);
            if cx.running_since().is_none() {
                cx.running().await;
            }
            let now = cx.now();
            let ends = cx.nets(|_, clock| clock.time_of_edge(now)) + block;
            wait_until(&cx, ends).await;
            cx.regs(|regs| regs.blocked = false);
        }
        loop {
            while !cx.regs(|regs| regs.is_busy()) {
                cx.written().await;
            }
            wait_until(&cx, cx.access(Regs::begin)).await;
            cx.access(Regs::finish);
        }
    })
}

/// Wait for the first edge of the clock at or after `time`, also if the clock
/// changes until then.
async fn wait_until(cx: &Cx<Regs>, time: Time) {
    loop {
        let edge = cx.nets(|_, clock| clock.edge_at_or_after(time));
        if first([cx.until(edge), cx.clock_changed()]).await.0 == 0 {
            return;
        }
    }
}

impl Regs {
    /// When the operation in progress ends.
    pub fn busy_until(&self) -> Option<Time> {
        self.operation.as_ref().map(|operation| operation.ends)
    }

    fn area(&self, addr: u16) -> Option<Area> {
        let Memories { flash, eeprom, user_row, .. } = self.memories;
        if let Some(offset) = flash.offset(addr) {
            return Some(Area::Flash(self.sections.of(offset as u32)));
        }
        let eeprom = eeprom.offset(addr).map(|_| Area::Eeprom);
        eeprom.or_else(|| user_row.offset(addr).map(|_| Area::UserRow))
    }

    /// The size of a page of `area`. One of EEPROM is half as long as one of
    /// flash: section 6.5.
    ///
    /// "The User Row is one extra page of EEPROM" (section 9.3.1.3), but that
    /// of the ATtiny3224, ATtiny3226 and ATtiny3227 has 32 bytes, half of one,
    /// by the overview of DS40002345B and the ATDFs.
    fn page_of(&self, area: Area) -> u16 {
        match area {
            Area::Flash(_) => self.page,
            Area::UserRow => self.memories.user_row.size,
            _ => self.page / 2,
        }
    }

    /// Whether a store to a memory or a command is one that the controller
    /// takes.
    fn is_ready(&self) -> Result<(), PeripheralFault> {
        if !self.blocked {
            return Ok(());
        }
        Err(PeripheralFault::Undefined {
            what: "a store to flash, the EEPROM or the user row, or a command, in the 768 cycles \
                   of OSCULP32K after a power-on reset in which NVMCTRL blocks writes \
                   (FUSE.SYSCFG0.TOUTDIS)",
        })
    }

    /// Take a store to a memory. Section 9.3.2.2.
    fn store(&mut self, addr: u16, value: u8, area: Area) -> Result<(), PeripheralFault> {
        self.is_ready()?;
        if self.operation.is_some() {
            return Err(PeripheralFault::Undefined {
                what: "a store to flash, the EEPROM or the user row while the EEPROM is busy \
                       (NVMCTRL.STATUS.EEBUSY)",
            });
        }
        let offset = usize::from(addr % self.page_of(area));
        let (byte, is_stored) = &mut self.buffer[offset];
        *byte &= value;
        *is_stored = true;
        let mixes = self.stored.is_some_and(|(before, mixes)| mixes || before != area);
        self.stored = Some((area, mixes));
        self.addr = addr;
        Ok(())
    }

    fn buffer_clear(&mut self) {
        self.buffer.fill((0xFF, false));
        self.stored = None;
    }

    /// Whether the code that writes to the controller may change `area`.
    fn may_change(&self, area: Area) -> bool {
        let from = self.sections.of(self.from);
        match area {
            Area::Flash(Section::Boot) => false,
            Area::Flash(Section::Code) => from == Section::Boot && self.ctrlb & APCWP == 0,
            Area::Flash(Section::Data) | Area::Eeprom | Area::UserRow => from != Section::Data,
        }
    }

    /// Do the command `command`.
    fn command(&mut self, command: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.is_ready()?;
        if self.operation.is_some() {
            return Err(PeripheralFault::Undefined {
                what: "a command while the EEPROM is busy (NVMCTRL.STATUS.EEBUSY)",
            });
        }
        match command {
            NONE => return Ok(()),
            WP | ER | ERWP => self.page_change(command, cx)?,
            PBC => {
                self.buffer_clear();
                cx.core_halt(CLEAR_CYCLES);
            }
            EEER if self.may_change(Area::Eeprom) => {
                let eeprom = self.memories.eeprom;
                let erases = vec![(eeprom.start.into(), eeprom.size.into())];
                self.start(erases, Vec::new(), self.times.eeprom_erase, true, cx)?;
                self.error = false;
            }
            EEER => self.refuse(),
            CHER => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a chip erase by the program (NVMCTRL.CTRLA)",
                });
            }
            _ => {
                return Err(PeripheralFault::Undefined {
                    what: "a write of the fuses by the program (NVMCTRL.CTRLA), which only UPDI \
                           can start",
                });
            }
        }
        self.commanded = true;
        Ok(())
    }

    /// End a command that is an error.
    fn refuse(&mut self) {
        self.error = true;
        self.buffer_clear();
    }

    /// Write or erase the page of ADDR, or both.
    fn page_change(&mut self, command: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(area) = self.area(self.addr) else {
            return Err(PeripheralFault::Undefined {
                what: "a page command with ADDR in no memory (NVMCTRL.CTRLA)",
            });
        };
        if self.stored.is_some_and(|(_, mixes)| mixes) || !self.may_change(area) {
            self.refuse();
            return Ok(());
        }
        self.error = false;
        // "There must be one byte written in the page buffer for the Erase Page
        // (ER) command to take effect": section 9.3.2.4.2.
        if command == ER && self.stored.is_none() {
            return Ok(());
        }
        let page = self.page_of(area);
        let start = u32::from(self.addr - self.addr % page);
        let halts = matches!(area, Area::Flash(_));
        let bytes = &self.buffer[..page.into()];
        let changes: Vec<(u32, Vec<u8>)> = if halts {
            vec![(start, bytes.iter().map(|&(byte, _)| byte).collect())]
        } else {
            let stored = (start..).zip(bytes).filter(|(_, (_, is_stored))| *is_stored);
            stored.map(|(addr, &(byte, _))| (addr, vec![byte])).collect()
        };
        let erases = changes.iter().map(|(addr, bytes)| (*addr, bytes.len() as u32));
        let erases = if command == WP { Vec::new() } else { erases.collect() };
        let programs = if command == ER { Vec::new() } else { changes };
        let time = match command {
            WP => self.times.write,
            ER => self.times.erase,
            _ => self.times.erase_write,
        };
        self.start(erases, programs, time, halts, cx)
    }

    /// Start an operation that takes `time`, and halts the CPU if `halts`.
    fn start(
        &mut self,
        erases: Vec<(u32, u32)>,
        programs: Vec<(u32, Vec<u8>)>,
        time: Time,
        halts: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if halts {
            cx.defer()?;
            self.waits = true;
        }
        self.operation = Some(Operation { erases, programs, ends: cx.time() + time, halts });
        self.buffer_clear();
        Ok(())
    }

    /// Whether the last reset was one that is modelled.
    fn check(&mut self, cx: &mut BusCx) {
        if self.aborted {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a reset while flash or the EEPROM is written or erased, which aborts that",
            });
        }
    }

    /// Have loads from the EEPROM and the user row wait if the CPU runs on
    /// during the operation. When that ends.
    fn begin(&mut self, cx: &mut BusCx) -> Time {
        let operation = self.operation.as_ref().expect("one was started");
        if !operation.halts {
            cx.memory(MemoryRequest::Close(self.memories.eeprom.start.into()));
        }
        operation.ends
    }

    /// The operation is over: change the memory, and let the CPU go on.
    fn finish(&mut self, cx: &mut BusCx) {
        let Some(operation) = self.operation.take() else { return };
        for (addr, len) in operation.erases {
            cx.memory(MemoryRequest::Erase { addr, len });
        }
        for (addr, data) in operation.programs {
            cx.memory(MemoryRequest::Program { addr, data });
        }
        if !operation.halts {
            cx.memory(MemoryRequest::Open(self.memories.eeprom.start.into()));
        }
        if std::mem::take(&mut self.waits) {
            cx.answer(Ok(0));
        }
        self.ended = cx.cycle;
    }

    fn is_busy(&self) -> bool {
        self.operation.is_some()
    }
}

impl MemoryMapped for Regs {
    /// A load from the EEPROM or the user row comes here while they are busy.
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let Some(offset) = addr.checked_sub(self.base).filter(|&offset| offset < 0x100) else {
            cx.defer()?;
            self.waits = true;
            return Ok(0);
        };
        let is_high = offset & 1 != 0;
        let value = match offset {
            CTRLA => {
                if self.is_doubtful {
                    let by = "a read of NVMCTRL.CTRLA before the first command, whose reset value \
                              an erratum has as anything,";
                    cx.report(Finding::erratum(cx.time(), by));
                }
                self.ctrla
            }
            CTRLB => self.ctrlb,
            STATUS => {
                let error = if self.error { WRERROR } else { 0 };
                let blocked = if self.blocked { EEBUSY | FBUSY } else { 0 };
                error | blocked | if self.is_busy() { EEBUSY } else { 0 }
            }
            INTCTRL => self.enabled.into(),
            INTFLAGS => (!self.is_busy() && !self.blocked).into(),
            _ if offset & !1 == DATA => self.temp.read(self.data, is_high),
            _ if offset & !1 == ADDR => self.temp.read(self.addr, is_high),
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    /// The chip lets a write of CTRLA through only while CCP allows it.
    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        if let Some(area) = self.area(addr as u16) {
            return self.store(addr as u16, value, area);
        }
        let offset = addr - self.base;
        let is_high = offset & 1 != 0;
        match offset {
            CTRLA => {
                (self.ctrla, self.is_doubtful) = (value & CMD, false);
                self.command(value & CMD, cx)?;
            }
            CTRLB => {
                // "This bit can be written from the boot section only."
                let is_boot = self.sections.of(self.from) == Section::Boot;
                let bits = if is_boot { BOOTLOCK | APCWP } else { APCWP };
                self.ctrlb |= value & bits;
            }
            // Read-only. The flag is set for as long as the EEPROM is ready.
            STATUS | INTFLAGS => {}
            INTCTRL => {
                if value & 1 != 0 && !self.commanded {
                    return Err(PeripheralFault::Undefined {
                        what: "the EEPROM ready interrupt enabled before any command \
                               (NVMCTRL.INTCTRL), which it must not be",
                    });
                }
                self.enabled = value & 1 != 0;
            }
            _ if offset & !1 == DATA => {
                self.data = self.temp.write(value, is_high).unwrap_or(self.data);
            }
            _ if offset & !1 == ADDR => {
                self.addr = self.temp.write(value, is_high).unwrap_or(self.addr);
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.enabled && !self.is_busy() && cycle > self.ended;
        u64::from(requested) << self.irq
    }

    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal.number == LOCATED {
            self.from = signal.data[0];
        } else {
            self.buffer_clear();
        }
        Ok(())
    }

    fn sleep(&mut self, _: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.buffer_clear();
        Ok(false)
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        let aborted = self.is_busy();
        self.clone_from(initial);
        self.aborted = aborted;
    }
}

#[cfg(test)]
mod tests;
