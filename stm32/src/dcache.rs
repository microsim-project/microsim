//! DCACHE1, the data cache of the STM32U5: RM0456 rev 7 chapter 9.
//!
//! It is between the core and the external memory at 0x6000_0000 to
//! 0xAFFF_FFFF, for the core's fetches from there too (section 9.4).
//!
//! Firmware can enable it, invalidate it, and clean and invalidate a range, and
//! its flags and interrupt follow. It has the 2 ways of 128 lines of 16 bytes
//! of table 89, and notes what the core has read into them, as [`Lines`].
//!
//! Whether an access is cacheable depends on the attributes that the MPU gives
//! the memory (section 9.4.5), which the model does not hear. So it never
//! answers from the cache: a read always reaches the memory, and takes as long.
//! It would only read something else from the cache if the memory has changed
//! since, as after a program of the external flash without an invalidation.
//! Such a read is a fault. The model notes the bytes that were read, and not
//! the others of their lines, which the cache fills too.
//!
//! It invalidates its lines after a reset, when CACHEINV is set and when EN is
//! cleared, with BUSYF set until it is done, which sets BSYENDF. That EN sets
//! BUSYF is the ICACHE's behaviour (section 8.4.5) and what ST's
//! `HAL_DCACHE_Disable` waits for. Chapter 9 only has the lines invalid then.
//!
//! A write by the core goes to the memory at once, and to the line that has the
//! address. That is what the default attributes of OCTOSPI1's window ask for,
//! "WT RA" (DDI 0553B.z table B8-1). So no line is ever dirty, a clean writes
//! nothing, and ERRF is never set. The windows of the FSMC and OCTOSPI2, from
//! 0x6000_0000 to 0x7FFF_FFFF, are "WBWA RA" by default, and the MPU can give
//! any window write-back. The memory would then have the data later. The model
//! does not notice a program that depends on that, such as one whose DMA reads
//! what the core wrote without a clean.
// TODO: measure on hardware how long an invalidation and a command take, which
// no document says.
//!
//! Not modelled, and a fault: the hit and miss monitors, CACHEINV and STARTCMD
//! where the manual does not have them set, reserved bits, and accesses
//! narrower than a word, of which the manual says nothing.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};

use crate::{
    Context, Description, Gate, ModelledRegister, Names, PeripheralDescription, Shared, u5,
};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const SR: u32 = 0x04;
    pub const IER: u32 = 0x08;
    pub const FCR: u32 = 0x0C;
    pub const RHMONR: u32 = 0x10;
    pub const RMMONR: u32 = 0x14;
    pub const WHMONR: u32 = 0x20;
    pub const WMMONR: u32 = 0x24;
    pub const CMDRSADDRR: u32 = 0x28;
    pub const CMDREADDRR: u32 = 0x2C;
}

// DCACHE_CR, section 9.7.1.
pub const EN: u32 = 1 << 0;
pub const CACHEINV: u32 = 1 << 1;
pub const CACHECMD: u32 = 0b111 << 8;
pub const STARTCMD: u32 = 1 << 11;
/// RHITMEN, RMISSMEN, WHITMEN and WMISSMEN.
pub const MONITORS: u32 = 0b11 << 16 | 0b11 << 20;
/// RHITMRST, RMISSMRST, WHITMRST and WMISSMRST.
pub const MONITOR_RESETS: u32 = 0b11 << 18 | 0b11 << 22;
pub const HBURST: u32 = 1 << 31;

/// The values of CACHECMD, of which the third does what the others do.
pub const CLEAN: u32 = 0b001 << 8;
pub const INVALIDATE: u32 = 0b010 << 8;

// DCACHE_SR, section 9.7.2. DCACHE_IER and DCACHE_FCR have the bits of
// BSYENDF, ERRF and CMDENDF at the same places (sections 9.7.3 and 9.7.4).
pub const BUSYF: u32 = 1 << 0;
pub const BSYENDF: u32 = 1 << 1;
pub const ERRF: u32 = 1 << 2;
pub const BUSYCMDF: u32 = 1 << 3;
pub const CMDENDF: u32 = 1 << 4;
const FLAGS: u32 = BSYENDF | ERRF | CMDENDF;

/// The lines of a way: tables 89 to 91, where it is the same on all chips.
const SETS: usize = 128;
/// The most ways, and the most bytes of a line.
const MOST_WAYS: usize = 4;
const MOST_BYTES: usize = 32;

/// How a chip's DCACHE1 is made.
#[derive(Clone, Copy, Debug)]
struct Geometry {
    ways: usize,
    /// The bytes of a line.
    line: usize,
}

impl Geometry {
    /// Table 89: 4 Kbytes.
    const SMALL: Geometry = Geometry { ways: 2, line: 16 };
    /// Table 90: 16 Kbytes, on the STM32U59x and STM32U5Ax.
    const LARGE: Geometry = Geometry { ways: 4, line: 32 };

    /// The tag and the index of `addr`, and its place in the line.
    fn split(self, addr: u32) -> (u32, usize, usize) {
        let addr = addr as usize;
        ((addr / (SETS * self.line)) as u32, addr / self.line % SETS, addr % self.line)
    }

    /// The address of a line with `tag` at `index`.
    fn address(self, tag: u32, index: usize) -> u32 {
        ((tag as usize * SETS + index) * self.line) as u32
    }
}

/// The cycles that an invalidation or a command takes: a stand-in, one for each
/// of the lines of a way.
pub const DURATION: u64 = SETS as u64;

/// One of the registers, with its reset value.
const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(reset) }
}

/// The registers of DCACHE1, with the reset values of section 9.7.
pub const REGISTERS: &[ModelledRegister] = &[
    register("CR", reg::CR, 0),
    register("SR", reg::SR, BUSYF),
    register("IER", reg::IER, 0),
    register("FCR", reg::FCR, 0),
    register("RHMONR", reg::RHMONR, 0),
    register("RMMONR", reg::RMMONR, 0),
    register("WHMONR", reg::WHMONR, 0),
    register("WMMONR", reg::WMMONR, 0),
    register("CMDRSADDRR", reg::CMDRSADDRR, 0),
    register("CMDREADDRR", reg::CMDREADDRR, 0),
];

/// A read of the external memory that the cache would answer with other data.
pub const STALE: &str = "a read of external memory that has changed since DCACHE1 cached it, \
                         without an invalidation. The model does not know whether the MPU has it \
                         cacheable";

/// A line of the cache.
#[derive(Clone, Copy, Debug, Default)]
struct Line {
    /// The address over the size of a way, if the line is valid.
    tag: Option<u32>,
    /// The bytes that the core has read.
    bytes: [Option<u8>; MOST_BYTES],
}

/// The lines that an address may be in.
#[derive(Clone, Copy, Debug, Default)]
struct Set {
    ways: [Line; MOST_WAYS],
    /// The pLRU-t of section 9.4.6, which points at the way that the next
    /// refill takes: whether that is in the upper half of the ways, and in each
    /// half, whether it is the upper way. Two ways have no halves, and it
    /// points at the one that was used longest ago.
    upper: bool,
    last: [bool; MOST_WAYS / 2],
}

impl Set {
    /// The way that the next refill takes.
    fn next(&self, ways: usize) -> usize {
        let half = if ways > 2 { usize::from(self.upper) } else { 0 };
        2 * half + usize::from(self.last[half])
    }

    /// `way` is used: point away from it.
    fn touch(&mut self, way: usize) {
        self.upper = way < 2;
        self.last[way / 2] = way.is_multiple_of(2);
    }
}

/// What the cache holds of what the core has read, while it is enabled.
#[derive(Clone, Debug)]
pub struct Lines {
    geometry: Geometry,
    is_enabled: bool,
    /// None while no line is valid.
    sets: Vec<Set>,
}

impl Default for Lines {
    fn default() -> Lines {
        Lines::new(Geometry::SMALL)
    }
}

impl Lines {
    fn new(geometry: Geometry) -> Lines {
        Lines { geometry, is_enabled: false, sets: Vec::new() }
    }

    /// Whether the cache takes reads.
    pub fn is_enabled(&self) -> bool {
        self.is_enabled
    }

    /// Take note of a read by the core of `size` bytes at `addr`, up to a word,
    /// for which the memory has `value`. Fails if the cache has other data.
    pub fn read(&mut self, addr: u32, size: usize, value: u32) -> Result<(), PeripheralFault> {
        if !self.is_enabled {
            return Ok(());
        }
        if self.sets.is_empty() {
            self.sets = vec![Set::default(); SETS];
        }
        let (tag, index, first) = self.geometry.split(addr);
        let set = &mut self.sets[index];
        let way = set.ways.iter().position(|line| line.tag == Some(tag)).unwrap_or_else(|| {
            let next = set.next(self.geometry.ways);
            set.ways[next] = Line { tag: Some(tag), bytes: [None; MOST_BYTES] };
            next
        });
        set.touch(way);
        let bytes = set.ways[way].bytes[first..first + size].iter_mut();
        for (cached, new) in bytes.zip(value.to_le_bytes()) {
            if *cached.get_or_insert(new) != new {
                return unmodelled(STALE);
            }
        }
        Ok(())
    }

    /// Take note of a write by the core of the `size` lowest bytes of `value`
    /// to `addr`, which goes into a line that has them.
    pub fn write(&mut self, addr: u32, size: usize, value: u32) {
        let (tag, index, first) = self.geometry.split(addr);
        let Some(set) = self.sets.get_mut(index) else { return };
        for line in set.ways.iter_mut().filter(|line| line.tag == Some(tag)) {
            for (cached, new) in line.bytes[first..first + size].iter_mut().zip(value.to_le_bytes())
            {
                *cached = Some(new);
            }
        }
    }

    /// Lose the lines, as a confirmed tamper has them erased (section 64.4.2,
    /// table 644).
    pub fn erase(&mut self) {
        self.sets.clear();
    }

    /// Invalidate the lines whose address is in `first` to `last`.
    fn invalidate(&mut self, first: u32, last: u32) {
        let geometry = self.geometry;
        for (index, set) in self.sets.iter_mut().enumerate() {
            for line in &mut set.ways {
                let is_in = |tag| (first..=last).contains(&geometry.address(tag, index));
                line.tag = line.tag.filter(|&tag| !is_in(tag));
            }
        }
    }
}

/// Add DCACHE1.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("DCACHE1 has one interrupt") };
    let is_large = cx.shared.u5.line == u5::Line::U595;
    let geometry = if is_large { Geometry::LARGE } else { Geometry::SMALL };
    cx.shared.u5.dcache = Lines::new(geometry);
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        geometry,
        irq,
        cr: 0,
        sr: BUSYF,
        ier: 0,
        range: [0; 2],
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Do what the registers ask for, after an invalidation as at each reset.
async fn behaviour(cx: Cx<Regs>) {
    cx.access(|regs, bus| bus.shared_mut::<Shared>().u5.dcache = Lines::new(regs.geometry));
    cx.running().await;
    loop {
        while cx.regs(|regs| regs.sr & (BUSYF | BUSYCMDF) == 0) {
            cx.written().await;
        }
        cx.clocks(DURATION).await;
        cx.regs(|regs| {
            for (busy, ended) in [(BUSYF, BSYENDF), (BUSYCMDF, CMDENDF)] {
                if regs.sr & busy != 0 {
                    regs.sr = regs.sr & !busy | ended;
                }
            }
        });
    }
}

/// DCACHE1's registers.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    geometry: Geometry,
    irq: u32,
    cr: u32,
    sr: u32,
    ier: u32,
    /// DCACHE_CMDRSADDRR and DCACHE_CMDREADDRR.
    range: [u32; 2],
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    /// The offset of an access of `size` at `addr`.
    fn offset(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return unmodelled("DCACHE1 with its clock disabled in RCC");
        }
        match size {
            Size::Word => Ok(addr - self.base),
            _ => unmodelled("an access to DCACHE1 narrower than a word"),
        }
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & MONITORS != 0 {
            return unmodelled("the hit and miss monitors of DCACHE1");
        }
        let bits = EN | CACHEINV | CACHECMD | STARTCMD | MONITOR_RESETS | HBURST;
        if value & !bits != 0 || value & CACHECMD > CLEAN | INVALIDATE {
            return unmodelled("a reserved bit or command of DCACHE_CR");
        }
        let (changes, was_on) = (self.cr ^ value, self.cr & EN != 0);
        let is_busy = self.sr & (BUSYF | BUSYCMDF) != 0;
        if changes & HBURST != 0 && was_on {
            return unmodelled("changing DCACHE_CR's HBURST while the cache is enabled");
        }
        if changes & CACHECMD != 0 && self.sr & BUSYCMDF != 0 {
            return unmodelled("changing DCACHE_CR's CACHECMD while a command runs");
        }
        let lines = &mut cx.shared_mut::<Shared>().u5.dcache;
        let is_disabled = was_on && value & EN == 0;
        if value & STARTCMD != 0 {
            // Section 9.7.1: "Can be set by software, only when EN = 1,
            // BUSYCMDF = 0, BUSYF = 0 and CACHECMD = 0b001, 0b010 or 0b011."
            let is_allowed = was_on && !is_disabled && !is_busy && value & CACHEINV == 0;
            if !is_allowed || value & CACHECMD == 0 {
                return unmodelled("STARTCMD where section 9.7.1 of RM0456 does not have it set");
            }
            self.sr |= BUSYCMDF;
            if value & INVALIDATE != 0 {
                lines.invalidate(self.range[0], self.range[1]);
            }
        }
        if value & CACHEINV != 0 && !was_on {
            // Section 9.7.1: "Can be set by software, only when EN = 1."
            return unmodelled("CACHEINV of DCACHE_CR while the cache is disabled");
        }
        if value & CACHEINV != 0 || is_disabled {
            if is_busy {
                return unmodelled("invalidating DCACHE1 while it is busy");
            }
            self.sr |= BUSYF;
            lines.sets.clear();
        }
        lines.is_enabled = value & EN != 0;
        // Section 9.7.1 has both "cleared by hardware".
        self.cr = value & !(CACHEINV | STARTCMD);
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match self.offset(addr, size, cx)? {
            reg::CR => Ok(self.cr),
            reg::SR => Ok(self.sr),
            reg::IER => Ok(self.ier),
            reg::CMDRSADDRR => Ok(self.range[0]),
            reg::CMDREADDRR => Ok(self.range[1]),
            // Write-only, and the monitors, which are off.
            reg::FCR | reg::RHMONR | reg::RMMONR | reg::WHMONR | reg::WMMONR => Ok(0),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match self.offset(addr, size, cx)? {
            reg::CR => self.cr_write(value, cx)?,
            // Read-only.
            reg::SR | reg::RHMONR | reg::RMMONR | reg::WHMONR | reg::WMMONR => {}
            reg::IER | reg::FCR if value & !FLAGS != 0 => {
                return unmodelled("a reserved bit of DCACHE_IER or DCACHE_FCR");
            }
            reg::IER => self.ier = value,
            reg::FCR => self.sr &= !value,
            reg::CMDRSADDRR | reg::CMDREADDRR if self.sr & BUSYCMDF != 0 => {
                return unmodelled("changing the range of a command of DCACHE1 that runs");
            }
            // The bits below a line are reserved: 3 to 0, and "bit 4 is
            // reserved on the STM32U59x/5Ax/5Fx/5Gx" (sections 9.7.9 and
            // 9.7.10). ST's HAL writes the address of the last byte, which has
            // them set.
            reg::CMDRSADDRR => self.range[0] = value & !(self.geometry.line as u32 - 1),
            reg::CMDREADDRR => self.range[1] = value & !(self.geometry.line as u32 - 1),
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// Table 93: each flag with its enable bit requests the one interrupt.
    fn interrupts(&self, _: u64) -> u64 {
        if self.sr & self.ier != 0 { 1 << self.irq } else { 0 }
    }
}

#[cfg(test)]
mod tests;
