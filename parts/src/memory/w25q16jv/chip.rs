//! What the chip does with its instructions.

use std::iter;
use std::ops::Range;

use microsim_core::ComponentFault;
use microsim_core::pin::In;
use microsim_core::sim::task::Signal;
use microsim_core::sim::{State, TaskCx, Time};
use microsim_proto::spi::{Clock, Deselected, Target};

use super::protection::{BLOCK, Locks, SECTOR, is_protected};
use super::{Cycles, PAGE, Part, QUAD_ENABLE, READ_CLOCK, SIZE, Stored, WRITE_DESELECT};

/// The manufacturer ID of Winbond, MF7 to MF0, and the device ID, ID7 to ID0,
/// of the instructions ABh, 90h, 92h and 94h: page 19.
const MANUFACTURER: u8 = 0xEF;
const DEVICE: u8 = 0x14;

// Status Register-1, page 11.
const BUSY: u8 = 1 << 0;
const WEL: u8 = 1 << 1;
const SRP: u8 = 1 << 7;
// Status Register-2, page 14.
const SRL: u8 = 1 << 0;
/// LB1 to LB3.
const LB: [u8; 3] = [1 << 3, 1 << 4, 1 << 5];
const ALL_LB: u8 = LB[0] | LB[1] | LB[2];

/// The bits of the status registers that can be written: pages 11 to 15.
const WRITABLE: [u8; 3] = [0xFC, 0x7B, 0x64];

/// The sizes of the blocks that 52h and D8h erase.
const HALF_BLOCK: usize = BLOCK / 2;

const NOT_QUAD: &str = "what a W25Q16JV does with an instruction on four data lines while Quad \
                        Enable is 0";
const BEYOND: &str = "a program or an erase of a W25Q16JV beyond its memory";
const MODE_BITS: &str = "what a W25Q16JV does with mode bits that are neither Fxh nor Axh";
const NOT_FXH: &str = "what a W25Q16JV does with mode bits other than Fxh in an instruction that \
                       has no continuous read";

/// The data lines of a part of an instruction.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Lines {
    One,
    Two,
    Four,
}

/// What the chip is busy with.
#[derive(Clone, Copy)]
struct Write {
    until: Time,
    /// Whether Erase / Program Suspend (75h) suspends it.
    can_suspend: bool,
}

/// The chip while it has power.
pub struct Chip {
    cx: TaskCx,
    spi: Target,
    wp: In,
    hold: In,
    part: Part,
    id: u64,
    cycles: Cycles,
    /// The clock that Read Data (03h) needs.
    read_clock: Clock,
    write_deselect: Time,
    stored: State<Stored>,
    /// Raised when a write begins.
    writes: Signal,
    /// The status registers as they are in effect, without BUSY and WEL.
    status: [u8; 3],
    is_write_enabled: bool,
    /// Volatile SR Write Enable (50h) came before.
    is_volatile_enabled: bool,
    /// The last instruction was Enable Reset (66h).
    is_reset_enabled: bool,
    /// The last Fast Read Quad I/O left the chip in continuous read: the next
    /// instruction has no code.
    is_continuous: bool,
    /// The section that Fast Read Quad I/O wraps in.
    wrap: Option<usize>,
    locks: Locks,
    is_down: bool,
    /// Until when the chip takes nothing.
    deaf_until: Time,
    write: Option<Write>,
}

impl Chip {
    pub fn new(
        cx: TaskCx,
        spi: Target,
        [wp, hold]: [In; 2],
        part: Part,
        id: u64,
        stored: State<Stored>,
        writes: Signal,
    ) -> Chip {
        let none = Clock { high: Time::ZERO, low: Time::ZERO };
        Chip {
            cx,
            spi,
            wp,
            hold,
            part,
            id,
            cycles: Cycles::MAX,
            read_clock: none,
            write_deselect: Time::ZERO,
            stored,
            writes,
            status: [0; 3],
            is_write_enabled: false,
            is_volatile_enabled: false,
            is_reset_enabled: false,
            is_continuous: false,
            wrap: None,
            locks: Locks::ALL,
            is_down: false,
            deaf_until: Time::ZERO,
            write: None,
        }
    }

    pub fn with_timing(self, cycles: Cycles, read_clock: Clock, write_deselect: Time) -> Chip {
        Chip { cycles, read_clock, write_deselect, ..self }
    }

    pub async fn run(mut self) {
        if self.stored.get(|stored| stored.writing_until.is_some()) {
            let what = "a write that a loss of power cut short";
            self.cx.fault(ComponentFault::Unmodelled { what });
        }
        self.status = self.stored.get(|stored| stored.status);
        loop {
            self.spi.select().await;
            if !self.is_quad() && self.hold.sample() == Some(false) {
                self.cx.fault(ComponentFault::Unmodelled { what: "the W25Q16JV's /HOLD" });
            }
            if self.cx.now() >= self.deaf_until {
                let _: Result<(), Deselected> = self.instruction().await;
            }
        }
    }

    fn undefined(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Undefined { what });
    }

    /// Whether QE is set.
    fn is_quad(&self) -> bool {
        self.status[1] & QUAD_ENABLE != 0
    }

    /// Whether a write still goes on. WEL drops as it ends.
    fn is_busy(&mut self) -> bool {
        if self.write.is_some_and(|write| self.cx.now() >= write.until) {
            self.write = None;
            self.is_write_enabled = false;
        }
        self.write.is_some()
    }

    // ---- the instructions ----

    /// Carry out one instruction, until /CS rises.
    async fn instruction(&mut self) -> Result<(), Deselected> {
        let was_reset_enabled = std::mem::take(&mut self.is_reset_enabled);
        if self.is_continuous {
            self.read_continued().await?;
            return Err(self.spi.ignore().await);
        }
        let code = self.spi.receive().await?;
        if self.is_down && code != 0xAB || self.is_busy() && !self.is_taken_busy(code) {
            return Err(self.spi.ignore().await);
        }
        match code {
            0x06 => self.is_write_enabled |= self.ends_after(8).await,
            0x04 => self.is_write_enabled &= !self.ends_after(8).await,
            0x50 => self.is_volatile_enabled |= self.ends_after(8).await,
            0x05 => self.status_read(0).await?,
            0x35 => self.status_read(1).await?,
            0x15 => self.status_read(2).await?,
            0x01 => self.status_write(0).await,
            0x31 => self.status_write(1).await,
            0x11 => self.status_write(2).await,
            0x03 | 0x0B | 0x3B | 0xBB | 0x6B | 0xEB => self.read(code).await?,
            0x77 => self.wrap_set().await?,
            0x02 => self.page_program(Lines::One).await?,
            0x32 => self.page_program(Lines::Four).await?,
            0x20 => self.erase(SECTOR, self.cycles.sector).await?,
            0x52 => self.erase(HALF_BLOCK, self.cycles.half_block).await?,
            0xD8 => self.erase(BLOCK, self.cycles.block).await?,
            0xC7 | 0x60 => self.chip_erase().await,
            0x44 => self.security_erase().await?,
            0x42 => self.security_program().await?,
            0x48 => self.security_read().await?,
            0x36 => self.lock_set(true).await?,
            0x39 => self.lock_set(false).await?,
            0x3D => self.lock_read().await?,
            0x7E => self.locks_set(Locks::ALL).await,
            0x98 => self.locks_set(Locks::NONE).await,
            0x9F | 0x90 | 0x92 | 0x94 | 0x4B => self.id_read(code).await?,
            0xAB => self.release().await,
            0xB9 => self.is_down |= self.ends_after(8).await,
            0x66 => self.is_reset_enabled = self.ends_after(8).await,
            0x99 => self.reset(was_reset_enabled).await,
            // Page 39: accepted only while such an operation goes on.
            0x75 if self.write.is_some_and(|write| write.can_suspend) => {
                self.cx.fault(ComponentFault::Unmodelled {
                    what: "the W25Q16JV's Erase / Program Suspend (75h)",
                });
            }
            0x5A => self.cx.fault(ComponentFault::Unmodelled {
                what: "the W25Q16JV's Read SFDP Register (5Ah)",
            }),
            // Page 40: Resume is ignored while SUS is 0, as it always is here.
            // FFh is not an instruction: see the module's documentation.
            0x75 | 0x7A | 0xFF => {}
            _ => self.undefined("what a W25Q16JV does with a code that is not an instruction"),
        }
        Err(self.spi.ignore().await)
    }

    /// Whether the chip takes the instruction `code` while it is busy.
    ///
    /// "Erase/Write In Progress (BUSY)", page 11: "the device will ignore
    /// further instructions except for the Read Status Register and
    /// Erase/Program Suspend instruction". Page 56 has a reset end "any
    /// on-going internal operations".
    fn is_taken_busy(&self, code: u8) -> bool {
        matches!(code, 0x05 | 0x35 | 0x15 | 0x75 | 0x66 | 0x99)
    }

    /// Whether /CS rises after `clocks` clocks of the instruction.
    ///
    /// Page 19: "all instructions that Write, Program or Erase must complete on
    /// a byte boundary (/CS driven high after a full 8-bits have been clocked)
    /// otherwise the instruction will be ignored."
    async fn ends_after(&mut self, clocks: u64) -> bool {
        self.spi.ignore().await;
        self.spi.clocks() == clocks
    }

    /// An address of three bytes.
    async fn address(&mut self, lines: Lines) -> Result<usize, Deselected> {
        let mut address = 0;
        for _ in 0..3 {
            address = address << 8 | usize::from(self.receive(lines).await?);
        }
        Ok(address)
    }

    async fn receive(&mut self, lines: Lines) -> Result<u8, Deselected> {
        match lines {
            Lines::One => self.spi.receive().await,
            Lines::Two => self.spi.dual_receive().await,
            Lines::Four => self.spi.quad_receive().await,
        }
    }

    async fn send(&mut self, byte: u8, lines: Lines) -> Result<(), Deselected> {
        match lines {
            Lines::One => self.spi.send(byte).await,
            Lines::Two => self.spi.dual_send(byte).await,
            Lines::Four => self.spi.quad_send(byte).await,
        }
    }

    /// Drive `lines` to a level nobody knows from here on.
    async fn send_unknown(&mut self, lines: Lines) -> Result<(), Deselected> {
        match lines {
            Lines::One => self.spi.transmit(0, 0xFF).await,
            Lines::Two => self.spi.dual_send_unknown().await,
            Lines::Four => self.spi.quad_send_unknown().await,
        }
    }

    // ---- the status registers ----

    /// "Read Status Register-1 (05h), Status Register-2 (35h) & Status
    /// Register-3 (15h)", page 23.
    async fn status_read(&mut self, which: usize) -> Result<(), Deselected> {
        loop {
            let mut status = self.status[which];
            let write = self.write;
            let (cx, enabled) = (self.cx, self.is_write_enabled);
            let load = || {
                let busy = write.is_some_and(|write| cx.now() < write.until);
                let ended = write.is_some() && !busy;
                if which == 0 {
                    status |= if busy { BUSY } else { 0 } | if enabled && !ended { WEL } else { 0 };
                }
                (status, 0, ())
            };
            self.spi.transmit_loaded(load, |()| {}).await?;
        }
    }

    /// "Write Status Register-1 (01h), Status Register-2 (31h) & Status
    /// Register-3 (11h)", pages 24 and 25. 01h may write Status Register-2 with
    /// a second byte.
    async fn status_write(&mut self, first: usize) {
        // Page 13: /WP protects the registers with SRP at 1 and SRL at 0. With
        // QE at 1 the pin is IO2 (page 7).
        let is_locked = self.status[1] & SRL != 0
            || self.status[0] & SRP != 0 && !self.is_quad() && self.wp.sample() == Some(false);
        let (bytes, is_whole) = self.data(Lines::One).await;
        let is_volatile = std::mem::take(&mut self.is_volatile_enabled);
        if !is_whole || is_locked || !self.is_write_enabled && !is_volatile {
            return;
        }
        if is_volatile && self.is_write_enabled {
            return self.undefined(
                "a write of a W25Q16JV's status registers after both Write Enable (06h) and \
                 Volatile SR Write Enable (50h)",
            );
        }
        if bytes.is_empty() || bytes.len() > if first == 0 { 2 } else { 1 } {
            return self
                .undefined("a write of a W25Q16JV's status registers with too few or many bytes");
        }
        let (mut status, written) = (self.status, first..first + bytes.len());
        for (which, byte) in (first..).zip(bytes) {
            status[which] = byte & WRITABLE[which];
        }
        // The lock bits "cannot be changed from “1” to “0”", and QE is
        // "factory fixed" for the IQ and JQ parts (page 14).
        status[1] |= self.status[1] & ALL_LB | self.part.status()[1];
        if is_volatile {
            if (status[1] ^ self.status[1]) & ALL_LB != 0 {
                return self.undefined("setting a W25Q16JV's LB3 to LB1 as volatile bits");
            }
            self.spi.deselect_set(self.write_deselect, WRITE_DESELECT);
        } else {
            self.write_begin(self.cycles.status, false);
            // Page 13: "When SRL =1 , a power-down, power-up cycle will change
            // SRL =0 state."
            let kept = [status[0], status[1] & !SRL, status[2]];
            // The others may have volatile values.
            self.stored
                .with(|stored| stored.status[written.clone()].copy_from_slice(&kept[written]));
        }
        self.status = status;
    }

    // ---- reading ----

    /// The reads of pages 26 to 31. Each address byte but the last of 03h is
    /// followed by dummy clocks.
    async fn read(&mut self, code: u8) -> Result<(), Deselected> {
        let (address, dummies, lines) = match code {
            0x03 => {
                self.spi.retime(self.read_clock, &READ_CLOCK);
                (self.address(Lines::One).await?, 0, Lines::One)
            }
            0x0B => (self.address(Lines::One).await?, 8, Lines::One),
            0x3B => (self.address(Lines::One).await?, 8, Lines::Two),
            0xBB => {
                let address = self.address(Lines::Two).await?;
                self.mode_check(Lines::Two).await?;
                (address, 0, Lines::Two)
            }
            // Pages 29 and 31: QE "must be set".
            _ if !self.is_quad() => {
                self.undefined(NOT_QUAD);
                return Ok(());
            }
            0x6B => (self.address(Lines::One).await?, 8, Lines::Four),
            _ => (self.quad_address().await?, 4, Lines::Four),
        };
        self.spi.skip(dummies).await?;
        let wrap = self.wrap.filter(|_| code == 0xEB);
        self.data_send(address, lines, wrap).await
    }

    /// The address and the mode bits of a Fast Read Quad I/O, which set whether
    /// the chip is in continuous read from here on: see the module's
    /// documentation.
    async fn quad_address(&mut self) -> Result<usize, Deselected> {
        let address = self.address(Lines::Four).await?;
        self.is_continuous = match self.spi.quad_receive().await? >> 4 {
            0xF => false,
            0xA => true,
            _ => {
                self.undefined(MODE_BITS);
                false
            }
        };
        Ok(address)
    }

    /// A Fast Read Quad I/O without its code.
    async fn read_continued(&mut self) -> Result<(), Deselected> {
        let address = match self.quad_address().await {
            Ok(address) => address,
            Err(deselected) => {
                self.undefined(
                    "which mode a W25Q16JV in continuous read is in after /CS rises before the \
                     mode bits",
                );
                return Err(deselected);
            }
        };
        self.spi.skip(4).await?;
        self.data_send(address, Lines::Four, self.wrap).await
    }

    /// Mode bits, of which the datasheet has only Fxh.
    async fn mode_check(&mut self, lines: Lines) -> Result<(), Deselected> {
        if self.receive(lines).await? >> 4 != 0xF {
            self.undefined(NOT_FXH);
        }
        Ok(())
    }

    /// The memory from `address`, within the section of `wrap` bytes that has
    /// it if there is one.
    async fn data_send(
        &mut self,
        mut address: usize,
        lines: Lines,
        wrap: Option<usize>,
    ) -> Result<(), Deselected> {
        while let Some(byte) = self.stored.get(|stored| stored.memory.get(address).copied()) {
            self.send(byte, lines).await?;
            address = match wrap {
                Some(section) => address & !(section - 1) | (address + 1) & (section - 1),
                None => address + 1,
            };
        }
        // The datasheet has no address above the memory's last, and does not
        // say that addresses wrap.
        self.send_unknown(lines).await
    }

    /// "Set Burst with Wrap (77h)", page 32: 24 dummy bits, and W7 to W0.
    async fn wrap_set(&mut self) -> Result<(), Deselected> {
        if !self.is_quad() {
            self.undefined(NOT_QUAD);
        }
        self.address(Lines::Four).await?;
        let bits = self.spi.quad_receive().await?;
        if self.ends_after(16).await {
            self.wrap = (bits & 1 << 4 == 0).then_some(8 << (bits >> 5 & 0b11));
        }
        Ok(())
    }

    // ---- programming and erasing ----

    /// The bytes until /CS rises, and whether the last is whole.
    async fn data(&mut self, lines: Lines) -> (Vec<u8>, bool) {
        let (mut bytes, from) = (Vec::new(), self.spi.clocks());
        while let Ok(byte) = self.receive(lines).await {
            bytes.push(byte);
        }
        let per_byte = match lines {
            Lines::One => 8,
            Lines::Two => 4,
            Lines::Four => 2,
        };
        (bytes, (self.spi.clocks() - from).is_multiple_of(per_byte))
    }

    /// Begin a write that takes `time`.
    fn write_begin(&mut self, time: Time, can_suspend: bool) {
        let until = self.cx.now() + time;
        self.write = Some(Write { until, can_suspend });
        self.stored.with(|stored| stored.writing_until = Some(until));
        self.writes.raise();
        self.spi.deselect_set(self.write_deselect, WRITE_DESELECT);
    }

    /// The data of a program at `address`, by its place in the page. `None` if
    /// the instruction does nothing.
    ///
    /// "Page Program (02h)", page 33: "If more than 256 bytes are sent to the
    /// device the addressing will wrap to the beginning of the page and
    /// overwrite previously sent data."
    async fn page(&mut self, address: usize, lines: Lines) -> Option<[u8; PAGE]> {
        let (bytes, is_whole) = self.data(lines).await;
        if !self.is_write_enabled || !is_whole {
            return None;
        }
        if bytes.is_empty() {
            self.undefined("a program of a W25Q16JV without data");
            return None;
        }
        let mut page = [0xFF; PAGE];
        for (place, byte) in (address % PAGE..).zip(bytes) {
            page[place % PAGE] = byte;
        }
        Some(page)
    }

    /// Whether the chip may change `range` of the memory, which has to be
    /// there.
    fn is_open(&self, range: Range<usize>) -> bool {
        if range.end > SIZE {
            self.undefined(BEYOND);
            return false;
        }
        !is_protected(range, self.status, self.locks)
    }

    /// "Page Program (02h)" and "Quad Input Page Program (32h)", pages 33 and
    /// 34.
    async fn page_program(&mut self, lines: Lines) -> Result<(), Deselected> {
        if lines == Lines::Four && !self.is_quad() {
            self.undefined(NOT_QUAD);
        }
        let address = self.address(Lines::One).await?;
        let Some(page) = self.page(address, lines).await else { return Ok(()) };
        let start = address & !(PAGE - 1);
        if self.is_open(start..start + PAGE) {
            self.stored.with(|stored| program(&mut stored.memory[start..start + PAGE], &page));
            self.write_begin(self.cycles.program, true);
        }
        Ok(())
    }

    /// The erases of a sector or a block of `size` bytes, pages 35 to 37.
    async fn erase(&mut self, size: usize, time: Time) -> Result<(), Deselected> {
        let start = self.address(Lines::One).await? & !(size - 1);
        if self.ends_after(32).await && self.is_write_enabled && self.is_open(start..start + size) {
            self.stored.with(|stored| stored.memory[start..start + size].fill(0xFF));
            self.write_begin(time, true);
        }
        Ok(())
    }

    /// "Chip Erase (C7h / 60h)", page 38.
    async fn chip_erase(&mut self) {
        if self.ends_after(8).await && self.is_write_enabled && self.is_open(0..SIZE) {
            self.stored.with(|stored| stored.memory.fill(0xFF));
            self.write_begin(self.cycles.chip, false);
        }
    }

    // ---- the security registers ----

    /// The address of a security register: which it is, and the byte in it. See
    /// note 5 on page 21.
    async fn security_address(&mut self) -> Result<(usize, usize), Deselected> {
        let address = self.address(Lines::One).await?;
        match address >> 8 {
            page @ (0x10 | 0x20 | 0x30) => Ok(((page >> 4) - 1, address % PAGE)),
            _ => {
                self.undefined("a security register of a W25Q16JV at an address without one");
                Err(self.spi.ignore().await)
            }
        }
    }

    /// "Erase Security Registers (44h)", page 49.
    async fn security_erase(&mut self) -> Result<(), Deselected> {
        let (which, _) = self.security_address().await?;
        let is_whole = self.ends_after(32).await;
        if is_whole && self.is_write_enabled && self.status[1] & LB[which] == 0 {
            self.stored.with(|stored| stored.security[which].fill(0xFF));
            self.write_begin(self.cycles.sector, false);
        }
        Ok(())
    }

    /// "Program Security Registers (42h)", page 50.
    async fn security_program(&mut self) -> Result<(), Deselected> {
        let (which, byte) = self.security_address().await?;
        let Some(page) = self.page(byte, Lines::One).await else { return Ok(()) };
        if self.status[1] & LB[which] == 0 {
            self.stored.with(|stored| program(&mut stored.security[which], &page));
            self.write_begin(self.cycles.program, false);
        }
        Ok(())
    }

    /// "Read Security Registers (48h)", page 51. The address wraps in the
    /// register.
    async fn security_read(&mut self) -> Result<(), Deselected> {
        let (which, start) = self.security_address().await?;
        self.spi.skip(8).await?;
        for place in start.. {
            let byte = self.stored.get(|stored| stored.security[which][place % PAGE]);
            self.spi.send(byte).await?;
        }
        Ok(())
    }

    // ---- the individual locks ----

    /// "Individual Block/Sector Lock (36h)" and "Unlock (39h)", pages 52 and
    /// 53.
    async fn lock_set(&mut self, locked: bool) -> Result<(), Deselected> {
        let address = self.address(Lines::One).await?;
        if self.ends_after(32).await && self.is_write_enabled && self.is_there(address) {
            self.locks.set(address, locked);
        }
        Ok(())
    }

    /// "Read Block/Sector Lock (3Dh)", page 54.
    async fn lock_read(&mut self) -> Result<(), Deselected> {
        let address = self.address(Lines::One).await?;
        if self.is_there(address) {
            self.spi.send(u8::from(self.locks.get(address))).await?;
        }
        self.send_unknown(Lines::One).await
    }

    fn is_there(&self, address: usize) -> bool {
        if address >= SIZE {
            self.undefined("a lock of a W25Q16JV beyond its memory");
        }
        address < SIZE
    }

    /// "Global Block/Sector Lock (7Eh)" and "Unlock (98h)", page 55.
    async fn locks_set(&mut self, locks: Locks) {
        if self.ends_after(8).await && self.is_write_enabled {
            self.locks = locks;
        }
    }

    // ---- the IDs ----

    /// The reads of the IDs, pages 43 to 47.
    async fn id_read(&mut self, code: u8) -> Result<(), Deselected> {
        let lines = match code {
            0x92 => Lines::Two,
            0x94 => Lines::Four,
            _ => Lines::One,
        };
        match code {
            0x9F => {
                let [memory_type, capacity] = self.part.device_id();
                for byte in [MANUFACTURER, memory_type, capacity] {
                    self.spi.send(byte).await?;
                }
            }
            // "followed by a four bytes of dummy clocks. After which, the
            // 64-bit ID is shifted out", UID63 first (table 1, page 20).
            0x4B => {
                self.spi.skip(32).await?;
                for byte in self.id.to_be_bytes() {
                    self.spi.send(byte).await?;
                }
            }
            0x94 if !self.is_quad() => self.undefined(NOT_QUAD),
            _ => {
                // Table 1 on page 20 has the upper two bytes as dummies.
                if self.address(lines).await? & 0xFF != 0 {
                    self.undefined(
                        "a Manufacturer/Device ID of a W25Q16JV at another address than 0",
                    );
                }
                if lines != Lines::One {
                    self.mode_check(lines).await?;
                }
                if lines == Lines::Four {
                    self.spi.skip(4).await?;
                }
                // Pages 44 and 45: those on more lines "can be read
                // continuously, alternating from one to the other".
                let times = if lines == Lines::One { 1 } else { usize::MAX };
                for _ in 0..times {
                    self.send(MANUFACTURER, lines).await?;
                    self.send(DEVICE, lines).await?;
                }
            }
        }
        // Note 2 on page 21, about answers that repeat, is on none of these.
        self.send_unknown(lines).await
    }

    // ---- power-down and reset ----

    /// "Release Power-down / Device ID (ABh)", page 42.
    async fn release(&mut self) {
        let is_read = self.id_send().await;
        if std::mem::take(&mut self.is_down) {
            let time = if is_read { self.cycles.release_with_id } else { self.cycles.release };
            self.deaf_until = self.cx.now() + time;
        }
    }

    /// Three dummy bytes, and the device ID until /CS rises. Whether that was
    /// read.
    async fn id_send(&mut self) -> bool {
        if self.spi.skip(24).await.is_err() {
            return false;
        }
        for byte in iter::repeat(DEVICE) {
            if self.spi.send(byte).await.is_err() {
                break;
            }
        }
        true
    }

    /// "Enable Reset (66h) and Reset Device (99h)", page 56.
    async fn reset(&mut self, is_enabled: bool) {
        if !self.ends_after(8).await || !is_enabled {
            return;
        }
        if self.is_busy() {
            self.undefined("Reset Device (99h) of a W25Q16JV that is busy");
        }
        // SRL lasts "until the next power-down, power-up cycle" (page 13).
        let lock = self.status[1] & SRL;
        self.status = self.stored.get(|stored| stored.status);
        self.status[1] |= lock;
        (self.is_write_enabled, self.is_volatile_enabled) = (false, false);
        (self.wrap, self.locks) = (None, Locks::ALL);
        self.deaf_until = self.cx.now() + self.cycles.reset;
    }
}

/// Program `page` into `memory`: clear the bits that it has as 0.
fn program(memory: &mut [u8], page: &[u8; PAGE]) {
    for (byte, new) in memory.iter_mut().zip(page) {
        *byte &= new;
    }
}
