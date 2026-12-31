//! What the chip does with its instructions.

use std::ops::Range;

use microsim_core::ComponentFault;
use microsim_core::pin::In;
use microsim_core::sim::task::Signal;
use microsim_core::sim::{State, TaskCx, Time};
use microsim_proto::spi::{Clock, Deselected};

use super::super::serial_nor::{Bus, Lines, is_block_protected, program};
use super::{
    Cycles, LONG_PAGE, PAGE, POWER_DOWN_DESELECT, READ_CLOCK, RELEASE_DESELECT, RESET_DESELECT,
    SIZE, Stored, WRITE_DESELECT, sfdp,
};

/// The IDs, section 10.35: the manufacturer, and the memory type and density of
/// RDID (9Fh).
const MANUFACTURER: u8 = 0x85;
const TYPE: [u8; 2] = [0x60, 0x15];
/// The electronic ID of RES and the device ID of REMS.
const DEVICE: u8 = 0x14;

// The status register, section 10.5: S7 to S0.
const WIP: u8 = 1 << 0;
const WEL: u8 = 1 << 1;
const SRP0: u8 = 1 << 7;
// S15 to S8.
const SRP1: u8 = 1 << 0;
const QE: u8 = 1 << 1;
/// LB1 to LB3.
const LB: [u8; 3] = [1 << 3, 1 << 4, 1 << 5];
const ALL_LB: u8 = LB[0] | LB[1] | LB[2];
/// The bits that Write Status Register can write. Section 10.8: it "has no
/// effect on S15, S10, S1 and S0".
const WRITABLE: [u8; 2] = [0xFC, 0x7B];
/// DP, the one bit of the configure register: section 10.6.
const DP: u8 = 1 << 7;

/// The sizes of what the instructions erase: section 7.
const SECTOR: usize = 4 * 1024;
const HALF_BLOCK: usize = 32 * 1024;
const BLOCK: usize = 64 * 1024;

const NOT_QUAD: &str = "what a P25Q16H does with an instruction on four data lines while Quad \
                        Enable is 0";

/// What the chip is busy with.
#[derive(Clone, Copy)]
struct Write {
    until: Time,
    /// Whether Suspend (75h or B0h) suspends it.
    can_suspend: bool,
}

/// The chip while it has power.
pub struct Chip {
    pub cx: TaskCx,
    pub bus: Bus,
    pub wp: In,
    pub hold: In,
    pub id: u128,
    pub cycles: Cycles,
    /// The clock that READ (03h) needs.
    pub read_clock: Clock,
    pub write_deselect: Time,
    pub stored: State<Stored>,
    /// Raised when a write begins.
    pub writes: Signal,
    pub volatile: Volatile,
}

/// What the chip loses without power.
#[derive(Default)]
pub struct Volatile {
    /// The status register as it is in effect, without WIP and WEL.
    status: [u8; 2],
    is_write_enabled: bool,
    /// Write Enable for Volatile Status Register (50h) came before.
    is_volatile_enabled: bool,
    /// The last instruction was Reset Enable (66h).
    is_reset_enabled: bool,
    /// The lines of the read that the next instruction goes on with, without a
    /// code.
    continued: Option<Lines>,
    /// The section that 4READ wraps in.
    wrap: Option<usize>,
    is_down: bool,
    write: Option<Write>,
}

impl Chip {
    pub async fn run(mut self) {
        if self.stored.get(|stored| stored.writing_until.is_some()) {
            self.unmodelled("a write that a loss of power cut short");
        }
        self.volatile.status = self.stored.get(|stored| stored.status);
        loop {
            self.bus.spi.select().await;
            if !self.is_quad() && self.hold.sample() == Some(false) {
                self.unmodelled("the P25Q16H's HOLD#");
            }
            let _: Result<(), Deselected> = self.instruction().await;
        }
    }

    fn undefined(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Undefined { what });
    }

    fn unmodelled(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Unmodelled { what });
    }

    fn is_quad(&self) -> bool {
        self.volatile.status[1] & QE != 0
    }

    /// Whether a write still goes on. WEL drops as it ends.
    fn is_busy(&mut self) -> bool {
        if self.volatile.write.is_some_and(|write| self.cx.now() >= write.until) {
            self.volatile.write = None;
            self.volatile.is_write_enabled = false;
        }
        self.volatile.write.is_some()
    }

    // ---- the instructions ----

    /// Carry out one instruction, until CS# rises.
    ///
    /// Section 8: of the instructions without an answer, "the CS# must go high
    /// exactly at the byte boundary; otherwise, the instruction will be
    /// rejected and not executed."
    async fn instruction(&mut self) -> Result<(), Deselected> {
        if let Some(lines) = self.volatile.continued {
            self.read_continued(lines).await?;
            return Err(self.bus.spi.ignore().await);
        }
        let code = self.bus.spi.receive().await?;
        let was_reset_enabled = std::mem::take(&mut self.volatile.is_reset_enabled);
        if self.volatile.is_down && code != 0xAB || self.is_busy() && !is_taken_busy(code) {
            return Err(self.bus.spi.ignore().await);
        }
        match code {
            0x06 => self.volatile.is_write_enabled |= self.bus.ends_after(8).await,
            0x04 => self.volatile.is_write_enabled &= !self.bus.ends_after(8).await,
            0x50 => self.volatile.is_volatile_enabled |= self.bus.ends_after(8).await,
            0x05 => self.status_read().await?,
            0x35 => self.constant_send(self.volatile.status[1]).await?,
            0x15 => self.constant_send(self.stored.get(|stored| stored.configure)).await?,
            0x01 => self.status_write().await,
            0x31 => self.configure_write().await,
            0x03 | 0x0B | 0x3B | 0xBB | 0x6B | 0xEB => self.read(code).await?,
            0x77 => self.wrap_set().await?,
            0x02 => self.page_program(Lines::One).await?,
            0xA2 => self.page_program(Lines::Two).await?,
            0x32 => self.page_program(Lines::Four).await?,
            0x81 => {
                self.erase(self.page_size(), self.cycles.page_erase).await?;
            }
            0x20 => {
                self.erase(SECTOR, self.cycles.sector).await?;
            }
            0x52 => self.half_block_erase().await?,
            0xD8 => {
                self.erase(BLOCK, self.cycles.block).await?;
            }
            0x60 | 0xC7 => self.chip_erase().await,
            0x44 => self.security_erase().await?,
            0x42 => self.security_program().await?,
            0x48 => self.security_read().await?,
            0x9F | 0x4B => self.id_read(code).await?,
            0x90 => self.device_read(Lines::One).await?,
            0x92 => self.device_read(Lines::Two).await?,
            0x94 => self.device_read(Lines::Four).await?,
            0x5A => self.sfdp_read().await?,
            0xB9 => self.power_down().await,
            0xAB => self.release().await,
            0x66 => self.volatile.is_reset_enabled = self.bus.ends_after(8).await,
            0x99 => self.reset(was_reset_enabled).await,
            0x75 | 0xB0 if self.volatile.write.is_some_and(|write| write.can_suspend) => {
                self.unmodelled("the P25Q16H's Program/Erase Suspend (75h, B0h)");
            }
            0x25 => self.unmodelled("the P25Q16H's Active Status Interrupt (25h)"),
            // Section 8: "When incorrect command is inputted to this LSI, this
            // LSI becomes standby mode and keeps the standby mode until next
            // CS# falling edge." The others do nothing here: a suspend and a
            // resume (7Ah and 30h) with nothing to suspend or resume, NOP (00h)
            // and the release from a continuous read (FFh).
            _ => {}
        }
        Err(self.bus.spi.ignore().await)
    }

    // ---- the status and configure registers ----

    /// "Read Status Register (RDSR)", section 10.5: S7 to S0, "at any time
    /// (even in program/erase/write status register condition)".
    async fn status_read(&mut self) -> Result<(), Deselected> {
        let (cx, write) = (self.cx, self.volatile.write);
        let (status, enabled) = (self.volatile.status[0], self.volatile.is_write_enabled);
        loop {
            let load = || {
                let busy = write.is_some_and(|write| cx.now() < write.until);
                let ended = write.is_some() && !busy;
                let bits = if busy { WIP } else { 0 } | if enabled && !ended { WEL } else { 0 };
                (status | bits, 0, ())
            };
            self.bus.spi.transmit_loaded(load, |()| {}).await?;
        }
    }

    /// Send `byte` until CS# rises.
    async fn constant_send(&mut self, byte: u8) -> Result<(), Deselected> {
        loop {
            self.bus.spi.send(byte).await?;
        }
    }

    /// Whether SRP1 and SRP0 lock the status register: the table of section
    /// 10.5.
    fn is_locked(&self) -> bool {
        match (self.volatile.status[1] & SRP1 != 0, self.volatile.status[0] & SRP0 != 0) {
            (false, false) => false,
            // With QE at 1 the pin is IO2.
            (false, true) => !self.is_quad() && self.wp.sample() == Some(false),
            (true, _) => true,
        }
    }

    /// "Write Status Register (WRSR)", section 10.8. With one byte, "CMP and QE
    /// and SRP1 bits will be cleared to 0".
    async fn status_write(&mut self) {
        let is_locked = self.is_locked();
        let (bytes, is_whole) = self.bus.data(Lines::One).await;
        let is_volatile = std::mem::take(&mut self.volatile.is_volatile_enabled);
        let is_enabled = self.volatile.is_write_enabled;
        let status = match bytes[..] {
            [low] if is_whole => [low, 0],
            [low, high] if is_whole => [low, high],
            // Section 10.8: "CS# must go high exactly at the 8 bits or 16 bits
            // data boundary; otherwise, the instruction will be rejected".
            _ => return,
        };
        if is_locked || !is_enabled && !is_volatile {
            return;
        }
        if is_volatile && is_enabled {
            return self.undefined(
                "a write of a P25Q16H's status register after both Write Enable (06h) and Write \
                 Enable for Volatile Status Register (50h)",
            );
        }
        let was = self.volatile.status;
        // LB3 to LB1 are "One Time Programmable" (section 10.5).
        let status = [status[0] & WRITABLE[0], status[1] & WRITABLE[1] | was[1] & ALL_LB];
        if status[0] & SRP0 != 0 && status[1] & SRP1 != 0 {
            return self.unmodelled(
                "SRP1 and SRP0 at 1 in a P25Q16H, which lock its status register for good in \
                 parts of special order",
            );
        }
        if is_volatile {
            if (status[1] ^ was[1]) & ALL_LB != 0 {
                return self.undefined("setting a P25Q16H's LB3 to LB1 as volatile bits");
            }
            self.bus.spi.deselect_set(self.write_deselect, WRITE_DESELECT);
        } else {
            self.write_begin(self.cycles.status, false);
            // Note 1 of section 10.5: "When SRP1, SRP0=(1, 0), a Power-Down,
            // Power-Up cycle will change SRP1, SRP0 to (0, 0) state."
            self.stored.with(|stored| stored.status = [status[0], status[1] & !SRP1]);
        }
        self.volatile.status = status;
    }

    /// "Write Configure Register (WRCR)", section 10.9.
    async fn configure_write(&mut self) {
        let is_locked = self.is_locked();
        let (bytes, is_whole) = self.bus.data(Lines::One).await;
        let ([configure], true, true) = (&bytes[..], is_whole, self.volatile.is_write_enabled)
        else {
            return;
        };
        if is_locked {
            return self.undefined(
                "a write of a P25Q16H's configure register while SRP1 and SRP0 lock the status \
                 register",
            );
        }
        self.stored.with(|stored| stored.configure = configure & DP);
        self.write_begin(self.cycles.status, false);
    }

    /// The size of a page, by DP: section 10.6.
    fn page_size(&self) -> usize {
        let is_dual = self.stored.get(|stored| stored.configure) & DP != 0;
        if is_dual { LONG_PAGE } else { PAGE }
    }

    // ---- reading ----

    /// The reads of sections 10.10 to 10.17.
    async fn read(&mut self, code: u8) -> Result<(), Deselected> {
        if matches!(code, 0x6B | 0xEB) && !self.is_quad() {
            self.undefined(NOT_QUAD);
        }
        let (lines, dummies) = match code {
            0xBB => return self.read_continued(Lines::Two).await,
            0xEB => return self.read_continued(Lines::Four).await,
            0x03 => {
                self.bus.spi.retime(self.read_clock, &READ_CLOCK);
                (Lines::One, 0)
            }
            0x0B => (Lines::One, 8),
            0x3B => (Lines::Two, 8),
            _ => (Lines::Four, 8),
        };
        let address = self.bus.address(Lines::One).await?;
        self.bus.spi.skip(dummies).await?;
        self.data_send(address, lines, None).await
    }

    /// 2READ (BBh) or 4READ (EBh) after its code, or without one: sections
    /// 10.13 to 10.17. M5 and M4 of the mode bits at 1 and 0 have the next one
    /// come without its code.
    async fn read_continued(&mut self, lines: Lines) -> Result<(), Deselected> {
        let was = self.volatile.continued.is_some();
        let (address, mode) = match self.mode_address(lines).await {
            Ok(both) => both,
            Err(deselected) => {
                if was {
                    self.continued_cut(lines);
                }
                return Err(deselected);
            }
        };
        self.volatile.continued = (mode >> 4 & 0b11 == 0b10).then_some(lines);
        let is_quad = lines == Lines::Four;
        self.bus.spi.skip(if is_quad { 4 } else { 0 }).await?;
        self.data_send(address, lines, self.volatile.wrap.filter(|_| is_quad)).await
    }

    /// An address, and the mode bits after it.
    async fn mode_address(&mut self, lines: Lines) -> Result<(usize, u8), Deselected> {
        Ok((self.bus.address(lines).await?, self.bus.receive(lines).await?))
    }

    /// End a read without its code before its mode bits. FFh, the release from
    /// a continuous read, does that with the address on two lines.
    ///
    /// On four lines FFh reaches the mode bits, with M4 at 1.
    fn continued_cut(&mut self, lines: Lines) {
        if lines == Lines::Two && self.bus.spi.clocks() == 8 {
            self.volatile.continued = None;
        } else {
            self.undefined(
                "which mode a P25Q16H in continuous read is in after CS# rises before the mode \
                 bits",
            );
        }
    }

    /// The memory from `address`, within the section of `wrap` bytes that has
    /// it if there is one. "The address counter rolls over to 0 when the
    /// highest address has been reached."
    async fn data_send(
        &mut self,
        mut address: usize,
        lines: Lines,
        wrap: Option<usize>,
    ) -> Result<(), Deselected> {
        if address >= SIZE {
            return self.bus.send_unknown(lines).await;
        }
        let section = wrap.unwrap_or(SIZE);
        loop {
            let byte = self.stored.get(|stored| stored.memory[address]);
            self.bus.send(byte, lines).await?;
            address = address & !(section - 1) | (address + 1) & (section - 1);
        }
    }

    /// "Burst Read", section 10.18: 24 dummy bits, and W7 to W0.
    async fn wrap_set(&mut self) -> Result<(), Deselected> {
        if !self.is_quad() {
            self.undefined(NOT_QUAD);
        }
        self.bus.address(Lines::Four).await?;
        let bits = self.bus.receive(Lines::Four).await?;
        if self.bus.ends_after(16).await {
            self.volatile.wrap = (bits & 1 << 4 == 0).then_some(8 << (bits >> 5 & 0b11));
        }
        Ok(())
    }

    /// "Read SFDP Mode (RDSFDP)", section 10.42: the "same as FAST_READ".
    async fn sfdp_read(&mut self) -> Result<(), Deselected> {
        let start = self.bus.address(Lines::One).await?;
        self.bus.spi.skip(8).await?;
        for address in start.. {
            match sfdp::byte(address) {
                Some(byte) => self.bus.spi.send(byte).await?,
                None => self.bus.send_unknown(Lines::One).await?,
            }
        }
        Ok(())
    }

    // ---- programming and erasing ----

    /// Begin a write that takes `time`.
    fn write_begin(&mut self, time: Time, can_suspend: bool) {
        let until = self.cx.now() + time;
        self.volatile.write = Some(Write { until, can_suspend });
        self.stored.with(|stored| stored.writing_until = Some(until));
        self.writes.raise();
        self.bus.spi.deselect_set(self.write_deselect, WRITE_DESELECT);
    }

    /// The data of a program at `address`, by its place in the page. `None` if
    /// the instruction does nothing.
    ///
    /// Section 10.24: "all transmitted data going beyond the end of the current
    /// page are programmed from the start address of the same page", and "If
    /// more than 256 bytes are sent to the device, the data of the last
    /// 256-byte is programmed".
    async fn page(&mut self, address: usize, lines: Lines) -> Option<Vec<u8>> {
        let (bytes, is_whole) = self.bus.data(lines).await;
        if !self.volatile.is_write_enabled || !is_whole {
            return None;
        }
        if bytes.is_empty() {
            self.undefined("a program of a P25Q16H without data");
            return None;
        }
        let size = self.page_size();
        let mut page = vec![0xFF; size];
        for (place, byte) in (address % size..).zip(bytes) {
            page[place % size] = byte;
        }
        Some(page)
    }

    /// Whether the chip may change `range` of the memory, which has to be
    /// there. Note 2 of table 6-1: a command for "a memory that contains
    /// protected data portion" is ignored.
    fn is_open(&self, range: Range<usize>) -> bool {
        if range.end > SIZE {
            self.undefined("a program or an erase of a P25Q16H beyond its memory");
            return false;
        }
        !is_block_protected(&range, self.volatile.status, SIZE)
    }

    /// The page programs with their data on one, two or four lines, sections
    /// 10.24 to 10.26.
    async fn page_program(&mut self, lines: Lines) -> Result<(), Deselected> {
        if lines == Lines::Four && !self.is_quad() {
            self.undefined(NOT_QUAD);
        }
        let address = self.bus.address(Lines::One).await?;
        let Some(page) = self.page(address, lines).await else { return Ok(()) };
        let start = address & !(page.len() - 1);
        let range = start..start + page.len();
        if self.is_open(range.clone()) {
            self.stored.with(|stored| program(&mut stored.memory[range], &page));
            self.write_begin(self.cycles.program, true);
        }
        Ok(())
    }

    /// The erases of a page, a sector or a block, of `size` bytes: sections
    /// 10.19 to 10.22. Whether it was protected.
    async fn erase(&mut self, size: usize, time: Time) -> Result<bool, Deselected> {
        let start = self.bus.address(Lines::One).await? & !(size - 1);
        if !self.bus.ends_after(32).await || !self.volatile.is_write_enabled {
            return Ok(false);
        }
        let is_open = self.is_open(start..start + size);
        if is_open {
            self.stored.with(|stored| stored.memory[start..start + size].fill(0xFF));
            self.write_begin(time, true);
        }
        Ok(!is_open)
    }

    /// "Block Erase (BE32K)", section 10.21. Of this erase alone it says that
    /// for a protected block "the WEL bit still be reset".
    async fn half_block_erase(&mut self) -> Result<(), Deselected> {
        if self.erase(HALF_BLOCK, self.cycles.half_block).await? {
            self.volatile.is_write_enabled = false;
        }
        Ok(())
    }

    /// "Chip Erase (CE)", section 10.23.
    async fn chip_erase(&mut self) {
        let is_whole = self.bus.ends_after(8).await;
        if is_whole && self.volatile.is_write_enabled && self.is_open(0..SIZE) {
            self.stored.with(|stored| stored.memory.fill(0xFF));
            self.write_begin(self.cycles.chip, false);
        }
    }

    // ---- the security registers ----

    /// The address of a security register: which it is, and the byte in it.
    /// Note 6 of section 10.1.
    async fn security_address(&mut self) -> Result<(usize, usize), Deselected> {
        let address = self.bus.address(Lines::One).await?;
        match address / LONG_PAGE {
            page @ (0x08 | 0x10 | 0x18) => Ok((page / 8 - 1, address % LONG_PAGE)),
            _ => {
                self.undefined("a security register of a P25Q16H at an address without one");
                Err(self.bus.spi.ignore().await)
            }
        }
    }

    fn is_security_open(&self, which: usize) -> bool {
        self.volatile.status[1] & LB[which] == 0
    }

    /// "Erase Security Registers (ERSCUR)", section 10.27.
    async fn security_erase(&mut self) -> Result<(), Deselected> {
        let (which, _) = self.security_address().await?;
        let is_whole = self.bus.ends_after(32).await;
        if is_whole && self.volatile.is_write_enabled && self.is_security_open(which) {
            self.stored.with(|stored| stored.security[which].fill(0xFF));
            self.write_begin(self.cycles.sector, false);
        }
        Ok(())
    }

    /// "Program Security Registers (PRSCUR)", section 10.28: "from 1 to 256/512
    /// bytes" by DP.
    async fn security_program(&mut self) -> Result<(), Deselected> {
        let (which, byte) = self.security_address().await?;
        let Some(page) = self.page(byte, Lines::One).await else { return Ok(()) };
        if self.is_security_open(which) {
            let start = byte & !(page.len() - 1);
            self.stored.with(|stored| program(&mut stored.security[which][start..], &page));
            self.write_begin(self.cycles.program, false);
        }
        Ok(())
    }

    /// "Read Security Registers (RDSCUR)", section 10.29. "Once the A8-A0
    /// address reaches the last byte of the register (Byte 1FFH), it will
    /// reset to 000H".
    async fn security_read(&mut self) -> Result<(), Deselected> {
        let (which, start) = self.security_address().await?;
        self.bus.spi.skip(8).await?;
        for place in start.. {
            let byte = self.stored.get(|stored| stored.security[which][place % LONG_PAGE]);
            self.bus.spi.send(byte).await?;
        }
        Ok(())
    }

    // ---- the IDs ----

    /// "Read Identification (RDID)", section 10.35, and "Read Unique ID
    /// (RUID)", section 10.41. The datasheet does not say what follows them.
    async fn id_read(&mut self, code: u8) -> Result<(), Deselected> {
        let id = if code == 0x9F {
            vec![MANUFACTURER, TYPE[0], TYPE[1]]
        } else {
            self.bus.spi.skip(32).await?;
            self.id.to_be_bytes().to_vec()
        };
        for byte in id {
            self.bus.spi.send(byte).await?;
        }
        self.bus.send_unknown(Lines::One).await
    }

    /// The reads of the manufacturer and the device ID, on one, two or four
    /// lines: sections 10.32 to 10.34. The address chooses which comes first.
    async fn device_read(&mut self, lines: Lines) -> Result<(), Deselected> {
        if lines == Lines::Four && !self.is_quad() {
            self.undefined(NOT_QUAD);
        }
        let ids = match self.bus.address(lines).await? & 0xFF {
            0 => [MANUFACTURER, DEVICE],
            1 => [DEVICE, MANUFACTURER],
            _ => {
                self.undefined("the IDs of a P25Q16H at another address than 0 and 1");
                return Ok(());
            }
        };
        // Figures 10-34 and 10-35 have mode bits, and the second has dummy
        // clocks after them.
        if lines != Lines::One && self.bus.receive(lines).await? >> 4 & 0b11 == 0b10 {
            self.undefined(
                "what a P25Q16H does with M5 and M4 at 1 and 0 in an instruction that has no \
                 continuous read",
            );
        }
        if lines == Lines::Four {
            self.bus.spi.skip(4).await?;
        }
        loop {
            for id in ids {
                self.bus.send(id, lines).await?;
            }
        }
    }

    // ---- power-down and reset ----

    /// "Deep Power-down (DP)", section 10.30: "a delay of tDP is required
    /// before entering" it.
    async fn power_down(&mut self) {
        if self.bus.ends_after(8).await {
            self.volatile.is_down = true;
            self.bus.spi.deselect_set(self.cycles.power_down, POWER_DOWN_DESELECT);
        }
    }

    /// "Release from Deep Power-Down (RDP), Read Electronic Signature (RES)",
    /// section 10.31: the first ends with the code, and the second "after the
    /// ID been read out at least once".
    async fn release(&mut self) {
        if self.bus.spi.skip(24).await.is_ok() {
            while self.bus.spi.send(DEVICE).await.is_ok() {}
        }
        let clocks = self.bus.spi.clocks();
        if (clocks == 8 || clocks >= 40) && std::mem::take(&mut self.volatile.is_down) {
            let is_read = clocks != 8;
            let time = if is_read { self.cycles.release_with_id } else { self.cycles.release };
            self.bus.spi.deselect_set(time, RELEASE_DESELECT);
        }
    }

    /// "Software Reset (RSTEN/RST)", section 10.40: "All the volatile bits and
    /// settings will be cleared then".
    async fn reset(&mut self, is_enabled: bool) {
        if !self.bus.ends_after(8).await || !is_enabled {
            return;
        }
        if self.is_busy() {
            // Section 10.40: "the data under processing could be damaged or
            // lost".
            self.undefined("a reset (99h) of a P25Q16H that is busy");
        }
        // SRP1 lasts "until the next Power-Down, Power-Up cycle" (section
        // 10.5).
        let lock = self.volatile.status[1] & SRP1;
        self.volatile = Volatile::default();
        self.volatile.status = self.stored.get(|stored| stored.status);
        self.volatile.status[1] |= lock;
        self.bus.spi.deselect_set(self.cycles.reset, RESET_DESELECT);
    }
}

/// Whether the chip takes the instruction `code` while it is busy.
///
/// Sections 10.5 to 10.7 have the registers and WIP read "at any time", and
/// section 10.36 the suspend. Section 10.40 has a reset during a program or an
/// erase. Section 8 has the others "neglected".
fn is_taken_busy(code: u8) -> bool {
    matches!(code, 0x05 | 0x35 | 0x15 | 0x25 | 0x75 | 0xB0 | 0x66 | 0x99)
}
