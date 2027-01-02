//! What the chip does with its commands.

use microsim_core::pin::In;
use microsim_core::sim::net::Level;
use microsim_core::sim::{State, TaskCx, Time};
use microsim_core::{ComponentFault, Finding, param};

use super::{Kind, Memory, Refresh, Timing};
use crate::memory::octal::{Bus, Deselected, Edge};

// The mode registers, by the tables of the APS6408L-3OBMx datasheet, revision
// 4.0 (3 to 7 for MR0, 15 to 17 for MR4, and 18 and 19 for MR8), and of the
// APS512XXN-OBRx's, revision 1.3, for what only that has.
const LT: u8 = 1 << 5;
const LATENCY: u8 = 0b111 << 2;
const DRIVE_STRENGTH: u8 = 0b11;
const PASR: u8 = 0b111;
/// Table 19: 16 data lines.
const X16: u8 = 1 << 6;
const RBX: u8 = 1 << 3;
const BT: u8 = 1 << 2;
const BL: u8 = 0b11;

/// MR4 and MR8 after a reset: a latency of 5, and the hybrid wrap of 32 bytes.
const MR4: u8 = 0b010 << 5;
const MR8: u8 = BT | 0b01;

const RESERVED: &str = "a reserved value of a mode register of a PSRAM";
const NO_REGISTER: &str = "a mode register that a PSRAM does not have";

/// What a CE# that stays low for longer than tCEM is reported as.
pub const TOO_LONG: &str = "CE# low for longer than tCEM, which keeps a PSRAM from its refresh";

/// Where the data of a burst are. On eight lines an address is of a byte, and
/// on 16 lines of a word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Burst {
    start: usize,
    /// The block that it wraps in.
    block: usize,
    row: usize,
    /// Whether it goes on after the block, table 18's hybrid wrap.
    is_hybrid: bool,
    /// Whether it goes on in the next row.
    crosses: bool,
}

impl Burst {
    /// The address of the byte or word `n`.
    fn address(self, n: usize) -> usize {
        let Burst { start, block, row, is_hybrid, crosses } = self;
        if crosses {
            return start + n;
        }
        let first = start & !(block - 1);
        if !is_hybrid || n < block {
            return first | (start + n) & (block - 1);
        }
        start & !(row - 1) | (first + n) & (row - 1)
    }
}

/// The chip while it has power.
pub struct Chip {
    cx: TaskCx,
    kind: &'static Kind,
    bus: Bus,
    reset: In,
    ce: In,
    timing: Timing,
    memory: State<Memory>,
    /// What the clocks that the refresh takes follow from, and how many reads
    /// there were.
    seed: u64,
    reads: u64,
    powered_at: Time,
    /// The reset that ends the power-up has come.
    is_ready: bool,
    /// When the last reset ended.
    reset_at: Time,
    /// The first rising edge of the last command.
    began_at: Option<Time>,
    /// MR0, MR4 and MR8.
    registers: [u8; 3],
}

impl Chip {
    pub fn new(
        cx: TaskCx,
        kind: &'static Kind,
        bus: Bus,
        [reset, ce]: [In; 2],
        timing: Timing,
        seed: u64,
        memory: State<Memory>,
    ) -> Chip {
        Chip {
            cx,
            kind,
            bus,
            reset,
            ce,
            timing,
            memory,
            seed,
            reads: 0,
            powered_at: cx.now(),
            is_ready: false,
            reset_at: cx.now(),
            began_at: None,
            registers: [kind.mr0, MR4, MR8],
        }
    }

    pub async fn run(mut self) {
        self.forget();
        loop {
            if self.reset.level() == Level::Low {
                self.reset_take().await;
            }
            if self.bus.select(self.kind.periods[self.kind.periods.len() - 1]).await {
                let _: Result<(), Deselected> = self.command().await;
                self.bus.ignore().await;
                if self.is_ready && self.bus.clocks() < 3 && self.reset.level() != Level::Low {
                    let by = "CE# low for three clocks (tCEM)";
                    self.cx.report(Finding::pulse_duration(self.ce.net(), self.cx.now(), by));
                }
            }
        }
    }

    fn undefined(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Undefined { what });
    }

    // ---- resets ----

    /// The registers and the memory after a reset: "Memory content is not
    /// guaranteed", section 7.
    fn forget(&mut self) {
        self.registers = [self.kind.mr0, MR4, MR8];
        self.memory.with(|memory| *memory = Memory::new(None));
    }

    /// RESET# is low: wait for it to rise. Section 7.1.
    async fn reset_take(&mut self) {
        let began = self.cx.now();
        if self.ce.level() == Level::Low {
            self.undefined("RESET# of a PSRAM low while CE# is");
        }
        self.reset.rising().await;
        let now = self.cx.now();
        if now - began < self.timing.requirements.reset_pulse {
            self.cx.report(Finding::pulse_duration(self.reset.net(), now, "RESET# low (tRP)"));
        }
        // The pulse is a part of phase 2, which tPU comes before.
        self.is_ready |= began - self.powered_at >= self.timing.requirements.power_up;
        self.reset_at = now;
        self.forget();
    }

    /// Global Reset, which begins as CE# rises. Section 7.2.
    async fn global_reset(&mut self) {
        if self.is_ready && !self.kind.is_reset_again {
            self.undefined("Global Reset (FFh) of a PSRAM after its initialisation");
        }
        if self.cx.now() - self.powered_at < self.timing.requirements.power_up {
            let by = "Global Reset after power-up (tPU)";
            self.cx.report(Finding::setup_time(self.ce.net(), self.cx.now(), by));
        }
        self.bus.ignore().await;
        if self.bus.clocks() < 4 {
            self.undefined("Global Reset (FFh) of a PSRAM with less than four clocks");
        }
        (self.is_ready, self.reset_at) = (true, self.cx.now());
        self.forget();
    }

    // ---- commands ----

    /// Carry out one command, until CE# rises.
    async fn command(&mut self) -> Result<(), Deselected> {
        self.bus.rise().await?;
        let now = self.cx.now();
        // The data lines report a level that is not clear.
        let Some(code) = self.bus.take() else { return Ok(()) };
        if code == 0xFF {
            self.global_reset().await;
            return Ok(());
        }
        if !self.is_ready {
            self.undefined("a command to a PSRAM before the reset that ends its power-up");
            return Ok(());
        }
        let ce = self.ce.net();
        if now - self.reset_at < self.timing.requirements.reset {
            self.cx.report(Finding::setup_time(ce, now, "a command after a reset (tRST)"));
        }
        if self.began_at.is_some_and(|began| now - began < self.timing.requirements.cycle) {
            self.cx.report(Finding::pulse_duration(ce, now, "a command after another (tRC)"));
        }
        self.began_at = Some(now);
        match code {
            0x00 | 0x20 => self.read(code == 0x20).await,
            0x80 | 0xA0 => self.write(code == 0xA0).await,
            0x40 => self.register_read().await,
            0xC0 => self.register_write().await,
            _ => {
                self.undefined("an instruction that a PSRAM does not have");
                Ok(())
            }
        }
    }

    /// Whether MR0 has a fixed latency, and its latency code.
    fn latency(&self) -> (bool, u32) {
        (self.registers[0] & LT != 0, 3 + u32::from(self.registers[0] >> 2 & 0b111))
    }

    /// The write latency code of MR4, table 15.
    fn write_latency(&self) -> u32 {
        self.write_latency_of(self.registers[1]).expect("a write checks MR4")
    }

    /// The write latency code of `mr4`, unless it is reserved: table 15.
    fn write_latency_of(&self, mr4: u8) -> Option<u32> {
        // 000, 100, 010, 110 and 001 from 3 on.
        let code = (mr4 >> 5).reverse_bits() >> 5;
        (usize::from(code) < self.kind.periods.len()).then_some(3 + u32::from(code))
    }

    /// Whether the data are on 16 lines.
    fn is_wide(&self) -> bool {
        self.registers[2] & X16 != 0
    }

    /// Hold the clock to what table 5 or 15 has for `latency`.
    fn clock_hold(&mut self, latency: u32) {
        self.bus.period_set(self.kind.periods[latency as usize - 3]);
    }

    /// The address at the second and the third clock, A3 first.
    async fn address(&mut self) -> Result<usize, Deselected> {
        let mut address = 0;
        for edge in [Edge::Rose, Edge::Fell, Edge::Rose, Edge::Fell] {
            while self.bus.edge().await? != edge {}
            let byte = self.bus.take();
            address = address << 8 | usize::from(byte.unwrap_or(0));
        }
        // "unused address bits are reserved", and "Memory accesses are required
        // to start on even addresses" (sections 8.4 and 8.1).
        let Kind { size, row, .. } = *self.kind;
        if address >= size {
            self.undefined("an address of a PSRAM with bits set that it does not use");
        }
        if !address.is_multiple_of(2) {
            self.undefined("an odd address of a PSRAM");
        }
        let address = address % size;
        if !self.is_wide() {
            return Ok(address);
        }
        // "CA\[10\] is only used in X8 mode and it is ignored in X16 mode"
        // (section 7.4 of the APS512XXN's).
        let words = row / 2;
        Ok(address / row * words + address % words)
    }

    /// The burst from `start` on that MR8 has, or a linear one.
    fn burst(&self, start: usize, is_linear: bool, is_read: bool) -> Burst {
        let mr8 = self.registers[2];
        let row = if self.is_wide() { self.kind.row / 2 } else { self.kind.row };
        if is_linear {
            let crosses = is_read && mr8 & RBX != 0;
            return Burst { start, block: row, row, is_hybrid: false, crosses };
        }
        let block = [16, 32, 64, row][usize::from(mr8 & BL)];
        Burst { start, block, row, is_hybrid: mr8 & BT != 0, crosses: false }
    }

    /// Where in the memory the byte of an address of `burst` is that the lower
    /// eight lines have. The upper ones have the next one.
    fn place(&self, address: usize) -> usize {
        if self.is_wide() { 2 * address } else { address }
    }

    /// The clocks by which the refresh puts off a read with `latency`.
    fn pushout(&mut self, latency: u32) -> u32 {
        self.reads += 1;
        match self.timing.refresh {
            Refresh::Never => 0,
            Refresh::Most => latency,
            Refresh::Random => {
                let drawn = param::draw(self.seed, "", &self.reads.to_string());
                (drawn % u64::from(latency + 1)) as u32
            }
        }
    }

    /// Let the clocks of `latency` pass from the third on, so that the next
    /// rising edge has the first data. The chip drives DQS/DM low from the
    /// fourth on, and the upper one too if the data are on 16 lines.
    async fn read_wait(&mut self, latency: u32, is_wide: bool) -> Result<(), Deselected> {
        self.bus.rise().await?;
        self.bus.strobe(false, self.timing.clock_to_strobe_low);
        if is_wide {
            self.bus.upper_strobe(false, self.timing.clock_to_strobe_low);
        }
        self.bus.skip(latency - 2).await
    }

    /// Drive `byte` and DQS/DM from an edge of CLK on.
    fn show(&mut self, byte: Option<u8>, is_first: bool) {
        let strobe = self.timing.clock_to_strobe;
        self.bus.strobe(is_first, strobe);
        self.bus.drive(None, strobe);
        self.bus.drive(byte, strobe + self.timing.strobe_to_data);
    }

    /// The same for the upper eight lines.
    fn upper_show(&mut self, byte: Option<u8>, is_first: bool) {
        let strobe = self.timing.clock_to_strobe;
        self.bus.upper_strobe(is_first, strobe);
        self.bus.upper_drive(None, strobe);
        self.bus.upper_drive(byte, strobe + self.timing.strobe_to_data);
    }

    /// Section 8.5.
    async fn read(&mut self, is_linear: bool) -> Result<(), Deselected> {
        let (is_fixed, code) = self.latency();
        self.clock_hold(code);
        let start = self.address().await?;
        let latency = code + if is_fixed { code } else { self.pushout(code) };
        self.read_wait(latency, self.is_wide()).await?;
        let burst = self.burst(start, is_linear, true);
        let mut rose_at = self.cx.now();
        for n in (0..).step_by(2) {
            self.bus.rise().await?;
            // Figure 6: from the first byte of the last word of a row to that
            // of the next row's.
            if n > 0 && burst.crosses && burst.address(n).is_multiple_of(burst.row) {
                while self.cx.now() - rose_at < self.timing.row_crossing {
                    self.bus.rise().await?;
                }
            }
            rose_at = self.cx.now();
            for (byte, is_first) in [(n, true), (n + 1, false)] {
                if !is_first {
                    self.bus.fall().await?;
                }
                let place = self.place(burst.address(byte));
                // The next die has other data than anybody knows.
                let is_beyond = place / self.kind.die != self.place(start) / self.kind.die;
                let held = |place| self.memory.get(|memory| memory.get(place));
                let [lower, upper] = [place, place + 1].map(|at| held(at).filter(|_| !is_beyond));
                self.show(lower, is_first);
                if self.is_wide() {
                    self.upper_show(upper, is_first);
                }
            }
        }
        Ok(())
    }

    /// Section 8.6.
    async fn write(&mut self, is_linear: bool) -> Result<(), Deselected> {
        let latency = self.write_latency();
        self.clock_hold(latency);
        let start = self.address().await?;
        let burst = self.burst(start, is_linear, false);
        let mut count = 0;
        let result = self.write_data(latency, burst, &mut count).await;
        if count == 0 || count % 2 == 1 {
            self.undefined("a write of a PSRAM of no data, or of half a clock");
        }
        result
    }

    async fn write_data(
        &mut self,
        latency: u32,
        burst: Burst,
        count: &mut usize,
    ) -> Result<(), Deselected> {
        self.bus.skip(latency - 1).await?;
        loop {
            let edge = if count.is_multiple_of(2) { Edge::Rose } else { Edge::Fell };
            while self.bus.edge().await? != edge {}
            let place = self.place(burst.address(*count));
            let is_masked = self.bus.strobe_take();
            if is_masked != Some(true) {
                let byte = self.bus.take().filter(|_| is_masked.is_some());
                self.memory.with(|memory| memory.set(place, byte));
            }
            if self.is_wide() {
                let is_masked = self.bus.upper_strobe_take();
                if is_masked != Some(true) {
                    let byte = self.bus.upper_take().filter(|_| is_masked.is_some());
                    self.memory.with(|memory| memory.set(place + 1, byte));
                }
            }
            *count += 1;
        }
    }

    // ---- mode registers ----

    /// The mode address, the last of the four bytes: the others are "don't
    /// care" (figure 12).
    async fn mode_address(&mut self) -> Result<Option<u8>, Deselected> {
        self.bus.skip(2).await?;
        self.bus.fall().await?;
        Ok(self.bus.take())
    }

    fn register(&self, address: u8) -> u8 {
        let [mr0, mr4, mr8] = self.registers;
        match address {
            0 => mr0,
            1 | 2 => self.kind.identity[usize::from(address) - 1],
            3 => (self.kind.mr3)(mr4),
            4 => mr4,
            _ => mr8,
        }
    }

    /// Figure 12: the register at the address, and the one after it in its
    /// table, in turns. "Register Reads use the same MR0\[4:2\] settings as
    /// burst reads", without the refresh (table 6).
    async fn register_read(&mut self) -> Result<(), Deselected> {
        let (_, latency) = self.latency();
        self.clock_hold(latency);
        let Some(address) = self.mode_address().await? else { return Ok(()) };
        let next = match address {
            0..=3 => address + 1,
            4 => 8,
            8 => 0,
            6 if self.kind.is_wide => {
                self.undefined("a read of the write-only mode register MR6 of a PSRAM");
                return Ok(());
            }
            _ => {
                self.undefined(NO_REGISTER);
                return Ok(());
            }
        };
        self.read_wait(latency, false).await?;
        loop {
            self.bus.rise().await?;
            self.show(Some(self.register(address)), true);
            self.bus.fall().await?;
            self.show(Some(self.register(next)), false);
        }
    }

    /// Figure 13: the byte comes with the fourth rising edge.
    async fn register_write(&mut self) -> Result<(), Deselected> {
        let Some(address) = self.mode_address().await? else { return Ok(()) };
        let which = match address {
            0 => 0,
            4 => 1,
            8 => 2,
            6 if self.kind.is_wide => {
                let what = "the Halfsleep and Deep Power Down modes of a PSRAM (MR6)";
                self.cx.fault(ComponentFault::Unmodelled { what });
                return Ok(());
            }
            1..=3 => {
                self.undefined("a write to a read-only mode register of a PSRAM");
                return Ok(());
            }
            _ => {
                self.undefined(NO_REGISTER);
                return Ok(());
            }
        };
        if self.bus.rise().await.is_err() {
            self.undefined("a mode register write of a PSRAM without its byte");
            return Ok(());
        }
        let Some(value) = self.bus.take() else { return Ok(()) };
        let latencies = self.kind.periods.len() as u8;
        let x16 = if self.kind.is_wide { X16 } else { 0 };
        let is_allowed = match address {
            0 => {
                value & !(LT | LATENCY | DRIVE_STRENGTH) == 0 && (value & LATENCY) >> 2 < latencies
            }
            4 => value & self.kind.mr4_reserved == 0 && self.write_latency_of(value).is_some(),
            _ => value & !(x16 | RBX | BT | BL) == 0,
        };
        if !is_allowed {
            self.undefined(RESERVED);
        }
        if address == 4 && value & PASR != 0 {
            let what = "the partial array self refresh of a PSRAM (MR4 PASR)";
            self.cx.fault(ComponentFault::Unmodelled { what });
        }
        self.registers[which] = value;
        Ok(())
    }
}
