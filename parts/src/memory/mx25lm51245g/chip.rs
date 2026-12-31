//! What the chip does with its instructions.

use std::ops::Range;

use microsim_core::pin::In;
use microsim_core::sim::net::Level;
use microsim_core::sim::task::Signal;
use microsim_core::sim::{State, TaskCx, Time};
use microsim_core::{ComponentFault, Finding};

use super::{BLOCK, CHUNK, PAGE, SECTOR, SIZE, Stored, Timing};
use crate::memory::octal::{Bus, Deselected, Edge};

/// The manufacturer, the memory type and the density of table 15.
const ID: [u8; 3] = [0xC2, 0x85, 0x3A];

// The status register, section 9-1.
const WIP: u8 = 1 << 0;
const WEL: u8 = 1 << 1;
const BP: u8 = 0b1111 << 2;
// The configuration register, section 9-2.
const ODS: u8 = 0b111;
const TB: u8 = 1 << 3;
const PBE: u8 = 1 << 4;
// The security register, table 14.
const P_FAIL: u8 = 1 << 5;
const E_FAIL: u8 = 1 << 6;

// The addresses of Configuration Register 2, section 9-3.
const MODES: usize = 0;
const DQS_MODES: usize = 0x200;
const DUMMIES: usize = 0x300;
const ECS: usize = 0x400;
const CRC: usize = 0x500;
const ECC_STATUS: usize = 0x800;
const ECC_ADDRESS: Range<usize> = 0xC00..0xF01;
const DEFAULTS: usize = 0x4000_0000;
const CRC_STATUS: usize = 0x8000_0000;

/// CRCEN# at [`DEFAULTS`], and the bits below it that choose the mode.
const CRC_DISABLED: u8 = 1 << 3;
const DEFAULT_MODES: u8 = 0b11;
/// CRCERR at [`CRC_STATUS`].
const CRC_ERROR: u8 = 1 << 4;
/// ECCFAVLD and the failure "Double programmed page detected" at
/// [`ECC_STATUS`].
const ECC_VALID: u8 = 1 << 7;
const ECC_DOUBLED: u8 = 1 << 6;

/// The periods of the highest clocks: 133, 104, 84 and 66 MHz.
const MHZ_133: Time = Time::from_ps(7_518);
const MHZ_104: Time = Time::from_ps(9_615);
const MHZ_84: Time = Time::from_ps(11_904);
const MHZ_66: Time = Time::from_ps(15_151);

const UNKNOWN: &str = "an instruction that an MX25LM51245G does not have";
const BEYOND: &str = "an address that an MX25LM51245G does not have";
const ODD: &str = "an odd address of an MX25LM51245G at double transfer rate";
const RESERVED: &str = "a reserved value of a register of an MX25LM51245G";

/// How the chip takes instructions and sends data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    /// A line in each direction.
    Spi,
    /// Eight lines at single transfer rate.
    Str,
    /// Eight lines at double transfer rate.
    Dtr,
}

/// The chip while it has power.
pub struct Chip {
    cx: TaskCx,
    bus: Bus,
    reset: In,
    cs: In,
    timing: Timing,
    stored: State<Stored>,
    /// Raised when a write begins.
    writes: Signal,
    mode: Mode,
    /// The edge of CLK that takes or sends the next byte in [`Mode::Dtr`].
    edge: Edge,
    is_write_enabled: bool,
    /// The last instruction was Reset-Enable.
    is_reset_enabled: bool,
    /// P_FAIL and E_FAIL.
    failures: u8,
    /// ODS.
    strength: u8,
    /// Configuration Register 2 from [`DUMMIES`] to [`CRC`].
    dummies: u8,
    ecs: u8,
    crc: u8,
    /// The status of the error correction, and its first address that failed.
    ecc: u8,
    ecc_address: usize,
    has_crc_error: bool,
    /// The section that reads wrap in.
    wrap: Option<usize>,
    is_down: bool,
    /// When the chip takes the next instruction, and what that waits for.
    ready: (Time, &'static str),
    /// Until when a write goes on.
    write: Option<Time>,
}

impl Chip {
    pub fn new(
        cx: TaskCx,
        bus: Bus,
        [reset, cs]: [In; 2],
        timing: Timing,
        stored: State<Stored>,
        writes: Signal,
    ) -> Chip {
        let ready = (cx.now() + timing.requirements.power_up, "power-up (tVSL)");
        Chip {
            cx,
            bus,
            reset,
            cs,
            timing,
            stored,
            writes,
            mode: Mode::Spi,
            edge: Edge::Rose,
            is_write_enabled: false,
            is_reset_enabled: false,
            failures: 0,
            strength: ODS,
            dummies: 0,
            ecs: 0,
            crc: 0,
            ecc: 0,
            ecc_address: 0,
            has_crc_error: false,
            wrap: None,
            is_down: false,
            ready,
            write: None,
        }
    }

    pub async fn run(mut self) {
        if self.stored.get(|stored| stored.writing_until.is_some()) {
            self.unmodelled("a write of an MX25LM51245G that a loss of power cut short");
        }
        self.restart();
        loop {
            if self.reset.level() == Level::Low {
                self.reset_take().await;
            }
            if self.bus.select(MHZ_133).await {
                self.transfer().await;
            }
        }
    }

    fn undefined(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Undefined { what });
    }

    fn unmodelled(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Unmodelled { what });
    }

    /// Have the next instruction come `time` from now at the soonest.
    fn ready_after(&mut self, time: Time, by: &'static str) {
        self.ready = (self.cx.now() + time, by);
    }

    /// Whether a write still goes on. WEL drops as it ends.
    fn is_busy(&mut self) -> bool {
        if self.write.is_some_and(|until| self.cx.now() >= until) {
            self.write = None;
            self.is_write_enabled = false;
        }
        self.write.is_some()
    }

    // ---- resets ----

    /// The volatile bits as after power-up: sections 9 and 13.
    fn restart(&mut self) {
        let bits = self.stored.get(|stored| stored.defaults) & DEFAULT_MODES;
        // Note 3 of section 9-3: DOPI and SOPI are the complements.
        self.mode = mode(!bits & DEFAULT_MODES).unwrap_or(Mode::Spi);
        (self.is_write_enabled, self.is_down, self.write) = (false, false, None);
        (self.failures, self.strength) = (0, ODS);
        (self.dummies, self.ecs, self.crc) = (0, 0, 0);
        (self.ecc, self.has_crc_error, self.wrap) = (0, false, None);
    }

    /// RESET# is low: wait for it to rise. Section 13.
    async fn reset_take(&mut self) {
        let began = self.cx.now();
        if self.is_busy() {
            self.undefined("RESET# of an MX25LM51245G low while it is busy");
        }
        let required = self.timing.requirements;
        let is_standby = self.cs.level() != Level::Low;
        let recovery = if is_standby { required.standby_reset } else { required.other_reset };
        self.reset.rising().await;
        let now = self.cx.now();
        if now - began < required.reset_pulse {
            let by = "RESET# low (tRLRH)";
            self.cx.report(Finding::pulse_duration(self.reset.net(), now, by));
        }
        self.restart();
        let ready = (began + recovery).max(now + required.reset);
        self.ready = (ready, "RESET# (tRHSL, tREADY1, tREADY2)");
    }

    /// "Software Reset", section 10-30.
    async fn reset_memory(&mut self, is_enabled: bool) {
        if !self.ends_after(0).await || !is_enabled {
            return;
        }
        if self.is_busy() {
            self.undefined("Reset Memory (99h) of an MX25LM51245G that is busy");
        }
        self.restart();
        self.ready_after(self.timing.requirements.other_reset, "Reset Memory (tREADY2)");
    }

    // ---- the bus ----

    /// One transfer, until CS# rises.
    async fn transfer(&mut self) {
        let (began, required) = (self.cx.now(), self.timing.requirements);
        let (ready, by) = self.ready;
        if began < ready {
            self.cx.report(Finding::setup_time(self.cs.net(), began, by));
        }
        self.bus.deselect_set(required.deselect);
        if self.is_down {
            self.bus.ignore().await;
            self.release(began);
            return;
        }
        self.edge = Edge::Rose;
        self.bus.data_setup_set(match self.mode {
            Mode::Spi | Mode::Str => required.data_before_clk,
            Mode::Dtr => required.data_before_edge,
        });
        let _: Result<(), Deselected> = self.instruction().await;
        self.bus.ignore().await;
    }

    /// The next edge of CLK at double transfer rate.
    async fn edge_next(&mut self) -> Result<(), Deselected> {
        while self.bus.edge().await? != self.edge {}
        self.edge = if self.edge == Edge::Rose { Edge::Fell } else { Edge::Rose };
        Ok(())
    }

    /// Take a byte. A line that is not clear is a finding, and reads as 0.
    async fn receive(&mut self) -> Result<u8, Deselected> {
        match self.mode {
            Mode::Spi => {
                let mut byte = 0;
                for _ in 0..8 {
                    self.bus.rise().await?;
                    byte = byte << 1 | u8::from(self.bus.line_take().unwrap_or(false));
                }
                return Ok(byte);
            }
            Mode::Str => self.bus.rise().await?,
            Mode::Dtr => self.edge_next().await?,
        }
        Ok(self.bus.take().unwrap_or(0))
    }

    /// Send a byte, or levels nobody knows. ECS# becomes low or high with its
    /// first edge, if `error` has it.
    async fn send(&mut self, byte: Option<u8>, error: Option<bool>) -> Result<(), Deselected> {
        let Timing { clock_to_output: valid, output_hold: hold, .. } = self.timing;
        match self.mode {
            Mode::Spi => {
                for bit in (0..8).rev() {
                    self.bus.fall().await?;
                    if bit == 7 {
                        self.error_show(error);
                    }
                    self.bus.line_drive(None, hold);
                    self.bus.line_drive(byte.map(|byte| byte >> bit & 1 != 0), valid);
                }
            }
            Mode::Str => {
                self.bus.fall().await?;
                self.error_show(error);
                self.bus.drive(None, hold);
                self.bus.drive(byte, valid);
            }
            Mode::Dtr => {
                let is_first = self.edge == Edge::Rose;
                self.edge_next().await?;
                self.error_show(error);
                let strobe = self.strobe_delay();
                self.bus.strobe(is_first, strobe);
                self.bus.drive(None, strobe - self.timing.strobe_hold_skew.min(strobe));
                self.bus.drive(byte, valid);
            }
        }
        Ok(())
    }

    /// From CLK to DQS.
    fn strobe_delay(&self) -> Time {
        let valid = self.timing.clock_to_output;
        valid - self.timing.strobe_to_data.min(valid)
    }

    fn error_show(&mut self, error: Option<bool>) {
        if let Some(is_low) = error {
            self.bus.error(is_low, self.timing.clock_to_error);
        }
    }

    /// Send a register, for a whole cycle of CLK at double transfer rate too:
    /// figure 16, and note 8 of table 13, "Data bytes are always output in
    /// STR".
    async fn register_send(&mut self, byte: Option<u8>) -> Result<(), Deselected> {
        self.send(byte, None).await?;
        if self.mode == Mode::Dtr {
            self.edge_next().await?;
            let strobe = self.strobe_delay();
            self.bus.strobe(false, strobe);
        }
        Ok(())
    }

    /// Let the `count` dummy cycles of an OPI instruction pass. The chip drives
    /// its outputs from the last of them on, and DQS low from the second on:
    /// figures 15, 16 and 43.
    async fn dummies_skip(&mut self, count: u32) -> Result<(), Deselected> {
        let valid = self.timing.clock_to_output;
        for left in (0..count).rev() {
            self.bus.rise().await?;
            match self.mode {
                Mode::Str if left == 1 => {
                    self.bus.fall().await?;
                    self.bus.drive(None, valid);
                }
                Mode::Spi | Mode::Str => {}
                Mode::Dtr => {
                    if left + 2 == count {
                        self.bus.strobe(false, valid);
                    }
                    if left == 0 {
                        self.bus.drive(None, valid);
                    }
                }
            }
        }
        Ok(())
    }

    /// An address of `bytes`.
    async fn number(&mut self, bytes: u32) -> Result<usize, Deselected> {
        let mut number = 0;
        for _ in 0..bytes {
            number = number << 8 | usize::from(self.receive().await?);
        }
        Ok(number)
    }

    /// An address of the memory.
    async fn address(&mut self, bytes: u32) -> Result<usize, Deselected> {
        let address = self.number(bytes).await?;
        if address >= SIZE {
            self.undefined(BEYOND);
        }
        Ok(address % SIZE)
    }

    /// The address that an instruction on a register has in the OPI modes,
    /// which has to be `expected`, and its dummy cycles if it is a read: note 5
    /// of table 13 has 4 "in both STR/DTR".
    async fn register_address(&mut self, expected: usize, is_read: bool) -> Result<(), Deselected> {
        if self.mode == Mode::Spi {
            return Ok(());
        }
        if self.number(4).await? != expected {
            self.undefined("another address than that of a register of an MX25LM51245G");
        }
        if is_read { self.dummies_skip(4).await } else { Ok(()) }
    }

    /// Whether CS# rises right after the instruction and `bytes` more.
    ///
    /// Section 6: "Valid command length (SPI Mode) or command/command#
    /// combination (OPI Mode) will be check."
    async fn ends_after(&mut self, bytes: u64) -> bool {
        self.bus.ignore().await;
        let clocks = self.bus.clocks();
        match self.mode {
            Mode::Spi => clocks == 8 * (1 + bytes),
            Mode::Str => clocks == 2 + bytes,
            Mode::Dtr => 2 * clocks == 2 + bytes,
        }
    }

    /// The bytes until CS# rises. `None` if it does not at the end of one, or
    /// at double transfer rate while CLK is high.
    async fn data(&mut self) -> Option<Vec<u8>> {
        let mut bytes = Vec::new();
        while let Ok(byte) = self.receive().await {
            bytes.push(byte);
        }
        let is_whole = match self.mode {
            Mode::Spi => self.bus.clocks().is_multiple_of(8),
            Mode::Str => true,
            Mode::Dtr => bytes.len().is_multiple_of(2),
        };
        is_whole.then_some(bytes)
    }

    /// The value of a register that ends an instruction. At double transfer
    /// rate it comes with the rising edge: figures 24, 26 and 33.
    async fn value(&mut self) -> Option<u8> {
        let bytes = self.data().await?;
        let count = if self.mode == Mode::Dtr { 2 } else { 1 };
        (bytes.len() == count).then(|| bytes[0])
    }

    // ---- the instructions ----

    /// Carry out one instruction. Tables 5 to 13.
    async fn instruction(&mut self) -> Result<(), Deselected> {
        let was_reset_enabled = std::mem::take(&mut self.is_reset_enabled);
        let code = self.receive().await?;
        if self.mode != Mode::Spi && self.receive().await? != !code {
            self.has_crc_error = true;
            return Ok(());
        }
        if self.is_busy() && !is_taken_busy(code) {
            return Ok(());
        }
        match (code, self.mode) {
            (0x03, Mode::Spi) => self.read(3, 0).await?,
            (0x13, Mode::Spi) => self.read(4, 0).await?,
            (0x0B, Mode::Spi) => self.read(3, 8).await?,
            (0x0C, Mode::Spi) => self.read(4, 8).await?,
            (0xEC, Mode::Str) | (0xEE, Mode::Dtr) => self.octal_read().await?,
            (0x02, Mode::Spi) => self.page_program(3).await?,
            (0x12, _) => self.page_program(4).await?,
            (0x20, Mode::Spi) => self.erase(3, SECTOR, self.timing.cycles.sector).await?,
            (0x21, _) => self.erase(4, SECTOR, self.timing.cycles.sector).await?,
            (0xD8, Mode::Spi) => self.erase(3, BLOCK, self.timing.cycles.block).await?,
            (0xDC, _) => self.erase(4, BLOCK, self.timing.cycles.block).await?,
            (0x60 | 0xC7, _) => self.chip_erase().await,
            (0x06, _) => self.is_write_enabled |= self.ends_after(0).await,
            (0x04, _) => self.is_write_enabled &= !self.ends_after(0).await,
            (0x9F, _) => self.id_read().await?,
            (0x05, _) => self.status_read().await?,
            (0x15, _) => self.configuration_read().await?,
            (0x2B, _) => self.security_read().await?,
            (0x01, _) => self.status_write().await?,
            (0x71, _) => self.modes_read().await?,
            (0x72, _) => self.modes_write().await?,
            (0xC0, _) => self.wrap_set().await?,
            (0xB9, _) => self.power_down().await,
            (0x00, _) => {}
            (0x66, _) => self.is_reset_enabled = self.ends_after(0).await,
            (0x99, _) => self.reset_memory(was_reset_enabled).await,
            (code, _) => match unmodelled(code) {
                Some(what) => self.unmodelled(what),
                None => self.undefined(UNKNOWN),
            },
        }
        Ok(())
    }

    /// "Read Identification", section 10-3.
    async fn id_read(&mut self) -> Result<(), Deselected> {
        self.register_address(0, true).await?;
        for byte in ID {
            self.register_send(Some(byte)).await?;
        }
        loop {
            self.register_send(None).await?;
        }
    }

    /// "Deep Power-down", section 10-22.
    async fn power_down(&mut self) {
        if self.ends_after(0).await {
            self.is_down = true;
            self.ready_after(self.timing.requirements.down, "Deep Power-down (tDP)");
        }
    }

    /// CS# rose in deep power-down, after it fell at `began`: "returns to
    /// Stand-by mode if CS# pulses low for tCRDP".
    fn release(&mut self, began: Time) {
        let required = self.timing.requirements;
        if self.cx.now() - began < required.release_pulse {
            let by = "CS# low to end deep power-down (tCRDP)";
            self.cx.report(Finding::pulse_duration(self.cs.net(), self.cx.now(), by));
        }
        self.is_down = false;
        self.ready_after(required.release, "the end of deep power-down (tRES1)");
    }

    // ---- reading the memory ----

    /// "Read Data Bytes" and "at Higher Speed", sections 10-11 and 10-12.
    async fn read(&mut self, bytes: u32, dummies: u32) -> Result<(), Deselected> {
        if dummies == 0 {
            self.bus.period_set(MHZ_66);
        }
        let address = self.address(bytes).await?;
        self.dummies_skip(dummies).await?;
        self.memory_send(address).await
    }

    /// "OCTA Read Mode" and "OCTA DTR Read Mode", sections 10-13 and 10-14.
    async fn octal_read(&mut self) -> Result<(), Deselected> {
        let (dummies, period) = match self.dummies {
            0b111 => (6, MHZ_66),
            0b110 => (8, MHZ_84),
            0b101 => (10, MHZ_104),
            0b100 => (12, MHZ_104),
            code => (20 - 2 * u32::from(code), MHZ_133),
        };
        self.bus.period_set(period);
        let address = self.address(4).await?;
        self.even_check(address);
        self.dummies_skip(dummies).await?;
        self.memory_send(address).await
    }

    /// Note 6 of table 13: "The starting address must be even byte (A0 must be
    /// 0) in DTR OPI mode."
    fn even_check(&self, address: usize) {
        if self.mode == Mode::Dtr && !address.is_multiple_of(2) {
            self.undefined(ODD);
        }
    }

    /// The place in the memory of the byte that comes at `address`: figures 43
    /// and 72.
    fn place(&self, address: usize) -> usize {
        if self.mode == Mode::Dtr { address ^ 1 } else { address }
    }

    /// The memory from `address` on, within the section of Set Burst Length if
    /// there is one. "The address counter rolls over to 0".
    async fn memory_send(&mut self, mut address: usize) -> Result<(), Deselected> {
        let mut was = None;
        loop {
            let chunk = address / CHUNK;
            let error = (was != Some(chunk)).then(|| self.chunk_check(chunk));
            was = Some(chunk);
            let place = self.place(address);
            let byte = self.stored.get(|stored| stored.memory.get(place));
            self.send(Some(byte), error).await?;
            address = match self.wrap {
                Some(section) => address & !(section - 1) | (address + 1) & (section - 1),
                None => (address + 1) % SIZE,
            };
        }
    }

    /// Record a read of `chunk` if it was programmed twice. Whether ECS# is low
    /// for it.
    fn chunk_check(&mut self, chunk: usize) -> bool {
        if !self.stored.get(|stored| stored.doubled.contains(&chunk)) {
            return false;
        }
        if self.ecc & ECC_VALID == 0 {
            self.ecc_address = chunk * CHUNK;
        }
        // "stops counting once reach maximum value 15".
        let count = (self.ecc & 0xF).saturating_add(1).min(15);
        self.ecc = self.ecc & 0xF0 | ECC_VALID | ECC_DOUBLED | count;
        // 10b and 11b are for errors of bits alone.
        self.ecs & 0b10 == 0
    }

    /// "Burst Read", section 10-16.
    async fn wrap_set(&mut self) -> Result<(), Deselected> {
        self.register_address(0, false).await?;
        let Some(value) = self.value().await else { return Ok(()) };
        if !std::mem::take(&mut self.is_write_enabled) {
            return Ok(());
        }
        self.wrap = match value {
            0x01..=0x03 => Some(8 << value),
            0x10..=0x1F => None,
            _ => {
                self.undefined(RESERVED);
                None
            }
        };
        self.bus.deselect_set(self.timing.requirements.write_deselect);
        Ok(())
    }

    // ---- programming and erasing ----

    /// Begin a write that takes `time`, until the end of which WEL is set.
    fn write_begin(&mut self, time: Time) {
        let until = self.cx.now() + time;
        (self.write, self.is_write_enabled) = (Some(until), true);
        self.stored.with(|stored| stored.writing_until = Some(until));
        self.writes.raise();
        self.bus.deselect_set(self.timing.requirements.write_deselect);
    }

    /// Whether the chip may change `range` of the memory. If not, it sets
    /// `failure` in the security register, and resets WEL: sections 9-1 and
    /// 9-4.
    fn is_open(&mut self, range: Range<usize>, failure: u8) -> bool {
        let (status, configuration) =
            self.stored.get(|stored| (stored.status, stored.configuration));
        let bounded = protected(status, configuration);
        let is_open = range.end <= bounded.start || bounded.end <= range.start;
        if is_open {
            self.failures &= !failure;
        } else {
            self.failures |= failure;
            self.is_write_enabled = false;
        }
        is_open
    }

    /// "Page Program", section 10-21.
    async fn page_program(&mut self, bytes: u32) -> Result<(), Deselected> {
        let address = self.address(bytes).await?;
        let Some(data) = self.data().await else { return Ok(()) };
        if !self.is_write_enabled {
            return Ok(());
        }
        self.even_check(address);
        if data.is_empty() {
            self.undefined("a program of an MX25LM51245G without data");
            return Ok(());
        }
        let start = address & !(PAGE - 1);
        if !self.is_open(start..start + PAGE, P_FAIL) {
            return Ok(());
        }
        // Of more than 256 bytes the last ones count, as they take the places
        // of those before.
        let mut page = [0xFF; PAGE];
        for (address, byte) in (address..).zip(data) {
            page[self.place(address) % PAGE] = byte;
        }
        self.stored.with(|stored| program(stored, start, &page));
        self.write_begin(self.timing.cycles.program);
        Ok(())
    }

    /// "Sector Erase" and "Block Erase", sections 10-18 and 10-19.
    async fn erase(&mut self, bytes: u32, size: usize, time: Time) -> Result<(), Deselected> {
        let start = self.address(bytes).await? & !(size - 1);
        if self.ends_after(bytes.into()).await && self.is_write_enabled {
            self.range_erase(start..start + size, time);
        }
        Ok(())
    }

    /// "Chip Erase", section 10-20: it "will be only executed when BP3-BP0 all
    /// set to “0”".
    async fn chip_erase(&mut self) {
        if self.ends_after(0).await && self.is_write_enabled {
            self.range_erase(0..SIZE, self.timing.cycles.chip);
        }
    }

    fn range_erase(&mut self, range: Range<usize>, time: Time) {
        if !self.is_open(range.clone(), E_FAIL) {
            return;
        }
        self.stored.with(|stored| {
            let chunks = range.start / CHUNK..range.end / CHUNK;
            stored.doubled.retain(|chunk| !chunks.contains(chunk));
            stored.memory.clear(range);
        });
        self.write_begin(time);
    }

    // ---- the status, configuration and security registers ----

    /// "Read Status Register", section 10-4.
    async fn status_read(&mut self) -> Result<(), Deselected> {
        self.register_address(0, true).await?;
        loop {
            let busy = if self.is_busy() { WIP } else { 0 };
            let enabled = if self.is_write_enabled { WEL } else { 0 };
            let status = self.stored.get(|stored| stored.status);
            self.register_send(Some(status | busy | enabled)).await?;
        }
    }

    /// "Read Configuration Register", section 10-5.
    async fn configuration_read(&mut self) -> Result<(), Deselected> {
        self.register_address(1, true).await?;
        let value = self.stored.get(|stored| stored.configuration) | self.strength;
        loop {
            self.register_send(Some(value)).await?;
        }
    }

    /// "Read Security Register", section 10-9.
    async fn security_read(&mut self) -> Result<(), Deselected> {
        self.register_address(0, true).await?;
        loop {
            self.register_send(Some(self.failures)).await?;
        }
    }

    /// "Write Status Register (WRSR) / Write Configuration Register (WRCR)",
    /// section 10-6. In the SPI mode the configuration may follow the status,
    /// and in the OPI modes the address says which it is.
    async fn status_write(&mut self) -> Result<(), Deselected> {
        let [status, configuration] = if self.mode == Mode::Spi {
            let Some(bytes) = self.data().await else { return Ok(()) };
            if bytes.is_empty() || bytes.len() > 2 {
                return Ok(());
            }
            [bytes.first().copied(), bytes.get(1).copied()]
        } else {
            let address = self.number(4).await?;
            let Some(value) = self.value().await else { return Ok(()) };
            match address {
                0 => [Some(value), None],
                1 => [None, Some(value)],
                _ => {
                    self.undefined("another address than that of a register of an MX25LM51245G");
                    return Ok(());
                }
            }
        };
        if !self.is_write_enabled {
            return Ok(());
        }
        if let Some(status) = status {
            self.stored.with(|stored| stored.status = status & BP);
        }
        if let Some(value) = configuration {
            if value & PBE != 0 {
                self.unmodelled("the preamble bits of an MX25LM51245G (PBE)");
            }
            // TB is "OTP".
            self.stored.with(|stored| stored.configuration |= value & TB);
            self.strength = value & ODS;
        }
        self.write_begin(self.timing.cycles.status);
        Ok(())
    }

    // ---- Configuration Register 2 ----

    /// "Read Configuration Register 2", section 10-7: "Except CRCERR bit, the
    /// Read Configuration Register 2 command would be rejected while Internal
    /// write operation is in progress (WIP=1)."
    async fn modes_read(&mut self) -> Result<(), Deselected> {
        let address = self.number(4).await?;
        if self.is_busy() && address != CRC_STATUS {
            return Ok(());
        }
        if self.mode != Mode::Spi {
            self.dummies_skip(4).await?;
        }
        let failed = self.ecc_address;
        let is_valid = self.ecc & ECC_VALID != 0;
        let value = match address {
            MODES => Some(self.mode as u8),
            DQS_MODES => Some(0),
            DUMMIES => Some(self.dummies),
            ECS => Some(self.ecs),
            CRC => Some(self.crc),
            ECC_STATUS => Some(self.ecc),
            0xC00 => is_valid.then_some(failed as u8 & 0xF0),
            0xD00 => is_valid.then_some((failed >> 8) as u8),
            0xE00 => is_valid.then_some((failed >> 16) as u8),
            0xF00 => is_valid.then_some((failed >> 24) as u8),
            DEFAULTS => Some(self.stored.get(|stored| stored.defaults)),
            CRC_STATUS => Some(if self.has_crc_error { CRC_ERROR } else { 0 }),
            _ => {
                self.undefined("an address without a Configuration Register 2");
                None
            }
        };
        loop {
            self.register_send(value).await?;
        }
    }

    /// "Write Configuration Register 2", section 10-8. An instruction of
    /// another length "will be rejected and not executed, and the Write Enable
    /// Latch (WEL) bit is reset."
    async fn modes_write(&mut self) -> Result<(), Deselected> {
        let address = self.number(4).await?;
        let value = self.value().await;
        if self.is_busy() && address != CRC_STATUS {
            return Ok(());
        }
        if !std::mem::take(&mut self.is_write_enabled) {
            return Ok(());
        }
        let Some(value) = value else { return Ok(()) };
        self.bus.deselect_set(self.timing.requirements.write_deselect);
        match address {
            MODES => self.mode_set(value),
            DQS_MODES if value & 0b11 != 0 => {
                self.unmodelled("DQS of an MX25LM51245G in STR OPI, or its pre-cycle (CR2 200h)");
            }
            DUMMIES if value <= 0b111 => self.dummies = value,
            ECS if value <= 0b11 => self.ecs = value,
            CRC if value & 0b1000_1110 == 0 => self.crc = value,
            // Notes 5 and 6: a write of 0 clears the status.
            ECC_STATUS if value == 0 => self.ecc = 0,
            CRC_STATUS if value == 0 => self.has_crc_error = false,
            DEFAULTS => self.defaults_set(value),
            DQS_MODES if value == 0 => {}
            DQS_MODES | DUMMIES | ECS | CRC | ECC_STATUS | CRC_STATUS => self.undefined(RESERVED),
            address if ECC_ADDRESS.contains(&address) => {
                self.undefined("a write to the address of an ECC failure of an MX25LM51245G");
            }
            _ => self.undefined("an address without a Configuration Register 2"),
        }
        Ok(())
    }

    /// Note 8 of section 9-3: "it is not allowed directly from “01h” to “10h”."
    fn mode_set(&mut self, value: u8) {
        match mode(value) {
            Some(new) if new == self.mode || new == Mode::Spi || self.mode == Mode::Spi => {
                self.mode = new;
            }
            Some(_) => {
                self.undefined("a switch of an MX25LM51245G between STR OPI and DTR OPI");
            }
            None => self.undefined(RESERVED),
        }
    }

    /// The bits at 40000000h, each of which can only be programmed to 0.
    fn defaults_set(&mut self, value: u8) {
        let was = self.stored.get(|stored| stored.defaults);
        let new = was & value;
        if value | CRC_DISABLED | DEFAULT_MODES != 0xFF || new & DEFAULT_MODES == 0 {
            self.undefined(RESERVED);
            return;
        }
        if new & CRC_DISABLED == 0 {
            self.unmodelled("the parity check of an MX25LM51245G (CRCEN#)");
        }
        self.stored.with(|stored| stored.defaults = new);
        self.write_begin(self.timing.cycles.defaults);
    }
}

/// The mode that DOPI and SOPI of `bits` select, unless that is reserved.
fn mode(bits: u8) -> Option<Mode> {
    match bits {
        0b00 => Some(Mode::Spi),
        0b01 => Some(Mode::Str),
        0b10 => Some(Mode::Dtr),
        _ => None,
    }
}

/// Whether the chip takes the instruction `code` while it is busy: sections
/// 10-4, 10-5, 10-7, 10-9, 10-27, 10-29 and 10-30.
fn is_taken_busy(code: u8) -> bool {
    matches!(code, 0x05 | 0x15 | 0x2B | 0x71 | 0x72 | 0xB0 | 0x00 | 0x66 | 0x99)
}

/// What the instruction `code` is that the tables have and the model has not.
fn unmodelled(code: u8) -> Option<&'static str> {
    match code {
        0x5A => Some("Read SFDP Mode (5Ah) of an MX25LM51245G"),
        0xB0 | 0x30 => Some("suspend and resume (B0h, 30h) of an MX25LM51245G"),
        0xB1 | 0xC1 | 0x2F => Some("the secured OTP (B1h, C1h, 2Fh) of an MX25LM51245G"),
        0x16..=0x18 => Some("fast boot (16h, 17h, 18h) of an MX25LM51245G"),
        0x27..=0x29 | 0x2C | 0x2D | 0x68 | 0x7E | 0x98 | 0xE0..=0xE4 => {
            Some("advanced sector protection of an MX25LM51245G")
        }
        _ => None,
    }
}

/// What BP3 to BP0 and TB protect: table 3.
fn protected(status: u8, configuration: u8) -> Range<usize> {
    let size = match (status & BP) >> 2 {
        0 => 0,
        level => (BLOCK << (level - 1).min(10)).min(SIZE),
    };
    if configuration & TB == 0 { SIZE - size..SIZE } else { 0..size }
}

/// Program `page` at `start`: clear the bits that it has as 0. A chunk that has
/// some already is programmed twice.
fn program(stored: &mut Stored, start: usize, page: &[u8; PAGE]) {
    for (address, data) in (start..).step_by(CHUNK).zip(page.chunks(CHUNK)) {
        if data.iter().all(|&byte| byte == 0xFF) {
            continue;
        }
        let was = stored.memory.read(address..address + CHUNK);
        if was.iter().any(|&byte| byte != 0xFF) {
            stored.doubled.insert(address / CHUNK);
        }
        for (address, (&new, was)) in (address..).zip(data.iter().zip(was)) {
            stored.memory.set(address, was & new);
        }
    }
}
