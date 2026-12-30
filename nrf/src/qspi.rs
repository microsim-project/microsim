//! QSPI, the quad SPI for an external flash memory.
//!
//! 4413_417 v1.11 section 6.19. EasyDMA moves blocks between the RAM and the
//! memory, whose instructions the QSPI sends by itself, and firmware sends any
//! other as a custom instruction. The CPU reads the memory and executes from it
//! through a window at 0x1200_0000, the XIP region.
//!
//! # Instructions
//!
//! Figures 93 to 110 have the lines of the reads and the writes. IO2 is low and
//! IO3 high where an instruction does not use them. The figures leave out what
//! comes before:
//!
//! - READSTART, WRITESTART and ERASESTART first read the memory's status
//!   register until its bit WIP, bit 0, is 0. nrfx has that in its driver:
//!   "Write, read, and erase operations check memory device busy state before
//!   starting the operation."
//! - Each page of a write, and an erase, has a WREN before it.
//! - ACTIVATE sends the instruction in ADDRCONF if that has one, and then reads
//!   the status register until WIP is 0.
//!
//! READY comes with the end of the last instruction. The memory may still be
//! writing then.
// TODO: check on hardware when the QSPI reads the status register, and that
// READY does not wait for the last page.
//!
//! Between instructions an nRF52840-QIAA-D drove IO0 and IO2 low and IO3 high,
//! and left IO1 alone. So does this from ENABLE on, and after an instruction
//! from two cycles after CSN has risen: see [`TURNAROUND`].
//!
//! CINSTRDAT has two sides, by that chip: what firmware writes is sent, and
//! what it reads is the response. The bytes beyond a response are those of an
//! earlier one. A read after a write that nothing has sent is a finding, as it
//! was not measured.
//!
//! # Timing
//!
//! CSN falls half a period of SCK before the first bit and rises half a period
//! after the last one, as in the figures, and stays high for SCKDELAY. Nothing
//! else takes time.
//!
//! IFTIMING has the input read RXDELAY cycles of 64 MHz after the rising edge
//! of SCK. After reset that is two cycles, which at 32 MHz is a whole period,
//! so that by those words the QSPI would read the next bit. It works on
//! hardware at that rate, so a bit is read no later here than SCK falls.
//!
//! By IFCONFIG1 mode 3 captures data at the falling edge, by its CPOL and CPHA
//! of 1 at the rising one, as IFTIMING has it. The latter is done here.
// TODO: measure on hardware: when a bit is read, and the edges of mode 3.
//!
//! # Execution in place
//!
//! A read in the XIP region reads as many bytes from the memory, with the
//! instruction of READOC, and the CPU waits for them. The next read goes on in
//! the same instruction if it is of the bytes that follow, and CSN stays low
//! until something else is done. That is by the rates of section 6.19.11.1:
//! 8 MHz for instructions of 16 bits are the four periods of 32 MHz in which
//! four lines have their data, without an opcode or an address.
//!
//! The document does not say that such a read waits while the memory writes,
//! and it does not here. A write to the region is a bus error, which stops the
//! run.
// TODO: check on hardware: when CSN rises, whether a read of a byte reads more,
// and what a read does while the memory writes.
//!
//! # Deep power-down
//!
//! With DPMENABLE, a change of DPMEN sends the memory DP or DPE. ENTER or EXIT
//! of DPMDUR later STATUS.DPM changes, and READY comes. The QSPI does not wait
//! for the memory to have written what it writes before DP.
// TODO: check that on hardware.
//!
//! # Activation
//!
//! ACTIVATE also gives READY while the QSPI is disabled or has no pins, as
//! nrfx's workaround for erratum 215 waits for it then: "Disconnect pins to not
//! wait for response from external memory." A line without a pin reads as 0.
//!
//! STATUS.READY is 0 until the QSPI is activated, as after reset. Bit 1, which
//! the document has as reserved, read as 1 on an nRF52840-QIAA-D.
//!
//! On that chip READY came 7.7 µs after firmware began to set the QSPI up,
//! where the read of the status register takes 1 µs. That leaves 4 to 6 µs for
//! the activation, and it takes 5 here: see [`ACTIVATION`].
// TODO: measure the time from ACTIVATE to READY by the PPI.
//!
//! # Errata
//!
//! Of 4413_679 v1.4:
//!
//! - 122: it draws current once disabled, until firmware writes 1 to an address
//!   without a register. That write is let through.
//! - 244: a transfer goes wrong if the HFCLK switches between the HFXO and the
//!   HFINT during it. That is a fault here.
//! - 215: an access to a register above IFCONFIG1 after one to the XIP region
//!   can halt the CPU, until an ACTIVATE has given READY. That is a fault here.
//! - 216: of two consecutive loads in the XIP region, by code elsewhere, of
//!   which the first loads the address of the second, the data is wrong. That
//!   is a fault here. The QSPI only sees the accesses, so that it takes a
//!   second address within the 4 kB from the loaded one, which an offset
//!   reaches, for one that comes of it. If that is as close to the first
//!   address, only the loaded address itself counts.
//!
//! # What is a fault
//!
//! What the document does not define or allow:
//!
//! - a task or a custom instruction of a QSPI that is busy, or but for ACTIVATE
//!   and DEACTIVATE one that is not activated, or in a long frame
//! - a write of a register but those of the next transfer while it is busy
//! - a transfer that is empty, or not of whole words, or outside the RAM
//! - an address above 24 bits without 32-bit addressing
//! - an operation without the pins that it needs
//! - an operation while the memory is in deep power-down
//! - a read in the XIP region under the same conditions as an operation
//! - a change of DPMEN without DPMENABLE
//! - a reserved value of a register

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Size};
use microsim_core::sim::join;
use microsim_core::sim::net::{InputId, Level, NetId};

use crate::Shared;
use crate::interface::{self, Block, Io, Model, Refused};
use crate::nvmc::Area;
use crate::pads::{Use, input_peek, pin_float, pin_output, pin_release, pin_take};
use crate::serial::Serial;

const ACTIVATE: u32 = 0x000;
const READSTART: u32 = 0x004;
const WRITESTART: u32 = 0x008;
const ERASESTART: u32 = 0x00C;
const DEACTIVATE: u32 = 0x010;
/// What the workaround for erratum 122 writes 1 to.
const ERRATUM_122: u32 = 0x054;
const READY: u32 = 0x100;
const ENABLE: u32 = 0x500;
const READ_SRC: u32 = 0x504;
const READ_DST: u32 = 0x508;
const READ_CNT: u32 = 0x50C;
const WRITE_DST: u32 = 0x510;
const WRITE_SRC: u32 = 0x514;
const WRITE_CNT: u32 = 0x518;
const ERASE_PTR: u32 = 0x51C;
const ERASE_LEN: u32 = 0x520;
const PSEL_SCK: u32 = 0x524;
const PSEL_CSN: u32 = 0x528;
const PSEL_IO0: u32 = 0x530;
const PSEL_IO3: u32 = 0x53C;
const XIPOFFSET: u32 = 0x540;
const IFCONFIG0: u32 = 0x544;
const IFCONFIG1: u32 = 0x600;
const STATUS: u32 = 0x604;
const DPMDUR: u32 = 0x614;
const ADDRCONF: u32 = 0x624;
const CINSTRCONF: u32 = 0x634;
const CINSTRDAT0: u32 = 0x638;
const CINSTRDAT1: u32 = 0x63C;
const IFTIMING: u32 = 0x640;

/// ERASE.LEN: the opcodes of its values.
const SECTOR_ERASE: u8 = 0x20;
const BLOCK_ERASE: u8 = 0xD8;
const CHIP_ERASE: u8 = 0xC7;

/// IFCONFIG0.
const WRITEOC: u32 = 3;
const ADDRMODE_32: u32 = 1 << 6;
const DPMENABLE: u32 = 1 << 7;
const PPSIZE_512: u32 = 1 << 12;
const IFCONFIG0_BITS: u32 = 0x3F | ADDRMODE_32 | DPMENABLE | PPSIZE_512;

/// IFCONFIG1. Its value after reset has reserved bits that are 1.
const IFCONFIG1_RESET: u32 = 0x0004_0480;
const IFCONFIG1_RESERVED: u32 = 0x0CFF_FF00;
const DPMEN: u32 = 1 << 24;
const MODE_3: u32 = 1 << 25;
const SCKFREQ: u32 = 28;
/// The cycles of SCKDELAY's unit, a period of 16 MHz.
const SCKDELAY_UNIT: u64 = 4;

/// The cycles of the unit of DPMDUR, "256 * 62.5 ns".
const DPMDUR_UNIT: u64 = 1024;

/// The cycles from the rise of CSN until the QSPI drives the data lines again.
/// A memory takes a few nanoseconds to release them.
// TODO: measure when the QSPI does so.
const TURNAROUND: u64 = 2;

/// The cycles of an activation before the memory's status register is read.
const ACTIVATION: u64 = 256;

/// STATUS.
const STATUS_RESERVED: u32 = 1 << 1;
const STATUS_DPM: u32 = 1 << 2;
const STATUS_READY: u32 = 1 << 3;
const SREG: u32 = 24;

/// ADDRCONF.
const ADDRCONF_RESET: u32 = 0xB7;
const ADDRCONF_MODE: u32 = 24;
const ADDRCONF_WIPWAIT: u32 = 1 << 26;
const ADDRCONF_WREN: u32 = 1 << 27;

/// CINSTRCONF.
const CINSTRCONF_RESET: u32 = 0x2000;
const LENGTH: u32 = 8;
const LIO2: u32 = 1 << 12;
const LIO3: u32 = 1 << 13;
const WIPWAIT: u32 = 1 << 14;
const WREN: u32 = 1 << 15;
const LFEN: u32 = 1 << 16;
const LFSTOP: u32 = 1 << 17;

const RXDELAY: u32 = 8;

/// The memory's instructions that the QSPI sends by itself, and the bit of the
/// status register that says that the memory writes.
const RDSR: u8 = 0x05;
const WRITE_ENABLE: u8 = 0x06;
const WIP: u8 = 1;
const POWER_DOWN: u8 = 0xB9;
const POWER_DOWN_EXIT: u8 = 0xAB;

/// How many cycles after a load the next instruction loads, if it is one too,
/// and how far its address can be from what is in its register. A NOP between
/// the two takes no cycle, so they count as consecutive.
const CONSECUTIVE: u64 = 2;
const LOAD_OFFSETS: u32 = 4096;

/// The signals: SCK, CSN, and IO0 to IO3 from `IO` on.
const SCK: usize = 0;
const CSN: usize = 1;
const IO: usize = 2;
const SIGNALS: usize = 6;
/// The data lines.
const LINES: usize = 4;

/// The levels of IO2 and IO3 where an instruction does not use them, by the
/// figures.
const UNUSED: [bool; 2] = [false, true];

/// The levels of the data lines between instructions, where the QSPI drives
/// them.
const IDLE: [Option<bool>; LINES] = [Some(false), None, Some(UNUSED[0]), Some(UNUSED[1])];

/// A block transfer.
#[derive(Clone, Copy, Default)]
struct Transfer {
    flash: u32,
    ram: u32,
    size: u32,
}

/// What the QSPI is doing.
#[derive(Clone, Copy)]
enum Operation {
    Activate,
    Read(Transfer),
    Write(Transfer),
    /// Erase what is at the address, or everything, with the instruction that
    /// has the opcode.
    Erase(u8, Option<u32>),
    /// Send the custom instruction that CINSTRCONF has, or the next part of a
    /// long frame.
    Custom,
    /// Have the memory enter deep power-down, or leave it.
    PowerDown(bool),
    /// Read from an address of the memory for the CPU.
    Fetch(u32, Size),
}

/// A word that the CPU loaded from the XIP region.
#[derive(Clone, Copy)]
struct Load {
    /// The offset in the region.
    from: u32,
    value: u32,
    /// The cycle at which the CPU got it.
    at: u64,
}

#[derive(Clone)]
pub(crate) struct Qspi {
    ram: Area,
    /// The address of the XIP region.
    xip: u32,
    is_enabled: bool,
    is_active: bool,
    read: Transfer,
    write: Transfer,
    erase: (u32, u32),
    psel: [u32; SIGNALS],
    xip_offset: u32,
    ifconfig: [u32; 2],
    dpmdur: u32,
    addrconf: u32,
    cinstrconf: u32,
    /// What CINSTRDAT sends.
    cinstrdat: [u8; 8],
    /// What came back, and whether CINSTRDAT was written since.
    response: [u8; 8],
    is_unsent: bool,
    rxdelay: u32,
    /// What the QSPI read last from the memory's status register.
    sreg: u8,
    operation: Option<Operation>,
    /// The levels of IO2 and IO3 of a long frame that has begun and not ended.
    long: Option<[bool; 2]>,
    /// The finding of a custom instruction whose response has no byte that the
    /// memory drove, until firmware reads it.
    unclear: Option<Finding<()>>,
    /// The cycle at which CSN rose last.
    released: u64,
    /// The cycle at which the QSPI drives the data lines again after that.
    idle_due: Option<u64>,
    /// The memory is in deep power-down.
    is_down: bool,
    /// The address of the byte that comes next in the instruction of the last
    /// read in the XIP region, which has not ended.
    stream: Option<u32>,
    /// There was a read in the XIP region since READY of the last ACTIVATE.
    is_halting: bool,
    /// The last access to the XIP region, if it loaded a word.
    load: Option<Load>,
}

impl Qspi {
    /// One with the RAM at `ram` and the XIP region from `xip` on.
    pub fn new(ram: Area, xip: u32) -> Qspi {
        Qspi {
            ram,
            xip,
            is_enabled: false,
            is_active: false,
            read: Transfer::default(),
            write: Transfer::default(),
            erase: (0, 0),
            psel: [u32::MAX; SIGNALS],
            xip_offset: 0,
            ifconfig: [0, IFCONFIG1_RESET],
            dpmdur: u32::MAX,
            addrconf: ADDRCONF_RESET,
            cinstrconf: CINSTRCONF_RESET,
            cinstrdat: [0; 8],
            response: [0; 8],
            is_unsent: false,
            rxdelay: 2,
            sreg: 0,
            operation: None,
            long: None,
            unclear: None,
            released: 0,
            idle_due: None,
            is_down: false,
            stream: None,
            is_halting: false,
            load: None,
        }
    }

    /// The pin of `signal`, if the QSPI has one.
    fn pin(&self, signal: usize) -> Option<usize> {
        Serial::pin_of(self.psel[signal]).filter(|_| self.is_enabled)
    }

    fn is_mode_3(&self) -> bool {
        self.ifconfig[1] & MODE_3 != 0
    }

    /// How the QSPI has the pin of `signal` between instructions.
    fn uses(&self, signal: usize) -> Use {
        match signal {
            SCK => Use::Output(self.is_mode_3()),
            CSN => Use::Output(true),
            _ => Use::Input,
        }
    }

    /// Take the pin of `signal` from the GPIO, if there is one.
    fn signal_take(&self, signal: usize, bus: &mut BusCx) -> Result<(), Refused> {
        let Some(pin) = self.pin(signal) else { return Ok(()) };
        pin_take(bus, pin, self.uses(signal))?;
        if self.idle_due.is_none()
            && let Some(high) = signal.checked_sub(IO).and_then(|line| IDLE[line])
        {
            pin_output(bus, pin, high);
        }
        Ok(())
    }

    /// Give the pin of `signal` back.
    fn signal_release(&self, signal: usize, bus: &mut BusCx) {
        let Some(pin) = self.pin(signal) else { return };
        if self.uses(signal) == Use::Input {
            pin_float(bus, pin);
        }
        pin_release(bus, pin, self.uses(signal));
    }

    fn enable(&mut self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        if value > 1 {
            return Err(Refused::Undefined("a reserved value of ENABLE"));
        }
        if self.is_enabled == (value == 1) {
            return Ok(());
        }
        for signal in 0..SIGNALS {
            self.signal_release(signal, bus);
        }
        self.is_enabled = value == 1;
        (self.is_active, self.long) = (false, None);
        (0..SIGNALS).try_for_each(|signal| self.signal_take(signal, bus))
    }

    /// Refuse an operation unless the QSPI is ready for it and has the pins for
    /// `lines` data lines, of which it needs IO0 and IO1 always.
    fn ready_check(&self, lines: usize) -> Result<(), Refused> {
        if !self.is_active {
            return Err(Refused::Undefined("an operation of a QSPI that is not activated"));
        }
        if self.is_down {
            return Err(Refused::Undefined(
                "an operation of the QSPI while the memory is in deep power-down",
            ));
        }
        if (0..IO + lines.max(2)).any(|signal| self.pin(signal).is_none()) {
            return Err(Refused::Undefined("an operation of the QSPI without the pins it needs"));
        }
        Ok(())
    }

    /// Refuse a block at `address` of the memory that does not fit the
    /// addresses.
    fn address_check(&self, address: u32, size: u32) -> Result<(), Refused> {
        if !address.is_multiple_of(4) {
            return Err(Refused::Undefined("an address of the QSPI that is not word-aligned"));
        }
        let bits = if self.ifconfig[0] & ADDRMODE_32 == 0 { 24 } else { 32 };
        if u64::from(address) + u64::from(size) > 1 << bits {
            return Err(Refused::Undefined("a block of the QSPI beyond its addresses"));
        }
        Ok(())
    }

    fn transfer_check(&self, transfer: Transfer) -> Result<Transfer, Refused> {
        let Transfer { flash, ram, size } = transfer;
        self.address_check(flash, size)?;
        if size == 0 || !size.is_multiple_of(4) || !ram.is_multiple_of(4) {
            return Err(Refused::Undefined("a transfer of the QSPI that is not of whole words"));
        }
        let (start, length) = self.ram;
        if ram < start || u64::from(ram) + u64::from(size) > u64::from(start) + u64::from(length) {
            return Err(Refused::Undefined("an EasyDMA buffer outside the RAM"));
        }
        Ok(transfer)
    }

    /// End the instruction that a read in the XIP region left open.
    fn stream_end(&mut self, io: &mut Io) {
        if self.stream.take().is_some() {
            self.lines_release(io);
        }
    }

    /// Refuse an access to the register at `offset` that erratum 215 concerns.
    fn halt_check(&self, offset: u32) -> Result<(), Refused> {
        if self.is_halting && offset > IFCONFIG1 {
            return Err(Refused::Undefined(
                "an access to a register of the QSPI above IFCONFIG1 after one to the XIP \
                 region, which halts the CPU (erratum 215)",
            ));
        }
        Ok(())
    }

    /// Refuse a read at `offset` in the XIP region that erratum 216 concerns.
    fn race_check(&mut self, offset: u32, cycle: u64) -> Result<(), Refused> {
        let Some(Load { from, value, at }) = self.load.take() else { return Ok(()) };
        let reached = |base: u32| offset.wrapping_sub(base) < LOAD_OFFSETS;
        let pointer = value.wrapping_sub(self.xip);
        let is_dependent = offset == pointer || reached(pointer) && !reached(from);
        if cycle <= at + CONSECUTIVE && is_dependent {
            return Err(Refused::Undefined(
                "a load in the XIP region from the address that the load before it got there \
                 (erratum 216)",
            ));
        }
        Ok(())
    }

    fn deactivate(&mut self, io: &mut Io) {
        if self.long.take().is_some() {
            self.lines_release(io);
        }
        self.is_active = false;
        io.event(READY);
    }

    /// End an instruction: CSN rises.
    fn lines_release(&mut self, io: &mut Io) {
        if let Some(sck) = self.pin(SCK) {
            pin_output(io.bus, sck, self.is_mode_3());
        }
        if let Some(csn) = self.pin(CSN) {
            pin_output(io.bus, csn, true);
        }
        for pin in (IO..SIGNALS).filter_map(|signal| self.pin(signal)) {
            pin_float(io.bus, pin);
        }
        self.released = io.bus.cycle;
        self.idle_due = Some(io.bus.cycle + TURNAROUND);
        io.wake();
    }

    fn erase(&self) -> Result<Operation, Refused> {
        let (address, length) = self.erase;
        let opcode = match length {
            0 => SECTOR_ERASE,
            1 => BLOCK_ERASE,
            _ => return Ok(Operation::Erase(CHIP_ERASE, None)),
        };
        self.address_check(address, 0)?;
        Ok(Operation::Erase(opcode, Some(address)))
    }

    /// Write CINSTRCONF, which sends the instruction.
    fn custom(&mut self, value: u32, io: &mut Io) -> Result<(), Refused> {
        self.ready_check(1)?;
        if value >> 18 != 0 || !(1..=9).contains(&(value >> LENGTH & 0xF)) {
            return Err(Refused::Undefined("a reserved value of CINSTRCONF"));
        }
        if value & (LFEN | LFSTOP) == LFSTOP {
            return Err(Refused::Undefined("LFSTOP of CINSTRCONF without LFEN"));
        }
        if self.long.is_some() && value & (LFEN | WIPWAIT | WREN) != LFEN {
            return Err(Refused::Undefined(
                "a CINSTRCONF without LFEN, or with WIPWAIT or WREN, in a long frame",
            ));
        }
        self.cinstrconf = value;
        self.operation = Some(Operation::Custom);
        io.wake();
        Ok(())
    }

    fn psel_write(&mut self, signal: usize, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        if self.long.is_some() {
            return Err(Refused::Undefined("a write of a PSEL register in a long frame"));
        }
        self.signal_release(signal, bus);
        self.psel[signal] = value;
        self.signal_take(signal, bus)
    }

    fn ifconfig_write(&mut self, n: usize, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let is_reserved = match n {
            0 => value & !IFCONFIG0_BITS != 0 || value & 7 > 4,
            _ => (value ^ IFCONFIG1_RESET) & IFCONFIG1_RESERVED != 0,
        };
        if is_reserved {
            return Err(Refused::Undefined("a reserved value of IFCONFIG0 or IFCONFIG1"));
        }
        if self.long.is_some() {
            return Err(Refused::Undefined("a write of IFCONFIG0 or IFCONFIG1 in a long frame"));
        }
        let changed = self.ifconfig[n] ^ value;
        self.ifconfig[n] = value;
        if let Some(sck) = self.pin(SCK) {
            pin_output(bus, sck, self.is_mode_3());
        }
        if n == 1 && changed & DPMEN != 0 {
            self.power_down(value & DPMEN != 0)?;
        }
        Ok(())
    }

    /// Have the memory enter deep power-down, or leave it.
    fn power_down(&mut self, enters: bool) -> Result<(), Refused> {
        if self.ifconfig[0] & DPMENABLE == 0 || !self.is_active {
            return Err(Refused::Undefined(
                "a change of DPMEN without DPMENABLE, or of a QSPI that is not activated",
            ));
        }
        self.operation = Some(Operation::PowerDown(enters));
        Ok(())
    }

    /// Write a register of the next transfer, which may be done during one, as
    /// nrfx does it: "read operations can be double-buffered".
    fn transfer_write(&mut self, offset: u32, value: u32) -> Option<Result<(), Refused>> {
        let register = match offset {
            READ_SRC => &mut self.read.flash,
            READ_DST => &mut self.read.ram,
            READ_CNT => &mut self.read.size,
            WRITE_DST => &mut self.write.flash,
            WRITE_SRC => &mut self.write.ram,
            WRITE_CNT => &mut self.write.size,
            ERASE_PTR => &mut self.erase.0,
            ERASE_LEN => &mut self.erase.1,
            _ => return None,
        };
        let limit = match offset {
            READ_CNT | WRITE_CNT => 0x3_FFFF,
            ERASE_LEN => 2,
            _ => u32::MAX,
        };
        if value > limit {
            return Some(Err(Refused::Undefined("a reserved value of a CNT or of ERASE.LEN")));
        }
        *register = value;
        Some(Ok(()))
    }

    /// The bus as the registers have it.
    fn port(&self, bus: &BusCx) -> Port {
        let pins: [_; SIGNALS] = std::array::from_fn(|signal| self.pin(signal));
        let pads = &bus.shared::<Shared>().pads;
        let input = |line: usize| pins[IO + line].and_then(|pin| pads.pin(pin)?.input());
        let half = u64::from(self.ifconfig[1] >> SCKFREQ) + 1;
        Port {
            half,
            delay: half.min(self.rxdelay.into()),
            // Of a delay of 0 a cycle remains, without which CSN would not
            // rise.
            gap: (u64::from(self.ifconfig[1] & 0xFF) * SCKDELAY_UNIT).max(1),
            pins,
            inputs: std::array::from_fn(input),
            address: if self.ifconfig[0] & ADDRMODE_32 == 0 { 3 } else { 4 },
            unused: self.long.unwrap_or(UNUSED),
            hfxo: bus.shared::<Shared>().hfxo,
        }
    }
}

/// The number of the signal that the PSEL register at `offset` has.
fn signal_of(offset: u32) -> Option<usize> {
    match offset {
        PSEL_SCK => Some(SCK),
        PSEL_CSN => Some(CSN),
        PSEL_IO0..=PSEL_IO3 => Some(IO + (offset - PSEL_IO0) as usize / 4),
        _ => None,
    }
}

impl Model for Qspi {
    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        if self.operation.is_some() {
            return Err(Refused::Undefined("a task of a QSPI that is busy"));
        }
        if self.long.is_some() && task != DEACTIVATE {
            return Err(Refused::Undefined("a task of the QSPI in a long frame"));
        }
        self.stream_end(io);
        let operation = match task {
            ACTIVATE => Operation::Activate,
            READSTART => {
                self.ready_check(self.read_format().data)?;
                Operation::Read(self.transfer_check(self.read)?)
            }
            WRITESTART => {
                self.ready_check(self.write_format().data)?;
                Operation::Write(self.transfer_check(self.write)?)
            }
            ERASESTART => {
                self.ready_check(1)?;
                self.erase()?
            }
            DEACTIVATE => {
                self.deactivate(io);
                return Ok(());
            }
            _ => return Err(Refused::NoModel),
        };
        self.operation = Some(operation);
        io.wake();
        Ok(())
    }

    fn next(&self, _: &Io) -> Option<u64> {
        self.idle_due
    }

    /// Drive the data lines again after an instruction.
    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.idle_due = None;
        for (line, level) in IDLE.into_iter().enumerate() {
            if let (Some(pin), Some(high)) = (self.pin(IO + line), level) {
                pin_output(io.bus, pin, high);
            }
        }
        Ok(())
    }

    fn window_read(&mut self, offset: u32, size: Size, io: &mut Io) -> Result<(), Refused> {
        if self.operation.is_some() || self.long.is_some() {
            return Err(Refused::Undefined("a read in the XIP region while the QSPI is busy"));
        }
        self.ready_check(self.read_format().data)?;
        self.race_check(offset, io.bus.cycle)?;
        let address = self.xip_offset.checked_add(offset);
        let is_wide = self.ifconfig[0] & ADDRMODE_32 != 0;
        let address = address.filter(|address| is_wide || address >> 24 == 0);
        let address =
            address.ok_or(Refused::Undefined("a read in the XIP region beyond 24 bits"))?;
        self.is_halting = true;
        self.operation = Some(Operation::Fetch(address, size));
        Ok(())
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        self.halt_check(offset)?;
        if let Some(signal) = signal_of(offset) {
            return Ok(self.psel[signal]);
        }
        Ok(match offset {
            ENABLE => self.is_enabled.into(),
            READ_SRC => self.read.flash,
            READ_DST => self.read.ram,
            READ_CNT => self.read.size,
            WRITE_DST => self.write.flash,
            WRITE_SRC => self.write.ram,
            WRITE_CNT => self.write.size,
            ERASE_PTR => self.erase.0,
            ERASE_LEN => self.erase.1,
            XIPOFFSET => self.xip_offset,
            IFCONFIG0 => self.ifconfig[0],
            IFCONFIG1 => self.ifconfig[1],
            STATUS => {
                let is_ready = self.is_active && self.operation.is_none();
                STATUS_RESERVED
                    | u32::from(self.sreg) << SREG
                    | if is_ready { STATUS_READY } else { 0 }
                    | if self.is_down { STATUS_DPM } else { 0 }
            }
            DPMDUR => self.dpmdur,
            ADDRCONF => self.addrconf,
            CINSTRCONF => self.cinstrconf,
            CINSTRDAT0 | CINSTRDAT1 if self.operation.is_some() => {
                return Err(Refused::Undefined("a read of CINSTRDAT while the QSPI is busy"));
            }
            CINSTRDAT0 | CINSTRDAT1 => {
                if let Some(finding) = self.unclear.take() {
                    io.bus.report(finding);
                }
                if self.is_unsent {
                    io.undocumented("the QSPI's CINSTRDAT, read after a write that was not sent,");
                }
                let bytes = self.response.as_chunks().0;
                u32::from_le_bytes(bytes[(offset - CINSTRDAT0) as usize / 4])
            }
            IFTIMING => self.rxdelay << RXDELAY,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        self.halt_check(offset)?;
        if let Some(written) = self.transfer_write(offset, value) {
            return written;
        }
        if self.operation.is_some() {
            return Err(Refused::Undefined("a write of a register of a QSPI that is busy"));
        }
        self.stream_end(io);
        if let Some(signal) = signal_of(offset) {
            return self.psel_write(signal, value, io.bus);
        }
        match offset {
            ERRATUM_122 if value == 1 => {}
            ENABLE => self.enable(value, io.bus)?,
            XIPOFFSET if !value.is_multiple_of(4) => {
                return Err(Refused::Undefined("an XIPOFFSET that is not a multiple of 4"));
            }
            XIPOFFSET => self.xip_offset = value,
            IFCONFIG0 => self.ifconfig_write(0, value, io.bus)?,
            IFCONFIG1 => self.ifconfig_write(1, value, io.bus)?,
            STATUS => {
                return Err(Refused::Undefined("a write of STATUS, which can only be read"));
            }
            DPMDUR => self.dpmdur = value,
            ADDRCONF if value >> 28 != 0 => {
                return Err(Refused::Undefined("a write of 1 to a reserved bit of ADDRCONF"));
            }
            ADDRCONF => self.addrconf = value,
            CINSTRCONF => self.custom(value, io)?,
            CINSTRDAT0 | CINSTRDAT1 => {
                let bytes = self.cinstrdat.as_chunks_mut().0;
                bytes[(offset - CINSTRDAT0) as usize / 4] = value.to_le_bytes();
                self.is_unsent = true;
            }
            IFTIMING if value & !(7 << RXDELAY) != 0 => {
                return Err(Refused::Undefined("a write of 1 to a reserved bit of IFTIMING"));
            }
            IFTIMING => self.rxdelay = value >> RXDELAY,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn is_transferring(&self) -> bool {
        matches!(self.operation, Some(Operation::Read(_) | Operation::Write(_)))
    }

    /// The GPIO takes its pins back by itself.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

/// The opcode of a read or a write, and on how many lines it has the address
/// and the data.
#[derive(Clone, Copy)]
struct Format {
    opcode: u8,
    address: usize,
    data: usize,
}

impl Qspi {
    /// READOC: table 34, and figures 93 to 97.
    fn read_format(&self) -> Format {
        let (opcode, address, data) = match self.ifconfig[0] & 7 {
            0 => (0x0B, 1, 1),
            1 => (0x3B, 1, 2),
            2 => (0xBB, 2, 2),
            3 => (0x6B, 1, 4),
            _ => (0xEB, 4, 4),
        };
        Format { opcode, address, data }
    }

    /// WRITEOC: table 34, and figures 98 to 101.
    fn write_format(&self) -> Format {
        let (opcode, address, data) = match self.ifconfig[0] >> WRITEOC & 3 {
            0 => (0x02, 1, 1),
            1 => (0xA2, 1, 2),
            2 => (0x32, 1, 4),
            _ => (0x38, 4, 4),
        };
        Format { opcode, address, data }
    }
}

type QspiCx = Cx<Block<Qspi>>;

/// Do the operations that firmware starts.
pub(crate) async fn run(cx: QspiCx) {
    join(operate(&cx), interface::run(cx)).await;
}

fn act(cx: &QspiCx, act: impl FnOnce(&mut Qspi, &mut Io) -> Result<(), Refused>) {
    cx.access(|block, bus| block.drive(bus, act));
}

async fn operate(cx: &QspiCx) {
    loop {
        let Some(operation) = cx.regs(|block| block.model.operation) else {
            cx.written().await;
            continue;
        };
        let mut port = cx.access(|block, bus| block.model.port(bus));
        match operation {
            Operation::Activate => port.activate(cx).await,
            Operation::Read(transfer) => port.read(cx, transfer).await,
            Operation::Write(transfer) => port.write(cx, transfer).await,
            Operation::Erase(opcode, address) => {
                port.write_enable(cx, true).await;
                port.select(cx).await;
                port.byte_send(cx, 1, opcode).await;
                if let Some(address) = address {
                    port.address_send(cx, 1, address).await;
                }
                port.deselect(cx).await;
            }
            Operation::Custom => port.custom(cx).await,
            Operation::PowerDown(enters) => port.power_down(cx, enters).await,
            Operation::Fetch(address, size) => {
                port.fetch(cx, address, size).await;
                continue;
            }
        }
        act(cx, |qspi, io| {
            qspi.operation = None;
            io.event(READY);
            Ok(())
        });
    }
}

/// The bus to the memory, as it is during an operation.
struct Port {
    /// The cycles of half a period of SCK.
    half: u64,
    /// The cycles from SCK's rising edge until the lines are read.
    delay: u64,
    /// The cycles that CSN stays high for between instructions.
    gap: u64,
    pins: [Option<usize>; SIGNALS],
    inputs: [Option<(NetId, InputId)>; LINES],
    /// The bytes of an address.
    address: usize,
    /// The levels of IO2 and IO3 while an instruction does not use them.
    unused: [bool; 2],
    /// Whether the HFXO ran as the instruction began.
    hfxo: bool,
}

/// What the data lines read in a period of SCK.
struct Sample {
    bits: u8,
    /// A line that was not clear.
    unclear: Option<Finding<()>>,
}

impl Port {
    fn drive(&self, bus: &mut BusCx, signal: usize, high: bool) {
        if let Some(pin) = self.pins[signal] {
            pin_output(bus, pin, high);
        }
    }

    /// Begin an instruction, once CSN has been high for long enough.
    async fn select(&mut self, cx: &QspiCx) {
        cx.until(cx.regs(|block| block.model.released) + self.gap).await;
        cx.access(|block, bus| {
            block.model.idle_due = None;
            self.hfxo = bus.shared::<Shared>().hfxo;
            self.drive(bus, CSN, false);
            self.lines_drive(bus, [Some(false), None, Some(self.unused[0]), Some(self.unused[1])]);
        });
        cx.clocks(self.half).await;
    }

    /// Put SCK at its level between instructions.
    fn rest(&self, cx: &QspiCx) {
        cx.access(|block, bus| self.drive(bus, SCK, block.model.is_mode_3()));
    }

    /// End the instruction.
    async fn deselect(&self, cx: &QspiCx) {
        self.rest(cx);
        cx.clocks(self.half).await;
        act(cx, |qspi, io| {
            qspi.lines_release(io);
            Ok(())
        });
        self.clock_check(cx);
    }

    /// Refuse a change of the HFCLK's source since the instruction began:
    /// erratum 244.
    fn clock_check(&self, cx: &QspiCx) {
        act(cx, |_, io| {
            if self.pins[CSN].is_none() || io.bus.shared::<Shared>().hfxo == self.hfxo {
                return Ok(());
            }
            Err(Refused::Undefined(
                "a transfer of the QSPI as the HFCLK changes its source (erratum 244)",
            ))
        });
    }

    /// Drive the data lines, and leave those alone that are `None`.
    fn lines_drive(&self, bus: &mut BusCx, lines: [Option<bool>; LINES]) {
        for (pin, level) in self.pins[IO..].iter().zip(lines) {
            match (*pin, level) {
                (Some(pin), Some(high)) => pin_output(bus, pin, high),
                (Some(pin), None) => pin_float(bus, pin),
                (None, _) => {}
            }
        }
    }

    /// A period of SCK in which the QSPI drives `lines`, and reads `reads`.
    async fn clock(
        &self,
        cx: &QspiCx,
        lines: [Option<bool>; LINES],
        reads: std::ops::Range<usize>,
    ) -> Sample {
        let middle = cx.now() + self.half;
        cx.access(|_, bus| {
            self.drive(bus, SCK, false);
            self.lines_drive(bus, lines);
        });
        cx.until(middle).await;
        cx.access(|_, bus| self.drive(bus, SCK, true));
        let mut sample = Sample { bits: 0, unclear: None };
        if !reads.is_empty() {
            cx.until(middle + self.delay).await;
            cx.access(|_, bus| {
                for (n, line) in reads.enumerate() {
                    let Some(input) = self.inputs[line] else { continue };
                    let (level, finding) = input_peek(bus, input, "a data line of the QSPI");
                    sample.bits |= u8::from(level != Level::Low) << n;
                    sample.unclear = sample.unclear.take().or(finding);
                }
            });
        }
        cx.until(middle + self.half).await;
        sample
    }

    /// The lines with `bits` on the first `lines` of them, as many as send.
    fn sent(&self, lines: usize, bits: u8) -> [Option<bool>; LINES] {
        std::array::from_fn(|line| match line {
            _ if line < lines => Some(bits >> line & 1 != 0),
            2 | 3 if lines < LINES => Some(self.unused[line - 2]),
            _ => None,
        })
    }

    /// Send `byte` on `lines` lines, its most significant bits first.
    async fn byte_send(&self, cx: &QspiCx, lines: usize, byte: u8) {
        for clock in 1..=8 / lines {
            self.clock(cx, self.sent(lines, byte >> (8 - lines * clock)), 0..0).await;
        }
    }

    /// Send `address` on `lines` lines.
    async fn address_send(&self, cx: &QspiCx, lines: usize, address: u32) {
        for byte in &address.to_be_bytes()[4 - self.address..] {
            self.byte_send(cx, lines, *byte).await;
        }
    }

    /// Receive a byte on `lines` lines, of which a single one is IO1.
    async fn byte_receive(&self, cx: &QspiCx, lines: usize) -> u8 {
        let [io2, io3] = self.unused.map(Some);
        let (drives, reads) = match lines {
            1 => ([Some(false), None, io2, io3], 1..2),
            2 => ([None, None, io2, io3], 0..2),
            _ => ([None; LINES], 0..LINES),
        };
        let mut byte = 0;
        for _ in 0..8 / lines {
            let sample = self.clock(cx, drives, reads.clone()).await;
            byte = (u32::from(byte) << lines) as u8 | sample.bits;
            if let Some(finding) = sample.unclear {
                cx.report(finding);
            }
        }
        byte
    }

    /// Read the memory's status register until the memory does not write.
    async fn write_wait(&mut self, cx: &QspiCx) {
        loop {
            self.select(cx).await;
            self.byte_send(cx, 1, RDSR).await;
            let status = self.byte_receive(cx, 1).await;
            self.deselect(cx).await;
            cx.regs(|block| block.model.sreg = status);
            if status & WIP == 0 {
                return;
            }
        }
    }

    /// Send WREN, once the memory does not write if `waits`.
    async fn write_enable(&mut self, cx: &QspiCx, waits: bool) {
        if waits {
            self.write_wait(cx).await;
        }
        self.select(cx).await;
        self.byte_send(cx, 1, WRITE_ENABLE).await;
        self.deselect(cx).await;
    }

    async fn activate(&mut self, cx: &QspiCx) {
        let conf = cx.regs(|block| block.model.addrconf);
        cx.clocks(ACTIVATION).await;
        // The opcode and as many of the bytes after it as MODE says.
        let bytes = &conf.to_le_bytes()[..(conf >> ADDRCONF_MODE & 3) as usize];
        if !bytes.is_empty() {
            if conf & ADDRCONF_WIPWAIT != 0 {
                self.write_wait(cx).await;
            }
            if conf & ADDRCONF_WREN != 0 {
                self.write_enable(cx, false).await;
            }
            self.select(cx).await;
            for &byte in bytes {
                self.byte_send(cx, 1, byte).await;
            }
            self.deselect(cx).await;
        }
        self.write_wait(cx).await;
        cx.regs(|block| {
            block.model.is_active = block.model.is_enabled;
            block.model.is_halting = false;
        });
    }

    async fn read(&mut self, cx: &QspiCx, transfer: Transfer) {
        let format = cx.regs(|block| block.model.read_format());
        self.write_wait(cx).await;
        self.read_begin(cx, format, transfer.flash).await;
        for offset in (0..transfer.size).step_by(4) {
            let mut word = [0; 4];
            for byte in &mut word {
                *byte = self.byte_receive(cx, format.data).await;
            }
            let word = u32::from_le_bytes(word);
            let stored = cx.bus_write(transfer.ram + offset, Size::Word, word).await;
            stored.expect("the buffer is in the RAM");
        }
        self.deselect(cx).await;
    }

    /// Begin an instruction that reads from `address` on.
    async fn read_begin(&mut self, cx: &QspiCx, format: Format, address: u32) {
        self.select(cx).await;
        self.byte_send(cx, 1, format.opcode).await;
        self.address_send(cx, format.address, address).await;
        self.dummies(cx, format).await;
    }

    /// Read `size` from `address` of the memory, and answer the CPU's read in
    /// the XIP region with it.
    async fn fetch(&mut self, cx: &QspiCx, address: u32, size: Size) {
        let (format, stream) =
            cx.regs(|block| (block.model.read_format(), block.model.stream.take()));
        if stream != Some(address) {
            if stream.is_some() {
                self.deselect(cx).await;
            }
            self.read_begin(cx, format, address).await;
        }
        let mut value = 0;
        for n in 0..size.bytes() {
            value |= u32::from(self.byte_receive(cx, format.data).await) << (8 * n);
        }
        self.rest(cx);
        self.clock_check(cx);
        let read = cx.deferred().await;
        cx.access(|block, bus| {
            let qspi = &mut block.model;
            qspi.operation = None;
            qspi.stream = Some(address.wrapping_add(size.bytes()));
            qspi.load = (size == Size::Word).then_some(Load {
                from: read.addr - qspi.xip,
                value,
                at: bus.cycle,
            });
        });
        cx.answer(read, Ok(value));
    }

    /// Have the memory enter deep power-down, or leave it.
    async fn power_down(&mut self, cx: &QspiCx, enters: bool) {
        let duration = cx.regs(|block| block.model.dpmdur >> if enters { 0 } else { 16 } & 0xFFFF);
        self.select(cx).await;
        self.byte_send(cx, 1, if enters { POWER_DOWN } else { POWER_DOWN_EXIT }).await;
        self.deselect(cx).await;
        cx.clocks(u64::from(duration) * DPMDUR_UNIT).await;
        cx.regs(|block| block.model.is_down = enters);
    }

    /// The periods between the address and the data of a read: figures 93 to 97
    /// and 102 to 106.
    async fn dummies(&self, cx: &QspiCx, format: Format) {
        // How many have IO3 low, and high.
        let (low, high) = match format.address {
            1 => (0, 8),
            2 => (0, 4),
            _ if self.address == 3 => (2, 4),
            _ => (6, 0),
        };
        for clock in 0..low + high {
            let bits = if clock < low { 0 } else { 0b1000 };
            self.clock(cx, self.sent(format.address, bits), 0..0).await;
        }
    }

    async fn write(&mut self, cx: &QspiCx, transfer: Transfer) {
        let (format, page) = cx.regs(|block| {
            let is_large = block.model.ifconfig[0] & PPSIZE_512 != 0;
            (block.model.write_format(), if is_large { 512 } else { 256 })
        });
        let mut offset = 0;
        while offset < transfer.size {
            let address = transfer.flash + offset;
            let end = transfer.size.min(offset + page - address % page);
            self.write_enable(cx, true).await;
            self.select(cx).await;
            self.byte_send(cx, 1, format.opcode).await;
            self.address_send(cx, format.address, address).await;
            for offset in (offset..end).step_by(4) {
                let word = cx.bus_read(transfer.ram + offset, Size::Word).await;
                for byte in word.expect("the buffer is in the RAM").to_le_bytes() {
                    self.byte_send(cx, format.data, byte).await;
                }
            }
            self.deselect(cx).await;
            offset = end;
        }
    }

    /// Send the custom instruction, or the next part of a long frame.
    async fn custom(&mut self, cx: &QspiCx) {
        let (conf, mut data, goes_on) = cx.regs(|block| {
            let qspi = &mut block.model;
            qspi.unclear = None;
            (qspi.cinstrconf, qspi.cinstrdat, qspi.long.is_some())
        });
        if !goes_on {
            if conf & WIPWAIT != 0 {
                self.write_wait(cx).await;
            }
            if conf & WREN != 0 {
                self.write_enable(cx, false).await;
            }
            self.unused = [conf & LIO2 != 0, conf & LIO3 != 0];
            self.select(cx).await;
            self.byte_send(cx, 1, conf as u8).await;
        }
        let length = (conf >> LENGTH & 0xF) as usize - 1;
        let (mut clear, mut unclear) = (0, None);
        for byte in &mut data[..length] {
            let (response, finding) = self.byte_exchange(cx, *byte).await;
            *byte = response;
            clear += usize::from(finding.is_none());
            unclear = unclear.or(finding);
        }
        let is_long = conf & LFEN != 0 && conf & LFSTOP == 0;
        let unused = self.unused;
        cx.regs(|block| {
            let qspi = &mut block.model;
            qspi.response[..length].copy_from_slice(&data[..length]);
            qspi.is_unsent = false;
            qspi.unclear = unclear.filter(|_| clear == 0);
            qspi.long = is_long.then_some(unused);
        });
        if is_long {
            self.rest(cx);
            self.clock_check(cx);
        } else {
            self.deselect(cx).await;
        }
    }

    /// Send `byte` on IO0 while one comes on IO1. The latter may be one that
    /// the memory does not drive, so that it is only told what is not clear.
    async fn byte_exchange(&self, cx: &QspiCx, byte: u8) -> (u8, Option<Finding<()>>) {
        let (mut response, mut unclear) = (0, None);
        for bit in (0..8).rev() {
            let sample = self.clock(cx, self.sent(1, byte >> bit), 1..2).await;
            response = response << 1 | sample.bits;
            unclear = unclear.or(sample.unclear);
        }
        (response, unclear)
    }
}
