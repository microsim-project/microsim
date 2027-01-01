//! The registers of SPI0 and SPI1, and the transfers that they set up.

use super::cache::BLOCK;
use crate::block::{READ_ONLY, Refused};
use crate::registers::Registers;

// Offsets of the registers, in the order of `spi_mem_reg.h`.
pub(super) const CMD: u32 = 0x000;
const ADDR: u32 = 0x004;
const CTRL: u32 = 0x008;
const CTRL1: u32 = 0x00C;
const CTRL2: u32 = 0x010;
const CLOCK: u32 = 0x014;
const USER: u32 = 0x018;
const USER1: u32 = 0x01C;
const USER2: u32 = 0x020;
const MOSI_DLEN: u32 = 0x024;
const MISO_DLEN: u32 = 0x028;
const RD_STATUS: u32 = 0x02C;
const MISC: u32 = 0x034;
const TX_CRC: u32 = 0x038;
const CACHE_FCTRL: u32 = 0x03C;
const FSM: u32 = 0x054;
const W0: u32 = 0x058;
const W15: u32 = 0x094;
const FLASH_WAITI_CTRL: u32 = 0x098;
const FLASH_SUS_CTRL: u32 = 0x09C;
const FLASH_SUS_CMD: u32 = 0x0A0;
const SUS_STATUS: u32 = 0x0A4;
const TIMING_CALI: u32 = 0x0A8;
const DIN_MODE: u32 = 0x0AC;
const DOUT_MODE: u32 = 0x0B4;
const INT_ENA: u32 = 0x0C0;
const INT_CLR: u32 = 0x0C4;
const INT_RAW: u32 = 0x0C8;
const INT_ST: u32 = 0x0CC;
/// Has the clock of the registers run all the time. ESP-IDF's `rtc_init.c`
/// clears its bit with "clear register clock force on", and goes on with both.
const CLOCK_GATE: u32 = 0x0DC;
const CORE_CLK_SEL: u32 = 0x0E0;
const DATE: u32 = 0x3FC;

// Of SPI_MEM_CMD_REG.
const FLASH_PE: u32 = 1 << 17;
const USR: u32 = 1 << 18;
const FLASH_RES: u32 = 1 << 20;
const FLASH_DP: u32 = 1 << 21;
const FLASH_CE: u32 = 1 << 22;
const FLASH_BE: u32 = 1 << 23;
const FLASH_SE: u32 = 1 << 24;
const FLASH_PP: u32 = 1 << 25;
const FLASH_WRSR: u32 = 1 << 26;
const FLASH_RDSR: u32 = 1 << 27;
const FLASH_RDID: u32 = 1 << 28;
const FLASH_WRDI: u32 = 1 << 29;
const FLASH_WREN: u32 = 1 << 30;
const COMMANDS: u32 = 0xFFFE_0000;
/// The states of the two machines, while a command is carried out. The header
/// only has 0 as idle.
// TODO: measure on hardware the states.
const BUSY: u32 = 0x11;

// Of SPI_MEM_CTRL_REG.
const FDUMMY_OUT: u32 = 1 << 3;
const FCMD_DUAL: u32 = 1 << 7;
const FCMD_QUAD: u32 = 1 << 8;
const CRCS: u32 = 3 << 10;
const FASTRD_MODE: u32 = 1 << 13;
const FREAD_DUAL: u32 = 1 << 14;
const RESANDRES: u32 = 1 << 15;
const Q_POL: u32 = 1 << 18;
const D_POL: u32 = 1 << 19;
const FREAD_QUAD: u32 = 1 << 20;
const WP: u32 = 1 << 21;
const WRSR_2B: u32 = 1 << 22;
const FREAD_DIO: u32 = 1 << 23;
const FREAD_QIO: u32 = 1 << 24;

// Of SPI_MEM_CTRL2_REG.
const SYNC_RESET: u32 = 1 << 31;

// Of SPI_MEM_USER_REG.
const CS_HOLD: u32 = 1 << 6;
const CS_SETUP: u32 = 1 << 7;
const CK_OUT_EDGE: u32 = 1 << 9;
const FWRITE_DUAL: u32 = 1 << 12;
const FWRITE_QUAD: u32 = 1 << 13;
const FWRITE_DIO: u32 = 1 << 14;
const FWRITE_QIO: u32 = 1 << 15;
const USR_MISO_HIGHPART: u32 = 1 << 24;
const USR_MOSI_HIGHPART: u32 = 1 << 25;
const USR_DUMMY_IDLE: u32 = 1 << 26;
const USR_MOSI: u32 = 1 << 27;
const USR_MISO: u32 = 1 << 28;
const USR_DUMMY: u32 = 1 << 29;
const USR_ADDR: u32 = 1 << 30;
const USR_COMMAND: u32 = 1 << 31;

// Of SPI_MEM_MISC_REG.
const CS_DIS: u32 = 3;
const CK_IDLE_EDGE: u32 = 1 << 9;
const CS_KEEP_ACTIVE: u32 = 1 << 10;

// Of SPI_MEM_CACHE_FCTRL_REG.
const CACHE_REQ_EN: u32 = 1 << 0;
const CACHE_USR_ADDR_4BYTE: u32 = 1 << 1;
const CACHE_FLASH_USR_CMD: u32 = 1 << 2;

/// Of SPI_MEM_FLASH_SUS_CTRL_REG: to suspend and resume, and to wait for the
/// flash.
const SUSPENDS: u32 = 0x3F;

// Of SPI_MEM_SUS_STATUS_REG.
const FLASH_RES_DLY_128: u32 = 1 << 3;
const FLASH_DP_DLY_128: u32 = 1 << 4;

/// Of SPI_MEM_TIMING_CALI_REG: the clock of the calibration, which does nothing
/// without the rest.
const TIMING_CLK_ENA: u32 = 1;

// Of SPI_MEM_INT_RAW_REG.
const SLV_ST_END: u32 = 1 << 3;
const MST_ST_END: u32 = 1 << 4;
const INTERRUPTS: u32 = 0x1F;

/// The bytes of W0 to W15.
const BUFFER: usize = 64;

/// The phases of SPICLK, in cycles of the model's clock, of which the module
/// clock has two.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Pace {
    pub low: u64,
    pub high: u64,
}

impl Pace {
    /// That of the value `clock` of SPI_MEM_CLOCK_REG.
    ///
    /// SPICLK has CLKCNT_N + 1 cycles of the module clock, and CLKCNT_H "must
    /// be floor((spi_mem_clkcnt_N+1)/2-1)". ESP-IDF's
    /// `spimem_flash_ll_calculate_clock_reg` has it one larger for an odd
    /// divider. Here it is the cycles that SPICLK is low for, less one.
    // TODO: measure on hardware the duty cycle with an odd divider.
    fn of(clock: u32) -> Result<Pace, Refused> {
        if clock >> 31 != 0 {
            return Ok(Pace { low: 1, high: 1 });
        }
        let [l, h, n, _] = clock.to_le_bytes();
        if l != n || h >= n {
            return Err(Refused::Undefined("a CLKCNT_H or CLKCNT_L that does not fit CLKCNT_N"));
        }
        let low = u64::from(h) + 1;
        Ok(Pace { low: 2 * low, high: 2 * (u64::from(n) + 1 - low) })
    }

    pub fn period(self) -> u64 {
        self.low + self.high
    }
}

/// A phase that sends the lowest `bits` bits of `value`, the highest of them
/// first, on `width` lines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Sent {
    pub value: u32,
    pub bits: u32,
    pub width: u32,
}

/// What becomes of the bytes that a transfer reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Target {
    /// The cache takes them, or there are none.
    Caller,
    /// The buffer, from this byte on.
    Buffer(usize),
    /// SPI_MEM_RD_STATUS_REG.
    Status,
}

/// A transfer with the flash, from the fall of the chip select to its rise.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Transfer {
    pub pace: Pace,
    /// The periods of SPICLK that the chip select is low before the first bit
    /// and after the last.
    pub setup: u64,
    pub hold: u64,
    /// The cycles of the module clock that it is then high for.
    pub idle: u64,
    /// The periods of SPICLK after which the command is over once the chip
    /// select is high.
    pub wait: u64,
    /// The level of SPIWP while it has no data.
    pub wp: bool,
    pub command: Option<Sent>,
    pub address: Option<Sent>,
    /// The clocks between the address and the data, and the levels of SPID and
    /// SPIQ in them if the controller drives them.
    pub dummy: u64,
    pub dummy_out: Option<[bool; 2]>,
    /// The bytes to send, and then those to read, each with its width.
    pub write: (Vec<u8>, u32),
    pub read: (usize, u32),
    target: Target,
}

#[derive(Clone)]
pub(super) struct Spi {
    /// 0 for SPI0, and 1 for SPI1.
    number: usize,
    registers: Registers,
    /// The command that waits for the function.
    pending: Option<Transfer>,
    /// The bits of the command that is carried out.
    command: u32,
}

impl Spi {
    pub fn new(number: usize, registers: Registers) -> Spi {
        Spi { number, registers, pending: None, command: 0 }
    }

    /// SPI01_CLK_SEL, which SPI0 has for both.
    pub fn clock_selected(&self) -> u32 {
        self.registers.of(CORE_CLK_SEL)
    }

    /// Whether a command waits or is carried out.
    pub fn is_busy(&self) -> bool {
        self.command != 0
    }

    /// Whether SPI1 requests its interrupt.
    pub fn requests(&self) -> bool {
        self.registers.of(INT_RAW) & self.registers.of(INT_ENA) != 0
    }

    /// The transfer without any phase, by the registers that all have in
    /// common. The chip select's times are SPI0's in `select`, as SPI1 has none
    /// of its own.
    fn transfer(&self, select: &Spi) -> Result<Transfer, Refused> {
        let (user, times) = (select.registers.of(USER), select.registers.of(CTRL2));
        let periods = |enable, field: u32| match user & enable {
            0 => 0,
            _ => u64::from(times >> field & 0x1F) + 1,
        };
        Ok(Transfer {
            pace: Pace::of(self.registers.of(CLOCK))?,
            setup: periods(CS_SETUP, 0),
            hold: periods(CS_HOLD, 5),
            idle: u64::from(times >> 25 & 0x3F) + 1,
            wait: 0,
            wp: self.registers.of(CTRL) & WP != 0,
            command: None,
            address: None,
            dummy: 0,
            dummy_out: None,
            write: (Vec::new(), 1),
            read: (0, 1),
            target: Target::Caller,
        })
    }

    /// The transfer that USER, USER1, USER2 and CTRL describe, with the address
    /// `address`. It reads `read` bytes if there are any, or sends `write`.
    fn user_transfer(
        &self,
        select: &Spi,
        user: u32,
        address: u32,
        write: Vec<u8>,
        read: usize,
    ) -> Result<Transfer, Refused> {
        let ctrl = self.registers.of(CTRL);
        let (user1, user2) = (self.registers.of(USER1), self.registers.of(USER2));
        // The widths of the address and of the data.
        let one_of = |register: u32, [qio, dio, quad, dual]: [u32; 4]| match [qio, dio, quad, dual]
            .map(|bit| register & bit != 0)
        {
            [true, false, false, false] => Ok((4, 4)),
            [false, true, false, false] => Ok((2, 2)),
            [false, false, true, false] => Ok((1, 4)),
            [false, false, false, true] => Ok((1, 2)),
            [false, false, false, false] => Ok((1, 1)),
            _ => Err(Refused::Undefined("a transfer with the flash in two modes at once")),
        };
        let reading = match ctrl & FASTRD_MODE {
            0 => (1, 1),
            _ => one_of(ctrl, [FREAD_QIO, FREAD_DIO, FREAD_QUAD, FREAD_DUAL])?,
        };
        let writing = one_of(user, [FWRITE_QIO, FWRITE_DIO, FWRITE_QUAD, FWRITE_DUAL])?;
        // The header has the modes of a read and of a write, and leaves a
        // transfer without data open.
        // TODO: measure on hardware the width of its address.
        let address_width = match (read != 0, !write.is_empty()) {
            (true, false) => reading.0,
            (false, true) => writing.0,
            (false, false) => 1,
            (true, true) if reading == (1, 1) && writing == (1, 1) => 1,
            (true, true) => {
                return Err(Refused::Unmodelled(
                    "a transfer with the flash that sends and reads data on several lines",
                ));
            }
        };
        let command_width = match ctrl & (FCMD_DUAL | FCMD_QUAD) {
            0 => 1,
            FCMD_DUAL => 2,
            FCMD_QUAD => 4,
            _ => return Err(Refused::Undefined("a command to the flash in two modes at once")),
        };
        let phase = |is_on: bool, value, bits: u32, width| match is_on {
            false => Ok(None),
            true if !bits.is_multiple_of(8) => Err(Refused::Unmodelled(
                "a command or an address of the flash that is not in whole bytes",
            )),
            true => Ok(Some(Sent { value, bits, width })),
        };
        let command_bits = (user2 >> 28) + 1;
        if user & USR_COMMAND != 0 && command_bits > 8 {
            return Err(Refused::Unmodelled("a command of the flash of more than 8 bits"));
        }
        let dummy = match user & USR_DUMMY {
            0 => 0,
            _ => u64::from(user1 & 0x3F) + 1,
        };
        let drives = (ctrl & FDUMMY_OUT != 0).then_some([ctrl & D_POL != 0, ctrl & Q_POL != 0]);
        Ok(Transfer {
            command: phase(user & USR_COMMAND != 0, user2 & 0xFF, command_bits, command_width)?,
            address: phase(user & USR_ADDR != 0, address, (user1 >> 26) + 1, address_width)?,
            dummy,
            dummy_out: drives,
            write: (write, writing.1),
            read: (read, reading.1),
            ..self.transfer(select)?
        })
    }

    /// SPI0's read of the block at `address` in the flash for the cache.
    pub fn block_read(&self, address: u32) -> Result<Transfer, Refused> {
        let control = self.registers.of(CACHE_FCTRL);
        if control & CACHE_REQ_EN == 0 {
            return Err(Refused::Undefined(
                "an access to the flash while SPI0 takes none from the cache (CACHE_REQ_EN)",
            ));
        }
        if control & CACHE_FLASH_USR_CMD == 0 {
            return Err(Refused::Unmodelled(
                "a read of the flash by a command that SPI0 chooses itself (CACHE_FLASH_USR_CMD)",
            ));
        }
        // SPI0 has the bits of no phase but the dummy's.
        let user = self.registers.of(USER) | USR_COMMAND | USR_ADDR;
        let bits = (self.registers.of(USER1) >> 26) + 1;
        if bits != if control & CACHE_USR_ADDR_4BYTE != 0 { 32 } else { 24 } {
            return Err(Refused::Unmodelled("an address of the cache's reads of another length"));
        }
        self.user_transfer(self, user, address, Vec::new(), BLOCK as usize)
    }

    /// The command that waits for the function.
    pub fn transfer_take(&mut self) -> Option<Transfer> {
        self.pending.take()
    }

    fn buffer(&self, start: usize, bytes: usize) -> Result<Vec<u8>, Refused> {
        if start + bytes > BUFFER {
            return Err(Refused::Undefined("a transfer with the flash longer than the buffer"));
        }
        let byte = |n: usize| (self.registers.of(W0 + (n & !3) as u32) >> (8 * (n & 3))) as u8;
        Ok((start..start + bytes).map(byte).collect())
    }

    /// The bytes of a phase, whose register DLEN has its bits less one.
    fn length(&self, register: u32) -> Result<usize, Refused> {
        let bits = self.registers.of(register) + 1;
        match bits % 8 {
            0 => Ok(bits as usize / 8),
            _ => Err(Refused::Unmodelled("a transfer with the flash that is not in whole bytes")),
        }
    }

    /// The transfer for SPI_MEM_USR.
    fn user(&self, select: &Spi) -> Result<Transfer, Refused> {
        let user = self.registers.of(USER);
        let start = |highpart| if user & highpart != 0 { BUFFER / 2 } else { 0 };
        let write = match user & USR_MOSI {
            0 => Vec::new(),
            _ => self.buffer(start(USR_MOSI_HIGHPART), self.length(MOSI_DLEN)?)?,
        };
        let read = if user & USR_MISO == 0 { 0 } else { self.length(MISO_DLEN)? };
        let into = start(USR_MISO_HIGHPART);
        self.buffer(into, read)?;
        let transfer = self.user_transfer(select, user, self.registers.of(ADDR), write, read)?;
        Ok(Transfer { target: Target::Buffer(into), ..transfer })
    }

    /// The transfer for a command that has a bit of its own.
    ///
    /// The header names the commands and not their bytes, which are those that
    /// all such flashes have, as in the W25Q16JV's datasheet revision M table
    /// 8.1.2. Each has one line.
    fn own_command(&self, select: &Spi, command: u32) -> Result<Transfer, Refused> {
        let ctrl = self.registers.of(CTRL);
        let (address, status) = (self.registers.of(ADDR), self.registers.of(RD_STATUS));
        let (byte, has_address, write, read, target) = match command {
            FLASH_WREN => (0x06, false, Vec::new(), 0, Target::Caller),
            FLASH_WRDI => (0x04, false, Vec::new(), 0, Target::Caller),
            FLASH_RDID => (0x9F, false, Vec::new(), 3, Target::Buffer(0)),
            FLASH_RDSR => (0x05, false, Vec::new(), 1, Target::Status),
            FLASH_WRSR => {
                let bytes = if ctrl & WRSR_2B != 0 { 2 } else { 1 };
                let data = status.to_le_bytes()[..bytes].to_vec();
                (0x01, false, data, 0, Target::Caller)
            }
            // "the bit24-bit31 are the byte length of a transfer".
            FLASH_PP => match address >> 24 {
                0 => return Err(Refused::Undefined("a program of 0 bytes of the flash")),
                bytes => (0x02, true, self.buffer(0, bytes as usize)?, 0, Target::Caller),
            },
            FLASH_SE => (0x20, true, Vec::new(), 0, Target::Caller),
            FLASH_BE => (0xD8, true, Vec::new(), 0, Target::Caller),
            FLASH_CE => (0xC7, false, Vec::new(), 0, Target::Caller),
            FLASH_DP => (0xB9, false, Vec::new(), 0, Target::Caller),
            FLASH_RES if ctrl & RESANDRES == 0 => (0xAB, false, Vec::new(), 0, Target::Caller),
            _ if command.count_ones() == 1 => {
                return Err(Refused::Unmodelled(
                    "one of the commands FLASH_READ and FLASH_HPM of SPI1, or FLASH_RES with an ID",
                ));
            }
            _ => return Err(Refused::Undefined("several commands of SPI1 at once")),
        };
        let sent = |value, bits| Sent { value, bits, width: 1 };
        // "SPI1 waits (SPI_MEM_CS_HOLD_DELAY_RES[9:0] * 128) SPI_CLK cycles
        // after RES command is sent", or 4 in place of 128. The same header has
        // 512 in the description of CS_HOLD_DLY_RES, and ESP-IDF's
        // `spimem_flash_ll_get_tsus_unit_in_cycles` 128 and 4.
        let wait = |by_128| match self.registers.of(SUS_STATUS) & by_128 {
            0 => 4,
            _ => 128,
        };
        let unit = match command {
            FLASH_DP => wait(FLASH_DP_DLY_128),
            FLASH_RES => wait(FLASH_RES_DLY_128),
            _ => 0,
        };
        Ok(Transfer {
            wait: unit * u64::from(self.registers.of(CTRL1) >> 2 & 0x3FF),
            command: Some(sent(byte, 8)),
            address: has_address.then(|| sent(address & 0xFF_FFFF, 24)),
            write: (write, 1),
            read: (read, 1),
            target,
            ..self.transfer(select)?
        })
    }

    /// Start what a write of `value` to SPI_MEM_CMD_REG asks for. `select` is
    /// SPI0.
    pub fn command(&mut self, value: u32, select: &Spi) -> Result<(), Refused> {
        let command = value & COMMANDS;
        if command == 0 {
            return Ok(());
        }
        if self.command != 0 {
            return Err(Refused::Undefined("a command of SPI1 while it carries out another"));
        }
        if self.registers.of(MISC) & CS_DIS != 2 {
            return Err(Refused::Unmodelled("a flash on SPICS1, or none"));
        }
        // FLASH_PE only says that the command programs or erases, for the
        // automatic suspending.
        let transfer = match command & !FLASH_PE {
            USR => self.user(select)?,
            command => self.own_command(select, command)?,
        };
        self.command = command;
        self.pending = Some(transfer);
        Ok(())
    }

    /// Take what the command's transfer has read, and end the command.
    pub fn command_end(&mut self, transfer: &Transfer, data: &[u8]) {
        match transfer.target {
            Target::Caller => {}
            Target::Buffer(start) => {
                for (n, &byte) in data.iter().enumerate() {
                    let place = start + n;
                    let (word, shift) = (W0 + (place & !3) as u32, 8 * (place & 3));
                    let value = self.registers.of(word) & !(0xFF << shift);
                    self.keep(word, value | u32::from(byte) << shift);
                }
            }
            Target::Status => {
                let status = self.registers.of(RD_STATUS) & !0xFFFF;
                self.keep(RD_STATUS, status | u32::from(data[0]));
            }
        }
        self.command = 0;
        self.keep(INT_RAW, self.registers.of(INT_RAW) | SLV_ST_END | MST_ST_END);
    }

    fn keep(&mut self, offset: u32, value: u32) {
        self.registers.set(offset, value).expect("the description has the register");
    }

    pub fn read(&self, offset: u32) -> Result<u32, Refused> {
        if self.number == 0 && matches!(offset, MOSI_DLEN | MISO_DLEN) {
            return Ok(0);
        }
        let value = self.registers.get(offset)?;
        Ok(match offset {
            CMD if self.command != 0 => self.command | BUSY,
            CMD | INT_CLR => 0,
            INT_ST => self.registers.of(INT_RAW) & self.registers.of(INT_ENA),
            _ => value,
        })
    }

    /// Write a register but SPI1's SPI_MEM_CMD_REG.
    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        if self.number == 0 && matches!(offset, MOSI_DLEN | MISO_DLEN) {
            // The boot ROM writes them for both, and the SVD only has SPI1's.
            return Ok(());
        }
        if self.command != 0 && !matches!(offset, INT_ENA | INT_CLR) {
            return Err(Refused::Undefined("a write to SPI1 while it carries out a command"));
        }
        let kept = self.kept_bits(offset).ok_or(Refused::NoModel)?;
        let refused = self.refused_bits(offset);
        if let Some((_, what)) = refused.iter().find(|(bits, _)| value & bits != 0) {
            return Err(Refused::Unmodelled(what));
        }
        match offset {
            TX_CRC | FSM if value != self.registers.of(offset) => return Err(READ_ONLY),
            INT_CLR => {
                self.keep(INT_RAW, self.registers.of(INT_RAW) & !value);
                return Ok(());
            }
            INT_ST => return Err(READ_ONLY),
            _ => {}
        }
        self.keep(offset, value & kept);
        Ok(())
    }

    /// The bits of the register at `offset` whose effect has no model.
    fn refused_bits(&self, offset: u32) -> &'static [(u32, &'static str)] {
        const DELAYS: &str = "a delay of the flash's signals";
        match offset {
            CTRL => &[(CRCS, "the CRC of SPI1")],
            CTRL1 => &[(3, "SPICLK while no flash is selected (CLK_MODE)")],
            USER => &[
                (CK_OUT_EDGE, "another phase of SPICLK (CK_OUT_EDGE)"),
                (USR_DUMMY_IDLE, "a dummy phase without SPICLK (USR_DUMMY_IDLE)"),
            ],
            RD_STATUS => &[(0xFF << 16, "the mode bits of the flash's reads (WB_MODE)")],
            MISC => &[
                (CK_IDLE_EDGE, "another polarity of SPICLK (CK_IDLE_EDGE)"),
                (CS_KEEP_ACTIVE, "a chip select that stays low (CS_KEEP_ACTIVE)"),
            ],
            CACHE_FCTRL => &[(0x1F8, "the lines of a phase by SPI_MEM_CACHE_FCTRL_REG")],
            FLASH_SUS_CTRL => &[(SUSPENDS, "the suspending of an erase or a program by SPI1")],
            SUS_STATUS => &[(1 << 7, "the lock of SPI0 after a resume (SPI0_LOCK_EN)")],
            TIMING_CALI => &[(!TIMING_CLK_ENA, DELAYS)],
            DIN_MODE..=DOUT_MODE => &[(u32::MAX, DELAYS)],
            _ => &[],
        }
    }

    /// The bits of the register at `offset` that hold what is written. Those of
    /// SPI0 that the SVD does not have in SPI1, and the other way round, read
    /// 0, as the boot ROM writes both the same.
    fn kept_bits(&self, offset: u32) -> Option<u32> {
        let is_spi0 = self.number == 0;
        Some(match offset {
            CTRL if is_spi0 => 0x01BC_6188,
            CTRL => 0x01FC_ED88,
            CTRL1 if is_spi0 => 3,
            CTRL1 => 0xFFF,
            CTRL2 if is_spi0 => 0x7E00_03FF & !SYNC_RESET,
            CTRL2 => 0,
            CLOCK => 0x80FF_FFFF,
            USER if is_spi0 => CS_HOLD | CS_SETUP | USR_DUMMY,
            USER => 0xFB00_F000,
            USER1 => 0xFC00_003F,
            USER2 => 0xF000_FFFF,
            ADDR | TX_CRC | W0..=W15 | FLASH_SUS_CMD if !is_spi0 => u32::MAX,
            MOSI_DLEN | MISO_DLEN if !is_spi0 => 0x3FF,
            RD_STATUS if is_spi0 => 0,
            RD_STATUS => 0xFFFF,
            // The interrupts of SPI0, which has none at the matrix.
            MISC if is_spi0 => 0x78,
            MISC => CS_DIS,
            CACHE_FCTRL if is_spi0 => 7,
            CACHE_FCTRL => CACHE_USR_ADDR_4BYTE,
            FSM if is_spi0 => 0xF80,
            FLASH_WAITI_CTRL if !is_spi0 => 0xFFFE,
            FLASH_SUS_CTRL if !is_spi0 => !SUSPENDS,
            SUS_STATUS if !is_spi0 => 0x7F,
            TIMING_CALI => 1,
            DIN_MODE..=DOUT_MODE if is_spi0 => 0,
            INT_ENA | INT_CLR | INT_RAW | INT_ST if !is_spi0 => INTERRUPTS,
            CLOCK_GATE => 1,
            CORE_CLK_SEL if is_spi0 => 3,
            DATE => 0x0FFF_FFFF,
            _ => return None,
        })
    }
}
