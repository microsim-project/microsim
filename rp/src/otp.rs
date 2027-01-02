//! The RP2350's one-time programmable storage: RP2350 datasheet chapter 13.
//!
//! It is "an array of 4096 rows of 24 bits each". Software reads it through
//! four windows, with the error correction of ECC rows or raw, and each of them
//! guarded or not (section 13.1).
//!
//! The rows are as Raspberry Pi sells the chip: "On a blank device, the OTP
//! contents is all zeroes, except for some basic device information". That is
//! the chip's identifiers, which follow from the simulation's seed and the
//! chip's reference, the frequencies of its oscillators, how many GPIOs it has,
//! and the page locks of section 13.5.5. The flag BOOT_ARCH is programmed too
//! if the chip is to start with the Hazard3, which its config says.
//!
//! ARCHSEL selects the architecture that the processors have from their next
//! reset on (section 3.9).
//!
//! An access takes one cycle, as the datasheet does not give how long the OTP
//! takes.
//!
//! Not modelled, and faults: the SBPI interface, which programs the rows, the
//! access keys, the interrupt and what the debugger may do.
// TODO: measure on hardware how long a read of each window takes.

use std::sync::Arc;

use microsim_core::PeripheralFault;
use microsim_core::param::draw;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Names, Refused};
use crate::processor::{Architecture, Socket};

/// SW_LOCK0 to SW_LOCK63.
const SW_LOCK63: u32 = 0x0FC;
const USR: u32 = 0x128;
const CRITICAL: u32 = 0x148;
const KEY_VALID: u32 = 0x14C;
const ARCHSEL: u32 = 0x158;
const ARCHSEL_STATUS: u32 = 0x15C;
const BOOTDIS: u32 = 0x160;

/// DCTRL of USR: "1 enables USER interface; 0 disables USER interface (enables
/// SBPI)" (table 1463). PD, in bit 4, powers the OTP down.
const DCTRL: u32 = 1 << 0;
const PD: u32 = 1 << 4;

/// CORE0 and CORE1 of ARCHSEL, 1 for the Hazard3 (table 1474).
const ARCHSEL_BITS: u32 = 0b11;

/// NOW and NEXT of BOOTDIS (table 1476).
const NOW: u32 = 1 << 0;
const NEXT: u32 = 1 << 1;

/// The rows of a page.
const PAGE: usize = 64;
const PAGES: usize = 64;
/// The pages of the lock words, which "are always world-readable" (section
/// 13.5.4).
const LOCK_PAGES: usize = 62;

/// Where the windows start, from the first register on, and how long they are.
pub(crate) const DATA: u32 = 0x1_0000;
pub(crate) const DATA_SIZE: u32 = 0x1_0000;
/// "Bit 14 of the address selects ECC (0) vs raw (1). Bit 15 of the address
/// selects unguarded (0) vs guarded (1) access" (section 13.1).
const RAW: u32 = 1 << 14;
const GUARDED: u32 = 1 << 15;
/// Of an ECC window "Only the first 8 kB is populated".
const ECC_SIZE: u32 = 0x2000;

/// "The frequency of clk_ref must not exceed 25 MHz when accessing the OTP"
/// (section 13.3).
const REF_MOST: u64 = 25_000_000;

/// The rows with something in them (table 1481).
const CHIPID0: usize = 0x000;
const RANDID0: usize = 0x004;
const ROSC_CALIB: usize = 0x010;
const LPOSC_CALIB: usize = 0x011;
const NUM_GPIOS: usize = 0x018;
const INFO_CRC0: usize = 0x036;
const CRIT1: usize = 0x040;
const PAGE0_LOCK0: usize = 0xF80;

/// BOOT_ARCH: "Set the default boot architecture, 0=ARM 1=RISC-V" (table
/// 1501). It is DEFAULT_ARCHSEL in CRITICAL (table 1470), in the same bit.
const BOOT_ARCH: u32 = 1 << 3;

/// The second halves of the lock words of a blank device (section 13.5.5), by
/// their pages: LOCK_S in bits 1:0, LOCK_NS in 3:2 and LOCK_BL in 5:4 (table
/// 1543), each 1 for read-only.
const LOCKED: [(usize, u32); 5] =
    [(0, 0b01_01_01), (1, 0b00_01_00), (2, 0b00_01_00), (62, 0b00_01_00), (63, 0b01_01_00)];

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    // The other pages' follow. The datasheet has them undefined at reset, as
    // they follow from the lock words.
    Modelled { name: "SW_LOCK0", offset: 0, reset: None },
    Modelled { name: "SW_LOCK63", offset: SW_LOCK63, reset: None },
    Modelled { name: "USR", offset: USR, reset: Some(DCTRL) },
    // With BOOT_ARCH.
    Modelled { name: "CRITICAL", offset: CRITICAL, reset: None },
    Modelled { name: "KEY_VALID", offset: KEY_VALID, reset: Some(0) },
    Modelled { name: "ARCHSEL", offset: ARCHSEL, reset: None },
    Modelled { name: "ARCHSEL_STATUS", offset: ARCHSEL_STATUS, reset: None },
    Modelled { name: "BOOTDIS", offset: BOOTDIS, reset: Some(0) },
];

/// What differs from one chip to the next.
pub(crate) struct Device<'a> {
    pub(crate) seed: u64,
    pub(crate) reference: &'a str,
    pub(crate) rosc_hz: u64,
    pub(crate) lposc_hz: u64,
    pub(crate) gpios: usize,
    /// The architecture that the chip starts with.
    pub(crate) boot_arch: Architecture,
}

/// The contents of the rows.
struct Rows(Vec<u32>);

impl Rows {
    fn blank(device: &Device) -> Rows {
        let mut rows = Rows(vec![0; PAGE * PAGES]);
        let random = |symbol| draw(device.seed, device.reference, symbol).to_le_bytes();
        rows.ecc_bytes_set(CHIPID0, &random("CHIPID"));
        rows.ecc_bytes_set(RANDID0, &random("RANDID 0"));
        rows.ecc_bytes_set(RANDID0 + 4, &random("RANDID 1"));
        rows.0[ROSC_CALIB] = encoded((device.rosc_hz / 1000) as u16);
        rows.0[LPOSC_CALIB] = encoded(device.lposc_hz as u16);
        rows.0[NUM_GPIOS] = encoded(device.gpios as u16);
        let info = rows.0[..INFO_CRC0].iter().flat_map(|row| (*row as u16).to_le_bytes());
        let crc = crc32(info);
        rows.ecc_bytes_set(INFO_CRC0, &crc.to_le_bytes());
        if device.boot_arch == Architecture::RiscV {
            // Eight copies, of which three have to agree (section 13.4).
            rows.0[CRIT1..CRIT1 + 8].fill(BOOT_ARCH);
        }
        for (page, lock) in LOCKED {
            rows.0[PAGE0_LOCK0 + 2 * page + 1] = lock * 0x01_01_01;
        }
        rows
    }

    fn ecc_bytes_set(&mut self, row: usize, bytes: &[u8]) {
        for (row, &pair) in self.0[row..].iter_mut().zip(bytes.as_chunks().0) {
            *row = encoded(u16::from_le_bytes(pair));
        }
    }

    /// SW_LOCK of each page after reset: LOCK_S and LOCK_NS, by the majority of
    /// the three copies.
    fn locks(&self) -> [u32; PAGES] {
        std::array::from_fn(|page| {
            let word = self.0[PAGE0_LOCK0 + 2 * page + 1];
            let [a, b, c] = [word, word >> 8, word >> 16];
            (a & b | b & c | c & a) & 0xF
        })
    }
}

/// The CRC of INFO_CRC0: "polynomial 0x4c11db7, input reflected, output
/// reflected, seed all-ones, final XOR all-ones" (table 1481).
fn crc32(bytes: impl Iterator<Item = u8>) -> u32 {
    !bytes.fold(!0, |crc, byte| {
        (0..8).fold(crc ^ u32::from(byte), |crc, _| crc >> 1 ^ (0xEDB8_8320 * (crc & 1)))
    })
}

/// A row that holds `data` with its error correction: bits 21 to 16 are the
/// "modified Hamming ECC", by the code in section 13.6.2.
fn encoded(data: u16) -> u32 {
    const PARITY: [u32; 6] = [
        0b00_0000_1010_1101_0101_1011,
        0b00_0000_0011_0110_0110_1101,
        0b00_0000_1100_0111_1000_1110,
        0b00_0000_0000_0111_1111_0000,
        0b00_0000_1111_1000_0000_0000,
        0b01_1111_1111_1111_1111_1111,
    ];
    PARITY.iter().zip(16..).fold(data.into(), |row, (mask, bit)| {
        let odd = (row & mask).count_ones() & 1;
        row | odd << bit
    })
}

/// What the row `row` holds as an ECC row. None if it has an error of more than
/// a bit.
fn decoded(row: u32) -> Option<u16> {
    // "When both bits 23 and 22 are set, BRP inverts the entire row before
    // passing it to the modified Hamming code stage" (section 13.6.1).
    let row = if row >> 22 == 0b11 { !row } else { row } & 0x3F_FFFF;
    let flips = std::iter::once(0).chain((0..22).map(|bit| 1 << bit));
    flips.map(|flip| row ^ flip).find(|&row| encoded(row as u16) == row).map(|row| row as u16)
}

/// The registers of the OTP.
struct Registers {
    rows: Rows,
    /// SW_LOCK of each page: the Secure lock state in bits 1:0, the Non-secure
    /// one in bits 3:2.
    locks: [u32; PAGES],
    bootdis: u32,
    boot_arch: Architecture,
    /// It has ARCHSEL.
    socket: Arc<Socket>,
}

const READ_ONLY: Refused = Refused::Unmodelled("a write to a read-only register");

impl Block for Registers {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            0..=SW_LOCK63 => self.locks[offset as usize / 4],
            USR => DCTRL,
            CRITICAL if self.boot_arch == Architecture::RiscV => BOOT_ARCH,
            CRITICAL | KEY_VALID => 0,
            ARCHSEL => self.socket.archsel(),
            ARCHSEL_STATUS => self.socket.archsel_status(),
            BOOTDIS => self.bootdis,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        match offset {
            // "Writes are OR'd with the current value" (table 1452).
            0..=SW_LOCK63 => self.locks[offset as usize / 4] |= value & 0xF,
            USR if value & (PD | DCTRL) != DCTRL => {
                return Err(Refused::Unmodelled("the SBPI interface, or an OTP without power"));
            }
            USR => {}
            ARCHSEL => self.socket.archsel_set(value & ARCHSEL_BITS),
            BOOTDIS => self.bootdis = self.bootdis & !(value & NOW) | value & NEXT,
            CRITICAL | KEY_VALID | ARCHSEL_STATUS => return Err(READ_ONLY),
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn clears(&self, offset: u32) -> u32 {
        if offset == BOOTDIS { NOW } else { 0 }
    }

    /// RESETS has no reset for the OTP.
    fn reset(&mut self) {}

    /// The power-on state machine has the lock words read again.
    ///
    /// A reset that keeps the scratch registers, which BOOTDIS is about, moves
    /// NEXT to NOW: that of the power-down, and the watchdog's if it resets the
    /// OTP.
    fn chip_reset(&mut self, cause: Reset, cx: &mut BusCx) {
        let off = matches!(cause, Reset::Standby | Reset::Shutdown);
        if cause == Reset::Watchdog && !cx.shared::<Shared>().watchdog_resets.otp {
            return;
        }
        if cause != Reset::Watchdog {
            // ARCHSEL "is reset by the earliest reset in the switched core
            // power domain", so that it can choose the architecture that the
            // watchdog's starts with.
            self.socket.archsel_set(self.boot_arch.archsel());
        }
        if cause != Reset::Watchdog && !off {
            self.bootdis = 0;
        } else if self.bootdis & NEXT != 0 {
            self.bootdis = NOW;
        }
        self.locks = self.rows.locks();
    }
}

/// The registers, and from [`DATA`] on the windows on the rows.
pub(crate) struct Otp {
    bus: Bus<Registers>,
}

impl Otp {
    /// The OTP of `device`, with the names of its registers.
    pub(crate) fn new(names: Names, device: &Device, socket: Arc<Socket>) -> Otp {
        let rows = Rows::blank(device);
        let (locks, boot_arch) = (rows.locks(), device.boot_arch);
        let block = Registers { rows, locks, bootdis: 0, boot_arch, socket };
        Otp { bus: Bus { block, names, reset: None, gate: 0 } }
    }

    /// The word at `offset` of the windows, of which the access needs the bytes
    /// from `lane` on, `bytes` of them.
    fn word(
        &self,
        address: u32,
        offset: u32,
        lane: u32,
        bytes: u32,
    ) -> Result<u32, PeripheralFault> {
        let Registers { rows: Rows(rows), locks, .. } = &self.bus.block;
        let (raw, guarded) = (offset & RAW != 0, offset & GUARDED != 0);
        let inside = offset & (RAW - 1) & !3;
        if !raw && inside >= ECC_SIZE {
            let what = "an ECC window of the OTP beyond its first 8 kB";
            return Err(PeripheralFault::Unmodelled { what });
        }
        // "Permission failures return bus faults rather than a bit pattern of
        // all-ones", and so do errors beyond correction (section 13.1.1).
        let refused = Err(PeripheralFault::BadDataAddress { addr: address });
        let row = inside as usize / if raw { 4 } else { 2 };
        let page = row / PAGE;
        if page < LOCK_PAGES && locks[page] & 0b10 != 0 {
            return if guarded { refused } else { Ok(!0) };
        }
        if raw {
            return Ok(rows[row]);
        }
        let halves = [decoded(rows[row]), decoded(rows[row + 1])];
        if let [Some(low), Some(high)] = halves {
            return Ok(u32::from(low) | u32::from(high) << 16);
        }
        // A guarded read "actually checks both rows validity" (RP2350-E17).
        if guarded {
            return refused;
        }
        let needs = |half: u32| lane < 2 * half + 2 && lane + bytes > 2 * half;
        if (0..2).any(|half| needs(half) && halves[half as usize].is_none()) {
            let what = "an ECC read of a row with an error of more than a bit";
            return Err(PeripheralFault::Undefined { what });
        }
        let [low, high] = halves.map(|half| u32::from(half.unwrap_or(0)));
        Ok(low | high << 16)
    }
}

impl MemoryMapped for Otp {
    /// "The data interface address is rounded down to a multiple of 32 bits, so
    /// that narrow reads return the correct byte lanes" (section 13.3.2).
    fn read(&mut self, address: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let Some(offset) = self.bus.names.offset(address).checked_sub(DATA) else {
            return self.bus.read(address, size, cx);
        };
        let now = cx.clock.time_of_edge(cx.cycle);
        if cx.shared::<Shared>().clocks.ref_hz(now).is_ok_and(|hz| hz > REF_MOST) {
            let what = "a read of the OTP with clk_ref above 25 MHz";
            return Err(PeripheralFault::Undefined { what });
        }
        let (lane, bytes) = match size {
            Size::Byte => (address & 3, 1),
            Size::Half => (address & 2, 2),
            Size::Word => (0, 4),
        };
        let word = self.word(address, offset, lane, bytes)?;
        Ok(word >> (8 * lane) & (u32::MAX >> (32 - 8 * bytes)))
    }

    /// "Writing to the read data aliases is not a valid operation, and will
    /// always return a bus fault" (section 13.1).
    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match self.bus.names.offset(address) < DATA {
            true => self.bus.write(address, size, value, cx),
            false => Err(PeripheralFault::BadDataAddress { addr: address }),
        }
    }
}

impl Peripheral for Otp {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.bus.reset(cause, cx)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Section 13.6.2: a single wrong bit is corrected, of the data and of the
    /// code alike, and two are detected.
    #[test]
    fn an_ecc_row_survives_one_wrong_bit() {
        for data in [0, 1, 0x1234, 0xA5A5, 0xFFFF] {
            let row = encoded(data);
            assert_eq!(decoded(row), Some(data));
            for bit in 0..22 {
                assert_eq!(decoded(row ^ 1 << bit), Some(data), "{data:#x}, bit {bit}");
                for other in 0..bit {
                    assert_eq!(decoded(row ^ 1 << bit ^ 1 << other), None);
                }
            }
        }
    }

    /// Section 13.6.1: a row with bits 23 and 22 set is inverted.
    #[test]
    fn a_row_with_inverted_polarity_reads_the_same() {
        assert_eq!(decoded(!encoded(0x1234) & (0xFF_FFFF)), Some(0x1234));
    }

    /// The check value of CRC-32 with the parameters that table 1481 gives.
    #[test]
    fn the_crc_is_crc_32() {
        assert_eq!(crc32(b"123456789".iter().copied()), 0xCBF4_3926);
    }
}
