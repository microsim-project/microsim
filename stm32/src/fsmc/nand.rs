//! The NAND flash controller: RM0456 rev 7 section 27.7.

use microsim_core::PeripheralFault;

use super::{field, refused, undefined};

// FMC_PCR, section 27.7.7.
pub const PWAITEN: u32 = 1 << 1;
pub const PBKEN: u32 = 1 << 2;
pub const PTYP: u32 = 1 << 3;
pub const PWID: u32 = 0b11 << 4;
pub const ECCEN: u32 = 1 << 6;
pub const TCLR: u32 = 0xF << 9;
pub const TAR: u32 = 0xF << 13;
pub const ECCPS: u32 = 0b111 << 17;
const PCR: u32 = PWAITEN | PBKEN | PTYP | PWID | ECCEN | TCLR | TAR | ECCPS;
pub const PCR_RESET: u32 = 0x18;

// FMC_SR. The enables follow the flags.
pub const IRS: u32 = 1 << 0;
pub const ILS: u32 = 1 << 1;
pub const IFS: u32 = 1 << 2;
pub const IREN: u32 = 1 << 3;
pub const ILEN: u32 = 1 << 4;
pub const IFEN: u32 = 1 << 5;
pub const FEMPT: u32 = 1 << 6;
const FLAGS: u32 = IRS | ILS | IFS;
const ENABLES: u32 = IREN | ILEN | IFEN;

// FMC_PMEM and FMC_PATT.
pub const SET: u32 = 0xFF;
pub const WAIT: u32 = 0xFF << 8;
pub const HOLD: u32 = 0xFF << 16;
pub const HIZ: u32 = 0xFF << 24;
pub const SPACE_RESET: u32 = 0xFCFC_FCFC;

/// Table 215: the common memory space, and the attribute one.
const COMMON: u32 = 0x8000_0000;
const ATTRIBUTE: u32 = 0x8800_0000;
const SPACE_SIZE: u32 = 0x400_0000;
/// The three sections of each are "located in the lower 256 Kbytes".
const SECTIONS: u32 = 0x4_0000;
/// Table 216: bits 17 and 16 of the address, which are ALE and CLE.
const LATCHES: u32 = 0b11 << 16;

/// How an access goes, in cycles of HCLK: figure 139.
#[derive(Clone, Copy, Debug)]
pub(super) struct Cycle {
    /// From NCE and the address to NWE or NOE.
    pub set: u64,
    /// For which NWE or NOE is low at least.
    pub wait: u64,
    /// For which the address and the data hold.
    pub hold: u64,
    /// From NCE to the data of a write.
    pub high_z: u64,
    /// More before NOE falls if CLE or ALE fell with the address: TCLR and TAR.
    pub clear: [u64; 2],
    /// NWAIT has the FSMC wait.
    pub waits: bool,
    /// ALE and CLE are low: the ECC takes the data.
    pub is_data: bool,
}

/// What the bytes give so far: section 27.7.6.
///
/// The manual has no more of the code than that it is a Hamming code of the
/// "row and column parity", and the count of its bits (table 247). Here each
/// bit of the address of a data bit, from the lowest on, has two bits: the
/// parity of the data where it is 0, and then of those where it is 1. So
/// Linux's driver for the FMC2 of the STM32MP1 finds the wrong bit from the
/// difference of two of them.
// TODO: measure on hardware. All the bits could be the other way around.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Ecc {
    code: u32,
    /// The bytes that it is of.
    count: u32,
}

impl Ecc {
    fn add(&mut self, byte: u8, page: u32) {
        let bits = page.trailing_zeros() + 3;
        for bit in (0..8).filter(|bit| byte >> bit & 1 != 0) {
            let place = self.count << 3 | bit;
            for line in 0..bits {
                self.code ^= 1 << (2 * line + (place >> line & 1));
            }
        }
        self.count += 1;
    }
}

/// The registers.
#[derive(Clone, Debug)]
pub(super) struct Nand {
    pub pcr: u32,
    /// FMC_SR without FEMPT.
    pub sr: u32,
    pub pmem: u32,
    pub patt: u32,
    /// INT is high.
    is_high: bool,
    ecc: Ecc,
}

impl Nand {
    pub fn new() -> Nand {
        Nand {
            pcr: PCR_RESET,
            sr: 0,
            pmem: SPACE_RESET,
            patt: SPACE_RESET,
            is_high: false,
            ecc: Ecc::default(),
        }
    }

    /// Whether FMC_SR requests the interrupt.
    pub fn is_requesting(&self) -> bool {
        self.sr & self.sr >> 3 & FLAGS != 0
    }

    pub fn has_enabled(&self) -> bool {
        self.sr & ENABLES != 0
    }

    /// The bytes that the ECC is of.
    fn page(&self) -> u32 {
        256 << field(self.pcr, ECCPS)
    }

    /// Write FMC_PCR. Of the writes in the FIFO some are for the NAND flash,
    /// and some of those have data.
    pub fn pcr_write(
        &mut self,
        value: u32,
        has_writes: bool,
        has_data: bool,
    ) -> Result<(), PeripheralFault> {
        if value & !PCR != 0 {
            return refused("changing a reserved bit in a register of the FSMC");
        }
        if value & PTYP == 0 || field(value, PWID) > 1 || field(value, ECCPS) > 5 {
            return undefined("a reserved value of a field in FMC_PCR");
        }
        let changed = self.pcr ^ value;
        // "ECCEN and PBKEN" may change on the fly, by section 27.2.
        let is_fixed = changed & !(ECCEN | PBKEN) != 0;
        if has_writes && is_fixed || has_data && changed & ECCEN != 0 {
            return undefined("a change of FMC_PCR during an access to the NAND flash");
        }
        if changed & ECCPS != 0 && self.pcr & value & ECCEN != 0 && self.ecc.count != 0 {
            return undefined("a change of FMC_PCR's ECCPS during a computation");
        }
        self.pcr = value;
        if value & ECCEN == 0 {
            self.ecc = Ecc::default();
        }
        Ok(())
    }

    /// Write FMC_SR. Its flags are "reset by software", and IFS and IRS are set
    /// "if this bit is written by software to 1".
    pub fn sr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(FLAGS | ENABLES | FEMPT) != 0 {
            return refused("changing a reserved bit in a register of the FSMC");
        }
        if value & !self.sr & ILS != 0 {
            return undefined("writing 1 to FMC_SR's ILS while it is 0");
        }
        self.sr = value & !FEMPT;
        if self.is_high {
            self.sr |= ILS;
        }
        Ok(())
    }

    /// INT is at another level.
    pub fn level_note(&mut self, is_high: bool) {
        match (self.is_high, is_high) {
            (false, true) => self.sr |= IRS | ILS,
            (true, false) => self.sr |= IFS,
            _ => {}
        }
        self.is_high = is_high;
    }

    /// The ECC takes `bytes` of the data.
    pub fn ecc_add(&mut self, bytes: &[u8]) {
        if self.pcr & ECCEN != 0 {
            let page = self.page();
            bytes.iter().for_each(|&byte| self.ecc.add(byte, page));
        }
    }

    /// FMC_ECCR.
    pub fn eccr(&self) -> Result<u32, PeripheralFault> {
        if self.ecc.count > self.page() {
            return undefined("the ECC of the FSMC for more bytes than FMC_PCR's ECCPS has");
        }
        Ok(self.ecc.code)
    }

    /// Whether the timing is one with which a read can miss that the memory is
    /// busy.
    ///
    /// ES0499 rev 12 section 2.5.2 has that "only when the MEMSET timing is
    /// configured to 0x00 or when ATTHOLD timing is configured to 0x00 or
    /// 0x01", and as a workaround to "either configure MEMSET timing to a value
    /// greater than 0x00 or ATTHOLD timing to a value greater than 0x01". This
    /// goes by the latter: one of them is enough.
    pub fn is_too_short(&self) -> bool {
        field(self.pmem, SET) == 0 && field(self.patt, HOLD) <= 1
    }

    /// How an access of `bytes` to `addr` goes, and how wide the memory is.
    pub fn access(
        &self,
        addr: u32,
        bytes: usize,
        is_write: bool,
    ) -> Result<(Cycle, usize), PeripheralFault> {
        let times = match addr {
            COMMON..ATTRIBUTE => self.pmem,
            _ => self.patt,
        };
        let place = addr & !(ATTRIBUTE - COMMON) & (COMMON - 1);
        if self.pcr & PBKEN == 0 || place >= SPACE_SIZE {
            return Err(PeripheralFault::BadDataAddress { addr });
        }
        if place >= SECTIONS {
            return undefined("an access to the NAND flash past its sections (table 216)");
        }
        let width = 1 << field(self.pcr, PWID);
        if is_write && bytes < width {
            // Table 246.
            return undefined("a byte write to a NAND flash of 16 bits");
        }
        let is_data = place & LATCHES == 0;
        if bytes < width && is_data && self.pcr & ECCEN != 0 {
            return refused("a byte read of a NAND flash of 16 bits with the ECC");
        }
        let time = |bits| u64::from(field(times, bits));
        let is_reserved = time(SET) == 0xFF
            || [WAIT, HOLD].iter().any(|&bits| matches!(time(bits), 0 | 0xFF))
            || is_write && time(HIZ) == 0xFF;
        if is_reserved {
            return undefined("a reserved time in FMC_PMEM or FMC_PATT");
        }
        let cycle = Cycle {
            set: time(SET) + 1,
            wait: time(WAIT) + 1,
            // "For write access, the hold phase delay is (MEMHOLD) HCLK cycles
            // and for read access is (MEMHOLD + 2) HCLK cycles."
            hold: time(HOLD) + if is_write { 0 } else { 2 },
            high_z: time(HIZ) + 1,
            clear: [TCLR, TAR].map(|bits| u64::from(field(self.pcr, bits)) + 1),
            waits: self.pcr & PWAITEN != 0,
            is_data,
        };
        if is_write && cycle.high_z >= cycle.set + cycle.wait {
            return undefined("a write to the NAND flash without its data (MEMHIZ, ATTHIZ)");
        }
        Ok((cycle, width))
    }
}

/// The ECC of a page of 256 << `eccps` bytes, for the tests.
#[cfg(test)]
pub(super) fn tests_ecc(page: &[u8], eccps: u32) -> u32 {
    let mut nand = Nand { pcr: PCR_RESET | ECCEN | eccps << 17, ..Nand::new() };
    nand.ecc_add(page);
    nand.eccr().unwrap()
}
