//! The eFuse controller, whose eFuses can be read and not programmed. TRM 1.4
//! chapter 4.
//!
//! The registers EFUSE_RD_* have the eFuses that the chip is built with. They
//! show them from the reset on, and a read command changes nothing and takes no
//! time.
// TODO: measure on hardware how long a read command takes, and whether
// READ_DONE_INT_RAW is set after a reset.
//!
//! The registers that set the timing of programming keep what is written.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - programming an eFuse
//! - EFUSE_STATUS_REG
//!
//! The chip cannot be built with an eFuse that changes something without a
//! model.

use std::collections::BTreeMap;

use microsim_core::peripheral::BusCx;

use crate::block::{Model, READ_ONLY, Refused, WRITE_ONLY};

const PGM_CHECK_VALUE2: u32 = 0x028;
pub(crate) const RD_WR_DIS: u32 = 0x02C;
const RD_REPEAT_DATA0: u32 = 0x030;
const RD_REPEAT_DATA1: u32 = 0x034;
const RD_REPEAT_DATA3: u32 = 0x03C;
const RD_MAC_SPI_SYS_0: u32 = 0x044;
const RD_MAC_SPI_SYS_1: u32 = 0x048;
const RD_MAC_SPI_SYS_3: u32 = 0x050;
const RD_MAC_SPI_SYS_5: u32 = 0x058;
const RD_KEY0_DATA0: u32 = 0x09C;
pub(crate) const RD_SYS_PART2_DATA7: u32 = 0x178;
const RD_REPEAT_ERR0: u32 = 0x17C;
const RD_REPEAT_ERR3: u32 = 0x188;
const RD_REPEAT_ERR4: u32 = 0x190;
const RD_RS_ERR0: u32 = 0x1C0;
const RD_RS_ERR1: u32 = 0x1C4;
const CLK: u32 = 0x1C8;
const CONF: u32 = 0x1CC;
const CMD: u32 = 0x1D4;
const INT_RAW: u32 = 0x1D8;
const INT_ST: u32 = 0x1DC;
const INT_ENA: u32 = 0x1E0;
const INT_CLR: u32 = 0x1E4;
const DAC_CONF: u32 = 0x1E8;
const RD_TIM_CONF: u32 = 0x1EC;
const WR_TIM_CONF1: u32 = 0x1F0;
const WR_TIM_CONF2: u32 = 0x1F4;
const DATE: u32 = 0x1FC;

/// EFUSE_OP_CODE for a read command (section 4.3.3).
const READ_OP_CODE: u32 = 0x5AA5;

/// The fields of EFUSE_CMD_REG (register 4.105).
const READ_CMD: u32 = 1;
const PGM_CMD: u32 = 1 << 1;
const BLK_NUM: u32 = 0xF << 2;

const READ_DONE_INT: u32 = 1;

/// The registers that keep what is written, with their bits and their values
/// after a reset (registers 4.103, 4.104 and 4.106 to 4.109).
const KEPT: [(u32, u32, u32); 6] = [
    (CLK, 0x0001_0007, 2),
    (CONF, 0xFFFF, 0),
    (DAC_CONF, 0x0003_FFFF, 0x0001_FE1C),
    (RD_TIM_CONF, 0xFF00_0000, 0x1200_0000),
    (WR_TIM_CONF1, 0x00FF_FF00, 0x0028_8000),
    (WR_TIM_CONF2, 0xFFFF, 0x190),
];

/// The eFuses that the hardware reads, and whose effect has no model (table
/// 4.3-1, and for the glitch detector and the reset after an error the SVD).
/// Those of the cryptography are not here, as what uses them has no model
/// either.
const WITHOUT_MODEL: [(u32, u32); 3] =
    [(RD_REPEAT_DATA0, !(0x7F | 1 << 26)), (RD_REPEAT_DATA1, 7 << 18), (RD_REPEAT_DATA3, 1 << 31)];

/// Where the revision is (Errata v1.4 table 1.1): its minor number without the
/// highest bit, that bit, and its major number.
const WAFER_VERSION_MINOR_LO: u32 = 7 << 18;
const WAFER_VERSION_MINOR_HI: u32 = 1 << 23;
const WAFER_VERSION_MAJOR: u32 = 3 << 24;

/// The eFuses of a chip, as the registers EFUSE_RD_* show them.
#[derive(Clone)]
pub(crate) struct Efuses {
    words: [u32; ((RD_SYS_PART2_DATA7 - RD_WR_DIS) / 4 + 1) as usize],
}

impl Efuses {
    /// Those of a chip of the revision `revision`, with `given` by the offsets
    /// of the registers that show them.
    ///
    /// The others are 0, but for the MAC address, 02:00:00:00:00:01, which is a
    /// locally administered one.
    pub fn new(revision: u32, given: &BTreeMap<u32, u32>) -> Result<Efuses, String> {
        let mut efuses = Efuses { words: [0; _] };
        efuses.set(RD_MAC_SPI_SYS_0, 1);
        efuses.set(RD_MAC_SPI_SYS_1, 0x0200);
        for (&offset, &word) in given {
            efuses.set(offset, word);
        }
        for (offset, mask) in WITHOUT_MODEL {
            let bits = efuses.word(offset) & mask;
            if bits != 0 {
                let register = (offset - RD_REPEAT_DATA0) / 4;
                return Err(format!(
                    "the eFuses {bits:#010x} of RD_REPEAT_DATA{register} have no model"
                ));
            }
        }
        let (major, minor) = (revision >> 8, revision & 0xFF);
        let low = efuses.word(RD_MAC_SPI_SYS_3) & !WAFER_VERSION_MINOR_LO;
        efuses.set(RD_MAC_SPI_SYS_3, low | (minor & 7) << 18);
        let high = efuses.word(RD_MAC_SPI_SYS_5) & !(WAFER_VERSION_MINOR_HI | WAFER_VERSION_MAJOR);
        efuses.set(RD_MAC_SPI_SYS_5, high | (minor >> 3) << 23 | major << 24);
        Ok(efuses)
    }

    fn set(&mut self, offset: u32, word: u32) {
        self.words[((offset - RD_WR_DIS) / 4) as usize] = word;
    }

    fn word(&self, offset: u32) -> u32 {
        self.words[((offset - RD_WR_DIS) / 4) as usize]
    }

    /// The MAC address (registers 4.18 and 4.19).
    pub fn mac(&self) -> [u8; 6] {
        let [a, b, ..] = self.word(RD_MAC_SPI_SYS_1).to_le_bytes();
        let [c, d, e, f] = self.word(RD_MAC_SPI_SYS_0).to_be_bytes();
        [b, a, c, d, e, f]
    }

    /// EFUSE_WDT_DELAY_SEL (register 4.14).
    pub fn wdt_delay_sel(&self) -> u32 {
        self.word(RD_REPEAT_DATA1) >> 16 & 3
    }

    /// What the register at `offset` shows. EFUSE_RD_DIS protects BLOCK4 to
    /// BLOCK10, by a bit each (section 4.3.1.2).
    // TODO: measure on hardware what a block that is protected reads as. Here
    // it is 0.
    fn read(&self, offset: u32) -> u32 {
        let is_protected = offset
            .checked_sub(RD_KEY0_DATA0)
            .is_some_and(|offset| self.word(RD_REPEAT_DATA0) >> (offset / 32) & 1 != 0);
        if is_protected { 0 } else { self.word(offset) }
    }
}

#[derive(Clone)]
pub(crate) struct Efuse {
    /// The bit of its interrupt among the sources of the interrupt matrix.
    source: u32,
    efuses: Efuses,
    /// EFUSE_PGM_DATAn_REG and EFUSE_PGM_CHECK_VALUEn_REG.
    program: [u32; (PGM_CHECK_VALUE2 / 4 + 1) as usize],
    /// The registers of [`KEPT`].
    kept: [u32; KEPT.len()],
    /// EFUSE_BLK_NUM, in place.
    block: u32,
    int_ena: u32,
    int_raw: u32,
    date: u32,
}

impl Efuse {
    pub fn new(source: u32, efuses: Efuses) -> Efuse {
        Efuse {
            source,
            efuses,
            program: [0; _],
            kept: KEPT.map(|(_, _, reset)| reset),
            block: 0,
            int_ena: 0,
            int_raw: 0,
            // The SVD's. Register 4.115 has 0x0200_6300.
            // TODO: read it from hardware.
            date: 0x0200_7200,
        }
    }

    fn requests(&self) -> u32 {
        self.int_raw & self.int_ena
    }
}

impl Model for Efuse {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            0..=PGM_CHECK_VALUE2 => self.program[(offset / 4) as usize],
            RD_WR_DIS..=RD_SYS_PART2_DATA7 => self.efuses.read(offset),
            // No eFuse has an error.
            RD_REPEAT_ERR0..=RD_REPEAT_ERR3 | RD_REPEAT_ERR4 | RD_RS_ERR0 | RD_RS_ERR1 => 0,
            CMD => self.block,
            INT_RAW => self.int_raw,
            INT_ST => self.requests(),
            INT_ENA => self.int_ena,
            INT_CLR => return Err(WRITE_ONLY),
            DATE => self.date,
            _ => {
                let index = KEPT.iter().position(|&(kept, ..)| kept == offset);
                self.kept[index.ok_or(Refused::NoModel)?]
            }
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        match offset {
            0..=PGM_CHECK_VALUE2 => self.program[(offset / 4) as usize] = value,
            RD_WR_DIS..=RD_REPEAT_ERR3
            | RD_REPEAT_ERR4
            | RD_RS_ERR0
            | RD_RS_ERR1
            | INT_RAW
            | INT_ST => return Err(READ_ONLY),
            CMD if value & PGM_CMD != 0 => {
                return Err(Refused::Unmodelled("programming an eFuse"));
            }
            CMD => {
                self.block = value & BLK_NUM;
                if value & READ_CMD != 0 {
                    if self.read(CONF, bus)? != READ_OP_CODE {
                        let what = "a read command without its code in EFUSE_OP_CODE";
                        return Err(Refused::Undefined(what));
                    }
                    self.int_raw |= READ_DONE_INT;
                }
            }
            INT_ENA => self.int_ena = value & 3,
            INT_CLR => self.int_raw &= !value,
            DATE => self.date = value & 0x0FFF_FFFF,
            _ => {
                let index = KEPT.iter().position(|&(kept, ..)| kept == offset);
                let index = index.ok_or(Refused::NoModel)?;
                self.kept[index] = value & KEPT[index].1;
            }
        }
        Ok(())
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.requests() != 0) << self.source
    }
}
