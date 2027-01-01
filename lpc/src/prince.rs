//! PRINCE, which encrypts what goes into the flash and decrypts what is read of
//! it: UM11126 rev 2.8 sections 47.17 and 47.18.
//!
//! There are three regions of 32 sub-regions of 8 kB, each region with an IV, a
//! base address and a key, which the PUF puts into its hold register. With EN
//! of ENC_ENABLE, what the program writes to DATAW0 to DATAW3 of the flash
//! controller is encrypted, if STARTA is in an enabled sub-region. Every read
//! of an enabled sub-region is decrypted.
//!
//! The registers are here, and the flash controller does the rest: see
//! [`crate::flash`]. A program that reads what it has encrypted gets it back.
//! What the flash holds meanwhile is not known here, as the manual does not say
//! how the address and the IV go into the cipher. So a read that PRINCE does
//! not decrypt, or not with the key and the IV of the page, is a fault, and so
//! is one that it decrypts of a page that it has not encrypted. An image that
//! another tool has encrypted does not run.
//!
//! BASE_ADDR1 and BASE_ADDR2 are 0 for the program, as their sections have them
//! "after ROM code execution". After reset they are 0x40000 and 0x80000.
//!
//! # What is not modelled
//!
//! A fault:
//!
//! - sub-regions of two regions at one address, and those past the customer's
//!   part of the protected flash region
//! - an encryption without the key
//! - a change of a region's IV and base address while LOCK has it, of which the
//!   manual says only that SR_ENABLE "is not writable", and the end of a lock
//!   but by a reset
//! - a start with the settings for PRINCE in the CMPA: see [`crate::pfr`]
//!
//! The mask has no effect that firmware can see.
// TODO: measure on hardware: the cipher text, what a read without PRINCE gives
// and whether PRINCE decrypts CMD_READ_SINGLE_WORD, BASE_ADDRx as the program
// starts, and what LOCK has an effect on.

use microsim_core::peripheral::{BusCx, Reset, Signal};

use crate::bus::{Block, Modelled, Refused};
use crate::fifos::check;
use crate::{Shared, flash, puf};

const ENC_ENABLE: u32 = 0x00;
const MASK_LSB: u32 = 0x04;
const MASK_MSB: u32 = 0x08;
const LOCK: u32 = 0x0C;
/// The registers of region 0. Those of the others follow.
const IV_LSB0: u32 = 0x10;
const IV_MSB0: u32 = 0x14;
const BASE_ADDR0: u32 = 0x18;
const SR_ENABLE0: u32 = 0x1C;
const SR_ENABLE2: u32 = 0x3C;
const REGION_STEP: u32 = 0x10;

/// Table 1016.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "ENC_ENABLE", offset: ENC_ENABLE, reset: Some(0) },
    Modelled { name: "MASK_LSB", offset: MASK_LSB, reset: None },
    Modelled { name: "MASK_MSB", offset: MASK_MSB, reset: None },
    Modelled { name: "LOCK", offset: LOCK, reset: Some(0) },
    Modelled { name: "IV_LSB0", offset: IV_LSB0, reset: None },
    Modelled { name: "IV_MSB0", offset: IV_MSB0, reset: None },
    Modelled { name: "BASE_ADDR0", offset: BASE_ADDR0, reset: Some(0) },
    Modelled { name: "SR_ENABLE0", offset: SR_ENABLE0, reset: Some(0) },
    Modelled { name: "IV_LSB1", offset: 0x20, reset: None },
    Modelled { name: "IV_MSB1", offset: 0x24, reset: None },
    // 0 after the boot ROM.
    Modelled { name: "BASE_ADDR1", offset: 0x28, reset: None },
    Modelled { name: "SR_ENABLE1", offset: 0x2C, reset: Some(0) },
    Modelled { name: "IV_LSB2", offset: 0x30, reset: None },
    Modelled { name: "IV_MSB2", offset: 0x34, reset: None },
    Modelled { name: "BASE_ADDR2", offset: 0x38, reset: None },
    Modelled { name: "SR_ENABLE2", offset: SR_ENABLE2, reset: Some(0) },
];

/// EN of ENC_ENABLE (table 1017).
const EN: u32 = 1;
/// LOCK (table 1020): a bit for each region, and LOCKMASK.
const LOCKREG: u32 = 7;
const LOCKMASK: u32 = 1 << 8;
/// ADDR_PRG of BASE_ADDRn (table 1023).
const ADDR_PRG: u32 = 3 << 18;

const REGIONS: usize = 3;
/// The sub-regions of a region, and their size.
const SUBREGIONS: u32 = 32;
const SUBREGION: u32 = 0x2000;
/// The words of a key (section 47.11.5).
const KEY_WORDS: usize = 4;

const fn refused<T>(what: &'static str) -> Result<T, Refused> {
    Err(Refused::Unmodelled(what))
}

/// The registers of a region.
#[derive(Clone, Copy, Debug, Default)]
struct Region {
    /// IV_LSB and IV_MSB.
    iv: [u32; 2],
    base: u32,
    enabled: u32,
}

impl Region {
    /// The sub-regions that are enabled, by their first addresses.
    fn subregions(self) -> impl Iterator<Item = u32> {
        let enabled = (0..SUBREGIONS).filter(move |n| self.enabled & 1 << n != 0);
        enabled.map(move |n| self.base + n * SUBREGION)
    }

    fn has(self, addr: u32) -> bool {
        let n = addr.wrapping_sub(self.base) / SUBREGION;
        n < SUBREGIONS && self.enabled & 1 << n != 0
    }
}

/// What PRINCE encrypts an address with.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Cipher {
    key: Vec<u32>,
    iv: [u32; 2],
}

/// What PRINCE does with an address.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Coding {
    /// It leaves the data alone.
    Plain,
    Cipher(Cipher),
    /// It has no key for the address.
    Keyless,
}

/// The registers, which the flash controller needs too.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Registers {
    /// EN of ENC_ENABLE.
    pub encrypts: bool,
    lock: u32,
    regions: [Region; REGIONS],
}

impl Registers {
    /// As the boot ROM leaves them.
    pub const BOOTED: Registers = Registers {
        encrypts: false,
        lock: 0,
        regions: [Region { iv: [0; 2], base: 0, enabled: 0 }; REGIONS],
    };

    /// What it does with the address `addr`, with `keys` in the hold registers.
    pub fn coding(&self, keys: &[Vec<u32>; puf::KEYS], addr: u32) -> Coding {
        // KEY0 is that of the AES engine.
        let mut regions = self.regions.iter().zip(&keys[1..]);
        match regions.find(|(region, _)| region.has(addr)) {
            None => Coding::Plain,
            Some((region, key)) if key.len() == KEY_WORDS => {
                Coding::Cipher(Cipher { key: key.clone(), iv: region.iv })
            }
            Some(_) => Coding::Keyless,
        }
    }

    /// The sub-regions that are enabled, by their first addresses, and their
    /// size.
    pub fn subregions(&self) -> impl Iterator<Item = (u32, u32)> {
        self.regions.into_iter().flat_map(Region::subregions).map(|start| (start, SUBREGION))
    }
}

#[derive(Clone)]
pub(crate) struct Prince {
    /// The address of the flash controller, which it tells of a change.
    controller: u32,
    /// The end of the flash and the protected flash region.
    end: u32,
}

impl Prince {
    pub fn new(controller: u32, end: u32) -> Prince {
        Prince { controller, end }
    }

    fn region_write(
        &self,
        offset: u32,
        value: u32,
        registers: &mut Registers,
    ) -> Result<(), Refused> {
        let n = (offset - IV_LSB0) as usize / REGION_STEP as usize;
        let is_locked = registers.lock & 1 << n != 0;
        let region = &mut registers.regions[n];
        match offset - n as u32 * REGION_STEP {
            // "SR_ENABLE0 is not writable."
            SR_ENABLE0 if is_locked => return Ok(()),
            _ if is_locked => {
                return refused("a write to the IV or the base address of a region that LOCK has");
            }
            IV_LSB0 => region.iv[0] = value,
            IV_MSB0 => region.iv[1] = value,
            BASE_ADDR0 => {
                check(value, ADDR_PRG, &[])?;
                region.base = value;
            }
            _ => region.enabled = value,
        }
        let mut starts: Vec<u32> = registers.subregions().map(|(start, _)| start).collect();
        starts.sort_unstable();
        if starts.last().is_some_and(|last| last + SUBREGION > self.end) {
            return refused("a sub-region of PRINCE past the flash");
        }
        if starts.windows(2).any(|pair| pair[0] == pair[1]) {
            return refused("sub-regions of two regions of PRINCE at one address");
        }
        Ok(())
    }
}

impl Block for Prince {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let registers = &cx.shared::<Shared>().prince;
        Ok(match offset {
            ENC_ENABLE => registers.encrypts.into(),
            LOCK => registers.lock,
            IV_LSB0..=SR_ENABLE2 => {
                let n = (offset - IV_LSB0) / REGION_STEP;
                let region = &registers.regions[n as usize];
                match offset - n * REGION_STEP {
                    BASE_ADDR0 => region.base,
                    SR_ENABLE0 => region.enabled,
                    _ => return refused("a read of a register that is only written"),
                }
            }
            MASK_LSB | MASK_MSB => return refused("a read of a register that is only written"),
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let mut registers = cx.shared::<Shared>().prince;
        match offset {
            ENC_ENABLE => {
                check(value, EN, &[])?;
                registers.encrypts = value == EN;
            }
            MASK_LSB | MASK_MSB => {}
            LOCK => {
                check(value, LOCKREG | LOCKMASK, &[])?;
                if registers.lock & !value != 0 {
                    return refused("the end of a lock of PRINCE (LOCK)");
                }
                registers.lock = value;
            }
            IV_LSB0..=SR_ENABLE2 => self.region_write(offset, value, &mut registers)?,
            _ => return Err(Refused::NoModel),
        }
        cx.shared_mut::<Shared>().prince = registers;
        cx.peripheral_signal(self.controller, Signal { number: flash::CODING, data: [0; 2] });
        Ok(())
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().prince = Registers::BOOTED;
    }

    /// SYSCON has no bit for it.
    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        Err("a reset of PRINCE alone")
    }
}
