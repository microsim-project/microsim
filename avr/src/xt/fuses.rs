//! The fuses of a tinyAVR 0-, 1- or 2-series chip: what they configure, and how
//! an ELF file's go with them. DS40002204A section 6.10.4.
//!
//! A fuse bit is 1 where the datasheet says so, and not the other way round as
//! on the classic AVRs. The bits that no fuse has are not looked at.
//!
//! EESAVE and the lock bits concern a programmer alone.

use microsim_core::sim::Time;
use microsim_desc::Field;
use microsim_loader::LoadError;

use super::description::Description;
use super::nvmctrl::Sections;
use super::port::Role;
use super::{bod, crcscan, wdt};

/// The bytes in a block of flash, in which BOOTEND counts. Section 6.10.4.8.
const BLOCK: u32 = 256;

/// The most flash of the chips that take any setting of BOOTEND and APPEND.
const SMALL_FLASH: u32 = 0x2000;

/// Where avr-gcc links the `.eeprom`, `.fuse`, `.lock` and `.signature`
/// sections, and has a region for the user row, by avr-ld's linker script
/// `avrxmega3.xn`.
pub const EEPROM_ADDRESS: u32 = 0x81_0000;
const FUSE_ADDRESS: u32 = 0x82_0000;
const LOCK_ADDRESS: u32 = 0x83_0000;
const SIGNATURE_ADDRESS: u32 = 0x84_0000;
const USER_ROW_ADDRESS: u32 = 0x85_0000;
const USER_ROW_END: u32 = 0x86_0000;

/// Where a segment of an ELF file goes, with the offset there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    Flash(u32),
    Eeprom(u32),
    Fuses(u32),
    Lock(u32),
    Signature(u32),
    UserRow(u32),
}

impl Place {
    /// Where the segment of `len` bytes at `addr` goes.
    pub fn of(addr: u32, len: usize) -> Result<Place, LoadError> {
        Ok(match addr {
            ..EEPROM_ADDRESS => Place::Flash(addr),
            EEPROM_ADDRESS..FUSE_ADDRESS => Place::Eeprom(addr - EEPROM_ADDRESS),
            FUSE_ADDRESS..LOCK_ADDRESS => Place::Fuses(addr - FUSE_ADDRESS),
            LOCK_ADDRESS..SIGNATURE_ADDRESS => Place::Lock(addr - LOCK_ADDRESS),
            SIGNATURE_ADDRESS..USER_ROW_ADDRESS => Place::Signature(addr - SIGNATURE_ADDRESS),
            USER_ROW_ADDRESS..USER_ROW_END => Place::UserRow(addr - USER_ROW_ADDRESS),
            _ => return Err(LoadError::OutOfRange { addr, len }),
        })
    }
}

/// Where what `name` sets is: a fuse, such as `"SUT"`, or all the bits of the
/// fuse byte of that name, such as `"SYSCFG1"`. The index of the byte, and the
/// bits.
pub fn place(device: &Description, name: &str) -> Option<(usize, Field)> {
    let whole = || Field { name: name.to_owned(), bit: 0, width: 8 };
    device.fuses.iter().enumerate().find_map(|(index, byte)| {
        let field = byte.fields.iter().find(|field| field.name == name).cloned();
        let field = field.or_else(|| (byte.name == name).then(whole));
        field.map(|field| (index, field))
    })
}

/// What the fuses select.
#[derive(Clone, Copy, Debug)]
pub struct Selected<'a> {
    /// The nominal frequency of OSC20M in MHz.
    pub mhz: u64,
    /// SUT, which starting up takes on top of tWAKEUP.
    pub start_up: Time,
    pub pin_0: Role,
    /// The pad of the RESET pin, if there is one.
    pub reset: Option<&'a str>,
    /// NVMCTRL blocks writes for a time after a power-on reset.
    pub blocks_writes: bool,
    /// WDTCFG, which WDT.CTRLA starts from.
    pub watchdog: u8,
    /// TCD0CFG, which TCD0.FAULTCTRL starts from.
    pub fault_control: u8,
    /// The detector's modes and level, with its start-up time left at 0.
    pub detector: bod::Settings,
    /// Where the application section starts, in words.
    pub application: u32,
    /// Where the sections of flash end.
    pub sections: Sections,
    /// The check of the flash before the program starts.
    pub check: Option<crcscan::AtStart>,
}

impl<'a> Selected<'a> {
    /// What the fuse bytes `bytes` of a `device` select, or why the chip would
    /// not run as they ask.
    pub fn of(device: &'a Description, bytes: &[u8]) -> Result<Selected<'a>, String> {
        let value = |name: &str| {
            let (index, field) = place(device, name)
                .ok_or_else(|| format!("its description needs a fuse {name}"))?;
            Ok::<u8, String>((u32::from(bytes[index]) & field.mask()).wrapping_shr(field.bit) as u8)
        };
        let reserved = |name: &str, value: u8| Err(format!("{name} = {value} is reserved"));
        let watchdog = value("WDTCFG")?;
        if wdt::is_reserved(watchdog) {
            return reserved("WDTCFG", watchdog);
        }
        // DS80000886C section 2.2.1, which every chip has.
        if value("OSCLOCK")? != 0 {
            return Err("OSCLOCK = 1 leaves OSC20M uncalibrated by an erratum".to_owned());
        }
        let mhz = match value("FREQSEL")? {
            1 => 16,
            2 => 20,
            other => return reserved("FREQSEL", other),
        };
        // The 2-series can have RESET on another pad: DS40002234B section
        // 7.8.2.4 and table 3-1.
        let mut pads = device.pads.iter();
        let other = pads
            .find(|pad| pad.functions.iter().any(|(name, is_other)| name == "RESET" && *is_other));
        let (pin_0, reset) = match value("RSTPINCFG")? {
            0 => (Role::Io, None),
            1 => (Role::Updi, None),
            2 => (Role::Reset, Some("PA0")),
            3 if other.is_some() => (Role::Updi, other.map(|pad| &pad.name[..])),
            other => return reserved("RSTPINCFG", other),
        };
        // Some chips alone have TOUTDIS. At 0 it lets the controller block
        // writes, unless PA0 is the UPDI pin: DS40002205A section 6.10.4.5.
        let has_time_out = place(device, "TOUTDIS").is_some();
        let blocks_writes = has_time_out && value("TOUTDIS")? == 0 && pin_0 != Role::Updi;
        let start_up = match value("SUT")? {
            0 => 0,
            sut => 1 << (sut - 1),
        };
        let has_tcd = device.peripheral("tcd").is_some();
        let detector = detector(value("ACTIVE")?, value("SLEEP")?, value("LVL")?)?;
        let sampfreq = value("SAMPFREQ")? << 4;
        let flash = device.memories.flash.size.into();
        let sections = sections(flash, value("BOOTEND")?, value("APPEND")?)?;
        // The values of SRC in CRCSCAN.CTRLB are others: section 27.5.2.
        let check = match value("CRCSRC")? {
            0 => Some((0, flash)),
            1 => Some((2, sections.boot)),
            2 => Some((1, sections.code)),
            _ => None,
        };
        Ok(Selected {
            mhz,
            start_up: Time::from_ms(start_up),
            pin_0,
            reset,
            blocks_writes,
            watchdog,
            fault_control: if has_tcd { value("TCD0CFG")? } else { 0 },
            detector: bod::Settings { sampfreq, ..detector },
            application: if sections.boot < flash { sections.boot / 2 } else { 0 },
            sections,
            check: check.map(|(source, bytes)| crcscan::AtStart { source, bytes }),
        })
    }
}

/// The sections of `flash` bytes of flash with BOOTEND and APPEND. Table 9-1.
///
/// The datasheets of the chips with up to 8 KB say what every setting does:
/// table 9-1 of DS40002287A and DS40002288A, and its notes. A section that
/// would end past the flash has the default, which is 0.
fn sections(flash: u32, boot: u8, code: u8) -> Result<Sections, String> {
    let [boot, code] = [boot, code].map(|blocks| u32::from(blocks) * BLOCK);
    if flash <= SMALL_FLASH {
        let [boot, code] = [boot, code].map(|end| if end > flash { 0 } else { end });
        return Ok(match (boot, code) {
            (0, _) => Sections { boot: flash, code: flash },
            (_, 0) => Sections { boot, code: flash },
            _ => Sections { boot, code: code.max(boot) },
        });
    }
    if boot.max(code) > flash {
        return Err("a section of flash ends past it (BOOTEND, APPEND)".to_owned());
    }
    match (boot, code) {
        (0, 0) => Ok(Sections { boot: flash, code: flash }),
        (0, _) => Err("APPEND without BOOTEND is not described".to_owned()),
        (_, 0) => Ok(Sections { boot, code: flash }),
        _ if code < boot => Err("APPEND has to be 0 or no less than BOOTEND".to_owned()),
        _ => Ok(Sections { boot, code }),
    }
}

/// The brown-out detector with ACTIVE, SLEEP and LVL. Section 6.10.4.2.
fn detector(active: u8, sleep: u8, level: u8) -> Result<bod::Settings, String> {
    let active = match active {
        0 => bod::Active::Disabled,
        1 => bod::Active::Enabled,
        3 => bod::Active::EnabledWithWait,
        _ => return Err("a brown-out detector in sampled mode is not modelled yet".to_owned()),
    };
    let sleep = match sleep {
        0 => false,
        1 if active == bod::Active::Disabled => {
            return Err(
                "a brown-out detector that is on in sleep alone is not modelled yet".to_owned()
            );
        }
        1 => true,
        2 => return Err("a brown-out detector in sampled mode is not modelled yet".to_owned()),
        _ => return Err(format!("SLEEP = {sleep} is reserved")),
    };
    if !matches!(level, 0 | 2 | 7) {
        return Err(format!("LVL = {level} is reserved"));
    }
    Ok(bod::Settings { sampfreq: 0, active, sleep, level, start_up: Time::ZERO })
}

/// Check the fuse bytes `data` of an ELF file, from the address `offset`,
/// against the bytes `bytes` that the chip was built with.
pub fn check(
    device: &Description,
    bytes: &[u8],
    offset: u32,
    data: &[u8],
) -> Result<(), LoadError> {
    let end = offset as usize + data.len();
    if end > usize::from(device.memories.fuses.size) {
        return Err(LoadError::OutOfRange { addr: FUSE_ADDRESS + offset, len: data.len() });
    }
    for (fuse, ours) in device.fuses.iter().zip(bytes) {
        let theirs = fuse.address.checked_sub(offset).and_then(|at| data.get(at as usize));
        let defined = fuse.fields.iter().fold(0, |mask, field| mask | field.mask() as u8);
        if let Some(theirs) = theirs.filter(|&theirs| (theirs ^ ours) & defined != 0) {
            return Err(LoadError::Refused(format!(
                "the ELF file's fuse {} is {theirs:#04X}, but the {}'s is {ours:#04X}: a chip \
                 takes its fuses from its config",
                fuse.name, device.name
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
