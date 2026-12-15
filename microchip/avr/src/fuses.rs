//! The fuses: settings that a programmer writes and the chip reads as it
//! starts. A fuse bit is programmed when it is 0.
//!
//! The fuses choose the system clock from the internal oscillators and what
//! the board gives: a crystal on XTAL1 and XTAL2, or a clock on XTAL1, and
//! with SUT how long the chip stays in reset after power-on and after an
//! external reset. They also choose where the chip starts, BOOTRST and
//! BOOTSZ, and whether PC6 is the RESET pin, RSTDISBL. A fuse whose effect
//! is not modelled is refused unless it is unprogrammed. Fuses that matter
//! only to a programmer, or to a supply that is not modelled, are taken as
//! they are: SPIEN, EESAVE and BODLEVEL.
//!
//! An ELF file may carry fuses, lock bits and the signature of the chip it
//! was built for, in sections that a programmer writes or checks. The chip
//! takes its fuses from its [`Config`](crate::mega::Config), so the ELF
//! file's have to be the same. Its signature has to be the chip's. Its lock
//! bits are taken where they concern only a programmer.

use crate::device::Device;
use crate::eeprom::ELF_ADDRESS;
use microsim_core::sim::Time;
use microsim_loader::LoadError;

/// A fuse byte as a description gives it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FuseByte {
    /// Such as `"LOW"`.
    pub name: String,
    /// Its value as the chip is shipped.
    pub shipped: u8,
    pub fields: Vec<FuseField>,
}

/// A fuse: one bit of a fuse byte, or several.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FuseField {
    /// Such as `"CKSEL"`.
    pub name: String,
    /// Its lowest bit.
    pub bit: u8,
    /// In bits.
    pub width: u8,
}

impl FuseField {
    /// The bits of its byte that it takes.
    pub fn mask(&self) -> u8 {
        (((1u16 << self.width) - 1) << self.bit) as u8
    }
}

/// The fuses the models need, and their widths in bits.
pub(crate) const NEEDED: [(&str, u8); 9] = [
    ("CKSEL", 4),
    ("SUT", 2),
    ("CKDIV8", 1),
    ("CKOUT", 1),
    ("DWEN", 1),
    ("WDTON", 1),
    ("BOOTRST", 1),
    ("BOOTSZ", 2),
    ("RSTDISBL", 1),
];

/// Where a fuse is: the index of its byte, and its field.
pub(crate) fn find<'a>(device: &'a Device, name: &str) -> Option<(usize, &'a FuseField)> {
    device.fuses.iter().enumerate().find_map(|(index, byte)| {
        byte.fields.iter().find(|field| field.name == name).map(|field| (index, field))
    })
}

/// The value of the fuse `name` in the fuse bytes `bytes`. The device has
/// it: the planner checks for the fuses in [`NEEDED`].
pub(crate) fn value(device: &Device, bytes: &[u8], name: &str) -> u8 {
    let (index, field) = find(device, name).expect("the device has the fuses the models need");
    (bytes[index] & field.mask()) >> field.bit
}

/// What the board gives the chip to clock it from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Board {
    /// A crystal or ceramic resonator between XTAL1 and XTAL2, by its
    /// frequency.
    pub crystal: Option<u64>,
    /// A clock driven into XTAL1, by its frequency.
    pub external: Option<u64>,
}

/// The system clock that the fuses select.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SystemClock {
    /// The frequency of the clock source, before the prescaler.
    pub source_hz: u64,
    /// The prescaler's CLKPS bits after reset: a division by 2 to the
    /// power of this.
    pub clkps: u8,
}

impl SystemClock {
    pub fn hz(&self) -> u64 {
        self.source_hz >> self.clkps
    }
}

/// The frequency of the calibrated internal RC oscillator, DS40002061B
/// section 9.6: "approximate 8.0MHz". Table 9-11 gives a range of 7.3 to
/// 8.1 MHz. The model runs it at its nominal frequency.
pub const RC_HZ: u64 = 8_000_000;

/// The frequency of the 128 kHz internal oscillator, DS40002061B section
/// 9.7, nominal.
pub const RC_128K_HZ: u64 = 128_000;

/// The frequency the low-frequency crystal oscillator is made for,
/// DS40002061B section 9.5.
pub const WATCH_CRYSTAL_HZ: u64 = 32_768;

/// The system clock that `bytes` select, from the internal oscillators and
/// what the board gives, or why the chip would not run as the fuses ask.
pub(crate) fn system_clock(
    device: &Device,
    bytes: &[u8],
    board: Board,
) -> Result<SystemClock, String> {
    unmodelled(device, bytes)?;
    let cksel = value(device, bytes, "CKSEL");
    let crystal = |range: (u64, u64), what: &str| match board.crystal {
        Some(hz) if (range.0..=range.1).contains(&hz) => Ok(hz),
        Some(hz) => Err(format!(
            "CKSEL = {cksel:04b} selects the {what} for {} to {} Hz, but the crystal is {hz} Hz",
            range.0, range.1
        )),
        None => Err(format!("CKSEL = {cksel:04b} selects the {what}, but there is no crystal")),
    };
    // DS40002061B table 9-1. Section 9.5 gives the low-frequency crystal
    // oscillator CKSEL 0110 and 0111, which tables 9-1 and 9-5 give the
    // full swing one. Tables 9-1 and 9-10 agree on 0100 and 0101, and decide.
    let source_hz = match cksel {
        0b0000 => match board.external {
            // Table 9-15: 0 to 20 MHz.
            Some(hz) if (1..=20_000_000).contains(&hz) => hz,
            Some(hz) => return Err(format!("an external clock of {hz} Hz, past 20 MHz")),
            None => return Err("CKSEL = 0000 selects an external clock, but there is none".into()),
        },
        0b0001 => return Err("CKSEL = 0001 is reserved".into()),
        0b0010 => RC_HZ,
        0b0011 => RC_128K_HZ,
        0b0100 | 0b0101 => {
            crystal((WATCH_CRYSTAL_HZ, WATCH_CRYSTAL_HZ), "low-frequency crystal oscillator")?
        }
        // Table 9-5.
        0b0110 | 0b0111 => crystal((400_000, 20_000_000), "full swing crystal oscillator")?,
        // Table 9-3, by CKSEL3..1.
        _ => {
            let range = match cksel >> 1 {
                0b100 => (400_000, 900_000),
                0b101 => (900_000, 3_000_000),
                0b110 => (3_000_000, 8_000_000),
                _ => (8_000_000, 16_000_000),
            };
            crystal(range, "low power crystal oscillator")?
        }
    };
    // DS40002061B section 9.12.2: CLKPS resets to 0011 with CKDIV8
    // programmed, and to 0000 without.
    let clkps = if value(device, bytes, "CKDIV8") == 0 { 0b0011 } else { 0 };
    Ok(SystemClock { source_hz, clkps })
}

/// How long a chip stays in reset after a reset, as SUT and CKSEL select
/// it: a number of cycles of the clock source, CK, and then the time-out
/// tTOUT, a number of cycles of the watchdog oscillator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Delay {
    /// Cycles of the clock source.
    pub ck: u64,
    /// The frequency of the clock source.
    pub source_hz: u64,
    /// Cycles of the watchdog oscillator: tTOUT.
    pub time_out: u64,
}

impl Delay {
    /// The time it takes, with tTOUT as DS40002061B table 9-2 gives it
    /// typically at VCC = 5.0 V: 4.1 ms for 512 cycles of the watchdog
    /// oscillator and 65 ms for 8K. Its frequency depends on VCC (section
    /// 9.2.2), which is not modelled.
    ///
    /// The cycles of the clock source are rounded down to the picosecond,
    /// as a clock's edge times are, so that n of them end at its nth edge.
    pub fn time(&self) -> Time {
        let ck = Time::from_ps(self.ck * 1_000_000_000_000 / self.source_hz);
        let time_out = match self.time_out {
            NO_TIME_OUT => Time::ZERO,
            SHORT_TIME_OUT => Time::from_us(4_100),
            LONG_TIME_OUT => Time::from_ms(65),
            cycles => unreachable!("table 9-2 has no time-out of {cycles} cycles"),
        };
        ck + time_out
    }
}

/// tTOUT, DS40002061B table 9-2: none, 512 or 8K cycles of the watchdog
/// oscillator.
const NO_TIME_OUT: u64 = 0;
const SHORT_TIME_OUT: u64 = 512;
const LONG_TIME_OUT: u64 = 8 * 1024;

/// The start-up time after a reset that `bytes` select, for a clock source
/// of `source_hz`, or why SUT does not select one.
pub(crate) fn delay(device: &Device, bytes: &[u8], source_hz: u64) -> Result<Delay, String> {
    let (cksel, sut) = (value(device, bytes, "CKSEL"), value(device, bytes, "SUT"));
    let reserved = || Err(format!("SUT = {sut:02b} is reserved for CKSEL = {cksel:04b}"));
    let (ck, time_out) = match cksel {
        // Tables 9-16, 9-12 and 9-14: the external clock and the internal
        // oscillators.
        0b0000 | 0b0010 | 0b0011 => match sut {
            0b00 => (14, NO_TIME_OUT),
            0b01 => (14, SHORT_TIME_OUT),
            0b10 => (14, LONG_TIME_OUT),
            _ => return reserved(),
        },
        // Table 9-9: the low-frequency crystal oscillator.
        0b0100 | 0b0101 => match sut {
            0b00 => (4, NO_TIME_OUT),
            0b01 => (4, SHORT_TIME_OUT),
            0b10 => (4, LONG_TIME_OUT),
            _ => return reserved(),
        },
        // Tables 9-4 and 9-6, by CKSEL0 and SUT: the full swing and the low
        // power crystal oscillators.
        0b0110..=0b1111 => match (cksel & 1, sut) {
            (0, 0b10) | (1, 0b01) => (14, NO_TIME_OUT),
            (0, 0b00 | 0b11) | (1, 0b10) => (14, SHORT_TIME_OUT),
            _ => (14, LONG_TIME_OUT),
        },
        _ => return Err(format!("CKSEL = {cksel:04b} is reserved")),
    };
    // Tables 9-12 and 9-14, note 1: "If the RSTDISBL fuse is programmed,
    // this start-up time will be increased to 14CK + 4.1ms". A longer one
    // stays: it is not increased by shortening it.
    let internal = matches!(cksel, 0b0010 | 0b0011);
    let time_out = if internal && value(device, bytes, "RSTDISBL") == 0 {
        time_out.max(SHORT_TIME_OUT)
    } else {
        time_out
    };
    Ok(Delay { ck, source_hz, time_out })
}

/// Refuse programmed fuses whose effect is not modelled.
fn unmodelled(device: &Device, bytes: &[u8]) -> Result<(), String> {
    for (name, what) in [
        ("CKOUT", "the clock output on PB0"),
        ("DWEN", "debugWIRE"),
        ("WDTON", "the watchdog always on"),
    ] {
        if value(device, bytes, name) == 0 {
            return Err(format!("{name} is programmed, and {what} is not modelled"));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;

/// The word address the CPU starts from after reset. DS40002061B table 27-4: with BOOTRST
/// programmed, the reset vector is the boot loader reset, the start of the boot section, whose
/// size BOOTSZ selects (table 27-13). Unprogrammed, it is address 0.
pub(crate) fn reset_vector(device: &Device, bytes: &[u8]) -> u32 {
    if value(device, bytes, "BOOTRST") == 1 {
        return 0;
    }
    let bootsz = value(device, bytes, "BOOTSZ");
    device.flash_words - device.boot_words[usize::from(bootsz)]
}

/// Check the fuse bytes `data` of an ELF file, from the fuse byte `offset`, against the bytes
/// `bytes` the chip was built with.
pub(crate) fn check_fuses(
    device: &Device,
    bytes: &[u8],
    offset: u32,
    data: &[u8],
) -> Result<(), LoadError> {
    let start = offset as usize;
    let Some(ours) = bytes.get(start..start + data.len()) else {
        return Err(LoadError::OutOfRange { addr: FUSE_ADDRESS + offset, len: data.len() });
    };
    for ((byte, theirs), ours) in device.fuses[start..].iter().zip(data).zip(ours) {
        if theirs != ours {
            return Err(LoadError::Refused(format!(
                "the ELF file's fuse {} is {theirs:#04X}, but the {}'s is {ours:#04X}: a chip \
                 takes its fuses from its config",
                byte.name, device.name
            )));
        }
    }
    Ok(())
}

/// Check the lock bit bytes `data` of an ELF file, from the lock byte `offset`. The lock bits
/// LB concern only a programmer, DS40002061B section 27.5: they do "not control reading nor
/// writing by LPM/SPM". The boot lock bits restrict LPM, SPM and interrupts, tables 27-2 and
/// 27-3, which is not modelled.
pub(crate) fn check_locks(device: &Device, offset: u32, data: &[u8]) -> Result<(), LoadError> {
    let start = offset as usize;
    let Some(bytes) = device.locks.get(start..start + data.len()) else {
        return Err(LoadError::OutOfRange { addr: LOCK_ADDRESS + offset, len: data.len() });
    };
    for (byte, value) in bytes.iter().zip(data) {
        for field in byte.fields.iter().filter(|field| field.name != "LB") {
            let bits = (value & field.mask()) >> field.bit;
            if bits != field.mask() >> field.bit {
                let width = usize::from(field.width);
                return Err(LoadError::Refused(format!(
                    "the ELF file programs the lock bits {} = {bits:0width$b}, and what they \
                     restrict is not modelled",
                    field.name
                )));
            }
        }
    }
    Ok(())
}

/// Check the signature bytes `data` of an ELF file, from the signature byte `offset`.
pub(crate) fn check_signature(device: &Device, offset: u32, data: &[u8]) -> Result<(), LoadError> {
    let start = offset as usize;
    if device.signature.get(start..start + data.len()) == Some(data) {
        return Ok(());
    }
    let hex = |bytes: &[u8]| bytes.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" ");
    Err(LoadError::Refused(format!(
        "the ELF file is for the chip with the signature {} at byte {offset}, not the {}, \
         whose signature is {}",
        hex(data),
        device.name,
        hex(&device.signature)
    )))
}

// Where avr-gcc links the sections of an ELF file that are not program memory, by the memory
// regions of avr-ld's linker scripts, such as `avr5.xn`. The EEPROM's is
// `eeprom::ELF_ADDRESS`.

/// Where avr-gcc links the `.fuse` section.
const FUSE_ADDRESS: u32 = 0x82_0000;
/// Where avr-gcc links the `.lock` section.
const LOCK_ADDRESS: u32 = 0x83_0000;
/// Where avr-gcc links the `.signature` section.
const SIGNATURE_ADDRESS: u32 = 0x84_0000;
/// Where the region of the signature ends, and that of the user signatures starts, which
/// these chips do not have.
const SIGNATURE_END: u32 = 0x85_0000;

/// Where a segment of an ELF file goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Place {
    /// Program memory, at a byte address.
    Flash(u32),
    /// The EEPROM, at a byte offset.
    Eeprom(u32),
    /// The fuse bytes, from a byte offset.
    Fuses(u32),
    /// The lock bit bytes, from a byte offset.
    Locks(u32),
    /// The signature bytes, from a byte offset.
    Signature(u32),
}

impl Place {
    /// Where the segment at `addr` goes, by where avr-gcc links each section.
    pub(crate) fn of(addr: u32, len: usize) -> Result<Place, LoadError> {
        Ok(match addr {
            ..ELF_ADDRESS => Place::Flash(addr),
            ELF_ADDRESS..FUSE_ADDRESS => Place::Eeprom(addr - ELF_ADDRESS),
            FUSE_ADDRESS..LOCK_ADDRESS => Place::Fuses(addr - FUSE_ADDRESS),
            LOCK_ADDRESS..SIGNATURE_ADDRESS => Place::Locks(addr - LOCK_ADDRESS),
            SIGNATURE_ADDRESS..SIGNATURE_END => Place::Signature(addr - SIGNATURE_ADDRESS),
            _ => return Err(LoadError::OutOfRange { addr, len }),
        })
    }
}
