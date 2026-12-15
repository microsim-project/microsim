//! The fuses: settings that a programmer writes and the chip reads as it
//! starts. A fuse bit is programmed when it is 0.
//!
//! The fuses choose the system clock from the internal oscillators and what
//! the board gives: a crystal on XTAL1 and XTAL2, or a clock on XTAL1. A
//! fuse whose effect is not modelled is refused unless it is unprogrammed.
//! Fuses that matter only to a programmer, or to a supply that is not
//! modelled, are taken as they are: SPIEN, EESAVE and BODLEVEL.
//
// SUT, the start-up time, and RSTDISBL, which makes the RESET pin PC6 an I/O
// pin, belong to the chip's reset, which is not modelled yet. Until it is, a
// run starts where the start-up time-out ends, and PC6 is an I/O pin.

use crate::device::Device;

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
pub(crate) const NEEDED: [(&str, u8); 7] = [
    ("CKSEL", 4),
    ("SUT", 2),
    ("CKDIV8", 1),
    ("CKOUT", 1),
    ("DWEN", 1),
    ("WDTON", 1),
    ("BOOTRST", 1),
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

/// Refuse programmed fuses whose effect is not modelled.
fn unmodelled(device: &Device, bytes: &[u8]) -> Result<(), String> {
    for (name, what) in [
        ("CKOUT", "the clock output on PB0"),
        ("DWEN", "debugWIRE"),
        ("WDTON", "the watchdog always on"),
        ("BOOTRST", "the reset vector in the boot section"),
    ] {
        if value(device, bytes, name) == 0 {
            return Err(format!("{name} is programmed, and {what} is not modelled"));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;
