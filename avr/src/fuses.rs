//! The fuses: settings that a programmer writes and the chip reads as it
//! starts. A fuse bit is programmed when it is 0.
//!
//! The fuses choose the system clock from the internal oscillators and what
//! the board gives: a crystal on XTAL1 and XTAL2, or a clock on XTAL1, and
//! with SUT how long the chip stays in reset after power-on and after an
//! external reset. They also choose where the chip starts, BOOTRST and
//! BOOTSZ, and on a chip whose RESET is a port pin, whether it is the RESET
//! pin, RSTDISBL. On a chip with an HWB pin, HWBE lets that pin choose the
//! boot loader as an external reset ends. WDTON keeps the watchdog on. A fuse
//! whose effect is not modelled is refused unless it is unprogrammed. Fuses
//! that matter only to a programmer, or to a supply that is not modelled, are
//! taken as they are: SPIEN, EESAVE and BODLEVEL. A chip with a fuse that is
//! none of these is not built.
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

/// What the models make of a fuse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Effect {
    /// Modelled, and every chip has to have it.
    Needed,
    /// Modelled where a chip has it.
    Optional,
    /// Not modelled: the fuse is refused when programmed. The text says
    /// what it does.
    Unmodelled(&'static str),
    /// Nothing the models do: the fuse concerns a programmer, or a supply,
    /// which is not modelled.
    Inert,
}

/// The fuses the models know, with their widths in bits.
pub(crate) const KNOWN: [(&str, u8, Effect); 15] = [
    ("CKSEL", 4, Effect::Needed),
    ("SUT", 2, Effect::Needed),
    ("CKDIV8", 1, Effect::Needed),
    ("BOOTRST", 1, Effect::Needed),
    ("BOOTSZ", 2, Effect::Needed),
    ("RSTDISBL", 1, Effect::Optional),
    ("CKOUT", 1, Effect::Unmodelled("the clock output on CLKO")),
    ("WDTON", 1, Effect::Optional),
    ("DWEN", 1, Effect::Unmodelled("debugWIRE")),
    ("JTAGEN", 1, Effect::Optional),
    ("OCDEN", 1, Effect::Unmodelled("on-chip debugging")),
    ("HWBE", 1, Effect::Optional),
    ("SPIEN", 1, Effect::Inert),
    ("EESAVE", 1, Effect::Inert),
    ("BODLEVEL", 3, Effect::Inert),
];

/// Where a fuse is: the index of its byte, and its field.
pub(crate) fn find<'a>(device: &'a Device, name: &str) -> Option<(usize, &'a FuseField)> {
    device.fuses.iter().enumerate().find_map(|(index, byte)| {
        byte.fields.iter().find(|field| field.name == name).map(|field| (index, field))
    })
}

/// The value of the fuse `name` in the fuse bytes `bytes`. The device has
/// it: the planner checks for the fuses [`KNOWN`] has as needed.
pub(crate) fn value(device: &Device, bytes: &[u8], name: &str) -> u8 {
    let (index, field) = find(device, name).expect("the device has the fuses the models need");
    (bytes[index] & field.mask()) >> field.bit
}

/// Whether the fuse bit `name` is programmed in the fuse bytes `bytes`. A
/// fuse the device does not have is not.
pub(crate) fn programmed(device: &Device, bytes: &[u8], name: &str) -> bool {
    find(device, name).is_some_and(|(index, field)| bytes[index] & field.mask() == 0)
}

/// A clock source that CKSEL selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Source {
    /// A clock driven into XTAL1.
    External,
    /// The calibrated internal RC oscillator.
    Rc,
    /// The 128 kHz internal oscillator.
    Rc128k,
    /// The low-frequency crystal oscillator, for a watch crystal.
    LowFrequencyCrystal,
    /// The full swing crystal oscillator.
    FullSwingCrystal,
    /// The low power crystal oscillator, for a range of frequencies by
    /// CKSEL3..1.
    LowPowerCrystal,
    Reserved,
}

/// The clock sources of a chip, which its CKSEL fuses select from, as its
/// description gives them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Clocks {
    /// What each value of CKSEL selects.
    pub sources: [Source; 16],
    /// The fastest clock that may be driven into XTAL1.
    pub external_max_hz: u64,
    /// The lowest and highest frequency of a crystal for the full swing
    /// crystal oscillator, if a value of CKSEL selects it.
    pub full_swing_crystal_hz: Option<(u64, u64)>,
    /// How many cycles of the low-frequency crystal oscillator the delay
    /// from reset takes, before tTOUT, if a value of CKSEL selects it.
    pub low_frequency_ck: Option<u64>,
}

impl Source {
    /// The source a description names, such as `"low_power_crystal"`.
    pub(crate) fn named(name: &str) -> Option<Source> {
        Some(match name {
            "external" => Source::External,
            "rc" => Source::Rc,
            "rc_128k" => Source::Rc128k,
            "low_frequency_crystal" => Source::LowFrequencyCrystal,
            "full_swing_crystal" => Source::FullSwingCrystal,
            "low_power_crystal" => Source::LowPowerCrystal,
            "reserved" => Source::Reserved,
            _ => return None,
        })
    }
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

/// The frequency the low-frequency crystal oscillator is made for,
/// DS40002061B section 9.5.
pub const WATCH_CRYSTAL_HZ: u64 = 32_768;

/// The system clock that `bytes` select, from the internal oscillators and
/// what the board gives, or why the chip would not run as the fuses ask.
///
/// The 128 kHz internal oscillator is the watchdog's, which runs at
/// `watchdog_hz`: DS40002061B figure 9-1 has the watchdog oscillator feed the
/// clock multiplexer. DS40002211A figure 10-1 does not, but shows no other
/// oscillator for the ATmega2560's 128 kHz source.
pub(crate) fn system_clock(
    device: &Device,
    bytes: &[u8],
    board: Board,
    watchdog_hz: u64,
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
    let max = device.clocks.external_max_hz;
    let source_hz = match device.clocks.sources[usize::from(cksel)] {
        Source::External => match board.external {
            Some(hz) if (1..=max).contains(&hz) => hz,
            Some(hz) => {
                return Err(format!("an external clock of {hz} Hz, past {} MHz", max / 1_000_000));
            }
            None => {
                return Err(format!(
                    "CKSEL = {cksel:04b} selects an external clock, but there is none"
                ));
            }
        },
        Source::Reserved => return Err(format!("CKSEL = {cksel:04b} is reserved")),
        Source::Rc => RC_HZ,
        Source::Rc128k => watchdog_hz,
        Source::LowFrequencyCrystal => {
            crystal((WATCH_CRYSTAL_HZ, WATCH_CRYSTAL_HZ), "low-frequency crystal oscillator")?
        }
        Source::FullSwingCrystal => {
            let range = device.clocks.full_swing_crystal_hz;
            crystal(range.expect("the planner checks it"), "full swing crystal oscillator")?
        }
        Source::LowPowerCrystal => {
            crystal(low_power_crystal_range(cksel), "low power crystal oscillator")?
        }
    };
    // DS40002061B section 9.12.2: CLKPS resets to 0011 with CKDIV8
    // programmed, and to 0000 without.
    let clkps = if value(device, bytes, "CKDIV8") == 0 { 0b0011 } else { 0 };
    Ok(SystemClock { source_hz, clkps })
}

/// The lowest and highest frequency in hertz of a crystal for the low power
/// crystal oscillator, as CKSEL3..1 select them: DS40002061B table 9-3,
/// Atmel-7766J table 6-3, DS40002211A table 10-3 and Atmel-7799E table 8-3.
pub(crate) fn low_power_crystal_range(cksel: u8) -> (u64, u64) {
    match cksel >> 1 {
        0b100 => (400_000, 900_000),
        0b101 => (900_000, 3_000_000),
        0b110 => (3_000_000, 8_000_000),
        _ => (8_000_000, 16_000_000),
    }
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
    /// The frequency of the watchdog oscillator.
    pub watchdog_hz: u64,
}

impl Delay {
    /// The time it takes.
    ///
    /// At its nominal 128 kHz the watchdog oscillator makes tTOUT 4 ms or
    /// 64 ms, as DS40002061B table 9-14 has it. Table 9-2 gives it typically as
    /// 4.1 ms and 65 ms at VCC = 5.0 V, for the same cycles, as the
    /// frequency depends on VCC (section 9.2.2). The model does not change
    /// the frequency with VCC.
    ///
    /// The cycles of each clock are rounded down to the picosecond, as a
    /// clock's edge times are, so that n of them end at its nth edge.
    pub fn time(&self) -> Time {
        let time = |cycles, hz| Time::from_ps(cycles * 1_000_000_000_000 / hz);
        time(self.ck, self.source_hz) + time(self.time_out, self.watchdog_hz)
    }

    /// One cycle of the clock source.
    pub fn clock_period(&self) -> Time {
        Time::from_ps(1_000_000_000_000 / self.source_hz)
    }
}

/// tTOUT, DS40002061B table 9-2: none, 512 or 8K cycles of the watchdog
/// oscillator.
const NO_TIME_OUT: u64 = 0;
const SHORT_TIME_OUT: u64 = 512;
const LONG_TIME_OUT: u64 = 8 * 1024;

/// The start-up time after a reset that `bytes` select, for a clock source
/// of `source_hz` and a watchdog oscillator of `watchdog_hz`, or why SUT does
/// not select one.
pub(crate) fn delay(
    device: &Device,
    bytes: &[u8],
    source_hz: u64,
    watchdog_hz: u64,
) -> Result<Delay, String> {
    let (cksel, sut) = (value(device, bytes, "CKSEL"), value(device, bytes, "SUT"));
    let reserved = || Err(format!("SUT = {sut:02b} is reserved for CKSEL = {cksel:04b}"));
    let by_sut = |ck| match sut {
        0b00 => Ok((ck, NO_TIME_OUT)),
        0b01 => Ok((ck, SHORT_TIME_OUT)),
        0b10 => Ok((ck, LONG_TIME_OUT)),
        _ => reserved(),
    };
    let source = device.clocks.sources[usize::from(cksel)];
    let (ck, time_out) = match source {
        // DS40002061B tables 9-16, 9-12 and 9-14, Atmel-7766J tables 6-9 and
        // 6-8, and DS40002211A tables 10-14, 10-10 and 10-12: the external
        // clock and the internal oscillators.
        Source::External | Source::Rc | Source::Rc128k => by_sut(14)?,
        // DS40002061B table 9-9, Atmel-7766J table 6-6 and DS40002211A table
        // 10-8: the low-frequency crystal oscillator.
        Source::LowFrequencyCrystal => {
            by_sut(device.clocks.low_frequency_ck.expect("the planner checks it"))?
        }
        // DS40002061B tables 9-4 and 9-6, Atmel-7766J table 6-4 and
        // DS40002211A tables 10-4 and 10-6, by CKSEL0 and SUT: the full swing
        // and the low power crystal oscillators.
        Source::FullSwingCrystal | Source::LowPowerCrystal => match (cksel & 1, sut) {
            (0, 0b10) | (1, 0b01) => (14, NO_TIME_OUT),
            (0, 0b00 | 0b11) | (1, 0b10) => (14, SHORT_TIME_OUT),
            _ => (14, LONG_TIME_OUT),
        },
        Source::Reserved => return Err(format!("CKSEL = {cksel:04b} is reserved")),
    };
    // DS40002061B tables 9-12 and 9-14, note 1: "If the RSTDISBL fuse is
    // programmed, this start-up time will be increased to 14CK + 4.1ms". A
    // longer one stays: it is not increased by shortening it.
    let internal = matches!(source, Source::Rc | Source::Rc128k);
    let time_out = if internal && programmed(device, bytes, "RSTDISBL") {
        time_out.max(SHORT_TIME_OUT)
    } else {
        time_out
    };
    Ok(Delay { ck, source_hz, time_out, watchdog_hz })
}

/// The start-up time from power-down and power-save mode, which passes
/// after the chip wakes and before the CPU runs, and the clock source it is
/// for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct StartUp {
    /// Cycles of the clock source.
    pub ck: u64,
    /// Whether the source is an external crystal or resonator, with which
    /// the standby modes may be used.
    pub crystal: bool,
}

/// The start-up time that `cksel` and `sut` select, which are not reserved.
pub(crate) fn start_up(clocks: &Clocks, cksel: u8, sut: u8) -> StartUp {
    match clocks.sources[usize::from(cksel)] {
        // DS40002061B tables 9-16, 9-12 and 9-14, Atmel-7766J tables 6-9 and
        // 6-8, DS40002211A tables 10-14, 10-10 and 10-12, and Atmel-7799E
        // tables 8-8 and 8-7.
        Source::External | Source::Rc | Source::Rc128k => StartUp { ck: 6, crystal: false },
        // DS40002061B table 9-10, Atmel-7766J table 6-6 and DS40002211A table
        // 10-8.
        Source::LowFrequencyCrystal => {
            StartUp { ck: if cksel & 1 == 0 { 1024 } else { 32 * 1024 }, crystal: true }
        }
        // DS40002061B tables 9-4 and 9-6, Atmel-7766J table 6-4, DS40002211A
        // tables 10-4 and 10-6, and Atmel-7799E table 8-4.
        Source::FullSwingCrystal | Source::LowPowerCrystal => {
            let ck = match (cksel & 1, sut) {
                (0, 0b00 | 0b01) => 258,
                (0, _) | (1, 0b00) => 1024,
                _ => 16 * 1024,
            };
            StartUp { ck, crystal: true }
        }
        Source::Reserved => unreachable!("a reserved clock source runs no chip"),
    }
}

/// Refuse programmed fuses whose effect is not modelled.
fn unmodelled(device: &Device, bytes: &[u8]) -> Result<(), String> {
    for (name, _, effect) in KNOWN {
        let Effect::Unmodelled(what) = effect else { continue };
        if programmed(device, bytes, name) {
            return Err(format!("{name} is programmed, and {what} is not modelled"));
        }
    }
    if programmed(device, bytes, "WDTON") && !device.has_watchdog() {
        return Err("WDTON is programmed, and the chip's watchdog is not modelled".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests;

/// The word address the CPU starts from after reset. DS40002061B table 27-4:
/// with BOOTRST programmed, the reset vector is the boot loader reset, the
/// start of the boot section, whose size BOOTSZ selects (table 27-13).
/// Unprogrammed, it is address 0.
pub(crate) fn reset_vector(device: &Device, bytes: &[u8]) -> u32 {
    if value(device, bytes, "BOOTRST") == 1 {
        return 0;
    }
    boot_reset(device, bytes)
}

/// The word address of the boot loader reset: the start of the boot section,
/// whose size BOOTSZ selects (DS40002061B table 27-13, Atmel-7766J table 27-8).
pub(crate) fn boot_reset(device: &Device, bytes: &[u8]) -> u32 {
    let bootsz = value(device, bytes, "BOOTSZ");
    device.flash_words - device.boot_words[usize::from(bootsz)]
}

/// Check the fuse bytes `data` of an ELF file, from the fuse byte `offset`,
/// against the bytes `bytes` the chip was built with.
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

/// Check the lock bit bytes `data` of an ELF file, from the lock byte `offset`.
/// The lock bits LB concern only a programmer, DS40002061B section 27.5: they
/// do "not control reading nor writing by LPM/SPM". The boot lock bits restrict
/// LPM, SPM and interrupts, tables 27-2 and 27-3, which is not modelled.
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

/// Check the signature bytes `data` of an ELF file, from the signature byte
/// `offset`.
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

// Where avr-gcc links the sections of an ELF file that are not program memory,
// by the memory regions of avr-ld's linker scripts, such as `avr5.xn`. The
// EEPROM's is `eeprom::ELF_ADDRESS`.

/// Where avr-gcc links the `.fuse` section.
const FUSE_ADDRESS: u32 = 0x82_0000;
/// Where avr-gcc links the `.lock` section.
const LOCK_ADDRESS: u32 = 0x83_0000;
/// Where avr-gcc links the `.signature` section.
const SIGNATURE_ADDRESS: u32 = 0x84_0000;
/// Where the region of the signature ends, and that of the user signatures
/// starts, which these chips do not have.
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
