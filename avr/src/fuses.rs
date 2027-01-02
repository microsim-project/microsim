//! The fuses: settings that a programmer writes and the chip reads as it
//! starts. A fuse bit is programmed when it is 0.
//!
//! The fuses choose the system clock from the internal oscillators and what
//! the board gives: a crystal on XTAL1 and XTAL2, or a clock on XTAL1, and
//! with SUT how long the chip stays in reset after power-on and after an
//! external reset. They also choose where the chip starts, BOOTRST and
//! BOOTSZ, on a chip with a boot loader section, and on a chip whose RESET is a
//! port pin, whether it is the RESET pin, RSTDISBL. On a chip with an HWB pin,
//! HWBE lets that pin choose the boot loader as an external reset ends. WDTON
//! keeps the watchdog on, and BODLEVEL selects the level of the brown-out
//! detector. A fuse whose effect is not modelled is refused unless it is
//! unprogrammed. Fuses that matter only to a programmer are taken as they are:
//! SPIEN and EESAVE. A chip with a fuse that is none of these is not built.
//!
//! An ELF file may carry fuses, lock bits and the signature of the chip it
//! was built for, in sections that a programmer writes or checks. The chip
//! takes its fuses from its [`Config`](crate::chip::Config), so the ELF
//! file's have to be the same. Its signature has to be the chip's. Its lock
//! bits are taken where they concern only a programmer, or where
//! self-programming, which the boot lock bits restrict, is modelled. The chip
//! keeps them for software to read.

use microsim_core::chip::oscillator::{CrystalCircuit, Pins, crystal_circuit};
use microsim_core::sim::net::Nets;
use microsim_core::sim::{Rate, Time};
use microsim_core::units::Capacitance;
use microsim_core::{Finding, PeripheralFault};
use microsim_loader::LoadError;

use crate::device::{Device, Model, SELFPROGEN};
use crate::eeprom::ELF_ADDRESS;
use crate::reset::Delay;
use crate::{adc, clkcr, fast_pll};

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
    /// Modelled, and every chip has to have it but one with CLKMSR.
    Clock,
    /// Modelled where a chip has it.
    Optional,
    /// Not modelled: the fuse is refused when programmed. The text says
    /// what it does.
    Unmodelled(&'static str),
    /// Nothing the models do: the fuse concerns a programmer.
    Inert,
}

/// The fuses the models know, with the widths in bits that chips have them in.
/// CKSEL and BODLEVEL have two bits on the ATtiny13A (DS40002307A tables 17-3
/// and 17-4), and SUT has one on the ATtiny441 and 841 (doc8495H table 23-5)
/// and on the ATtiny1634 (doc8303H table 22-5).
pub(crate) const KNOWN: [(&str, &[u8], Effect); 20] = [
    ("CKSEL", &[2, 4], Effect::Clock),
    ("SUT", &[1, 2], Effect::Clock),
    ("CKDIV8", &[1], Effect::Clock),
    ("BOOTRST", &[1], Effect::Optional),
    ("BOOTSZ", &[2], Effect::Optional),
    ("RSTDISBL", &[1], Effect::Optional),
    ("CKOUT", &[1], Effect::Unmodelled("the clock output on CLKO")),
    ("WDTON", &[1], Effect::Optional),
    ("DWEN", &[1], Effect::Unmodelled("debugWIRE")),
    ("SELFPRGEN", &[1], Effect::Optional),
    // The ATtiny102's. What it enables faults, whatever it is.
    (SELFPROGEN, &[1], Effect::Optional),
    ("JTAGEN", &[1], Effect::Optional),
    ("OCDEN", &[1], Effect::Unmodelled("on-chip debugging")),
    ("HWBE", &[1], Effect::Optional),
    ("SPIEN", &[1], Effect::Inert),
    ("EESAVE", &[1], Effect::Inert),
    ("BODLEVEL", &[2, 3], Effect::Optional),
    ("BODACT", &[2], Effect::Optional),
    ("BODPD", &[2], Effect::Optional),
    ("ULPOSCSEL", &[3], Effect::Optional),
];

/// Where a fuse is: the index of its byte, and its field.
pub(crate) fn find<'a>(device: &'a Device, name: &str) -> Option<(usize, &'a FuseField)> {
    device.fuses.iter().enumerate().find_map(|(index, byte)| {
        byte.fields.iter().find(|field| field.name == name).map(|field| (index, field))
    })
}

/// Where what `name` sets is: a fuse, as [`find`] has it, or all the bits of
/// the fuse byte of that name, such as `"LOW"`.
pub(crate) fn place(device: &Device, name: &str) -> Option<(usize, FuseField)> {
    let byte = device.fuses.iter().position(|byte| byte.name == name);
    let whole = |index| (index, FuseField { name: name.to_owned(), bit: 0, width: 8 });
    byte.map(whole).or_else(|| find(device, name).map(|(index, field)| (index, field.clone())))
}

/// The value of the fuse `name` in the fuse bytes `bytes`. The device has
/// it: the planner checks for the fuses [`KNOWN`] has as needed.
pub(crate) fn value(device: &Device, bytes: &[u8], name: &str) -> u8 {
    let (index, field) = find(device, name).expect("the device has the fuses the models need");
    (bytes[index] & field.mask()) >> field.bit
}

/// CKSEL, and what CLKMSR selects as the chip starts on one that has that in
/// its place: 0, DS40002060A section 7.5.1.
pub(crate) fn cksel(device: &Device, bytes: &[u8]) -> u8 {
    if device.clocks.has_clkmsr { 0 } else { value(device, bytes, "CKSEL") }
}

/// SUT, or 0 on a chip without it.
pub(crate) fn sut(device: &Device, bytes: &[u8]) -> u8 {
    if device.clocks.has_clkmsr { 0 } else { value(device, bytes, "SUT") }
}

/// The fuse `name` with `value`, as the datasheets write them, such as `"CKSEL
/// = 0010"`.
pub(crate) fn setting(device: &Device, name: &str, value: u8) -> String {
    let width = find(device, name).map_or(0, |(_, field)| usize::from(field.width));
    format!("{name} = {value:0width$b}")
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
    /// The calibrated internal RC oscillator of a chip where it runs at 9.6
    /// MHz: DS40002307A section 6.2.2.
    Rc9600k,
    /// The same, divided by 2: "the only difference between 4.8 MHz and 9.6 MHz
    /// mode is an internal clock divider".
    Rc4800k,
    /// The calibrated internal RC oscillator at 4 MHz, on a chip where CKSEL
    /// selects that too: doc8246B section 6.2.3. The model has it at half the 8
    /// MHz, as the hardware loads the calibration for that.
    // TODO: measure on hardware how far off half it is.
    Rc4m,
    /// The PLL on the calibrated internal RC oscillator, divided by 4:
    /// doc2586Q section 6.2.2.
    Pll,
    /// The ATtiny15 compatibility mode, with the RC oscillator at 6.4 MHz:
    /// doc2586Q section 6.1.6.
    Attiny15,
    /// The 128 kHz internal oscillator.
    Rc128k,
    /// The ultra low power oscillator, which the watchdog has at 32 kHz, at the
    /// frequency that ULPOSCSEL selects: doc8495H section 6.2.3.
    Ulp,
    /// The low-frequency crystal oscillator, for a watch crystal.
    LowFrequencyCrystal,
    /// The low-frequency crystal oscillator of a chip whose SUT, and not
    /// CKSEL, selects the start-up time from power-down.
    LowFrequencyCrystalBySut,
    /// The full swing crystal oscillator.
    FullSwingCrystal,
    /// The low power crystal oscillator, for a range of frequencies by
    /// CKSEL3..1.
    LowPowerCrystal,
    /// The only crystal oscillator of a chip for more than a watch crystal,
    /// for a range of frequencies by CKSEL3..1.
    Crystal,
    Reserved,
}

/// The clock sources of a chip, which its CKSEL fuses select from, as its
/// description gives them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Clocks {
    /// What each value of CKSEL selects.
    pub sources: [Source; 16],
    /// The fastest clock that may be driven into XTAL1, and the fastest crystal
    /// for [`Source::Crystal`].
    pub external_max_hz: u64,
    /// The lowest and highest frequency of a crystal for the full swing
    /// crystal oscillator, if a value of CKSEL selects it.
    pub full_swing_crystal_hz: Option<(u64, u64)>,
    /// How many cycles of the low-frequency crystal oscillator the delay
    /// from reset takes, before tTOUT, if a value of CKSEL selects it.
    pub low_frequency_ck: Option<u64>,
    /// Those of the other sources, where SUT has two bits.
    pub reset_ck: u64,
    /// The typical frequency of the RC oscillator in hertz by OSCCAL, by rising
    /// values, or empty.
    pub rc_by_osccal: &'static [(u8, u64)],
    /// Whether SUT is a single bit, which selects a start-up time from
    /// power-down alone.
    pub has_short_sut: bool,
    /// Whether CLKMSR selects from `sources`, and no fuses do.
    pub has_clkmsr: bool,
}

impl Clocks {
    /// The nominal frequency of the RC oscillator, in hertz.
    pub fn rc_hz(&self) -> u64 {
        if self.sources.contains(&Source::Rc9600k) { FAST_RC_HZ } else { RC_HZ }
    }

    /// Whether a value of CKSEL selects a crystal oscillator.
    pub fn has_crystal(&self) -> bool {
        self.sources.iter().any(|source| {
            matches!(
                source,
                Source::LowFrequencyCrystal
                    | Source::LowFrequencyCrystalBySut
                    | Source::FullSwingCrystal
                    | Source::LowPowerCrystal
                    | Source::Crystal
            )
        })
    }

    /// Whether SUT, where it is a single bit, is not reserved for the clock
    /// source that `cksel` selects: doc8495H table 6-5 and doc8303H table 6-2.
    pub fn is_valid(&self, cksel: u8, sut: u8) -> bool {
        match self.sources[usize::from(cksel)] {
            Source::Reserved | Source::Attiny15 => false,
            Source::LowFrequencyCrystalBySut => true,
            Source::Crystal if cksel & 1 == 0 => true,
            _ => sut == 0,
        }
    }

    /// Whether a value of CKSEL selects the ULP oscillator.
    pub fn has_ulp(&self) -> bool {
        self.sources.contains(&Source::Ulp)
    }

    /// Whether a value of CKSEL selects the RC oscillator at 4 MHz.
    pub fn has_4_mhz(&self) -> bool {
        self.sources.contains(&Source::Rc4m)
    }

    /// Whether a value of CKSEL selects the RC oscillator at 6.4 MHz.
    pub fn has_attiny15(&self) -> bool {
        self.sources.contains(&Source::Attiny15)
    }
}

impl Source {
    /// The oscillator's pins, XTAL1 and XTAL2, that the source takes from their
    /// port, if they are port pins. DS40002061B section 14.3.1: "When used as a
    /// clock pin, the pin can not be used as an I/O pin." A crystal takes both,
    /// and an external clock XTAL1.
    pub fn pins(self) -> [bool; 2] {
        match self {
            Source::LowFrequencyCrystal
            | Source::LowFrequencyCrystalBySut
            | Source::FullSwingCrystal
            | Source::LowPowerCrystal
            | Source::Crystal => [true, true],
            Source::External => [true, false],
            Source::Rc
            | Source::Rc9600k
            | Source::Rc4800k
            | Source::Rc4m
            | Source::Pll
            | Source::Attiny15
            | Source::Rc128k
            | Source::Ulp
            | Source::Reserved => [false, false],
        }
    }

    /// The source a description names, such as `"low_power_crystal"`.
    pub(crate) fn named(name: &str) -> Option<Source> {
        Some(match name {
            "external" => Source::External,
            "rc" => Source::Rc,
            "rc_9600k" => Source::Rc9600k,
            "rc_4800k" => Source::Rc4800k,
            "rc_4m" => Source::Rc4m,
            "pll" => Source::Pll,
            "attiny15" => Source::Attiny15,
            "rc_128k" => Source::Rc128k,
            "ulp" => Source::Ulp,
            "low_frequency_crystal" => Source::LowFrequencyCrystal,
            "low_frequency_crystal_by_sut" => Source::LowFrequencyCrystalBySut,
            "full_swing_crystal" => Source::FullSwingCrystal,
            "low_power_crystal" => Source::LowPowerCrystal,
            "crystal" => Source::Crystal,
            "reserved" => Source::Reserved,
            _ => return None,
        })
    }
}

/// The clock source that the fuses select.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Selected {
    /// An oscillator on the chip, of this frequency.
    Internal(Rate),
    /// The clock on XTAL1, of up to this frequency in hertz, which the board
    /// drives as the chip starts.
    External { max_hz: u64 },
    /// The crystal oscillator, which runs at the frequency of the crystal that
    /// is on the board as the chip starts.
    Crystal(CrystalOscillator),
}

/// A crystal oscillator, as the fuses set it up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct CrystalOscillator {
    /// What findings call it.
    name: &'static str,
    /// The lowest and highest frequency in hertz of a crystal for it.
    pub range: (u64, u64),
    /// The highest load capacitance of a crystal that the capacitance of the
    /// pins is enough for, if any is.
    internal_load: Option<Capacitance>,
    /// What the chip does on a board without a crystal.
    missing: &'static str,
    /// What a crystal is that is outside the range.
    refused: &'static str,
}

impl CrystalOscillator {
    /// The circuit of the crystal, or ceramic resonator, between `pins`, or a
    /// fault that names CKSEL if there is none, or not one for this oscillator.
    pub fn find(&self, nets: &Nets, pins: Pins) -> Result<CrystalCircuit, PeripheralFault> {
        let Some(circuit) = crystal_circuit(nets, pins)? else {
            return Err(PeripheralFault::Undefined { what: self.missing });
        };
        if !(self.range.0..=self.range.1).contains(&circuit.crystal.frequency.as_hz()) {
            let part = circuit.component;
            return Err(PeripheralFault::Circuit { part, what: self.refused });
        }
        Ok(circuit)
    }

    /// The findings over the load capacitors of `circuit`, which is between
    /// `pins`, as the oscillator starts at `time`.
    pub fn check_load(
        &self,
        circuit: &CrystalCircuit,
        pins: Pins,
        time: Time,
    ) -> impl Iterator<Item = Finding<()>> + use<> {
        let enough = |most| circuit.crystal.load.is_none_or(|load| load <= most);
        let needed = !self.internal_load.is_some_and(enough);
        circuit.missing_capacitors(pins, time, self.name).filter(move |_| needed)
    }
}

/// CL above which a crystal of the low-frequency crystal oscillator needs
/// capacitors on the board. DS40002061B section 9.5: "Crystals specifying load
/// capacitance (CL) higher than 6 pF, require external capacitors".
///
/// Other documents are less clear. DS40002211A section 10.6 has it "higher than
/// the ones given in the Table 10-7", which are 18 pF at XTAL1 and 8 pF at
/// XTAL2, 5.5 pF in series. Atmel-7766J section 6.4 gives the pins no
/// capacitance, and the figure it refers to has capacitors.
// TODO: decide whether the ATmega32U4 needs the capacitors whatever the
// crystal.
const INTERNAL_LOAD: Capacitance = Capacitance::from_pf(6);

/// CL above which a crystal of [`Source::LowFrequencyCrystalBySut`] needs
/// capacitors on the board: the pins' own, in series. DS40002269A table 6-8:
/// 16 pF at XTAL1 and 6 pF at XTAL2.
const INTERNAL_LOAD_BY_SUT: Capacitance = Capacitance::from_af(16_000_000 * 6 / (16 + 6));

/// The system clock that the chip runs from as it starts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SystemClock {
    /// The frequency of the clock source, before the prescaler.
    pub source: Rate,
    /// The prescaler's CLKPS bits after reset: a division by 2 to the
    /// power of this.
    pub clkps: u8,
}

impl SystemClock {
    pub fn rate(&self) -> Rate {
        self.source.derived(self.source.nominal_hz >> self.clkps)
    }
}

/// The nominal frequency of the calibrated internal RC oscillator, DS40002061B
/// section 9.6: "approximate 8.0MHz". How far a chip's is off it is the
/// parameter fRC of its description.
pub const RC_HZ: u64 = 8_000_000;

/// That of a chip that has it at 9.6 MHz, DS40002307A section 6.2.2.
pub const FAST_RC_HZ: u64 = 9_600_000;

/// The frequency the low-frequency crystal oscillator is made for,
/// DS40002061B section 9.5.
pub const WATCH_CRYSTAL_HZ: u64 = 32_768;

/// The frequency of the ultra low power oscillator as ULPOSCSEL in `bytes`
/// selects it, where the chip has the fuse and its value is not reserved:
/// doc8495H table 6-2. The watchdog oscillator is the same one at 32 kHz, of
/// which the chip has `watchdog_hz`, and the model has the other frequencies
/// off by the same factor. A chip with the oscillator and without the fuse has
/// it at 32 kHz (doc8371A section 6.2.3).
pub(crate) fn ulp(device: &Device, bytes: &[u8], watchdog_hz: u64) -> Option<Rate> {
    let nominal = Rate { hz: watchdog_hz, nominal_hz: ULP_HZ };
    if find(device, "ULPOSCSEL").is_none() {
        return device.clocks.has_ulp().then_some(nominal);
    }
    let doublings = match value(device, bytes, "ULPOSCSEL") {
        0b111 => 0,
        0b110 => 1,
        0b101 => 2,
        0b100 => 3,
        0b011 => 4,
        _ => return None,
    };
    Some(nominal.derived(ULP_HZ << doublings))
}

/// The nominal frequency of the ultra low power oscillator, doc8495H section
/// 6.2.3. Table 8-5 has 512 of its cycles as 16 ms.
pub const ULP_HZ: u64 = 32_000;

/// The clock source that `bytes` select, or why the chip would not run as the
/// fuses ask. Whether the board has the crystal or the external clock shows as
/// the chip starts.
///
/// The internal RC oscillator runs at `rc`. The 128 kHz internal oscillator is
/// the watchdog's, which runs at `watchdog_hz`: DS40002061B figure 9-1 has the
/// watchdog oscillator feed the clock multiplexer. DS40002211A figure 10-1 does
/// not, but shows no other oscillator for the ATmega2560's 128 kHz source.
pub(crate) fn clock_source(
    device: &Device,
    bytes: &[u8],
    rc: Rate,
    watchdog_hz: u64,
) -> Result<Selected, String> {
    unmodelled(device, bytes)?;
    let cksel = cksel(device, bytes);
    Ok(match device.clocks.sources[usize::from(cksel)] {
        Source::External => Selected::External { max_hz: device.clocks.external_max_hz },
        Source::Reserved => {
            return Err(format!("{} is reserved", setting(device, "CKSEL", cksel)));
        }
        Source::Rc | Source::Rc9600k => Selected::Internal(rc),
        Source::Rc4800k => Selected::Internal(rc.derived(FAST_RC_HZ / 2)),
        Source::Rc4m => Selected::Internal(rc.derived(RC_HZ / 2)),
        Source::Pll => Selected::Internal(rc.derived(fast_pll::SYSTEM_HZ)),
        Source::Attiny15 => {
            return Err(format!(
                "CKSEL = {cksel:04b} selects the ATtiny15 compatibility mode, which is not modelled"
            ));
        }
        Source::Rc128k => Selected::Internal(watchdog_hz.into()),
        Source::Ulp => match ulp(device, bytes, watchdog_hz) {
            Some(rate) => Selected::Internal(rate),
            None => {
                let ulposcsel = value(device, bytes, "ULPOSCSEL");
                return Err(format!("{} is reserved", setting(device, "ULPOSCSEL", ulposcsel)));
            }
        },
        Source::LowFrequencyCrystal if device.errata.watch_crystal => {
            return Err(format!(
                "{} selects the low-frequency crystal oscillator, which does not work as system \
                 clock in silicon revision {}",
                setting(device, "CKSEL", cksel),
                device.revision.as_deref().unwrap_or_default()
            ));
        }
        source @ (Source::LowFrequencyCrystal
        | Source::LowFrequencyCrystalBySut
        | Source::FullSwingCrystal
        | Source::LowPowerCrystal
        | Source::Crystal) => {
            let oscillator = crystal_oscillator(&device.clocks, cksel);
            Selected::Crystal(
                oscillator.unwrap_or_else(|| unreachable!("{source:?} has a crystal")),
            )
        }
    })
}

/// The crystal oscillator that `cksel` selects from `clocks`, if it does one.
pub(crate) fn crystal_oscillator(clocks: &Clocks, cksel: u8) -> Option<CrystalOscillator> {
    Some(match clocks.sources[usize::from(cksel)] {
        Source::LowFrequencyCrystal => low_frequency_crystal(INTERNAL_LOAD),
        Source::LowFrequencyCrystalBySut => low_frequency_crystal(INTERNAL_LOAD_BY_SUT),
        Source::FullSwingCrystal => CrystalOscillator {
            name: "the full swing crystal oscillator",
            range: clocks.full_swing_crystal_hz.expect("the planner checks it"),
            internal_load: None,
            missing: "running from the full swing crystal oscillator (CKSEL) without a crystal on \
                      XTAL1 and XTAL2",
            refused: "a crystal outside the range of the full swing crystal oscillator (CKSEL)",
        },
        Source::LowPowerCrystal => low_power_crystal(cksel),
        Source::Crystal => CrystalOscillator {
            name: "the crystal oscillator",
            range: crystal_range(cksel, clocks.external_max_hz),
            internal_load: None,
            missing: "running from the crystal oscillator (CKSEL) without a crystal on XTAL1 and \
                      XTAL2",
            refused: "a crystal outside the range of the crystal oscillator (CKSEL)",
        },
        _ => return None,
    })
}

/// The prescaler's CLKPS bits after reset, DS40002061B section 9.12.2: 0011
/// with CKDIV8 programmed, and 0000 without. A chip without the fuse has 0011
/// (DS40002060A section 7.5.3).
pub(crate) fn initial_clkps(device: &Device, bytes: &[u8]) -> u8 {
    let divided = device.clocks.has_clkmsr || programmed(device, bytes, "CKDIV8");
    if divided { 0b0011 } else { 0 }
}

/// The low-frequency crystal oscillator, whose pins have the capacitance for a
/// crystal of up to `internal_load`.
fn low_frequency_crystal(internal_load: Capacitance) -> CrystalOscillator {
    CrystalOscillator {
        name: "the low-frequency crystal oscillator",
        range: (WATCH_CRYSTAL_HZ, WATCH_CRYSTAL_HZ),
        internal_load: Some(internal_load),
        missing: "running from the low-frequency crystal oscillator (CKSEL) without a crystal on \
                  XTAL1 and XTAL2",
        refused: "a crystal other than the 32.768 kHz one of the low-frequency crystal oscillator \
                  (CKSEL)",
    }
}

/// The low power crystal oscillator, as `cksel` selects it.
fn low_power_crystal(cksel: u8) -> CrystalOscillator {
    CrystalOscillator {
        name: LOW_POWER_CRYSTAL,
        range: low_power_crystal_range(cksel),
        internal_load: None,
        missing: "running from the low power crystal oscillator (CKSEL) without a crystal on XTAL1 \
                  and XTAL2",
        refused: "a crystal outside the range of the low power crystal oscillator (CKSEL)",
    }
}

/// What findings call the low power crystal oscillator.
pub(crate) const LOW_POWER_CRYSTAL: &str = "the low power crystal oscillator";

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

/// The lowest and highest frequency in hertz of a crystal for
/// [`Source::Crystal`], as CKSEL3..1 select them: DS40002269A table 6-9. It
/// gives the highest range, 111, no end, which is the fastest clock of the
/// chip, `max_hz`.
fn crystal_range(cksel: u8, max_hz: u64) -> (u64, u64) {
    match cksel >> 1 {
        0b111 => (8_000_000, max_hz),
        _ => low_power_crystal_range(cksel),
    }
}

/// The nominal frequency of the watchdog oscillator that times tTOUT.
pub(crate) const WATCHDOG_HZ: u64 = 128_000;

/// tTOUT, DS40002061B table 9-2: none, 512 or 8K cycles of the watchdog
/// oscillator.
const NO_TIME_OUT: u64 = 0;
const SHORT_TIME_OUT: u64 = 512;
const LONG_TIME_OUT: u64 = 8 * 1024;

/// Those of the ATtiny828, whose watchdog oscillator is the 32 kHz one: 4 ms
/// and 64 ms are 128 and 2048 cycles of it (doc8371A tables 7 and 28).
const SHORT_TIME_OUT_ULP: u64 = 128;
const LONG_TIME_OUT_ULP: u64 = 2048;

/// The cycles of the clock and of the 32 kHz oscillator in the start-up time of
/// a chip whose watchdog oscillator that is. Doc8371A table 7, by SUT for every
/// source, and note 5: "At least 4ms when reset is disabled", for the internal
/// oscillators.
fn ulp_start_up(device: &Device, bytes: &[u8], cksel: u8, sut: u8) -> (u64, u64) {
    let internal = device.clocks.sources[usize::from(cksel)] != Source::External;
    let time_out = match sut {
        0b00 if internal && programmed(device, bytes, "RSTDISBL") => SHORT_TIME_OUT_ULP,
        0b00 => NO_TIME_OUT,
        0b01 => SHORT_TIME_OUT_ULP,
        _ => LONG_TIME_OUT_ULP,
    };
    (20, time_out)
}

/// The cycles of the RC oscillator and of the watchdog oscillator in the
/// start-up time of a chip with CLKMSR. DS40002060A table 7-1: 64 ms, 6 cycles
/// of the oscillator, and 21 of the system clock, which divides it by 8.
///
/// Doc8235F table 6-1 has the same, and in its note 2: "When the Brown-out
/// Detection is enabled, the reset start-up time is 128 ms after powering up
/// the device." Table 20-4 has both times as the "Time-out after reset",
/// whichever reset it is. Doc8263B has the note, and in its table 20-4 one
/// time-out of typically 64 ms.
// TODO: measure on hardware whether an external reset takes as long.
fn clkmsr_start_up(device: &Device, bytes: &[u8]) -> (u64, u64) {
    let detects = find(device, "BODLEVEL")
        .is_some_and(|(index, field)| bytes[index] & field.mask() != field.mask());
    let time_out = if detects { 2 * LONG_TIME_OUT } else { LONG_TIME_OUT };
    (6 + (21 << initial_clkps(device, bytes)), time_out)
}

/// The start-up time after a reset that `bytes` select, for a clock source
/// of `source_hz` and a watchdog oscillator of `watchdog_hz`, or why SUT does
/// not select one.
pub(crate) fn delay(
    device: &Device,
    bytes: &[u8],
    source_hz: u64,
    watchdog_hz: u64,
) -> Result<Delay, String> {
    if device.clocks.has_clkmsr {
        let (ck, time_out) = clkmsr_start_up(device, bytes);
        return Ok(Delay { ck, source_hz, time_out, watchdog_hz });
    }
    let (cksel, sut) = (cksel(device, bytes), sut(device, bytes));
    let selected = setting(device, "CKSEL", cksel);
    let reserved = || format!("{} is reserved for {selected}", setting(device, "SUT", sut));
    if device.clocks.has_short_sut {
        if !device.clocks.is_valid(cksel, sut) {
            return Err(reserved());
        }
        let has_clksr = device.models.iter().any(|planned| {
            matches!(planned.model, Model::System { clkcr: Some(clkcr::Kind::Clksr), .. })
        });
        let ck = match device.clocks.sources[usize::from(cksel)] {
            // Doc8495H table 6-5 has the same for every source: 14 CK and 16
            // ms. Table 25-5 gives tTOUT typically as 64 ms at 3 V instead.
            // TODO: measure tTOUT on hardware.
            _ if !has_clksr => 14,
            // Doc8303H table 6-2, with 16 ms too.
            Source::Crystal => match start_up(&device.clocks, cksel, sut).ck {
                258 => 274,
                ck => ck,
            },
            Source::Rc => 20,
            _ => 22,
        };
        return Ok(Delay { ck, source_hz, time_out: SHORT_TIME_OUT, watchdog_hz });
    }
    if device.clocks.has_ulp() {
        let (ck, time_out) = ulp_start_up(device, bytes, cksel, sut);
        return Ok(Delay { ck, source_hz, time_out, watchdog_hz });
    }
    let by_sut = |ck| match sut {
        0b00 => Ok((ck, NO_TIME_OUT)),
        0b01 => Ok((ck, SHORT_TIME_OUT)),
        0b10 => Ok((ck, LONG_TIME_OUT)),
        _ => Err(reserved()),
    };
    let source = device.clocks.sources[usize::from(cksel)];
    let (ck, time_out) = match source {
        // DS40002061B tables 9-16, 9-12 and 9-14, Atmel-7766J tables 6-9 and
        // 6-8, and DS40002211A tables 10-14, 10-10 and 10-12: the external
        // clock and the internal oscillators. DS40002307A tables 6-3, 6-5 and
        // 6-6 have the same. DS80000855C section 3.1 has the ATmega328P take 19
        // CK in place of the 14 CK of DS40002061B, with every source.
        Source::External
        | Source::Rc
        | Source::Rc9600k
        | Source::Rc4800k
        | Source::Rc4m
        | Source::Ulp
        | Source::Rc128k => by_sut(device.clocks.reset_ck)?,
        // Doc2586Q table 6-5, by SUT only from power-down.
        Source::Pll => (0, SHORT_TIME_OUT),
        // DS40002061B table 9-9, Atmel-7766J table 6-6 and DS40002211A table
        // 10-8: the low-frequency crystal oscillator.
        Source::LowFrequencyCrystal => {
            by_sut(device.clocks.low_frequency_ck.expect("the planner checks it"))?
        }
        // DS40002269A table 6-7, whose delays have no cycles of the clock.
        Source::LowFrequencyCrystalBySut => match sut {
            0b00 => (0, SHORT_TIME_OUT),
            0b01 | 0b10 => (0, LONG_TIME_OUT),
            _ => return Err(reserved()),
        },
        // DS40002061B tables 9-4 and 9-6, Atmel-7766J table 6-4, DS40002211A
        // tables 10-4 and 10-6 and DS40002269A table 6-10, by CKSEL0 and SUT:
        // the crystal oscillators.
        Source::FullSwingCrystal | Source::LowPowerCrystal | Source::Crystal => {
            let time_out = match (cksel & 1, sut) {
                (0, 0b10) | (1, 0b01) => NO_TIME_OUT,
                (0, 0b00 | 0b11) | (1, 0b10) => SHORT_TIME_OUT,
                _ => LONG_TIME_OUT,
            };
            (device.clocks.reset_ck, time_out)
        }
        Source::Attiny15 | Source::Reserved => {
            return Err(format!("{selected} runs no chip"));
        }
    };
    // DS40002061B tables 9-12 and 9-14, note 1, and DS40002269A tables 6-5 and
    // 6-6: "If the RSTDISBL fuse is
    // programmed, this start-up time will be increased to 14CK + 4.1ms". A
    // longer one stays: it is not increased by shortening it.
    let internal = matches!(
        source,
        Source::Rc | Source::Rc9600k | Source::Rc4800k | Source::Rc4m | Source::Rc128k
    );
    let without_reset = programmed(device, bytes, "RSTDISBL");
    // DS40002167A table 4-9 has 4.1 ms more "if RSTDISBL fuse is set" for an
    // external clock. Tables 4-4, 4-5 and 4-7 have the settings without a time
    // "only available if RSTDISBL fuse is not set", and not what they are then.
    if without_reset && time_out == NO_TIME_OUT && device.has_adc(adc::Kind::Attiny167) {
        if source != Source::External {
            let sut = setting(device, "SUT", sut);
            return Err(format!("{sut} is not available with RSTDISBL programmed"));
        }
        return Ok(Delay { ck, source_hz, time_out: SHORT_TIME_OUT, watchdog_hz });
    }
    let time_out = if internal && without_reset { time_out.max(SHORT_TIME_OUT) } else { time_out };
    Ok(Delay { ck, source_hz, time_out, watchdog_hz })
}

/// The start-up time from power-down and power-save mode, which passes
/// after the chip wakes and before the CPU runs, and the clock source it is
/// for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct StartUp {
    /// Cycles of the clock source.
    pub ck: u64,
    /// Cycles of the watchdog oscillator after them.
    pub time_out: u64,
    /// Whether the source is an external crystal or resonator, with which
    /// the standby modes may be used.
    pub crystal: bool,
}

/// The start-up time that `cksel` and `sut` select, which are not reserved.
pub(crate) fn start_up(clocks: &Clocks, cksel: u8, sut: u8) -> StartUp {
    // The two bits that have the same start-up time from power-down where SUT
    // has two: doc8495H table 6-5 and doc8303H table 6-2.
    let sut = match (clocks.has_short_sut, clocks.sources[usize::from(cksel)], sut) {
        (false, ..) => sut,
        (true, Source::LowFrequencyCrystalBySut | Source::Crystal, 1) => 0b10,
        (true, Source::Crystal, _) if cksel & 1 != 0 => 0b10,
        (true, ..) => 0b00,
    };
    match clocks.sources[usize::from(cksel)] {
        // DS40002061B tables 9-16, 9-12 and 9-14, Atmel-7766J tables 6-9 and
        // 6-8, DS40002211A tables 10-14, 10-10 and 10-12, and Atmel-7799E
        // tables 8-8 and 8-7. DS40002307A tables 6-3, 6-5 and 6-6.
        Source::External
        | Source::Rc
        | Source::Rc9600k
        | Source::Rc4800k
        | Source::Rc4m
        | Source::Ulp
        | Source::Rc128k => StartUp { ck: 6, time_out: 0, crystal: false },
        // Doc2586Q table 6-5.
        Source::Pll => StartUp {
            ck: 14 + if sut & 1 == 0 { 1024 } else { 16 * 1024 },
            time_out: if sut & 2 == 0 { SHORT_TIME_OUT } else { LONG_TIME_OUT },
            crystal: false,
        },
        // DS40002061B table 9-10, Atmel-7766J table 6-6 and DS40002211A table
        // 10-8.
        Source::LowFrequencyCrystal => StartUp {
            ck: if cksel & 1 == 0 { 1024 } else { 32 * 1024 },
            time_out: 0,
            crystal: true,
        },
        // DS40002269A table 6-7.
        Source::LowFrequencyCrystalBySut => {
            StartUp { ck: if sut == 0b10 { 32 * 1024 } else { 1024 }, time_out: 0, crystal: true }
        }
        // DS40002061B tables 9-4 and 9-6, Atmel-7766J table 6-4, DS40002211A
        // tables 10-4 and 10-6, Atmel-7799E table 8-4 and DS40002269A table
        // 6-10.
        Source::FullSwingCrystal | Source::LowPowerCrystal | Source::Crystal => {
            let ck = match (cksel & 1, sut) {
                (0, 0b00 | 0b01) => 258,
                (0, _) | (1, 0b00) => 1024,
                _ => 16 * 1024,
            };
            StartUp { ck, time_out: 0, crystal: true }
        }
        Source::Attiny15 | Source::Reserved => unreachable!("a reserved clock source runs no chip"),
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
/// Unprogrammed, it is address 0, as on a chip without a boot section.
pub(crate) fn reset_vector(device: &Device, bytes: &[u8]) -> u32 {
    if programmed(device, bytes, "BOOTRST") { boot_reset(device, bytes) } else { 0 }
}

/// The word address of the boot loader reset: the start of the boot section,
/// whose size BOOTSZ selects (DS40002061B table 27-13, Atmel-7766J table 27-8).
/// On a chip without a boot section it is 0: self-programming works from all of
/// its flash (DS40002269A chapter 18).
pub(crate) fn boot_reset(device: &Device, bytes: &[u8]) -> u32 {
    if device.boot_words.is_empty() {
        return 0;
    }
    let bootsz = value(device, bytes, "BOOTSZ");
    device.flash_words - device.boot_words[usize::from(bootsz)]
}

/// Check the fuse bytes `data` of an ELF file, from the fuse byte `offset`,
/// against the bytes `bytes` the chip was built with.
pub(crate) fn fuses_check(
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
/// LPM, SPM and interrupts, tables 27-2 and 27-3, which is modelled only with
/// self-programming.
pub(crate) fn locks_check(device: &Device, offset: u32, data: &[u8]) -> Result<(), LoadError> {
    let start = offset as usize;
    let Some(bytes) = device.locks.get(start..start + data.len()) else {
        return Err(LoadError::OutOfRange { addr: LOCK_ADDRESS + offset, len: data.len() });
    };
    if device.models.iter().any(|planned| matches!(planned.model, Model::Spm { .. })) {
        return Ok(());
    }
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

// Where avr-gcc links the sections of an ELF file that are not program memory,
// by the memory regions of avr-ld's linker scripts, such as `avr5.xn`. The
// EEPROM's is `eeprom::ELF_ADDRESS`.

/// Where avr-gcc links the `.fuse` section.
const FUSE_ADDRESS: u32 = 0x82_0000;
/// Where avr-gcc links the `.lock` section, and where the chip's memory has
/// the lock bits for self-programming to write.
pub(crate) const LOCK_ADDRESS: u32 = 0x83_0000;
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
