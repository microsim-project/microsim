//! The descriptions of the 24XX EEPROMs.
//!
//! The names are those of each data sheet's product identification system, of
//! the packages with the eight pins of table 2-1. A 24XX128 or 24XX256 in an
//! MSOP is not among them, as its A0 and A1 are not connected.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::Builder;
use microsim_core::sim::net::NetId;
use microsim_core::units::Voltage;

use super::{Pins, Size, Timing, add};
use crate::description::{Column, Contents, Description, Supply};

/// The pins, from table 2-1. Up to 16 Kbit, A0, A1 and A2 are "Not Connected".
const PINS: &[&str] = &["A0", "A1", "A2", "VSS", "SDA", "SCL", "WP", "VCC"];

/// What a part of `size` holds when it is new. Up to 16 Kbit, section 3.1 has
/// it shipped with FFh. The data sheets of the others do not say.
const fn contents(size: Size) -> Contents {
    let new = if size.two_address_bytes() { None } else { Some(0xff) };
    Contents { bytes: size.bytes(), new }
}

/// The data sheet of each size, in the order of [`Size`].
static DATA_SHEETS: [Document; 11] = [
    Document::new(
        "DS20001711",
        "P",
        "24AA01/24LC01B/24FC01 1-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA01-24LC01B-24FC01-1Kbit-I2C-Serial-EEPROM-DS20001711.pdf",
    ),
    Document::new(
        "DS20001709",
        "P",
        "24AA02/24LC02B/24FC02 2-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA02-24LC02B-24FC02-2Kbit-I2C-Serial-EEPROM-DS20001709.pdf",
    ),
    Document::new(
        "DS20001708",
        "R",
        "24AA04/24LC04B/24FC04 4-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA04-24LC04B-24FC04-4K-I2C-Serial-EEPROM-DS20001708.pdf",
    ),
    Document::new(
        "DS20001710",
        "Q",
        "24AA08/24LC08B/24FC08 8-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA08-24LC08B-24FC08-8K-I2C-Serial-EEPROM-DS20001710.pdf",
    ),
    Document::new(
        "DS20001703",
        "R",
        "24AA16/24LC16B/24FC16 16-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA16-24LC16B-24FC16-16Kbit-I2C-Serial-EEPROM-DS20001703.pdf",
    ),
    Document::new(
        "DS20001713",
        "P",
        "24AA32A/24LC32A 32-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA32A-24LC32A-32-Kbit-I2C-Serial-EEPROM-DS20001713.pdf",
    ),
    Document::new(
        "DS20001189",
        "V",
        "24AA64/24LC64/24FC64 64-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA64-24FC64-24LC64-64-Kbit-I2C-Serial-EEPROM-DS20001189.pdf",
    ),
    Document::new(
        "DS20001191",
        "V",
        "24AA128/24LC128/24FC128 128-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA128-24LC128-24FC128-128-Kbit-I2C-Serial-EEPROM-DS20001191.pdf",
    ),
    Document::new(
        "DS20001203",
        "W",
        "24AA256/24LC256/24FC256 256K I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/en/DeviceDoc/24AA256-24LC256-24FC256-Data-Sheet-20001203W.pdf",
    ),
    Document::new(
        "DS20001754",
        "R",
        "24AA512/24LC512/24FC512 512-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA512-24LC512-24FC512-512-Kbit-I2C-Serial-EEPROM-DS20001754.pdf",
    ),
    Document::new(
        "DS20001941",
        "M",
        "24AA1025/24LC1025/24FC1025 1024-Kbit I2C Serial EEPROM data sheet",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/MPD/ProductDocuments/DataSheets/24AA1025-24LC1025-24FC1025-1024-Kbit-I2C-Serial-EEPROM-20001941M.pdf",
    ),
];

/// The data sheet of the parts of `size`.
const fn documents(size: Size) -> &'static [Document] {
    std::slice::from_ref(&DATA_SHEETS[size as usize])
}

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
pub(super) fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        a0: pin("A0"),
        a1: pin("A1"),
        a2: pin("A2"),
        scl: pin("SCL"),
        sda: pin("SDA"),
        wp: pin("WP"),
    }
}

/// Add an EEPROM of `size` with the requirements of `timing`, and the times
/// that `parameters` has.
fn place(
    sim: &mut Builder,
    pin: &dyn Fn(&str) -> NetId,
    parameters: &Parameters,
    contents: &[u8],
    size: Size,
    timing: Timing,
) -> Option<Handle> {
    let timing = timing.with(parameters, sim);
    Some(Handle::new(add(sim, pinout(pin), size, timing, contents.to_vec())))
}

/// The ordering codes of a device in the industrial temperature range, and
/// with `I E` in the extended one too, each with its package.
macro_rules! names {
    ($device:literal, I, $($package:ident)+) => {
        &[$((concat!($device, "-I/", stringify!($package)), stringify!($package)),)+]
    };
    ($device:literal, E, $($package:ident)+) => {
        &[$((concat!($device, "-E/", stringify!($package)), stringify!($package)),)+]
    };
    ($device:literal, I E, $($package:ident)+) => {
        &[$(
            (concat!($device, "-I/", stringify!($package)), stringify!($package)),
            (concat!($device, "-E/", stringify!($package)), stringify!($package)),
        )+]
    };
}

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] =
    &[("TAA", "Delay from SCL low to SDA valid"), ("TWC", "Time of a write cycle")];

/// Describes a device, given its temperature ranges and packages, its size, its
/// lowest supply in millivolts, and its timing from each supply on.
macro_rules! eeprom {
    (
        $part:ident: $device:literal, $($grade:ident)+, [$($package:ident)+], $size:ident,
        $minimum:literal, [$($from:literal => $timing:ident),+]
    ) => {
        #[doc = concat!("Microchip's ", $device, ", of [`Size::", stringify!($size), "`].")]
        pub static $part: Description = Description {
            names: names!($device, $($grade)+, $($package)+),
            pins: PINS,
            supply: Some(Supply { gnd: "VSS", ..Supply::vcc_to_gnd_between($minimum, 5_500) }),
            outputs: &[Size::$size.output()],
            contents: Some(contents(Size::$size)),
            documents: documents(Size::$size),
            symbols: SYMBOLS,
            columns: &[$(Column {
                from: Voltage::from_mv($from),
                parameters: Table {
                    rows: &[
                        Row::at_most("TAA", Timing::$timing.bus.output_valid),
                        Row::at_most("TWC", Timing::$timing.write_cycle),
                    ],
                },
                add: |sim, pin, parameters, contents| {
                    place(sim, pin, parameters, contents, Size::$size, Timing::$timing)
                },
            }),+],
        };
    };
}

eeprom!(EEPROM_24AA01: "24AA01", I, [MC MS P SN MNY ST], Kbit1,
    1_700, [1_700 => VCC_1V7_UP_TO_16_KBIT, 2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24LC01B: "24LC01B", I E, [MC MS P SN MNY ST], Kbit1,
    2_500, [2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24FC01: "24FC01", I E, [MS P SN ST Q4B], Kbit1,
    1_700, [1_700 => FC_UP_TO_2_KBIT]);
eeprom!(EEPROM_24AA02: "24AA02", I, [MC MS P SN MNY ST], Kbit2,
    1_700, [1_700 => VCC_1V7_UP_TO_16_KBIT, 2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24LC02B: "24LC02B", I E, [MC MS P SN MNY ST], Kbit2,
    2_500, [2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24FC02: "24FC02", I E, [MS P SN ST Q4B], Kbit2,
    1_700, [1_700 => FC_UP_TO_2_KBIT]);
eeprom!(EEPROM_24AA04: "24AA04", I, [MC MS P SN MNY ST], Kbit4,
    1_700, [1_700 => VCC_1V7_UP_TO_16_KBIT, 2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24LC04B: "24LC04B", I E, [MC MS P SN MNY ST], Kbit4,
    2_500, [2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24FC04: "24FC04", I E, [MS P SN ST Q4B], Kbit4,
    1_700, [1_700 => FC_4_TO_16_KBIT]);
eeprom!(EEPROM_24AA08: "24AA08", I, [MC MS P SN MNY ST], Kbit8,
    1_700, [1_700 => VCC_1V7_UP_TO_16_KBIT, 2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24LC08B: "24LC08B", I E, [MC MS P SN MNY ST], Kbit8,
    2_500, [2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24FC08: "24FC08", I E, [MS P SN ST Q4B], Kbit8,
    1_700, [1_700 => FC_4_TO_16_KBIT]);
eeprom!(EEPROM_24AA16: "24AA16", I E, [MC MS P SN MNY ST], Kbit16,
    1_700, [1_700 => VCC_1V7_UP_TO_16_KBIT, 2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24LC16B: "24LC16B", I E, [MC MS P SN MNY ST], Kbit16,
    2_500, [2_500 => VCC_2V5_UP_TO_16_KBIT]);
eeprom!(EEPROM_24FC16: "24FC16", I E, [MS P SN ST Q4B], Kbit16,
    1_700, [1_700 => FC_4_TO_16_KBIT]);
eeprom!(EEPROM_24AA32A: "24AA32A", I, [MS P SN SM MNY ST], Kbit32,
    1_700, [1_700 => VCC_1V7, 2_500 => VCC_2V5]);
eeprom!(EEPROM_24LC32A: "24LC32A", I E, [MC MS P SN SM MNY ST], Kbit32,
    2_500, [2_500 => VCC_2V5]);
eeprom!(EEPROM_24AA64: "24AA64", I E, [MC MS P SN SM MNY ST], Kbit64,
    1_700, [1_700 => VCC_1V7, 2_500 => VCC_2V5]);
eeprom!(EEPROM_24LC64: "24LC64", I E, [MC MS P SN SM MNY ST], Kbit64,
    2_500, [2_500 => VCC_2V5]);
eeprom!(EEPROM_24FC64: "24FC64", I, [MC MF MS P SN SM MNY ST], Kbit64,
    1_700, [1_700 => FC_1V7, 2_500 => FC_2V5]);
eeprom!(EEPROM_24AA128: "24AA128", I E, [MF P SN SM MNY ST], Kbit128,
    1_700, [1_700 => VCC_1V7, 2_500 => VCC_2V5]);
eeprom!(EEPROM_24LC128: "24LC128", I E, [MF P SN SM MNY ST], Kbit128,
    2_500, [2_500 => VCC_2V5]);
eeprom!(EEPROM_24FC128: "24FC128", I E, [MF P SN SM MNY ST], Kbit128,
    1_700, [1_700 => FC_1V7, 2_500 => FC_2V5]);
eeprom!(EEPROM_24AA256: "24AA256", I E, [MF P SN SM MNY ST], Kbit256,
    1_700, [1_700 => VCC_1V7, 2_500 => VCC_2V5]);
eeprom!(EEPROM_24LC256: "24LC256", I E, [MF P SN SM MNY ST], Kbit256,
    2_500, [2_500 => VCC_2V5]);
eeprom!(EEPROM_24FC256: "24FC256", I, [MF P SN SM MNY ST], Kbit256,
    1_700, [1_700 => FC_1V7, 2_500 => FC_2V5]);
eeprom!(EEPROM_24AA512: "24AA512", I, [MF P SM SN ST], Kbit512,
    1_700, [1_700 => VCC_1V7, 2_500 => VCC_2V5]);
eeprom!(EEPROM_24LC512: "24LC512", I E, [MF P SM SN ST], Kbit512,
    2_500, [2_500 => VCC_2V5]);
eeprom!(EEPROM_24FC512: "24FC512", I E, [MF P SM SN ST Q4B], Kbit512,
    1_700, [1_700 => FC_1V7, 2_500 => FC_2V5]);
eeprom!(EEPROM_24AA1025: "24AA1025", I, [P SN SM], Kbit1024,
    1_700, [1_700 => VCC_1V7, 2_500 => VCC_2V5]);
eeprom!(EEPROM_24LC1025_I: "24LC1025", I, [P SN SM], Kbit1024,
    2_500, [2_500 => VCC_2V5]);
// Table 1-2 has the extended range as slow below 4.5 V as the 24AA1025 is
// below 2.5 V.
eeprom!(EEPROM_24LC1025_E: "24LC1025", E, [P SN SM], Kbit1024,
    2_500, [2_500 => VCC_1V7, 4_500 => VCC_2V5]);
eeprom!(EEPROM_24FC1025: "24FC1025", I, [P SN SM], Kbit1024,
    1_800, [1_800 => FC_1V7, 2_500 => FC_2V5]);
