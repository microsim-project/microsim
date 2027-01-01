//! The descriptions of the W956D8MBYA and the W956A8MBYA.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::Time;
use microsim_core::sim::net::NetId;
use microsim_core::units::Voltage;

use super::{OUTPUT_1V8, OUTPUT_3V, Pins, Timing, add, add_low_voltage};
use crate::description::{Column, Description, Second, Supply, UNCONNECTED};

/// The balls of the package, section 3, row by row: A2 to A5, B1 to B5, and so
/// on to E5. VSSQ is on VSS. CK# is only for the differential clock.
const PINS: &[&str] = &[
    UNCONNECTED,
    "CS",
    "RESET",
    UNCONNECTED,
    UNCONNECTED,
    "CK",
    "VSS",
    "VCC",
    UNCONNECTED,
    "VSS",
    UNCONNECTED,
    "RWDS",
    "DQ2",
    UNCONNECTED,
    "VCCQ",
    "DQ1",
    "DQ0",
    "DQ3",
    "DQ4",
    "DQ7",
    "DQ6",
    "DQ5",
    "VCCQ",
    "VSS",
];

/// The supplies of section 11.3.1, from `min` to `max` millivolts.
const fn supply(min: i64, max: i64) -> Supply {
    let both = Supply::vcc_to_gnd_between(min, max);
    Supply { vcc: "VCC", gnd: "VSS", io: Some(Second { name: "VCCQ", range: both.range }), ..both }
}

/// The delays of table 21 up to those of `timing`.
const fn rows(timing: &Timing) -> [Row; 5] {
    let ns = Time::from_ns(1);
    [
        Row::at_most("tDSV", timing.select_to_strobe),
        Row::between("tCKDSR", ns, timing.clock_to_strobe_low),
        Row::between("tCKDS", ns, timing.clock_to_strobe),
        Row::at_most("tDSS", timing.strobe_to_data),
        Row::at_most("tDSZ", timing.disable),
    ]
}

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
pub(super) fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    let dq = ["DQ0", "DQ1", "DQ2", "DQ3", "DQ4", "DQ5", "DQ6", "DQ7"].map(pin);
    Pins { cs: pin("CS"), ck: pin("CK"), dq, rwds: pin("RWDS"), reset: pin("RESET") }
}

/// The documents of the parts.
const DOCUMENTS: &[Document] = &[Document::new(
    "W956x8MBYA",
    "A01-006",
    "W956D8MBYA/W956A8MBYA 64 Mbit HyperBus pSRAM (HyperRAM), datasheet",
    "https://www.winbond.com/resource-files/W956x8MBYA_64Mb_HyperBus_pSRAM_TFBGA24_datasheet_A01-006_20220729.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tDSV", "Delay from CS low to RWDS valid"),
    ("tCKDSR", "Delay from CK to RWDS low, after the command and the address of a read"),
    ("tCKDS", "Delay from CK to RWDS in a read"),
    ("tDSS", "Delay from RWDS to the data"),
    ("tDSZ", "Delay from CS high to the outputs released"),
];

/// Winbond's W956D8MBYA in a package, for 1.8 V.
pub static W956D8MBYA: Description = Description {
    names: &[("W956D8MBYA5I", "TFBGA24")],
    pins: PINS,
    supply: Some(supply(1_700, 2_000)),
    outputs: &[&OUTPUT_1V8],
    contents: None,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(1_700),
        parameters: Table { rows: &rows(&Timing::LOW_VOLTAGE) },
        add: |sim, pin, parameters: &Parameters, _| {
            let timing = Timing::LOW_VOLTAGE.with(parameters, sim);
            Some(Handle::new(add_low_voltage(sim, pinout(pin), timing)))
        },
    }],
};

/// Winbond's W956A8MBYA in a package, for 3 V.
pub static W956A8MBYA: Description = Description {
    names: &[("W956A8MBYA5I", "TFBGA24")],
    pins: PINS,
    supply: Some(supply(2_700, 3_600)),
    outputs: &[&OUTPUT_3V],
    contents: None,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(2_700),
        parameters: Table { rows: &rows(&Timing::STANDARD) },
        add: |sim, pin, parameters: &Parameters, _| {
            let timing = Timing::STANDARD.with(parameters, sim);
            Some(Handle::new(add(sim, pinout(pin), timing)))
        },
    }],
};
