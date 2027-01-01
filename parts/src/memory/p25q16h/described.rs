//! The description of the P25Q16H.

use microsim_core::param::{Row, Table};
use microsim_core::part::Handle;
use microsim_core::sim::Time;
use microsim_core::sim::net::NetId;
use microsim_core::units::Voltage;

use super::{Cycles, OUTPUT, Pins, SIZE, Timing, add_with_unique_id};
use crate::description::{Column, Contents, Description, Supply};

/// The delays of table 5-3, and the times of the writes of tables 5-3 and 5-4.
pub(super) const PARAMETERS: Table = Table {
    rows: &[
        Row::at_most("tCLQV", Timing::MAX.clock_to_output),
        Row::at_most("tSHQZ", Timing::MAX.disable),
        Row::delay("tW", Time::from_ms(8), Cycles::MAX.status),
        Row::delay("tPP", Time::from_ms(2), Cycles::MAX.program),
        Row::delay("tPE", Time::from_ms(8), Cycles::MAX.page_erase),
        Row::delay("tSE", Time::from_ms(8), Cycles::MAX.sector),
        Row::delay("tBE1", Time::from_ms(8), Cycles::MAX.half_block),
        Row::delay("tBE2", Time::from_ms(8), Cycles::MAX.block),
        Row::delay("tCE", Time::from_ms(8), Cycles::MAX.chip),
        // Section 10.41: "a factory-set read-only 128bit number that is unique
        // to each P25Qxx device".
        Row::identifier("UID", 16),
    ],
};

/// The nets of the chip's pins, by their names in the description.
pub(super) fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        cs: pin("CS"),
        sclk: pin("SCLK"),
        si: pin("SI"),
        so: pin("SO"),
        wp: pin("WP"),
        hold: pin("HOLD"),
    }
}

/// Puya's P25Q16H.
///
/// Its names are the product numbers of section 12.
pub static P25Q16H: Description = Description {
    names: &[
        ("P25Q16H-SSH-IT", "SS"),
        ("P25Q16H-SSH-IR", "SS"),
        ("P25Q16H-SUH-IT", "SU"),
        ("P25Q16H-SUH-IR", "SU"),
        ("P25Q16H-TSH-IT", "TS"),
        ("P25Q16H-TSH-IR", "TS"),
        ("P25Q16H-UXH-IR", "UX"),
        ("P25Q16H-UVH-IR", "UV"),
        ("P25Q16H-WXH-IR", "WX"),
    ],
    // Section 3.1. IO0 to IO3 are SI, SO, WP and HOLD.
    pins: &["CS", "SO", "WP", "GND", "SI", "SCLK", "HOLD", "VCC"],
    supply: Some(Supply::vcc_to_gnd_between(2_300, 3_600)),
    outputs: &[&OUTPUT],
    // "Initial Delivery State", section 5.5: "all bits are set to 1".
    contents: Some(Contents { bytes: SIZE, new: Some(0xFF) }),
    columns: &[Column {
        from: Voltage::from_mv(2_300),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, contents| {
            let timing = Timing::MAX.with(parameters, sim);
            let id = parameters.identifier("UID", sim);
            Some(Handle::new(add_with_unique_id(sim, pinout(pin), timing, contents, id)))
        },
    }],
};
