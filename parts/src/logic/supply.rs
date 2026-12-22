//! The supplies of the 74-series families, as Texas Instruments' datasheets
//! recommend them under "Recommended Operating Conditions".

use microsim_core::param::Limits;
use microsim_core::units::Voltage;

use crate::description::Supply;

/// A supply between VCC and GND, at `limits` in millivolts.
const fn supply(minimum: i64, typical: i64, maximum: i64) -> Supply {
    let range = Limits {
        minimum: Some(Voltage::from_mv(minimum)),
        typical: Some(Voltage::from_mv(typical)),
        maximum: Some(Voltage::from_mv(maximum)),
    };
    Supply { vcc: "VCC", gnd: "GND", range }
}

/// That of the 74HC family.
pub(super) const HC: Supply = supply(2_000, 5_000, 6_000);

/// That of the 74HCT family.
pub(super) const HCT: Supply = supply(4_500, 5_000, 5_500);

/// That of the 74LS family.
pub(super) const LS: Supply = supply(4_750, 5_000, 5_250);
