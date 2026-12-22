//! The supplies of the 74-series families, as Texas Instruments' datasheets
//! recommend them under "Recommended Operating Conditions".

use crate::description::Supply;

/// That of the 74HC family.
pub(super) const HC: Supply = Supply::vcc_to_gnd(2_000, 5_000, 6_000);

/// That of the 74HCT family.
pub(super) const HCT: Supply = Supply::vcc_to_gnd(4_500, 5_000, 5_500);

/// That of the 74LS family.
pub(super) const LS: Supply = Supply::vcc_to_gnd(4_750, 5_000, 5_250);
