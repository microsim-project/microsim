//! The outputs of the 74-series families, as Texas Instruments' datasheets give
//! them under "Electrical Characteristics", over the temperature range of the
//! SN74 and CD74 parts.
//!
//! At 2 V, those of the 74HC family give VOL and VOH only at 20 µA, as another
//! CMOS input draws. That is no measure of the resistance: 0.1 V would allow
//! 5 kΩ. The values at 4.5 V stand there too. Those at 6 V are left out, as the
//! delays at 6 V are: there the part is a little stronger than its model.
//!
//! The 74LS family's datasheets give no maximum for the current of a pin, and
//! its VOH is not that of a resistance to VCC.

use crate::output::{Loaded, Output, Voltages};

/// A standard output of the 74HC family, at 4 mA. An SN74HCT04 has the same.
pub(super) const HC_STANDARD: Output = Output::new(&[Voltages::new(
    4_500,
    Loaded::volts(170, 330, 4_000),
    Loaded::volts(4_300, 3_840, 4_000),
)])
.at_most(25);

/// A bus driver of the 74HC family, at 6 mA.
pub(super) const HC_BUS: Output = Output::new(&[Voltages::new(
    4_500,
    Loaded::volts(170, 330, 6_000),
    Loaded::volts(4_300, 3_840, 6_000),
)])
.at_most(35);

/// A standard output of a CD74HC or CD74HCT part, whose datasheets give no
/// typical values.
pub(super) const CD74_STANDARD: Output =
    Output::new(&[Voltages::new(4_500, Loaded::limit(330, 4_000), Loaded::limit(3_840, 4_000))])
        .at_most(25);

/// An output of the 74LS family, at 8 mA.
pub(super) const LS_STANDARD: Output =
    Output::new(&[Voltages::low(4_750, Loaded::volts(350, 500, 8_000))]);

/// A bus driver of the 74LS family, at 24 mA.
pub(super) const LS_BUS: Output =
    Output::new(&[Voltages::low(4_750, Loaded::volts(350, 500, 24_000))]);
