//! What the fuses of an ATtiny1627 select that those of the tinyAVR 1-series
//! do not. Section numbers are DS40002234B's.

use super::*;
use crate::{attiny1624, attiny1627};

fn selected(device: &'static Description, rstpincfg: u8) -> Result<Selected<'static>, String> {
    let mut bytes: Vec<u8> = device.fuses.iter().map(|fuse| fuse.shipped as u8).collect();
    let (index, field) = place(device, "RSTPINCFG").unwrap();
    bytes[index] = bytes[index] & !(field.mask() as u8) | rstpincfg << field.bit;
    Selected::of(device, &bytes)
}

/// Section 7.8.2.4: RSTPINCFG = 3 keeps the UPDI pin and has RESET on another,
/// PB4 by table 3-1.
#[test]
fn the_reset_pin_can_be_beside_the_updi_pin() {
    for (rstpincfg, role, reset) in [
        (0, Role::Io, None),
        (1, Role::Updi, None),
        (2, Role::Reset, Some("PA0")),
        (3, Role::Updi, Some("PB4")),
    ] {
        let selected = selected(attiny1627::device(), rstpincfg).unwrap();
        assert_eq!((selected.pin_0, selected.reset), (role, reset));
    }
}

/// Table 3-1: the package of the ATtiny1624 does not have PB4.
#[test]
fn a_package_without_the_other_reset_pin_refuses_it() {
    assert!(selected(attiny1624::device(), 3).is_err());
}
