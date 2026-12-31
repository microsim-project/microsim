//! The MWU, which watches nothing. 4413_417 v1.11 section 6.13.

use crate::chip::{Bus, idle};

const REGIONEN: u32 = 0x4002_0510;
const REGIONENSET: u32 = 0x4002_0514;
const REGIONENCLR: u32 = 0x4002_0518;

/// Sections 6.13.1.17 to 6.13.1.19. Nordic's SoftDevice reads REGIONEN,
/// disables regions and then enables those that were.
#[test]
fn regions_that_are_disabled_can_be_disabled() {
    let mut mcu = idle();
    let before = mcu.get(REGIONEN);
    mcu.set(REGIONENCLR, u32::MAX);
    mcu.set(REGIONENSET, before);
    mcu.set(REGIONEN, before);
    assert_eq!([mcu.get(REGIONEN), mcu.get(REGIONENSET), mcu.get(REGIONENCLR)], [0; 3]);
}

#[test]
fn watching_a_region_is_a_fault() {
    for (register, name) in [(REGIONEN, "REGIONEN"), (REGIONENSET, "REGIONENSET")] {
        let text = idle().try_set(register, 1).unwrap_err().to_string();
        assert!(text.contains(&format!("MWU: {name} is not modelled")), "{text}");
    }
    let text = idle().try_set(0x4002_0600, 0x2000_0000).unwrap_err().to_string();
    assert!(text.contains("MWU: REGION0_START is not modelled"), "{text}");
}
