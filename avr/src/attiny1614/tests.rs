//! The ATtiny1614's parts, its description's checks and its blueprint.

use microsim_core::chip::Wiring;
use microsim_core::param::Param;
use microsim_core::part::Blueprint;
use microsim_core::sim::Sim;

use super::*;
use crate::attiny1614_family::{ATTINY1614, chip};
use crate::blueprint::blueprint;

fn blank() -> Box<dyn Blueprint> {
    blueprint(&chip(ATTINY1614).unwrap(), PART).unwrap()
}

/// DS40002204A section 38.1.
#[test]
fn both_ordering_codes_are_parts() {
    for name in ["ATtiny1614-SSN", "ATtiny1614-SSF"] {
        let device = part(name).unwrap();
        assert!(Standalone::new(Config::new(Box::leak(Box::new(device)))).is_ok(), "{name}");
    }
    assert!(part("ATtiny1614-MN").is_err());
}

/// What the models cannot do without is refused with the reason.
#[test]
fn a_description_that_does_not_fit_the_models_is_refused() {
    let refused = |from: &str, to: &str| {
        assert!(ATTINY1614.contains(from), "{from}");
        let chip = chip(&ATTINY1614.replacen(from, to, 1)).unwrap();
        Description::new(&chip, PART).unwrap_err().to_string()
    };
    let core = "instruction_set = \"AVRxt\"";
    assert!(refused(core, "instruction_set = \"AVRe+\"").contains("AVRxt core"));
    let flash = "flash = { start = 0x8000, size = 0x4000";
    assert!(refused(flash, "flash = { start = 0x8000, size = 0x3000").contains("power of two"));
    let sram = "sram = { start = 0x3800, size = 0x0800";
    assert!(refused(sram, "sram = { start = 0x3800, size = 0x4801").contains("overlap"));
}

/// A fuse byte and a fuse in it are refused together, as a board file does not
/// say which counts.
#[test]
fn a_blueprint_refuses_a_fuse_and_its_byte() {
    let mut chip = blank();
    chip.fuse("SUT", 0).unwrap();
    chip.fuse("RSTPINCFG", 2).unwrap();
    let error = chip.fuse("SYSCFG1", 0).unwrap_err().to_string();
    assert!(error.contains("SYSCFG1 and SUT"), "{error}");
    assert!(chip.fuse("LOW", 0).is_err());
}

#[test]
fn a_blueprint_builds_the_part() {
    let mut chip = blank();
    chip.revision("A").unwrap();
    chip.params(Param::Typical);
    chip.param("tWAKEUP", &Param::Typical, false).unwrap();
    assert_eq!((chip.memory("flash"), chip.memory("eeprom")), (Ok(0), Ok(0x81_0000)));
    assert!(chip.memory("sram").is_err());
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
    assert!(chip.build("U1", wiring, &[], &mut sim).is_ok());
}
