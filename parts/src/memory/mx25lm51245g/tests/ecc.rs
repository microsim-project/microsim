//! The error correction, which a second program disables: section 12.

use super::*;

const STATUS: u32 = 0x800;

/// Section 12-1: a chunk is one of 16 bytes. Section 9-3: ECCFAVLD, "Double
/// programmed page detected" and the counter, and the address of the first.
#[test]
fn a_chunk_that_is_programmed_twice_is_recorded_when_read() {
    let mut rig = Rig::new();
    let address = 0x0312_3450;
    rig.program(address, &[1]);
    rig.program(address + 16, &[1]);
    assert_eq!(rig.read(address, 20).len(), 20);
    assert_eq!(rig.cr2_read(STATUS), Some(0));
    assert_eq!(rig.cr2_read(0xC00), None);
    rig.program(address + 15, &[1]);
    rig.program(address + 0x20, &[1]);
    rig.program(address + 0x20, &[1]);
    rig.read(address, 15);
    assert_eq!(rig.cr2_read(STATUS), Some(0b1100_0001));
    rig.read(address + 0x25, 1);
    assert_eq!(rig.cr2_read(STATUS), Some(0b1100_0010));
    let failed = [0xC00, 0xD00, 0xE00, 0xF00].map(|register| rig.cr2_read(register));
    assert_eq!(failed, [0x50, 0x34, 0x12, 0x03].map(Some));
}

/// Section 9-3, note 1: the counter "stops counting once reach maximum value
/// 15" and counts "if user reads the failure chunk multipe times". Note 5:
/// 00h clears it.
#[test]
fn the_failure_counter_stops_at_15() {
    let mut rig = Rig::new();
    rig.program(0, &[1]);
    rig.program(0, &[0]);
    for n in 1..=17 {
        rig.read(0, 1);
        assert_eq!(rig.cr2_read(STATUS), Some(0b1100_0000 | n.min(15)));
    }
    rig.cr2_write(STATUS, 0);
    assert_eq!(rig.cr2_read(STATUS), Some(0));
    let what = undefined(rig.try_cr2_write(STATUS, 1));
    assert_eq!(what, "a reserved value of a register of an MX25LM51245G");
}

/// Section 12-1: it is not "re-activated until the sector, containing the ECC
/// disabled chunk, is erased."
#[test]
fn an_erase_ends_the_double_program() {
    let mut rig = Rig::new();
    for address in [0, SECTOR as u32] {
        rig.program(address, &[1]);
        rig.program(address, &[0]);
    }
    rig.sector_erase(0);
    rig.read(0, 1);
    assert_eq!(rig.cr2_read(STATUS), Some(0));
    rig.read(SECTOR as u32, 1);
    assert_eq!(rig.cr2_read(STATUS), Some(0b1100_0001));
}

/// A program of all ones leaves a chunk as it is.
#[test]
fn ones_do_not_count_as_a_program() {
    let mut rig = Rig::new();
    rig.program(0, &[1]);
    rig.program(0, &[0xFF; 32]);
    rig.program(16, &[1]);
    rig.read(0, 17);
    assert_eq!(rig.cr2_read(STATUS), Some(0));
}

/// Section 12-2 and figure 117: ECS# is low "during the whole ECC chunk unit",
/// after tECSV. Section 9-3: not with ECS at 10 or 11, which are for errors of
/// bits alone.
#[test]
fn ecs_is_low_for_a_chunk_that_is_programmed_twice() {
    for (ecs, is_told) in [(0b00, true), (0b01, true), (0b10, false), (0b11, false)] {
        let mut rig = Rig::of(Mode::Str, &[]);
        rig.cr2_write(0x400, ecs);
        rig.program(16, &[1]);
        rig.program(16, &[0]);
        rig.read(0, 40);
        let net = rig.pins.ecs.unwrap();
        // Byte n follows the falling edge before it.
        let first = |n: usize| rig.edges[rig.sent - 1 + 2 * n] + Timing::MAX.clock_to_error;
        let ps = Time::from_ps(1);
        assert_eq!(rig.level_at(net, first(16) - ps), Level::High);
        let expected = if is_told { Level::Low } else { Level::High };
        assert_eq!(rig.level_at(net, first(16)), expected, "{ecs:02b}");
        assert_eq!(rig.level_at(net, first(32) - ps), expected, "{ecs:02b}");
        assert_eq!(rig.level_at(net, first(32)), Level::High);
        rig.read(16, 4);
        assert_eq!(rig.level_at(net, rig.sim.now()), Level::High, "released with CS#");
    }
}

/// Figure 117: ECS# follows the first bit of the chunk in the SPI mode too.
#[test]
fn ecs_falls_with_the_first_bit_of_a_chunk() {
    let mut rig = Rig::new();
    rig.program(0, &[1]);
    rig.program(0, &[0]);
    rig.read(0, 1);
    let net = rig.pins.ecs.unwrap();
    let first = rig.edges[rig.sent - 1] + Timing::MAX.clock_to_error;
    assert_eq!(rig.level_at(net, first - Time::from_ps(1)), Level::High);
    assert_eq!(rig.level_at(net, first), Level::Low);
}
