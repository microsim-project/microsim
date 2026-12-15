use super::*;
use crate::asm::Asm;
use crate::atmega48;
use crate::atmega168p;
use crate::atmega328p::{self, PART};
use crate::mega::{Config, Standalone, Stop};
use crate::system::CLKPR;
use crate::testing::crystal;

fn shipped() -> Config {
    Config::new(atmega328p::device())
}

fn clock(config: Config) -> Result<u64, String> {
    config.system_clock().map(|clock| clock.hz())
}

/// DS40002061B section 9.2.1: "The device is shipped with internal RC
/// oscillator at 8.0MHz and with the fuse CKDIV8 programmed, resulting in
/// 1.0MHz system clock." Section 9.12.2: CLKPS then resets to 0011.
#[test]
fn a_shipped_chip_runs_from_the_internal_rc_oscillator_divided_by_8() {
    let clock = shipped().system_clock().unwrap();
    assert_eq!(clock, SystemClock { source_hz: 8_000_000, clkps: 0b0011 });
    assert_eq!(clock.hz(), 1_000_000);

    let mut mcu = Standalone::new(shipped());
    let program = |p: &mut Asm| {
        p.lds(16, CLKPR).halt();
    };
    mcu.mem.load_flash(0, &crate::testing::flash(program)).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 1_000_000);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[16], 0b0011);
}

/// DS40002061B section 9.12.2: with CKDIV8 unprogrammed, CLKPS resets to
/// 0000, a division by 1.
#[test]
fn ckdiv8_unprogrammed_leaves_the_clock_undivided() {
    let clock = shipped().unprogram("CKDIV8").system_clock().unwrap();
    assert_eq!(clock, SystemClock { source_hz: 8_000_000, clkps: 0 });

    let mut mcu = Standalone::new(shipped().unprogram("CKDIV8"));
    let program = |p: &mut Asm| {
        p.ldi(16, 0xFF).lds(16, CLKPR).halt();
    };
    mcu.mem.load_flash(0, &crate::testing::flash(program)).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[16], 0);
}

/// DS40002061B table 9-13: CKSEL = 0011 selects the 128 kHz internal
/// oscillator.
#[test]
fn cksel_0011_selects_the_128_khz_oscillator() {
    assert_eq!(clock(shipped().fuse("CKSEL", 0b0011).unprogram("CKDIV8")), Ok(128_000));
    assert_eq!(clock(shipped().fuse("CKSEL", 0b0011)), Ok(16_000));
}

/// DS40002061B table 9-15: CKSEL = 0000 selects a clock on XTAL1, of 0 to
/// 20 MHz.
#[test]
fn cksel_0000_selects_the_external_clock() {
    let external = || shipped().fuse("CKSEL", 0).unprogram("CKDIV8");
    assert_eq!(clock(external().external_clock(12_000_000)), Ok(12_000_000));
    assert_eq!(
        clock(external().crystal(12_000_000)),
        Err("CKSEL = 0000 selects an external clock, but there is none".into())
    );
    assert_eq!(
        clock(external().external_clock(24_000_000)),
        Err("an external clock of 24000000 Hz, past 20 MHz".into())
    );
}

/// DS40002061B table 9-1: CKSEL = 0001 is reserved.
#[test]
fn cksel_0001_is_reserved() {
    let config = shipped().fuse("CKSEL", 0b0001).crystal(16_000_000);
    assert_eq!(clock(config), Err("CKSEL = 0001 is reserved".into()));
}

/// DS40002061B table 9-3: CKSEL3..1 select the low power crystal
/// oscillator's frequency range.
#[test]
fn the_low_power_crystal_oscillator_takes_a_crystal_in_its_range() {
    let low_power =
        |cksel, hz| clock(shipped().fuse("CKSEL", cksel).unprogram("CKDIV8").crystal(hz));
    assert_eq!(low_power(0b1000, 455_000), Ok(455_000));
    assert_eq!(low_power(0b1011, 2_000_000), Ok(2_000_000));
    assert_eq!(low_power(0b1100, 4_000_000), Ok(4_000_000));
    assert_eq!(low_power(0b1111, 16_000_000), Ok(16_000_000));
    assert_eq!(low_power(0b1110, 8_000_000), Ok(8_000_000));
    assert_eq!(
        low_power(0b1101, 16_000_000),
        Err("CKSEL = 1101 selects the low power crystal oscillator for 3000000 to 8000000 Hz, \
             but the crystal is 16000000 Hz"
            .into())
    );
    assert_eq!(
        clock(shipped().fuse("CKSEL", 0b1111)),
        Err("CKSEL = 1111 selects the low power crystal oscillator, but there is no crystal".into())
    );
}

/// DS40002061B table 9-5: CKSEL = 0110 and 0111 select the full swing
/// crystal oscillator, for 0.4 to 20 MHz.
#[test]
fn the_full_swing_crystal_oscillator_takes_04_to_20_mhz() {
    let full_swing =
        |cksel, hz| clock(shipped().fuse("CKSEL", cksel).unprogram("CKDIV8").crystal(hz));
    assert_eq!(full_swing(0b0110, 400_000), Ok(400_000));
    assert_eq!(full_swing(0b0111, 20_000_000), Ok(20_000_000));
    assert!(full_swing(0b0111, 24_000_000).is_err());
    assert!(full_swing(0b0110, 32_768).is_err());
}

/// DS40002061B tables 9-1 and 9-10: CKSEL = 0100 and 0101 select the
/// low-frequency crystal oscillator, made for a 32.768 kHz watch crystal
/// (section 9.5).
#[test]
fn the_low_frequency_crystal_oscillator_takes_a_watch_crystal() {
    let low_frequency =
        |cksel, hz| clock(shipped().fuse("CKSEL", cksel).unprogram("CKDIV8").crystal(hz));
    assert_eq!(low_frequency(0b0100, 32_768), Ok(32_768));
    assert_eq!(low_frequency(0b0101, 32_768), Ok(32_768));
    assert!(low_frequency(0b0101, 1_000_000).is_err());
}

/// The board's clocks are only used if the fuses select them: a crystal on
/// a shipped chip leaves it on the internal RC oscillator.
#[test]
fn a_crystal_the_fuses_do_not_select_is_not_used() {
    assert_eq!(clock(shipped().crystal(16_000_000)), Ok(1_000_000));
    assert_eq!(clock(crystal(16_000_000)), Ok(16_000_000));
}

/// Fuses whose effect is not modelled are refused when programmed.
#[test]
fn programmed_fuses_that_are_not_modelled_are_refused() {
    for (name, what) in [
        ("CKOUT", "the clock output on PB0"),
        ("DWEN", "debugWIRE"),
        ("WDTON", "the watchdog always on"),
        ("BOOTRST", "the reset vector in the boot section"),
    ] {
        let why = format!("{name} is programmed, and {what} is not modelled");
        assert_eq!(clock(shipped().program(name)), Err(why));
    }
}

/// SPIEN, EESAVE and BODLEVEL change nothing the chip does while it runs
/// here: they concern a programmer and the supply.
#[test]
fn fuses_for_a_programmer_or_the_supply_are_taken_as_they_are() {
    let config = shipped().unprogram("SPIEN").program("EESAVE").fuse("BODLEVEL", 0b100);
    assert_eq!(clock(config), Ok(1_000_000));
}

#[test]
#[should_panic(expected = "the ATmega328P's fuses: CKSEL = 0001 is reserved")]
fn building_a_chip_whose_fuses_cannot_run_panics() {
    Standalone::new(shipped().fuse("CKSEL", 0b0001));
}

#[test]
fn fuses_are_set_by_name_wherever_the_device_has_them() {
    // BOOTSZ is in the high byte of the ATmega328P and the extended byte of
    // the ATmega168P.
    let atmega328p = shipped().fuse("BOOTSZ", 0b01);
    assert_eq!(atmega328p.fuse_bytes(), [0x62, 0xDB, 0xFF]);
    let atmega168p = Config::new(atmega168p::device()).fuse("BOOTSZ", 0b01);
    assert_eq!(atmega168p.fuse_bytes(), [0x62, 0xDF, 0xFB]);
    assert_eq!(atmega168p.fuse_value("BOOTSZ"), 0b01);
}

#[test]
fn fuse_bytes_are_set_all_at_once() {
    let config = shipped().fuses(&[0xFF, 0xDE, 0xFD]);
    assert_eq!(config.fuse_bytes(), [0xFF, 0xDE, 0xFD]);
    assert_eq!((config.fuse_value("CKSEL"), config.fuse_value("BOOTRST")), (0b1111, 0));
}

#[test]
#[should_panic(expected = "the ATmega328P has no fuse CKSEL4")]
fn an_unknown_fuse_panics() {
    shipped().fuse("CKSEL4", 0);
}

#[test]
#[should_panic(expected = "fuse SUT has 2 bits, too few for 0b100")]
fn a_value_too_wide_for_its_fuse_panics() {
    shipped().fuse("SUT", 0b100);
}

#[test]
#[should_panic(expected = "fuse CKSEL has 4 bits: give its value")]
fn programming_a_fuse_of_several_bits_panics() {
    shipped().program("CKSEL");
}

#[test]
#[should_panic(expected = "the ATmega328P has 3 fuse bytes")]
fn setting_the_wrong_number_of_fuse_bytes_panics() {
    shipped().fuses(&[0xFF, 0xDE]);
}

/// A chip is built only from a description with the fuses the models need,
/// checked.
#[test]
fn a_device_needs_the_fuses_the_models_read() {
    let without = atmega48::ATMEGA328P.replace(r#"CKOUT = 6, "#, "");
    let chip = atmega48::chip(&without).unwrap();
    let error = crate::device::Device::new(&chip, PART).unwrap_err();
    assert_eq!(error.to_string(), "cannot build the chip: ATmega328P has no fuse CKOUT of 1 bit");

    let unchecked = atmega48::ATMEGA328P.replacen(
        "fields = { BODLEVEL = \"2:0\" }\nchecked = true",
        "fields = { BODLEVEL = \"2:0\" }",
        1,
    );
    let chip = atmega48::chip(&unchecked).unwrap();
    let error = crate::device::Device::new(&chip, PART).unwrap_err();
    assert_eq!(error.to_string(), "cannot build the chip: fuse EXTENDED is not checked");
}
