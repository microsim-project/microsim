use microsim_core::FindingKind;
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::Crystal;
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_AVR, LoadError, Segment, elf_parse};

use super::*;
use crate::asm::Asm;
use crate::atmega328p::{self, PART};
use crate::chip::{Config, Standalone, Stop};
use crate::system::CLKPR;
use crate::testing::{Board, WATCHDOG_HZ, crystal, without_self_programming, without_watchdog};
use crate::{atmega16u2, atmega32u4, atmega48, atmega168p, atmega2560};

/// A chip with the fuses it is shipped with, which runs its first
/// instruction at power-on.
fn shipped() -> Board {
    Board::new(atmega328p::device()).skip_start_up()
}

/// DS40002061B section 9.2.1: "The device is shipped with internal RC
/// oscillator at 8.0MHz and with the fuse CKDIV8 programmed, resulting in
/// 1.0MHz system clock." Section 9.12.2: CLKPS then resets to 0011.
#[test]
fn a_shipped_chip_runs_from_the_internal_rc_oscillator_divided_by_8() {
    let mut mcu = shipped().build().unwrap();
    let program = |p: &mut Asm| {
        p.lds(16, CLKPR).halt();
    };
    mcu.mem.flash_load(0, &crate::testing::flash(program)).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 1_000_000);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[16], 0b0011);
}

/// A device alone makes the chip as it is shipped, at the clock of
/// DS40002061B section 9.2.1.
#[test]
fn a_chip_made_from_its_device_alone_is_as_shipped() {
    let mcu = Standalone::new(atmega328p::device()).unwrap();
    assert_eq!(mcu.chip.clock().nominal_hz(), 1_000_000);
}

/// How far the factory's calibration leaves the internal RC oscillator from
/// 8 MHz, at 3 V and 25 °C: 10 % by DS40002061B table 29-9, DS40002065A table
/// 29-1, DS40002211A table 31-1 and Atmel-7799E table 26-1, and 1 % by
/// Atmel-7766J section 6.5. The clock is still nominally 8 MHz.
#[test]
fn the_rc_oscillator_is_off_by_up_to_the_factory_calibrations_accuracy() {
    for (device, low, high) in [
        (atmega328p::device(), 7_200_000, 8_800_000),
        (atmega168p::device(), 7_200_000, 8_800_000),
        (atmega2560::device(), 7_200_000, 8_800_000),
        (atmega16u2::device(), 7_200_000, 8_800_000),
        (atmega32u4::device(), 7_920_000, 8_080_000),
    ] {
        let clock = |param| {
            let config = Config::new(device).fuse("CKSEL", 0b0010).unprogram("CKDIV8");
            let mcu = Standalone::new(config.param("fRC", param).unwrap()).unwrap();
            (mcu.chip.clock().hz(), mcu.chip.clock().nominal_hz())
        };
        assert_eq!(clock(Param::Minimum), (low, 8_000_000), "{}", device.name);
        assert_eq!(clock(Param::Typical), (8_000_000, 8_000_000), "{}", device.name);
        assert_eq!(clock(Param::Maximum), (high, 8_000_000), "{}", device.name);
        assert!((low..=high).contains(&clock(Param::Random).0), "{}", device.name);
    }
}

/// The prescaler divides the frequency that the RC oscillator has: a fast one
/// of 8.8 MHz by 8.
#[test]
fn the_prescaler_divides_the_rc_oscillators_actual_frequency() {
    let config = Config::new(atmega328p::device()).param("fRC", Param::Maximum).unwrap();
    assert_eq!(Board::from(config).starts_at(), Ok(1_100_000));
}

/// Atmel-7766J section 29.6: 8 MHz is the highest clock at 2.7 V. The RC
/// oscillator is made for that, so one that is fast by its accuracy is not a
/// finding.
#[test]
fn a_fast_rc_oscillator_is_within_the_speed_grade_of_its_nominal_frequency() {
    let config = Config::new(atmega32u4::device())
        .fuse("CKSEL", 0b0010)
        .unprogram("CKDIV8")
        .skip_start_up()
        .param("fRC", Param::Maximum)
        .unwrap();
    let mut mcu = crate::testing::build_for(config, |p| {
        p.halt();
    });
    mcu.volts_set(2.7);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.sim.findings(), []);
}

/// DS40002061B section 9.12.2: with CKDIV8 unprogrammed, CLKPS resets to
/// 0000, a division by 1.
#[test]
fn ckdiv8_unprogrammed_leaves_the_clock_undivided() {
    let mut mcu = shipped().unprogram("CKDIV8").build().unwrap();
    let program = |p: &mut Asm| {
        p.ldi(16, 0xFF).lds(16, CLKPR).halt();
    };
    mcu.mem.flash_load(0, &crate::testing::flash(program)).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[16], 0);
}

/// DS40002061B table 9-13: CKSEL = 0011 selects the 128 kHz internal
/// oscillator.
#[test]
fn cksel_0011_selects_the_128_khz_oscillator() {
    assert_eq!(shipped().fuse("CKSEL", 0b0011).unprogram("CKDIV8").starts_at(), Ok(128_000));
    assert_eq!(shipped().fuse("CKSEL", 0b0011).starts_at(), Ok(16_000));
}

/// DS40002061B figure 9-1: that is the watchdog oscillator, so its frequency
/// is the system clock's too.
#[test]
fn the_128_khz_clock_source_runs_at_the_watchdog_oscillators_frequency() {
    let config = shipped().fuse("CKSEL", 0b0011).unprogram("CKDIV8");
    let mcu = config.param("fWDT", "119 kHz").unwrap().build().unwrap();
    assert_eq!(mcu.chip.clock().hz(), 119_000);
}

/// DS40002061B table 9-15: CKSEL = 0000 selects a clock on XTAL1, of 0 to
/// 20 MHz.
#[test]
fn cksel_0000_selects_the_external_clock() {
    let external = || shipped().fuse("CKSEL", 0).unprogram("CKDIV8");
    assert_eq!(external().external_clock(12_000_000).starts_at(), Ok(12_000_000));
    assert_eq!(external().crystal(12_000_000).starts_at(), Err("U1 (ATmega328P-AU): SYSTEM: running from an external clock (CKSEL) without one on XTAL1, which the datasheet leaves undefined".into()));
    assert_eq!(external().external_clock(24_000_000).starts_at(), Err("U1 (ATmega328P-AU): SYSTEM: a clock on XTAL1 above the highest frequency for an external clock, which the datasheet leaves undefined".into()));
}

/// DS40002061B table 9-1: CKSEL = 0001 is reserved.
#[test]
fn cksel_0001_is_reserved() {
    let config = shipped().fuse("CKSEL", 0b0001).crystal(16_000_000);
    assert_eq!(config.starts_at(), Err("CKSEL = 0001 is reserved".into()));
}

/// DS40002061B table 9-3: CKSEL3..1 select the low power crystal
/// oscillator's frequency range.
#[test]
fn the_low_power_crystal_oscillator_takes_a_crystal_in_its_range() {
    let low_power =
        |cksel, hz| shipped().fuse("CKSEL", cksel).unprogram("CKDIV8").crystal(hz).starts_at();
    assert_eq!(low_power(0b1000, 455_000), Ok(455_000));
    assert_eq!(low_power(0b1011, 2_000_000), Ok(2_000_000));
    assert_eq!(low_power(0b1100, 4_000_000), Ok(4_000_000));
    assert_eq!(low_power(0b1111, 16_000_000), Ok(16_000_000));
    assert_eq!(low_power(0b1110, 8_000_000), Ok(8_000_000));
    assert_eq!(
        low_power(0b1101, 16_000_000),
        Err("U1 (ATmega328P-AU): SYSTEM: Y1 on the board, a crystal outside the range of the low \
             power crystal oscillator (CKSEL), is not modelled yet"
            .into())
    );
    assert_eq!(
        shipped().fuse("CKSEL", 0b1111).starts_at(),
        Err("U1 (ATmega328P-AU): SYSTEM: running from the low power crystal oscillator (CKSEL) \
             without a crystal on XTAL1 and XTAL2, which the datasheet leaves undefined"
            .into())
    );
}

/// DS40002061B table 9-5: CKSEL = 0110 and 0111 select the full swing
/// crystal oscillator, for 0.4 to 20 MHz.
#[test]
fn the_full_swing_crystal_oscillator_takes_04_to_20_mhz() {
    let full_swing =
        |cksel, hz| shipped().fuse("CKSEL", cksel).unprogram("CKDIV8").crystal(hz).starts_at();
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
        |cksel, hz| shipped().fuse("CKSEL", cksel).unprogram("CKDIV8").crystal(hz).starts_at();
    assert_eq!(low_frequency(0b0100, 32_768), Ok(32_768));
    assert_eq!(low_frequency(0b0101, 32_768), Ok(32_768));
    assert!(low_frequency(0b0101, 1_000_000).is_err());
}

/// A crystal on the board is used only if the fuses select it.
///
/// DS40002061B table 9-1: CKSEL selects the clock source. A shipped chip
/// runs on the internal RC oscillator (section 9.2.1).
#[test]
fn a_crystal_the_fuses_do_not_select_is_not_used() {
    assert_eq!(shipped().crystal(16_000_000).starts_at(), Ok(1_000_000));
    assert_eq!(crystal(16_000_000).starts_at(), Ok(16_000_000));
}

/// A programmed fuse whose effect is not modelled is refused.
///
/// CKOUT and DWEN are in DS40002061B tables 28-9 and 28-8.
#[test]
fn programmed_fuses_that_are_not_modelled_are_refused() {
    for (name, what) in [("CKOUT", "the clock output on CLKO"), ("DWEN", "debugWIRE")] {
        let why = format!("{name} is programmed, and {what} is not modelled");
        assert_eq!(shipped().program(name).starts_at(), Err(why));
    }
}

/// WDTON is taken where the watchdog has a model, and refused on a chip
/// whose description has none.
///
/// WDTON is in DS40002061B table 28-8 and Atmel-7799E table 25-4.
#[test]
fn wdton_is_refused_without_a_model_of_the_watchdog() {
    assert_eq!(shipped().program("WDTON").starts_at(), Ok(1_000_000));
    let atmega16u2 = Board::new(atmega16u2::device()).crystal(8_000_000).program("WDTON");
    assert_eq!(atmega16u2.starts_at(), Ok(1_000_000));
    let without = Board::new(without_watchdog()).program("WDTON");
    let why = "WDTON is programmed, and the chip's watchdog is not modelled";
    assert_eq!(without.starts_at(), Err(why.into()));
}

/// SPIEN and EESAVE are taken as they are, as they change nothing the chip
/// does while it runs here.
///
/// DS40002061B table 28-8: SPIEN enables serial programming, and EESAVE keeps
/// the EEPROM through a chip erase.
#[test]
fn fuses_for_a_programmer_are_taken_as_they_are() {
    let config = shipped().unprogram("SPIEN").program("EESAVE");
    assert_eq!(config.starts_at(), Ok(1_000_000));
}

#[test]
fn a_chip_whose_fuses_cannot_run_is_not_built() {
    let Err(error) = shipped().fuse("CKSEL", 0b0001).build() else {
        panic!("the chip was built");
    };
    assert_eq!(error.to_string(), "cannot build the ATmega328P-AU: CKSEL = 0001 is reserved");
}

#[test]
fn fuses_are_set_by_name_wherever_the_device_has_them() {
    // BOOTSZ is in the high byte of the ATmega328P and the extended byte of
    // the ATmega168P.
    let atmega328p = shipped().fuse("BOOTSZ", 0b01);
    assert_eq!(atmega328p.config.fuse_bytes(), [0x62, 0xDB, 0xFF]);
    let atmega168p = Config::new(atmega168p::device()).fuse("BOOTSZ", 0b01);
    assert_eq!(atmega168p.fuse_bytes(), [0x62, 0xDF, 0xFB]);
    assert_eq!(atmega168p.fuse_value("BOOTSZ"), 0b01);
}

#[test]
fn fuse_bytes_are_set_all_at_once() {
    let config = shipped().fuses(&[0xFF, 0xDE, 0xFD]);
    assert_eq!(config.config.fuse_bytes(), [0xFF, 0xDE, 0xFD]);
    assert_eq!(
        (config.config.fuse_value("CKSEL"), config.config.fuse_value("BOOTRST")),
        (0b1111, 0)
    );
}

/// DS40002061B tables 28-6, 28-8 and 28-9: the extended, the high and the low
/// byte.
#[test]
fn a_fuse_byte_is_set_by_its_name() {
    let config = shipped().fuse("HIGH", 0xDE).config;
    assert_eq!(config.fuse_bytes(), [0x62, 0xDE, 0xFF]);
    assert_eq!((config.fuse_value("BOOTRST"), config.fuse_value("HIGH")), (0, 0xDE));
    let config = shipped().fuse("LOW", 0xFF).fuse("EXTENDED", 0xFD).config;
    assert_eq!(config.fuse_bytes(), [0xFF, 0xD9, 0xFD]);
}

#[test]
fn of_a_fuse_byte_and_a_fuse_in_it_the_last_counts() {
    let config = shipped().fuse("LOW", 0xFF).fuse("CKDIV8", 0).config;
    assert_eq!(config.fuse_value("LOW"), 0x7F);
    assert_eq!(config.fuse("LOW", 0xFF).fuse_value("CKDIV8"), 1);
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
    let without = atmega48::ATMEGA328P.replace(r#"CKDIV8 = 7, "#, "");
    let chip = atmega48::chip(&without).unwrap();
    let error = Device::new(&chip, PART).unwrap_err();
    assert_eq!(error.to_string(), "cannot build the chip: ATmega328P has no fuse CKDIV8 of 1 bit");

    let unchecked = atmega48::ATMEGA328P.replacen(
        "fields = { BODLEVEL = \"2:0\" }\nchecked = true",
        "fields = { BODLEVEL = \"2:0\" }",
        1,
    );
    let chip = atmega48::chip(&unchecked).unwrap();
    let error = Device::new(&chip, PART).unwrap_err();
    assert_eq!(error.to_string(), "cannot build the chip: fuse EXTENDED is not checked");
}

/// A chip with a fuse that no model knows is not built: its effect would be
/// lost.
#[test]
fn a_device_has_no_fuses_the_models_do_not_know() {
    let renamed = atmega48::ATMEGA328P.replace(r#"CKOUT = 6, "#, r#"CKOUT2 = 6, "#);
    let chip = atmega48::chip(&renamed).unwrap();
    let error = Device::new(&chip, PART).unwrap_err();
    assert_eq!(
        error.to_string(),
        "cannot build the chip: ATmega328P has a fuse CKOUT2 of 1 bit, which no model knows"
    );
}

/// The start-up time after an external reset that the fuses of `board`
/// select: cycles of the clock source, and of the watchdog oscillator.
fn start_up(board: &Board) -> Result<(u64, u64), String> {
    let delay = board.config.delay(0, WATCHDOG_HZ);
    delay.map(|delay| (delay.ck, delay.time_out))
}

/// The start-up times that SUT selects, from 00 to 11, for a clock source
/// whose fuses `config` sets.
fn start_ups(config: impl Fn() -> Board) -> Vec<Result<(u64, u64), String>> {
    (0..4).map(|sut| start_up(&config().fuse("SUT", sut))).collect()
}

/// tTOUT, DS40002061B table 9-2, in cycles of the watchdog oscillator.
const SHORT: u64 = 512;
const LONG: u64 = 8_192;

fn reserved(cksel: &str) -> Result<(u64, u64), String> {
    Err(format!("SUT = 11 is reserved for CKSEL = {cksel}"))
}

/// DS80000855C section 3.1.4: the internal RC oscillator starts in 19 CK after
/// reset, with SUT adding 4 ms or 65 ms. SUT = 11 is reserved. DS40002061B
/// table 9-12, which it corrects, has 14 CK.
#[test]
fn sut_selects_the_start_up_time_of_the_internal_rc_oscillator() {
    let expected = [Ok((19, 0)), Ok((19, SHORT)), Ok((19, LONG)), reserved("0010")];
    assert_eq!(start_ups(shipped), expected);
}

/// DS80000855C section 3.1.5: the 128 kHz oscillator starts in 19 CK, with SUT
/// adding 4 ms or 65 ms. SUT = 11 is reserved. DS40002061B table 9-14, which it
/// corrects, has 14 CK.
#[test]
fn sut_selects_the_start_up_time_of_the_128_khz_oscillator() {
    let expected = [Ok((19, 0)), Ok((19, SHORT)), Ok((19, LONG)), reserved("0011")];
    assert_eq!(start_ups(|| shipped().fuse("CKSEL", 0b0011)), expected);
}

/// DS80000855C section 3.1.6: an external clock starts in 19 CK, with SUT
/// adding 4.1 ms or 65 ms. SUT = 11 is reserved. DS40002061B table 9-16, which
/// it corrects, has 14 CK.
#[test]
fn sut_selects_the_start_up_time_of_an_external_clock() {
    let config = || shipped().external_clock(8_000_000).fuse("CKSEL", 0b0000);
    let expected = [Ok((19, 0)), Ok((19, SHORT)), Ok((19, LONG)), reserved("0000")];
    assert_eq!(start_ups(config), expected);
}

/// DS80000855C section 3.1.3: the low-frequency crystal oscillator starts in
/// 19 CK, with SUT adding 4.1 ms or 65 ms. SUT = 11 is reserved. DS40002061B
/// table 9-9, which it corrects, has 4 CK.
#[test]
fn sut_selects_the_start_up_time_of_the_low_frequency_crystal_oscillator() {
    for cksel in [0b0100, 0b0101] {
        let config = || shipped().crystal(WATCH_CRYSTAL_HZ).fuse("CKSEL", cksel);
        let expected =
            [Ok((19, 0)), Ok((19, SHORT)), Ok((19, LONG)), reserved(&format!("{cksel:04b}"))];
        assert_eq!(start_ups(config), expected, "CKSEL = {cksel:04b}");
    }
}

/// DS80000855C sections 3.1.1 and 3.1.2: the crystal oscillators start in 19
/// CK, and CKSEL0 with SUT selects what is added: 4.1 ms, 65 ms, nothing, 4.1
/// ms with CKSEL0 = 0, and 65 ms, nothing, 4.1 ms, 65 ms with CKSEL0 = 1.
/// DS40002061B tables 9-4 and 9-6, which they correct, have 14 CK.
#[test]
fn cksel0_and_sut_select_the_start_up_time_of_the_crystal_oscillators() {
    // The full swing crystal oscillator, table 9-6, and the low power one
    // for 8 to 16 MHz, table 9-4.
    for (cksel0, cksel1) in [(0b0110, 0b0111), (0b1110, 0b1111)] {
        let config = |cksel| move || shipped().crystal(16_000_000).fuse("CKSEL", cksel);
        let with_0 = [Ok((19, SHORT)), Ok((19, LONG)), Ok((19, 0)), Ok((19, SHORT))];
        let with_1 = [Ok((19, LONG)), Ok((19, 0)), Ok((19, SHORT)), Ok((19, LONG))];
        assert_eq!(start_ups(config(cksel0)), with_0, "CKSEL = {cksel0:04b}");
        assert_eq!(start_ups(config(cksel1)), with_1, "CKSEL = {cksel1:04b}");
    }
}

/// The findings of a chip on `crystal` without load capacitors, as it starts:
/// what each is by, and its net.
fn findings_without_load(cksel: u8, crystal: Crystal) -> Vec<(&'static str, String)> {
    let mut mcu = shipped().fuse("CKSEL", cksel).crystal_alone(crystal).build().unwrap();
    mcu.sim.allow(FindingKind::LoadCapacitor);
    mcu.start().unwrap();
    let findings = mcu.sim.findings().iter();
    findings.map(|found| (found.by, mcu.nets().name(found.net.unwrap()).to_owned())).collect()
}

/// DS40002061B tables 9-3 and 9-5: the low power and the full swing crystal
/// oscillator have a capacitor of 12 to 22 pF from either pin to ground.
#[test]
fn a_crystal_oscillator_without_load_capacitors_is_a_finding() {
    let crystal = Crystal::new(Frequency::from_mhz(16));
    for (cksel, by) in [
        (0b1111, "the low power crystal oscillator"),
        (0b0111, "the full swing crystal oscillator"),
    ] {
        let expected = ["PB6", "PB7"].map(|pin| (by, pin.to_owned()));
        assert_eq!(findings_without_load(cksel, crystal), expected);
    }
}

/// The run stops with it, unless the test allows it.
#[test]
fn a_run_stops_where_a_load_capacitor_is_missing() {
    let crystal = Crystal::new(Frequency::from_mhz(16));
    let fault = shipped().fuse("CKSEL", 0b1111).crystal_alone(crystal).starts_at().unwrap_err();
    let what = "U1 (ATmega328P-AU): the low power crystal oscillator started without a load capacitor \
                on PB6 at 0 s";
    assert!(fault.starts_with(what), "{fault}");
}

/// DS40002061B section 9.5: the low-frequency crystal oscillator "provides an
/// internal load capacitance", and "Crystals specifying load capacitance (CL)
/// higher than 6 pF, require external capacitors".
#[test]
fn a_watch_crystal_needs_load_capacitors_above_6_pf() {
    let watch = Crystal::new(Frequency::from_hz(WATCH_CRYSTAL_HZ));
    let findings = |load| findings_without_load(0b0100, Crystal { load, ..watch }).len();
    assert_eq!(findings(None), 0);
    assert_eq!(findings(Some(Capacitance::from_pf(6))), 0);
    assert_eq!(findings(Some(Capacitance::from_af(6_500_000))), 2);
}

/// The time that `ck` cycles of a clock of 8 MHz and `time_out` of a watchdog
/// oscillator of `watchdog_hz` take.
fn delay(ck: u64, time_out: u64, watchdog_hz: u64) -> Time {
    Delay { ck, source_hz: 8_000_000, time_out, watchdog_hz }.time()
}

/// DS40002061B table 9-14: 512 cycles of an oscillator of 128 kHz take 4 ms,
/// and 8K take 64 ms.
#[test]
fn the_start_up_time_counts_the_clock_source_and_the_watchdog_oscillator() {
    assert_eq!(delay(14, 0, WATCHDOG_HZ), Time::from_ns(1_750));
    assert_eq!(delay(14, SHORT, WATCHDOG_HZ), Time::from_ns(4_001_750));
    assert_eq!(delay(14, LONG, WATCHDOG_HZ), Time::from_ns(64_001_750));
}

/// DS40002061B table 9-2: 512 cycles take typically 4.1 ms at 5.0 V and 4.3 ms
/// at 3.0 V, and 8K cycles 65 ms and 69 ms: at about 126 kHz and 119 kHz.
#[test]
fn a_slower_watchdog_oscillator_gives_the_time_outs_of_table_9_2() {
    let us = |time_out, hz| delay(0, time_out, hz).as_ps() / 1_000_000;
    assert_eq!((us(SHORT, 126_000), us(LONG, 126_000)), (4_063, 65_015));
    assert_eq!((us(SHORT, 119_000), us(LONG, 119_000)), (4_302, 68_840));
}

#[test]
fn a_chip_with_a_reserved_start_up_time_is_not_built() {
    let Err(error) = shipped().fuse("SUT", 0b11).build() else {
        panic!("the chip was built");
    };
    assert_eq!(
        error.to_string(),
        "cannot build the ATmega328P-AU: SUT = 11 is reserved for CKSEL = 0010"
    );
}

/// The word address a chip starts from.
fn start(config: Board) -> u32 {
    config.build().unwrap().cpu.pc
}

/// DS40002061B table 27-4: with BOOTRST unprogrammed, the reset vector is
/// address 0x0000, whatever the boot size.
#[test]
fn bootrst_unprogrammed_starts_at_address_0() {
    for bootsz in 0..4 {
        assert_eq!(start(shipped().unprogram("BOOTRST").fuse("BOOTSZ", bootsz)), 0);
    }
}

/// DS40002061B table 27-4: with BOOTRST programmed, the reset vector is the
/// boot loader reset, the boot reset address of table 27-13 for each
/// BOOTSZ.
#[test]
fn bootrst_programmed_starts_the_atmega328p_at_the_boot_reset_address() {
    for (bootsz, address) in [(0b11, 0x3F00), (0b10, 0x3E00), (0b01, 0x3C00), (0b00, 0x3800)] {
        assert_eq!(start(shipped().program("BOOTRST").fuse("BOOTSZ", bootsz)), address);
    }
}

/// DS40002065A table 27-4 and table 27-10, where BOOTRST is in the
/// extended fuse byte.
#[test]
fn bootrst_programmed_starts_the_atmega168p_at_the_boot_reset_address() {
    let shipped = || Board::new(atmega168p::device()).skip_start_up();
    for (bootsz, address) in [(0b11, 0x1F80), (0b10, 0x1F00), (0b01, 0x1E00), (0b00, 0x1C00)] {
        assert_eq!(start(shipped().program("BOOTRST").fuse("BOOTSZ", bootsz)), address);
    }
}

/// With BOOTRST programmed, the boot loader runs after every reset, not the
/// application.
///
/// DS40002061B section 12.4, table 12-7: with BOOTRST programmed the reset
/// address is the boot reset address.
#[test]
fn a_chip_with_bootrst_programmed_runs_the_boot_loader_after_every_reset() {
    let mut mcu = shipped().program("BOOTRST").fuse("BOOTSZ", 0b11).build().unwrap();
    let application = crate::testing::flash(|p| {
        p.ldi(16, 0xAA).halt();
    });
    let boot_loader = crate::testing::flash(|p| {
        p.ldi(16, 0x55).halt();
    });
    let program = [segment(0, &application), segment(2 * 0x3F00, &boot_loader)];
    mcu.load(&program).unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[16], 0x55);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.cpu.pc, 0x3F00);
}

/// avr-gcc links the `.fuse`, `.lock` and `.signature` sections at
/// 0x820000, 0x830000 and 0x840000, where avr-ld's linker scripts have
/// their regions. avr-libc's `<avr/signature.h>` stores the signature in the
/// order that this has.
#[test]
fn an_elf_file_for_the_chip_as_it_is_built_loads() {
    let elf = microsim_asm::avr_asm!(
        "
            .section .fuse, \"a\", @progbits
            .byte 0x62, 0xD9, 0xFF
            .section .lock, \"a\", @progbits
            .byte 0xFC
            .section .signature, \"a\", @progbits
            .byte SIGNATURE_2, SIGNATURE_1, SIGNATURE_0
            .text
            ldi r16, 1
            rjmp .-2
        "
    );
    let segments = elf_parse(elf, EM_AVR).unwrap();
    let mut addresses: Vec<_> = segments.iter().map(|segment| segment.addr).collect();
    addresses.sort();
    assert_eq!(addresses, [0, 0x82_0000, 0x83_0000, 0x84_0000]);
    let mut mcu = shipped().build().unwrap();
    assert_eq!(mcu.load(&segments), Ok(()));
    assert_eq!(mcu.mem.flash_word(0), Some(0xE001));
}

fn segment(addr: u32, data: &[u8]) -> Segment {
    Segment { addr, data: data.to_vec() }
}

/// What loading a program with `segment` into a shipped ATmega328P gives.
fn load(segment: Segment) -> Result<(), LoadError> {
    shipped().build().unwrap().load(&[segment])
}

/// The fuses of a chip come from its config. An ELF file's that differ are
/// refused, not applied.
#[test]
fn an_elf_file_whose_fuses_differ_from_the_chips_is_refused() {
    assert_eq!(load(segment(0x82_0000, &[0x62, 0xD9, 0xFF])), Ok(()));
    assert_eq!(load(segment(0x82_0001, &[0xD9])), Ok(()));
    assert_eq!(
        load(segment(0x82_0000, &[0xFF, 0xD9, 0xFF])),
        Err(LoadError::Refused(
            "the ELF file's fuse LOW is 0xFF, but the ATmega328P's is 0x62: a chip takes its \
             fuses from its config"
                .into()
        ))
    );
    // A chip built with other fuses takes a program with those.
    let mut mcu = shipped().fuses(&[0xFF, 0xDE, 0xFD]).crystal(16_000_000).build().unwrap();
    assert_eq!(mcu.load(&[segment(0x82_0000, &[0xFF, 0xDE, 0xFD])]), Ok(()));
    assert_eq!(
        load(segment(0x82_0002, &[0xFF, 0xFF])),
        Err(LoadError::OutOfRange { addr: 0x82_0002, len: 2 })
    );
}

/// A refused program loads nothing.
#[test]
fn a_refused_program_leaves_flash_as_it_was() {
    let mut mcu = shipped().build().unwrap();
    let program = [segment(0, &[0x01, 0xE0]), segment(0x82_0000, &[0xFF])];
    assert!(mcu.load(&program).is_err());
    assert_eq!(mcu.mem.flash_word(0), Some(0xFFFF));
}

/// The signature of DS40002061B table 28-10 is the ATmega328P's. One for
/// another chip, here the ATmega168P's of DS40002065A table 28-8, is
/// refused.
#[test]
fn an_elf_file_for_another_chip_is_refused() {
    assert_eq!(load(segment(0x84_0000, &[0x0F, 0x95, 0x1E])), Ok(()));
    assert_eq!(
        load(segment(0x84_0000, &[0x0B, 0x94, 0x1E])),
        Err(LoadError::Refused(
            "the ELF file's .signature section has 0B 94 1E from byte 0, not 0F 95 1E, the \
             signature of the ATmega328P with its last byte first"
                .into()
        ))
    );
    assert!(load(segment(0x84_0000, &[0x0F, 0x95, 0x1E, 0x00])).is_err());
}

/// DS40002061B section 27.5: the lock bits LB do "not control reading nor
/// writing by LPM/SPM". They concern a programmer only, table 28-2.
#[test]
fn lock_bits_for_a_programmer_are_taken() {
    for lb in [0b11, 0b10, 0b00] {
        assert_eq!(load(segment(0x83_0000, &[0xFC | lb])), Ok(()));
    }
}

/// DS40002061B tables 27-2 and 27-3: the boot lock bits restrict SPM, LPM
/// and interrupts, which is modelled with self-programming.
#[test]
fn boot_lock_bits_are_taken_with_self_programming() {
    assert_eq!(load(segment(0x83_0000, &[0b1111_1011])), Ok(()));
    assert_eq!(load(segment(0x83_0000, &[0b1100_1111])), Ok(()));
}

/// Without self-programming, nothing models what the boot lock bits restrict.
#[test]
fn boot_lock_bits_are_refused_without_self_programming() {
    let device = without_self_programming();
    let load = |segment| Board::new(device).skip_start_up().build().unwrap().load(&[segment]);
    let refused = |field: &str, bits: &str| {
        Err(LoadError::Refused(format!(
            "the ELF file programs the lock bits {field} = {bits}, and what they restrict is \
             not modelled"
        )))
    };
    assert_eq!(load(segment(0x83_0000, &[0b1111_1011])), refused("BLB0", "10"));
    assert_eq!(load(segment(0x83_0000, &[0b1100_1111])), refused("BLB1", "00"));
    assert_eq!(
        load(segment(0x83_0001, &[0xFF])),
        Err(LoadError::OutOfRange { addr: 0x83_0001, len: 1 })
    );
}

/// Past the signature's region, avr-ld has the user signatures, which these
/// chips do not have.
#[test]
fn a_segment_past_the_signature_is_out_of_range() {
    assert_eq!(
        load(segment(0x85_0000, &[0])),
        Err(LoadError::OutOfRange { addr: 0x85_0000, len: 1 })
    );
}

/// An image checks the sections that concern the device as it is made, and
/// each chip loaded from it checks the fuses against its own.
#[test]
fn an_image_checks_its_sections_as_loading_does() {
    use crate::chip::{Avr, Image};
    let device = atmega328p::device();
    let image = |extra: Segment| Image::new(device, &[segment(0, &[0x01, 0xE0]), extra]);
    assert!(matches!(image(segment(0x84_0000, &[0x0B, 0x94, 0x1E])), Err(LoadError::Refused(_))));
    let locks = segment(0x83_0000, &[0xF3]);
    let without = Image::new(without_self_programming(), std::slice::from_ref(&locks));
    assert!(matches!(without, Err(LoadError::Refused(_))));
    assert!(image(locks).is_ok());

    let image = image(segment(0x82_0000, &[0x62])).unwrap();
    assert_eq!(shipped().build().unwrap().image_load(&image), Ok(()));
    let mut other = shipped().unprogram("CKDIV8").build().unwrap();
    assert!(matches!(other.image_load(&image), Err(LoadError::Refused(_))));
    assert_eq!(other.mem.flash_word(0), Some(0xFFFF));
}

/// DS40002061B section 9.12.2: "The CKDIV8 Fuse determines the initial
/// value of the CLKPS bits." After a reset, the prescaler and the clock are
/// back to what the fuse says, whatever the firmware set.
#[test]
fn a_reset_sets_the_prescaler_as_ckdiv8_says() {
    let mut mcu = shipped().build().unwrap();
    let program = |p: &mut Asm| {
        p.ldi(16, 0x80).sts(CLKPR, 16).ldi(16, 0).sts(CLKPR, 16).halt();
    };
    mcu.mem.flash_load(0, &crate::testing::flash(program)).unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.chip.clock().hz(), 8_000_000);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.chip.clock().hz(), 1_000_000);
    assert_eq!(mcu.read(u32::from(CLKPR), Size::Byte), Ok(0b0011));
}

/// An ATmega328P with the clock sources of the ATtiny85, doc2586Q table 6-1,
/// and without a boot loader section. The ATtiny84A has the same but for the
/// PLL and the ATtiny15 compatibility mode, DS40002269A table 6-1.
fn tiny() -> &'static Device {
    let mut text = atmega48::ATMEGA328P.to_owned();
    let start = text.find("cksel = [").unwrap();
    let end = start + text[start..].find("]\n").unwrap();
    let (crystal, reserved) = (r#""crystal", "#.repeat(8), r#""reserved""#);
    text.replace_range(
        start..end,
        &format!(
            r#"cksel = ["external", "pll", "rc", "attiny15", "rc_128k", {reserved},
                "low_frequency_crystal_by_sut", {reserved}, {crystal}"#
        ),
    );
    for (from, to) in [
        (
            "full_swing_crystal_hz = [400_000, 20_000_000]\nlow_frequency_crystal_ck = 19\nreset_ck = 19\n",
            "",
        ),
        ("boot_words = [2048, 1024, 512, 256]\n", ""),
        ("nrww_words = 2048\nspm_lock_bits = 0x3F\n", ""),
        (r#", BOOTSZ = "2:1", BOOTRST = 0"#, ""),
    ] {
        assert_eq!(text.matches(from).count(), 1, "{from}");
        text = text.replace(from, to);
    }
    let chip = atmega48::chip(&text).unwrap_or_else(|error| panic!("{error}"));
    Box::leak(Box::new(Device::new(&chip, PART).unwrap()))
}

/// DS40002269A table 6-9: CKSEL3..1 select the crystal's range, whose highest
/// has no end. It ends here at the fastest clock of the chip, 20 MHz (figure
/// 20-1).
#[test]
fn the_only_crystal_oscillator_takes_a_crystal_in_its_range() {
    let device = tiny();
    let runs = |cksel, hz| {
        let board = Board::new(device).fuse("CKSEL", cksel).unprogram("CKDIV8");
        board.crystal(hz).skip_start_up().starts_at()
    };
    for (cksel, low, high) in [
        (0b1000, 400_000, 900_000),
        (0b1011, 900_000, 3_000_000),
        (0b1100, 3_000_000, 8_000_000),
        (0b1111, 8_000_000, 20_000_000),
    ] {
        assert_eq!((runs(cksel, low), runs(cksel, high)), (Ok(low), Ok(high)));
        assert!(runs(cksel, low - 1).is_err() && runs(cksel, high + 1).is_err(), "{cksel:04b}");
    }
}

/// DS40002269A table 6-10: 14 CK, and by CKSEL0 and SUT 4 ms, 64 ms, none, 4 ms
/// and 64 ms, none, 4 ms, 64 ms. From power-down 258, 1K or 16K CK.
#[test]
fn cksel0_and_sut_select_the_start_up_time_of_the_only_crystal_oscillator() {
    let device = tiny();
    let config = |cksel| move || Board::new(device).fuse("CKSEL", cksel);
    let with_0 = [Ok((14, SHORT)), Ok((14, LONG)), Ok((14, 0)), Ok((14, SHORT))];
    let with_1 = [Ok((14, LONG)), Ok((14, 0)), Ok((14, SHORT)), Ok((14, LONG))];
    assert_eq!(start_ups(config(0b1110)), with_0);
    assert_eq!(start_ups(config(0b1111)), with_1);
    let wakes = |cksel| [0, 1, 2, 3].map(|sut| super::start_up(&device.clocks, cksel, sut).ck);
    assert_eq!(wakes(0b1110), [258, 258, 1024, 1024]);
    assert_eq!(wakes(0b1111), [1024, 16_384, 16_384, 16_384]);
}

/// DS40002269A table 6-7: 4 ms, 64 ms and 64 ms from reset, and 1K, 1K and 32K
/// CK from power-down. SUT = 11 is reserved.
#[test]
fn sut_alone_selects_the_start_up_times_of_the_tinys_low_frequency_crystal_oscillator() {
    let device = tiny();
    let config = || Board::new(device).fuse("CKSEL", 0b0110);
    let expected = [Ok((0, SHORT)), Ok((0, LONG)), Ok((0, LONG)), reserved("0110")];
    assert_eq!(start_ups(config), expected);
    let wakes = [0, 1, 2].map(|sut| super::start_up(&device.clocks, 0b0110, sut).ck);
    assert_eq!(wakes, [1024, 1024, 32_768]);
}

/// DS40002269A table 6-8: 16 pF at XTAL1 and 6 pF at XTAL2, which are 4.36 pF
/// in series.
#[test]
fn a_watch_crystal_on_the_tiny_needs_load_capacitors_above_its_pins_in_series() {
    let device = tiny();
    let findings = |load| {
        let watch = Crystal::new(Frequency::from_hz(WATCH_CRYSTAL_HZ));
        let board = Board::new(device).fuse("CKSEL", 0b0110).fuse("SUT", 0b00);
        let crystal = Crystal { load: Some(Capacitance::from_af(load)), ..watch };
        let mut mcu = board.crystal_alone(crystal).build().unwrap();
        mcu.sim.allow(FindingKind::LoadCapacitor);
        mcu.start().unwrap();
        mcu.sim.findings().len()
    };
    assert_eq!((findings(4_300_000), findings(4_400_000)), (0, 2));
}

/// DS40002269A table 9-1: without a boot loader section the chip starts at 0,
/// and self-programming has all of the flash (chapter 18).
#[test]
fn a_chip_without_a_boot_section_starts_at_0() {
    let device = tiny();
    assert!(!device.has_fuse("BOOTRST") && !device.has_fuse("BOOTSZ"));
    let config = Config::new(device);
    assert_eq!((config.reset_vector(), boot_reset(device, config.fuse_bytes())), (0, 0));
}

/// Doc2586Q table 6-4: the PLL gives a system clock of 16 MHz. Section 6.1.5:
/// it "is locked on the RC oscillator", so it is as far off as that is.
#[test]
fn the_pll_runs_the_chip_at_twice_the_rc_oscillator() {
    let device = tiny();
    let board = || Board::new(device).fuse("CKSEL", 0b0001).unprogram("CKDIV8");
    assert_eq!(board().skip_start_up().starts_at(), Ok(16_000_000));
    let bytes = [0b1110_0001, 0xFF, 0xFF];
    let rc = Rate { hz: 8_080_000, nominal_hz: RC_HZ };
    let selected = clock_source(device, &bytes, rc, 128_000);
    let pll = Rate { hz: 16_160_000, nominal_hz: 16_000_000 };
    assert_eq!(selected, Ok(Selected::Internal(pll)));
}

/// Doc2586Q table 6-5: 4 ms from reset, whatever SUT is. From power-down 14 CK
/// and 1K, 16K, 1K and 16K CK, and 4 ms, 4 ms, 64 ms and 64 ms.
#[test]
fn sut_selects_the_start_up_time_of_the_pll_from_power_down() {
    let device = tiny();
    let config = || Board::new(device).fuse("CKSEL", 0b0001);
    assert_eq!(start_ups(config), [0, 1, 2, 3].map(|_| Ok((0, SHORT))));
    let wakes = [0, 1, 2, 3].map(|sut| {
        let start_up = super::start_up(&device.clocks, 0b0001, sut);
        (start_up.ck, start_up.time_out)
    });
    assert_eq!(wakes, [(1038, SHORT), (16_398, SHORT), (1038, LONG), (16_398, LONG)]);
}

/// Doc2586Q section 6.1.6.
#[test]
fn the_attiny15_compatibility_mode_is_refused() {
    let error = Board::new(tiny()).fuse("CKSEL", 0b0011).starts_at().unwrap_err();
    assert!(error.contains("ATtiny15"), "{error}");
}
