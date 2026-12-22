//! Tests of the DS18B20.
//!
//! They cite Maxim's DS18B20 data sheet, 19-7487 rev 6, by its section
//! headings.

use microsim_core::chip::Wiring;
use microsim_core::param::Parameters;
use microsim_core::sim::net::{Level, NetId, Rails};
use microsim_core::sim::{Quantity, Sim, Stop, Task, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault};

use super::{DS18B20, DS18B20U, DS18B20Z, Ds18b20, Memory, Setup, Timing, add};
use crate::description::{Description, testing};
use microsim_proto::onewire::testing::{Controller, search};
use microsim_proto::onewire::{self, crc};

const READ_ROM: u8 = 0x33;
const MATCH_ROM: u8 = 0x55;
const SKIP_ROM: u8 = 0xCC;
const ALARM_SEARCH: u8 = 0xEC;
const CONVERT_T: u8 = 0x44;
const READ_SCRATCHPAD: u8 = 0xBE;
const WRITE_SCRATCHPAD: u8 = 0x4E;
const COPY_SCRATCHPAD: u8 = 0x48;
const RECALL_E2: u8 = 0xB8;
const READ_POWER_SUPPLY: u8 = 0xB4;

/// The configuration register at 12 bits and at 9 bits (figure 10).
const BITS_12: u8 = 0x7F;
const BITS_9: u8 = 0x1F;

/// The serial number of the chip under test, least significant byte first.
const SERIAL: [u8; 6] = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06];

const SETUP: Setup =
    Setup { eeprom: Memory { th: 0x4B, tl: 0x46, config: BITS_12 }, reserved: 0x0C };

struct Bench {
    /// The bench's component, which holds its drivers and tasks.
    bench: ComponentId,
    controller: Controller,
    dq: NetId,
    chip: Ds18b20,
    temperature: Quantity<f64>,
}

/// One DS18B20 with `setup`, at 25 °C from the start.
fn bench(sim: &mut Sim, setup: Setup, rails: Rails) -> Bench {
    let dq = sim.add_net("DQ");
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controller = Controller::on(&mut sim.build(bench), dq);
    let temperature = Quantity::new(sim, 25.0);
    let u1 = sim.add_component("U1", Some("DS18B20"));
    sim.set_rails(u1, rails);
    let chip = add(&mut sim.build(u1), dq, Timing::LONGEST, SERIAL, setup, temperature.clone());
    Bench { bench, controller, dq, chip, temperature }
}

/// A reset, Skip ROM and a function command.
async fn command(controller: Controller, command: u8) {
    assert_eq!(controller.reset().await, Level::Low, "the chip answers the reset");
    controller.write(SKIP_ROM).await;
    controller.write(command).await;
}

/// Read Scratchpad, as the levels of its 72 bits, least significant first.
async fn scratchpad_levels(controller: Controller) -> Vec<Level> {
    command(controller, READ_SCRATCHPAD).await;
    let mut levels = Vec::new();
    for _ in 0..72 {
        levels.push(controller.read_bit().await);
    }
    levels
}

/// Read Scratchpad, as its nine bytes.
async fn scratchpad(controller: Controller) -> [u8; 9] {
    command(controller, READ_SCRATCHPAD).await;
    let mut bytes = [0; 9];
    for byte in &mut bytes {
        *byte = controller.read().await;
    }
    bytes
}

/// Convert T, then wait until `at` without slots.
async fn convert(controller: Controller, at: Time) {
    command(controller, CONVERT_T).await;
    controller.cx.until(at).await;
}

fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>, until: Time) -> T {
    assert_eq!(sim.run_until(until), Ok(Stop::Deadline));
    sim.take_result(task).expect("the bench is done")
}

/// The levels of the bits of `bytes`, least significant first, with those
/// set in `unknown` unknown.
fn levels(bytes: &[u8], unknown: &[u8]) -> Vec<Level> {
    let mut levels = Vec::new();
    for (&byte, &unknown) in bytes.iter().zip(unknown) {
        for bit in 0..8 {
            levels.push(match (unknown >> bit & 1, byte >> bit & 1) {
                (1, _) => Level::Unknown,
                (_, 1) => Level::High,
                _ => Level::Low,
            });
        }
    }
    levels
}

const fn ms(ms: u64) -> Time {
    Time::from_ms(ms)
}

/// Read ROM sends family code 28h, the serial number and their CRC.
///
/// 64-Bit Lasered ROM Code and figure 8.
#[test]
fn the_rom_code_has_family_code_28h_and_its_crc() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, chip, .. } = bench(&mut sim, SETUP, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        controller.reset().await;
        controller.write(READ_ROM).await;
        let mut code = [0; 8];
        for byte in &mut code {
            *byte = controller.read().await;
        }
        code
    });
    let code = finish(&mut sim, &task, ms(10));
    assert_eq!(code, chip.rom());
    assert_eq!(code[..7], [0x28, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06]);
    assert_eq!(code[7], crc(&code[..7]));
}

/// The scratchpad powers up as figure 9 gives it.
///
/// The temperature register is +85 °C (table 1), TH, TL and the
/// configuration register come from the EEPROM, byte 5 is FFh, byte 7 10h,
/// and byte 8 the CRC of the others (CRC Generation). Byte 6 is reserved,
/// and the test gives it.
#[test]
fn the_scratchpad_powers_up_as_figure_9_gives_it() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    let task = sim.build(bench).spawn(move |_| scratchpad(controller));
    let bytes = finish(&mut sim, &task, ms(10));
    assert_eq!(bytes[..8], [0x50, 0x05, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10]);
    assert_eq!(bytes[8], crc(&bytes[..8]));
}

/// The temperature register holds twelve bits in two's complement.
///
/// Figure 4 and table 1, at 12-bit resolution.
#[test]
fn the_temperature_register_holds_table_1s_codes() {
    let cases =
        [(125.0, 0x07D0), (25.0625, 0x0191), (-10.125, 0xFF5E), (-0.5, 0xFFF8), (-55.0, 0xFC90)];
    for (celsius, code) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let Bench { bench, controller, temperature, .. } = bench(&mut sim, SETUP, rails);
        temperature.set(&mut sim, Time::from_ns(1), celsius);
        let task = sim.build(bench).spawn(move |_| async move {
            convert(controller, ms(800)).await;
            scratchpad(controller).await
        });
        let bytes = finish(&mut sim, &task, ms(900));
        assert_eq!(u16::from_le_bytes([bytes[0], bytes[1]]), code, "{celsius} °C");
        assert_eq!(bytes[8], crc(&bytes[..8]));
    }
}

/// Read slots after Convert T give 0 until tCONV is over, then 1.
///
/// Convert T [44h]: "the DS18B20 will respond by transmitting a 0 while the
/// temperature conversion is in progress and a 1 when the conversion is
/// done". Table 2: tCONV at 12 bits is 750 ms at most, which the model
/// takes.
#[test]
fn convert_t_reads_0_until_tconv_is_over_then_1() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        command(controller, CONVERT_T).await;
        let started = cx.now();
        cx.until(started + ms(749)).await;
        let before = controller.read_bit().await;
        cx.until(started + ms(751)).await;
        (before, controller.read_bit().await)
    });
    assert_eq!(finish(&mut sim, &task, ms(800)), (Level::Low, Level::High));
}

/// At 9 bits a conversion takes tCONV/8, and bits 2 to 0 are undefined.
///
/// Table 2 and Operation—Measuring Temperature: "for 9-bit resolution
/// bits 2, 1, and 0 are undefined". The CRC bits they reach are unknown
/// too.
#[test]
fn at_9_bits_conversion_takes_tconv_over_8_and_bits_2_to_0_are_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, temperature, .. } = bench(
        &mut sim,
        Setup { eeprom: Memory { config: BITS_9, ..SETUP.eeprom }, ..SETUP },
        rails,
    );
    temperature.set(&mut sim, Time::from_ns(1), 25.5);
    let task = sim.build(bench).spawn(move |cx| async move {
        command(controller, CONVERT_T).await;
        let started = cx.now();
        cx.until(started + Time::from_us(93_700)).await;
        let before = controller.read_bit().await;
        cx.until(started + Time::from_us(93_800)).await;
        let after = controller.read_bit().await;
        (before, after, scratchpad_levels(controller).await)
    });
    let (before, after, read) = finish(&mut sim, &task, ms(200));
    assert_eq!((before, after), (Level::Low, Level::High));
    assert_eq!(read[..16], levels(&[0x98, 0x01], &[0x07, 0x00]));
    assert!(read[64..].contains(&Level::Unknown), "the CRC depends on bits 2 to 0");
}

/// A temperature between steps reads with the bits that differ unknown.
///
/// Operation—Measuring Temperature gives the resolution, 0.0625 °C at 12
/// bits, but not which way the chip rounds.
#[test]
fn a_temperature_between_steps_reads_with_the_differing_bits_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, temperature, .. } = bench(&mut sim, SETUP, rails);
    temperature.set(&mut sim, Time::from_ns(1), 25.03);
    let task = sim.build(bench).spawn(move |_| async move {
        convert(controller, ms(800)).await;
        scratchpad_levels(controller).await
    });
    let read = finish(&mut sim, &task, ms(900));
    assert_eq!(read[..16], levels(&[0x90, 0x01], &[0x01, 0x00]));
}

/// A temperature that changes during a conversion reads with the bits
/// that differ unknown.
///
/// The data sheet does not say when in tCONV the chip measures.
#[test]
fn a_temperature_that_changes_during_a_conversion_reads_as_unknown_bits() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, temperature, .. } = bench(&mut sim, SETUP, rails);
    temperature.set(&mut sim, ms(300), 26.0);
    let task = sim.build(bench).spawn(move |_| async move {
        convert(controller, ms(800)).await;
        scratchpad_levels(controller).await
    });
    let read = finish(&mut sim, &task, ms(900));
    // 25 °C is 0190h and 26 °C 01A0h.
    assert_eq!(read[..16], levels(&[0x90, 0x01], &[0x30, 0x00]));
}

/// Write Scratchpad writes TH, TL and the configuration register.
///
/// Write Scratchpad [4Eh], figure 10 and Configuration Register: bit 7 and bits
/// 4 to 0 of the configuration register "cannot be overwritten".
#[test]
fn write_scratchpad_writes_th_tl_and_the_resolution_bits() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        command(controller, WRITE_SCRATCHPAD).await;
        for byte in [0x20, 0xF0, 0xC0] {
            controller.write(byte).await;
        }
        scratchpad(controller).await
    });
    let bytes = finish(&mut sim, &task, ms(20));
    assert_eq!(bytes[2..5], [0x20, 0xF0, 0x5F]);
}

/// Copy Scratchpad writes the EEPROM once tWR is over.
///
/// Copy Scratchpad [48h] and figure 14: read slots give 0 while the copy runs
/// and 1 after. AC Electrical Characteristics–NV Memory: tWR is 10 ms at most,
/// which the model takes.
#[test]
fn copy_scratchpad_writes_the_eeprom_after_twr() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, chip, .. } = bench(&mut sim, SETUP, rails);
    let task = sim.build(bench).spawn(move |cx| async move {
        command(controller, WRITE_SCRATCHPAD).await;
        for byte in [0x20, 0xF0, BITS_9] {
            controller.write(byte).await;
        }
        command(controller, COPY_SCRATCHPAD).await;
        let started = cx.now();
        cx.until(started + Time::from_us(9_900)).await;
        let before = controller.read_bit().await;
        cx.until(started + Time::from_us(10_100)).await;
        (before, controller.read_bit().await)
    });
    assert_eq!(finish(&mut sim, &task, ms(20)), (Level::Low, Level::High));
    assert_eq!(chip.eeprom(&mut sim), Memory { th: 0x20, tl: 0xF0, config: BITS_9 });
}

/// Recall E2 puts the EEPROM's TH, TL and configuration in the scratchpad.
///
/// Recall E2 [B8h].
#[test]
fn recall_e2_puts_the_eeprom_back_in_the_scratchpad() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        command(controller, WRITE_SCRATCHPAD).await;
        for byte in [0x20, 0xF0, BITS_9] {
            controller.write(byte).await;
        }
        command(controller, RECALL_E2).await;
        scratchpad(controller).await
    });
    assert_eq!(finish(&mut sim, &task, ms(20))[2..5], [0x4B, 0x46, BITS_12]);
}

/// A read slot after Recall E2 is undefined.
///
/// Recall E2 [B8h]: read slots give 0 "while the recall is in progress",
/// for a time the data sheet does not give.
#[test]
fn a_read_slot_after_recall_e2_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    sim.build(bench).spawn(move |_| async move {
        command(controller, RECALL_E2).await;
        controller.read_bit().await;
    });
    let what = "a read slot after DS18B20 Recall E2, which takes a time the data sheet does \
                not give";
    assert_eq!(sim.run_until(ms(10)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// Read Power Supply sends a 1 from a chip powered on VDD.
///
/// Read Power Supply [B4h]: "externally powered DS18B20s will let the bus
/// remain high".
#[test]
fn read_power_supply_sends_1_on_vdd() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    let task = sim.build(bench).spawn(move |_| async move {
        command(controller, READ_POWER_SUPPLY).await;
        controller.read_bit().await
    });
    assert_eq!(finish(&mut sim, &task, ms(10)), Level::High);
}

/// Alarm Search finds the chips whose last conversion was at most TL or at
/// least TH.
///
/// Operation—Alarm Signaling: bits 11 to 4 of the temperature are compared
/// with TH and TL, and the alarm holds if "lower than or equal to TL or
/// higher than or equal to TH".
#[test]
fn alarm_search_finds_the_chips_at_or_beyond_th_or_tl() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let dq = sim.add_net("DQ");
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controller = Controller::on(&mut sim.build(bench), dq);
    let chips: Vec<_> = [(1, 20.0), (2, 30.9), (3, 31.0), (4, 10.0), (5, 9.5)]
        .into_iter()
        .map(|(serial, celsius)| {
            let setup = Setup { eeprom: Memory { th: 31, tl: 10, config: BITS_12 }, ..SETUP };
            let rom_serial = [serial, 0, 0, 0, 0, 0];
            let temperature = Quantity::new(&sim, celsius);
            let chip = sim.add_component(format!("U{serial}"), Some("DS18B20"));
            sim.set_rails(chip, rails);
            add(&mut sim.build(chip), dq, Timing::LONGEST, rom_serial, setup, temperature).rom()
        })
        .collect();
    let task = sim.build(bench).spawn(move |_| async move {
        convert(controller, ms(800)).await;
        search(controller, ALARM_SEARCH).await
    });
    let mut found = finish(&mut sim, &task, ms(900));
    found.sort_unstable();
    assert_eq!(found, [chips[2], chips[3], chips[4]]);
}

/// Alarm Search before the first conversion is undefined.
///
/// The data sheet gives the alarm flag no power-up value.
#[test]
fn alarm_search_before_a_conversion_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    sim.build(bench).spawn(move |_| search(controller, ALARM_SEARCH));
    let what = "the DS18B20's alarm flag, before a conversion has set it either way";
    assert_eq!(sim.run_until(ms(10)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// Match ROM picks one of several chips that convert together.
///
/// Skip ROM [CCh]: Skip ROM and Convert T make all DS18B20s convert at
/// once. Match Rom [55h] then reads one.
#[test]
fn chips_convert_together_and_match_rom_reads_one() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, dq, .. } = bench(&mut sim, SETUP, rails);
    let temperature = Quantity::new(&sim, -10.125);
    let u2 = sim.add_component("U2", Some("DS18B20"));
    sim.set_rails(u2, rails);
    let rom = add(&mut sim.build(u2), dq, Timing::LONGEST, [9; 6], SETUP, temperature).rom();
    let task = sim.build(bench).spawn(move |_| async move {
        convert(controller, ms(800)).await;
        controller.reset().await;
        controller.write(MATCH_ROM).await;
        for byte in rom {
            controller.write(byte).await;
        }
        controller.write(READ_SCRATCHPAD).await;
        [controller.read().await, controller.read().await]
    });
    assert_eq!(finish(&mut sim, &task, ms(900)), [0x5E, 0xFF]);
}

/// A reset before Write Scratchpad has its three bytes is undefined.
///
/// Write Scratchpad [4Eh]: "All three bytes MUST be written before the
/// master issues a reset, or the data may be corrupted."
#[test]
fn a_reset_in_write_scratchpad_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    sim.build(bench).spawn(move |_| async move {
        command(controller, WRITE_SCRATCHPAD).await;
        controller.write(0x20).await;
        controller.reset().await;
    });
    let what = "a reset before DS18B20 Write Scratchpad had its three bytes";
    assert_eq!(sim.run_until(ms(10)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// A tenth byte of Read Scratchpad is undefined.
///
/// Read Scratchpad [BEh]: the transfer "continues through the scratchpad
/// until the 9th byte (byte 8 – CRC) is read". What follows, the data
/// sheet does not say.
#[test]
fn a_slot_after_the_ninth_byte_of_read_scratchpad_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    sim.build(bench).spawn(move |_| async move {
        scratchpad(controller).await;
        controller.read_bit().await;
    });
    let what = "a slot after a DS18B20 function command was over";
    assert_eq!(sim.run_until(ms(10)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// Convert T while a conversion runs is undefined.
///
/// Figure 14 has a function command start only once the last is over.
#[test]
fn convert_t_while_a_conversion_runs_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    sim.build(bench).spawn(move |_| async move {
        command(controller, CONVERT_T).await;
        command(controller, CONVERT_T).await;
    });
    let what = "a DS18B20 command while it converts or copies";
    assert_eq!(sim.run_until(ms(10)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// A temperature outside the operating range is undefined.
///
/// Absolute Maximum Ratings: the operating range is -55 °C to +125 °C.
#[test]
fn a_temperature_outside_the_operating_range_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, temperature, .. } = bench(&mut sim, SETUP, rails);
    temperature.set(&mut sim, Time::from_ns(1), 130.0);
    sim.build(bench).spawn(move |_| async move {
        convert(controller, ms(800)).await;
        scratchpad(controller).await;
    });
    let what = "a DS18B20 temperature outside its operating range";
    assert_eq!(sim.run_until(ms(900)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// A function command the chip does not have is undefined.
///
/// Table 3 lists six.
#[test]
fn an_unknown_function_command_is_undefined() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    sim.build(bench).spawn(move |_| command(controller, 0xAA));
    let what = "a function command the DS18B20 does not have";
    assert_eq!(sim.run_until(ms(10)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// The bus timing is checked with the DS18B20's names.
///
/// AC Electrical Characteristics: tRSTH is 480 µs at least.
#[test]
fn bus_findings_name_the_ds18b20() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.allow(microsim_core::FindingKind::PulseDuration);
    let Bench { bench, controller, .. } = bench(&mut sim, SETUP, rails);
    let hasty = Controller {
        slots: onewire::testing::Slots { reset_high: Time::from_us(400), ..controller.slots },
        ..controller
    };
    let task = sim.build(bench).spawn(move |_| async move {
        hasty.reset().await;
        hasty.write(SKIP_ROM).await;
    });
    finish(&mut sim, &task, ms(10));
    let by: Vec<_> = sim.findings().iter().map(|finding| finding.by).collect();
    assert_eq!(by, ["tRSTH, reset to the first slot"]);
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("DS18B20".into()) }
}

/// `fault` as U1 stops the run with it.
fn in_u1(fault: ComponentFault) -> Fault {
    Fault::Component { component: u1(), fault }
}

/// A DS18B20 built by its description, with [`SETUP`], on a supply that can be
/// switched, and the handles of its controller and of the chip.
fn described(description: &'static Description) -> (testing::Bench, Controller, Ds18b20) {
    let mut bench = testing::Bench::new(description, Some(&SETUP.contents()));
    let dq = bench.pin("DQ");
    let controller = Controller::on(&mut bench.sim.build(bench.component), dq);
    let chip = bench.part.handle::<Ds18b20>().unwrap().clone();
    (bench, controller, chip)
}

/// The scratchpad is as with [`add`].
#[test]
fn a_described_part_has_the_eeprom_of_its_contents() {
    for description in [&DS18B20, &DS18B20Z, &DS18B20U] {
        let (mut bench, controller, chip) = described(description);
        let task = bench.sim.build(bench.component).spawn(move |_| scratchpad(controller));
        assert_eq!(bench.finish(&task)[2..7], [0x4B, 0x46, BITS_12, 0xFF, 0x0C]);
        assert_eq!(chip.eeprom(&mut bench.sim), SETUP.eeprom);
    }
}

/// The ROM code of the described part `reference` on a simulation with `seed`,
/// with the parameter `serial` if one is given.
fn described_rom(seed: u64, reference: &str, serial: Option<&str>) -> [u8; 8] {
    let mut sim = Sim::with_seed(seed);
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
    let column = DS18B20.column(reference, &wiring, &sim).unwrap();
    let mut parameters = Parameters::new(DS18B20.parameters(column));
    if let Some(serial) = serial {
        parameters = parameters.param("serial", serial).unwrap();
    }
    let contents = SETUP.contents();
    let part = DS18B20
        .place(&mut sim, reference, "DS18B20", &wiring, &parameters, Some(&contents))
        .unwrap();
    part.handle::<Ds18b20>().unwrap().rom()
}

/// 64-Bit Lasered ROM Code: "The next 48 bits contain a unique serial number",
/// after the family code 28h.
#[test]
fn a_described_part_has_the_serial_number_it_is_given() {
    assert_eq!(described_rom(1, "U1", Some("060504030201")), onewire::rom(0x28, SERIAL));
}

/// 64-Bit Lasered ROM Code: "Each DS18B20 contains a unique 64–bit code".
#[test]
fn described_parts_without_a_serial_number_differ_and_repeat_with_the_seed() {
    let rom = described_rom(1, "U1", None);
    assert_eq!(rom[0], 0x28);
    assert_eq!(described_rom(1, "U1", None), rom);
    assert_ne!(described_rom(1, "U2", None), rom);
    assert_ne!(described_rom(2, "U1", None), rom);
}

/// Figure 10: bit 7 of the configuration register is 0 and bits 4 to 0 are 1,
/// whatever is written.
#[test]
fn contents_do_not_change_the_fixed_bits_of_the_configuration_register() {
    let mut contents = SETUP.contents();
    contents[2] = 0xA0;
    assert_eq!(Setup::of(&contents).eeprom.config, 0x3F);
}

/// Pin Description.
#[test]
fn the_packages_have_their_pins_where_the_datasheet_has_them() {
    let pins = |description: &Description, name| {
        1 + description.pins.iter().position(|&pin| pin == name).unwrap()
    };
    for (description, vdd, dq, gnd) in
        [(&DS18B20Z, 3, 4, 5), (&DS18B20U, 8, 1, 4), (&DS18B20, 3, 2, 1)]
    {
        assert_eq!(["VDD", "DQ", "GND"].map(|pin| pins(description, pin)), [vdd, dq, gnd]);
    }
}

#[test]
fn a_test_sets_the_temperature_of_a_described_part_while_it_runs() {
    let (mut bench, controller, chip) = described(&DS18B20);
    chip.set_temperature(&mut bench.sim, 25.0625);
    let task = bench.sim.build(bench.component).spawn(move |_| async move {
        convert(controller, ms(800)).await;
        let before = scratchpad(controller).await;
        controller.cx.until(ms(1000)).await;
        convert(controller, ms(1800)).await;
        [before, scratchpad(controller).await].map(|bytes| [bytes[0], bytes[1]])
    });
    bench.run(ms(900));
    chip.set_temperature(&mut bench.sim, -10.125);
    bench.run(ms(1000));
    // Table 1.
    assert_eq!(bench.sim.take_result(&task), Some([[0x91, 0x01], [0x5E, 0xFF]]));
}

#[test]
fn a_temperature_that_nobody_set_stops_the_run() {
    let (mut bench, controller, _) = described(&DS18B20);
    bench.sim.build(bench.component).spawn(move |_| async move {
        convert(controller, ms(800)).await;
        scratchpad(controller).await;
    });
    let what = "the temperature of a DS18B20 for which the test has set none";
    assert_eq!(bench.sim.run_until(ms(900)), Err(in_u1(ComponentFault::Undefined { what })));
}

/// Memory: the EEPROM's data "is retained when the device is powered down; at
/// power-up the EEPROM data is reloaded into the corresponding scratchpad
/// locations". TH was written to the scratchpad alone, and is lost.
#[test]
fn a_loss_of_power_loses_the_scratchpad_and_keeps_the_eeprom() {
    let (mut bench, controller, _) = described(&DS18B20);
    let task = bench.sim.build(bench.component).spawn(move |cx| async move {
        command(controller, WRITE_SCRATCHPAD).await;
        for byte in [0x20, 0xF0, BITS_9] {
            controller.write(byte).await;
        }
        command(controller, COPY_SCRATCHPAD).await;
        cx.until(ms(20)).await;
        command(controller, WRITE_SCRATCHPAD).await;
        for byte in [0x33, 0xF0, BITS_9] {
            controller.write(byte).await;
        }
        cx.until(ms(35)).await;
        scratchpad(controller).await
    });
    bench.run(ms(30));
    bench.power(false);
    bench.run(ms(2));
    bench.power(true);
    let bytes = bench.finish(&task);
    assert_eq!(bytes[..5], [0x50, 0x05, 0x20, 0xF0, BITS_9]);
}

/// Copy Scratchpad takes tWR, 10 ms at most. The data sheet does not say what
/// the EEPROM holds if the power goes before.
#[test]
fn a_copy_that_a_loss_of_power_cuts_short_stops_the_run() {
    let (mut bench, controller, _) = described(&DS18B20);
    bench.sim.build(bench.component).spawn(move |_| command(controller, COPY_SCRATCHPAD));
    bench.run(ms(8));
    bench.power(false);
    bench.run(ms(20));
    bench.power(true);
    let what = "a DS18B20 copy to the EEPROM that a loss of power cut short";
    let stopped = bench.sim.run_until(ms(30));
    assert_eq!(stopped, Err(in_u1(ComponentFault::Unmodelled { what })));
}
