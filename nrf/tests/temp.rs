//! TEMP. 4413_417 v1.11 section 6.28.

use microsim_asm::thumb_asm;
use microsim_core::Fault;
use microsim_core::chip::{Die, Wiring};
use microsim_core::peripheral::Reset;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Sim, Time};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_nrf::blueprint::blueprint;
use microsim_nrf::nrf52840::{Config, Standalone, device};

use crate::chip::{Bus, idle, idle_of, wait};

const TEMP: u32 = 0x4000_C000;
const START: u32 = TEMP;
const STOP: u32 = TEMP + 0x004;
const DATARDY: u32 = TEMP + 0x100;
const INTENSET: u32 = TEMP + 0x304;
const RESULT: u32 = TEMP + 0x508;
const A0: u32 = TEMP + 0x520;

fn at(celsius: f64) -> Standalone {
    idle_of(Config::new(device()).part("nRF52840-QIAA-F").temperature(celsius))
}

/// Check that the time that passes stops the run, for a reason with `why`.
#[track_caller]
fn faults(mcu: &mut Standalone, why: &str) {
    let end = mcu.now() + Time::from_us(50);
    let error: Fault = mcu.advance_to(end).unwrap_err();
    assert!(error.to_string().contains(why), "{error}");
}

/// Section 6.28.2.1: tTEMP is 36 µs.
#[test]
fn a_measurement_takes_36_us() {
    let mut mcu = at(25.0);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_ns(35_900));
    assert_eq!(mcu.get(DATARDY), 0);
    wait(&mut mcu, Time::from_ns(200));
    assert_eq!([mcu.get(DATARDY), mcu.get(RESULT)], [1, 100]);
}

/// Section 6.28.1.6: "Die temperature in °C, 2's complement format, 0.25 °C
/// steps."
#[test]
fn the_result_is_in_quarters_of_a_degree() {
    for (celsius, result) in [(21.5, 86), (21.6, 86), (21.7, 87), (-0.25, -1), (-40.0, -160)] {
        let mut mcu = at(celsius);
        mcu.set(START, 1);
        wait(&mut mcu, Time::from_us(40));
        assert_eq!(mcu.get(RESULT) as i32, result, "{celsius}");
    }
}

/// Section 6.28.1.4: DATARDY is bit 0 of INTENSET, of interrupt 12.
#[test]
fn the_end_of_a_measurement_requests_the_interrupt() {
    let mut mcu = at(25.0);
    mcu.set(INTENSET, 1);
    mcu.set(START, 1);
    assert!(!mcu.requested(12));
    wait(&mut mcu, Time::from_us(40));
    assert!(mcu.requested(12));
}

/// Section 6.28: "TEMP only supports one-shot operation".
#[test]
fn each_measurement_is_started_by_itself() {
    let mut mcu = at(25.0);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(40));
    mcu.set(DATARDY, 0);
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(mcu.get(DATARDY), 0);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(40));
    assert_eq!(mcu.get(DATARDY), 1);
}

/// Section 6.28.1.2.
#[test]
fn a_stopped_measurement_has_no_result() {
    let mut mcu = at(25.0);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(20));
    mcu.set(STOP, 1);
    wait(&mut mcu, Time::from_us(50));
    assert_eq!([mcu.get(DATARDY), mcu.get(RESULT)], [0, 0]);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(40));
    assert_eq!(mcu.get(DATARDY), 1);
}

#[test]
fn a_start_during_a_measurement_is_a_fault() {
    let mut mcu = at(25.0);
    mcu.set(START, 1);
    let text = mcu.try_set(START, 1).unwrap_err().to_string();
    assert!(text.contains("a START of the TEMP while it measures"), "{text}");
}

#[test]
fn a_measurement_needs_a_temperature_in_the_range_of_the_sensor() {
    let mut mcu = idle();
    mcu.set(START, 1);
    faults(&mut mcu, "without a temperature for it to measure");
    // Section 6.28.2.1: TTEMP,RANGE is -40 to 85 °C.
    for celsius in [-40.5, 85.5] {
        let mut mcu = at(celsius);
        mcu.set(START, 1);
        faults(&mut mcu, "outside the sensor's range");
    }
}

/// Sections 6.28.1.7 to 6.28.1.23, and 4413_679 v1.4 section 3.4, erratum 66:
/// "TEMP module returns out of spec temperature readings" until firmware has
/// copied the coefficients from the FICR.
#[test]
fn the_sensor_needs_the_coefficients_of_the_ficr() {
    let config = Config::new(device()).part("nRF52840-QIAA-F").temperature(30.0);
    let mut mcu = idle_of(config.ficr("TEMP_A0", 0x330).ficr("TEMP_T4", 0x51));
    assert_eq!(mcu.get(A0), 0x326);
    let text = mcu.try_set(START, 1).unwrap_err().to_string();
    assert!(text.contains("other coefficients than the FICR's"), "{text}");

    // The FICR has T0 right after B5, the TEMP has a gap there.
    let offsets = (0x520..=0x534).chain(0x540..=0x554).chain(0x560..=0x570);
    for (n, offset) in offsets.filter(|offset| offset % 4 == 0).enumerate() {
        let value = mcu.get(0x1000_0404 + 4 * n as u32);
        mcu.set(TEMP + offset, value);
        assert_eq!(mcu.get(TEMP + offset), value);
    }
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(40));
    assert_eq!(mcu.get(RESULT), 120);

    mcu.reset(Reset::Software).unwrap();
    assert_eq!([mcu.get(A0), mcu.get(RESULT)], [0x326, 0]);
}

#[test]
fn reserved_bits_of_the_coefficients_are_a_fault() {
    for (offset, bits) in [(0x520, 0xFFF), (0x540, 0x3FFF), (0x570, 0xFF)] {
        let mut mcu = idle();
        mcu.set(TEMP + offset, bits);
        let text = mcu.try_set(TEMP + offset, bits + 1).unwrap_err().to_string();
        assert!(text.contains("a reserved bit of a coefficient"), "{text}");
    }
}

/// Measures, and drives P0.13 high if the die is at 30 °C.
const THERMOSTAT: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .word 0x20040000, main
        .thumb_func
    main:
        ldr r0, =0x4000C000
        ldr r1, =0x50000000
        movs r2, #1
        lsls r3, r2, #13
        str r3, [r1, #0x518]
        str r2, [r0]
    wait:
        ldr r4, [r0, #0x100]
        cmp r4, #0
        beq wait
        ldr r4, [r0, #0x508]
        cmp r4, #120
        bne .
        str r3, [r1, #0x508]
        b .
    "
);

#[test]
fn a_part_built_by_name_measures_the_temperature_of_its_die() {
    let mut sim = Sim::new();
    let (rails, pin) = (sim.supply_add("VDD", "GND", 3.0), sim.net_add("P0.13"));
    let pads = [("P0.13".to_owned(), pin)].into();
    let wiring = Wiring { rails: Some(rails), pads, ..Wiring::default() };
    let blueprint = blueprint(device(), "nRF52840-QIAA-F").unwrap();
    let firmware = elf_parse(THERMOSTAT, EM_ARM).unwrap();
    let part = blueprint.build("U1", wiring, &firmware, &mut sim).unwrap();
    part.handle::<Die>().unwrap().temperature_set(&mut sim, 30.0);
    sim.run_until(Time::from_us(30)).unwrap();
    assert_eq!(sim.nets().level(pin), Level::Low);
    sim.run_until(Time::from_us(50)).unwrap();
    assert_eq!(sim.nets().level(pin), Level::High);
}
