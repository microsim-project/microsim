//! Tests of the temperature sensor as an input of the comparators: the PY32F030
//! Reference Manual V1.6 sections 15.4.1 and 15.4.3, INMSEL 0101, the
//! PY32F040's V0.2 sections 16.4.1 and 16.4.3, INNSEL 1100, and the PY32F07X's
//! V0.2 section 18.4.5, INNSEL 0111.
//!
//! The sensor has 0.76 V at 30 °C and 2.5 mV more for each degree: PY32F030
//! Datasheet V1.8 table 5-27, PY32F040 Datasheet V1.1 table 5-30 and PY32F072
//! Datasheet V1.3 table 5-29. PCLK runs at 8 MHz, so a cycle is 125 ns.

use microsim_core::sim::{Quantity, Sim};

use super::*;
use crate::{Description, py32f040, py32f072};

/// tSTART(TS), 120 µs at most and 70 µs typical, by the same tables.
const START: u64 = 960;
const TYPICAL_START: u64 = 560;

/// A comparator with a pin against the sensor.
struct Case {
    device: fn() -> &'static Description,
    /// The bits of the clocks of the ADC and the comparators in RCC_APBENR2.
    clocks: u32,
    /// The register and the bit that switch the sensor on.
    sensor: (u32, u32),
    comparator: u32,
    csr: u32,
    pin: &'static str,
}

const F030: Case = Case {
    device,
    clocks: 0b111 << 20,
    sensor: (0x4001_2708, 1 << 23),
    comparator: COMP1,
    csr: PA1 | 5 << 4,
    pin: "PA1",
};

const F040: Case = Case {
    device: py32f040::device,
    clocks: 0b11 << 20 | 1 << 9,
    sensor: (0x4001_2408, 1 << 23),
    comparator: COMP1,
    csr: 4 << 6 | 0b1100 << 2,
    pin: "PA0",
};

const CASES: [Case; 5] = [
    F030,
    Case { comparator: COMP2, csr: PB4 | 5 << 4, pin: "PB4", ..F030 },
    F040,
    Case { comparator: COMP2, csr: 0b1100 << 2, ..F040 },
    Case {
        device: py32f072::device,
        clocks: 0b111 << 20 | 1 << 9,
        comparator: 0x4001_0220,
        csr: 1 << 6 | 7 << 2,
        pin: "PB1",
        ..F040
    },
];

impl Case {
    /// The bench with the clocks on, and the die at a temperature that the test
    /// changes.
    fn bench(&self, celsius: f64) -> (Bench, Quantity<f64>) {
        let sim = Sim::new();
        let temperature = Quantity::new(&sim, celsius);
        let config = Config::new((self.device)()).temperature(temperature.clone());
        (self.within(sim, config), temperature)
    }

    fn within(&self, sim: Sim, config: Config) -> Bench {
        let mut chip = Chip::within(sim, config, COMP1).enable(RCC_APBENR2, self.clocks);
        chip.mcu.set_volts(3.3);
        chip.at(100);
        Bench { chip, sources: BTreeMap::new() }
    }

    /// Switch the sensor and the comparator on, with the pin at `volts`.
    fn start(&self, b: &mut Bench, volts: f64) {
        b.volts(self.pin, volts).put(self.sensor.0, self.sensor.1);
        b.put(self.comparator, self.csr | EN);
    }
}

/// Run for a time, whatever the chip's clock does.
fn run(b: &mut Bench, time: Time) {
    let later = b.mcu.now() + time;
    b.mcu.advance_to(later).unwrap();
}

fn fault(b: &mut Bench) -> String {
    let later = b.mcu.now() + Time::from_us(1);
    b.mcu.advance_to(later).unwrap_err().to_string()
}

/// The pin is at the sensor's 0.81 V of 50 °C.
#[test]
fn a_comparator_follows_the_temperature() {
    for case in &CASES {
        let (mut b, temperature) = case.bench(51.0);
        case.start(&mut b, 0.81);
        b.wait(START);
        assert!(!b.out(case.comparator), "51 degrees C");
        for (celsius, is_high) in [(49.0, true), (51.0, false), (-40.0, true), (110.0, false)] {
            temperature.set_now(&mut b.mcu.sim, celsius);
            b.wait(3);
            assert_eq!(b.out(case.comparator), is_high, "{celsius} degrees C");
        }
        // A step that is set in advance, within a run.
        let step = b.mcu.now() + Time::from_ms(2);
        temperature.set(&mut b.mcu.sim, step, 20.0);
        b.wait(15_990);
        assert!(!b.out(case.comparator));
        b.wait(20);
        assert!(b.out(case.comparator));
        assert_eq!(b.kinds(), []);
    }
}

#[test]
fn a_comparator_on_the_sensor_starts_with_it() {
    for case in &CASES {
        let (mut b, _) = case.bench(30.0);
        b.mcu.sim.allow(FindingKind::Busy);
        case.start(&mut b, 1.0);
        b.wait(TYPICAL_START - 10);
        assert!(!b.out(case.comparator));
        b.wait(20);
        assert!(b.out(case.comparator));
        // Another chip may take longer.
        assert_eq!(b.kinds(), [FindingKind::Busy; 2]);
        b.wait(START - TYPICAL_START);
        assert!(b.out(case.comparator));
        assert_eq!(b.kinds().len(), 2);
    }
}

#[test]
fn a_comparator_on_the_sensor_needs_it_on() {
    for case in &CASES {
        let (mut b, _) = case.bench(30.0);
        b.put(case.comparator, case.csr | EN);
        assert!(fault(&mut b).contains("which the ADC has off"));

        let (mut b, _) = case.bench(30.0);
        case.start(&mut b, 1.0);
        b.wait(START).put(case.sensor.0, 0);
        assert!(fault(&mut b).contains("which the ADC has off"));
    }
}

/// The same datasheets have the junction at -40 to 110 °C in their tables of
/// operating conditions.
#[test]
fn a_comparator_on_the_sensor_needs_a_temperature_within_the_chips_range() {
    for case in &CASES {
        let mut b = case.within(Sim::new(), Config::new((case.device)()));
        case.start(&mut b, 1.0);
        assert!(fault(&mut b).contains("without a temperature"));

        let (mut b, temperature) = case.bench(30.0);
        case.start(&mut b, 1.0);
        b.wait(START);
        temperature.set_now(&mut b.mcu.sim, 111.0);
        assert!(fault(&mut b).contains("outside -40 to 110 degrees C"));
    }
}

#[test]
fn the_sensor_works_again_after_the_supply_was_off() {
    for case in &CASES {
        let (mut b, temperature) = case.bench(30.0);
        b.mcu.sim.allow(FindingKind::Unpowered);
        b.mcu.set_volts(0.0);
        run(&mut b, Time::from_ms(1));
        temperature.set_now(&mut b.mcu.sim, 50.0);
        b.mcu.set_volts(3.3);
        run(&mut b, Time::from_ms(10));
        b.or(RCC_APBENR2, case.clocks);
        case.start(&mut b, 0.8);
        b.wait(START);
        assert!(!b.out(case.comparator));
        b.volts(case.pin, 0.82).wait(3);
        assert!(b.out(case.comparator));
    }
}
