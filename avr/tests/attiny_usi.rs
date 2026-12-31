//! Firmware for the ATtiny2313A, 4313, 24A, 44A, 84A, 25, 45, 85, 261A, 461A
//! and 861A from outside: C compiled by avr-gcc that uses the USI for SPI and
//! as a two-wire slave, tested at the pins.
//!
//! The programs are `tests/firmware/attiny-spi.c` and `attiny-two-wire.c`,
//! which say what each does.

use microsim_avr::chip::{Config, Standalone, Stop};
use microsim_avr::{
    Device, attiny24a, attiny25, attiny44a, attiny45, attiny84a, attiny85, attiny261a, attiny461a,
    attiny861a, attiny2313a, attiny4313,
};
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{TaskCx, Time};
use microsim_core::units::Voltage;
use microsim_loader::{EM_AVR, elf_parse};
use microsim_proto::i2c;
use microsim_proto::i2c::testing::Controller;

/// A chip and the pins that the programs use on it.
#[derive(Clone, Copy)]
struct Chip {
    device: fn() -> &'static Device,
    clock: &'static str,
    /// The data in of SPI's three-wire mode is not used.
    data_out: &'static str,
    sda: &'static str,
    select: &'static str,
    oc0a: &'static str,
    voltage: &'static str,
    /// From bit 3, or the highest that the chip shows, to bit 0.
    leds: &'static [&'static str],
}

/// DS40002269A tables 10-3 and 10-7.
const ATTINY84A: Chip = Chip {
    device: attiny84a::device,
    clock: "PA4",
    data_out: "PA5",
    sda: "PA6",
    select: "PA7",
    oc0a: "PB2",
    voltage: "PA0",
    leds: &["PA3", "PA2", "PA1", "PA0"],
};

/// Doc2586Q table 10-3.
const ATTINY85: Chip = Chip {
    device: attiny85::device,
    clock: "PB2",
    data_out: "PB1",
    sda: "PB0",
    select: "PB3",
    oc0a: "PB0",
    voltage: "PB4",
    leds: &["PB4", "PB3", "PB1"],
};

/// Doc8246B table 10-5. It has no ADC, so that only the two-wire program is
/// built for it.
const ATTINY4313: Chip = Chip {
    device: attiny4313::device,
    clock: "PB7",
    data_out: "PB6",
    sda: "PB5",
    select: "PB4",
    oc0a: "PB2",
    voltage: "",
    leds: &["PB3", "PB2", "PB1", "PB0"],
};

/// Doc8197C table 10-6. Its Timer/Counter0 has no OC0A, so that only the
/// two-wire program is built for it.
const ATTINY861A: Chip = Chip {
    device: attiny861a::device,
    clock: "PB2",
    data_out: "PB1",
    sda: "PB0",
    select: "",
    oc0a: "",
    voltage: "",
    leds: &["PB6", "PB5", "PB4", "PB3"],
};

/// The chips that the program for SPI is built for.
const CHIPS: [Chip; 6] = [
    Chip { device: attiny24a::device, ..ATTINY84A },
    Chip { device: attiny44a::device, ..ATTINY84A },
    ATTINY84A,
    Chip { device: attiny25::device, ..ATTINY85 },
    Chip { device: attiny45::device, ..ATTINY85 },
    ATTINY85,
];

/// The chip on its 8 MHz oscillator, undivided, with its build of the program
/// `name`.
fn load(chip: Chip, name: &str) -> Standalone {
    let device = (chip.device)();
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware");
    let chip = device.name.to_lowercase();
    let elf = std::fs::read(format!("{dir}/{chip}-{name}.elf")).unwrap();
    let mut mcu = Standalone::new(Config::new(device).unprogram("CKDIV8")).unwrap();
    mcu.load(&elf_parse(&elf, EM_AVR).unwrap()).unwrap();
    mcu
}

/// The rising or the falling edges of a pin that has been at the other level.
fn edges(mcu: &Standalone, pin: &str, to: Level) -> Vec<Time> {
    let history = mcu.nets().history(mcu.pad(pin).unwrap());
    let from = if to == Level::High { Level::Low } else { Level::High };
    let pairs = history.windows(2).filter(|pair| (pair[0].1, pair[1].1) == (from, to));
    pairs.map(|pair| pair[1].0).collect()
}

/// The level of a pin at `time`.
fn level_at(mcu: &Standalone, pin: &str, time: Time) -> Level {
    let history = mcu.nets().history(mcu.pad(pin).unwrap());
    history.iter().rev().find(|&&(at, _)| at <= time).unwrap().1
}

/// The words sent while the select is low, from the data at the clock's rising
/// edges, with the time at which each begins.
fn words(mcu: &Standalone, chip: Chip) -> Vec<(Time, u16)> {
    let clocks = edges(mcu, chip.clock, Level::High);
    let starts = edges(mcu, chip.select, Level::Low);
    let ends = edges(mcu, chip.select, Level::High);
    let word = |(&start, &end): (&Time, &Time)| {
        let within: Vec<_> = clocks.iter().filter(|&&at| start < at && at < end).collect();
        assert_eq!(within.len(), 16, "{start}");
        let bits = within.iter().map(|&&at| level_at(mcu, chip.data_out, at).bit().unwrap());
        (start, bits.fold(0, |word, bit| word << 1 | u16::from(bit)))
    };
    starts.iter().zip(&ends).map(word).collect()
}

/// DS40002269A section 16.8.1 and doc2586Q section 17.11.1: "ADC = VIN * 1024 /
/// VREF", here of VCC. Section 11.7.2: Timer/Counter0 in CTC mode with OCR0A =
/// 124 and a clock of 125 kHz matches every millisecond, toggles OC0A and, with
/// table 16-7's ADTS = 011, starts a conversion.
#[test]
fn a_voltage_is_sampled_every_millisecond_and_sent_over_spi() {
    for chip in CHIPS {
        voltage_sample(chip);
    }
}

fn voltage_sample(chip: Chip) {
    let mut mcu = load(chip, "spi");
    mcu.volts_set(Voltage::from_volts(5));
    let voltage = mcu.pad(chip.voltage).unwrap();
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let source = bench.driver_add(voltage, Electrical::PLACEHOLDER);
    mcu.drive(source, Drive::Voltage(Voltage::from_mv(1_250)));
    assert_eq!(mcu.run_until(Time::from_us(75_500)), Ok(Stop::Deadline));
    mcu.drive(source, Drive::Voltage(Voltage::from_mv(3_750)));
    assert_eq!(mcu.run_until(Time::from_us(85_500)), Ok(Stop::Deadline));

    let mut toggles = edges(&mcu, chip.oc0a, Level::High);
    toggles.extend(edges(&mcu, chip.oc0a, Level::Low));
    toggles.sort();
    let words = words(&mcu, chip);
    assert_eq!(words.len(), 20);
    assert_eq!(toggles.len(), 20);
    // From the start-up time of 64 ms and 8000 cycles of the oscillator, whose
    // frequency each run draws within its tolerance.
    let cycle = (toggles[19] - toggles[0]).as_ps() as f64 / (19.0 * 8000.0);
    let cycles = |from: Time, to: Time| (to - from).as_ps() as f64 / cycle;
    for pair in toggles.windows(2) {
        assert!((cycles(pair[0], pair[1]) - 8000.0).abs() < 0.01, "{toggles:?}");
    }
    for (&toggle, &(start, word)) in toggles.iter().zip(&words) {
        assert_eq!(word, if toggle < Time::from_us(75_500) { 256 } else { 768 }, "{toggle}");
        // Table 16-1: an auto triggered conversion takes 13.5 cycles of the
        // ADC's clock, of 64 of the CPU's, and the first one 25. Then comes the
        // interrupt.
        let conversion = if toggle == toggles[0] { 25.0 } else { 13.5 } * 64.0;
        let taken = cycles(toggle, start);
        assert!(conversion < taken && taken < conversion + 100.0, "{taken}");
    }
    assert_eq!(mcu.sim.findings(), []);
}

/// Run `session` as the master of a bus with a `device` on it until it ends,
/// and return the chip.
fn two_wire<F>(
    chip: Chip,
    session: impl FnOnce(TaskCx, Controller) -> F + Send + 'static,
) -> Standalone
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut mcu = load(chip, "two-wire");
    let pins = i2c::Pins { scl: mcu.pad(chip.clock).unwrap(), sda: mcu.pad(chip.sda).unwrap() };
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let master = Controller::on(&mut bench, pins);
    let task = bench.spawn(|cx| async move {
        // Past the start-up time after reset.
        cx.delay(Time::from_ms(70)).await;
        session(cx, master).await;
        cx.stop();
    });
    assert_eq!(mcu.run_until(Time::from_ms(200)), Ok(Stop::Requested));
    assert!(mcu.sim.result_take(&task).is_some());
    assert_eq!(mcu.sim.findings(), []);
    mcu
}

const WRITE: u8 = 0x2A << 1;
const READ: u8 = WRITE | 1;

#[test]
fn registers_are_written_and_read_back_over_two_wires() {
    let others = [
        Chip { device: attiny2313a::device, ..ATTINY4313 },
        ATTINY4313,
        Chip { device: attiny261a::device, ..ATTINY861A },
        Chip { device: attiny461a::device, ..ATTINY861A },
        ATTINY861A,
    ];
    for chip in CHIPS.into_iter().chain(others) {
        registers_exchange(chip);
    }
}

fn registers_exchange(chip: Chip) {
    let mcu = two_wire(chip, |_, master| async move {
        master.start().await;
        for byte in [WRITE, 0, 0x5A, 0xC3, 0x18] {
            assert!(master.send(byte).await, "{byte:#04x}");
        }
        master.stop().await;

        master.start().await;
        assert!(master.send(WRITE).await);
        assert!(master.send(1).await);
        // A repeated start.
        master.start().await;
        assert!(master.send(READ).await);
        // Register 3 is 0, and register 0 follows it.
        assert_eq!(master.receive_all(4).await, [0xC3, 0x18, 0x00, 0x5A]);
    });
    let leds: Vec<_> =
        chip.leds.iter().map(|pin| mcu.nets().level(mcu.pad(pin).unwrap())).collect();
    let expected = [Level::High, Level::Low, Level::High, Level::Low];
    assert_eq!(leds, expected[4 - leds.len()..]);
}

/// DS40002269A section 14.3.4, doc2586Q section 15.3.4, doc8246B section 16.3.4
/// and doc8197C section 13.3.4, step 4: "If the slave is not the one the master
/// has addressed, it releases the SCL line and waits for a new start
/// condition."
#[test]
fn another_address_is_not_acknowledged_and_the_next_start_is_seen() {
    for chip in [ATTINY84A, ATTINY85, ATTINY4313, ATTINY861A] {
        two_wire(chip, |_, master| async move {
            master.start().await;
            assert!(!master.send(0x50 << 1).await);
            assert!(!master.send(WRITE).await, "a byte after it is no address");
            master.stop().await;
            master.start().await;
            assert!(master.send(WRITE).await);
            master.stop().await;
        });
    }
}

/// DS40002269A section 14.3.4, doc2586Q section 15.3.4, doc8246B section 16.3.4
/// and doc8197C section 13.3.4, step 2: after a start condition the detector
/// holds SCL low once the master has pulled it low, which "allows the slave to
/// wake up from sleep". The master lets SCL go before the slave is ready, and
/// waits for it.
#[test]
fn a_start_condition_wakes_the_slave_and_the_clock_waits_for_it() {
    for chip in [ATTINY84A, ATTINY85, ATTINY4313, ATTINY861A] {
        let mcu = two_wire(chip, |cx, master| async move {
            cx.drive(master.sda, Drive::Low);
            cx.delay(Time::from_ns(500)).await;
            master.scl(false);
            cx.delay(Time::from_ns(500)).await;
            assert!(master.send(WRITE).await);
            master.stop().await;
        });
        let scl = mcu.nets().history(mcu.pad(chip.clock).unwrap());
        let [_, (fall, Level::Low), (rise, Level::High), ..] = scl[..] else {
            panic!("{scl:?}");
        };
        // The master lets go half a microsecond and a quarter of its period
        // after it has pulled SCL low.
        assert!(rise - fall > Time::from_us(3), "{}", rise - fall);
    }
}
