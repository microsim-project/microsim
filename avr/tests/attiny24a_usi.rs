//! Firmware for the ATtiny24A, 44A and 84A from outside: C compiled by avr-gcc
//! that uses the USI for SPI and as a two-wire slave, tested at the pins.
//!
//! The programs are `tests/firmware/attiny-spi.c` and `attiny-two-wire.c`,
//! which say what each does.

use microsim_avr::chip::{Config, Standalone, Stop};
use microsim_avr::{Device, attiny24a, attiny44a, attiny84a};
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{TaskCx, Time};
use microsim_core::units::Voltage;
use microsim_loader::{EM_AVR, elf_parse};
use microsim_proto::i2c;
use microsim_proto::i2c::testing::Controller;

const DEVICES: [fn() -> &'static Device; 3] =
    [attiny24a::device, attiny44a::device, attiny84a::device];

/// The chip on its 8 MHz oscillator, undivided, with its build of the program
/// `name`.
fn load(device: &'static Device, name: &str) -> Standalone {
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

/// The words sent while PA7 is low, from PA5 at PA4's rising edges, with the
/// time at which each begins.
fn words(mcu: &Standalone) -> Vec<(Time, u16)> {
    let clocks = edges(mcu, "PA4", Level::High);
    let starts = edges(mcu, "PA7", Level::Low);
    let ends = edges(mcu, "PA7", Level::High);
    let word = |(&start, &end): (&Time, &Time)| {
        let within: Vec<_> = clocks.iter().filter(|&&at| start < at && at < end).collect();
        assert_eq!(within.len(), 16, "{start}");
        let bits = within.iter().map(|&&at| level_at(mcu, "PA5", at).bit().unwrap());
        (start, bits.fold(0, |word, bit| word << 1 | u16::from(bit)))
    };
    starts.iter().zip(&ends).map(word).collect()
}

/// DS40002269A section 16.8.1: "ADC = VIN * 1024 / VREF", here of VCC.
/// Section 11.7.2: Timer/Counter0 in CTC mode with OCR0A = 124 and a clock of
/// 125 kHz matches every millisecond, toggles OC0A and, with table 16-7's
/// ADTS = 011, starts a conversion.
#[test]
fn a_voltage_is_sampled_every_millisecond_and_sent_over_spi() {
    for device in DEVICES {
        voltage_sample(load(device(), "spi"));
    }
}

fn voltage_sample(mut mcu: Standalone) {
    mcu.volts_set(Voltage::from_volts(5));
    let pa0 = mcu.pad("PA0").unwrap();
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let source = bench.driver_add(pa0, Electrical::PLACEHOLDER);
    mcu.drive(source, Drive::Voltage(Voltage::from_mv(1_250)));
    assert_eq!(mcu.run_until(Time::from_us(75_500)), Ok(Stop::Deadline));
    mcu.drive(source, Drive::Voltage(Voltage::from_mv(3_750)));
    assert_eq!(mcu.run_until(Time::from_us(85_500)), Ok(Stop::Deadline));

    let mut toggles = edges(&mcu, "PB2", Level::High);
    toggles.extend(edges(&mcu, "PB2", Level::Low));
    toggles.sort();
    let words = words(&mcu);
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
    device: &'static Device,
    session: impl FnOnce(TaskCx, Controller) -> F + Send + 'static,
) -> Standalone
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut mcu = load(device, "two-wire");
    let pins = i2c::Pins { scl: mcu.pad("PA4").unwrap(), sda: mcu.pad("PA6").unwrap() };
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
    for device in DEVICES {
        registers_exchange(device());
    }
}

fn registers_exchange(device: &'static Device) {
    let mcu = two_wire(device, |_, master| async move {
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
    let leds = ["PA3", "PA2", "PA1", "PA0"].map(|pin| mcu.nets().level(mcu.pad(pin).unwrap()));
    assert_eq!(leds, [Level::High, Level::Low, Level::High, Level::Low]);
}

/// DS40002269A section 14.3.4, step 4: "If the slave is not the one the master
/// has addressed, it releases the SCL line and waits for a new start
/// condition."
#[test]
fn another_address_is_not_acknowledged_and_the_next_start_is_seen() {
    two_wire(attiny84a::device(), |_, master| async move {
        master.start().await;
        assert!(!master.send(0x50 << 1).await);
        assert!(!master.send(WRITE).await, "a byte after it is no address");
        master.stop().await;
        master.start().await;
        assert!(master.send(WRITE).await);
        master.stop().await;
    });
}

/// DS40002269A section 14.3.4, step 2: after a start condition the detector
/// holds SCL low once the master has pulled it low, which "allows the slave to
/// wake up from sleep". The master lets SCL go before the slave is ready, and
/// waits for it.
#[test]
fn a_start_condition_wakes_the_slave_and_the_clock_waits_for_it() {
    let mcu = two_wire(attiny84a::device(), |cx, master| async move {
        cx.drive(master.sda, Drive::Low);
        cx.delay(Time::from_ns(500)).await;
        master.scl(false);
        cx.delay(Time::from_ns(500)).await;
        assert!(master.send(WRITE).await);
        master.stop().await;
    });
    let scl = mcu.nets().history(mcu.pad("PA4").unwrap());
    let [_, (fall, Level::Low), (rise, Level::High), ..] = scl[..] else {
        panic!("{scl:?}");
    };
    // The master lets go half a microsecond and a quarter of its period after
    // it has pulled SCL low.
    assert!(rise - fall > Time::from_us(3), "{}", rise - fall);
}
