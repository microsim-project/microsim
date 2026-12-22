//! Programs that drive the peripherals through Puya's HAL.
//!
//! Each checks what the HAL returns and reports on USART1. The tests work at
//! the pins, with that console among them. Rebuild the programs with
//! `tests/hal/build.sh`.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Task, TaskCx, Time};
use microsim_core::{ComponentId, FindingKind};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, parse_elf};
use microsim_parts::memory::{eeprom_24xx, w25q16jv};
use microsim_proto::{i2c, spi};
use microsim_py32::{
    Config, Description, Param, Standalone, py32f002a, py32f002b, py32f003, py32f030,
};

/// The other end of the console.
struct Console(SerialPort);

impl Console {
    /// The next line. A program that fails says `failed at line` and stops.
    async fn line(&mut self) -> String {
        let mut line = String::new();
        loop {
            match self.0.receive_bytes(1).await[0] {
                b'\n' => return line,
                byte => line.push(char::from(byte)),
            }
        }
    }

    #[track_caller]
    fn expect(&mut self, line: &str) -> impl Future<Output = ()> {
        let caller = std::panic::Location::caller();
        async move {
            let got = self.line().await;
            assert_eq!(got, line, "at {caller}");
        }
    }

    /// The number after `name` in the next line.
    async fn number(&mut self, name: &str) -> u32 {
        let line = self.line().await;
        let number = line.strip_prefix(name).and_then(|rest| rest.trim_start().parse().ok());
        number.unwrap_or_else(|| panic!("{line:?} is not {name:?} and a number"))
    }
}

/// A chip with a program, and what is around it.
struct Board {
    mcu: Standalone,
    bench: ComponentId,
}

impl Board {
    fn new(device: &'static Description, program: &str) -> Board {
        let path = format!("{}/tests/hal/{program}.elf", env!("CARGO_MANIFEST_DIR"));
        let mut mcu = Standalone::new(Config::new(device).params(Param::Typical)).unwrap();
        mcu.load(&parse_elf(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
        mcu.set_volts(3.3);
        let bench = mcu.sim.add_component("bench", None);
        mcu.sim.set_rails(bench, mcu.rails);
        Board { mcu, bench }
    }

    fn f030(program: &str) -> Board {
        Board::new(py32f030::device(), &format!("py32f030-{program}"))
    }

    fn pin(&self, name: &str) -> NetId {
        self.mcu.pin(name).unwrap()
    }

    /// Drive `net` from the bench.
    fn drive(&mut self, net: NetId, drive: Drive) -> DriverId {
        let driver = self.mcu.sim.build(self.bench).add_driver(net, Electrical::PLACEHOLDER);
        self.mcu.sim.drive(driver, drive);
        driver
    }

    fn console(&mut self, tx: &str, rx: &str) -> Console {
        let (tx, rx) = (self.pin(tx), self.pin(rx));
        Console(SerialPort::new(&mut self.mcu.sim.build(self.bench), rx, tx, 115_200))
    }

    /// Run `session` with the console on PA2 and PA3 until it ends, which has
    /// to be before `end`.
    #[track_caller]
    fn run<F>(&mut self, end: Time, session: impl FnOnce(TaskCx, Console) -> F)
    where
        F: Future<Output = ()> + Send + 'static,
    {
        let console = self.console("PA2", "PA3");
        let task = self.mcu.sim.build(self.bench).spawn(|cx| session(cx, console));
        self.finish(end, &task);
    }

    #[track_caller]
    fn finish(&mut self, end: Time, task: &Task<()>) {
        assert_eq!(self.mcu.run_until(end), Ok(Stop::Deadline));
        assert!(self.mcu.sim.take_result(task).is_some(), "the session has not ended by {end}");
    }

    /// Put a W25Q16JV, which holds "Microsim", on the pins of /CS, SCK, MOSI
    /// and MISO. HAL_SPI_Transmit reads SPI_DR at its end, to clear OVR, and
    /// RXFIFO may be empty by then. It ignores the value, so this allows that
    /// finding.
    fn add_flash(&mut self, [cs, clk, di, r#do]: [&str; 4]) {
        self.mcu.sim.allow(FindingKind::UndefinedRegister);
        let [wp, hold] = ["WP", "HOLD"].map(|name| self.mcu.sim.add_net(name));
        self.drive(wp, Drive::High);
        self.drive(hold, Drive::High);
        let [cs, clk, di, r#do] = [cs, clk, di, r#do].map(|name| self.pin(name));
        self.drive(cs, Drive::PullUp);
        let pins = w25q16jv::Pins { cs, clk, di, r#do, wp, hold };
        let u2 = self.mcu.sim.add_component("U2", Some("W25Q16JV"));
        self.mcu.sim.set_rails(u2, self.mcu.rails);
        let (part, timing) = (w25q16jv::Part::Iq, w25q16jv::Timing::MAX_3V0);
        w25q16jv::add(&mut self.mcu.sim.build(u2), pins, part, timing, b"Microsim");
    }

    /// Put a 24LC256 with pull-ups on SCL and SDA.
    fn add_eeprom(&mut self, scl: &str, sda: &str) -> eeprom_24xx::Eeprom {
        let (scl, sda) = (self.pin(scl), self.pin(sda));
        self.drive(scl, Drive::PullUp);
        self.drive(sda, Drive::PullUp);
        let [a0, a1, a2, wp] = ["A0", "A1", "A2", "EEPROM_WP"].map(|name| {
            let net = self.mcu.sim.add_net(name);
            self.drive(net, Drive::Low);
            net
        });
        let u3 = self.mcu.sim.add_component("U3", Some("24LC256"));
        self.mcu.sim.set_rails(u3, self.mcu.rails);
        let size = eeprom_24xx::Size::Kbit256;
        let pins = eeprom_24xx::Pins { a0, a1, a2, scl, sda, wp };
        let memory = vec![0xFF; size.bytes()];
        let timing = eeprom_24xx::Timing::VCC_2V5;
        eeprom_24xx::add(&mut self.mcu.sim.build(u3), pins, size, timing, memory)
    }

    /// Put `volts` on a pin.
    fn supply(&mut self, name: &str, volts: f64) {
        let net = self.pin(name);
        self.mcu.sim.add_source(net, self.mcu.rails.gnd, volts);
    }

    /// The changes of a pin's level after `start`.
    fn changes(&self, name: &str, start: Time) -> Vec<(Time, Level)> {
        let history = self.mcu.nets().history(self.pin(name));
        history.iter().copied().filter(|&(at, _)| at > start).collect()
    }
}

fn us(time: Time) -> f64 {
    time.as_ps() as f64 / 1e6
}

/// The period of a pin and how long it is high in it, in µs, from its last
/// three changes.
fn period_and_width(changes: &[(Time, Level)]) -> (f64, f64) {
    let last = changes.iter().rposition(|&(_, level)| level == Level::High).unwrap();
    let [(rise, Level::High), (fall, Level::Low), (next, _)] = changes[last - 2..=last] else {
        panic!("not a square wave: {changes:?}");
    };
    (us(next - rise), us(fall - rise))
}

#[track_caller]
fn assert_near(value: f64, expected: f64, tolerance: f64) {
    assert!((value - expected).abs() <= tolerance, "{value} is not {expected} ± {tolerance}");
}

/// `HAL_Delay` waits for a tick more than it is asked to. EXTI's interrupts
/// call the callback at each edge of a pin.
#[test]
fn gpio_delays_and_external_interrupts() {
    let mut b = Board::f030("gpio");
    let pins = [b.pin("PB3"), b.pin("PA12")];
    let [pb3, pa12] = pins.map(|net| b.drive(net, Drive::High));
    b.run(Time::from_ms(50), move |cx, mut console| async move {
        console.expect("ready").await;
        for driver in [pb3, pa12] {
            for drive in [Drive::Low, Drive::High] {
                cx.delay(Time::from_ms(1)).await;
                cx.drive(driver, drive);
            }
        }
        console.expect("edges 4").await;
        console.expect("done").await;
    });
    let toggles = b.changes("PA6", Time::from_ms(4));
    let levels: Vec<_> = toggles.iter().map(|&(_, level)| level).collect();
    let (high, low) = (Level::High, Level::Low);
    // Low as an output, the four edges, and off.
    assert_eq!(levels, [low, high, low, high, low, Level::Floating]);
    let blinks = b.changes("PA5", Time::from_ms(4));
    for pair in blinks[2..11].windows(2) {
        assert_near(us(pair[1].0 - pair[0].0), 3_000.0, 20.0);
    }
}

#[test]
fn the_usart_echoes_polled_by_interrupt_and_by_dma() {
    Board::f030("uart").run(Time::from_ms(30), |cx, mut console| async move {
        for (way, text) in
            [("polled", b"by hand!"), ("interrupt", b"by call!"), ("dma", b"by wire!")]
        {
            console.expect(way).await;
            cx.delay(Time::from_us(100)).await;
            console.0.send(text).await;
            assert_eq!(console.0.receive_bytes(8).await, text, "{way}");
        }
    });
}

#[test]
fn the_spi_works_a_flash_polled_by_interrupt_and_by_dma() {
    let mut b = Board::f030("spi");
    b.add_flash(["PA4", "PA5", "PA7", "PA6"]);
    b.run(Time::from_ms(20), |_, mut console| async move {
        // W25Q16JV data sheet revision M section 8.1.1: EFh, and 15h for 16
        // Mbit.
        for line in ["maker 239", "capacity 21", "polled", "interrupt", "dma"] {
            console.expect(line).await;
        }
    });
}

#[test]
fn the_i2c_works_an_eeprom_polled_by_interrupt_and_by_dma() {
    let mut b = Board::f030("i2c");
    let eeprom = b.add_eeprom("PB6", "PB7");
    b.run(Time::from_ms(60), |_, mut console| async move {
        for line in ["polled", "interrupt", "dma"] {
            console.expect(line).await;
        }
    });
    let memory = eeprom.memory(&mut b.mcu.sim);
    for (address, text) in [(0x100, b"by hand\0"), (0x200, b"by call\0"), (0x300, b"by wire\0")] {
        assert_eq!(&memory[address..address + 8], text);
    }
}

/// SPI and I2C targets by interrupt. The bench is the controller.
#[test]
fn a_target_answers_on_both_buses() {
    let mut b = Board::f030("target");
    let [cs, clk, di, r#do] = ["PA4", "PA5", "PA7", "PA6"].map(|name| b.pin(name));
    let [scl, sda] = ["PB6", "PB7"].map(|name| b.pin(name));
    let mut bench = b.mcu.sim.build(b.bench);
    let spi = spi::testing::Controller::on(&mut bench, spi::Pins { cs, clk, di, r#do });
    let i2c = i2c::testing::Controller::on(&mut bench, i2c::Pins { scl, sda });
    b.run(Time::from_ms(40), move |cx, mut console| async move {
        let pause = Time::from_us(100);
        console.expect("spi").await;
        cx.delay(pause).await;
        // Bytes far enough apart for the interrupt.
        spi.select().await;
        for byte in *b"Puya" {
            spi.send(&[byte]).await;
            cx.delay(pause).await;
        }
        spi.deselect().await;
        console.expect("next").await;
        cx.delay(pause).await;
        spi.select().await;
        for byte in *b"Qvzb" {
            assert_eq!(spi.receive().await, Some(byte));
            cx.delay(pause).await;
        }
        spi.deselect().await;

        console.expect("i2c").await;
        cx.delay(pause).await;
        i2c.start().await;
        assert!(i2c.send(0x84).await);
        for byte in *b"32F0" {
            assert!(i2c.send(byte).await);
        }
        i2c.stop().await;
        console.expect("next").await;
        cx.delay(pause).await;
        i2c.start().await;
        assert!(i2c.send(0x85).await);
        assert_eq!(i2c.receive_all(4).await, b"43G1");
        i2c.stop().await;
        console.expect("done").await;
    });
}

/// TIM1 at 48 MHz counts 1000 cycles, 250 of them high, and the complement
/// follows each edge after a dead time of 48 cycles, 1 µs. TIM3 makes 1 kHz,
/// and TIM14 captures a wave of the bench's with a period of 700 µs.
#[test]
fn the_timers_make_and_measure_waves() {
    let mut b = Board::f030("timers");
    let net = b.pin("PA4");
    let pa4 = b.drive(net, Drive::Low);
    let wave = move |cx: TaskCx| async move {
        loop {
            for drive in [Drive::Low, Drive::High] {
                cx.drive(pa4, drive);
                cx.delay(Time::from_us(350)).await;
            }
        }
    };
    b.mcu.sim.build(b.bench).spawn(wave);
    b.run(Time::from_ms(25), |_, mut console| async move {
        console.expect("ready").await;
        assert!((9..=10).contains(&console.number("updates").await));
        assert!((699..=701).contains(&console.number("period").await));
    });
    let start = Time::from_ms(15);
    let main = b.changes("PA8", start);
    let (period, width) = period_and_width(&main);
    assert_near(period, 1_000.0 / 48.0, 0.001);
    // The dead time shortens it.
    assert_near(width, 250.0 / 48.0 - 1.0, 0.001);
    let (period, width) = period_and_width(&b.changes("PA7", start));
    assert_near(period, 1_000.0 / 48.0, 0.001);
    assert_near(width, 750.0 / 48.0 - 1.0, 0.001);
    let (period, width) = period_and_width(&b.changes("PB4", start));
    assert_near(period, 1_000.0, 0.1);
    assert_near(width, 250.0, 0.1);
}

/// VREFINT is 1.2 V: PY32F030 Datasheet V1.8 table 5-10.
#[test]
fn the_adc_and_a_comparator_measure_voltages() {
    let mut b = Board::f030("analog");
    b.supply("PA0", 0.825);
    b.supply("PA4", 2.475);
    let net = b.pin("PA1");
    let pa1 = b.drive(net, Drive::Low);
    b.run(Time::from_ms(40), move |cx, mut console| async move {
        // Quarters of VCC, 3.3 V.
        let (low, high) = (1022..=1026, 3069..=3073);
        assert!(low.contains(&console.number("PA0").await));
        assert!(high.contains(&console.number("PA4").await));
        assert!((1450..=1530).contains(&console.number("VREFINT").await));
        for expected in [&low, &high, &low, &high] {
            assert!(expected.contains(&console.number("dma").await));
        }
        console.expect("low").await;
        cx.drive(pa1, Drive::High);
        console.expect("high").await;
    });
}

/// The LPTIM counts to 50 at 32.768 kHz / 32, and the RTC's alarm comes within
/// two of its periods of 3277 cycles.
#[test]
fn stop_mode_ends_by_a_pin_the_lptim_and_the_rtc() {
    let mut b = Board::f030("stop");
    let net = b.pin("PA0");
    let pa0 = b.drive(net, Drive::High);
    let pa5 = b.pin("PA5");
    b.run(Time::from_ms(600), move |cx, mut console| async move {
        cx.until(Time::from_ms(20)).await;
        assert_eq!(cx.level(pa5), Level::Low, "in Stop mode");
        cx.drive(pa0, Drive::Low);
        for line in ["pin", "lptim", "alarm", "dog", "watchdog"] {
            console.expect(line).await;
        }
    });
    let changes = b.changes("PA5", Time::from_ms(4));
    let stops: Vec<_> = changes
        .windows(2)
        .filter(|pair| pair[0].1 == Level::Low && pair[1].1 == Level::High)
        .map(|pair| us(pair[1].0 - pair[0].0) / 1_000.0)
        .collect();
    let [.., lptim, alarm] = stops[..] else { panic!("{changes:?}") };
    assert_near(lptim, 50.0, 2.0);
    assert!((90.0..210.0).contains(&alarm), "{alarm} ms");
}

/// The option bytes load by a reset, and the sector is protected from then on.
#[test]
fn the_flash_is_programmed_and_then_protected() {
    let mut b = Board::f030("storage");
    b.run(Time::from_ms(100), |_, mut console| async move {
        console.expect("programmed").await;
        assert_eq!(console.number("crc").await, crc(0x0101_0101));
        for line in ["launch", "protected", "refused"] {
            console.expect(line).await;
        }
    });
}

/// The CRC of the 32 multiples of `step` from 0: PY32F030 Reference Manual V1.6
/// chapter 13, with the polynomial 4C11DB7h from FFFF_FFFFh.
fn crc(step: u32) -> u32 {
    (0..32).fold(u32::MAX, |crc, index| {
        (0..32).fold(crc ^ (step * index), |crc, _| {
            (crc << 1) ^ if crc >> 31 != 0 { 0x04C1_1DB7 } else { 0 }
        })
    })
}

/// The controller pulls the common line of one digit after the other low. A
/// display wired to the pins shows 1, 7 and 8 and an empty digit.
#[test]
fn the_led_controller_shows_digits() {
    let mut b = Board::f030("led");
    b.run(Time::from_ms(30), |_, mut console| async move {
        console.expect("ready").await;
    });
    let commons = ["PA15", "PB3", "PB4", "PB5"].map(|name| b.pin(name));
    // A, B, C, F, G and the point. The console has the pins of D and E.
    let segments = ["PB8", "PA0", "PA1", "PA4", "PA5", "PA6"].map(|name| b.pin(name));
    let mut shown = [0; 4];
    for step in 1..=400 {
        b.mcu.run_until(Time::from_ms(30) + Time::from_us(10 * step)).unwrap();
        for (digit, &common) in commons.iter().enumerate() {
            if b.mcu.nets().level(common) == Level::Low {
                for (bit, &segment) in segments.iter().enumerate() {
                    shown[digit] |= u32::from(b.mcu.nets().level(segment) == Level::High) << bit;
                }
            }
        }
    }
    assert_eq!(shown, [0b000_110, 0b000_111, 0b011_111, 0]);
}

/// The pins of a chip that its tour uses.
struct Tour {
    console: [&'static str; 2],
    spi: [&'static str; 4],
    i2c: [&'static str; 2],
    analog: &'static str,
    pwm: &'static str,
    /// The part of a period for which the PWM's pin is high.
    width: f64,
}

#[track_caller]
fn tour(mut b: Board, tour: &Tour) {
    b.add_flash(tour.spi);
    let eeprom = b.add_eeprom(tour.i2c[0], tour.i2c[1]);
    b.supply(tour.analog, 1.65);
    let mut console = b.console(tour.console[0], tour.console[1]);
    let task = b.mcu.sim.build(b.bench).spawn(|cx| async move {
        console.expect("maker 239").await;
        console.expect("eeprom").await;
        assert!((2045..=2050).contains(&console.number("adc").await));
        console.expect("ready").await;
        cx.delay(Time::from_us(100)).await;
        console.0.send(b"Puya").await;
        assert_eq!(console.0.receive_bytes(4).await, b"Puya");
    });
    b.finish(Time::from_ms(50), &task);
    assert_eq!(&eeprom.memory(&mut b.mcu.sim)[..8], b"PY32F00\0");
    let (period, width) = period_and_width(&b.changes(tour.pwm, Time::from_ms(40)));
    assert_near(period, 1_000.0, 0.1);
    assert_near(width, tour.width, 0.1);
}

#[test]
fn the_py32f003_makes_its_tour() {
    let pins = Tour {
        console: ["PA2", "PA3"],
        spi: ["PA4", "PA5", "PA7", "PA6"],
        i2c: ["PB6", "PB7"],
        analog: "PA1",
        pwm: "PA0",
        width: 250.0,
    };
    tour(Board::new(py32f003::device(), "py32f003-tour"), &pins);
}

#[test]
fn the_py32f002a_makes_its_tour() {
    let mut b = Board::new(py32f002a::device(), "py32f002a-tour");
    // BOOT0.
    let net = b.pin("PF4");
    b.drive(net, Drive::Low);
    let pins = Tour {
        console: ["PA2", "PA3"],
        spi: ["PA4", "PA5", "PA7", "PA6"],
        i2c: ["PF1", "PF0"],
        analog: "PA1",
        pwm: "PA0",
        width: 250.0,
    };
    tour(b, &pins);
}

#[test]
fn the_py32f002b_makes_its_tour() {
    let pins = Tour {
        console: ["PA3", "PA2"],
        spi: ["PB1", "PB0", "PA0", "PA1"],
        i2c: ["PB3", "PB4"],
        analog: "PA4",
        pwm: "PA5",
        width: 250.0,
    };
    tour(Board::new(py32f002b::device(), "py32f002b-tour"), &pins);
}
