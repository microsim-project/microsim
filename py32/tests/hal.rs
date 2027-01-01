//! Programs that drive the peripherals through Puya's HAL.
//!
//! Each checks what the HAL returns and reports on USART1, or UART1 on the
//! PY32F032 and the PY32L090. The tests work at the pins, with that console
//! among them. Rebuild the programs with `tests/hal/build.sh`.

mod l090;

use microsim_core::chip::oscillator;
use microsim_core::sim::net::{Crystal, Drive, DriverId, Electrical, Element, Level, NetId};
use microsim_core::sim::{Stop, Task, TaskCx, Time, join};
use microsim_core::units::{Capacitance, Frequency, Resistance};
use microsim_core::{ComponentId, FindingKind};
use microsim_devices::can::CanNode;
use microsim_devices::serial::SerialPort;
use microsim_devices::usb::Host;
use microsim_devices::usb::cdc::{AcmPort, LineCoding};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::memory::{eeprom_24xx, w25q16jv};
use microsim_proto::can::{Frame, Id};
use microsim_proto::{can, i2c, spi, usb};
use microsim_py32::{
    Config, Description, Param, Standalone, py32f002a, py32f002b, py32f003, py32f021, py32f030,
    py32f031, py32f032, py32f040, py32f040_e, py32f072, py32f072_e, py32l020,
};

/// The other end of the console.
struct Console(SerialPort);

impl Console {
    /// The next line. A program that fails says `failed at line` and stops.
    async fn line(&mut self) -> String {
        let mut line = String::new();
        loop {
            match self.0.bytes_receive(1).await[0] {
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
    /// The pins of the console, TX and RX.
    console: [&'static str; 2],
    /// Those of SPI1: NSS, SCK, MOSI and MISO.
    spi: [&'static str; 4],
    /// Those of the I2C, SCL and SDA.
    i2c: [&'static str; 2],
}

impl Board {
    fn new(device: &'static Description, program: &str) -> Board {
        Board::wired(device, program, &[])
    }

    /// The same with a wire between each two of the pins.
    fn wired(device: &'static Description, program: &str, wires: &[[&str; 2]]) -> Board {
        let path = format!("{}/tests/hal/{program}.elf", env!("CARGO_MANIFEST_DIR"));
        let config = Config::new(device).params(Param::Typical);
        let mut mcu = Standalone::wired(config, |sim, _, mut chip| {
            for [from, to] in wires {
                let net = sim.net_add(format!("{from}-{to}"));
                chip = chip.pad(*from, net).pad(*to, net);
            }
            chip
        })
        .unwrap();
        mcu.load(&elf_parse(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
        mcu.volts_set(3.3);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        Board {
            mcu,
            bench,
            console: ["PA2", "PA3"],
            spi: ["PA4", "PA5", "PA7", "PA6"],
            i2c: ["PB6", "PB7"],
        }
    }

    fn f030(program: &str) -> Board {
        Board::new(py32f030::device(), &format!("py32f030-{program}"))
    }

    fn f031(program: &str) -> Board {
        Board::f031_wired(program, &[])
    }

    fn f031_wired(program: &str, wires: &[[&str; 2]]) -> Board {
        Board::wired(py32f031::device(), &format!("py32f031-{program}"), wires)
    }

    /// The PY32F021, on which the PY32F031's programs run. Puya has no firmware
    /// package for it.
    fn f021(program: &str) -> Board {
        Board::new(py32f021::device(), &format!("py32f031-{program}"))
    }

    fn f032(program: &str) -> Board {
        Board::f032_wired(program, &[])
    }

    /// Its BOOT0 is on PF4, which a board pulls down.
    fn f032_wired(program: &str, wires: &[[&str; 2]]) -> Board {
        let mut b = Board::wired(py32f032::device(), &format!("py32f032-{program}"), wires);
        let boot0 = b.pin("PF4");
        b.drive(boot0, Drive::PullDown);
        b
    }

    fn f040(program: &str) -> Board {
        Board::f040_wired(program, &[])
    }

    fn f040_wired(program: &str, wires: &[[&str; 2]]) -> Board {
        Board::large(py32f040::device(), &format!("py32f040-{program}"), wires)
    }

    fn f040_e(program: &str) -> Board {
        Board::f040_e_wired(program, &[])
    }

    fn f040_e_wired(program: &str, wires: &[[&str; 2]]) -> Board {
        Board::large(py32f040_e::device(), &format!("py32f040e-{program}"), wires)
    }

    /// A PY32F040 or PY32F040-E.
    fn large(device: &'static Description, program: &str, wires: &[[&str; 2]]) -> Board {
        let mut b = Board::wired(device, program, wires);
        b.console = ["PA9", "PA10"];
        let boot0 = b.pin("PF8");
        b.drive(boot0, Drive::Low);
        b
    }

    fn pin(&self, name: &str) -> NetId {
        self.mcu.pad(name).unwrap()
    }

    /// Drive `net` from the bench.
    fn drive(&mut self, net: NetId, drive: Drive) -> DriverId {
        let driver = self.mcu.sim.build(self.bench).driver_add(net, Electrical::PLACEHOLDER);
        self.mcu.sim.drive(driver, drive);
        driver
    }

    fn console(&mut self) -> Console {
        let [tx, rx] = self.console.map(|name| self.pin(name));
        Console(SerialPort::new(&mut self.mcu.sim.build(self.bench), rx, tx, 115_200))
    }

    /// Run `session` with the console until it ends, which has to be before
    /// `end`.
    #[track_caller]
    fn run<F>(&mut self, end: Time, session: impl FnOnce(TaskCx, Console) -> F)
    where
        F: Future<Output = ()> + Send + 'static,
    {
        let console = self.console();
        let task = self.mcu.sim.build(self.bench).spawn(|cx| session(cx, console));
        self.finish(end, &task);
    }

    #[track_caller]
    fn finish(&mut self, end: Time, task: &Task<()>) {
        assert_eq!(self.mcu.run_until(end), Ok(Stop::Deadline));
        assert!(self.mcu.sim.result_take(task).is_some(), "the session has not ended by {end}");
    }

    /// Put a W25Q16JV, which holds "Microsim", on the pins of /CS, SCK, MOSI
    /// and MISO. HAL_SPI_Transmit reads SPI_DR at its end, to clear OVR, and
    /// RXFIFO may be empty by then. It ignores the value, so this allows that
    /// finding.
    fn flash_add(&mut self, [cs, clk, di, r#do]: [&str; 4]) {
        self.mcu.sim.allow(FindingKind::UndefinedRegister);
        let [wp, hold] = ["WP", "HOLD"].map(|name| self.mcu.sim.net_add(name));
        self.drive(wp, Drive::High);
        self.drive(hold, Drive::High);
        let [cs, clk, di, r#do] = [cs, clk, di, r#do].map(|name| self.pin(name));
        self.drive(cs, Drive::PullUp);
        let pins = w25q16jv::Pins { cs, clk, di, r#do, wp, hold };
        let u2 = self.mcu.sim.component_add("U2", Some("W25Q16JV"));
        self.mcu.sim.rails_set(u2, self.mcu.rails);
        let (part, timing) = (w25q16jv::Part::Iq, w25q16jv::Timing::MAX_3V0);
        w25q16jv::add(&mut self.mcu.sim.build(u2), pins, part, timing, b"Microsim");
    }

    /// Put a 24LC256 with pull-ups on SCL and SDA.
    fn add_eeprom(&mut self, scl: &str, sda: &str) -> eeprom_24xx::Eeprom {
        let (scl, sda) = (self.pin(scl), self.pin(sda));
        self.drive(scl, Drive::PullUp);
        self.drive(sda, Drive::PullUp);
        let [a0, a1, a2, wp] = ["A0", "A1", "A2", "EEPROM_WP"].map(|name| {
            let net = self.mcu.sim.net_add(name);
            self.drive(net, Drive::Low);
            net
        });
        let u3 = self.mcu.sim.component_add("U3", Some("24LC256"));
        self.mcu.sim.rails_set(u3, self.mcu.rails);
        let size = eeprom_24xx::Size::Kbit256;
        let pins = eeprom_24xx::Pins { a0, a1, a2, scl, sda, wp };
        let memory = vec![0xFF; size.bytes()];
        let timing = eeprom_24xx::Timing::VCC_2V5;
        eeprom_24xx::add(&mut self.mcu.sim.build(u3), pins, size, timing, memory)
    }

    /// Put `volts` on a pin.
    fn supply(&mut self, name: &str, volts: f64) {
        let net = self.pin(name);
        self.mcu.sim.source_add(net, self.mcu.rails.gnd, volts);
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
    edges_and_delays(Board::f030("gpio"));
}

#[test]
fn gpio_delays_and_external_interrupts_on_the_py32f021() {
    edges_and_delays(Board::f021("gpio"));
}

#[test]
fn gpio_delays_and_external_interrupts_on_the_py32f031() {
    edges_and_delays(Board::f031("gpio"));
}

#[test]
fn gpio_delays_and_external_interrupts_on_the_py32f032() {
    edges_and_delays(Board::f032("gpio"));
}

#[test]
fn gpio_delays_and_external_interrupts_on_the_py32f040() {
    edges_and_delays(Board::f040("gpio"));
}

#[test]
fn gpio_delays_and_external_interrupts_on_the_py32f040_e() {
    edges_and_delays(Board::f040_e("gpio"));
}

#[track_caller]
fn edges_and_delays(mut b: Board) {
    let pb3 = b.pin("PB3");
    let pb3 = b.drive(pb3, Drive::High);
    // The PY32F021 has no pin for PA12: its four edges are all on PB3.
    let other = b.mcu.pad("PA12").ok().map_or(pb3, |net| b.drive(net, Drive::High));
    b.run(Time::from_ms(50), move |cx, mut console| async move {
        console.expect("ready").await;
        for driver in [pb3, other] {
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
    let first = blinks.iter().position(|&(_, level)| level == Level::High).unwrap();
    for pair in blinks[first + 1..first + 10].windows(2) {
        assert_near(us(pair[1].0 - pair[0].0), 3_000.0, 20.0);
    }
}

#[test]
fn the_usart_echoes_polled_by_interrupt_and_by_dma() {
    echo(Board::f030("uart"));
}

#[test]
fn the_py32f031s_usart_echoes_polled_by_interrupt_and_by_dma() {
    echo(Board::f031("uart"));
}

#[test]
fn the_py32f021s_usart_echoes_polled_by_interrupt_and_by_dma() {
    echo(Board::f021("uart"));
}

#[test]
fn the_py32f032s_uart_echoes_polled_by_interrupt_and_by_dma() {
    echo(Board::f032("uart"));
}

#[test]
fn the_py32f040s_usart_echoes_polled_by_interrupt_and_by_dma() {
    echo(Board::f040("uart"));
}

#[test]
fn the_py32f040_es_usart_echoes_polled_by_interrupt_and_by_dma() {
    echo(Board::f040_e("uart"));
}

#[track_caller]
fn echo(mut b: Board) {
    b.run(Time::from_ms(30), |cx, mut console| async move {
        for (way, text) in
            [("polled", b"by hand!"), ("interrupt", b"by call!"), ("dma", b"by wire!")]
        {
            console.expect(way).await;
            cx.delay(Time::from_us(100)).await;
            console.0.send(text).await;
            assert_eq!(console.0.bytes_receive(8).await, text, "{way}");
        }
    });
}

#[test]
fn the_spi_works_a_flash_polled_by_interrupt_and_by_dma() {
    work_a_flash(Board::f030("spi"));
}

#[test]
fn the_py32f031s_spi_works_a_flash() {
    work_a_flash(Board::f031("spi"));
}

#[test]
fn the_py32f021s_spi_works_a_flash() {
    work_a_flash(Board::f021("spi"));
}

#[test]
fn the_py32f032s_spi_works_a_flash() {
    work_a_flash(Board::f032("spi"));
}

#[test]
fn the_py32f040s_spi_works_a_flash() {
    work_a_flash(Board::f040("spi"));
}

#[test]
fn the_py32f040_es_spi_works_a_flash() {
    work_a_flash(Board::f040_e("spi"));
}

#[track_caller]
fn work_a_flash(mut b: Board) {
    b.flash_add(b.spi);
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
    work_an_eeprom(Board::f030("i2c"));
}

#[test]
fn the_py32f031s_i2c_works_an_eeprom() {
    work_an_eeprom(Board::f031("i2c"));
}

#[test]
fn the_py32f021s_i2c_works_an_eeprom() {
    work_an_eeprom(Board::f021("i2c"));
}

#[test]
fn the_py32f032s_i2c_works_an_eeprom() {
    work_an_eeprom(Board::f032("i2c"));
}

#[test]
fn the_py32f040s_i2c_works_an_eeprom() {
    work_an_eeprom(Board::f040("i2c"));
}

#[test]
fn the_py32f040_es_i2c_works_an_eeprom() {
    work_an_eeprom(Board::f040_e("i2c"));
}

#[track_caller]
fn work_an_eeprom(mut b: Board) {
    let eeprom = b.add_eeprom(b.i2c[0], b.i2c[1]);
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
    // AN1065 V1.6 section 8: with CPHA clear, a target that sends again needs
    // SPE toggled, which the HAL does not do.
    b.mcu.sim.allow(FindingKind::Erratum);
    ask_a_target(b);
}

#[test]
fn the_py32f031_answers_on_both_buses() {
    ask_a_target(Board::f031("target"));
}

#[test]
fn the_py32f021_answers_on_both_buses() {
    ask_a_target(Board::f021("target"));
}

#[test]
fn the_py32f032_answers_on_both_buses() {
    ask_a_target(Board::f032("target"));
}

#[test]
fn the_py32f040_answers_on_both_buses() {
    let mut b = Board::f040("target");
    // AN1034E V1.7 section 12: a target that sends needs SPE toggled, which the
    // HAL does not do.
    b.mcu.sim.allow(FindingKind::Erratum);
    ask_a_target(b);
}

#[test]
fn the_py32f040_e_answers_on_both_buses() {
    ask_a_target(Board::f040_e("target"));
}

#[track_caller]
fn ask_a_target(mut b: Board) {
    let [cs, clk, di, r#do] = b.spi.map(|name| b.pin(name));
    let [scl, sda] = b.i2c.map(|name| b.pin(name));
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

/// TIM1 counts 1000 cycles, 250 of them high, and the complement follows each
/// edge after a dead time of 1 µs. TIM3, or TIM2 on the PY32F031, makes 1 kHz,
/// and TIM14 captures a wave of the bench's with a period of 700 µs.
#[test]
fn the_timers_make_and_measure_waves() {
    make_and_measure_waves(Board::f030("timers"), 48.0);
}

#[test]
fn the_py32f031s_timers_make_and_measure_waves() {
    make_and_measure_waves(Board::f031("timers"), 72.0);
}

#[test]
fn the_py32f021s_timers_make_and_measure_waves() {
    make_and_measure_waves(Board::f021("timers"), 72.0);
}

#[test]
fn the_py32f032s_timers_make_and_measure_waves() {
    make_and_measure_waves(Board::f032("timers"), 72.0);
}

#[track_caller]
fn make_and_measure_waves(mut b: Board, mhz: f64) {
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
    assert_near(period, 1_000.0 / mhz, 0.001);
    // The dead time shortens it.
    assert_near(width, 250.0 / mhz - 1.0, 0.001);
    let (period, width) = period_and_width(&b.changes("PA7", start));
    assert_near(period, 1_000.0 / mhz, 0.001);
    assert_near(width, 750.0 / mhz - 1.0, 0.001);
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
    stop_and_wake(Board::f030("stop"));
}

#[test]
fn the_py32f031s_stop_mode_ends_by_a_pin_the_lptim_and_the_rtc() {
    stop_and_wake(Board::f031("stop"));
}

#[test]
fn the_py32f021s_stop_mode_ends_by_a_pin_the_lptim_and_the_rtc() {
    stop_and_wake(Board::f021("stop"));
}

#[test]
fn the_py32f032s_stop_mode_ends_by_a_pin_the_lptim_and_the_rtc() {
    stop_and_wake(Board::f032("stop"));
}

#[test]
fn the_py32f040s_stop_mode_ends_by_a_pin_the_lptim_and_the_rtc() {
    stop_and_wake(Board::f040("stop"));
}

#[test]
fn the_py32f040_es_stop_mode_ends_by_a_pin_the_lptim_and_the_rtc() {
    stop_and_wake(Board::f040_e("stop"));
}

#[track_caller]
fn stop_and_wake(mut b: Board) {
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
    program_and_protect(Board::f030("storage"), 32);
}

#[test]
fn the_py32f031s_flash_is_programmed_and_then_protected() {
    program_and_protect(Board::f031("storage"), 32);
}

#[test]
fn the_py32f021s_flash_is_programmed_and_then_protected() {
    program_and_protect(Board::f021("storage"), 32);
}

#[test]
fn the_py32f032s_flash_is_programmed_and_then_protected() {
    program_and_protect(Board::f032("storage"), 32);
}

#[test]
fn the_py32f040s_flash_is_programmed_and_then_protected() {
    program_and_protect(Board::f040("storage"), 64);
}

#[test]
fn the_py32f040_es_flash_is_programmed_and_then_protected() {
    program_and_protect(Board::f040_e("storage"), 64);
}

/// The pages have `words`.
#[track_caller]
fn program_and_protect(mut b: Board, words: u32) {
    b.run(Time::from_ms(100), move |_, mut console| async move {
        console.expect("programmed").await;
        assert_eq!(console.number("crc").await, crc(0x0101_0101, words));
        for line in ["launch", "protected", "refused"] {
            console.expect(line).await;
        }
    });
}

/// The CRC of the first `words` multiples of `step`, from 0: PY32F030 Reference
/// Manual V1.6 chapter 13, with the polynomial 4C11DB7h from FFFF_FFFFh.
fn crc(step: u32, words: u32) -> u32 {
    (0..words).fold(u32::MAX, |crc, index| {
        (0..32).fold(crc ^ step.wrapping_mul(index), |crc, _| {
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

/// TIM1 at 72 MHz counts 1500 cycles, 375 of them high, with a dead time of 72.
/// TIM2 makes 1 kHz and starts TIM3, which makes 2 kHz and starts TIM15, which
/// makes 4 kHz: a wave begins with each of TIM2's. TIM6 and TIM7 interrupt at 1
/// kHz and 2 kHz.
#[test]
fn the_py32f040s_timers_make_waves_and_trigger_each_other() {
    make_waves(Board::f040("waves"));
}

#[test]
fn the_py32f040_es_timers_make_waves_and_trigger_each_other() {
    make_waves(Board::f040_e("waves"));
}

#[track_caller]
fn make_waves(mut b: Board) {
    b.run(Time::from_ms(25), |_, mut console| async move {
        console.expect("ready").await;
        assert!((9..=10).contains(&console.number("tim6").await));
        assert!((18..=20).contains(&console.number("tim7").await));
    });
    let start = Time::from_ms(15);
    let (period, width) = period_and_width(&b.changes("PA8", start));
    assert_near(period, 1_000.0 / 48.0, 0.001);
    // The dead time shortens it.
    assert_near(width, 375.0 / 72.0 - 1.0, 0.001);
    let (period, width) = period_and_width(&b.changes("PB13", start));
    assert_near(period, 1_000.0 / 48.0, 0.001);
    assert_near(width, 1125.0 / 72.0 - 1.0, 0.001);
    let rise =
        |wave: &[(Time, Level)]| wave.iter().find(|change| change.1 == Level::High).unwrap().0;
    let first = rise(&b.changes("PA1", start));
    for (pin, period, width) in
        [("PA1", 1_000.0, 250.0), ("PB0", 500.0, 100.0), ("PB14", 250.0, 50.0)]
    {
        let wave = b.changes(pin, start);
        let got = period_and_width(&wave);
        assert_near(got.0, period, 0.1);
        assert_near(got.1, width, 0.1);
        let apart = (us(rise(&wave)) - us(first)).rem_euclid(period);
        assert!(!(0.5..period - 0.5).contains(&apart), "{pin} is {apart} µs apart");
    }
}

/// What one of the chip's peripherals sends another receives.
#[test]
fn the_py32f040s_i2s_and_i2c_work_with_each_other() {
    link(Board::f040_wired("links", &LINKS));
}

#[test]
fn the_py32f040_es_i2s_and_i2c_work_with_each_other() {
    link(Board::f040_e_wired("links", &LINKS));
}

const LINKS: [[&str; 2]; 5] =
    [["PA15", "PB12"], ["PB3", "PB13"], ["PB5", "PB15"], ["PB6", "PB10"], ["PB7", "PB11"]];

#[track_caller]
fn link(mut b: Board) {
    for name in ["PB6", "PB7"] {
        let net = b.pin(name);
        b.drive(net, Drive::PullUp);
    }
    b.run(Time::from_ms(40), |_, mut console| async move {
        for line in ["i2s", "written", "read", "done"] {
            console.expect(line).await;
        }
    });
}

/// VREFINT is 1.2 V and VREFBUF 2.66 V: PY32F040 Datasheet V1.1 tables 5-10 and
/// 5-33. The PY32F040-E's VREFBUF is 2.5 V: Reference Manual V0.2 section
/// 15.11.3.
#[test]
fn the_py32f040s_analogue_parts_measure_and_amplify() {
    measure_and_amplify(Board::f040("sense"), 2.66);
}

#[test]
fn the_py32f040_es_analogue_parts_measure_and_amplify() {
    measure_and_amplify(Board::f040_e("sense"), 2.5);
}

#[track_caller]
fn measure_and_amplify(mut b: Board, vrefbuf: f64) {
    b.supply("PA0", 0.825);
    b.supply("PA4", 1.25);
    b.supply("PA7", 2.0);
    let ends = [b.pin("PA5"), b.pin("PA6")];
    let mut wire = b.mcu.sim.build(b.bench);
    wire.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(100) });
    let net = b.pin("PA3");
    let pa3 = b.drive(net, Drive::Low);
    b.run(Time::from_ms(60), move |cx, mut console| async move {
        // Against VCC, 3.3 V, and against VREFBUF.
        for reference in [3.3, vrefbuf] {
            for volts in [0.825, 1.25, 2.0, 0.825, 1.25, 2.0] {
                let result = f64::from(console.number("adc").await);
                assert_near(result, 4096.0 * volts / reference, 4.0);
            }
        }
        console.expect("low").await;
        cx.drive(pa3, Drive::High);
        console.expect("high").await;
        assert_eq!(console.number("quotient").await, 1_000_000 / 997);
        assert_eq!(console.number("remainder").await, 1_000_000 % 997);
    });
}

/// COMP1 compares with half of VCC, and VREFBUF is 2.5 V: PY32F031 Reference
/// Manual V0.6 chapters 14 and 15.
#[test]
fn the_py32f031s_analogue_parts_measure_and_amplify() {
    analogue_parts_work(Board::f031("measure"));
}

#[test]
fn the_py32f021s_analogue_parts_measure_and_amplify() {
    analogue_parts_work(Board::f021("measure"));
}

#[track_caller]
fn analogue_parts_work(mut b: Board) {
    b.supply("PA0", 0.825);
    b.supply("PA4", 1.25);
    b.supply("PB3", 2.0);
    let ends = [b.pin("PB4"), b.pin("PA15")];
    let mut wire = b.mcu.sim.build(b.bench);
    wire.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(100) });
    let net = b.pin("PA1");
    let pa1 = b.drive(net, Drive::Low);
    b.run(Time::from_ms(60), move |cx, mut console| async move {
        for reference in [3.3, 2.5] {
            for volts in [0.825, 1.25, 2.0, 0.825, 1.25, 2.0] {
                let result = f64::from(console.number("adc").await);
                assert_near(result, 4096.0 * volts / reference, 4.0);
            }
        }
        console.expect("low").await;
        cx.drive(pa1, Drive::High);
        console.expect("high").await;
    });
}

/// What one of the chip's peripherals sends another receives, the I2C at 1 MHz.
#[test]
fn the_py32f031s_spi_and_i2c_work_with_each_other() {
    let wires = [
        ["PA4", "PB12"],
        ["PA5", "PB13"],
        ["PA6", "PB14"],
        ["PA7", "PB15"],
        ["PB6", "PB10"],
        ["PB7", "PB11"],
    ];
    let mut b = Board::f031_wired("pairs", &wires);
    for name in ["PB6", "PB7"] {
        let net = b.pin(name);
        b.drive(net, Drive::PullUp);
    }
    b.run(Time::from_ms(40), |_, mut console| async move {
        for line in ["spi", "written", "read", "done"] {
            console.expect(line).await;
        }
    });
    let rises: Vec<_> = b.changes("PB6", Time::ZERO).into_iter().step_by(2).collect();
    let periods = rises.windows(2).map(|pair| us(pair[1].0 - pair[0].0));
    assert_near(periods.fold(f64::MAX, f64::min), 1.0, 0.05);
}

/// The sine and the cosine of 30 degrees, and the arctangent by π and the
/// modulus of (0.25, 0.25), which has the CORDIC's gain of 1 / 0.6072:
/// PY32F031 Reference Manual V0.6 section 31.3.2.
#[test]
fn the_py32f031s_coprocessors_calculate() {
    calculate(Board::f031("maths"));
}

#[test]
fn the_py32f021s_coprocessors_calculate() {
    calculate(Board::f021("maths"));
}

#[track_caller]
fn calculate(mut b: Board) {
    // The HAL reads CORDIC_MOD after an overflow too, and nothing uses it.
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.run(Time::from_ms(30), |_, mut console| async move {
        let modulus = 0.125_f64.sqrt() / 0.607_253;
        for (name, value) in
            [("sin", 0.5), ("cos", 0.75_f64.sqrt()), ("arctan", 0.25), ("mod", modulus)]
        {
            assert_near(f64::from(console.number(name).await), value * 1e6, 2.0);
        }
        console.expect("overflow").await;
        assert_eq!(console.number("root").await, 1_000);
        assert_eq!(console.number("root").await, 65_535);
        for dividend in [1_000_000, 4_000_000_000] {
            assert_eq!(console.number("quotient").await, dividend / 997);
            assert_eq!(console.number("remainder").await, dividend % 997);
        }
    });
}

/// A dot of the display is lit while its COM and SEG are the whole voltage
/// apart, both ways, and dark while a third of it: PY32F040 Reference Manual
/// V0.2 figure 15-8.
#[test]
fn the_py32f031s_lcd_controller_lights_dots() {
    light_dots(Board::f031("lcd"), ["PA9", "PA10", "PA11", "PA12"], ["PA8", "PB2"]);
}

#[test]
fn the_py32f040s_lcd_controller_lights_dots() {
    light_dots(Board::f040("lcd"), ["PA9", "PA10", "PA11", "PA12"], ["PA8", "PC9"]);
}

#[test]
fn the_py32f040_es_lcd_controller_lights_dots() {
    light_dots(Board::f040_e("lcd"), ["PA8", "PA9", "PA10", "PF5"], ["PA11", "PC9"]);
}

#[track_caller]
fn light_dots(mut b: Board, coms: [&str; 4], segs: [&str; 2]) {
    let coms = coms.map(|name| b.pin(name));
    let segs = segs.map(|name| b.pin(name));
    // The greatest voltage either way in 20 ms, some ten frames.
    let mut greatest = [[[0.0_f64; 2]; 4]; 2];
    for step in 1..=400 {
        b.mcu.run_until(Time::from_ms(40) + Time::from_us(50 * step)).unwrap();
        for (seg, greatest) in segs.iter().zip(&mut greatest) {
            for (com, [up, down]) in coms.iter().zip(greatest) {
                let volts = b.mcu.nets().voltage(*com, *seg).unwrap();
                *up = up.max(volts);
                *down = down.min(volts);
            }
        }
    }
    let lit = greatest.map(|coms| {
        coms.map(|[up, down]| {
            assert_near(up, -down, 0.01);
            if up > 2.0 {
                assert_near(up, 3.3, 0.05);
                true
            } else {
                assert_near(up, 1.1, 0.05);
                false
            }
        })
    });
    assert_eq!(lit, [[true, false, true, false], [false, false, false, true]]);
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
    b.flash_add(tour.spi);
    let eeprom = b.add_eeprom(tour.i2c[0], tour.i2c[1]);
    b.supply(tour.analog, 1.65);
    b.console = tour.console;
    let mut console = b.console();
    let task = b.mcu.sim.build(b.bench).spawn(|cx| async move {
        console.expect("maker 239").await;
        console.expect("eeprom").await;
        assert!((2045..=2050).contains(&console.number("adc").await));
        console.expect("ready").await;
        cx.delay(Time::from_us(100)).await;
        console.0.send(b"Puya").await;
        assert_eq!(console.0.bytes_receive(4).await, b"Puya");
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

#[test]
fn the_py32l020_makes_its_tour() {
    let pins = Tour {
        console: ["PA3", "PA2"],
        spi: ["PB1", "PB0", "PA0", "PA1"],
        i2c: ["PB3", "PB4"],
        analog: "PA4",
        pwm: "PA5",
        width: 250.0,
    };
    tour(Board::new(py32l020::device(), "py32l020-tour"), &pins);
}

#[test]
fn the_py32l020s_deep_stop_mode_ends_by_a_pin_and_by_the_lptim_on_the_lse() {
    let mut b = Board::new(py32l020::device(), "py32l020-deep");
    b.console = ["PA3", "PA2"];
    let pins =
        oscillator::Pins { input: b.pin("PC1"), output: b.pin("PB7"), ground: b.mcu.rails.gnd };
    let crystal =
        Crystal { start_up: Some(Time::from_ms(1)), ..Crystal::new(Frequency::from_hz(32_768)) };
    let mut y1 = b.mcu.sim.component_build("Y1", None);
    oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(10));
    let net = b.pin("PA0");
    let pa0 = b.drive(net, Drive::High);
    let pa5 = b.pin("PA5");
    b.run(Time::from_ms(300), move |cx, mut console| async move {
        cx.until(Time::from_ms(20)).await;
        assert_eq!(cx.level(pa5), Level::Low, "in Deep_stop mode");
        cx.drive(pa0, Drive::Low);
        for line in ["pin", "lptim", "event"] {
            console.expect(line).await;
        }
    });
    let changes = b.changes("PA5", Time::from_ms(4));
    let stops: Vec<_> = changes
        .windows(2)
        .filter(|pair| pair[0].1 == Level::Low && pair[1].1 == Level::High)
        .map(|pair| us(pair[1].0 - pair[0].0) / 1_000.0)
        .collect();
    let [.., lptim, event] = stops[..] else { panic!("{changes:?}") };
    assert_near(lptim, 50.0, 2.0);
    assert_near(event, 50.0, 2.0);
}

/// A serial port by CherryUSB, with Puya's driver for it. The chip is in Stop
/// mode while the bus is suspended, which ends once the host resumes the bus
/// and once as the chip wakes the host.
#[test]
fn the_py32f072s_usb_echoes_and_wakes_from_stop_mode() {
    usb_echoes(Board::new(py32f072::device(), "py32f072-usb"));
}

#[test]
fn the_py32f072_es_usb_echoes_and_wakes_from_stop_mode() {
    usb_echoes(Board::new(py32f072_e::device(), "py32f072e-usb"));
}

fn usb_echoes(mut b: Board) {
    b.console = ["PA9", "PA10"];
    let pins = usb::Pins { dp: b.pin("PA12"), dm: b.pin("PA11") };
    // Of the host's pull-downs only that on D-, as the levels take no side
    // between two pulls.
    b.drive(pins.dm, Drive::PullDown);
    let net = b.pin("PA0");
    let button = b.drive(net, Drive::High);
    let mut j1 = b.mcu.sim.build(b.bench);
    let mut host = Host::new(&mut j1, pins, "a USB host");
    let mut port = AcmPort::new(&mut j1, &host);
    b.run(Time::from_ms(400), move |cx, mut console| async move {
        console.expect("attached").await;
        cx.delay(Time::from_ms(1)).await;
        let device = host.enumerate(5).await.unwrap();
        assert_eq!((device.device.vendor, device.device.product), (0x1209, 1));
        let strings: Vec<_> = device.strings.values().map(String::as_str).collect();
        assert_eq!(strings, ["Microsim", "Echo", "1"]);

        let long: Vec<u8> = (0..150).collect();
        for by_host in [true, false] {
            port.open(&device, LineCoding::new(115_200)).await.unwrap();
            for data in [&b"Hello"[..], &long] {
                port.send(data).await;
                assert_eq!(port.bytes_receive(data.len()).await, data);
            }
            port.close().await.unwrap();

            host.suspend().await;
            console.expect("suspended").await;
            cx.delay(Time::from_ms(10)).await;
            if by_host {
                host.resume().await;
                console.expect("woken").await;
            } else {
                cx.drive(button, Drive::Low);
                host.resumed().await;
                console.expect("woke the host").await;
            }
        }
    });
}

/// Firmware that sends two messages in each cycle that the time master starts,
/// and notices once it no longer does. PY32F07X Reference Manual V0.2 section
/// 33.4.11: "the send SOF time is approximately the TT_TRIG setting + 1", in
/// bit times of 2 µs from the SOF of the reference message.
#[test]
fn the_py32f072s_can_controller_sends_when_the_time_master_has_it() {
    can_sends_in_time(Board::new(py32f072::device(), "py32f072-ttcan"));
}

#[test]
fn the_py32f072_es_can_controller_sends_when_the_time_master_has_it() {
    can_sends_in_time(Board::new(py32f072_e::device(), "py32f072e-ttcan"));
}

fn can_sends_in_time(mut b: Board) {
    b.console = ["PA9", "PA10"];
    let pins = can::Pins { tx: b.pin("PB9"), rx: b.pin("PB8") };
    let bus = b.mcu.sim.net_add("CAN");
    b.drive(bus, Drive::PullUp);
    let mut bench = b.mcu.sim.build(b.bench);
    can::transceiver(&mut bench, pins, bus, Time::from_ns(200));
    let mut node = CanNode::new(&mut bench, bus, 500_000);
    b.run(Time::from_ms(20), move |cx, mut console| async move {
        console.expect("ready").await;
        for master in [0x121, 0x127] {
            cx.delay(Time::from_ms(1)).await;
            let (_, start) = join(node.send(Frame::data(Id::Standard(master), &[])), async {
                cx.changed(bus).await;
                cx.now()
            })
            .await;
            for (id, data, time) in [(0x210, b"ours", 200), (0x220, b"mine", 300)] {
                cx.changed(bus).await;
                let bits = (cx.now() - start).as_ps() as f64 / 2e6;
                assert!((bits - f64::from(time)).abs() <= 1.5, "{id:#x} after {bits} bits");
                assert_eq!(node.receive().await, Frame::data(Id::Standard(id), data));
            }
        }
        console.expect("sent").await;
        console.expect("missed the master").await;
    });
}

/// Firmware that uses both transmit buffers, two filters and the interrupts, at
/// 500 kbit/s. The node takes part in the bus with a transceiver between.
#[test]
fn the_py32f072s_can_controller_exchanges_messages_and_recovers_from_bus_off() {
    can_exchanges_messages(Board::new(py32f072::device(), "py32f072-can"));
}

#[test]
fn the_py32f072_es_can_controller_exchanges_messages_and_recovers_from_bus_off() {
    can_exchanges_messages(Board::new(py32f072_e::device(), "py32f072e-can"));
}

fn can_exchanges_messages(mut b: Board) {
    b.console = ["PA9", "PA10"];
    let pins = can::Pins { tx: b.pin("PB9"), rx: b.pin("PB8") };
    let bus = b.mcu.sim.net_add("CAN");
    b.drive(bus, Drive::PullUp);
    let noise = b.drive(bus, Drive::HighZ);
    let mut bench = b.mcu.sim.build(b.bench);
    can::transceiver(&mut bench, pins, bus, Time::from_ns(200));
    let mut node = CanNode::new(&mut bench, bus, 500_000);
    let standard = |id, data: &[u8]| Frame::data(Id::Standard(id), data);
    let extended = |id, data: &[u8]| Frame::data(Id::Extended(id), data);
    b.run(Time::from_ms(40), move |cx, mut console| async move {
        assert_eq!(node.receive().await, extended(0x100 << 18, b"first"));
        assert_eq!(node.receive().await, standard(0x200, b"second"));
        assert_eq!(node.receive().await, standard(0x300, b"third"));
        console.expect("sent").await;

        // The filters drop the others.
        for (frame, answer) in [
            (standard(0x130, b"no"), None),
            (standard(0x12A, b"Microsim"), Some(standard(0x12B, b"Microsim"))),
            (extended(0x12A << 18, b"no"), None),
            (extended(0x1234_5678, &[]), Some(extended(0x1234_5679, &[]))),
            (standard(0x120, b"!"), Some(standard(0x121, b"!"))),
        ] {
            node.send(frame).await;
            if let Some(answer) = answer {
                assert_eq!(node.receive().await, answer);
            }
        }
        console.expect("answered").await;

        // Past the arbitration of the next frame.
        cx.changed(bus).await;
        cx.delay(Time::from_us(80)).await;
        cx.drive(noise, Drive::Low);
        console.expect("bus off").await;
        cx.drive(noise, Drive::HighZ);
        console.expect("recovered").await;
        node.send(standard(0x121, b"back")).await;
        assert_eq!(node.receive().await, standard(0x122, b"back"));
        console.expect("heard itself").await;
        let nothing = cx.within(Time::from_ms(1), node.receive()).await;
        assert_eq!(nothing, None);
    });
}

/// What USART1 sends LPUART1 receives, and the other way round, the LPUART on
/// the LSI's 32.768 kHz.
#[test]
fn the_py32f032s_usart_and_lpuart_work_with_each_other() {
    ports_talk(Board::f032_wired("ports", &[["PB6", "PA15"], ["PA4", "PB7"]]));
}

#[track_caller]
fn ports_talk(mut b: Board) {
    b.run(Time::from_ms(120), |_, mut console| async move {
        console.expect("dma").await;
        console.expect("interrupt").await;
    });
}

/// VREFBUF is 2.048 V: PY32F032 Reference Manual V0.3 chapter 33.
#[test]
fn the_py32f032s_analogue_parts_measure_and_amplify() {
    let mut b = Board::f032("levels");
    b.supply("PA0", 0.825);
    b.supply("PA4", 1.25);
    b.supply("PA9", 0.5);
    b.supply("PB3", 1.75);
    let ends = [b.pin("PB4"), b.pin("PA15")];
    let mut wire = b.mcu.sim.build(b.bench);
    wire.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(100) });
    b.run(Time::from_ms(60), |_, mut console| async move {
        for reference in [3.3, 2.048] {
            for volts in [0.825, 1.25, 1.0, 1.75, 0.825, 1.25, 1.0, 1.75] {
                let result = f64::from(console.number("adc").await);
                assert_near(result, 4096.0 * volts / reference, 4.0);
            }
        }
    });
}

/// The comparator ends Stop mode, by EXTI's line 17, and SysTick keeps its pace
/// in low-power run mode.
#[test]
fn the_py32f032_runs_with_little_power() {
    let mut b = Board::f032("ebb");
    let net = b.pin("PA1");
    let pa1 = b.drive(net, Drive::Low);
    let pa5 = b.pin("PA5");
    b.run(Time::from_ms(60), move |cx, mut console| async move {
        console.expect("stop").await;
        cx.delay(Time::from_ms(5)).await;
        assert_eq!(cx.level(pa5), Level::Low, "in Stop mode");
        cx.drive(pa1, Drive::High);
        console.expect("awake").await;
        assert_eq!(cx.level(pa5), Level::High);
        console.expect("run").await;
    });
    let blinks = b.changes("PA5", Time::ZERO);
    let blinks = &blinks[blinks.len() - 6..];
    for pair in blinks.windows(2) {
        assert_near(us(pair[1].0 - pair[0].0), 3_000.0, 30.0);
    }
}

/// TIM1 counts 1440 cycles of 144 MHz, 360 of them high, with a dead time of
/// 144, and TIM17 288, 36 of them high.
#[test]
fn the_py32f032s_timers_run_at_144_mhz() {
    let mut b = Board::f032("fast");
    b.run(Time::from_ms(10), |_, mut console| async move {
        console.expect("ready").await;
    });
    let start = Time::from_ms(9);
    for (pin, period, width) in [("PA8", 10.0, 1.5), ("PA7", 10.0, 6.5), ("PB8", 2.0, 0.25)] {
        let got = period_and_width(&b.changes(pin, start));
        assert_near(got.0, period, 0.001);
        assert_near(got.1, width, 0.001);
    }
}
