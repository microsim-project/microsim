//! Programs that others wrote for a PY32, without Puya's HAL.
//!
//! They are examples of two hardware abstraction layers in Rust: py32-hal, with
//! Embassy, and py32f0xx-hal. The tests work at the pins. Rebuild the programs
//! with `tests/third_party/build.sh`.

use microsim_core::ComponentId;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Stop, TaskCx, Time};
use microsim_devices::serial::SerialPort;
use microsim_devices::usb::Host;
use microsim_loader::{EM_ARM, parse_elf};
use microsim_proto::usb::transaction::Endpoint;
use microsim_proto::{i2c, usb};
use microsim_py32::{Config, Description, Param, Standalone, py32f002b, py32f030, py32f072};

/// A chip with a program, and a bench around it.
struct Board {
    mcu: Standalone,
    bench: ComponentId,
}

impl Board {
    fn new(device: &'static Description, program: &str) -> Board {
        let path = format!("{}/tests/third_party/{program}.elf", env!("CARGO_MANIFEST_DIR"));
        let mut mcu = Standalone::new(Config::new(device).params(Param::Typical)).unwrap();
        mcu.load(&parse_elf(&std::fs::read(path).unwrap(), EM_ARM).unwrap()).unwrap();
        mcu.set_volts(3.3);
        let bench = mcu.sim.add_component("bench", None);
        mcu.sim.set_rails(bench, mcu.rails);
        Board { mcu, bench }
    }

    /// A PY32F030 with BOOT0 low, so that it starts from its flash.
    fn f030(program: &str) -> Board {
        let mut b = Board::new(py32f030::device(), program);
        b.drive("PF4", Drive::Low);
        b
    }

    fn drive(&mut self, pin: &str, drive: Drive) -> NetId {
        let net = self.mcu.pad(pin).unwrap();
        let driver = self.mcu.sim.build(self.bench).add_driver(net, Electrical::PLACEHOLDER);
        self.mcu.sim.drive(driver, drive);
        net
    }

    /// Run `session` until it ends, which has to be before `end`.
    #[track_caller]
    fn run<F>(&mut self, end: Time, session: impl FnOnce(TaskCx) -> F)
    where
        F: Future<Output = ()> + Send + 'static,
    {
        let task = self.mcu.sim.build(self.bench).spawn(session);
        assert_eq!(self.mcu.run_until(end), Ok(Stop::Deadline));
        assert!(self.mcu.sim.take_result(&task).is_some(), "the session has not ended by {end}");
    }

    /// Expect `greeting` on the pin `tx`, and then what is sent to `rx`.
    #[track_caller]
    fn echoes(&mut self, [tx, rx]: [&str; 2], greeting: &'static [u8]) {
        let [tx, rx] = [tx, rx].map(|pin| self.mcu.pad(pin).unwrap());
        let mut port = SerialPort::new(&mut self.mcu.sim.build(self.bench), rx, tx, 115_200);
        self.run(Time::from_ms(20), async move |_| {
            assert_eq!(port.receive_bytes(greeting.len()).await, greeting);
            for text in [b"tests", b"a UAR", b"T now"] {
                port.send(text).await;
                assert_eq!(port.receive_bytes(5).await, text);
            }
        });
    }
}

#[test]
fn py32f0xx_hal_echoes_serial_bytes() {
    Board::f030("py32f0xx-hal-serial_echo").echoes(["PA2", "PA3"], b"Input any key:\r\n");
}

/// The example has TIM1 at 20 kHz, with 1/4 and 9/10 of its period on the two
/// channels.
#[test]
fn py32f0xx_hal_makes_pwm_signals() {
    let mut b = Board::f030("py32f0xx-hal-pwm");
    assert_eq!(b.mcu.run_until(Time::from_ms(6)), Ok(Stop::Deadline));
    for (pin, width) in [("PA8", 12.5), ("PA9", 45.0)] {
        let history = b.mcu.nets().history(b.mcu.pad(pin).unwrap());
        let last = history.iter().rposition(|&(_, level)| level == Level::High).unwrap();
        let [(rise, Level::High), (fall, Level::Low), (next, _)] = history[last - 2..=last] else {
            panic!("{pin} has no square wave");
        };
        let us = |time: Time| time.as_ps() as f64 / 1e6;
        assert!((us(next - rise) - 50.0).abs() < 0.1, "{pin}: a period of {}", next - rise);
        assert!((us(fall - rise) - width).abs() < 0.1, "{pin}: high for {}", fall - rise);
    }
}

/// Embassy's executor and time driver, with the USART's interrupts.
#[test]
fn py32_hal_echoes_serial_bytes_with_embassy() {
    Board::f030("py32-hal-f030-usart_buffered").echoes(["PA2", "PA3"], b"Hello Embassy World!\r\n");
}

/// Its start pulses FLASHRST.
#[test]
fn py32_hal_echoes_serial_bytes_on_the_py32f002b() {
    let mut b = Board::new(py32f002b::device(), "py32-hal-f002b-usart");
    b.echoes(["PA6", "PA7"], b"Hello Embassy World!");
}

/// The I2C target at 0x42 moves its data by DMA.
#[test]
fn py32_hal_is_an_i2c_target_by_dma() {
    let mut b = Board::f030("py32-hal-f030-i2c_slave_async_dma");
    let [scl, sda] = ["PA11", "PA12"].map(|pin| b.drive(pin, Drive::PullUp));
    let pins = i2c::Pins { scl, sda };
    let bus = i2c::testing::Controller::on(&mut b.mcu.sim.build(b.bench), pins);
    b.run(Time::from_ms(30), async move |cx| {
        cx.delay(Time::from_ms(10)).await;
        for _ in 0..2 {
            bus.start().await;
            for byte in [0x42 << 1, 1, 2, 3] {
                assert!(bus.send(byte).await);
            }
            bus.stop().await;
            cx.delay(Time::from_ms(1)).await;
            bus.start().await;
            assert!(bus.send(0x42 << 1 | 1).await);
            assert_eq!(bus.receive_all(15).await, b"hello from py32");
            bus.stop().await;
            cx.delay(Time::from_ms(1)).await;
        }
    });
}

/// A serial port over USB, by the Rust crates embassy-usb and musb.
///
/// The crate lets a request's status stage go on before it has acted on the
/// request. So the host waits after SET_CONFIGURATION.
#[test]
fn py32_hal_echoes_usb_packets() {
    let mut b = Board::new(py32f072::device(), "py32-hal-f072-usb_serial");
    let pins = usb::Pins { dp: b.mcu.pad("PA12").unwrap(), dm: b.drive("PA11", Drive::PullDown) };
    let mut host = Host::new(&mut b.mcu.sim.build(b.bench), pins, "a USB host");
    b.run(Time::from_ms(360), async move |cx| {
        while cx.level(pins.dp) != Level::High {
            cx.changed(pins.dp).await;
        }
        cx.delay(Time::from_ms(100)).await;
        let mut found = host.enumerate(5).await.unwrap();
        assert_eq!((found.device.vendor, found.device.product), (0xC0DE, 0xCAFE));
        assert_eq!(found.strings[&2], "USB-serial example");
        host.set_configuration(&mut found.control, 1).await.unwrap();
        cx.delay(Time::from_ms(5)).await;
        let [mut out, mut r#in] =
            [2, 3].map(|n| Endpoint { max_packet: 64, ..Endpoint::new(5, n) });
        for size in [1, 63, 64, 5] {
            let data: Vec<u8> = (0..size).collect();
            host.bulk_out(&mut out, &data).await.unwrap();
            assert_eq!(host.bulk_in(&mut r#in, data.len()).await.unwrap(), data);
        }
    });
}
