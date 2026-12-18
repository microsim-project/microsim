//! A test from outside: `tests/firmware/echo.s` on the board, and a serial
//! port on the W65C51N's TxD and RxD that talks to it.
//!
//! The firmware greets, and then sends back every byte it receives. It
//! runs the W65C51N at 19,200 baud, the control register's 0x1F, which is
//! exact from the board's 1.8432 MHz crystal, W65C51N datasheet of
//! 2024-03-18, "Selected Baud Rate".

use microsim_core::chip::Standalone;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::parse_ihex;
use microsim_wdc::{Config, Processor, sbc};

const BAUD: u64 = 19_200;
const GREETING: &[u8] = b"Hello from the W65C02S!\n";

type Board = Standalone<Processor>;

/// The board running the firmware, and a serial port on its W65C51N.
fn bench() -> (Board, SerialPort) {
    let hex = include_str!("firmware/echo.hex");
    let mut mcu = Standalone::new(Config::new(sbc::sbc().unwrap(), 1_000_000)).unwrap();
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    let (rxd, txd) = (mcu.pin("ACIA.RxD").unwrap(), mcu.pin("ACIA.TxD").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let port = SerialPort::new(&mut mcu.sim.build(adapter), rxd, txd, BAUD);
    (mcu, port)
}

/// The firmware sends its greeting without framing errors, and then waits in
/// WAI.
#[test]
fn the_firmware_greets_and_then_sleeps() {
    let (mut mcu, mut port) = bench();
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let script = bench.spawn(|_| async move {
        let mut frames = Vec::new();
        for _ in GREETING {
            frames.push(port.receive().await);
        }
        cx.stop();
        frames
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    let frames = mcu.sim.take_result(&script).unwrap();
    let bytes: Vec<u8> = frames.iter().map(|frame| frame.byte).collect();
    assert_eq!(String::from_utf8_lossy(&bytes), String::from_utf8_lossy(GREETING));
    assert!(frames.iter().all(|frame| !frame.framing_error));
    // With nothing more to send, the core waits in WAI for the next byte.
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Halted));
    assert!(mcu.cpu.cpu.is_asleep());
}

/// The firmware sends back the bytes it receives.
#[test]
fn the_firmware_sends_back_what_it_receives() {
    let (mut mcu, mut port) = bench();
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let script = bench.spawn(|_| async move {
        port.receive_bytes(GREETING.len()).await;
        port.send(b"6502").await;
        let reply = port.receive_bytes(4).await;
        cx.stop();
        reply
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    assert_eq!(mcu.sim.take_result(&script).unwrap(), b"6502");
}

/// The reply starts about 20 cycles after the middle of the received byte's
/// stop bit.
///
/// The model has the byte in the receiver data register in the middle of the
/// stop bit, 9.5 bits or 494.8 µs after the start bit falls. The datasheet does
/// not say when in the stop bit it gets there, "Receiver Data Register Full
/// (Bit 3)", and this is unconfirmed on hardware. The core then wakes from
/// WAI, reads the status and data registers and calls `send`, whose write
/// starts the reply.
#[test]
fn the_reply_starts_soon_after_the_middle_of_the_stop_bit() {
    let (mut mcu, mut port) = bench();
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let script = bench.spawn(|_| async move {
        port.receive_bytes(GREETING.len()).await;
        cx.delay(Time::from_ms(1)).await;
        let sent = cx.now();
        port.send_byte(b'x').await;
        let reply = port.receive().await;
        cx.stop();
        (sent, reply)
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    let (sent, reply) = mcu.sim.take_result(&script).unwrap();
    assert_eq!((reply.byte, reply.framing_error), (b'x', false));
    // 9.5 bits and about 20 cycles of 1 µs.
    let latency = reply.start - sent;
    assert!(Time::from_us(495) < latency && latency < Time::from_us(525), "{latency}");
}
